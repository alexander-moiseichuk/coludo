//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The SD card on the test wires (doc/specs/proper.md "SPI" step 3, validate's SD row; P6): ESP-IDF's sdspi host on
//! SPI2 with DMA, as the C6 recorder runs its card (src/avionics/recorder), on SCK wire 5, MOSI 4, MISO 6, CS 7. The
//! probe initialises the card and reads its CID and CSD; validate mounts its FAT, writes one test file, syncs it,
//! reads it back with a CRC-32 and removes it (crates/proper_ui::sd judges). Never a format. The caller hands SPI2 over
//! (the test bus closes its own first); everything is dropped after and the wires float again.

use std::ffi::CString;
use std::fs::File;
use std::io::{Read, Write};
use std::time::Instant;

use esp_idf_svc::fs::fatfs::Fatfs;
use esp_idf_svc::hal::gpio::AnyIOPin;
use esp_idf_svc::hal::sd::spi::SdSpiHostDriver;
use esp_idf_svc::hal::sd::{SdCardConfiguration, SdCardDriver};
use esp_idf_svc::hal::spi::config::DriverConfig;
use esp_idf_svc::hal::spi::{Dma, SPI2, SpiDriver};
use esp_idf_svc::io::vfs::MountedFatfs;
use esp_idf_svc::sys;
use proper_ui::sd::{Card, CardCheck, FLEET_HZ, LADDER_KIB, crc32, pattern};
use proper_ui::validate::Tally;

use crate::wires;

/// The test wires as the card's: SCK 5, MOSI 4, MISO 6, CS 7 (GPIOs).
const PINS: [u8; 4] = [20, 18, 19, 17];

/// Where validate mounts the card.
const ROOT: &str = "/sdt";

/// The test file (8.3, so no long-name support is needed).
const TEST_FILE: &str = "/sdt/PROPER.TST";

/// One write or read: a chunk of the test file, bytes.
const CHUNK: usize = 4096;

/// The test file's size, MiB.
pub const TEST_MEGABYTES: u32 = 4;

/// A card command's timeout, ms.
const COMMAND_TIMEOUT_MS: u32 = 1000;

/// The card ladder's reference file, read back at every step.
const REFERENCE_FILE: &str = "/sdt/PROPER.REF";

/// The card ladder's write test, at a step whose reads were clean.
const LADDER_FILE: &str = "/sdt/PROPER.LAD";

/// The card at `khz`: initialised (a 1 s command timeout: a failing clock must not hang the action), its CID and CSD
/// read, with `mount` its FAT mounted at [`ROOT`], then `work` on it; everything dropped after.
///
/// Errors: no card answered (wiring, power, the pull-ups, no card, a clock it cannot take), no FAT, or `work`'s.
fn with_card<R>(khz: u32, mount: bool, work: impl FnOnce(&Card) -> Result<R, String>) -> Result<(Card, R), String> {
    let [sck, mosi, miso, cs] = PINS;
    // SAFETY: SPI2 and the test wires are the card's for this action: the test bus closed its own SPI2 first, and
    // everything taken here is dropped before the call returns.
    let (spi2, sck, mosi, miso, cs) = unsafe {
        (
            SPI2::steal(),
            AnyIOPin::steal(sck),
            AnyIOPin::steal(mosi),
            AnyIOPin::steal(miso),
            AnyIOPin::steal(cs),
        )
    };
    let spi = SpiDriver::new(
        spi2,
        sck,
        mosi,
        Some(miso),
        &DriverConfig::default().dma(Dma::Auto(CHUNK)),
    )
    .map_err(|error| format!("the spi host: {error}"))?;
    let host = SdSpiHostDriver::new(
        spi,
        Some(cs),
        AnyIOPin::none(),
        AnyIOPin::none(),
        AnyIOPin::none(),
        None,
    )
    .map_err(|error| format!("the sd host: {error}"))?;
    let mut configuration = SdCardConfiguration::new();
    configuration.speed_khz = khz;
    configuration.command_timeout_ms = COMMAND_TIMEOUT_MS;
    let card = SdCardDriver::new_spi(host, &configuration)
        .map_err(|error| format!("no card answered at {khz} kHz: {error}"))?;
    let info = card.card();
    // SAFETY: an SD card's init decodes its CID into `cid` (the union's other side is an MMC's raw CID)
    let cid = unsafe { info.__bindgen_anon_1.cid };
    let name: String = cid
        .name
        .iter()
        .take_while(|&&byte| byte != 0)
        .map(|&byte| char::from(byte))
        .collect();
    let oem: String = [(cid.oem_id >> 8) as u8, cid.oem_id as u8]
        .iter()
        .filter(|byte| byte.is_ascii_graphic())
        .map(|&byte| char::from(byte))
        .collect();
    let found = Card {
        name,
        manufacturer: cid.mfg_id as u8,
        oem,
        serial: cid.serial as u32,
        bytes: info.csd.capacity as u64 * info.csd.sector_size as u64,
        khz: info.real_freq_khz as u32,
    };
    if !mount {
        let done = work(&found)?;
        return Ok((found, done));
    }
    let fatfs = Fatfs::new_sdcard(0, card).map_err(|error| format!("no fat on the card: {error}"))?;
    let mounted = MountedFatfs::mount(fatfs, ROOT, 4).map_err(|error| format!("the mount: {error}"))?;
    let done = work(&found);
    drop(mounted);
    Ok((found, done?))
}

/// The check on the mounted card: its volume, then the test file written, synced, read back and compared.
///
/// Errors: the volume's size, or a write or read failed.
fn measure(card: Card, megabytes: u32) -> Result<CardCheck, String> {
    let (mut total, mut free) = (0u64, 0u64);
    let root = CString::new(ROOT).map_err(|error| error.to_string())?;
    // SAFETY: a NUL-terminated mount point and two u64s to fill
    sys::esp!(unsafe { sys::esp_vfs_fat_info(root.as_ptr(), &mut total, &mut free) })
        .map_err(|error| format!("the volume: {error}"))?;
    let chunks = megabytes * (1 << 20) / CHUNK as u32;
    let mut chunk = vec![0u8; CHUNK];
    let (mut written_crc, mut worst_us, mut writing_us) = (0u32, 0u128, 0u128);
    let mut file = File::create(TEST_FILE).map_err(|error| format!("the test file: {error}"))?;
    for index in 0..chunks {
        pattern(index, &mut chunk);
        written_crc = crc32(written_crc, &chunk);
        let started = Instant::now();
        file.write_all(&chunk).map_err(|error| format!("a write: {error}"))?;
        let took = started.elapsed().as_micros();
        worst_us = worst_us.max(took);
        writing_us += took;
    }
    let started = Instant::now();
    file.sync_all().map_err(|error| format!("the sync: {error}"))?;
    writing_us += started.elapsed().as_micros();
    drop(file);
    let mut file = File::open(TEST_FILE).map_err(|error| format!("the read back: {error}"))?;
    let (mut read_crc, mut reading_us) = (0u32, 0u128);
    for _ in 0..chunks {
        let started = Instant::now();
        file.read_exact(&mut chunk)
            .map_err(|error| format!("a read: {error}"))?;
        reading_us += started.elapsed().as_micros();
        read_crc = crc32(read_crc, &chunk);
    }
    let bytes = u128::from(chunks) * CHUNK as u128;
    let kbs = |us: u128| (bytes * 1_000_000 / 1024 / us.max(1)) as u32;
    Ok(CardCheck {
        card,
        total_mib: total >> 20,
        free_mib: free >> 20,
        megabytes,
        write_kbs: kbs(writing_us),
        read_kbs: kbs(reading_us),
        worst_ms: (worst_us / 1000) as u32,
        crc_ok: read_crc == written_crc,
    })
}

/// The pads floating again: IDF's SPI teardown resets them with the pull-up on.
fn float() {
    let _ = wires::float_all();
}

/// The card's init: its CID and CSD.
///
/// Errors: no card answered.
pub fn identify() -> Result<Card, String> {
    let found = with_card(FLEET_HZ / 1000, false, |_| Ok(())).map(|(card, ())| card);
    float();
    found
}

/// validate's check: the card's init, then the [`TEST_MEGABYTES`] test file on its FAT.
///
/// Errors: no card answered, no FAT, or a read or write failed.
pub fn check() -> Result<CardCheck, String> {
    let checked = with_card(FLEET_HZ / 1000, true, |card| {
        let checked = measure(card.clone(), TEST_MEGABYTES);
        let _ = std::fs::remove_file(TEST_FILE);
        checked
    })
    .map(|(_, checked)| checked);
    float();
    checked
}

/// One rung of the card ladder as it ran.
pub struct Rung {
    /// The clock asked, Hz.
    pub clock_hz: u32,
    /// The clock the host settled on, Hz (None: no init).
    pub real_hz: Option<u32>,
    /// Its chunks: `ok` read back as written, `crc` other, `bus` a failed read or write or no init.
    pub tally: Tally,
    /// The write test's rate, KB/s (None: not run, a read was not clean).
    pub write_kbs: Option<u32>,
    /// The reference's read rate, KB/s.
    pub read_kbs: Option<u32>,
}

/// The chunks of a ladder file.
const LADDER_CHUNKS: u32 = LADDER_KIB * 1024 / CHUNK as u32;

/// A ladder file written, chunk by chunk ([`pattern`]), and synced: each chunk's write counted (`bus` when it failed);
/// the write's rate.
fn write_ladder_file(path: &str, tally: &mut Tally) -> Result<u32, String> {
    let mut chunk = vec![0u8; CHUNK];
    let mut file = File::create(path).map_err(|error| format!("{path}: {error}"))?;
    let started = Instant::now();
    for index in 0..LADDER_CHUNKS {
        pattern(index, &mut chunk);
        if file.write_all(&chunk).is_err() {
            tally.add("bus");
            return Err("a write failed".into());
        }
    }
    file.sync_all().map_err(|error| format!("the sync: {error}"))?;
    Ok(rate(started))
}

/// A ladder file read back chunk by chunk, each compared with what was written (`ok`, `crc`, `bus`); the read's rate.
fn read_ladder_file(path: &str, tally: &mut Tally) -> Option<u32> {
    let Ok(mut file) = File::open(path) else {
        tally.add("bus");
        return None;
    };
    let (mut chunk, mut expected) = (vec![0u8; CHUNK], vec![0u8; CHUNK]);
    let started = Instant::now();
    for index in 0..LADDER_CHUNKS {
        if file.read_exact(&mut chunk).is_err() {
            tally.add("bus");
            return None;
        }
        pattern(index, &mut expected);
        tally.add(if chunk == expected { "ok" } else { "crc" });
    }
    Some(rate(started))
}

/// A ladder file's KB/s since `started`.
fn rate(started: Instant) -> u32 {
    let us = started.elapsed().as_micros().max(1);
    (u128::from(LADDER_KIB) * 1_000_000 / us) as u32
}

/// The card ladder (proper.md "tune"): the reference written once at the fleet's clock; at each of `steps_hz` the
/// card's init, the reference read back and compared (reads cannot harm the card's FAT), and only where every chunk
/// read back clean a test file written, synced, read back and removed at that clock; the reference removed at the
/// fleet's clock after. The card's FAT never meets a write at a clock that has not read clean.
///
/// Errors: the reference could not be written at the fleet's clock.
pub fn ladder(steps_hz: &[u32]) -> Result<Vec<Rung>, String> {
    let fleet_khz = FLEET_HZ / 1000;
    let prepared = with_card(fleet_khz, true, |_| {
        write_ladder_file(REFERENCE_FILE, &mut Tally::default())
    });
    if let Err(why) = prepared {
        float();
        return Err(format!("the reference at {fleet_khz} kHz: {why}"));
    }
    let rungs = steps_hz
        .iter()
        .map(|&clock_hz| {
            let mut tally = Tally::default();
            let ran = with_card(clock_hz / 1000, true, |_| {
                let read_kbs = read_ladder_file(REFERENCE_FILE, &mut tally);
                let clean = tally.faults() == 0 && read_kbs.is_some();
                let write_kbs = if clean {
                    let written = write_ladder_file(LADDER_FILE, &mut tally).ok();
                    read_ladder_file(LADDER_FILE, &mut tally);
                    let _ = std::fs::remove_file(LADDER_FILE);
                    written
                } else {
                    None
                };
                Ok((read_kbs, write_kbs))
            });
            match ran {
                Ok((card, (read_kbs, write_kbs))) => Rung {
                    clock_hz,
                    real_hz: Some(card.khz * 1000),
                    tally,
                    write_kbs,
                    read_kbs,
                },
                Err(_) => {
                    tally.add("bus");
                    Rung {
                        clock_hz,
                        real_hz: None,
                        tally,
                        write_kbs: None,
                        read_kbs: None,
                    }
                }
            }
        })
        .collect();
    let _ = with_card(fleet_khz, true, |_| {
        let _ = std::fs::remove_file(REFERENCE_FILE);
        Ok(())
    });
    float();
    Ok(rungs)
}
