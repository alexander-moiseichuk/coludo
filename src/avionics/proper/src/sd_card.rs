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
use proper_ui::sd::{Card, CardCheck, crc32, pattern};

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

/// The card initialised: its CID and CSD, and, with `megabytes`, the check on its mounted FAT.
///
/// Errors: no card answered (wiring, power, the pull-ups, no card), no FAT, or a read or write failed.
fn session(megabytes: Option<u32>) -> Result<(Card, Option<CardCheck>), String> {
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
    let card = SdCardDriver::new_spi(host, &SdCardConfiguration::new())
        .map_err(|error| format!("no card answered (wiring, power, pull-ups?): {error}"))?;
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
    let Some(megabytes) = megabytes else {
        return Ok((found, None));
    };
    let fatfs = Fatfs::new_sdcard(0, card).map_err(|error| format!("no fat on the card: {error}"))?;
    let mounted = MountedFatfs::mount(fatfs, ROOT, 4).map_err(|error| format!("the mount: {error}"))?;
    let checked = measure(found.clone(), megabytes);
    let _ = std::fs::remove_file(TEST_FILE);
    drop(mounted);
    Ok((found, Some(checked?)))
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
    let found = session(None).map(|(card, _)| card);
    float();
    found
}

/// validate's check: the card's init, then the [`TEST_MEGABYTES`] test file on its FAT.
///
/// Errors: no card answered, no FAT, or a read or write failed.
pub fn check() -> Result<CardCheck, String> {
    let checked = session(Some(TEST_MEGABYTES)).and_then(|(_, check)| check.ok_or("nothing measured".into()));
    float();
    checked
}
