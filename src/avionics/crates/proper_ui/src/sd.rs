//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! An SD card on the SPI wires (doc/specs/proper.md "SPI" step 3, validate's SD row): what its CID and CSD say, and
//! validate's check judged. The firmware runs ESP-IDF's sdspi host and FAT, the C6 recorder's path; this module words
//! and judges what it measured, so the host tests pin the verdict.
//!
//! - **The check never formats**: a FAT mount, one test file written and synced, read back with a CRC-32, removed.
//! - **The limits start conservative**: a read-back that differs rejects; a sustained write under [`MIN_WRITE_KBS`]
//!   or one chunk's write stalled past [`STALL_MS`] is marginal (a logger drops lines behind a stall).
//! - **The ladder's bar is the fleet's clock, not a step past it** ([`ladder_report`]): above 20 MHz ESP-IDF switches
//!   a card to its high-speed mode (CMD6), which a card need not take over SPI; 20 MHz is the default speed's top, so
//!   a card clean through it passes and what it does above is told, not judged.

use crate::validate::{STEPS_HEADER, Step, Validation, Verdict, clock_text};

/// The slowest sustained write a card passes at, KB/s.
pub const MIN_WRITE_KBS: u32 = 300;

/// The longest a single chunk's write may stall, ms.
pub const STALL_MS: u32 = 250;

/// The fleet's card clock (the C6 recorder's, ESP-IDF's default), Hz: the card ladder's bar.
pub const FLEET_HZ: u32 = 20_000_000;

/// The card ladder's files, KiB each: the reference read at every step, and the one written where the reads were
/// clean.
pub const LADDER_KIB: u32 = 256;

/// What a card's init read back.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Card {
    /// The product name (the CID's five characters).
    pub name: String,
    /// The manufacturer id.
    pub manufacturer: u8,
    /// The OEM id, two characters.
    pub oem: String,
    /// The serial number.
    pub serial: u32,
    /// The capacity, bytes.
    pub bytes: u64,
    /// The SPI clock the host settled on, kHz.
    pub khz: u32,
}

impl Card {
    /// The capacity in GiB, one decimal.
    fn gib(&self) -> String {
        format!("{:.1} GiB", self.bytes as f64 / f64::from(1u32 << 30))
    }

    /// The probe's page lines.
    pub fn lines(&self) -> Vec<String> {
        vec![
            "cs 7 sd card".into(),
            format!("  {} {}", self.name, self.gib()),
            format!("  mfg {:02x} oem {}", self.manufacturer, self.oem),
            format!("  serial {:08x}", self.serial),
            format!("  spi {} kHz", self.khz),
        ]
    }

    /// The probe's result line.
    pub fn result_line(&self) -> String {
        format!(
            "result;probe;spi;sdcard;cs7;pass;{} {} mfg {:02x} oem {} serial {:08x}",
            self.name,
            self.gib(),
            self.manufacturer,
            self.oem,
            self.serial
        )
    }

    /// What the card's answer proves of the SPI checklist: its supply and all four bus wires.
    pub fn proofs() -> Vec<(u8, Result<String, String>)> {
        [2, 3, 4, 5, 6, 7]
            .map(|wire| (wire, Ok("sd card".to_string())))
            .to_vec()
    }
}

/// What validate's check measured on a mounted card.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CardCheck {
    /// The card.
    pub card: Card,
    /// The volume's size and free space, MiB.
    pub total_mib: u64,
    /// The free space before the test file, MiB.
    pub free_mib: u64,
    /// The test file's size, MiB.
    pub megabytes: u32,
    /// The sustained write, synced, KB/s.
    pub write_kbs: u32,
    /// The read back, KB/s.
    pub read_kbs: u32,
    /// The longest single chunk's write, ms.
    pub worst_ms: u32,
    /// The read-back's CRC-32 matched the written one.
    pub crc_ok: bool,
}

/// The check's verdict and the page: reject when the read back differs; marginal when slow or stalling.
pub fn validation(check: &CardCheck) -> Validation {
    let mut reasons = Vec::new();
    let verdict = if !check.crc_ok {
        reasons.push("read back differs".into());
        Verdict::Reject
    } else {
        if check.write_kbs < MIN_WRITE_KBS {
            reasons.push(format!("write {} KB/s < {MIN_WRITE_KBS}", check.write_kbs));
        }
        if check.worst_ms > STALL_MS {
            reasons.push(format!("a write stalled {} ms", check.worst_ms));
        }
        if reasons.is_empty() {
            Verdict::Pass
        } else {
            Verdict::Marginal
        }
    };
    let mut lines = vec![verdict.word().to_string()];
    lines.extend(reasons.iter().cloned());
    lines.extend([
        format!("{} {}", check.card.name, check.card.gib()),
        format!("free {} of {} MiB", check.free_mib, check.total_mib),
        format!("{} MiB file:", check.megabytes),
        format!("  write {} KB/s", check.write_kbs),
        format!("  read {} KB/s", check.read_kbs),
        format!("  worst {} ms", check.worst_ms),
        format!("  crc {}", if check.crc_ok { "ok" } else { "differs" }),
    ]);
    let detail = format!(
        "{} {} write {} KB/s read {} KB/s worst {} ms crc {}",
        check.card.name,
        check.card.gib(),
        check.write_kbs,
        check.read_kbs,
        check.worst_ms,
        if check.crc_ok { "ok" } else { "differs" }
    );
    Validation {
        verdict,
        reasons,
        lines,
        detail,
    }
}

/// The card ladder's verdict and page: pass when every step up to [`FLEET_HZ`] ran clean, reject when one failed
/// (the clean run from the lowest step ends below it); the steps above it told as they ran.
pub fn ladder_report(steps: &[Step]) -> (Verdict, String, Vec<String>) {
    let mut lines = vec![STEPS_HEADER.to_string()];
    lines.extend(steps.iter().map(Step::line));
    let clean = steps.iter().take_while(|step| step.clean()).count();
    let highest = clean.checked_sub(1).map(|index| steps[index].clock_hz);
    let (verdict, reason) = match highest {
        Some(hz) if hz >= FLEET_HZ => {
            let above = steps.iter().any(|step| step.clock_hz > FLEET_HZ && !step.clean());
            let note = if above { ", no high speed above" } else { "" };
            (Verdict::Pass, format!("clean to {}{note}", clock_text(hz)))
        }
        Some(hz) => (
            Verdict::Reject,
            format!("clean to {} only, fleet {}", clock_text(hz), clock_text(FLEET_HZ)),
        ),
        None => (Verdict::Reject, "no clean step".into()),
    };
    // the page's lines are the screen's: the reason's parts each on their own
    lines.extend(reason.split(", ").map(String::from));
    lines.push(format!("fleet {}", clock_text(FLEET_HZ)));
    lines.insert(0, verdict.word().into());
    (verdict, reason, lines)
}

/// The CRC-32 (IEEE, reflected, as zlib's) of `bytes` continued from `crc` (0 to start).
pub fn crc32(crc: u32, bytes: &[u8]) -> u32 {
    let mut crc = !crc;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// The test file's chunk number `index`, filled into `chunk`: a pattern no two chunks share, so a misplaced block shows.
pub fn pattern(index: u32, chunk: &mut [u8]) {
    let mut state = index.wrapping_mul(0x9E37_79B9) | 1;
    for byte in chunk {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        *byte = state as u8;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 64 GB card as an init reads it.
    fn card() -> Card {
        Card {
            name: "SC64G".into(),
            manufacturer: 0x03,
            oem: "SD".into(),
            serial: 0x1234_ABCD,
            bytes: 63_864_569_856,
            khz: 20_000,
        }
    }

    /// A check of that card.
    fn check(write_kbs: u32, worst_ms: u32, crc_ok: bool) -> CardCheck {
        CardCheck {
            card: card(),
            total_mib: 60_880,
            free_mib: 60_000,
            megabytes: 4,
            write_kbs,
            read_kbs: 1500,
            worst_ms,
            crc_ok,
        }
    }

    #[test]
    fn the_crc_is_zlib_s_and_the_pattern_differs_by_chunk() {
        assert_eq!(crc32(0, b"123456789"), 0xCBF4_3926);
        // continued in two pieces, the same
        assert_eq!(crc32(crc32(0, b"1234"), b"56789"), 0xCBF4_3926);
        let (mut first, mut second) = ([0u8; 64], [0u8; 64]);
        pattern(0, &mut first);
        pattern(1, &mut second);
        // NEGATIVE: two chunks never alike, nor a constant fill
        assert_ne!(first, second);
        assert!(first.iter().any(|byte| *byte != first[0]));
    }

    #[test]
    fn a_card_is_named_by_its_cid_and_proves_every_spi_wire() {
        let lines = card().lines();
        assert_eq!(lines[1], "  SC64G 59.5 GiB");
        assert_eq!(lines[3], "  serial 1234abcd");
        assert!(lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
        assert_eq!(
            card().result_line(),
            "result;probe;spi;sdcard;cs7;pass;SC64G 59.5 GiB mfg 03 oem SD serial 1234abcd"
        );
        assert_eq!(Card::proofs().len(), 6);
    }

    #[test]
    fn a_good_card_passes_and_a_slow_or_stalling_one_is_marginal_and_a_differing_one_rejected() {
        assert_eq!(validation(&check(900, 40, true)).verdict, Verdict::Pass);
        let slow = validation(&check(250, 40, true));
        assert_eq!(
            (slow.verdict, slow.reasons.clone()),
            (Verdict::Marginal, vec!["write 250 KB/s < 300".to_string()])
        );
        assert_eq!(validation(&check(900, 400, true)).verdict, Verdict::Marginal);
        // NEGATIVE: a read back that differs rejects however fast
        let differs = validation(&check(5000, 10, false));
        assert_eq!(differs.verdict, Verdict::Reject);
        assert_eq!(differs.lines[0], "reject");
        assert!(differs.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    /// A ladder step at `mhz`: clean (chunks read back) or refused (no init).
    fn rung(mhz: u32, clean: bool) -> Step {
        let mut tally = crate::validate::Tally::default();
        if clean {
            (0..128).for_each(|_| tally.add("ok"));
        } else {
            tally.add("bus");
        }
        Step {
            clock_hz: mhz * 1_000_000,
            tally,
            wedges: 0,
            measured_hz: clean.then_some(mhz * 1_000_000),
        }
    }

    #[test]
    fn a_card_clean_through_the_fleet_s_clock_passes_whatever_it_does_above() {
        let steps = [
            rung(1, true),
            rung(10, true),
            rung(20, true),
            rung(26, false),
            rung(40, false),
        ];
        let (verdict, reason, lines) = ladder_report(&steps);
        assert_eq!(
            (verdict, reason.as_str()),
            (Verdict::Pass, "clean to 20M, no high speed above")
        );
        assert_eq!(lines[0], "pass");
        assert!(
            lines.iter().all(|line| line.len() <= crate::screen::COLUMNS),
            "{lines:?}"
        );
        // NEGATIVE: a failure at or under the fleet's clock rejects, a clean step past it notwithstanding
        let (verdict, reason, _) = ladder_report(&[rung(1, true), rung(10, true), rung(16, false), rung(20, true)]);
        assert_eq!(
            (verdict, reason.as_str()),
            (Verdict::Reject, "clean to 10M only, fleet 20M")
        );
        assert_eq!(ladder_report(&[rung(1, false)]).1, "no clean step");
    }
}
