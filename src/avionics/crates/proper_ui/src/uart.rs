//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The UART bus's probe (doc/specs/proper.md "UART (GNSS)", P7): what a listen heard, and the probe's report. The
//! firmware reads the bytes; this module counts and names them, so the host tests pin the verdict.
//!
//! - **The rate is found by listening**, never by sending: a u-blox ignores valid frames for about a second after one
//!   sent at the wrong rate (firmware/src/gnss.rs). Only checksum-valid traffic counts: NMEA `$...*hh` and UBX `B5 62`
//!   frames, through the flight code's own checks (`gnss::checksum_ok`, `gnss::ubx::Frames`).
//! - **Then asked at that rate**: u-blox MON-VER (which module, and proof that it hears proper) and MON-HW (the
//!   antenna, safe boot, jamming); the CASIC `$PCAS06,0` and `,1` (the firmware and the hardware, answered as `$GPTXT`
//!   texts). Each family ignores the other's polls.
//! - **Silent at every rate**: one MON-VER at 9600. An answer from a module that sends nothing else is a safe-boot
//!   suspect (the M8N #1 of 2026-10-15 answered and acknowledged, and never navigated).

use gnss::ubx::{self, Frames, Hardware, Version};

/// The rates the probe listens at, the likeliest first: the u-blox and ATGM power-on 9600, the NEO-M8N's raised
/// 38400, then the rest.
pub const RATES: [u32; 8] = [9600, 38_400, 115_200, 4800, 19_200, 57_600, 230_400, 460_800];

/// How long the probe listens at each rate, ms: past a u-blox's ~1 s deafness and a 1 Hz module's every sentence.
pub const LISTEN_MS: u32 = 1200;

/// An NMEA line longer than this is noise.
const LINE_BYTES: usize = 128;

/// The TXT texts kept.
const TEXTS: usize = 8;

/// What one listen heard.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Heard {
    /// Bytes read.
    pub bytes: u32,
    /// NMEA sentences whose checksum holds.
    pub sentences: u32,
    /// UBX frames whose checksum holds.
    pub frames: u32,
    /// The talkers of those sentences (`GN`, `GP`, `BD`), each once.
    pub talkers: Vec<String>,
    /// A MON-VER among the frames.
    pub version: Option<Version>,
    /// A MON-HW among the frames.
    pub hardware: Option<Hardware>,
    /// The TXT sentences' texts (`SW=URANUS5,V5.3.0.0`, `ANTENNA OPEN`), each once.
    pub texts: Vec<String>,
}

impl Heard {
    /// Whether anything checksum-valid came.
    pub fn valid(&self) -> bool {
        self.sentences + self.frames > 0
    }

    /// The text that starts with `prefix` (`SW=`, `HW=`), the prefix cut.
    fn text(&self, prefix: &str) -> Option<&str> {
        self.texts.iter().find_map(|text| text.strip_prefix(prefix))
    }
}

/// A listen in progress: bytes in, [`Heard`] out.
#[derive(Clone, Debug, Default)]
pub struct Listener {
    /// What came so far.
    heard: Heard,
    /// The UBX frames found byte by byte.
    frames: Frames,
    /// The NMEA line so far.
    line: Vec<u8>,
}

impl Listener {
    /// Nothing heard yet.
    pub fn new() -> Listener {
        Listener::default()
    }

    /// More bytes.
    pub fn push(&mut self, bytes: &[u8]) {
        self.heard.bytes = self.heard.bytes.saturating_add(bytes.len() as u32);
        for &byte in bytes {
            if self.line.len() == LINE_BYTES {
                self.line.clear();
            }
            self.line.push(byte);
            if byte == b'\n' {
                self.sentence();
                self.line.clear();
            }
            if let Some(message) = self.frames.push(byte) {
                self.heard.frames += 1;
                match (message.class, message.id) {
                    (ubx::MONITOR_CLASS, ubx::VERSION) => self.heard.version = Version::decode(&message.payload),
                    (ubx::MONITOR_CLASS, ubx::HARDWARE) => self.heard.hardware = Hardware::decode(&message.payload),
                    _ => {}
                }
            }
        }
    }

    /// The line just ended, counted when it is a sentence whose checksum holds.
    fn sentence(&mut self) {
        let Ok(text) = std::str::from_utf8(&self.line) else {
            return;
        };
        let sentence = text.trim();
        if !(sentence.starts_with('$') && gnss::checksum_ok(sentence)) {
            return;
        }
        self.heard.sentences += 1;
        let talker = sentence.get(1..3).unwrap_or_default().to_string();
        if !self.heard.talkers.contains(&talker) {
            self.heard.talkers.push(talker);
        }
        // $GPTXT,01,01,02,SW=URANUS5,V5.3.0.0*1D: the text is the fifth field on, up to the checksum
        if sentence.get(3..6) == Some("TXT")
            && let Some(body) = sentence.split('*').next()
            && let Some(text) = body.splitn(5, ',').nth(4)
            && !self.heard.texts.iter().any(|known| known == text)
            && self.heard.texts.len() < TEXTS
        {
            self.heard.texts.push(text.to_string());
        }
    }

    /// What was heard.
    pub fn finish(self) -> Heard {
        self.heard
    }
}

/// The polls the probe sends once the rate is found: u-blox MON-VER and MON-HW, CASIC PCAS06 0 and 1.
pub fn polls() -> Vec<Vec<u8>> {
    vec![
        ubx::frame(ubx::MONITOR_CLASS, ubx::VERSION, &[]),
        ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &[]),
        gnss::nmea("PCAS06,0"),
        gnss::nmea("PCAS06,1"),
    ]
}

/// The polls sent at 9600 to a module silent at every rate: MON-VER (does it hear proper at all) and MON-HW (its
/// safe-boot flag tells a module in safe boot from one whose output was turned off).
pub fn silent_polls() -> Vec<Vec<u8>> {
    vec![
        ubx::frame(ubx::MONITOR_CLASS, ubx::VERSION, &[]),
        ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &[]),
    ]
}

/// What the UART probe found.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UartReport {
    /// The rate checksum-valid traffic came at; None when silent at every rate.
    pub rate: Option<u32>,
    /// What came at that rate, listening only.
    pub listened: Heard,
    /// What came after the polls at that rate (or, silent everywhere, after MON-VER and MON-HW at 9600).
    pub polled: Heard,
    /// The traffic came only with RX and TX swapped (proper's RX on wire 4): the part's TX and RX are crossed, the
    /// usual slip (whose TX?), so proper uses them as wired from then on and only says so.
    pub crossed: bool,
}

impl UartReport {
    /// The module's name: a u-blox's `MOD=` extension, else its hardware generation; a CASIC module's `HW=` text;
    /// None when nothing named it.
    pub fn module(&self) -> Option<String> {
        if let Some(version) = &self.polled.version {
            if let Some(model) = version.extensions.iter().find_map(|text| text.strip_prefix("MOD=")) {
                return Some(model.to_lowercase());
            }
            return Some(match version.hardware.as_str() {
                "00040007" => "neo-6m".into(),
                "00080000" => "u-blox m8".into(),
                _ => "u-blox".into(),
            });
        }
        self.polled
            .text("HW=")
            .map(|hardware| hardware.split(',').next().unwrap_or(hardware).to_lowercase())
    }

    /// The antenna's state: MON-HW's, or a CASIC module's `ANTENNA ...` text.
    fn antenna(&self) -> Option<String> {
        if let Some(hardware) = &self.polled.hardware {
            return Some(hardware.antenna_name().to_string());
        }
        [&self.polled, &self.listened]
            .iter()
            .find_map(|heard| heard.text("ANTENNA "))
            .map(str::to_lowercase)
    }

    /// Whether the module answered a poll: proof that it hears proper (wire 4).
    fn answered(&self) -> bool {
        self.polled.version.is_some()
            || self.polled.hardware.is_some()
            || self.polled.text("SW=").is_some()
            || self.polled.text("HW=").is_some()
    }

    /// The verdict and its reason: pass for a module that talks and answers; reject for a safe boot, or a module that
    /// answers a poll and sends nothing else; marginal for one that talks and never answers (wire 4?); none for
    /// silence.
    pub fn verdict(&self) -> (&'static str, String) {
        let safe_boot = self.polled.hardware.is_some_and(|hardware| hardware.safe_boot);
        match self.rate {
            _ if safe_boot => ("reject", "safe boot, it will not navigate".into()),
            // MEASURED: the operator's NEO-6M answered MON-VER and MON-HW at 9600 and sent nothing else, no safe-boot
            // flag: its periodic output turned off and kept (backup RAM), which the flight bring-up turns back on
            None if self.polled.hardware.is_some() => {
                ("marginal", "answers at 9600, sends nothing, its output off?".into())
            }
            None if self.answered() => ("reject", "answers a poll, sends nothing: safe boot?".into()),
            None => ("none", "silent at every rate".into()),
            Some(rate) if !self.answered() => ("marginal", format!("{rate} baud, no poll answered, wire 4 to its rx?")),
            Some(rate) => {
                let mut why = format!("{rate} baud");
                if self.crossed {
                    why.push_str(", tx/rx crossed, used as is");
                }
                if let Some(antenna) = self.antenna() {
                    why.push_str(&format!(", antenna {antenna}"));
                }
                ("pass", why)
            }
        }
    }

    /// The result page's lines.
    pub fn lines(&self) -> Vec<String> {
        let (verdict, why) = self.verdict();
        let mut lines = vec![verdict.to_string()];
        match self.rate {
            Some(rate) => {
                lines.push(format!("{rate} baud"));
                let heard = &self.listened;
                lines.push(format!("nmea {} ubx {}", heard.sentences, heard.frames));
                if !heard.talkers.is_empty() {
                    lines.push(format!("talkers {}", heard.talkers.join(" ")));
                }
            }
            None if !self.answered() => {
                lines.extend(why.split(", ").map(String::from));
                return lines;
            }
            None => {}
        }
        if let Some(module) = self.module() {
            lines.push(module);
        }
        if let Some(version) = &self.polled.version {
            lines.push(version.software.chars().take(25).collect());
        } else if let Some(software) = self.polled.text("SW=") {
            lines.push(software.chars().take(25).collect());
        }
        if let Some(antenna) = self.antenna() {
            lines.push(format!("antenna {antenna}"));
        }
        if self.crossed && verdict == "pass" {
            lines.push("tx/rx crossed, used as is".into());
        }
        if verdict != "pass" {
            lines.extend(
                why.split(", ")
                    .filter(|part| !part.ends_with(" baud"))
                    .map(String::from),
            );
        }
        lines
    }

    /// The result line: `result;probe;uart;<module>;<rate>;<verdict>;<reason>`.
    pub fn result_line(&self) -> String {
        let (verdict, why) = self.verdict();
        let rate = self.rate.map_or(String::new(), |rate| rate.to_string());
        format!(
            "result;probe;uart;{};{rate};{verdict};{why}",
            self.module().unwrap_or_default()
        )
    }

    /// What the probe proves of the checklist: checksum-valid bytes prove the part's TX on wire 5 (and its supply and
    /// ground); an answer to a poll proves its RX on wire 4.
    pub fn proofs(&self) -> Vec<(u8, Result<String, String>)> {
        if self.rate.is_none() {
            return Vec::new();
        }
        // crossed, wire 4 carries its TX and wire 5 its RX: the evidence says so on the screen's short column
        let ((talking, talk), (hearing, hear)) = if self.crossed {
            ((4, "is tx"), (5, "is rx"))
        } else {
            ((5, "frames"), (4, "polls"))
        };
        let mut proofs = vec![
            (2, Ok("talks".to_string())),
            (3, Ok("talks".to_string())),
            (talking, Ok(talk.to_string())),
        ];
        if self.answered() {
            proofs.push((hearing, Ok(hear.to_string())));
        }
        proofs
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A listen over `bytes`.
    fn heard(bytes: &[u8]) -> Heard {
        let mut listener = Listener::new();
        listener.push(bytes);
        listener.finish()
    }

    /// An ATGM336H's power-on NMEA: RMC and GGA from GN, its antenna text.
    fn atgm_traffic() -> Vec<u8> {
        let mut bytes = Vec::new();
        for body in [
            "GNRMC,,V,,,,,,,,,,N",
            "GNGGA,,,,,,0,00,25.5,,,,,,",
            "GPTXT,01,01,01,ANTENNA OPEN",
        ] {
            bytes.extend(gnss::nmea(body));
        }
        bytes
    }

    #[test]
    fn a_listen_counts_valid_sentences_and_frames_and_keeps_the_texts() {
        let mut bytes = b"\xff\x00noise\r\n".to_vec();
        bytes.extend(atgm_traffic());
        // NEGATIVE: a sentence whose checksum fails is not counted
        bytes.extend(b"$GNRMC,,V,,,,,,,,,,N*00\r\n");
        bytes.extend(ubx::frame(ubx::NAVIGATION_CLASS, ubx::PVT, &[0; 92]));
        let heard = heard(&bytes);
        assert_eq!((heard.sentences, heard.frames), (3, 1));
        assert_eq!(heard.talkers, ["GN", "GP"]);
        assert_eq!(heard.texts, ["ANTENNA OPEN"]);
        assert!(heard.valid());
        // NEGATIVE: noise alone is nothing valid
        assert!(!self::heard(b"\x55\xaa$GPRMC no star\r\n").valid());
    }

    #[test]
    fn an_atgm_is_named_by_its_casic_answer_and_its_antenna_text() {
        let mut answer = Vec::new();
        answer.extend(gnss::nmea("GPTXT,01,01,02,SW=URANUS5,V5.3.0.0"));
        answer.extend(gnss::nmea("GPTXT,01,01,02,HW=ATGM336H,0001010379462"));
        let report = UartReport {
            rate: Some(9600),
            listened: heard(&atgm_traffic()),
            polled: heard(&answer),
            crossed: false,
        };
        assert_eq!(report.module().as_deref(), Some("atgm336h"));
        assert_eq!(report.verdict(), ("pass", "9600 baud, antenna open".to_string()));
        assert_eq!(
            report.lines(),
            [
                "pass",
                "9600 baud",
                "nmea 3 ubx 0",
                "talkers GN GP",
                "atgm336h",
                "URANUS5,V5.3.0.0",
                "antenna open"
            ]
        );
        assert_eq!(
            report.result_line(),
            "result;probe;uart;atgm336h;9600;pass;9600 baud, antenna open"
        );
        assert_eq!(report.proofs().len(), 4);
        assert!(report.lines().iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    /// A MON-VER payload: `software`, `hardware`, then `extensions`.
    fn version(software: &str, hardware: &str, extensions: &[&str]) -> Vec<u8> {
        let field = |text: &str, width: usize| {
            let mut bytes = text.as_bytes().to_vec();
            bytes.resize(width, 0);
            bytes
        };
        let mut payload = field(software, 30);
        payload.extend(field(hardware, 10));
        for extension in extensions {
            payload.extend(field(extension, 30));
        }
        payload
    }

    /// A MON-HW payload with the antenna state and the flags byte.
    fn hardware(antenna: u8, flags: u8) -> Vec<u8> {
        let mut payload = vec![0_u8; 60];
        payload[20] = antenna;
        payload[22] = flags;
        payload
    }

    #[test]
    fn a_u_blox_is_named_by_mon_ver_and_a_safe_boot_rejected() {
        let mut answer = ubx::frame(
            ubx::MONITOR_CLASS,
            ubx::VERSION,
            &version(
                "ROM CORE 3.01 (107888)",
                "00080000",
                &["PROTVER=18.00", "MOD=NEO-M8N-0"],
            ),
        );
        answer.extend(ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &hardware(2, 0)));
        let report = UartReport {
            rate: Some(38_400),
            listened: heard(&ubx::frame(ubx::NAVIGATION_CLASS, ubx::PVT, &[0; 92])),
            polled: heard(&answer),
            crossed: false,
        };
        assert_eq!(report.module().as_deref(), Some("neo-m8n-0"));
        assert_eq!(report.verdict(), ("pass", "38400 baud, antenna ok".to_string()));
        // a NEO-6M has no MOD=: its hardware generation names it
        let six = UartReport {
            polled: heard(&ubx::frame(
                ubx::MONITOR_CLASS,
                ubx::VERSION,
                &version("7.03 (45969)", "00040007", &[]),
            )),
            ..report.clone()
        };
        assert_eq!(six.module().as_deref(), Some("neo-6m"));
        // NEGATIVE: safe boot (MON-HW flags bit 1) rejects whatever it sends
        let mut safe = ubx::frame(
            ubx::MONITOR_CLASS,
            ubx::VERSION,
            &version("ROM CORE 3.01", "00080000", &[]),
        );
        safe.extend(ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &hardware(1, 0b10)));
        let safe = UartReport {
            polled: heard(&safe),
            ..report
        };
        assert_eq!(safe.verdict().0, "reject");
    }

    #[test]
    fn silence_a_mute_module_and_a_deaf_one_are_told_apart() {
        // NEGATIVE: nothing at any rate, nothing to the poll
        let silent = UartReport::default();
        assert_eq!(silent.verdict(), ("none", "silent at every rate".to_string()));
        assert!(silent.proofs().is_empty());
        assert_eq!(silent.result_line(), "result;probe;uart;;;none;silent at every rate");
        // the operator's NEO-6M: both polls answered at 9600, no safe-boot flag, nothing else sent: its output off
        let mut quiet = ubx::frame(
            ubx::MONITOR_CLASS,
            ubx::VERSION,
            &version("7.03 (45969)", "00040007", &[]),
        );
        quiet.extend(ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &hardware(2, 0)));
        let quiet = UartReport {
            polled: heard(&quiet),
            ..UartReport::default()
        };
        assert_eq!(quiet.module().as_deref(), Some("neo-6m"));
        assert_eq!(quiet.verdict().0, "marginal");
        assert_eq!(
            quiet.lines(),
            [
                "marginal",
                "neo-6m",
                "7.03 (45969)",
                "antenna ok",
                "answers at 9600",
                "sends nothing",
                "its output off?"
            ]
        );
        // NEGATIVE: an answer to the 9600 MON-VER from a module that sends nothing: a safe-boot suspect
        let mute = UartReport {
            polled: heard(&ubx::frame(
                ubx::MONITOR_CLASS,
                ubx::VERSION,
                &version("ROM CORE 3.01", "00080000", &[]),
            )),
            ..UartReport::default()
        };
        assert_eq!(mute.verdict().0, "reject");
        assert!(
            mute.lines().iter().all(|line| line.len() <= crate::screen::COLUMNS),
            "{:?}",
            mute.lines()
        );
        // NEGATIVE: traffic, but no poll answered: its RX (our wire 4) unproven
        let deaf = UartReport {
            rate: Some(9600),
            listened: heard(&atgm_traffic()),
            polled: Heard::default(),
            crossed: false,
        };
        assert_eq!(deaf.verdict().0, "marginal");
        assert!(!deaf.proofs().iter().any(|(wire, _)| *wire == 4));
        assert!(deaf.lines().iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn a_module_heard_only_with_rx_and_tx_swapped_is_used_as_wired() {
        // the operator's ATGM336H, its TX on wire 4: heard and named with proper's RX on wire 4. MEASURED: it answered
        // PCAS06,1 (the hardware) and not PCAS06,0; that answer alone proves it hears proper
        let crossed = UartReport {
            rate: Some(9600),
            listened: heard(&atgm_traffic()),
            polled: heard(&gnss::nmea("GPTXT,01,01,02,HW=ATGM336H,0005103556568")),
            crossed: true,
        };
        assert_eq!(crossed.module().as_deref(), Some("atgm336h"));
        // the usual slip (whose TX?): no replug asked, the crossing told
        assert_eq!(
            crossed.verdict(),
            ("pass", "9600 baud, tx/rx crossed, used as is, antenna open".to_string())
        );
        assert!(crossed.lines().contains(&"tx/rx crossed, used as is".to_string()));
        assert_eq!(
            crossed.proofs()[2..],
            [(4, Ok("is tx".to_string())), (5, Ok("is rx".to_string()))]
        );
        assert!(crossed.lines().iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }
}
