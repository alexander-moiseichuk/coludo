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

use gnss::Gnss;
use gnss::drivers::{atgm336h, neo6mv2, neom8n};
use gnss::ubx::{self, Frames, Hardware, Version};

use crate::field::Field;
use crate::validate::{Validation, Verdict};

/// The rates the probe listens at, the likeliest first: the u-blox and ATGM power-on 9600, the NEO-M8N's raised
/// 38400, then the rest.
pub const RATES: [u32; 8] = [9600, 38_400, 115_200, 4800, 19_200, 57_600, 230_400, 460_800];

/// How long the probe listens at each rate, ms: past a u-blox's ~1 s deafness and a 1 Hz module's every sentence.
pub const LISTEN_MS: u32 = 1200;

/// An NMEA line longer than this is noise.
const LINE_BYTES: usize = 128;

/// The TXT texts kept.
const TEXTS: usize = 8;

/// The fleet's fix rate, Hz (TMS-8's gnss entry, `hz`): validate sets the module up at it.
pub const FLEET_HZ: i32 = 5;

/// How long validate reads the module after its setup, ms.
pub const VALIDATE_MS: u32 = 5000;

/// RMC must come at no less than this share of [`FLEET_HZ`], percent.
const RATE_SHARE: u32 = 80;

/// UBX-CFG-NAV5: the navigation settings, the dynamic model among them.
const NAVIGATION_MESSAGE: u8 = 0x24;

/// The dynamic model the fleet sets (gnss::drivers): airborne below 4 g.
const AIRBORNE: u8 = 8;

/// UBX-SEC, the security class; UBX-SEC-UNIQID, the chip's unique id (5 bytes after a version and 3 reserved).
const SECURITY_CLASS: u8 = 0x27;
const UNIQUE_ID: u8 = 0x03;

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
    /// The messages by kind (NMEA `RMC`, `GGA`; UBX `PVT`, `SAT`), in the order each first came.
    pub kinds: Vec<(String, u32)>,
    /// The UBX ACK and NAK answers.
    pub answers: Vec<ubx::Answer>,
    /// A CFG-NAV5's dynamic model (a u-blox's answer to [`navigation_poll`]).
    pub model: Option<u8>,
    /// Fixes the flight engine took (`gnss::Gnss`: an RMC with a valid fix), with an engine.
    pub fixes: u32,
    /// The engine's fix quality at the end (0 none, 1 GPS, 2 DGPS).
    pub quality: i32,
    /// The engine's satellites used at the end.
    pub satellites: i32,
    /// A u-blox chip's unique id (UBX-SEC-UNIQID), hex: tells one module from another of the same firmware.
    pub unique_id: Option<String>,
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

    /// The solutions so far: RMC sentences and NAV-PVT frames.
    pub fn solutions(&self) -> u32 {
        self.count("RMC") + self.count("PVT")
    }

    /// One more message of `kind` (an NMEA sentence's `RMC`, a UBX `PVT`).
    fn tally(&mut self, kind: &str) {
        match self.kinds.iter_mut().find(|(known, _)| known == kind) {
            Some((_, count)) => *count += 1,
            None => self.kinds.push((kind.to_string(), 1)),
        }
    }

    /// How many messages of `kind` came.
    pub fn count(&self, kind: &str) -> u32 {
        self.kinds
            .iter()
            .find(|(known, _)| known == kind)
            .map_or(0, |(_, count)| *count)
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
    /// The flight engine every sentence goes through, when validate reads.
    engine: Option<Gnss>,
    /// The field page every sentence and frame goes to as well, on the sky view.
    field: Option<Field>,
    /// The time of the bytes being pushed, us (the engine's clock).
    now_us: u64,
}

impl Listener {
    /// Nothing heard yet.
    pub fn new() -> Listener {
        Listener::default()
    }

    /// Nothing heard yet, every sentence to come fed to the flight engine as well.
    pub fn with_engine() -> Listener {
        Listener {
            engine: Some(Gnss::new()),
            ..Listener::default()
        }
    }

    /// Nothing heard yet, every sentence and frame to come fed to the flight engine and the field page (started at
    /// `now_us`).
    pub fn for_field(now_us: u64) -> Listener {
        Listener {
            engine: Some(Gnss::new()),
            field: Some(Field::new(now_us)),
            ..Listener::default()
        }
    }

    /// The field page, when this listener feeds one.
    pub fn field(&self) -> Option<&Field> {
        self.field.as_ref()
    }

    /// More bytes, received at `now_us` (the engine's clock).
    pub fn push_at(&mut self, bytes: &[u8], now_us: u64) {
        self.now_us = now_us;
        self.push(bytes);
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
                // every UBX message by kind: NAV-PVT and NAV-SAT by name, the rest by class and id
                let kind = match (message.class, message.id) {
                    (ubx::NAVIGATION_CLASS, ubx::PVT) => "PVT".to_string(),
                    (ubx::NAVIGATION_CLASS, ubx::SAT) => "SAT".to_string(),
                    (class, id) => format!("{class:02x}-{id:02x}"),
                };
                self.heard.tally(&kind);
                if let Some(field) = self.field.as_mut() {
                    field.message(&message, self.now_us);
                }
                if let Some(engine) = self.engine.as_mut() {
                    let (update, _) = engine.message(&message, self.now_us);
                    self.heard.fixes += u32::from(update.position.is_some());
                    self.heard.quality = engine.fix_quality();
                    self.heard.satellites = engine.satellites();
                }
                match (message.class, message.id) {
                    (ubx::MONITOR_CLASS, ubx::VERSION) => self.heard.version = Version::decode(&message.payload),
                    (ubx::MONITOR_CLASS, ubx::HARDWARE) => self.heard.hardware = Hardware::decode(&message.payload),
                    (ubx::ACKNOWLEDGEMENT_CLASS, id) => {
                        self.heard.answers.extend(ubx::Answer::decode(id, &message.payload));
                    }
                    (ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE) => {
                        self.heard.model = message.payload.get(2).copied()
                    }
                    (SECURITY_CLASS, UNIQUE_ID) => {
                        self.heard.unique_id = message
                            .payload
                            .get(4..9)
                            .map(|id| id.iter().map(|byte| format!("{byte:02x}")).collect());
                    }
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
        self.heard.tally(sentence.get(3..6).unwrap_or_default());
        if let Some(field) = self.field.as_mut() {
            field.sentence(sentence, self.now_us);
        }
        if let Some(engine) = self.engine.as_mut() {
            let update = engine.line(sentence.as_bytes(), self.now_us);
            self.heard.fixes += u32::from(update.position.is_some());
            self.heard.quality = engine.fix_quality();
            self.heard.satellites = engine.satellites();
        }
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

    /// What was heard so far.
    pub fn heard(&self) -> &Heard {
        &self.heard
    }

    /// The flight engine, when this listener feeds one.
    pub fn engine(&self) -> Option<&Gnss> {
        self.engine.as_ref()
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
        ubx::frame(SECURITY_CLASS, UNIQUE_ID, &[]),
        gnss::nmea("PCAS06,0"),
        gnss::nmea("PCAS06,1"),
    ]
}

/// A module's flight setup at [`FLEET_HZ`], as its flight driver sends it (`gnss::drivers`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Setup {
    /// The port frame sent first at the rate the module talks at, and the rate it moves the port to: a NEO-M8N's
    /// CFG-PRT (38400, UBX out), as the flight bring-up raises it. None to stay.
    pub port: Option<(Vec<u8>, u32)>,
    /// The frames, in order.
    pub frames: Vec<Vec<u8>>,
    /// The gap between them, ms.
    pub gap_ms: u32,
}

impl Setup {
    /// Whether the module delivers UBX after it (NAV-PVT, not RMC).
    fn binary(&self) -> bool {
        self.port.is_some()
    }
}

/// The flight setup of the module named `module`; None for one validate has no setup for.
pub fn flight_setup(module: &str) -> Option<Setup> {
    let stay = |frames: Vec<Vec<u8>>, gap_ms| Setup {
        port: None,
        frames,
        gap_ms,
    };
    match module {
        "neo-6m" => Some(stay(neo6mv2::commands(FLEET_HZ).to_vec(), neo6mv2::SEND_GAP_MS)),
        "atgm336h" => Some(stay(atgm336h::commands(FLEET_HZ).to_vec(), atgm336h::SEND_GAP_MS)),
        _ if module.starts_with("neo-m8") || module == "u-blox m8" => Some(Setup {
            port: Some((neom8n::port(neom8n::BAUD), neom8n::BAUD)),
            frames: neom8n::commands(FLEET_HZ).to_vec(),
            gap_ms: neom8n::SEND_GAP_MS,
        }),
        _ => None,
    }
}

/// The sky every second for the field page, as frames for `module` (the fleet's setup sends it every 10 s; RAM only,
/// never saved): a NEO-6M's GSV and GSA every 5th fix, an ATGM's GSA, GSV and antenna text every 10th (2 s: 9600 baud
/// holds no more beside its 5 Hz RMC), a NEO-M8N's NAV-SAT every 5th solution. None for another module.
pub fn field_sky(module: &str) -> Vec<Vec<u8>> {
    let every = FLEET_HZ;
    match module {
        "neo-6m" => ["GSV", "GSA"]
            .iter()
            .map(|message| gnss::nmea(&format!("PUBX,40,{message},0,{every},0,0,0,0")))
            .collect(),
        "atgm336h" => {
            let slow = 2 * every;
            vec![gnss::nmea(&format!(
                "PCAS03,{every},0,{slow},{slow},1,0,0,{slow},0,0,,,0,0"
            ))]
        }
        _ if module.starts_with("neo-m8") || module == "u-blox m8" => vec![ubx::frame(
            ubx::CONFIGURATION_CLASS,
            0x01,
            &[ubx::NAVIGATION_CLASS, ubx::SAT, every as u8],
        )],
        _ => Vec::new(),
    }
}

/// The MON-HW poll: a u-blox's antenna status and power, AGC, noise and jamming indicator, for the field page.
pub fn hardware_poll() -> Vec<u8> {
    ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &[])
}

/// The CFG-NAV5 poll: a u-blox's dynamic model read back (never a save: validate leaves the module's flash alone).
pub fn navigation_poll() -> Vec<u8> {
    ubx::frame(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE, &[])
}

/// The ids of the UBX configuration frames among `frames` (each owes an ACK).
fn configuration_frames(frames: &[Vec<u8>]) -> Vec<u8> {
    frames
        .iter()
        .filter(|frame| frame.starts_with(&ubx::SYNC) && frame.get(2) == Some(&ubx::CONFIGURATION_CLASS))
        .filter_map(|frame| frame.get(3).copied())
        .collect()
}

/// validate's verdict on a GNSS module (doc/specs/proper.md "validate"): `probe` the probe's report, `setup` the
/// setup sent, `answered` what came back to it (and to the NAV5 poll on a u-blox), `read` [`VALIDATE_MS`] of its
/// output through the flight engine. Reject: a safe boot, a configuration refused (a NAK, a CASIC `inv format`), a
/// u-blox's dynamic model not airborne, no solution at all (RMC, or a NEO-M8N's NAV-PVT). Marginal: an ACK missing,
/// the model not read back, solutions under [`RATE_SHARE`] % of [`FLEET_HZ`], no GGA (NMEA). A fix is not asked
/// for (indoors).
pub fn validation(module: &str, probe: &UartReport, setup: &Setup, answered: &Heard, read: &Heard) -> Validation {
    let mut rejects = Vec::new();
    let mut marginals = Vec::new();
    let rate = setup
        .port
        .as_ref()
        .map_or(probe.rate.unwrap_or_default(), |(_, baud)| *baud);
    let mut lines = vec![format!("{module} {rate} baud")];
    if probe.polled.hardware.is_some_and(|hardware| hardware.safe_boot) {
        rejects.push("safe boot".to_string());
    }
    if probe.polled.version.is_some() {
        let owed = configuration_frames(&setup.frames);
        // each owed frame takes its own ACK (two CFG-MSG frames owe two)
        let mut acks = answered.answers.clone();
        let acknowledged = owed
            .iter()
            .filter(|id| {
                let ack = ubx::Answer::Acknowledged(ubx::CONFIGURATION_CLASS, **id);
                acks.iter()
                    .position(|answer| *answer == ack)
                    .map(|at| acks.remove(at))
                    .is_some()
            })
            .count();
        for answer in &answered.answers {
            if let ubx::Answer::Refused(ubx::CONFIGURATION_CLASS, id) = answer {
                rejects.push(format!("refused {}", ubx::configuration_name(*id).to_lowercase()));
            }
        }
        lines.push(format!("setup acked {acknowledged} of {}", owed.len()));
        if acknowledged < owed.len() {
            marginals.push(format!("acked {acknowledged} of {}", owed.len()));
        }
        match answered.model {
            Some(AIRBORNE) => lines.push("nav5 airborne <4g".into()),
            Some(model) => rejects.push(format!("nav5 model {model}")),
            None => marginals.push("nav5 not read back".into()),
        }
    } else if answered
        .texts
        .iter()
        .any(|text| text.starts_with("PCAS") && text.ends_with("inv format"))
    {
        rejects.push("pcas refused".into());
    } else {
        lines.push("setup taken".into());
    }
    let seconds = VALIDATE_MS / 1000;
    let wanted = FLEET_HZ as u32 * seconds;
    // the solutions: a NEO-M8N's NAV-PVT after its UBX setup, else RMC
    let (solution, solutions, beside, besides) = if setup.binary() {
        ("pvt", read.count("PVT"), "sat", read.count("SAT"))
    } else {
        ("rmc", read.count("RMC"), "gga", read.count("GGA"))
    };
    lines.push(format!("{solution} {solutions} {beside} {besides} in {seconds} s"));
    if solutions == 0 {
        rejects.push(format!("no {solution}"));
    } else if solutions * 100 < wanted * RATE_SHARE {
        marginals.push(format!("{solution} {solutions} < {FLEET_HZ} Hz"));
    }
    if !setup.binary() && besides == 0 {
        marginals.push("no gga".into());
    }
    lines.push(if read.quality > 0 {
        format!("fix {}, sats {}, {} fixes", read.quality, read.satellites, read.fixes)
    } else {
        format!("no fix, sats {}", read.satellites)
    });
    let verdict = if !rejects.is_empty() {
        Verdict::Reject
    } else if !marginals.is_empty() {
        Verdict::Marginal
    } else {
        Verdict::Pass
    };
    let reasons: Vec<String> = rejects.into_iter().chain(marginals).collect();
    let mut page = vec![verdict.word().to_string()];
    page.extend(reasons.iter().cloned());
    page.extend(lines);
    Validation {
        verdict,
        detail: format!(
            "{solution} {solutions} {beside} {besides} in {seconds} s; {}",
            if read.quality > 0 { "fix" } else { "no fix" }
        ),
        reasons,
        lines: page,
    }
}

/// The polls sent at 9600 to a module silent at every rate: MON-VER (does it hear proper at all) and MON-HW (its
/// safe-boot flag tells a module in safe boot from one whose output was turned off).
pub fn silent_polls() -> Vec<Vec<u8>> {
    vec![
        ubx::frame(ubx::MONITOR_CLASS, ubx::VERSION, &[]),
        ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &[]),
        ubx::frame(SECURITY_CLASS, UNIQUE_ID, &[]),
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
        if let Some(id) = &self.polled.unique_id {
            lines.push(format!("id {id}"));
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

    /// A NEO-6M as the probe found it: 9600, MON-VER with its hardware generation, MON-HW antenna ok.
    fn neo6_probe() -> UartReport {
        let mut answer = ubx::frame(
            ubx::MONITOR_CLASS,
            ubx::VERSION,
            &version("7.03 (45969)", "00040007", &[]),
        );
        answer.extend(ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &hardware(2, 0)));
        UartReport {
            rate: Some(9600),
            listened: heard(&atgm_traffic()),
            polled: heard(&answer),
            crossed: false,
        }
    }

    /// The answers to a NEO-6M's setup: an ACK (or a NAK) for CFG-RATE and CFG-NAV5, then the NAV5 read back.
    fn neo6_answers(nav5: ubx::Answer, model: u8) -> Heard {
        let answer = |answer: ubx::Answer| {
            let (id, class, message) = match answer {
                ubx::Answer::Acknowledged(class, message) => (ubx::ACK, class, message),
                ubx::Answer::Refused(class, message) => (ubx::NAK, class, message),
            };
            ubx::frame(ubx::ACKNOWLEDGEMENT_CLASS, id, &[class, message])
        };
        let mut bytes = answer(ubx::Answer::Acknowledged(ubx::CONFIGURATION_CLASS, 0x08));
        bytes.extend(answer(nav5));
        let mut payload = vec![0_u8; 36];
        payload[2] = model;
        bytes.extend(ubx::frame(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE, &payload));
        heard(&bytes)
    }

    /// `seconds` of a module's output at the fleet's 5 Hz with GGA at 1 Hz, no fix, read through the engine.
    fn output(rmc_per_second: u32, seconds: u64) -> Heard {
        let mut listener = Listener::with_engine();
        for second in 0..seconds {
            let now_us = second * 1_000_000;
            for _ in 0..rmc_per_second {
                listener.push_at(&gnss::nmea("GPRMC,,V,,,,,,,,,,N"), now_us);
            }
            listener.push_at(&gnss::nmea("GPGGA,,,,,,0,00,99.99,,,,,,"), now_us);
        }
        listener.finish()
    }

    #[test]
    fn a_neo_6m_validates_on_its_flight_setup_and_the_engine_reads_its_output() {
        let setup = flight_setup("neo-6m").unwrap();
        // the setup owes two ACKs: CFG-RATE and CFG-NAV5 (the PUBX selections have none)
        assert_eq!(configuration_frames(&setup.frames), [0x08, NAVIGATION_MESSAGE]);
        let answered = neo6_answers(
            ubx::Answer::Acknowledged(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE),
            8,
        );
        let read = output(5, 5);
        assert_eq!((read.count("RMC"), read.count("GGA"), read.quality), (25, 5, 0));
        let validated = validation("neo-6m", &neo6_probe(), &setup, &answered, &read);
        assert_eq!(validated.verdict, Verdict::Pass, "{:?}", validated.lines);
        assert_eq!(
            validated.lines,
            [
                "pass",
                "neo-6m 9600 baud",
                "setup acked 2 of 2",
                "nav5 airborne <4g",
                "rmc 25 gga 5 in 5 s",
                "no fix, sats 0"
            ]
        );
        assert!(validated.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn a_refused_setup_a_wrong_model_and_a_slow_or_silent_output_are_named() {
        let setup = flight_setup("neo-6m").unwrap();
        // NEGATIVE: NAV5 refused, and the model left at portable (0)
        let refused = neo6_answers(ubx::Answer::Refused(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE), 0);
        let validated = validation("neo-6m", &neo6_probe(), &setup, &refused, &output(5, 5));
        assert_eq!(validated.verdict, Verdict::Reject);
        assert_eq!(validated.reasons, ["refused cfg-nav5", "nav5 model 0", "acked 1 of 2"]);
        // NEGATIVE: the rate did not take (1 Hz), and a module that sends nothing
        let ok = neo6_answers(
            ubx::Answer::Acknowledged(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE),
            8,
        );
        let slow = validation("neo-6m", &neo6_probe(), &setup, &ok, &output(1, 5));
        assert_eq!(
            (slow.verdict, slow.reasons.clone()),
            (Verdict::Marginal, vec!["rmc 5 < 5 Hz".to_string()])
        );
        let silent = validation("neo-6m", &neo6_probe(), &setup, &ok, &Heard::default());
        assert_eq!(silent.verdict, Verdict::Reject);
        assert_eq!(silent.reasons, ["no rmc", "no gga"]);
        // an ATGM336H: no ACKs, a PCAS it refuses is named
        let atgm = UartReport {
            polled: heard(&gnss::nmea("GPTXT,01,01,02,HW=ATGM336H,0005103556568")),
            ..neo6_probe()
        };
        let atgm_setup = flight_setup("atgm336h").unwrap();
        let taken = validation("atgm336h", &atgm, &atgm_setup, &Heard::default(), &output(5, 5));
        assert_eq!(taken.verdict, Verdict::Pass);
        assert!(taken.lines.contains(&"setup taken".to_string()));
        let refusal = heard(&gnss::nmea("GPTXT,01,01,01,PCAS inv format"));
        let refused = validation("atgm336h", &atgm, &atgm_setup, &refusal, &output(5, 5));
        assert_eq!(refused.reasons, ["pcas refused"]);
        // NEGATIVE: no setup for a module validate does not know
        assert!(flight_setup("u-blox").is_none());
    }

    #[test]
    fn a_neo_m8n_is_raised_to_38400_and_ubx_and_counted_by_its_nav_pvt() {
        let setup = flight_setup("neo-m8n-0").unwrap();
        let (port, baud) = setup.port.clone().unwrap();
        assert_eq!((baud, port[3]), (38_400, 0x00), "CFG-PRT to 38400");
        // the rate, the model and two CFG-MSG: four ACKs owed, the two CFG-MSG each its own
        assert_eq!(
            configuration_frames(&setup.frames),
            [0x08, NAVIGATION_MESSAGE, 0x01, 0x01]
        );
        let answer = |id| ubx::frame(ubx::ACKNOWLEDGEMENT_CLASS, ubx::ACK, &[ubx::CONFIGURATION_CLASS, id]);
        let mut bytes = [0x08, NAVIGATION_MESSAGE, 0x01]
            .iter()
            .flat_map(|id| answer(*id))
            .collect::<Vec<u8>>();
        let mut payload = vec![0_u8; 36];
        payload[2] = AIRBORNE;
        bytes.extend(ubx::frame(ubx::CONFIGURATION_CLASS, NAVIGATION_MESSAGE, &payload));
        let one_msg_ack = heard(&bytes);
        // 5 s of NAV-PVT at 5 Hz through the engine, no fix
        let mut listener = Listener::with_engine();
        for index in 0..25_u64 {
            listener.push_at(&ubx::frame(ubx::NAVIGATION_CLASS, ubx::PVT, &[0; 92]), index * 200_000);
        }
        let read = listener.finish();
        assert_eq!(read.count("PVT"), 25);
        let mut answer_probe = ubx::frame(
            ubx::MONITOR_CLASS,
            ubx::VERSION,
            &version("ROM CORE 3.01 (107888)", "00080000", &["MOD=NEO-M8N-0"]),
        );
        answer_probe.extend(ubx::frame(ubx::MONITOR_CLASS, ubx::HARDWARE, &hardware(2, 0)));
        let probe = UartReport {
            rate: Some(9600),
            listened: heard(&atgm_traffic()),
            polled: heard(&answer_probe),
            crossed: false,
        };
        // NEGATIVE: one CFG-MSG ACK for two owed: marginal
        let validated = validation("neo-m8n-0", &probe, &setup, &one_msg_ack, &read);
        assert_eq!(validated.reasons, ["acked 3 of 4"]);
        assert!(validated.lines.contains(&"neo-m8n-0 38400 baud".to_string()));
        assert!(validated.lines.contains(&"pvt 25 sat 0 in 5 s".to_string()));
        let mut both = bytes.clone();
        both.extend(answer(0x01));
        let validated = validation("neo-m8n-0", &probe, &setup, &heard(&both), &read);
        assert_eq!(validated.verdict, Verdict::Pass, "{:?}", validated.lines);
    }

    #[test]
    fn the_field_sky_comes_every_second_on_each_module_and_never_for_an_unknown_one() {
        let six = field_sky("neo-6m");
        assert_eq!(six.len(), 2);
        assert!(six[0].starts_with(b"$PUBX,40,GSV,0,5,"));
        assert!(field_sky("atgm336h")[0].starts_with(b"$PCAS03,5,0,10,10,1,0,0,10,"));
        let m8 = field_sky("neo-m8n-0");
        assert_eq!(
            &m8[0][2..9],
            &[ubx::CONFIGURATION_CLASS, 0x01, 3, 0, ubx::NAVIGATION_CLASS, ubx::SAT, 5]
        );
        // NEGATIVE: nothing for a module with no setup here
        assert!(field_sky("u-blox").is_empty());
    }

    #[test]
    fn a_u_blox_chip_s_unique_id_is_read() {
        // UBX-SEC-UNIQID: version 1, three reserved, the five id bytes
        let answer = ubx::frame(SECURITY_CLASS, UNIQUE_ID, &[1, 0, 0, 0, 0x12, 0x34, 0x56, 0x78, 0x9a]);
        assert_eq!(heard(&answer).unique_id.as_deref(), Some("123456789a"));
        // NEGATIVE: a short payload carries none
        assert_eq!(
            heard(&ubx::frame(SECURITY_CLASS, UNIQUE_ID, &[1, 0, 0])).unique_id,
            None
        );
    }
}
