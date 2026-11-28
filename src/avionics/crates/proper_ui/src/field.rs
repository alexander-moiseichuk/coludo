//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The GNSS field page and its log row (doc/specs/proper.md "UART (GNSS)", the sky view): what a module tells of its
//! fix, its signals and its antenna, for a test under open sky with proper on its battery. The flight engine
//! (`gnss::Gnss`) keeps what the flight records (the fix, the four strongest C/N0); this keeps the rest the module
//! sends: every satellite with its C/N0 and whether the solution uses it (GSV and GSA, or UBX NAV-SAT), the DOPs, a
//! u-blox's accuracy estimates (NAV-PVT) and its front end (MON-HW: the antenna power, the AGC, the noise, the
//! jamming indicator). Positions are never shown or logged.

use gnss::ubx::{self, Hardware, Pvt};

/// The bars' full scale, dB-Hz: a strong satellite under open sky (>= ~40 fixed in under a minute on the 2026-10-04
/// bench).
pub const CN0_FULL: u32 = 50;

/// A used satellite's bar, columns; an unused one's is [`THIN`]; then [`GAP`].
const WIDE: usize = 4;
const THIN: usize = 2;
const GAP: usize = 2;

/// The screen's width in columns: the bars past it are not drawn.
const COLUMNS: usize = 128;

/// The log's header row (`;`, as the device's CSVs).
pub const LOG_HEADER: &str = "seconds;utc;mode;used;in_view;hdop;pdop;vdop;h_acc_m;v_acc_m;cn0_top4;cn0_max;\
                              antenna;antenna_power;agc;noise;jam;rate_hz;altitude_m;speed_ms;ttff_s";

/// An accuracy estimate in mm as the screen shows it: `2.1 m`, or `>1 km` (a u-blox with no fix says 4295 km).
fn metres(millimetres: u32) -> String {
    if millimetres > 1_000_000 {
        ">1 km".into()
    } else {
        format!("{:.1} m", millimetres as f32 / 1000.0)
    }
}

/// One satellite in view.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Satellite {
    /// Its constellation: `gps`, `glo`, `gal`, `bds`, `qzss`, `sbas`.
    pub system: &'static str,
    /// Its PRN or SV id within it.
    pub id: u16,
    /// Its C/N0, dB-Hz (0: known, not heard).
    pub cn0: u32,
    /// The solution uses it.
    pub used: bool,
}

/// The constellation an NMEA talker names.
fn system_of_talker(talker: &str) -> &'static str {
    match talker {
        "GP" => "gps",
        "GL" => "glo",
        "GA" => "gal",
        "GB" | "BD" => "bds",
        "GQ" => "qzss",
        _ => "gnss",
    }
}

/// The constellation an NMEA 4.1 system id (GSA's last field) names.
fn system_of_id(id: &str) -> Option<&'static str> {
    match id {
        "1" => Some("gps"),
        "2" => Some("glo"),
        "3" => Some("gal"),
        "4" => Some("bds"),
        "5" => Some("qzss"),
        _ => None,
    }
}

/// The constellation a UBX `gnssId` names.
fn system_of_gnss(id: u8) -> &'static str {
    match id {
        0 => "gps",
        1 => "sbas",
        2 => "gal",
        3 => "bds",
        5 => "qzss",
        6 => "glo",
        _ => "gnss",
    }
}

/// What the field page knows of the module.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Field {
    /// When the page started, us: the time to first fix counts from it.
    started_us: u64,
    /// When the first fix came, us.
    first_fix_us: Option<u64>,
    /// The satellites in view: each constellation's last whole GSV group, or the last NAV-SAT.
    satellites: Vec<Satellite>,
    /// The GSV group being received: its talker's constellation, its part count, the satellites so far.
    group: Option<(&'static str, u32, Vec<Satellite>)>,
    /// Each constellation's satellites used, from its last GSA.
    used: Vec<(&'static str, Vec<u16>)>,
    /// The fix mode: 1 none, 2 2D, 3 3D (GSA's, or NAV-PVT's).
    mode: i32,
    /// The DOPs, GSA's (PDOP also NAV-PVT's).
    dops: [Option<f32>; 3],
    /// Satellites used, GGA's or NAV-PVT's.
    satellites_used: Option<u32>,
    /// A u-blox's accuracy estimates, horizontal and vertical, mm (NAV-PVT).
    accuracy_mm: Option<(u32, u32)>,
    /// The altitude above mean sea level, m.
    altitude_m: Option<f32>,
    /// The ground speed, m/s.
    speed_ms: Option<f32>,
    /// The antenna status a CASIC module's text names (`ok`, `open`, `short`).
    antenna: Option<String>,
    /// A u-blox's MON-HW.
    hardware: Option<Hardware>,
    /// The module's UTC time of day, `hh:mm:ss` (RMC's or GGA's, NAV-PVT's when valid): the log's clock beside the
    /// operator's notes.
    utc: Option<String>,
}

/// NMEA's `hhmmss.ss` as `hh:mm:ss`; None for an empty or short field.
fn clock(field: &str) -> Option<String> {
    let digits = field.get(..6)?;
    digits
        .bytes()
        .all(|byte| byte.is_ascii_digit())
        .then(|| format!("{}:{}:{}", &digits[..2], &digits[2..4], &digits[4..6]))
}

impl Field {
    /// Nothing known yet, the page started at `started_us`.
    pub fn new(started_us: u64) -> Field {
        Field {
            started_us,
            mode: 1,
            ..Field::default()
        }
    }

    /// The fix mode now (1 none, 2 2D, 3 3D).
    pub fn mode(&self) -> i32 {
        self.mode
    }

    /// A fix arrived at `now_us`: the first one is the time to first fix.
    fn fixed(&mut self, now_us: u64) {
        if self.mode >= 2 && self.first_fix_us.is_none() {
            self.first_fix_us = Some(now_us);
        }
    }

    /// One checksum-valid NMEA sentence, received at `now_us`.
    pub fn sentence(&mut self, sentence: &str, now_us: u64) {
        let body = sentence.split('*').next().unwrap_or_default();
        let fields: Vec<&str> = body.split(',').collect();
        let talker = fields[0].get(1..3).unwrap_or_default();
        let number = |index: usize| fields.get(index).and_then(|field| field.parse::<f32>().ok());
        let kind = fields[0].get(3..).unwrap_or_default();
        if matches!(kind, "RMC" | "GGA")
            && let Some(time) = fields.get(1).and_then(|field| clock(field))
        {
            self.utc = Some(time);
        }
        match kind {
            "GSV" if fields.len() > 3 => self.gsv(system_of_talker(talker), &fields),
            "GSA" if fields.len() > 17 => {
                let system = fields
                    .get(18)
                    .and_then(|id| system_of_id(id))
                    .unwrap_or_else(|| system_of_talker(talker));
                let prns = fields[3..15].iter().filter_map(|prn| prn.parse().ok()).collect();
                match self.used.iter_mut().find(|(known, _)| *known == system) {
                    Some((_, used)) => *used = prns,
                    None => self.used.push((system, prns)),
                }
                self.mode = self.used_mode(fields[2].parse().unwrap_or(1));
                self.dops = [number(16), number(15), number(17)];
                self.mark_used();
                self.fixed(now_us);
            }
            "GGA" if fields.len() > 9 => {
                self.satellites_used = fields[7].parse().ok();
                self.altitude_m = number(9);
                if fields[6].parse::<u32>().unwrap_or(0) > 0 && self.mode < 2 {
                    // a GGA fix with no GSA yet (the fleet's setup sends GSA only with the sky)
                    self.mode = 3;
                }
                self.fixed(now_us);
            }
            "RMC" if fields.len() > 7 => self.speed_ms = number(7).map(|knots| knots * 0.514_444),
            "TXT" if fields.len() > 4 => {
                if let Some(status) = fields[4].strip_prefix("ANTENNA ") {
                    self.antenna = Some(status.to_lowercase());
                }
            }
            _ => {}
        }
    }

    /// The fix mode across the constellations: a GSA's `mode`, kept when another constellation's is better.
    fn used_mode(&self, mode: i32) -> i32 {
        if self.used.len() > 1 { self.mode.max(mode) } else { mode }
    }

    /// One GSV part of `system`: a group's satellites collected, the group replacing the constellation's when whole.
    fn gsv(&mut self, system: &'static str, fields: &[&str]) {
        let (Ok(total), Ok(part)) = (fields[1].parse::<u32>(), fields[2].parse::<u32>()) else {
            return;
        };
        if part == 1 {
            self.group = Some((system, total, Vec::new()));
        }
        let Some((group_system, group_total, collected)) = self.group.as_mut() else {
            return;
        };
        if *group_system != system || *group_total != total {
            self.group = None;
            return;
        }
        // four blocks of PRN, elevation, azimuth, C/N0 (an NMEA 4.1 signal id may follow them)
        for block in fields[4..].as_chunks::<4>().0 {
            if let Ok(id) = block[0].parse() {
                collected.push(Satellite {
                    system,
                    id,
                    cn0: block[3].parse().unwrap_or(0),
                    used: false,
                });
            }
        }
        if part == total
            && let Some((system, _, group)) = self.group.take()
        {
            self.satellites.retain(|satellite| satellite.system != system);
            self.satellites.extend(group);
            self.mark_used();
        }
    }

    /// The satellites' used flags from the GSA lists.
    fn mark_used(&mut self) {
        for satellite in &mut self.satellites {
            satellite.used = self
                .used
                .iter()
                .any(|(system, ids)| *system == satellite.system && ids.contains(&satellite.id));
        }
    }

    /// One UBX message, received at `now_us`: NAV-PVT, NAV-SAT, MON-HW.
    pub fn message(&mut self, message: &ubx::Message, now_us: u64) {
        match (message.class, message.id) {
            (ubx::NAVIGATION_CLASS, ubx::PVT) => {
                // the time of day at bytes 8..11, valid when `valid` (byte 11) has validTime (bit 1)
                if let Some([hour, minute, second, valid]) = message
                    .payload
                    .get(8..12)
                    .map(|time| [time[0], time[1], time[2], time[3]])
                    && valid & 0x02 != 0
                {
                    self.utc = Some(format!("{hour:02}:{minute:02}:{second:02}"));
                }
                if let Some(pvt) = Pvt::decode(&message.payload) {
                    self.pvt(&pvt);
                    self.fixed(now_us);
                }
            }
            (ubx::NAVIGATION_CLASS, ubx::SAT) => self.sat(&message.payload),
            (ubx::MONITOR_CLASS, ubx::HARDWARE) => self.hardware = Hardware::decode(&message.payload),
            _ => {}
        }
    }

    /// A NAV-PVT: the mode, the satellites used, the accuracy, the altitude, the speed, the PDOP.
    fn pvt(&mut self, pvt: &Pvt) {
        self.mode = if pvt.fixed() { pvt.mode() } else { 1 };
        self.satellites_used = Some(u32::from(pvt.satellites));
        self.accuracy_mm = Some((pvt.horizontal_accuracy_mm, pvt.vertical_accuracy_mm));
        self.altitude_m = Some(pvt.altitude_mm as f32 / 1000.0);
        self.speed_ms = Some(pvt.ground_speed_mm_s as f32 / 1000.0);
        self.dops[1] = Some(f32::from(pvt.position_dop_centi) / 100.0);
    }

    /// A NAV-SAT's satellites: each block's constellation, id, C/N0 and used flag (bit 3).
    fn sat(&mut self, payload: &[u8]) {
        let count = usize::from(payload.get(5).copied().unwrap_or(0));
        if payload.len() != 8 + count * 12 {
            return;
        }
        self.satellites = payload[8..]
            .as_chunks::<12>()
            .0
            .iter()
            .map(|block| Satellite {
                system: system_of_gnss(block[0]),
                id: u16::from(block[1]),
                cn0: u32::from(block[2]),
                used: block[8] & 0x08 != 0,
            })
            .collect();
    }

    /// The C/N0 of the satellites heard, strongest first.
    fn heard(&self) -> Vec<u32> {
        let mut heard: Vec<u32> = self
            .satellites
            .iter()
            .map(|satellite| satellite.cn0)
            .filter(|cn0| *cn0 > 0)
            .collect();
        heard.sort_unstable_by(|first, second| second.cmp(first));
        heard
    }

    /// The four strongest C/N0's mean (the pad yardstick: >= ~40 fixed fast, <= ~30 never cold) and the strongest.
    fn strongest(&self) -> Option<(u32, u32)> {
        let heard = self.heard();
        let top: Vec<u32> = heard.iter().take(4).copied().collect();
        (!top.is_empty()).then(|| (top.iter().sum::<u32>() / top.len() as u32, top[0]))
    }

    /// The time to first fix, or the time without one, s.
    fn seconds_to_fix(&self, now_us: u64) -> (bool, u64) {
        match self.first_fix_us {
            Some(fixed) => (true, fixed.saturating_sub(self.started_us) / 1_000_000),
            None => (false, now_us.saturating_sub(self.started_us) / 1_000_000),
        }
    }

    /// Each constellation's satellites used and in view, `gps 6/8`.
    fn systems(&self) -> Vec<String> {
        let mut systems: Vec<&'static str> = Vec::new();
        for satellite in &self.satellites {
            if !systems.contains(&satellite.system) {
                systems.push(satellite.system);
            }
        }
        systems
            .iter()
            .map(|system| {
                let in_system = self.satellites.iter().filter(|satellite| satellite.system == *system);
                let used = in_system.clone().filter(|satellite| satellite.used).count();
                format!("{system} {used}/{}", in_system.count())
            })
            .collect()
    }

    /// The antenna's status: MON-HW's, or the CASIC text's.
    fn antenna(&self) -> Option<String> {
        self.hardware
            .map(|hardware| hardware.antenna_name().to_string())
            .or_else(|| self.antenna.clone())
    }

    /// The page's lines at `now_us`, the module's solutions a second `per_second`.
    pub fn lines(&self, now_us: u64, per_second: u32) -> Vec<String> {
        let in_view = self.satellites.len();
        let used = self
            .satellites_used
            .unwrap_or_else(|| self.satellites.iter().filter(|satellite| satellite.used).count() as u32);
        let mut lines = vec![match self.mode {
            2 | 3 => format!("{}d fix, {used} of {in_view} used", self.mode),
            _ => format!("no fix, {in_view} in view"),
        }];
        let (fixed, seconds) = self.seconds_to_fix(now_us);
        let clock = format!("{}:{:02}", seconds / 60, seconds % 60);
        lines.push(if fixed {
            format!("ttff {clock}")
        } else {
            format!("no fix for {clock}")
        });
        // a module with no fix reports DOP 99.99, accuracy 4295 km and an altitude it never measured: shown with a fix
        let fixed_now = self.mode >= 2;
        let dop = |value: Option<f32>, name: &str| value.map(|value| format!("{name}{value:.1}"));
        let dops: Vec<String> = [dop(self.dops[0], "h"), dop(self.dops[1], "p"), dop(self.dops[2], "v")]
            .into_iter()
            .flatten()
            .collect();
        if fixed_now && !dops.is_empty() {
            lines.push(format!("dop {}", dops.join(" ")));
        }
        if let Some((horizontal, vertical)) = self.accuracy_mm.filter(|_| fixed_now) {
            lines.push(format!("acc h {} v {}", metres(horizontal), metres(vertical)));
        }
        lines.push(match self.strongest() {
            Some((mean, max)) => format!("cn0 top4 {mean}, max {max}"),
            None => "cn0 none heard".into(),
        });
        let systems = self.systems();
        for pair in systems.chunks(3) {
            lines.push(pair.join(" "));
        }
        match (self.antenna(), self.hardware) {
            (Some(antenna), Some(hardware)) => lines.push(format!(
                "antenna {antenna}, power {}",
                ["off", "on", "?"][usize::from(hardware.antenna_power.min(2))]
            )),
            (Some(antenna), None) => lines.push(format!("antenna {antenna}")),
            _ => {}
        }
        if let Some(hardware) = self.hardware {
            let mut front = format!("agc {} noise {}", hardware.agc_count, hardware.noise_per_ms);
            if let Some(jam) = hardware.jam_indicator {
                front.push_str(&format!(" jam {jam}"));
            }
            lines.push(front);
        }
        let mut navigation = format!("{per_second} Hz");
        if let Some(altitude) = self.altitude_m.filter(|_| fixed_now) {
            navigation.push_str(&format!(", alt {altitude:.0} m"));
        }
        lines.push(navigation);
        if let Some(speed) = self.speed_ms.filter(|_| fixed_now) {
            lines.push(format!("speed {speed:.1} m/s"));
        }
        lines
    }

    /// The bars: a satellite a bar, strongest first, its height its C/N0 in `full`ths of [`CN0_FULL`]; a used one
    /// wide, an unused one thin.
    pub fn bars(&self, full: i32) -> Vec<i32> {
        let mut satellites: Vec<&Satellite> = self.satellites.iter().filter(|satellite| satellite.cn0 > 0).collect();
        satellites.sort_by_key(|satellite| std::cmp::Reverse(satellite.cn0));
        let mut bars = Vec::with_capacity(COLUMNS);
        for satellite in satellites {
            let width = if satellite.used { WIDE } else { THIN };
            if bars.len() + width > COLUMNS {
                break;
            }
            let height = satellite.cn0.min(CN0_FULL) as i32 * full / CN0_FULL as i32;
            bars.extend(std::iter::repeat_n(height, width));
            bars.extend(std::iter::repeat_n(0, GAP.min(COLUMNS - bars.len())));
        }
        bars
    }

    /// The log row at `now_us` ([`LOG_HEADER`]'s columns, `;`; an unknown value empty).
    pub fn row(&self, now_us: u64, per_second: u32) -> String {
        let optional = |value: Option<String>| value.unwrap_or_default();
        let (fixed, seconds) = self.seconds_to_fix(now_us);
        let decimal = |value: Option<f32>| optional(value.map(|value| format!("{value:.2}")));
        let (mean, max) = self.strongest().unzip();
        let hardware = self.hardware;
        // as on the screen: no-fix DOPs, accuracies, altitude and speed are the module's placeholders, left empty
        let fixed_now = self.mode >= 2;
        let fix = |value: Option<f32>| decimal(value.filter(|_| fixed_now));
        [
            (now_us.saturating_sub(self.started_us) / 1_000_000).to_string(),
            optional(self.utc.clone()),
            self.mode.to_string(),
            optional(self.satellites_used.map(|used| used.to_string())),
            self.satellites.len().to_string(),
            fix(self.dops[0]),
            fix(self.dops[1]),
            fix(self.dops[2]),
            fix(self.accuracy_mm.map(|(horizontal, _)| horizontal as f32 / 1000.0)),
            fix(self.accuracy_mm.map(|(_, vertical)| vertical as f32 / 1000.0)),
            optional(mean.map(|mean| mean.to_string())),
            optional(max.map(|max| max.to_string())),
            optional(self.antenna()),
            optional(hardware.map(|hardware| hardware.antenna_power.to_string())),
            optional(hardware.map(|hardware| hardware.agc_count.to_string())),
            optional(hardware.map(|hardware| hardware.noise_per_ms.to_string())),
            optional(
                hardware
                    .and_then(|hardware| hardware.jam_indicator)
                    .map(|jam| jam.to_string()),
            ),
            per_second.to_string(),
            fix(self.altitude_m),
            fix(self.speed_ms),
            if fixed { seconds.to_string() } else { String::new() },
        ]
        .join(";")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sentences of a NEO-6M's second under open sky: GSV (two parts), GSA (three used, 3D), GGA, RMC.
    fn open_sky(field: &mut Field, now_us: u64) {
        for body in [
            "GPGSV,2,1,05,01,40,083,45,02,17,308,38,03,07,344,30,04,22,228,25",
            "GPGSV,2,2,05,05,10,100,",
            "GPGSA,A,3,01,02,03,,,,,,,,,,2.5,1.3,2.1",
            "GPGGA,120000.00,,,,,1,03,1.30,545.4,M,47.0,M,,",
            "GPRMC,120000.00,A,,,,,0.19,,191026,,,A",
        ] {
            let framed = gnss::nmea(body);
            field.sentence(std::str::from_utf8(&framed).unwrap().trim(), now_us);
        }
    }

    #[test]
    fn an_nmea_sky_gives_the_fix_the_dops_each_satellite_and_the_time_to_first_fix() {
        let mut field = Field::new(0);
        open_sky(&mut field, 41_000_000);
        let lines = field.lines(60_000_000, 5);
        assert_eq!(
            lines,
            [
                "3d fix, 3 of 5 used",
                "ttff 0:41",
                "dop h1.3 p2.5 v2.1",
                "cn0 top4 34, max 45",
                "gps 3/5",
                "5 Hz, alt 545 m",
                "speed 0.1 m/s"
            ]
        );
        assert!(lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
        // four heard: the used three wide (4 + 2 gap), the unused 25 thin (2 + 2); the silent fifth no bar
        let bars = field.bars(1000);
        assert_eq!(bars.len(), 3 * 6 + 4);
        assert_eq!((bars[0], bars[18]), (900, 500));
        assert_eq!(
            field.row(60_000_000, 5),
            "60;12:00:00;3;3;5;1.30;2.50;2.10;;;34;45;;;;;;5;545.40;0.10;41"
        );
        assert_eq!(LOG_HEADER.split(';').count(), field.row(0, 0).split(';').count());
    }

    #[test]
    fn a_u_blox_s_pvt_sat_and_mon_hw_give_the_accuracy_and_the_front_end() {
        let mut field = Field::new(0);
        let mut pvt = vec![0_u8; 92];
        pvt[20] = 3;
        pvt[21] = 0x01;
        pvt[23] = 1;
        pvt[36..40].copy_from_slice(&545_400_i32.to_le_bytes());
        pvt[40..44].copy_from_slice(&2_100_u32.to_le_bytes());
        pvt[44..48].copy_from_slice(&3_400_u32.to_le_bytes());
        pvt[76..78].copy_from_slice(&160_u16.to_le_bytes());
        let message = |class, id, payload: Vec<u8>| ubx::Message { class, id, payload };
        field.message(&message(ubx::NAVIGATION_CLASS, ubx::PVT, pvt), 30_000_000);
        // NAV-SAT: GPS 1 used at 44, GLONASS 7 unused at 30
        let mut sat = vec![0_u8; 8];
        sat[5] = 2;
        for (gnss, id, cn0, flags) in [(0_u8, 1_u8, 44_u8, 0x0F_u8), (6, 7, 30, 0x01)] {
            let mut block = [0_u8; 12];
            (block[0], block[1], block[2], block[8]) = (gnss, id, cn0, flags);
            sat.extend_from_slice(&block);
        }
        field.message(&message(ubx::NAVIGATION_CLASS, ubx::SAT, sat), 30_000_000);
        let mut hardware = vec![0_u8; 60];
        hardware[16..18].copy_from_slice(&87_u16.to_le_bytes());
        hardware[18..20].copy_from_slice(&2911_u16.to_le_bytes());
        (hardware[20], hardware[21], hardware[45]) = (2, 1, 12);
        field.message(&message(ubx::MONITOR_CLASS, ubx::HARDWARE, hardware), 30_000_000);
        let lines = field.lines(30_000_000, 5);
        for expected in [
            "3d fix, 1 of 2 used",
            "ttff 0:30",
            "dop p1.6",
            "acc h 2.1 m v 3.4 m",
            "cn0 top4 37, max 44",
            "gps 1/1 glo 0/1",
            "antenna ok, power on",
            "agc 2911 noise 87 jam 12",
        ] {
            assert!(lines.contains(&expected.to_string()), "{expected}: {lines:?}");
        }
        assert!(lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn a_u_blox_with_no_fix_hides_its_placeholders() {
        // MEASURED on the operator's M8 indoors: no fix, pDOP 99.99, hAcc 4294967 m, altitude -17 m
        let mut pvt = vec![0_u8; 92];
        pvt[36..40].copy_from_slice(&(-17_000_i32).to_le_bytes());
        pvt[40..44].copy_from_slice(&u32::MAX.to_le_bytes());
        pvt[44..48].copy_from_slice(&3_751_003_000_u32.to_le_bytes());
        pvt[76..78].copy_from_slice(&9999_u16.to_le_bytes());
        let mut field = Field::new(0);
        field.message(
            &ubx::Message {
                class: ubx::NAVIGATION_CLASS,
                id: ubx::PVT,
                payload: pvt,
            },
            13_000_000,
        );
        let lines = field.lines(13_000_000, 5);
        assert_eq!(
            lines,
            ["no fix, 0 in view", "no fix for 0:13", "cn0 none heard", "5 Hz"]
        );
        assert_eq!(field.row(13_000_000, 5), "13;;1;0;0;;;;;;;;;;;;;5;;;");
        assert_eq!(metres(u32::MAX), ">1 km");
    }

    #[test]
    fn nothing_heard_is_no_fix_and_no_bars_and_a_bad_group_is_dropped() {
        let mut field = Field::new(0);
        assert_eq!(
            field.lines(83_000_000, 0)[..2],
            ["no fix, 0 in view", "no fix for 1:23"]
        );
        assert!(field.bars(1000).is_empty());
        // NEGATIVE: a GSV part 2 with no part 1 adds nothing; a fix with no first fix time logs an empty ttff
        let framed = gnss::nmea("GPGSV,2,2,05,05,10,100,40");
        field.sentence(std::str::from_utf8(&framed).unwrap().trim(), 1);
        assert!(field.satellites.is_empty());
        assert!(
            field.row(5_000_000, 0).ends_with(";0;;;"),
            "{}",
            field.row(5_000_000, 0)
        );
    }
}
