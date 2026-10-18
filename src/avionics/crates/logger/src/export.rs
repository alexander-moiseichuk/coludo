//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! A sector as text, in the old format (doc/specs/logger.md "Text export"): one row per stored frame, the old CLG3
//! record `<I6hii` in decimal, `<ms>;<ax>;<ay>;<az>;<gx>;<gy>;<gz>;<pressure>;<temperature>`. The console frames each
//! sector as one segment:
//!
//! ```text
//! segment <boot> <segment> <period_us> <mcu_ms>
//! <rows>
//! event <name> <ms>
//! end <rows> <crc32>
//! ```
//!
//! The CRC-32 (zlib's, as Python's `binascii.crc32`) covers the rows, each with its `\n`: the console's text is not
//! byte-exact (it turns `\n` into `\r\n`, and a hub drops bytes), so src/logger/pull.py checks every segment and
//! asks again for one that fails. It then writes the rows into `bBBBBB_sSSSS.bin` CLG3 files, which decode.py,
//! flight.py and flight_plots.py read as they read the old logger's.
//!
//! A row's millisecond is the old one: the sensor's clock from the boot's frame 0, `origin_ms + frame x period_us /
//! 1000` (floored). At 800 Hz every frame still gets a millisecond of its own.

use std::fmt::Write as _;

use recorder_wire::crc32;

use crate::codec::{Event, Item, decode};
use crate::sector::{Header, chunks};

/// One old CLG3 record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// The sensor clock, ms (wrapping at 2^32).
    pub ms: u32,
    /// The IMU's counts.
    pub imu: [i16; 6],
    /// The pressure, raw.
    pub pressure: i32,
    /// The temperature, raw.
    pub temperature: i32,
}

/// A sector read back: its header, its records, its events (with their ms), and whether its records ended cleanly.
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// The sector's header.
    pub header: Header,
    /// The records, in order.
    pub records: Vec<Record>,
    /// The events, as (event, ms).
    pub events: Vec<(Event, u32)>,
    /// The records ended on a chunk boundary (false: a chunk that passed its CRC held a record this build cannot
    /// read; what came before is kept).
    pub clean: bool,
}

/// The ms of `frame` under `header`.
pub fn ms_of(header: &Header, frame: u32) -> u32 {
    let micros = u64::from(frame) * u64::from(header.period_us);
    header.origin_ms.wrapping_add((micros / 1000) as u32)
}

/// The sector `bytes` (a whole sector) read back; None when its header does not read.
pub fn segment(bytes: &[u8]) -> Option<Segment> {
    let (header, _) = Header::from_bytes(bytes)?;
    let mut state = header.key;
    let mut records = Vec::new();
    let mut events = Vec::new();
    let mut clean = true;
    for payload in chunks(bytes).0 {
        let decoded = decode(&mut state, payload, |item| match item {
            Item::Sample(sample) => records.push(Record {
                ms: ms_of(&header, sample.frame),
                imu: sample.imu,
                pressure: sample.pressure,
                temperature: sample.temperature,
            }),
            Item::Event(event, frame) => events.push((event, ms_of(&header, frame))),
        });
        if decoded.is_err() {
            clean = false;
            break;
        }
    }
    Some(Segment {
        header,
        records,
        events,
        clean,
    })
}

/// A record as its row, `\n` included.
pub fn row(record: &Record, out: &mut String) {
    let [ax, ay, az, gx, gy, gz] = record.imu;
    let _ = writeln!(
        out,
        "{};{ax};{ay};{az};{gx};{gy};{gz};{};{}",
        record.ms, record.pressure, record.temperature
    );
}

/// The segment's text as the console prints it, numbered `number` in its boot: the `segment` line, the rows, the
/// events, the `end` line with the rows' count and CRC.
pub fn text(segment: &Segment, number: u32) -> String {
    let header = &segment.header;
    let mut out = String::with_capacity(48 * segment.records.len() + 128);
    let _ = writeln!(
        out,
        "segment {} {number} {} {}",
        header.boot, header.period_us, header.opened_ms
    );
    let rows_start = out.len();
    for record in &segment.records {
        row(record, &mut out);
    }
    let crc = crc32(0, &out.as_bytes()[rows_start..]);
    for (event, ms) in &segment.events {
        let _ = writeln!(out, "event {} {ms}", event.name());
    }
    let _ = writeln!(out, "end {} {crc:08x}", segment.records.len());
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Sample;
    use crate::codec::{State, encode, encode_event};
    use crate::sector::{ERASED, HEADER_BYTES, SECTOR_BYTES, encode_chunk};

    /// A sector of boot 4 holding three frames and a launch.
    fn sector() -> Vec<u8> {
        let key = State {
            frame: 799,
            imu: [0, 0, 2048, 0, 0, 0],
            pressure: 6_500_000,
            temperature: 1_900_000,
        };
        let header = Header {
            sequence: 9,
            boot: 4,
            period_us: 1250,
            origin_ms: 1000,
            opened_ms: 2000,
            key,
        };
        let mut bytes = vec![ERASED; SECTOR_BYTES];
        bytes[..HEADER_BYTES].copy_from_slice(&header.to_bytes(false));
        let mut state = key;
        let mut payload = Vec::new();
        for (frame, x) in [(800, 5), (801, -5), (803, 100)] {
            let sample = Sample {
                frame,
                imu: [x, 0, 2048, 1, 2, 3],
                pressure: 6_499_000,
                temperature: 1_900_000,
            };
            encode(&mut state, &sample, &mut payload);
        }
        encode_event(Event::Launch, 801, &mut payload);
        let mut chunk = Vec::new();
        encode_chunk(&payload, &mut chunk);
        bytes[HEADER_BYTES..HEADER_BYTES + chunk.len()].copy_from_slice(&chunk);
        bytes
    }

    #[test]
    fn a_sector_reads_back_as_old_records() {
        let segment = segment(&sector()).unwrap();
        assert!(segment.clean);
        // 800 x 1.25 ms = 1000 ms after the origin's 1000; 801 = 1001.25 -> 1001; 803 = 1003.75 -> 1003
        assert_eq!(
            segment.records.iter().map(|record| record.ms).collect::<Vec<_>>(),
            [2000, 2001, 2003]
        );
        assert_eq!(segment.records[2].imu, [100, 0, 2048, 1, 2, 3]);
        assert_eq!(segment.records[0].pressure, 6_499_000);
        assert_eq!(segment.events, [(Event::Launch, 2001)]);
        // negative: an erased sector is no segment
        assert_eq!(super::segment(&vec![ERASED; SECTOR_BYTES]), None);
    }

    #[test]
    fn the_text_carries_rows_and_a_crc_over_them() {
        let text = text(&segment(&sector()).unwrap(), 3);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], "segment 4 3 1250 2000");
        assert_eq!(lines[1], "2000;5;0;2048;1;2;3;6499000;1900000");
        assert_eq!(lines[4], "event launch 2001");
        let rows: String = lines[1..4].iter().map(|line| format!("{line}\n")).collect();
        assert_eq!(lines[5], format!("end 3 {:08x}", crc32(0, rows.as_bytes())));
    }

    #[test]
    fn a_millisecond_wraps_as_the_old_ticks_did() {
        let header = Header {
            origin_ms: u32::MAX - 1,
            period_us: 1250,
            ..Header::default()
        };
        assert_eq!(ms_of(&header, 4), 3);
    }
}
