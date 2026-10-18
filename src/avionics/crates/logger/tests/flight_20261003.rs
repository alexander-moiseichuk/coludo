//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! TMS-7's real flight (2026-10-03, launches/20261003/TMS-7/logger: the old logger's CLG3 segments of boot 4, 50 Hz)
//! through the Rust logger: its launch rule, its strapdown and its barometer against what src/logger/flight.py
//! measured on the host from the same records (launches/20261003/TMS-7/README.md):
//!
//! - ignition at sensor tick 626646 ms; the boost peaked at 14.9 g at 0.32 s;
//! - the ejection at 8.50 s (4.5 g), 463 m up, 166 m downrange, climbing 4.4 m/s;
//! - the barometric apogee 479 m at 9.14 s;
//! - touchdown at 77.1 s, at rest from 77.9 s; the segments end 13.6 s later, so 10 s of calm completes it.

use std::path::PathBuf;

use flash_ring::MemoryFlash;
use logger::Sample;
use logger::pipeline::{Logger, Phase};
use logger::position::Stop;
use logger::sector::SECTOR_BYTES;
use logger::store::Store;

/// The old logger's period at 50 Hz, us.
const PERIOD_US: u32 = 20_000;

/// Ignition on the sensor clock, ms (flight.py).
const IGNITION_MS: u32 = 626_646;

/// The flight's records, in order: (ms, IMU counts, pressure, temperature), from the committed CLG3 segments.
fn records() -> Vec<(u32, [i16; 6], i32, i32)> {
    let folder = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../launches/20261003/TMS-7/logger");
    let mut paths: Vec<PathBuf> = std::fs::read_dir(&folder)
        .expect("the 2026-10-03 segments")
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "bin"))
        .collect();
    paths.sort();
    let mut rows = Vec::new();
    for path in paths {
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[..4], b"CLG3", "{}", path.display());
        let size = u16::from_le_bytes([bytes[4], bytes[5]]) as usize;
        let count = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        for index in 0..count {
            let at = 20 + index * size;
            let record = &bytes[at..at + size];
            let ms = u32::from_le_bytes(record[..4].try_into().unwrap());
            let mut imu = [0i16; 6];
            for (axis, value) in imu.iter_mut().enumerate() {
                *value = i16::from_le_bytes([record[4 + 2 * axis], record[5 + 2 * axis]]);
            }
            let pressure = i32::from_le_bytes(record[16..20].try_into().unwrap());
            let temperature = i32::from_le_bytes(record[20..24].try_into().unwrap());
            rows.push((ms, imu, pressure, temperature));
        }
    }
    rows
}

#[test]
fn the_2026_10_03_flight_reads_as_flight_py_read_it() {
    let rows = records();
    let first_ms = rows[0].0;
    let store = Store::scan(MemoryFlash::new((128 * SECTOR_BYTES) as u32), Vec::new()).unwrap();
    // frame 1 is the first record: the boot's frame 0 one period before it
    let mut logger = Logger::new(store, 4, PERIOD_US, first_ms - 20);
    for (ms, imu, pressure, temperature) in &rows {
        let frame = (ms - first_ms) / 20 + 1;
        logger.sample(Sample {
            frame,
            imu: *imu,
            pressure: *pressure,
            temperature: *temperature,
        });
        logger.tick(*ms);
    }
    let ms_of = |frame: u32| first_ms + (frame - 1) * 20;
    // the launch: the 3 g began within the first 0.3 s of the boost
    let launched = logger.launched().expect("a launch");
    let launch_ms = ms_of(launched);
    assert!((IGNITION_MS..IGNITION_MS + 300).contains(&launch_ms), "{launch_ms}");
    // the segments end 13.6 s after touchdown: 10 s of rest completes the flight
    assert_eq!(logger.phase(), Phase::Stopped(logger::codec::Event::Complete));
    let summary = logger.summary();
    let point = summary.point.expect("the strapdown stopped");
    // the page's clock is the motion's first frame: the boost's first moving frame, a little before flight.py's
    // ignition (which walks back to where |a| left 1.1 g)
    let origin_ms = ms_of(logger.origin().expect("a motion"));
    assert!((IGNITION_MS - 500..=IGNITION_MS).contains(&origin_ms), "{origin_ms}");
    let after_ignition = |seconds: f32| (origin_ms as f32 + seconds * 1000.0 - IGNITION_MS as f32) / 1000.0;
    println!(
        "{point:?} {:?}, the motion {} ms before ignition",
        summary.apogee,
        IGNITION_MS - origin_ms
    );
    assert_eq!(point.stop, Stop::Ejection);
    assert!((after_ignition(point.seconds) - 8.50).abs() < 0.1, "{point:?}");
    assert!((point.up - 463.0).abs() < 10.0, "{point:?}");
    assert!((point.distance() - 166.0).abs() < 10.0, "{point:?}");
    assert!((point.climbing - 4.4).abs() < 1.0, "{point:?}");
    // the rest: touchdown at 77.1 s, at rest from 77.9 s (flight.py)
    let rest = after_ignition(summary.rest_s.expect("a rest"));
    assert!((76.5..79.0).contains(&rest), "{rest}");
    let (apogee, at) = summary.apogee.expect("an apogee");
    assert!((apogee - 479.0).abs() < 5.0, "{apogee}");
    // the height's 0.25 s smoothing lags flight.py's centred median a little
    assert!((after_ignition(at) - 9.14).abs() < 0.4, "{at}");
    // every record from ignition to the rest is kept, the timestamps as they were: the boost and the descent whole
    let window = IGNITION_MS..IGNITION_MS + 78_000;
    let store = logger.store();
    let mut kept: Vec<u32> = Vec::new();
    for (slot, _) in store.sectors_of(4) {
        let segment = logger::export::segment(&store.read(slot).unwrap()).unwrap();
        assert!(segment.clean);
        kept.extend(
            segment
                .records
                .iter()
                .map(|record| record.ms)
                .filter(|ms| window.contains(ms)),
        );
    }
    let given: Vec<u32> = rows.iter().map(|row| row.0).filter(|ms| window.contains(ms)).collect();
    assert_eq!(kept, given);
}
