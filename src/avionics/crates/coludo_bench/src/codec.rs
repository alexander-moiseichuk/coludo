//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The flight crates that build without std, timed as they are: what the recorder does with a row before it reaches
//! the card (the text row and the CRC wrapper the saver and the tees write), what the ring does with a chunk before
//! it is programmed (the chunk framing and the block header), and what every console line costs (the CC protocol's
//! build and parse). Every platform runs these, the no_std ones too.

use alloc::vec::Vec;
use core::hint::black_box;

use flash_ring::header::{BlockHeader, Session, VERSION};
use recorder_wire::Cell;

use crate::measure::{Clock, cost};
use crate::report::Report;

/// The group every line here goes under.
const GROUP: &str = "codec";

/// A flight.csv row as the control tick samples it every 100 ms: thirteen integer cells (controller FlightDuty).
const FLIGHT_ROW: [Cell<'static>; 13] = [
    Cell::I32(3),
    Cell::I32(1),
    Cell::I32(1_234),
    Cell::I32(45),
    Cell::I32(-1_250),
    Cell::I32(-600),
    Cell::I32(17),
    Cell::I32(-12),
    Cell::I32(4),
    Cell::I32(0),
    Cell::I32(250),
    Cell::I32(270),
    Cell::I32(0),
];

/// Every case, in order.
pub fn run<C: Clock>(clock: &C, report: &mut Report) {
    let mut line = Vec::with_capacity(256);
    let row = cost(clock, || {
        line.clear();
        recorder_wire::row(&mut line, black_box(884_030_123), &FLIGHT_ROW);
        black_box(&line);
    });
    report.value(GROUP, "row_13_cells", row, "ns");
    let payload = line.clone();
    let mut wrapped = Vec::with_capacity(payload.len() + recorder_wire::WRAPPER_BYTES + 32);
    let wrap = cost(clock, || {
        wrapped.clear();
        recorder_wire::wrap_into(&mut wrapped, Some("000123_flight.csv"), black_box(&payload));
        black_box(&wrapped);
    });
    report.value(GROUP, "wrap_row", wrap, "ns");
    let verify = cost(clock, || {
        black_box(recorder_wire::classify(black_box(&wrapped)));
    });
    report.value(GROUP, "classify_wrapped_row", verify, "ns");
    ring(clock, report);
    protocol(clock, report);
}

/// The flash ring's framing: a chunk of 200 bytes (four records) and the block header's encode and decode.
fn ring<C: Clock>(clock: &C, report: &mut Report) {
    let records: Vec<u8> = (0..200u32).map(|index| (index * 7 + 3) as u8).collect();
    let mut chunk = Vec::with_capacity(flash_ring::chunk::chunk_bytes(records.len()));
    let encode = cost(clock, || {
        chunk.clear();
        let _ = flash_ring::chunk::encode(&mut chunk, black_box(&records), 4);
        black_box(&chunk);
    });
    report.value(GROUP, "chunk_200b", encode, "ns");
    let decode = cost(clock, || {
        let _ = black_box(flash_ring::chunk::decode(black_box(&chunk)));
    });
    report.value(GROUP, "chunk_200b_decode", decode, "ns");
    let Some(session) = Session::new("000123") else {
        report.note("codec: no session label");
        return;
    };
    let header = BlockHeader {
        version: VERSION,
        flight: true,
        block_sequence: 4_711,
        boot_id: 123,
        session,
    };
    let encoded = header.encode();
    let encode = cost(clock, || {
        black_box(black_box(&header).encode());
    });
    report.value(GROUP, "block_header_encode", encode, "ns");
    let decode = cost(clock, || {
        let _ = black_box(BlockHeader::decode(black_box(&encoded)));
    });
    report.value(GROUP, "block_header_decode", decode, "ns");
}

/// A CC reply as the console builds one (the `control` figures: ten named values), and a command line parsed.
fn protocol<C: Clock>(clock: &C, report: &mut Report) {
    let named: [(&str, &str); 10] = [
        ("schedule_hz", "100"),
        ("ticks", "3932487"),
        ("overruns", "0"),
        ("late_last_us", "4"),
        ("late_max_us", "61"),
        ("work_last_us", "38"),
        ("work_max_us", "651"),
        ("launched", "false"),
        ("imu_reads", "3932480"),
        ("lapses", "imu_lsm6dso32.accel:0"),
    ];
    let build = cost(clock, || {
        black_box(cc_protocol::build("ok", &["control"], black_box(&named)));
    });
    report.value(GROUP, "cc_build_reply", build, "ns");
    let command = "set-config board=taster key=fins.mixer.limit_deg value=45 base64:eyJhIjogMX0=";
    let parse = cost(clock, || {
        let _ = black_box(cc_protocol::parse(black_box(command)));
    });
    report.value(GROUP, "cc_parse_command", parse, "ns");
}
