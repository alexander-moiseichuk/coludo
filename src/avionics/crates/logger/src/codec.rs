//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! One frame as a record (doc/specs/logger.md "Records"): a tag byte, then zigzag LEB128 varints, each value a delta
//! against the last one of its kind in the same sector. The state those deltas run from starts at the sector's
//! keyframe (crate::sector), so every sector decodes on its own.
//!
//! | tag | record |
//! |---|---|
//! | `0x00`-`0x7F` | an IMU frame `tag + 1` frames after the last one stored, then ax ay az gx gy gz |
//! | `0x80` | an IMU frame after a longer gap: the gap, then the six |
//! | `0x81` | the pressure from the next IMU frame on |
//! | `0x82` | the temperature from the next IMU frame on |
//! | `0x83` | an event: its code, then its frame |
//!
//! No record starts with 0xFF, the erased byte, though a varint byte may be one: a chunk's length and CRC
//! (crate::sector) say where the records end, never an erased byte.

use crate::{Imu, Sample};

/// The tag of an IMU frame after a gap longer than [`SHORT_GAP`] frames.
const LONG_GAP: u8 = 0x80;

/// The tag of a pressure record.
const PRESSURE: u8 = 0x81;

/// The tag of a temperature record.
const TEMPERATURE: u8 = 0x82;

/// The tag of an event record.
const EVENT: u8 = 0x83;

/// The longest gap the tag itself carries: tags 0x00-0x7F are gaps of 1-128 frames.
const SHORT_GAP: u32 = 128;

/// The most bytes one frame's records take: the pressure and the temperature (a tag and five varint bytes each), then
/// an IMU frame (a tag, a five-byte gap, six three-byte deltas).
pub const MAXIMUM_SAMPLE_BYTES: usize = 6 + 6 + 1 + 5 + 6 * 3;

/// The most bytes one event takes: a tag and two five-byte varints.
pub const MAXIMUM_EVENT_BYTES: usize = 11;

/// What an event record says happened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// The launch confirmed; its frame is where the 3 g began.
    Launch,
    /// The flight complete: 60 s still after the launch, or 10 min after it.
    Complete,
    /// Stopped by BOOT.
    Button,
    /// Stopped: the next sector could only come from a flight.
    Full,
    /// Stopped from the console.
    Console,
    /// A code this build does not know (a newer build's).
    Unknown(u32),
}

impl Event {
    /// The event's code in a record.
    pub fn code(self) -> u32 {
        match self {
            Event::Launch => 1,
            Event::Complete => 2,
            Event::Button => 3,
            Event::Full => 4,
            Event::Console => 5,
            Event::Unknown(code) => code,
        }
    }

    /// The event a record's `code` names.
    pub fn from_code(code: u32) -> Event {
        match code {
            1 => Event::Launch,
            2 => Event::Complete,
            3 => Event::Button,
            4 => Event::Full,
            5 => Event::Console,
            other => Event::Unknown(other),
        }
    }

    /// Its name in the export and the console.
    pub fn name(self) -> &'static str {
        match self {
            Event::Launch => "launch",
            Event::Complete => "complete",
            Event::Button => "button",
            Event::Full => "full",
            Event::Console => "console",
            Event::Unknown(_) => "unknown",
        }
    }
}

/// The values the next record's deltas run from: the last frame stored, and the pressure and temperature in force.
/// A sector's keyframe is one of these (crate::sector `Header::key`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct State {
    /// The last IMU frame's index (0 before the boot's first).
    pub frame: u32,
    /// Its counts.
    pub imu: Imu,
    /// The pressure in force, raw.
    pub pressure: i32,
    /// The temperature in force, raw.
    pub temperature: i32,
}

/// What a record decodes to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item {
    /// A frame, with the pressure and temperature in force at it.
    Sample(Sample),
    /// An event at a frame.
    Event(Event, u32),
}

/// Why a record did not decode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecError {
    /// The bytes ended inside a record.
    Short,
    /// A tag no record has.
    Tag(u8),
    /// A varint longer than its value allows.
    Overlong,
}

/// `value` zigzagged: small magnitudes of either sign become small unsigned numbers.
pub fn zigzag(value: i64) -> u64 {
    ((value << 1) ^ (value >> 63)) as u64
}

/// [`zigzag`] undone.
pub fn unzigzag(value: u64) -> i64 {
    ((value >> 1) as i64) ^ -((value & 1) as i64)
}

/// `value` appended as an LEB128 varint: seven bits a byte, low first, the high bit set on every byte but the last.
pub fn put_varint(out: &mut Vec<u8>, mut value: u64) {
    while value >= 0x80 {
        out.push((value as u8) | 0x80);
        value >>= 7;
    }
    out.push(value as u8);
}

/// The varint at `*at`, `*at` moved past it.
pub fn get_varint(bytes: &[u8], at: &mut usize) -> Result<u64, CodecError> {
    let mut value = 0u64;
    for shift in (0..64).step_by(7) {
        let byte = *bytes.get(*at).ok_or(CodecError::Short)?;
        *at += 1;
        value |= u64::from(byte & 0x7F) << shift;
        if byte & 0x80 == 0 {
            return Ok(value);
        }
    }
    Err(CodecError::Overlong)
}

/// `sample` appended as records against `state`, which then holds it: a pressure and a temperature record first when
/// either changed, then the IMU frame. `sample.frame` is after `state.frame`.
pub fn encode(state: &mut State, sample: &Sample, out: &mut Vec<u8>) {
    if sample.pressure != state.pressure {
        out.push(PRESSURE);
        put_varint(out, zigzag(i64::from(sample.pressure) - i64::from(state.pressure)));
        state.pressure = sample.pressure;
    }
    if sample.temperature != state.temperature {
        out.push(TEMPERATURE);
        put_varint(
            out,
            zigzag(i64::from(sample.temperature) - i64::from(state.temperature)),
        );
        state.temperature = sample.temperature;
    }
    let gap = sample.frame.wrapping_sub(state.frame).max(1);
    if gap <= SHORT_GAP {
        out.push((gap - 1) as u8);
    } else {
        out.push(LONG_GAP);
        put_varint(out, u64::from(gap));
    }
    for (value, last) in sample.imu.iter().zip(state.imu.iter()) {
        put_varint(out, zigzag(i64::from(*value) - i64::from(*last)));
    }
    state.frame = sample.frame;
    state.imu = sample.imu;
}

/// `event` at `frame` appended as a record.
pub fn encode_event(event: Event, frame: u32, out: &mut Vec<u8>) {
    out.push(EVENT);
    put_varint(out, u64::from(event.code()));
    put_varint(out, u64::from(frame));
}

/// Every record in `bytes`, decoded against `state` (which then holds the last), handed to `visit` in order.
///
/// Errors: the records end part-way through one, or hold a tag no record has; what came before was handed over.
pub fn decode(state: &mut State, bytes: &[u8], mut visit: impl FnMut(Item)) -> Result<(), CodecError> {
    let mut at = 0;
    while at < bytes.len() {
        let tag = bytes[at];
        at += 1;
        match tag {
            PRESSURE => {
                let delta = unzigzag(get_varint(bytes, &mut at)?);
                state.pressure = (i64::from(state.pressure) + delta) as i32;
            }
            TEMPERATURE => {
                let delta = unzigzag(get_varint(bytes, &mut at)?);
                state.temperature = (i64::from(state.temperature) + delta) as i32;
            }
            EVENT => {
                let code = get_varint(bytes, &mut at)? as u32;
                let frame = get_varint(bytes, &mut at)? as u32;
                visit(Item::Event(Event::from_code(code), frame));
            }
            0x00..=0x80 => {
                let gap = if tag == LONG_GAP {
                    get_varint(bytes, &mut at)? as u32
                } else {
                    u32::from(tag) + 1
                };
                let mut imu = state.imu;
                for value in &mut imu {
                    let delta = unzigzag(get_varint(bytes, &mut at)?);
                    *value = (i64::from(*value) + delta) as i16;
                }
                state.frame = state.frame.wrapping_add(gap);
                state.imu = imu;
                visit(Item::Sample(Sample {
                    frame: state.frame,
                    imu,
                    pressure: state.pressure,
                    temperature: state.temperature,
                }));
            }
            other => return Err(CodecError::Tag(other)),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sample at `frame` with its counts.
    fn sample(frame: u32, imu: Imu, pressure: i32, temperature: i32) -> Sample {
        Sample {
            frame,
            imu,
            pressure,
            temperature,
        }
    }

    #[test]
    fn zigzag_varints_round_trip_at_their_edges() {
        for value in [
            0i64,
            1,
            -1,
            63,
            -64,
            64,
            -65,
            i64::from(i16::MAX),
            i64::from(i16::MIN),
            1 << 40,
            -(1 << 40),
        ] {
            let mut bytes = Vec::new();
            put_varint(&mut bytes, zigzag(value));
            let mut at = 0;
            assert_eq!(unzigzag(get_varint(&bytes, &mut at).unwrap()), value);
            assert_eq!(at, bytes.len());
        }
        // a small delta is one byte, the whole i16 range at most three
        let mut bytes = Vec::new();
        put_varint(&mut bytes, zigzag(-63));
        assert_eq!(bytes.len(), 1);
        bytes.clear();
        put_varint(&mut bytes, zigzag(i64::from(i16::MIN) - i64::from(i16::MAX)));
        assert_eq!(bytes.len(), 3);
        // negative: a varint cut short, and one that never ends
        assert_eq!(get_varint(&[0x80], &mut 0), Err(CodecError::Short));
        assert_eq!(get_varint(&[0xFF; 12], &mut 0), Err(CodecError::Overlong));
    }

    #[test]
    fn frames_and_events_decode_as_encoded() {
        let samples = [
            sample(1, [0, 0, 2048, 0, 0, 0], 6_500_000, 1_900_000),
            sample(2, [3, -2, 2050, 1, -1, 0], 6_500_000, 1_900_000),
            sample(
                130,
                [i16::MIN, i16::MAX, -2048, 32_767, -32_768, 7],
                6_499_000,
                1_900_100,
            ),
            sample(131, [i16::MAX, i16::MIN, 0, -32_768, 32_767, -7], 6_498_990, 1_900_100),
            sample(100_000, [1, 2, 3, 4, 5, 6], 0, 0),
        ];
        let mut state = State::default();
        let mut bytes = Vec::new();
        for (index, sample) in samples.iter().enumerate() {
            let before = bytes.len();
            encode(&mut state, sample, &mut bytes);
            assert!(bytes.len() - before <= MAXIMUM_SAMPLE_BYTES);
            if index == 1 {
                encode_event(Event::Launch, 2, &mut bytes);
            }
        }
        let mut decoded = Vec::new();
        let mut read = State::default();
        decode(&mut read, &bytes, |item| decoded.push(item)).unwrap();
        let mut expected: Vec<Item> = samples.iter().map(|sample| Item::Sample(*sample)).collect();
        expected.insert(2, Item::Event(Event::Launch, 2));
        assert_eq!(decoded, expected);
        assert_eq!(read, state);
    }

    #[test]
    fn a_frame_at_rest_takes_a_few_bytes() {
        let mut state = State {
            frame: 10,
            imu: [5, -3, 2048, 2, -1, 0],
            pressure: 6_500_000,
            temperature: 1_900_000,
        };
        let mut bytes = Vec::new();
        encode(
            &mut state,
            &sample(11, [9, -7, 2041, -3, 4, 2], 6_500_000, 1_900_000),
            &mut bytes,
        );
        assert_eq!(bytes.len(), 7, "a tag and six one-byte deltas");
    }

    #[test]
    fn records_that_are_cut_or_unknown_are_refused() {
        let mut state = State::default();
        let mut bytes = Vec::new();
        encode(&mut state, &sample(1, [100, 200, 300, 400, 500, 600], 1, 1), &mut bytes);
        let mut count = 0;
        // cut inside the IMU record: the pressure and temperature before it still apply, no sample comes out
        let mut read = State::default();
        assert_eq!(
            decode(&mut read, &bytes[..bytes.len() - 1], |_| count += 1),
            Err(CodecError::Short)
        );
        assert_eq!(count, 0);
        assert_eq!(
            decode(&mut State::default(), &[0x84], |_| ()),
            Err(CodecError::Tag(0x84))
        );
        assert_eq!(
            decode(&mut State::default(), &[0xFF], |_| ()),
            Err(CodecError::Tag(0xFF))
        );
        // an unknown event code reads as Unknown, never as a known one
        let mut event = Vec::new();
        encode_event(Event::Unknown(77), 5, &mut event);
        let mut items = Vec::new();
        decode(&mut State::default(), &event, |item| items.push(item)).unwrap();
        assert_eq!(items, [Item::Event(Event::Unknown(77), 5)]);
    }
}
