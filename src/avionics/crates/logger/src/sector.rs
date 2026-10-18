//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! One 4 KiB sector of the `log` partition (doc/specs/logger.md "The store"): a header, then chunks of records.
//!
//! The header, 56 little-endian bytes at offset 0, programmed with one call when the sector opens:
//!
//! | off | type | field |
//! |---|---|---|
//! | 0 | `[u8; 4]` | magic `CLG5` |
//! | 4 | u8 | layout version = 1 |
//! | 5 | u8 | protected: 0xFF no, 0x00 yes. Outside the CRC, so a sector written before a launch can be protected later (a program only clears bits) |
//! | 6 | u16 | reserved 0 |
//! | 8 | u32 | sequence: +1 for every sector opened, across boots |
//! | 12 | u32 | boot |
//! | 16 | u32 | the frame period, us |
//! | 20 | u32 | the MCU clock at the boot's frame 0, ms (the export's timestamps count from it) |
//! | 24 | u32 | the MCU clock when the sector opened, ms (the cross-check, as the old segments' header) |
//! | 28 | u32 | the keyframe's frame index |
//! | 32 | `[i16; 6]` | the keyframe's IMU counts |
//! | 44 | i32 | the keyframe's pressure |
//! | 48 | i32 | the keyframe's temperature |
//! | 52 | u32 | CRC-32 (zlib) over bytes 0..5 and 6..52 |
//!
//! A chunk: a length byte (1..=[`MAXIMUM_PAYLOAD`]), that many bytes of records (crate::codec), and a CRC-32 over the
//! length byte and the records. One chunk is one flash program, so a power cut tears at most the one being written,
//! and a reader stops at the first chunk that does not check out: an erased length byte (0xFF), a length past the
//! sector, or a CRC that fails.

use recorder_wire::crc32;

use crate::Imu;
use crate::codec::State;

/// A sector: one NOR erase unit.
pub const SECTOR_BYTES: usize = flash_ring::BLOCK_BYTES as usize;

/// The magic: no erased, programmed-out or old-logger (`CLG1`-`CLG3`) byte run reads as a sector.
pub const MAGIC: [u8; 4] = *b"CLG5";

/// The layout version this build writes and reads: the header, the chunks and the records (crate::codec).
pub const VERSION: u8 = 1;

/// The header's size: the first chunk starts here.
pub const HEADER_BYTES: usize = 56;

/// Where the protected byte sits.
pub const PROTECTED_AT: usize = 5;

/// Where the header CRC sits.
const CRC_AT: usize = 52;

/// The erased byte.
pub const ERASED: u8 = 0xFF;

/// The protected byte's value once protected.
const PROTECTED: u8 = 0x00;

/// The longest chunk payload: its length must fit a byte that is never 0xFF.
pub const MAXIMUM_PAYLOAD: usize = 250;

/// A chunk's bytes beyond its payload: the length byte and the CRC.
pub const CHUNK_OVERHEAD: usize = 1 + 4;

/// What a sector's header holds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    /// The sector's sequence number.
    pub sequence: u32,
    /// The boot that wrote it.
    pub boot: u32,
    /// The frame period, us.
    pub period_us: u32,
    /// The MCU clock at the boot's frame 0, ms.
    pub origin_ms: u32,
    /// The MCU clock when the sector opened, ms.
    pub opened_ms: u32,
    /// The state the sector's first records run from.
    pub key: State,
}

impl Header {
    /// The header's bytes, with the protected byte as `protected` says.
    pub fn to_bytes(&self, protected: bool) -> [u8; HEADER_BYTES] {
        let mut bytes = [0u8; HEADER_BYTES];
        bytes[..4].copy_from_slice(&MAGIC);
        bytes[4] = VERSION;
        bytes[PROTECTED_AT] = if protected { PROTECTED } else { ERASED };
        let words = [
            self.sequence,
            self.boot,
            self.period_us,
            self.origin_ms,
            self.opened_ms,
            self.key.frame,
        ];
        for (index, word) in words.iter().enumerate() {
            bytes[8 + 4 * index..12 + 4 * index].copy_from_slice(&word.to_le_bytes());
        }
        for (index, value) in self.key.imu.iter().enumerate() {
            bytes[32 + 2 * index..34 + 2 * index].copy_from_slice(&value.to_le_bytes());
        }
        bytes[44..48].copy_from_slice(&self.key.pressure.to_le_bytes());
        bytes[48..52].copy_from_slice(&self.key.temperature.to_le_bytes());
        let crc = header_crc(&bytes);
        bytes[CRC_AT..].copy_from_slice(&crc.to_le_bytes());
        bytes
    }

    /// The header in `bytes` (a sector's first [`HEADER_BYTES`] or more) and whether it is protected; None when the
    /// magic, the version or the CRC does not match (an erased sector, a torn header, another build's layout).
    pub fn from_bytes(bytes: &[u8]) -> Option<(Header, bool)> {
        let bytes = bytes.get(..HEADER_BYTES)?;
        if bytes[..4] != MAGIC || bytes[4] != VERSION {
            return None;
        }
        let stored = u32::from_le_bytes(bytes[CRC_AT..].try_into().ok()?);
        if stored != header_crc(bytes) {
            return None;
        }
        let word = |at: usize| u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
        let mut imu: Imu = [0; 6];
        for (index, value) in imu.iter_mut().enumerate() {
            *value = i16::from_le_bytes([bytes[32 + 2 * index], bytes[33 + 2 * index]]);
        }
        let header = Header {
            sequence: word(8),
            boot: word(12),
            period_us: word(16),
            origin_ms: word(20),
            opened_ms: word(24),
            key: State {
                frame: word(28),
                imu,
                pressure: word(44) as i32,
                temperature: word(48) as i32,
            },
        };
        Some((header, bytes[PROTECTED_AT] != ERASED))
    }
}

/// The header CRC: over every byte before it but the protected one.
fn header_crc(bytes: &[u8]) -> u32 {
    crc32(crc32(0, &bytes[..PROTECTED_AT]), &bytes[PROTECTED_AT + 1..CRC_AT])
}

/// `payload` as a chunk's bytes, appended to `out`. `payload` is 1..=[`MAXIMUM_PAYLOAD`] bytes.
pub fn encode_chunk(payload: &[u8], out: &mut Vec<u8>) {
    debug_assert!((1..=MAXIMUM_PAYLOAD).contains(&payload.len()));
    let start = out.len();
    out.push(payload.len() as u8);
    out.extend_from_slice(payload);
    let crc = crc32(0, &out[start..]);
    out.extend_from_slice(&crc.to_le_bytes());
}

/// The chunks of a whole `sector` (its [`SECTOR_BYTES`]), each payload in order, up to the first that does not check
/// out, and the offset where that is: the sector's end as written.
pub fn chunks(sector: &[u8]) -> (Vec<&[u8]>, usize) {
    let mut found = Vec::new();
    let mut at = HEADER_BYTES;
    while let Some(&length) = sector.get(at) {
        let length = usize::from(length);
        if length == 0 || length > MAXIMUM_PAYLOAD {
            break;
        }
        let end = at + 1 + length;
        let Some(stored) = sector.get(end..end + 4) else {
            break;
        };
        let stored = u32::from_le_bytes([stored[0], stored[1], stored[2], stored[3]]);
        if stored != crc32(0, &sector[at..end]) {
            break;
        }
        found.push(&sector[at + 1..end]);
        at = end + 4;
    }
    (found, at)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A header with every field set apart.
    fn header() -> Header {
        Header {
            sequence: 77,
            boot: 12,
            period_us: 1250,
            origin_ms: 4321,
            opened_ms: 98_765,
            key: State {
                frame: 4000,
                imu: [1, -2, 2048, -4, 5, -32_768],
                pressure: 6_500_000,
                temperature: 0xFF_0000,
            },
        }
    }

    #[test]
    fn a_header_reads_back_and_takes_protection_later() {
        let bytes = header().to_bytes(false);
        assert_eq!(Header::from_bytes(&bytes), Some((header(), false)));
        // protected after the fact: one byte programmed 0xFF -> 0x00, the CRC still holds
        let mut later = bytes;
        later[PROTECTED_AT] = 0x00;
        assert_eq!(Header::from_bytes(&later), Some((header(), true)));
        assert_eq!(header().to_bytes(true), later);
        // negative: erased flash, a flipped bit, another magic, another version
        assert_eq!(Header::from_bytes(&[ERASED; HEADER_BYTES]), None);
        let mut flipped = bytes;
        flipped[9] ^= 1;
        assert_eq!(Header::from_bytes(&flipped), None);
        let mut old = bytes;
        old[..4].copy_from_slice(b"CLG3");
        assert_eq!(Header::from_bytes(&old), None);
        let mut newer = bytes;
        newer[4] = 2;
        assert_eq!(Header::from_bytes(&newer), None);
        assert_eq!(Header::from_bytes(&bytes[..HEADER_BYTES - 1]), None);
    }

    #[test]
    fn chunks_read_up_to_the_first_that_fails() {
        let mut sector = vec![ERASED; SECTOR_BYTES];
        sector[..HEADER_BYTES].copy_from_slice(&header().to_bytes(false));
        let mut written = Vec::new();
        encode_chunk(&[1, 2, 3], &mut written);
        encode_chunk(&[9; MAXIMUM_PAYLOAD], &mut written);
        sector[HEADER_BYTES..HEADER_BYTES + written.len()].copy_from_slice(&written);
        let (found, end) = chunks(&sector);
        assert_eq!(found, [&[1u8, 2, 3][..], &[9; MAXIMUM_PAYLOAD][..]]);
        assert_eq!(end, HEADER_BYTES + written.len());
        // negative: a torn chunk (its CRC's last byte never programmed) ends the sector before it
        let mut torn = sector.clone();
        encode_chunk(&[7, 7], &mut written);
        let start = HEADER_BYTES + written.len() - 7;
        torn[start..start + 6].copy_from_slice(&written[written.len() - 7..written.len() - 1]);
        let (found, end) = chunks(&torn);
        assert_eq!(found.len(), 2);
        assert_eq!(end, start);
        // a zero length is no chunk either
        let mut zero = vec![ERASED; SECTOR_BYTES];
        zero[HEADER_BYTES] = 0;
        assert_eq!(chunks(&zero).0.len(), 0);
    }

    #[test]
    fn a_chunk_ends_at_the_sector_end() {
        // a length that would run past the bytes read is the end, not a panic
        let mut sector = vec![0u8; HEADER_BYTES + 100];
        sector[HEADER_BYTES] = MAXIMUM_PAYLOAD as u8;
        assert_eq!(chunks(&sector), (Vec::new(), HEADER_BYTES));
    }
}
