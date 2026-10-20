//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The I2C probe's arithmetic (doc/specs/proper.md "probe", "I2C"): which addresses count, what each answers to the
//! read-only id reads, and an `expect=` pattern against the bytes read. The firmware runs the scans on the shared bus
//! layer; the identification runs over any `embedded_hal::i2c::I2c`, so the mock bus checks every read here.
//!
//! - **Two scans**: only an address that answered both counts (a sleeping SDP810 NAKs its first touch, a converting
//!   ICP-10111 NAKs, a new bus shows ghosts).
//! - **The table** is the spec's, by address. Only 0x29 is shared (a BNO055 with COM3 high, a VL53L1X, a VL53L4CX), so
//!   its order is fixed: the 8-bit register 0x00 first (0xA0 is a BNO055), the 16-bit 0x010F after -- never the other
//!   way, since the 16-bit read writes 0x0F into a BNO055's register 0x01.
//! - **Read-only**: nothing here resets, saves or reconfigures a part; the SDP810's stop (it may be streaming) is the
//!   only command, and the spec allows it.
//! - **SPI** (doc/specs/proper.md "SPI" step 2): the sensors' id reads on the one chip select, each first byte with
//!   bit 7 set (a read on every part, never an SD command); a silent bus classified as the drivers do (0x00: CS not
//!   asserting or unpowered; 0xFF: nothing drives MISO).

use drivers::commons::sensirion_crc8;
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;
use embedded_hal::spi::SpiDevice;

/// What answered at an address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Identity {
    /// The address.
    pub address: u8,
    /// The part, by its lower-case name; None when the address is not in the table or its id did not match.
    pub part: Option<&'static str>,
    /// What the id read saw, in a few words.
    pub detail: String,
}

impl Identity {
    /// A part known by its id.
    fn known(address: u8, part: &'static str, detail: String) -> Identity {
        Identity {
            address,
            part: Some(part),
            detail,
        }
    }

    /// An address that answered but is not (or not as) a part of ours.
    fn unknown(address: u8, detail: String) -> Identity {
        Identity {
            address,
            part: None,
            detail,
        }
    }
}

/// The addresses that answered both scans, ascending.
pub fn both(first: &[u8], second: &[u8]) -> Vec<u8> {
    let mut found: Vec<u8> = first
        .iter()
        .copied()
        .filter(|address| second.contains(address))
        .collect();
    found.sort_unstable();
    found.dedup();
    found
}

/// One register's bytes: a write of the register, then `count` read.
fn read<B: I2c>(bus: &mut B, address: u8, register: &[u8], count: usize) -> Option<Vec<u8>> {
    let mut bytes = vec![0u8; count];
    bus.write_read(address, register, &mut bytes).ok().map(|()| bytes)
}

/// Identifies the part at `address` by the spec's read-only id reads.
pub fn identify<B: I2c>(bus: &mut B, delay: &mut impl DelayNs, address: u8) -> Identity {
    let silent = || Identity::unknown(address, "no answer to the id read".into());
    match address {
        0x28 | 0x29 => {
            if let Some(ids) = read(bus, address, &[0x00], 4) {
                if ids == [0xA0, 0xFB, 0x32, 0x0F] {
                    return Identity::known(address, "bno055", "a0 fb 32 0f".into());
                }
                if ids[0] == 0xA0 {
                    return Identity::known(address, "bno055", format!("a0, inner ids {:02x?}", &ids[1..]));
                }
            }
            if address == 0x28 {
                return silent();
            }
            match read(bus, address, &[0x01, 0x0F], 2).map(|word| u16::from_be_bytes([word[0], word[1]])) {
                Some(0xEACC) => Identity::known(address, "vl53l1x", "model eacc".into()),
                Some(0xEBAA) => Identity::known(address, "vl53l4cx", "model ebaa (or a vl53l4cd)".into()),
                Some(model) => Identity::unknown(address, format!("model {model:04x}")),
                None => silent(),
            }
        }
        // the INA226's straps to GND or VS, and A0 to SCL (to SDA it reaches 0x42 and 0x46, the u-blox's and the
        // BMP581's); the INA3221's A0 to GND, VS or SCL (the same maker id, its own die): 0x43 is also where an INA3221
        // whose A0 pad is left open and follows SCL answers
        0x40 | 0x41 | 0x43 | 0x44 | 0x45 => {
            let maker = read(bus, address, &[0xFE], 2).map(|word| u16::from_be_bytes([word[0], word[1]]));
            let die = read(bus, address, &[0xFF], 2).map(|word| u16::from_be_bytes([word[0], word[1]]));
            match (maker, die) {
                (Some(0x5449), Some(die)) if die & 0xFFF0 == 0x2260 => {
                    Identity::known(address, "ina226", format!("ti, die {die:04x}"))
                }
                (Some(0x5449), Some(0x3220)) if address <= 0x43 => {
                    Identity::known(address, "ina3221", "ti, die 3220".into())
                }
                (Some(maker), Some(die)) => Identity::unknown(address, format!("maker {maker:04x} die {die:04x}")),
                _ => silent(),
            }
        }
        0x68 | 0x69 => match read(bus, address, &[0x00], 4) {
            Some(bytes) if bytes[2] == 0x43 => Identity::known(address, "bmi323", "chip id 43".into()),
            Some(bytes) => Identity::unknown(address, format!("chip id {:02x} past the dummy bytes", bytes[2])),
            None => silent(),
        },
        0x6A | 0x6B => one_byte(bus, address, 0x0F, &[(0x6C, "lsm6dso32")]),
        0x76 | 0x77 => one_byte(bus, address, 0xD0, &[(0x58, "bmp280"), (0x60, "bme280")]),
        0x46 | 0x47 => one_byte(bus, address, 0x01, &[(0x50, "bmp581")]),
        0x14 | 0x15 => match read(bus, address, &[0x00], 3) {
            Some(bytes) if bytes[2] == 0x33 => Identity::known(address, "bmm350", "chip id 33".into()),
            Some(bytes) => Identity::unknown(address, format!("chip id {:02x} past the dummy bytes", bytes[2])),
            None => silent(),
        },
        0x53 | 0x1D => one_byte(bus, address, 0x00, &[(0xE5, "adxl375")]),
        0x63 => icp10111(bus, address),
        0x25 => sdp8xx(bus, delay, address),
        0x42 => Identity::unknown(address, "a u-blox's i2c port: not probed".into()),
        _ => Identity::unknown(address, "not in the table".into()),
    }
}

/// A part known by one id byte at `register`.
fn one_byte<B: I2c>(bus: &mut B, address: u8, register: u8, ids: &[(u8, &'static str)]) -> Identity {
    match read(bus, address, &[register], 1) {
        Some(byte) => match ids.iter().find(|(id, _)| *id == byte[0]) {
            Some((id, part)) => Identity::known(address, part, format!("id {id:02x}")),
            None => Identity::unknown(address, format!("register {register:02x} reads {:02x}", byte[0])),
        },
        None => Identity::unknown(address, "no answer to the id read".into()),
    }
}

/// The ICP-10111: command EF C8, a 16-bit word and its CRC, the low six bits 0x08.
fn icp10111<B: I2c>(bus: &mut B, address: u8) -> Identity {
    let mut frame = [0u8; 3];
    if bus.write(address, &drivers::icp10111::READ_ID).is_err() || bus.read(address, &mut frame).is_err() {
        return Identity::unknown(address, "no answer to the id read".into());
    }
    let word = u16::from_be_bytes([frame[0], frame[1]]);
    if sensirion_crc8(frame[0], frame[1]) != frame[2] {
        return Identity::unknown(address, format!("id {word:04x} with a bad crc"));
    }
    if word & drivers::icp10111::IDENTITY_MASK == drivers::icp10111::IDENTITY {
        Identity::known(address, "icp10111", format!("id {word:04x}, crc ok"))
    } else {
        Identity::unknown(address, format!("id {word:04x}"))
    }
}

/// Whether every word of `frame` (two bytes and a CRC each) carries its CRC.
fn crcs_ok(frame: &[u8]) -> bool {
    frame
        .chunks(3)
        .all(|word| word.len() == 3 && sensirion_crc8(word[0], word[1]) == word[2])
}

/// The SDP8xx, named for its flight driver (`sdp810`, which runs every SDP8xx): a CRC-valid frame if it streams;
/// else the stop, then the product id (36 7C, E1 02) with its six CRCs, its variant from the driver's table.
fn sdp8xx<B: I2c>(bus: &mut B, delay: &mut impl DelayNs, address: u8) -> Identity {
    let mut frame = [0u8; 9];
    if bus.read(address, &mut frame).is_ok() && frame != [0xFF; 9] && crcs_ok(&frame) {
        return Identity::known(address, "sdp810", "streaming, crcs ok".into());
    }
    let _ = bus.write(address, &drivers::sdp810::COMMAND_STOP);
    delay.delay_ms(1);
    let mut product = [0u8; 18];
    let asked = bus
        .write(address, &[0x36, 0x7C])
        .and_then(|()| bus.write(address, &[0xE1, 0x02]));
    if asked.is_err() || bus.read(address, &mut product).is_err() {
        return Identity::unknown(address, "no answer to the product id".into());
    }
    if !crcs_ok(&product) {
        return Identity::unknown(address, "product id with a bad crc".into());
    }
    let number = u32::from_be_bytes([product[0], product[1], product[3], product[4]]);
    let variant = drivers::sdp810::PRODUCTS
        .iter()
        .find(|(known, ..)| *known == number)
        .map_or(String::new(), |(_, name, _)| format!(" {name}"));
    Identity::known(address, "sdp810", format!("product {number:08x}{variant}, crcs ok"))
}

/// The id reads at each address a wandering part answered at ([`Report::wandering`]), until one names it: its address
/// changes between transactions, so a read lands by luck.
pub const WANDER_TRIES: usize = 8;

/// The id reads at each found address: a part that names itself in only some of them answers by turns (an address
/// strap floating that happened to hold for both scans).
pub const STEADY_READS: usize = 8;

/// What an I2C probe found: the lines, the two scans, each address identified.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// SDA (wire 4) read high.
    pub sda_high: bool,
    /// SCL (wire 5) read high.
    pub scl_high: bool,
    /// A line was low and the 9-clock bus clear was sent.
    pub cleared: bool,
    /// The addresses that answered both scans.
    pub found: Vec<u8>,
    /// The addresses that answered one scan only.
    pub ghosts: Vec<u8>,
    /// Each found address identified.
    pub identities: Vec<Identity>,
    /// When nothing answered: the addresses that answered both scans with SDA and SCL crossed (wire 5 as SDA, wire 4
    /// as SCL), a part wired the wrong way round.
    pub crossed: Vec<u8>,
    /// The found addresses whose part named itself in only some of its [`STEADY_READS`] id reads, with how many.
    pub unsteady: Vec<(u8, usize)>,
    /// A scan failed and SDA and SCL followed each other when each was driven low: the wires touch (a tight header's
    /// sleeves; MEASURED on the operator's SDP810, whose scans stopped "bus busy" while both lines idled high).
    pub bridged: bool,
}

impl Report {
    /// The lines found low, with their wires.
    fn low_lines(&self) -> Vec<(u8, &'static str)> {
        [(4, "sda", self.sda_high), (5, "scl", self.scl_high)]
            .into_iter()
            .filter(|(_, _, high)| !high)
            .map(|(wire, name, _)| (wire, name))
            .collect()
    }

    /// The addresses answered once each when nothing answered steadily and more than one did: the one part on the
    /// cable changes its address between transactions, a floating address strap (an INA3221's A0 that follows SCL
    /// answers at 0x40 and 0x43 by turns). None for a steady part, with or without a stray answer beside it.
    pub fn wandering(&self) -> Option<Vec<u8>> {
        (self.found.is_empty() && self.ghosts.len() > 1).then(|| self.ghosts.clone())
    }

    /// The result page's lines.
    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        let low = self.low_lines();
        if low.is_empty() {
            lines.push(if self.cleared {
                "lines high (after a clear)".into()
            } else {
                "lines high".into()
            });
        } else {
            lines.extend(low.iter().map(|(wire, name)| format!("{name} low: wire {wire}?")));
            return lines;
        }
        if self.bridged {
            lines.push("sda and scl bridged:".into());
            lines.push("wires 4 and 5 touch".into());
            return lines;
        }
        if self.found.is_empty() {
            lines.push("nothing answered".into());
        }
        if !self.crossed.is_empty() {
            let crossed: Vec<String> = self.crossed.iter().map(|address| format!("{address:02x}")).collect();
            lines.push(format!("crossed, {} answers:", crossed.join(" ")));
            lines.push("swap wires 4 and 5".into());
        }
        for identity in &self.identities {
            lines.push(format!("0x{:02x} {}", identity.address, identity.part.unwrap_or("?")));
            lines.push(format!("  {}", identity.detail));
        }
        if !self.ghosts.is_empty() {
            let ghosts: Vec<String> = self.ghosts.iter().map(|address| format!("{address:02x}")).collect();
            lines.push(format!("once only: {}", ghosts.join(" ")));
        }
        lines.extend(
            self.unsteady
                .iter()
                .map(|(address, named)| format!("0x{address:02x} named {named} of {STEADY_READS}")),
        );
        if self.wandering().is_some() || !self.unsteady.is_empty() {
            lines.push("address strap floating?".into());
        }
        lines
    }

    /// The result lines (doc/specs/proper.md "Results"): `result;probe;i2c;<part>;<address>;<verdict>;<reasons>`, one
    /// per address, or one saying why there is none.
    pub fn result_lines(&self) -> Vec<String> {
        let low = self.low_lines();
        if !low.is_empty() {
            let why: Vec<String> = low
                .iter()
                .map(|(wire, name)| format!("{name} low (wire {wire})"))
                .collect();
            return vec![format!("result;probe;i2c;;;reject;{}", why.join(", "))];
        }
        if self.bridged {
            return vec!["result;probe;i2c;;;reject;sda and scl bridged: wires 4 and 5 touch".into()];
        }
        if let Some(seen) = self.wandering() {
            let seen: Vec<String> = seen.iter().map(|address| format!("0x{address:02x}")).collect();
            let why = format!("answers wander ({}): an address strap floating?", seen.join(" "));
            return vec![match self.identities.iter().find(|identity| identity.part.is_some()) {
                Some(named) => format!(
                    "result;probe;i2c;{};0x{:02x};reject;{why} {}",
                    named.part.unwrap_or("?"),
                    named.address,
                    named.detail
                ),
                None => format!("result;probe;i2c;;;reject;{why}"),
            }];
        }
        if !self.crossed.is_empty() {
            let crossed: Vec<String> = self.crossed.iter().map(|address| format!("0x{address:02x}")).collect();
            return vec![format!(
                "result;probe;i2c;;;reject;sda and scl swapped: {} answers with wires 4 and 5 crossed",
                crossed.join(" ")
            )];
        }
        if self.identities.is_empty() {
            return vec!["result;probe;i2c;;;none;nothing answered".into()];
        }
        self.identities
            .iter()
            .map(|identity| {
                let (part, verdict) = identity.part.map_or(("?", "unknown"), |part| (part, "pass"));
                match self.unsteady.iter().find(|(address, _)| *address == identity.address) {
                    Some((address, named)) => format!(
                        "result;probe;i2c;{part};0x{address:02x};reject;named by {named} of {STEADY_READS} id reads: \
                         an address strap floating? {}",
                        identity.detail
                    ),
                    None => format!(
                        "result;probe;i2c;{part};0x{:02x};{verdict};{}",
                        identity.address, identity.detail
                    ),
                }
            })
            .collect()
    }

    /// What the probe proves of the checklist: a known part's acknowledge proves its ground, supply, SDA and SCL (it
    /// answered, so it is powered and both lines reach it); a line low refutes its wire.
    pub fn proofs(&self) -> Vec<(u8, Result<String, String>)> {
        let low = self.low_lines();
        if !low.is_empty() {
            return low
                .into_iter()
                .map(|(wire, name)| (wire, Err(format!("{name} low"))))
                .collect();
        }
        if !self.crossed.is_empty() {
            return vec![(4, Err("on scl".into())), (5, Err("on sda".into()))];
        }
        if self.bridged {
            return vec![(4, Err("bridged to scl".into())), (5, Err("bridged to sda".into()))];
        }
        let Some(known) = self.identities.iter().find(|identity| identity.part.is_some()) else {
            return Vec::new();
        };
        let ack = format!("ack 0x{:02x}", known.address);
        vec![
            (2, Ok("ack".into())),
            (3, Ok("ack".into())),
            (4, Ok(ack.clone())),
            (5, Ok(ack)),
        ]
    }
}

/// One SPI id read: the frame sent, the answer's place in it, the identity it reads on its part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpiId {
    /// The frame: the register with the read bit, then the dummy and data bytes clocked in.
    pub frame: &'static [u8],
    /// The answer byte's index in the frame.
    pub at: usize,
    /// The identity the part answers.
    pub identity: u8,
    /// The part.
    pub part: &'static str,
}

/// The spec's SPI id reads, in its order: WHO_AM_I, CHIP_ID, CHIP_ID, CHIP_ID after its dummy byte, DEVID.
pub const SPI_IDS: [SpiId; 5] = [
    SpiId {
        frame: &[0x8F, 0x00],
        at: 1,
        identity: 0x6C,
        part: "lsm6dso32",
    },
    SpiId {
        frame: &[0xD0, 0x00],
        at: 1,
        identity: 0x58,
        part: "bmp280",
    },
    SpiId {
        frame: &[0x81, 0x00],
        at: 1,
        identity: 0x50,
        part: "bmp581",
    },
    SpiId {
        frame: &[0x80, 0x00, 0x00],
        at: 2,
        identity: 0x43,
        part: "bmi323",
    },
    SpiId {
        frame: &[0x80, 0x00],
        at: 1,
        identity: 0xE5,
        part: "adxl375",
    },
];

/// What the SPI probe found on the chip select.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SpiReport {
    /// Each id read's answer, in [`SPI_IDS`]' order (None: the transfer failed).
    pub answers: Vec<Option<u8>>,
    /// The part whose id read answered its identity.
    pub part: Option<&'static str>,
}

/// The SPI id reads on `device` (its chip select, mode and clock as the caller made them).
pub fn identify_spi<D: SpiDevice>(device: &mut D) -> SpiReport {
    let answers: Vec<Option<u8>> = SPI_IDS
        .iter()
        .map(|id| {
            let mut frame = [0u8; 3];
            let frame = &mut frame[..id.frame.len()];
            frame.copy_from_slice(id.frame);
            device.transfer_in_place(frame).ok().map(|()| frame[id.at])
        })
        .collect();
    let part = SPI_IDS
        .iter()
        .zip(&answers)
        .find(|(id, answer)| **answer == Some(id.identity))
        .map(|(id, _)| id.part);
    SpiReport { answers, part }
}

impl SpiReport {
    /// A bus where every read answered the same idle byte, as the drivers name it.
    fn silence(&self) -> Option<(u8, &'static str)> {
        let first = (*self.answers.first()?)?;
        if !self.answers.iter().all(|answer| *answer == Some(first)) {
            return None;
        }
        match first {
            0x00 => Some((7, "00: cs not asserting, or unpowered")),
            0xFF => Some((6, "ff: nothing drives miso")),
            _ => None,
        }
    }

    /// Each read as `8f -> 6c`.
    fn reads(&self) -> Vec<String> {
        SPI_IDS
            .iter()
            .zip(&self.answers)
            .map(|(id, answer)| {
                let answer = answer.map_or("failed".to_string(), |byte| format!("{byte:02x}"));
                format!("{:02x} -> {answer}", id.frame[0])
            })
            .collect()
    }

    /// The result page's lines.
    pub fn lines(&self) -> Vec<String> {
        let mut lines = match (self.part, self.silence()) {
            (Some(part), _) => vec![format!("cs 7 {part}")],
            (None, Some((_, why))) => vec!["nothing answered:".into(), why.into()],
            (None, None) => vec!["no part of ours".into()],
        };
        lines.extend(self.reads().into_iter().map(|read| format!("  {read}")));
        lines
    }

    /// The result line (crate::probe's `result;...` shape, the chip select for the address).
    pub fn result_lines(&self) -> Vec<String> {
        let reads = self.reads().join(", ");
        vec![match (self.part, self.silence()) {
            (Some(part), _) => format!("result;probe;spi;{part};cs7;pass;{reads}"),
            (None, Some((_, why))) => format!("result;probe;spi;;cs7;none;{why}"),
            (None, None) => format!("result;probe;spi;;cs7;unknown;{reads}"),
        }]
    }

    /// What the probe proves of the SPI checklist: a part's identity read proves its supply and all four bus wires;
    /// an idle 0x00 refutes CS (wire 7), an idle 0xFF MISO (wire 6).
    pub fn proofs(&self) -> Vec<(u8, Result<String, String>)> {
        if let Some(part) = self.part {
            let evidence = format!("{part} id");
            return [2, 3, 4, 5, 6, 7].map(|wire| (wire, Ok(evidence.clone()))).to_vec();
        }
        self.silence()
            .map_or(Vec::new(), |(wire, why)| vec![(wire, Err(why.to_string()))])
    }
}

/// The dual-mode parts' address pairs, by their SDO (or ALT ADDRESS, or A0) strap: one address for each level. The
/// INA226 and the INA3221 share theirs (A0 to GND or VS; the INA226's A1 to GND).
pub const PAIRS: [(u8, u8, &str); 7] = [
    (0x6A, 0x6B, "lsm6dso32"),
    (0x40, 0x41, "ina226/3221"),
    (0x68, 0x69, "bmi323"),
    (0x76, 0x77, "bmp280"),
    (0x46, 0x47, "bmp581"),
    (0x14, 0x15, "bmm350"),
    (0x53, 0x1D, "adxl375"),
];

/// The strap test's verdict (doc/specs/proper.md "I2C" step 4): the addresses that answered with SDO driven low and
/// driven high (the parts read the strap at every transaction: no replug). Two addresses of one pair prove wire 6
/// reaches the part's SDO; the screen's lines and the proof (or why not) for wire 6.
pub fn strap_report(low: &[u8], high: &[u8]) -> (Vec<String>, Result<String, String>) {
    let hex = |addresses: &[u8]| {
        let list: Vec<String> = addresses.iter().map(|address| format!("{address:02x}")).collect();
        if list.is_empty() { "none".into() } else { list.join(" ") }
    };
    let mut lines = vec![format!("sdo low:  {}", hex(low)), format!("sdo high: {}", hex(high))];
    let proven = PAIRS.iter().find(|(first, second, _)| {
        (low.contains(first) && high.contains(second)) || (low.contains(second) && high.contains(first))
    });
    let verdict = match proven {
        Some((first, second, part)) => {
            lines.push(format!("{part}: sdo proven"));
            Ok(format!("strap {first:02x}/{second:02x}"))
        }
        None if low.is_empty() || high.is_empty() => {
            lines.push("nothing at one level".into());
            Err("no answer at a level".into())
        }
        None if low == high => {
            lines.push("the same either way:".into());
            lines.push("sdo not on wire 6?".into());
            Err("sdo ignored".into())
        }
        None => {
            lines.push("no strap pair of ours".into());
            Err("no pair".into())
        }
    };
    (lines, verdict)
}

/// An `expect=` pattern: two hex digits a byte, `.` any nibble (`..6c`).
///
/// Errors: an odd count, or a character that is neither.
pub fn pattern(text: &str) -> Result<Vec<(u8, u8)>, String> {
    if text.is_empty() || !text.len().is_multiple_of(2) {
        return Err(format!("expect= takes two characters a byte, not {text}"));
    }
    let nibble = |character: char| match character {
        '.' => Ok((0, 0)),
        _ => character
            .to_digit(16)
            .map(|digit| (0xF, digit as u8))
            .ok_or(format!("expect= takes hex digits and ., not {character}")),
    };
    let characters: Vec<char> = text.chars().collect();
    characters
        .chunks(2)
        .map(|pair| {
            let ((high_mask, high), (low_mask, low)) = (nibble(pair[0])?, nibble(pair[1])?);
            Ok((high_mask << 4 | low_mask, high << 4 | low))
        })
        .collect()
}

/// Whether `bytes` match the pattern (masks and values, byte for byte, the same length).
pub fn matches(pattern: &[(u8, u8)], bytes: &[u8]) -> bool {
    pattern.len() == bytes.len()
        && pattern
            .iter()
            .zip(bytes)
            .all(|((mask, value), byte)| byte & mask == *value)
}

#[cfg(test)]
mod tests {
    use super::*;
    use drivers::mock::MockBus;

    /// Identify `address` over a scripted bus, every step consumed.
    fn identified(mock: &MockBus, address: u8) -> Identity {
        let identity = identify(&mut mock.clone(), &mut mock.delay(), address);
        mock.done();
        identity
    }

    #[test]
    fn two_scans_keep_only_what_answered_both() {
        assert_eq!(both(&[0x63, 0x76, 0x29], &[0x29, 0x63]), [0x29, 0x63]);
        // NEGATIVE: a ghost in one scan, nothing at all
        assert!(both(&[0x10], &[0x11]).is_empty());
        assert!(both(&[], &[0x63]).is_empty());
    }

    #[test]
    fn a_bno055_is_known_by_its_four_ids_first_at_0x29() {
        let mock = MockBus::new();
        mock.expect_write_read(0x29, &[0x00], &[0xA0, 0xFB, 0x32, 0x0F]);
        assert_eq!(identified(&mock, 0x29).part, Some("bno055"), "no 16-bit read follows");
        let mock = MockBus::new();
        mock.expect_write_read(0x28, &[0x00], &[0xA0, 0xFB, 0x32, 0x0F]);
        assert_eq!(identified(&mock, 0x28).part, Some("bno055"));
    }

    #[test]
    fn a_vl53_at_0x29_is_read_only_after_the_bno055_s_register() {
        for (model, part) in [([0xEA, 0xCC], "vl53l1x"), ([0xEB, 0xAA], "vl53l4cx")] {
            let mock = MockBus::new();
            mock.expect_write_read(0x29, &[0x00], &[0x00, 0x00, 0x00, 0x00])
                .expect_write_read(0x29, &[0x01, 0x0F], &model);
            assert_eq!(identified(&mock, 0x29).part, Some(part));
        }
        // NEGATIVE: a model id we do not know
        let mock = MockBus::new();
        mock.expect_write_read(0x29, &[0x00], &[0x12, 0, 0, 0])
            .expect_write_read(0x29, &[0x01, 0x0F], &[0x12, 0x34]);
        assert_eq!(identified(&mock, 0x29), Identity::unknown(0x29, "model 1234".into()));
    }

    #[test]
    fn an_ina226_needs_both_its_maker_and_its_die() {
        let mock = MockBus::new();
        mock.expect_write_read(0x40, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x40, &[0xFF], &[0x22, 0x61]);
        assert_eq!(identified(&mock, 0x40).part, Some("ina226"), "either die revision");
        // the INA3221 shares the maker id and its A0 straps, on its own die
        let mock = MockBus::new();
        mock.expect_write_read(0x41, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x41, &[0xFF], &[0x32, 0x20]);
        assert_eq!(identified(&mock, 0x41).part, Some("ina3221"));
        // NEGATIVE: another TI die (an INA228's); the INA3221's die at an address its straps never reach
        let mock = MockBus::new();
        mock.expect_write_read(0x40, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x40, &[0xFF], &[0x22, 0x81]);
        assert_eq!(identified(&mock, 0x40).part, None);
        let mock = MockBus::new();
        mock.expect_write_read(0x44, &[0xFE], &[0x54, 0x49])
            .expect_write_read(0x44, &[0xFF], &[0x32, 0x20]);
        assert_eq!(identified(&mock, 0x44).part, None);
    }

    #[test]
    fn the_dummy_byte_parts_are_read_past_their_dummies() {
        let mock = MockBus::new();
        mock.expect_write_read(0x69, &[0x00], &[0xFF, 0xFF, 0x43, 0x00]);
        assert_eq!(identified(&mock, 0x69).part, Some("bmi323"));
        let mock = MockBus::new();
        mock.expect_write_read(0x14, &[0x00], &[0x00, 0x00, 0x33]);
        assert_eq!(identified(&mock, 0x14).part, Some("bmm350"));
        // NEGATIVE: the first-bring-up mistake, the dummy byte taken for the id
        let mock = MockBus::new();
        mock.expect_write_read(0x68, &[0x00], &[0x43, 0x00, 0x00, 0x00]);
        assert_eq!(identified(&mock, 0x68).part, None);
    }

    #[test]
    fn one_byte_parts_and_their_neighbours() {
        let cases: [(u8, u8, u8, Option<&str>); 6] = [
            (0x6A, 0x0F, 0x6C, Some("lsm6dso32")),
            (0x76, 0xD0, 0x58, Some("bmp280")),
            (0x77, 0xD0, 0x60, Some("bme280")),
            (0x47, 0x01, 0x50, Some("bmp581")),
            (0x53, 0x00, 0xE5, Some("adxl375")),
            (0x76, 0xD0, 0x55, None),
        ];
        for (address, register, id, part) in cases {
            let mock = MockBus::new();
            mock.expect_write_read(address, &[register], &[id]);
            assert_eq!(identified(&mock, address).part, part, "{address:02x} {id:02x}");
        }
    }

    #[test]
    fn an_icp10111_is_known_by_its_id_and_crc() {
        let mock = MockBus::new();
        let crc = sensirion_crc8(0x00, 0x48);
        mock.expect_write(0x63, &[0xEF, 0xC8])
            .expect_read(0x63, &[0x00, 0x48, crc]);
        let identity = identified(&mock, 0x63);
        assert_eq!(identity.part, Some("icp10111"));
        assert_eq!(identity.detail, "id 0048, crc ok");
        // NEGATIVE: the right id with a bad crc is not taken
        let mock = MockBus::new();
        mock.expect_write(0x63, &[0xEF, 0xC8])
            .expect_read(0x63, &[0x00, 0x48, crc ^ 1]);
        assert_eq!(identified(&mock, 0x63).detail, "id 0048 with a bad crc");
    }

    #[test]
    fn an_sdp8xx_is_known_streaming_or_by_its_product_id() {
        // streaming: a crc-valid frame
        let mut frame = Vec::new();
        for (high, low) in [(0x01, 0x02), (0x03, 0x04), (0x00, 0x3C)] {
            frame.extend([high, low, sensirion_crc8(high, low)]);
        }
        let mock = MockBus::new();
        mock.expect_read(0x25, &frame);
        assert_eq!(identified(&mock, 0x25).detail, "streaming, crcs ok");
        // idle: no frame, so the stop, the two commands and the product id with six crcs
        let mut product = Vec::new();
        for (high, low) in [(0x03, 0x02), (0x0A, 0x00), (0, 1), (0, 2), (0, 3), (0, 4)] {
            product.extend([high, low, sensirion_crc8(high, low)]);
        }
        let mock = MockBus::new();
        mock.expect_read(0x25, &[0xFF; 9])
            .expect_write(0x25, &[0x3F, 0xF9])
            .expect_delay_ms(1)
            .expect_write(0x25, &[0x36, 0x7C])
            .expect_write(0x25, &[0xE1, 0x02])
            .expect_read(0x25, &product);
        assert_eq!(identified(&mock, 0x25).detail, "product 03020a00, crcs ok");
        // the operator's part: its variant named from the driver's table, the part the flight driver's
        let mut product = Vec::new();
        for (high, low) in [(0x03, 0x02), (0x0A, 0x01), (0, 1), (0, 2), (0, 3), (0, 4)] {
            product.extend([high, low, sensirion_crc8(high, low)]);
        }
        let mock = MockBus::new();
        mock.expect_read(0x25, &[0xFF; 9])
            .expect_write(0x25, &[0x3F, 0xF9])
            .expect_delay_ms(1)
            .expect_write(0x25, &[0x36, 0x7C])
            .expect_write(0x25, &[0xE1, 0x02])
            .expect_read(0x25, &product);
        let identity = identified(&mock, 0x25);
        assert_eq!(
            (identity.part, identity.detail.as_str()),
            (Some("sdp810"), "product 03020a01 sdp810-500pa, crcs ok")
        );
    }

    #[test]
    fn an_address_out_of_the_table_or_silent_is_said_so() {
        let mock = MockBus::new();
        assert_eq!(identified(&mock, 0x50).detail, "not in the table");
        assert_eq!(identified(&mock, 0x42).part, None, "a u-blox is never probed");
        // NEGATIVE: a NAK at the id read
        let mock = MockBus::new();
        mock.expect_write_read(0x6A, &[0x0F], &[0]).then_fail();
        assert_eq!(identified(&mock, 0x6A).detail, "no answer to the id read");
    }

    /// The ICP-10111 found as the first board's probe would find it.
    fn icp_report() -> Report {
        Report {
            sda_high: true,
            scl_high: true,
            cleared: false,
            found: vec![0x63],
            ghosts: vec![0x12],
            identities: vec![Identity::known(0x63, "icp10111", "id 0048, crc ok".into())],
            crossed: Vec::new(),
            unsteady: Vec::new(),
            bridged: false,
        }
    }

    #[test]
    fn a_report_shows_each_part_and_proves_its_wires() {
        let report = icp_report();
        assert_eq!(
            report.lines(),
            ["lines high", "0x63 icp10111", "  id 0048, crc ok", "once only: 12"]
        );
        assert_eq!(
            report.result_lines(),
            ["result;probe;i2c;icp10111;0x63;pass;id 0048, crc ok"]
        );
        let proofs = report.proofs();
        assert_eq!(proofs.len(), 4);
        assert_eq!(proofs[2], (4, Ok("ack 0x63".into())));
        assert!(
            report
                .lines()
                .iter()
                .all(|line| line.chars().count() <= crate::screen::COLUMNS)
        );
    }

    #[test]
    fn a_low_line_refutes_its_wire_and_nothing_is_scanned() {
        let report = Report {
            sda_high: false,
            scl_high: true,
            cleared: true,
            ..Report::default()
        };
        assert_eq!(report.lines(), ["sda low: wire 4?"]);
        assert_eq!(report.result_lines(), ["result;probe;i2c;;;reject;sda low (wire 4)"]);
        assert_eq!(report.proofs(), [(4, Err("sda low".into()))]);
        // NEGATIVE: an empty bus proves nothing and says so
        let empty = Report {
            sda_high: true,
            scl_high: true,
            ..Report::default()
        };
        assert_eq!(empty.lines(), ["lines high", "nothing answered"]);
        assert!(empty.proofs().is_empty());
        // a part that answers only with SDA and SCL crossed refutes both wires
        let crossed = Report {
            crossed: vec![0x40],
            ..empty.clone()
        };
        assert_eq!(
            crossed.lines(),
            [
                "lines high",
                "nothing answered",
                "crossed, 40 answers:",
                "swap wires 4 and 5"
            ]
        );
        assert_eq!(
            crossed.result_lines(),
            ["result;probe;i2c;;;reject;sda and scl swapped: 0x40 answers with wires 4 and 5 crossed"]
        );
        assert_eq!(crossed.proofs(), [(4, Err("on scl".into())), (5, Err("on sda".into()))]);
        // NEGATIVE: SDA and SCL bridged (both idle high, a scan stops): the wires named, nothing else claimed
        let bridged = Report {
            sda_high: true,
            scl_high: true,
            bridged: true,
            ..Report::default()
        };
        assert_eq!(
            bridged.lines(),
            ["lines high", "sda and scl bridged:", "wires 4 and 5 touch"]
        );
        assert_eq!(
            bridged.result_lines(),
            ["result;probe;i2c;;;reject;sda and scl bridged: wires 4 and 5 touch"]
        );
        assert_eq!(
            bridged.proofs(),
            [(4, Err("bridged to scl".into())), (5, Err("bridged to sda".into()))]
        );
        // an INA3221 whose A0 floats answers at 0x40 and 0x43 by turns, never twice at one
        let wandering = Report {
            ghosts: vec![0x40, 0x43],
            ..empty.clone()
        };
        assert_eq!(
            wandering.lines(),
            [
                "lines high",
                "nothing answered",
                "once only: 40 43",
                "address strap floating?"
            ]
        );
        assert_eq!(
            wandering.result_lines(),
            ["result;probe;i2c;;;reject;answers wander (0x40 0x43): an address strap floating?"]
        );
        // its id read again until it named the part: named, and still rejected
        let named = Report {
            identities: vec![Identity::known(0x40, "ina3221", "ti, die 3220".into())],
            ..wandering.clone()
        };
        assert_eq!(
            named.result_lines(),
            [
                "result;probe;i2c;ina3221;0x40;reject;answers wander (0x40 0x43): an address strap floating? ti, die 3220"
            ]
        );
        assert!(named.lines().contains(&"0x40 ina3221".to_string()));
        // found in both scans, yet named by only some of its id reads: rejected the same
        let unsteady = Report {
            found: vec![0x40],
            identities: vec![Identity::known(0x40, "ina3221", "ti, die 3220".into())],
            unsteady: vec![(0x40, 5)],
            ..empty.clone()
        };
        assert_eq!(
            unsteady.result_lines(),
            ["result;probe;i2c;ina3221;0x40;reject;named by 5 of 8 id reads: an address strap floating? ti, die 3220"]
        );
        assert_eq!(&unsteady.lines()[3..], ["0x40 named 5 of 8", "address strap floating?"]);
        // NEGATIVE: three steady parts (a SEN0697), a steady part beside a stray answer (the first board's ICP-10111
        // and 0x12), and one stray answer alone, are no wandering
        assert_eq!(icp_report().wandering(), None);
        let steady = Report {
            found: vec![0x15, 0x47, 0x69],
            ..empty.clone()
        };
        assert_eq!(steady.wandering(), None);
        let stray = Report {
            ghosts: vec![0x50],
            ..empty.clone()
        };
        assert_eq!(stray.wandering(), None);
        // an unknown answer is reported, and proves nothing either
        let unknown = Report {
            sda_high: true,
            scl_high: true,
            found: vec![0x50],
            identities: vec![Identity::unknown(0x50, "not in the table".into())],
            ..Report::default()
        };
        assert_eq!(
            unknown.result_lines(),
            ["result;probe;i2c;?;0x50;unknown;not in the table"]
        );
        assert!(unknown.proofs().is_empty());
    }

    #[test]
    fn the_straps_prove_sdo_by_two_addresses_of_one_pair() {
        let (lines, verdict) = strap_report(&[0x6A], &[0x6B]);
        assert_eq!(lines, ["sdo low:  6a", "sdo high: 6b", "lsm6dso32: sdo proven"]);
        assert_eq!(verdict, Ok("strap 6a/6b".into()));
        // the ADXL375's strap runs the other way (ALT ADDRESS high is the lower address)
        assert!(strap_report(&[0x53], &[0x1D]).1.is_ok());
        // a second part on the bus does not spoil it
        assert!(strap_report(&[0x28, 0x76], &[0x28, 0x77]).1.is_ok());
        // an INA226's or INA3221's A0 on wire 6
        let (lines, verdict) = strap_report(&[0x40], &[0x41]);
        assert_eq!(lines[2], "ina226/3221: sdo proven");
        assert_eq!(verdict, Ok("strap 40/41".into()));
    }

    #[test]
    fn the_straps_say_why_sdo_is_not_proven() {
        // NEGATIVE: the same address both times, nothing at one level, a pair that is not ours
        assert_eq!(strap_report(&[0x6A], &[0x6A]).1, Err("sdo ignored".into()));
        assert_eq!(strap_report(&[0x6A], &[]).1, Err("no answer at a level".into()));
        assert_eq!(strap_report(&[0x10], &[0x11]).1, Err("no pair".into()));
        let (lines, _) = strap_report(&[0x6A], &[0x6A]);
        assert!(lines.iter().all(|line| line.chars().count() <= crate::screen::COLUMNS));
    }

    #[test]
    fn expect_patterns_match_byte_for_byte_with_dot_nibbles() {
        let any_6c = pattern("..6c").expect("a pattern");
        assert!(matches(&any_6c, &[0x12, 0x6C]));
        assert!(matches(&pattern("E5").expect("upper case"), &[0xE5]));
        assert!(matches(&pattern("a.").expect("half"), &[0xAF]));
        // NEGATIVE: a byte off, a length off, a bad pattern
        assert!(!matches(&any_6c, &[0x12, 0x6D]));
        assert!(!matches(&any_6c, &[0x6C]));
        assert!(pattern("6").is_err());
        assert!(pattern("zz").is_err());
        assert!(pattern("").is_err());
    }

    /// A scripted SPI part: the byte it answers at each read's answer place, by the read's first byte.
    struct SpiPart(Vec<(u8, u8)>);

    impl embedded_hal::spi::ErrorType for SpiPart {
        type Error = core::convert::Infallible;
    }

    impl embedded_hal::spi::SpiDevice for SpiPart {
        fn transaction(&mut self, operations: &mut [embedded_hal::spi::Operation<'_, u8>]) -> Result<(), Self::Error> {
            for operation in operations {
                if let embedded_hal::spi::Operation::TransferInPlace(frame) = operation {
                    let answer = self
                        .0
                        .iter()
                        .find(|(first, _)| *first == frame[0])
                        .map_or(0xFF, |(_, byte)| *byte);
                    let length = frame.len();
                    frame[1..].fill(0);
                    frame[length - 1] = answer;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn an_lsm6dso32_on_spi_is_named_and_proves_every_bus_wire() {
        let report = super::identify_spi(&mut SpiPart(vec![
            (0x8F, 0x6C),
            (0xD0, 0x6C),
            (0x81, 0x00),
            (0x80, 0x00),
        ]));
        assert_eq!(report.part, Some("lsm6dso32"));
        assert_eq!(report.lines()[..2], ["cs 7 lsm6dso32", "  8f -> 6c"]);
        assert_eq!(
            report.result_lines(),
            ["result;probe;spi;lsm6dso32;cs7;pass;8f -> 6c, d0 -> 6c, 81 -> 00, 80 -> 00, 80 -> 00"]
        );
        let proven: Vec<u8> = report
            .proofs()
            .iter()
            .filter(|(_, proof)| proof.is_ok())
            .map(|(wire, _)| *wire)
            .collect();
        assert_eq!(proven, [2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn a_silent_spi_bus_is_classified_as_the_drivers_do() {
        // NEGATIVE: every read 0xFF is MISO undriven; every read 0x00 is CS not asserting
        let floating = super::identify_spi(&mut SpiPart(Vec::new()));
        assert_eq!(floating.part, None);
        assert_eq!(floating.proofs(), [(6, Err("ff: nothing drives miso".to_string()))]);
        assert_eq!(
            floating.result_lines(),
            ["result;probe;spi;;cs7;none;ff: nothing drives miso"]
        );
        let zeros = super::identify_spi(&mut SpiPart(vec![(0x8F, 0), (0xD0, 0), (0x81, 0), (0x80, 0)]));
        assert_eq!(
            zeros.proofs(),
            [(7, Err("00: cs not asserting, or unpowered".to_string()))]
        );
        // a part of nobody's: no proof either way
        let other = super::identify_spi(&mut SpiPart(vec![(0x8F, 0x12)]));
        assert!(other.proofs().is_empty());
        assert_eq!(other.lines()[0], "no part of ours");
    }
}
