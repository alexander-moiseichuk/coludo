//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The buses and the wiring checklist (doc/specs/proper.md "The test cable", "The wiring checklist").
//!
//! Each [`Bus`] gives the J1 wires their roles, from the spec's cable table: which wires it needs and which a part
//! may or may not have (marked `opt`). Once a bus is chosen and the part plugged in, the [`Checklist`] shows each wire
//! with the cable's own colour and its state: `??` while unproven, `ok <evidence>` once proper proved it, `ok` once
//! the operator confirmed it with a push. proper proves here what the INA226 shows: the part draws current, so its
//! ground (wire 2, the part's only one) and its supply (wire 3, or wire 1 for a servo) are in. The bus-level proofs
//! (lines high, an ACK, an id) come with each bus's milestone.

/// What the test wires are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bus {
    /// Try the buses from the safest (doc/specs/proper.md "AUTO").
    Auto,
    /// I2C on wires 4 (SDA) and 5 (SCL).
    I2c,
    /// SPI on wires 4 to 7.
    Spi,
    /// A UART on wires 4 (our TX) and 5 (our RX).
    Uart,
    /// A servo on wires 1, 2 and 9.
    Servo,
    /// Every signal wire left to the pin commands.
    Pins,
}

/// One J1 wire's role on a bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wire {
    /// The J1 wire, 1..9.
    pub number: u8,
    /// Its role on this bus, as the screen names it (`sda`; on the UART the part's pin it goes to, `its rx`).
    pub role: &'static str,
    /// Whether every part on this bus has it (an INT or a reset line is the part's choice).
    pub required: bool,
}

/// A wire every part on the bus has.
const fn required(number: u8, role: &'static str) -> Wire {
    Wire {
        number,
        role,
        required: true,
    }
}

/// A wire some parts on the bus have.
const fn optional(number: u8, role: &'static str) -> Wire {
    Wire {
        number,
        role,
        required: false,
    }
}

/// I2C: the address strap (SDO), CS held high for a dual-mode part, INT and XSHUT/RST where the part has them.
const I2C: &[Wire] = &[
    required(2, "gnd"),
    required(3, "3v3"),
    required(4, "sda"),
    required(5, "scl"),
    optional(6, "sdo"),
    optional(7, "cs"),
    optional(8, "int"),
    optional(9, "rst"),
];

/// SPI: the breakouts' silkscreen names follow the wires (SDA = MOSI, SDO = MISO).
const SPI: &[Wire] = &[
    required(2, "gnd"),
    required(3, "3v3"),
    required(4, "mosi"),
    required(5, "sck"),
    required(6, "miso"),
    required(7, "cs"),
    optional(8, "int"),
];

/// A UART: our TX to the part's RX, the part's TX to our RX, a GNSS's PPS.
const UART: &[Wire] = &[
    required(2, "gnd"),
    required(3, "3v3"),
    // the part's pin each goes to: proper's TX to its RX, proper's RX from its TX ("tx>rx" read as "to tx" on the
    // bench, 2026-10-19)
    required(4, "its rx"),
    required(5, "its tx"),
    optional(6, "pps"),
];

/// A servo: its brown, red and orange.
const SERVO: &[Wire] = &[required(1, "5v"), required(2, "gnd"), required(9, "sig")];

/// The pins: the part's ground and supply, the six signal wires as the commands use them.
const PINS: &[Wire] = &[
    required(2, "gnd"),
    optional(3, "3v3"),
    optional(4, "w4"),
    optional(5, "w5"),
    optional(6, "w6"),
    optional(7, "w7"),
    optional(8, "w8"),
    optional(9, "w9"),
];

/// AUTO: the wires UART and I2C share (4, 5), the rest as the part has them.
const AUTO: &[Wire] = &[
    required(2, "gnd"),
    required(3, "3v3"),
    required(4, "w4"),
    required(5, "w5"),
    optional(6, "w6"),
    optional(7, "w7"),
    optional(8, "w8"),
    optional(9, "w9"),
];

impl Bus {
    /// The buses in the menu's order.
    pub const ALL: [Bus; 6] = [Bus::Auto, Bus::I2c, Bus::Spi, Bus::Uart, Bus::Servo, Bus::Pins];

    /// Its name, on the console (`bus i2c`) and the screen alike: all the screen's words are lower case.
    pub fn name(self) -> &'static str {
        match self {
            Bus::Auto => "auto",
            Bus::I2c => "i2c",
            Bus::Spi => "spi",
            Bus::Uart => "uart",
            Bus::Servo => "servo",
            Bus::Pins => "pins",
        }
    }

    /// The bus a console name means.
    pub fn from_name(name: &str) -> Option<Bus> {
        Bus::ALL.into_iter().find(|bus| bus.name() == name)
    }

    /// Its wires, in J1's order.
    pub fn wires(self) -> &'static [Wire] {
        match self {
            Bus::Auto => AUTO,
            Bus::I2c => I2C,
            Bus::Spi => SPI,
            Bus::Uart => UART,
            Bus::Servo => SERVO,
            Bus::Pins => PINS,
        }
    }

    /// The wire that supplies the part: the 5 V (wire 1) for a servo, the 3.3 V (wire 3) for everything else.
    pub fn supply(self) -> u8 {
        if self == Bus::Servo { 1 } else { 3 }
    }
}

/// The part's current that proves its ground and supply wires: 4 of the INA226's 25 uA steps, above its noise.
pub const PROVEN_UA: i32 = 100;

/// The wire whose current proves the ground.
const GROUND: u8 = 2;

/// Milliamps as the screen shows them: two decimals under 1 mA, one under 100, none above (`0.12mA`, `1.8mA`,
/// `150mA`).
pub fn milliamps(microamps: i32) -> String {
    let milliamps = f64::from(microamps) / 1000.0;
    match microamps.unsigned_abs() {
        0..1_000 => format!("{milliamps:.2}mA"),
        1_000..100_000 => format!("{milliamps:.1}mA"),
        _ => format!("{milliamps:.0}mA"),
    }
}

/// Volts as the screen shows them, from millivolts (`3.29V`).
pub fn volts(millivolts: i32) -> String {
    format!("{:.2}V", f64::from(millivolts) / 1000.0)
}

/// The cable's colours, one name per J1 wire (`cable colour wire=<n> name=<text>`, kept in NVS by the firmware).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Colours {
    /// Wire n's colour at n - 1; empty when not named.
    names: [String; 9],
}

impl Colours {
    /// The colour of wire `number` ('' when not named, or not a J1 wire).
    pub fn get(&self, number: u8) -> &str {
        self.names
            .get(usize::from(number).wrapping_sub(1))
            .map_or("", String::as_str)
    }

    /// Names wire `number`'s colour; false for a wire J1 does not have.
    pub fn set(&mut self, number: u8, name: &str) -> bool {
        match self.names.get_mut(usize::from(number).wrapping_sub(1)) {
            Some(slot) => {
                *slot = name.to_string();
                true
            }
            None => false,
        }
    }
}

/// One wire's state on the list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum State {
    /// Not proven yet: `??`, or `opt` for a wire the part may not have.
    Unproven,
    /// Proven by proper, with the evidence (`1.8mA`).
    Proven(String),
    /// Taken on the operator's word (the push).
    Confirmed,
    /// Shown wrong, with the likely cause (`sda low: wire 4 on the wrong pin?`): a push does not take it, the action
    /// waits for the wire.
    Refuted(String),
}

/// The wiring checklist of one bus.
#[derive(Clone, Debug)]
pub struct Checklist {
    /// The bus.
    bus: Bus,
    /// Each wire's state, in the bus's wire order.
    states: Vec<State>,
}

impl Checklist {
    /// A fresh list: nothing proven yet.
    pub fn new(bus: Bus) -> Checklist {
        Checklist {
            bus,
            states: vec![State::Unproven; bus.wires().len()],
        }
    }

    /// The bus.
    pub fn bus(&self) -> Bus {
        self.bus
    }

    /// A reading of the part's current and its supply's voltage: a current of [`PROVEN_UA`] or more proves the
    /// ground and the supply wire. A proof stands once made (a part may sleep after its start).
    pub fn observe(&mut self, current_ua: i32, supply_mv: i32) {
        if current_ua < PROVEN_UA {
            return;
        }
        let supply = self.bus.supply();
        for (wire, state) in self.bus.wires().iter().zip(&mut self.states) {
            if *state != State::Unproven {
                continue;
            }
            if wire.number == GROUND {
                *state = State::Proven(milliamps(current_ua));
            } else if wire.number == supply {
                *state = State::Proven(volts(supply_mv));
            }
        }
    }

    /// Wire `number` proven by what a bus saw (`ack 0x63`); a wire not on this bus's list is ignored.
    pub fn prove(&mut self, number: u8, evidence: String) {
        if let Some(state) = self.state_mut(number) {
            *state = State::Proven(evidence);
        }
    }

    /// Wire `number` shown wrong, with the likely cause.
    pub fn refute(&mut self, number: u8, hint: String) {
        if let Some(state) = self.state_mut(number) {
            *state = State::Refuted(hint);
        }
    }

    /// Wire `number`'s state, if the bus uses it.
    fn state_mut(&mut self, number: u8) -> Option<&mut State> {
        let index = self.bus.wires().iter().position(|wire| wire.number == number)?;
        self.states.get_mut(index)
    }

    /// Whether a wire is shown wrong (the action waits).
    pub fn refuted(&self) -> bool {
        self.states.iter().any(|state| matches!(state, State::Refuted(_)))
    }

    /// The push: every wire not proven is taken on the operator's word; a wire shown wrong stays so.
    pub fn confirm(&mut self) {
        for state in &mut self.states {
            if *state == State::Unproven {
                *state = State::Confirmed;
            }
        }
    }

    /// Whether every wire the bus needs is proven (the action may run without a push).
    pub fn all_proven(&self) -> bool {
        self.bus
            .wires()
            .iter()
            .zip(&self.states)
            .all(|(wire, state)| !wire.required || matches!(state, State::Proven(_)))
    }

    /// Whether the list was confirmed: nothing unproven, nothing shown wrong.
    pub fn confirmed(&self) -> bool {
        self.states
            .iter()
            .all(|state| !matches!(state, State::Unproven | State::Refuted(_)))
    }

    /// Each wire with its state.
    pub fn entries(&self) -> impl Iterator<Item = (&Wire, &State)> {
        self.bus.wires().iter().zip(&self.states)
    }

    /// The list's screen rows: `2 GND   brown ok 1.8mA`, the colour cut to 5 characters.
    pub fn rows(&self, colours: &Colours) -> Vec<String> {
        self.entries()
            .map(|(wire, state)| {
                let colour: String = colours.get(wire.number).chars().take(5).collect();
                format!(
                    "{} {:<5} {:<5} {}",
                    wire.number,
                    wire.role,
                    colour,
                    state_text(wire, state)
                )
            })
            .collect()
    }
}

/// A wire's state as the screen and the console show it.
pub fn state_text(wire: &Wire, state: &State) -> String {
    match state {
        State::Unproven if wire.required => "??".into(),
        State::Unproven => "opt".into(),
        State::Proven(evidence) => format!("ok {evidence}"),
        State::Confirmed => "ok".into(),
        State::Refuted(hint) => format!("no {hint}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::COLUMNS;

    #[test]
    fn every_bus_has_a_name_that_finds_it_and_needs_ground_and_supply() {
        for bus in Bus::ALL {
            assert_eq!(Bus::from_name(bus.name()), Some(bus));
            let wires = bus.wires();
            assert!(wires.iter().any(|wire| wire.number == 2 && wire.required), "{bus:?}");
            assert!(wires.iter().any(|wire| wire.number == bus.supply()), "{bus:?}");
            assert!(
                wires.windows(2).all(|pair| pair[0].number < pair[1].number),
                "J1's order: {bus:?}"
            );
            assert!(wires.iter().all(|wire| (1..=9).contains(&wire.number)));
        }
        // NEGATIVE: an unknown name is no bus
        assert_eq!(Bus::from_name("I2C"), None, "console names are lower case");
        assert_eq!(Bus::from_name("can"), None);
    }

    #[test]
    fn the_wires_are_the_spec_s_cable_table() {
        let roles = |bus: Bus| {
            bus.wires()
                .iter()
                .map(|wire| (wire.number, wire.role))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            roles(Bus::Servo),
            [(1, "5v"), (2, "gnd"), (9, "sig")],
            "brown, red, orange to 2, 1, 9"
        );
        assert_eq!(roles(Bus::Uart)[2..4], [(4, "its rx"), (5, "its tx")]);
        assert_eq!(roles(Bus::Spi)[2..6], [(4, "mosi"), (5, "sck"), (6, "miso"), (7, "cs")]);
        assert_eq!(roles(Bus::I2c)[2..4], [(4, "sda"), (5, "scl")]);
        // the servo is the only bus on the 5 V; nothing else ever lists wire 1
        assert!(
            Bus::ALL
                .iter()
                .filter(|bus| **bus != Bus::Servo)
                .all(|bus| bus.wires()[0].number == 2)
        );
        assert_eq!(Bus::Servo.supply(), 1);
        assert_eq!(Bus::I2c.supply(), 3);
    }

    #[test]
    fn a_current_proves_ground_and_supply_and_nothing_else() {
        let mut list = Checklist::new(Bus::I2c);
        list.observe(1799, 3286);
        let states: Vec<_> = list
            .entries()
            .map(|(wire, state)| (wire.number, state.clone()))
            .collect();
        assert_eq!(states[0], (2, State::Proven("1.8mA".into())));
        assert_eq!(states[1], (3, State::Proven("3.29V".into())));
        assert!(states[2..].iter().all(|(_, state)| *state == State::Unproven));
        assert!(!list.all_proven(), "SDA and SCL are not proven by a current");
        // a servo's supply is wire 1, at the 5 V
        let mut servo = Checklist::new(Bus::Servo);
        servo.observe(6000, 5020);
        assert_eq!(
            servo.rows(&Colours::default()),
            ["1 5v          ok 5.02V", "2 gnd         ok 6.0mA", "9 sig         ??"]
        );
    }

    #[test]
    fn a_current_under_the_threshold_proves_nothing_and_a_proof_stands() {
        // NEGATIVE: 75 uA is 3 LSB, within the noise: no proof
        let mut list = Checklist::new(Bus::Uart);
        list.observe(PROVEN_UA - 25, 3300);
        assert!(list.entries().all(|(_, state)| *state == State::Unproven));
        list.observe(PROVEN_UA, 3300);
        list.observe(0, 3300);
        assert_eq!(
            list.entries().next().map(|(_, state)| state.clone()),
            Some(State::Proven("0.10mA".into()))
        );
    }

    #[test]
    fn the_push_confirms_the_rest_and_keeps_the_proofs() {
        let mut list = Checklist::new(Bus::Spi);
        assert!(!list.confirmed());
        list.observe(2500, 3300);
        list.confirm();
        assert!(list.confirmed());
        let texts: Vec<_> = list.entries().map(|(wire, state)| state_text(wire, state)).collect();
        assert_eq!(texts, ["ok 2.5mA", "ok 3.30V", "ok", "ok", "ok", "ok", "ok"]);
    }

    #[test]
    fn a_pins_list_is_all_proven_by_a_current() {
        let mut list = Checklist::new(Bus::Pins);
        assert!(!list.all_proven());
        list.observe(500, 3300);
        assert!(list.all_proven(), "only wire 2 is required on the pins");
    }

    #[test]
    fn rows_carry_the_cable_s_colours_and_fit_the_screen() {
        let mut colours = Colours::default();
        assert!(colours.set(2, "brown"));
        assert!(colours.set(4, "blue-white"));
        let mut list = Checklist::new(Bus::I2c);
        list.observe(1799, 3286);
        let rows = list.rows(&colours);
        assert_eq!(rows[0], "2 gnd   brown ok 1.8mA");
        assert_eq!(rows[2], "4 sda   blue- ??");
        assert_eq!(rows[4], "6 sdo         opt");
        assert!(rows.iter().all(|row| row.chars().count() <= COLUMNS), "{rows:?}");
        // NEGATIVE: J1 has no wire 0 or 10
        assert!(!colours.set(0, "red"));
        assert!(!colours.set(10, "red"));
        assert_eq!(colours.get(0), "");
        assert_eq!(colours.get(10), "");
    }

    #[test]
    fn a_bus_proves_and_refutes_wires_and_a_refuted_one_outlives_the_push() {
        let mut list = Checklist::new(Bus::I2c);
        list.prove(4, "ack 0x63".into());
        list.prove(9, "never".into());
        list.refute(5, "scl low".into());
        let texts: Vec<_> = list.entries().map(|(wire, state)| state_text(wire, state)).collect();
        assert_eq!(texts[2], "ok ack 0x63");
        assert_eq!(texts[3], "no scl low");
        assert_eq!(texts[7], "ok never", "wire 9 (rst) is on the i2c list");
        assert!(list.refuted());
        list.confirm();
        assert!(
            !list.confirmed(),
            "a wire shown wrong is not taken on the operator's word"
        );
        // NEGATIVE: a wire the bus does not use is ignored
        let mut servo = Checklist::new(Bus::Servo);
        servo.prove(4, "ack".into());
        assert!(servo.entries().all(|(_, state)| *state == State::Unproven));
    }

    #[test]
    fn milliamps_and_volts_read_as_the_screen_shows_them() {
        assert_eq!(milliamps(124), "0.12mA");
        assert_eq!(milliamps(1799), "1.8mA");
        assert_eq!(milliamps(12_400), "12.4mA");
        assert_eq!(milliamps(150_000), "150mA");
        assert_eq!(milliamps(-25), "-0.03mA");
        assert_eq!(milliamps(0), "0.00mA");
        assert_eq!(volts(3286), "3.29V");
        assert_eq!(volts(5021), "5.02V");
    }
}
