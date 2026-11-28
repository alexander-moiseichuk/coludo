//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's user interface (doc/specs/proper.md "User interface"), the half that needs no hardware and so is tested
//! here on the host. The firmware (src/avionics/proper) reads the pulse counter, the buttons, the INA226 and the ADC
//! and hands their numbers in; it draws what these modules compose:
//!
//! - [`screen`]: the 128 x 128 frame, its text lines, and the SH1107 that shows it;
//! - [`input`]: the encoder's clicks and the two buttons' pushes and holds, as the menu's events;
//! - [`wiring`]: the buses' wire roles and the wiring checklist, with what proper proves by itself;
//! - [`power`]: the INA226's current made true, the figures since a plug-in, the trace, the trims;
//! - [`pins`]: the signal wires by number, a PWM's plan, a pulse train as RMT symbols, a waveform summed up;
//! - [`probe`]: the I2C probe's two scans, the parts' id reads, an `expect=` pattern;
//! - [`sd`]: an SD card's CID words and validate's card check judged;
//! - [`settings`]: the calibration on its page, its bounds, the knob's edit;
//! - [`validate`]: validate and tune on the parts' flight drivers, their verdicts counted and judged;
//! - [`menu`]: the pages (bus, part, wiring, action, power, ALERT) and what each screen line says.

pub mod field;
pub mod input;
pub mod menu;
pub mod pins;
pub mod power;
pub mod probe;
pub mod screen;
pub mod sd;
pub mod servo;
pub mod settings;
pub mod uart;
pub mod validate;
pub mod wiring;
