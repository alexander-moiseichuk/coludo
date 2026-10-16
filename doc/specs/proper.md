# proper: the part prober and tuner

A loose part is checked **before** it is soldered: desoldering a bad one from a glider board is the disaster this tool
exists to avoid. NEO-M8N #1 sat in safe boot and 7F's first NEO had a dead TX line, and both were found only on the
board (doc/benches/gnss-20261015/README.md). The taster could probe parts, but it is a whole flight board on a
breadboard: slow to set up, bulky, and its sensor cluster latched up when a pin was moved live.

proper is a Seeed XIAO ESP32-C6 with a small display, a rotary encoder and one 8-wire cable to the part. **One part at a
time.** Pick the bus with the encoder (or from the command line over USB), then:

| action | answers |
|---|---|
| **probe** | what is it: the part, its address or baud rate, its id and firmware |
| **validate** | is it healthy: our own flight driver runs it, plus the datasheet self-tests, the current it draws and a power cycle; PASS, MARGINAL or REJECT with the reasons |
| **tune** | how fast does it go: about 1000 transactions per clock step, the errors per step, the margin over what the fleet runs |

Firmware: `src/avionics/proper` (Rust, ESP-IDF 5.5.5, package `proper`), the flight recorder's target
(`riscv32imac-esp-espidf`). It runs the flight drivers themselves (`crates/drivers`, `crates/gnss`), so a part that
passes here passes the code that flies it, and it is a bench for those drivers: a driver change meets a real part
here before it meets a board, and a part's odd answer becomes a host test of the driver (see
[Software](#software)).

## Hardware

| part | what it is | notes |
|---|---|---|
| MCU | **Seeed XIAO ESP32-C6** | not a SuperMini clone: two of our five SuperMinis were dead. 1 A buck regulator, a published schematic, BOOT button on GPIO9, yellow LED on GPIO15 |
| display | **SH1107** 1.5" OLED, 128 x 128, I2C at **0x3C** (module GME128128-01-IIC) | 16 lines of 8 px text |
| control | **KY-040** rotary encoder with push button | turn to scroll, push to select; the XIAO's own BOOT button is too small to use, and stays as a fallback |
| J1 | the test cable's header, **1x9 female, 2.54 mm**, on the board's top edge: 5 V, GND, 3.3 V, then the six signal wires | see [The test cable](#the-test-cable) |
| U1 | **TI TPS2553DBVR-1** on a SOT-23-6 adapter board: the 3.3 V rail; **R5 100 kOhm 1%** on ILIM (234 / 266 / 303 mA) | latches off after 5-10 ms in limit; see [The rails](#the-rails) |
| INA226 #1 | module at **0x40**, shunt **0.1 Ohm (R100)**, on the 3.3 V rail | 25 uA resolution, 0.8 A full scale (the fleet's 0.01 Ohm gives 250 uA). **VBS jumpered to IN-**, or the voltage reads 0 |
| U2 | a second **TPS2553DBVR-1**: the 5 V rail, for servos; **R9 20 kOhm 1%** on ILIM (1.20 / 1.30 / 1.38 A) | the MG90S peaks at ~0.8 A |
| INA226 #2 | module at **0x41** (A0 to VS), the stock **0.01 Ohm (R010)** shunt, on the 5 V rail | 250 uA resolution, 8 A full scale: a servo draws tens to hundreds of mA |
| J3 | **5 V in** for the 5 V rail: a USB-C power-only breakout (5.1 kOhm on CC) from a charger, or a bench supply at 5 V / 1.5 A | never tied to the XIAO's 5V pin, which is the host's USB VBUS |
| capacitors | **47 uF + 100 nF** on the 3.3 V rail and **220 uF + 100 nF** on the 5 V rail, both at J1; **22 uF + 100 nF** at each switch's input; **1 uF** at U1's output | see [Wiring](#wiring) |
| resistors | 2 x **2.2 kOhm** (wires 4 and 5 to the 3.3 V rail), **47 kOhm** (wire 7 to the 3.3 V rail), 2 x **100 kOhm** (each EN to GND), 2 x **10 kOhm** (each enable pin to its EN), **10 kOhm** (FAULT to 3V3), **1 kOhm** and **2.2 kOhm** (the bleeders) | see [Wiring](#wiring) |
| build | perfboard, the XIAO on female headers | the INA226s and the switches need a board; flying wires on the XIAO would not hold |

The C6 rather than a C3: the same target and toolchain the flight recorder already builds on cheeta (the C3 is
`riscv32imc`, without hardware atomics); **two** I2C controllers, so the display and the INA226s sit on their own bus,
apart from the part; an RMT receiver that measures the real bus clock during a tune; more pins.

### Pins

The XIAO sits on the board's left edge, USB-C out of it, so its 5V-GND-3V3-D10..D7 row faces J1, in J1's own order,
and its D0..D6 row the bottom (the drawing in [Wiring](#wiring)).

| XIAO pin | GPIO | role |
|---|---|---|
| D10 | 18 | test wire 4: SDA, MOSI, TX |
| D9 | 20 | test wire 5: SCL, SCK, RX |
| D8 | 19 | test wire 6: SDO, MISO, PPS |
| D7 | 17 | test wire 7: CS |
| D0 | 0 | test wire 8: INT |
| D1 | 1 | test wire 9: XSHUT, RST, a servo's signal |
| D2 | 2 | **EN1, the 3.3 V rail**, through 10 kOhm to U1's EN (100 kOhm to GND) |
| back pad MTDI | 5 | **EN2, the 5 V rail**, through 10 kOhm to U2's EN (100 kOhm to GND) |
| D3 | 21 | encoder **CLK** (A) |
| D4 | 22 | encoder **DT** (B) |
| D5 | 23 | encoder **SW** (the push; the C6's pull-up on, KY-040 modules often leave theirs unfitted) |
| back pad MTCK | 6 | instrument bus **SDA** (the C6's low-power I2C: its only pins) |
| back pad MTDO | 7 | instrument bus **SCL** |
| back pad MTMS | 4 | the switches' **FAULT**, both open-drain on one line (10 kOhm to 3V3): a switch's own limit tripped |
| BOOT | 9 | the fallback button (on the board) |
| yellow LED | 15 | busy / verdict (on the board, active low) |
| 3V3, GND | - | U1's input, the INA226s, the display, the encoder |
| D6 | 16 | unused (the ROM drives it at every reset) |
| 5V | - | unused (the host's USB VBUS: the 5 V rail has its own input, J3) |

Why these pins, from the XIAO schematic and the C6 datasheet:

- **The fast group faces J1**: SDA/MOSI, SCL/SCK, MISO and CS on the row next to it, the shortest wires for the 1 MHz
  I2C and 40 MHz SPI steps of a tune.
- **Both enables sit on pins with no pull at reset**: GPIO2 (no strapping role) and GPIO5 (its only strap is the SDIO
  sampling edge, and there is no SDIO here), so each rail stays off until the firmware drives it. A pin with the C6's
  45 kOhm reset pull-up against the 100 kOhm pull-down would sit at ~2.3 V and switch a rail on during every reset.
- **D6 (GPIO16) carries nothing to the part.** The boot ROM drives it high and prints its log there on every reset,
  panic and flash session, before our firmware runs: through the board's own 499 Ohm resistor that would feed an
  unpowered part up to ~5 mA through its protection diodes, past the INA226. Every pin used here floats through boot,
  or at worst has the 45 kOhm pull-up during the reset itself (GPIO17, the CS wire, keeps it until the firmware clears
  it: ~60 uA into an unpowered part's CS).
- **GPIO0 and GPIO1** are the 32 kHz crystal pads (no crystal is fitted); the app powers that oscillator briefly at
  start, and its effect on the pins is not documented, so they carry only part signals (INT, XSHUT). Scope D2, MTDI
  and D1 once through a reset.
- **GPIO6 and GPIO7 are fixed** for the low-power I2C (ESP-IDF 5.5.5 refuses others). They are pads on the XIAO's back,
  next to the EN pad: solder with care. MTMS and MTDI are the other two pads there; the four go to the perfboard in
  one 4-wire lead. Pad JTAG is off (JTAG runs over USB).
- **The encoder** sits on D3..D5: its CLK and DT carry the module's own 10 kOhm pull-ups to 3V3 (they are proper's
  pins, never the part's), and the C6's pulse counter decodes the quadrature in hardware (one of its four units), so a
  fast turn loses no step and costs no CPU.
- **GPIO3, 14 (the antenna switch), 12, 13 (USB) and 8** stay unconfigured; Wi-Fi is not used.

### The test cable

Nine wires, one part, every bus. J1 follows the XIAO's own row (5V, GND, 3V3) and then the wires most parts need
first (SDA, SCL). The C6 routes I2C, SPI and UART to any pin, so the selected bus decides what each wire does. The SPI
names follow the dual-mode breakouts' own silkscreen (the LSM6DSO32's, the ADXL375's SDA = MOSI, SDO = MISO), so one
cable tests a breakout on SPI and on I2C at both of its addresses without rewiring.

| wire | XIAO | I2C | SPI | UART | servo |
|---|---|---|---|---|---|
| 1 | the 5 V rail | - | - | - | 5 V (red) |
| 2 | GND | GND | GND | GND | GND (brown) |
| 3 | the 3.3 V rail | 3.3 V | 3.3 V | 3.3 V | - |
| 4 | D10 | SDA | MOSI (SDA/SDI on the silk) | TX: to the part's RX | - |
| 5 | D9 | SCL | SCK (SCL on the silk) | RX: from the part's TX | - |
| 6 | D8 | SDO driven low or high: the address strap | MISO (SDO) | PPS | - |
| 7 | D7 | CS held high: I2C on a dual-mode part | CS | - | - |
| 8 | D0 | INT | INT | - | - |
| 9 | D1 | XSHUT / RST | - | - | signal (orange) |

- **Only the selected bus's rail is ever on**: wire 1 has 5 V only with the bus `servo`, wire 3 has 3.3 V only with
  the others. A sensor wired one pin off never meets 5 V unless the servo bus is chosen; the display says which rail
  is live.
- **Wires 4 and 5 carry 2.2 kOhm pull-ups**, sized for the 1 MHz tune steps on short wires. They are harmless on SPI
  and UART lines (both idle high). The C6's internal pull-ups stay off: 45 kOhm is too weak above 100 kHz, and the
  test lines must not feed an unpowered part.
- **Wire 7 carries 47 kOhm** to the 3.3 V rail: CS is high the moment the part powers up, so a dual-mode part
  (LSM6DSO32, BMI323, BMP280, BMP581) boots in I2C mode, and a floating CS can't latch it into SPI.
- **All pull-ups go to the switched 3.3 V rail at J1**, never to the always-on 3V3 (a powered pull-up feeds an
  unpowered part; the BMP280/581 datasheets say that can damage them, and an SD card clamped the recorder's bus this
  way). Their current (up to ~3 mA while SDA and SCL are low) is part of the INA226's reading, so the current at rest
  is read with the bus idle.
- **A servo** plugs in with three jumpers (its brown, red, orange to wires 2, 1, 9); 3.3 V logic drives both servo
  types.
- The parts: DFRobot Gravity PH2.0 (the ICP-10111's SEN0517) and Qwiic/JST-SH (the Adafruit VL53L4CX, ADXL375)
  through adapter cables; a bare breakout through a 2.54 mm pogo-pin test clip, so its headers are soldered only
  after it passes.

### The rails

The part is powered only through a switch, so proper can turn it off, power-cycle it, and survive it.

| rail | switch | limit (min / nom / max) | monitor | bulk at J1 | bleeder | enable |
|---|---|---|---|---|---|---|
| 3.3 V | U1, from the XIAO's 3V3 | 234 / 266 / 303 mA (R5 100 kOhm) | INA226 #1, 0x40, 0.1 Ohm | 47 uF + 100 nF | 1 kOhm: 0.1 V in ~0.2 s | D2 (GPIO2) |
| 5 V | U2, from J3 | 1.20 / 1.30 / 1.38 A (R9 20 kOhm) | INA226 #2, 0x41, 0.01 Ohm | 220 uF + 100 nF | 2.2 kOhm: 0.1 V in ~2 s | MTDI (GPIO5) |

- **Off at power-up and through every reset**: each EN has a 100 kOhm pull-down and its pin floats until the firmware
  runs. Plug and unplug the part only with the rails off (the display says so).
- **Current-limited**: a shorted or latched-up part trips its switch, not the XIAO's 3V3; the display and the console
  stay up to report it.
- **Soft start**: a switch rises in about 1 ms, so the 47 uF charges at ~155 mA, under U1's limit, without dipping the
  XIAO; the 220 uF charges at U2's limit in about 1 ms, inside its 5 ms.
- **Output discharge**: the bleeders make a power cycle a real one (latch-up recovery, a GNSS cold start). They sit at
  the switch's output, before the shunt, so the INA226 does not count them. The firmware waits for the INA226's bus
  voltage under 0.1 V before switching on again, not a fixed delay.
- **While a rail is off, every test line floats** (input, no pull): nothing drives the part's pins. The INA226's bus
  voltage proves it: above ~0.3 V with the rail off, something is feeding the part, and proper refuses to run.
- **Each INA226 sits after its switch**: its bus voltage (VBS at IN-) is the part's supply, its shunt the part's
  current.
- **Two trips, two levels**:
  - **the switch's own limit**: a short is clamped in about 2 us and the switch latches off after 5-10 ms; FAULT
    (GPIO4, both switches on one line) says so. Clearing it takes EN low, then high again.
  - **proper's limit per part** (`power limit ma=`; default 150 mA on 3.3 V, 1000 mA on 5 V): the INA226 compares
    every shunt conversion, and its ALERT, latched, pulls its switch's **EN node** down itself. A latch-up drawing
    30-200 mA, which U1's 266 mA never sees, cuts the rail in 0.5-3.5 ms even with the firmware hung or rebooting.
  - The firmware sees either one as the rail's voltage falling while its enable is high: FAULT low names the switch,
    FAULT high the ALERT. It takes the enable low first (reading the INA226's Mask/Enable or writing its configuration
    releases the latch: with the enable still high that would power the part again), then reports the short.
- **The ALERT trip is armed only once the rail is up** (5-10 ms after the INA226 reads 3.1 V, or 4.7 V): the inrush
  would trip it. At power-up an INA226's ALERT is high-impedance; the firmware resets both INA226s at boot (they keep
  their configuration through a C6 reset).
- **ALERT has no pull-up** of its own: the EN node's 100 kOhm and the enable pin's 10 kOhm are its pull. A pull-up on
  ALE would lift EN to ~3 V and power a rail at boot. **Check each INA226 module: measure ALE to VCC and remove any
  resistor.**
- **Inrush**: a part with more than ~350 uF of its own would hold U1 in its limit past the 5 ms and false-trip it.
- **The 5 V rail** exists for SG90 and MG90S servos: they peak at ~0.8 A (a reversal higher), more than a USB port
  should carry beside the XIAO, and a weak supply has killed a servo here before (a brownout on the 1 A bench supply,
  2026-08-29). So its input is J3, its own supply, sharing only GND; its 5 V never touches the XIAO's 5V pin (the
  host's VBUS). U2's 1.3 A sits above a servo's peaks and under the switch's 1.2-1.5 A continuous rating; it latches
  off on a stall that holds the limit for 5-10 ms. A stock 0.01 Ohm INA226 module is fine at servo currents.

INA226 #1 is calibrated for its 0.1 Ohm shunt: Current_LSB 25 uA, CAL = 2048, power LSB 625 uW, ALERT's limit
`mA x 40` counts (2.5 uV each). INA226 #2 for 0.01 Ohm: Current_LSB 250 uA, CAL = 2048, ALERT's limit `mA x 4`.

The alternative with the same footprint: Diodes AP22653AW6-7 (a built-in 600 Ohm discharge, a fold-back on a hard
short), but specified for 3.0-5.5 V in and only at 5 V for its limits, a thin margin on 3.3 V. Rejected: a switch
without a limit (TPS22918: a short reaches the XIAO's 1.6 A buck limit and browns it out), an LDO from VBUS (every
candidate's limit is 2-3x too high, none has a fault flag), a P-FET with a polyfuse (too slow, too much drop). No
ready-made current-limited switch module was found.

### Power reporting

The live rail is measured all the time it is on, and shown everywhere:

- **Every screen's top line**: the live rail, its volts and milliamps (5 Hz).
- **The power page** (from any result, or the menu): the current over time (the 128 px trace, auto-scaled to the
  action's length), now / minimum / average / maximum, the inrush peak at switch-on, and the energy since switch-on
  (mAh and mJ).
- **Every result** carries the part's current at rest, while measuring, and its peak, next to its reference (P11);
  a servo's adds the energy per move.
- **The console**: `power` answers the same figures; `power watch` streams them (below).
- **Sampling**: shunt and bus every 1.1 ms with 4 averaged (one reading per ~9 ms) for the trace and the energy; at
  switch-on, the shunt alone at 140 us for the inrush peak; a servo's move at 1.1 ms, unaveraged.

## Wiring

![proper's wiring](../proper_wiring.svg)

The perfboard from the top, as it is laid out: J1 on the top edge, the XIAO on the left edge with its USB-C out of it
(the cable plugs in from the left), the display in the centre, the KY-040 on the right, the two rails along the
bottom with J3 on the right edge. Wires that route without crossing are drawn (dashed: on the underside); the others
meet by their net's tag.

Net by net, to tick off while soldering (R and C numbers as in the drawing):

| net | connects |
|---|---|
| 3V3 | XIAO 3V3 · U1 pin 1 (IN) · C1 22 uF and C2 100 nF to GND at U1 · R4 10 kOhm (to FAULT) · INA226 #1 and #2 VCC · OLED VCC · KY-040 + |
| GND | XIAO GND · J3 GND · U1 and U2 pin 2 · every C · R1, R2, R5, R9, R10, R11 · both INA226 GND · OLED GND · KY-040 GND · J1-2 |
| EN1 | U1 pin 3 (EN) · R2 100 kOhm to GND · R3 10 kOhm to XIAO D2 · INA226 #1 ALE |
| EN2 | U2 pin 3 (EN) · R10 100 kOhm to GND · R12 10 kOhm to XIAO back pad MTDI (GPIO5) · INA226 #2 ALE |
| FAULT | U1 and U2 pin 4 (FAULT) · R4 10 kOhm to 3V3 · XIAO back pad MTMS (GPIO4) |
| ILIM1 | U1 pin 5 · R5 100 kOhm 1 % to GND |
| ILIM2 | U2 pin 5 · R9 20 kOhm 1 % to GND |
| OUT1 | U1 pin 6 (OUT) · R1 1 kOhm to GND · C3 1 uF to GND · INA226 #1 IN+ |
| OUT2 | U2 pin 6 (OUT) · R11 2.2 kOhm to GND · INA226 #2 IN+ |
| 5V IN | J3 + · U2 pin 1 (IN) · C6 22 uF and C7 100 nF to GND at U2 |
| RAIL3 | INA226 #1 IN- and VBS · C4 47 uF and C5 100 nF to GND, at J1 · R6, R7 2.2 kOhm · R8 47 kOhm · J1-3 |
| RAIL5 | INA226 #2 IN- and VBS · C8 220 uF and C9 100 nF to GND, at J1 · J1-1 |
| SDA_I | XIAO back pad MTCK (GPIO6) · INA226 #1 and #2 SDA · OLED SDA |
| SCL_I | XIAO back pad MTDO (GPIO7) · INA226 #1 and #2 SCL · OLED SCL |
| W4 | XIAO D10 (GPIO18) · R6 2.2 kOhm to RAIL3 · J1-4 |
| W5 | XIAO D9 (GPIO20) · R7 2.2 kOhm to RAIL3 · J1-5 |
| W6 | XIAO D8 (GPIO19) · J1-6 |
| W7 | XIAO D7 (GPIO17) · R8 47 kOhm to RAIL3 · J1-7 |
| W8 | XIAO D0 (GPIO0) · J1-8 |
| W9 | XIAO D1 (GPIO1) · J1-9 |
| ENC CLK | XIAO D3 (GPIO21) · KY-040 CLK |
| ENC DT | XIAO D4 (GPIO22) · KY-040 DT |
| ENC SW | XIAO D5 (GPIO23) · KY-040 SW |
| (none) | XIAO 5V, D6: not connected |

Before soldering:

- **Both INA226 modules**: measure ALE to VCC and remove any pull-up on ALE (it would power a rail at boot); jumper
  VBS to IN-. **#1**: A0 and A1 to GND (0x40), the shunt 0.1 Ohm (R100): a module with R010 gets its shunt swapped for
  a 0.1 Ohm 1 % 2512. **#2**: A0 to VS (0x41), A1 to GND, the stock R010.
- **U1 and U2**: SOT-23-6, pin 1 at the dot; check each adapter's own numbering against it. Pins 1-3 on one side (IN,
  GND, EN), 6-4 opposite (OUT, ILIM, FAULT).
- **J3's 5 V never meets the XIAO's 5V pin**; C8 (220 uF, electrolytic) the right way round.
- **The XIAO on female headers**, so it can come off; the back pads with thin wire (the EN pad is next to them).
- **The OLED on 3V3**, never 5V.

Before the first power-up, with a meter: 3V3, RAIL3, RAIL5 and 5V IN to GND not shorted, and RAIL5 to RAIL3 open;
EN1 and EN2 to GND ~100 kOhm and to 3V3 open (no pull-up on either ALE). Then on USB with J3 powered and no firmware
yet: EN1, EN2, RAIL3 and RAIL5 at 0 V.

## Buses

| bus | controller | pins | speed | notes |
|---|---|---|---|---|
| instrument | LP I2C (port 1) | 6, 7 | 400 kHz | the display and the INA226s only. Clock source `LP_I2C_SCLK_XTAL_D2` (an exact 20 MHz; the default RC is uncalibrated and a zeroed config fails) |
| test I2C | HP I2C (port 0) | wires 4, 5 | 100 kHz .. 1 MHz | the new `i2c_master` driver only: linking the legacy driver beside it aborts at boot (esp-idf-hal 0.47's I2C is the legacy one, so the bus code calls `sys` directly as `firmware/src/buses/i2c.rs` does) |
| test SPI | SPI2, GPIO matrix | wires 4, 5, 6, 7 | 1 .. 40 MHz | 40 MHz is the matrix limit; the C6 has no MISO delay compensation, so full-duplex reads fail first, in the part or the wiring. Our parts are rated 10-12 MHz, the SD card 25 MHz |
| test UART | UART1 | wires 4, 5 | 4800 .. 921600 | the console is USB-Serial-JTAG, so both UARTs are free |

Both I2C controllers run at once from two threads (separate controllers, a lock per bus).

**Pull-up traps in ESP-IDF**: `spi_bus_free` and `spi_bus_remove_device` reset their pins with the pull-up on; a PCNT
or RMT channel on a pin turns its pull-up on; esp-idf-hal's I2C config defaults to pull-ups on. After each, the test
lines are set back to no pull.

## User interface

The display and the encoder; no PC needed.

- **Turn**: the next or the previous item, page, or value. **Push** (< 400 ms): select. **Hold** (>= 700 ms): back.
- **BOOT** is the fallback when the encoder is not fitted: click for the next item, hold to select. Holding BOOT
  through a power-up or an EN reset enters download mode (it is the C6's strap); a software restart is safe.
- **Menu**: Bus (AUTO, I2C, SPI, UART, SERVO, PINS) -> Action (probe, validate, tune, power, scripts) -> runs. The result
  has pages: turn through them, hold to go back to the menu. A value (the current limit, a clock) is set by turning.
- **Every screen**: the top line shows the bus, the live rail (off, 3.3 V or 5 V, its mA and V); the bottom line shows what a turn, a
  push and a hold do.
- **Pages**:
  - probe: the part, address or baud rate, id, firmware text;
  - validate: the verdict and its reasons, then a live view: an IMU's three axes, a barometer's pressure trace, a
    laser's range, the INA226's own reading, a GNSS sky view (one bar per satellite's C/N0, the fix and the antenna
    state);
  - tune: one bar per clock step (its error %), the highest clean step, the margin over the fleet's setting;
  - a servo: its current through a sweep, the energy per move, the end stops found.
- **The yellow LED**: lit while a test runs; after it, off for PASS, slow blink for MARGINAL, fast blink for REJECT.

**AUTO** tries the buses from the safest to the most invasive:

1. **UART**: listen only.
2. **I2C**: the scan and read-only id reads.
3. **SPI**: only when nothing answered. SPI on wires 4 and 5 toggles an I2C part's SDA and SCL, and could form a write.

AUTO never picks SERVO: the 5 V rail comes on only when it is chosen.

## Command line: GCL

The console speaks the **Glider Command Language**, the flight firmware's own (`firmware/src/gcl.rs`,
doc/specs/cc-protocol.md): positional words, then `name=value` parameters; one declaration per command (its words,
its parameters with kind, range and default, its help), which the parser, the validation and `help` all read, so a
typo is answered with the names the command does take; replies are CC lines, `ok ...` with `name=value` figures or
`err <code> ...`. The registry and its parser move out of the firmware into a shared crate (`crates/gcl`, host-tested)
that the firmware and proper both use; it gains a hex kind for addresses and bytes (`address=63`, `bytes=efc8`).

The console is USB-Serial-JTAG **with its driver installed** (the flight recorder ran without it, which loses unread
bytes and glues the FIFO's last 64 onto the next reply).

Three layers, from the action down to one pin. The display shows what runs, whichever layer it comes from.

### Actions

| command | does |
|---|---|
| `bus auto\|i2c\|spi\|uart\|servo\|pins` | select what the wires are and which rail powers the part (the display follows); `servo` is the only one on the 5 V rail; `pins` leaves every wire to the pin commands |
| `probe` | as the menu |
| `validate part=<name>` | as the menu; `part` skips the identification (`validate part=icp10111`) |
| `tune low=<hz> high=<hz>` | as the menu, within a range of clock steps |
| `scan` | the I2C scan only, every address with its answer |
| `status` | the rail, the bus, the last verdict |
| `trace on\|off` | log every bus transaction, in the shape `drivers::mock::MockBus` replays |

`validate` runs its steps in order; each step is also a command of its own, to repeat or debug one:
`identify`, `setup`, `read count=<n>` (the driver's reads with its verdict counters), `selftest`, `cycle` (power cycle
and identify again).

### Power

| command | does |
|---|---|
| `power` | the live rail and its figures: `ok power rail=3v3 state=on mv=3301 ma=12.40 mw=40.9 peak_ma=86.0 mah=0.012` |
| `power on`, `power off` | the bus's rail (off floats every wire first); never both rails at once |
| `power cycle off_ms=<ms>` | off, discharge, on |
| `power watch period_ms=<ms> seconds=<s>` | one figures line per period |
| `power limit ma=<ma> rail=3v3\|5v` | that INA226's ALERT threshold (defaults 150 and 1000; the switches' own limits stay) |

### Buses

The raw transactions, on the selected bus at its current settings:

| command | does |
|---|---|
| `i2c speed hz=<hz> stretch_ms=<ms>` | the clock and the clock-stretch timeout |
| `i2c write address=<hex> bytes=<hex>` | one write |
| `i2c read address=<hex> count=<n> bytes=<hex>` | a write of `bytes` (a register), then a read of `count` |
| `i2c general-call` | the general call (the part is alone on the bus) |
| `spi speed hz=<hz> mode=<0..3>` | the clock and the mode |
| `spi transfer bytes=<hex>` | one full-duplex transfer under CS: `ok bytes=<the bytes read>` |
| `uart speed baud=<n>` | the rate |
| `uart send bytes=<hex>` or `text=<text>` | send |
| `uart listen ms=<ms>` | everything received in that time, with its NMEA / UBX / CASIC frames counted |
| `servo move us=<pulse>` | one pulse width on wire 9 at 50 Hz, its current through the move answered |
| `servo sweep from_us=<us> to_us=<us> step_us=<us>` | a stepped sweep, the current per step (the fleet's probe sweep) |
| `servo off` | the pulses stop (the servo goes limp) |

Every read takes `expect=<hex>` (`.` is any nibble: `expect=..6c`): a mismatch answers `err mismatch`. That makes a
script a test.

### Pins

The bus `pins` hands the six signal wires to these commands, on the 3.3 V rail. **Wires by number (4 to 9), never by
GPIO**: a typo cannot reach the USB, the flash, the rails or the instrument bus. With the rail off every wire floats
and a drive is refused.

| command | does |
|---|---|
| `pin set wire=<n> level=0\|1` | drive it |
| `pin float wire=<n> pull=none\|up\|down` | an input, with the C6's 45 kOhm pull if asked |
| `pin get wire=<n>` | its level |
| `pin pulse wire=<n> level=0\|1 us=<us> count=<n> gap_us=<us>` | timed pulses (RMT): an XSHUT or RST pulse, a wake-up |
| `pin pwm wire=<n> hz=<hz> duty=<0..1000>` or `high_us=<us>` | a steady PWM (LEDC, 6 channels): a clock into a part, a pulse train |
| `pin pwm wire=<n> off` | stop it |
| `pin count wire=<n> ms=<ms> edge=rise\|fall\|both` | edges counted (PCNT): a part's real data-ready rate on INT, the GNSS PPS |
| `pin measure wire=<n> ms=<ms>` | each high and low time (RMT, 12.5 ns): a PWM, a clock, a pulse train |
| `pin analog wire=8\|9` | the voltage (ADC1, wires 8 and 9 only: GPIO0 and GPIO1) |

### Scripts

A script is a GCL file, one line per line, `#` comments; the run stops at the first `err`. That covers a part with no
driver yet, or a check the built-in actions do not make, with no new firmware:

```text
# ADXL375 on I2C: the id, and its scratch register written and read back
bus i2c
power cycle off_ms=200
i2c read address=53 bytes=00 count=1 expect=e5
i2c write address=53 bytes=1e5a
i2c read address=53 bytes=1e count=1 expect=5a
power
```

- Scripts live in the repo, `tools/proper/scripts/<name>.gcl`; `tools/proper.py run <script>` sends them line by line
  and keeps the answers (the port by its USB serial, as every Coludo tool finds a board).
- A few can be stored on proper itself (NVS, the flight firmware's `entry add` pattern: `script add name=<n>
  text=<line>`, `script show`, `script clear name=<n> confirm`) so the menu can run them without a PC.
- `wait ms=<ms>` and `repeat count=<n>` (the next line) are the only flow; no variables, no branches.

Each finished action also prints one result line, `;`-separated like every Coludo CSV:
`result;<action>;<bus>;<part>;<address or baud>;<verdict>;<reasons>`, so a host script can keep a parts log.

## probe

### UART (GNSS)

1. **Listen before power**: the receiver starts, then the rail switches on, so the power-on banner is caught at 9600
   with no transmit at all.
2. **Find the rate by listening**, never by sending: a u-blox ignores valid frames for about a second after one sent at
   the wrong rate (firmware/src/gnss.rs). 9600, 38400, 115200, 4800, 19200, 57600, 230400, 460800; at least 1.2 s
   each; only checksum-valid traffic counts: NMEA `$...*hh`, UBX `B5 62`, CASIC `BA CE`.
3. **Ask at that rate**: u-blox MON-VER (software, hardware, the `MOD=` extension) then MON-HW (safe boot, antenna
   OK / OPEN / SHORT, jamming); ATGM `$PCAS06,0`.
4. **Silent at every rate**: one MON-VER at 9600. An answer means a safe-boot suspect (M8N #1 answered and acknowledged
   but never navigated).

### I2C

1. **The lines**: SDA and SCL must read high with the rail on; a line held low gets the 9-clock bus clear, then is
   reported.
2. **Scan twice** (0x08-0x77, at 100 kHz): only an address that answers both times counts. A sleeping SDP810 NAKs the
   first touch and wakes on it; a converting ICP-10111 NAKs; a new bus shows ghost addresses.
3. **Identify each address** with read-only id reads. Only one address collides in our set, 0x29, so its order is
   fixed:

| address | candidates | read |
|---|---|---|
| 0x29 | BNO055 (COM3 high), VL53L1X, VL53L4CX | **first** the 8-bit register 0x00: 0xA0 is a BNO055 (0x01-0x03 read FB 32 0F). **Then** the 16-bit 0x010F: 0xEACC L1X, 0xEBAA L4CX or L4CD. Never the 16-bit read first: on a BNO055 it writes 0x0F into register 0x01 |
| 0x28 | BNO055 | 0x00 = 0xA0 |
| 0x40 | INA226 | 0xFE = 0x5449 **and** 0xFF & 0xFFF0 = 0x2260 (other TI parts share 0x5449) |
| 0x68 / 0x69 | BMI323 | read 0x00 with 2 dummy bytes: 0x43 |
| 0x6A / 0x6B | LSM6DSO32 | 0x0F = 0x6C (the DSO and DSOX read the same: validate's gravity-scale check tells them apart) |
| 0x76 / 0x77 | BMP280 | 0xD0 = 0x58 (0x60 is a BME280) |
| 0x46 / 0x47 | BMP581 | 0x01 = 0x50 |
| 0x14 / 0x15 | BMM350 | read 0x00 with 2 dummy bytes: 0x33 |
| 0x63 | ICP-10111 | command EF C8: (word & 0x3F) = 0x08, with its CRC |
| 0x25 | SDP810 | a CRC-valid frame if it streams; else stop (3F F9), then the product id (36 7C, E1 02) with its 6 CRCs |
| 0x53 / 0x1D | ADXL375 | 0x00 = 0xE5 |
| 0x42 | a u-blox's I2C port | reported, not probed |

4. **Dual-mode parts** (CS on wire 7, SDO on wire 6): scanned with SDO low, then high: both addresses must answer, which
   proves the SDO pin. Straps latch at power-up, so each SDO level gets its own power cycle.

Never in probe: the general call, a soft reset, any NVM or configuration save.

### SPI

1. CS high (the 47 kOhm holds it from power-up), then 80 clocks with CS high and MOSI high (an SD card's wake-up;
   nothing is selected).
2. The sensors' id reads at 1 MHz, mode 3, after 16 discarded reads (the first transactions after power-up read
   stale 0x00): `8F` -> 0x6C (LSM6DSO32), `D0` -> 0x58 (BMP280), `81` -> 0x50 (BMP581), `80` + a dummy byte -> 0x43
   (BMI323), `80` -> 0xE5 (ADXL375). Every first byte has bit 7 set: a read on every part, never an SD command.
3. Only if all of them read 0x00 or 0xFF: the SD card in mode 0 (CMD0, CMD8, ACMD41, CMD58, then CID and CSD: the
   maker, the name, the serial, the capacity).
4. A silent part is classified as the drivers do (`drivers::commons::id_classify`): 0x00 = CS not asserting or
   unpowered, 0xFF = nothing drives MISO.
5. A power cycle after: BMP280, BMI323 and BMP581 stay in SPI mode until one.

## validate

probe first, then for the identified part:

1. **The flight driver**: its `setup`, then N reads through the same calls the firmware makes, counting its own
   verdicts: CRC refusals (ICP-10111, SDP810), torn and implausible bursts (BMP280, BMP581), stale data, the LSM6DSO32's
   reserved-bit and all-zero rejects, the BMI323's invalid samples, the BMM350's not-measuring frames, the VL53's
   boot gate.
2. **The datasheet self-tests the flight drivers do not run yet** (new code in `crates/drivers`, each with its host
   test: proper calls them, and the flight firmware's `probe` can):

| part | check |
|---|---|
| BNO055 | the power-on self-test result (0x36 = 0x0F), then the built-in self-test (SYS_TRIGGER bit 0 in CONFIG mode, SYS_ERR = 0) |
| LSM6DSO32 | the accelerometer and gyroscope self-tests (ST's limits: 50-1700 mg, 150-700 dps); the gravity-scale check: 1 g reads ~8200 LSB at FS 00 on the DSO32, ~16400 on a DSO/DSOX |
| BMI323 | the feature engine's self-test (`st_result`, per axis) |
| BMM350 | one axis at a time (never `st_p` and `st_n` together: the datasheet says that can damage it) |
| BMP581 | NVM ready, no NVM error, the factory bad-part flag (NVM word 0x06 bits 15:13 = 0 is a reject) |
| BMP280 | calibration sanity (dig_T1, dig_P1 not 0 or 0xFFFF) |
| ICP-10111 | the CRC of the id and of all four OTP words |
| SDP810 | the product id (0x03020A01 for the -500 Pa) and the scale word (60) |
| INA226 | the manufacturer id, the configuration reads back after a write |
| VL53L1X / L4CX | a valid range (status 0) off a target at a known distance |
| GNSS (u-blox) | no safe boot; the antenna state; a poll answered (proves the module's RX); CFG-NAV5 written and read back (never saved) |
| SD card | mount, write, read back, CRC, the sustained write rate |
| SG90 / MG90S | the flight drivers' probe sweep judged by the 5 V rail's power (`drivers::sg90`, `drivers::mg90s`: SG90 500-3500 mW, MG90S 600-5000 mW); current at rest (a stalled or stripped gear holds current), the energy per 90 degrees against the type's reference (MG90S ~295 mJ), no hunting at a held position (periodic spikes: a worn pot) |

3. **The current**: at rest and while measuring, against the reference for that part type (learned from known-good
   units, P11); the inrush peak.
4. **The power cycle**: rail off (the back-feed check), on, identify again. A part that answers only after a general call
   or not at all is a latch-up suspect (the ICP-10111's known mode). On proper the part is alone on its bus, so a
   general call reaches only it.

Never in validate: an NVM or flash write (`$PCAS00`, CFG-CFG save, BMP581 USR_PROG, a BNO055 profile, a VL53 address
change).

**Verdicts**: REJECT when the identity fails after a power cycle, a self-test fails, the driver's errors exceed the
limit at the fleet's speed, a GNSS is in safe boot or deaf, or the current is off its reference. MARGINAL when the part
is clean at the fleet's speed but with less than one step of margin, or its current is near the reference's edge. The
limits start conservative and move with data.

## tune

The bus is stepped up, about 1000 transactions per step (id reads, CRC-checked frames, the driver's reads), counting
OK, NAK, CRC, torn and mismatched answers per step: a statistic per step, not bustune's single probe.

| bus | steps | notes |
|---|---|---|
| I2C | 100, 200, 400, 600, 800, 1000 kHz | the C6 is specified to 400 kHz: above it, a failure may be the C6's, not the part's. The real clock is measured |
| I2C clock stretch | 2, 5, 10, 20 ms timeout | for the BNO055 and a u-blox's I2C port; ESP-IDF's 2 ms default (which the flight firmware uses) is short for the BNO055 |
| SPI | 1, 2, 5, 8, 10, 12, 16, 20, 26, 40 MHz | the parts are rated 10-12 MHz, the SD card 25 MHz |
| UART | 9600 .. 921600 | u-blox: CFG-PRT to each rate and back, never saved; ATGM: `$PCAS01` (never `$PCAS00`). The power cycle at the end returns the module to its factory rate |
| servo | pulse width 500 .. 2500 us | the usable range: the widths where the current shows a stall at an end stop (the MG90S stalls below ~555 us and above ~2333 us), and the neutral; the limits a fins config would carry |

- **The real clock**: an RMT receiver on wire 5 records each SCL or SCK period (12.5 ns resolution), so a step reports
  what it ran, not what it asked for (the C6 stretches the clock with the rise time).
- **The result**: the highest clean step, one step back as the advice (bustune's rule), and the margin over what the
  fleet runs (TMS-8: 400 kHz on i2c:0, 100 kHz on the front harness, SPI at 5 MHz).

## Software

- `src/avionics/proper`, a workspace member beside `recorder` (not in `default-members`: the host builds stay on
  stable). Its own `.cargo/config.toml`, `rust-toolchain.toml`, `sdkconfig.defaults` and `partitions.csv` after the
  recorder's; `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` explicitly, so no log goes out on GPIO16.
- Built on cheeta with `cargo +nightly-2026-10-05` and the absolute `CARGO_TARGET_DIR`; flashed with a `flash.sh` like
  the recorder's (erase first if a vendor image is on the board).
- **Shared code**: `crates/drivers` and `crates/gnss` as they are (embedded-hal 1.0, no P4 code). The bus layer
  (`firmware/src/buses/i2c.rs`, `spi.rs`: the wedge rule, the error mapping, the SPI discard) moves into a member both
  the firmware and proper use, so both run the same rules.
- **GCL**: the registry and its parser move from `firmware/src/gcl.rs` into `crates/gcl` (host-tested), used by the
  firmware and proper alike; it gains the hex kind. The firmware keeps its gates (SETTING, disarmed) and origins;
  proper runs every command from the console.
- **Driver testability**: proper never wraps or forks a driver: a missing step (a self-test) is added to the driver
  in `crates/drivers` with its host test, so the flight firmware gains it too. `trace on` logs every bus transaction
  of an action in the shape `drivers::mock::MockBus` replays, so a real part's odd answer (a wrong id, a torn burst,
  a NAK pattern) is pasted into the driver's tests as it happened.
- **New code** in proper: the SH1107 driver (over embedded-hal), the menu and the encoder (PCNT quadrature), the tune
  runner, the pin layer (LEDC, RMT, PCNT, ADC on the test wires), the RMT clock measure, the script
  store.
- **Threads**: the UI (the encoder and the display), the runner (one action at a time), the console.

## Milestones

Each one is committed when it passes on the device.

| # | milestone | done when |
|---|---|---|
| P1 | skeleton: the build, the display, the encoder and BOOT menu, the GCL console (`crates/gcl` shared with the firmware) | the menu turns, selects and goes back; `help` and `status` answer; the firmware's GCL cases still pass |
| P2 | the rails and power reporting: both switches and INA226s, FAULT and ALERT, the back-feed check | `power on/off/cycle/watch` with mA and V on screen and console; on 3.3 V a 15 Ohm load (220 mA, under U1's 234) trips the ALERT, a 10 Ohm one (330 mA) U1; on 5 V a 3.3 Ohm one (1.5 A) U2; never both rails on; a scope on 3V3 through a deliberate short |
| P3 | the pin layer | `pin set/get/pulse/pwm/count/measure/analog` on every wire, checked with a loop-back wire |
| P4 | I2C probe and the `i2c` commands: the scan, the identification, the dual-mode straps | every I2C part we own identified, both straps |
| P5 | I2C validate: the drivers, the self-tests, the live views | PASS on known-good parts; a REJECT shown on a known-bad one |
| P6 | SPI probe and validate and the `spi` commands (LSM6DSO32, SD card) | the LSM6DSO32 on SPI and I2C off one cable |
| P7 | UART: GNSS probe and validate, the sky view, the `uart` commands | NEO-6M, NEO-M8N identified; safe boot flagged |
| P8 | servos: the `servo` bus and commands, validate with the flight drivers' sweep, tune for the end stops | an SG90 and an MG90S validated; the MG90S's end stops found within its known 555-2333 us |
| P9 | tune with the measured clock | the I2C, SPI and UART ladders with error % per step |
| P10 | scripts: `tools/proper.py run`, the stored scripts in the menu | the ADXL375 script above passes; a stored script runs from the menu |
| P11 | the current references from known-good units | REJECT on a current off its reference |

## Open

- **1 MHz I2C on the C6** is outside its specification; the measured clock tells what the steps above 400 kHz really
  ran.
- **GPIO0 and GPIO1 during start-up** (the 32 kHz oscillator powered briefly with no crystal): scope once.
- **VL53L4CX and VL53L4CD** read the same model id; only their range separates them.
- **Do the recorder's and proper's builds share esp-idf-sys's output** under the one target dir (each would rebuild
  ESP-IDF after the other)? Measure on the first build.

## Not in scope

- QSPI: none of our parts use it, and the C6's fast SPI pins 6 and 7 are the instrument bus.
- I3C: the C6 has no controller; the BMM350, our only I3C part, runs on I2C.
- Wi-Fi, an SD card log on proper itself.
