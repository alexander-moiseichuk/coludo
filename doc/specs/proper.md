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
| **validate** | is it healthy: our own flight driver runs it, plus the datasheet self-tests, the current it draws and a replug; PASS, MARGINAL or REJECT with the reasons |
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
| J1 | the test cable's header, **1x9 female, 2.54 mm**, on the board's top edge: 5 V, the part's GND, 3.3 V, then the six signal wires | see [The test cable](#the-test-cable) |
| INA226 | module at **0x40**, shunt **0.1 Ohm (R100)**, in the **part's GND return**: J1-2 -> shunt -> GND | the part's whole current, on 5 V and 3.3 V alike; 25 uA steps, 0.82 A full scale |
| capacitors | **47 uF + 100 nF** across J1's 3.3 V, **100 uF + 100 nF** across J1's 5 V, both to GND (the system's, not the part's) | see [Power and measurement](#power-and-measurement) |
| resistors | 2 x **2.2 kOhm** (wires 4 and 5 to 3.3 V), **47 kOhm** (wire 7 to 3.3 V), 2 x **10 kOhm** (the 5 V divider to D2), 2 x **220 kOhm** (any equal pair 100k-470k) + **100 nF** (the battery divider to MTDI) | see [Wiring](#wiring) |
| battery | a **1S LiPo** on the XIAO's back pads (BAT+, BAT-), **SW1 in BAT+** (switch the plus, never the minus) | for GNSS outdoors; the XIAO charges it from USB at 120 mA (its red CHG LED) |
| build | perfboard, the XIAO on female headers | the INA226 and J1 need a board; flying wires on the XIAO would not hold |

The C6 rather than a C3: the same target and toolchain the flight recorder already builds on cheeta (the C3 is
`riscv32imc`, without hardware atomics); **two** I2C controllers, so the display and the INA226 sit on their own bus,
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
| D2 | 2 | **5 V sense** (ADC1): J1-1 through a 10k/10k divider; 0 V on the battery (no USB) |
| D3 | 21 | encoder **CLK** (A) |
| D4 | 22 | encoder **DT** (B) |
| D5 | 23 | encoder **SW** (the push; the C6's pull-up on, KY-040 modules often leave theirs unfitted) |
| back pad MTCK | 6 | instrument bus **SDA** (the C6's low-power I2C: its only pins) |
| back pad MTDO | 7 | instrument bus **SCL** |
| back pad MTMS | 4 | the INA226's **ALERT** (open-drain, latched): the part passed its current limit |
| BOOT | 9 | the fallback button (on the board) |
| yellow LED | 15 | busy / verdict (on the board, active low) |
| 5V | - | J1-1 (the host's USB VBUS) |
| 3V3 | - | J1-3, the INA226, the display, the encoder |
| GND | - | the system's ground: the INA226's IN-, the capacitors, the display, the encoder |
| back pad MTDI | 5 | **battery sense** (ADC1): the cell after SW1 through a 220k/220k divider, 100 nF at the pin |
| D6 | 16 | unused (the ROM drives it at every reset) |

Why these pins, from the XIAO schematic and the C6 datasheet:

- **The fast group faces J1**: SDA/MOSI, SCL/SCK, MISO and CS on the row next to it, the shortest wires for the 1 MHz
  I2C and 40 MHz SPI steps of a tune. The 5V, GND and 3V3 pins of the same row sit in J1's order too.
- **D6 (GPIO16) carries nothing to the part**: the boot ROM drives it high and prints its log there on every reset,
  panic and flash session, before our firmware runs.
- **GPIO0 and GPIO1** are the 32 kHz crystal pads (no crystal is fitted); the app powers that oscillator briefly at
  start, and its effect on the pins is not documented, so they carry only part signals (INT, XSHUT).
- **GPIO6 and GPIO7 are fixed** for the low-power I2C (ESP-IDF 5.5.5 refuses others). They are pads on the XIAO's back,
  next to the EN pad: solder with care. MTMS, beside them, carries the ALERT. Pad JTAG is off (JTAG runs over USB).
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
| 1 | 5V | - | - | - | 5 V (red) |
| 2 | the part's GND, through the shunt | GND | GND | GND | GND (brown) |
| 3 | 3V3 | 3.3 V | 3.3 V | 3.3 V | - |
| 4 | D10 | SDA | MOSI (SDA/SDI on the silk) | TX: to the part's RX | - |
| 5 | D9 | SCL | SCK (SCL on the silk) | RX: from the part's TX | - |
| 6 | D8 | SDO driven low or high: the address strap | MISO (SDO) | PPS | - |
| 7 | D7 | CS held high: I2C on a dual-mode part | CS | - | - |
| 8 | D0 | INT | INT | - | - |
| 9 | D1 | XSHUT / RST | - | - | signal (orange) |

- **J1-2 is the part's only ground.** The part must not reach GND any other way (a module also on a PC's USB, a probe
  clip's ground): that current would bypass the shunt.
- **Wire 1 is the XIAO's 5V, live whenever proper is on.** 3.3 V has its own wire (3): a 3.3 V part goes on wire 3,
  never on wire 1; only a servo uses wire 1.
- **Wires 4 and 5 carry 2.2 kOhm pull-ups** to 3.3 V, sized for the 1 MHz tune steps on short wires. They are harmless
  on SPI and UART lines (both idle high). The C6's internal pull-ups stay off: 45 kOhm is too weak above 100 kHz.
- **Wire 7 carries 47 kOhm** to 3.3 V: CS is high the moment the part powers up, so a dual-mode part (LSM6DSO32,
  BMI323, BMP280, BMP581) boots in I2C mode, and a floating CS can't latch it into SPI.
- **A servo** plugs in with three jumpers (its brown, red, orange to wires 2, 1, 9); 3.3 V logic drives both servo
  types.
- The parts: DFRobot Gravity PH2.0 (the ICP-10111's SEN0517) and Qwiic/JST-SH (the Adafruit VL53L4CX, ADXL375)
  through adapter cables; a bare breakout through a 2.54 mm pogo-pin test clip, so its headers are soldered only
  after it passes.

### Power and measurement

The part runs from the XIAO's own 3V3 and 5V; one INA226 in its ground return measures it:

- **The shunt sits between J1-2 and GND** (IN+ on the part's side, IN- on the system's). Every current the part draws
  returns through J1-2, whichever supply it came from, so one monitor reads a servo on 5 V and a sensor on 3.3 V
  alike, exactly: no baseline of proper's own draw to subtract, and none of the OLED's pixels or the CPU's load in the
  number. The INA226 measures down to 0 V of common mode, so a low-side shunt is in its range.
- **The part's ground sits I x R above GND**: 2.5 mV at 25 mA, 80 mV at a servo's 0.8 A. Logic thresholds are a volt
  away, so the signals do not notice.
- **R100**: 25 uA steps, 0.82 A full scale (the MG90S peaks at ~0.79 A; nothing heavier is planned). CAL = 2048,
  Current_LSB 25 uA.
- **The resolution**: one step is 25 uA, and the INA226's own offset is about a step, so a current under 0.1 mA
  cannot be told from nothing: it shows as `<0.10mA`, plugs no part in and proves no wire (a 326 kOhm on 3.3 V, 10 uA,
  read 14 uA). A part's uA sleep current needs a larger shunt or a uA meter.
- **Both supplies are measured, neither assumed.** The INA226 reads the voltage of one node only, the one its VBS
  pin is wired to: **VBS reads J1-3**, the 3.3 V, in 1.25 mV steps. **D2 reads J1-1**, the 5 V (the host's USB VBUS,
  4.75-5.25 V in the USB spec, sagging under a servo), through a 10k/10k divider on the C6's calibrated ADC (about
  1-2 %). **VBS is not joined to IN-** as the module's usual jumper has it: that is right for a high-side shunt, but here
  IN- is GND and the voltage would read 0.
- **The part sees its supply minus the shunt's drop** (the low side lifts its ground by I x 0.1 Ohm: 2.5 mV at 25 mA,
  80 mV at 0.8 A); the firmware subtracts it, so the volts shown are the part's own. The power is worked out per bus
  (the INA226's power register assumes VBS's node): a servo's from the current and the 5 V, every other part's from the
  current and the 3.3 V. A sagging supply shows on the power page and in the result.
- **`power zero`** (J1 empty) measures the INA226's own offset (up to 10 uV, 100 uA on R100), the mean of 64
  readings, and keeps it in NVS (`zero_ua`; refused past 250 uA: a part still drawing); every reading after subtracts
  it. The first board: -19 uA.
- **`power trim`** takes a meter's reading of J1-1 (`vbus_mv=`) or of the cell at BAT+ (`cell_mv=`) and keeps the
  divider's trim, the meter over the ADC in ppm, in NVS (namespace `proper`, keys `vbus_ppm` and `cell_ppm`; refused
  past 5 %: a wrong probe point); every reading after is scaled by it. An equal pair halves whatever its value, but
  two 5 % parts can differ by 4 %, and the ADC adds its own 1-2 %: one factor per board covers both. The first board
  (2026-10-18): the cell 0.9809 (ADC 3.689 V, meter 3.618 V: R6 and R7 about 4 % apart), the 5 V 0.9974 (5.335 V,
  meter 5.321 V). The bring-up check (`tools/proper_bringup.py`) reads the same keys, so its trims carry over: the
  firmware's partition table keeps `nvs` where MicroPython has it.
- **`power trim ohms=<R>`** (`rail=3v3`, or `5v` for a load on J1-1) takes a measured load and keeps the current's
  trim: the rail's volts less the shunt drop over R, against the zeroed mean of 64 readings (`current_ppm`; at least
  2 mA through the load, 80 steps for a 1 % trim; refused past 25 %: a wrong `ohms=`). The first board's INA226 read
  x1.137 on 3576 Ohm and 357.4 Ohm on 3.3 V and 129.3 Ohm on 5 V alike: one gain, not the rails or the chip -- the
  module's header pins and solder carry the current inside its sense points, with the R100 (~114 mOhm effective).
- **The ALERT** (on MTMS, each fall counted by an interrupt, so a trip shorter than a reading is still seen) trips at
  the part's limit (`power limit ma=`, default 150; 1000 for a servo; back to the bus's own when the bus changes),
  written in the INA226's own scale so the current trim holds there too (150 true mA reads 170 on the first board):
  the firmware stops driving the part at once (every wire floats, a servo's pulses stop and it goes limp) and the
  display says to unplug it; a push then opens the checklist afresh. There is no switch to cut the supply.
- **The capacitors sit across J1 to GND** (the system's): they hold the supplies through a part's peaks, and since the
  part's current still returns through J1-2, the shunt still reads its true peaks. 100 uF on 5 V, not more: USB limits
  what a device may load VBUS with at plug-in, and hosts tolerate about that much.
- **The 5 V is the host's USB VBUS**: a USB 2.0 port gives 500 mA, a USB 3.0 port 900 mA. A servo's 0.8 A start
  needs a USB 3.0 port or a powered hub; on a weaker port the XIAO browns out and proper restarts.
- **On the battery** (GNSS outdoors) there is no 5 V: the XIAO's 5V pin is the USB VBUS, and its diode keeps the cell
  off it, so J1-1 is dead and servos need USB. Everything on 3.3 V runs, and the INA226 measures the part as before.
  D2 reading 0 V tells proper it runs on the cell; MTDI reads the cell (half of it, the 220k/220k divider: 9.5 uA, only
  while SW1 is on; drawn out on page 2 of the wiring drawing). Budget: the C6 with its radio off ~30 mA, the OLED 10-20 mA, a GNSS 25-67 mA, so ~100 mA: a
  1000 mAh cell gives 8-10 hours, a 500 mAh one 4-5.
- **No PC outdoors**: every result is also kept on proper (NVS, the last 32), and `results` lists them over USB back
  home, as the result lines below.

What the simplicity costs, and how proper works around it:

- **No power switch**: the part is powered from the moment it is plugged in. Where a test needs a power cycle (a
  latch-up check, a GNSS cold start, a Bosch part left in SPI mode by a CS low) the display
  asks to unplug and replug, and the INA226 sees both: the current falls to ~0, then returns. Plug and unplug with a
  steady hand: a pin touching first can upset a part (the taster's cluster once latched up so).
- **GND and 3V3 first, signals last** (and out first on an unplug): wires 4 and 5 carry 2.2 kOhm and wire 7 a 47 kOhm
  pull-up to proper's always-live 3.3 V, so a part whose signal wires go in before its supply is powered through
  them. An LSM6DSO32 breakout lit its LED from SDA and SCL alone, came up from that back-fed rail without a clean
  power-on reset, and stayed deaf at both addresses until it was plugged again supply first.
- **No current limit**: a short on 3.3 V pulls the XIAO's own rail down and proper restarts; a short on 5 V meets the
  host port's limit. The ALERT catches a part drawing too much, short of a short.
- **A part already powered when proper boots** sees the C6's pins settle: the CS wire (GPIO17) has its 45 kOhm pull-up
  through the reset, and the 47 kOhm keeps CS high anyway.

**The servo bus trips in software** (2026-10-19): the INA226 reads at most +81.92 mV on proper's 0.1 Ohm shunt (~720
true mA), and its ALERT limit is signed, so a 1 A trip cannot be set (written as 45480 it reads negative and holds the
ALERT for good: fixed in `drivers::ina226::alert_limit`). Capped at its top, it cut every move at the start spike
(three moves, three ALERTs, the servo never moved). On the servo bus the hardware ALERT is disarmed
(`Ina226::disarm`) and the power thread trips instead: the current over the limit for 5 readings in a row (~45 ms) is
a stall or a short, a start spike (a few ms) is not. The limit is capped at 95 % of the shunt's top (~684 mA), so a
saturated reading still exceeds it. The other buses keep the hardware ALERT.

### Power reporting

The part's current is measured all the time, and shown everywhere:

- **Every screen's top line**: the part's milliamps and its supply's volts (the 3.3 V, or the 5 V for a servo), live
  (5 Hz), and the battery's charge when there is no USB.
- **The power page** (from any result, or the menu): the current over time (the 128 px trace, auto-scaled to the
  action's length: each column the largest reading of its span, neighbours merging as the time grows, so no peak is
  lost), now / minimum / average / maximum, the peak at plug-in, and the energy since plug-in (mAh and mJ). A plug-in
  is the current rising past 0.1 mA; under it for 0.5 s is an unplug, and the figures stay until the next part.
- **Every result** carries the part's current at rest, while measuring, and its peak, next to its reference (P11);
  a servo's adds the energy per move.
- **The console**: `power` answers the same figures; `power watch` streams them (below).
- **Sampling**: shunt and bus every 1.1 ms with 4 averaged, read every 9 ms by the power thread for the trace, the
  figures and the energy; the plug-in's peak is the largest reading within 200 ms of it. Still to come: the shunt
  alone at 140 us for the true inrush peak, and a servo's move at 1.1 ms unaveraged (P8).

## Wiring

![proper's wiring](../proper_wiring.svg)

Page 1 is the perfboard, top view; page 2 draws out the two sense dividers (the battery on MTDI: R6, R7, C5; the
USB 5 V on D2: R4, R5) and the test wires' pull-ups (R1, R2, R3: each J1 wire straight to its XIAO pin, the resistor
from that wire to 3V3, never in series). The drawing is generated: `python3 tools/proper_wiring_svg.py`. The soldered
board is checked by `tools/proper_bringup.py` (MicroPython, `mpremote connect /dev/ttyACMn run
tools/proper_bringup.py`) before its firmware exists.

The perfboard from the top, as it is laid out: J1 on the top edge, the XIAO on the left edge with its USB-C out of it
(the cable plugs in from the left), the display in the centre, the KY-040 on the right, the INA226 at the bottom. Wires
that route without crossing are drawn (dashed: on the underside); the others meet by their net's tag.

Net by net, to tick off while soldering (R and C numbers as in the drawing):

| net | connects |
|---|---|
| 3V3 | XIAO 3V3 · J1-3 · C1 47 uF and C2 100 nF to GND, at J1 · R1, R2 2.2 kOhm · R3 47 kOhm · INA226 VCC and VBS · OLED VCC · KY-040 + |
| 5V | XIAO 5V · J1-1 · C3 100 uF and C4 100 nF to GND, at J1 · R4 10 kOhm (the divider's top) |
| PGND (the part's ground) | J1-2 · INA226 IN+ (nothing else) |
| GND | XIAO GND · INA226 IN- and GND · C1..C4 · R5 · R7 · C5 · OLED GND · KY-040 GND |
| SDA_I | XIAO back pad MTCK (GPIO6) · INA226 SDA · OLED SDA |
| SCL_I | XIAO back pad MTDO (GPIO7) · INA226 SCL · OLED SCL |
| ALERT | INA226 ALE · XIAO back pad MTMS (GPIO4) (the module's pull-up, or the C6's) |
| 5V_SENSE | R4 10 kOhm (from 5V) · R5 10 kOhm (to GND) · XIAO D2 (GPIO2) |
| CELL | the cell's + · SW1 |
| BAT | SW1 · XIAO back pad BAT+ · R6 220 kOhm (the battery divider's top) |
| BAT- | the cell's - · XIAO back pad BAT- |
| BAT_SENSE | R6 220 kOhm (from BAT) · R7 220 kOhm (to GND) · C5 100 nF (to GND) · XIAO back pad MTDI (GPIO5) |
| W4 | XIAO D10 (GPIO18) · R1 2.2 kOhm to 3V3 · J1-4 |
| W5 | XIAO D9 (GPIO20) · R2 2.2 kOhm to 3V3 · J1-5 |
| W6 | XIAO D8 (GPIO19) · J1-6 |
| W7 | XIAO D7 (GPIO17) · R3 47 kOhm to 3V3 · J1-7 |
| W8 | XIAO D0 (GPIO0) · J1-8 |
| W9 | XIAO D1 (GPIO1) · J1-9 |
| ENC CLK | XIAO D3 (GPIO21) · KY-040 CLK |
| ENC DT | XIAO D4 (GPIO22) · KY-040 DT |
| ENC SW | XIAO D5 (GPIO23) · KY-040 SW |
| (none) | XIAO D6: not connected |

Before soldering:

- **The INA226 module, low side**: IN+ to J1-2 (PGND), IN- to GND; **VBS to J1-3** (3.3 V). Do **not** join VBS to
  IN- (the module's usual jumper, for a high-side shunt): on the low side IN- is ground, and the voltage would read 0; A0 and A1 to GND (0x40); the stock R100 shunt. Its ALE pull-up, if it
  has one, can stay.
- **PGND stays apart from GND**: J1-2 reaches GND only through the shunt. C1..C4 go to GND, not to J1-2.
- **C3** (100 uF, electrolytic) the right way round.
- **The XIAO on female headers**, so it can come off; the back pads with thin wire (the EN pad is next to them).
- **The OLED on 3V3**, never 5V.
- **The battery**: SW1 in BAT+ (the plus, never the minus); the cell's polarity checked twice before it meets the pads
  (the XIAO has no reverse protection on them); the battery divider after SW1, so an idle proper draws nothing. The
  cell charges from USB only with SW1 on.

Before the first power-up, with a meter: 3V3 and 5V to GND not shorted; J1-2 to GND ~0.1 Ohm (the shunt) and to 3V3
open. Then on USB with no firmware yet: J1-3 at ~3.3 V, J1-1 at ~5 V, D2 at half of J1-1.

## Buses

| bus | controller | pins | speed | notes |
|---|---|---|---|---|
| instrument | LP I2C (port 1) | 6, 7 | 400 kHz | the display and the INA226 only. Clock source `LP_I2C_SCLK_XTAL_D2` (an exact 20 MHz; the default RC is uncalibrated and a zeroed config fails) |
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
- **Menu**: Bus (AUTO, I2C, SPI, UART, SERVO, PINS; then the settings) -> Part (any, or one of the known parts on that bus) -> the
  **wiring checklist** -> Action (probe, validate, tune, power, scripts) -> runs. The result has pages: turn through them,
  hold to go back to the menu. A value (the current limit, a clock) is set by turning.
- **Settings** (the bus list's last entry, the operator's ask of 2026-10-19): the calibration on one page -- the zero,
  the current trim, the 5 V and cell trims, the ALERT's limit. A push on the zero re-zeroes from the last ~0.6 s of
  readings (J1 empty); a push on the others edits them: each click a step (0.01 % for a trim, 5 mA for the limit),
  the corrected reading shown live beside it, so the operator turns until proper agrees with a meter; a push keeps it
  (NVS; the limit only until the bus changes), a hold drops it. Every value is held to its bounds (the zero 250 uA,
  the current trim 25 %, a divider's 5 %, the limit 1..1000 mA), the same for the knob, `settings set` and a corrupt
  NVS key; the page's last line says what was kept, or why not.
- **Every screen**: the top line shows the bus, the part's mA and V; the bottom line shows what a turn, a
  push and a hold do.
- **Pages**:
  - probe: the part, address or baud rate, id, firmware text;
  - validate: the verdict and its reasons, then a live view: an IMU's three axes, a barometer's pressure trace, a
    laser's range, the INA226's own reading, a GNSS sky view (one bar per satellite's C/N0, the fix and the antenna
    state);
  - tune: one bar per clock step (its error %), the highest clean step, the margin over the fleet's setting;
  - a servo: its current through a sweep, the energy per move, the end stops found.
- **The yellow LED**: lit while a test runs; after it, off for PASS, slow blink for MARGINAL, fast blink for REJECT.

### The wiring checklist

Once a bus (or SERVO, or PINS) is chosen and the part is plugged in, the display shows a **checklist** of the wires
that mode uses: each J1 wire, where it goes on the part, and whether it is confirmed. The action runs only after the
list is confirmed, so a wire in the wrong hole is caught before a test reads it as a dead part. proper **ticks what it
can prove itself**, and the operator confirms the rest with a push:

```text
servo wiring
1 5v    red   ??
2 gnd   brown ok 6.0mA
9 sig   orang ok +0.1A
push: confirm all
```

```text
i2c icp10111 sen0517
2 gnd > gnd     ok 1.8mA
3 3v3 > vcc     ok 3.29V
4 sda > d       ok high
5 scl > c       ok high
  ack @0x63     ok
all proven: push=run
```

Every word on the screen is lower case, as the console's (`bus i2c`); units keep theirs (mA, uA, V, mW, Hz), and the
cable's colours are shown as the operator typed them. The P1 lists name no part pin yet (`2 gnd   brown ok 1.8mA`:
the wire, its role, its colour, its state); the part tables (P4) add the `> pin` column.

What proper proves by itself, wire by wire (`ok` with the evidence, `??` while waiting, `NO` with a one-line hint):

| wire | proven by |
|---|---|
| 2 GND and the supply (1 or 3) | the INA226 sees the part draw current once it is plugged in (the part's ground is only J1-2, so a current means wire 2 is in) |
| 4, 5 for I2C | both lines read high at rest (the pull-ups reach them), then the part ACKs its address; a line held low names the wire |
| 6 SDO, 7 CS on a dual-mode part | the part answers at the other address with SDO flipped; CS when the SPI id reads right |
| 4, 5, 6, 7 for SPI | an id read that is neither 0x00 (CS not asserting) nor 0xFF (nothing drives MISO), as the drivers classify it |
| 5 for UART (the part's TX) | checksum-valid bytes arrive; 4 (our TX into the part's RX) when the part answers a poll (MON-VER) |
| 6 PPS | `pin count` sees one edge a second once the GNSS has a fix (`??` until then, never `NO`) |
| 8 INT | edges at the data rate once the driver routes data-ready to it |
| 9 XSHUT / RST | the part leaves the bus while the line is held low and comes back after |
| 1 5V and 9 for a servo | the current rises when the pulses start (the servo holds its position) |

- **For a bus with no part chosen** the list shows the bus's roles, the optional wires marked (I2C: 2, 3, 4, 5 always;
  6, 7, 8, 9 only when the part has them).
- **For a known part** each line names the breakout's own pin, from a table in proper with one entry per part and
  breakout: the SEN0697's VCC GND SCL SDA INT1, the LSM6DSO32 breakout's bottom row (VIN GND SCL SDA DO CS I1, never
  the top AUX row), the SDP810's bare pins (1 SCL, 2 VDD, 3 GND, 4 SDA, counted from the "1" mark), a GNSS module's
  VCC GND TX RX PPS (its TX on our RX, wire 5), an SD module's 3V3 GND MOSI SCK MISO CS, a servo's brown red orange.
- **The colours are the operator's own**: `cable colour wire=<n> name=<text>` keeps each wire's colour in NVS, and the
  list shows it after the wire, so the screen speaks the colours of the cable on the bench.
- **A wire in the wrong place** shows as `NO` with the likely cause (SDA low: wire 4 on the wrong pin or the part
  unpowered; 0xFF on SPI: wire 6 not on MISO), and the action waits.
- **After an ALERT** the list comes back with the supply wires first.
- **The console** prints the same list with its states: `wiring` (the selected bus or part) or `wiring part=<name>`;
  `wiring confirm` stands for the push.

**AUTO** tries the buses from the safest to the most invasive:

1. **UART**: listen only.
2. **I2C**: the scan and read-only id reads.
3. **SPI**: only when nothing answered. SPI on wires 4 and 5 toggles an I2C part's SDA and SCL, and could form a write.

AUTO never picks SERVO.

## Command line: GCL

The console speaks the **Glider Command Language**, the flight firmware's own (`crates/gcl`,
doc/specs/cc-protocol.md): positional words, then `name=value` parameters; one declaration per command (its words,
its parameters with kind, range and default, its help), which the parser, the validation and `help` all read, so a
typo is answered with the names the command does take; replies are CC lines, `ok ...` with `name=value` figures or
`err <code> ...`. The registry and its parser move out of the firmware into a shared crate (`crates/gcl`, host-tested)
that the firmware and proper both use; it gains a hex kind for addresses and bytes (`address=63`, `bytes=efc8`).

The console is USB-Serial-JTAG **with its driver installed** (the flight recorder ran without it, which loses unread
bytes and glues the FIFO's last 64 onto the next reply). It reads and writes the driver itself, not stdio (IDF's VFS
refuses both while its tick hook judges no host present). After a power-on boot the first board's console was deaf
to the host -- its counters showed every byte arriving and every reply handed over, none leaving: the ROM's and the
bootloader's prints, made before any host read, leave a partial packet nobody marked done in the TX FIFO, the FIFO
never empties, and the driver refills it only on that empty interrupt. The console marks the FIFO's data done
(WR_DONE) after the install and whenever the driver holds bytes two seconds running. When a host opens the port its
tty echoes what arrives until set raw, so the console ignores its own log lines (`I (199) ...`) coming back.

Three layers, from the action down to one pin. The display shows what runs, whichever layer it comes from.

### Actions

| command | does |
|---|---|
| `bus auto\|i2c\|spi\|uart\|servo\|pins` | select what the wires are (the display follows); `pins` leaves every wire to the pin commands |
| `probe` | as the menu |
| `validate part=<name> address=<hex>` | as the menu; `part` skips the identification (`validate part=bmp280`), at its driver's address unless given |
| `tune part=<name> address=<hex> low=<hz> high=<hz>` | as the menu, within a range of clock steps; a `step;tune;...` line per step with its counts |
| `scan` | the I2C scan only, every address with its answer |
| `status` | the part's current, the bus, the last verdict, USB or the battery and its volts |
| `wiring part=<name>` | the wiring checklist with its states, as on the display (the selected bus or part without `part`); `wiring confirm` stands for the push |
| `cable colour wire=<n> name=<text>` | the colour of a J1 wire, kept in NVS for the checklist; `cable` lists them |
| `results` | the results kept on proper (the last 32), newest first, as result lines |
| `trace on\|off` | log every bus transaction, in the shape `drivers::mock::MockBus` replays |
| `ui` | the screen's text as the display draws it (status, title, body and its selected line, hints), as JSON |
| `ui press key=next\|previous\|select\|back` | a turn, a push or a hold, through the menu the knob drives: the menu is tested with no hand on it |

`validate` runs its steps in order; each step is also a command of its own, to repeat or debug one:
`identify`, `setup`, `read count=<n>` (the driver's reads with its verdict counters), `selftest`, `cycle` (asks for an
unplug and a replug, sees both in the current, identifies again).

### Power

| command | does |
|---|---|
| `power` | the part's figures: `ok power ma=12.40 mv=3297 mw=40.9 peak_ma=86.0 mah=0.012 vbus_mv=5012` |
| `power watch period_ms=<ms> seconds=<s>` | one figures line per period |
| `power limit ma=<ma>` | the ALERT's threshold (default 150; 1000 for a servo): past it the firmware stops driving the part |
| `power zero` | with J1 empty: the INA226's own offset, kept in NVS and subtracted from every reading after |
| `power trim vbus_mv=<mv>` / `cell_mv=<mv>` | a meter's reading of J1-1 or the cell: the divider's trim, kept in NVS (refused past 5 %) |
| `power trim ohms=<R> rail=3v3\|5v` | a measured load on that rail: the current's trim, kept in NVS (at least 2 mA; refused past 25 %) |
| `settings` | the calibration as the settings page shows it, each value with its bounds |
| `settings set key=zero_ua\|current_ppm\|vbus_ppm\|cell_ppm\|limit_ma value=<n>` | one value, as the page's knob sets it: held to its bounds, kept in NVS (the limit only until the bus changes) |

**Backup and restore** (a XIAO swap): `tools/proper_backup.py backup [--raw]` reads `settings`, `cable` and the field
log (`log read`) into `settings.json` and `field_log.txt`, with `--raw` also the nvs and log partitions' images
(esptool; it resets proper), under `~/src/dooing/device_backups/coludo/proper/<time>/`, outside git;
`tools/proper_backup.py restore <dir>` writes the four kept values and the colours back through `settings set` and
`cable colour` and reads them back (exit 1 on any difference). The INA226 and its shunt stay on the perfboard, so its
zero and current trim carry over; the divider trims include the C6's ADC: after a swap, a meter check with `power trim`.

### Buses

The raw transactions, on the selected bus at its current settings:

| command | does |
|---|---|
| `i2c speed hz=<hz> stretch_ms=<ms>` | the clock and the clock-stretch timeout |
| `i2c write address=<hex> bytes=<hex>` | one write |
| `i2c read address=<hex> count=<n> bytes=<hex>` | a write of `bytes` (a register), then a read of `count` |
| `i2c general-call` | the general call (the part is alone on the bus) |
| `i2c strap sdo=low\|high\|float` | wire 6 (SDO, the dual-mode parts' address strap) driven or floating; the parts read it at every transaction |
| `i2c straps` | the menu's straps: SDO driven low, then high, two scans at each, then floating; wire 6 proven by one pair's two addresses |
| `i2c watch address=<hex> bytes=<hex> count=<n> reads=<n> period_us=<us>` | a register read many times: how often it changed and the gaps between changes (a part's real conversion cadence) |
| `spi speed hz=<hz> mode=<0..3>` | the clock and the mode |
| `spi transfer bytes=<hex> expect=<hex>` | one full-duplex transfer under CS: `ok bytes=<the bytes read>` |
| `spi watch line=sck\|mosi\|cs bytes=<hex>` | one frame with an RMT receiver on that line (the pad given back to SPI2's own signal): its edges, its clock, the bytes read |
| `uart speed baud=<n>` | the rate |
| `uart send bytes=<hex>` or `text=<text>` | send |
| `uart listen ms=<ms>` | everything received in that time, with its NMEA / UBX / CASIC frames counted |
| `servo move us=<pulse>` | one pulse width on wire 9 at 50 Hz (its duty changed in place, no stray pulse), the current 300 ms after |
| `servo off` | the pulses stop (the servo goes limp) |

Every read takes `expect=<hex>` (`.` is any nibble: `expect=..6c`): a mismatch answers `err mismatch`. That makes a
script a test.

### Pins

The bus `pins` hands the six signal wires to these commands. **Wires by number (4 to 9), never by GPIO**: a typo cannot
reach the USB, the flash or the instrument bus. Between actions, and after an ALERT, every wire floats.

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
| `pin loop from=<n> to=<n>` | one jumper between two wires, every layer checked across it: the levels, a 1 kHz 25 % PWM measured and counted, a 100 kHz PWM on the 12.5 ns ticks, three 200 us low pulses (the receiver armed first), and on 8/9 the voltage at both levels; `err mismatch` names what failed. P3's acceptance, and a cable check after |

`count`, `measure`, `pulse` and `analog` take a floating wire and leave it floating as it was; a driven wire is
refused. Three IDF traps the first loop-back found: a low pulse inverts the RMT's output in the GPIO matrix, which
outlives the channel and which `gpio_config` does not clear (`pin set` then drove the opposite level: every drive now
connects the plain GPIO output itself); the LEDC reserves its pin and never gives it back (the next driver on that
wire warned "GPIO 18 is not usable": a stopped PWM revokes it); and a steady signal never ends an RMT reception (a
measure now takes the first full buffer, IDF's partial reception, copied in the interrupt since IDF then reuses the
buffer).

### Scripts

A script is a GCL file, one line per line, `#` comments; the run stops at the first `err`. That covers a part with no
driver yet, or a check the built-in actions do not make, with no new firmware:

```text
# ADXL375 on I2C: the id, and its scratch register written and read back
bus i2c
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

1. **Find the rate by listening**, never by sending: a u-blox ignores valid frames for about a second after one sent at
   the wrong rate (firmware/src/gnss.rs). 9600, 38400, 115200, 4800, 19200, 57600, 230400, 460800; 1.2 s each; only
   checksum-valid traffic counts, through the flight code's own checks (`gnss::checksum_ok`, `gnss::ubx::Frames`): NMEA
   `$...*hh` and UBX `B5 62` (CASIC's binary is not counted: the ATGM talks NMEA from power-on).
2. **Crossed TX and RX**: silent at every rate, the same again with RX on wire 4 and TX on wire 5. Whose TX is which is
   the usual slip (the operator: "like plugging USB-A"), so a module heard only so is used as wired from then on and
   passes, the crossing told ("tx/rx crossed, used as is"; the checklist's wire 4 "is tx"). The screen names the
   part's pin each wire goes to (`its rx`, `its tx`), and the drawing `part RX` / `part TX`: `tx>rx` and a bare `TX`
   read as "to its TX".
3. **Ask at that rate**: u-blox MON-VER (software, hardware, the `MOD=` extension; a NEO-6M has none: hardware
   00040007 names it), MON-HW (safe boot, antenna OK / OPEN / SHORT, jamming) and SEC-UNIQID (the chip's unique id:
   it tells apart two modules of one firmware, which MON-VER cannot); CASIC `$PCAS06,0` and `,1`, answered
   as `$GPTXT` texts (`SW=`, `HW=ATGM336H,...`). Each family ignores the other's polls. An answer proves the part's RX
   (our wire 4); traffic alone is marginal ("no poll answered, wire 4 to its rx?").
4. **Silent at every rate**: MON-VER and MON-HW at 9600. MON-HW's safe-boot flag rejects (M8N #1 answered and
   acknowledged but never navigated); both answered with no flag is a module whose periodic output is off (kept in its
   backup RAM: marginal, the flight bring-up turns it on); MON-VER alone stays a safe-boot suspect (rejected).

5. **The field page** (validate's live view on the uart bus; the menu alone runs it, proper on its battery under
   open sky): the sky asked every second while it shows (RAM only: a NEO-6M's GSV and GSA every 5th fix, an ATGM's
   every 10th as 9600 baud allows, a NEO-M8N's NAV-SAT every 5th solution), a u-blox's MON-HW polled every 2 s, and
   the module read through the flight engine and `proper_ui::field`: the fix mode with the satellites used of in view,
   the time to first fix from the page's start, the DOPs and a u-blox's accuracy estimates (shown with a fix only: a
   module with none reports DOP 99.99, 4295 km and an altitude it never measured), the four strongest C/N0's mean and
   the strongest (the >= ~40 dB-Hz yardstick), the satellites used and in view per constellation, the antenna (OK,
   OPEN, SHORT; a u-blox's power, AGC, noise and jamming indicator), the solutions a second over the last 5 s, the
   altitude and speed. A bar a satellite on top, its C/N0 over 50 dB-Hz, a used one wide, an unused one thin. No
   position is shown or logged.
6. **The field log**: the page's row every second on proper's own flash (a raw `log` partition, 1.9 MB, ~4 h at a row
   a second; plain `;` text, so a cell dying mid-write cuts the last line and nothing else), each session opened with a
   `#` line (the module, the rate, proper's uptime) and the header (`seconds;utc;mode;used;in_view;hdop;pdop;vdop;
   h_acc_m;v_acc_m;cn0_top4;cn0_max;antenna;antenna_power;agc;noise;jam;rate_hz;altitude_m;speed_ms;ttff_s`; the
   module's UTC beside the operator's notes). `log` (used of capacity), `log read from= bytes=` (lines as `log;...`,
   `next=` to page on), `log clear`. The UART's interrupt runs from IRAM, so a sector erase's paused cache drops no
   byte. On the operator's M8 indoors: no fix, antenna OK and powered, AGC 5148, noise ~100, jam ~48, 5 Hz, a row a
   second.

The operator's M8 that the board firmware saw in safe boot on 2026-10-15 (id c315fe0042) boots its flash firmware
on proper (EXT CORE 3.01, ADR 4.11, protocol 19.10, safe boot off, antenna OK) and passes probe and validate
(raised to 38400 UBX, acked 4 of 4, 25 NAV-PVT in 5 s): indoors it cannot show it navigates; the outdoor field page
can.

On the operator's ATGM336H (2026-10-19): 9600 baud, 16 sentences in 1.2 s from GN, GP and BD, `HW=ATGM336H` (it
answered PCAS06,1, not PCAS06,0), antenna OPEN (no external antenna), TX and RX crossed and used as is: pass; PPS
silent indoors (no fix). The operator's NEO-6M (GY-NEO6MV2): 9600, NMEA, named by MON-VER's hardware 00040007, antenna
OK (it answers the CASIC polls "PCAS inv format", harmless): pass. The first probe deadlocked proper (the task watchdog): `match lock(&state)...` held the state
lock through the probe, which locks it again.

### I2C

1. **The lines**: SDA and SCL must read high with the part plugged in; a line held low gets the 9-clock bus clear, then is
   reported.
2. **Scan twice** (0x08-0x77, at 100 kHz): only an address that answers both times counts. A sleeping SDP810 NAKs the
   first touch and wakes on it; a converting ICP-10111 NAKs; a new bus shows ghost addresses. A scan that stops (`bus busy`: the
   controller lost its own line), or two that find nothing (with no part on the cable, touching wires NAK every
   address instead), get the **bridge check**: each wire driven low in turn and the other read, so SDA and SCL
   touching is told as such. MEASURED with the operator's SDP810 cable: both lines idling high while every scan
   stopped and every transfer NAKed, its plug in J1 pressing wires 4 and 5 together (out of J1 it measured clean).
3. **Identify each address** with read-only id reads. Only one address collides in our set, 0x29, so its order is
   fixed:

| address | candidates | read |
|---|---|---|
| 0x29 | BNO055 (COM3 high), VL53L1X, VL53L4CX | **first** the 8-bit register 0x00: 0xA0 is a BNO055 (0x01-0x03 read FB 32 0F). **Then** the 16-bit 0x010F: 0xEACC L1X, 0xEBAA L4CX or L4CD. Never the 16-bit read first: on a BNO055 it writes 0x0F into register 0x01 |
| 0x28 | BNO055 | 0x00 = 0xA0 |
| 0x40 / 0x41 / 0x43 / 0x44 / 0x45 | INA226, INA3221 (0x40-0x43) | 0xFE = 0x5449 **and** 0xFF & 0xFFF0 = 0x2260 for an INA226, 0xFF = 0x3220 for an INA3221 (other TI parts share 0x5449) |
| 0x68 / 0x69 | BMI323 | read 0x00 with 2 dummy bytes: 0x43 |
| 0x6A / 0x6B | LSM6DSO32 | 0x0F = 0x6C (the DSO and DSOX read the same: validate's gravity-scale check tells them apart) |
| 0x76 / 0x77 | BMP280 | 0xD0 = 0x58 (0x60 is a BME280) |
| 0x46 / 0x47 | BMP581 | 0x01 = 0x50 |
| 0x14 / 0x15 | BMM350 | read 0x00 with 2 dummy bytes: 0x33 |
| 0x63 | ICP-10111 | command EF C8: (word & 0x3F) = 0x08, with its CRC |
| 0x25 | SDP810 | a CRC-valid frame if it streams; else stop (3F F9), then the product id (36 7C, E1 02) with its 6 CRCs |
| 0x53 / 0x1D | ADXL375 | 0x00 = 0xE5 |
| 0x42 | a u-blox's I2C port | reported, not probed |

4. **Each found part's id read eight times** (`STEADY_READS`): a part that names itself in only some of them answers
   by turns, an address strap floating (rejected: "named by 7 of 8 id reads: an address strap floating?"). Nothing
   steady but two or more addresses answering once each is the same fault caught earlier ("answers wander"); the id
   is then read again at each until it names the part. MEASURED on the operator's INA3221 module, whose A0 is a solder
   pad left open: A0 follows SCL, and the part answers at 0x40 and 0x43 by turns. Fix: solder the pad.
5. **Crossed wires**: when nothing answered at all, two more scans with SDA and SCL swapped (wire 5 as SDA); a part
   that answers only so is reported "sda and scl swapped" (wires 4 and 5 refuted on the checklist). A part that
   answered at all on the straight wires skips it.
6. **Dual-mode parts** (CS on wire 7, SDO on wire 6): scanned with SDO low, then high: both addresses must answer, which
   proves the SDO pin (an INA226's or INA3221's A0 on wire 6: 0x40 and 0x41). No replug: the parts read the strap at every transaction (an LSM6DSO32 moved between 0x6A and
   0x6B as SDO flipped). An earlier flow asked for a replug at each level; a replug with SDO driven high back-powers
   the part through its SDO pin, and one such replug restarted proper.

Never in probe: the general call, a soft reset, any NVM or configuration save.

### SPI

1. CS high (the 47 kOhm holds it from power-up), then 80 clocks with CS high and MOSI high (an SD card's wake-up;
   nothing is selected).
2. The sensors' id reads at 1 MHz, mode 3, after 16 discarded reads (the first transactions after power-up read
   stale 0x00): `8F` -> 0x6C (LSM6DSO32), `D0` -> 0x58 (BMP280), `81` -> 0x50 (BMP581), `80` + a dummy byte -> 0x43
   (BMI323), `80` -> 0xE5 (ADXL375). Every first byte has bit 7 set: a read on every part, never an SD command.
3. Only if all of them read 0x00 or 0xFF: the SD card in mode 0 (CMD0, CMD8, ACMD41, CMD58, then CID and CSD: the
   maker, the name, the serial, the capacity), on ESP-IDF's sdspi host with DMA, the C6 recorder's path. An SD command
   is a register write on a sensor, so it never goes to a part that answered. Two exceptions, both a card already in
   SPI mode (it stays so until its unplug and answers an id read with its own bytes): a card that answered since this
   plug-in (the INA226's plug-in mark) is asked first, and a round that reads neither an id nor silence is asked once
   more (a card left in SPI mode when proper restarted reads silent the second time; any other part answers the same
   again).
4. A silent part is classified as the drivers do (`drivers::commons::id_classify`): 0x00 = CS not asserting or
   unpowered, 0xFF = nothing drives MISO.
5. A replug after (the display asks): BMP280, BMI323 and BMP581 stay in SPI mode until one.

## validate

probe first, then for the identified part:

1. **The flight driver**: its `setup`, then N reads through the same calls the firmware makes, counting its own
   verdicts: CRC refusals (ICP-10111, SDP810), torn and implausible bursts (BMP280, BMP581), stale data, the LSM6DSO32's
   reserved-bit and all-zero rejects, the BMI323's invalid samples, the BMM350's not-measuring frames, the VL53's
   boot gate.
2. **The datasheet self-tests the flight drivers do not run yet** (new code in `crates/drivers`, each with its host
   test: proper calls them, and the flight firmware's `probe deep` runs them on the assembled board,
   `parts::Part::self_test`, with the INA226's ALERT and a laser's XSHUT and GPIO1 read through the board's GPIOs):

| part | check |
|---|---|
| BNO055 | the power-on self-test result (0x36 = 0x0F), then the built-in self-test (`Bno055::built_in_test`: CONFIG read back, SYS_TRIGGER = 0x01 alone, 400 ms with the bus left alone, SYS_ERR = 0 read before leaving CONFIG, ST_RESULT, NDOF through the re-arm; a SYS_ERR already set before gives no verdict). On the operator's SEN0253: post 0f, bist ok 0f |
| LSM6DSO32 | the accelerometer and gyroscope self-tests (ST's procedure and limits: 50-1700 mg, 150-700 dps; `drivers::lsm6dso32::Lsm6dso32::self_test`, the flight configuration written again after); the gravity-scale check: 1 g reads ~8200 LSB at FS 00 on the DSO32, ~16400 on a DSO/DSOX |
| BMI323 | the feature engine's self-test (`Bmi323::self_test`: soft reset, the engine started with both sensors off, the flight configuration, ST_SELECT both, the alternate modes off, CMD 0x0100, FEATURE_IO1 polled to completion with nothing else written, ST_RESULT per axis and the gyro drive, the re-arm after: its soft reset turns the engine off). On the operator's SEN0697: st ok io1 0055, checks 7f |
| BMM350 | the TMR self-test (`Bmm350::self_test`, Bosch's sequence, x and y: suspend, FGR, BR_FAST, then one forced conversion each at +x, -x, +y, -y; the setting written as whole bytes, never `st_p` and `st_n` together: the datasheet says that can damage it; every PMU command waits out `pmu_cmd_busy`, as a suspend sent while setup's normal mode is still being entered is dropped; the current off and the flight table after). Pass: the +/- difference >= 100 uT an axis. On the operator's SEN0697: x 367, y 369 uT |
| BMP581 | the NVM integrity (`Bmp581::integrity`, read-only: STANDBY, nvm_rdy and no NVM error at boot, the trim row 0x06 read twice through the user read and equal, its trim id (bits 15:13) not 0, the datasheet's bad part; the flight mode after). On the operator's SEN0697: status 03, trim id 1 |
| BMP280 | calibration sanity (dig_T1, dig_P1 not 0 or 0xFFFF) |
| ICP-10111 | the CRC of the id and of all four OTP words |
| SDP810 | as TMS-8 flies it (i2c:1 at 100 kHz, a read each 20 ms, the 1.18 kg/m^3 span, untared): the product id with its six CRCs, the stream stopped for it and started again (`Sdp810::self_test`), its variant from the driver's table (`sdp810::PRODUCTS`: the -500 Pa parts stream a scale of 60, the -125 Pa 240) and the scale the restarted stream reports against it (the other range's scale puts every pressure 4x off: reject); then the reads, CRC refusals counted, the still-air pressure on the page (the zero a tare takes in flight). On the operator's SDP810: sdp810-500pa 03020a01, serial 9731057a, scale 60, 200 of 200 fresh, -0.03 Pa at 28.3 C, 3.3 mA streaming: pass; tune clean to 200 kHz, 97 bus faults and a wedge at 400 kHz on the cable (it flies at 100); a post-flight unit (serial 9731051e) the same: 200 of 200 fresh, +0.02 Pa, clean to 200 kHz, 55 faults at 400. The taster's soldered one passes the flight `probe deep` the same way (serial 97310566) |
| INA226 | on the fleet's settings (10 mOhm, 5 A, the trip at 3 A): the manufacturer and die ids, CONFIGURATION and CALIBRATION read back (`Ina226::self_test`); the ALERT line on wire 8 (`Ina226::alert_test`: the alert off, then forced by the bus-under condition at 40.96 V, which holds on any supply with no current, then off: the line must read high, low, high; the trip armed again after); the bus voltage, VBS jumpered to the module's VCC, within 25 mV of proper's own 3.3 V reading (an unwired VBS reads ~0 and is only told). On the operator's module: ti, die 2260, alert line ok, tune clean to 1 MHz (909 kHz measured) |
| INA3221 | Coludo 2.0's servo currents, a new flight driver (`drivers::ina3221`), on the module's 0.1 Ohm shunts: the manufacturer and die ids (0x3220; an INA226 at the shared 0x40 is refused on its die) and the configuration read back (`Ina3221::self_test`); the CRITICAL line on wire 8 (`Ina3221::critical_test`: channel 1's critical limit at its bottom, -163.84 mV, which a shunt voltage of 0 exceeds with no current; then at its top again: the line high, low, high); each channel's bus voltage within 40 mV of proper's own 3.3 V where the channel is wired to it (VS jumpered to the module's common supply terminal wires all three; an open channel shows as `-`). On the operator's module (its A0 pad soldered to GND: left open, A0 followed SCL and the part answered at 0x40 and 0x43 by turns): ti, die 3220, config read back, critical line ok, 200 of 200 reads, tune clean to 1 MHz (909 kHz measured) |
| VL53L1X / L4CX | as TMS-8 flies it (`laser_agl`: 50 ms a read, a 100 ms timing budget, i2c:1's 100 kHz), its XSHUT on wire 9 and GPIO1 on wire 8: XSHUT driven low silences it (`Vl53::xshut_test`, the bring-up again after); GPIO1 at its data-ready level while a measurement waits and back once released (`Vl53::interrupt_test`); one valid range (status 0) within ~2 s, so a target in its reach (~0.6 m in room light on the ULD block). On the I2C bus wire 9 is driven high while the port lives, as the fleet drives XSHUT: the operator's VL53L4CX module has no pull-up that holds a floating XSHUT (proper's 45 kOhm pull-down wins), and a floating one shut the part down at a touch mid-run (8 bus faults, 28 ranges of ~100). Held high: xshut and gpio1 ok, 102 fresh of 200 reads (its 10 Hz), 135-140 mm off a target, 14 mA ranging, tune clean to 1 MHz (833 kHz measured) |
| GNSS (u-blox, ATGM336H) | the probe first (the rate by listening, the crossing, the module named, no safe boot, the antenna); then the module's flight setup at TMS-8's 5 Hz, its own driver's frames with their gap (`gnss::drivers`, never a save): a u-blox's CFG frames each ACKed (a NAK rejects) and CFG-NAV5 read back airborne <4g (another model rejects), an ATGM's PCAS taken (an `inv format` rejects); then 5 s of its output through the flight engine (`gnss::Gnss`): RMC at >= 80 % of 5 Hz, GGA present (none, marginal; no RMC rejects); a fix told, not asked for (indoors). A NEO-M8N's setup raises its port first, as the flight bring-up does (CFG-PRT to 38400 with UBX out at the rate it talks at, 100 ms to re-open, then the UART at 38400), and its solutions are NAV-PVT. On the operator's M8 (hardware 00080000, no MOD= line): raised, acked 4 of 4, airborne, 25-26 NAV-PVT in 5 s, no fix: pass; a second validate finds it at 38400 and skips the raise. On the operator's NEO-6M: acked 2 of 2, airborne, 25 RMC and 5 GGA in 5 s, no fix: pass (twice) |
| SD card | mount, write, read back, CRC, the sustained write rate |
| SG90 / MG90S | the flight drivers' probe sweep (`drivers::sg90`: `probe_targets` within TMS-8's `fins.mixer.limit_deg` 45, so 1000, 2000 and 1500 us on an SG90; the full range drives into the end stops: ~3.6 W at 500 and 2500 us, MEASURED), timed as fins.rs times it (neutral, 300 ms, the baseline; each stop 24 samples 20 ms apart), on proper's power (the true current times the measured 5 V), judged by `probe_verdict` (SG90 500-3500 mW, MG90S 600-5000 mW): no draw rejects, a rise past the ceiling passes with its flag as in flight; beside it the current at rest (no pulses) and holding neutral, each stop's energy over the baseline, hunting at the held neutral (its draw swinging > 400 mW: marginal). Every move's start spike clips at the 0.1 Ohm shunt's top (~712 mA, ~3.7 W): a peak there is told as a floor. On the operator's SG90: rest and hold 2.7 mA, 92-223 mJ a stop (~460 mJ the sweep), pass; on the MG90S (as on the taster): rest and hold 3.0-3.2 mA, 161-334 mJ a stop (~680 mJ, +48 %: the taster's bench said +46 %), pass, both clipping at the shunt's top |

3. **The current**: at rest and while measuring, against the reference for that part type (learned from known-good
   units, P11); the inrush peak.
4. **The replug**: the display asks to unplug and replug; the current falls to ~0 and returns; identify again. A part
   that answers only after a general call
   or not at all is a latch-up suspect (the ICP-10111's known mode). On proper the part is alone on its bus, so a
   general call reaches only it.

Never in validate: an NVM or flash write (`$PCAS00`, CFG-CFG save, BMP581 USR_PROG, a BNO055 profile, a VL53 address
change).

**Verdicts**: REJECT when the identity fails after a replug, a self-test fails, the driver's errors exceed the
limit at the fleet's speed, a GNSS is in safe boot or deaf, or the current is off its reference. MARGINAL when the part
is clean at the fleet's speed but with less than one step of margin, or its current is near the reference's edge. The
limits start conservative and move with data: now (P5a) 200 reads at the fleet's period and clock; a fault (a bus
error, a wrong identity, an implausible pair, a stale part, a frozen fusion) in more than 1 read of 100 rejects, any
fault is marginal, torn pairs past 1 in 10 are marginal (a conversion landing between the two bursts: 1 in 80 at the
firmware's tick, 1 in 20 back to back at 100 kHz), and no good read at all rejects.

**What the bench found in a flight driver (P5a)**: the BMP280 driver called a healthy part stale, and the firmware
unhealthy, whenever its six data bytes repeated for three conversion periods. `i2c watch` showed why: STATUS's
measuring bit cycled every 12.0 ms while the IIR filter (plan B's x4) held a still part's output bit-identical for up to
108 ms, its temperature for 386 ms. The bench logs held 2928 such lines for `baro_bmp280`. The driver now asks
CTRL_MEAS when the bytes stay unchanged: normal mode is a converting part, only sleep (a reset) is stale.

## tune

The bus is stepped up, about 1000 transactions per step (id reads, CRC-checked frames, the driver's reads), counting
OK, NAK, CRC, torn and mismatched answers per step: a statistic per step, not bustune's single probe.

| bus | steps | notes |
|---|---|---|
| I2C | 100, 200, 400, 600, 800, 1000 kHz | the C6 is specified to 400 kHz: above it, a failure may be the C6's, not the part's. The real clock is measured |
| I2C clock stretch | 2, 5, 10, 20 ms timeout | for the BNO055 and a u-blox's I2C port; ESP-IDF's 2 ms default (which the flight firmware uses) is short for the BNO055 |
| SPI | 1, 2, 5, 8, 10, 12, 16, 20, 26, 40 MHz | the parts are rated 10-12 MHz, the SD card 25 MHz |
| UART | 9600 .. 921600 | u-blox: CFG-PRT to each rate and back, never saved; ATGM: `$PCAS01` (never `$PCAS00`). A replug at the end (the display asks) returns the module to its factory rate |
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
- **Shared code**: `crates/drivers` and `crates/gnss` as they are (embedded-hal 1.0, no P4 code). The bus layer moved
  into `src/avionics/buses` (P4: the I2C port, its wedge rule and error mapping; the SPI with P6), a member both the
  firmware and proper use, so both run the same rules; the firmware publishes port 0's bus for its camera itself, and
  takes the C6's or P4's internal pull-ups as a parameter (on in flight, off on proper's 2.2 kOhm wires).
- **GCL**: the registry and its parser moved from `firmware/src/gcl.rs` into `crates/gcl` (host-tested), used by
  the firmware and proper alike; it gained the hex kind. The firmware keeps its gates (SETTING, disarmed) and origins;
  proper runs every command from the console.
- **Driver testability**: proper never wraps or forks a driver: a missing step (a self-test) is added to the driver
  in `crates/drivers` with its host test, so the flight firmware gains it too. `trace on` logs every bus transaction
  of an action in the shape `drivers::mock::MockBus` replays, so a real part's odd answer (a wrong id, a torn burst,
  a NAK pattern) is pasted into the driver's tests as it happened.
- **New code** in proper: the SH1107 driver (over embedded-hal), the menu and the encoder (PCNT quadrature), the tune
  runner, the pin layer (LEDC, RMT, PCNT, ADC on the test wires), the RMT clock measure, the script
  store.
- **Threads**: the UI (the encoder and the display, under the task watchdog), the runner (one action at a time, so a
  validate's seconds neither freeze the screen nor starve the watchdog), the power thread, the console.

## Milestones

Each one is committed when it passes on the device.

**P1 done 2026-10-19.** On the first board: the screen draws, the knob turns and pushes through the menu, `help`,
`status`, `bus`, `wiring` and `cable` answer, the senses read the meter's 5.32 V and 3.62 V through the NVS trims the
bring-up check wrote. The flight firmware's contract on the taster, before and after GCL moved to `crates/gcl`: 106
pass, the same 2 FAIL (`sdtest`'s reply shape, older than the move), nothing changed. proper's first build took 31 s:
it shares esp-idf-sys's output with the nose logger (one C6 build directory; their sdkconfig.defaults set the same
options), so switching between the two never rebuilds ESP-IDF.

**P2 done 2026-10-19**, on the first board with the operator's 1/4 W parts (no 33 Ohm or 22 Ohm at 0.5-0.8 W): the
zero -19 uA; the current trim x0.8796 from 358.1 Ohm on 3.3 V, which then reads 9.16-9.18 mA against Ohm's 9.17
(0.15 %); 130.47 Ohm on 5 V +0.86 % (the part warming at 0.22 W: its readings crept up); 3568 Ohm 0.90 mA against
0.92 (-19 uA, under one step); the meter's 3.292 V and 5.322 V against 3.286 V and 5.32 V. The ALERT at
`power limit ma=5` tripped on 358 Ohm on either rail (14.9 mA on 5 V, 9.2 mA on 3.3 V), floated the wires, showed
its page, and a push after the unplug opened the checklist afresh. A 326 kOhm (10 uA) read 14 uA: the resolution.

**P4a done 2026-10-19** (P4b next: the straps, the known parts' pins): the probe found the ICP-10111 (0x63, id 0148, crc
ok) and the SEN0253's BNO055 (0x28, a0 fb 32 0f) and BMP280 (0x76, 58), their wires proven by the acknowledge (ground,
supply, SDA, SCL: a sleeping part's 1 uA proves nothing by current); 3 of 3 at 100, 400, 600, 800 and 1000 kHz asked
(id reads only, the real clock not yet measured: P9). An ICP-10111 from a crashed TMS-7x drew its 0.19 mA plug-in
blip and never acknowledged: a reject, found before it reached a board, as proper is for. `i2c read` with `expect=`
matched and refused byte for byte. The flight firmware on the taster after the bus layer's move: the same contract.

**P5, the SEN0697's parts on their drivers, 2026-10-19**: the BMI323 (its data-ready flags judged as the LSM6DSO32's,
the 0x8000 start-up marker "starting"), the BMP581 (the BMP280's double-burst verdicts) and the BMM350 (its changed-bytes
judge, raw counts as the driver publishes them, read every 40 ms) validate, tune and show live on their flight drivers;
their datasheet self-tests are researched from Bosch's own sensor APIs before they are written. Every IMU and every
barometer is shown and judged by one helper each. The self-tests followed the same day (the table above): all three
parts pass, three runs of three (BMM350 x 367 y 368-369 uT; BMP581 trim id 1; BMI323 checks 7f). The BMM350's first
run on the board failed ("pmu refused fgr"): a walk through its commands on the console found the suspend dropped
while setup's normal mode was still being entered, so the driver now waits out `pmu_cmd_busy` before each command.
A self-test failure shows on the page one reason a line.

**P5, the INA226, 2026-10-19**: a self-test may use proper itself (`validate::Bench`): wire 8's level with the C6's
pull-up on (an open-drain ALERT or INT idles high; floated again after) and proper's own 3.3 V reading. The first run
caught the module's ALERT off the cable ("alert never low (wired?)": its flag set, wire 8 floating both ways with
the C6's pull-up and pull-down); on J1-8 it passes.

**P5, the ICP-10111, 2026-10-19**: its flight driver's self-test is new (`Icp10111::self_test`: the id and all four OTP
words read again with their CRCs, read-only; setup takes them on trust), and validate reads it through the driver's
own blocking conversion (a part's read may wait now: the command, 12 ms, the CRC-checked frame), at its fleet clock,
i2c:1's 100 kHz on the v1.x boards and TMS-8. On a good SEN0517: id 0148 with its CRC, the OTP words' CRCs good, 200 of
200 conversions fresh, 1017.32 hPa, 25.49 C: pass; the live view shows hPa, C and elevation (-0.03..-0.01 m); tune clean
to 1 MHz (measured 606, 755, 889 kHz at 600, 800, 1000: faster than the LSM6DSO32's breakout, the module's own pull-ups
in parallel), advice 800 kHz over the fleet's 100: pass; at 0x62, a reject at setup. The crashed TMS-7x's ICP-10111
(P4a: no acknowledge) went in the bin.

**P6, the SD card, 2026-10-19**: on the operator's microSD breakout (3.3 V, CS wire 7) the probe reads "SDABC 14.6
GiB, maker c4, OEM BT, serial aa000cc4" at 20 MHz and proves the SPI checklist; validate mounts its FAT (never a
format), writes a 4 MiB test file, syncs it, reads it back with a CRC-32 and removes it: write 671-682 KB/s, read
1275-1281 KB/s, worst single write 17-79 ms, the CRC equal: pass (proper_ui::sd: a differing read back rejects; under
300 KB/s or a write stalled past 250 ms is marginal). The card draws ~18 mA idle, up to 56 mA writing.

**The card ladder**: a 256 KiB reference written once at the fleet's 20 MHz; at each SPI step the card's init, the
reference read back chunk by chunk (reads cannot harm the FAT), and only where every chunk read clean a second file
written, synced, read back and removed at that clock; the reference removed at 20 MHz after. A card's bar is the
fleet's clock, not a step past it: above 20 MHz ESP-IDF switches a card to high speed (CMD6), which a card need not
take over SPI, so a card clean through 20 MHz passes and what it does above is told (proper_ui::sd::ladder_report).
The operator's card: clean and its rates rising from 1 MHz (read 112, write 101 KB/s) to 20 MHz (read 1139, write 644
KB/s), 12 MHz really 11.43 (80/7); 26 and 40 MHz refused at init ("send_csd returned 0x108" after the switch): pass,
"clean to 20M, no high speed above".

**P6 stage 3, validate and tune over SPI, 2026-10-19**: proper_ui::validate runs a part through a `Runs<B>` trait,
so the I2C parts and the SPI part (the LSM6DSO32 through the driver's own `OverSpi`) share one validate, one tune step
and one live read; the LSM6DSO32's self-test and verdicts are one helper over the driver's window. On the operator's
breakout, CS wire 7 at the fleet's 5 MHz mode 3: pass (accel 363/461/301 mg, gyro 387/402/375 dps, gravity 1.01 g,
199 of 200 fresh). The SPI ladder: 1, 2, 5, 8, 10 MHz clean and measured exact on SCK; 12 MHz failing (97 % of reads
wrong on one run, 4.6 % on the next), 16 and 20 MHz clean, 26 and 40 MHz every read wrong: the C6's dividers of its 80
MHz (20 = 80/4 even, 12 and 26 not) and no MISO delay compensation, so a step past the clean run from the bottom is
luck, as tune rules. Clean to 10 MHz, the advice 8 MHz over the fleet's 5 MHz: pass. Above 10 MHz the RMT's 50 ns
filter cannot see SCK ("?"). The same part on I2C passes right after. Not yet on SPI: the live view, the SD card.

**P6 stages 1-2, 2026-10-19**: SPI2's layer moved into `buses` (the flight firmware's behaviour unchanged: the
taster's contract after the move is the baseline's, 106 pass); proper's test bus owns the I2C port or SPI2, never both,
each pad floated after IDF's teardown; `probe` follows the bus. **The LSM6DSO32 on SPI and I2C off one cable**:
`8f -> 6c` on CS wire 7 at 1 MHz mode 3, the SPI checklist's wires 2-7 proven by it, then 0x6A on I2C, back and forth;
`spi watch` saw CS low for the frame, SCK at 1.000 MHz idling high, MOSI's 0x80 discards. A trap found on the way: a
bus change used to release the wires when the UI loop next looked (up to 200 ms later), so a console command right
after `bus spi` opened SPI2 and had its pads floated under it (all reads 0x00, then I2C deaf the same way); the release
now happens where the bus changes, once. Stage 3 next: validate and tune over SPI.

**The live view, 2026-10-19**: a push on validate's result opens it (`push:live hold:back`): the probe's parts set up
on their drivers and read every 200 ms on the runner while the page is shown; each part's name and its read's
verdict, then its last good reading: an IMU's accel (g) and gyro (dps) per axis, a fusion's heading, roll, pitch and
|a|, a barometer's hPa, degrees C and elevation. Push or hold stops it, and the runner is free at once. Seen on the
LSM6DSO32 (accel y -0.97/-0.96 g, gyro z -0.1/0.0 dps between refreshes); the BNO055 and BMP280 lines are host-tested
until the SEN0253 is back on the cable. A barometer's pressure trace sits over the lines: its last 128 readings
(~25 s) as bars from the window's lowest reading, the span at least 20 Pa (pad noise of ~2 Pa stays a few pixels, a lift
of a metre or two shows), the span under the lines (`trace span 20 Pa`); seen on the ICP-10111.

**The I2C clock measured (P9's I2C half), 2026-10-19**: each tune step runs one more round with an RMT receiver on
SCL (12.5 ns ticks; IDF 5.3's receiver makes the pad input-only, so the I2C's open-drain output is reconnected, and
the port is made again after its teardown resets the pad); the median high-plus-low period is the step's real clock,
shown beside the asked one. On the LSM6DSO32 at proper's 2.2 kOhm: 100, 200 and 400 kHz run exactly; 600 -> 588,
800 -> 714, 1000 -> 833 kHz (the C6 counts each high from the line's rise). The advice stays in asked clocks, the
fleet's 400 kHz being one too; the real column says what a step above 400 kHz really ran.

**P5b, the LSM6DSO32, done 2026-10-19** (on I2C at 0x6A; the rest of P5b: the ICP-10111 on its driver, a REJECT on
the dead one, the BNO055's built-in self-test, the live views): ST's self-test, new in the flight driver
(`Lsm6dso32::self_test`), on a still breakout twice: accel 362/460/301 mg and 362/459/300 mg on minus off (50-1700),
gyro 386/401/375 dps (150-700), gravity 1.01 g at FS 00, so a genuine DSO32 (a DSO or DSOX reads 2 g there); 199 of
200 reads fresh at 400 kHz; tune clean on every step to 1 MHz, the advice 800 kHz. The straps proved wire 6 on it:
0x6A with SDO low, 0x6B high, with no replug.

**P5a done 2026-10-19** (P5b next: the ICP-10111 and the LSM6DSO32 on their drivers, a REJECT on the dead ICP-10111,
the live views): validate and tune on the SEN0253, each part on its flight driver through the runner thread. The
BNO055: setup to NDOF, POST 0f, 196 of 200 reads live (4 starting after the switch into NDOF): pass. The BMP280:
calibration sane, 97 fresh, 100 unchanged, 3 torn, 1017.15 hPa: pass, after the driver's stale fix above (before it:
stale 3-5 in 200, a reject). tune, 400 rounds a step (the identity read and the driver's read): both clean at every
step to 1 MHz with no wedge (asked, not measured: P9), the advice 800 kHz over the fleet's 400 kHz. The straps (P4b)
drive wire 6 from the console and the menu; their verdict waits for a dual-mode part on the cable.

**P3 done 2026-10-19**: jumpers 4-6, 5-7, 8-9, `pin loop` both ways on each pair (every wire driver and reader):
levels 01, 1000.0 Hz / 250.0 per mille, 500-501 edges in 500 ms, 100 kHz on the 12.5 ns ticks, 3 x 200 us, and on
8-9 2 mV / 3301 mV; with no jumper every check fails.

| # | milestone | done when |
|---|---|---|
| P1 | skeleton: the build, the display, the encoder and BOOT menu, the wiring checklist for each bus (the supply proven by the INA226) and the cable's colours, the GCL console (`crates/gcl` shared with the firmware) | the menu turns, selects and goes back; `help` and `status` answer; the firmware's GCL cases still pass |
| P2 | power: the INA226 in the part's GND return, `power zero`, `power trim`, the ALERT, the 5 V sense, the power page | both supplies within 1 % of a meter; known loads read within 1 % from ~3 mA up (330 Ohm on 3.3 V, ~130 Ohm on 5 V) and within one step (25 uA) at 1 mA (3.3 kOhm), where one step is already 2.4 %; a load past a lowered `power limit` trips the ALERT on either rail |
| P3 | the pin layer | `pin set/get/pulse/pwm/count/measure/analog` on every wire, checked with a loop-back wire |
| P4 | I2C probe and the `i2c` commands: the scan, the identification, the dual-mode straps, the I2C parts' checklists (lines high, the ACK) | every I2C part we own identified, both straps |
| P5 | I2C validate: the drivers, the self-tests, the live views | PASS on known-good parts; a REJECT shown on a known-bad one |
| P6 | SPI probe and validate and the `spi` commands (LSM6DSO32, SD card) | the LSM6DSO32 on SPI and I2C off one cable |
| P7 | UART: GNSS probe and validate, the sky view, the `uart` commands | NEO-6M, NEO-M8N identified; safe boot flagged |
| P8 | servos: the `servo` bus and commands, validate with the flight drivers' sweep, tune for the end stops | an SG90 and an MG90S validated; the MG90S's end stops found within its known 555-2333 us |
| P9 | tune with the measured clock | the I2C, SPI and UART ladders with error % per step |
| P10 | scripts: `tools/proper.py run`, the stored scripts in the menu | the ADXL375 script above passes; a stored script runs from the menu |
| P11 | the current references from known-good units | REJECT on a current off its reference |

## Open

- **1 MHz I2C on the C6** is outside its specification; asked 1 MHz runs 833 kHz on proper's 2.2 kOhm (measured),
  so "clean to 1000k" means clean to 833 kHz.
- **GPIO0 and GPIO1 during start-up** (the 32 kHz oscillator powered briefly with no crystal): scope once.
- **VL53L4CX and VL53L4CD** read the same model id; only their range separates them.

## Not in scope

- QSPI: none of our parts use it, and the C6's fast SPI pins 6 and 7 are the instrument bus.
- I3C: the C6 has no controller; the BMM350, our only I3C part, runs on I2C.
- Wi-Fi, an SD card log on proper itself.
