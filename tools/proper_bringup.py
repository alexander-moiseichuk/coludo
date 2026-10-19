"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

proper's bring-up check (doc/specs/proper.md): is every part soldered right, before its firmware exists. MicroPython
on the XIAO ESP32-C6, run from the PC:

    mpremote connect /dev/ttyACMn run tools/proper_bringup.py

Each check prints PASS or FAIL with what it read; the OLED shows the prompts and the verdicts, so the operator at the
board needs no screen:

- the instrument bus (pads MTCK SDA / MTDO SCL): idle high, the display at 0x3C and the INA226 at 0x40;
- the INA226: its maker and die ids, its bus voltage (VBS on J1-3, so the 3.3 V) and the shunt (no part: ~0 mA);
- the display: a frame and the results;
- the ALERT (pad MTMS) not asserted; the 5 V sense on D2 (half the USB 5 V); the battery sense on MTDI;
- the test wires 4-9 on J1: the pulled-up ones (4, 5: 2.2 kOhm; 7: 47 kOhm, each from the wire to 3V3) back high
  right after being driven low, the free ones low, and no two neighbours bridged (each driven low in turn while the
  others are read);
- the encoder (D3 CLK, D4 DT, D5 SW): turned and pushed while the screen asks, the turns counted in both directions.

The two dividers' trims (a meter's reading over the ADC's, in ppm: the firmware's `power trim`) come from the board's
NVS, namespace `proper`, keys `vbus_ppm` and `cell_ppm`; none kept reads untrimmed. One is set from the PC with

    mpremote connect /dev/ttyACMn exec "import esp32; n = esp32.NVS('proper'); n.set_i32('cell_ppm', P); n.commit()"

where P = 1e6 x the meter / the untrimmed reading (the first board: cell_ppm 980887, vbus_ppm 997376).

The checks are this file's; the firmware (src/avionics/proper, milestone P1) replaces it.
"""
import time

import esp32
import framebuf
from machine import ADC, I2C, Pin

_SDA_I = 6
_SCL_I = 7
_ALERT = 4
_FIVE_SENSE = 2
_BATTERY_SENSE = 5
_LED = 15
_CLK, _DT, _SW = 21, 22, 23
_WIRES = ((4, 18), (5, 20), (6, 19), (7, 17), (8, 0), (9, 1))  # (J1 pin, GPIO)
_PULLED_UP = (4, 5, 7)  # J1 pins with a pull-up to 3V3 on the board
_OLED = 0x3C
_INA226 = 0x40
_TRIMS = 'proper'  # the NVS namespace of the dividers' trims

results = []


def verdict(name, good, detail):
    """One check: printed, and kept for the screen."""
    results.append((name, good))
    print('%s %s: %s' % ('PASS' if good else 'FAIL', name, detail))


class Screen:
    """The SH1107 128x128 on the instrument bus, through a framebuf (one byte = 8 vertical pixels of a page)."""

    def __init__(self, bus):
        self.bus = bus
        self.buffer = bytearray(128 * 128 // 8)
        self.frame = framebuf.FrameBuffer(self.buffer, 128, 128, framebuf.MONO_VLSB)
        for command in (0xAE, 0xDC, 0x00, 0x81, 0x4F, 0x20, 0xA0, 0xC0, 0xA8, 0x7F, 0xD3, 0x00, 0xD5, 0x51, 0xD9,
                        0x22, 0xDB, 0x35, 0xA4, 0xA6, 0xAF):
            self.bus.writeto(_OLED, bytes((0x00, command)))

    def show(self, lines):
        """`lines` of text, 8 px each, under a frame."""
        self.frame.fill(0)
        self.frame.rect(0, 0, 128, 128, 1)
        for index, line in enumerate(lines[:14]):
            self.frame.text(line[:15], 4, 4 + index * 9, 1)
        for page in range(16):
            self.bus.writeto(_OLED, bytes((0x00, 0xB0 + page, 0x00, 0x10)))
            self.bus.writeto(_OLED, b'\x40' + self.buffer[page * 128:(page + 1) * 128])


def word(bus, register):
    """An INA226 register, big-endian."""
    data = bus.readfrom_mem(_INA226, register, 2)
    return (data[0] << 8) | data[1]


def volts(pin):
    """An ADC pin's voltage (11 dB attenuation: up to ~3.1 V)."""
    adc = ADC(Pin(pin), atten=ADC.ATTN_11DB)
    return sum(adc.read_uv() for _ in range(16)) / 16 / 1e6


def trim(key):
    """A divider's trim from NVS (a meter's reading over the ADC's, in ppm); none kept: 1."""
    try:
        return esp32.NVS(_TRIMS).get_i32(key) / 1e6
    except OSError:
        return 1.0


def main():
    led = Pin(_LED, Pin.OUT, value=0)  # active low: lit while the check runs
    # the instrument bus idles high (the modules' pull-ups): a line low means a short or a missing pull-up
    levels = (Pin(_SDA_I, Pin.IN).value(), Pin(_SCL_I, Pin.IN).value())
    verdict('I2C idle high', levels == (1, 1), 'SDA %d SCL %d (pads MTCK, MTDO)' % levels)
    bus = I2C(0, sda=Pin(_SDA_I), scl=Pin(_SCL_I), freq=100000)
    found = bus.scan()
    verdict('display 0x3C', _OLED in found, 'scan %s' % ['0x%02x' % address for address in found])
    verdict('INA226 0x40', _INA226 in found, 'scan %s' % ['0x%02x' % address for address in found])
    screen = Screen(bus) if _OLED in found else None
    if screen:
        screen.show(['proper', 'bring-up', '', 'checking...'])
    if _INA226 in found:
        maker, die = word(bus, 0xFE), word(bus, 0xFF)
        verdict('INA226 ids', maker == 0x5449 and die in (0x2260, 0x2261), 'maker 0x%04x die 0x%04x' % (maker, die))
        bus_volts = word(bus, 0x02) * 1.25e-3
        verdict('INA226 VBS = 3V3', 3.1 < bus_volts < 3.5, '%.3f V' % bus_volts)
        shunt = word(bus, 0x01)
        shunt = shunt - 0x10000 if shunt & 0x8000 else shunt
        milliamps = shunt * 2.5e-6 / 0.1 * 1000
        verdict('shunt ~0 (no part)', abs(milliamps) < 2.0, '%.2f mA through R100' % milliamps)
    verdict('ALERT not asserted', Pin(_ALERT, Pin.IN, Pin.PULL_UP).value() == 1, 'pad MTMS high')
    five = volts(_FIVE_SENSE) * 2 * trim('vbus_ppm')
    verdict('5 V sense (D2)', 4.5 < five < 5.5,
            '%.3f V on J1-1 (D2 reads half; trim %.4f)' % (five, trim('vbus_ppm')))
    cell = volts(_BATTERY_SENSE) * 2 * trim('cell_ppm')
    verdict('battery sense (MTDI)', cell < 0.3 or 3.0 < cell < 4.3,
            '%.3f V after SW1 (0 with SW1 off; trim %.4f)' % (cell, trim('cell_ppm')))
    # the test wires: a pulled-up one, driven low and let go, is high again within microseconds (47 kOhm on a few pF);
    # a floating one stays low (leakage only), so a resistor in series instead of to 3V3 fails here. A free wire reads
    # low against the C6's pull-down.
    for number, gpio in _WIRES:
        if number in _PULLED_UP:
            Pin(gpio, Pin.OUT, value=0)
            wire = Pin(gpio, Pin.IN)
            time.sleep_us(100)
            level = wire.value()
            verdict('J1-%d pull-up' % number, level == 1,
                    'GPIO%d %d 100 us after driven low (0: no pull-up to 3V3, the resistor in series?)' % (gpio, level))
        else:
            level = Pin(gpio, Pin.IN, Pin.PULL_DOWN).value()
            verdict('J1-%d level' % number, level == 0, 'GPIO%d reads %d, free' % (gpio, level))
    # bridges: each wire driven low, every other wire (pulled up) must stay high
    for number, gpio in _WIRES:
        driven = Pin(gpio, Pin.OUT, value=0)
        others = [(other, Pin(pin, Pin.IN, Pin.PULL_UP)) for other, pin in _WIRES if pin != gpio]
        time.sleep_ms(2)
        followers = [other for other, pin in others if pin.value() == 0]
        verdict('J1-%d no bridge' % number, not followers, 'pulled low: %s' % (followers or 'none'))
        Pin(gpio, Pin.IN)
        del driven
    # the encoder: idle levels, then turned and pushed while the screen asks
    clk, dt, push = Pin(_CLK, Pin.IN), Pin(_DT, Pin.IN), Pin(_SW, Pin.IN, Pin.PULL_UP)
    verdict('encoder idle', (clk.value(), dt.value(), push.value()) == (1, 1, 1),
            'CLK %d DT %d SW %d (a knob between two clicks reads a 0: one click and rerun)'
            % (clk.value(), dt.value(), push.value()))
    # the operator cannot see when this run starts: a countdown on the screen before the first window
    for left in range(5, 0, -1):
        if screen:
            screen.show(['proper', 'encoder:', '', 'GET READY', '', 'turn right in', '%d s' % left])
        time.sleep(1)
    for prompt, seconds in (('TURN RIGHT', 10), ('TURN LEFT', 10), ('PUSH 3x', 10)):
        if screen:
            screen.show(['proper', 'encoder:', '', prompt, '', 'now, %d s' % seconds])
        print('encoder: %s for %d s' % (prompt, seconds))
        steps, pushes, last, pressed = 0, 0, clk.value(), push.value()
        deadline = time.ticks_add(time.ticks_ms(), seconds * 1000)
        while time.ticks_diff(deadline, time.ticks_ms()) > 0:
            now = clk.value()
            if now != last and now == 0:
                steps += 1 if dt.value() else -1
            last = now
            down = push.value()
            if down == 0 and pressed == 1:
                pushes += 1
            pressed = down
            time.sleep_ms(1)
        if prompt == 'PUSH 3x':
            verdict('encoder push', pushes >= 1, '%d pushes' % pushes)
        else:
            right = prompt == 'TURN RIGHT'
            verdict('encoder %s' % ('right' if right else 'left'), steps != 0 and (steps > 0) == right,
                    '%+d steps (the sign says the direction: a wrong sign swaps CLK and DT)' % steps)
    failed = [name for name, good in results if not good]
    listed = (': ' + ', '.join(failed)) if failed else ''
    print('bring-up: %d checks, %d failed%s' % (len(results), len(failed), listed))
    if screen:
        lines = ['proper', 'PASS %d' % (len(results) - len(failed)), 'FAIL %d' % len(failed), '']
        screen.show(lines + [name[:15] for name in failed])
    led.value(1)


main()
