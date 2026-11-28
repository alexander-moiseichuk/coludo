"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

INA226 high-side current / voltage / power monitor over the shared I2C bus: the battery (or 5 V)
supply-line sensor for consumption tracking. @task.driver('ina226'). setup() verifies the die id,
programs the conversion config, and computes + writes the calibration register from the shunt
resistance + the expected max current (the only board-specific numbers); run() polls the bus voltage
(V), current (A) and power (W) to the databoard + telemetry. Graceful: wrong/absent die id -> setup
False -> the Controller skips it.

The INA226 measures the SHUNT VOLTAGE directly (2.5 uV/LSB), so the absolute accuracy comes from the
CAL register, not a precise resistor: Current_LSB = max_current / 2**15, CAL = 0.00512 / (Current_LSB *
shunt_ohms). To trust the watt-hours, calibrate 'shunt_ohms' against a KNOWN current once and back out
the effective value -- a 2-wire ohmmeter cannot resolve a 0.01 ohm shunt.
"""

import asyncio
import struct

import databoard
import i2cbus
import recorder
import task

try:
    from micropython import const
except ImportError:  # CPython (tooling / off-board checks)
    from commons import const

try:
    from machine import Pin
except ImportError:  # host (CPython): board-only; the ALERT pin is wired only on the board
    Pin = None


_ADDR = const(0x40)  # default I2C address (A1=A0=GND)
_REG_CONFIG = const(0x00)
_REG_BUS_V = const(0x02)    # u16, 1.25 mV/LSB
_REG_POWER = const(0x03)    # u16, Power_LSB = 25 * Current_LSB
_REG_CURRENT = const(0x04)  # s16, Current_LSB per bit
_REG_CALIB = const(0x05)
_REG_DIE_ID = const(0xFF)   # = 0x2260 or 0x2261 on the INA226
_DIE_ID = const(0x2260)
_DIE_MASK = const(0xFFF0)   # the device bits: 3:0 are the die revision (TI SBOS547C: 0x2260 USA/Japan, 0x2261 USA)
_DIE_HI = const(0x22)       # die-id high byte -- the 8-bit value the bus diagnose() reads back
_CONFIG_DEFAULT = const(0x4327)  # continuous shunt+bus, 4-sample average, 1.1 ms conv (~9 ms/update)
"""
INTEGER milli-unit scaling (no float): the driver reads/reports mV, mA, mW. Derived from the datasheet:
  bus:  1.25 mV/LSB           -> mV  = bus_raw * 5 // 4
  cur:  Current_LSB = max/2^15 -> mA  = current_raw * max_current_ma // 32768
  pow:  Power_LSB = 25*Cur_LSB -> mW  = power_raw * max_current_ma // 32768 * 25   (reordered: no 2^30 mpz)
  cal = 0.00512 / (Current_LSB[A] * shunt[Ω]) = 0.00512 * 2^15 * 1e6 / (max_current_ma * shunt_mohms)"
"""
_CAL_NUM = const(167772160)  # 0.00512 * 2**15 * 1e6 -> integer cal numerator for milli-unit inputs
_POWER_LSB_RATIO = const(25)  # Power_LSB = 25 * Current_LSB
_REG_MASK = const(0x06)      # Mask/Enable: which condition drives ALERT, plus the read-back flags
_REG_ALERT_LIM = const(0x07)
_MASK_SOL = const(0x8000)    # ALERT on Shunt-Over-Voltage (== over-current: rail-voltage independent)
# shunt-voltage LSB is 2.5 uV -> alert limit LSBs = alert_ma[mA] * shunt_mohms[mΩ] * 2 // 5 (÷2.5 µV)


@task.driver('ina226')
class Ina226(task.Task):
    """
    High-side power monitor: bus voltage (mV), current (mA) and power (mW) as INTEGER milli-units.

    No float -- pushed to the databoard + per-sample telemetry. Current/power scale from 'shunt_mohms'
    + 'max_current_ma' (the CAL register). The same driver serves the 5 V USB phase and the LiPo phase
    -- it reports the INA's own bus voltage, so power is correct as the base rail changes. Graceful: a
    wrong/absent die id -> setup False.
    """

    _bus = None  # class default: no transport until setup() builds it (diagnose reads directly)

    async def setup(self) -> bool:
        self._bus, self._addr = i2cbus.bind(self.controller.config, self.config, _ADDR)
        if self._bus is None:
            return False  # no such bus in config -> the Controller skips this device
        self._period_ms: int = self.config.get('period_ms', 100)
        shunt_mohms: int = self.config.get('shunt_mohms', 10)  # shunt resistance in milli-ohms (was shunt_ohms)
        self._max_current_ma: int = self.config.get('max_current_ma', 5000)  # full-scale current, mA
        try:
            if struct.unpack('>H', await self._bus.read(self._addr, _REG_DIE_ID, 2))[0] & _DIE_MASK != _DIE_ID:
                return False  # not an INA226 at this address
            await self._bus.write(self._addr, _REG_CONFIG, struct.pack('>H', _CONFIG_DEFAULT))
            cal = _CAL_NUM // (self._max_current_ma * shunt_mohms)  # integer, milli-unit inputs
            self._cal: int = cal  # kept so rearm() re-writes the SAME value, never a re-derivation
            await self._bus.write(self._addr, _REG_CALIB, struct.pack('>H', cal))
        except Exception as error:
            print('ina226 :: %r' % error)
            return False
        self._voltage, self._current, self._power = databoard.Databoard.provide(
            self.name, self.config.get('provides', {}), 'voltage', 'current', 'power')  # values now mV / mA / mW
        self._telemetry = recorder.Telemetry(
            '%s.csv' % self.name, ('voltage_mv', 'current_ma', 'power_mw', 'alerts'),
            decimate_us=self.config.get('telemetry_ms', 0) * 1000)  # 0 -> global
        """
        optional hardware over-current ALERT (config `alert_pin` -> a GPIO): the INA asserts it
        (open-drain, active-low) each time the shunt voltage crosses the trip -- a stall / short flag
        independent of the poll rate. Transient (no latch), and the IRQ COUNTS every trip: the running
        total over a flight (in telemetry + inspect) is the statistic, not the fact of a single alert.
        """
        self._alerts: int = 0
        self._logged_alerts: int = 0
        self._alert_ma: int = 0
        gpio = self._pin_gpio('alert_pin')
        if gpio is not None:
            try:
                self._alert_ma = self.config.get('alert_ma', 3000)
                limit = self._alert_ma * shunt_mohms * 2 // 5  # mA·mΩ -> shunt-voltage LSBs (÷2.5 µV)
                await self._bus.write(self._addr, _REG_ALERT_LIM, struct.pack('>H', limit))
                await self._bus.write(self._addr, _REG_MASK, struct.pack('>H', _MASK_SOL))  # transient, no latch
                self._alert_pin = Pin(gpio, Pin.IN, Pin.PULL_UP)  # ALERT is open-drain, active-low
                self._alert_pin.irq(self._on_alert, Pin.IRQ_FALLING)
            except Exception as error:  # a bad alert wire must not sink the whole monitor -> poll-only
                print('ina226 :: alert setup failed, poll-only: %r' % error)
                self._alert_ma = 0
        self._ok = True
        return True

    def _on_alert(self, _unused_pin) -> None:
        """IRQ: the ALERT line fell -- current crossed the over-current trip. COUNT it (the per-flight
        total is the value; a soft IRQ so the small-int increment is safe -- only run() reads it)."""
        self._alerts += 1

    async def _read(self) -> tuple:
        """
        Read (bus voltage mV, current mA, power mW) from the live registers.

        INTEGER milli-units, no float. Current is signed (a reversed shunt / charging current reads
        negative); power is positive. The power term divides by 32768 BEFORE the *25 so the intermediate
        stays a small int (no mpz).

        THREE SEPARATE READS, DELIBERATELY. 0x02/0x03/0x04 are contiguous, so one 6-byte read looks like
        an obvious saving -- it is not possible on this part. The INA226 has a register POINTER that does
        NOT auto-increment: probed on the board, a 6-byte read from 0x02 returns the bus voltage and then
        0xFFFF padding (`bus=0x0F95` then `[1]=0xFFFF [2]=0xFFFF`), not power and current. Each register
        needs its own pointer write. Do not "optimise" this back into one read.

        Args:
            (none)

        Returns:
            (voltage_mv, current_ma, power_mw) -- integers, current signed, power positive.
        """
        bus_raw = struct.unpack('>H', await self._bus.read(self._addr, _REG_BUS_V, 2))[0]
        current_raw = struct.unpack('>h', await self._bus.read(self._addr, _REG_CURRENT, 2))[0]
        power_raw = struct.unpack('>H', await self._bus.read(self._addr, _REG_POWER, 2))[0]
        return (bus_raw * 5 // 4,                                             # mV (1.25 mV/LSB)
                current_raw * self._max_current_ma // 32768,                 # mA
                power_raw * self._max_current_ma // 32768 * _POWER_LSB_RATIO)  # mW

    async def rearm(self) -> None:
        """
        Re-write the calibration register after a bus-wide reset cleared it.

        The ICP-10111 recovery sends an I2C general-call reset; this part honours it and comes back
        with CALIB = 0, which makes every current and power reading wrong rather than absent. See
        bmp280.rearm for the same problem on the backup baro.

        Args:
            (none)

        Returns:
            None; best-effort.
        """
        try:
            await self._bus.write(self._addr, _REG_CONFIG, struct.pack('>H', _CONFIG_DEFAULT))
            await self._bus.write(self._addr, _REG_CALIB, struct.pack('>H', self._cal))
        except Exception as error:
            recorder.Recorder.log(self.name, 'rearm failed: %r' % error)

    async def run(self) -> None:
        while True:
            try:
                voltage, current, power = await self._read()  # mV, mA, mW (integers)
                self._voltage.push(voltage)  # push our channels directly
                self._current.push(current)
                self._power.push(power)
                self._telemetry.push((voltage, current, power, self._alerts))  # count is a per-flight series
                if self._alerts != self._logged_alerts:  # new over-current since the last pass -> log once
                    recorder.Recorder.log(self.name, 'OVER-CURRENT alerts: %d (> %d mA) -- servo stall / short?'
                                          % (self._alerts, self._alert_ma))
                    self._logged_alerts = self._alerts
                self.note(None)  # healthy pass -> the next error logs afresh
            except Exception as error:
                self.note('ina226 :: read %r', error)  # deduped: a persistent error logs once
            await asyncio.sleep_ms(self._period_ms)

    async def probe(self) -> str:
        """
        On-demand self-test: the die id reads back, then one live read (each step logged).

        Args:
            (none)

        Returns:
            None when both steps pass; a short failure message (the failing step) otherwise.
        """
        try:
            recorder.Recorder.log(self.name, 'probe: die id ...')
            die = struct.unpack('>H', await self._bus.read(self._addr, _REG_DIE_ID, 2))[0]
            if die & _DIE_MASK != _DIE_ID:
                raise ValueError('INA226 die 0x%04x != 0x%04x at i2c:%s 0x%02x' % (
                    die, _DIE_ID, self.config.get('id'), self._addr))
            recorder.Recorder.log(self.name, 'probe: die id ok 0x%04x' % die)
        except Exception as error:
            message = 'die id: %s' % error
            recorder.Recorder.log(self.name, 'probe FAILED: ' + message)
            return message
        try:
            recorder.Recorder.log(self.name, 'probe: read ...')
            voltage, current, power = await self._read()  # mV, mA, mW
            recorder.Recorder.log(self.name, 'probe: read ok %d mV %d mA %d mW' % (voltage, current, power))
        except Exception as error:
            message = 'read: %s' % error
            recorder.Recorder.log(self.name, 'probe FAILED: ' + message)
            return message
        return None

    async def diagnose(self) -> str:
        """
        Deeper analysis when setup() failed: classify the wire-level fault behind an absent monitor.

        The bus reads the die id and classifies the fault (no ack / wrong device / present-but-init).
        The Controller folds it into the reason.

        Args:
            (none)

        Returns:
            A one-line fault classification for the failure reason.
        """
        bus = self._bus  # None until setup builds the transport
        if bus is None:  # setup never built the bus -> a config fault
            return 'no transport -- i2c bus %s undefined in config' % self.config.get('id', 0)
        return await bus.device(self._addr).diagnose(_REG_DIE_ID, _DIE_HI)

    def inspect(self) -> dict:
        status = task.Task.inspect(self)  # our channels' latest (no hot-path I2C here)
        status['voltage_mv'] = self._voltage.value()
        status['current_ma'] = self._current.value()
        status['power_mw'] = self._power.value()
        status['alerts'] = self._alerts  # over-current ALERT trips since boot (0 if no alert pin / none)
        return status
