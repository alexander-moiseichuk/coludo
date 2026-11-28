#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

HITL with the physics on the host (doc/specs/sim-link.md, M12): a Rust board flies its real stage machine against
src/glider/sim_model.py, the one physics implementation, over the UDP sim-link.

The run, one scenario:
  1. CC (through the hub with --hub, else the USB console): the board's saved config and mission are kept; a HITL
     copy is installed -- the board's own config, the entries it cannot run yet removed (verify's "not ported
     yet"), separation, watchdog, bluetooth and field off, its flight loop on with plan B's HITL test gains
     (config_hitl, M13: the glide is flown), and an enabled `hitl` entry carrying the scenario (the board masks the
     simulated sensors itself, after its layout); the mission gets the scenario's pad and zone (plan B hitl.py did
     the same at setup); reboot.
  2. The sim-link gate: frames until the board answers one (it answers only once its Wi-Fi joined and its socket
     is bound; frames before that are lost).
  3. The pad: the body held at rest, published at inject_hz, while CC arms the board; then the pad dwell.
  4. The flight: plan B hitl.py's realtime accumulator (fixed physics sub-steps covering the measured wall time, a
     stall's catch-up capped at 0.5 s), boost while the board's stage is SETTING or BOOSTING, the glide from
     GLIDING, the body stopped at DONE; the fins the board sends (neutral while it sends none).
  5. The board's saved config and mission restored, and a reboot (unless --keep-config).

It prints the lines tools/hitl_collect.sh parses from plan B's hitl_run: `SESSION <session> <motor> noise <n> wind
<w>`, `STAGE <id> <name>` per change, a trace every 5 s of glide, `DONE` or `TIMEOUT <stage>`, `FINS <n> of <answers>
...` (how many answers carried fins, and each fin's angle range), `RUN_END`; and the physics' score, as the SITL
prints it: `LANDED miss=<m> inside=<bool> aloft=<s> apogee=<m>`, and with --boost 6dof `BOOST path_min=<deg>
tilt_max=<deg> looped=<bool> burnout=<m/s>` (tools/boost_sweep.py parses both).

  tools/hitl_host.py --ip 192.168.102.152 --hub taster                  # the taster, F15, clean
  tools/hitl_host.py --ip 192.168.102.162 --hub TMS-7F --noise 0.05 --wind 6 --wind-dir 210
  tools/hitl_host.py --ip 192.168.102.152 --hub taster --serial /dev/ttyACM0 --reboot

Prefer --hub: the console interleaves the board's log lines with a long reply (get-config's 9.5 KB take ~0.8 s at
115200 baud), so on a board that logs while it answers the reply arrives in pieces; the hub's link frames each reply.

--reboot is plan B's mid-glide reboot made real: 1-6 s into the glide the console (--serial) panics the board
(`panic kind=rust confirm`) while the sim flies on; the board warm-starts from its crumb, joins the Wi-Fi again (a
HITL board may, the sim rides it) and flies on. It prints `REBOOT`, `WARM GATE: <restored> <the checkpoint's
gate>` (the collectors fail a reboot scenario on `WARM GATE: False`) and `REBOOTED <session> boot <id>`. The panic
goes through the console (`panic` is a console command), the rest through --hub when given.
"""
import argparse
import copy
import json
import math
import os
import random
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time

_ROOT: str = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_ROOT, 'src', 'glider'))
sys.path.insert(0, os.path.join(_ROOT, 'src', 'control'))
import board_clean  # noqa: E402
import cc_protocol as cc  # noqa: E402
import config_hitl  # noqa: E402
import sim_model  # noqa: E402
import stack_dynamics  # noqa: E402
from contract import transports  # noqa: E402
from sim_link_codec import decode_fins, decode_sensors, encode_fins, encode_sensors  # noqa: E402,F401

SIM_PORT: int = 1236  # the board's sim-link port (the hitl entry's sim_port default)
"""
HOST_AIRFRAMES: airframes the host flies that plan B's sim_model (frozen with src/glider at its tag) does not carry, in
sim_model.AIRFRAMES' form plus `mass_g`, the glider mass their speeds are for: at another mass the same lift
coefficients fly at the square root of the mass ratio (airframe_speeds). Registered into sim_model.AIRFRAMES below,
so --airframe and the Body take them as their own; the airframes sim_model carries keep their speeds at any mass.
 * 'tms8v1': the TMS-8 V1 frame as printed (models/TMS-8/v1, 2026-11-15), its glide and boost drag from its STL
   (models/TMS-8/v1/README.md, tools/model_analysis.py): a cranked delta of 812 cm^2 with the tip fins, L/D 6.9 at a
   lift coefficient of 0.30 (13.6 m/s at TMS-8B's 282 g), the 1-g stall at 0.8 (8.3 m/s), the stack's CdA 0.0031 m^2.
   Not measured in flight: a glide test replaces it, as TMS-7's catapult did AIR_QUALITY.
 * 'tms8v1_wing': TMS-8B as it flies since 2026-11-27, V1 without its tip fins: the wing alone, 747 cm^2 over 396 mm,
   by the same build-up (tools/model_analysis.glide on the wing's lattice, no servo heads): L/D 6.8 at a lift
   coefficient of 0.26 (14.9 m/s at 275 g), the 1-g stall 8.6 m/s, the stack's CdA 0.00265 m^2 (models/TMS-8, "TMS-8B
   without its tip fins"). Untrimmed as 'tms8v1': at its balance the wing alone trims a lift coefficient of -0.16.
 * 'tms8v2': TMS-8's V2 glider (models/TMS-8/README.md, 63c89b8) as TMS-8C flies it (three servos, balanced at 172 mm),
   derived the same way by tools/model_analysis_v2.py but trimmed: V2 glides with its elevons trailing edge up, and
   its polar is the trimmed loading's. A swept wing of 810 cm^2 with the elevons at the body's sides, L/D 5.4 at a
   lift coefficient of 0.28 (13.3 m/s at 8C's 249 g, the elevons at -7.5 deg); the 1-g stall trimmed at the wing's
   stall angle, 17.1 deg, where its untrimmed lattice reaches V1's 0.8: a lift coefficient of 0.61 with the elevons at
   -14.2 deg (9.0 m/s); the stack's CdA 0.0033 m^2. Not measured in flight either.
 * 'tms8v2_8a': TMS-8A on V2 if it glided upright: its fins fixed where its glide trims, -7.9 deg at 172 mm, a lift
   coefficient of 0.30 (as built they are at neutral, and it trims nose-down), no servo heads: L/D 5.8 at 10.9 m/s
   at 181 g (models/TMS-8, the trimmed polar by balance), the stall at 8C's trimmed 0.61 (7.7 m/s), the stack's
   CdA 0.0030 m^2. It has no board: tools/passive_flight.py flies it.
"""
HOST_AIRFRAMES: dict = {
    'tms8v1': {'air_quality': 6.9, 'trim_ms': 13.6, 'stall_ms': 8.3, 'boost_cda': 0.0031, 'mass_g': 282},
    'tms8v1_wing': {'air_quality': 6.8, 'trim_ms': 14.9, 'stall_ms': 8.6, 'boost_cda': 0.00265, 'mass_g': 275},
    'tms8v2': {'air_quality': 5.4, 'trim_ms': 13.3, 'stall_ms': 9.0, 'boost_cda': 0.0033, 'mass_g': 249},
    'tms8v2_8a': {'air_quality': 5.8, 'trim_ms': 10.9, 'stall_ms': 7.7, 'boost_cda': 0.0030, 'mass_g': 181},
}
for _name, _frame in HOST_AIRFRAMES.items():
    sim_model.AIRFRAMES.setdefault(_name, _frame)
_STAGES: dict = {1: 'setting', 2: 'boosting', 3: 'gliding', 4: 'landing', 5: 'done'}
_SETTING, _BOOSTING, _GLIDING, _DONE = 1, 2, 3, 5

_BARO_NOISE_SCALE: float = 0.05  # plan B hitl.py: the baro is ~20x more precise than the IMU/GNSS
_PITOT_RAIL_MS: float = (2.0 * 546.0 / sim_model.RHO) ** 0.5  # the SDP810's +-546 Pa rail, ~29.9 m/s
_MAG_UNIT: float = 1000.0  # a calibrated BMM350's horizontal scale
_MAG_DOWN: float = 700.0  # a plausible vertical component
_MAG_DECLINATION_DEG: float = 17.0  # declination + mounting as one constant, the lump attitude learns
_SERVO_NEUTRAL_DEG: float = 90.0
_MAX_CATCHUP_S: float = 0.5  # a scheduling stall's catch-up cap (plan B hitl.py)
_TIMEOUT_S: float = 150.0  # from ignition, plan B hitl_run's cap
# --imu-noise real: the IMU as measured at rest (doc/specs/avionics-port.md, the LSM6DSO32 on the taster and TMS-7F):
# white noise, and a constant bias per axis drawn once from the run's seed. The sim's --noise fraction (+-10 % of each
# reading at 0.1) is far noisier than that and has no bias, the error a real gyro brings to a gated turn
_GYRO_BIAS_DPS: float = 0.6  # +-, per axis (TMS-7F: +0.58 / -0.03 / -0.08 deg/s)
_GYRO_NOISE_DPS: float = 0.035  # sd (0.027-0.036 deg/s)
_ACCEL_BIAS_G: float = 0.02  # +-, per axis (|a| at rest 1.013-1.028 g)
_ACCEL_NOISE_G: float = 0.003  # sd (0.0017 g at rest; the airframe's vibration on top)
_HANDOVER_S: float = 0.5  # --no-attitude: the separation's window, the true attitude handed to the filter
_SITL_PAD_S: float = 2.0  # the SITL's pad before ignition, physics seconds: the stage machine's windows fill
_FILTER_PAD_S: float = 60.0  # ...with --no-attitude: the filter settles and learns its gyro bias, as a rod's minutes do
_LOCKSTEP_WAIT_S: float = 2.0  # how long a lockstep frame waits for its answer before the run stalls
_GATE_S: float = 120.0  # how long the board gets to join Wi-Fi and answer a frame
_QUIET_S: float = 3.0  # after an answer that is no reply: the board finishes a long one (get-config, ~0.8 s)
# the board's hitl quantities hold their last sample for their timeout (1000 ms, firmware/src/devices.rs): a held
# launch-sized |a| fires the stage machine's launch dwell again after `stage setting` (7F, noise100, 2026-10-13), so
# the restore waits them out first, and makes sure the board is in SETTING before it writes the configs
_HELD_S: float = 1.5
_SETTING_TRIES: int = 3
_OFF: tuple = ('separation', 'watchdog', 'bluetooth', 'field')  # plan B's _OFF less the radios the link rides
_SERVO_DRIVERS: tuple = ('sg90', 'mg90s')  # the fins' drivers (firmware/src/fins.rs SERVO_DRIVERS)
# the FINS frame's slots, the physics' roles: left elevon, right elevon, yaw (sitl SURFACES, firmware sim_link.rs)
_FRAME_SURFACES: tuple = ('servo_eleron_left', 'servo_eleron_right', 'servo_yaw')
# the mixer's surfaces when the config names none (crates/control mixer.rs)
_DEFAULT_SURFACES: tuple = ('servo_yaw', 'servo_eleron_left', 'servo_eleron_right')


def frame_fins_missing(config: dict) -> list:
    """
    The FINS frame's surfaces this config cannot drive: not among its mixer's surfaces, or with no enabled servo
    entry of that name. The board and the SITL answer the frame only when all three are driven, else none: a renamed
    or disabled fin would fly the whole simulation at neutral fins, and a matrix would score it as a control result.

    Returns:
        The missing surfaces' names, each with why; empty when the frame is whole.
    """
    surfaces = ((config.get('fins') or {}).get('mixer') or {}).get('surfaces')
    names = tuple(surfaces) if isinstance(surfaces, dict) else _DEFAULT_SURFACES
    servos = {entry.get('name') for key in ('sensors', 'components') for entry in config.get(key, [])
              if entry.get('driver') in _SERVO_DRIVERS and entry.get('enabled', True)}
    missing = []
    for name in _FRAME_SURFACES:
        if name not in names:
            missing.append('%s: not a mixer surface (%s)' % (name, ', '.join(names)))
        elif name not in servos:
            missing.append('%s: no enabled sg90/mg90s entry' % name)
    return missing


def _plan_b_gains() -> dict:
    """The test gains plan B's HITL flew (config_hitl.default's flight entry), the one source of them."""
    return next(entry for entry in config_hitl.default()['components'] if entry['name'] == 'flight')['gains']


def airframe_speeds(airframe: str, glide_mass: float) -> tuple:
    """
    An airframe's trim and 1-g stall speeds (m/s) at a glider mass of `glide_mass` kg: one with a `mass_g`
    (HOST_AIRFRAMES) scales both by the square root of the mass over it, the others keep their own.
    """
    frame = sim_model.AIRFRAMES[airframe]
    scale = math.sqrt(glide_mass * 1000.0 / frame['mass_g']) if 'mass_g' in frame else 1.0
    return frame['trim_ms'] * scale, frame['stall_ms'] * scale


def liftoff_grams(args: argparse.Namespace) -> int:
    """The boost's mass in grams: the booster with its motor (--booster-g, else plan B's TMS-7's) and the glider."""
    booster = getattr(args, 'booster_g', None)
    return (booster if booster is not None else config_hitl._BOOSTER_G.get(args.motor, 193)) + args.glider_g


def hitl_config(saved: dict, not_ported: set, args: argparse.Namespace) -> dict:
    """
    The board's HITL copy of its own saved config.

    Args:
        saved - the board's saved config (get-config saved).
        not_ported - the entry names verify reports as not ported yet: removed, not disabled (the layout re-enables
            a fitted part), so arm passes (avionics-port.md M12).
        args - the scenario.

    Returns:
        The config to install: plan B config_hitl.default's changes over the board's own config.

    Raises:
        ValueError - the config has no flight entry, or more than one: HITL flies exactly one loop; or it cannot drive
            the FINS frame's three surfaces (frame_fins_missing).
    """
    hitl = copy.deepcopy(saved)
    flights = [entry for entry in hitl.get('components', []) if entry.get('activity') == 'flight']
    if len(flights) != 1:
        raise ValueError('%d flight entries in the config: HITL flies exactly one' % len(flights))
    flights[0]['enabled'] = True
    flights[0]['gains'] = _plan_b_gains()
    # BOOSTING's law (doc/specs/boost-control.md): passive leaves BOOSTING out of the control stages, hold is plan B's
    # entry-attitude hold, lean the BC3 law; `config` flies whatever the board's config says
    law = getattr(args, 'boost_law', 'config')
    if law != 'config':
        stages = flights[0].setdefault('stages', {})
        flights[0].pop('boost_law', None)
        flights[0].pop('boost_active', None)  # the config's switch (TMS-8C's false) yields to the law asked for
        if law == 'passive':
            stages.pop('boosting', None)
        else:
            stages.setdefault('boosting', {})
            if law == 'lean':
                flights[0]['boost_law'] = 'lean'
    # BOOSTING's own ceiling on the fin cap (the flight entry's boost_limit_deg); None keeps the config's
    if getattr(args, 'boost_limit', None) is not None:
        flights[0]['boost_limit_deg'] = args.boost_limit
    # the law plans with the airframe the physics flies: its reach (glide_ratio) and the endgame's stall floor
    airframe = getattr(args, 'airframe', 'tms7')
    flights[0]['glide_ratio'] = sim_model.AIRFRAMES[airframe]['air_quality']
    flights[0]['stall_speed_1g'] = airframe_speeds(airframe, args.glider_g / 1000.0)[1]
    for key in ('sensors', 'components'):
        kept = []
        for entry in hitl.get(key, []):
            if entry.get('name') in not_ported or entry.get('activity') == 'hitl':
                continue
            if entry.get('name') in _OFF:
                entry['enabled'] = False
            # a board whose servo rail is off (7F in its airframe, the operator 2026-10-11): the fins are still
            # commanded and recorded (degrees, steps), but with no power reading arm's probe passes open-loop
            if getattr(args, 'no_power', False) and entry.get('driver') == 'ina226':
                entry['enabled'] = False
            # the fins' step (tools/servo_step_sweep.py): every fin's grid, its own setting otherwise
            if getattr(args, 'servo_step', None) is not None and entry.get('driver') in _SERVO_DRIVERS:
                entry['step_deg'] = args.servo_step
            kept.append(entry)
        if key in hitl:
            hitl[key] = kept
    liftoff_g = liftoff_grams(args)
    entry = {'name': 'hitl', 'activity': 'hitl', 'enabled': True, 'sim_port': SIM_PORT,
             'sim_hz': args.sim_hz, 'motor': args.motor, 'noise': args.noise, 'spike': args.spike,
             'liftoff_g': liftoff_g, 'glider_g': args.glider_g, 'wind': args.wind, 'wind_dir': args.wind_dir,
             'boost_axis': args.boost_axis, 'gnss_drift': args.gnss_drift, 'gnss_drift_dir': args.gnss_drift_dir,
             'pad_dwell_s': args.pad_dwell_s}
    if args.inject_hz:
        entry['inject_hz'] = args.inject_hz
    hitl.setdefault('components', []).append(entry)
    missing = frame_fins_missing(hitl)
    if missing:
        raise ValueError('the simulation would fly with no fins: ' + '; '.join(missing))
    return hitl


class _Board:
    """The board over CC: one request line, one parsed reply."""

    def __init__(self, transport: object) -> None:
        self._transport = transport

    def raw(self, line: str) -> str:
        """
        Send `line` once and return its reply line as the board sent it, named params included (`ask` keeps only the
        last argument, and a Rust board answers its figures as named params).

        Raises:
            transports.NoAnswer - no reply line came.
        """
        for text in self._transport.exchange(line):
            if text.startswith(('ok', 'err')):
                return text
        raise transports.NoAnswer('no reply to %r' % line)

    def ask(self, line: str, attempts: int = 15) -> tuple:
        """
        Send `line`, retrying past a reboot's silence and the console's noise.

        A board log line cut off at its start (the transport discards what was pending) passes for a reply, and the
        real reply then arrives late; after any answer that is no reply the board gets _QUIET_S to finish sending,
        which the next exchange discards.

        Returns:
            (status, payload): the reply's command (ok / err / iam) and its last argument, JSON-decoded when it is
            JSON.

        Raises:
            SystemExit - no answer after every attempt.
        """
        for _ in range(attempts):
            try:
                replies = self._transport.exchange(line)
            except (transports.NoAnswer, OSError):
                time.sleep(_QUIET_S)
                continue
            for text in replies:
                try:
                    reply = cc.parse(text)
                except ValueError:
                    continue
                if reply.command in ('ok', 'err', 'iam'):
                    argument = reply.args[-1] if reply.args else ''
                    try:
                        return reply.command, json.loads(argument)
                    except (TypeError, ValueError):
                        return reply.command, argument
            time.sleep(_QUIET_S)
        raise SystemExit('no answer to %s' % line.split(' ', 1)[0])


    def reboot(self) -> dict:
        """Reboot and wait for the new boot's whoami; returns it."""
        self.ask('reboot')
        self._transport.await_reboot()
        time.sleep(8)
        return self.ask('whoami')[1]


class _Sim:
    """
    The body and its realtime loop, on its own thread: publishes SENSORS frames at inject_hz and keeps the board's
    latest FINS answer.
    """

    def __init__(self, args: argparse.Namespace) -> None:
        scenario = sim_model.HPRC
        liftoff_g = liftoff_grams(args)
        self.thrust, self.burn_s = sim_model.MOTORS.get(args.motor, sim_model.MOTORS['F15'])
        self.body = sim_model.Body(liftoff_g / 1000.0, tuple(scenario['launch']), scenario['elevation_m'],
                                   scenario['heading_deg'], glide_mass=args.glider_g / 1000.0,
                                   airframe=args.airframe)
        # a host airframe's speeds at this glider's mass (HOST_AIRFRAMES; sim_model's own keep theirs), the L/D kept
        self.body.trim_speed, self.body.stall_1g = airframe_speeds(args.airframe, args.glider_g / 1000.0)
        self.body.trim_sink = self.body.trim_speed / sim_model.AIRFRAMES[args.airframe]['air_quality']
        self.body.wind_e = args.wind * math.sin(math.radians(args.wind_dir))
        self.body.wind_n = args.wind * math.cos(math.radians(args.wind_dir))
        self.body.gnss_drift_e = args.gnss_drift * math.sin(math.radians(args.gnss_drift_dir))
        self.body.gnss_drift_n = args.gnss_drift * math.cos(math.radians(args.gnss_drift_dir))
        if getattr(args, 'boost_cda', None) is not None:
            self.body.boost_cda = args.boost_cda  # a drag sweep: the airframe's boost CdA overridden
        # the 6-DoF boost (--boost 6dof, doc/specs/boost-control.md BC1): it flies ignition to separation and keeps the
        # body where it is, so the glide takes over from there; its dorsal side faces the wind's direction by default
        # (the 10-03 replays: the crosswind against the folded wings)
        self.stack = None
        # the burn as the BOOST line reports it: its path minimum, the most the nose leaned off vertical, whether the
        # nose went below the horizon with the motor burning (a loop), the speed at burnout
        self.burn = {'path_min': 90.0, 'tilt_max': 0.0, 'looped': False, 'burnout_ms': None}
        if getattr(args, 'boost', 'vertical') == '6dof':
            facing = args.wind_dir if args.stack_azimuth is None else args.stack_azimuth
            profile = dict(stack_dynamics.STACKS[args.stack])
            if args.stack_margin is not None:  # a sweep's margin in the z plane; the y plane keeps its profile's offset
                stiffer = profile['margin_cal'][1] - profile['margin_cal'][0]  # (a CG shift moves both planes alike)
                profile['margin_cal'] = (args.stack_margin, args.stack_margin + stiffer)
            if getattr(args, 'stack_pitch_forcing', None) is not None:
                profile['pitch_forcing'] = args.stack_pitch_forcing  # 0: a symmetric wing (no camber)
            self.stack = stack_dynamics.Stack(profile, self.body.wind_e, self.body.wind_n, facing)
        self.apogee = 0.0  # the highest the body got (publish), for the study's LANDED line
        self.args = args
        self.axis = {'x': 0, 'y': 1, 'z': 2}[args.boost_axis]
        self.faults = sim_model.Faults(args.faults)
        self.address = (args.ip, SIM_PORT)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.seq = 0
        self.answer: dict | None = None  # the board's latest FINS
        self.answers = 0
        self.with_fins = 0  # answers carrying fins
        self.fin_range: list = []  # [low, high] per fin over those answers
        self.ignited = False  # set by the main thread once armed and the pad dwell is over
        self.sim_time = 0.0
        self.clock: float | None = None  # lockstep: the frames' clock (pad included), else the physics time
        self.rows: dict = {}  # lockstep --record: stream -> [(t_s, cells...)]
        self.wall_start: float | None = None
        # --no-attitude: the sim never publishes the attitude, so the board's own filter flies from power-up on the
        # sim's gyro, accelerometer, magnetometer and GNSS track (with the sim's attitude at priority 0 the filter only
        # mirrors it, which hid a filter that never read the GNSS course until 2026-10-14)
        self.drop_attitude = getattr(args, 'no_attitude', False)
        # ...and its sensors then read as a real airframe's (the filter flies on them alone): the pad's and the
        # vertical boost's 1 g on the nose axis and the gyro's BODY rates. The sim's attitude JUMPS at the separation
        # (sim_model begin_glide), which no gyro rate can follow: a real gyro sees that turn as it happens, so the
        # filter is handed the true attitude for _HANDOVER_S (it mirrors it, a perfect gyro through the separation),
        # then flies alone again
        self.physical = self.drop_attitude
        self.handover_until: float | None = None  # the separation's window, sim time
        # ...and the heading it hands over is the board's own: a board knows no north before the glide (its heading
        # reference is its power-up pose, which the gyro carries through the boost), so the separation hands the true
        # attitude turned by that unknown pad azimuth, drawn on its own generator so a seed's noise stays as it was
        # (--pad-heading unknown); `known` hands the true heading, as every --no-attitude study before this flag
        # (2026-10-14) flew
        unknown = self.physical and getattr(args, 'pad_heading', 'unknown') == 'unknown'
        # its own seed, not the run's: random.Random(seed) would draw the same first number the sim's x gyro bias does
        seed = getattr(args, 'seed', None)
        self.pad_yaw = random.Random(None if seed is None else 'pad-%d' % seed).uniform(-180.0, 180.0) if unknown \
            else 0.0
        # --imu-noise real: each axis's constant bias (seeded), the gyro's in deg/s, the accelerometer's in g
        self.real_imu = getattr(args, 'imu_noise', 'frac') == 'real'
        self.gyro_bias = [random.uniform(-_GYRO_BIAS_DPS, _GYRO_BIAS_DPS) for _ in range(3)] if self.real_imu else None
        self.accel_bias = [random.uniform(-_ACCEL_BIAS_G, _ACCEL_BIAS_G) for _ in range(3)] if self.real_imu else None
        # --no-attitude in the SITL: the truth every 100 ms of the frames' clock, (heading, roll, pitch, gliding),
        # scored against the binary's --trace (ATTITUDE)
        self.truth: dict = {}
        self.drop_gnss = False
        self.running = True

    def gate(self) -> bool:
        """Frames at rest until the board answers one, or _GATE_S passes."""
        deadline = time.monotonic() + _GATE_S
        while time.monotonic() < deadline:
            self.publish()
            time.sleep(0.25)
            self.drain()
            if self.answer is not None:
                return True
        return False

    def drain(self) -> None:
        """Take every FINS answer waiting; keep the newest."""
        while True:
            try:
                frame, _ = self.socket.recvfrom(64)
            except (BlockingIOError, InterruptedError):
                return
            self.take(frame)

    def take(self, frame: bytes) -> dict | None:
        """One FINS datagram counted and kept when newest; the answer, or None when it is no FINS frame."""
        fins = decode_fins(frame)
        if fins is not None:
            self.answers += 1
            if fins['fins'] is not None:
                self.with_fins += 1
                self.fin_range = [[min(low, angle), max(high, angle)] for (low, high), angle in
                                  zip(self.fin_range or [[angle, angle] for angle in fins['fins']], fins['fins'])]
            if self.answer is None or (fins['seq'] - self.answer['seq']) & 0xFFFFFFFF < 1 << 31:
                self.answer = fins
        return fins

    def stage(self) -> int:
        """The board's stage by its latest answer; SETTING before any."""
        return self.answer['stage'] if self.answer is not None else _SETTING

    def fins(self) -> tuple:
        """The commanded (roll, pitch, yaw) deflections from neutral; zero while the board sends no fins."""
        fins = self.answer['fins'] if self.answer is not None else None
        if fins is None:
            return 0.0, 0.0, 0.0
        left, right, yaw = fins
        return (left - right) / 2.0, (left + right) / 2.0 - _SERVO_NEUTRAL_DEG, yaw - _SERVO_NEUTRAL_DEG

    def boost(self, fixed: float, fins: tuple) -> None:
        """
        One boost step of `fixed` seconds under the board's `fins` (roll, pitch, yaw): the 6-DoF stack's, which then
        puts the body where it is, or sim_model's vertical climb.
        """
        if self.stack is not None:
            self.stack.step(fixed, fins)
            self.stack.hand_over(self.body)
            burnout = stack_dynamics.F15[-1][0]
            if 0.4 < self.stack.seconds < burnout and not self.stack.on_rod:
                self.burn['path_min'] = min(self.burn['path_min'], self.stack.path_angle())
                self.burn['tilt_max'] = max(self.burn['tilt_max'], 90.0 - self.stack.nose_elevation())
                self.burn['looped'] = self.burn['looped'] or self.stack.nose_elevation() < 0.0
            if self.burn['burnout_ms'] is None and self.stack.seconds >= burnout:
                self.burn['burnout_ms'] = math.sqrt(sum(component * component for component in self.stack.velocity))
            return
        roll, pitch, _yaw = fins
        thrust = self.thrust if self.sim_time < self.burn_s else 0.0
        self.body.boost_step(fixed, thrust, pitch, roll)

    def run(self) -> None:
        """Plan B hitl.py's run loop on the host clock: the pad hold, then the fixed-step accumulator."""
        inject_hz = self.args.inject_hz or self.args.sim_hz
        period = 1.0 / inject_hz
        fixed = 1.0 / self.args.sim_hz
        accumulator = 0.0
        last = time.monotonic()
        while self.running:
            time.sleep(period)
            now = time.monotonic()
            elapsed = now - last
            last = now
            self.drain()
            stage = self.stage()
            if not self.ignited:  # the pad: held at rest, no backlog
                self.body.accel_g = 1.0
                accumulator = 0.0
                self.publish()
                continue
            if self.wall_start is None:
                self.wall_start = now
            if stage >= _DONE:  # the flight is over: stop flying it
                accumulator = 0.0
                continue
            accumulator += min(elapsed, _MAX_CATCHUP_S)
            boosting = stage < _GLIDING
            roll, pitch, yaw = self.fins()
            if not boosting and not self.body.gliding:
                self.body.begin_glide()  # BOOSTING -> GLIDING: deploy and glide
            while accumulator >= fixed:
                if boosting:
                    self.boost(fixed, (roll, pitch, yaw))
                else:
                    spiked = roll * 2.0 if (self.args.spike and random.random() < fixed / 3.0) else roll
                    self.body.glide_step(fixed, spiked, pitch, yaw)
                accumulator -= fixed
                self.sim_time += fixed
            self.publish()

    def separating(self, t: float) -> bool:
        """Whether --no-attitude hands the filter the true attitude now: the separation's window (see __init__)."""
        return self.handover_until is not None and t < self.handover_until

    def body_rates(self, t: float) -> list:
        """
        The gyro's reading in the marks frame as a real one measures it: the BODY rates of the sim's Euler rates
        (p = roll' - heading' sin(pitch), q = pitch' cos(roll) + heading' cos(pitch) sin(roll),
        r = -pitch' sin(roll) + heading' cos(pitch) cos(roll)), not the Euler rates themselves.
        """
        body = self.body
        if self.physical and body.gliding and self.handover_until is None:  # --no-attitude's separation only
            self.handover_until = t + _HANDOVER_S
        roll, pitch = math.radians(body.roll), math.radians(body.pitch)
        heading_rate = body.yaw_rate
        p = body.roll_rate - heading_rate * math.sin(pitch)
        q = body.pitch_rate * math.cos(roll) + heading_rate * math.cos(pitch) * math.sin(roll)
        r = -body.pitch_rate * math.sin(roll) + heading_rate * math.cos(pitch) * math.cos(roll)
        return [p, -q, -r]

    def publish(self) -> None:
        """The noised sensors as one SENSORS frame (plan B hitl.py _publish), in the Rust databoard's units."""
        body, noise, t = self.body, self.args.noise, self.sim_time
        imu = 0.0 if self.real_imu else noise  # the IMU's own model instead (--imu-noise real)
        self.apogee = max(self.apogee, body.alt)
        noisy = sim_model.noisy
        # the marks frame (x forward, y left, z up), as the IMU drivers publish it. On the pad and through the boost
        # the |a| rides one axis (plan B's magnitude parity, `--boost-axis`); in the glide the specific force is the
        # load along z with gravity's share on x, (sin pitch, 0, n cos pitch), so the attitude filter's gravity
        # vector agrees with the attitude when it flies alone (an attitude drop)
        accel = [0.0, 0.0, 0.0]
        if body.gliding:
            pitch_rad = math.radians(body.pitch)
            accel = [noisy(math.sin(pitch_rad), imu, -200.0, 200.0), 0.0,
                     noisy(body.accel_g * math.cos(pitch_rad), imu, -200.0, 200.0)]
        else:
            # the nose axis (the marks' x) when the filter flies alone: on the rod a real IMU reads 1 g along it
            accel[0 if self.physical else self.axis] = noisy(body.accel_g, imu, -200.0, 200.0)
        heading = noisy(body.heading % 360.0, noise, 0.0, 360.0, sim_model.HEADING_NOISE_REF)
        roll = noisy(body.roll, noise, -180.0, 180.0)
        pitch = noisy(body.pitch, noise, -180.0, 180.0)
        # the marks frame too, by the right-hand rule: about y left the nose goes DOWN, about z up it goes LEFT
        # (crates/control attitude::rate_from_marks maps it back to roll, pitch, yaw)
        rates = [body.roll_rate, -body.pitch_rate, -body.yaw_rate]
        if self.physical or self.drop_attitude:
            # the filter flies on the gyro alone (from power-up, or since an attitude drop): a real gyro's body rates
            rates = self.body_rates(t)
        stack = self.stack if self.stack is not None and not body.gliding else None
        if stack is not None:
            # the 6-DoF's own: the specific force and the body rates are the marks frame already; the Euler angles
            # degenerate near a vertical nose as the board's do
            accel = [noisy(component / stack_dynamics.G, imu, -200.0, 200.0) for component in stack.specific]
            rates = [math.degrees(rate) for rate in stack.rates]
            heading, roll, pitch = stack.euler()
            heading = noisy(heading, noise, 0.0, 360.0, sim_model.HEADING_NOISE_REF)
            roll, pitch = noisy(roll, noise, -180.0, 180.0), noisy(pitch, noise, -180.0, 180.0)
        if self.real_imu:
            accel = [value + bias + random.gauss(0.0, _ACCEL_NOISE_G) for value, bias in zip(accel, self.accel_bias)]
            rates = [rate + bias + random.gauss(0.0, _GYRO_NOISE_DPS) for rate, bias in zip(rates, self.gyro_bias)]
        if getattr(self.args, 'score', False) and self.clock is not None and round(self.clock * 1000) % 100 == 0:
            truth = stack.euler() if stack is not None else (body.heading % 360.0, body.roll, body.pitch)
            self.truth[round(self.clock * 1000)] = (*truth, body.gliding)
        baro_noise = noise * _BARO_NOISE_SCALE
        altitude = noisy(body.elev0 + body.alt, baro_noise, -100.0, 10000.0)
        elevation = noisy(body.alt, baro_noise, -100.0, 10000.0)
        agl_clean = max(0.0, body.alt)
        if self.pad_yaw:
            heading = (heading + self.pad_yaw) % 360.0  # the board's own heading reference (see __init__)
        fields = {
            'accel': self.faults.apply('accel', accel, t),
            'rate': [noisy(rate, imu, -2000.0, 2000.0) for rate in rates],
            'attitude': None if self.drop_attitude and not self.separating(t)
            else self.faults.apply('attitude', [heading, roll, pitch], t),
            'altitude': self.faults.apply('baro', altitude, t),
            'elevation': self.faults.apply('baro', elevation, t),
        }
        if not self.args.no_mag:
            magnetic = math.radians(heading + _MAG_DECLINATION_DEG)
            fields['mag'] = self.faults.apply(
                'mag', [_MAG_UNIT * math.cos(magnetic), -_MAG_UNIT * math.sin(magnetic), _MAG_DOWN], t)
        if agl_clean <= self.args.laser_range_m:  # the laser sees the ground only within its range
            fields['agl'] = self.faults.apply('laser', noisy(agl_clean, noise, 0.0, 1000.0), t)
        if not self.drop_gnss and not self.faults.active('gnss', t):
            latitude, longitude = sim_model.noisy_position(body.position(), noise)
            fields['position'] = [round(latitude * 1e7), round(longitude * 1e7)]
            fields['speed'] = noisy(body.ground_speed(), noise, 0.0, 200.0)
            fields['course'] = noisy(body.track(), noise, 0.0, 360.0, sim_model.HEADING_NOISE_REF)
            if stack is not None:  # the stack moves over the ground: its velocity plus the receiver's drift
                east, north = stack.velocity[0] + body.gnss_drift_e, stack.velocity[1] + body.gnss_drift_n
                fields['speed'] = noisy(math.hypot(east, north), noise, 0.0, 200.0)
                fields['course'] = noisy(math.degrees(math.atan2(east, north)) % 360.0, noise, 0.0, 360.0,
                                         sim_model.HEADING_NOISE_REF)
        pitot = min((body.speed * body.speed + body.vu * body.vu) ** 0.5, _PITOT_RAIL_MS)
        if stack is not None:  # the stack's speed through the air
            air = [stack.velocity[index] - stack.wind[index] for index in range(3)]
            pitot = min(math.sqrt(sum(component * component for component in air)), _PITOT_RAIL_MS)
        pitot = self.faults.apply('pitot', noisy(pitot, noise, 0.0, _PITOT_RAIL_MS), t)
        if pitot is not None:
            fields['airspeed'] = pitot
            fields['dynamic_pressure'] = 0.5 * sim_model.RHO * pitot * pitot
        self.seq += 1
        clock = self.clock if self.clock is not None else t
        try:
            self.socket.sendto(encode_sensors(self.seq, int(clock * 1000), fields), self.address)
        except OSError:
            pass  # a refused send (no route yet) is a lost frame, as the link allows
        return fields

    def lockstep(self, pad_s: float) -> int:
        """
        The flight frame by frame (M14): each fixed physics step is one frame, and the next waits for its answer, so
        the run is the same every time and as fast as the flight code answers. The pad holds `pad_s`, then the boost
        or the glide follows the answered stage as the realtime loop's does. Prints the realtime run's lines.

        Returns:
            0 on DONE, 1 on a timeout or a stalled answer.
        """
        fixed = 1.0 / self.args.sim_hz
        self.socket.setblocking(True)
        self.socket.settimeout(_LOCKSTEP_WAIT_S)
        self.clock = 0.0
        pad_steps, steps, last_stage = round(pad_s / fixed), 0, None
        # the realtime run's drops, timed in sim time from GLIDING (M14): the attitude's for good, the GNSS's for
        # gnss_drop_s from 2-6 s in (seeded); a reboot needs a warm start and stays realtime-only
        drop_attitude_at = drop_gnss_at = recover_gnss_at = None
        while True:
            stage = self.stage()
            if stage != last_stage:
                print('STAGE', stage, _STAGES.get(stage))
                self.row('sequencer', _STAGES.get(stage, str(stage)))
                if stage == _GLIDING and self.args.attitude_drop_s > 0:
                    drop_attitude_at = self.sim_time + self.args.attitude_drop_s
                if stage == _GLIDING and self.args.gnss_drop_s > 0:
                    drop_gnss_at = self.sim_time + 2.0 + random.random() * 4.0
                last_stage = stage
            if drop_attitude_at is not None and self.sim_time >= drop_attitude_at and not self.drop_attitude:
                self.drop_attitude = True
                print('ATTITUDE DROP: sim attitude off, the attitude filter carries the glide')
            if drop_gnss_at is not None and self.sim_time >= drop_gnss_at and recover_gnss_at is None:
                self.drop_gnss = True
                recover_gnss_at = self.sim_time + self.args.gnss_drop_s
                print('GNSS DROP: position/speed/course out for %.1fs' % self.args.gnss_drop_s)
            if recover_gnss_at is not None and self.drop_gnss and self.sim_time >= recover_gnss_at:
                self.drop_gnss = False
                print('GNSS RECOVER: fix reacquired')
            if stage >= _DONE:
                print('DONE')
                return 0
            if self.sim_time > _TIMEOUT_S:
                print('TIMEOUT', stage)
                return 1
            if not self.ignited and steps >= pad_steps:
                self.ignited = True
            if not self.ignited:
                self.body.accel_g = 1.0
            else:
                boosting = stage < _GLIDING
                roll, pitch, yaw = self.fins()
                if not boosting and not self.body.gliding:
                    self.body.begin_glide()
                if boosting:
                    self.boost(fixed, (roll, pitch, yaw))
                else:
                    spiked = roll * 2.0 if (self.args.spike and random.random() < fixed / 3.0) else roll
                    self.body.glide_step(fixed, spiked, pitch, yaw)
                self.sim_time += fixed
            self.clock += fixed
            fields = self.publish()
            if not self.await_answer(self.seq):
                print('LOCKSTEP STALL: no answer to frame %d in %.0f s' % (self.seq, _LOCKSTEP_WAIT_S))
                return 1
            self.record(fields)
            steps += 1

    def await_answer(self, seq: int) -> bool:
        """Waits for the answer to frame `seq`; whether it came."""
        while True:
            try:
                frame, _ = self.socket.recvfrom(64)
            except (socket.timeout, OSError):
                return False
            answer = self.take(frame)
            if answer is not None and answer['seq'] == seq:
                return True

    def row(self, stream: str, *cells: object) -> None:
        """One `--record` row of `stream` at the frames' clock."""
        self.rows.setdefault(stream, []).append((self.clock or 0.0, *cells))

    def record(self, fields: dict) -> None:
        """The `--record` rows of one answered frame: what it carried, and each fin the answer commanded."""
        if 'elevation' in fields and fields['elevation'] is not None:
            self.row('baro_icp10111', fields['elevation'])
        if fields.get('accel') is not None:
            self.row('imu_lsm6dso32', *fields['accel'])
        if fields.get('airspeed') is not None:
            self.row('airspeed_sdp810', fields['airspeed'] * 100.0)
        if fields.get('position') is not None:
            self.row('gnss', fields['position'][0] * 1e-7, fields['position'][1] * 1e-7)
        if self.answer is not None and self.answer['fins'] is not None:
            for surface, angle in zip(_FRAME_SURFACES, self.answer['fins']):
                self.row(surface, angle)  # all three, so the cut's fused fins read as a board's

    def write_record(self, folder: str) -> None:
        """The `--record` rows as a Rust cut's streams (`<folder>/flight/<stream>.csv`, t_s first, ';')."""
        columns = {'sequencer': ('stage',), 'baro_icp10111': ('elevation',), 'imu_lsm6dso32': ('ax', 'ay', 'az'),
                   'airspeed_sdp810': ('airspeed_cms',), 'gnss': ('lat', 'lon')}
        columns.update({surface: ('angle',) for surface in _FRAME_SURFACES})
        os.makedirs(os.path.join(folder, 'flight'), exist_ok=True)
        for stream, header in columns.items():
            with open(os.path.join(folder, 'flight', stream + '.csv'), 'w') as handle:
                handle.write(';'.join(('t_s',) + header) + '\n')
                for t, *cells in self.rows.get(stream, []):
                    handle.write(';'.join(['%.3f' % t] + [str(cell) for cell in cells]) + '\n')


def _down(heading: float, roll: float, pitch: float) -> tuple:
    """The earth's down axis in the body frame (unit) of an aerospace attitude in degrees: what gravity reads."""
    roll, pitch = math.radians(roll), math.radians(pitch)
    return (-math.sin(pitch), math.cos(pitch) * math.sin(roll), math.cos(pitch) * math.cos(roll))


def attitude_score(truth: dict, log: str, pad_s: float, separation_s: float | None,
                   wind: tuple = (0.0, 0.0)) -> str:
    """
    The SITL filter against the sim's truth (--no-attitude): `log` the binary's stderr with its --trace lines (`ATT
    <ms> <heading_cd> <roll_cd> <pitch_cd>`, ms the frames' clock after the 10 s boot), `truth` the host's samples by
    the frames' clock in ms. The boost (ignition to separation) and the glide (from a second after the separation's
    window) each: the tilt error (degrees between the true and the estimated down axis in the body, free of the Euler
    angles' degeneracy at a vertical nose), RMS and worst; the glide's heading error RMS too. And the flight law's wind
    estimate (the binary's `WIND <ms> <east> <north>` lines, m/s toward) against the sim's mean `wind` (east, north):
    the median error of the vector, and of its speed, over the glide's second half, once the estimator has had its
    fixes. One `ATTITUDE` line.
    """
    estimates = {}
    for match in re.finditer(r'^ATT (\d+) (-?\d+) (-?\d+) (-?\d+)$', log, re.M):
        estimates[int(match.group(1)) - 10_000] = [int(match.group(index)) / 100.0 for index in (2, 3, 4)]
    phases = {'boost': [], 'glide': []}
    headings = []
    for clock_ms, (heading, roll, pitch, gliding) in sorted(truth.items()):
        estimate = estimates.get(clock_ms)
        if estimate is None or clock_ms < pad_s * 1000:
            continue
        if gliding and (separation_s is None or clock_ms < (separation_s + _HANDOVER_S + 1.0) * 1000):
            continue
        true_down, estimated_down = _down(heading, roll, pitch), _down(*estimate)
        dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(true_down, estimated_down))))
        phases['glide' if gliding else 'boost'].append(math.degrees(math.acos(dot)))
        if gliding:
            headings.append(((estimate[0] - heading + 180.0) % 360.0) - 180.0)

    def rms(values: list) -> float:
        return math.sqrt(sum(value * value for value in values) / len(values)) if values else -1.0

    def median(values: list) -> float:
        return sorted(values)[len(values) // 2] if values else -1.0
    winds = [(int(match.group(1)) - 10_000, float(match.group(2)), float(match.group(3)))
             for match in re.finditer(r'^WIND (\d+) (-?[\d.]+) (-?[\d.]+)$', log, re.M)]
    glide = [clock_ms for clock_ms, sample in truth.items() if sample[3]]
    vector_errors, speed_errors = [], []
    if glide and winds:
        half = (min(glide) + max(glide)) / 2
        for clock_ms, east, north in winds:
            if half <= clock_ms <= max(glide):
                vector_errors.append(math.hypot(east - wind[0], north - wind[1]))
                speed_errors.append(math.hypot(east, north) - math.hypot(*wind))
    return 'ATTITUDE boost_tilt_rms=%.1f boost_tilt_max=%.1f glide_tilt_rms=%.1f glide_tilt_max=%.1f ' \
           'glide_heading_rms=%.1f wind_error=%.1f wind_speed_error=%.1f samples=%d' % (
               rms(phases['boost']), max(phases['boost'], default=-1.0), rms(phases['glide']),
               max(phases['glide'], default=-1.0), rms(headings), median(vector_errors), median(speed_errors),
               len(phases['boost']) + len(phases['glide']))


def _panic(port: str) -> None:
    """The console's `panic kind=rust confirm`: the board resets before it could reply, so no answer is awaited."""
    console = transports.Serial(port)
    try:
        console.exchange('panic kind=rust confirm')
    except (transports.NoAnswer, OSError):
        pass
    finally:
        console.close()


def _arguments() -> argparse.Namespace:
    """The command line."""
    parser = argparse.ArgumentParser(description='HITL with the physics on the host (doc/specs/sim-link.md)')
    parser.add_argument('--ip', help="the board's address on the panda net (not with --sitl)")
    parser.add_argument('--serial', default='/dev/ttyACM0', help='the board console (default /dev/ttyACM0): CC '
                        'without --hub, and the panic of --reboot')
    parser.add_argument('--hub', help="drive CC through the hub by this board id (preferred: see the notes)")
    parser.add_argument('--motor', default='F15', choices=sorted(sim_model.MOTORS))
    parser.add_argument('--noise', type=float, default=0.0)
    parser.add_argument('--wind', type=float, default=0.0)
    parser.add_argument('--wind-dir', type=float, default=0.0)
    parser.add_argument('--spike', action='store_true')
    parser.add_argument('--glider-g', type=int, default=285)
    parser.add_argument('--booster-g', type=int, help='the booster with its motor, grams (default plan B\'s TMS-7 '
                        'figure: F15 201, E16 185); the boost carries it and the glider')
    parser.add_argument('--boost-cda', type=float, help="override the airframe's boost CdA, m^2 (a drag sweep)")
    parser.add_argument('--airframe', default='tms7', choices=sorted(sim_model.AIRFRAMES),
                        help="the physics' airframe (sim_model.AIRFRAMES); the board's flight entry gets its "
                             'glide_ratio and stall_speed_1g')
    parser.add_argument('--sim-hz', type=int, default=50)
    parser.add_argument('--inject-hz', type=int, default=0, help='the publish rate; 0 = sim_hz')
    parser.add_argument('--boost-axis', default='z', choices=('x', 'y', 'z'))
    parser.add_argument('--boost', default='vertical', choices=('vertical', '6dof'),
                        help="the boost's physics: sim_model's vertical climb, or the 6-DoF stack (F15 only; "
                             'doc/specs/boost-control.md BC1)')
    parser.add_argument('--stack', default='tms7d', choices=sorted(stack_dynamics.STACKS),
                        help='--boost 6dof: the stack (tools/stack_dynamics.STACKS)')
    parser.add_argument('--stack-margin', type=float, help='--boost 6dof: the stack\'s static margin in calibers '
                        'in the z plane, the y plane its profile\'s offset from it (its profile\'s otherwise; a sweep)')
    parser.add_argument('--stack-pitch-forcing', type=float, help='--boost 6dof: the stack\'s built-in pitch moment, '
                        'rad/s^2 per Pa toward the dorsal side (its profile\'s otherwise; 0: a symmetric wing)')
    parser.add_argument('--boost-law', default='config', choices=('config', 'passive', 'hold', 'lean'),
                        help="BOOSTING's law over the board's config: passive (not a control stage), hold (plan B's), "
                             "lean (BC3); config (default) flies the config's")
    parser.add_argument('--boost-limit', type=int, help="BOOSTING's own ceiling on the fin cap, whole degrees "
                        "(the flight entry's boost_limit_deg); default: the config's")
    parser.add_argument('--stack-azimuth', type=float, help='--boost 6dof: the compass direction the stack\'s '
                        'dorsal side faces on the rod (default: the wind\'s, against the folded wings)')
    parser.add_argument('--laser-range-m', type=float, default=4.0)
    parser.add_argument('--pad-dwell-s', type=float, default=0.0)
    parser.add_argument('--gnss-drift', type=float, default=0.0)
    parser.add_argument('--gnss-drift-dir', type=float, default=0.0)
    parser.add_argument('--attitude-drop-s', type=float, default=0.0)
    parser.add_argument('--imu-noise', default='frac', choices=('frac', 'real'),
                        help="the IMU's noise: the --noise fraction (default), or the measured parts' (white noise "
                             'and a seeded constant bias per axis)')
    parser.add_argument('--score', action='store_true',
                        help="--sitl: score the board's attitude filter against the truth (an ATTITUDE line, from "
                             "the binary's --trace)")
    parser.add_argument('--no-attitude', action='store_true',
                        help="publish no attitude at all: the board's filter flies from power-up")
    parser.add_argument('--pad-heading', default='unknown', choices=('unknown', 'known'),
                        help="--no-attitude: the heading the separation hands the filter -- the board's own, off "
                             'by a seeded unknown pad azimuth (default), or the true one (the studies before '
                             '2026-10-14)')
    parser.add_argument('--gnss-drop-s', type=float, default=0.0)
    parser.add_argument('--no-mag', action='store_true')
    parser.add_argument('--faults', default='', help="sim_model.Faults: 'gnss@30,pitot@45'")
    parser.add_argument('--reboot', action='store_true', help='a real panic 1-6 s into the glide (the console)')
    parser.add_argument('--keep-config', action='store_true', help='leave the HITL config installed')
    parser.add_argument('--clean', action='store_true', help='clear the card after the reboot: every session but '
                        'the run\'s own goes, for good (tools/board_clean.py)')
    parser.add_argument('--video-segment', type=int, help='--video: its segment length in s (the board\'s 300 '
                        'when not given); a short one on a --pad-dwell-s pad shows the cuts stop at the launch')
    parser.add_argument('--no-power', action='store_true', help='disable the INA226: the fins are commanded and '
                        'recorded as ever, arm\'s servo probe passes open-loop (a board whose servo rail is off)')
    parser.add_argument('--video', action='store_true', help='record video through the flight: `video start` '
                        'before the arm (the rod trigger never fires in HITL: no dwell, the sim\'s boost axis)')
    parser.add_argument('--sitl', help='fly the SITL binary at this path instead of a board: lockstep, no CC')
    parser.add_argument('--config', help='--sitl: the board config JSON it runs (a board\'s saved config)')
    parser.add_argument('--sitl-port', type=int, default=SIM_PORT + 10, help='--sitl: its UDP port on localhost')
    parser.add_argument('--seed', type=int, help='seed the noise and the spikes (a lockstep run then repeats)')
    parser.add_argument('--record', help='--sitl: write the flown streams here as a Rust cut (<dir>/flight/)')
    parser.add_argument('--servo-step', type=int, help="every fin's step_deg, whole degrees: a grid about the neutral "
                        '(over 1), any change (1), every command (0); the config\'s own when not given')
    return parser.parse_args()


def landing(position: tuple, zone: list) -> tuple:
    """
    Where the body came down against the landing zone, by the physics itself (no receiver noise): (metres from the
    zone's centre, inside the zone's rectangle).

    Args:
        position - the body's (lat, lon) at DONE.
        zone - the scenario's zone, [[lat, lon] top-left, [lat, lon] bottom-right].
    """
    (top, left), (bottom, right) = zone
    centre_lat, centre_lon = (top + bottom) / 2.0, (left + right) / 2.0
    north = (position[0] - centre_lat) * sim_model.commons.M_PER_DEG
    east = (position[1] - centre_lon) * sim_model.commons.M_PER_DEG * math.cos(math.radians(centre_lat))
    inside = bottom <= position[0] <= top and left <= position[1] <= right
    return math.hypot(north, east), inside


def _sitl(args: argparse.Namespace) -> int:
    """
    One scenario against the SITL (M14): the board config made HITL as a board's is, the mission the host seeds a
    board with, the binary started on localhost, flown lockstep; 0 on DONE, 1 otherwise.
    """
    if args.reboot:
        raise SystemExit('--sitl flies no reboot: it needs a warm start of the binary (a realtime event)')
    with open(args.config) as handle:
        saved = json.load(handle)
    scenario = sim_model.HPRC
    folder = tempfile.mkdtemp(prefix='sitl_')
    config, mission = os.path.join(folder, 'board.json'), os.path.join(folder, 'launch.json')
    with open(config, 'w') as handle:
        json.dump(hitl_config(saved, set(), args), handle)
    with open(mission, 'w') as handle:
        json.dump({'latitude': scenario['launch'][0], 'longitude': scenario['launch'][1],
                   'altitude': scenario['elevation_m'], 'zone': scenario['zone']}, handle)
    with open(os.path.join(folder, 'sitl.log'), 'w') as log:
        command = [args.sitl, '--config', config, '--mission', mission, '--port', str(args.sitl_port)]
        if args.score:
            command.append('--trace')  # the filter's attitude, scored against the truth (ATTITUDE)
        process = subprocess.Popen(command, stdout=log, stderr=log)
    try:
        args.ip = '127.0.0.1'
        sim = _Sim(args)
        sim.address = (args.ip, args.sitl_port)
        time.sleep(0.5)  # the binary binds its socket
        print('SESSION sitl', args.motor, 'noise', args.noise, 'wind', args.wind)
        pad_s = _FILTER_PAD_S if args.no_attitude else _SITL_PAD_S
        outcome = sim.lockstep(pad_s)
        print('CLOCK sim=%.2f frames=%d answers=%d' % (sim.sim_time, sim.seq, sim.answers))
        # the scenario's score by the physics: the miss, the zone, the time from ignition to DONE
        miss, inside = landing(sim.body.position(), scenario['zone'])
        # sim_time runs from the ignition (the pad's frames advance only the clock): the flight's own seconds
        print('LANDED miss=%.1f inside=%s aloft=%.1f apogee=%.0f' % (miss, inside, sim.sim_time,
                                                                      sim.apogee))
        if args.score:
            with open(os.path.join(folder, 'sitl.log')) as handle:
                # the separation on the frames' clock: the sim's time from ignition, after the pad
                separation = sim.handover_until - _HANDOVER_S + pad_s if sim.handover_until is not None else None
                print(attitude_score(sim.truth, handle.read(), pad_s, separation,
                                     (sim.body.wind_e, sim.body.wind_n)))
        if sim.stack is not None:
            burn = sim.burn
            print('BOOST path_min=%.1f tilt_max=%.1f looped=%s burnout=%.1f' % (
                burn['path_min'], burn['tilt_max'], burn['looped'],
                burn['burnout_ms'] if burn['burnout_ms'] is not None else -1.0))
        print('FINS %d of %d %s' % (sim.with_fins, sim.answers, ' '.join(
            '%s=%d..%d' % (name, low, high) for name, (low, high) in zip(('left', 'right', 'yaw'), sim.fin_range))))
        # the SITL's own tally at DONE (logged before its DONE answer): each fin's writes, the moves among them and
        # the degrees they moved it
        with open(os.path.join(folder, 'sitl.log')) as handle:
            tally = re.search(r'sitl :: servos \(writes/moves/degrees\) (.*)$', handle.read(), re.M)
        if tally:
            print('SERVOS %s' % tally.group(1))
        if args.record:
            sim.write_record(args.record)
        print('RUN_END')
        return outcome
    finally:
        process.terminate()
        process.wait()


def main() -> int:
    """One scenario; 0 on DONE, 1 otherwise."""
    args = _arguments()
    if args.boost == '6dof' and args.motor != 'F15':
        raise SystemExit('--boost 6dof flies the measured F15 only (tools/stack_dynamics.F15)')
    if args.seed is not None:
        random.seed(args.seed)
    if args.sitl:
        return _sitl(args)
    if not args.ip:
        raise SystemExit('--ip names the board (or fly the SITL with --sitl)')
    transport = transports.Hub(args.hub) if args.hub else transports.Serial(args.serial)
    board = _Board(transport)
    saved = board.ask('get-config saved')[1]
    launch = board.ask('get-config launch')[1]
    # the board's own configs, on the host until the restore: a run that dies before it (a board that does not come
    # back from the HITL reboot) leaves the HITL copy saved, and the next run takes the originals from here
    backup = os.path.join(tempfile.gettempdir(), 'coludo_hitl_saved_%s.json' % (args.hub or args.ip))
    if any(entry.get('activity') == 'hitl' for entry in saved.get('components', [])):
        if not os.path.exists(backup):
            raise SystemExit('the saved config is a HITL copy (a run never restored it) and %s is missing' % backup)
        with open(backup) as stream:
            saved, launch = (json.load(stream)[key] for key in ('board', 'launch'))
        print('RESTORING the configs a run left unrestored, from %s' % backup)
    else:
        with open(backup, 'w') as stream:
            json.dump({'board': saved, 'launch': launch}, stream)
    problems = board.ask('verify')[1].get('problems', {})
    not_ported = {name for name, line in problems.items() if 'not ported yet' in str(line)}
    status, answer = board.ask(cc.build('set-config', ['board', json.dumps(hitl_config(saved, not_ported, args))]))
    if status != 'ok':
        raise SystemExit('the HITL config was refused: %s' % answer)
    scenario = sim_model.HPRC  # the nav target, as plan B hitl.py seeded the mission
    board.ask(cc.build('update', ['mission', json.dumps({'latitude': scenario['launch'][0],
                                                         'longitude': scenario['launch'][1],
                                                         'altitude': scenario['elevation_m'],
                                                         'zone': scenario['zone']})]))
    outcome = 1
    sim = None
    try:
        whoami = board.reboot()
        sim = _Sim(args)
        if not sim.gate():
            print('GATE FAILED: no answer on udp %s:%d in %.0f s' % (args.ip, SIM_PORT, _GATE_S))
            return 1
        print('SESSION', whoami.get('session'), args.motor, 'noise', args.noise, 'wind', args.wind)
        # the pad's frames flow from the gate on: a clean takes minutes on a full card, and a channel left unfed that
        # long reads as the board's lapses
        flyer = threading.Thread(target=sim.run, daemon=True)
        flyer.start()
        if args.clean:
            removed = board_clean.clean(board, whoami.get('session'))
            print('CLEANED %d %s' % (len(removed), board.raw('df')))
        if args.video:
            segment = '' if args.video_segment is None else ' segment=%d' % args.video_segment
            print('VIDEO START %s' % board.raw('video start' + segment))
        status, armed = board.ask('arm')
        if status != 'ok':
            print('ARM REFUSED:', json.dumps(armed))
            sim.running = False
            return 1
        time.sleep(args.pad_dwell_s)
        sim.ignited = True
        started = time.monotonic()
        last_stage, last_trace = None, started
        drop_attitude_at = drop_gnss_at = recover_gnss_at = reboot_at = None
        rebooted = False
        while True:
            stage = sim.stage()
            now = time.monotonic()
            if stage != last_stage:
                print('STAGE', stage, _STAGES.get(stage))
                if stage == _GLIDING and args.attitude_drop_s > 0:
                    drop_attitude_at = now + args.attitude_drop_s
                if stage == _GLIDING and args.gnss_drop_s > 0:
                    drop_gnss_at = now + 2.0 + random.random() * 4.0
                if stage == _GLIDING and args.reboot and reboot_at is None:
                    reboot_at = now + 1.0 + random.random() * 5.0  # early-to-mid glide, as plan B's
                last_stage = stage
            if drop_attitude_at is not None and now >= drop_attitude_at and not sim.drop_attitude:
                sim.drop_attitude = True
                print('ATTITUDE DROP: sim attitude off, the attitude filter carries the glide')
            if drop_gnss_at is not None and now >= drop_gnss_at and recover_gnss_at is None:
                sim.drop_gnss = True
                recover_gnss_at = now + args.gnss_drop_s
                print('GNSS DROP: position/speed/course out for %.1fs' % args.gnss_drop_s)
            if recover_gnss_at is not None and sim.drop_gnss and now >= recover_gnss_at:
                sim.drop_gnss = False
                print('GNSS RECOVER: fix reacquired')
            if reboot_at is not None and not rebooted and now >= reboot_at and stage == _GLIDING:
                rebooted = True
                print('REBOOT: a real panic mid-glide (the console); the sim flies on')
                _panic(args.serial)
                whoami = board.ask('whoami')[1]
                gate = board.ask('inspect checkpoint')[1].get('gate')
                health = board.ask('health')[1]
                restored = health.get('stage') in ('gliding', 'landing') and bool(health.get('armed'))
                print('WARM GATE:', restored, gate)
                print('REBOOTED', whoami.get('session'), 'boot', whoami.get('boot_id'))
                continue
            if stage >= _DONE:
                print('DONE')
                outcome = 0
                break
            if now - started > _TIMEOUT_S:
                print('TIMEOUT', stage)
                break
            if stage == _GLIDING and now - last_trace >= 5.0:
                last_trace = now
                body = sim.body
                print('  t=%ds alt=%.0f roll=%.0f pitch=%.0f hdg=%.0f dropgnss=%s answers=%d'
                      % (now - started, body.alt, body.roll, body.pitch, body.heading, sim.drop_gnss, sim.answers))
            time.sleep(0.2)
        time.sleep(1.2)  # the recorder's tail
        sim.running = False
        wall = time.monotonic() - (sim.wall_start or started)
        print('CLOCK sim=%.2f wall=%.2f lag=%.2f frames=%d answers=%d'
              % (sim.sim_time, wall, wall - sim.sim_time, sim.seq, sim.answers))
        print('FINS %d of %d %s' % (sim.with_fins, sim.answers, ' '.join(
            '%s=%d..%d' % (name, low, high) for name, (low, high) in zip(('left', 'right', 'yaw'), sim.fin_range))))
        # the physics' score, as the SITL prints it: realtime, the sim's clock runs from ignition and stops at DONE
        miss, inside = landing(sim.body.position(), scenario['zone'])
        print('LANDED miss=%.1f inside=%s aloft=%.1f apogee=%.0f' % (miss, inside, sim.sim_time, sim.apogee))
        if sim.stack is not None:
            burn = sim.burn
            print('BOOST path_min=%.1f tilt_max=%.1f looped=%s burnout=%.1f' % (
                burn['path_min'], burn['tilt_max'], burn['looped'],
                burn['burnout_ms'] if burn['burnout_ms'] is not None else -1.0))
        # the control tick's figures over the flight (its counters live until the restore's reboot below): rate,
        # overruns, the largest lateness and work -- how fast the board reacts; and the card's: the video writer's,
        # the ring_saver's and the free space (the partition A/B, avionics-port.md "SD and flash file layout")
        for label, line in (('CONTROL', 'control'), ('VIDEO', 'video stats'), ('RING', 'ring')):
            try:
                print('%s %s' % (label, board.raw(line)))
            except (transports.NoAnswer, OSError) as error:
                print('%s none (%s)' % (label, error))
        print('RUN_END')
    finally:
        if not args.keep_config:
            if sim is not None:
                sim.running = False
            time.sleep(_HELD_S)
            for _ in range(_SETTING_TRIES):
                board.ask('disarm')
                board.ask('stage setting')  # set-config is SETTING-only: back from DONE, or from a timeout's stage
                if board.ask('health')[1].get('stage') == 'setting':
                    break
                time.sleep(_HELD_S)
            # `df` measures the card live, so the board answers it in SETTING only: asked once the run is back there
            try:
                print('DF %s' % board.raw('df'))
            except (transports.NoAnswer, OSError) as error:
                print('DF none (%s)' % error)
            board.ask(cc.build('set-config', ['board', json.dumps(saved)]))
            board.ask(cc.build('set-config', ['launch', json.dumps(launch)]))
            board.reboot()
    return outcome


if __name__ == '__main__':
    sys.exit(main())
