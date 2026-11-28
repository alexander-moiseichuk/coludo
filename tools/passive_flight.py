#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

A glider without control, flown on the host (TMS-8A and TMS-8B: no servos, no flight law): the physics the SITL flies
(src/glider/sim_model.py, with tools/hitl_host.py's airframes) and no board. sim_model's vertical boost on the motor,
the separation where the SITL separates a board's flight (its stage machine sees the apogee in the baro about 1.3 s
after it), then the glide with every fin at neutral: no steering, no endgame, the separation's heading held.

sim_model's glide trims itself (its pitch relaxes to -6 deg, its airspeed to the airframe's trim, its roll to level),
so this is the glide of a glider that trims upright at its polar's best L/D and flies straight: the longest an
uncontrolled glide can last, not what an airframe trimmed nose-down does (TMS-8A at its neutral fins, TMS-8B without
its tip fins: models/TMS-8), which dives.

  python3 tools/passive_flight.py --airframe tms8v2 --glider-g 181 --booster-g 234 --boost-cda 0.0030
        [--motor F15] [--wind 3] [--wind-dir 210] [--heading 30] [--record <dir>]

--wind-dir is the direction the wind blows toward, as hitl_host.py takes it (210: from 30 deg, against the
separation's heading). Prints `LANDED miss=<m> inside=<bool> aloft=<s> apogee=<m>` as the SITL does (the zone is
sim_model.HPRC's), aloft from the ignition to the touchdown (the SITL's runs to DONE, about 2 s later), and `GLIDE
separation=<s> height=<m> glide=<s> track=<m> landed=<m>`: the separation's time from the ignition and height, the
glide's seconds and its ground track, the touchdown's distance from the pad. --record writes the flight as a Rust
cut (<dir>/flight/: the streams the SITL's --record writes, the physics' phases under the stage names, no fin
stream), so tools/flight_svg.py and tools/flight_report.py draw it as a SITL flight.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hitl_host  # noqa: E402 -- its HOST_AIRFRAMES register into sim_model.AIRFRAMES on import
import sim_model  # noqa: E402 -- src/glider, on the path hitl_host set

_STEP_S: float = 0.02  # the physics' step, the SITL's (hitl_host --sim-hz 50)
_PAD_S: float = 2.0  # the SITL's pad before the ignition: a record keeps its clock
# the SITL's separation after the apogee: TMS-8C's board saw it 1.2-1.5 s late (5 seeded calm flights, 2026-11-27)
_SEPARATION_LAG_S: float = 1.3
_TIMEOUT_S: float = 900.0  # from the ignition: a glide that never comes down
_PATH_S: float = 0.5  # the path's sampling, for the comparison's figures
_STREAMS: dict = {'sequencer': ('stage',), 'baro_icp10111': ('elevation',), 'imu_lsm6dso32': ('ax', 'ay', 'az'),
                  'airspeed_sdp810': ('airspeed_cms',), 'gnss': ('lat', 'lon')}


def _sample(rows: dict, clock: float, body: sim_model.Body) -> None:
    """One step's rows at the record's clock, as hitl_host's record() writes the frames' (here without noise)."""
    rows['baro_icp10111'].append((clock, body.alt))
    accel = (0.0, 0.0, body.accel_g)  # the boost's |a| on the z axis (hitl_host's --boost-axis z)
    if body.gliding:
        pitch = math.radians(body.pitch)
        accel = (math.sin(pitch), 0.0, body.accel_g * math.cos(pitch))
    rows['imu_lsm6dso32'].append((clock, *accel))
    airspeed = min(math.hypot(body.speed, body.vu), hitl_host._PITOT_RAIL_MS)
    rows['airspeed_sdp810'].append((clock, airspeed * 100.0))
    rows['gnss'].append((clock, *body.position()))


def fly(airframe: str, glider_g: float, booster_g: float, boost_cda: float | None, motor: str, wind: float,
        wind_toward: float, heading: float, record: bool = False) -> dict:
    """
    One flight without control: the boost straight up, the separation _SEPARATION_LAG_S past the apogee, the glide at
    neutral fins along `heading` to the touchdown.

    Args:
        airframe - the physics' airframe (sim_model.AIRFRAMES with hitl_host's).
        glider_g, booster_g - the glider, and the booster with its motor, grams.
        boost_cda - the stack's boost CdA, m^2; None: the airframe's.
        motor - sim_model.MOTORS' name.
        wind - m/s; wind_toward - the direction it blows toward, degrees.
        heading - the glide's heading from the separation, degrees.
        record - keep every step's rows for write_record().

    Returns:
        A dict: apogee (m), separation (s from the ignition), height (m, at the separation), touchdown (s from the
        ignition), east and north (the touchdown, m from the pad), miss (m from the zone's centre), inside (the
        zone), track (the glide's metres over the ground), path ((s from the ignition, east, north, height) every
        _PATH_S), and rows (stream -> rows) when `record`.
    """
    scenario = sim_model.HPRC
    body = sim_model.Body((booster_g + glider_g) / 1000.0, tuple(scenario['launch']), scenario['elevation_m'], heading,
                          glide_mass=glider_g / 1000.0, airframe=airframe)
    body.trim_speed, body.stall_1g = hitl_host.airframe_speeds(airframe, glider_g / 1000.0)
    body.trim_sink = body.trim_speed / sim_model.AIRFRAMES[airframe]['air_quality']
    body.wind_e = wind * math.sin(math.radians(wind_toward))
    body.wind_n = wind * math.cos(math.radians(wind_toward))
    if boost_cda is not None:
        body.boost_cda = boost_cda
    thrust, burn_s = sim_model.MOTORS[motor]
    rows = {stream: [] for stream in _STREAMS}
    rows['sequencer'].append((0.0, 'setting'))
    if record:
        for step in range(1, round(_PAD_S / _STEP_S) + 1):  # the pad, at rest
            _sample(rows, step * _STEP_S, body)
    rows['sequencer'].append((_PAD_S, 'boosting'))
    seconds, apogee, apogee_at, separation, height, track = 0.0, 0.0, None, None, 0.0, 0.0
    path = [(0.0, 0.0, 0.0, 0.0)]
    while seconds < _TIMEOUT_S:
        if separation is None:
            body.boost_step(_STEP_S, thrust if seconds < burn_s else 0.0)
        else:
            east, north = body.pe, body.pn
            body.glide_step(_STEP_S, 0.0, 0.0, 0.0)
            track += math.hypot(body.pe - east, body.pn - north)
        seconds += _STEP_S
        apogee = max(apogee, body.alt)
        if apogee_at is None and seconds > burn_s and body.vu <= 0.0:
            apogee_at = seconds
        if separation is None and apogee_at is not None and seconds >= apogee_at + _SEPARATION_LAG_S:
            body.begin_glide()  # the booster sheds: the glider's mass, its trim speed, the heading
            separation, height = seconds, body.alt
            rows['sequencer'].append((_PAD_S + seconds, 'gliding'))
        if record:
            _sample(rows, _PAD_S + seconds, body)
        if round(seconds / _STEP_S) % round(_PATH_S / _STEP_S) == 0:
            path.append((seconds, body.pe, body.pn, body.alt))
        if separation is not None and body.alt <= 0.0:
            break
    rows['sequencer'].append((_PAD_S + seconds, 'done'))
    path.append((seconds, body.pe, body.pn, body.alt))
    miss, inside = hitl_host.landing(body.position(), scenario['zone'])
    return {'apogee': apogee, 'separation': separation if separation is not None else -1.0, 'height': height,
            'touchdown': seconds, 'east': body.pe, 'north': body.pn, 'miss': miss, 'inside': inside, 'track': track,
            'path': path, 'rows': rows if record else None}


def write_record(flight: dict, folder: str) -> None:
    """The flight's rows as a Rust cut's streams (`<folder>/flight/<stream>.csv`, t_s first, ';'), as the SITL's."""
    os.makedirs(os.path.join(folder, 'flight'), exist_ok=True)
    for stream, header in _STREAMS.items():
        with open(os.path.join(folder, 'flight', stream + '.csv'), 'w') as handle:
            handle.write(';'.join(('t_s',) + header) + '\n')
            for clock, *cells in flight['rows'][stream]:
                handle.write(';'.join(['%.3f' % clock] + [str(cell) for cell in cells]) + '\n')


def main() -> int:
    """One flight: its LANDED and GLIDE lines, and the record with --record."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('--airframe', required=True, choices=sorted(sim_model.AIRFRAMES))
    parser.add_argument('--glider-g', type=float, required=True)
    parser.add_argument('--booster-g', type=float, required=True, help='the booster with its motor, grams')
    parser.add_argument('--boost-cda', type=float, help="the stack's boost CdA, m^2 (default: the airframe's)")
    parser.add_argument('--motor', default='F15', choices=sorted(sim_model.MOTORS))
    parser.add_argument('--wind', type=float, default=0.0)
    parser.add_argument('--wind-dir', type=float, default=210.0, help='the direction it blows toward, degrees')
    parser.add_argument('--heading', type=float, default=sim_model.HPRC['heading_deg'],
                        help="the glide's heading from the separation (default sim_model.HPRC's)")
    parser.add_argument('--record', help='write the flight here as a Rust cut (<dir>/flight/)')
    args = parser.parse_args()
    flight = fly(args.airframe, args.glider_g, args.booster_g, args.boost_cda, args.motor, args.wind, args.wind_dir,
                 args.heading, record=args.record is not None)
    print('LANDED miss=%.1f inside=%s aloft=%.1f apogee=%.0f' % (flight['miss'], flight['inside'], flight['touchdown'],
                                                                  flight['apogee']))
    print('GLIDE separation=%.2f height=%.1f glide=%.1f track=%.0f landed=%.0f' % (
        flight['separation'], flight['height'], flight['touchdown'] - flight['separation'], flight['track'],
        math.hypot(flight['east'], flight['north'])))
    if args.record:
        write_record(flight, args.record)
    return 0


if __name__ == '__main__':
    sys.exit(main())
