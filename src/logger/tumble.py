"""
Measure a boost that ended in the ground: the stack turned over off the rail and flew into the ground under thrust,
as TMS-8A did on 2026-12-05. flight.py measures a flight by its ejection and its descent, and this one had neither in
the air; this reads the same flight CSV (flight.py writes it before it measures) with flight.py's strapdown, from
ignition to the impact:

    python3 src/logger/flight.py launches/20261205/TMS-8A/logger/*.bin -o launches/20261205/TMS-8A/flight.csv \\
        --before 5 --after 2
    python3 src/logger/tumble.py launches/20261205/TMS-8A/flight.csv
    ~/.local/share/pipx/venvs/plotly/bin/python src/logger/tumble.py launches/20261205/TMS-8A/flight.csv \\
        -o launches/20261205/TMS-8A/plots

It prints the rail exit, where the nose passed 10, 30 and 90 degrees from vertical, each time it went below
horizontal, the turn rates, the top, the impact and the shocks after it, and the track every 0.1 s. With -o (plotly
and kaleido, as flight_plots.py) it draws them into tumble.svg and tumble.html.

A recorder's flight (plan B's streams on the Luckfox, as TMS-8B's on 2026-12-05) is read from the flight/ folder
tools/recorder_flight.py cuts, one Sample per IMU row with the barometer's last reading held on it:

    python3 src/logger/tumble.py launches/20261205/TMS-8B/flight [--imu imu_bmi323]

Plan B logs its IMUs at ~85 Hz, a tenth of the nose logger's rate. TMS-8A's record thinned to 80-89 Hz gives the
same flight: the rail exit within 1 ms and 0.3 m/s, the nose horizontal within 10 ms, the top within 0.4 m.

The thrust axis is the specific force's mean direction on the rail (0.1-0.3 s), where the motor dominates and nothing
turns yet. The logger rides ahead of the stack's centre of mass, so in a fast turn its accelerometer also reads the
turn's centripetal pull: the axial specific force is no measure of the thrust then, and no burnout is given. The
strapdown stops at the impact, where the gyro rails.
"""

import argparse
import csv
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode  # noqa: E402 -- the height from the pressure, as flight.cut() takes it
import flight  # noqa: E402 -- the CSV, the pad window, the strapdown and the rest test, never restated here

_RAIL_S: tuple = (0.1, 0.3)         # the thrust axis: the specific force's mean direction while the rail guides it
_AIRBORNE_S: float = 0.5            # the impact is looked for from here on
_IMPACT_G: float = 15.0             # the impact: TMS-8A's turns peaked at 10.9 g, its impact at 24.6 g
_GROUND_G: float = 3.0              # a shock from the impact on: the impact, a bounce, the ejection charge
_SHOCK_GAP_S: float = 0.5           # shocks nearer each other than this are one
_PRESSURE_S: float = 0.1            # a shock's pressure step: the highest reading this long after its start ...
_BEFORE_S: float = 0.5              # ... against the median of this long before it
_NOSE_DEG: tuple = (10.0, 30.0, 90.0)
_TRAVEL_M: tuple = (1.0, 1.5, 2.0)  # the rail is 1.5 m
_TABLE_S: float = 0.1               # the printed track's step
_PLOT_FROM_S: float = -0.2
_PLOT_PAST_S: float = 0.4           # the plot runs this far past the last shock
_WIDTH: int = 1100
_ROW_PX: int = 230
_LABEL_PX: int = 14                 # the marks' labels stand above the first row's title, neighbours staggered
_COLOURS: dict = {'baro': '#1f77b4', 'inertial': '#d62728', 'x': '#1f77b4', 'y': '#ff7f0e', 'z': '#2ca02c',
                  'vertical': '#8c564b', 'horizontal': '#9467bd', 'speed': '#000000', 'nose': '#000000',
                  'mark': '#7f7f7f'}


def recorder(folder: str, imu: str, baro: str) -> list:
    """
    A recorder's flight (tools/recorder_flight.py's flight/ folder) as flight.Samples: one per row of the `imu`
    stream, its gyro from plan B's centi-deg/s to deg/s, the `baro` stream's last reading held on each, the height
    against the mean pad pressure as flight.cut() takes it.
    """
    def rows(stream: str) -> list:
        with open(os.path.join(folder, stream + '.csv'), newline='') as handle:
            return list(csv.DictReader(handle, delimiter=';'))

    readings = [(float(row['t_s']), float(row['pressure']), float(row['temperature'])) for row in rows(baro)]
    pad = [(pascal, celsius) for t, pascal, celsius in readings if flight._PAD_S[0] <= t <= flight._PAD_S[1]]
    if not pad:
        raise ValueError('no %s reading on the pad %.1f..%.1f s before ignition' % ((baro,) + flight._PAD_S))
    reference = statistics.mean(pascal for pascal, _celsius in pad)
    reference_celsius = statistics.mean(celsius for _pascal, celsius in pad)
    samples, reading, held = [], 0, (None, None, None)
    for row in rows(imu):
        t = float(row['t_s'])
        while reading < len(readings) and readings[reading][0] <= t:
            _t, pascal, celsius = readings[reading]
            held = (pascal, celsius, decode.altitude(pascal, reference, celsius, reference_celsius))
            reading += 1
        samples.append(flight.Sample(t, tuple(float(row[key]) for key in ('ax', 'ay', 'az')),
                                     tuple(float(row[key]) / 100.0 for key in ('gx', 'gy', 'gz')),
                                     *held, 0, int(row['uptime_us']) // 1000))
    return samples


def measure(samples: list) -> dict:
    """Every number and series the summary and the plot use, from ignition to the impact and the rest after it."""
    zero = next(index for index, sample in enumerate(samples) if sample.t >= 0.0)
    pad = [sample for sample in samples if flight._PAD_S[0] <= sample.t <= flight._PAD_S[1]]
    gravity = [statistics.mean(sample.accel[axis] for sample in pad if sample.accel) for axis in range(3)]
    up = [component / flight._magnitude(gravity) for component in gravity]
    bias = [statistics.mean(sample.gyro[axis] for sample in pad if sample.gyro) for axis in range(3)]
    rail = [sample.accel for sample in samples if _RAIL_S[0] <= sample.t <= _RAIL_S[1] and sample.accel]
    mean = [statistics.mean(accel[axis] for accel in rail) for axis in range(3)]
    thrust_axis = [component / flight._magnitude(mean) for component in mean]
    impact = next((index for index in range(zero, len(samples)) if samples[index].t >= _AIRBORNE_S
                   and samples[index].accel and flight._magnitude(samples[index].accel) >= _IMPACT_G), None)
    if impact is None:
        raise ValueError('no impact: |a| never reached %.0f g from %.1f s on' % (_IMPACT_G, _AIRBORNE_S))
    track = flight._strapdown(samples, zero, impact, up, bias, thrust_axis)

    nose = {}
    for degrees in _NOSE_DEG:
        nose[degrees] = next((row for row in track if row[7] >= degrees), None)
    below = [row for before, row in zip(track, track[1:]) if before[7] < 90.0 <= row[7]]
    rates = [(flight._magnitude([w - b for w, b in zip(sample.gyro, bias)]), sample.t)
             for sample in samples[zero:impact] if sample.gyro]
    turning = [rate for rate, t in rates if nose[90.0] and t >= nose[90.0][0]]
    filtered = flight._median_filter([sample.height for sample in samples],
                                     flight._samples_in(samples, flight._MEDIAN_S))
    baro_top = max((filtered[index], samples[index].t) for index in range(zero, impact)
                   if filtered[index] is not None)

    groups = []
    for index in range(impact, len(samples)):
        accel = samples[index].accel
        if accel is None or flight._magnitude(accel) < _GROUND_G:
            continue
        if groups and samples[index].t - samples[groups[-1][-1]].t < _SHOCK_GAP_S:
            groups[-1].append(index)
        else:
            groups.append([index])
    shocks = []
    for group in groups:
        start = samples[group[0]].t
        before = [sample.pascal for sample in samples
                  if start - _BEFORE_S <= sample.t < start and sample.pascal is not None]
        after = [sample.pascal for sample in samples
                 if start <= sample.t <= start + _PRESSURE_S and sample.pascal is not None]
        step = max(after) - statistics.median(before) if before and after else None
        shocks.append((start, max(flight._magnitude(samples[index].accel) for index in group), step))

    return {
        'samples': samples, 'track': track, 'bias': bias, 'filtered': filtered,
        'pad': {'zenith': track[0][7], 'pascal': statistics.mean(s.pascal for s in pad if s.pascal is not None),
                'celsius': statistics.mean(s.celsius for s in pad if s.celsius is not None)},
        'rail': {metres: flight._at_travel(track, metres) for metres in _TRAVEL_M},
        'nose': nose, 'below': below,
        'peak_rate': max(rates), 'mean_rate': statistics.mean(turning) if turning else None,
        'top': {'inertial': max((row[1], row[0]) for row in track), 'baro': baro_top},
        'fastest': max(track, key=lambda row: row[4]),
        'impact': (samples[impact].t, flight._magnitude(samples[impact].accel), track[-1]),
        'shocks': shocks,
        'rest': samples[flight._rest(samples, impact)].t,
    }


def summary(measured: dict) -> str:
    """The boost's numbers and its track as text."""
    pad = measured['pad']
    lines = ['pad       the thrust axis %.1f deg from vertical; %.1f Pa, %.1f C' % (
        pad['zenith'], pad['pascal'], pad['celsius'])]
    lines.append('rail      ' + '; '.join('%.1f m of travel at %.2f s, %.1f m/s' % (metres, row[0], row[4])
                                         for metres, row in measured['rail'].items() if row))
    for degrees, row in measured['nose'].items():
        if row:
            lines.append('nose      %3.0f deg from vertical at %.2f s, %.1f m up, %.1f m/s' % (
                degrees, row[0], row[1], row[4]))
    lines.append('below     horizontal %d times: at %s s' % (
        len(measured['below']), ', '.join('%.2f' % row[0] for row in measured['below'])))
    rate, t = measured['peak_rate']
    lines.append('turn      peak %.0f dps at %.2f s%s' % (rate, t, '' if measured['mean_rate'] is None else
                                                          '; mean %.0f dps from horizontal to the impact' %
                                                          measured['mean_rate']))
    inertial, baro = measured['top']['inertial'], measured['top']['baro']
    lines.append('top       inertial %.1f m at %.2f s; baro %.1f m at %.2f s' % (*inertial, *baro))
    fast = measured['fastest']
    lines.append('fastest   %.1f m/s at %.2f s' % (fast[4], fast[0]))
    t, shock, last = measured['impact']
    lines.append('impact    %.2f s, %.1f g: %.1f m/s, %.1f m from the pad, the nose %.0f deg from vertical' % (
        t, shock, last[4], last[5], last[7]))
    lines.append('shocks    ' + '; '.join('%.2f s %.1f g%s' % (start, peak, '' if step is None else
                                                                ' (%+.0f Pa)' % step)
                                         for start, peak, step in measured['shocks']))
    lines.append('rest      from %.2f s' % measured['rest'])
    lines.append('')
    lines.append('   t s  height m  up m/s  across m/s  speed m/s  from pad m  nose deg')
    step = 0.0
    for row in measured['track']:
        if row[0] >= step - 1e-9:
            lines.append('%6.2f %9.1f %7.1f %11.1f %10.1f %11.1f %9.0f' % (
                row[0], row[1], row[2], row[3], row[4], row[5], row[7]))
            step += _TABLE_S
    return '\n'.join(lines)


def plot(measured: dict, directory: str) -> None:
    """tumble.svg and tumble.html: the nose's angle, the height, the speed and the turn rates against time."""
    try:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots
    except ImportError:
        sys.exit('the plot needs plotly and kaleido: see flight_plots.py')
    samples, track, bias = measured['samples'], measured['track'], measured['bias']
    end = max([measured['impact'][0]] + [start for start, _peak, _step in measured['shocks']]) + _PLOT_PAST_S
    shown = [index for index, sample in enumerate(samples) if _PLOT_FROM_S <= sample.t <= end]
    titles = ('the nose from vertical, deg', 'height, m', 'speed, m/s', 'turn rate, dps')
    fig = make_subplots(rows=len(titles), cols=1, shared_xaxes=True, vertical_spacing=0.05, subplot_titles=titles)
    times = [row[0] for row in track]

    def line(x: list, y: list, name: str, row: int) -> None:
        fig.add_trace(go.Scatter(x=x, y=y, name=name, mode='lines', line={'width': 1.3, 'color': _COLOURS[name]},
                                 legendgroup=str(row)), row=row, col=1)

    line(times, [row[7] for row in track], 'nose', 1)
    line(times, [row[1] for row in track], 'inertial', 2)
    line([samples[index].t for index in shown], [measured['filtered'][index] for index in shown], 'baro', 2)
    line(times, [row[4] for row in track], 'speed', 3)
    line(times, [row[2] for row in track], 'vertical', 3)
    line(times, [row[3] for row in track], 'horizontal', 3)
    for axis, name in enumerate('xyz'):
        line([samples[index].t for index in shown], [None if samples[index].gyro is None else
                                                     samples[index].gyro[axis] - bias[axis] for index in shown],
             name, 4)
    fig.add_hline(y=90.0, line={'dash': 'dot', 'color': _COLOURS['mark'], 'width': 1}, row=1, col=1)
    marks = [(measured['rail'][1.5][0], 'off the rail'), (measured['nose'][90.0][0], 'horizontal'),
             (measured['impact'][0], 'impact')]
    marks += [(start, '%.0f g' % peak) for start, peak, _step in measured['shocks'][1:]]
    for order, (t, label) in enumerate(marks):
        fig.add_vline(x=t, line={'dash': 'dash', 'color': _COLOURS['mark'], 'width': 1})
        fig.add_annotation(x=t, y=1.0, yref='paper', text=label, showarrow=False, yanchor='bottom',
                           yshift=_LABEL_PX * (2 + order % 2), font={'size': 11, 'color': '#555555'})
    fig.update_xaxes(range=[_PLOT_FROM_S, end])
    fig.update_xaxes(title_text='s from ignition', row=len(titles), col=1)
    fig.update_yaxes(range=[0.0, 180.0], tickvals=[0, 45, 90, 135, 180], row=1, col=1)
    fig.update_layout(template='plotly_white', width=_WIDTH, height=_ROW_PX * len(titles) + 130,
                      margin={'t': 110}, legend={'orientation': 'h', 'y': -0.06})
    os.makedirs(directory, exist_ok=True)
    fig.write_image(os.path.join(directory, 'tumble.svg'))
    fig.write_html(os.path.join(directory, 'tumble.html'), include_plotlyjs='cdn')
    print('wrote', os.path.join(directory, 'tumble.svg'), 'and tumble.html')


def main() -> None:
    """Command line: measure, print, and with -o plot."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('source', help="the flight CSV flight.py wrote, or the flight/ folder recorder_flight.py cut")
    parser.add_argument('--imu', default='imu_lsm6dso32', help='a recorder folder: the IMU stream it measures')
    parser.add_argument('--baro', default='baro_bmp581', help='a recorder folder: the barometer stream')
    parser.add_argument('-o', '--out', help='directory for tumble.svg and tumble.html')
    args = parser.parse_args()
    samples = recorder(args.source, args.imu, args.baro) if os.path.isdir(args.source) else \
        flight.read_csv(args.source)
    measured = measure(samples)
    print(summary(measured))
    if args.out:
        plot(measured, args.out)


if __name__ == '__main__':
    main()
