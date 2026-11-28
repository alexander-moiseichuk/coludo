#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

Instances against each other in the glide: how long each stays up, how far it flies, how close to the zone it lands.
Every instance flies sim_model.HPRC's scenario (its pad, its zone, the glide's heading from the separation) on the
motor at every wind, its boost straight up (sim_model's vertical climb): with a board's flight law (`sitl`:
tools/hitl_host.py --sitl, its run r seeding the sensors' noise), or with no control at all (`passive`:
tools/passive_flight.py at every heading of --headings, since an uncontrolled glider lands wherever its heading at the
separation takes it; sim_model's glide trims it upright).

  ~/.local/share/pipx/venvs/plotly/bin/python tools/glide_compare.py -o <dir> --config <board config JSON>
        --instance 8C=sitl,tms8v2,249,235 --instance 8A=passive,tms8v2_8a,181,234
        [--winds 0 1.5 3 4.5] [--runs 5] [--headings 30 75 ...] [--motor F15] [--wind-dir 210] [--noise 0.1]

An instance is NAME=MODE,AIRFRAME,GLIDER_G,BOOSTER_G[,BOOST_CDA]: the booster weighed with its motor, the boost's CdA
in m^2 (the airframe's when left out). --wind-dir is where the wind blows toward, as hitl_host.py takes it.

Writes <dir>/runs.csv (a row per flight) and summary.csv (per instance and wind: the median, lowest and highest over
its runs or headings), ';'. Each flight's record goes under <dir>/flights/<name>/w<wind>_r<run> (a passive instance's
at the scenario's heading alone). The figures (plotly; the SVGs need kaleido): compare.html/.svg (per wind: the time
from the ignition to the touchdown, the glide's ground track, the touchdown's miss from the zone's centre, the
apogee), tracks.html/.svg (the ground tracks over the pad and the zone, calm and at the strongest wind),
profiles.html/.svg (the height against the time); per instance tools/flight_svg.py's report of each wind
(<name>_report_w<wind>.svg), its overlay of the winds (<name>_compare_wind.svg), and tools/flight_report.py's of the
calm flight (<name>_report_w0.html).
"""
import argparse
import csv
import math
import os
import re
import statistics
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hitl_host  # noqa: E402 -- landing(), and the host airframes registered into sim_model.AIRFRAMES
import passive_flight  # noqa: E402
import sim_model  # noqa: E402 -- src/glider, on the path hitl_host set

_ROOT: str = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# the release build, or SITL=<path> (tools/sitl_matrix.py's)
_SITL: str = os.environ.get('SITL', os.path.join(_ROOT, 'src', 'avionics', 'target', 'release', 'sitl'))
_PAD_S: float = 2.0  # the records' clock: the SITL's pad before the ignition (tools/passive_flight.py keeps it)
_TOUCHDOWN_M: float = 0.05  # a SITL record's touchdown: its baro at the ground reads 0 +- ~0.005 m at noise 0.1
_TRACK_S: float = 1.0  # a SITL glide's ground track summed over fixes this far apart, its GNSS noise (+-1 m) left out
# a SITL touchdown is placed at the median fix within this of it: the GNSS noise out. Not the LANDED line's miss, which
# hitl_host scores at DONE, 1.7-2.4 s later, while sim_model slides the grounded body with the wind
_SCORE_S: float = 0.2
_PLOT_S: float = 0.5  # the figures' sampling of a flight
_LANDED: re.Pattern = re.compile(r'^LANDED miss=([\d.]+) inside=(True|False) aloft=([\d.]+) apogee=(\d+)$', re.M)
_COLUMNS: tuple = ('instance', 'mode', 'airframe', 'glider_g', 'booster_g', 'boost_cda', 'wind_ms', 'run',
                   'heading_deg', 'apogee_m', 'separation_s', 'separation_m', 'touchdown_s', 'glide_s', 'track_m',
                   'landed_m', 'miss_m', 'inside')
_SUMMARISED: tuple = ('touchdown_s', 'glide_s', 'track_m', 'landed_m', 'miss_m')
_COLOURS: tuple = ('#1f77b4', '#d62728', '#2ca02c', '#9467bd', '#ff7f0e')
_MODES: dict = {'sitl': 'its flight law (SITL)', 'passive': 'no control, if it trims upright'}


def instance(text: str) -> dict:
    """NAME=MODE,AIRFRAME,GLIDER_G,BOOSTER_G[,BOOST_CDA] as a dict (argparse's type for --instance)."""
    name, _, spec = text.partition('=')
    fields = spec.split(',')
    if not name or len(fields) not in (4, 5) or fields[0] not in _MODES or fields[1] not in sim_model.AIRFRAMES:
        raise argparse.ArgumentTypeError('NAME=sitl|passive,AIRFRAME,GLIDER_G,BOOSTER_G[,BOOST_CDA], not %r' % text)
    return {'name': name, 'mode': fields[0], 'airframe': fields[1], 'glider_g': float(fields[2]),
            'booster_g': float(fields[3]), 'boost_cda': float(fields[4]) if len(fields) == 5 else None}


def _metres(latitude: float, longitude: float) -> tuple:
    """A position as (east, north) metres from the scenario's pad."""
    pad_latitude, pad_longitude = sim_model.HPRC['launch']
    east = (longitude - pad_longitude) * sim_model.commons.M_PER_DEG * math.cos(math.radians(pad_latitude))
    return east, (latitude - pad_latitude) * sim_model.commons.M_PER_DEG


def _stream(folder: str, name: str) -> list:
    """A record's stream as rows: the clock (s) and its cells (floats, or the stage's name)."""
    with open(os.path.join(folder, 'flight', name + '.csv'), newline='') as handle:
        rows = list(csv.reader(handle, delimiter=';'))[1:]
    return [[float(row[0])] + [cell if name == 'sequencer' else float(cell) for cell in row[1:]] for row in rows]


def _row(spec: dict, wind: float, run: int, heading: float) -> dict:
    """A flight's row with the instance's columns filled in (the flight's own come after)."""
    return {'instance': spec['name'], 'mode': spec['mode'], 'airframe': spec['airframe'],
            'glider_g': spec['glider_g'], 'booster_g': spec['booster_g'],
            'boost_cda': '-' if spec['boost_cda'] is None else spec['boost_cda'], 'wind_ms': wind, 'run': run,
            'heading_deg': heading}


def fly_sitl(spec: dict, args: argparse.Namespace, wind: float, run: int, folder: str) -> dict:
    """
    One SITL flight of a `sitl` instance, recorded into `folder`: its row (_COLUMNS) with its path ((s from the
    ignition, east m, north m, height m) every _PLOT_S) under 'path'.

    Raises:
        RuntimeError - the flight printed no LANDED line, or its record holds no glide down to the ground.
    """
    command = [sys.executable, os.path.join(_ROOT, 'tools', 'hitl_host.py'), '--sitl', _SITL, '--config',
               args.config, '--airframe', spec['airframe'], '--motor', args.motor,
               '--glider-g', str(round(spec['glider_g'])), '--booster-g', str(round(spec['booster_g'])),
               '--noise', str(args.noise), '--wind', str(wind), '--wind-dir', str(args.wind_dir), '--seed', str(run),
               '--record', folder]
    if spec['boost_cda'] is not None:
        command += ['--boost-cda', str(spec['boost_cda'])]
    os.makedirs(folder, exist_ok=True)
    out = subprocess.run(command, capture_output=True, text=True, timeout=600).stdout
    with open(os.path.join(folder, 'host.log'), 'w') as handle:
        handle.write(out)
    landed = _LANDED.search(out)
    if landed is None:
        raise RuntimeError('no LANDED line: %s' % os.path.join(folder, 'host.log'))
    stages = {stage: clock for clock, stage in _stream(folder, 'sequencer')}
    heights = _stream(folder, 'baro_icp10111')
    raw = _stream(folder, 'gnss')
    fixes = [(clock, *_metres(latitude, longitude)) for clock, latitude, longitude in raw]
    gliding = stages.get('gliding')
    ground = next((clock for clock, height in heights if gliding is not None and clock > gliding
                   and height <= _TOUCHDOWN_M), None)
    if ground is None:
        raise RuntimeError('no glide down to the ground in %s' % folder)
    separation_m = next(height for clock, height in heights if clock >= gliding)
    track, last = 0.0, None
    for clock, east, north in fixes:
        if gliding <= clock <= ground and (last is None or clock - last[0] >= _TRACK_S - 1e-6):
            track += 0.0 if last is None else math.hypot(east - last[1], north - last[2])
            last = (clock, east, north)
    near = [(latitude, longitude) for clock, latitude, longitude in raw if abs(clock - ground) <= _SCORE_S]
    touchdown = (statistics.median(fix[0] for fix in near), statistics.median(fix[1] for fix in near))
    miss, inside = hitl_host.landing(touchdown, sim_model.HPRC['zone'])
    east, north = _metres(*touchdown)
    def sampled(clock: float) -> bool:
        return abs(clock / _PLOT_S - round(clock / _PLOT_S)) < 1e-6
    by_clock = {round(clock / _PLOT_S): height for clock, height in heights if sampled(clock)}
    path = [(clock - _PAD_S, east, north, by_clock.get(round(clock / _PLOT_S), 0.0)) for clock, east, north in fixes
            if _PAD_S <= clock <= ground and sampled(clock)] + [(ground - _PAD_S, east, north, 0.0)]
    row = _row(spec, wind, run, sim_model.HPRC['heading_deg'])
    row.update({'apogee_m': float(landed.group(4)), 'separation_s': gliding - _PAD_S, 'separation_m': separation_m,
                'touchdown_s': ground - _PAD_S, 'glide_s': ground - gliding, 'track_m': track,
                'landed_m': math.hypot(east, north), 'miss_m': miss, 'inside': inside, 'path': path})
    return row


def fly_passive(spec: dict, args: argparse.Namespace, wind: float, heading: float, folder: str | None) -> dict:
    """One flight of a `passive` instance at `heading`, recorded into `folder` when given: its row, as fly_sitl's."""
    flight = passive_flight.fly(spec['airframe'], spec['glider_g'], spec['booster_g'], spec['boost_cda'], args.motor,
                                wind, args.wind_dir, heading, record=folder is not None)
    if folder is not None:
        passive_flight.write_record(flight, folder)
    row = _row(spec, wind, 0, heading)
    row.update({'apogee_m': flight['apogee'], 'separation_s': flight['separation'], 'separation_m': flight['height'],
                'touchdown_s': flight['touchdown'], 'glide_s': flight['touchdown'] - flight['separation'],
                'track_m': flight['track'], 'landed_m': math.hypot(flight['east'], flight['north']),
                'miss_m': flight['miss'], 'inside': flight['inside'], 'path': flight['path']})
    return row


def summary(rows: list) -> list:
    """Per instance and wind: the flights, the in-zone count, the apogee, and _SUMMARISED's median, low and high."""
    lines = []
    for name, wind in sorted({(row['instance'], row['wind_ms']) for row in rows}, key=lambda key: (key[0], key[1])):
        mine = [row for row in rows if (row['instance'], row['wind_ms']) == (name, wind)]
        line = {'instance': name, 'mode': mine[0]['mode'], 'wind_ms': wind, 'flights': len(mine),
                'in_zone': sum(1 for row in mine if row['inside']),
                'apogee_m': round(statistics.median(row['apogee_m'] for row in mine), 1)}
        for column in _SUMMARISED:
            values = [row[column] for row in mine]
            line.update({column: round(statistics.median(values), 1), column + '_low': round(min(values), 1),
                         column + '_high': round(max(values), 1)})
        lines.append(line)
    return lines


def _write(path: str, rows: list, columns: tuple) -> None:
    """Rows as a ';' CSV, floats to 0.1."""
    with open(path, 'w') as stream:
        stream.write(';'.join(columns) + '\n')
        for row in rows:
            stream.write(';'.join('%.1f' % row[column] if isinstance(row[column], float) and column != 'boost_cda'
                                  else str(row[column]) for column in columns) + '\n')


def _save(figure, out: str, width: int, height: int) -> None:
    """A figure as <out>.html (plotly.js from the CDN) and <out>.svg (kaleido, when it runs)."""
    figure.write_html(out + '.html', include_plotlyjs='cdn')
    try:
        figure.write_image(out + '.svg', width=width, height=height)
    except Exception as error:  # kaleido or its browser missing: the html is the figure
        print('no %s.svg: %s' % (out, error))


def _label(spec: dict) -> str:
    """An instance's legend entry: its name, its mode."""
    return '%s, %s' % (spec['name'], _MODES[spec['mode']])


def figures(specs: list, rows: list, lines: list, winds: list, out: str) -> None:
    """compare, tracks and profiles (the module's notes), into `out`."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    compare = make_subplots(rows=2, cols=2, horizontal_spacing=0.09, vertical_spacing=0.13, subplot_titles=(
        'time from the ignition to the touchdown (s)', "the glide's ground track (m)",
        "the touchdown's miss from the zone's centre (m)", 'apogee (m)'))
    for index, spec in enumerate(specs):
        colour, offset = _COLOURS[index % len(_COLOURS)], (index - (len(specs) - 1) / 2.0) * 0.12
        mine = [line for line in lines if line['instance'] == spec['name']]
        x = [line['wind_ms'] + offset for line in mine]
        for column, row, col in (('touchdown_s', 1, 1), ('track_m', 1, 2), ('miss_m', 2, 1)):
            compare.add_trace(go.Scatter(
                x=x, y=[line[column] for line in mine], mode='lines+markers', name=_label(spec),
                legendgroup=spec['name'], showlegend=(row, col) == (1, 1), marker={'color': colour, 'size': 8},
                line={'color': colour},
                error_y={'type': 'data', 'symmetric': False, 'color': colour,
                         'array': [line[column + '_high'] - line[column] for line in mine],
                         'arrayminus': [line[column] - line[column + '_low'] for line in mine]},
                text=['%d of %d in the zone' % (line['in_zone'], line['flights']) for line in mine],
                hovertemplate='%{y:.0f}, %{text}'), row=row, col=col)
        compare.add_trace(go.Scatter(x=x, y=[line['apogee_m'] for line in mine], mode='lines+markers',
                                     name=_label(spec), legendgroup=spec['name'], showlegend=False,
                                     marker={'color': colour, 'size': 8}, line={'color': colour}), row=2, col=2)
    # a trace, not add_hline: on a log axis an annotation's y reads as a power of ten
    compare.add_trace(go.Scatter(x=[winds[0] - 0.3, winds[-1] + 0.3], y=[20.0, 20.0], mode='lines',
                                 line={'dash': 'dot', 'color': '#888'}, name="the zone's half depth, 20 m (N-S)"),
                      row=2, col=1)
    compare.update_yaxes(type='log', row=2, col=1)
    compare.update_xaxes(title_text='wind (m/s)', tickvals=winds)
    compare.update_layout(title='Instances in the glide: the median over the runs (a board) or the headings (no '
                                'control), the bars from the lowest to the highest', template='plotly_white',
                          legend={'orientation': 'h', 'y': -0.12})
    _save(compare, os.path.join(out, 'compare'), 1150, 850)
    _tracks(specs, rows, winds, out, go, make_subplots)
    # the first wind's flights: the wind moves the glide over the ground, hardly its height against time
    profiles = go.Figure()
    for index, spec in enumerate(specs):
        flight = next(row for row in rows if row['instance'] == spec['name'] and row['wind_ms'] == winds[0]
                      and row['run'] in (0, 1) and row['heading_deg'] == sim_model.HPRC['heading_deg'])
        profiles.add_trace(go.Scatter(x=[point[0] for point in flight['path']],
                                      y=[point[3] for point in flight['path']], mode='lines', name=_label(spec),
                                      line={'color': _COLOURS[index % len(_COLOURS)]}))
    profiles.update_layout(title="Height against time from the ignition, wind %g m/s (a board: run 1; no control: the "
                                 "scenario's heading)" % winds[0], xaxis_title='s', yaxis_title='m above the pad',
                           template='plotly_white')
    _save(profiles, os.path.join(out, 'profiles'), 1150, 550)


def _tracks(specs: list, rows: list, winds: list, out: str, go, make_subplots) -> None:
    """The ground tracks, calm and at the strongest wind, whole and around the zone."""
    shown = [winds[0], winds[-1]]
    tracks = make_subplots(rows=2, cols=2, horizontal_spacing=0.07, vertical_spacing=0.08, subplot_titles=[
        'wind %g m/s%s' % (wind, ', around the zone' if row else '') for row in (0, 1) for wind in shown])
    (top, left), (bottom, right) = sim_model.HPRC['zone']
    west, north_edge = _metres(top, left)
    east_edge, south = _metres(bottom, right)
    for column, wind in enumerate(shown, start=1):
        for row in (1, 2):
            tracks.add_shape(type='rect', x0=west, x1=east_edge, y0=south, y1=north_edge, row=row, col=column,
                             line={'color': '#2a6'}, fillcolor='rgba(40,170,100,0.15)')
            tracks.add_trace(go.Scatter(x=[0.0], y=[0.0], mode='markers', marker={'color': 'black', 'size': 9},
                                        name='the pad', showlegend=(row, column) == (1, 1), legendgroup='pad'),
                             row=row, col=column)
        for index, spec in enumerate(specs):
            colour = _COLOURS[index % len(_COLOURS)]
            mine = [flight for flight in rows if flight['instance'] == spec['name'] and flight['wind_ms'] == wind]
            for number, flight in enumerate(mine):
                scenario = flight['heading_deg'] == sim_model.HPRC['heading_deg']
                for row in (1, 2):
                    tracks.add_trace(go.Scatter(
                        x=[point[1] for point in flight['path']], y=[point[2] for point in flight['path']],
                        mode='lines', line={'color': colour, 'width': 2 if scenario else 1,
                                            'dash': 'solid' if scenario else 'dot'},
                        name=_label(spec), legendgroup=spec['name'], showlegend=(row, column, number) == (1, 1, 0),
                        hovertemplate='%s, heading %g: %%{x:.0f} E, %%{y:.0f} N' % (spec['name'],
                                                                                   flight['heading_deg'])),
                        row=row, col=column)
                    tracks.add_trace(go.Scatter(x=[flight['path'][-1][1]], y=[flight['path'][-1][2]], mode='markers',
                                                marker={'color': colour, 'size': 7, 'symbol': 'x'}, showlegend=False,
                                                legendgroup=spec['name']), row=row, col=column)
    board = [point for flight in rows if flight['mode'] == 'sitl' for point in flight['path']]
    if board:
        low_east, high_east = min(point[1] for point in board), max(point[1] for point in board)
        low_north, high_north = min(point[2] for point in board), max(point[2] for point in board)
    else:
        low_east, high_east, low_north, high_north = west - 100.0, east_edge + 100.0, south - 100.0, north_edge + 100.0
    for column in (1, 2):
        tracks.update_xaxes(range=[low_east - 30.0, high_east + 30.0], row=2, col=column)
        tracks.update_yaxes(range=[low_north - 30.0, high_north + 30.0], row=2, col=column)
    for row in (1, 2):
        for column in (1, 2):
            axis = '' if (row, column) == (1, 1) else str((row - 1) * 2 + column)
            tracks.update_yaxes(scaleanchor='x' + axis, scaleratio=1.0, row=row, col=column)
    tracks.update_xaxes(title_text='m east of the pad')
    tracks.update_yaxes(title_text='m north of the pad')
    tracks.update_layout(title="Ground tracks: the zone green, a board's runs solid, no control's scenario heading "
                               'solid and its other headings dotted, x the touchdowns', template='plotly_white',
                         legend={'orientation': 'h', 'y': -0.06})
    _save(tracks, os.path.join(out, 'tracks'), 1150, 1150)


def reports(specs: list, winds: list, out: str, motor: str) -> None:
    """Per instance the usual charts of its records: flight_svg's per wind and its overlay, flight_report's calm."""
    svg, report = (os.path.join(_ROOT, 'tools', name) for name in ('flight_svg.py', 'flight_report.py'))
    scenario = ['--pad', '%.6f,%.6f' % tuple(sim_model.HPRC['launch']),
                '--zone', ','.join('%.6f' % value for corner in sim_model.HPRC['zone'] for value in corner)]
    for spec in specs:
        name, mode = spec['name'], _MODES[spec['mode']]
        cuts = [os.path.join(out, 'flights', name, 'w%g_r%d' % (wind, 1 if spec['mode'] == 'sitl' else 0), 'flight')
                for wind in winds]
        for wind, cut in zip(winds, cuts):
            subprocess.run([sys.executable, svg, cut, '-o', os.path.join(out, '%s_report_w%g.svg' % (name, wind)),
                            '--title', '%s, %s: wind %g m/s' % (name, mode, wind)] + scenario,
                           check=True, capture_output=True)
        subprocess.run([sys.executable, svg] + cuts + [
            '--overlay', '-o', os.path.join(out, '%s_compare_wind.svg' % name), '--title', '%s, %s: the winds' % (
                name, mode), '--labels', ','.join('%g m/s' % wind for wind in winds)] + scenario,
            check=True, capture_output=True)
        subprocess.run([sys.executable, report, cuts[0], '-o', os.path.join(out, '%s_report_w%g.html' % (
            name, winds[0])), '--cdn', '--motor', motor], check=True, capture_output=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('-o', '--out', required=True, help='the output directory')
    parser.add_argument('--instance', type=instance, action='append', required=True,
                        help='NAME=sitl|passive,AIRFRAME,GLIDER_G,BOOSTER_G[,BOOST_CDA]')
    parser.add_argument('--config', help="the board config JSON the `sitl` instances fly (a board's saved config)")
    parser.add_argument('--winds', nargs='+', type=float, default=[0.0, 1.5, 3.0, 4.5])
    parser.add_argument('--runs', type=int, default=5, help='seeded runs per wind of a `sitl` instance')
    parser.add_argument('--headings', nargs='+', type=float, default=[30.0 + 45.0 * step for step in range(8)],
                        help="a `passive` instance's headings from the separation (the scenario's, 30, recorded)")
    parser.add_argument('--motor', default='F15', choices=sorted(sim_model.MOTORS))
    parser.add_argument('--wind-dir', type=float, default=210.0, help='where the wind blows toward, degrees')
    parser.add_argument('--noise', type=float, default=0.1, help="a `sitl` flight's sensor noise (the matrix's 0.1)")
    args = parser.parse_args()
    if any(spec['mode'] == 'sitl' for spec in args.instance) and not args.config:
        parser.error('a sitl instance needs --config')
    if sim_model.HPRC['heading_deg'] not in args.headings:
        parser.error("--headings must hold the scenario's, %g" % sim_model.HPRC['heading_deg'])
    os.makedirs(args.out, exist_ok=True)
    rows = []
    for spec in args.instance:
        for wind in args.winds:
            if spec['mode'] == 'sitl':
                rows += [fly_sitl(spec, args, wind, run, os.path.join(args.out, 'flights', spec['name'],
                                                                      'w%g_r%d' % (wind, run)))
                         for run in range(1, args.runs + 1)]
            else:
                rows += [fly_passive(spec, args, wind, heading, os.path.join(
                    args.out, 'flights', spec['name'], 'w%g_r0' % wind)
                    if heading == sim_model.HPRC['heading_deg'] else None) for heading in args.headings]
        print('flown %s: %d flights' % (spec['name'], sum(1 for row in rows if row['instance'] == spec['name'])),
              flush=True)
    _write(os.path.join(args.out, 'runs.csv'), rows, _COLUMNS)
    lines = summary(rows)
    _write(os.path.join(args.out, 'summary.csv'), lines, tuple(lines[0]))
    for line in lines:
        print(';'.join('%s=%s' % item for item in line.items()))
    figures(args.instance, rows, lines, args.winds, args.out)
    reports(args.instance, args.winds, args.out, args.motor)
    return 0


if __name__ == '__main__':
    sys.exit(main())
