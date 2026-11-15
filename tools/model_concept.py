#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

TMS-8 V2, the operator's TMS-7 scheme, as pictures (models/TMS-8/README.md, "Structure: what V2 could change"): the
V1 glider cut into the concept's shape, for a viewer, and two drawings beside V1. numpy + PIL only; the analysis
behind the numbers is tools/model_analysis.py.

  tools/model_concept.py                  # writes models/TMS-8/v2_concept/

* glider.stl (text, as the CAD's exports): V1's Body and Lid with the wing ending CUT mm earlier outside the body and
  the tip pods gone; the elevons and the yaw fin are TMS-7's Fin.stl, placed by tools/render_model.py as for V1. A
  picture, not a part: the cut faces are open.
* top.svg: V1 and V2 from above, to scale, with each one's neutral point and its balance at a 10 % margin.
* stack.svg: the two stacks in the wing's plane, nose up, with today's booster fins and V2's bigger ones, each with
  its centre of pressure and its CG: the boost's margin drawn.
"""
import argparse
import math
import os
import sys

import numpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model_analysis  # noqa: E402
from render_model import load  # noqa: E402

_OUT: str = os.path.normpath(os.path.join(model_analysis._ROOT, 'models', 'TMS-8', 'v2_concept'))
_BODY_HALF_MM: float = 28.5  # the square body's half width: the cut stops at its sides
_POD_MM: float = 179.9  # the tip pods' inner face: V2 drops them, its servos live in the body
_WING: str = '#2e2e32'
_FIN: str = '#cd9614'
_LINE: str = '#8a8a94'


def split(facets: numpy.ndarray, axis: int, value: float) -> numpy.ndarray:
    """The facets cut by the plane `axis` = `value`: a facet across it becomes the triangles on each side."""
    pieces = []
    for facet in facets:
        distance = facet[:, axis] - value
        if (distance >= 0).all() or (distance <= 0).all():
            pieces.append(facet)
            continue
        alone = int(numpy.flatnonzero(numpy.sign(distance) != numpy.sign(numpy.median(distance)))[0])
        first, second = facet[(alone + 1) % 3], facet[(alone + 2) % 3]
        point = facet[alone]
        near, far = (point + (value - point[axis]) / (other[axis] - point[axis]) * (other - point)
                     for other in (first, second))
        pieces += [numpy.array([point, near, far]), numpy.array([near, first, second]),
                   numpy.array([near, second, far])]
    return numpy.array(pieces)


def cut_glider(cut: float) -> numpy.ndarray:
    """V1's Body and Lid with the wing outside the body ending `cut` mm earlier and the tip pods gone."""
    body = load(os.path.join(model_analysis._MODEL, 'glider', 'Body.stl'))
    lid = load(os.path.join(model_analysis._MODEL, 'glider', 'Lid.stl'))
    facets = numpy.concatenate([body, lid])
    trailing_edge = facets[:, :, 1].max() - cut
    for axis, value in ((0, _BODY_HALF_MM), (0, -_BODY_HALF_MM), (0, _POD_MM), (0, -_POD_MM), (1, trailing_edge)):
        facets = split(facets, axis, value)
    centre = facets.mean(axis=1)
    outside = numpy.abs(centre[:, 0]) > _BODY_HALF_MM
    return facets[~((outside & (centre[:, 1] > trailing_edge)) | (numpy.abs(centre[:, 0]) > _POD_MM))]


def write_stl(path: str, facets: numpy.ndarray) -> None:
    """A text STL of `facets`, laid out as the CAD's exports in models/ are (their normals from the winding)."""
    normals = numpy.cross(facets[:, 1] - facets[:, 0], facets[:, 2] - facets[:, 0])
    lengths = numpy.linalg.norm(normals, axis=1)
    normals = numpy.where(lengths[:, None] > 0, normals / numpy.maximum(lengths, 1e-12)[:, None], 0.0)
    lines = ['solid Mesh']
    for normal, facet in zip(normals, facets):
        lines.append('  facet normal %g %g %g' % tuple(normal))
        lines.append('    outer loop')
        lines += ['      vertex %g %g %g' % tuple(vertex) for vertex in facet]
        lines += ['    endloop', '  endfacet']
    lines.append('endsolid Mesh')
    with open(path, 'w') as handle:
        handle.write('\n'.join(lines) + '\n')


def outline(facets: numpy.ndarray) -> list:
    """The planform's outline from above, (x mm, s mm from the nose) points, its leading edge then its trailing edge."""
    mask, low = model_analysis.silhouette(facets, [0, 1])
    across = low[0] + numpy.arange(mask.shape[0]) * model_analysis._PIXEL_MM
    along = low[1] + numpy.arange(mask.shape[1]) * model_analysis._PIXEL_MM
    nose = facets[:, :, 1].min()
    rows = [(across[index], numpy.nonzero(row)[0]) for index, row in enumerate(mask) if row.any()]
    rows = rows[::8] + [rows[-1]]
    front = [(x, along[row[0]] - nose) for x, row in rows]
    back = [(x, along[row[-1]] - nose) for x, row in rows]
    return front + back[::-1]


def fin_shape(fin_edges: list) -> list:
    """TMS-7's fin as (span mm, chord position mm) points: its leading edge out, its trailing edge back."""
    return [(span, lead) for span, lead, _ in fin_edges] + [(span, trail) for span, _, trail in fin_edges[::-1]]


def polygon(points: list, x0: float, y0: float, scale: float, fill: str, stroke: str = 'none') -> str:
    """An SVG polygon of `points` (x, s mm), drawn from (x0, y0) at `scale` px per mm."""
    text = ' '.join('%.1f,%.1f' % (x0 + x * scale, y0 + s * scale) for x, s in points)
    return '<polygon points="%s" fill="%s" stroke="%s" stroke-width="1"/>' % (text, fill, stroke)


def marker(x0: float, y0: float, s: float, scale: float, label: str, colour: str, side: int = 1) -> str:
    """A labelled mark across the body at `s` mm from the nose."""
    y = y0 + s * scale
    return ('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="2"/>'
            '<text x="%.1f" y="%.1f" font-size="12" fill="%s" text-anchor="%s">%s</text>') % (
        x0 - 34 * scale, y, x0 + 34 * scale, y, colour, x0 + side * 40 * scale, y + 4, colour,
        'start' if side > 0 else 'end', label)


def top_view(v1: list, v2: list, fins: tuple, cut: float, numbers: dict) -> str:
    """V1 and V2 from above, side by side, to scale, with their fins, the neutral point and the balance of each."""
    scale, width, height = 0.7, 860, 340
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (
        width, height, width, height), '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text{font-family:Helvetica,Arial,sans-serif}</style>']
    for x0, title, points, glider_fins, keys in (
            (232, 'V1 as printed: 812 cm² with the tip fins', v1, fins[0], ('v1_neutral', 'v1_balance')),
            (668, 'V2: the wing %.0f mm shorter, elevons behind it' % cut, v2, fins[1], ('v2_neutral', 'v2_balance'))):
        y0 = 40
        parts.append('<text x="%d" y="22" font-size="14" fill="#222" text-anchor="middle">%s</text>' % (x0, title))
        parts.append(polygon(points, x0, y0, scale, _WING))
        for fin_points in glider_fins:
            parts.append(polygon(fin_points, x0, y0, scale, _FIN))
        parts.append(marker(x0, y0, numbers[keys[0]], scale, 'neutral point %.0f' % numbers[keys[0]], '#c0392b'))
        parts.append(marker(x0, y0, numbers[keys[1]], scale, 'balance %.0f' % numbers[keys[1]], '#2471a3', -1))
    parts.append('<text x="430" y="%d" font-size="12" fill="#555" text-anchor="middle">mm from the nose; balance at '
                 'a 10 %% margin; V1 is planned at 150-180 mm, where its tip fins cannot trim it</text>'
                 % (height - 12))
    parts.append('</svg>')
    return '\n'.join(parts)


def stack_view(v1: list, v2: list, fins: tuple, numbers: dict) -> str:
    """The two stacks in the wing's plane, nose up: the glider on the booster with two of its fins, CP and CG marked."""
    scale, width, height = 0.55, 860, 470
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (
        width, height, width, height), '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<style>text{font-family:Helvetica,Arial,sans-serif}</style>']
    for x0, title, points, glider_fins, span, keys in (
            (215, 'V1: today\'s booster fins (85 mm)', v1, fins[0], 85.0, 'v1'),
            (645, 'V2: booster fins %.0f mm' % numbers['v2_span'], v2, fins[1], numbers['v2_span'], 'v2')):
        y0 = 40
        parts.append('<text x="%d" y="22" font-size="14" fill="#222" text-anchor="middle">%s</text>' % (x0, title))
        parts.append(polygon(points, x0, y0, scale, _WING))
        for fin_points in glider_fins:
            parts.append(polygon(fin_points, x0, y0, scale, _FIN))
        top = 343.96 - model_analysis._BORE_MM
        parts.append(polygon([(-21, top), (21, top), (21, top + 329), (-21, top + 329)], x0, y0, scale, '#5d5d66'))
        setback = 0.36 * span
        for side in (-1, 1):
            root = top + 210.5
            parts.append(polygon([(side * 21, root), (side * (21 + span), root + setback),
                                  (side * (21 + span), root + setback + 69.0), (side * 21, root + 99.5)],
                                 x0, y0, scale, _FIN))
        parts.append(marker(x0, y0, numbers[keys + '_pressure'], scale / 0.55 * 0.55,
                            'CP %.0f' % numbers[keys + '_pressure'], '#c0392b'))
        parts.append(marker(x0, y0, numbers[keys + '_gravity'], scale, 'CG %.0f' % numbers[keys + '_gravity'],
                            '#2471a3', -1))
        parts.append('<text x="%d" y="%d" font-size="13" fill="#222" text-anchor="middle">margin %+.2f cal: %s</text>' %
                     (x0, height - 30, numbers[keys + '_margin'],
                      'CP ahead of CG, it tumbles' if numbers[keys + '_margin'] < 0 else 'CP behind CG, it climbs'))
    parts.append('<text x="430" y="%d" font-size="12" fill="#555" text-anchor="middle">TMS-8B (282 g glider, F15); '
                 'mm from the glider\'s nose; the fins\' own mass counted</text>' % (height - 10))
    parts.append('</svg>')
    return '\n'.join(parts)


def main() -> int:
    """Cut the concept, then draw it beside V1."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('--cut', type=float, default=70.0, help='mm the wing ends earlier (outside the body)')
    parser.add_argument('--booster-span', type=float, default=220.0, help='the booster fins\' span from the tube, mm')
    args = parser.parse_args()
    os.makedirs(_OUT, exist_ok=True)
    concept = cut_glider(args.cut)
    write_stl(os.path.join(_OUT, 'glider.stl'), concept)
    body = load(os.path.join(model_analysis._MODEL, 'glider', 'Body.stl'))
    fin = load(model_analysis._FIN)
    _, fin_edges = model_analysis.fin_planform(fin)
    v1, v2 = outline(body), outline(concept)
    # the numbers the drawings mark, from the analysis's own functions (8B, the elevons at the body's sides)
    glider = numpy.concatenate([body, load(os.path.join(model_analysis._MODEL, 'glider', 'Lid.stl'))])
    mask, low = model_analysis.silhouette(glider, [0, 1])
    nose, half = glider[:, :, 1].min(), glider[:, :, 0].max()
    reference = math.pi * (model_analysis._DIAMETER_MM / 2000.0) ** 2
    numbers = {'v2_span': args.booster_span}
    hub = model_analysis._TIP_HUB_Y - nose
    for key, cut, fins, span in (('v1', 0.0, None, 85.0), ('v2', args.cut, 31.0, args.booster_span)):
        wing, _, mean_chord = model_analysis.wing_part(mask, low, nose, half, cut)
        surfaces = [part + (0.004,) for part in model_analysis._tip_parts(fin_edges, hub)] if fins is None else \
            model_analysis.elevon_parts(fin_edges, 343.8 - cut, fins)
        lattice = model_analysis.Lattice([wing] + surfaces)
        lattice.solve(numpy.full(len(lattice.names), math.radians(1.0)))
        middle = (lattice.starts[:, 0] + lattice.ends[:, 0]) / 2.0
        neutral = (lattice.lift * middle).sum() / lattice.lift.sum() * 1000.0
        balance = neutral - 0.10 * mean_chord
        slope = 2.0 * lattice.lift.sum() / lattice.area / math.radians(1.0) * lattice.area / reference
        fins_slope, centre, extra = model_analysis.booster_fins(span)
        top = 343.96 - model_analysis._BORE_MM
        fins_at = top + 210.5 + centre
        stack = 282.0 + 123.0 + model_analysis._MOTOR_G + extra
        gravity = (282.0 * balance + 123.0 * 518.2 + extra * fins_at + model_analysis._MOTOR_G * (top + 268.0)) / stack
        pressure = (slope * neutral + fins_slope * fins_at) / (slope + fins_slope)
        numbers.update({key + '_neutral': neutral, key + '_balance': balance, key + '_pressure': pressure,
                        key + '_gravity': gravity, key + '_margin': (pressure - gravity) / model_analysis._DIAMETER_MM})
    shape = fin_shape(fin_edges)
    fins = ([[(side * (model_analysis._TIP_ROOT_X + span), hub + chord) for span, chord in shape] for side in (-1, 1)],
            [[(side * (31.0 + span), 343.8 - args.cut + model_analysis._ELEVON_GAP_MM + 33.0 + chord)
              for span, chord in shape] for side in (-1, 1)])
    with open(os.path.join(_OUT, 'top.svg'), 'w') as handle:
        handle.write(top_view(v1, v2, fins, args.cut, numbers))
    with open(os.path.join(_OUT, 'stack.svg'), 'w') as handle:
        handle.write(stack_view(v1, v2, fins, numbers))
    print('wrote %s: glider.stl (%d facets), top.svg, stack.svg; %s' % (
        _OUT, len(concept), ', '.join('%s %.1f' % item for item in sorted(numbers.items()))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
