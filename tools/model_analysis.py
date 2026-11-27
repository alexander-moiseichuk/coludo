#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

The TMS-8 model's analysis (models/TMS-8/v1/README.md): what its STL meshes say about the glide and the boost, before
any flight. numpy + PIL only.

  tools/model_analysis.py                 # every table of the README, from models/TMS-8 and TMS-7's Fin.stl

* The planform: the glider's top-view silhouette (Body + Lid), its chords along the span, its area, the mean
  aerodynamic chord; the tip fins and the yaw fin are TMS-7's Fin.stl where the operator puts them (_TIP_HUB_Y,
  _TIP_ROOT_X, _YAW_TRAILING_Y).
* The glide: a vortex lattice (horseshoes on the flat planform, the measured camber in the boundary condition: the mean
  of the wing's top and bottom surfaces, read from the mesh) for the lift slope, the neutral point, the span
  efficiency, the camber's zero-angle lift and moment, the tip fins' pitch power, and the trim they can reach.
* The masses: the frame by its mesh volume (each part's centroid), the payload placed so the glider balances where
  the operator balances it, the booster by its parts' volumes, the F15 at its place.
* The stack in the boost: per lateral plane, each part's normal-force slope and where it acts (the glider from the
  lattice in the wing's plane; Barrowman for the booster's four fins; slender-body for the glider's nose and the tail's
  yaw fin edge-on), the centre of pressure against the CG: the static margin in calibers of the 42 mm booster.

Frames: s is millimetres aft of the glider's nose along the stack (the booster's tube top sits _BORE_MM deep in the
glider's rear bore); the glider mesh's y is its length (the nose at its smallest y), x its span, z up (the lid).
"""
import math
import os
import sys

import numpy
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from render_model import load  # noqa: E402

_ROOT: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
_MODEL: str = os.path.join(_ROOT, 'models', 'TMS-8')
_GLIDER_V1: str = os.path.join(_MODEL, 'v1', 'glider')  # V1's Body and Lid (eeb79d7), kept beside V2 since 63c89b8
_FIN: str = os.path.join(_ROOT, 'models', 'TMS-7', 'glider', 'Fin.stl')
_PIXEL_MM: float = 0.25  # the silhouettes' resolution
_TIP_HUB_Y: float = 112.2  # the tip servo's shaft, mesh y: the rear of the pod's pocket (y 94.9-118.1; the operator)
_TIP_ROOT_X: float = 214.0  # the tip fin's root, mm from the centre line: the pod's face at 198 and the MG90S beyond it
_YAW_TRAILING_Y: float = 175.0  # the yaw fin's trailing edge, mesh y: flush with the tail, as on TMS-7 (the operator)
_FIN_HUB_TO_TRAILING: float = 30.0  # Fin.stl: the hub at its y 0, the trailing edge at y 30, the leading edge at -33
_BORE_MM: float = 25.0  # the booster tube inside the glider's rear bore (the bore's shoulder 24-26 mm deep)
_BOOSTER_TOP_Z: float = 210.0  # the booster tube's top end, booster mesh z
_DIAMETER_MM: float = 42.0  # the booster tube: the stack's reference diameter
_MOTOR_S_FROM_TOP: float = 268.0  # the F15's centre, mm behind the booster tube's top (its 114 mm in the motor mount)
_MOTOR_G: float = 98.8  # the F15-4 loaded (doc/hardware.md)
_FIN_G: float = 3.7  # one TMS-7 fin (models/TMS-7/README.md)
_FRAME_G: float = 180.0  # the TMS-8 glider with its lid and three fins (the operator, 2026-11-15)
# the instances (the operator, 2026-11-15): glider and booster without its motor (g), where the glider balances (mm)
_INSTANCES: tuple = (('TMS-8A', 240.0, 135.0, 180.0), ('TMS-8B', 282.0, 123.0, 165.0))
_RHO: float = 1.225
# V2, the operator's TMS-7 scheme (2026-11-15): the wing ends earlier and TMS-7's fins fly as elevons right behind it,
# level with it, their servos in the body (roots at the body's sides) or outboard. Each: (name, the cut mm, the
# elevons' root mm from the centre line).
_SECOND_VERSIONS: tuple = (('70 mm shorter, elevons at the body', 70.0, 31.0),
                           ('70 mm shorter, elevons outboard', 70.0, 110.0),
                           ('100 mm shorter, elevons at the body', 100.0, 31.0))
_ELEVON_GAP_MM: float = 3.0  # between the wing's trailing edge and the elevon's leading edge
_LEVEL_M: float = -0.002  # "level": 2 mm under the wing's plane, off the plane of its trailing vortices
_BOOSTER_SPANS: tuple = (85.0, 150.0, 180.0, 220.0)  # booster fin spans from the tube, mm: 85 is today's with extenders
_FIN_AREAL_G: float = 0.21  # g per cm^2 of booster fin: the Fin Extender's 10.5 cm^3 at the booster's print density
_DRAG_CALIBRATION: float = 0.88  # the build-up's 10.7 cm^2 against TMS-7's measured 9.4


def silhouette(facets: numpy.ndarray, axes: list) -> tuple:
    """The facets projected on two mesh axes as a boolean image of _PIXEL_MM pixels: (mask[i, j], origin mm)."""
    points = facets[:, :, axes]
    low = points.reshape(-1, 2).min(0) - 2.0
    size = numpy.ceil((points.reshape(-1, 2).max(0) + 2.0 - low) / _PIXEL_MM).astype(int) + 1
    image = Image.new('1', tuple(size), 0)
    draw = ImageDraw.Draw(image)
    for triangle in (points - low) / _PIXEL_MM:
        draw.polygon([tuple(point) for point in triangle], fill=1, outline=1)
    return numpy.array(image).T, low


def surfaces(facets: numpy.ndarray) -> tuple:
    """
    The highest and lowest mesh z over each top-view pixel (a z-buffer from above and below), NaN where no facet:
    the wing's top and bottom surfaces, for its camber.
    """
    mask, low = silhouette(facets, [0, 1])
    top = numpy.full(mask.shape, -numpy.inf)
    bottom = numpy.full(mask.shape, numpy.inf)
    centres = (low[0] + (numpy.arange(mask.shape[0]) + 0.5) * _PIXEL_MM,
               low[1] + (numpy.arange(mask.shape[1]) + 0.5) * _PIXEL_MM)
    for (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) in facets:
        determinant = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(determinant) < 1e-9:
            continue  # seen edge-on from above: a wall, not a surface
        columns = slice(max(0, int((min(x0, x1, x2) - low[0]) / _PIXEL_MM)),
                        int((max(x0, x1, x2) - low[0]) / _PIXEL_MM) + 1)
        rows = slice(max(0, int((min(y0, y1, y2) - low[1]) / _PIXEL_MM)),
                     int((max(y0, y1, y2) - low[1]) / _PIXEL_MM) + 1)
        x, y = numpy.meshgrid(centres[0][columns], centres[1][rows], indexing='ij')
        first = ((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) / determinant
        second = ((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) / determinant
        inside = (first >= 0) & (second >= 0) & (first + second <= 1)
        height = numpy.where(inside, first * z0 + second * z1 + (1 - first - second) * z2, numpy.nan)
        top[columns, rows] = numpy.fmax(top[columns, rows], numpy.where(inside, height, -numpy.inf))
        bottom[columns, rows] = numpy.fmin(bottom[columns, rows], numpy.where(inside, height, numpy.inf))
    top[~numpy.isfinite(top)] = numpy.nan
    bottom[~numpy.isfinite(bottom)] = numpy.nan
    return top, bottom, low


def mass_properties(facets: numpy.ndarray) -> tuple:
    """
    A closed mesh's volume (mm^3), centroid (mm) and the diagonal of its inertia about the centroid per unit density
    (mm^5, about the mesh's x, y, z), by signed tetrahedra from the origin.
    """
    a, b, c = facets[:, 0], facets[:, 1], facets[:, 2]
    six = numpy.einsum('ij,ij->i', a, numpy.cross(b, c))
    volume = six.sum() / 6.0
    centroid = ((a + b + c) * six[:, None]).sum(0) / (4.0 * six.sum())
    corners = numpy.stack([a, b, c], axis=1)
    total = corners.sum(1)
    second = ((numpy.einsum('nki,nki->ni', corners, corners) + total * total) * (six / 120.0)[:, None]).sum(0)
    second -= volume * centroid * centroid  # the integrals of x^2, y^2, z^2 about the centroid
    return volume, centroid, numpy.array([second[1] + second[2], second[0] + second[2], second[0] + second[1]])


def _segments(points: numpy.ndarray, starts: numpy.ndarray, ends: numpy.ndarray) -> numpy.ndarray:
    """The velocity at `points` induced by unit-circulation vortex segments (Katz and Plotkin): (points, segments, 3)"""
    first = points[:, None, :] - starts[None, :, :]
    second = points[:, None, :] - ends[None, :, :]
    cross = numpy.cross(first, second)
    square = (cross * cross).sum(-1)
    along = (ends - starts)[None, :, :]
    with numpy.errstate(divide='ignore', invalid='ignore'):
        dot = (along * (first / numpy.linalg.norm(first, axis=-1)[..., None]
                        - second / numpy.linalg.norm(second, axis=-1)[..., None])).sum(-1)
        factor = numpy.where(square > 1e-12 * (along * along).sum(-1), dot / (4.0 * math.pi * square), 0.0)
    return cross * factor[..., None]


class Lattice:
    """
    A horseshoe vortex lattice on flat surfaces in one plane (x aft, y to the right, z up, metres): strips between
    span stations, each cut into chordwise panels; the bound vortex at a panel's quarter chord, its legs trailing to
    infinity downstream, the flow made tangent at its three-quarter chord.
    """

    def __init__(self, parts: list):
        """
        `parts`: (name, span stations, leading edges, trailing edges, chordwise panels) per surface, and optionally its
        height above the wing's plane in metres (a surface behind the wing sits off its wake's plane).
        """
        starts, ends, controls, names = [], [], [], []
        for part in parts:
            name, stations, leading, trailing, chordwise = part[:5]
            height = part[5] if len(part) > 5 else 0.0
            for strip in range(len(stations) - 1):
                for panel in range(chordwise):
                    near, far = panel / chordwise, (panel + 1) / chordwise
                    edges = [(lead + near * (trail - lead), lead + far * (trail - lead))
                             for lead, trail in ((leading[strip], trailing[strip]),
                                                 (leading[strip + 1], trailing[strip + 1]))]
                    starts.append((edges[0][0] + 0.25 * (edges[0][1] - edges[0][0]), stations[strip], height))
                    ends.append((edges[1][0] + 0.25 * (edges[1][1] - edges[1][0]), stations[strip + 1], height))
                    front, back = (edges[0][0] + edges[1][0]) / 2.0, (edges[0][1] + edges[1][1]) / 2.0
                    controls.append((front + 0.75 * (back - front), (stations[strip] + stations[strip + 1]) / 2.0,
                                     height))
                    names.append(name)
        self.starts, self.ends, self.controls = (numpy.array(points) for points in (starts, ends, controls))
        self.names = numpy.array(names)
        downstream = numpy.array([1e6, 0.0, 0.0])
        self.influence = (_segments(self.controls, self.starts + downstream, self.starts)
                          + _segments(self.controls, self.starts, self.ends)
                          + _segments(self.controls, self.ends, self.ends + downstream))[..., 2]
        self.width = self.ends[:, 1] - self.starts[:, 1]
        self.area = self._areas(parts)
        self.lift: numpy.ndarray = numpy.zeros(len(names))

    @staticmethod
    def _areas(parts: list) -> float:
        """The surfaces' planform area (m^2), trapezoids between the stations."""
        return sum(float(numpy.sum((numpy.array(part[3][1:]) - numpy.array(part[2][1:]) + numpy.array(part[3][:-1])
                                    - numpy.array(part[2][:-1])) / 2.0 * numpy.diff(part[1])))
                   for part in parts)

    def solve(self, incidence: numpy.ndarray) -> 'Lattice':
        """The circulations for each panel's angle to the flow (radians); the lift per panel, per rho V^2."""
        circulation = numpy.linalg.solve(self.influence, -numpy.sin(incidence))
        self.lift = circulation * self.width
        return self

    def coefficients(self, about: float, chord: float) -> tuple:
        """(the lift coefficient, the pitching moment coefficient about `about` m, nose up +) of the last solve."""
        middle = (self.starts[:, 0] + self.ends[:, 0]) / 2.0
        return (2.0 * self.lift.sum() / self.area,
                -2.0 * (self.lift * (middle - about)).sum() / (self.area * chord))

    def span_efficiency(self, span: float, lift: numpy.ndarray) -> float:
        """e of a loading (per-panel lift) from a Fourier fit of its spanwise distribution (the strips' circulation)."""
        middle = numpy.round((self.starts[:, 1] + self.ends[:, 1]) / 2.0, 9)
        stations = numpy.unique(middle)
        loading = numpy.array([(lift / self.width)[middle == station].sum() for station in stations])
        angle = numpy.arccos(numpy.clip(-2.0 * stations / span, -1.0, 1.0))
        terms = numpy.linalg.lstsq(numpy.array([numpy.sin((order + 1) * angle) for order in range(19)]).T, loading,
                                   rcond=None)[0]
        return 1.0 / (1.0 + sum((order + 1) * (terms[order] / terms[0]) ** 2 for order in range(1, 19)))


def fin_planform(fin: numpy.ndarray) -> tuple:
    """TMS-7's Fin.stl from the side: (its exposed area cm^2, (span, leading edge, trailing edge) samples, mm)."""
    mask, low = silhouette(fin, [1, 2])
    chord_axis = low[0] + numpy.arange(mask.shape[0]) * _PIXEL_MM
    span_axis = low[1] + numpy.arange(mask.shape[1]) * _PIXEL_MM
    exposed = mask[:, span_axis >= 0.0]
    samples = []
    for span in numpy.linspace(0.0, fin[:, :, 2].max() - 0.5, 12):
        column = numpy.nonzero(mask[:, int(round((span - low[1]) / _PIXEL_MM))])[0]
        samples.append((span, chord_axis[column[0]], chord_axis[column[-1]]))
    return exposed.sum() * _PIXEL_MM ** 2 / 100.0, samples


def barrowman_fins(span: float, root: float, tip: float, setback: float, count: int = 4) -> tuple:
    """
    A fin set's normal-force slope per radian (the tube's reference area, with the fin-body interference) and its
    centre of pressure behind the root's leading edge (mm), Barrowman's.
    """
    radius = _DIAMETER_MM / 2.0
    mid_chord = math.hypot(span, setback + tip / 2.0 - root / 2.0)
    slope = 4.0 * count * (span / _DIAMETER_MM) ** 2 / (1.0 + math.sqrt(1.0 + (2.0 * mid_chord / (root + tip)) ** 2))
    centre = setback * (root + 2.0 * tip) / (3.0 * (root + tip)) + (root + tip - root * tip / (root + tip)) / 6.0
    return slope * (1.0 + radius / (span + radius)), centre


def wing_part(mask: numpy.ndarray, low: numpy.ndarray, nose: float, half_span: float, cut: float) -> tuple:
    """
    The wing as a lattice surface with its trailing edge `cut` mm forward, the stations where it vanishes dropped:
    (the part in metres, its half span left in mm, its mean aerodynamic chord in mm).
    """
    chord_axis = low[1] + numpy.arange(mask.shape[1]) * _PIXEL_MM
    stations = numpy.concatenate([-numpy.linspace(half_span - 0.1, 0.0, 100)[:-1], numpy.linspace(0.0, half_span - 0.1,
                                                                                                   100)])
    rows = [numpy.nonzero(mask[int(round((abs(station) - low[0]) / _PIXEL_MM))])[0] for station in stations]
    leading = numpy.array([chord_axis[row[0]] - nose for row in rows])
    trailing = numpy.array([chord_axis[row[-1]] - nose for row in rows]) - cut
    keep = trailing - leading > 2.0
    stations, leading, trailing = stations[keep], leading[keep], trailing[keep]
    chords, widths = trailing - leading, numpy.gradient(stations)
    mean_chord = (chords ** 2 * widths).sum() / (chords * widths).sum()
    return ('wing', stations / 1000.0, leading / 1000.0, trailing / 1000.0, 16), stations.max(), mean_chord


def elevon_parts(fin_edges: list, trailing_edge: float, root: float) -> list:
    """TMS-7's fin as both elevons: its span along the wing's from `root` mm out, right behind the wing, level."""
    spans = numpy.array([sample[0] for sample in fin_edges])
    leading = numpy.array([sample[1] for sample in fin_edges])
    trailing = numpy.array([sample[2] for sample in fin_edges])
    offset = trailing_edge + _ELEVON_GAP_MM - leading.min()
    parts = []
    for side in (-1.0, 1.0):
        positions = side * (root + spans)
        order = numpy.argsort(positions)
        parts.append(('fin', positions[order] / 1000.0, (offset + leading)[order] / 1000.0,
                      (offset + trailing)[order] / 1000.0, 8, _LEVEL_M))
    return parts


def glide(lattice: Lattice, span: float, lift_slope: float, glider_g: float, bluff_cm2: float) -> tuple:
    """
    The flat-section glide of `lattice` at `glider_g` grams: (L/D, its lift coefficient, its speed m/s, the sink m/s,
    the 1-g stall at a lift coefficient of 0.8). The zero-lift drag is a build-up: friction on twice the planform plus
    the body's own sides (351 cm^2 more, V1's), the rear face's base, `bluff_cm2` of exposed servo heads, calibrated
    on TMS-7; the drag due to lift lies halfway between full leading-edge suction and none.
    """
    lattice.solve(numpy.full(len(lattice.names), math.radians(1.0)))
    efficiency = lattice.span_efficiency(span, lattice.lift)
    aspect = span ** 2 / lattice.area
    factor = (1.0 / (math.pi * efficiency * aspect) + 1.0 / lift_slope) / 2.0
    wetted = 2.0 * lattice.area * 1e4 + 351.0
    zero_lift = (0.006 * 1.1 * wetted + 0.12 * 24.0 + 1.5 + bluff_cm2) * _DRAG_CALIBRATION / (lattice.area * 1e4)
    ratio = 1.0 / (2.0 * math.sqrt(factor * zero_lift))
    lift = math.sqrt(zero_lift / factor)
    weight = glider_g / 1000.0 * 9.81
    speed = math.sqrt(2.0 * weight / (_RHO * lattice.area * lift))
    return ratio, lift, speed, speed / ratio, math.sqrt(2.0 * weight / (_RHO * lattice.area * 0.8))


def booster_fins(span: float) -> tuple:
    """A booster fin set of `span` mm (today's root and tip chords, its 20-degree sweep): (slope, centre behind the
    root's leading edge mm, the four fins' mass beyond today's g)."""
    slope, centre = barrowman_fins(span, 99.5, 69.0, 0.36 * span)
    extra_area = (99.5 + 69.0) / 2.0 * (span - 85.0) / 100.0  # cm^2 per fin
    return slope, centre, 4.0 * _FIN_AREAL_G * extra_area


def second_version(mask: numpy.ndarray, low: numpy.ndarray, nose: float, half_span: float, fin_edges: list,
                   booster_centre: float, fin_root_s: float) -> None:
    """
    Print V2, the operator's TMS-7 scheme, against V1's planform: each with a flat section (the cut redraws it), the
    elevons' power and trim at a 10 % margin, the glide at 282 g, and the boost's margin by booster fin span.
    """
    reference_area = math.pi * (_DIAMETER_MM / 2000.0) ** 2
    hub = _TIP_HUB_Y - nose
    wing, _, mean_chord = wing_part(mask, low, nose, half_span, 0.0)
    rows = [('V1, the tip fins', wing, [part + (0.004,) for part in _tip_parts(fin_edges, hub)], mean_chord,
             2.0 * (_TIP_ROOT_X + fin_edges[-1][0]), 2.4)]
    for name, cut, root in _SECOND_VERSIONS:
        wing, half, mean_chord = wing_part(mask, low, nose, half_span, cut)
        trailing_edge = 343.8 - cut
        rows.append(('V2, ' + name, wing, elevon_parts(fin_edges, trailing_edge, root), mean_chord, 2.0 * half, 0.0))
    print('\n## V2: the TMS-7 scheme (flat sections; elevons level, right behind the wing)')
    for name, wing, fins, mean_chord, span, bluff in rows:
        lattice = Lattice([wing] + fins)
        degree = math.radians(1.0)
        chord = mean_chord / 1000.0
        lattice.solve(numpy.full(len(lattice.names), degree))
        lift_slope, _ = lattice.coefficients(0.0, chord)
        middle = (lattice.starts[:, 0] + lattice.ends[:, 0]) / 2.0
        neutral = (lattice.lift * middle).sum() / lattice.lift.sum()
        balance = neutral - 0.10 * chord
        angle = lattice.lift.copy()
        lattice.solve(numpy.where(lattice.names == 'fin', degree, 0.0))
        elevon = lattice.lift.copy()
        pitch = -2.0 * (elevon * (middle - balance)).sum() / (lattice.area * chord) / degree
        side = numpy.sign((lattice.starts[:, 1] + lattice.ends[:, 1]) / 2.0)
        lattice.solve(numpy.where(lattice.names == 'fin', degree * side, 0.0))
        roll = 2.0 * (lattice.lift * (lattice.starts[:, 1] + lattice.ends[:, 1]) / 2.0).sum() / (
            lattice.area * span / 1000.0) / degree
        lift_slope /= degree
        # trim at a lift coefficient of 0.3 about the balance point: alpha and the elevons
        angle_moment = -2.0 * (angle * (middle - balance)).sum() / (lattice.area * chord) / degree
        elevon_lift = 2.0 * elevon.sum() / lattice.area / degree
        alpha, setting = numpy.linalg.solve(numpy.array([[lift_slope, elevon_lift], [angle_moment, pitch]]),
                                            numpy.array([0.3, 0.0]))
        ratio, _, speed, sink, stall = glide(lattice, span / 1000.0, lift_slope, 282.0, bluff)
        glider_slope = lift_slope * lattice.area / reference_area
        print('%s: %.0f cm^2, span %.0f mm, neutral point %.0f mm, balance %.0f mm (10 %%); elevons: pitch %.3f, roll '
              '%.3f /rad; CL 0.3 at %+.1f deg; L/D %.1f, 282 g: %.1f m/s, sink %.2f, stall %.1f' % (
                  name, lattice.area * 1e4, span, neutral * 1000.0, balance * 1000.0, pitch, roll,
                  math.degrees(setting), ratio, speed, sink, stall))
        for instance, glider_g, booster_g, _ in _INSTANCES:
            cells = []
            for fin_span in _BOOSTER_SPANS:
                slope, centre, extra = booster_fins(fin_span)
                stack_g = glider_g + booster_g + _MOTOR_G + extra
                gravity = (glider_g * balance * 1000.0 + booster_g * booster_centre + extra * (fin_root_s + centre)
                           + _MOTOR_G * (fin_root_s - _BOOSTER_TOP_Z - 0.5 + _MOTOR_S_FROM_TOP)) / stack_g
                pressure = (glider_slope * neutral * 1000.0 + slope * (fin_root_s + centre)) / (glider_slope + slope)
                cells.append('%3.0f mm %+.2f' % (fin_span, (pressure - gravity) / _DIAMETER_MM))
            print('  %s, the margin in the wing\'s plane by booster fin span: %s' % (instance, ', '.join(cells)))


def _tip_parts(fin_edges: list, hub: float) -> list:
    """V1's tip fins (TMS-7's fin outboard of each pod's servo) as lattice surfaces."""
    spans = numpy.array([sample[0] for sample in fin_edges])
    parts = []
    for side in (-1.0, 1.0):
        positions = side * (_TIP_ROOT_X + spans)
        order = numpy.argsort(positions)
        parts.append(('fin', positions[order] / 1000.0,
                      (hub + numpy.array([sample[1] for sample in fin_edges]))[order] / 1000.0,
                      (hub + numpy.array([sample[2] for sample in fin_edges]))[order] / 1000.0, 8))
    return parts


def main() -> int:
    """Measure, fly the lattice, weigh, and print the README's tables."""
    body = load(os.path.join(_GLIDER_V1, 'Body.stl'))
    lid = load(os.path.join(_GLIDER_V1, 'Lid.stl'))
    glider = numpy.concatenate([body, lid])
    fin = load(_FIN)
    nose = glider[:, :, 1].min()
    tail = glider[:, :, 1].max()
    span = glider[:, :, 0].max() * 2.0
    # ---- the planform and its chords
    mask, low = silhouette(glider, [0, 1])
    chord_axis = low[1] + numpy.arange(mask.shape[1]) * _PIXEL_MM
    area = mask.sum() * _PIXEL_MM ** 2
    chords = mask.sum(1) * _PIXEL_MM
    mean_chord = (chords ** 2).sum() / chords.sum()
    leading = numpy.array([chord_axis[numpy.nonzero(row)[0][0]] if row.any() else 0.0 for row in mask])
    mean_leading = (chords * leading).sum() / chords.sum() - nose
    centroid = (mask.sum(0) * chord_axis).sum() / mask.sum() - nose
    print('## Planform')
    print('length %.1f mm, span %.1f mm, planform %.1f cm^2 (its centroid %.1f mm from the nose), mean chord %.1f mm'
          ' from %.1f mm' % (tail - nose, span, area / 100.0, centroid, mean_chord, mean_leading))
    for station in (0, 20, 30, 40, 60, 80, 100, 120, 140, 160, 180, 197):
        row = mask[int(round((station - low[0]) / _PIXEL_MM))]
        print('  span %3d mm: leading edge %6.1f, trailing edge %6.1f mm from the nose, chord %5.1f mm' % (
            station, chord_axis[numpy.nonzero(row)[0][0]] - nose, chord_axis[numpy.nonzero(row)[0][-1]] - nose,
            row.sum() * _PIXEL_MM))
    fin_area, fin_edges = fin_planform(fin)
    print('TMS-7 fin: %.1f cm^2 exposed, root chord %.1f mm, tip chord %.1f mm, span %.1f mm' % (
        fin_area, fin_edges[0][2] - fin_edges[0][1], fin_edges[-1][2] - fin_edges[-1][1], fin_edges[-1][0]))
    # ---- the lattice: the wing and both tip fins, the camber in the boundary condition
    stations = numpy.concatenate([-numpy.linspace(span / 2.0 - 0.1, 0.0, 100)[:-1],
                                  numpy.linspace(0.0, span / 2.0 - 0.1, 100)])
    edges = [mask[int(round((abs(station) - low[0]) / _PIXEL_MM))] for station in stations]
    wing_leading = numpy.array([chord_axis[numpy.nonzero(row)[0][0]] - nose for row in edges])
    wing_trailing = numpy.array([chord_axis[numpy.nonzero(row)[0][-1]] - nose for row in edges])
    hub = _TIP_HUB_Y - nose
    parts = [('wing', stations / 1000.0, wing_leading / 1000.0, wing_trailing / 1000.0, 16)]
    for side in (-1.0, 1.0):
        spans = numpy.array([sample[0] for sample in fin_edges])
        fin_leading = hub + numpy.array([sample[1] for sample in fin_edges])  # Fin.stl's hub at its y 0
        fin_trailing = hub + numpy.array([sample[2] for sample in fin_edges])
        positions = side * (_TIP_ROOT_X + spans)
        order = numpy.argsort(positions)
        parts.append(('fin', positions[order] / 1000.0, fin_leading[order] / 1000.0, fin_trailing[order] / 1000.0, 8))
    lattice = Lattice(parts)
    top, bottom, surface_low = surfaces(glider)
    control_span, control_aft = lattice.controls[:, 1] * 1000.0, lattice.controls[:, 0] * 1000.0

    def camber(across: numpy.ndarray, aft: numpy.ndarray) -> numpy.ndarray:
        """The mean camber line's height (mm) at the span stations `across` and `aft` mm from the nose."""
        column = numpy.clip(numpy.round((numpy.abs(across) - surface_low[0]) / _PIXEL_MM - 0.5).astype(int), 0,
                            top.shape[0] - 1)
        row = numpy.clip(numpy.round((aft + nose - surface_low[1]) / _PIXEL_MM - 0.5).astype(int), 0, top.shape[1] - 1)
        middle = (top[column, row] + bottom[column, row]) / 2.0
        return numpy.where(numpy.isnan(middle), 0.0, middle)

    on_wing = (lattice.names == 'wing') & (numpy.abs(control_span) > 28.5) & (numpy.abs(control_span) < 179.5)
    slope = numpy.where(on_wing, (camber(control_span, control_aft + 2.0) - camber(control_span, control_aft - 2.0))
                        / 4.0, 0.0)
    chord = mean_chord / 1000.0
    reference = 0.165

    def flown(alpha: float, fins: float) -> tuple:
        """The lift and moment coefficients (about 165 mm) at `alpha` degrees with the tip fins at `fins` degrees."""
        incidence = math.radians(alpha) - slope + numpy.where(lattice.names == 'fin', math.radians(fins), 0.0)
        return lattice.solve(incidence).coefficients(reference, chord)

    lift0, moment0 = flown(0.0, 0.0)
    camber_loading = lattice.lift.copy()
    lift1, moment1 = flown(1.0, 0.0)
    angle_loading = lattice.lift - camber_loading  # the loading an angle of attack adds: the induced drag's
    lift_fin, moment_fin = flown(0.0, 1.0)
    degree = math.radians(1.0)
    lift_slope, moment_slope = (lift1 - lift0) / degree, (moment1 - moment0) / degree
    fin_lift, fin_moment = (lift_fin - lift0) / degree, (moment_fin - moment0) / degree
    neutral = (reference - moment_slope / lift_slope * chord) * 1000.0
    total_span = 2.0 * (_TIP_ROOT_X + fin_edges[-1][0]) / 1000.0
    efficiency = lattice.span_efficiency(total_span, angle_loading)
    print('\n## The glide (the lattice: the wing, its camber, the tip fins)')
    print('area %.1f cm^2, span %.0f mm, lift slope %.3f /rad, neutral point %.1f mm from the nose (%.0f %% of the mean'
          ' chord), span efficiency %.3f' % (lattice.area * 1e4, total_span * 1000, lift_slope, neutral,
                                            (neutral - mean_leading) / mean_chord * 100.0, efficiency))
    moment_neutral = moment0 + lift0 * (neutral / 1000.0 - reference) / chord
    print('camber: lift %.4f at zero angle (zero lift at %.2f deg), moment about the neutral point %.4f; tip fins: lift'
          ' %.3f, moment %.3f /rad (about 165 mm)' % (lift0, -math.degrees(lift0 / lift_slope), moment_neutral,
                                                      fin_lift, fin_moment))
    print('trimmed lift coefficient by balance point and tip-fin setting (trailing edge up negative):')
    for balance in (150, 165, 180, 190, 200, 205):
        arm = (balance / 1000.0 - reference) / chord
        cells = []
        for fins in (0, -10, -20):
            setting = math.radians(fins)
            alpha = -(moment0 + fin_moment * setting + arm * (lift0 + fin_lift * setting)) / (moment_slope
                                                                                             + arm * lift_slope)
            cells.append('%6.2f' % (lift0 + lift_slope * alpha + fin_lift * setting))
        print('  %3d mm (static margin %5.1f %%): %s' % (balance, (neutral - balance) / mean_chord * 100.0,
                                                       ' '.join(cells)))
    # ---- the stack in the boost
    booster = {name: load(os.path.join(_MODEL, 'booster', name + '.stl')) for name in ('Bottom', 'Top', 'Cap',
                                                                                        'Fin Extender')}
    top_s = (tail - nose) - _BORE_MM
    volumes = {name: mass_properties(mesh) for name, mesh in booster.items()}
    counts = {'Bottom': 1, 'Top': 1, 'Cap': 1, 'Fin Extender': 4}
    booster_volume = sum(volumes[name][0] * counts[name] for name in volumes)
    fins_slope, fins_centre = barrowman_fins(85.0, 99.5, 69.0, 30.5)
    fin_root_s = top_s + _BOOSTER_TOP_Z + 0.5
    glider_slope = lift_slope * lattice.area / (math.pi * (_DIAMETER_MM / 2000.0) ** 2)
    pitch_slope = glider_slope + fins_slope
    pitch_centre = (glider_slope * neutral + fins_slope * (fin_root_s + fins_centre)) / pitch_slope
    # edge-on: the glider's nose (slender body, its 45 mm height grown over its first 110 mm), the yaw fin, the fins
    nose_slope = 2.0 * 1.25 * (45.0 / _DIAMETER_MM) ** 2
    yaw_ratio = 2.0 * fin_edges[-1][0] ** 2 / (fin_area * 100.0)
    yaw_slope = 2.0 * math.pi * yaw_ratio / (2.0 + math.sqrt(yaw_ratio ** 2 + 4.0)) * fin_area / (
        math.pi * (_DIAMETER_MM / 20.0) ** 2) * (1.0 + 22.5 / (fin_edges[-1][0] + 22.5))
    yaw_s = _YAW_TRAILING_Y - nose - _FIN_HUB_TO_TRAILING - 4.9
    step_slope = 2.0 * (1.0 - 1.25 * (45.0 / _DIAMETER_MM) ** 2)
    yaw_plane = nose_slope + yaw_slope + step_slope + fins_slope
    yaw_centre = (nose_slope * 73.0 + yaw_slope * yaw_s + step_slope * (tail - nose)
                  + fins_slope * (fin_root_s + fins_centre)) / yaw_plane
    print('\n## The stack (the booster tube %.0f mm inside the bore; s from the glider nose)' % _BORE_MM)
    print('wing plane: the glider %.1f /rad at %.1f mm, the booster fins %.1f /rad at %.1f mm: %.1f /rad at %.1f mm' % (
        glider_slope, neutral, fins_slope, fin_root_s + fins_centre, pitch_slope, pitch_centre))
    print('edge-on: nose %.2f, yaw fin %.2f at %.0f, the step to the tube %.2f, the booster fins %.1f: %.1f /rad at '
          '%.1f mm' % (nose_slope, yaw_slope, yaw_s, step_slope, fins_slope, yaw_plane, yaw_centre))
    # the masses: the frame by its parts' volumes, the payload where the glider balances, the booster by its parts'
    reference_area = math.pi * (_DIAMETER_MM / 2000.0) ** 2
    frame = [mass_properties(body), mass_properties(lid)]
    frame_volume = sum(part[0] for part in frame)
    shell_g = _FRAME_G - 3.0 * _FIN_G
    tip_fin_s = hub + 5.0  # the fin's area centroid sits ~5 mm behind its hub
    yaw_fin_s = _YAW_TRAILING_Y - nose - _FIN_HUB_TO_TRAILING + 5.0
    # (mass g, s mm, lateral mm, vertical mm, own inertia g mm^2 about roll, pitch, yaw)
    frame_items = [(shell_g * volume / frame_volume, centroid[1] - nose, 0.0, centroid[2],
                    tuple(shell_g / frame_volume * own for own in (inertia[1], inertia[0], inertia[2])))
                   for volume, centroid, inertia in frame]
    frame_items += [(_FIN_G, tip_fin_s, side * (_TIP_ROOT_X + 30.0), 3.5, (0.0, 0.0, 0.0)) for side in (-1.0, 1.0)]
    frame_items.append((_FIN_G, yaw_fin_s, 0.0, 22.5 + 30.0, (0.0, 0.0, 0.0)))
    frame_centre = sum(item[0] * item[1] for item in frame_items) / _FRAME_G
    booster_items = []
    booster_g_per_volume = 1.0 / booster_volume
    for name, (part_volume, part_centre, part_inertia) in volumes.items():
        for copy in range(counts[name]):
            turn = math.pi / 2.0 * copy
            radius = math.hypot(part_centre[0], part_centre[1])
            booster_items.append((part_volume * booster_g_per_volume, top_s + _BOOSTER_TOP_Z - part_centre[2],
                                  radius * math.cos(turn) if name == 'Fin Extender' else 0.0,
                                  radius * math.sin(turn) if name == 'Fin Extender' else 0.0,
                                  tuple(booster_g_per_volume * own
                                        for own in (part_inertia[2], part_inertia[0], part_inertia[1]))))
    motor = (_MOTOR_G, top_s + _MOTOR_S_FROM_TOP, 0.0, 0.0,
             (_MOTOR_G * 14.5 ** 2 / 2.0,) + (_MOTOR_G * (3.0 * 14.5 ** 2 + 114.0 ** 2) / 12.0,) * 2)
    # the crossflow: each plane's silhouette (the wing's top view with its tip fins; the side view with the yaw fin)
    assembly = load(os.path.join(_MODEL, 'booster.stl'))
    assembly = assembly[assembly[:, :, 2].max(1) <= _BOOSTER_TOP_Z + 0.5]  # without the booster-alone nose cone
    side_mask, side_low = silhouette(assembly, [1, 2])
    side_area = side_mask.sum() * _PIXEL_MM ** 2
    side_s = top_s + _BOOSTER_TOP_Z - ((side_mask.sum(0) * (side_low[1] + numpy.arange(side_mask.shape[1])
                                                               * _PIXEL_MM)).sum() / side_mask.sum())
    glider_side, glider_side_low = silhouette(glider, [1, 2])
    glider_side_area = glider_side.sum() * _PIXEL_MM ** 2
    glider_side_s = (glider_side.sum(1) * (glider_side_low[0] + numpy.arange(glider_side.shape[0]) * _PIXEL_MM)).sum() \
        / glider_side.sum() - nose
    plate = 1.17  # a flat plate's drag broadside
    top_area = area + 2.0 * fin_area * 100.0
    top_s_centre = (area * centroid + 2.0 * fin_area * 100.0 * tip_fin_s) / top_area
    crossflow_z = (plate * top_area + 1.2 * side_area) / (reference_area * 1e6)
    crossflow_z_s = (plate * top_area * top_s_centre + 1.2 * side_area * side_s) / (plate * top_area + 1.2 * side_area)
    edge_area = glider_side_area + fin_area * 100.0
    edge_s = (glider_side_area * glider_side_s + fin_area * 100.0 * yaw_fin_s) / edge_area
    crossflow_y = 1.2 * (edge_area + side_area) / (reference_area * 1e6)
    crossflow_y_s = (edge_area * edge_s + side_area * side_s) / (edge_area + side_area)
    # the control surfaces in the boost, about the stack's CG: symmetric tip fins (pitch), opposite (roll), the yaw fin
    symmetric = lattice.solve(-slope + numpy.where(lattice.names == 'fin', degree, 0.0)).lift - camber_loading
    middle_aft = (lattice.starts[:, 0] + lattice.ends[:, 0]) / 2.0
    middle_span = (lattice.starts[:, 1] + lattice.ends[:, 1]) / 2.0
    opposite = lattice.solve(-slope + numpy.where(lattice.names == 'fin', degree * numpy.sign(middle_span), 0.0)).lift \
        - camber_loading
    roll_fin = abs(2.0 * (opposite * middle_span).sum()) / degree  # newton-metres per pascal per radian
    rolling = lattice.solve(middle_span).lift  # a roll rate of 1 rad/s per m/s of airspeed
    roll_damping_moment = _RHO * abs((rolling * middle_span).sum())
    yaw_fin_force = yaw_slope * reference_area
    print('\nthe frame %.0f g balances by volume at %.1f mm; crossflow: wing plane %.1f at %.0f mm, edge-on %.1f at '
          '%.0f mm' % (_FRAME_G, frame_centre, crossflow_z, crossflow_z_s, crossflow_y, crossflow_y_s))
    for name, glider_g, booster_g, balance in _INSTANCES:
        payload_g = glider_g - _FRAME_G
        payload_s = (glider_g * balance - _FRAME_G * frame_centre) / payload_g
        block = payload_g * (40.0 ** 2 + 60.0 ** 2) / 12.0  # a 40 x 40 x 60 mm payload
        items = frame_items + [(payload_g, payload_s, 0.0, 0.0, (payload_g * 40.0 ** 2 / 6.0, block, block))]
        items += [(mass * booster_g, s_mm, lateral, vertical, tuple(booster_g * own for own in inertia))
                  for mass, s_mm, lateral, vertical, inertia in booster_items] + [motor]
        stack_g = sum(item[0] for item in items)
        centre = sum(item[0] * item[1] for item in items) / stack_g
        inertia = [sum(item[0] * (item[2] ** 2 + item[3] ** 2) + item[4][0] for item in items),
                   sum(item[0] * ((item[1] - centre) ** 2 + item[3] ** 2) + item[4][1] for item in items),
                   sum(item[0] * ((item[1] - centre) ** 2 + item[2] ** 2) + item[4][2] for item in items)]
        roll, pitch, yaw = (value * 1e-9 for value in inertia)  # g mm^2 to kg m^2
        cg = centre / 1000.0
        forcing = (moment0 + lift0 * (cg - reference) / chord) * lattice.area * chord / pitch
        pitch_fin = -2.0 * (symmetric * (cg - middle_aft)).sum() / degree  # reversed: ahead of the stack's CG
        yaw_fin = -yaw_fin_force * (cg - yaw_s / 1000.0)
        damping = (reference_area * (glider_slope * (cg - neutral / 1000.0) ** 2
                                     + fins_slope * (cg - (fin_root_s + fins_centre) / 1000.0) ** 2),
                   reference_area * (nose_slope * (cg - 0.073) ** 2 + yaw_slope * (cg - yaw_s / 1000.0) ** 2
                                     + fins_slope * (cg - (fin_root_s + fins_centre) / 1000.0) ** 2))
        print('%s: %.1f g at liftoff, CG %.1f mm (its payload at %.0f mm), margin %+.2f cal in the wing\'s plane, '
              '%+.2f cal edge-on' % (name, stack_g, centre, payload_s, (pitch_centre - centre) / _DIAMETER_MM,
                                     (yaw_centre - centre) / _DIAMETER_MM))
        print("  STACKS: mass_kg=%.4f, inertia_roll=%.2e, inertia_pitch=%.4f, inertia_yaw=%.4f, cn_alpha=(%.1f, %.1f), "
              "crossflow=(%.1f, %.1f), margin_cal=(%.2f, %.2f), crossflow_arm_cal=(%.2f, %.2f), motor_arm_m=%.3f, "
              "damping_m4=(%.1e, %.1e), pitch_forcing=%.4f, roll_damping=%.2f, fin_moment=(%.1e, %.2e, %.1e)" % (
                  stack_g / 1000.0, roll, pitch, yaw, pitch_slope, yaw_plane, crossflow_z, crossflow_y,
                  (pitch_centre - centre) / _DIAMETER_MM, (yaw_centre - centre) / _DIAMETER_MM,
                  (centre - crossflow_z_s) / _DIAMETER_MM, (centre - crossflow_y_s) / _DIAMETER_MM,
                  (top_s + _MOTOR_S_FROM_TOP - centre) / 1000.0, damping[0], damping[1], forcing,
                  (roll_damping_moment + 1.0e-4) / roll, roll_fin, pitch_fin, yaw_fin))
    booster_centre = sum(item[0] * item[1] for item in booster_items)
    second_version(mask, low, nose, span / 2.0, fin_edges, booster_centre, fin_root_s)
    return 0


if __name__ == '__main__':
    sys.exit(main())
