#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

The TMS-8 V2 glider's analysis (models/TMS-8/README.md), as tools/model_analysis.py's of V1
(models/TMS-8/v1/README.md): what V2's STL meshes (models/TMS-8/glider: Body, Lid, Fin; 63c89b8) and the operator's
facts of 2026-11-26 say about the glide and the boost of TMS-8A and TMS-8C, before any flight. numpy + PIL only.

  tools/model_analysis_v2.py              # every table of V1's analysis for V2, V1 and TMS-7 beside it

It imports model_analysis for the general functions (the silhouettes, the z-buffer, the mass properties, the vortex
lattice, Barrowman's fins) and the shared constants (the booster, the F15, the bore), and leaves V1's analysis as it
is: V2's geometry, fins, camber, masses and drag are this module's own. Beyond V1's tables:
* the polar trimmed: V2 glides with its elevons trailing edge up, so its drag due to lift is the trimmed loading's,
  by balance (the untrimmed polar, V1's way, printed beside it), and its 1-g stall is the trimmed lift at the angle
  its untrimmed lattice stalls at by V1's convention;
* the span efficiency of the total circulation per span position: V2's elevons share the wing's span;
* the glider's downwash on the booster's fins, for two rolls of the booster against the wing (the margins without it
  are V1's convention, and the profiles');
* the normal force that comes with a built-in moment at zero angle (tools/stack_dynamics' cn_zero), and the circle it
  turns 8A's path into;
* V1's stacks on the booster fins as measured;
* the checks the README quotes: the span efficiency by V1's fit and in the Trefftz plane, the body strip behind the
  wing's root cut, the trimmed stall by balance, the zero-angle loading's downwash at the booster fins, and how far
  the margins move with the tube seated at the bulkhead, the yaw fin's other shaft place, the elevons' roots at the
  survey prototype's |x| and a gram more booster.

The operator's facts (2026-11-26):
* "3 fins on back of body like for TMS-7", all three V2's Fin.stl, each on an MG90S: two elevons through the body's
  side windows, level with the wing, and the yaw fin through the top slot, their trailing edges at the tail. The wing
  tips carry "small sharklets", the Body's 3 mm kite-shaped plates.
* TMS-8A flies V2 with no servos and no board: its glide is passive at its fins' setting, with no endgame. Whether it
  carries the fins (fixed) is open, so it is computed both ways: the three fins fixed (at the setting that trims a
  lift coefficient of 0.3, and at neutral) and none. TMS-8C flies V2 with the three servos. TMS-8B keeps V1
  (tools/model_analysis.py).
* The balance is "approx in center": 172 mm, the 344 mm body's middle, for both; whatever depends on it is also given
  by balance, 150-190 mm.
* The weighings and the measured booster fins: _INSTANCES, _BOOSTER_FINS.

What the meshes cannot tell is a constant below with its reason: the fins' roots (_HEAD_MM) and hubs
(_SHAFT_FROM_END_MM), the frame's print density (V1's), the drag build-up's terms (V1's, on V2's measured areas).

Frames as model_analysis's: s is millimetres aft of the glider's nose along the stack, the glider mesh's y its
length (the nose at its smallest y), x its span, z up (the lid); the wing's flat bottom is the plane z 0.
"""
import copy
import math
import os
import sys

import numpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model_analysis  # noqa: E402
import render_model  # noqa: E402
import stack_dynamics  # noqa: E402

_PIXEL: float = model_analysis._PIXEL_MM
_GLIDER: str = os.path.join(model_analysis._MODEL, 'glider')  # V2's Body, Lid and Fin (63c89b8)
_WALL_MM: float = 30.0  # the body's outer half width: the 60 x 45 mm box with 1.5 mm walls, V1's too
_TOP_MM: float = 22.5  # the body's top skin over the wing's plane
_PLATE_MM: float = 232.3  # the sharklets' inner face: the wing's camber is read inside it
# an MG90S's head holds its fin this far beyond the skin its ears sit on (V1's convention: _TIP_ROOT_X, the pod's face
# at 198 + 16); V2's ears sit on the outer skin, so the elevons' roots are at |x| 46 and the yaw fin's at z 38.5
_HEAD_MM: float = 16.0
_PROTOTYPE_ROOT_MM: float = 34.0  # the survey prototype's elevon roots, |x| mm: the other end of the stand-off's check
_SHAFT_FROM_END_MM: float = 5.9  # the MG90S's shaft from its case's near end (V1's _TIP_HUB_Y: its pocket's rear - 5.9)
_SERVO_G: float = 13.4  # one MG90S
_SERVO_HEIGHT_MM: float = 28.5  # the MG90S's case, bottom to top: its mass at the middle
_EARS_MM: float = 16.0  # the MG90S's ears above its case's bottom: they sit on the skin
_SERVO_HEAD_CM2: float = 1.2  # an exposed MG90S head's drag area (V1's build-up: 2.4 cm^2 for its two tip servos)
_V1_HEADS: int = 3  # the servo heads in V1's boost CdA: the two tip servos' and the yaw servo's (in its remainder)
_BALANCE_MM: float = 172.0  # where both V2 gliders balance (the operator: "approx in center"); the moments' reference
_BALANCES: tuple = (150.0, 155.0, 160.0, 165.0, 170.0, 172.0, 175.0, 180.0, 185.0, 190.0)  # the tables by balance
_SETTINGS: tuple = (0.0, -5.0, -10.0, -15.0, -20.0)  # the elevons in the trim table, degrees, trailing edge up -
_TRIM_CL: float = 0.3  # the gliding lift coefficient fixed elevons are set for
_CIRCLE_MARGINS: tuple = (3.0, 5.0, 8.0)  # positive margins (cal) for 8A's circle under its fixed fins' normal force
# the 1-g stall's lift coefficient on the untrimmed lattice (V1's convention): the wing stalls at the angle of attack
# that reaches it, and trimmed the glider lifts less there
_STALL_CL: float = 0.8
# the angle V1's lattice reaches it at, degrees (tools/model_analysis.py's glide lines: lift 0.0586 at zero angle,
# 2.630 per radian)
_V1_STALL_DEG: float = math.degrees((_STALL_CL - 0.0586) / 2.630)
_LIFTS: numpy.ndarray = numpy.arange(0.10, 0.80, 0.0025)  # the lift coefficients the trimmed polar scans
# (name, the glider as flown with its lid g, the booster without its motor g, its fins: 'servos', 'fixed' or None):
# the operator's weighings of 2026-11-26; 8A's electronics are the ones it flew before (Luckfox, camera, logger,
# battery); 8C's 249 g carries the battery, the three MG90S, the three fins and its electronics
_INSTANCES: tuple = (('TMS-8A', 180.8, 135.0, 'fixed'), ('TMS-8A finless', 180.8, 135.0, None),
                     ('TMS-8C', 249.0, 136.5, 'servos'))
# the booster's four fins, mm: span from the tube, root chord, tip chord, the tip's leading edge behind the root's --
# measured by the operator on the real booster (V1's and V2's), 2026-11-26: the trailing edge straight and unswept,
# the outer front cut, taken as a full-span trapezoid; the STL's fin with the Extender beside it
_BOOSTER_FINS: tuple = (93.0, 98.0, 70.0, 28.0)
_STL_BOOSTER_FINS: tuple = (85.0, 99.5, 69.0, 30.5)
_BOOSTER_SPANS: tuple = (93.0, 150.0, 180.0, 220.0, 260.0, 300.0)  # the margin by booster fin span, mm
_BALLASTS: tuple = (50.0, 100.0, 150.0, 200.0, 250.0)  # nose ballast, g
_BALLAST_S_MM: float = 15.0  # where nose ballast sits: the solid nose block's front (V1's table: ~16 mm)
_FRAMES: tuple = (100.0, 110.0, 130.0, 140.0)  # Body + Lid masses to try against the estimate, g
# the body's cavity front (its sections at x 0): to s 55 the nose is solid up to 1.5 mm over the wing's plane under a
# 7-8 mm hollow; from 55 the 1.5 mm skins enclose the payload's space, 43 mm wide there. The payload's centre can sit no
# further forward, but for what fits the hollow
_CAVITY_MM: float = 55.0
# the downwash's grid over a booster fin: the + fins' points this far off the wake's plane (the wing's trailing legs at
# z 0, the elevons' at -2 mm), where the field is smooth over as much, so as far apart along the span; along the chord,
# where it varies slowly, a few (the average within 0.003 of a grid twice as fine either way)
_WAKE_MM: float = 5.0
_CHORDWISE: int = 4
_SKIN: float = 0.006  # skin friction on a printed surface at Re ~2e5 (V1's build-up), its bracket 0.005-0.007
_FORM: float = 1.1  # the friction's form factor (V1's build-up)
_BASE_CD: float = 0.12  # a blunt base's drag coefficient on its own area (V1's build-up)
# V1's build-up's fixed term (model_analysis.glide), the yaw servo's exposed head among it (V1 counted its two tip
# servos' heads apart): a glider with no servos has the rest
_REMAINDER_CM2: float = 1.5
_V1_CDA_M2: float = 0.0031  # V1's stack in the boost (models/TMS-8/v1/README.md): V2's is V1's plus the differences
_NU: float = 1.5e-5  # air's kinematic viscosity at sea level, m^2/s
_V1_POCKET: tuple = (181.8, 197.95, 263.8, 287.2, -6.3, 6.3)  # V1's tip pods' servo pockets: |x|, s, z, mm
# tools/stack_dynamics.STACKS' names, by the stacks' labels
_PROFILES: dict = {'TMS-8A': 'tms8a_v2', 'TMS-8A at neutral': 'tms8a_v2_neutral', 'TMS-8A finless': 'tms8a_v2_finless',
                   'TMS-8C': 'tms8c_v2'}
# V1's tip fins' pitch power about 165 mm as a moment, m^3 per radian: the coefficient x the area x the mean chord
# (tools/model_analysis.py: -0.120 on 812.2 cm^2 and 225.2 mm)
_V1_TIP_FIN_M3: float = -0.120 * 0.08122 * 0.2252
# V1's glider in the boost's wing plane: its slope per radian on the tube's area and its neutral point, mm
# (tools/model_analysis.py's "wing plane" line); its yaw fin's centre of pressure ahead of the hub, mm (its 4.9)
_V1_GLIDER: tuple = (154.2, 207.4)
_V1_YAW_AHEAD_MM: float = 4.9


def outline(glider: numpy.ndarray) -> dict:
    """
    The glider's top view, as model_analysis.main() measures V1's: the silhouette of Body + Lid.

    Returns:
        mask, low (its origin), across (each row's x), nose, length, span; per row its chord and its leading and
        trailing edge (mm from the nose, NaN off the glider); the area (mm^2), its centroid, the mean aerodynamic
        chord and its leading edge (mm from the nose).
    """
    nose = glider[:, :, 1].min()
    mask, low = model_analysis.silhouette(glider, [0, 1])
    chord_axis = low[1] + numpy.arange(mask.shape[1]) * _PIXEL
    chords = mask.sum(1) * _PIXEL
    filled = mask.any(1)
    leading = numpy.where(filled, chord_axis[numpy.argmax(mask, 1)] - nose, numpy.nan)
    trailing = numpy.where(filled, chord_axis[mask.shape[1] - 1 - numpy.argmax(mask[:, ::-1], 1)] - nose, numpy.nan)
    return {'mask': mask, 'low': low, 'across': low[0] + numpy.arange(mask.shape[0]) * _PIXEL, 'nose': nose,
            'length': glider[:, :, 1].max() - nose, 'span': glider[:, :, 0].max() * 2.0, 'chords': chords,
            'leading': leading, 'trailing': trailing, 'area': mask.sum() * _PIXEL ** 2,
            'centroid': (mask.sum(0) * chord_axis).sum() / mask.sum() - nose,
            'mean_chord': (chords ** 2).sum() / chords.sum(),
            'mean_leading': (chords * numpy.nan_to_num(leading)).sum() / chords.sum()}


def planform_part(plan: dict, inner: float, outer: float) -> tuple:
    """The planform between |x| `inner` and `outer` mm: (area mm^2, the mean chord, its leading edge, its |x|)."""
    rows = (numpy.abs(plan['across']) > inner) & (numpy.abs(plan['across']) <= outer)
    chords = plan['chords'][rows]
    return (chords.sum() * _PIXEL, (chords ** 2).sum() / chords.sum(),
            (chords * numpy.nan_to_num(plan['leading'][rows])).sum() / chords.sum(),
            (chords * numpy.abs(plan['across'][rows])).sum() / chords.sum())


def edge_line(plan: dict, edge: str, inner: float, outer: float) -> tuple:
    """A straight line fitted to the 'leading' or 'trailing' edge, `inner` < x < `outer`: (s at x 0, ds/dx)."""
    rows = (plan['across'] > inner) & (plan['across'] < outer)
    slope, intercept = numpy.polyfit(plan['across'][rows], plan[edge][rows], 1)
    return intercept, slope


def sections(top: numpy.ndarray, bottom: numpy.ndarray, low: numpy.ndarray, nose: float, stations: tuple) -> list:
    """
    The wing's section at each span station x, from the z-buffers: (x, chord, the thickness's maximum, where it is
    first reached (fraction of the chord), the trailing edge's thickness, the chord line's tilt (degrees, trailing
    edge up +), the camber off the chord line (mm) and where it peaks), the mean line being (top + bottom) / 2.
    """
    rows = []
    for station in stations:
        column = int(round((station - low[0]) / _PIXEL - 0.5))
        solid = numpy.nonzero(numpy.isfinite(top[column]) & numpy.isfinite(bottom[column]))[0]
        upper, lower = top[column, solid[0]:solid[-1] + 1], bottom[column, solid[0]:solid[-1] + 1]
        aft = low[1] + (numpy.arange(solid[0], solid[-1] + 1) + 0.5) * _PIXEL - nose
        thickness, middle = upper - lower, (upper + lower) / 2.0
        chord = aft[-1] - aft[0]
        tilt = (middle[-2] - middle[0]) / (aft[-2] - aft[0])
        camber = middle - middle[0] - tilt * (aft - aft[0])
        rows.append((station, chord, thickness.max(), numpy.argmax(thickness > thickness.max() - 0.05) / len(aft),
                     thickness[-2], math.degrees(math.atan(tilt)), camber.max(), numpy.argmax(camber) / len(aft)))
    return rows


def trailing_base(top: numpy.ndarray, bottom: numpy.ndarray, low: numpy.ndarray, inner: float, outer: float) -> float:
    """The blunt trailing edge's base, mm^2: each column's thickness a pixel ahead of its edge, inner < |x| < outer."""
    across = low[0] + (numpy.arange(top.shape[0]) + 0.5) * _PIXEL
    solid = numpy.isfinite(top) & numpy.isfinite(bottom)
    last = top.shape[1] - 1 - numpy.argmax(solid[:, ::-1], 1)
    thickness = (top - bottom)[numpy.arange(top.shape[0]), numpy.maximum(last - 1, 0)]
    rows = (numpy.abs(across) > inner) & (numpy.abs(across) < outer) & solid.any(1)
    return float(numpy.nansum(thickness[rows])) * _PIXEL


def openings(body: numpy.ndarray, nose: float) -> tuple:
    """
    The servos' openings behind the lid, from the Body's vertices (mm from the nose): the side windows in the walls
    (front, rear, half height about z 0) and the yaw slot in the top skin (front, rear, half width).
    """
    points = numpy.unique(body.reshape(-1, 3).round(3), axis=0)
    aft = points[:, 1] - nose
    behind = (aft > 280.0) & (aft < 330.0)  # behind the lid (it ends at 287), ahead of the tail's chamfered flats
    wall = points[behind & (numpy.abs(numpy.abs(points[:, 0]) - _WALL_MM) < 0.01) & (numpy.abs(points[:, 2]) < 10.0)]
    skin = points[behind & (numpy.abs(points[:, 2] - _TOP_MM) < 0.01) & (numpy.abs(points[:, 0]) < 10.0)]
    return ((wall[:, 1].min() - nose, wall[:, 1].max() - nose, numpy.abs(wall[:, 2]).max()),
            (skin[:, 1].min() - nose, skin[:, 1].max() - nose, numpy.abs(skin[:, 0]).max()))


def rear(body: numpy.ndarray, nose: float, tail: float) -> tuple:
    """
    The rear bore and face: (the bore's radius, its depth to the bulkhead, the body's rear face, its octagon with the
    bore open, mm and mm^2): the radius most of the tail face's vertices share, the bulkhead's rear-facing facets; the
    sharklets' rear edges are not the body's.
    """
    points = numpy.unique(body.reshape(-1, 3).round(3), axis=0)
    radii, counts = numpy.unique(numpy.hypot(points[:, 0], points[:, 2])[numpy.abs(points[:, 1] - tail) < 0.01]
                                 .round(2), return_counts=True)
    radius = radii[numpy.argmax(counts)]
    cross = numpy.cross(body[:, 1] - body[:, 0], body[:, 2] - body[:, 0])
    area = 0.5 * numpy.linalg.norm(cross, axis=1)
    backward = cross[:, 1] / numpy.maximum(2.0 * area, 1e-12) > 0.99
    centre = body.mean(1)
    inside = backward & (numpy.hypot(centre[:, 0], centre[:, 2]) < radius) & (centre[:, 1] - nose > 300.0)
    face = backward & (numpy.abs(body[:, :, 1] - tail) < 0.01).all(1) & (
        numpy.abs(body[:, :, 0]) < _WALL_MM + 0.5).all(1)
    return radius, tail - centre[inside, 1].max(), area[face].sum() + math.pi * radius ** 2


def plates(body: numpy.ndarray, nose: float) -> tuple:
    """One sharklet (the right): (side area mm^2, its centroid s, height top to bottom, thickness, its first s, mm)."""
    plate = body[(body[:, :, 0] >= _PLATE_MM - 0.05).all(1)]
    mask, low = model_analysis.silhouette(plate, [1, 2])
    centroid = (mask.sum(1) * (low[0] + numpy.arange(mask.shape[0]) * _PIXEL)).sum() / mask.sum() - nose
    return (mask.sum() * _PIXEL ** 2, centroid, numpy.ptp(plate[:, :, 2]), numpy.ptp(plate[:, :, 0]),
            plate[:, :, 1].min() - nose)


def _nearest(facets: numpy.ndarray, axis: int, sign: float) -> numpy.ndarray:
    """The nearest facet's index per pixel seen from `sign` x infinity along `axis` (-1 for none): a facet z-buffer."""
    others = [index for index in range(3) if index != axis]
    points, depth = facets[:, :, others], facets[:, :, axis] * sign
    low = points.reshape(-1, 2).min(0) - 1.0
    size = numpy.ceil((points.reshape(-1, 2).max(0) + 1.0 - low) / _PIXEL).astype(int) + 1
    best = numpy.full(size, -numpy.inf)
    nearest = numpy.full(size, -1)
    centres = (low[0] + (numpy.arange(size[0]) + 0.5) * _PIXEL, low[1] + (numpy.arange(size[1]) + 0.5) * _PIXEL)
    for index, ((u0, v0), (u1, v1), (u2, v2)) in enumerate(points):
        determinant = (v1 - v2) * (u0 - u2) + (u2 - u1) * (v0 - v2)
        if abs(determinant) < 1e-9:
            continue
        columns = slice(max(0, int((min(u0, u1, u2) - low[0]) / _PIXEL)), int((max(u0, u1, u2) - low[0]) / _PIXEL) + 1)
        rows = slice(max(0, int((min(v0, v1, v2) - low[1]) / _PIXEL)), int((max(v0, v1, v2) - low[1]) / _PIXEL) + 1)
        u, v = numpy.meshgrid(centres[0][columns], centres[1][rows], indexing='ij')
        first = ((v1 - v2) * (u - u2) + (u2 - u1) * (v - v2)) / determinant
        second = ((v2 - v0) * (u - u2) + (u0 - u2) * (v - v2)) / determinant
        inside = (first >= 0) & (second >= 0) & (first + second <= 1)
        height = numpy.where(inside, first * depth[index, 0] + second * depth[index, 1]
                             + (1 - first - second) * depth[index, 2], -numpy.inf)
        nearer = height > best[columns, rows]
        best[columns, rows] = numpy.where(nearer, height, best[columns, rows])
        nearest[columns, rows] = numpy.where(nearer, index, nearest[columns, rows])
    return nearest


def wetted(facets: numpy.ndarray, nose: float, bore_radius: float, pockets: tuple = ()) -> float:
    """
    The outside's area, mm^2: each facet counted by the share of it seen from the axis direction its normal faces most
    (_nearest per direction), less the rear bore, the body's inside seen through its openings and `pockets` (boxes of
    |x|, s and z, mm). On V1 it reads 1,731 cm^2 against the README's 1,775: ~2.5 % low, the same on both.
    """
    cross = numpy.cross(facets[:, 1] - facets[:, 0], facets[:, 2] - facets[:, 0])
    area = 0.5 * numpy.linalg.norm(cross, axis=1)
    normal = cross / numpy.maximum(2.0 * area, 1e-12)[:, None]
    facing = numpy.argmax(numpy.abs(normal), 1)
    sign = numpy.sign(normal[numpy.arange(len(facets)), facing])
    seen = numpy.zeros(len(facets))
    for axis in range(3):
        for direction in (-1.0, 1.0):
            nearest = _nearest(facets, axis, direction)
            pixels = numpy.bincount(nearest[nearest >= 0], minlength=len(facets)) * _PIXEL ** 2
            mine = (facing == axis) & (sign == direction)
            projected = area * numpy.abs(normal[:, axis])
            seen[mine] = numpy.minimum(1.0, pixels[mine] / numpy.maximum(projected[mine], 1e-9))
    aft = facets[:, :, 1] - nose
    in_bore = ((aft > 318.0) & (numpy.hypot(facets[:, :, 0], facets[:, :, 2]) < bore_radius + 0.05)).all(1)
    inside = ((numpy.abs(facets[:, :, 0]) < _WALL_MM - 1.45) & (numpy.abs(facets[:, :, 2]) < _TOP_MM - 1.45)
              & (aft > 54.0) & (aft < 318.5)).all(1)
    centre = facets.mean(1)
    for inner, outer, front, back, low, high in pockets:
        inside |= ((numpy.abs(centre[:, 0]) > inner) & (numpy.abs(centre[:, 0]) < outer) & (centre[:, 1] - nose > front)
                   & (centre[:, 1] - nose < back) & (centre[:, 2] > low) & (centre[:, 2] < high))
    return float((area * seen)[~in_bore & ~inside].sum())


def frontal(facets: numpy.ndarray) -> float:
    """The area seen from ahead (along the mesh's y), mm^2."""
    mask, _ = model_analysis.silhouette(facets, [0, 2])
    return mask.sum() * _PIXEL ** 2


def fin_base(fin: numpy.ndarray) -> float:
    """
    A fin's blunt rear faces beyond its root (z >= 0, fin_planform's exposed part) seen from behind, mm^2: its trailing
    edge (both fins' 4 mm thick at the blade's root, 2 at the tip) and the root block's rear.
    """
    cross = numpy.cross(fin[:, 1] - fin[:, 0], fin[:, 2] - fin[:, 0])
    rear_facing = (cross[:, 1] > 0.9 * numpy.linalg.norm(cross, axis=1)) & (fin.mean(1)[:, 2] >= 0.0)
    return float(0.5 * cross[rear_facing, 1].sum())


def standing_fin(area_cm2: float, span_mm: float) -> float:
    """
    A fin standing on the body, edge-on: its normal-force slope per radian on the tube's area, V1's formula (its image
    in the body doubling its aspect ratio, the body's half height under it adding the interference).
    """
    ratio = 2.0 * span_mm ** 2 / (area_cm2 * 100.0)
    return 2.0 * math.pi * ratio / (2.0 + math.sqrt(ratio ** 2 + 4.0)) * area_cm2 / (
        math.pi * (model_analysis._DIAMETER_MM / 20.0) ** 2) * (1.0 + _TOP_MM / (span_mm + _TOP_MM))


def hub(front: float, rear_end: float, hub_to_trailing: float, length: float) -> float:
    """
    An MG90S's shaft in an opening from `front` to `rear_end` (mm from the nose): of its two places, _SHAFT_FROM_END_MM
    from either end, the one that puts the fin's trailing edge nearest the tail (the operator: "as for TMS-7").
    """
    return min((front + _SHAFT_FROM_END_MM, rear_end - _SHAFT_FROM_END_MM),
               key=lambda place: abs(place + hub_to_trailing - length))


def elevon_parts(fin_edges: list, hub_s: float, root_x: float) -> list:
    """Both elevons as lattice surfaces: V2's fin spanning outboard from `root_x`, its chord about the shaft at `hub_s`
    (mm), level: model_analysis._LEVEL_M under the wing's plane, off its wake's."""
    spans = numpy.array([sample[0] for sample in fin_edges])
    parts = []
    for side in (-1.0, 1.0):
        positions = side * (root_x + spans)
        order = numpy.argsort(positions)
        parts.append(('fin', positions[order] / 1000.0,
                      (hub_s + numpy.array([sample[1] for sample in fin_edges]))[order] / 1000.0,
                      (hub_s + numpy.array([sample[2] for sample in fin_edges]))[order] / 1000.0, 8,
                      model_analysis._LEVEL_M))
    return parts


def without_fins(lattice: model_analysis.Lattice, wing: tuple) -> model_analysis.Lattice:
    """
    `lattice` less its fins' panels: a panel's influence on another is the pair's alone, so the wing's block of the
    whole lattice's influences is the wing-alone lattice's, without building it again.
    """
    bare = copy.copy(lattice)
    keep = lattice.names == 'wing'
    bare.starts, bare.ends, bare.controls, bare.names, bare.width = (
        values[keep] for values in (lattice.starts, lattice.ends, lattice.controls, lattice.names, lattice.width))
    bare.influence = lattice.influence[numpy.ix_(keep, keep)]
    bare.area = model_analysis.Lattice._areas([wing])
    bare.lift = numpy.zeros(keep.sum())
    return bare


def fourier(lattice: model_analysis.Lattice, span: float) -> numpy.ndarray:
    """
    The matrix that takes a loading (per-panel lift) to the 19 Fourier terms of its spanwise distribution, V1's fit
    (model_analysis.Lattice.span_efficiency) of the total circulation per span position: the span cut at every
    strip's edges, each piece carrying the circulation of every strip over it, so the elevons' adds to the wing's
    where the two share the span, as the Trefftz plane sees them. V1's fit takes each strip at its own station: V2's
    elevons, inside the wing's span, would interleave with the wing's strips; where no surfaces overlap (V1's tip fins
    outboard of its wing) the two fits are one.
    """
    edges = numpy.stack([lattice.starts[:, 1], lattice.ends[:, 1]], 1)
    cuts = numpy.unique(numpy.round(edges, 9))
    low, high = cuts[:-1], cuts[1:]
    overlap = numpy.clip(numpy.minimum(high[:, None], edges[None, :, 1])
                         - numpy.maximum(low[:, None], edges[None, :, 0]), 0.0, None)
    covered = overlap.sum(1) > 0.0  # a gap between surfaces is no station, as in V1's fit
    spread = (overlap / ((high - low)[:, None] * lattice.width[None, :]))[covered]
    angle = numpy.arccos(numpy.clip(-(low + high)[covered] / span, -1.0, 1.0))
    return numpy.linalg.pinv(numpy.array([numpy.sin((order + 1) * angle) for order in range(19)]).T) @ spread


def efficiency(terms: numpy.ndarray) -> float:
    """The span efficiency of a spanwise distribution from its Fourier terms (V1's)."""
    return 1.0 / (1.0 + sum((order + 1) * (terms[order] / terms[0]) ** 2 for order in range(1, len(terms))))


def trefftz(lattice: model_analysis.Lattice, loading: numpy.ndarray, span: float) -> float:
    """
    The span efficiency of a loading (per-panel lift) from its induced drag in the Trefftz plane, the check on
    fourier's fit: every panel's trailing legs as 2-D vortices, the downwash they induce at each panel's middle;
    `span` in metres.
    """
    circulation = loading / lattice.width
    middle = (lattice.starts[:, 1] + lattice.ends[:, 1]) / 2.0
    heights = lattice.starts[:, 2]
    wash = numpy.zeros(len(circulation))
    for legs, sign in ((lattice.starts[:, 1], 1.0), (lattice.ends[:, 1], -1.0)):
        across = middle[:, None] - legs[None, :]
        square = across ** 2 + (heights[:, None] - heights[None, :]) ** 2
        wash += (sign * circulation[None, :] * across / (2.0 * math.pi * numpy.where(square < 1e-12, numpy.inf,
                                                                                    square))).sum(1)
    drag = 0.5 * (circulation * wash * lattice.width).sum()
    return 2.0 * (circulation * lattice.width).sum() ** 2 / (math.pi * span ** 2 * abs(drag))


def glide_lattice(plan: dict, surfaces: tuple, lattice: model_analysis.Lattice, wing: tuple) -> dict:
    """
    The glide's vortex lattice: the wing as V1's (model_analysis.wing_part: the silhouette's chord at 199 stations, 16
    chordwise panels; the body strip behind the wing's root lifts as a plate: cut, the neutral point moves 0.9 mm and
    the lift 2 %) and its fins, the camber in the boundary condition, read from the z-buffers clamped to each strip's
    own chord: past V2's 4 mm blunt trailing edge the z-buffer is empty, and V1's unclamped +-2 mm read would see a
    16-26 degree droop on the last panel. V1's own analysis keeps its read (0.7 mm edge, at most 0.09 off).

    Returns:
        the lattice, the coefficients about _BALANCE_MM on the silhouette's mean chord (lift0, moment0 at zero angle;
        the slopes per radian of angle, lift_slope and moment_slope, and of the elevons, fin_lift and fin_moment), the
        neutral point (mm), the spanwise fit (fourier) and the span efficiency of the angle's loading, the elevons' roll
        power and their loading's centre (mm), and the loadings per panel the trim and the boost read: the camber's,
        an angle's per degree, the elevons' symmetric and opposite per degree, a roll rate's.
    """
    top, bottom, surface_low = surfaces
    nose = plan['nose']
    across, aft = lattice.controls[:, 1] * 1000.0, lattice.controls[:, 0] * 1000.0

    def camber(span_mm: numpy.ndarray, aft_mm: numpy.ndarray) -> numpy.ndarray:
        """The mean line's height (mm) at the span stations `span_mm`, `aft_mm` from the nose (0 off the wing)."""
        column = numpy.clip(numpy.round((numpy.abs(span_mm) - surface_low[0]) / _PIXEL - 0.5).astype(int), 0,
                            top.shape[0] - 1)
        row = numpy.clip(numpy.round((aft_mm + nose - surface_low[1]) / _PIXEL - 0.5).astype(int), 0, top.shape[1] - 1)
        middle = (top[column, row] + bottom[column, row]) / 2.0
        return numpy.where(numpy.isnan(middle), 0.0, middle)

    leading, trailing = numpy.array(wing[2]) * 1000.0, numpy.array(wing[3]) * 1000.0
    strip = numpy.minimum(numpy.arange(len(lattice.names)) // 16, len(leading) - 2)  # the wing's panels come first
    ahead = numpy.maximum(aft - 2.0, (leading[strip] + leading[strip + 1]) / 2.0 + 0.3)
    behind = numpy.minimum(aft + 2.0, (trailing[strip] + trailing[strip + 1]) / 2.0 - 0.3)
    on_wing = (lattice.names == 'wing') & (numpy.abs(across) > _WALL_MM) & (numpy.abs(across) < _PLATE_MM)
    slope = numpy.where(on_wing, (camber(across, behind) - camber(across, ahead)) / numpy.maximum(behind - ahead, 0.5),
                        0.0)
    chord, reference, degree = plan['mean_chord'] / 1000.0, _BALANCE_MM / 1000.0, math.radians(1.0)
    is_fin = lattice.names == 'fin'
    middle_aft = (lattice.starts[:, 0] + lattice.ends[:, 0]) / 2.0
    middle_span = (lattice.starts[:, 1] + lattice.ends[:, 1]) / 2.0
    # one factorisation for every case, as Lattice.solve's: at zero angle, at 1 degree, the elevons 1 degree each way
    # and opposite, and a roll rate of 1 rad/s per m/s of airspeed
    cases = numpy.stack([-slope, degree - slope, numpy.where(is_fin, degree, 0.0) - slope,
                         numpy.where(is_fin, degree * numpy.sign(middle_span), 0.0) - slope, middle_span], 1)
    loads = numpy.linalg.solve(lattice.influence, -numpy.sin(cases)) * lattice.width[:, None]

    def coefficients(case: int) -> tuple:
        """A case's lift and moment coefficients about the reference (Lattice.coefficients)."""
        lattice.lift = loads[:, case]
        return lattice.coefficients(reference, chord)

    (lift0, moment0), (lift1, moment1), (lift_fin, moment_fin) = (coefficients(case) for case in range(3))
    camber_loading = loads[:, 0]
    angle, symmetric, opposite = (loads[:, case] - camber_loading for case in (1, 2, 3))
    lift_slope, moment_slope = (lift1 - lift0) / degree, (moment1 - moment0) / degree
    terms = fourier(lattice, plan['span'] / 1000.0)
    return {'lattice': lattice, 'lift0': lift0, 'moment0': moment0, 'lift_slope': lift_slope,
            'moment_slope': moment_slope, 'fin_lift': (lift_fin - lift0) / degree,
            'fin_moment': (moment_fin - moment0) / degree,
            'neutral': (reference - moment_slope / lift_slope * chord) * 1000.0,
            'fourier': terms, 'efficiency': efficiency(terms @ angle),
            'camber': camber_loading, 'angle': angle, 'symmetric': symmetric, 'opposite': opposite,
            'rolling': loads[:, 4],
            'roll_power': 2.0 * (opposite * middle_span).sum() / (lattice.area * plan['span'] / 1000.0) / degree,
            'fin_centre': (symmetric * middle_aft).sum() / symmetric.sum() * 1000.0 if is_fin.any() else 0.0,
            'middle_aft': middle_aft, 'middle_span': middle_span, 'chord': chord}


def trim(glide: dict, balance: float, setting: float) -> float:
    """The lift coefficient the glider settles at, balanced at `balance` mm, the elevons at `setting` degrees."""
    arm = (balance - _BALANCE_MM) / 1000.0 / glide['chord']
    setting = math.radians(setting)
    alpha = -(glide['moment0'] + glide['fin_moment'] * setting + arm * (glide['lift0'] + glide['fin_lift'] * setting)) \
        / (glide['moment_slope'] + arm * glide['lift_slope'])
    return glide['lift0'] + glide['lift_slope'] * alpha + glide['fin_lift'] * setting


def trim_setting(glide: dict, balance: float, lift: float) -> tuple:
    """The elevon setting and the angle of attack (degrees) that trim `lift` balanced at `balance` mm."""
    arm = (balance - _BALANCE_MM) / 1000.0 / glide['chord']
    matrix = numpy.array([[glide['lift_slope'], glide['fin_lift']],
                          [glide['moment_slope'] + arm * glide['lift_slope'],
                           glide['fin_moment'] + arm * glide['fin_lift']]])
    alpha, setting = numpy.linalg.solve(matrix, numpy.array([lift - glide['lift0'],
                                                             -(glide['moment0'] + arm * glide['lift0'])]))
    return math.degrees(setting), math.degrees(alpha)


def trim_angle(glide: dict, balance: float, alpha: float) -> tuple:
    """
    The elevon setting (degrees) and the lift coefficient that trim the angle of attack `alpha` degrees balanced at
    `balance` mm: the trim line at an angle, as the 1-g stall takes it (the wing stalls at an angle, not at a lift).
    """
    arm = (balance - _BALANCE_MM) / 1000.0 / glide['chord']
    alpha = math.radians(alpha)
    setting = -(glide['moment0'] + arm * glide['lift0'] + (glide['moment_slope'] + arm * glide['lift_slope']) * alpha) \
        / (glide['fin_moment'] + arm * glide['fin_lift'])
    return math.degrees(setting), glide['lift0'] + glide['lift_slope'] * alpha + glide['fin_lift'] * setting


def zero_lift_drag(area_m2: float, wetted_cm2: float, base_cm2: float, bluff_cm2: float, skin: float = _SKIN) -> float:
    """
    The zero-lift drag coefficient on `area_m2`: model_analysis.glide's build-up on V2's measured areas -- friction on
    `wetted_cm2`, _BASE_CD on `base_cm2` of blunt bases, `bluff_cm2` of servo heads and V1's remainder -- calibrated on
    TMS-7.
    """
    return (skin * _FORM * wetted_cm2 + _BASE_CD * base_cm2 + bluff_cm2) * model_analysis._DRAG_CALIBRATION \
        / (area_m2 * 1e4)


def polar(glide: dict, span: float, zero_lift: float, suction: float = 0.5) -> tuple:
    """
    The untrimmed polar, V1's (model_analysis.glide: every surface at one angle), for reference: the drag due to lift
    K CL^2 with `suction` of the leading edge's suction kept (0.5: halfway between full and none, as V1's).

    Returns:
        (K, K with full suction, K with none, the best L/D, its lift coefficient), on the lattice's area.
    """
    full = 1.0 / (math.pi * glide['efficiency'] * (span / 1000.0) ** 2 / glide['lattice'].area)
    none = 1.0 / glide['lift_slope']
    factor = none + suction * (full - none)
    return factor, full, none, 1.0 / (2.0 * math.sqrt(factor * zero_lift)), math.sqrt(zero_lift / factor)


def trimmed(glide: dict, span: float, balance: float, lift: float) -> tuple:
    """
    The glider trimmed at the lift coefficient `lift`, balanced at `balance` mm: (the elevons' setting and the angle of
    attack that trim it, degrees (trim_setting); the span efficiency of that loading, the camber's, the angle's and the
    elevons' together; its drag due to lift with full leading-edge suction, CL^2 / (pi e AR), and with none, each
    surface's lift tilted back by its own angle: the wing's by alpha, the elevons' by alpha and their setting).
    """
    setting, alpha = trim_setting(glide, balance, lift)
    lattice = glide['lattice']
    loading = glide['camber'] + glide['angle'] * alpha + glide['symmetric'] * setting
    is_fin = lattice.names == 'fin'
    wing_lift, fin_lift = (2.0 * loading[part].sum() / lattice.area for part in (~is_fin, is_fin))
    spanwise = efficiency(glide['fourier'] @ loading)
    full = (wing_lift + fin_lift) ** 2 / (math.pi * spanwise * (span / 1000.0) ** 2 / lattice.area)
    none = wing_lift * math.tan(math.radians(alpha)) + fin_lift * math.tan(math.radians(alpha + setting))
    return setting, alpha, spanwise, full, none


def trimmed_polar(glide: dict, span: float, zero_lift: float, balance: float, suction: float = 0.5,
                  lifts: numpy.ndarray = _LIFTS) -> tuple:
    """
    The trimmed polar balanced at `balance` mm: the drag coefficient at each of `lifts`, the drag due to lift `suction`
    of the way from none to full leading-edge suction (0.5: V1's halfway), and the best L/D: (the drags, the best L/D,
    its lift coefficient, its elevons' setting, its alpha, its span efficiency). A single lift coefficient is fixed
    elevons': they glide at that one.
    """
    cases = [trimmed(glide, span, balance, lift) for lift in lifts]
    drags = numpy.array([zero_lift + none + suction * (full - none) for _, _, _, full, none in cases])
    best = int(numpy.argmax(lifts / drags))
    return (drags, lifts[best] / drags[best], lifts[best]) + cases[best][:3]


def speed(area_m2: float, grams: float, lift: float) -> float:
    """The 1-g speed (m/s) of `grams` at the lift coefficient `lift` on `area_m2`."""
    return math.sqrt(2.0 * grams / 1000.0 * 9.81 / (model_analysis._RHO * area_m2 * lift))


def downwash(glide: dict, root_s: float, fin: tuple) -> tuple:
    """
    The glider's downwash over the booster's fins in the boost, d epsilon / d alpha: its lattice's horseshoes
    (model_analysis._segments) at the angle's loading, the flow they induce normal to a fin, averaged over its planform
    by area (`fin`: span from the tube, root and tip chords, the tip's leading edge set back, mm; its root's leading
    edge at `root_s`), against the free stream's. For two rolls of the booster's four fins against the wing: two in the
    wing's plane (+: they carry the wing plane's force, sitting in its wake, read _WAKE_MM over and under it) and all
    four at 45 deg (x: each carries half, the sidewash taking part back). The loading is symmetric and its wake nearly
    so about its plane, so one fin of each set tells. Returns (+, x).
    """
    lattice = glide['lattice']
    circulation = glide['angle'] / lattice.width  # per unit speed, the 1-degree angle's
    span, root, tip, setback = fin
    spanwise = int(math.ceil(span / _WAKE_MM))
    out, along = (grid.ravel() for grid in numpy.meshgrid((numpy.arange(spanwise) + 0.5) / spanwise,
                                                         (numpy.arange(_CHORDWISE) + 0.5) / _CHORDWISE, indexing='ij'))
    chord = root + (tip - root) * out
    aft = (root_s + setback * out + along * chord) / 1000.0
    reach = (model_analysis._DIAMETER_MM / 2.0 + span * out) / 1000.0
    downstream = numpy.array([1e6, 0.0, 0.0])
    legs = ((lattice.starts + downstream, lattice.starts), (lattice.starts, lattice.ends),
            (lattice.ends, lattice.ends + downstream))
    ratios = []
    for roll, heights in ((0.0, (-_WAKE_MM, _WAKE_MM)), (math.pi / 4.0, (0.0,))):
        normal = numpy.array([0.0, -math.sin(roll), math.cos(roll)])
        flow = numpy.zeros(len(aft))
        for height in heights:
            points = numpy.stack([aft, reach * math.cos(roll), reach * math.sin(roll) + height / 1000.0], 1)
            for begin in range(0, len(points), 256):  # in chunks: each holds (points, panels, 3) velocities
                velocity = sum(model_analysis._segments(points[begin:begin + 256], first, second)
                               for first, second in legs)
                flow[begin:begin + 256] += (velocity * circulation[None, :, None]).sum(1) @ normal / len(heights)
        ratios.append(-(flow * chord).sum() / (chord.sum() * math.cos(roll) * math.sin(math.radians(1.0))))
    return tuple(ratios)


def stack(context: dict, configuration: dict, glider_g: float, booster_g: float, balance: float,
          setting: float = 0.0, booster: tuple = None, ballast: tuple = None) -> dict:
    """
    One stack at liftoff: the glider balanced at `balance` mm (its payload closing the mass and the moment), the
    booster by its parts' volumes, the F15; its normal force per plane against its CG.

    Args:
        context - the parts every stack shares (main()): the booster's items, the reference area, the edge-on parts.
        configuration - the glider's: its lattice, its frame's items, its servos, its edge-on surfaces, its drag, its
            downwash on the measured booster fins.
        glider_g, booster_g - the weighings, the booster without its motor.
        balance - where the glider balances, mm from the nose.
        setting - the elevons fixed at this many degrees (trailing edge up -): a built-in moment and normal force in
            the boost.
        booster - (slope, centre s mm, extra g at it, the downwash on them (+, x)) of other booster fins, None for the
            measured ones.
        ballast - (g, s mm) of nose ballast added to the balanced glider, None for none.

    Returns:
        the stack's mass (g), CG (mm from the nose), the payload's mass and place, the margins (calibers, the wing's
        plane and edge-on: no downwash credited, V1's convention), the wing plane's with the glider's downwash on the
        booster fins (+, x), the normal force at zero angle (CN0 on the tube's area) and the 6-DoF profile's values
        (tools/stack_dynamics.STACKS' keys; cn_zero where the elevons are fixed off neutral: the camber's own at
        neutral, 0.04-0.10 deg of the stack's angle of attack, is left out).
    """
    glide = configuration['glide']
    lattice = glide['lattice']
    slope, centre, extra_g, ratios = booster if booster is not None else context['booster_fins'] + (
        0.0, configuration['downwash'])
    fixed = configuration['frame'] + configuration['servos']
    fixed_g = sum(item[0] for item in fixed)
    payload_g = glider_g - fixed_g
    payload_s = (glider_g * balance - sum(item[0] * item[1] for item in fixed)) / payload_g
    block = payload_g * (40.0 ** 2 + 60.0 ** 2) / 12.0  # a 40 x 40 x 60 mm payload, as V1's
    items = fixed + [(payload_g, payload_s, 0.0, 0.0, (payload_g * 40.0 ** 2 / 6.0, block, block))]
    items += [(share * booster_g, s_mm, lateral, vertical, tuple(booster_g * own for own in inertia))
              for share, s_mm, lateral, vertical, inertia in context['booster']] + [context['motor']]
    if extra_g:
        items.append((extra_g, centre, 0.0, 0.0, (0.0, 0.0, 0.0)))
    if ballast is not None:
        items.append((ballast[0], ballast[1], 0.0, 0.0, (0.0, 0.0, 0.0)))
    stack_g = sum(item[0] for item in items)
    cg = sum(item[0] * item[1] for item in items) / stack_g
    inertia = [sum(item[0] * (item[2] ** 2 + item[3] ** 2) + item[4][0] for item in items),
               sum(item[0] * ((item[1] - cg) ** 2 + item[3] ** 2) + item[4][1] for item in items),
               sum(item[0] * ((item[1] - cg) ** 2 + item[2] ** 2) + item[4][2] for item in items)]
    roll, pitch, yaw = (value * 1e-9 for value in inertia)  # g mm^2 to kg m^2
    reference_area, diameter = context['reference_area'], model_analysis._DIAMETER_MM
    glider_slope = glide['lift_slope'] * lattice.area / reference_area
    pitch_slope = glider_slope + slope
    pitch_centre = (glider_slope * glide['neutral'] + slope * centre) / pitch_slope
    edge = context['edge'] + configuration['edge'] + [(slope, centre)]
    yaw_plane = sum(part[0] for part in edge)
    yaw_centre = sum(part[0] * part[1] for part in edge) / yaw_plane
    downwashed = tuple(((glider_slope * glide['neutral'] + slope * (1.0 - ratio) * centre)
                        / (glider_slope + slope * (1.0 - ratio)) - cg) / diameter for ratio in ratios)
    metres, chord, degree = cg / 1000.0, glide['chord'], math.radians(1.0)
    fixed_lift = glide['lift0'] + glide['fin_lift'] * math.radians(setting)
    fixed_moment = glide['moment0'] + glide['fin_moment'] * math.radians(setting)
    forcing = (fixed_moment + fixed_lift * (metres - _BALANCE_MM / 1000.0) / chord) * lattice.area * chord / pitch
    if configuration['servos']:
        fin_moment = (abs(2.0 * (glide['opposite'] * glide['middle_span']).sum()) / degree,
                      -2.0 * (glide['symmetric'] * (metres - glide['middle_aft'])).sum() / degree,
                      -configuration['yaw_force'] * reference_area * (metres - configuration['yaw_cp'] / 1000.0))
    else:
        fin_moment = (0.0, 0.0, 0.0)  # no servos: nothing the board commands moves
    damping = (reference_area * (glider_slope * (metres - glide['neutral'] / 1000.0) ** 2
                                 + slope * (metres - centre / 1000.0) ** 2),
               reference_area * sum(part[0] * (metres - part[1] / 1000.0) ** 2 for part in edge
                                    if part[0] > 0.0))
    rolling = model_analysis._RHO * abs((glide['rolling'] * glide['middle_span']).sum())
    crossflow_z, crossflow_z_s = configuration['crossflow_z']
    crossflow_y, crossflow_y_s = configuration['crossflow_y']
    normal = fixed_lift * lattice.area / reference_area
    profile = {'mass_kg': stack_g / 1000.0, 'cda_m2': configuration['cda'], 'inertia_roll': roll,
               'inertia_pitch': pitch, 'inertia_yaw': yaw, 'cn_alpha': (pitch_slope, yaw_plane),
               'crossflow': (crossflow_z, crossflow_y),
               'margin_cal': ((pitch_centre - cg) / diameter, (yaw_centre - cg) / diameter),
               'crossflow_arm_cal': ((cg - crossflow_z_s) / diameter, (cg - crossflow_y_s) / diameter),
               'motor_arm_m': (context['motor'][1] - cg) / 1000.0, 'damping_m4': damping,
               'pitch_forcing': forcing, 'roll_damping': (rolling + 1.0e-4) / roll, 'fin_moment': fin_moment}
    if setting:
        profile['cn_zero'] = normal
    return {'stack_g': stack_g, 'cg': cg, 'payload_g': payload_g, 'payload_s': payload_s,
            'margin': ((pitch_centre - cg) / diameter, (yaw_centre - cg) / diameter), 'downwash': downwashed,
            'normal': normal, 'profile': profile}


def booster_fin_set(span: float) -> tuple:
    """
    The measured booster fin at `span` mm from the tube (its root and tip chords, its leading edge's sweep): (slope per
    radian, its centre behind the root's leading edge mm, the four fins' mass beyond the measured g, at
    model_analysis._FIN_AREAL_G).
    """
    fin_span, root, tip, setback = _BOOSTER_FINS
    slope, centre = model_analysis.barrowman_fins(span, root, tip, setback * span / fin_span)
    return slope, centre, 4.0 * model_analysis._FIN_AREAL_G * (root + tip) / 2.0 * (span - fin_span) / 100.0


def stacks_line(profile: dict) -> str:
    """A profile as model_analysis.py prints its STACKS lines, with the stack's own CdA, and its cn_zero if any."""
    return ('STACKS: mass_kg=%.4f, cda_m2=%.4f, inertia_roll=%.2e, inertia_pitch=%.4f, inertia_yaw=%.4f, '
            'cn_alpha=(%.1f, %.1f), crossflow=(%.1f, %.1f), margin_cal=(%.2f, %.2f), crossflow_arm_cal=(%.2f, %.2f), '
            'motor_arm_m=%.3f, damping_m4=(%.1e, %.1e), pitch_forcing=%.4f, roll_damping=%.2f, '
            'fin_moment=(%.1e, %.2e, %.1e)' % (
                profile['mass_kg'], profile['cda_m2'], profile['inertia_roll'], profile['inertia_pitch'],
                profile['inertia_yaw'], *profile['cn_alpha'], *profile['crossflow'], *profile['margin_cal'],
                *profile['crossflow_arm_cal'], profile['motor_arm_m'], *profile['damping_m4'],
                profile['pitch_forcing'], profile['roll_damping'], *profile['fin_moment'])
            + (', cn_zero=%.2f' % profile['cn_zero'] if 'cn_zero' in profile else ''))


def main() -> int:
    """Measure V2, fly its lattice, weigh, and print V1's tables for it."""
    body = render_model.load(os.path.join(_GLIDER, 'Body.stl'))
    lid = render_model.load(os.path.join(_GLIDER, 'Lid.stl'))
    fin = render_model.load(os.path.join(_GLIDER, 'Fin.stl'))
    glider = numpy.concatenate([body, lid])
    body_v1 = render_model.load(os.path.join(model_analysis._GLIDER_V1, 'Body.stl'))
    lid_v1 = render_model.load(os.path.join(model_analysis._GLIDER_V1, 'Lid.stl'))
    glider_v1 = numpy.concatenate([body_v1, lid_v1])
    tms7_fin = render_model.load(model_analysis._FIN)
    plan = outline(glider)
    nose, length, span, area = plan['nose'], plan['length'], plan['span'], plan['area']
    tail = nose + length
    """The planform, its edges and its parts."""
    strake = edge_line(plan, 'leading', 33.0, 58.0)
    outer_leading = edge_line(plan, 'leading', 70.0, 225.0)
    outer_trailing = edge_line(plan, 'trailing', 50.0, 225.0)
    root_trailing = float(numpy.median(plan['trailing'][(plan['across'] > 31.0) & (plan['across'] < 42.0)]))
    crank = (outer_leading[0] - strake[0]) / (strake[1] - outer_leading[1])
    kink = (root_trailing - outer_trailing[0]) / outer_trailing[1]
    quarter = 0.75 * outer_leading[1] + 0.25 * outer_trailing[1]
    sweep = {name: math.degrees(math.atan(value)) for name, value in (
        ('strake', strake[1]), ('leading', outer_leading[1]), ('quarter', quarter), ('trailing', outer_trailing[1]))}
    body_strip = planform_part(plan, -1.0, _WALL_MM)
    exposed = planform_part(plan, _WALL_MM, span)
    strakes = planform_part(plan, _WALL_MM, crank)
    outer = planform_part(plan, crank, _PLATE_MM)
    tips = planform_part(plan, _PLATE_MM, span)
    root_chord = outer_trailing[0] - outer_leading[0]
    tip_chord = root_chord + (outer_trailing[1] - outer_leading[1]) * _PLATE_MM
    taper = tip_chord / root_chord
    trapezoid = (root_chord + tip_chord) * _PLATE_MM
    trapezoid_chord = 2.0 / 3.0 * root_chord * (1.0 + taper + taper ** 2) / (1.0 + taper)
    trapezoid_x = _PLATE_MM / 3.0 * (1.0 + 2.0 * taper) / (1.0 + taper)
    plan_v1 = outline(glider_v1)
    """The section, the openings, the rear, the sharklets."""
    surfaces = model_analysis.surfaces(glider)
    top, bottom, surface_low = surfaces
    rows = sections(top, bottom, surface_low, nose, (31.0, 62.0, 100.0, 150.0, 200.0, 231.0))
    base_trailing = trailing_base(top, bottom, surface_low, _WALL_MM + 0.5, _PLATE_MM - 0.1)
    top_v1, bottom_v1, low_v1 = model_analysis.surfaces(glider_v1)
    base_trailing_v1 = trailing_base(top_v1, bottom_v1, low_v1, _WALL_MM + 0.5, _V1_POCKET[0] - 2.0)
    window, slot = openings(body, nose)
    bore_radius, bore_depth, rear_face = rear(body, nose, tail)
    bore_radius_v1, _, rear_face_v1 = rear(body_v1, glider_v1[:, :, 1].min(), glider_v1[:, :, 1].max())
    plate_area, plate_s, plate_height, plate_thickness, plate_front = plates(body, nose)
    plate_base = 2.0 * plate_height * plate_thickness
    """The volumes, the wetted and frontal areas."""
    volumes = {name: model_analysis.mass_properties(mesh) for name, mesh in (
        ('Body', body), ('Lid', lid), ('Fin', fin), ('Body V1', body_v1), ('Lid V1', lid_v1), ('TMS-7 fin', tms7_fin))}
    wet = wetted(glider, nose, bore_radius)
    wet_v1 = wetted(glider_v1, glider_v1[:, :, 1].min(), bore_radius_v1, (_V1_POCKET,))
    front, front_v1 = frontal(glider), frontal(glider_v1)
    fin_area, fin_edges = model_analysis.fin_planform(fin)
    tms7_area, tms7_edges = model_analysis.fin_planform(tms7_fin)
    fin_rear, tms7_rear = fin_base(fin), fin_base(tms7_fin)
    fin_mask, fin_low = model_analysis.silhouette(fin, [0, 2])
    fin_front = fin_mask[:, fin_low[1] + numpy.arange(fin_mask.shape[1]) * _PIXEL >= 0.0].sum() * _PIXEL ** 2
    side_mask, side_low = model_analysis.silhouette(fin, [1, 2])
    exposed_side = side_mask[:, side_low[1] + numpy.arange(side_mask.shape[1]) * _PIXEL >= 0.0]
    fin_area_y = (exposed_side.sum(1) * (side_low[0] + numpy.arange(side_mask.shape[0]) * _PIXEL)).sum() \
        / exposed_side.sum()
    spans = numpy.array([sample[0] for sample in fin_edges])
    chords = numpy.array([sample[2] - sample[1] for sample in fin_edges])
    fin_chord = numpy.trapezoid(chords ** 2, spans) / numpy.trapezoid(chords, spans)
    fin_cp_y = numpy.trapezoid(chords * numpy.array([sample[1] for sample in fin_edges]), spans) \
        / numpy.trapezoid(chords, spans) + fin_chord / 4.0
    hub_to_trailing = fin[:, :, 1].max()
    fin_span = fin_edges[-1][0]
    booster_parts = {name: render_model.load(os.path.join(model_analysis._MODEL, 'booster', name + '.stl'))
                     for name in ('Bottom', 'Top', 'Cap', 'Fin Extender')}
    assembly = render_model.load(os.path.join(model_analysis._MODEL, 'booster.stl'))
    assembly = assembly[assembly[:, :, 2].max(1) <= model_analysis._BOOSTER_TOP_Z + 0.5]  # no booster-alone cone
    tube_area = math.pi * (model_analysis._DIAMETER_MM / 2.0) ** 2
    booster_mask, _ = model_analysis.silhouette(assembly, [0, 1])
    booster_front = booster_mask.sum() * _PIXEL ** 2 - tube_area
    """The fins where the operator puts them."""
    elevon_hub = hub(window[0], window[1], hub_to_trailing, length)
    yaw_hub = hub(slot[0], slot[1], hub_to_trailing, length)
    elevon_root, yaw_root = _WALL_MM + _HEAD_MM, _TOP_MM + _HEAD_MM
    reference_area = math.pi * (model_analysis._DIAMETER_MM / 2000.0) ** 2
    yaw_slope = standing_fin(fin_area, fin_span)
    alone_ratio = fin_span ** 2 / (fin_area * 100.0)  # a fin with no body under it: the 16 mm gap's bracket
    yaw_alone = 2.0 * math.pi * alone_ratio / (2.0 + math.sqrt(alone_ratio ** 2 + 4.0)) * fin_area / (
        math.pi * (model_analysis._DIAMETER_MM / 20.0) ** 2)
    yaw_cp = yaw_hub + fin_cp_y
    plate_ratio = plate_height ** 2 / plate_area
    plate_slope = 2.0 * (2.0 * math.pi * plate_ratio / (2.0 + math.sqrt(plate_ratio ** 2 + 4.0))
                         * plate_area / (reference_area * 1e6))
    """The glide."""
    wing, _, _ = model_analysis.wing_part(plan['mask'], plan['low'], nose, span / 2.0, 0.0)
    lattice = model_analysis.Lattice([wing] + elevon_parts(fin_edges, elevon_hub, elevon_root))
    glide_fins = glide_lattice(plan, surfaces, lattice, wing)
    glide_bare = glide_lattice(plan, surfaces, without_fins(lattice, wing), wing)
    # the checks: the body strip behind the wing's root cut at the root's trailing edge, and the elevons' roots at the
    # survey prototype's |x|
    cut_wing = wing[:3] + (numpy.where(numpy.abs(wing[1]) < _WALL_MM / 1000.0, root_trailing / 1000.0, wing[3]),) \
        + wing[4:]
    glide_cut = glide_lattice(plan, surfaces, model_analysis.Lattice(
        [cut_wing] + elevon_parts(fin_edges, elevon_hub, elevon_root)), cut_wing)
    glide_inner = glide_lattice(plan, surfaces, model_analysis.Lattice(
        [wing] + elevon_parts(fin_edges, elevon_hub, _PROTOTYPE_ROOT_MM)), wing)
    trim_fins = trim_setting(glide_fins, _BALANCE_MM, _TRIM_CL)[0]  # 8A's fixed elevons, degrees
    moment_165 = glide_fins['fin_moment'] + glide_fins['fin_lift'] * (165.0 - _BALANCE_MM) / plan['mean_chord']
    fin_wet = 2.0 * fin_area  # cm^2 per fin, both faces
    base_glide = (rear_face + base_trailing + plate_base) / 100.0
    fins_base = 3.0 * fin_rear / 100.0  # the three fins' blunt rear faces, cm^2
    # per configuration: its lattice, wetted area, blunt bases, servo heads and V1's remainder (cm^2); the remainder
    # holds the yaw servo's head, the elevon servos' two come apart, and with no servos the yaw's goes
    without_servos = _REMAINDER_CM2 - _SERVO_HEAD_CM2
    configurations = {'servos': (glide_fins, wet / 100.0 + 3.0 * fin_wet, base_glide + fins_base,
                                 _REMAINDER_CM2 + 2.0 * _SERVO_HEAD_CM2),
                      'fixed': (glide_fins, wet / 100.0 + 3.0 * fin_wet, base_glide + fins_base, without_servos),
                      None: (glide_bare, wet / 100.0, base_glide, without_servos)}
    # the zero-lift drag, and its bracket's: friction 0.005 with 3/4 of the suction, 0.007 with 1/4
    suctions = ((_SKIN, 0.5), (_SKIN * 5.0 / 6.0, 0.75), (_SKIN * 7.0 / 6.0, 0.25))
    drags = {fins: [zero_lift_drag(glide['lattice'].area, wetted_cm2, base_cm2, bluff_cm2, skin)
                    for skin, _ in suctions]
             for fins, (glide, wetted_cm2, base_cm2, bluff_cm2) in configurations.items()}
    polars = {fins: [polar(configurations[fins][0], span, drag, suction)
                     for drag, (_, suction) in zip(drags[fins], suctions)] for fins in configurations}
    # trimmed by balance: 8C over the lift coefficients, 8A's fixed fins at the one they are set for
    trims = {(fins, balance): [trimmed_polar(glide_fins, span, drag, balance, suction,
                                             _LIFTS if fins == 'servos' else numpy.array([_TRIM_CL]))
                               for drag, (_, suction) in zip(drags[fins], suctions)]
             for fins in ('servos', 'fixed') for balance in _BALANCES}
    """The masses: the frame by its parts' volumes at V1's print density, the fins at TMS-7's printed fin's."""
    frame_density = (model_analysis._FRAME_G - 3.0 * model_analysis._FIN_G) / (
        volumes['Body V1'][0] + volumes['Lid V1'][0])
    fin_density = model_analysis._FIN_G / volumes['TMS-7 fin'][0]
    fin_g = fin_density * volumes['Fin'][0]
    shell = [(frame_density * volume, centroid[1] - nose, 0.0, centroid[2],
              tuple(frame_density * own for own in (inertia[1], inertia[0], inertia[2])))
             for volume, centroid, inertia in (volumes['Body'], volumes['Lid'])]
    shell_g = sum(item[0] for item in shell)
    fin_centroid = volumes['Fin'][1]
    fins_items = [(fin_g, elevon_hub + fin_centroid[1], side * (elevon_root + fin_centroid[2]), 0.0, (0.0, 0.0, 0.0))
                  for side in (-1.0, 1.0)]
    fins_items.append((fin_g, yaw_hub + fin_centroid[1], 0.0, yaw_root + fin_centroid[2], (0.0, 0.0, 0.0)))
    servo_middle = _EARS_MM - _SERVO_HEIGHT_MM / 2.0  # the case's middle, inward of the skin its ears sit on
    servo_items = [(_SERVO_G, (window[0] + window[1]) / 2.0, side * (_WALL_MM - servo_middle), 0.0, (0.0, 0.0, 0.0))
                   for side in (-1.0, 1.0)]
    servo_items.append((_SERVO_G, (slot[0] + slot[1]) / 2.0, 0.0, _TOP_MM - servo_middle, (0.0, 0.0, 0.0)))
    """The stack's shared parts: the booster, the motor, the edge-on bodies, the crossflow's areas."""
    top_s = length - model_analysis._BORE_MM
    booster_volumes = {name: model_analysis.mass_properties(mesh) for name, mesh in booster_parts.items()}
    counts = {'Bottom': 1, 'Top': 1, 'Cap': 1, 'Fin Extender': 4}
    booster_volume = sum(booster_volumes[name][0] * counts[name] for name in booster_volumes)
    booster_items = []
    for name, (part_volume, part_centre, part_inertia) in booster_volumes.items():
        for quarter_turns in range(counts[name]):
            turn = math.pi / 2.0 * quarter_turns
            radius = math.hypot(part_centre[0], part_centre[1])
            booster_items.append((part_volume / booster_volume, top_s + model_analysis._BOOSTER_TOP_Z - part_centre[2],
                                  radius * math.cos(turn) if name == 'Fin Extender' else 0.0,
                                  radius * math.sin(turn) if name == 'Fin Extender' else 0.0,
                                  tuple(own / booster_volume for own in (part_inertia[2], part_inertia[0],
                                                                         part_inertia[1]))))
    motor_g = model_analysis._MOTOR_G
    motor = (motor_g, top_s + model_analysis._MOTOR_S_FROM_TOP, 0.0, 0.0,
             (motor_g * 14.5 ** 2 / 2.0,) + (motor_g * (3.0 * 14.5 ** 2 + 114.0 ** 2) / 12.0,) * 2)
    stl_root_s = top_s + model_analysis._BOOSTER_TOP_Z + 0.5  # model_analysis's: the Extender's root leading edge
    root_s = stl_root_s + _STL_BOOSTER_FINS[1] - _BOOSTER_FINS[1]  # the measured root ends where the STL's does
    stl_slope, stl_centre = model_analysis.barrowman_fins(*_STL_BOOSTER_FINS)
    fins_slope, fins_centre = model_analysis.barrowman_fins(*_BOOSTER_FINS)
    nose_slope = 2.0 * 1.25 * (45.0 / model_analysis._DIAMETER_MM) ** 2  # V1's: the body is the same
    step_slope = 2.0 * (1.0 - 1.25 * (45.0 / model_analysis._DIAMETER_MM) ** 2)
    context = {'booster': booster_items, 'motor': motor, 'reference_area': reference_area,
               'booster_fins': (fins_slope, root_s + fins_centre),
               'edge': [(nose_slope, 73.0), (step_slope, length), (plate_slope, plate_s)]}
    side, side_low = model_analysis.silhouette(assembly, [1, 2])
    booster_side = side.sum() * _PIXEL ** 2
    booster_side_s = top_s + model_analysis._BOOSTER_TOP_Z - (
        (side.sum(0) * (side_low[1] + numpy.arange(side.shape[1]) * _PIXEL)).sum() / side.sum())
    glider_side, glider_side_low = model_analysis.silhouette(glider, [1, 2])
    glider_side_area = glider_side.sum() * _PIXEL ** 2
    glider_side_s = (glider_side.sum(1) * (glider_side_low[0] + numpy.arange(glider_side.shape[0]) * _PIXEL)).sum() \
        / glider_side.sum() - nose

    def crossflow(top_areas: list, edge_areas: list) -> tuple:
        """The crossflow per plane from (area mm^2, centroid s) lists: ((z, its s), (y, its s)), V1's coefficients."""
        top_area = sum(part[0] for part in top_areas)
        top_centre = sum(part[0] * part[1] for part in top_areas) / top_area
        edge_area = sum(part[0] for part in edge_areas)
        edge_centre = sum(part[0] * part[1] for part in edge_areas) / edge_area
        plate_drag = 1.17  # a flat plate's drag broadside
        return (((plate_drag * top_area + 1.2 * booster_side) / (reference_area * 1e6),
                 (plate_drag * top_area * top_centre + 1.2 * booster_side * booster_side_s)
                 / (plate_drag * top_area + 1.2 * booster_side)),
                (1.2 * (edge_area + booster_side) / (reference_area * 1e6),
                 (edge_area * edge_centre + booster_side * booster_side_s) / (edge_area + booster_side)))

    elevons_top = (2.0 * fin_area * 100.0, elevon_hub + fin_area_y)
    plates_edge = (2.0 * plate_area, plate_s)
    yaw_edge = (fin_area * 100.0, yaw_hub + fin_area_y)
    """The boost's drag: V1's 0.0031 m^2 plus V2's differences in the same build-up."""
    tms7_wet = 2.0 * tms7_area
    wet_v1_fins = wet_v1 / 100.0 + 3.0 * tms7_wet
    base_boost_v1 = (rear_face_v1 - tube_area + base_trailing_v1 + 3.0 * tms7_rear) / 100.0  # its three TMS-7 fins'
    base_boost = (rear_face - tube_area + base_trailing + plate_base) / 100.0

    def boost_cda(wetted_cm2: float, base_cm2: float, heads: int) -> float:
        """
        The stack's CdA (m^2) with the glider's `wetted_cm2`, `base_cm2` of blunt bases around the tube and `heads`
        exposed servo heads (V1's _V1_HEADS: its two tip servos' and the yaw servo's).
        """
        return _V1_CDA_M2 + model_analysis._DRAG_CALIBRATION * (
            _SKIN * _FORM * (wetted_cm2 - wet_v1_fins) + _BASE_CD * (base_cm2 - base_boost_v1)
            + _SERVO_HEAD_CM2 * (heads - _V1_HEADS)) * 1e-4

    built = {'servos': {'glide': glide_fins, 'frame': shell + fins_items, 'servos': servo_items,
                        'edge': [(yaw_slope, yaw_cp)], 'yaw_force': yaw_slope, 'yaw_cp': yaw_cp,
                        'cda': boost_cda(wet / 100.0 + 3.0 * fin_wet, base_boost + fins_base, 3)},
             'fixed': {'glide': glide_fins, 'frame': shell + fins_items, 'servos': [],
                       'edge': [(yaw_slope, yaw_cp)], 'yaw_force': yaw_slope, 'yaw_cp': yaw_cp,
                       'cda': boost_cda(wet / 100.0 + 3.0 * fin_wet, base_boost + fins_base, 0)},
             None: {'glide': glide_bare, 'frame': shell, 'servos': [], 'edge': [], 'yaw_force': 0.0, 'yaw_cp': 0.0,
                    'cda': boost_cda(wet / 100.0, base_boost, 0)}}
    washes = {True: downwash(glide_fins, root_s, _BOOSTER_FINS), False: downwash(glide_bare, root_s, _BOOSTER_FINS)}
    for fins, configuration in built.items():
        tops = [(area, plan['centroid'])] + ([elevons_top] if fins else [])
        edges = [(glider_side_area, glider_side_s), plates_edge] + ([yaw_edge] if fins else [])
        configuration['crossflow_z'], configuration['crossflow_y'] = crossflow(tops, edges)
        configuration['downwash'] = washes[fins is not None]
    """V1 on the booster fins as measured: its glider's slope and neutral point, its edge-on parts, its CGs."""
    nose_v1 = glider_v1[:, :, 1].min()
    yaw_v1 = (standing_fin(tms7_area, tms7_edges[-1][0]), model_analysis._YAW_TRAILING_Y - nose_v1
              - model_analysis._FIN_HUB_TO_TRAILING - _V1_YAW_AHEAD_MM)
    booster_s = sum(item[0] * item[1] for item in booster_items)
    # (name, glider g, balance, stack g, CG, fin sets): per booster fin set, the measured then the STL's, the STACKS
    # keys the fins set -- margin_cal, cn_alpha, damping_m4 --, each (the wing's plane, edge-on)
    stacks_v1 = []
    for name, glider_g, booster_g, balance in model_analysis._INSTANCES:
        stack_g = glider_g + booster_g + motor_g
        cg_v1 = (glider_g * balance + booster_g * booster_s + motor_g * motor[1]) / stack_g
        metres = cg_v1 / 1000.0
        fin_sets = []
        for slope, centre in ((fins_slope, root_s + fins_centre), (stl_slope, stl_root_s + stl_centre)):
            parts = [(nose_slope, 73.0), yaw_v1, (step_slope, plan_v1['length']), (slope, centre)]
            fin_sets.append(((((_V1_GLIDER[0] * _V1_GLIDER[1] + slope * centre) / (_V1_GLIDER[0] + slope) - cg_v1)
                              / model_analysis._DIAMETER_MM,
                              (sum(part[0] * part[1] for part in parts) / sum(part[0] for part in parts) - cg_v1)
                              / model_analysis._DIAMETER_MM),
                             (_V1_GLIDER[0] + slope, sum(part[0] for part in parts)),
                             (reference_area * (_V1_GLIDER[0] * (metres - _V1_GLIDER[1] / 1000.0) ** 2
                                                + slope * (metres - centre / 1000.0) ** 2),
                              reference_area * sum(part[0] * (metres - part[1] / 1000.0) ** 2 for part in parts
                                                   if part[0] > 0.0))))  # as V1's: not the step's negative slope
        stacks_v1.append((name, glider_g, balance, stack_g, cg_v1, fin_sets))
    """The instances, as flown at the operator's balance: 8A's fixed fins at the setting that glides, and at neutral."""
    runs = []
    for name, glider_g, booster_g, fins in _INSTANCES:
        for setting in ((trim_fins, 0.0) if fins == 'fixed' else (0.0,)):
            run = {'label': name + (' at neutral' if fins == 'fixed' and not setting else ''), 'name': name,
                   'glider_g': glider_g, 'booster_g': booster_g, 'fins': fins, 'setting': setting}
            run['result'] = stack(context, built[fins], glider_g, booster_g, _BALANCE_MM, setting)
            runs.append(run)

    def flown(run: dict, balance: float = _BALANCE_MM, booster: tuple = None, ballast: tuple = None) -> dict:
        """`run`'s stack at another balance (8A's fixed fins set again for it), booster fins or nose ballast."""
        setting = trim_setting(glide_fins, balance, _TRIM_CL)[0] if run['setting'] else 0.0
        return stack(context, built[run['fins']], run['glider_g'], run['booster_g'], balance, setting, booster,
                     ballast)

    carries = {'servos': 'three MG90S (active)',
               'fixed': 'no servos and no board (a passive glide), the three fins fixed, the elevons',
               None: 'no servos and no board, no fins'}
    print('## The instances (the operator, 2026-11-26; balanced at %.0f mm, the 344 mm body\'s middle)' % _BALANCE_MM)
    for run in runs:
        print('%s: glider %.1f g, booster %.1f g without the motor, the F15 %.1f g: %.1f g at liftoff; %s%s' % (
            run['label'], run['glider_g'], run['booster_g'], motor_g, run['result']['stack_g'], carries[run['fins']],
            ' at %+.1f deg' % run['setting'] if run['fins'] == 'fixed' else ''))
    print('TMS-8B keeps V1: tools/model_analysis.py (282 g, booster 123 g, balanced at 165 mm)')
    """Print: the geometry."""
    print('\n## Geometry (from the STL, models/TMS-8/glider)')
    print('length %.1f mm, span %.1f mm over the sharklets (%.1f between their inner faces), body %.0f x %.0f mm '
          'outside (1.5 mm walls), the wing\'s flat bottom at the body\'s mid-height' % (
              length, span, 2.0 * _PLATE_MM, 2.0 * _WALL_MM, 2.0 * _TOP_MM))
    print('planform %.1f cm^2 with the body (its centroid %.1f mm from the nose), mean chord %.1f mm from %.1f mm, '
          'aspect ratio %.2f (V1: %.1f cm^2, %.1f mm, %.2f)' % (
              area / 100.0, plan['centroid'], plan['mean_chord'], plan['mean_leading'], span ** 2 / area,
              plan_v1['area'] / 100.0, plan_v1['mean_chord'], plan_v1['span'] ** 2 / plan_v1['area']))
    print('  the body strip (|x| <= %.0f) %.1f cm^2; the wing outside it %.1f cm^2 (mean chord %.1f mm from %.1f, at '
          '|x| %.1f; aspect ratio %.2f on its own %.1f mm): the strakes to the crank at x %.1f %.1f cm^2, the outer '
          'panels %.1f cm^2, the sharklets\' top edges %.1f cm^2' % (
              _WALL_MM, body_strip[0] / 100.0, exposed[0] / 100.0, exposed[1], exposed[2], exposed[3],
              (span - 2.0 * _WALL_MM) ** 2 / exposed[0], span - 2.0 * _WALL_MM, crank, strakes[0] / 100.0,
              outer[0] / 100.0, tips[0] / 100.0))
    print('  the outer panel\'s edges carried to the centre line: root %.1f, tip %.1f mm (taper %.2f), %.1f cm^2, '
          'aspect ratio %.2f, mean chord %.1f mm at |x| %.1f' % (
              root_chord, tip_chord, taper, trapezoid / 100.0, (2.0 * _PLATE_MM) ** 2 / trapezoid, trapezoid_chord,
              trapezoid_x))
    print('leading edge: the strake s = %.1f + %.3f x (%.1f deg, V1\'s line), the outer panel s = %.2f + %.4f x '
          '(%.1f deg); the quarter chord %.1f deg; the trailing edge unswept at %.1f mm to x %.1f, then s = %.2f + '
          '%.4f x (%.1f deg) to %.1f at the tips' % (
              strake[0], strake[1], sweep['strake'], outer_leading[0], outer_leading[1], sweep['leading'],
              sweep['quarter'], root_trailing, kink, outer_trailing[0], outer_trailing[1], sweep['trailing'],
              outer_trailing[0] + outer_trailing[1] * _PLATE_MM))
    for station in (0, 20, 30, 31, 40, 62, 80, 100, 140, 180, 220, 232):
        row = numpy.argmin(numpy.abs(plan['across'] - station))
        print('  span %3d mm: leading edge %6.1f, trailing edge %6.1f mm from the nose, chord %5.1f mm' % (
            station, plan['leading'][row], plan['trailing'][row], plan['chords'][row]))
    print('wing section (the z-buffers; the mean line (top + bottom) / 2 off the chord line):')
    for station, chord, thickest, where, edge, tilt, camber, peak in rows:
        print('  x %3.0f mm: chord %5.1f, thickness %.2f mm (%.1f %%) from %2.0f %% of the chord, trailing edge '
              '%.2f mm; the chord line %+.2f deg (trailing edge up +), camber %.2f mm (%.2f %%) at %2.0f %%' % (
                  station, chord, thickest, thickest / chord * 100.0, where * 100.0, edge, tilt, camber,
                  camber / chord * 100.0, peak * 100.0))
    print('the blunt trailing edge\'s base: %.1f cm^2 for both wings (V1: %.1f)' % (
        base_trailing / 100.0, base_trailing_v1 / 100.0))
    print('sharklets: %.1f mm plates at |x| %.1f-%.1f, kites from s %.1f to the tail, %.0f mm tall at the trailing '
          'edge, %.1f cm^2 each from the side, their centroid at s %.1f; blunt edges %.1f cm^2 for both' % (
              plate_thickness, _PLATE_MM, _PLATE_MM + plate_thickness, plate_front, plate_height, plate_area / 100.0,
              plate_s, plate_base / 100.0))
    print('servo openings: the side windows %.2f x %.2f mm through the walls at s %.2f-%.2f, centred on z 0; the yaw '
          'slot %.2f x %.2f mm in the top skin at s %.2f-%.2f' % (
              window[1] - window[0], 2.0 * window[2], window[0], window[1], 2.0 * slot[2], slot[1] - slot[0],
              slot[0], slot[1]))
    print('rear bore %.1f mm across (V1 %.1f), %.1f mm deep to the bulkhead; the rear face %.1f cm^2 with the bore '
          'open (V1 %.1f), %.1f around the 42 mm tube' % (
              2.0 * bore_radius, 2.0 * bore_radius_v1, bore_depth, rear_face / 100.0, rear_face_v1 / 100.0,
              (rear_face - tube_area) / 100.0))
    print('volumes: Body %.2f cm^3 at s %.1f, Lid %.2f at %.1f, Fin %.2f (V1: Body %.2f, Lid %.2f; TMS-7\'s fin '
          '%.2f)' % (volumes['Body'][0] / 1000.0, volumes['Body'][1][1] - nose, volumes['Lid'][0] / 1000.0,
                     volumes['Lid'][1][1] - nose, volumes['Fin'][0] / 1000.0, volumes['Body V1'][0] / 1000.0,
                     volumes['Lid V1'][0] / 1000.0, volumes['TMS-7 fin'][0] / 1000.0))
    print('wetted: Body + Lid %.0f cm^2 (V1 by the same count %.0f, its README 1,775), %.1f cm^2 per fin (both faces; '
          'TMS-7\'s %.1f)' % (wet / 100.0, wet_v1 / 100.0, fin_wet, tms7_wet))
    print('frontal: the glider %.1f cm^2 (V1 %.1f), %.2f cm^2 per fin, the booster fins outside the tube %.1f cm^2 as '
          'the STL (%.1f at the measured span)' % (
              front / 100.0, front_v1 / 100.0, fin_front / 100.0, booster_front / 100.0,
              booster_front / 100.0 * _BOOSTER_FINS[0] / _STL_BOOSTER_FINS[0]))
    print('V2\'s Fin.stl: %.1f cm^2 exposed, root chord %.1f mm (%.1f at the blade\'s root), tip chord %.1f mm, span '
          '%.1f mm; its hub %.1f mm ahead of the trailing edge; its centre of pressure (the mean chord\'s quarter) '
          '%+.1f mm and its area\'s centroid %+.1f mm from the hub, its volume\'s %+.2f mm and %.1f mm out; %.1f g at '
          'TMS-7\'s printed fin\'s density; its blunt rear faces %.2f cm^2 (TMS-7\'s fin: %.1f cm^2, %.1f g, rear '
          '%.2f cm^2)' % (
              fin_area, fin_edges[0][2] - fin_edges[0][1], fin_edges[1][2] - fin_edges[1][1],
              fin_edges[-1][2] - fin_edges[-1][1], fin_span, hub_to_trailing, fin_cp_y, fin_area_y, fin_centroid[1],
              fin_centroid[2], fin_g, fin_rear / 100.0, tms7_area, model_analysis._FIN_G, tms7_rear / 100.0))
    print('the fins: elevon shafts at s %.2f (trailing edges at %.2f, the tail at %.2f), roots at |x| %.1f; the yaw '
          'shaft at s %.2f (its trailing edge at %.2f), its root at z %.1f; the MG90S\'s offset shaft has two places '
          'per opening, the one nearer the trailing edge at the tail taken' % (
              elevon_hub, elevon_hub + hub_to_trailing, length, elevon_root, yaw_hub, yaw_hub + hub_to_trailing,
              yaw_root))
    print('\n## The booster (models/TMS-8/booster, shared by V1 and V2)')
    print('fins as measured (the operator, 2026-11-26): span %.0f mm from the tube, root %.0f, tip %.0f, the leading '
          'edge set back %.0f at the tip (%.1f deg), the trailing edge unswept: %.1f cm^2 each' % (
              _BOOSTER_FINS[0], _BOOSTER_FINS[1], _BOOSTER_FINS[2], _BOOSTER_FINS[3],
              math.degrees(math.atan(_BOOSTER_FINS[3] / _BOOSTER_FINS[0])),
              (_BOOSTER_FINS[1] + _BOOSTER_FINS[2]) / 2.0 * _BOOSTER_FINS[0] / 100.0))
    print('fins as the STL (Bottom + Fin Extender): span %.0f, root %.1f, tip %.0f, set back %.1f: %.1f cm^2 each' % (
        _STL_BOOSTER_FINS[0], _STL_BOOSTER_FINS[1], _STL_BOOSTER_FINS[2], _STL_BOOSTER_FINS[3],
        (_STL_BOOSTER_FINS[1] + _STL_BOOSTER_FINS[2]) / 2.0 * _STL_BOOSTER_FINS[0] / 100.0))
    stack_mm = top_s + model_analysis._BOOSTER_TOP_Z - assembly[:, :, 2].min()
    print('stack %.0f mm from the glider\'s nose to the motor cap (the tube %.0f mm inside the bore)' % (
        stack_mm, model_analysis._BORE_MM))
    """Print: the derived geometry."""
    lifting = glide_fins['lattice'].area * 1e4
    print('\n## Derived geometry (component: span, root chord, tip chord mm; planform cm^2; STL volume cm^3)')
    print('wing with the body: %.1f, %.0f, %.1f; %.1f; %.2f (Body); swept wing, aspect ratio %.2f' % (
        span, length, tip_chord, area / 100.0, volumes['Body'][0] / 1000.0, span ** 2 / area))
    print('lid: %.0f mm wide, %.0f long; -; %.2f; a solid plate on the body\'s top' % (
        numpy.ptp(lid[:, :, 0]), numpy.ptp(lid[:, :, 1]), volumes['Lid'][0] / 1000.0))
    for what, where in (('elevon (x2)', 'all-moving, level behind the wing'), ('yaw fin', 'on the top slot\'s servo')):
        print('%s: %.1f, %.1f, %.1f; %.1f each; %.2f each; V2\'s Fin.stl, %s' % (
            what, fin_span, fin_edges[0][2] - fin_edges[0][1], fin_edges[-1][2] - fin_edges[-1][1], fin_area,
            volumes['Fin'][0] / 1000.0, where))
    print('sharklet (x2): %.0f tall, %.0f, -; %.1f each from the side; %.2f each' % (
        plate_height, length - plate_front, plate_area / 100.0, plate_area * plate_thickness / 1000.0))
    print('lifting total (the lattice): %.1f; -; -; %.1f; aspect ratio %.2f' % (
        span, lifting, span ** 2 / lifting / 100.0))
    print('booster fin (x4), measured: %.0f, %.0f, %.0f; %.1f each; the STL\'s 85 / 99.5 / 69: %.1f' % (
        _BOOSTER_FINS[0], _BOOSTER_FINS[1], _BOOSTER_FINS[2],
        (_BOOSTER_FINS[1] + _BOOSTER_FINS[2]) / 2.0 * _BOOSTER_FINS[0] / 100.0,
        (_STL_BOOSTER_FINS[1] + _STL_BOOSTER_FINS[2]) / 2.0 * _STL_BOOSTER_FINS[0] / 100.0))
    """Print: TMS-7, V1 and V2."""
    chord = plan['mean_chord']
    area_fins = glide_fins['lattice'].area
    # as they glide at the balance: 8C trimmed at its best L/D, 8A at its fixed fins' lift coefficient
    best_8c, best_8a = trims['servos', _BALANCE_MM][0], trims['fixed', _BALANCE_MM][0]
    glider_8a, glider_8c = _INSTANCES[0][1], _INSTANCES[2][1]
    # the 1-g stall trimmed: at the angle the untrimmed lattice reaches _STALL_CL, and at V1's own angle beside it
    stall_alpha = math.degrees((_STALL_CL - glide_fins['lift0']) / glide_fins['lift_slope'])
    stall_setting, stall_lift = trim_angle(glide_fins, _BALANCE_MM, stall_alpha)
    stall_setting_v1, stall_lift_v1 = trim_angle(glide_fins, _BALANCE_MM, _V1_STALL_DEG)
    stall_speed = speed(area_fins, glider_8c, stall_lift)
    loadings = [glider_g / 1000.0 / area_fins for glider_g in (glider_8a, glider_8c)]
    margins = {run['label']: run['result']['margin'][0] for run in runs}
    margins_measured = {name: fin_sets[0][0][0] for name, _, _, _, _, fin_sets in stacks_v1}
    tail_volume = fin_area * 100.0 * (yaw_cp - _BALANCE_MM) / (lifting * 100.0 * span)
    thickness = [row[2] for row in rows]
    cambers = [row[6] / row[1] * 100.0 for row in rows]
    print('\n## TMS-7, V1 and V2 (TMS-7 and V1 as models/TMS-8/v1/README.md has them; V2 computed here)')
    for what, tms7, version1, version2 in (
            ('wing', 'folding, straight, AR 12.1', 'fixed cranked delta, AR 2.1 (4.2 with the tip fins)',
             'fixed, swept %.0f deg at the leading edge, AR %.2f (%.2f on the lattice)' % (
                 sweep['leading'], span ** 2 / area, span ** 2 / lifting / 100.0)),
            ('span', '598 mm (605 printed)', '396 mm (581 across the tip fins)', '%.1f mm over the sharklets' % span),
            ('lifting area', '296 cm^2 of wing + 3 fins (33-36 cm^2 each)', '749 cm^2 + 2 tip fins: 812 cm^2',
             '%.0f cm^2 + 2 elevons: %.0f cm^2' % (area / 100.0, lifting)),
            ('wing section', 'a 2.0-2.4 mm flat plate', 'flat bottom, a 7 mm hump on top: cambered',
             'flat bottom, a %.1f-%.1f mm plateau to a blunt trailing edge, camber %.1f-%.1f %%' % (
                 min(thickness), max(thickness), min(cambers), max(cambers))),
            ('body', '398 mm', '344 mm, square', '%.0f mm, square: V1\'s' % length),
            ('frame', '115.3 g', '~180 g', '~%.0f g with the three fins (an estimate)' % (shell_g + 3.0 * fin_g)),
            ('glider as flown or planned', '213 g (7C) - 287 g (7D)', '240 g (8A), 282 g (8B)',
             '180.8 g (8A), 249 g (8C)'),
            ('wing loading', '7-10 kg/m^2', '3.0-3.7 kg/m^2', '%.1f-%.1f kg/m^2' % (min(loadings), max(loadings))),
            ('L/D', '5.5 measured (a floor)', '6.9 estimated (5.7-8.3), untrimmed',
             '%.1f estimated (%.1f-%.1f), 8C trimmed at %.0f mm; 8A %.1f at its fixed fins\' %.2f; untrimmed %.1f / '
             '%.1f' % (best_8c[1], trims['servos', _BALANCE_MM][2][1], trims['servos', _BALANCE_MM][1][1],
                       _BALANCE_MM, best_8a[1], _TRIM_CL, polars['servos'][0][3], polars['fixed'][0][3])),
            ('best glide', '14 m/s (the sim)', '12.6-14.0 m/s', '%.1f m/s (8A at %.2f) - %.1f m/s (8C at %.2f)' % (
                speed(area_fins, glider_8a, _TRIM_CL), _TRIM_CL, speed(area_fins, glider_8c, best_8c[2]),
                best_8c[2])),
            ('1-g stall', '9 m/s (the sim)', '7.7-8.6 m/s, untrimmed',
             '%.1f m/s, 8C trimmed at the wing\'s stall angle %.1f deg (%.1f m/s at V1\'s %.1f); 8A\'s fixed fins hold '
             '%.2f' % (stall_speed, stall_alpha, speed(area_fins, glider_8c, stall_lift_v1), _V1_STALL_DEG, _TRIM_CL)),
            ('neutral point', '-', '207 mm, 39 % of the mean chord', '%.0f mm, %.0f %%' % (
                glide_fins['neutral'], (glide_fins['neutral'] - plan['mean_leading']) / chord * 100.0)),
            ('pitch control', 'three all-moving tail fins, far behind the CG',
             'two all-moving tip fins ~0.5 MAC behind the CG',
             'two all-moving elevons at the body\'s sides, %.2f MAC behind the balance, %.1fx V1\'s power' % (
                 (glide_fins['fin_centre'] - _BALANCE_MM) / chord,
                 moment_165 * glide_fins['lattice'].area * glide_fins['chord'] / _V1_TIP_FIN_M3)),
            ('yaw', 'the top fin at the tail', 'the same fin at the tail; tail volume ~0.010',
             'V2\'s fin at the tail; tail volume %.3f' % tail_volume),
            ('in the boost', 'wings folded along the body', 'the delta open on top of the stack',
             'the wing open on top of the stack'),
            ('boost margin, wing plane', '+0.24 cal (7C), +0.71-0.84 (7D)',
             '%+.1f cal (8A), %+.1f cal (8B) on the booster fins as measured (the README: -2.2, -1.5 on the STL\'s)'
             % (margins_measured['TMS-8A'], margins_measured['TMS-8B']),
             '%+.1f cal (8A), %+.1f cal (8C); as V1, no downwash credited' % (margins['TMS-8A'], margins['TMS-8C'])),
            ('boost CdA', '0.0010 (TMS-7\'s stack); 7D\'s fitted 0.0025', '0.0031 (computed)',
             '%.4f (8A) - %.4f (8C), computed' % (built['fixed']['cda'], built['servos']['cda']))):
        print('%s: TMS-7 %s | V1 %s | V2 %s' % (what, tms7, version1, version2))
    """Print: the glide."""
    print('\n## The glide (the lattice: the wing, its camber, the elevons; the yaw fin and sharklets edge-on only)')
    for label, glide in (('with the elevons', glide_fins), ('without fins', glide_bare)):
        print('%s: area %.1f cm^2, span %.1f mm, lift slope %.3f /rad, neutral point %.1f mm from the nose (%.1f %% of '
              'the mean chord), span efficiency %.3f' % (
                  label, glide['lattice'].area * 1e4, span, glide['lift_slope'], glide['neutral'],
                  (glide['neutral'] - plan['mean_leading']) / chord * 100.0, glide['efficiency']))
        print('  camber: lift %.4f at zero angle (zero lift at %+.2f deg), moment about the neutral point %.4f' % (
            glide['lift0'], -math.degrees(glide['lift0'] / glide['lift_slope']),
            glide['moment0'] + glide['lift0'] * (glide['neutral'] - _BALANCE_MM) / chord))
    moment_inner = glide_inner['fin_moment'] + glide_inner['fin_lift'] * (165.0 - _BALANCE_MM) / chord
    print('checks: the angle\'s loading reads a span efficiency of %.3f by V1\'s per-strip fit (the elevons\' strips '
          'interleave with the wing\'s) and %.3f by its induced drag in the Trefftz plane; the body strip behind the '
          'wing\'s root (s %.0f-%.0f) cut, the neutral point moves %+.1f mm and the lift (its slope x the area) %+.1f '
          '%%; the elevons\' roots at |x| %.0f (%.0f here): the neutral point %+.1f mm, their pitch power about 165 mm '
          '%+.1f %%' % (
              glide_fins['lattice'].span_efficiency(span / 1000.0, glide_fins['angle']),
              trefftz(glide_fins['lattice'], glide_fins['angle'], span / 1000.0), root_trailing, length,
              glide_cut['neutral'] - glide_fins['neutral'],
              (glide_cut['lift_slope'] * glide_cut['lattice'].area / (glide_fins['lift_slope'] * area_fins) - 1.0)
              * 100.0, _PROTOTYPE_ROOT_MM, elevon_root, glide_inner['neutral'] - glide_fins['neutral'],
              (moment_inner / moment_165 - 1.0) * 100.0))
    print('elevons, per radian: lift %.3f, moment %.3f about %.0f mm (%.3f about V1\'s 165 mm; as a moment %.2e m^3, '
          'V1\'s tip fins %.2e), roll %.3f; their loading\'s centre at s %.1f, %.2f mean chords behind the balance' % (
              glide_fins['fin_lift'], glide_fins['fin_moment'], _BALANCE_MM, moment_165,
              moment_165 * glide_fins['lattice'].area * glide_fins['chord'], _V1_TIP_FIN_M3, glide_fins['roll_power'],
              glide_fins['fin_centre'], (glide_fins['fin_centre'] - _BALANCE_MM) / chord))
    print('trimmed lift coefficient by balance and elevon setting (%s deg, trailing edge up negative); the setting for '
          'a lift coefficient of %.1f; without fins:' % ('/'.join('%.0f' % value for value in _SETTINGS), _TRIM_CL))
    for balance in _BALANCES:
        setting, alpha = trim_setting(glide_fins, balance, _TRIM_CL)
        print('  %3.0f mm (static margin %5.1f %%): %s; %.1f at %+.1f deg, alpha %+.1f; without fins (margin %.1f %%) '
              '%.2f' % (balance, (glide_fins['neutral'] - balance) / chord * 100.0,
                        ' '.join('%6.2f' % trim(glide_fins, balance, value) for value in _SETTINGS), _TRIM_CL,
                        setting, alpha, (glide_bare['neutral'] - balance) / chord * 100.0,
                        trim(glide_bare, balance, 0.0)))
    print('the zero-lift drag (V1\'s build-up on V2\'s areas: friction %.4f x %.1f on the wetted area, %.2f on the '
          'blunt bases -- the rear face %.1f, the wing\'s trailing edge %.1f, the sharklets %.1f, each fin %.2f '
          'cm^2 --, servo heads %.1f cm^2 each beside V1\'s remainder %.1f, the yaw servo\'s head in it; x %.2f, '
          'TMS-7\'s calibration), and the untrimmed polar (V1\'s: every surface at one angle, for reference):' % (
              _SKIN, _FORM, _BASE_CD, rear_face / 100.0, base_trailing / 100.0, plate_base / 100.0, fin_rear / 100.0,
              _SERVO_HEAD_CM2, _REMAINDER_CM2, model_analysis._DRAG_CALIBRATION))
    named = {'servos': 'TMS-8C (three servos)', 'fixed': 'TMS-8A, fins fixed', None: 'TMS-8A finless (cannot trim)'}
    for fins, (_, wetted_cm2, base_cm2, bluff_cm2) in configurations.items():
        factor, full, none, ratio, lift = polars[fins][0]
        print('  %s: wetted %.0f cm^2, bases %.1f cm^2, heads and remainder %.1f cm^2: zero-lift drag %.4f; untrimmed '
              'K %.3f (full suction %.3f, none %.3f), best L/D %.2f at a lift coefficient of %.3f (%.1f-%.1f: friction '
              '0.005-0.007, suction 3/4-1/4)' % (named[fins], wetted_cm2, base_cm2, bluff_cm2, drags[fins][0], factor,
                                                 full, none, ratio, lift, polars[fins][2][3], polars[fins][1][3]))
    print('the trimmed polar (the angle and the elevons that trim each lift coefficient, trim_setting; the drag due to '
          'lift of that loading, halfway between full suction, CL^2 / (pi e AR) with e of the loading, and none, the '
          'wing\'s lift x tan(alpha) + the elevons\' x tan(alpha + setting)), by balance: TMS-8C\'s best L/D at its '
          'lift coefficient (the setting, alpha, e; the bracket as above); TMS-8A\'s fixed fins, set at each balance '
          'for %.2f, glide at that one (the setting, e; the bracket):' % _TRIM_CL)
    for balance in _BALANCES:
        central, high, low = trims['servos', balance]
        fixed_central, fixed_high, fixed_low = trims['fixed', balance]
        print('  %3.0f mm: TMS-8C %.2f at %.3f (%+.1f deg, alpha %+.1f, e %.3f; %.1f-%.1f); TMS-8A %.2f at %.2f '
              '(%+.1f deg, e %.3f; %.1f-%.1f)' % (
                  balance, central[1], central[2], central[3], central[4], central[5], low[1], high[1],
                  fixed_central[1], fixed_central[2], fixed_central[3], fixed_central[5], fixed_low[1], fixed_high[1]))
    print('per instance at %.0f mm (wing loading on the lattice\'s area; speeds at 1 g; trimmed):' % _BALANCE_MM)
    drags_8c = trims['servos', _BALANCE_MM][0][0]
    sinking = int(numpy.argmax(_LIFTS ** 1.5 / drags_8c))
    best_speed, slowest = speed(area_fins, glider_8c, best_8c[2]), speed(area_fins, glider_8c, _LIFTS[sinking])
    print('  TMS-8C, %.1f g: %.2f kg/m^2; stall at alpha %+.1f, where the untrimmed lattice reaches lift %.1f (V1\'s '
          'convention), trimmed with %+.1f deg of elevon: lift %.3f, %.1f m/s (at V1\'s own %.1f deg: %+.1f deg, lift '
          '%.3f, %.1f m/s); minimum sink (lift %.2f) at %.1f m/s, %.2f m/s; best glide (lift %.2f) %.1f m/s, sink %.2f '
          'm/s; Reynolds number %.1e on the mean chord' % (
              glider_8c, glider_8c / 1000.0 / area_fins, stall_alpha, _STALL_CL, stall_setting, stall_lift,
              stall_speed, _V1_STALL_DEG, stall_setting_v1, stall_lift_v1, speed(area_fins, glider_8c, stall_lift_v1),
              _LIFTS[sinking], slowest, slowest * drags_8c[sinking] / _LIFTS[sinking], best_8c[2], best_speed,
              best_speed / best_8c[1], best_speed * chord / 1000.0 / _NU))
    stall_loading = glide_fins['camber'] + glide_fins['angle'] * stall_alpha + glide_fins['symmetric'] * stall_setting
    wing_lift = 2.0 * stall_loading[glide_fins['lattice'].names == 'wing'].sum()
    print('    at the stall the wing\'s panels lift %.3f on the lattice\'s area, %.2f on their own %.1f cm^2; the '
          'trimmed stall\'s lift by balance, at alpha %+.1f: %s' % (
              wing_lift / area_fins, wing_lift / glide_bare['lattice'].area, glide_bare['lattice'].area * 1e4,
              stall_alpha, ', '.join('%.0f mm %.2f' % (balance, trim_angle(glide_fins, balance, stall_alpha)[1])
                                     for balance in _BALANCES)))
    fixed_speed = speed(area_fins, glider_8a, _TRIM_CL)
    print('  TMS-8A, %.1f g: %.2f kg/m^2; its fixed fins glide at a lift coefficient of %.2f alone: %.1f m/s, L/D '
          '%.2f, sink %.2f m/s; Reynolds number %.1e; no board and no servos: a passive glide, no endgame' % (
              glider_8a, glider_8a / 1000.0 / area_fins, _TRIM_CL, fixed_speed, best_8a[1], fixed_speed / best_8a[1],
              fixed_speed * chord / 1000.0 / _NU))
    print('  TMS-8A finless, %.1f g: no positive lift coefficient trims at a stable balance (above): it dives' %
          glider_8a)
    print('the glide for tools/hitl_host.HOST_AIRFRAMES[\'tms8v2\'] (TMS-8C at %.0f g balanced at %.0f mm, trimmed; '
          'tms8v1 is V1\'s untrimmed): air_quality %.1f, trim_ms %.1f (its best L/D\'s lift coefficient %.2f), '
          'stall_ms %.1f (lift %.3f at alpha %+.1f), boost_cda %.4f, mass_g %.0f' % (
              glider_8c, _BALANCE_MM, best_8c[1], best_speed, best_8c[2], stall_speed, stall_lift, stall_alpha,
              built['servos']['cda'], glider_8c))
    print('yaw: the yaw fin\'s centre of pressure at s %.1f, %.0f mm behind the balance; its tail volume S_v l_v / '
          '(S b) %.4f on the lattice; the sharklets\' (%.1f cm^2 at s %.1f) %.4f more by area; the fin %.2f /rad '
          'edge-on on the body, %.2f with no body under it (its root 16 mm up on the servo)' % (
              yaw_cp, yaw_cp - _BALANCE_MM, tail_volume, 2.0 * plate_area / 100.0, plate_s,
              2.0 * plate_area * (plate_s - _BALANCE_MM) / (lifting * 100.0 * span), yaw_slope, yaw_alone))
    """Print: the stack in the boost."""
    print('\n## The stack in the boost (the booster tube %.0f mm inside the bore; s from the glider\'s nose; the 42 mm '
          'tube\'s %.2f cm^2 the reference)' % (model_analysis._BORE_MM, reference_area * 1e4))
    for label, glide in (('with the elevons', glide_fins), ('without fins', glide_bare)):
        glider_slope = glide['lift_slope'] * glide['lattice'].area / reference_area
        total = glider_slope + fins_slope
        print('wing plane, %s: the glider %.1f /rad at %.1f mm, the booster fins %.1f /rad at %.1f mm (the STL\'s '
              '%.1f at %.1f): %.1f /rad at %.1f mm' % (
                  label, glider_slope, glide['neutral'], fins_slope, root_s + fins_centre, stl_slope,
                  stl_root_s + stl_centre, total,
                  (glider_slope * glide['neutral'] + fins_slope * (root_s + fins_centre)) / total))
    print('the glider\'s downwash on the booster fins (its horseshoes at the angle\'s loading, the flow normal to a '
          'fin averaged over its planform; V1 credits none and neither do the margins below): d epsilon / d alpha '
          '%.2f with two fins in the wing\'s plane (+, %.0f mm off its wake\'s plane), %.2f with the four at 45 deg '
          '(x); finless %.2f / %.2f: the fins\' slope x (1 - d epsilon / d alpha), %.1f / %.1f /rad of %.1f' % (
              built['fixed']['downwash'][0], _WAKE_MM, built['fixed']['downwash'][1], built[None]['downwash'][0],
              built[None]['downwash'][1], fins_slope * (1.0 - built['fixed']['downwash'][0]),
              fins_slope * (1.0 - built['fixed']['downwash'][1]), fins_slope))
    for label, fins in (('with the yaw fin', 'fixed'), ('without fins', None)):
        edge = context['edge'] + built[fins]['edge'] + [context['booster_fins']]
        print('edge-on, %s: the nose %.2f at %.0f, %sthe sharklets %.2f at %.0f, the step to the tube %.2f, the '
              'booster fins %.1f: %.1f /rad at %.1f mm' % (
                  label, nose_slope, 73.0, 'the yaw fin %.2f at %.0f, ' % (yaw_slope, yaw_cp) if fins else '',
                  plate_slope, plate_s, step_slope, fins_slope, sum(part[0] for part in edge),
                  sum(part[0] * part[1] for part in edge) / sum(part[0] for part in edge)))
    print('the frame: Body + Lid %.1f g at V1\'s print density (%.3f g/cm^3), each fin %.1f g, each MG90S %.1f g; the '
          'shell alone balances at %.1f mm, with the three fins at %.1f mm' % (
              shell_g, frame_density * 1000.0, fin_g, _SERVO_G, sum(item[0] * item[1] for item in shell) / shell_g,
              sum(item[0] * item[1] for item in shell + fins_items) / (shell_g + 3.0 * fin_g)))
    for fins, configuration in built.items():
        (crossflow_z, crossflow_z_s), (crossflow_y, crossflow_y_s) = configuration['crossflow_z'], \
            configuration['crossflow_y']
        print('crossflow, %s: the wing plane %.1f at %.0f mm, edge-on %.1f at %.0f mm; boost CdA %.5f m^2' % (
            named[fins], crossflow_z, crossflow_z_s, crossflow_y, crossflow_y_s, configuration['cda']))
    print('boost CdA: V1\'s %.4f plus the differences x %.2f -- friction on %+.0f cm^2 of wetted area with the fins '
          '(%+.0f finless; V1 %.0f with its three), %.2f on %+.1f cm^2 more base around the tube with the fins (%+.1f '
          'finless; V1 %.1f with its three fins\' %.1f, V2 %.1f with its fins\' %.1f: the trailing edges, the '
          'sharklets), %.1f cm^2 per servo head against V1\'s %d (8C the same three; 8A none)' % (
              _V1_CDA_M2, model_analysis._DRAG_CALIBRATION, wet / 100.0 + 3.0 * fin_wet - wet_v1_fins,
              wet / 100.0 - wet_v1_fins, wet_v1_fins, _BASE_CD, base_boost + fins_base - base_boost_v1,
              base_boost - base_boost_v1, base_boost_v1, 3.0 * tms7_rear / 100.0, base_boost + fins_base, fins_base,
              _SERVO_HEAD_CM2, _V1_HEADS))
    for run in runs:
        result = run['result']
        profile = result['profile']
        glide = built[run['fins']]['glide']
        print('%s: %.1f g at liftoff, CG %.1f mm (its payload %.1f g at %.1f mm), margin %+.2f cal in the wing\'s '
              'plane, %+.2f cal edge-on (no downwash credited; with it %+.2f (+) / %+.2f (x) in the wing\'s plane); '
              'inertia %.2e / %.4f / %.4f kg m^2; pitch forcing %+.4f; the normal force at zero angle CN0 %+.2f (the '
              'glider\'s lift %+.3f), %.2f deg of the stack\'s angle of attack, %s' % (
                  run['label'], result['stack_g'], result['cg'], result['payload_g'], result['payload_s'],
                  *result['margin'], *result['downwash'], profile['inertia_roll'], profile['inertia_pitch'],
                  profile['inertia_yaw'], profile['pitch_forcing'], result['normal'],
                  result['normal'] * reference_area / glide['lattice'].area,
                  math.degrees(abs(result['normal']) / profile['cn_alpha'][0]),
                  'cn_zero' if 'cn_zero' in profile else 'the camber\'s alone: left out of the profile'))
        print('  %s %s' % (_PROFILES[run['label']], stacks_line(profile)))
        # the zero-angle loading's own downwash at the booster fins (+): in no margin and no profile
        wash = downwash(dict(glide, angle=glide['camber'] + glide['symmetric'] * run['setting']), root_s,
                        _BOOSTER_FINS)[0] * math.sin(math.radians(1.0))
        wash_force = -fins_slope * wash
        wash_forcing = -wash_force * reference_area * (root_s + fins_centre - result['cg']) / 1000.0 \
            / profile['inertia_pitch']
        print('  not modelled: the zero-angle loading\'s downwash at the booster fins (+) %+.2f deg, their normal '
              'force %+.2f against the glider\'s CN0 %+.2f, their forcing %+.4f, %.0f %% of the stack\'s %+.4f' % (
                  math.degrees(wash), wash_force, result['normal'], wash_forcing,
                  wash_forcing / profile['pitch_forcing'] * 100.0, profile['pitch_forcing']))
    fixed_run = next(run for run in runs if run['setting'])  # 8A, its fins at the glide's setting
    fixed_profile, cn_zero = fixed_run['result']['profile'], fixed_run['result']['normal']
    pitch_slope = fixed_profile['cn_alpha'][0]
    ahead = fixed_profile['pitch_forcing'] * fixed_profile['inertia_pitch'] / (cn_zero * reference_area)

    def circle(kilograms: float, margin: float) -> tuple:
        """
        8A's turn under its fixed fins' normal force at `margin` cal (math.inf: the force alone): (the angle of
        attack its built-in moment trims, degrees; the radius, m), 2 m / (rho S |CN|).
        """
        alpha = cn_zero * ahead / (pitch_slope * margin * model_analysis._DIAMETER_MM / 1000.0)
        return math.degrees(alpha), 2.0 * kilograms / (model_analysis._RHO * reference_area
                                                       * abs(cn_zero + pitch_slope * alpha))

    print('%s: its fins\' normal force acts %.0f mm ahead of the CG with their moment; it bends the path toward the '
          'ventral side, in a circle of %.0f m at liftoff, %.0f m at burnout as at an infinite margin (the force '
          'alone); a positive margin trims the stack nose-ventral and tightens it: %s' % (
              fixed_run['label'], ahead * 1000.0, circle(fixed_profile['mass_kg'], math.inf)[1],
              circle(fixed_profile['mass_kg'] - stack_dynamics.PROPELLANT_KG, math.inf)[1],
              ', '.join('%+.0f cal %+.1f deg, %.0f m' % ((margin,) + circle(fixed_profile['mass_kg'], margin))
                        for margin in _CIRCLE_MARGINS)))

    def moved(shared: dict = context, extra_g: float = 0.0, changes: dict = None) -> str:
        """
        Each run's margins at the balance moved, (wing plane, edge-on) in calibers: another `shared` context, `extra_g`
        more booster, or its configuration's `changes` (then the runs with fins only).
        """
        cells = []
        for run in runs:
            if run['fins'] or not changes:
                result = stack(shared, dict(built[run['fins']], **(changes or {})), run['glider_g'],
                               run['booster_g'] + extra_g, _BALANCE_MM, run['setting'])
                cells.append('%s %+.3f / %+.3f' % ((run['label'],) + tuple(
                    numpy.subtract(result['margin'], run['result']['margin']))))
        return ', '.join(cells)

    aft = model_analysis._BORE_MM - bore_depth  # the tube seated at V2's bulkhead
    seated = dict(context, booster=[(item[0], item[1] + aft) + item[2:] for item in booster_items],
                  motor=(motor[0], motor[1] + aft) + motor[2:], booster_fins=(fins_slope, root_s + fins_centre + aft))
    yaw_other = next(place for place in (slot[0] + _SHAFT_FROM_END_MM, slot[1] - _SHAFT_FROM_END_MM)
                     if place != yaw_hub)
    print('the margins moved, wing plane / edge-on (cal):')
    print('  the tube seated at the bulkhead, %.1f mm in against V1\'s %.0f (the stack %.0f mm): %s' % (
        bore_depth, model_analysis._BORE_MM, stack_mm + aft, moved(seated)))
    print('  the yaw fin\'s shaft at the slot\'s other place, s %.2f (its trailing edge %+.1f mm from the tail, the '
          'tail volume %+.1f %%): %s' % (
              yaw_other, yaw_other + hub_to_trailing - length,
              ((yaw_other + fin_cp_y - _BALANCE_MM) / (yaw_cp - _BALANCE_MM) - 1.0) * 100.0,
              moved(changes={'edge': [(yaw_slope, yaw_other + fin_cp_y)]})))
    print('  the elevons\' roots at |x| %.0f: %s' % (_PROTOTYPE_ROOT_MM, moved(changes={'glide': glide_inner})))
    print('  a gram more booster: %s' % moved(extra_g=1.0))
    print('V1 on the booster fins as measured (tools/model_analysis.py\'s glider, %.1f /rad at %.1f mm in the wing\'s '
          'plane; its yaw fin %.2f at %.1f edge-on; the same nose, step and booster; the profile\'s keys the booster '
          'fins set, V1\'s formulas): %s' % (
              _V1_GLIDER[0], _V1_GLIDER[1], yaw_v1[0], yaw_v1[1], '; '.join(
                  '%s %.0f g balanced at %.0f mm, %.1f g at liftoff, CG %.1f mm: %+.2f / %+.2f cal, cn_alpha (%.1f, '
                  '%.1f), damping_m4 (%.1e, %.1e) (the STL\'s 85 mm fins, its STACKS entry\'s: %+.2f / %+.2f, '
                  '(%.1f, %.1f), (%.1e, %.1e))' % (
                      name, glider_g, balance, stack_g, cg_v1, *fin_sets[0][0], *fin_sets[0][1], *fin_sets[0][2],
                      *fin_sets[1][0], *fin_sets[1][1], *fin_sets[1][2])
                  for name, glider_g, balance, stack_g, cg_v1, fin_sets in stacks_v1)))
    """Print: what would change the margin, and whether the balance is reachable."""
    print('\nthe margin in the wing\'s plane by booster fin span (the measured fin\'s chords and sweep; with their '
          'mass at %.2f g/cm^2 beyond the measured, and weightless; no downwash credited, and with it, + / x), at '
          '%.0f mm:' % (model_analysis._FIN_AREAL_G, _BALANCE_MM))
    sets = [('the STL\'s %.0f mm' % _STL_BOOSTER_FINS[0], stl_slope, stl_root_s + stl_centre, 0.0,
             {fins: downwash(built[fins]['glide'], stl_root_s, _STL_BOOSTER_FINS) for fins in ('fixed', None)})]
    for fin_span_mm in _BOOSTER_SPANS:
        slope, centre, extra = booster_fin_set(fin_span_mm)
        fin_set = (fin_span_mm,) + _BOOSTER_FINS[1:3] + (_BOOSTER_FINS[3] * fin_span_mm / _BOOSTER_FINS[0],)
        sets.append(('%3.0f mm' % fin_span_mm, slope, root_s + centre, extra,
                     {fins: built[fins]['downwash'] if fin_set == _BOOSTER_FINS else
                      downwash(built[fins]['glide'], root_s, fin_set) for fins in ('fixed', None)}))
    for label, slope, centre, extra, ratios in sets:
        cells = []
        for run in runs:
            ratio = ratios['fixed' if run['fins'] else None]
            heavy, light = (flown(run, booster=(slope, centre, mass, ratio)) for mass in (extra, 0.0))
            cells.append('%s %+.2f (weightless %+.2f; with the downwash %+.2f / %+.2f, weightless %+.2f / %+.2f)' % (
                run['label'], heavy['margin'][0], light['margin'][0], *heavy['downwash'], *light['downwash']))
        print('  %s, %.1f /rad, %+.0f g, d epsilon / d alpha %.2f / %.2f (finless %.2f / %.2f): %s' % (
            label, slope, extra, *ratios['fixed'], *ratios[None], '; '.join(cells)))
    print('nose ballast at s %.0f mm (the stack, the glider\'s new balance, the margin in the wing\'s plane: no '
          'downwash credited, and with it, + / x):' % _BALLAST_S_MM)
    for ballast in _BALLASTS:
        cells = []
        for run in runs:
            ballasted = flown(run, ballast=(ballast, _BALLAST_S_MM))
            cells.append('%s %.0f g, %.0f mm, %+.2f (%+.2f / %+.2f)' % (
                run['label'], ballasted['stack_g'],
                (run['glider_g'] * _BALANCE_MM + ballast * _BALLAST_S_MM) / (run['glider_g'] + ballast),
                ballasted['margin'][0], *ballasted['downwash']))
        print('  %3.0f g: %s' % (ballast, '; '.join(cells)))
    print('the reachable balance (the frame at its estimate, the payload what the weighing leaves; its centre at the '
          'cavity\'s front, s %.0f, the most forward it can sit, but for what fits the nose\'s hollow; a point payload '
          'at the very nose, s 0, beside it):' % _CAVITY_MM)
    shell_moment = sum(item[0] * item[1] for item in shell)
    for name, glider_g, _, fins in _INSTANCES:
        fixed = built[fins]['frame'] + built[fins]['servos']
        fixed_g = sum(item[0] for item in fixed)
        fixed_moment = sum(item[0] * item[1] for item in fixed)
        cells = []
        for frame in _FRAMES:  # Body + Lid at another mass, its CG kept: the payload takes the difference
            moment = fixed_moment + (frame / shell_g - 1.0) * shell_moment
            cells.append('%.0f g: %+.0f mm' % (frame, (glider_g * _BALANCE_MM - moment)
                                               / (glider_g - fixed_g + shell_g - frame)))
        # Body + Lid's mass that balances at _BALANCE_MM with the payload's centre at the cavity's front
        needed = (glider_g * _BALANCE_MM - fixed_moment + shell_moment - (glider_g - fixed_g + shell_g) * _CAVITY_MM) \
            / (shell_moment / shell_g - _CAVITY_MM)
        reachable = (fixed_moment + (glider_g - fixed_g) * _CAVITY_MM) / glider_g
        print('  %s: fixed %.1f g at %.1f mm, the payload %.1f g; at the cavity\'s front it balances at %.1f mm (a '
              'point payload at s 0: %.1f mm), and %.0f mm needs Body + Lid at %.1f g there (the estimate %.1f); at '
              '%.0f mm the payload sits at %+.1f mm; with Body + Lid at %s%s' % (
                  name, fixed_g, fixed_moment / fixed_g, glider_g - fixed_g, reachable, fixed_moment / glider_g,
                  _BALANCE_MM, needed, shell_g, _BALANCE_MM,
                  (glider_g * _BALANCE_MM - fixed_moment) / (glider_g - fixed_g), ', '.join(cells),
                  '; at %.1f mm a lift coefficient of %.1f takes %+.1f deg, and the fins fixed at %+.1f deg trim '
                  '%.2f' % (reachable, _TRIM_CL, trim_setting(glide_fins, reachable, _TRIM_CL)[0], trim_fins,
                            trim(glide_fins, reachable, trim_fins)) if fins == 'fixed' else ''))
    """Print: by balance."""
    print('\n## By balance (8A\'s fixed elevons set for a lift coefficient of %.1f at each; the payload where the '
          'balance needs it; the margins in calibers, wing plane / edge-on, no downwash credited; the built-in moment '
          'and normal force)' % _TRIM_CL)
    for balance in _BALANCES:
        cells = []
        for run in runs:
            moved = flown(run, balance)
            setting = trim_setting(glide_fins, balance, _TRIM_CL)[0] if run['setting'] else 0.0
            cells.append('%s%s: payload at %+.0f, CG %.1f, %+.2f / %+.2f, forcing %+.4f, CN0 %+.2f' % (
                run['label'], ' %+.1f deg' % setting if run['setting'] else '', moved['payload_s'], moved['cg'],
                *moved['margin'], moved['profile']['pitch_forcing'], moved['normal']))
        print('  %3.0f mm: %s' % (balance, '; '.join(cells)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
