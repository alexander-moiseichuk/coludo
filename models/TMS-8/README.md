# TMS-8: the 3D model (V2) and what its shape means for flight

TMS-8 is the model; **TMS-8A, 8B, 8C** (and maybe 8D) are its instances (the naming, 2026-11-15). **V2** landed in
`63c89b8` (2026-11-26), a more classical layout with thinner wings: `glider/` (Body, Lid and its own Fin; `glider.stl`
the Body and Lid together) and `booster/` (Bottom, Top, Cap, Fin Extender; `booster.stl` the assembly, with a nose cone
for a booster-alone flight), the booster V1's. **8A and 8C fly V2; 8B keeps V1**, whose glider and analysis are in
[`v1/`](v1/README.md).

<p align="center">
  <img src="../../doc/photos/TMS-8_glider_turntable.png" width="480" alt="The TMS-8 glider (V2): a black swept wing with sharklets, and its three fins in yellow at the tail: two elevons behind the wing and the yaw fin on top">
</p>

V2 reuses TMS-7's scheme, the wing first and the fins after it, with bigger fins and a fixed wing (the operator,
2026-11-26). The glider is a **fixed swept wing** on V1's square body: strakes on V1's 71° line from the body's sides
to a crank 62.5 mm out, then outer panels swept 35.7° at the leading edge to sharklets at the tips; the body runs on
behind the wing's root to the tail. The fins are **V2's own `Fin.stl`**, three at the body's tail as on TMS-7, each on
an MG90S in 8C:
- two elevons through the body's side windows, level with the wing and behind it, all-moving;
- the yaw fin through the top slot;
- their trailing edges at the tail ("trailing edges at the tail as on TMS-7": the operator, 2026-11-26).

Everything below is measured from the meshes or computed from them; masses are the operator's weighings, and
**nothing here has flown yet**. `tools/model_analysis_v2.py` prints every number of the analysis from the STLs, with
V1 and TMS-7 beside it; the 6-DoF's come from `tools/stack_dynamics.py` flying its profiles. The simulator's flights
are in [doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md).

## The instances

| instance | frame | glider | booster, no motor | stack with an F15 | carries | control |
|---|---|---|---|---|---|---|
| TMS-8A | V2 | 180.8 g | 135.0 g | 414.6 g | Luckfox, camera, logger, battery; three fins fixed: the elevons at -7.9°, the yaw fin straight (or the elevons at neutral, or no fins) | none: no servos, no board, a passive glide |
| TMS-8B | V1 ([`v1/`](v1/README.md)) | 282 g | 123 g | 503.8 g | TMS-7C's electronics (v0.1, plan B): Luckfox camera + telemetry | none (passive) |
| TMS-8C | V2 | 249.0 g | 136.5 g | 484.3 g | the battery, three MG90S, three V2 fins, TMS-7F's electronics (v1.1, Rust) | active; BOOSTING passive |

- **The weighings:** the operator's of 2026-11-26, the V2 gliders with their lids; 8A's booster is the 2026-11-15
  weighing. The F15-4 is 98.8 g, as everywhere in the launches; the rail is 1.5 m.
- **Balance:** both V2 gliders at **172 mm**, the 344 mm body's middle (the operator, 2026-11-26: "approx in center").
  It is also the moments' reference (V1's was 165, its 8B balance), and whatever depends on it is also given by
  balance, 150-190 mm.
- **The frame:** Body + Lid at V1's print density, 120.4 g; each V2 fin 6.7 g at TMS-7's printed fin density; each
  MG90S 13.4 g. That is ~141 g with the three fins, an estimate until it is weighed.
- **8A's fins are open** (the questions below), so 8A is computed three ways: the three fins fixed, the elevons at
  -7.9° (the yaw fin straight), the setting that trims a lift coefficient of 0.3 at 172 mm (`tms8a_v2`); fixed at
  neutral (`tms8a_v2_neutral`); none (`tms8a_v2_finless`). With no servos and no board its glide is passive at its
  fins' setting, and it flies no endgame.
- **8C's elevons in the boost:** neutral. [Its config](../../launches/20261205/TMS-8/README.md) keeps BOOSTING
  passive (`"boost_active": false`).

## Geometry (from the STL)

s is millimetres aft of the glider's nose, x across the span from the centre line, z up from the wing's flat bottom.

| | |
|---|---|
| Body length | **344 mm**; the body 60 x 45 mm outside with 1.5 mm walls (V1's too: V1's page has 57 x 45, the inside width) |
| Wing span | **470.6 mm** over the sharklets, 464.6 mm between their inner faces |
| Planform | **686.3 cm²** with the body, its centroid at s 212.1; **810.1 cm²** with the two elevons (the lattice) |
| Mean aerodynamic chord | 186.3 mm, its leading edge at s 119.1; AR 3.23 (V1: 749.4 cm², 225.2 mm, 2.09) |
| The wing outside the body | 484.6 cm² outside the body strip (\|x\| ≤ 30, 201.6 cm²): the strakes to the crank at x 62.5, 109.4 cm²; the outer panels, 369.8 cm²; the sharklets' top edges, 5.4 cm². Its MAC 123.8 mm from s 165.4 at \|x\| 121.5; AR 3.48 on its own 410.6 mm |
| The outer panel's edges carried to the centre line | root 140.8, tip 90.0 mm (taper 0.64), 536.2 cm², AR 4.03, MAC 117.3 mm at \|x\| 107.6 |
| Leading edge | the strake on V1's 71.0° line (s = -49.3 + 2.899x) to the crank, then 35.7° (s = 86.89 + 0.7192x); the quarter chord swept 33.6° |
| Trailing edge | unswept at s 249.2 out to x 43.0, then 26.6° (s = 227.74 + 0.5002x) to s 343.9 at the tips |
| Wing section | a flat bottom and a 3.5-4.0 mm plateau to a blunt trailing edge: 1.9-3.9 % thick, the camber 0.3-1.4 % (below) |
| Sharklets | 3.0 mm plates at \|x\| 232.3-235.3, kites from s 254.0 to the tail, 20 mm tall at the trailing edge: 9.1 cm² each from the side, the centroid at s 314.0 |
| Servo openings | side windows 23.30 x 12.30 mm through the walls at s 295.17-318.47, centred on z 0; the yaw slot 12.30 x 23.30 mm in the top skin at s 291.76-315.06 |
| Payload space | to s 55 the nose is solid up to 1.5 mm over the wing's plane, under a 7-8 mm hollow; from 55 the 1.5 mm skins enclose it, 43 mm wide there |
| Rear bore | 43.5 mm across (V1 42.5), 24.0 mm deep to the bulkhead: it takes the booster tube's top end |
| Rear face | 21.1 cm² with the bore open (V1 21.2), 7.3 cm² around the 42 mm tube |
| Wetted area | 1,629 cm² for the body and lid (V1 by the same count 1,731; V1's page 1,775), plus 129.2 cm² per fin, both faces (TMS-7's 66.2) |
| Frontal area | 44.5 cm² for the glider (V1 54.9), plus 4.33 cm² per fin; 6.1 cm² of booster fins outside the tube as the STL's silhouette shows them (6.6 at the measured span; V1's page has 10.6, by a method not recorded) |

**The section** (the z-buffers; the mean line is (top + bottom) / 2, the chord line runs from the leading edge to the
trailing edge; the full thickness is first reached at the share of the chord given):

| x | chord | thickness | reached at | trailing edge | chord line | camber |
|---|---|---|---|---|---|---|
| 31 mm | 208.2 mm | 4.00 mm (1.9 %) | 76 % | 4.00 mm | +0.55° (trailing edge up) | 0.64 mm (0.31 %) at 18 % |
| 62 mm | 127.8 mm | 3.92 mm (3.1 %) | 64 % | 3.92 mm | +0.88° | 0.69 mm (0.54 %) at 65 % |
| 100 mm | 118.8 mm | 3.83 mm (3.2 %) | 60 % | 3.83 mm | +0.92° | 0.75 mm (0.63 %) at 61 % |
| 150 mm | 107.8 mm | 3.70 mm (3.4 %) | 54 % | 3.64 mm | +0.97° | 0.85 mm (0.79 %) at 55 % |
| 200 mm | 96.8 mm | 3.58 mm (3.7 %) | 47 % | 2.30 mm | +0.68° | 1.24 mm (1.28 %) at 47 % |
| 231 mm | 90.0 mm | 3.50 mm (3.9 %) | 42 % | 2.30 mm | +0.73° | 1.26 mm (1.40 %) at 42 % |

The blunt trailing edge's base is 13.4 cm² (V1: 2.1).

| booster (V1's, shared) | |
|---|---|
| Fins as measured (the operator, 2026-11-26) | span **93 mm** from the tube, root 98, tip 70, the tip's leading edge 28 mm back (16.8°), the trailing edge unswept: **78.1 cm²** each, a full-span trapezoid |
| Fins as the STL has them (Bottom + Fin Extender) | span 85, root 99.5, tip 69, set back 30.5: 71.6 cm² each |
| Stack | **648 mm** from the glider's nose to the motor cap, the tube 25 mm inside the bore |

The tube, its lugs and the fin can are as on [V1's page](v1/README.md). The measured fins' trailing edge is put where
the STL's is, so their root's leading edge sits 1.5 mm aft of the STL's.

### Derived geometry

| Component | Span [mm] | Root chord [mm] | Tip chord [mm] | Planform [cm²] | STL volume [cm³] | Notes |
|---|---|---|---|---|---|---|
| Wing with the body | 470.6 | 344 | 90.0 | 686.3 | 234.69 (Body) | swept wing, AR 3.23 |
| Lid | — | — | — | — | 41.06 | 56 x 248 mm, a solid plate on the body's top |
| Elevon (x2) | 121.5 | 66.5 (78.5 at the blade's root) | 21.8 | 64.6 each | 22.48 each | V2's `Fin.stl`, all-moving, level behind the wing |
| Yaw fin | 121.5 | 66.5 | 21.8 | 64.6 | 22.48 | V2's `Fin.stl`, on the top slot's servo |
| Sharklet (x2) | 20 tall | 90 long | — | 9.1 each, from the side | 2.72 each | 3.0 mm kites at the tips |
| **Lifting total (the lattice)** | **470.6** | — | — | **810.1** | | **AR 2.73** |
| Booster fin, measured (x4) | 93 | 98 | 70 | 78.1 each | | the STL's 85 / 99.5 / 69: 71.6 |

- **V2's `Fin.stl`:** 64.6 cm² exposed; its hub 40.0 mm ahead of the trailing edge; its centre of pressure, the quarter
  of its chord-weighted mean chord, 3.7 mm ahead of the hub (V1's yaw fin: 4.9), its area's centroid 10.6 mm behind
  it; 6.7 g; its blunt rear faces 3.97 cm² (TMS-7's fin 2.62).
- **Where the fins sit** (the meshes cannot tell; constants at the module's top):
  - an MG90S's head holds its fin 16 mm beyond the skin its ears sit on (V1's convention), so the elevons' roots are
    at |x| 46.0 and the yaw fin's at z 38.5;
  - each opening allows two places for the MG90S's offset shaft, and the one that puts the trailing edge nearest the
    tail is taken: the elevons' shafts at s 301.06, their trailing edges at 341.06, 2.9 mm short of the tail at
    343.97; the yaw fin's shaft at s 309.16, its trailing edge at 349.16, 5.2 mm past the tail (a question below).

## TMS-7, V1 and V2

The TMS-7 and V1 cells are [V1's page](v1/README.md)'s, shortened, with three changes: V1's boost margin is this
analysis's, on the booster fins as measured; its neutral point comes from V1's glide section; and the "untrimmed" on
its L/D and stall is this analysis's. V1's polar puts every surface at one angle: the trimmed glider V1's page
assumes, without the cost of its trim. V2's cells are computed.

| | TMS-7 glider | V1 | V2 |
|---|---|---|---|
| Wing | folding, straight, **AR 12.1** | fixed cranked delta, AR 2.1 (4.2 with the tip fins) | fixed, swept 36° at the leading edge, **AR 3.23** (2.73 on the lattice) |
| Span | 598 mm (605 printed) | 396 mm (581 across the tip fins) | 470.6 mm over the sharklets |
| Lifting area | 296 cm² of wing + 3 fins (33-36 cm² each) | 749 cm² + 2 tip fins: 812 cm² | 686 cm² + 2 elevons: **810 cm²** |
| Wing section | a 2.0-2.4 mm flat plate | flat bottom, a 7 mm hump on top: cambered | flat bottom, a 3.5-4.0 mm plateau to a blunt trailing edge, camber 0.3-1.4 % |
| Body | 398 mm | 344 mm, square | 344 mm, square: V1's |
| Frame | 115.3 g | ~180 g | ~141 g with the three fins (an estimate) |
| Glider as flown or planned | 213 g (7C) - 287 g (7D) | 240 g (8A), 282 g (8B) | 180.8 g (8A), 249 g (8C) |
| Wing loading | 7-10 kg/m² | 3.0-3.7 kg/m² | 2.2-3.1 kg/m² |
| L/D | **5.5 measured** (a floor) | 6.9 estimated (5.7-8.3), untrimmed | **5.4 estimated** (4.5-6.9), 8C trimmed at 172 mm; 5.8 for 8A at its fixed fins' 0.30; untrimmed 6.4 / 7.0 |
| Best glide | 14 m/s (the sim) | 12.6-14.0 m/s | 10.9 m/s (8A at 0.30) - 13.3 m/s (8C at 0.28) |
| 1-g stall | 9 m/s (the sim) | 7.7-8.6 m/s, untrimmed | 9.0 m/s, 8C trimmed at the wing's stall angle, 17.1° (9.3 m/s at V1's 16.2°); 8A's fixed fins hold 0.30 |
| Neutral point | — | 207 mm, 39 % of the mean chord | 191 mm, 39 % |
| Pitch control | three all-moving tail fins, far behind the CG | two all-moving tip fins ~0.5 MAC behind the CG | two all-moving elevons at the body's sides, 0.46 MAC behind the balance: **2.7x V1's power** |
| Yaw | the top fin at the tail | the same fin at the tail; tail volume ~0.010 | V2's fin at the tail; tail volume **0.023** |
| In the boost | wings folded along the body | the delta open on top of the stack | the wing open on top of the stack |
| Boost margin in the wing's plane | +0.24 cal (7C), +0.71-0.84 (7D) | -2.0 cal (8A), -1.4 cal (8B) on the measured booster fins (V1's page: -2.2, -1.5 on the STL's) | **-2.9 cal (8A), -2.2 cal (8C)**; as V1, no downwash credited |
| Boost CdA | 0.0010 (TMS-7's stack); 7D's fitted 0.0025 | 0.0031 (computed) | 0.0030 (8A) - 0.0033 (8C), computed |

On the same booster fins V2's 8C is **0.83 cal worse** than V1's 8B (-2.19 against -1.36), and V2's 8A 0.88 cal worse
than V1's 8A (-2.89 against -2.01).

V2 fixes V1's trim and not its boost. Its elevons have 2.7x the pitch power of V1's tip fins: they trim a gliding lift
coefficient of 0.3 at -7.9° at 172 mm, where V1's tip fins needed -20° and more at a 205 mm balance. The trim costs
drag: 8C's L/D is 5.4 trimmed against 6.4 untrimmed. In the boost V2's wing still lifts ahead of the stack's CG, and
the stack is less stable than V1's. V2 is not the concept V1's page drew under that name: the concept cut V1's wing
to 535 cm² on a 396 mm span (cut 100 mm, 421 cm² on 332 mm). V2 took its elevons but keeps 810 cm² on 470.6 mm, as
much as V1's 812, so the concept's +0.55 to +1.0 cal with 150-220 mm booster fins does not carry over (8C: -1.37 to
-0.64 cal at print density). The two sections below take the trim and the boost in turn.

## The glide

**Method.** V1's vortex lattice (checked on textbook wings on [V1's page](v1/README.md)), on V2's whole silhouette as
the lifting plate:
- the body strip behind the wing's root (s 249-344) is in it: cutting it moves the neutral point 0.9 mm and the lift
  2 %;
- the elevons sit 2 mm under the wing's plane, their planform from V2's `Fin.stl`;
- the camber is read only for 30 < |x| < 232.3, and clamped to each strip's chord;
- the yaw fin and the sharklets act edge-on only;
- the span efficiency is that of the total circulation per span position, V1's 19-term Fourier fit of it: V2's
  elevons share the wing's span, so V1's per-strip fit read them wrongly, 0.920. A Trefftz-plane check reads 0.983.

| | with the elevons | without fins (8A finless) | V1 (its page) |
|---|---|---|---|
| Area | 810.1 cm² | 683.5 cm² | 812 cm² |
| Lift slope | **2.691 /rad** | 2.886 /rad | 2.63 /rad |
| Neutral point | **190.8 mm** from the nose, 38.5 % of the mean chord | 183.6 mm, 34.6 % | 207 mm, 39 % |
| Span efficiency (inviscid) | 0.984 | 0.984 | 0.71 |
| The camber's lift at zero angle | -0.0022; zero lift at +0.05° | -0.0062 | 0.059; zero lift at -1.3° |
| The camber's moment about the neutral point | **-0.0082, nose-down** | -0.0082 | -0.021 |

**The elevons**, per radian: lift 0.786; moment -0.359 about 172 mm (-0.389 about V1's 165 mm); as a moment,
-5.86·10⁻³ m³ against V1's tip fins' -2.19·10⁻³, **2.7x**; roll 0.141. Their loading's centre, the elevons with what
they induce on the wing, is at s 257.1, 0.46 MAC behind the balance.

**The trim.** The lift coefficient the glider settles at, by balance and elevon setting (trailing edge up negative):

| balance | static margin | 0° | -5° | -10° | -15° | -20° | the setting (angle of attack) for CL 0.3 | finless: margin, CL |
|---|---|---|---|---|---|---|---|---|
| 150 mm | 21.9 % | -0.04 | 0.07 | 0.19 | 0.30 | 0.41 | -15.1° (10.9°) | 18.0 %, -0.05 |
| 165 mm | 13.8 % | -0.06 | 0.12 | 0.29 | 0.47 | 0.65 | -10.2° (9.4°) | 10.0 %, -0.08 |
| **172 mm** | **10.1 %** | **-0.08** | **0.16** | **0.40** | **0.65** | **0.89** | **-7.9° (8.7°)** | **6.2 %, -0.13** |
| 180 mm | 5.8 % | -0.14 | 0.28 | 0.70 | 1.13 | 1.55 | -5.2° (8.0°) | 1.9 %, -0.43 |
| 190 mm | 0.4 % | -1.99 | — | — | — | — | -1.9° (7.0°) | -3.5 %, unstable |

- **At neutral elevons V2 dives at every balance** (-0.04 to -0.26 from 150 to 185 mm). It glides at 0.3 with -7.9°
  at 172 mm, -15.1° at 150 and -5.2° at 180: about 3.3° more trailing edge up per 10 mm forward.
- **Without fins it cannot trim a positive lift coefficient at a stable margin:** its camber's moment about the
  neutral point is negative. Finless, 8A dives.
- At 190 mm, 0.4 % ahead of the neutral point, the elevons' columns run away and are left out.

**The polar** (V1's drag build-up on V2's measured areas, x TMS-7's 0.88, as V1's was checked against TMS-7's
measured boost drag):
- **Zero-lift drag:**
  - skin friction 0.006 x 1.1 on the wetted area: 1,629 cm² for the body and lid, plus 129.2 cm² per fin;
  - 0.12 on the blunt bases: the rear face 21.1, the wing's trailing edge 13.4, the sharklets' edges 1.2 and each
    fin's rear faces 3.97 cm², 47.6 cm² with the fins, 35.7 without;
  - the exposed servo heads, 1.2 cm² each, beside V1's fixed 1.5 cm² remainder, which holds the yaw servo's head: 8C
    counts 2.4 + 1.5, 8A 0.3.
- **Trimmed:** V2 glides only with its elevons trailing edge up, on 8C's servos as on 8A's fixed fins. At each lift
  coefficient the angle and the elevons that trim it at the balance give the loading. Its drag due to lift lies
  halfway between full leading-edge suction, CL² / (π e AR) with e of that loading, and none: the wing's lift x
  tan α plus the elevons' x tan(α + setting). The bracket is friction 0.005 with 3/4 suction to 0.007 with 1/4.
  8C's polar is scanned over 0.10-0.80 for its best L/D; 8A's fixed fins glide at the one lift coefficient they are
  set for, 0.30.
- **Untrimmed** (every surface at one angle, V1's way), for reference:

  | | wetted | bases | heads + remainder | zero-lift drag | K (full suction / none) | best L/D at CL | bracket |
  |---|---|---|---|---|---|---|---|
  | TMS-8C (servos) | 2,016 cm² | 47.6 cm² | 3.9 cm² | **0.0249** | 0.245 (0.118 / 0.372) | 6.40 at 0.319 | 5.4-7.8 |
  | TMS-8A, fins fixed | 2,016 cm² | 47.6 cm² | 0.3 cm² | 0.0210 | 0.245 | 6.97 at 0.293 | 5.9-8.6 |
  | TMS-8A finless (cannot trim) | 1,629 cm² | 35.7 cm² | 0.3 cm² | 0.0197 | 0.223 (0.100 / 0.347) | 7.53 at 0.297 | 6.3-9.4 |

  V1's 6.9 is untrimmed too. Its tip fins trim 0.3 only with -20° and more at a 205 mm balance, so on V2's footing
  V1's would be lower; it is not computed here (V1's analysis stays as published).

**The trimmed polar by balance:** 8C's best L/D at its lift coefficient, and 8A's fixed fins at the 0.30 they are set
for at each balance:

| balance | TMS-8C: best L/D at CL (elevons, angle of attack, e; bracket) | TMS-8A at CL 0.30 (elevons, e; bracket) |
|---|---|---|
| 150 mm | 4.38 at 0.233 (-12.1°, 8.5°, 0.654; 3.6-5.7) | 4.49 (-15.1°, 0.672; 3.6-6.1) |
| 160 mm | 4.82 at 0.253 (-10.2°, 8.4°, 0.762; 4.0-6.2) | 5.06 (-11.8°, 0.774; 4.1-6.7) |
| 165 mm | 5.05 at 0.265 (-9.2°, 8.4°, 0.815; 4.2-6.5) | 5.36 (-10.2°, 0.824; 4.3-7.1) |
| **172 mm** | **5.38 at 0.280 (-7.5°, 8.2°, 0.883; 4.5-6.9)** | **5.77 (-7.9°, 0.887; 4.7-7.5)** |
| 180 mm | 5.76 at 0.298 (-5.2°, 7.9°, 0.944; 4.8-7.3) | 6.23 (-5.2°, 0.945; 5.1-8.0) |
| 185 mm | 5.98 at 0.308 (-3.6°, 7.7°, 0.969; 5.0-7.5) | 6.49 (-3.6°, 0.968; 5.4-8.2) |
| 190 mm | 6.18 at 0.318 (-1.9°, 7.4°, 0.981; 5.2-7.7) | 6.71 (-1.9°, 0.980; 5.6-8.4) |

- **The trim costs 8C 16 %** of its untrimmed L/D at 172 mm (6.40 → 5.38), and more the further forward it balances:
  the elevons push down and the wing lifts the more, its loading further from elliptic (e 0.65 at 150 mm).
- **8A pays it too:** 5.77 at its fixed 0.30, against 6.97 untrimmed.

**Per instance at 172 mm, trimmed:**

| | TMS-8A (fins fixed), 180.8 g | TMS-8C, 249.0 g |
|---|---|---|
| Wing loading (the lattice's area) | 2.23 kg/m² | 3.07 kg/m² |
| 1-g stall, trimmed at the wing's stall angle | — (its fixed fins hold 0.30) | **9.0 m/s**: lift 0.606 at α 17.1°, the elevons at -14.2° (at V1's 16.2°: 9.3 m/s, lift 0.572) |
| Minimum sink (CL) | — | 10.1 m/s (0.48), sink 2.16 m/s |
| The glide (CL) | 10.9 m/s (0.30), L/D 5.77 | best: **13.3 m/s** (0.28), L/D 5.38 |
| Sink at that glide | 1.89 m/s | 2.46 m/s |
| Reynolds number on the 186 mm mean chord | 1.4·10⁵ | 1.6·10⁵ |

- **The stall** keeps V1's convention, a lift coefficient of 0.8 on the untrimmed lattice, as the angle that lattice
  reaches it at: the wing stalls at an angle of attack, not at a lift coefficient. V2's reaches 0.8 at 17.1° (V1's at
  16.2°). Trimmed at 172 mm that angle takes -14.2° of elevon; the elevons push down, so the glider lifts 0.606 there:
  9.0 m/s at 249 g. The wing's panels then carry 0.78 on their own 683.5 cm², near V1's 0.8. By balance the trimmed
  stall moves as the polar does, 0.48 at 150 mm to 0.77 at 190.
- **8A finless** trims no positive lift coefficient at a stable balance: it dives.
- **The simulator's glide**, `tools/hitl_host.HOST_AIRFRAMES['tms8v2']`, is 8C's at 172 mm and 249 g: air_quality 5.4
  (its best L/D), trim_ms 13.3 (at 0.28), stall_ms 9.0, boost_cda 0.0033, mass_g 249. There is no 8A airframe: a
  passive glider flies no endgame.

**Yaw.** The yaw fin's centre of pressure is at s 305.5, 133 mm behind the balance: its tail volume, S_v·l_v/(S·b), is
**0.023** on the lattice (V1 ~0.010). The sharklets (18.1 cm² at s 314.0) add 0.0068 by area, less by effectiveness.
Edge-on the yaw fin is 22.15 /rad standing on the body, 13.29 with no body under it (its root sits 16 mm up on the
servo).

## The stack in the boost

The booster's tube enters the glider's bore 25 mm, V1's constant (its shoulder 24-26 mm), so the stack is **648 mm**
long with the glider's nose leading. V2's bulkhead at 24.0 mm would seat it 1 mm further aft (649 mm), the margins
about 0.01 cal lower. The stack's 42 mm tube is the reference: one caliber is 42 mm, the reference area 13.85 cm².

**Normal-force slope per plane, and where each part acts** (s = mm from the glider's nose):

| in the wing's plane | per rad | at s |
|---|---|---|
| The glider (the lattice: wing, body, elevons) | **157.3** | 190.8 mm |
| The four booster fins as measured (Barrowman; the STL's: 32.3 at 565.1) | 37.1 | 565.4 mm |
| **Total** | **194.5** | **262.3 mm** |

| edge-on (the wing's plane edgewise to the flow) | per rad | at s |
|---|---|---|
| The glider's nose | 2.87 | 73 mm |
| The yaw fin, standing on the body | 22.15 | 305 mm |
| The sharklets | 0.90 | 314 mm |
| The step from the body down to the 42 mm tube | -0.87 | the tail |
| The booster fins | 37.1 | 565.4 mm |
| **Total** | **62.2** | **449.6 mm** |

Without fins (8A finless) the glider is 142.4 /rad at 183.6 mm, the wing plane's total 179.5 /rad at 262.6 mm, and
edge-on 40.0 /rad at 529.3 mm.

**The frame and the payload.** Body + Lid weigh 120.4 g at V1's print density (0.437 g/cm³), each fin 6.7 g, each
MG90S 13.4 g at its case's middle. The shell alone balances at 209.1 mm, with the three fins at 223.9 mm. The payload,
a 40 x 40 x 60 mm block for the inertia as V1's, closes the weighing and the balance.

**Per instance at 172 mm** (the margins with no downwash credited, V1's convention and the profiles', and with the
wing's downwash on the booster fins, below):

| | 8A, fins at -7.9° (`tms8a_v2`) | 8A, fins at neutral (`tms8a_v2_neutral`) | 8A finless (`tms8a_v2_finless`) | 8C (`tms8c_v2`) |
|---|---|---|---|---|
| Liftoff mass | 414.6 g | 414.6 g | 414.6 g | 484.3 g |
| CG | 383.6 mm from the glider's nose | 383.6 mm | 383.6 mm | **354.2 mm** |
| Payload, where the balance needs it | 40.3 g at s -9.3 | the same | 60.4 g at s +98.0 | 68.3 g at s -13.7 |
| Inertia, roll / pitch / yaw (kg m²) | 1.49·10⁻³ / 0.0188 / 0.0199 | the same | 1.36·10⁻³ / 0.0173 / 0.0184 | 1.53·10⁻³ / 0.0232 / 0.0244 |
| Margin in the wing's plane | **-2.89 cal** | -2.89 cal | -2.88 cal | **-2.19 cal** |
| With the downwash (+) | **-3.72 cal** | -3.72 cal | -3.62 cal | **-3.02 cal** |
| Margin edge-on | +1.57 cal | +1.57 cal | +3.47 cal | +2.27 cal |
| pitch_forcing (rad/s² per Pa, + dorsal) | **-0.0674** | -0.0084 | -0.0109 | -0.0066 |
| The normal force at zero angle, CN0 (its angle of attack) | **-6.44 (1.90°)**, `cn_zero` | -0.13 (0.04°), left out | -0.30 (0.10°), left out | -0.13 (0.04°), left out |
| Boost CdA | 0.0030 m² | 0.0030 m² | 0.0027 m² | 0.0033 m² |
| fin_moment (roll, pitch, yaw) | 0 | 0 | 0 | (5.4·10⁻³, -6.19·10⁻³, -1.5·10⁻³) |

The centre of pressure in the wing's plane (262.3 mm) lies **ahead** of the CG (354.2-383.6 mm): every V2 stack is
statically **unstable**, as V1's were. Edge-on it is stable. A payload at s -9.3 or -13.7 would sit ahead of the nose:
the balance it needs is out of reach (below).

**The wing's downwash on the booster fins.** The booster flies its four fins in the **+ orientation**, two of them in
the wing's plane as on TMS-7 (the operator, 2026-11-26). Those two sit in the wing's wake:
- from the lattice's own horseshoes at the angle's loading, the flow they induce normal to a fin, averaged over its
  planform (read 5 mm off the wake's plane), gives d ε / d α **0.54** (finless 0.45): the fins' 37.1 /rad works as
  17.1;
- that takes **0.83 cal** off both finned stacks: 8C -3.02, 8A -3.72 cal (finless -3.62);
- V1 credited none, and the profiles' `margin_cal` stay bare. All four fins at 45° (x) would read 0.37: 8C -2.73.

Not modelled, like the downwash itself: the zero-angle loading's downwash at the booster fins. For 8A's elevons at
-7.9° it is -1.9° there: a normal force of +1.23 on the fins against the glider's -6.44, and 25 % more of the built-in
moment toward the ventral side (-0.0166 on -0.0674). At neutral it cancels the camber's CN0 and adds -0.0016 (8C) to
-0.0018 (8A) to the forcing.

**The pitch forcing.** In the boost the glider's lift at zero angle is a built-in pitching moment (the 6-DoF's
`pitch_forcing`):
- **V2's camber pushes the other way from V1's**, toward the ventral side: -0.0066 for 8C, against V1's +0.0164 (8A)
  and +0.0092 (8B).
- **8A's elevons fixed for the glide** push 8x as hard as its camber alone: -0.0674 against -0.0084.
- **They come with a normal force.** pitch_forcing is a moment only; the force, CN0 = CL_fixed x S / S_ref, acts at the
  CG (`cn_zero`). 8A's fixed elevons are a wing pulling a lift coefficient of -0.11 in the boost: CN0 **-6.44**, worth
  1.9° of the stack's angle of attack. At neutral the camber's own CN0 is too small to count (0.04-0.10°), and it is
  left out of `tms8c_v2`, `tms8a_v2_neutral` and `tms8a_v2_finless`.

**8A's fixed fins bend the path.** CN0 -6.44 turns the stack toward its ventral side, in a circle of at most
2m / (ρ S_ref |CN0|) = **76 m** radius at liftoff (65 m at burnout): the force alone, as at an infinite margin. With
the built-in moment the force acts 142 mm ahead of the CG, so at a positive margin the stack trims nose-ventral (2.1°
at +3 cal, 1.3° at +5, 0.8° at +8), and the normal force of that angle adds to CN0: the circle tightens to 36 m at
+3 cal, 45 m at +5 and 53 m at +8. No margin up to +8 cal flies it (below).

**The control surfaces act reversed in the boost.** 8C's elevons and yaw fin sit ahead of the stack's CG, where in the
glide they sit behind the glider's (`fin_moment` pitch -6.19·10⁻³, yaw -1.5·10⁻³): a command that raises the glider's
nose lowers the stack's, with 3-4x V1's reversed pitch moment (`tms8a`'s -2.00·10⁻³, `tms8b`'s -1.42·10⁻³).

**The boost drag** is V1's CdA, 0.0031 m², plus V2's differences in the same build-up, x 0.88: friction on 87 cm² more
wetted area with the fins (301 less finless); 0.12 on 16.5 cm² more base around the tube with the fins (4.5 finless);
1.2 cm² per servo head against V1's three (8C has as many, 8A none). **8C 0.00332, 8A 0.00301, 8A finless
0.00266 m².**

**V1 on the same, measured booster fins** (V1's glider as `tools/model_analysis.py` prints it, 154.2 /rad at 207.4 mm
in the wing's plane; its yaw fin by V1's formula, 10.75 /rad at 309.1; the same nose, step, booster and motor):

| | V1's 8A, 240 g at 180 mm | 8B, 282 g at 165 mm |
|---|---|---|
| Margin, wing plane / edge-on, on the measured fins | -2.01 / +2.96 cal | -1.36 / +3.61 cal |
| The same on the STL's fins (`tms8a`'s, `tms8b`'s `margin_cal`) | -2.19 / +2.75 cal | -1.54 / +3.40 cal |

The fins also set `cn_alpha`, (191.3, 49.9) against both profiles' (186.5, 45.0), and `damping_m4`: a profile moved to
the measured fins changes all three keys together. `tms8a` and `tms8b` stay on the STL's fins, as published.

**By balance** (8A's fixed elevons re-trimmed for 0.3 at each; the payload where the balance needs it; no downwash
credited):

| balance | TMS-8A: elevons, margin, pitch_forcing, CN0 | TMS-8C: margin (edge-on), pitch_forcing |
|---|---|---|
| 150 mm | -15.1°, -2.66 cal, -0.0954, -12.26 | -1.92 cal (+2.54), -0.0055 |
| **172 mm** | **-7.9°, -2.89 cal, -0.0674, -6.44** | **-2.19 cal (+2.27), -0.0066** |
| 190 mm | -1.9°, -3.08 cal, -0.0272, -1.68 | -2.41 cal (+2.05), -0.0076 |

Forward helps: 0.10 cal per 10 mm for 8A, 0.12 for 8C. With the downwash each margin is worse by about as much as at
172 mm.

**What the 6-DoF says** (`tools/stack_dynamics.py`, the profiles from `tools/model_analysis_v2.py`; the measured F15,
the 1.5 m rail), passive, in calm air:

| profile | the nose passes horizontal | highest |
|---|---|---|
| `tms8a_v2` (8A's fins at -7.9°, with `cn_zero`) | 0.70 s | 16.2 m |
| `tms8a_v2_neutral` | 0.81 s | 19.6 m |
| `tms8a_v2_finless` | 0.79 s | 12.5 m |
| `tms8c_v2` | 0.98 s | 20.4 m |
| V1's `tms8a` / `tms8b` | 0.88 / 1.06 s | 16.4 / 18.1 m |

- **Every V2 stack tumbles off the rail in calm air**, the motor still burning. With 3-6 m/s at either azimuth every
  one passes horizontal at 0.55-0.73 s.
- **8A's elevons set for the glide push it over sooner** than the camber alone (0.70 against 0.81 s).
- **8A loops at a positive margin too:** with its `cn_zero` it loops under thrust at +3, +4, +5, +6 and +8 cal, in 0, 3
  and 6 m/s on both sides. The moment alone, without the force, had flown +3 cal at 3° in calm air.

**What the SITL says** (the Rust flight code in the loop, 672 boost flights over `tools/boost_sweep.py` at both
azimuths; the tables: [doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md)):
- **As built, 8C loops at every wind on both sides: 16 of 16.** It flies from 0 cal on either side, 2.2 cal more than
  it has bare and 3.0 with the downwash. 0 cal holds 53-58°; from +0.5 cal the wind on the dorsal side gives 74-86°
  and 157-166 m, while on the ventral side it bends the path to 52-64° at 3-6 m/s whatever the margin. V1's 8B looped
  up to -0.5 cal and held 67-84° at +1.
- **8A with its fins fixed at -7.9° loops at every margin from as built to +5 cal**, at every wind, on both sides. No
  ballast or booster fin in the tables below fixes that.
- **8A with its fins fixed at neutral**, which cannot glide, shows what the camber alone costs: 8C's envelope, a
  little higher.
- **The lean law** (8C's config without the switch) flies worse than passive wherever passive flies, and loops where
  passive loops. **BOOSTING stays passive**, as 8C's config has it.

## What it would take

**By booster fin span** (the measured chords and sweep; the bigger fins' own mass at 0.21 g/cm² beyond the measured,
and weightless), the margin in the wing's plane at 172 mm:

| span | slope per rad | d ε / d α (+) | extra mass | 8A (weightless) | 8C | 8C weightless | 8C weightless, with the downwash (+) |
|---|---|---|---|---|---|---|---|
| 85 mm, the STL's | 32.3 | 0.52 | — | -3.07 | -2.37 | -2.37 | -3.09 |
| **93 mm, measured** | **37.1** | **0.54** | 0 | **-2.89** | **-2.19** | -2.19 | **-3.02** |
| 150 mm | 74.4 | 0.60 | +40 g | -2.07 (-1.67) | -1.37 | -0.97 | -2.45 |
| 180 mm | 95.1 | 0.60 | +61 g | -1.72 (-1.12) | -1.02 | -0.42 | -2.10 |
| 220 mm | 123.3 | 0.51 | +90 g | -1.33 (-0.48) | -0.64 | +0.21 | -1.30 |
| 260 mm | 151.8 | 0.32 | +118 g | -1.02 (+0.07) | -0.33 | +0.76 | -0.12 |
| 300 mm | 180.5 | 0.23 | +146 g | -0.76 (+0.55) | -0.08 | +1.25 | +0.62 |

- **At print density, even 300 mm fins leave every V2 stack negative**, bare or with the downwash (8C -0.71 with it).
- **Weightless, 8C passes zero at about 210 mm** bare, and at about 265 mm with the downwash: fins that reach outboard
  of the wing's tips (21 + 260 = 281 mm from the axis against the wing's 235) leave its downwash.
- 8A at neutral reads as 8A with fixed fins, and 8A finless within 0.01-0.16 cal of it.

**Nose ballast at s 15** (the stack, the glider's new balance, the margin in the wing's plane; with the downwash):

| ballast | TMS-8A | TMS-8C |
|---|---|---|
| 50 g | 465 g, 138 mm, -1.94 cal (-2.77) | 534 g, 146 mm, -1.43 cal (-2.26) |
| 100 g | 515 g, 116 mm, -1.18 cal (-2.01) | 584 g, 127 mm, -0.81 cal (-1.64) |
| 150 g | 565 g, 101 mm, -0.56 cal (-1.39) | 634 g, 113 mm, -0.28 cal (-1.11) |
| 200 g | 615 g, 90 mm, -0.03 cal (-0.86) | 684 g, 102 mm, +0.17 cal (-0.66) |
| 250 g | 665 g, 81 mm, +0.41 cal (-0.42) | 734 g, 93 mm, +0.56 cal (-0.27) |

- **A balance of 81-146 mm is far out of the elevons' trim range:** 0.3 takes about -15° at 150 mm, the trim table's
  end.
- **With the downwash even 250 g leaves both stacks negative.**

**The reachable balance** (the frame at its estimate; the payload what the weighing leaves):

| | the fixed parts | the payload | its centre at the cavity's front, s 55 | a point payload at the very nose, s 0 | 172 mm needs Body + Lid at |
|---|---|---|---|---|---|
| TMS-8A, fins | 140.5 g at 223.9 mm | 40.3 g | balances at **186.3 mm** | 174.1 mm | 103.6 g, 14 % under the estimate's 120.4 |
| TMS-8C | 180.7 g at 242.1 mm | 68.3 g | **190.8 mm**, its neutral point | 175.7 mm | 90.0 g, 25 % under |
| TMS-8A finless | 120.4 g at 209.1 mm | 60.4 g | 157.6 mm | 139.2 mm | — (the payload at s +98.0 does it) |

Where the payload's centre must sit for 172 mm, by the frame's mass:

| Body + Lid | 100 g | 110 g | 120.4 g (the estimate) | 130 g | 140 g |
|---|---|---|---|---|---|
| TMS-8A | +64 mm | +35 mm | -9.3 mm | -78 mm | -217 mm |
| TMS-8C | +38 mm | +16 mm | -13.7 mm | -50 mm | -103 mm |
| TMS-8A finless | +126 mm | +114 mm | +98.0 mm | +77 mm | +45 mm |

- **With the frame at V1's density, 172 mm is out of reach for both finned gliders:** with the payload where it can
  sit, they balance 14 mm (8A) and 19 mm (8C) aft of 172, 8C at its neutral point. The frame must be 17-30 g lighter
  than the estimate, or heavier forward; the inertias, which use the estimate, inherit that error. Weighing it is the
  first of the safe ways below (and question 2).
- 180.8 g fits a finless frame at V1's density plus the 60 g of electronics 8A carried before.

**None of these gets V2 there.** With the downwash no booster fin up to 300 mm at print density and no nose ballast
up to 250 g brings a V2 stack to zero, and the ballast takes the balance far out of the elevons' trim range. In the
SITL 8C flies from 0 cal, bare. [V1's page](v1/README.md) found the way in two levers together, less wing ahead of the
CG and bigger, light booster fins; V2's wing with its elevons lifts as much as V1's (157.3 against 154.2 /rad in the
wing's plane), and on the same booster fins its stacks are 0.83-0.88 cal worse. The other ways V1's page lists, the
wing folded or feathered for the boost, the motor pod on the glider's back, or a parasite mount, change the boost's
configuration.

## Safe ways to get data first

1. **Weigh the frame** (Body + Lid, and one fin): it decides whether 172 mm can be reached at all (above), and the
   inertias.
2. **A swing test of each stack** (the motor fitted or a dummy of its 98.8 g, balanced at its CG, swung on a string).
   An unstable stack will not fly nose-first: this checks the margin's sign, which the model puts at -2.2 to -2.9 cal.
3. **Glide tests of the gliders:** hand tosses, or the catapult that measured TMS-7's L/D. They find the trim (the
   model: 8C's elevons at -7.5° for its best L/D at 172 mm, and a dive at neutral), the balance point and the real
   L/D, replacing the 5.4 estimate (`hitl_host.HOST_AIRFRAMES['tms8v2']`).
4. **Booster-alone flights** with `booster.stl`'s nose cone and a logger, the configuration TMS-7 flew cleanly on
   2026-10-03: the F15 and the rail on the TMS-8 booster.

## Open questions for the operator

1. **8A's fins.** Does 8A carry the three fins, and fixed how?
   - Fixed for the glide (-7.9° at 172 mm), the boost loops at every margin up to +5 cal in the SITL and +8 in the
     6-DoF alone: their lift turns the stack toward the ventral side, in a circle of 76 m at most, and tighter at a
     positive margin (36 m at +3 cal, 53 m at +8). No ballast or booster fin in the tables fixes that.
   - At neutral it cannot glide (-0.08 at 172 mm); finless it cannot trim at any reachable balance, and dives.
   - So no fixed-fin 8A both boosts and glides in this model. Its 180.8 g matches a finless frame at V1's density
     plus the 60 g of electronics it flew before.
   - That -7.9° holds at 172 mm only, about 3.3° less per 10 mm aft. At the 186.3 mm the frame's estimate reaches, a
     lift coefficient of 0.3 takes -3.1°, and -7.9° there trims 1.27, far past the stall (0.71-0.77 at 185-190 mm).
     Set 8A's fins from its weighed balance or a glide test.
   - The fixed fins are taken where 8C's servos hold theirs (16 mm off the skin, the rear shaft place): is that how 8A
     mounts them?
   - The outboard 2.3 mm trailing-edge plate (from x ~160) could be bent up as a reflex. Is that the intent?
   - With no board it glides passively and flies no endgame, so the glide matrix does not score it.
2. **The frame's weight.** Weigh Body + Lid and one fin. At V1's density (120.4 g, 6.7 g) and with the payload's
   centre at the cavity's front (s 55), 8A balances at 186.3 mm and 8C at 190.8, its neutral point; 172 mm needs
   Body + Lid at about 104 g (8A) or 90 g (8C).
3. **The balance.** 172 mm is "approx". Each 10 mm forward is about +0.12 cal (8C) or +0.10 (8A) in the boost, asks
   about 3.3° more trailing-edge-up elevon for 0.3 (-5.2° at 180, -8.5° at 170, -11.8° at 160), and costs L/D: 8C's
   trimmed best is 5.76 at 180, 5.38 at 172, 4.82 at 160.
4. **The yaw servo's shaft:** front or rear of the slot? The rear is taken: the trailing edge then overhangs the tail
   by 5.2 mm. The front would leave it 6.3 mm short, the fin 11.5 mm further forward: the edge-on margins 0.10 cal
   lower and the tail volume 8.6 % smaller.
5. **The MG90S head's stand-off:** 16 mm (V1's) sets the elevons' roots at |x| 46 and the yaw fin's at z 38.5. Roots
   at |x| 34 would put the neutral point 1.0 mm further aft with 5 % more pitch power; the boost's margins move
   0.003 cal.
6. **8A with no servos:** are the side windows and the top slot covered? Open, they are cavities, not in the drag.
7. **8A's booster:** 135 g is the 2026-11-15 weighing; 8C's 136.5 g is from 2026-11-26. 8A's moves its margin 0.008
   cal per gram.
8. **8C's config** keeps the planning `glide_ratio` 8.0 and `stall_speed_1g` 9.0. The model gives an L/D of 5.4
   trimmed, and a 1-g stall of 9.0 m/s trimmed at the wing's stall angle (9.3 at V1's): the planning stall agrees
   with the model, the glide ratio is 1.5x its L/D. The SITL and HITL override both with the airframe's.
9. **The booster fins' trailing edge:** is it where the STL's is (z -100)? The measured root of 98 mm is then placed
   1.5 mm aft.
10. **The bore's 0.75 mm radial play** on the 42 mm tube, the bulkhead's two Ø3 holes, the floor holes and the nose's
    Ø4 channel: none are in the analysis.

Answered: the booster's fins fly in the + orientation (the operator, 2026-11-26); the downwash above uses it.

A model issue for `tools/stack_dynamics.py`: it has no ground, and its linear normal force feeds energy into
tail-first flight. 13 of the 672 SITL boost flights never reached DONE, all of them loops: the 12 passive ones died
on its diverged state ([doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md)). A clamp on u, or an end to
the 6-DoF below the pad, would fix it.

## Reproduce

- `tools/model_analysis_v2.py` prints every table above but the 6-DoF's, and the checks the text quotes, from V2's
  STLs (30 s), V1 and TMS-7 beside it. It imports `tools/model_analysis.py` for the general functions (the
  silhouettes, the z-buffer, the mass properties, the vortex lattice, Barrowman's fins) and the shared constants, and
  leaves V1's analysis as it is. Its assumptions are constants at its top, each with its reason:
  - the balance (`_BALANCE_MM`) and the balances of the tables (`_BALANCES`);
  - the fins' roots (`_HEAD_MM`) and hubs (`_SHAFT_FROM_END_MM`);
  - the cavity's front (`_CAVITY_MM`);
  - the instances' masses (`_INSTANCES`) and the booster fins as measured (`_BOOSTER_FINS`);
  - the drag build-up's terms, V1's (`_SKIN`, `_FORM`, `_BASE_CD`, `_REMAINDER_CM2`, `_SERVO_HEAD_CM2`).
- `tools/stack_dynamics.py` holds the 6-DoF stacks `tms8a_v2` (8A's fins fixed at -7.9°, with `cn_zero`, the
  built-in normal force), `tms8a_v2_neutral`, `tms8a_v2_finless` and `tms8c_v2`: each is the module's printed
  `STACKS:` line, plus `diameter_m`, `roll_forcing` and `rod_m`. `src/control/test/test_stack_dynamics.py` checks
  their departure (`test_tms8_v2_departs_in_calm_air_and_a_stable_margin_does_not`): every one under 1.3 s and below
  30 m in calm air, 8A before 8A at neutral, and a symmetric 8C stack at +1.5 cal climbing where the as-built one
  loops. The 6-DoF's table and figures above are one-off runs of these profiles in it (10 ms steps, the 1.5 m rail,
  3 s; the winds and margins as named): no command in the repo prints them.
- `tools/hitl_host.HOST_AIRFRAMES['tms8v2']` is the glide for the SITL and HITL: L/D 5.4, 13.3 m/s and a stall of
  9.0 m/s at 249 g, scaling with mass, the boost CdA 0.0033. `tms8v1` stays V1's.
- The simulator's flights and their commands: [doc/sims/TMS-8-stl_v2](../../doc/sims/TMS-8-stl_v2/README.md).
- The turntable above, the main README's, is `tools/render_model.py` (its docstring has V2's command).
