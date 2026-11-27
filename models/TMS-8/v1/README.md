# TMS-8: the 3D model (V1) and what its shape means for flight

TMS-8 is the model; **TMS-8A, 8B, 8C** (and maybe 8D) are its instances (the naming, 2026-11-15). The V1 STLs landed in
`eeb79d7`: `glider/` (Body, Lid; `glider.stl` both together) and `booster/` (Bottom, Top, Cap, Fin Extender;
`booster.stl` the assembly, with a nose cone for a booster-alone flight).

**This page is V1's analysis**, run on V1's glider beside it: [`glider/`](glider/) and [`glider.stl`](glider.stl),
the files of `eeb79d7`, which 8B keeps. The booster is one level up, in [`../booster/`](../booster/), the same for
both. Since `63c89b8` (2026-11-26) the model's glider is V2, a more classical layout with thinner wings and its own
`Fin.stl`, which 8A and 8C fly: [the TMS-8 page](../README.md) is its analysis.

The glider is a **fixed cranked delta**, Rafale-like: the wing starts almost at the nose, a square body runs down its
middle, and the tips carry the servos. It replaces TMS-7's folding wings: the glider is stiffer, and the booster still
pushes it from behind. The wing plate runs outside the body and a shelf crosses the body 1 cm inside, together
stiffening the frame. The square body makes packing the payload simple. The fins are **TMS-7's**:
- one on each wing tip's servo, outboard and all-moving, flying as elevons;
- the yaw fin on top of the body, its trailing edge flush with the tail, as on TMS-7.

Everything below is measured from the meshes or computed from them; masses are the operator's weighings, and
**nothing here has flown yet**. `tools/model_analysis.py` prints every number of the analysis from the STLs. The
flights, in the simulator and on the taster, are in [doc/sims/TMS-8-stl_v1](../../../doc/sims/TMS-8-stl_v1/README.md).

## The instances

| instance | glider | booster, no motor | stack with an F15 | carries | control |
|---|---|---|---|---|---|
| TMS-8A | 240 g | 135 g | 473.8 g | camera + logger | none (passive) |
| TMS-8B | 282 g | 123 g | 503.8 g | TMS-7C's electronics (v0.1, plan B): Luckfox camera + telemetry | none (passive) |
| TMS-8C | printing | | | TMS-7F's electronics (v1.1, Rust), 3 x MG90S | active |
| TMS-8D | if there is time | | | close to 8C | active |

- **The frame:** Body, Lid and the three fins weigh about **180 g**.
- **The F15-4:** 98.8 g, as everywhere in the launches.
- **Balance:** the operator balances the gliders **150-180 mm from the nose**, by placing the heavy parts.
- **8A's payload:** its 60 g reaches 180 mm only if it all sits at the very nose. The frame's own CG is at **~230 mm**
  (its mesh volume 237 mm, a thin-shell print ~226 mm).

## Geometry (from the STL)

| | |
|---|---|
| Body length | **344 mm** |
| Wing span | **396 mm** at the tip pods; **581 mm** across the tip fins |
| Height | 45 mm; the body box is 57 x 45 mm outside |
| Planform | **749 cm²** with the body; **812 cm²** with the two tip fins |
| Mean aerodynamic chord | 225 mm, its leading edge 119 mm from the nose |
| Leading edge | a 71° strake from the nose's 34 mm flat to 60 mm out, then 47° to the tip pods |
| Trailing edge | straight and unswept, 344 mm from the nose |
| Wing section | a flat bottom; the top rises 7 mm over the front third, runs flat, and falls to 0.7 mm at the trailing edge. It is 2.5-7.6 % thick, with a camber of half that (1.2-3.8 %, highest outboard) |
| Tip pods | 18 x 15 mm and 90 mm long (254-344 mm from the nose), streamlined; each has an outboard pocket 23.2 x 12.4 x 16 mm for an MG90S, shaft along the span (the servos toward the pods' rear: the operator) |
| Rear bore | 42.5 mm across, 24 mm deep to a shoulder: it takes the booster tube's top end |
| Wetted area | 1,775 cm² for the body and lid, plus ~66 cm² per fin |
| Frontal area | 55 cm² for the glider, plus 8 cm² of fins; 10.6 cm² of booster fins outside the tube |

| booster | |
|---|---|
| Tube | 42 mm, 210 mm long (Top), with two launch lugs |
| Fin can | Bottom: four fins, 100 mm of root chord, the 29.2 mm motor mount; Cap retains the motor |
| Fins as printed | span 45 mm, root 99 mm, tip 50 mm: 33.6 cm² each |
| Fins with the Extender | span **85 mm**, root 99.5 mm, tip 69 mm, the leading edge swept 20°: **71.7 cm²** each, more than double |
| Stack | **648 mm** from the glider's nose to the motor cap |

### Derived geometry

| Component | Span [mm] | Root chord [mm] | Tip chord [mm] | Planform [cm²] | STL volume [cm³] | Notes |
|---|---|---|---|---|---|---|
| Wing with the body | 396 | 344 | 90 | 749.4 | 363.3 (Body) | cranked delta, AR 2.09 |
| Lid | — | — | — | — | 23.6 | 57 x 248 mm, on the body's top |
| Tip fin (x2) | 76.5 | 53 (63 at 2 mm out) | 21.8 | 33.1 each | 12.4 each | TMS-7's `Fin.stl`, all-moving, outboard of the servo |
| Yaw fin | 76.5 | 53 | 21.8 | 33.1 | 12.4 | on top, flush with the tail |
| **Lifting total** | **581** | — | — | **812** | | **AR 4.16** across the servo gap |
| Booster fin with extender (x4) | 85 | 99.5 | 69 | 71.7 each | 56.3 (Bottom) + 10.5 per extender | swept 20° |

## TMS-7 and TMS-8

| | TMS-7 glider | TMS-8 glider |
|---|---|---|
| Wing | folding, straight, **AR 12.1** | fixed cranked delta, **AR 2.1** (4.2 with the tip fins) |
| Span | 598 mm (605 printed) | 396 mm (581 with the tip fins) |
| Lifting area | 296 cm² of wing + 3 fins (33-36 cm² each) | 749 cm² + 2 tip fins: **812 cm²** |
| Wing section | a 2.0-2.4 mm flat plate | flat bottom, a 7 mm hump on top: **cambered** |
| Body | 398 mm | 344 mm, square, the wing plate across it |
| Frame | 115.3 g | ~180 g |
| Glider as flown or planned | 213 g (7C) - 287 g (7D) | 240 g (8A), 282 g (8B), ~300 g (8C, a guess) |
| Wing loading | 7-10 kg/m² | **3.0-3.7 kg/m²**, a third |
| L/D | **5.5 measured** (a floor: hand toss, ~5 m/s) | **6.9 estimated** (5.7-8.3), not measured |
| Best glide | 14 m/s (the sim) | 12.6-14.0 m/s |
| 1-g stall | 9 m/s (the sim) | 7.7-8.6 m/s |
| Pitch control | three all-moving tail fins, far behind the CG | two all-moving tip fins ~0.5 MAC behind the CG |
| Yaw | the top fin at the tail | the same fin at the tail; tail volume ~0.010 |
| In the boost | wings folded along the body | **the delta open on top of the stack** |
| Boost margin in the wing's plane | +0.24 cal (7C), +0.71-0.84 (7D) | **-2.2 cal (8A), -1.5 cal (8B)** |
| Boost CdA | 0.0010 (TMS-7's stack); 7D's fitted 0.0025 | 0.0031 (computed) |

TMS-8 glides slower and a little flatter on a third of TMS-7's wing loading, and it is stiffer. It has two weak
points. Riding the boost open turns its wing into a canard at the top of the rocket. Its camber pitches it nose-down
with too little tip fin to hold it. The two sections below take them in turn.

## The glide

**Method.** A vortex lattice (horseshoes, 16 chordwise panels on 198 spanwise strips, 8 on each tip fin). The camber
enters the boundary condition as the mean of the wing's top and bottom surfaces, read from the mesh at 0.25 mm. The
code was checked on textbook wings first: a rectangle of AR 6 gives 4.26/rad and e 0.97; a 63° delta of AR 2 gives
2.20/rad with its centre of pressure at 59 % of the root chord.

| | |
|---|---|
| Lift slope | **2.63 /rad** (on 812 cm²) |
| Neutral point | **207 mm** from the nose, 39 % of the mean chord |
| Span efficiency (inviscid) | 0.71 with the tip fins (0.999 for the wing alone: the gap at the servos costs it) |
| The camber's lift at zero angle | 0.059; zero lift at -1.3° |
| The camber's moment about the neutral point | **-0.021, nose-down** |
| Tip fins, per radian | lift 0.263; moment **-0.12** about 165 mm |

**The trim problem.** The camber pushes the nose down, and the tip fins sit only ~0.5 MAC behind the CG, so they are
weak at holding it up. Below is the lift coefficient the glider settles at, by balance point and tip-fin setting:

| balance | static margin | fins 0° | fins -10° (trailing edge up) | fins -20° |
|---|---|---|---|---|
| 150 mm | 26 % | -0.08 | -0.03 | 0.01 |
| 165 mm | 19 % | -0.11 | -0.05 | 0.02 |
| 180 mm | 12 % | -0.17 | -0.07 | 0.03 |
| 190 mm | 8 % | -0.27 | -0.11 | 0.04 |
| 200 mm | 3 % | -0.65 | -0.27 | 0.11 |
| 205 mm | 1 % | -2.02 | -0.85 | 0.33 |

At the planned 150-180 mm it **cannot fly a positive lift coefficient**, even with the fins 20° up: it dives. It
reaches a gliding 0.3 only with the fins at -20° and the CG at ~205 mm, 1 % ahead of its neutral point, which is
barely stable. A linear model at low Reynolds numbers overstates a thin section's camber moment somewhat. Even at
half the moment, 150-180 mm with the fins 20° up trims at 0.12 at most (~21 m/s at 282 g). A hand toss checks it in a
minute.

**With the hump underneath** (a flat top, the same 7 mm below) the moment turns nose-up (+0.021), and the same wing
trims as a flying wing should:

| balance | static margin | fins 0° | fins -10° | fins -20° |
|---|---|---|---|---|
| 180 mm | 12 % | 0.17 | 0.27 | 0.38 |
| 190 mm | 8 % | 0.27 | 0.43 | 0.59 |

That is the cleanest fix: a lift coefficient of 0.27-0.43 at an 8 % margin, with the fins near neutral. A reflexed
trailing edge does the same job. So would bigger trimming surfaces: elevons along the trailing edge, or the tip fins
further aft. "Moving the servos forward" works the other way for the glide's up-down control, since it shortens their
arm.

**The polar** (a drag build-up, the same method checked against TMS-7's measured boost drag: 10.7 cm² against 9.4):
- **Zero-lift drag:** skin friction on ~1,975 cm² wetted (Cf ≈ 0.006 at Re ≈ 2·10⁵, a printed surface), the rear
  face's base drag (24 cm²), and the exposed tip servos. CD0 ≈ **0.022** (0.019-0.026).
- **Drag due to lift:** a thin wedge leading edge keeps part of its suction. K lies between 1/(π e AR) = 0.11 (full
  suction) and 1/CLα = 0.38 (none); half suction gives 0.24.
- **Best L/D:** ≈ **6.9** at a lift coefficient of 0.30, bracketed 5.7-8.3.

| | TMS-8A, 240 g | TMS-8B, 282 g | TMS-8C, ~300 g |
|---|---|---|---|
| Wing loading | 2.95 kg/m² | 3.47 kg/m² | 3.69 kg/m² |
| 1-g stall (CL 0.8) | 7.7 m/s | 8.3 m/s | 8.6 m/s |
| Minimum sink (CL 0.52) | 9.6 m/s | 10.4 m/s | 10.7 m/s |
| Best glide (CL 0.30) | 12.6 m/s | 13.6 m/s | 14.0 m/s |
| Sink at best glide | 1.8 m/s | 2.0 m/s | 2.0 m/s |
| Reynolds number on the MAC | 1.9·10⁵ | 2.0·10⁵ | 2.1·10⁵ |

All of this assumes a trimmed glider. As printed and balanced, it dives (above).

**Yaw.** The yaw fin at the tail sits ~145 mm behind the CG. Its tail volume, S_v·l_v/(S·b), is **~0.010**, where
gliders usually carry 0.02-0.05. The delta's sweep adds a little weathercock of its own. The wind triangle and the
turns need yaw, so a bigger fin is cheap insurance.

## The stack in the boost

The booster's tube enters the glider's bore 25 mm, so the stack is **648 mm** long with the glider's nose leading. Its
42 mm tube is the reference: one caliber is 42 mm, the reference area 13.85 cm².

**Normal-force slope per plane, and where each part acts** (s = mm from the glider's nose):

| in the wing's plane | per rad | at s |
|---|---|---|
| The glider (the lattice: wing, body, tip fins) | **154.2** | 207 mm |
| The four booster fins with extenders (Barrowman) | 32.3 | 565 mm |
| **Total** | **186.5** | **269 mm** |

| edge-on (the wing's plane edgewise to the flow) | per rad | at s |
|---|---|---|
| The glider's nose, a slender body growing to 45 mm | 2.9 | 73 mm |
| The yaw fin, standing on the body | 10.8 | 309 mm |
| The step from the 57 x 45 body down to the 42 mm tube | -0.9 | 344 mm |
| The booster fins | 32.3 | 565 mm |
| **Total** | **45.0** | **477 mm** |

The open wing's normal force is **4.8x the booster fins'** and acts near the glider's middle. The booster and its
motor (222-234 g) sit 0.3-0.6 m behind it, and the stack's CG follows them:

| | TMS-8A | TMS-8B |
|---|---|---|
| Liftoff mass | 473.8 g | 503.8 g |
| CG | **361 mm** from the glider's nose | **334 mm** |
| Inertia, roll / pitch / yaw (kg m²) | 0.0021 / 0.0211 / 0.0229 | 0.0021 / 0.0235 / 0.0254 |
| Margin in the wing's plane | **-2.19 cal** | **-1.54 cal** |
| Margin edge-on | +2.75 cal | +3.40 cal |

The centre of pressure in the wing's plane (269 mm) lies **ahead** of the CG: the stack is statically **unstable**,
like a dart thrown tail-first. With the wing's downwash on the booster fins it gets worse, about 0.65 cal. Edge-on it
is stable. Three more effects sit on top of the margin:
- **The camber lifts at zero angle.** In the boost that is a built-in pitching moment (the 6-DoF's `pitch_forcing`):
  the departure starts as soon as the rail lets go, in calm air too.
- **The control surfaces act reversed in the boost.** The tip fins and the yaw fin sit ahead of the stack's CG,
  where in the glide they sit behind the glider's. A command that raises the glider's nose lowers the stack's.
- **The boost drag** is CdA ≈ **0.0031 m²**: friction on ~2,960 cm², the booster fins' blunt edges, the glider's
  base around the tube, the tip servos. The planning figure was 0.0020.

**What the 6-DoF says** (`tools/stack_dynamics.py`, the profiles `tms8a` and `tms8b` from `tools/model_analysis.py`;
the measured F15, a 1.5 m rail):
- In calm air, passive, **both stacks tumble off the rail**. 8A's nose passes horizontal at 0.88 s, 8B's at 1.06 s.
  Both are ~10 m up, the motor still burning, and never climb past 18 m.
- In the SITL, with the Rust flight code in the loop, the same happens at every wind from 0 to 6 m/s: 8A 12 of 12,
  8B 8 of 8.
- **What margin would fly** (8B's stack, passive, the wing's camber kept): every flight loops up to -0.5 cal.
  - At 0 cal the path bends to 40-44°.
  - At +0.5 cal it holds 59-75°.
  - At **+1.0 cal** it holds **67-84°** and climbs to 140-162 m.

  With a symmetric wing the calm-air departure goes, but any wind still loops it below -0.5 cal.
- **The lean law makes it worse.** 8C's configured boost law, with the reversed surfaces, does worse than passive at
  every margin: at +1.0 cal its paths are 53-79° against passive's 67-84°.

Full tables: [doc/sims/TMS-8-stl_v1](../../../doc/sims/TMS-8-stl_v1/README.md).

## Structure: what V2 could change

This is V1's look ahead, cut from V1's own mesh. V2 as built (`63c89b8`) is analysed on [the TMS-8 page](../README.md).

### The TMS-7 scheme: the wing ends earlier, the elevons fly right behind it

The operator's direction (2026-11-15) reuses TMS-7's classic layout. The wing ends earlier, and TMS-7's fins fly as
elevons right behind it, level with it. Level hides them in the wing's shadow, for less frontal area and drag than
hanging them lower. Their servos sit in the square body. The concept, cut from V1's own mesh by
`tools/model_concept.py`:

<p align="center">
  <img src="../v2_concept/glider.png" width="560" alt="TMS-8 V2 concept: the wing 70 mm shorter, TMS-7's fins as elevons right behind it at the body's sides, the yaw fin on top">
</p>
<p align="center">
  <img src="../v2_concept/top.svg" width="860" alt="V1 and V2 from above with their neutral points and balance points">
</p>
<p align="center">
  <img src="../v2_concept/stack.svg" width="860" alt="The V1 and V2 stacks in the wing's plane: V1's centre of pressure ahead of its CG, V2's behind it">
</p>

[`v2_concept/glider.stl`](../v2_concept/glider.stl) is the cut glider to open in a viewer, a text STL like the CAD's:
V1's body and lid with the wing 70 mm shorter outside the body and the tip pods gone. It is a picture, not a part (its
cut faces are open); the fins in the render are TMS-7's `Fin.stl`, placed by `tools/render_model.py` as for V1.

**What it changes**, from `tools/model_analysis.py`'s V2 section. The sections are flat, since the cut redraws the
wing's section; the glider is 282 g; the elevons' power is about a balance at a 10 % margin:

| | V1, the tip fins | V2: 70 mm shorter, elevons at the body | V2: 70 mm shorter, elevons outboard | V2: 100 mm shorter, elevons at the body |
|---|---|---|---|---|
| planform, span | 812 cm², 581 mm | 535 cm², 396 mm | 535 cm², 396 mm | 421 cm², 332 mm |
| neutral point; balance | 207; 185 mm | 181; **164 mm** | 185; 167 mm | 162; 145 mm |
| elevons, pitch / roll per rad | -0.097 / 0.093 | **-0.265** / 0.060 | -0.249 / 0.125 | -0.324 / 0.087 |
| elevons for a lift coefficient of 0.3 | **-24°** (at their limit) | **-8°** | -8° | -6° |
| L/D | 6.9 | 6.7 | 6.8 | 6.0 |
| best glide / sink / stall | 13.7 / 2.0 / 8.3 m/s | 16.7 / 2.5 / 10.3 m/s | 16.6 / 2.4 / 10.3 m/s | 18.6 / 3.1 / 11.6 m/s |

- **The elevons get 2.7x the pitch power** of V1's tip fins. They trim a lift coefficient of 0.3 at -8° instead of
  being out of reach.
- **The balance lands at 160-170 mm**, inside the operator's planned 150-180.
- **Roll:** elevons at the body's sides give the same pitch as outboard ones and half the roll, still about 500°/s at
  full deflection.
- **The price is speed.** 282 g on two-thirds of the area flies faster and sinks ~25 % faster than V1. The 100 mm
  cut also loses the wing's tips: L/D 6.0.
- **The rear bore takes the body's last 25 mm** (319-344 mm from the nose), so the servos sit just ahead of it.

**The boost: the booster fins' span decides it.** The margin in the wing's plane by booster fin span, the bigger
fins' own mass counted at today's Fin Extender's 0.21 g/cm² (85 mm is today's fin with its extender):

| | 85 mm | 150 mm | 180 mm | 220 mm |
|---|---|---|---|---|
| V1, 8B | -1.81 | -0.89 | -0.56 | -0.19 |
| V2 70 mm shorter, 8B (8A) | -1.44 (-1.91) | -0.18 (-0.63) | +0.24 (-0.21) | **+0.67** (+0.22) |
| V2 100 mm shorter, 8B (8A) | -0.95 (-1.45) | **+0.55** (+0.08) | **+1.00** (+0.53) | +1.44 (+0.98) |

- **Both levers are needed:** less wing ahead of the CG, and bigger booster fins. Either alone stays below zero.
- **The fins must be light.** At today's print density, 220 mm fins put ~96 g on the tail, which costs ~0.6 cal against
  weightless fins. Thin carbon, balsa or plywood fins buy back most of it.
- **The 6-DoF flies the candidates cleanly** (8B, passive, flat section, the measured F15 off the 1.5 m rail; path
  minimum and apogee at 0, 3, 4.5 and 6 m/s):

  | candidate | stack | margin | path | apogee |
  |---|---|---|---|---|
  | 70 mm shorter, 220 mm fins | 599 g | +0.67 cal | 90, 80, 75, 71° | 127-119 m |
  | 100 mm shorter, 180 mm fins | 571 g | +1.00 cal | 90, 77, 71, 65° | 137-121 m |
  | 100 mm shorter, 150 mm fins | 550 g | +0.55 cal | 90, 81, 76, 72° | 145-135 m |

  No loop at any wind, with either side to the wind. These profiles build on `tms8b` with the new slopes, masses and
  crossflow. The apogees leave out the bigger fins' own drag.

**Level or lower elevons:**
- **Aerodynamics:** elevons 15 mm under the wing, as low as the body allows (the servo on the floor of its lower
  compartment, its shaft at about -15 mm), lose ~3 % of pitch power in the lattice.
- **The boost's balance:** servos at the wing's level, with the yaw servo on top, leave the stack's CG ~1 mm off the
  thrust line. That is ~0.014 N·m at 15 N, which a +0.5 cal stack holds with ~0.3° of angle of attack.
- **Verdict:** level costs nothing and is the operator's choice.

### Other changes, with either layout

| change | what it buys | cost |
|---|---|---|
| **The hump under the wing** (flat top), or a reflexed trailing edge | the camber's moment turns nose-up; on V1 the glider then trims at a lift coefficient of 0.27-0.43 at 180-190 mm with the fins near neutral (today it dives); in the boost the zero-angle push goes | none: the same plate, mirrored |
| **V1's tip fins at the pods' faces:** a pocket deep enough for the whole MG90S (today's is 16 mm; the servo is 28.5 mm and its spline 4 mm), only its shaft out | pitch power +20-40 %, depending on the gap left; span efficiency 0.71 → 0.83-0.93; no bluff servo head in the flow; in the boost slightly worse (8B -1.85 cal), since attached fins lift more | a pod ~13 mm longer inboard |
| **A taller yaw fin** | doubling its area by height gives 2.6x the side force, by chord only 1.3x (a short, wide fin works poorly); the tail volume from ~0.010 toward 0.02 | a few grams |
| **A boat-tail on the body's rear:** the last 30-40 mm tapered toward the bore | most of the rear face's base drag (~15 % of the glide's zero-lift drag); L/D +5-8 % | the bore's shoulder moves |

- **Moving the servos forward works against the up-down control.**
  - **In the glide** the pitch surfaces need arm behind the CG, so forward weakens them.
  - **In the boost** they sit ahead of the stack's CG and act reversed. With BOOSTING passive (`boost_active: false`)
    they hold neutral there.

## What it would take, and what to do first

**Fixes inside today's configuration** (8B; 8A is ~0.45 cal worse; no downwash credited):

| change | margin in the wing's plane |
|---|---|
| as built (glider balanced 150-180 mm) | -1.4 to -1.8 cal |
| the payload 40 mm further forward | -1.36 cal |
| the payload 150 mm further back | **-2.28 cal**, and the glide margin goes to -6 % |
| booster fins 85 → 150 mm span | -0.89 cal with the fins' own mass (-0.24 if they weighed nothing) |
| booster fins 85 → 180 mm span | -0.56 cal (+0.25 weightless) |
| booster fins 85 → 220 mm span | -0.19 cal (+0.8 weightless): fin tips on a 48 cm circle, wider than the glider |
| nose ballast 150 g / 250 g | +0.2 / +1.0 cal, the stack at 654 / 754 g |
| a longer booster tube | worse: the motor and the fins move aft together |

None of these gets there on V1's wing. A pushed stack is stable only when no large surface lifts ahead of its CG,
and TMS-8's whole wing does.

**The way found with the operator is two levers together:** less wing ahead of the CG and bigger, light booster
fins. That is the TMS-7 scheme above: +0.55 to +1.0 cal with 150-220 mm fins, and its candidates climb in the 6-DoF.
The other ways change the boost's configuration:
- **Fold or feather the wing for the boost.** This is what TMS-7 did, and the cost of rigidity TMS-8 was built to avoid.
- **The classic boost-glider layout:** the motor pod rides on the glider's back. The glider's wing and fins are then
  the rocket's fins, behind a CG that the motor pulls forward. It needs a pylon clear of the F15's exhaust, and a
  pod that separates at burnout or apogee.
- **A parasite mount:** the glider beside the booster, its wing's neutral point at or behind the stack's CG. The
  booster's own fins keep it straight; the offset thrust line needs trimming.

Each of these is a new design to run through `tools/model_analysis.py` and the 6-DoF before printing. The target is
**+0.5 to +1.0 cal in the wing's plane**.

**TMS-8C's boost is a switch (2026-11-15):** `"boost_active": false` in
[its config](../../../launches/20261205/TMS-8/README.md). The firmware then keeps BOOSTING passive whatever `stages` and
`boost_law` hold. `true`, or no key, flies the configured lean law.
- **The operator's plan:** 8A and 8B fly first, both passive. If their boosts go well, 8C stays passive; if not, the
  switch goes to `true` before 8C flies.
- **For the record:** on this stack the model has the lean law flying worse than passive at every margin. Its
  surfaces act reversed ahead of the stack's CG, so `true` is a field call against the model's verdict.
- **The lasting fix** is a boost-time sign for surfaces ahead of the CG (firmware).

**For the glide:**
- put the 7 mm hump under the wing (flat top), or reflex the trailing edge, and balance at **180-190 mm**;
- with today's wing the glider dives at 150-180 mm.

Moving the payload aft helps the glide's trim but hurts the boost (the table above). Moving the tip servos forward
weakens the up-down control: aft, or bigger surfaces, strengthens it.

**Safe ways to get flight data before any stack flies:**
1. **A swing test of each stack** (the motor fitted or a 99 g dummy, balanced at its CG, swung on a string at ~1 m
   radius). An unstable stack will not fly nose-first: this checks the margin's sign in ten minutes.
2. **Glide tests of the gliders:** hand tosses, or the catapult that measured TMS-7's L/D. They find the trim, the
   balance point and the real L/D, replacing the 6.9 estimate (`hitl_host.HOST_AIRFRAMES['tms8v1']`).
3. **Booster-alone flights** with `booster.stl`'s nose cone and a logger, the configuration TMS-7 flew cleanly on
   2026-10-03: the F15 and the rail on the TMS-8 booster.

## Reproduce

- `tools/model_analysis.py` prints every table above from the STLs (~6 s). Its assumptions are constants at its top:
  - the tip fins' hub and root;
  - the yaw fin's trailing edge;
  - the bore depth;
  - the instances' masses and balance points.
- `tools/stack_dynamics.py` holds the 6-DoF stacks `tms8a` and `tms8b`; `src/control/test/test_stack_dynamics.py`
  checks their departure.
- `tools/hitl_host.HOST_AIRFRAMES['tms8v1']` is the glide for the SITL and HITL: L/D 6.9, 13.6 m/s and a stall of
  8.3 m/s at 282 g, scaling with mass.
- The V2 study is the second part of `tools/model_analysis.py`'s output. The concept's mesh and drawings come from
  `tools/model_concept.py` (`--cut`, `--booster-span`), and its picture from `tools/render_model.py
  models/TMS-8/v2_concept/glider.stl --forward=-y --up=z --fins models/TMS-7/glider/Fin.stl --fin-angles 0,90,270
  --fin-root 22.5,31,31 --fin-trailing=-175,-171,-171 --colour 46,46,50 --fin-colour 205,150,20 --specular 0.45
  --rim 110,112,120 --width 640 --elevation 25 --azimuth 35 --out models/TMS-8/v2_concept/glider.png`.
- V1's turntable, the main README's until 2026-11-26, is `tools/render_model.py` (its docstring has V1's flags): black
  with a highlight and a thin rim, so it reads on GitHub's dark page too, and the fins in deep yellow. The picture puts
  the tip fins at the pods' faces; the MG90S's head really holds them ~16 mm further out.
