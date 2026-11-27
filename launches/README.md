# Launches

One folder per launch day, `YYYYMMDD`, holding the flight manifest and **the board configs as they
flew**; after the day, also its flight data, plots and video. The next launch has its dated folder from
the moment its date is set.

Configs live here rather than in a shared `configs/` because a profile is only meaningful beside the
airframe it was written for: the masses, the motor, the fin setting and the electronics fitted all
change from launch to launch, and a config that outlives them is a config nobody can trust. Regenerate
into a launch with `python3 tools/make_telemetry_config.py --launch <YYYYMMDD> --board <id>` (default
launch: the newest; `--board` is required, so a folder gets only its own airframes). It writes the v0.1
profiles only (7C, 7D, 7D control, and 8B, 7C's electronics renamed) — keyless `layout` (declared v0.1)
and the VL53L4CX as their one enabled laser; 7E/7F are hand-kept. **Every board enables exactly one
laser entry**: an unfitted one fails `verify` and `arm`.

**Never regenerate into a flown launch:** the default is the newest dated folder, now `20261205`, where only
`--board TMS-8B` belongs (TMS-8C's config is hand-kept for the Rust avionics). Pass `--launch` explicitly; a
flown folder's configs are the record.

| launch | status |
|---|---|
| [20261205](20261205/README.md) | **draft** — TMS-8, the model, in instances TMS-8A (camera, logger), TMS-8B (TMS-7C's electronics, plan B) and TMS-8C (TMS-7F's, Rust, 3 x MG90S; [its config draft](20261205/TMS-8/README.md)); the analyses find every stack unstable in the boost (V2's 8A and 8C -2.89 / -2.19 cal, V1's 8B -1.5 cal in the wing's plane), and V2's elevons trim the glide (8C's L/D 5.4): weigh the V2 frames and get the safe data first, then improvements |
| [20261003](20261003/README.md) | **flown** — [TMS-7](20261003/TMS-7/README.md) booster test: success, full flight logged; TMS-7C looped in the boost and crashed ([onboard video](20261003/TMS-7C/video.mp4)); TMS-7A and TMS-7B flew worse than expected (a wrong balance); TMS-7D and TMS-7E never separated; TMS-7F not assembled in time |
| ~~20260905~~ | **cancelled — weather** |

Motor masses used throughout (`doc/hardware.md`): **F15-4 98.8 g** (measured), **E16 ~82.5 g** loaded
(approximate). Airframe masses in each manifest are **without** the motor; the totals add it.
