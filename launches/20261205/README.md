# Launch 2026-12-05 (draft)

Four gliders on the new TMS-8 frame (fixed wings, new weights), as the operator plans them (2026-10-17). The masses,
motors and configs follow once the frame's CAD (`.stp`) and weight arrive (doc/plan.md, phase 7).

## Manifest (planned)

| airframe | board | firmware | carries | purpose |
|---|---|---|---|---|
| [TMS-8](TMS-8/README.md) | WaveShare P4 v1.3 | Rust avionics | camera, tracker (acceleration) | the new frame flying with video and the acceleration record |
| TMS-8A | TMS-7C's board (v0.1) | plan B, MicroPython | sensors only, no servos | passive data collection |
| TMS-8B | TMS-7F's board (v1.1) | Rust avionics | 3 x MG90S | active control |
| TMS-8C | a spare WaveShare P4 v1.3 built as v1.1 | Rust avionics | 3 x MG90S | active control, a second airframe |

## Boards after the day

The fleet's WaveShare P4-WIFI6 boards of silicon v1.3 are the taster, 7C, 7F and three spares; two of the spares
fly here (TMS-8, TMS-8C). Pessimistically three v1.3 boards remain afterwards (the taster's and two others), enough
for a January launch. From February the newer boards take over: the WaveShare P4 of silicon v3.2 (five on the shelf),
which needs the v3 build of the firmware (doc/plan.md), on the Coludo 2.0 board.
