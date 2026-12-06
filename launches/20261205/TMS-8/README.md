# TMS-8C — the 2026-12-05 launch's board config (draft)

**Not flown:** TMS-8C stayed on the ground on 2026-12-05: 8A and 8B had looped off the rail the same way, so the
operator held it back ([the results](../README.md)).

**On the day its card holds one 56 s power-up**, on the preparation table at 17:44 UTC (session 000730, read on
2026-12-06 and kept off-repo); no later boot reached the card. Its battery was full (4.13-4.17 V, 1.2-2 W). The probe
at 38-46 s passed every device, but two servos' sweeps drew stall-like peaks: the yaw 5.4 W and the right elevon
5.15 W, against the left elevon's 3.05 W (the firmware's "HIGH -- stall/binding?"). Check them before TMS-9C flies
them. The NEO-M8N saw 7 satellites at 18-29 dB-Hz and had no fix yet (it took ~57 s on 2026-11-28).

`tms8.config` is the board config of the TMS-8 instance with a controller, as the operator described the airframe on
2026-10-14: since 2026-11-15 that is **TMS-8C**, TMS-7F's electronics with three MG90S (TMS-8 is the model; the
instances are TMS-8A, 8B, 8C; [the launch](../README.md)). Its id is `TMS-8C` since the operator renamed 7F's
electronics on 2026-11-26. The folder stays `TMS-8`: the golden writer test reads the file by that path.

**BOOSTING is passive: `"boost_active": false` (2026-11-15).** The printed frame's stack is unstable in the boost, and
its surfaces act reversed there ([models/TMS-8](../../../models/TMS-8/README.md)). The switch keeps the fins neutral
through the boost, whatever `stages` (BOOSTING still listed) and `boost_law` (`lean`) hold.
- **The operator's plan:** 8A and 8B fly first, both passive. If their boosts go well, this stays `false`; if not, set
  it to `true` before 8C flies, which restores law A, the lean law below. **2026-11-27:** keep it passive, watch
  TMS-8A's boost first, and decide in the field if something goes wrong.
- **The model's verdict:** on this stack the lean law does worse than passive. So `true` is a field call. On V2
  ([models/TMS-8](../../../models/TMS-8/README.md)) the SITL has it worse still. With its fins at neutral
  (2026-11-27), 8A's boost stands for 8C's passive one, with 0.70 cal less margin.
- **The firmware must know the switch:** an image built from `boost_active`'s commit on. An older image ignores the key
  and flies the lean law. Flash or OTA the 8C board before the day, and check `get-config` shows the key in its flight
  entry. **Done 2026-11-26:** 8C runs build `7119df9e` (the branch at `6d04b42`, flashed over USB); since 2026-11-27
  `avionics-2026.11.27.326fb848fc8f`, the firmware's first versioned build. It still carries its bench config, not
  this file (below).

**Set:**
- **Board:** id `TMS-8C`, `layout: auto` (the v1.1 detection), the Rust avionics.
- **No flight recorder:** the old recorder board is too long for the TMS-8 frame (the operator, 2026-11-26). The
  `recorder` entry has no UART link, so no `uart_saver` starts; the board's own ring and its SD saver record as before.
- **Attitude:** the SEN0697 as mounted on TMS-7F (BMI323 `-y+x+z`, BMM350 `+x-y-z`, proven by hand 2026-10-08), the
  BMP581 beside it.
- **GNSS:** the NEO-M8N (`neom8n`, 5 Hz) with the **BT-580 antenna** (the operator, 2026-10-15: lighter than the
  module's own, and on 7F's bench as strong: 44/39/39/38 dB-Hz, a fix 115 s after boot; a 5x15 mm chip antenna, ~3 g,
  read 9-14 dB weaker and never fixed). Seat the u.FL until it clicks: a loose one cost 6-8 dB on the first try. An
  M8N whose MON-HW says `safe boot ON` never navigates (7F's first module): swap it. The NEO-6M is the backup: change
  the `gnss` entry's `driver` to `neo6mv2`. Open: the open-sky run (time to fix, the altitude spread); the bench:
  [`doc/benches/gnss-20261015`](../../../doc/benches/gnss-20261015/README.md).
- **Fins:** three MG90S (`mg90s`), `fins.concurrency` **3**: the flight battery gives 20 A and the electronics are
  designed for 15 W peaks (three MG90S reversing draw ~0.8 A each, doc/sims/TMS-7-mg90s_yaw). The 3-degree fin grid
  (`step_deg` default).
- **Flight:** the glide law with TMS-8's planning L/D (`glide_ratio` 8.0, doc/sims/TMS-8-preflight).
- **The boost (BC5, the operator 2026-10-14: law A):** BOOSTING is a control stage with `boost_law: "lean"` and no
  boost ceiling (the governor's 1/v^2 cap alone): off the 1.5 m rod, from the 15 m/s gate (a metre or two above the
  rod's top on an F15), the glider holds its body axis vertical until the separation ends BOOSTING (the baro apogee
  as the fallback). On a 1.5 m rail with 7D's stack the loop's edge is 0.2 / 0.5 / 1.0 cal at 3 / 4.5 / 6 m/s
  against passive's 0.2 / 0.8 / 1.5 (doc/sims/TMS-7-boost_envelope, doc/sims/TMS-7-boost_control).

**Pending:**
- **Trims:** the operator zeroes each fin visually (the CC fin-zero card), and the trims go into this file. They are
  the fins' mechanical zero in every stage, the passive boost included: the glide's elevon trim (about -7.5° at
  172 mm) must not go there, or it holds the elevons trailing edge up through the passive boost too, near the -7.9°
  that loops 8A's stack at every margin
  ([models/TMS-8](../../../models/TMS-8/README.md#the-control-tms-7-against-v2)).
- **Gains:** the flight entry's `gains` are empty, so the law commands no deflection and the fins hold their trims
  through the glide; `tools/launch_config.py --base` fills them with plan B's HITL test gains. 8C's own, with an
  integral for the glide's trim, and the gliding pitch (plan B's -6°; V2's best glide about -2°) want the glide tests.
- **The launch manifest** (the date is set: 2026-12-05).
- `final_approach_agl` is 0 (TMS-7F's), the taster's bench config 8: to settle with the field.

**Never install this config on a bench board on the 1 A supply:** concurrency 3 lets all three fins slew at once, and
a 1 A supply browns out (it likely cost a servo on 2026-08-29).

**On the bench (2026-11-26)** 8C runs TMS-7F's config renamed, on the battery simulator: id `TMS-8C`, the `mg90s`
driver for its MG90S, the recorder without its UART link, `fins.concurrency` 1 and `flight` off (config id
`f78f75b47848`; TMS-7F's previous config is backed up in `device_backups/coludo/`).

Checked: the Rust SITL flies it (TMS-8 airframe, F15, 285 g, noise 0.1): DONE, in the zone at 38.2 m, apogee 231 m;
with the boost law on the 6-DoF stack (7D's, the only profile near it): no loop, the burn's path 89 deg in calm air
and 85 deg in 3 m/s, the elevons working through the burn.
