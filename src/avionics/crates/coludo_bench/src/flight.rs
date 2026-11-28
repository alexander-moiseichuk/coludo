//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The flight code itself, on the TMS-8 launch config (launches/20261205/TMS-8): what a board runs at boot and on
//! every tick, timed on whatever runs this suite, so a board's number moves when the code does.
//!
//! * the boot: the config's JSON parsed, its directory and the databoard's topology built, the control core set up;
//! * the databoard: one push, and a read of a quantity two sources provide (TMS-8's accel: the LSM6DSO32 and the
//!   BMI323), as the tick reads it;
//! * one PID step, one mix of the three surfaces, one attitude filter step, a SENSORS frame encoded and decoded;
//! * the whole control tick (crates/controller `ControlCore`: the attitude filter, the stage machine and the flight
//!   law, in the board's order -- the SITL's code path, never a copy of it), held in each stage in flight order and
//!   armed, fed SENSORS frames through the board's own `hitl` writers at the HITL host's 50 Hz on TMS-8's 100 Hz
//!   tick. The frames are plausible, not flown: a tick's cost depends on which code runs, not on the trajectory.
//!   Nothing is recorded (the SITL's rows); the codec group prices the recorder's framing.
//!
//! The clock here is the suite's [`Clock`], for the timing; the flight code runs on its own simulated time.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::hint::black_box;

use control::attitude::{Attitude, BIAS_SLOTS, Readings};
use control::flight::FlightLaw;
use control::guidance::{Heading, Landing};
use control::mixer::Mixer;
use control::navigation::Position;
use control::pid::{ANTI_WINDUP_SHIFT, Gains, Pid};
use controller::{ControlCore, FilterSetup, FlightSetup, HitlWriters, Hooks, SequencerSetup, Topology};
use recorder::Rows;
pub use sequencer::Stage;
use sequencer::{FlightWord, FlightWriter, Request};
use serde_json::Value;
use sim_link::Sensors;

use crate::measure::{Clock, Samples, cost, cost_within};
use crate::report::Report;

/// The group every line here goes under.
const GROUP: &str = "flight";

/// The config the suite flies: TMS-8's launch config as every filed run flew it (flight_config_id 9d2a68f3a34c),
/// frozen here so the launch's own copy can move (2026-11-15: `boost_active`) without moving the suite.
pub const CONFIG: &str = include_str!("../tms8.config");

/// The clock at the first tick, µs: a board's boot (the SITL's 10 s), so no stamp is zero.
const BOOT_US: u64 = 10_000_000;

/// The launch point: the HPRC pad the TMS-8 config's launches are set at.
const PAD: [f64; 2] = [25.514_379, -80.391_795];

/// The ticks each stage is held for.
const STAGE_TICKS: [(Stage, u32); 5] = [
    (Stage::Setting, 1_000),
    (Stage::Boosting, 300),
    (Stage::Gliding, 2_000),
    (Stage::Landing, 500),
    (Stage::Done, 300),
];

/// Every case, in order: the boot, the parts, the whole tick.
pub fn run<C: Clock>(clock: &C, report: &mut Report) {
    let Some(world) = boot(clock, report) else {
        return;
    };
    parts(clock, report, world);
    if let Err(problem) = ticks(clock, report) {
        report.note(&format!("flight: the control tick did not run: {problem}"));
    }
}

/// The parsed TMS-8 config and the topologies every case shares, built once and kept for the run: the databoard's
/// parameters and the control core borrow them for 'static, and a copy per case does not fit a 512 KB part (the C6
/// ran out of heap at the sixth). The cases run one after another, never two at once: one `hitl` writer set and one
/// filter writer at a time.
struct World {
    /// The config as a board with all its parts up reads it.
    real: &'static Value,
    /// Its topology, every entry up (the databoard case's two IMUs).
    real_topology: &'static Topology,
    /// The HITL board: the config with an enabled `hitl` component and the sensors it simulates masked.
    hitl: &'static Value,
    /// Its topology, the `hitl` entry and the attitude filter up and nothing else, as the SITL builds it.
    hitl_topology: &'static Topology,
}

/// The world, once built.
static WORLD: std::sync::OnceLock<Result<World, String>> = std::sync::OnceLock::new();

/// The shared world, built at the first call. Errors: the config does not parse.
fn world() -> Result<&'static World, String> {
    WORLD.get_or_init(build).as_ref().map_err(Clone::clone)
}

/// `value` kept for the run.
fn leak<T>(value: T) -> &'static T {
    alloc::boxed::Box::leak(alloc::boxed::Box::new(value))
}

/// The world: the config parsed, its HITL copy masked, both topologies.
fn build() -> Result<World, String> {
    let real: Value = serde_json::from_str(CONFIG).map_err(|error| error.to_string())?;
    let mut hitl = real.clone();
    if let Some(components) = hitl["components"].as_array_mut() {
        components.push(serde_json::json!({"name": "hitl", "activity": "hitl", "enabled": true}));
    }
    board_config::mask_simulated(&mut hitl);
    let real = leak(real);
    let hitl = leak(hitl);
    Ok(World {
        real,
        real_topology: leak(up(real)),
        hitl,
        hitl_topology: leak(simulated(hitl)),
    })
}

/// The boot's work, timed: the config's parse and its topology, each built and dropped again. Returns the world the
/// other cases use.
fn boot<C: Clock>(clock: &C, report: &mut Report) -> Option<&'static World> {
    let parse = cost_within(clock, 20_000, &mut || {
        let parsed: Result<Value, _> = serde_json::from_str(black_box(CONFIG));
        let _ = black_box(parsed);
    });
    report.value(GROUP, "boot_config_parse", parse / 1000.0, "us");
    let world = match world() {
        Ok(world) => world,
        Err(problem) => {
            report.note(&format!("flight: the TMS-8 config does not parse: {problem}"));
            return None;
        }
    };
    report.meta("flight_config", "src/avionics/crates/coludo_bench/tms8.config");
    report.meta("flight_config_id", &board_config::config_id(world.real));
    let topology = cost_within(clock, 20_000, &mut || {
        black_box(up(world.real));
    });
    report.value(GROUP, "boot_topology", topology / 1000.0, "us");
    Some(world)
}

/// The topology of `document` with every entry up (the board's bring-up when all its parts answer).
fn up(document: &'static Value) -> Topology {
    let entries = board_config::directory(document);
    let table = controller::Table::new(
        entries
            .iter()
            .map(|entry| (controller::candidate(document, entry), Ok(())))
            .collect(),
    );
    controller::topology(&entries, &table).0
}

/// The topology of the HITL `document` as the SITL builds it: the `hitl` entry and the attitude filter up.
fn simulated(document: &'static Value) -> Topology {
    let entries = board_config::directory(document);
    let outcomes = entries
        .iter()
        .map(|entry| {
            let outcome = if entry.implementation == "hitl" || entry.implementation == "attitude" {
                Ok(())
            } else {
                Err("not on the bench".to_string())
            };
            (controller::candidate(document, entry), outcome)
        })
        .collect();
    let table = controller::Table::new(outcomes);
    controller::topology(&entries, &table).0
}

/// The parts on their own: the databoard, the PID, the mixer, the filter, the sim-link frame.
fn parts<C: Clock>(clock: &C, report: &mut Report, world: &'static World) {
    databoard(clock, report, world.real_topology);
    let mut pid = Pid::new(
        Gains {
            proportional: 1.2,
            integral: 0.1,
            derivative: 0.05,
        },
        45.0,
        45.0,
        ANTI_WINDUP_SHIFT,
    );
    let mut error = 0.0f32;
    let step = cost(clock, || {
        error = if error > 10.0 { -10.0 } else { error + 0.37 };
        black_box(pid.step(black_box(error), 0.01, Some(black_box(2.5))));
    });
    report.value(GROUP, "pid_step", step, "ns");
    let mut mixer = Mixer::new(&world.hitl["fins"]["mixer"]);
    let mix = cost(clock, || {
        black_box(mixer.mix(black_box(3.5), black_box(-2.25), black_box(1.0)));
    });
    report.value(GROUP, "mixer_mix", mix, "ns");
    filter(clock, report, world.hitl);
    let frame = gliding(7, 2_000, 0);
    let encode = cost(clock, || {
        black_box(black_box(&frame).encode());
    });
    report.value(GROUP, "sim_link_encode", encode, "ns");
    let bytes = frame.encode();
    let decode = cost(clock, || {
        let _ = black_box(Sensors::decode(black_box(&bytes)));
    });
    report.value(GROUP, "sim_link_decode", decode, "ns");
}

/// The databoard as the tick meets it: TMS-8's own `accel`, pushed by its LSM6DSO32 and read with the BMI323 beside
/// it (the priority pick and the offset learning over two fresh sources).
fn databoard<C: Clock>(clock: &C, report: &mut Report, topology: &'static Topology) {
    let Some(accel) = topology.vector("accel") else {
        report.note("flight: the TMS-8 topology has no accel");
        return;
    };
    let (Some(mut primary), Some(mut backup)) = (accel.writer("imu_lsm6dso32"), accel.writer("imu_bmi323")) else {
        report.note("flight: accel lacks its two IMUs");
        return;
    };
    let mut now_us = BOOT_US;
    let push = cost(clock, || {
        now_us += 1_250;
        primary.push(black_box([1.0, 0.01, -0.02]), now_us);
    });
    report.value(GROUP, "databoard_push", push, "ns");
    backup.push([0.99, 0.0, -0.01], now_us);
    let read = cost(clock, || {
        black_box(accel.read(black_box(now_us)));
    });
    report.value(GROUP, "databoard_read_2_sources", read, "ns");
}

/// One attitude filter step on fresh readings (TMS-8's `attitude` entry), in flight (no rest, a measured airspeed).
fn filter<C: Clock>(clock: &C, report: &mut Report, document: &'static Value) {
    let Some(entry) = board_config::directory(document)
        .into_iter()
        .find(|entry| entry.implementation == "attitude")
    else {
        report.note("flight: no attitude entry");
        return;
    };
    let settings = control::attitude::Settings::from_json(&Value::Object(entry.fields.clone()));
    let mut now_us = BOOT_US;
    let mut attitude = Attitude::new(settings, now_us);
    let mut angle = 0.0f32;
    let step = cost(clock, || {
        now_us += 20_000;
        angle = if angle > 30.0 { -30.0 } else { angle + 0.5 };
        let readings = Readings {
            airspeed: Some(12.0),
            ..Readings::from_marks(
                Some([angle * 0.1, -1.5, 0.75]),
                Some([0.05, -0.12, 0.98]),
                Some([312.0, -45.0, -410.0]),
            )
        };
        black_box(attitude.tick(now_us, black_box(&readings)));
    });
    report.value(GROUP, "attitude_step", step, "ns");
}

/// The bench's side of the control tick: the clock is the tick's simulated time, the mission a zone 400 m north of
/// the pad, no drift, and the hooks only count.
struct Bench {
    /// The tick being run, µs.
    now_us: u64,
    /// The mission's landing zone.
    landing: Landing,
    /// The launch point.
    launch: Position,
    /// The fin commands handed on.
    actuations: u32,
}

impl Hooks for Bench {
    fn now_us(&mut self) -> u64 {
        self.now_us
    }

    fn mission(&mut self) -> (Option<Landing>, Option<Position>) {
        (Some(self.landing), Some(self.launch))
    }

    fn drift(&mut self) -> [f32; 2] {
        [0.0; 2]
    }

    fn flight_flag(&mut self, _raised: bool) {}

    fn moved(&mut self, _stage: Stage) {}

    fn veto_edge(&mut self) {}

    fn attitude(&mut self, _row: [i32; 6], _seeded: bool, _blind: bool) {}

    fn fins(&mut self, angles: &[i32]) {
        self.actuations += u32::from(!angles.is_empty());
    }

    fn vitals(&mut self, _law: &FlightLaw) {}
}

/// The control core of the HITL `document` on `topology`, as the SITL sets it up (no rows recorded).
fn control_core(document: &'static Value, topology: &'static Topology, tick_us: u64) -> Result<ControlCore, String> {
    let entries = board_config::directory(document);
    let entry = |implementation: &str| entries.iter().find(|entry| entry.implementation == implementation);
    let fields = |implementation: &str| {
        entry(implementation)
            .map(|entry| Value::Object(entry.fields.clone()))
            .ok_or_else(|| format!("no enabled '{implementation}' entry"))
    };
    let sequencer = entry("sequencer").ok_or("no enabled 'sequencer' entry")?;
    let settings = sequencer::Settings::from_config(&fields("sequencer")?).map_err(|error| error.to_string())?;
    let filter = entry("attitude").map(|attitude| FilterSetup {
        name: attitude.name,
        settings: control::attitude::Settings::from_json(&Value::Object(attitude.fields.clone())),
        rows: Rows::new(attitude.name, "row", None),
        seed_biases: [None; BIAS_SLOTS],
    });
    Ok(ControlCore::new(
        topology,
        tick_us,
        BOOT_US,
        filter,
        Some(SequencerSetup {
            name: sequencer.name,
            settings,
            rows: Rows::new(sequencer.name, "record", None),
            vetoes: Rows::new(sequencer.name, "vetoes", None),
        }),
        Some(FlightSetup {
            entry: fields("flight")?,
            fins: document["fins"].clone(),
            rows: Rows::new("flight", "row", None),
            seed_airspeed: None,
        }),
    ))
}

/// The control tick as a board's control thread runs it: the TMS-8 HITL board's `ControlCore`, armed, fed the host's
/// SENSORS frames through the `hitl` writers (one every other tick: 50 Hz on the 100 Hz tick), on simulated time.
/// The suite steps it here held in each stage; a runner steps it inside its own paced loop (`control_loop`: its
/// timer's interrupt, its scheduler), which is what tells how tight a loop the board can hold.
pub struct FlightLoop {
    /// The filter, the stage machine and the law.
    core: ControlCore,
    /// The flight word's one writer (the word itself is leaked: it outlives every tick).
    writer: FlightWriter<'static>,
    /// The `hitl` source's writers.
    writers: HitlWriters<'static>,
    /// The mission, the clock, the fins handed on.
    bench: Bench,
    /// The tick, µs.
    tick_us: u64,
    /// Ticks into the stage held now.
    tick: u32,
    /// The last frame's sequence number.
    seq: u32,
}

impl FlightLoop {
    /// The TMS-8 HITL board's control tick, armed in SETTING, over the shared world (only its flight word, a few
    /// bytes, is new each time). Errors: the config does not set one up.
    pub fn new() -> Result<FlightLoop, String> {
        let world = world()?;
        let (document, topology) = (world.hitl, world.hitl_topology);
        let tick_us = 1_000_000 / u64::from(board_config::schedule_hz(document).max(1));
        let core = control_core(document, topology, tick_us)?;
        let word: &'static FlightWord = leak(FlightWord::default());
        let mut writer = word.writer().ok_or("the flight word's writer is taken")?;
        writer.apply(Request::Arm).map_err(|problem| problem.to_string())?;
        Ok(FlightLoop {
            core,
            writer,
            writers: HitlWriters::new(topology, "hitl"),
            bench: Bench {
                now_us: BOOT_US,
                landing: Landing::new(
                    Position::from_degrees(PAD[0] + 0.0040, PAD[1] - 0.0005),
                    Position::from_degrees(PAD[0] + 0.0031, PAD[1] + 0.0005),
                    Heading::Circle,
                ),
                launch: Position::from_degrees(PAD[0], PAD[1]),
                actuations: 0,
            },
            tick_us,
            tick: 0,
            seq: 0,
        })
    }

    /// Hold `stage` from the next tick on (SETTING returns to the ground, armed as before).
    pub fn hold(&mut self, stage: Stage) -> Result<(), String> {
        self.tick = 0;
        if stage == Stage::Setting && self.writer.flight().stage == Stage::Setting {
            return Ok(());
        }
        self.writer
            .apply(Request::Hold(stage))
            .map(|_| ())
            .map_err(|problem| problem.to_string())
    }

    /// The stage the flight word holds.
    pub fn stage(&self) -> Stage {
        self.writer.flight().stage
    }

    /// Whether this tick gets a frame first (every other tick).
    pub fn frame_due(&self) -> bool {
        self.tick.is_multiple_of(2)
    }

    /// The host's frame for this tick, published into the databoard.
    pub fn publish(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        let ms = ((self.bench.now_us - BOOT_US) / 1000) as u32;
        let frame = sensors(self.stage(), self.seq, ms, self.tick);
        self.writers.publish(&frame, self.bench.now_us);
    }

    /// One control tick at this tick's time, then the clock a tick on.
    pub fn tick(&mut self) {
        let done = self.stage() == Stage::Done;
        let now_us = self.bench.now_us;
        self.core
            .tick(now_us, self.tick_us / 2, done, &mut self.writer, &mut self.bench);
        self.bench.now_us += self.tick_us;
        self.tick += 1;
    }

    /// One whole step, as the board's thread runs it: the frame when due, then the tick.
    pub fn step(&mut self) {
        if self.frame_due() {
            self.publish();
        }
        self.tick();
    }

    /// The ticks the law has actuated the fins in so far.
    pub fn actuations(&self) -> u32 {
        self.bench.actuations
    }

    /// The config's tick, µs.
    pub fn tick_us(&self) -> u64 {
        self.tick_us
    }
}

/// The whole control tick, held in each stage in flight order, as two series: the ticks with a fresh frame (the
/// attitude filter steps on those, every 20 ms, and the wind with its ground stamp) and the ticks between (the law
/// alone), each p50 .. max; the frame's publish; and how many ticks the law actuated in. One series over both put
/// its p50 on the very edge between them (exactly half of each), and noise picked the side run to run.
fn ticks<C: Clock>(clock: &C, report: &mut Report) -> Result<(), String> {
    let setup_start = clock.ticks();
    let mut flight = FlightLoop::new()?;
    let setup = clock.ticks().wrapping_sub(setup_start);
    let micros = crate::measure::nanoseconds(clock, u64::from(setup)) / 1000.0;
    report.value(GROUP, "boot_control_core", micros, "us");
    let mut publish = Samples::new(clock.hertz(), 4_000);
    for (stage, count) in STAGE_TICKS {
        flight.hold(stage)?;
        let actuated = flight.actuations();
        let mut framed = Samples::new(clock.hertz(), count as usize / 2 + 1);
        let mut between = Samples::new(clock.hertz(), count as usize / 2 + 1);
        for _ in 0..count {
            let fresh = flight.frame_due();
            if fresh {
                let start = clock.ticks();
                flight.publish();
                publish.push(clock.ticks().wrapping_sub(start));
            }
            let start = clock.ticks();
            flight.tick();
            let took = clock.ticks().wrapping_sub(start);
            if fresh {
                framed.push(took);
            } else {
                between.push(took);
            }
        }
        let name = stage.name().to_lowercase();
        framed.report(report, GROUP, &format!("tick_{name}_frame"));
        between.report(report, GROUP, &format!("tick_{name}_between"));
        let actuations = flight.actuations() - actuated;
        report.value(GROUP, &format!("tick_{name}_actuated"), f64::from(actuations), "ticks");
    }
    publish.report(report, GROUP, "hitl_publish");
    Ok(())
}

/// The frame the host would send in `stage`: frame `seq` at `ms` of simulated time, `tick` ticks into the stage.
fn sensors(stage: Stage, seq: u32, ms: u32, tick: u32) -> Sensors {
    let wobble = (tick % 17) as f32 * 0.01 - 0.08;
    match stage {
        Stage::Setting | Stage::Done => Sensors {
            seq,
            sim_time_ms: ms,
            // on the rod, nose up: x forward reads the 1 g the rod holds against
            accel: Some([1.0 + wobble * 0.1, 0.01, -0.02]),
            rate: Some([0.1 + wobble, -0.05, 0.02]),
            attitude: None,
            mag: Some([312.0, -45.0, -410.0]),
            altitude: Some(10.0 + wobble),
            elevation: Some(wobble),
            agl: Some(0.3),
            airspeed: Some(0.0),
            dynamic_pressure: Some(0.0),
            position: Some([255_143_790, -803_917_950]),
            speed: Some(0.1),
            course: Some(0.0),
        },
        Stage::Boosting => {
            let seconds = tick as f32 * 0.01;
            Sensors {
                seq,
                sim_time_ms: ms,
                accel: Some([8.0 + wobble, 0.2, -0.1]),
                rate: Some([2.0 + wobble * 10.0, -1.0, 0.5]),
                attitude: None,
                mag: Some([300.0, -60.0, -400.0]),
                altitude: Some(10.0 + 40.0 * seconds * seconds),
                elevation: Some(40.0 * seconds * seconds),
                agl: None,
                airspeed: Some(20.0 + 40.0 * seconds),
                dynamic_pressure: Some(500.0 + 1_000.0 * seconds),
                position: Some([255_143_790 + tick as i32 * 2, -803_917_950]),
                speed: Some(3.0 + 5.0 * seconds),
                course: Some(5.0),
            }
        }
        Stage::Gliding | Stage::Landing => gliding(seq, ms, tick),
    }
}

/// A gliding frame: 12 m/s through the air, 1.5 m/s down, northward toward the zone.
fn gliding(seq: u32, ms: u32, tick: u32) -> Sensors {
    let wobble = (tick % 23) as f32 * 0.02 - 0.22;
    let seconds = tick as f32 * 0.01;
    Sensors {
        seq,
        sim_time_ms: ms,
        accel: Some([0.05, -0.1 + wobble * 0.1, 0.98]),
        rate: Some([1.5 + wobble * 5.0, -0.8, 2.0]),
        attitude: None,
        mag: Some([280.0, 90.0, -420.0]),
        altitude: Some(160.0 - 1.5 * seconds),
        elevation: Some(150.0 - 1.5 * seconds),
        agl: if seconds > 90.0 { Some(4.0) } else { None },
        airspeed: Some(12.0 + wobble),
        dynamic_pressure: Some(88.0),
        position: Some([
            255_143_790 + (seconds * 99.0) as i32,
            -803_917_950 + (seconds * 10.0) as i32,
        ]),
        speed: Some(11.0),
        course: Some(5.0 + wobble * 3.0),
    }
}

/// The ticks the suite runs, by stage (a test reads them).
pub fn stage_ticks() -> Vec<(Stage, u32)> {
    STAGE_TICKS.to_vec()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    /// The host's monotonic clock in nanoseconds.
    struct Monotonic(Instant);

    impl Clock for Monotonic {
        fn ticks(&self) -> u32 {
            self.0.elapsed().as_nanos() as u32
        }

        fn hertz(&self) -> u32 {
            1_000_000_000
        }
    }

    #[test]
    fn loops_one_after_another_share_the_world_and_each_flies() {
        // the world is built once; each loop takes the hitl writers and the filter's writer, and gives them back on
        // drop, so the second loop publishes and actuates as the first did (and the run's heap stays flat)
        for _ in 0..2 {
            let mut flight = FlightLoop::new().expect("the TMS-8 control tick");
            flight.hold(Stage::Gliding).expect("held in GLIDING");
            for _ in 0..100 {
                flight.step();
            }
            assert!(
                flight.actuations() > 90,
                "{} of 100 ticks actuated",
                flight.actuations()
            );
        }
        // NEGATIVE: a held DONE stops the law's actuation (one centring as it leaves, then nothing)
        let mut flight = FlightLoop::new().expect("the TMS-8 control tick");
        flight.hold(Stage::Done).expect("held at DONE");
        for _ in 0..100 {
            flight.step();
        }
        assert!(flight.actuations() <= 1, "{} actuations at DONE", flight.actuations());
    }

    #[test]
    fn the_whole_flight_group_runs_on_the_tms8_config() {
        let mut lines: Vec<String> = Vec::new();
        let mut sink = |line: &str| lines.push(line.to_string());
        let mut report = Report::new(&mut sink);
        run(&Monotonic(Instant::now()), &mut report);
        let kept = report.lines().to_vec();
        let has = |name: &str| {
            kept.iter()
                .any(|line| line.starts_with(&format!("coludo_bench;flight;{name};")))
        };
        for name in [
            "boot_config_parse",
            "pid_step",
            "attitude_step",
            "databoard_read_2_sources",
        ] {
            assert!(has(name), "{name} missing: {kept:#?}");
        }
        for (stage, _) in stage_ticks() {
            for series in ["frame", "between"] {
                let name = format!("tick_{}_{series}_p50", stage.name().to_lowercase());
                assert!(has(&name), "{name} missing: {kept:#?}");
            }
            // NEGATIVE: no series over both kinds of tick is left
            let mixed = format!("tick_{}_p50", stage.name().to_lowercase());
            assert!(!has(&mixed), "{mixed} still reported: {kept:#?}");
        }
        // NEGATIVE: no case was skipped with a note
        assert!(!lines.iter().any(|line| line.contains(";note;")), "{lines:#?}");
        // the law actuates the fins while gliding, armed (it is the stage that flies the mission)
        let gliding = kept
            .iter()
            .find(|line| line.starts_with("coludo_bench;flight;tick_gliding_actuated;"))
            .expect("the gliding actuations");
        assert!(!gliding.contains(";0.000;"), "{gliding}");
    }
}
