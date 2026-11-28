//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The flight threads' inputs from the board's quantities ([`crate::Topology`]), one implementation for the firmware
//! and the SITL (M14): the flight law's step ([`FlightQuantities`]), the stage machine's per-source readings
//! ([`StageSources`]), and a simulated frame published as the `hitl` source ([`HitlWriters`]). A host that composed
//! its own would grade itself, not the board (the virtual_flight lesson: its private launch detector).

use control::change::Change;
use control::flight::Step;
use control::governor::Readings;
use control::guidance::{Fix, Inputs, Landing};
use control::navigation::Position;
use databoard::{Parameter, Sample, Writer};
use sequencer::{Binding, SourceReadings, Stage};
use sim_link::Sensors;

use crate::Topology;

/// The quantities the flight law reads.
pub struct FlightQuantities<'t> {
    /// [heading, roll, pitch], degrees.
    attitude: Option<&'t Parameter<[f32; 3]>>,
    /// [roll, pitch, yaw], deg/s.
    rate: Option<&'t Parameter<[f32; 3]>>,
    /// g.
    accel: Option<&'t Parameter<[f32; 3]>>,
    /// GNSS ground speed, m/s.
    speed: Option<&'t Parameter<f32>>,
    /// GNSS course, degrees.
    course: Option<&'t Parameter<f32>>,
    /// The pitot's airspeed, m/s.
    pitot: Option<&'t Parameter<f32>>,
    /// The fix.
    position: Option<&'t Parameter<[i32; 2]>>,
    /// The laser's height, m.
    agl: Option<&'t Parameter<f32>>,
    /// The baro height above the pad, m.
    elevation: Option<&'t Parameter<f32>>,
}

impl<'t> FlightQuantities<'t> {
    /// The law's quantities in `topology`.
    pub fn new(topology: &'t Topology) -> FlightQuantities<'t> {
        FlightQuantities {
            attitude: topology.vector("attitude"),
            rate: topology.vector("rate"),
            accel: topology.vector("accel"),
            speed: topology.scalar("speed"),
            course: topology.scalar("course"),
            pitot: topology.scalar("airspeed"),
            position: topology.position("position"),
            agl: topology.scalar("agl"),
            elevation: topology.scalar("elevation"),
        }
    }

    /// The law's step at `now_us` in `stage` (`armed`) from the fresh quantities: the mission's `landing` zone, the
    /// set launch point `set_launch` (else the fix), and the GNSS calibration's `drift`. The course's push time is the
    /// ground stamp: the same between samples, new with each.
    pub fn step(
        &self,
        now_us: u64,
        stage: Stage,
        armed: bool,
        landing: Option<Landing>,
        set_launch: Option<Position>,
        drift: [f32; 2],
    ) -> Step {
        let fix = self
            .position
            .and_then(|parameter| parameter.read(now_us))
            .map(|reading| Fix {
                position: Position {
                    latitude_e7: reading.value[0],
                    longitude_e7: reading.value[1],
                },
                age_ms: reading.age_us / 1000,
            });
        let course = self.course.and_then(|parameter| parameter.read(now_us));
        let speed = fresh(self.speed, now_us);
        Step {
            stage,
            armed,
            now_us,
            attitude: fresh(self.attitude, now_us),
            // the `rate` channel is in the marks frame (the IMU drivers', x forward, y left, z up); the law's D terms
            // take (roll, pitch, yaw): the one map the filter takes too. Unmapped, a board's pitch and yaw D terms
            // had the wrong sign (HITL hid it: its sim published (roll, pitch, yaw) until 2026-10-12)
            rate: fresh(self.rate, now_us).map(control::attitude::rate_from_marks),
            readings: Readings {
                acceleration: fresh(self.accel, now_us),
                gnss_speed: speed,
                pitot: fresh(self.pitot, now_us),
            },
            guidance: Inputs {
                landing,
                launch: set_launch.or(fix.map(|fix| fix.position)),
                position: fix,
                agl: fresh(self.agl, now_us),
                elevation: fresh(self.elevation, now_us),
                ..Inputs::default()
            },
            ground: course.zip(speed).map(|(course, speed)| [course.value, speed]),
            ground_stamp: course.map(|course| now_us.saturating_sub(u64::from(course.age_us))),
            drift,
        }
    }
}

/// `parameter`'s fused value at `now_us`, None when no source is fresh.
fn fresh<T: Sample>(parameter: Option<&Parameter<T>>, now_us: u64) -> Option<T> {
    parameter
        .and_then(|parameter| parameter.read(now_us))
        .map(|reading| reading.value)
}

/// The pad: the last fresh fix seen in SETTING, the launch point guidance falls back to off the ground when the
/// mission holds none. The arm pins the fix to the mission when it commits, but that fix is read a sweep (seconds)
/// after the arm's probe found one; stale at that instant, nothing is pinned, and a GNSS lost from the boost on would
/// leave guidance no launch point at all (tier 4, the held heading, instead of tier 3, back toward the pad). Plan B
/// froze the mission at BOOSTING entry instead (warmstart.py:359); the pad needs no single instant to be fresh.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pad {
    /// The latched point.
    position: Option<Position>,
}

impl Pad {
    /// The launch point guidance takes in `stage`: the `set` one; off the ground, else the pad (None: the live fix,
    /// as before).
    pub fn launch(&self, stage: Stage, set: Option<Position>) -> Option<Position> {
        if stage == Stage::Setting {
            set
        } else {
            set.or(self.position)
        }
    }

    /// Latch `fix` when `stage` is SETTING (a fresh fix only: a missing one keeps the last).
    pub fn latch(&mut self, stage: Stage, fix: Option<&Fix>) {
        if stage == Stage::Setting
            && let Some(fix) = fix
        {
            self.position = Some(fix.position);
        }
    }
}

/// The stage machine's sources: each class's bound to its slots (crates/sequencer [`Binding`]), and the quantities
/// they push into.
pub struct StageSources<'t> {
    /// The slots.
    binding: Binding,
    /// Every accelerometer's.
    accel: Option<&'t Parameter<[f32; 3]>>,
    /// Every barometer's and the GNSS's.
    elevation: Option<&'t Parameter<f32>>,
    /// The laser's.
    height_above_ground: Option<&'t Parameter<f32>>,
}

impl<'t> StageSources<'t> {
    /// The sources in `topology`, bound to their slots in rank order.
    pub fn new(topology: &'t Topology) -> StageSources<'t> {
        let accel = topology.vector("accel");
        let elevation = topology.scalar("elevation");
        let height_above_ground = topology.scalar("agl");
        let binding = Binding::new(
            accel.into_iter().flat_map(|parameter| parameter.sources()),
            elevation.into_iter().flat_map(|parameter| parameter.sources()),
            height_above_ground
                .into_iter()
                .flat_map(|parameter| parameter.sources()),
        );
        StageSources {
            binding,
            accel,
            elevation,
            height_above_ground,
        }
    }

    /// The slots.
    pub fn binding(&self) -> &Binding {
        &self.binding
    }

    /// Each bound source's own channel at `now_us`, fresh in its quantity's shared window (M9: the multi-source
    /// machine).
    pub fn readings(&self, now_us: u64) -> SourceReadings {
        self.binding.readings(
            |source| own(self.accel, source, now_us),
            |source| own(self.elevation, source, now_us),
            |source| own(self.height_above_ground, source, now_us),
        )
    }
}

/// `source`'s own channel of `parameter`, fresh in the parameter's shared window at `now_us`.
fn own<T: Sample>(parameter: Option<&Parameter<T>>, source: &str, now_us: u64) -> Option<T> {
    let parameter = parameter?;
    parameter.channel(source)?.recent(parameter.window_us(), now_us)
}

/// The `hitl` source's writers, one per quantity a SENSORS frame carries (doc/specs/sim-link.md), and the climb its
/// altitude derives (`change`, as every barometer's).
pub struct HitlWriters<'t> {
    /// g.
    accel: Option<Writer<'t, [f32; 3]>>,
    /// deg/s.
    rate: Option<Writer<'t, [f32; 3]>>,
    /// degrees.
    attitude: Option<Writer<'t, [f32; 3]>>,
    /// Calibrated counts.
    mag: Option<Writer<'t, [f32; 3]>>,
    /// m MSL.
    altitude: Option<Writer<'t, f32>>,
    /// m above the pad.
    elevation: Option<Writer<'t, f32>>,
    /// m/s, from the altitude.
    change: Option<Writer<'t, f32>>,
    /// m.
    agl: Option<Writer<'t, f32>>,
    /// m/s.
    airspeed: Option<Writer<'t, f32>>,
    /// Pa.
    dynamic_pressure: Option<Writer<'t, f32>>,
    /// 1e-7 degree.
    position: Option<Writer<'t, [i32; 2]>>,
    /// m/s over ground.
    speed: Option<Writer<'t, f32>>,
    /// degrees.
    course: Option<Writer<'t, f32>>,
    /// The climb rate from the altitude.
    climb: Change,
}

impl<'t> HitlWriters<'t> {
    /// `source`'s writers in `topology`.
    pub fn new(topology: &'t Topology, source: &str) -> HitlWriters<'t> {
        let scalar = |quantity: &str| topology.scalar(quantity).and_then(|parameter| parameter.writer(source));
        let vector = |quantity: &str| topology.vector(quantity).and_then(|parameter| parameter.writer(source));
        HitlWriters {
            accel: vector("accel"),
            rate: vector("rate"),
            attitude: vector("attitude"),
            mag: vector("mag"),
            altitude: scalar("altitude"),
            elevation: scalar("elevation"),
            change: scalar("change"),
            agl: scalar("agl"),
            airspeed: scalar("airspeed"),
            dynamic_pressure: scalar("dynamic_pressure"),
            position: topology
                .position("position")
                .and_then(|parameter| parameter.writer(source)),
            speed: scalar("speed"),
            course: scalar("course"),
            climb: Change::default(),
        }
    }

    /// Every quantity `sensors` carries pushed at `now_us`, and the climb its altitude (else its elevation) derives;
    /// that climb, None until its window fills.
    pub fn publish(&mut self, sensors: &Sensors, now_us: u64) -> Option<f32> {
        let change = sensors
            .altitude
            .or(sensors.elevation)
            .and_then(|altitude| self.climb.push(altitude, now_us));
        for (value, writer) in [
            (sensors.accel, &mut self.accel),
            (sensors.rate, &mut self.rate),
            (sensors.attitude, &mut self.attitude),
            (sensors.mag, &mut self.mag),
        ] {
            if let (Some(value), Some(writer)) = (value, writer) {
                writer.push(value, now_us);
            }
        }
        for (value, writer) in [
            (sensors.altitude, &mut self.altitude),
            (sensors.elevation, &mut self.elevation),
            (change, &mut self.change),
            (sensors.agl, &mut self.agl),
            (sensors.airspeed, &mut self.airspeed),
            (sensors.dynamic_pressure, &mut self.dynamic_pressure),
            (sensors.speed, &mut self.speed),
            (sensors.course, &mut self.course),
        ] {
            if let (Some(value), Some(writer)) = (value, writer) {
                writer.push(value, now_us);
            }
        }
        if let (Some(position), Some(writer)) = (sensors.position, &mut self.position) {
            writer.push(position, now_us);
        }
        change
    }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use control::navigation::Position;

    use super::{FlightQuantities, Pad};
    use crate::{Table, candidate, topology};
    use sequencer::Stage;

    /// The quantities of a board with one GNSS publishing `position` (a 400 ms window, TMS-8's).
    fn with_gnss() -> FlightQuantities<'static> {
        let document: &'static Value = Box::leak(Box::new(json!({
            "sensors": [{"name": "gnss", "driver": "neom8n", "enabled": true,
                         "provides": {"position": {"priority": 0, "timeout_ms": 400}}}],
            "components": [],
        })));
        let entries = board_config::directory(document);
        let table = Table::new(
            entries
                .iter()
                .map(|entry| (candidate(document, entry), Ok(())))
                .collect(),
        );
        let (topology, _) = topology(&entries, &table);
        FlightQuantities::new(Box::leak(Box::new(topology)))
    }

    #[test]
    fn a_launch_point_the_arm_missed_comes_from_the_pad() {
        let quantities = with_gnss();
        let mut writer = quantities.position.unwrap().writer("gnss").unwrap();
        let pad_point = Position {
            latitude_e7: 481_234_567,
            longitude_e7: 115_678_901,
        };
        let mut pad = Pad::default();
        // SETTING with a fresh fix: the pad latches it (the mission set none)
        writer.push([pad_point.latitude_e7, pad_point.longitude_e7], 1_000_000);
        let step = quantities.step(
            1_100_000,
            Stage::Setting,
            true,
            None,
            pad.launch(Stage::Setting, None),
            [0.0; 2],
        );
        pad.latch(Stage::Setting, step.guidance.position.as_ref());
        // gliding with the GNSS lost: guidance still has the pad (tier 3), not None (tier 4)
        let gliding = pad.launch(Stage::Gliding, None);
        let lost = quantities.step(60_000_000, Stage::Gliding, true, None, gliding, [0.0; 2]);
        assert_eq!(lost.guidance.position, None, "the fix is stale");
        assert_eq!(lost.guidance.launch, Some(pad_point));
        // NEGATIVE: a stale reading in SETTING keeps the last latched point
        pad.latch(Stage::Setting, None);
        assert_eq!(pad.launch(Stage::Boosting, None), Some(pad_point));
        // NEGATIVE: off the ground, a fix never re-latches the pad (it is the glider's, not the pad's)
        let elsewhere = Position {
            latitude_e7: 1,
            longitude_e7: 2,
        };
        pad.latch(
            Stage::Gliding,
            Some(&control::guidance::Fix {
                position: elsewhere,
                age_ms: 0,
            }),
        );
        assert_eq!(pad.launch(Stage::Gliding, None), Some(pad_point));
        // NEGATIVE: the operator's (or the arm's) point wins over the pad
        assert_eq!(pad.launch(Stage::Gliding, Some(elsewhere)), Some(elsewhere));
        // NEGATIVE: no fix ever seen in SETTING: no pad, and guidance takes the live fix as before
        assert_eq!(Pad::default().launch(Stage::Gliding, None), None);
        // in SETTING the pad never stands in: guidance takes the set point, else the live fix
        assert_eq!(pad.launch(Stage::Setting, None), None);
    }

    #[test]
    fn the_law_gets_the_marks_frame_rate_as_roll_pitch_and_yaw() {
        // an IMU publishes `rate` in its marks frame (x forward, y left, z up): a nose-up pitch and a right yaw
        // read negative on y and z there; the law's D terms take (roll, pitch, yaw), the filter's own map
        let document: &'static Value = Box::leak(Box::new(json!({
            "sensors": [{"name": "imu", "driver": "lsm6dso32", "enabled": true,
                         "provides": {"rate": {"priority": 0, "timeout_ms": 20}}}],
            "components": [],
        })));
        let entries = board_config::directory(document);
        let table = Table::new(
            entries
                .iter()
                .map(|entry| (candidate(document, entry), Ok(())))
                .collect(),
        );
        let (topology, _) = topology(&entries, &table);
        let topology: &'static _ = Box::leak(Box::new(topology));
        let mut writer = topology.vector("rate").unwrap().writer("imu").unwrap();
        writer.push([10.0, -20.0, -30.0], 1_000);
        let quantities = FlightQuantities::new(topology);
        let step = quantities.step(1_500, Stage::Gliding, true, None, None, [0.0; 2]);
        assert_eq!(
            step.rate,
            Some([10.0, 20.0, 30.0]),
            "roll right, pitch up, yaw right: all positive"
        );
        // NEGATIVE: a stale rate is none at all, never a mapped zero (the PIDs then differentiate the error)
        let late = quantities.step(1_000_000, Stage::Gliding, true, None, None, [0.0; 2]);
        assert_eq!(late.rate, None);
    }
}
