//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What is going on (doc/specs/logger.md "Skipping similar records"), from every frame the FIFO delivers. The old
//! logger's rules (src/logger/main.py), moved from 50 Hz frame counts to time:
//!
//! - [`Activity`]: **moving** while the accel moved by more than 0.05 g against the frame 20 ms before, any gyro
//!   axis is over 5 dps, or the pressure is ~2 m off its mark from a second ago; **still** after 5 s of none of
//!   that. While still one frame a second is kept (the heartbeat), and the frames skipped are held in a 128-frame
//!   ring, so the frame that moves first comes after the 160 ms before it.
//! - [`Launch`]: |a| over 3 g held 0.3 s, confirmed by a 5 m climb within 1 s of where that 3 g began (the operator,
//!   2026-10-18; the old logger asked 20 m within 5 s). A hand holds 3 g too, for seconds when it whirls the logger
//!   (3.6 s on the bench, 2026-10-18), so the burn's length cannot tell a motor; no hand climbs 5 m in a second, and
//!   none of the bench's five shake sessions passes the rule, while TMS-7's 2026-10-03 flight passes it at ignition.
//!   A launch that never climbs 5 m (flown flat) is no launch: recorded all the same, in the ring, unprotected.
//! - [`Rest`]: the landing's own test, looser than stillness, as flight.py judges "at rest": |a| within 0.1 g of 1 g,
//!   every gyro axis under 50 dps, the barometer steady within ~2 m. TMS-7 rocked on the ground after touchdown
//!   (2026-10-03: 5-30 dps swings, the chute tugging it) and never read still for 10 s, while this reads it at rest
//!   from 77.8 s (flight.py: 77.9 s). A chute descent is never at rest: it swings, and its descent breaks the band.
//! - The flight is complete 10 s into the rest after the launch, or 3 min after it ([`complete`]).
//!
//! Stillness is judged against the recent past, never against a stored resting pose: a pose keeps reading "moved"
//! once the airframe is set down another way up, and the logger would never settle.

use std::collections::VecDeque;

use crate::{COUNTS_PER_DPS, COUNTS_PER_G, PRESSURE_COUNTS_PER_PASCAL, Sample};

/// The accel's comparison reaches this far back, seconds: the old logger's frame-to-frame at 50 Hz.
const LOOKBACK_S: f32 = 0.020;

/// A move: this much accel change on any axis against the frame [`LOOKBACK_S`] before, in g.
const MOVE_G: f32 = 0.05;

/// A spin: any gyro axis over this, dps.
const SPIN_DPS: f32 = 5.0;

/// A lift: the pressure this far off its mark from a second ago, Pa (about 2 m).
const LIFT_PA: f32 = 24.0;

/// Still after this long with no move, spin or lift, seconds.
const QUIET_S: f32 = 5.0;

/// While still, one frame each this long is kept, seconds: the heartbeat, and how often the pressure mark moves.
pub const HEARTBEAT_S: f32 = 1.0;

/// The frames skipped while still that the first moving frame brings with it: 160 ms at 800 Hz.
pub const PREROLL_FRAMES: usize = 128;

/// The BMI323's "no new accel sample" FIFO marker, in the accel x word: never a motion.
const ACCEL_DUMMY: i16 = 0x7F01;

/// The launch's |a|, in g ...
const BOOST_G: f32 = 3.0;

/// ... held this long, seconds ...
const BOOST_HOLD_S: f32 = 0.3;

/// ... confirmed by this climb, Pa below where the 3 g began (~5 m) ...
const CLIMB_PA: f32 = 60.0;

/// ... within this long of where the 3 g began, seconds.
const CLIMB_WITHIN_S: f32 = 1.0;

/// After a launch, this long still is a landing, seconds: a chute descent never reads still (it swings, and its 6-12 m/s
/// trips the lift test by itself). The operator, 2026-10-18: 10 s (was the old logger's 60 s).
const LANDED_S: f32 = 10.0;

/// And this long after a launch the flight is over whatever the wind does, seconds: 3 minutes covers a chute landing
/// (TMS-7's was 77 s). The operator, 2026-10-18 (was the old logger's 10 minutes).
const FLIGHT_S: f32 = 180.0;

/// Frames in `seconds` at `period_us`, at least one.
pub fn frames(seconds: f32, period_us: u32) -> u32 {
    ((seconds * 1_000_000.0 / period_us as f32).round() as u32).max(1)
}

/// What [`Activity::observe`] decided for a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Keep {
    /// Similar to what is kept: skipped (held in the pre-roll ring).
    Skip,
    /// Kept.
    Frame,
    /// Kept, after the pre-roll ring's frames ([`Activity::drain_preroll`]).
    AfterPreroll,
}

/// Still or moving, the heartbeat and the pre-roll.
pub struct Activity {
    /// Frames in [`LOOKBACK_S`].
    lookback: u32,
    /// Frames in [`QUIET_S`].
    quiet_limit: u32,
    /// Frames in [`HEARTBEAT_S`].
    heartbeat: u32,
    /// The recent frames' accel, newest last, as (frame, x, y, z): the lookback's reference.
    recent: VecDeque<(u32, [i16; 3])>,
    /// The pressure mark and the frame it was taken at.
    mark: Option<(u32, i32)>,
    /// The last frame that moved (None before any).
    last_motion: Option<u32>,
    /// The first frame observed.
    first: Option<u32>,
    /// The last frame kept.
    last_kept: Option<u32>,
    /// Frames skipped while still, newest last, at most [`PREROLL_FRAMES`].
    preroll: VecDeque<Sample>,
    /// Still now.
    still: bool,
}

impl Activity {
    /// Nothing seen yet: moving, so the first seconds prove stillness before anything is skipped.
    pub fn new(period_us: u32) -> Activity {
        let lookback = frames(LOOKBACK_S, period_us);
        Activity {
            lookback,
            quiet_limit: frames(QUIET_S, period_us),
            heartbeat: frames(HEARTBEAT_S, period_us),
            recent: VecDeque::with_capacity(lookback as usize + 1),
            mark: None,
            last_motion: None,
            first: None,
            last_kept: None,
            preroll: VecDeque::with_capacity(PREROLL_FRAMES),
            still: false,
        }
    }

    /// Whether the logger is still now.
    pub fn still(&self) -> bool {
        self.still
    }

    /// The last frame that moved, if any did.
    pub fn last_motion(&self) -> Option<u32> {
        self.last_motion
    }

    /// Frames since the last motion at `frame` (since the first frame when nothing moved yet).
    pub fn quiet(&self, frame: u32) -> u32 {
        frame.wrapping_sub(self.last_motion.or(self.first).unwrap_or(frame))
    }

    /// Whether `sample` moved: against the recent accel, the gyro, and the pressure mark.
    fn moved(&self, sample: &Sample) -> bool {
        if sample.imu[0] == ACCEL_DUMMY {
            return false;
        }
        let move_counts = (MOVE_G * COUNTS_PER_G) as i32;
        let spin_counts = (SPIN_DPS * COUNTS_PER_DPS) as i32;
        let lift_counts = (LIFT_PA * PRESSURE_COUNTS_PER_PASCAL) as i32;
        // the reference: the newest recent frame at least the lookback old, else the oldest held
        let reference = self
            .recent
            .iter()
            .rev()
            .find(|(frame, _)| sample.frame.wrapping_sub(*frame) >= self.lookback)
            .or(self.recent.front());
        let accel = reference.is_some_and(|(_, then)| {
            (0..3).any(|axis| (i32::from(sample.imu[axis]) - i32::from(then[axis])).abs() > move_counts)
        });
        let spin = sample.imu[3..].iter().any(|&rate| i32::from(rate).abs() > spin_counts);
        let lift = self
            .mark
            .is_some_and(|(_, mark)| sample.pressure != 0 && mark != 0 && (sample.pressure - mark).abs() > lift_counts);
        accel || spin || lift
    }

    /// One frame (every frame the FIFO delivers, in order): whether to keep it.
    pub fn observe(&mut self, sample: &Sample) -> Keep {
        self.first.get_or_insert(sample.frame);
        let moved = self.moved(sample);
        // the recent accel, trimmed to what the lookback can still need
        if sample.imu[0] != ACCEL_DUMMY {
            self.recent
                .push_back((sample.frame, [sample.imu[0], sample.imu[1], sample.imu[2]]));
            while self.recent.len() > 1 && sample.frame.wrapping_sub(self.recent[1].0) >= self.lookback {
                self.recent.pop_front();
            }
        }
        if self
            .mark
            .is_none_or(|(frame, _)| sample.frame.wrapping_sub(frame) >= self.heartbeat)
        {
            self.mark = Some((sample.frame, sample.pressure));
        }
        if moved {
            self.last_motion = Some(sample.frame);
        }
        let was_still = self.still;
        self.still = self.quiet(sample.frame) >= self.quiet_limit;
        let keep = if !self.still {
            if was_still && !self.preroll.is_empty() {
                Keep::AfterPreroll
            } else {
                Keep::Frame
            }
        } else if self
            .last_kept
            .is_none_or(|kept| sample.frame.wrapping_sub(kept) >= self.heartbeat)
        {
            Keep::Frame
        } else {
            if self.preroll.len() == PREROLL_FRAMES {
                self.preroll.pop_front();
            }
            self.preroll.push_back(*sample);
            Keep::Skip
        };
        if keep != Keep::Skip {
            self.last_kept = Some(sample.frame);
        }
        if keep == Keep::Frame && self.still {
            // a heartbeat: what the ring held is older than it, and no pre-roll of the next motion
            self.preroll.clear();
        }
        keep
    }

    /// The pre-roll ring's frames, oldest first, handed to `keep` and dropped: called on [`Keep::AfterPreroll`],
    /// before the frame itself.
    pub fn drain_preroll(&mut self, mut keep: impl FnMut(&Sample)) {
        for sample in self.preroll.drain(..) {
            keep(&sample);
        }
    }
}

/// The launch detector.
pub struct Launch {
    /// Frames the 3 g must hold.
    hold: u32,
    /// Frames the climb may take after the candidate.
    climb_within: u32,
    /// The current 3 g run: its first frame and the pressure there.
    run: Option<(u32, i32)>,
    /// A 3 g run long enough, waiting for its climb: the frame it began and the pressure there.
    candidate: Option<(u32, i32)>,
    /// The launch, once confirmed: the frame its 3 g began.
    launched: Option<u32>,
}

impl Launch {
    /// No launch yet.
    pub fn new(period_us: u32) -> Launch {
        Launch {
            hold: frames(BOOST_HOLD_S, period_us),
            climb_within: frames(CLIMB_WITHIN_S, period_us),
            run: None,
            candidate: None,
            launched: None,
        }
    }

    /// The launch's frame (where its 3 g began), once confirmed.
    pub fn launched(&self) -> Option<u32> {
        self.launched
    }

    /// A launch at `frame` from the console (a bench test of the flight path), as if confirmed there; a launch
    /// already confirmed stays.
    pub fn force(&mut self, frame: u32) {
        self.launched.get_or_insert(frame);
        self.run = None;
        self.candidate = None;
    }

    /// One frame; Some(the frame the 3 g began) on the frame that confirms the launch, once.
    pub fn observe(&mut self, sample: &Sample) -> Option<u32> {
        if self.launched.is_some() {
            return None;
        }
        let [x, y, z] = [sample.imu[0], sample.imu[1], sample.imu[2]].map(i64::from);
        let threshold = (BOOST_G * COUNTS_PER_G) as i64;
        let boosting = sample.imu[0] != ACCEL_DUMMY && x * x + y * y + z * z > threshold * threshold;
        if boosting {
            let (start, ground) = *self.run.get_or_insert((sample.frame, sample.pressure));
            if self.candidate.is_none() && sample.frame.wrapping_sub(start) + 1 >= self.hold {
                self.candidate = Some((start, ground));
            }
        } else {
            self.run = None;
        }
        if let Some((start, ground)) = self.candidate {
            let climb = (CLIMB_PA * PRESSURE_COUNTS_PER_PASCAL) as i32;
            if ground != 0 && sample.pressure != 0 && ground - sample.pressure >= climb {
                self.launched = Some(start);
                self.candidate = None;
                return Some(start);
            }
            if sample.frame.wrapping_sub(start) > self.climb_within {
                // a hand, not a launch; a 3 g that goes on starts a run of its own, from the height it holds now, so
                // every second of it needs its own climb (a 3.6 s whirl never had one)
                self.candidate = None;
                self.run = None;
            }
        }
        None
    }
}

/// Whether a flight launched at `launched` is complete at `frame`, `rested` frames into its rest: [`LANDED_S`] at
/// rest, or [`FLIGHT_S`] since the launch.
pub fn complete(launched: u32, frame: u32, rested: u32, period_us: u32) -> bool {
    rested >= frames(LANDED_S, period_us) || frame.wrapping_sub(launched) >= frames(FLIGHT_S, period_us)
}

/// At rest, as the landing needs it: |a| within this of 1 g ...
const REST_G: f32 = 0.1;

/// ... every gyro axis under this, dps (TMS-7 rocked at up to 30 dps on the ground) ...
const REST_DPS: f32 = 50.0;

/// ... and the pressure within this band since the rest began, Pa (~2 m; a descent breaks it).
const REST_BAND_PA: f32 = 24.0;

/// The landing's rest: from which frame the logger has been at rest (see the module notes).
#[derive(Default)]
pub struct Rest {
    /// The frame the current rest began, and the pressure band it has held (lowest, highest).
    since: Option<(u32, i32, i32)>,
}

impl Rest {
    /// Not at rest yet.
    pub fn new() -> Rest {
        Rest::default()
    }

    /// The frame the current rest began, if at rest.
    pub fn since(&self) -> Option<u32> {
        self.since.map(|(frame, _, _)| frame)
    }

    /// One frame.
    pub fn observe(&mut self, sample: &Sample) {
        let [x, y, z] = [sample.imu[0], sample.imu[1], sample.imu[2]].map(i64::from);
        let low = ((1.0 - REST_G) * COUNTS_PER_G) as i64;
        let high = ((1.0 + REST_G) * COUNTS_PER_G) as i64;
        let magnitude = x * x + y * y + z * z;
        let spin = (REST_DPS * COUNTS_PER_DPS) as i32;
        let quiet = sample.imu[0] != ACCEL_DUMMY
            && (low * low..=high * high).contains(&magnitude)
            && sample.imu[3..].iter().all(|&rate| i32::from(rate).abs() < spin);
        if !quiet {
            self.since = None;
            return;
        }
        let pressure = sample.pressure;
        let band = (REST_BAND_PA * PRESSURE_COUNTS_PER_PASCAL) as i32;
        self.since = match self.since {
            Some((frame, lowest, highest)) if pressure == 0 => Some((frame, lowest, highest)),
            Some((frame, lowest, highest)) => {
                let (lowest, highest) = (lowest.min(pressure), highest.max(pressure));
                if highest - lowest > band {
                    Some((sample.frame, pressure, pressure)) // still descending: the rest begins again here
                } else {
                    Some((frame, lowest, highest))
                }
            }
            None => Some((sample.frame, pressure, pressure)),
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PERIOD_US;

    /// A frame at rest: 1 g on z, the gyro quiet, a pad's pressure.
    fn rest(frame: u32) -> Sample {
        Sample {
            frame,
            imu: [3, -2, 2048, 1, -1, 0],
            pressure: 6_500_000,
            temperature: 1_900_000,
        }
    }

    #[test]
    fn stillness_comes_after_five_quiet_seconds_and_keeps_a_heartbeat() {
        let mut activity = Activity::new(PERIOD_US);
        let quiet = frames(QUIET_S, PERIOD_US);
        let mut kept = 0;
        for frame in 1..=quiet + 2 * frames(1.0, PERIOD_US) {
            if activity.observe(&rest(frame)) != Keep::Skip {
                kept += 1;
            }
        }
        assert!(activity.still());
        // everything until still, then one a second (about two more)
        assert!((quiet as usize..=quiet as usize + 3).contains(&kept), "{kept}");
    }

    #[test]
    fn a_motion_after_stillness_brings_its_preroll() {
        let mut activity = Activity::new(PERIOD_US);
        let mut frame = 0;
        while !activity.still() || frame < frames(QUIET_S, PERIOD_US) + 400 {
            frame += 1;
            activity.observe(&rest(frame));
        }
        // a 0.2 g step: kept, after the frames skipped before it
        let mut step = rest(frame + 1);
        step.imu[0] += 410;
        assert_eq!(activity.observe(&step), Keep::AfterPreroll);
        let mut drained = Vec::new();
        activity.drain_preroll(|sample| drained.push(sample.frame));
        assert_eq!(drained.len(), PREROLL_FRAMES);
        assert_eq!(*drained.last().unwrap(), frame, "the ring ends at the frame before");
        // the next frames are kept as they come: no second pre-roll
        assert_eq!(activity.observe(&rest(frame + 2)), Keep::Frame);
        assert!(!activity.still());
    }

    #[test]
    fn rest_noise_rotation_and_lift_are_told_apart() {
        let mut activity = Activity::new(PERIOD_US);
        // noise of 40 counts (0.02 g) every frame never moves it
        for frame in 1..=frames(6.0, PERIOD_US) {
            let mut sample = rest(frame);
            sample.imu[0] += if frame % 2 == 0 { 40 } else { -40 };
            sample.imu[3] = if frame % 2 == 0 { 30 } else { -30 };
            activity.observe(&sample);
        }
        assert!(activity.still(), "noise is still");
        // a 6 dps spin moves it
        let mut spin = rest(frames(6.0, PERIOD_US) + 1);
        spin.imu[5] = 100;
        assert_ne!(activity.observe(&spin), Keep::Skip);
        assert_eq!(activity.quiet(spin.frame), 0);
        // a 3 m lift moves it too, after quiet came back
        let mut activity = Activity::new(PERIOD_US);
        let last = frames(7.0, PERIOD_US);
        for frame in 1..=last {
            activity.observe(&rest(frame));
        }
        let mut lift = rest(last + 1);
        lift.pressure -= 36 * 64;
        assert_ne!(activity.observe(&lift), Keep::Skip);
        // negative: a pressure of 0 (no reading yet) is no lift
        let mut activity = Activity::new(PERIOD_US);
        for frame in 1..=last {
            activity.observe(&rest(frame));
        }
        let mut blank = rest(last + 1);
        blank.pressure = 0;
        assert_eq!(activity.observe(&blank), Keep::Skip);
    }

    /// `seconds` of a 4 g boost from `start`, the pressure falling by `climb_pa` over it.
    fn boost(launch: &mut Launch, start: u32, seconds: f32, climb_pa: f32) -> Option<u32> {
        let count = frames(seconds, PERIOD_US);
        let mut confirmed = None;
        for index in 0..count {
            let mut sample = rest(start + index);
            sample.imu[2] = 8192;
            sample.pressure -= (climb_pa * 64.0 * index as f32 / count as f32) as i32;
            if let Some(frame) = launch.observe(&sample) {
                confirmed = Some(frame);
            }
        }
        confirmed
    }

    #[test]
    fn a_boost_with_its_climb_is_a_launch_where_the_3g_began() {
        let mut launch = Launch::new(PERIOD_US);
        launch.observe(&rest(1));
        assert_eq!(boost(&mut launch, 2, 1.0, 400.0), Some(2));
        assert_eq!(launch.launched(), Some(2));
        // once only
        assert_eq!(boost(&mut launch, 2000, 1.0, 400.0), None);
    }

    #[test]
    fn a_shake_or_a_knock_is_no_launch() {
        // 3 g held 0.5 s with no climb (a hard shake), then 6 s at rest: the candidate expires
        let mut launch = Launch::new(PERIOD_US);
        assert_eq!(boost(&mut launch, 1, 0.5, 0.0), None);
        for frame in 1000..1000 + frames(6.0, PERIOD_US) {
            launch.observe(&rest(frame));
        }
        assert_eq!(launch.launched(), None);
        // a climb that comes after the candidate expired is no launch either
        let mut late = rest(1000 + frames(6.0, PERIOD_US));
        late.pressure -= 300 * 64;
        assert_eq!(launch.observe(&late), None);
        // a 0.2 s knock with a climb never becomes a candidate
        let mut knock = Launch::new(PERIOD_US);
        assert_eq!(boost(&mut knock, 1, 0.2, 400.0), None);
    }

    #[test]
    fn a_climb_too_small_or_too_late_is_no_launch() {
        // 4 m within the second: short of 5 m
        let mut launch = Launch::new(PERIOD_US);
        assert_eq!(boost(&mut launch, 1, 1.0, 48.0), None);
        // 7 m, but 5 m reached only 1.07 s after the 3 g began: too late
        let mut slow = Launch::new(PERIOD_US);
        assert_eq!(boost(&mut slow, 1, 1.5, 84.0), None);
        // positive: 5 m reached 0.8 s in
        let mut quick = Launch::new(PERIOD_US);
        assert_eq!(boost(&mut quick, 1, 1.0, 75.0), Some(1));
    }

    #[test]
    fn rocking_on_the_ground_is_rest_and_a_chute_descent_is_not() {
        // on the ground, the chute tugging it: 30 dps swings, 0.05 g, the pressure steady
        let mut ground = Rest::new();
        for frame in 1..=frames(3.0, PERIOD_US) {
            let mut sample = rest(frame);
            let swing = ((frame % 400) as i32 - 200) * 491 / 200; // +-30 dps
            sample.imu[4] = swing as i16;
            sample.imu[2] += ((frame % 7) as i16 - 3) * 30;
            ground.observe(&sample);
        }
        assert_eq!(ground.since(), Some(1));
        // under the chute: swinging past 50 dps, or a steady descent of 6 m/s breaking the band
        let mut swinging = Rest::new();
        for frame in 1..=frames(3.0, PERIOD_US) {
            let mut sample = rest(frame);
            sample.imu[3] = if frame % 200 < 100 { 1200 } else { -1200 }; // +-73 dps
            swinging.observe(&sample);
        }
        assert!(swinging.since().is_none_or(|since| since > frames(2.9, PERIOD_US)));
        let mut descending = Rest::new();
        for frame in 1..=frames(3.0, PERIOD_US) {
            let mut sample = rest(frame);
            sample.pressure += (frame as f32 * 72.0 * 64.0 * PERIOD_US as f32 / 1e6) as i32; // 6 m/s down
            descending.observe(&sample);
        }
        let since = descending.since().unwrap();
        assert!(since > frames(2.0, PERIOD_US), "the band keeps restarting it: {since}");
        // a 3 g knock breaks it
        let mut knocked = Rest::new();
        knocked.observe(&rest(1));
        let mut knock = rest(2);
        knock.imu[0] = 6000;
        knocked.observe(&knock);
        assert_eq!(knocked.since(), None);
    }

    #[test]
    fn the_flight_completes_after_ten_still_seconds_or_three_minutes() {
        let calm = frames(10.0, PERIOD_US);
        assert!(!complete(100, 100 + calm, calm - 1, PERIOD_US));
        assert!(complete(100, 100 + calm, calm, PERIOD_US));
        assert!(complete(100, 100 + frames(180.0, PERIOD_US), 0, PERIOD_US));
        assert!(!complete(100, 100 + frames(179.0, PERIOD_US), 0, PERIOD_US));
    }
}
