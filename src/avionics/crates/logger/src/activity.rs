//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What is going on (doc/specs/logger.md "Skipping similar records"), from every frame the FIFO delivers. The old
//! logger's rules (src/logger/main.py), moved from 50 Hz frame counts to time:
//!
//! - [`Activity`]: **moving** while the accel moved by more than 0.05 g against the frame 20 ms before, any gyro
//!   axis is over 5 dps, or the pressure is ~2 m off its mark from a second ago; **still** after 5 s of none of
//!   that. While still one frame a second is kept (the heartbeat), and the frames skipped are held in a 128-frame
//!   ring, so the frame that moves first comes after the 160 ms before it.
//! - [`Launch`]: |a| over 3 g held 0.3 s, confirmed by a 20 m climb within 5 s of where that 3 g began: a hard hand
//!   shake holds 3 g too, and no hand climbs 20 m.
//! - The flight is complete 60 s still after the launch, or 10 min after it ([`complete`]).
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

/// ... confirmed by this climb, Pa below where the 3 g began (~20 m) ...
const CLIMB_PA: f32 = 240.0;

/// ... within this long of the candidate, seconds.
const CLIMB_WITHIN_S: f32 = 5.0;

/// After a launch, this long still is a landing, seconds: a chute descent never reads still.
const LANDED_S: f32 = 60.0;

/// And this long after a launch the flight is over whatever the wind does, seconds.
const FLIGHT_S: f32 = 600.0;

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
    candidate: Option<(u32, u32, i32)>,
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
                self.candidate = Some((start, sample.frame, ground));
            }
        } else {
            self.run = None;
        }
        if let Some((start, at, ground)) = self.candidate {
            let climb = (CLIMB_PA * PRESSURE_COUNTS_PER_PASCAL) as i32;
            if ground != 0 && sample.pressure != 0 && ground - sample.pressure >= climb {
                self.launched = Some(start);
                self.candidate = None;
                return Some(start);
            }
            if sample.frame.wrapping_sub(at) > self.climb_within {
                self.candidate = None; // a knock, not a launch
            }
        }
        None
    }
}

/// Whether a flight launched at `launched` is complete at `frame`, `quiet` frames still: [`LANDED_S`] still, or
/// [`FLIGHT_S`] since the launch.
pub fn complete(launched: u32, frame: u32, quiet: u32, period_us: u32) -> bool {
    quiet >= frames(LANDED_S, period_us) || frame.wrapping_sub(launched) >= frames(FLIGHT_S, period_us)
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
    fn the_flight_completes_after_a_minute_still_or_ten_minutes() {
        let minute = frames(60.0, PERIOD_US);
        assert!(!complete(100, 100 + minute, minute - 1, PERIOD_US));
        assert!(complete(100, 100 + minute, minute, PERIOD_US));
        assert!(complete(100, 100 + frames(600.0, PERIOD_US), 0, PERIOD_US));
        assert!(!complete(100, 100 + frames(599.0, PERIOD_US), 0, PERIOD_US));
    }
}
