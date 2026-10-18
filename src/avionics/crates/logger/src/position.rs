//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The position since the launch (doc/specs/logger.md "The beacon and its page"), on board, as src/logger/flight.py
//! measures it on the host:
//!
//! - **On the pad** (still) the gravity vector and the gyro bias are averaged, and the pressure and temperature
//!   are the ground's.
//! - **From the first moving frame** a strapdown runs: the gyro attitude levelled on the pad's gravity, the bias
//!   removed, the accelerometer integrated in that frame (trapezoids, as flight.py's `_strapdown`). A motion that
//!   comes back to still without a launch is dropped.
//! - **It stops at the ejection**: the first shock over 3 g at least 1 s after burnout (the specific force along the
//!   pad's up axis turning negative), or the gyro at its +-2000 dps rail, past which the attitude is lost. TMS-7's
//!   2026-10-03 flight: flight.py put the ejection at 8.50 s, 463 m up, 166 m downrange.
//! - **The barometer** gives the apogee and the descent; the drift under the chute is the wind's, which no IMU sees.
//!
//! The horizontal axes are the logger's own +x and +y as they lay on the pad, projected onto the level: a direction a
//! searcher can use when the logger's +x is marked on the airframe (there is no compass yet). The C6 has no FPU: f32
//! in software costs a few microseconds a frame, ~3 % of the core at 800 Hz, and only from the first moving frame.

use crate::activity::frames;
use crate::{COUNTS_PER_DPS, COUNTS_PER_G, GRAVITY, PRESSURE_COUNTS_PER_PASCAL, Sample, altitude, celsius};

/// The pad's averages follow this time constant, seconds.
const PAD_TAU_S: f32 = 2.0;

/// The ejection: a shock over this, g ...
const EJECTION_G: f32 = 3.0;

/// ... at least this long after burnout, seconds (flight.py's).
const EJECTION_AFTER_S: f32 = 1.0;

/// Burnout is looked for only this long after the motion began, seconds: the first frames of a boost can read the
/// pad's slack.
const BURNOUT_AFTER_S: f32 = 0.1;

/// The gyro's rail, counts: +-2000 dps is 32768, and the strapdown stops within a count of it.
const GYRO_RAIL: i16 = 32_700;

/// A strapdown that met no ejection stops this long after the motion began, seconds (no chute, or a missed charge).
const TRACK_LIMIT_S: f32 = 60.0;

/// The barometric height's smoothing, seconds.
const HEIGHT_TAU_S: f32 = 0.25;

/// Why the strapdown stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The ejection's shock.
    Ejection,
    /// The gyro at its rail: the attitude is lost.
    GyroRail,
    /// [`TRACK_LIMIT_S`] passed with neither.
    Limit,
    /// The logger came to rest after the launch with the strapdown still running (no ejection seen).
    Rest,
}

/// Where the strapdown left the logger, metres from the pad: x and y along the logger's pad +x and +y projected onto
/// the level (the reference axis is +y when +x stood within 20 degrees of vertical), z up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Seconds after the motion began.
    pub seconds: f32,
    /// Metres along the pad's horizontal reference axis.
    pub forward: f32,
    /// Metres along the horizontal axis 90 degrees left of it (seen from above).
    pub left: f32,
    /// Metres up.
    pub up: f32,
    /// m/s up at that moment.
    pub climbing: f32,
    /// Why it stopped.
    pub stop: Stop,
    /// Whether the reference axis is the logger's +y (its +x stood too near vertical on the pad).
    pub y_axis: bool,
}

impl Point {
    /// The horizontal distance from the pad, metres.
    pub fn distance(&self) -> f32 {
        self.forward.hypot(self.left)
    }
}

/// What the page shows of a flight.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Summary {
    /// Seconds since the motion began (the launch's clock), now.
    pub now_s: f32,
    /// Where the strapdown stopped.
    pub point: Option<Point>,
    /// The barometric apogee: metres above the pad, and when (s).
    pub apogee: Option<(f32, f32)>,
    /// When the logger came to rest (s): the start of the stillness that completed the flight.
    pub rest_s: Option<f32>,
    /// The barometric height now, metres above the pad.
    pub height: Option<f32>,
}

/// The bytes of a [`Summary`] kept across a reset (the firmware's NVS): a version, the flags, the stop, ten f32.
pub const SUMMARY_BYTES: usize = 3 + 10 * 4;

/// The version of [`Summary::to_bytes`].
const SUMMARY_VERSION: u8 = 1;

impl Summary {
    /// The summary as bytes, kept across a reset so the beacon's page outlives one.
    pub fn to_bytes(&self) -> [u8; SUMMARY_BYTES] {
        let mut bytes = [0u8; SUMMARY_BYTES];
        bytes[0] = SUMMARY_VERSION;
        let point = self.point;
        let flags = u8::from(point.is_some())
            | u8::from(self.apogee.is_some()) << 1
            | u8::from(self.rest_s.is_some()) << 2
            | u8::from(self.height.is_some()) << 3
            | u8::from(point.is_some_and(|point| point.y_axis)) << 4;
        bytes[1] = flags;
        bytes[2] = match point.map(|point| point.stop) {
            Some(Stop::GyroRail) => 1,
            Some(Stop::Limit) => 2,
            Some(Stop::Rest) => 3,
            _ => 0,
        };
        let values = [
            self.now_s,
            point.map_or(0.0, |point| point.seconds),
            point.map_or(0.0, |point| point.forward),
            point.map_or(0.0, |point| point.left),
            point.map_or(0.0, |point| point.up),
            point.map_or(0.0, |point| point.climbing),
            self.apogee.map_or(0.0, |(height, _)| height),
            self.apogee.map_or(0.0, |(_, at)| at),
            self.rest_s.unwrap_or(0.0),
            self.height.unwrap_or(0.0),
        ];
        for (index, value) in values.iter().enumerate() {
            bytes[3 + 4 * index..7 + 4 * index].copy_from_slice(&value.to_le_bytes());
        }
        bytes
    }

    /// A summary [`Summary::to_bytes`] wrote; None for bytes of another size or version.
    pub fn from_bytes(bytes: &[u8]) -> Option<Summary> {
        if bytes.len() != SUMMARY_BYTES || bytes[0] != SUMMARY_VERSION {
            return None;
        }
        let flags = bytes[1];
        let value = |index: usize| f32::from_le_bytes(bytes[3 + 4 * index..7 + 4 * index].try_into().unwrap_or([0; 4]));
        let point = (flags & 1 != 0).then(|| Point {
            seconds: value(1),
            forward: value(2),
            left: value(3),
            up: value(4),
            climbing: value(5),
            stop: match bytes[2] {
                1 => Stop::GyroRail,
                2 => Stop::Limit,
                3 => Stop::Rest,
                _ => Stop::Ejection,
            },
            y_axis: flags & 1 << 4 != 0,
        });
        Some(Summary {
            now_s: value(0),
            point,
            apogee: (flags & 1 << 1 != 0).then(|| (value(6), value(7))),
            rest_s: (flags & 1 << 2 != 0).then(|| value(8)),
            height: (flags & 1 << 3 != 0).then(|| value(9)),
        })
    }
}

/// The strapdown's state.
#[derive(Clone, Copy, Debug)]
struct Track {
    /// The frame it started at.
    start: u32,
    /// The last frame integrated.
    last: u32,
    /// The attitude, body to world (w, x, y, z).
    attitude: [f32; 4],
    /// m/s, world.
    velocity: [f32; 3],
    /// m, world.
    position: [f32; 3],
    /// The last rate, rad/s, bias removed.
    rate: [f32; 3],
    /// The last acceleration, world, m/s^2 (gravity removed).
    acceleration: [f32; 3],
    /// The pad's up, in the body frame (unit).
    up: [f32; 3],
    /// The gyro's bias, dps.
    bias: [f32; 3],
    /// The horizontal reference axis, world (unit), and whether it is the body's +y.
    reference: ([f32; 3], bool),
    /// Burnout's frame, once seen.
    burnout: Option<u32>,
}

/// The pad's averages, the strapdown, and the barometer's story.
pub struct Estimator {
    /// The frame period, us.
    period_us: u32,
    /// The frame period, s.
    period_s: f32,
    /// The pad's mean accel, g (body).
    pad_accel: [f32; 3],
    /// The pad's mean gyro, dps.
    pad_gyro: [f32; 3],
    /// How much of a time constant the pad's means have seen (they start as the first frame).
    pad_weight: f32,
    /// The pad's pressure (Pa) and temperature (C), frozen when the motion began.
    ground: Option<(f32, f32)>,
    /// The last frame seen.
    last_frame: Option<u32>,
    /// The strapdown, while it runs.
    track: Option<Track>,
    /// The motion's first frame (the launch's clock), kept from the launch on.
    origin: Option<u32>,
    /// Where the strapdown stopped.
    point: Option<Point>,
    /// The smoothed barometric height, m.
    height: Option<f32>,
    /// The highest smoothed height after the launch, and its frame.
    apogee: Option<(f32, u32)>,
    /// The frame the logger came to rest after the flight.
    rest: Option<u32>,
    /// The latest frame.
    now: u32,
}

impl Estimator {
    /// Nothing seen yet, at `period_us` a frame.
    pub fn new(period_us: u32) -> Estimator {
        Estimator {
            period_us,
            period_s: period_us as f32 * 1e-6,
            pad_accel: [0.0; 3],
            pad_gyro: [0.0; 3],
            pad_weight: 0.0,
            ground: None,
            last_frame: None,
            track: None,
            origin: None,
            point: None,
            height: None,
            apogee: None,
            rest: None,
            now: 0,
        }
    }

    /// One frame: `moving` when something moved in the last second (crate::pipeline), `launched` once the launch is
    /// confirmed.
    pub fn observe(&mut self, sample: &Sample, moving: bool, launched: bool) {
        let gap = self.last_frame.map_or(1, |last| sample.frame.wrapping_sub(last).max(1));
        self.last_frame = Some(sample.frame);
        self.now = sample.frame;
        let accel = [0, 1, 2].map(|axis| f32::from(sample.imu[axis]) / COUNTS_PER_G);
        let gyro = [3, 4, 5].map(|axis| f32::from(sample.imu[axis]) / COUNTS_PER_DPS);
        if self.track.is_none() {
            if self.point.is_none() {
                // the first motion starts it, before a launch or after one marked on a still bench: the position is
                // "since the active data began", and the pad's means stay fresh until then
                if moving && self.pad_weight > 0.0 {
                    self.start(sample.frame, sample);
                } else {
                    self.pad(&accel, &gyro, sample, gap);
                }
            }
        } else if !launched && !moving {
            // a motion that came back to rest without a launch: the pad again
            self.track = None;
            self.origin = None;
            self.pad(&accel, &gyro, sample, gap);
        } else {
            let dt = gap as f32 * self.period_s;
            if let Some(track) = self.track.as_mut() {
                integrate(track, &accel, &gyro, dt);
            }
            if let Some(stop) = self.stopping(sample, &accel) {
                self.finish(stop);
            }
        }
        self.barometer(sample, gap, launched);
    }

    /// The pad's means moved toward this frame.
    fn pad(&mut self, accel: &[f32; 3], gyro: &[f32; 3], sample: &Sample, gap: u32) {
        let weight = (gap as f32 * self.period_s / PAD_TAU_S).min(1.0);
        let share = if self.pad_weight == 0.0 { 1.0 } else { weight };
        for axis in 0..3 {
            self.pad_accel[axis] += (accel[axis] - self.pad_accel[axis]) * share;
            self.pad_gyro[axis] += (gyro[axis] - self.pad_gyro[axis]) * share;
        }
        self.pad_weight = (self.pad_weight + weight).min(1.0);
        if sample.pressure != 0 {
            let pascal = sample.pressure as f32 / PRESSURE_COUNTS_PER_PASCAL;
            let degrees = celsius(sample.temperature);
            self.ground = Some(match self.ground {
                Some((pressure, temperature)) => (
                    pressure + (pascal - pressure) * share,
                    temperature + (degrees - temperature) * share,
                ),
                None => (pascal, degrees),
            });
        }
    }

    /// The strapdown started at `frame`, levelled on the pad's gravity.
    fn start(&mut self, frame: u32, sample: &Sample) {
        let size = norm(&self.pad_accel);
        if size < 0.5 {
            return; // no gravity to level on (a pad never seen still): wait
        }
        let up = self.pad_accel.map(|component| component / size);
        let attitude = levelling(&up);
        // the horizontal reference: the body's +x on the level, or +y when +x stood near vertical
        let x = rotate(&attitude, &[1.0, 0.0, 0.0]);
        let (axis, y_axis) = if x[0].hypot(x[1]) > 0.34 {
            (x, false)
        } else {
            (rotate(&attitude, &[0.0, 1.0, 0.0]), true)
        };
        let level = axis[0].hypot(axis[1]);
        let reference = ([axis[0] / level, axis[1] / level, 0.0], y_axis);
        let accel = [0, 1, 2].map(|index| f32::from(sample.imu[index]) / COUNTS_PER_G);
        let rate = [3, 4, 5]
            .map(|index| (f32::from(sample.imu[index]) / COUNTS_PER_DPS - self.pad_gyro[index - 3]).to_radians());
        let mut track = Track {
            start: frame,
            last: frame,
            attitude,
            velocity: [0.0; 3],
            position: [0.0; 3],
            rate,
            acceleration: [0.0; 3],
            up,
            bias: self.pad_gyro,
            reference,
            burnout: None,
        };
        track.acceleration = world(&track.attitude, &accel);
        self.origin = Some(frame);
        self.track = Some(track);
    }

    /// Why the strapdown stops at this frame, if it does.
    fn stopping(&mut self, sample: &Sample, accel: &[f32; 3]) -> Option<Stop> {
        let period_us = self.period_us;
        let track = self.track.as_mut()?;
        track.last = sample.frame;
        let elapsed = sample.frame.wrapping_sub(track.start);
        if sample.imu[3..].iter().any(|&rate| rate.saturating_abs() >= GYRO_RAIL) {
            return Some(Stop::GyroRail);
        }
        let axial = accel[0] * track.up[0] + accel[1] * track.up[1] + accel[2] * track.up[2];
        if track.burnout.is_none() && elapsed >= frames(BURNOUT_AFTER_S, period_us) && axial < 0.0 {
            track.burnout = Some(sample.frame);
        }
        if let Some(burnout) = track.burnout
            && sample.frame.wrapping_sub(burnout) >= frames(EJECTION_AFTER_S, period_us)
            && norm(accel) > EJECTION_G
        {
            return Some(Stop::Ejection);
        }
        (elapsed >= frames(TRACK_LIMIT_S, period_us)).then_some(Stop::Limit)
    }

    /// The strapdown stopped for `stop`: its point kept.
    fn finish(&mut self, stop: Stop) {
        let Some(track) = self.track.take() else {
            return;
        };
        let ((axis, y_axis), position) = (track.reference, track.position);
        let left = [-axis[1], axis[0]];
        self.point = Some(Point {
            seconds: track.last.wrapping_sub(track.start) as f32 * self.period_s,
            forward: position[0] * axis[0] + position[1] * axis[1],
            left: position[0] * left[0] + position[1] * left[1],
            up: position[2],
            climbing: track.velocity[2],
            stop,
            y_axis,
        });
    }

    /// The barometer's part: the smoothed height, the apogee after the launch.
    fn barometer(&mut self, sample: &Sample, gap: u32, launched: bool) {
        let (Some((ground, ground_celsius)), true) = (self.ground, sample.pressure != 0) else {
            return;
        };
        let height = altitude(
            sample.pressure as f32 / PRESSURE_COUNTS_PER_PASCAL,
            ground,
            celsius(sample.temperature),
            ground_celsius,
        );
        let share = (gap as f32 * self.period_s / HEIGHT_TAU_S).min(1.0);
        let smoothed = self.height.map_or(height, |last| last + (height - last) * share);
        self.height = Some(smoothed);
        if launched && self.apogee.is_none_or(|(top, _)| smoothed > top) {
            self.apogee = Some((smoothed, sample.frame));
        }
    }

    /// The flight came to rest at `frame` (its last motion): the rest kept once, the strapdown stopped there if it
    /// still ran (a bench flight, or a flight with no ejection seen), so it cannot drift on the ground.
    pub fn rested(&mut self, frame: u32) {
        self.rest.get_or_insert(frame);
        if self.track.is_some() {
            self.finish(Stop::Rest);
        }
    }

    /// The motion's first frame, once a launch keeps it.
    pub fn origin(&self) -> Option<u32> {
        self.origin
    }

    /// What the page shows.
    pub fn summary(&self) -> Summary {
        // never before the origin: a rest taken from a frame before the motion began reads as the origin itself
        let since = |frame: u32| -> f32 {
            self.origin
                .map_or(0.0, |origin| frame.saturating_sub(origin) as f32 * self.period_s)
        };
        Summary {
            now_s: since(self.now),
            point: self.point,
            apogee: self.apogee.map(|(height, frame)| (height, since(frame))),
            rest_s: self.rest.map(since),
            height: self.height,
        }
    }
}

/// One frame of the strapdown (flight.py `_strapdown`): the mean of the two rates turns the attitude, the mean of the
/// two accelerations moves the velocity, the mean of the two velocities the position.
fn integrate(track: &mut Track, accel: &[f32; 3], gyro: &[f32; 3], dt: f32) {
    let rate = [0, 1, 2].map(|axis| (gyro[axis] - track.bias[axis]).to_radians());
    let turn = [0, 1, 2].map(|axis| (track.rate[axis] + rate[axis]) / 2.0);
    let size = norm(&turn);
    let angle = size * dt;
    if angle > 0.0 {
        let (sine, cosine) = (angle / 2.0).sin_cos();
        let step = [
            cosine,
            turn[0] / size * sine,
            turn[1] / size * sine,
            turn[2] / size * sine,
        ];
        track.attitude = normalised(&multiply(&track.attitude, &step));
    }
    let acceleration = world(&track.attitude, accel);
    let velocity =
        [0, 1, 2].map(|axis| track.velocity[axis] + (track.acceleration[axis] + acceleration[axis]) / 2.0 * dt);
    for axis in 0..3 {
        track.position[axis] += (track.velocity[axis] + velocity[axis]) / 2.0 * dt;
    }
    track.velocity = velocity;
    track.acceleration = acceleration;
    track.rate = rate;
}

/// The specific force `accel` (g, body) as the world acceleration, m/s^2, gravity removed.
fn world(attitude: &[f32; 4], accel: &[f32; 3]) -> [f32; 3] {
    let force = rotate(attitude, accel);
    [force[0] * GRAVITY, force[1] * GRAVITY, force[2] * GRAVITY - GRAVITY]
}

/// The quaternion turning the body's measured `up` onto world z (flight.py `_levelling`): the shortest rotation, so
/// the heading is the body's own.
fn levelling(up: &[f32; 3]) -> [f32; 4] {
    let axis = [up[1], -up[0], 0.0];
    let size = norm(&axis);
    if size < 1e-6 {
        return if up[2] > 0.0 {
            [1.0, 0.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0, 0.0]
        };
    }
    let half = up[2].clamp(-1.0, 1.0).acos() / 2.0;
    let (sine, cosine) = half.sin_cos();
    [cosine, axis[0] / size * sine, axis[1] / size * sine, 0.0]
}

/// The Hamilton product.
fn multiply(a: &[f32; 4], b: &[f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// `vector` (body) in the world frame.
fn rotate(attitude: &[f32; 4], vector: &[f32; 3]) -> [f32; 3] {
    let [w, x, y, z] = *attitude;
    // v + 2 r x (r x v + w v), r the vector part
    let cross = |a: [f32; 3], b: [f32; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let r = [x, y, z];
    let inner = cross(r, *vector);
    let inner = [
        inner[0] + w * vector[0],
        inner[1] + w * vector[1],
        inner[2] + w * vector[2],
    ];
    let outer = cross(r, inner);
    [
        vector[0] + 2.0 * outer[0],
        vector[1] + 2.0 * outer[1],
        vector[2] + 2.0 * outer[2],
    ]
}

/// A quaternion scaled back to unit length.
fn normalised(quaternion: &[f32; 4]) -> [f32; 4] {
    let size = quaternion.iter().map(|part| part * part).sum::<f32>().sqrt();
    quaternion.map(|part| part / size)
}

/// A vector's length.
fn norm(vector: &[f32; 3]) -> f32 {
    (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PERIOD_US;

    /// A frame of `accel` (g) and `gyro` (dps), at a pressure.
    fn frame(frame: u32, accel: [f32; 3], gyro: [f32; 3], pascal: f32) -> Sample {
        let mut imu = [0i16; 6];
        for axis in 0..3 {
            imu[axis] = (accel[axis] * COUNTS_PER_G).round() as i16;
            imu[axis + 3] = (gyro[axis] * COUNTS_PER_DPS).round() as i16;
        }
        Sample {
            frame,
            imu,
            pressure: (pascal * PRESSURE_COUNTS_PER_PASCAL) as i32,
            temperature: 20 * 65536,
        }
    }

    #[test]
    fn a_vertical_boost_rises_as_the_kinematics_say() {
        let mut estimator = Estimator::new(PERIOD_US);
        let pad = frames(3.0, PERIOD_US);
        for index in 1..=pad {
            estimator.observe(
                &frame(index, [0.0, 0.0, 1.0], [0.2, -0.1, 0.0], 101_325.0),
                false,
                false,
            );
        }
        // 2 s at 3 g specific force (2 g net up): 0.5 * 2g * 4 = 39.2 m, 39.2 m/s
        let boost = frames(2.0, PERIOD_US);
        for index in 1..=boost {
            estimator.observe(
                &frame(pad + index, [0.0, 0.0, 3.0], [0.2, -0.1, 0.0], 101_325.0),
                true,
                index > 400,
            );
        }
        let track = estimator.track.unwrap();
        assert!((track.position[2] - 39.2).abs() < 0.3, "{:?}", track.position);
        assert!((track.velocity[2] - 39.2).abs() < 0.2, "{:?}", track.velocity);
        assert!(
            track.position[0].hypot(track.position[1]) < 0.05,
            "the bias came off: {:?}",
            track.position
        );
    }

    #[test]
    fn a_tilted_flight_goes_along_the_pad_axis_and_stops_at_the_ejection() {
        let mut estimator = Estimator::new(PERIOD_US);
        // the logger lies with +z up; the thrust leans 10 degrees toward its +x
        let pad = frames(3.0, PERIOD_US);
        for index in 1..=pad {
            estimator.observe(&frame(index, [0.0, 0.0, 1.0], [0.0; 3], 101_325.0), false, false);
        }
        let lean = 10f32.to_radians();
        let mut index = pad;
        for _ in 0..frames(1.0, PERIOD_US) {
            index += 1;
            estimator.observe(
                &frame(index, [3.0 * lean.sin(), 0.0, 3.0 * lean.cos()], [0.0; 3], 101_325.0),
                true,
                true,
            );
        }
        // coast: the drag reads as a small negative axial force -> burnout; then an ejection kick
        for _ in 0..frames(1.5, PERIOD_US) {
            index += 1;
            estimator.observe(&frame(index, [-0.02, 0.0, -0.1], [0.0; 3], 101_000.0), true, true);
        }
        assert!(estimator.track.is_some());
        index += 1;
        estimator.observe(&frame(index, [0.0, 4.0, 0.0], [0.0; 3], 101_000.0), true, true);
        let point = estimator.summary().point.expect("stopped at the ejection");
        assert_eq!(point.stop, Stop::Ejection);
        assert!(!point.y_axis);
        assert!(
            point.forward > 5.0 && point.left.abs() < 0.05 * point.forward,
            "{point:?}"
        );
        assert!(point.up > 10.0, "{point:?}");
        assert!((point.distance() - point.forward.abs()).abs() < 0.5);
    }

    #[test]
    fn a_motion_without_a_launch_is_dropped_and_a_rail_stops_the_track() {
        let mut estimator = Estimator::new(PERIOD_US);
        for index in 1..=frames(3.0, PERIOD_US) {
            estimator.observe(&frame(index, [0.0, 0.0, 1.0], [0.0; 3], 101_325.0), false, false);
        }
        let mut index = frames(3.0, PERIOD_US);
        for _ in 0..100 {
            index += 1;
            estimator.observe(&frame(index, [0.5, 0.0, 1.0], [0.0; 3], 101_325.0), true, false);
        }
        assert!(estimator.track.is_some());
        index += 1;
        estimator.observe(&frame(index, [0.0, 0.0, 1.0], [0.0; 3], 101_325.0), false, false);
        assert!(estimator.track.is_none() && estimator.origin().is_none(), "dropped");
        // a launch, then the gyro at its rail
        index += 1;
        estimator.observe(&frame(index, [0.0, 0.0, 3.0], [0.0; 3], 101_325.0), true, true);
        index += 1;
        estimator.observe(
            &frame(index, [0.0, 0.0, 3.0], [1999.9, 0.0, 0.0], 101_325.0),
            true,
            true,
        );
        assert_eq!(estimator.summary().point.map(|point| point.stop), Some(Stop::GyroRail));
    }

    #[test]
    fn a_summary_survives_a_reset_as_bytes() {
        let summary = Summary {
            now_s: 300.5,
            point: Some(Point {
                seconds: 8.5,
                forward: -104.9,
                left: 129.3,
                up: 463.6,
                climbing: 4.6,
                stop: Stop::GyroRail,
                y_axis: true,
            }),
            apogee: Some((479.3, 9.66)),
            rest_s: Some(77.9),
            height: None,
        };
        assert_eq!(Summary::from_bytes(&summary.to_bytes()), Some(summary));
        assert_eq!(
            Summary::from_bytes(&Summary::default().to_bytes()),
            Some(Summary::default())
        );
        // negative: another size or version
        assert_eq!(Summary::from_bytes(&summary.to_bytes()[1..]), None);
        let mut newer = summary.to_bytes();
        newer[0] = 2;
        assert_eq!(Summary::from_bytes(&newer), None);
    }

    #[test]
    fn the_barometer_gives_the_apogee_and_the_rest() {
        let mut estimator = Estimator::new(PERIOD_US);
        for index in 1..=frames(3.0, PERIOD_US) {
            estimator.observe(&frame(index, [0.0, 0.0, 1.0], [0.0; 3], 101_325.0), false, false);
        }
        let start = frames(3.0, PERIOD_US);
        // up ~100 m (1200 Pa) and back
        let flight = frames(20.0, PERIOD_US);
        for index in 1..=flight {
            let shape = (index as f32 / flight as f32 * std::f32::consts::PI).sin();
            estimator.observe(
                &frame(start + index, [0.0, 0.0, 1.2], [0.0; 3], 101_325.0 - 1200.0 * shape),
                true,
                true,
            );
        }
        estimator.rested(start + flight);
        let summary = estimator.summary();
        let (apogee, at) = summary.apogee.unwrap();
        assert!((apogee - 100.0).abs() < 3.0, "{apogee}");
        assert!((at - 10.0).abs() < 0.5, "{at}");
        assert!((summary.rest_s.unwrap() - 20.0).abs() < 0.01);
        // the track never met an ejection: stopped at the rest
        assert_eq!(summary.point.map(|point| point.stop), Some(Stop::Rest));
    }
}
