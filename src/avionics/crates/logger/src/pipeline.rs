//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! [`Logger`]: every frame through the logger's rules into the store (doc/specs/logger.md). The firmware calls
//! [`Logger::sample`] for each frame the FIFO delivers, in order, and [`Logger::tick`] once a loop (10 ms):
//!
//! - crate::activity says whether a frame is kept (all of them while moving, one a second while still, the 160 ms
//!   pre-roll when a motion starts), whether the launch is confirmed, and when the flight is complete;
//! - crate::position follows the flight;
//! - kept frames are encoded (crate::codec) into a chunk, which goes to the store (crate::store) when it is full or
//!   [`FLUSH_MS`] after its first record; a sector that has no room for it is closed and the next opened, its
//!   keyframe the state the chunk's records run from;
//! - the tick erases ahead while the logger is still, up to [`RESERVE_SECTORS`] (~37 s of full-rate motion), so a
//!   flight's boost, coast and ejection run with no erase at all (a 4 KiB erase stalls the C6's one core; the BMI323's FIFO covers 182 ms of it);
//! - a launch protects the boot from [`PREROLL_PROTECT_S`] before its 3 g, and every sector after it;
//! - the logger stops on the flight complete, on BOOT, from the console, or when the next sector could only come
//!   from a flight ("flash full of flights"). Each stop is an event record, then the chunk is flushed.

use flash_ring::Flash;

use crate::Sample;
use crate::activity::{Activity, Keep, Launch, Rest, complete, frames};
use crate::codec::{Event, MAXIMUM_EVENT_BYTES, MAXIMUM_SAMPLE_BYTES, State, encode, encode_event};
use crate::position::{Estimator, Summary};
use crate::sector::{CHUNK_OVERHEAD, Header, MAXIMUM_PAYLOAD, encode_chunk};
use crate::store::{Erasure, Flight, Store, StoreError};

/// A chunk goes to the flash this long after its first record at the latest, ms: what a power cut can cost.
pub const FLUSH_MS: u32 = 500;

/// A launch protects its boot from this long before its 3 g began, seconds.
pub const PREROLL_PROTECT_S: f32 = 30.0;

/// The erased sectors kept ahead while still: ~37 s of full-rate motion (6.8 KB/s measured) with no erase, the boost,
/// the coast and the ejection; past them the logger erases as it goes (a 4 KiB erase ~45 ms, the FIFO 182 ms). The
/// operator, 2026-10-18: half the unprotected space held erased had cost the ring half its history (a bench round
/// overwritten). At most half the unprotected sectors on a small flash.
pub const RESERVE_SECTORS: usize = 64;

/// The erased sectors kept in motion, however low the reserve: a sector a little over a second at the full rate.
const MOTION_FREE_SECTORS: usize = 4;

/// The rest after a launch is a landing this long into it, seconds: the beacon comes up then (firmware), and the
/// strapdown stops at its start.
pub const BEACON_REST_S: f32 = 5.0;

/// Something moved within this long: the strapdown's "moving" (crate::position), seconds.
const MOVING_S: f32 = 1.0;

/// Where the logger is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Recording, before a launch: the flash a ring.
    Recording,
    /// Recording a flight: protected.
    Flight,
    /// Stopped, and why.
    Stopped(Event),
}

/// What the logger counted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Frames seen.
    pub frames: u64,
    /// Frames kept.
    pub kept: u64,
    /// Chunks written.
    pub chunks: u64,
    /// Sectors opened.
    pub sectors: u64,
    /// Sectors erased.
    pub erases: u64,
    /// Store calls that failed.
    pub store_errors: u32,
    /// Chunks dropped: the flash failed twice, or had no room left.
    pub dropped: u32,
}

/// The logger: the rules, the encoder and the store.
pub struct Logger<F: Flash> {
    /// The partition.
    store: Store<F>,
    /// This boot's number.
    boot: u32,
    /// The frame period, us.
    period_us: u32,
    /// The MCU clock at frame 0, ms.
    origin_ms: u32,
    /// Still or moving.
    activity: Activity,
    /// The launch detector.
    launch: Launch,
    /// The landing's rest.
    rest: Rest,
    /// The flight's position.
    estimator: Estimator,
    /// The encoder's state after the last record.
    state: State,
    /// The encoder's state where the chunk being gathered began: a new sector's keyframe.
    chunk_base: State,
    /// The chunk being gathered.
    payload: Vec<u8>,
    /// When its first record came, ms.
    payload_since: Option<u32>,
    /// This boot's sectors as (sequence, keyframe frame), oldest first.
    sectors: Vec<(u32, u32)>,
    /// Where the logger is.
    phase: Phase,
    /// The latest frame.
    frame: u32,
    /// The flights changed since [`Logger::take_flights`] was last asked: the firmware saves them to NVS.
    flights_changed: bool,
    /// The MCU clock at the last tick, ms.
    now_ms: u32,
    /// The counts.
    counts: Counts,
}

impl<F: Flash> Logger<F> {
    /// Boot `boot`'s logger over `store`, at `period_us` a frame, its frame 0 at `origin_ms` on the MCU clock;
    /// stopped at once when the store is full of flights.
    pub fn new(store: Store<F>, boot: u32, period_us: u32, origin_ms: u32) -> Logger<F> {
        let full = store.erased() == 0 && !store.erasable();
        Logger {
            store,
            boot,
            period_us,
            origin_ms,
            activity: Activity::new(period_us),
            launch: Launch::new(period_us),
            rest: Rest::new(),
            estimator: Estimator::new(period_us),
            state: State::default(),
            chunk_base: State::default(),
            payload: Vec::with_capacity(MAXIMUM_PAYLOAD),
            payload_since: None,
            sectors: Vec::new(),
            phase: if full {
                Phase::Stopped(Event::Full)
            } else {
                Phase::Recording
            },
            frame: 0,
            flights_changed: false,
            now_ms: origin_ms,
            counts: Counts::default(),
        }
    }

    /// The logger stopped for `why` from the start, writing nothing: a boot after a completed flight, which beacons
    /// and records nothing until BOOT.
    pub fn halted(mut self, why: Event) -> Logger<F> {
        self.phase = Phase::Stopped(why);
        self
    }

    /// Where the logger is.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// What it counted.
    pub fn counts(&self) -> Counts {
        self.counts
    }

    /// The store.
    pub fn store(&self) -> &Store<F> {
        &self.store
    }

    /// The store, to clean it (the console's `clean confirm`, only while stopped).
    pub fn store_mut(&mut self) -> &mut Store<F> {
        &mut self.store
    }

    /// Whether the logger is still now.
    pub fn still(&self) -> bool {
        self.activity.still()
    }

    /// The launch's frame (where its 3 g began).
    pub fn launched(&self) -> Option<u32> {
        self.launch.launched()
    }

    /// The flight as the page shows it.
    pub fn summary(&self) -> Summary {
        self.estimator.summary()
    }

    /// Whether the logger has come to rest after its launch: still, and something moved since the launch (the
    /// beacon's moment; a launch marked on a still bench lands only once it has moved and settled).
    pub fn landed(&self) -> bool {
        self.landing()
            .is_some_and(|since| self.frame.wrapping_sub(since) >= frames(BEACON_REST_S, self.period_us))
    }

    /// The frame the rest after the launch began: a rest that began after the launch (one held since before a
    /// launch marked on a still bench is none; the launch's motion has to break it first).
    fn landing(&self) -> Option<u32> {
        let launched = self.launch.launched()?;
        self.rest.since().filter(|&since| since > launched)
    }

    /// The motion's first frame: the clock of [`Logger::summary`] (the launch's, once there is one).
    pub fn origin(&self) -> Option<u32> {
        self.estimator.origin()
    }

    /// The latest frame.
    pub fn frame(&self) -> u32 {
        self.frame
    }

    /// The flights, when they changed since the last call: the firmware saves them to NVS.
    pub fn take_flights(&mut self) -> Option<Vec<Flight>> {
        std::mem::take(&mut self.flights_changed).then(|| self.store.flights().to_vec())
    }

    /// One frame, every frame the FIFO delivers, in order.
    pub fn sample(&mut self, sample: Sample) {
        if matches!(self.phase, Phase::Stopped(_)) {
            return;
        }
        self.frame = sample.frame;
        self.counts.frames += 1;
        let keep = self.activity.observe(&sample);
        let moving = self.activity.quiet(sample.frame) < frames(MOVING_S, self.period_us);
        if let Some(start) = self.launch.observe(&sample) {
            self.launched_at(start);
        }
        self.estimator
            .observe(&sample, moving, self.launch.launched().is_some());
        match keep {
            Keep::Skip => {}
            Keep::Frame => self.keep(&sample),
            Keep::AfterPreroll => {
                let mut preroll = Vec::new();
                self.activity.drain_preroll(|held| preroll.push(*held));
                for held in &preroll {
                    self.keep(held);
                }
                self.keep(&sample);
            }
        }
        self.rest.observe(&sample);
        if let Some(launched) = self.launch.launched() {
            // only a rest begun after the launch counts: a launch marked on a still bench (the console's) has to be
            // moved first (operator's bench test, 2026-10-18: it completed 47 s after the mark, before the shake)
            let landing = self.landing();
            let rested = landing.map_or(0, |since| sample.frame.wrapping_sub(since));
            if let Some(since) = landing
                && rested >= frames(BEACON_REST_S, self.period_us)
            {
                self.estimator.rested(since);
            }
            if complete(launched, sample.frame, rested, self.period_us) {
                self.stop(Event::Complete);
            }
        }
    }

    /// One loop's housekeeping at `now_ms`: the chunk flushed when it is due, one erase when one is wanted.
    pub fn tick(&mut self, now_ms: u32) {
        self.now_ms = now_ms;
        if matches!(self.phase, Phase::Stopped(_)) {
            return;
        }
        if self
            .payload_since
            .is_some_and(|since| now_ms.wrapping_sub(since) >= FLUSH_MS)
        {
            self.flush();
        }
        let unprotected = self.store.slots().len() - self.store.protected();
        let reserve = if self.activity.still() {
            RESERVE_SECTORS.min(unprotected / 2)
        } else {
            MOTION_FREE_SECTORS.min(unprotected / 2)
        };
        match self.store.erase_step(reserve) {
            Ok(Erasure::Erased(_)) => self.counts.erases += 1,
            Ok(Erasure::Idle | Erasure::Nothing) => {}
            Err(_) => self.counts.store_errors += 1,
        }
    }

    /// The launch, confirmed: the flight protected from [`PREROLL_PROTECT_S`] before `start`.
    fn launched_at(&mut self, start: u32) {
        self.phase = Phase::Flight;
        self.event(Event::Launch, start);
        // the last sector keyed at or before the target holds it; none yet this boot: all of the boot's
        let target = start.saturating_sub(frames(PREROLL_PROTECT_S, self.period_us));
        let first = self
            .sectors
            .iter()
            .rev()
            .find(|(_, frame)| *frame <= target)
            .or(self.sectors.first())
            .map_or(0, |(sequence, _)| *sequence);
        if self.store.protect(self.boot, first).is_err() {
            self.counts.store_errors += 1;
        }
        self.flights_changed = true;
    }

    /// The launch, from the console (a bench test of the flight path): as if confirmed at the latest frame.
    pub fn force_launch(&mut self) {
        if self.phase == Phase::Recording {
            // the detector told too: the flight complete (60 s still) and the apogee follow its launch
            self.launch.force(self.frame);
            self.launched_at(self.frame);
        }
    }

    /// The flight complete, from the console (a bench test): rested at the latest frame.
    pub fn force_complete(&mut self) {
        if !matches!(self.phase, Phase::Stopped(_)) {
            self.estimator.rested(self.frame);
            self.stop(Event::Complete);
        }
    }

    /// Stopped for `why` (an event record, then the chunk flushed and the sector closed); a second stop is nothing.
    pub fn stop(&mut self, why: Event) {
        if matches!(self.phase, Phase::Stopped(_)) {
            return;
        }
        self.event(why, self.frame);
        self.flush();
        self.store.close();
        self.phase = Phase::Stopped(why);
    }

    /// `sample` kept: encoded into the chunk, the chunk flushed first when the frame might not fit.
    fn keep(&mut self, sample: &Sample) {
        if self.payload.len() + MAXIMUM_SAMPLE_BYTES > MAXIMUM_PAYLOAD {
            self.flush();
        }
        encode(&mut self.state, sample, &mut self.payload);
        self.payload_since.get_or_insert(self.now_ms);
        self.counts.kept += 1;
    }

    /// `event` at `frame` encoded into the chunk.
    fn event(&mut self, event: Event, frame: u32) {
        if self.payload.len() + MAXIMUM_EVENT_BYTES > MAXIMUM_PAYLOAD {
            self.flush();
        }
        encode_event(event, frame, &mut self.payload);
        self.payload_since.get_or_insert(self.now_ms);
    }

    /// The chunk to the flash: into the open sector, or a new one when it does not fit. A flash that fails twice
    /// costs the chunk (counted); no room anywhere stops the logger (flash full of flights).
    fn flush(&mut self) {
        if self.payload.is_empty() {
            return;
        }
        let mut chunk = Vec::with_capacity(self.payload.len() + CHUNK_OVERHEAD);
        encode_chunk(&self.payload, &mut chunk);
        let mut written = false;
        for _attempt in 0..2 {
            if self.store.room() < chunk.len() && !self.open_sector() {
                break;
            }
            match self.store.append(&chunk) {
                Ok(()) => {
                    written = true;
                    break;
                }
                Err(_) => self.counts.store_errors += 1, // the store closed the sector: the next try opens one
            }
        }
        if written {
            self.counts.chunks += 1;
        } else {
            self.counts.dropped += 1;
            self.store.close(); // the next chunk's sector keys on the state after this one
        }
        self.chunk_base = self.state;
        self.payload.clear();
        self.payload_since = None;
    }

    /// A new sector open, keyed on the chunk's base, protected during a flight; false when there is nowhere to open
    /// one, which stops the logger (an erase of an unprotected sector is tried first).
    fn open_sector(&mut self) -> bool {
        loop {
            let mut header = Header {
                sequence: 0,
                boot: self.boot,
                period_us: self.period_us,
                origin_ms: self.origin_ms,
                opened_ms: self.now_ms,
                key: self.chunk_base,
            };
            match self.store.open(&mut header, self.phase == Phase::Flight) {
                Ok(sequence) => {
                    self.sectors.push((sequence, header.key.frame));
                    self.counts.sectors += 1;
                    return true;
                }
                Err(StoreError::Full) => match self.store.erase_step(usize::MAX) {
                    Ok(Erasure::Erased(_)) => self.counts.erases += 1,
                    _ => {
                        self.phase = Phase::Stopped(Event::Full);
                        return false;
                    }
                },
                Err(_) => {
                    self.counts.store_errors += 1;
                    if !self.store.erasable() && self.store.erased() == 0 {
                        self.phase = Phase::Stopped(Event::Full);
                        return false;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use flash_ring::MemoryFlash;

    use super::*;
    use crate::PERIOD_US;
    use crate::export::segment;
    use crate::sector::SECTOR_BYTES;

    /// A logger over a fresh flash of `sectors` sectors.
    fn logger(sectors: usize) -> Logger<MemoryFlash> {
        let store = Store::scan(MemoryFlash::new((sectors * SECTOR_BYTES) as u32), Vec::new()).unwrap();
        Logger::new(store, 1, PERIOD_US, 0)
    }

    /// A frame at rest, the gyro and accel with a little noise.
    fn rest(frame: u32) -> Sample {
        let noise = ((frame * 7919) % 11) as i16 - 5;
        Sample {
            frame,
            imu: [noise, -noise, 2048 + noise, noise, 0, -noise],
            pressure: 6_500_000,
            temperature: 1_900_000,
        }
    }

    /// Runs `count` frames from `first` through the logger, made by `make`, ticking every 8 frames (10 ms).
    fn run(logger: &mut Logger<MemoryFlash>, first: u32, count: u32, make: impl Fn(u32) -> Sample) {
        for frame in first..first + count {
            logger.sample(make(frame));
            if frame % 8 == 0 {
                logger.tick(frame * PERIOD_US / 1000);
            }
        }
    }

    /// Every record the store holds for boot 1, in order.
    fn records(logger: &Logger<MemoryFlash>) -> Vec<crate::export::Record> {
        let store = logger.store();
        store
            .sectors_of(1)
            .into_iter()
            .flat_map(|(slot, _)| segment(&store.read(slot).unwrap()).unwrap().records)
            .collect()
    }

    #[test]
    fn a_still_minute_costs_a_heartbeat_a_second() {
        let mut logger = logger(64);
        run(&mut logger, 1, frames(65.0, PERIOD_US), rest);
        logger.stop(Event::Console);
        let counts = logger.counts();
        // 5 s at the full rate, then ~1 a second
        let full = u64::from(frames(5.0, PERIOD_US));
        assert!(counts.kept >= full && counts.kept <= full + 62, "{counts:?}");
        assert_eq!(records(&logger).len() as u64, counts.kept);
        // the eraser kept half the sectors erased ahead
        assert!(logger.store().erased() >= 31, "{}", logger.store().erased());
        assert_eq!(logger.phase(), Phase::Stopped(Event::Console));
    }

    /// A flight's frames: `boost_s` at 4 g with the pressure falling 30 m, then `fly_s` of tumbling (the gyro
    /// turning, the pressure coming back), then rest.
    fn flight(frame: u32, start: u32, boost_s: f32, fly_s: f32) -> Sample {
        let mut sample = rest(frame);
        let boost_end = start + frames(boost_s, PERIOD_US);
        let fly_end = boost_end + frames(fly_s, PERIOD_US);
        if (start..boost_end).contains(&frame) {
            sample.imu[2] = 8192;
            let share = (frame - start) as f32 / (boost_end - start) as f32;
            sample.pressure -= (360.0 * 64.0 * share) as i32;
        } else if (boost_end..fly_end).contains(&frame) {
            sample.imu[3] = ((frame % 400) as i16 - 200) * 20;
            sample.imu[0] = ((frame % 97) as i16) * 30;
            sample.pressure -= 360 * 64 - ((frame - boost_end) as i32 * 360 * 64 / (fly_end - boost_end) as i32);
        }
        sample
    }

    #[test]
    fn a_flight_is_recorded_whole_protected_and_completed() {
        let mut logger = logger(256);
        let start = frames(40.0, PERIOD_US);
        let total = start + frames(1.0 + 20.0 + 70.0, PERIOD_US);
        run(&mut logger, 1, total, |frame| flight(frame, start, 1.0, 20.0));
        assert_eq!(logger.launched(), Some(start));
        assert_eq!(logger.phase(), Phase::Stopped(Event::Complete));
        let all = records(&logger);
        // the boost and the tumble whole: every frame from 160 ms before the boost to the rest is there
        let boost_ms = start * PERIOD_US / 1000;
        let window: Vec<u32> = all
            .iter()
            .map(|record| record.ms)
            .filter(|ms| (boost_ms..boost_ms + 21_000).contains(ms))
            .collect();
        assert!(window.len() as u32 >= frames(21.0, PERIOD_US) - 1, "{}", window.len());
        let preroll = all
            .iter()
            .filter(|record| (boost_ms - 160..boost_ms).contains(&record.ms))
            .count();
        assert!(preroll >= 120, "the pre-roll: {preroll}");
        // the flight's sectors are protected, from 30 s before the boost
        let store = logger.store();
        assert_eq!(store.flights().len(), 1);
        let protected = store.protected();
        assert!(
            protected >= 1
                && protected
                    == logger
                        .store()
                        .sectors_of(1)
                        .iter()
                        .filter(|(_, written)| written.protected)
                        .count()
        );
        // the page's story: the apogee near the 30 m the pressure said
        let summary = logger.summary();
        let (apogee, _) = summary.apogee.unwrap();
        assert!((apogee - 30.0).abs() < 3.0, "{apogee}");
        assert!(summary.rest_s.is_some());
        // and the events: the launch and the completion
        let events: Vec<Event> = store
            .sectors_of(1)
            .into_iter()
            .flat_map(|(slot, _)| segment(&store.read(slot).unwrap()).unwrap().events)
            .map(|(event, _)| event)
            .collect();
        assert_eq!(events, [Event::Launch, Event::Complete]);
        assert_eq!(logger.take_flights().map(|flights| flights.len()), Some(1));
        assert_eq!(logger.take_flights(), None, "once");
    }

    #[test]
    fn a_full_flash_of_flights_stops_the_logger() {
        // a tiny flash: two sectors, the first protected by a flight from an earlier boot
        let flash = MemoryFlash::new(2 * SECTOR_BYTES as u32);
        let mut earlier = Store::scan(&flash, Vec::new()).unwrap();
        let mut header = Header {
            boot: 0,
            period_us: PERIOD_US,
            ..Header::default()
        };
        earlier.open(&mut header, true).unwrap();
        let mut second = header;
        earlier.open(&mut second, true).unwrap();
        let image = flash.image();
        let store = Store::scan(MemoryFlash::from_image(image), Vec::new()).unwrap();
        let logger = Logger::new(store, 1, PERIOD_US, 0);
        assert_eq!(
            logger.phase(),
            Phase::Stopped(Event::Full),
            "at power-on it does not start"
        );
        // negative: with one unprotected sector the logger records, a ring of one sector (newest wins outside the
        // flights, as the old logger deleted its oldest unprotected log even when that was its last)
        let mut free = MemoryFlash::new(2 * SECTOR_BYTES as u32);
        {
            let mut store = Store::scan(&free, Vec::new()).unwrap();
            store.open(&mut header, true).unwrap();
            store.open(&mut second, false).unwrap();
        }
        free = MemoryFlash::from_image(free.image());
        let mut logger = Logger::new(Store::scan(free, Vec::new()).unwrap(), 1, PERIOD_US, 0);
        assert_eq!(logger.phase(), Phase::Recording);
        let moving = |frame: u32| {
            let mut sample = rest(frame);
            sample.imu[3] = ((frame % 50) as i16) * 40; // moving: every frame kept
            sample
        };
        run(&mut logger, 1, frames(4.0, PERIOD_US), moving);
        assert_eq!(logger.phase(), Phase::Recording);
        assert!(logger.counts().erases >= 2, "{:?}", logger.counts());
        // a launch makes that sector the flight's: the next one can only come from a flight, so it stops
        logger.force_launch();
        run(&mut logger, frames(4.0, PERIOD_US) + 1, frames(2.0, PERIOD_US), moving);
        assert_eq!(logger.phase(), Phase::Stopped(Event::Full));
        assert_eq!(logger.store().protected(), 2);
    }

    #[test]
    fn the_console_launch_and_landing_drive_the_flight_path() {
        let mut logger = logger(32);
        run(&mut logger, 1, frames(2.0, PERIOD_US), rest);
        logger.force_launch();
        assert_eq!(logger.phase(), Phase::Flight);
        assert_eq!(
            logger.launched(),
            Some(frames(2.0, PERIOD_US)),
            "the detector knows the launch"
        );
        run(&mut logger, frames(2.0, PERIOD_US) + 1, frames(1.0, PERIOD_US), rest);
        logger.force_complete();
        assert_eq!(logger.phase(), Phase::Stopped(Event::Complete));
        assert!(logger.store().protected() >= 1);
        // negative: a second stop changes nothing
        logger.stop(Event::Button);
        assert_eq!(logger.phase(), Phase::Stopped(Event::Complete));
    }

    #[test]
    fn a_launch_marked_on_a_still_bench_waits_for_its_motion() {
        // the operator's bench test of 2026-10-18 (boot 14): the launch marked while the logger lay still, the shake
        // only later; it completed 47 s after the mark, from the stillness before it, and the shake went unrecorded
        let mut logger = logger(64);
        let pad = frames(12.0, PERIOD_US);
        run(&mut logger, 1, pad, rest);
        logger.force_launch();
        let wait = frames(70.0, PERIOD_US);
        run(&mut logger, pad + 1, wait, rest);
        assert_eq!(
            logger.phase(),
            Phase::Flight,
            "70 s still after the mark, nothing moved: no landing yet"
        );
        assert!(!logger.landed(), "no beacon before the motion");
        let shake = frames(3.0, PERIOD_US);
        let start = pad + wait + 1;
        run(&mut logger, start, shake, |frame| {
            let mut sample = rest(frame);
            sample.imu[0] = ((frame % 40) as i16 - 20) * 300;
            sample.imu[4] = ((frame % 64) as i16 - 32) * 400;
            sample
        });
        run(&mut logger, start + shake, frames(4.0, PERIOD_US), rest);
        assert!(!logger.landed(), "4 s calm is not yet still");
        run(
            &mut logger,
            start + shake + frames(4.0, PERIOD_US),
            frames(2.0, PERIOD_US),
            rest,
        );
        assert!(logger.landed(), "still after the motion: the beacon's moment");
        assert_eq!(logger.phase(), Phase::Flight);
        run(
            &mut logger,
            start + shake + frames(6.0, PERIOD_US),
            frames(55.0, PERIOD_US),
            rest,
        );
        assert_eq!(
            logger.phase(),
            Phase::Stopped(Event::Complete),
            "10 s after the last motion"
        );
        // the clock is the shake's (the first motion after the mark), the rest its end, the strapdown stopped there
        let summary = logger.summary();
        let rest_s = summary.rest_s.unwrap();
        assert!((2.0..4.0).contains(&rest_s), "{summary:?}");
        assert_eq!(summary.point.map(|point| point.stop), Some(crate::position::Stop::Rest));
        assert!(summary.point.unwrap().seconds < rest_s + 6.0, "{summary:?}");
    }

    #[test]
    fn a_console_launch_completes_by_itself_after_ten_still_seconds() {
        // the bench flight: the launch from the console, a shake, then the logger lies still
        let mut logger = logger(64);
        let pad = frames(6.0, PERIOD_US);
        run(&mut logger, 1, pad, rest);
        logger.force_launch();
        let shake = frames(3.0, PERIOD_US);
        run(&mut logger, pad + 1, shake, |frame| {
            let mut sample = rest(frame);
            sample.imu[0] = ((frame % 40) as i16 - 20) * 300; // +-3 g back and forth
            sample.imu[4] = ((frame % 64) as i16 - 32) * 400;
            sample.pressure -= ((frame % 200) as i32) * 64;
            sample
        });
        assert_eq!(logger.phase(), Phase::Flight);
        run(&mut logger, pad + shake + 1, frames(9.0, PERIOD_US), rest);
        assert_eq!(logger.phase(), Phase::Flight, "9 s still is not yet a landing");
        run(
            &mut logger,
            pad + shake + frames(9.0, PERIOD_US) + 1,
            frames(2.0, PERIOD_US),
            rest,
        );
        assert_eq!(
            logger.phase(),
            Phase::Stopped(Event::Complete),
            "10 s still completes it"
        );
        let summary = logger.summary();
        assert!(summary.apogee.is_some() && summary.rest_s.is_some(), "{summary:?}");
    }
}
