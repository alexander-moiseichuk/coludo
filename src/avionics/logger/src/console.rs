//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The logger's USB console (doc/specs/logger.md "Lifecycle"; src/logger/pull.py is the host's end). One command a
//! line; a reply is a run of lines ending in `<command> :: ...`, or `err <command>: <why>`. Its own thread, below
//! the sampling loop: the console never holds the logger for longer than one sector read.
//!
//! **Every reply starts with an empty line.** The USB Serial/JTAG has no driver here, so output nobody reads is
//! dropped, except the last 64 bytes the FIFO holds, which leave in front of the next write (the flight recorder's
//! console.rs found it); the empty line ends such a fragment.
//!
//! - `status`: the state, the counts, the store;
//! - `list`: one `boot <boot> <sectors> sectors, <protected> protected` line per boot;
//! - `export [<boot> [<segment>]]`: a boot's sectors (the newest boot's when none is named) as text segments
//!   (crates/logger `export`), or one segment again;
//! - `clean confirm`: the whole partition erased and the flights forgotten, only while stopped (after a read-out);
//! - `stop`, `start`: stop recording; record again (a restart);
//! - `beacon on|off`;
//! - `position`: the flight's summary;
//! - `launch`, `land`: the flight path on the bench (a launch protected as a real one, the flight completed).

use std::io::Read as _;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use logger::codec::Event;
use logger::export::{segment, text};
use logger::pipeline::{Logger, Phase};

use crate::partition::Partition;
use crate::settings::Settings;

/// How often the console looks for typed bytes.
const POLL: Duration = Duration::from_millis(50);

/// The console thread's stack.
const STACK: usize = 12 << 10;

/// The console thread's priority: below the sampling loop and the indicators.
const PRIORITY: u8 = 3;

/// No request.
pub const NONE: u8 = 0;
/// The beacon on.
pub const BEACON_ON: u8 = 1;
/// The beacon off.
pub const BEACON_OFF: u8 = 2;
/// Record again: a restart with the beacon flag cleared.
pub const RESTART: u8 = 3;

/// What the console asks of the sampling loop, which owns the radio and the restart.
pub static REQUEST: AtomicU8 = AtomicU8::new(NONE);

/// The logger as the sampling loop shares it.
pub type Shared = Arc<Mutex<Logger<Partition>>>;

/// Prints `text` in one `fwrite` on newlib's stdout FILE, under its lock, as the logger prints its lines (the
/// flight recorder's `say!`): a reply never lands between the pieces of a log line.
fn say(text: &str) {
    // SAFETY: this task's newlib reentrancy structure and its stdout FILE live as long as the task; `text` is a live
    // buffer of `text.len()` bytes.
    unsafe {
        let stdout = (*esp_idf_svc::sys::__getreent())._stdout;
        esp_idf_svc::sys::fwrite(text.as_ptr().cast(), 1, text.len() as _, stdout);
        esp_idf_svc::sys::fflush(stdout);
    }
}

/// One line printed.
macro_rules! line {
    ($($argument:tt)*) => {{
        let mut text = format!($($argument)*);
        text.push('\n');
        say(&text);
    }};
}

/// Starts the console thread over `shared` and `settings`.
///
/// Errors: the thread would not spawn.
pub fn spawn(shared: Shared, settings: Arc<Mutex<Settings>>, boot: u32) -> anyhow::Result<()> {
    ThreadSpawnConfiguration {
        name: Some(c"console"),
        priority: PRIORITY,
        ..Default::default()
    }
    .set()?;
    let spawned = std::thread::Builder::new().stack_size(STACK).spawn(move || {
        let mut held = Vec::new();
        let mut chunk = [0u8; 64];
        loop {
            match std::io::stdin().read(&mut chunk) {
                Ok(count) if count > 0 => held.extend_from_slice(&chunk[..count]),
                _ => std::thread::sleep(POLL),
            }
            while let Some(end) = held.iter().position(|&byte| byte == b'\n') {
                let line: Vec<u8> = held.drain(..=end).collect();
                run(&String::from_utf8_lossy(&line), &shared, &settings, boot);
            }
        }
    });
    ThreadSpawnConfiguration::default().set()?;
    spawned?;
    Ok(())
}

/// The logger, locked.
fn lock(shared: &Shared) -> std::sync::MutexGuard<'_, Logger<Partition>> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

/// One command line.
fn run(line: &str, shared: &Shared, settings: &Arc<Mutex<Settings>>, boot: u32) {
    let words: Vec<&str> = line.split_whitespace().collect();
    let Some((&command, arguments)) = words.split_first() else {
        return;
    };
    say("\n");
    match (command, arguments) {
        ("status", []) => status(shared, boot),
        ("list", []) => list(shared),
        ("export", []) => export(shared, None, None),
        ("export", [chosen]) => match chosen.parse() {
            Ok(chosen) => export(shared, Some(chosen), None),
            Err(_) => line!("err export: <boot> is a number"),
        },
        ("export", [chosen, number]) => match (chosen.parse(), number.parse()) {
            (Ok(chosen), Ok(number)) => export(shared, Some(chosen), Some(number)),
            _ => line!("err export: <boot> and <segment> are numbers"),
        },
        ("clean", ["confirm"]) => clean(shared, settings),
        ("stop", []) => {
            lock(shared).stop(Event::Console);
            line!("stop :: {:?}", lock(shared).phase());
        }
        ("start", []) => {
            REQUEST.store(RESTART, Ordering::Release);
            line!("start :: restarting to record");
        }
        ("beacon", ["on"]) => {
            REQUEST.store(BEACON_ON, Ordering::Release);
            line!("beacon :: on");
        }
        ("beacon", ["off"]) => {
            REQUEST.store(BEACON_OFF, Ordering::Release);
            line!("beacon :: off");
        }
        ("position", []) => line!("position :: {:?}", lock(shared).summary()),
        ("launch", []) => {
            lock(shared).force_launch();
            line!("launch :: {:?}", lock(shared).phase());
        }
        ("land", []) => {
            lock(shared).force_complete();
            line!("land :: {:?}", lock(shared).phase());
        }
        _ => line!(
            "err {command}: the commands are `status`, `list`, `export [<boot> [<segment>]]`, `clean confirm`, `stop`, \
             `start`, `beacon on|off`, `position`, `launch` and `land`"
        ),
    }
}

/// The console's `status`.
fn status(shared: &Shared, boot: u32) {
    let logger = lock(shared);
    let counts = logger.counts();
    let store = logger.store();
    line!(
        "status :: boot {boot}, {:?}, {}, launched {:?}, frames {} kept {} chunks {} sectors {} erases {} store errors {} \
         dropped {}; flash {} sectors, {} erased, {} protected, {} flights; sensors: overflows {} bus errors {}; beacon {}",
        logger.phase(),
        if logger.still() { "still" } else { "moving" },
        logger.launched(),
        counts.frames,
        counts.kept,
        counts.chunks,
        counts.sectors,
        counts.erases,
        counts.store_errors,
        counts.dropped,
        store.slots().len(),
        store.erased(),
        store.protected(),
        store.flights().len(),
        crate::OVERFLOWS.load(Ordering::Relaxed),
        crate::BUS_ERRORS.load(Ordering::Relaxed),
        if crate::led::BEACON.load(Ordering::Relaxed) {
            "on the air"
        } else {
            "off"
        },
    );
}

/// The console's `list`.
fn list(shared: &Shared) {
    let logger = lock(shared);
    let store = logger.store();
    let boots = store.boots();
    for &listed in &boots {
        let sectors = store.sectors_of(listed);
        let protected = sectors.iter().filter(|(_, written)| written.protected).count();
        line!("boot {listed} {} sectors, {protected} protected", sectors.len());
    }
    line!("list :: {} boots", boots.len());
}

/// The console's `export`: `chosen`'s sectors (the newest boot's when None), or only its segment `number`.
fn export(shared: &Shared, chosen: Option<u32>, number: Option<u32>) {
    let slots = {
        let logger = lock(shared);
        let store = logger.store();
        let Some(chosen) = chosen.or_else(|| store.boots().last().copied()) else {
            line!("err export: no boot recorded");
            return;
        };
        store.sectors_of(chosen)
    };
    let (mut segments, mut records) = (0u32, 0usize);
    for (index, (slot, _)) in slots.iter().enumerate() {
        let index = index as u32;
        if number.is_some_and(|number| number != index) {
            continue;
        }
        // the sector copied under the lock, decoded and printed outside it
        let bytes = lock(shared).store().read(*slot);
        match bytes.ok().as_deref().and_then(segment) {
            Some(read) => {
                records += read.records.len();
                say(&text(&read, index));
                segments += 1;
            }
            None => line!("err export: segment {index} (slot {slot}) does not read"),
        }
    }
    line!("export :: {segments} segments, {records} records");
}

/// The console's `clean confirm`: refused while recording. The flights go first (NVS and the store), then every slot
/// one at a time, the logger released between them: the whole flash takes ~28 s, and the sampling loop must keep
/// feeding the task watchdog (5 s). Cut short (a reset), it leaves no flight behind, and a second clean finishes it.
fn clean(shared: &Shared, settings: &Arc<Mutex<Settings>>) {
    let count = {
        let mut logger = lock(shared);
        if !matches!(logger.phase(), Phase::Stopped(_)) {
            line!("err clean: still recording -- `stop` first (and read the flash out)");
            return;
        }
        logger.store_mut().forget_flights();
        logger.store().slots().len() as u32
    };
    settings.lock().unwrap_or_else(PoisonError::into_inner).clean();
    let (mut erased, mut failed) = (0u32, 0u32);
    for slot in 0..count {
        match lock(shared).store_mut().clean_slot(slot) {
            Ok(true) => erased += 1,
            Ok(false) => {}
            Err(_) => failed += 1,
        }
        if slot % 128 == 127 {
            line!("cleaning {} of {count}", slot + 1);
        }
    }
    line!(
        "clean :: {erased} sectors erased, {failed} failed, {} erased in all",
        lock(shared).store().erased()
    );
}
