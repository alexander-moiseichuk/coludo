//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The GNSS field log (doc/specs/proper.md "UART (GNSS)", the sky view): the field page's rows, one a second while it
//! is shown, on proper's own flash, for a test under open sky with nobody watching the screen; read back over USB
//! (`log read`). A raw `log` data partition (partitions.csv) holding plain `;` text: no filesystem to corrupt when the
//! cell dies mid-write (the last line is then cut, nothing else), and a used part that ends at the first erased byte
//! (0xFF never appears in the text). Each session opens with a `#` line and the header.
//!
//! The sectors ahead are erased just before they are written; the UART's interrupt runs from IRAM
//! (sdkconfig.defaults), so an erase's paused cache does not drop the module's bytes.

use esp_idf_svc::sys;

/// The partition's label.
const LABEL: &std::ffi::CStr = c"log";

/// The flash's erase unit, bytes.
const SECTOR: u32 = 4096;

/// What a fresh log starts with: a log whose first bytes differ is erased at open (the region held something else).
const MAGIC: &str = "# proper field log\n";

/// The log on flash: the partition, where its text ends, and how far ahead of that the sectors are erased.
pub struct FieldLog {
    /// The partition.
    partition: *const sys::esp_partition_t,
    /// Its size, bytes.
    size: u32,
    /// The first unwritten byte.
    end: u32,
    /// Erased up to here (a sector boundary at or past `end`).
    erased: u32,
}

// SAFETY: the partition table entry is static for the program's life; the log is used behind a mutex.
unsafe impl Send for FieldLog {}

/// The result of an IDF call as a Result.
fn checked(code: sys::esp_err_t, what: &str) -> Result<(), String> {
    if code == sys::ESP_OK {
        Ok(())
    } else {
        Err(format!(
            "{what}: {}",
            sys::EspError::from(code).map_or("?".into(), |error| error.to_string())
        ))
    }
}

impl FieldLog {
    /// The log partition found, its used part measured; a partition that does not start with [`MAGIC`] is erased
    /// whole first (once: the region held an older app image, whose bytes would read as text), ~10 s at that boot.
    ///
    /// Errors: no `log` partition (an old partition table: reflash with proper's flash.sh), or the flash refused.
    pub fn open() -> Result<FieldLog, String> {
        // SAFETY: a lookup in the static partition table.
        let partition = unsafe {
            sys::esp_partition_find_first(
                sys::esp_partition_type_t_ESP_PARTITION_TYPE_DATA,
                sys::esp_partition_subtype_t_ESP_PARTITION_SUBTYPE_ANY,
                LABEL.as_ptr(),
            )
        };
        if partition.is_null() {
            return Err("no log partition: flash proper with its partitions.csv".into());
        }
        // SAFETY: a valid entry of the static table.
        let size = unsafe { (*partition).size };
        let mut log = FieldLog {
            partition,
            size,
            end: 0,
            erased: 0,
        };
        let mut head = [0u8; MAGIC.len()];
        log.read(0, &mut head)?;
        if head != MAGIC.as_bytes() {
            // SAFETY: the whole partition, a multiple of the sector.
            checked(
                unsafe { sys::esp_partition_erase_range(partition, 0, size as usize) },
                "the log's first erase",
            )?;
            log.erased = size;
            log.append(MAGIC)?;
        } else {
            log.end = log.measure()?;
            log.erased = log.end.div_ceil(SECTOR) * SECTOR;
        }
        Ok(log)
    }

    /// The used part's length: the last sector holding text found by halving (written sectors come first), then its
    /// first erased byte.
    fn measure(&self) -> Result<u32, String> {
        let sectors = self.size / SECTOR;
        let written = |sector: u32| -> Result<bool, String> {
            let mut first = [0u8; 1];
            self.read(sector * SECTOR, &mut first)?;
            Ok(first[0] != 0xFF)
        };
        let (mut low, mut high) = (0, sectors);
        while low < high {
            let middle = (low + high) / 2;
            if written(middle)? {
                low = middle + 1;
            } else {
                high = middle;
            }
        }
        // `low` sectors hold text; the last of them ends at its first erased byte
        if low == 0 {
            return Ok(0);
        }
        let start = (low - 1) * SECTOR;
        let mut sector = vec![0u8; SECTOR as usize];
        self.read(start, &mut sector)?;
        let used = sector.iter().position(|byte| *byte == 0xFF).unwrap_or(sector.len());
        Ok(start + used as u32)
    }

    /// `buffer.len()` bytes from `offset`.
    ///
    /// Errors: the flash refused.
    fn read(&self, offset: u32, buffer: &mut [u8]) -> Result<(), String> {
        // SAFETY: a valid entry; the range is inside the partition (callers keep it there) and `buffer` is writable.
        checked(
            unsafe {
                sys::esp_partition_read(
                    self.partition,
                    offset as usize,
                    buffer.as_mut_ptr().cast(),
                    buffer.len(),
                )
            },
            "the log's read",
        )
    }

    /// The used bytes, and the capacity.
    pub fn used(&self) -> (u32, u32) {
        (self.end, self.size)
    }

    /// `text` appended, the sectors it reaches erased first.
    ///
    /// Errors: the log is full (nothing written), or the flash refused.
    pub fn append(&mut self, text: &str) -> Result<(), String> {
        let length = text.len() as u32;
        if self.end + length > self.size {
            return Err("the log is full: log clear".into());
        }
        while self.erased < self.end + length {
            // SAFETY: a sector inside the partition.
            checked(
                unsafe { sys::esp_partition_erase_range(self.partition, self.erased as usize, SECTOR as usize) },
                "the log's erase",
            )?;
            self.erased += SECTOR;
        }
        // SAFETY: the range is inside the partition and erased; `text` is valid for the call.
        checked(
            unsafe { sys::esp_partition_write(self.partition, self.end as usize, text.as_ptr().cast(), text.len()) },
            "the log's write",
        )?;
        self.end += length;
        Ok(())
    }

    /// The log's text from `offset`, at most `most` bytes, ending at a line's end (a line longer than `most` whole);
    /// empty at the end.
    ///
    /// Errors: the flash refused.
    pub fn text(&self, offset: u32, most: u32) -> Result<String, String> {
        let from = offset.min(self.end);
        let mut bytes = vec![0u8; (self.end - from).min(most) as usize];
        self.read(from, &mut bytes)?;
        if from + (bytes.len() as u32) < self.end
            && let Some(last) = bytes.iter().rposition(|byte| *byte == b'\n')
        {
            bytes.truncate(last + 1);
        }
        Ok(String::from_utf8_lossy(&bytes).into_owned())
    }

    /// Everything erased (the used sectors only), the magic line written again.
    ///
    /// Errors: the flash refused.
    pub fn clear(&mut self) -> Result<(), String> {
        let used = self.end.max(1).div_ceil(SECTOR) * SECTOR;
        // SAFETY: a range of whole sectors inside the partition.
        checked(
            unsafe { sys::esp_partition_erase_range(self.partition, 0, used.min(self.size) as usize) },
            "the log's erase",
        )?;
        (self.end, self.erased) = (0, used.min(self.size));
        self.append(MAGIC)
    }
}

/// The log as the threads share it: None when it could not open (proper runs on without it).
pub type Shared = std::sync::Arc<std::sync::Mutex<Option<FieldLog>>>;

/// The log, locked; a panic elsewhere left it as it was.
pub fn locked(log: &Shared) -> std::sync::MutexGuard<'_, Option<FieldLog>> {
    log.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// `log read`'s parameters.
const READ: &[gcl::Parameter] = &[
    gcl::Parameter {
        name: "from",
        kind: gcl::Kind::Integer {
            low: 0,
            high: 4_000_000,
        },
        default: Some("0"),
        about: "the byte to start at (the last answer's next=)",
    },
    gcl::Parameter {
        name: "bytes",
        kind: gcl::Kind::Integer { low: 256, high: 65_536 },
        default: Some("16384"),
        about: "at most this many, whole lines",
    },
];

/// A log command: open, from anywhere.
fn command(
    words: &'static str,
    about: &'static str,
    parameters: &'static [gcl::Parameter],
    run: gcl::Run,
) -> gcl::Command {
    gcl::Command {
        owner: "log",
        words,
        about,
        gate: gcl::Gate::Open,
        reach: gcl::Reach::Everywhere,
        parameters,
        bare_words: &[],
        run,
    }
}

/// Registers `log`, `log read` and `log clear`.
pub fn register(log: &Shared) {
    let shared = log.clone();
    let status = command(
        "log",
        "the GNSS field log: bytes used of its capacity",
        &[],
        Box::new(move |_| match locked(&shared).as_ref() {
            Some(log) => {
                let (used, size) = log.used();
                cc_protocol::build(
                    "ok",
                    &["log"],
                    &[("used", &used.to_string()), ("capacity", &size.to_string())],
                )
            }
            None => cc_protocol::build("err", &["refused", "no log on this proper"], &[]),
        }),
    );
    let shared = log.clone();
    let read = command(
        "log read",
        "the log's lines from from=, at most bytes=, each as log;<line>; next= is where the next read starts",
        READ,
        Box::new(move |arguments: &gcl::Arguments| {
            let (from, most) = (arguments.integer("from") as u32, arguments.integer("bytes") as u32);
            let text = match locked(&shared).as_ref().map(|log| log.text(from, most)) {
                Some(Ok(text)) => text,
                Some(Err(why)) => return cc_protocol::build("err", &["refused", &why], &[]),
                None => return cc_protocol::build("err", &["refused", "no log on this proper"], &[]),
            };
            for line in text.lines() {
                crate::console::say(&format!("log;{line}"));
            }
            let next = from + text.len() as u32;
            cc_protocol::build(
                "ok",
                &["log", "read"],
                &[("next", &next.to_string()), ("bytes", &text.len().to_string())],
            )
        }),
    );
    let shared = log.clone();
    let clear = command(
        "log clear",
        "erase the log (its used sectors)",
        &[],
        Box::new(move |_| match locked(&shared).as_mut().map(FieldLog::clear) {
            Some(Ok(())) => cc_protocol::build("ok", &["log", "clear"], &[]),
            Some(Err(why)) => cc_protocol::build("err", &["refused", &why], &[]),
            None => cc_protocol::build("err", &["refused", "no log on this proper"], &[]),
        }),
    );
    gcl::register(vec![status, read, clear]);
}
