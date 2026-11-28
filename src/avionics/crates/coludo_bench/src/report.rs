//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The result lines. Each is printed as it is taken, `coludo_bench;<group>;<name>;<value>;<unit>`, and kept: the run
//! closes with a dump of every kept line between `coludo_bench;begin;<lines>` and `coludo_bench;end;<lines>;<crc32>`
//! (zlib's CRC-32 over the dumped lines, each with its `\n`, as 8 hex digits), which the runner repeats, so
//! tools/coludo_bench.py gets the whole run however late it attached, and knows it got all of it.
//!
//! A `meta` line carries a fact in its value field and no unit (`coludo_bench;meta;chip;esp32p4;`): the platform,
//! its clock and memory, the build. A `note` line is progress or a case skipped and why: printed, never kept.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt::Write;

/// Every line's first field.
pub const TAG: &str = "coludo_bench";

/// `text` fit for one CSV field: a `;` or a line break becomes a space, the ends trimmed.
fn clean(text: &str) -> String {
    let cleaned: String = text
        .chars()
        .map(|character| match character {
            ';' | '\n' | '\r' => ' ',
            other => other,
        })
        .collect();
    cleaned.trim().into()
}

/// The lines of one run, and where they print.
pub struct Report<'s> {
    /// The kept lines, each without its newline.
    lines: Vec<String>,
    /// Prints one line (the runner's console), given without its newline.
    sink: &'s mut dyn FnMut(&str),
}

impl<'s> Report<'s> {
    /// An empty run printing through `sink`.
    pub fn new(sink: &'s mut dyn FnMut(&str)) -> Report<'s> {
        Report {
            lines: Vec::new(),
            sink,
        }
    }

    /// A measured `value` of `name` in `group`, in `unit`, with three decimals (a NaN prints as `NaN`: the collector
    /// counts it as no value).
    pub fn value(&mut self, group: &str, name: &str, value: f64, unit: &str) {
        let mut line = String::new();
        let _ = write!(line, "{TAG};{group};{name};{value:.3};{unit}");
        self.keep(line);
    }

    /// A fact about the platform or the build: `text` (a `;` or a line break in it becomes a space).
    pub fn meta(&mut self, name: &str, text: &str) {
        self.fact("meta", name, text, "");
    }

    /// One hardware probe of stage 1 (doc/benches/coludo "Two stages"): whether `name` holds on this board, and
    /// how it was found (`supported`, `trapped`, `wrong-result`, a size).
    pub fn probe(&mut self, name: &str, passed: bool, detail: &str) {
        self.fact("probe", name, if passed { "pass" } else { "fail" }, detail);
    }

    /// A text `value` of `name` in `group`, with its `detail` in the unit field (each cleaned as [`Report::meta`]).
    pub fn fact(&mut self, group: &str, name: &str, value: &str, detail: &str) {
        self.keep(format!("{TAG};{group};{name};{};{}", clean(value), clean(detail)));
    }

    /// A line printed and not kept: progress, or a case skipped and why.
    pub fn note(&mut self, text: &str) {
        (self.sink)(&format!("{TAG};note;{text}"));
    }

    /// Print and keep `line`.
    fn keep(&mut self, line: String) {
        (self.sink)(&line);
        self.lines.push(line);
    }

    /// Print every kept line again between the begin and end markers, the end carrying the count and the CRC.
    pub fn dump(&mut self) {
        let count = self.lines.len();
        (self.sink)(&format!("{TAG};begin;{count}"));
        let mut crc = 0;
        for line in &self.lines {
            (self.sink)(line);
            crc = recorder_wire::crc32(crc, line.as_bytes());
            crc = recorder_wire::crc32(crc, b"\n");
        }
        (self.sink)(&format!("{TAG};end;{count};{crc:08x}"));
    }

    /// The kept lines so far.
    pub fn lines(&self) -> &[String] {
        &self.lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_and_facts_print_and_the_dump_closes_with_their_count_and_crc() {
        let mut printed: Vec<String> = Vec::new();
        let mut sink = |line: &str| printed.push(line.to_string());
        let mut report = Report::new(&mut sink);
        report.value("cpu", "f32_add", 22.25, "ns");
        report.meta("chip", "esp32p4; rev\nv1.3");
        report.note("progress, never kept");
        assert_eq!(report.lines().len(), 2);
        report.dump();
        assert_eq!(printed[0], "coludo_bench;cpu;f32_add;22.250;ns");
        // NEGATIVE: a fact's ';' and line break would split the CSV row: both become spaces
        assert_eq!(printed[1], "coludo_bench;meta;chip;esp32p4  rev v1.3;");
        assert_eq!(printed[2], "coludo_bench;note;progress, never kept");
        assert_eq!(printed[3], "coludo_bench;begin;2");
        assert_eq!(&printed[4..6], &printed[0..2]);
        let text = format!("{}\n{}\n", printed[0], printed[1]);
        let crc = recorder_wire::crc32(0, text.as_bytes());
        assert_eq!(printed[6], format!("coludo_bench;end;2;{crc:08x}"));
    }

    #[test]
    fn a_probe_says_pass_or_fail_and_how() {
        let mut printed: Vec<String> = Vec::new();
        let mut sink = |line: &str| printed.push(line.to_string());
        let mut report = Report::new(&mut sink);
        report.probe("rv_zcb_c_zext_b", true, "supported");
        report.probe("rv_zba_sh1add", false, "trapped");
        report.fact("probe", "misa", "0x40101125", "acfimux");
        assert_eq!(
            report.lines(),
            [
                "coludo_bench;probe;rv_zcb_c_zext_b;pass;supported",
                "coludo_bench;probe;rv_zba_sh1add;fail;trapped",
                "coludo_bench;probe;misa;0x40101125;acfimux",
            ]
        );
    }

    #[test]
    fn a_nan_prints_as_nan() {
        let mut printed = String::new();
        let mut sink = |line: &str| printed.push_str(line);
        Report::new(&mut sink).value("memory", "psram_read_4m", f64::NAN, "MB/s");
        assert_eq!(printed, "coludo_bench;memory;psram_read_4m;NaN;MB/s");
    }
}
