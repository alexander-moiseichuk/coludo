//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's display: the SH1107 128 x 128 OLED at 0x3C on the instrument bus (doc/specs/proper.md "Hardware"), and
//! the frame drawn for it.
//!
//! [`Screen`] holds the frame in the panel's own layout -- 16 pages of 128 columns, one byte per column of 8 rows,
//! the least significant bit on top -- so a page goes out as it is. It is an embedded-graphics draw target, and its
//! text is the 5 x 8 font: 16 lines of 25 characters, as long as a checklist row needs (`2 GND  brown ok 1.8mA`).
//!
//! [`Sh1107`] sets the panel up and sends only the pages that changed since it last sent them: a whole frame is
//! 2 KB, about 50 ms at 400 kHz, while a top line's new milliamps is one page. Its set-up is the bring-up check's
//! (tools/proper_bringup.py), which drew upright on the first board.

use core::convert::Infallible;

use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::mono_font::ascii::FONT_5X8;
use embedded_graphics::pixelcolor::BinaryColor;
use embedded_graphics::prelude::*;
use embedded_graphics::text::{Baseline, Text};
use embedded_hal::i2c::I2c;

/// The panel's width, pixels.
pub const WIDTH: usize = 128;

/// The panel's height, pixels.
pub const HEIGHT: usize = 128;

/// The panel's pages: 8 rows each.
const PAGES: usize = HEIGHT / 8;

/// The text lines on the screen: one per page.
pub const LINES: usize = PAGES;

/// The characters a line holds: the font is 5 pixels wide.
pub const COLUMNS: usize = WIDTH / 5;

/// The SH1107's I2C address (the module's SA0 low).
pub const ADDRESS: u8 = 0x3C;

/// The control byte before commands.
const COMMANDS: u8 = 0x00;

/// The control byte before display data.
const DATA: u8 = 0x40;

/// The panel's set-up, one command (with its argument) per write, as the bring-up check sends it: display off, start
/// line 0, contrast 0x4F, page addressing, segment and COM scan normal, multiplex 128, offset 0, clock 0x51,
/// pre-charge 0x22, VCOM 0x35, the RAM shown, not inverted, display on.
const SETUP: &[&[u8]] = &[
    &[0xAE],
    &[0xDC, 0x00],
    &[0x81, 0x4F],
    &[0x20],
    &[0xA0],
    &[0xC0],
    &[0xA8, 0x7F],
    &[0xD3, 0x00],
    &[0xD5, 0x51],
    &[0xD9, 0x22],
    &[0xDB, 0x35],
    &[0xA4],
    &[0xA6],
    &[0xAF],
];

/// The frame being composed.
pub struct Screen {
    /// The pixels, in the panel's page layout.
    frame: [u8; WIDTH * PAGES],
}

impl Default for Screen {
    fn default() -> Screen {
        Screen::new()
    }
}

impl Screen {
    /// A dark frame.
    pub fn new() -> Screen {
        Screen {
            frame: [0; WIDTH * PAGES],
        }
    }

    /// Darkens the whole frame.
    pub fn clear(&mut self) {
        self.frame.fill(0);
    }

    /// Whether the pixel at `x`, `y` is lit (false off the panel).
    pub fn pixel(&self, x: usize, y: usize) -> bool {
        x < WIDTH && y < HEIGHT && self.frame[y / 8 * WIDTH + x] & (1 << (y % 8)) != 0
    }

    /// Writes `text` on line `line` (0 on top), cut to [`COLUMNS`] characters; the line is cleared first.
    pub fn line(&mut self, line: usize, text: &str) {
        self.draw_line(line, text, false);
    }

    /// Writes `text` on line `line` dark on a lit bar: the selected item.
    pub fn highlight(&mut self, line: usize, text: &str) {
        self.draw_line(line, text, true);
    }

    /// Draws `values` as bars, one column each from the left, over `lines` text lines from `top_line` (cleared first),
    /// scaled so the largest fills the height: the power page's trace.
    pub fn bars(&mut self, top_line: usize, lines: usize, values: &[i32]) {
        let largest = values.iter().copied().max().unwrap_or(0);
        self.bars_to(top_line, lines, values, largest);
    }

    /// Draws `values` as bars as [`Screen::bars`] does, `full` filling the height (a value past it is cut): the live
    /// view's pressure trace, whose scale is its span, not its largest bar.
    pub fn bars_to(&mut self, top_line: usize, lines: usize, values: &[i32], full: i32) {
        let lines = lines.min(LINES.saturating_sub(top_line));
        self.frame[top_line * WIDTH..(top_line + lines) * WIDTH].fill(0);
        let height = lines * 8;
        let bottom = (top_line + lines) * 8;
        let largest = i64::from(full.max(1));
        for (x, value) in values.iter().take(WIDTH).enumerate() {
            let bar = (i64::from((*value).clamp(0, full.max(1))) * height as i64 / largest) as usize;
            for y in bottom - bar..bottom {
                self.frame[y / 8 * WIDTH + x] |= 1 << (y % 8);
            }
        }
    }

    /// One page of the frame.
    fn page(&self, page: usize) -> &[u8] {
        &self.frame[page * WIDTH..(page + 1) * WIDTH]
    }

    /// Clears line `line` (lit when `inverted`) and writes `text` on it.
    fn draw_line(&mut self, line: usize, text: &str, inverted: bool) {
        if line >= LINES {
            return;
        }
        let fill = if inverted { 0xFF } else { 0x00 };
        self.frame[line * WIDTH..(line + 1) * WIDTH].fill(fill);
        let shown: String = text.chars().take(COLUMNS).collect();
        let colour = if inverted { BinaryColor::Off } else { BinaryColor::On };
        let style = MonoTextStyle::new(&FONT_5X8, colour);
        let top = Point::new(0, (line * 8) as i32);
        // drawing into the frame never fails (Infallible)
        let _ = Text::with_baseline(&shown, top, style, Baseline::Top).draw(self);
    }
}

impl OriginDimensions for Screen {
    fn size(&self) -> Size {
        Size::new(WIDTH as u32, HEIGHT as u32)
    }
}

impl DrawTarget for Screen {
    type Color = BinaryColor;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Infallible>
    where
        I: IntoIterator<Item = Pixel<BinaryColor>>,
    {
        for Pixel(point, colour) in pixels {
            let (Ok(x), Ok(y)) = (usize::try_from(point.x), usize::try_from(point.y)) else {
                continue;
            };
            if x >= WIDTH || y >= HEIGHT {
                continue;
            }
            let byte = &mut self.frame[y / 8 * WIDTH + x];
            let bit = 1 << (y % 8);
            if colour.is_on() {
                *byte |= bit;
            } else {
                *byte &= !bit;
            }
        }
        Ok(())
    }
}

/// The SH1107 panel: what it shows now, so a flush sends only the changes.
pub struct Sh1107 {
    /// The pages as last sent.
    shown: [u8; WIDTH * PAGES],
    /// Whether `shown` is what the panel holds: false before the first flush and after a set-up.
    known: bool,
}

impl Default for Sh1107 {
    fn default() -> Sh1107 {
        Sh1107::new()
    }
}

impl Sh1107 {
    /// A panel whose content is not known yet.
    pub fn new() -> Sh1107 {
        Sh1107 {
            shown: [0; WIDTH * PAGES],
            known: false,
        }
    }

    /// Sets the panel up (the next flush sends every page).
    ///
    /// Errors: a command was not acknowledged (no panel, or the bus failed).
    pub fn setup<Bus: I2c>(&mut self, bus: &mut Bus) -> Result<(), Bus::Error> {
        self.known = false;
        let mut write = [COMMANDS; 3];
        for command in SETUP {
            write[1..=command.len()].copy_from_slice(command);
            bus.write(ADDRESS, &write[..=command.len()])?;
        }
        Ok(())
    }

    /// Sends the pages of `screen` that differ from what the panel shows; how many went.
    ///
    /// Errors: a write was not acknowledged; the pages sent before it count as shown, the rest go again next time.
    pub fn flush<Bus: I2c>(&mut self, bus: &mut Bus, screen: &Screen) -> Result<usize, Bus::Error> {
        let mut sent = 0;
        let mut data = [DATA; WIDTH + 1];
        for page in 0..PAGES {
            let range = page * WIDTH..(page + 1) * WIDTH;
            if self.known && self.shown[range.clone()] == *screen.page(page) {
                continue;
            }
            // the page, then the column address 0 (low nibble, high nibble)
            bus.write(ADDRESS, &[COMMANDS, 0xB0 + page as u8, 0x00, 0x10])?;
            data[1..].copy_from_slice(screen.page(page));
            bus.write(ADDRESS, &data)?;
            self.shown[range].copy_from_slice(screen.page(page));
            sent += 1;
        }
        self.known = true;
        Ok(sent)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use drivers::mock::MockBus;

    /// The lit pixels' rows, as a set of y.
    fn lit_rows(screen: &Screen) -> Vec<usize> {
        (0..HEIGHT)
            .filter(|&y| (0..WIDTH).any(|x| screen.pixel(x, y)))
            .collect()
    }

    #[test]
    fn a_pixel_lands_in_its_page_byte_with_the_top_row_lowest() {
        let mut screen = Screen::new();
        let _ = Pixel(Point::new(3, 10), BinaryColor::On).draw(&mut screen);
        assert_eq!(screen.page(1)[3], 0b0000_0100);
        assert!(screen.pixel(3, 10));
        let _ = Pixel(Point::new(3, 10), BinaryColor::Off).draw(&mut screen);
        assert!(!screen.pixel(3, 10));
        // NEGATIVE: pixels off the panel are dropped, not wrapped
        for point in [
            Point::new(-1, 0),
            Point::new(0, -1),
            Point::new(128, 0),
            Point::new(0, 128),
        ] {
            let _ = Pixel(point, BinaryColor::On).draw(&mut screen);
        }
        assert!(lit_rows(&screen).is_empty());
        assert!(!screen.pixel(500, 500));
    }

    #[test]
    fn a_line_stays_on_its_eight_rows_and_is_cut_to_the_columns() {
        let mut screen = Screen::new();
        screen.line(2, &"W".repeat(40));
        let rows = lit_rows(&screen);
        assert!(!rows.is_empty());
        assert!(rows.iter().all(|row| (16..24).contains(row)), "{rows:?}");
        let rightmost = (0..WIDTH).rev().find(|&x| (16..24).any(|y| screen.pixel(x, y)));
        assert!(rightmost.is_some_and(|x| x < COLUMNS * 5), "{rightmost:?}");
        // a new text clears the line first
        screen.line(2, "");
        assert!(lit_rows(&screen).is_empty());
        // NEGATIVE: a line past the screen draws nothing
        screen.line(LINES, "x");
        assert!(lit_rows(&screen).is_empty());
    }

    #[test]
    fn a_highlight_is_dark_text_on_a_lit_bar() {
        let mut screen = Screen::new();
        screen.highlight(0, "I");
        let lit = (0..8)
            .flat_map(|y| (0..WIDTH).map(move |x| (x, y)))
            .filter(|&(x, y)| screen.pixel(x, y))
            .count();
        assert!(
            lit > WIDTH * 8 - 20 && lit < WIDTH * 8,
            "the bar is lit but for the glyph: {lit}"
        );
        assert!(lit_rows(&screen).iter().all(|row| *row < 8));
    }

    #[test]
    fn bars_scale_to_the_largest_and_stay_in_their_lines() {
        /// Column `x`'s lit pixels on lines 1 and 2.
        fn height(screen: &Screen, x: usize) -> usize {
            (8..24).filter(|&y| screen.pixel(x, y)).count()
        }
        let mut screen = Screen::new();
        screen.line(0, "status");
        screen.line(3, "under");
        screen.bars(1, 2, &[0, 50, 100, -5]);
        let heights: Vec<usize> = (0..4).map(|x| height(&screen, x)).collect();
        assert_eq!(heights, [0, 8, 16, 0]);
        assert!(screen.pixel(2, 8) && screen.pixel(2, 23), "the largest fills the lines");
        assert!(screen.pixel(1, 23) && !screen.pixel(1, 15), "bars stand on the bottom");
        let rows = lit_rows(&screen);
        assert!(
            rows.iter().any(|row| *row < 8) && rows.iter().any(|row| (24..32).contains(row)),
            "the lines around untouched"
        );
        // NEGATIVE: nothing but zeros draws nothing, and no line past the screen is touched
        screen.bars(1, 2, &[0, 0]);
        assert_eq!(height(&screen, 0) + height(&screen, 1), 0);
        screen.bars(LINES - 1, 4, &[1; 200]);
        assert!(screen.pixel(127, 127));
    }

    #[test]
    fn the_setup_sends_each_command_with_its_argument() {
        let mock = MockBus::new();
        for command in SETUP {
            let mut write = vec![COMMANDS];
            write.extend_from_slice(command);
            mock.expect_write(ADDRESS, &write);
        }
        Sh1107::new().setup(&mut mock.clone()).expect("setup");
        mock.done();
    }

    /// Script one page's flush.
    fn expect_page(mock: &MockBus, screen: &Screen, page: usize) {
        let mut data = vec![DATA];
        data.extend_from_slice(screen.page(page));
        mock.expect_write(ADDRESS, &[COMMANDS, 0xB0 + page as u8, 0x00, 0x10])
            .expect_write(ADDRESS, &data);
    }

    #[test]
    fn a_flush_sends_every_page_once_then_only_the_changed_ones() {
        let mut screen = Screen::new();
        screen.line(0, "proper");
        let mut panel = Sh1107::new();
        let mock = MockBus::new();
        for page in 0..PAGES {
            expect_page(&mock, &screen, page);
        }
        assert_eq!(panel.flush(&mut mock.clone(), &screen).ok(), Some(16));
        assert_eq!(panel.flush(&mut mock.clone(), &screen).ok(), Some(0), "nothing changed");
        screen.line(5, "5 mA");
        expect_page(&mock, &screen, 5);
        assert_eq!(panel.flush(&mut mock.clone(), &screen).ok(), Some(1));
        mock.done();
    }

    #[test]
    fn a_failed_write_sends_its_page_again_and_a_setup_resends_all() {
        let mut screen = Screen::new();
        let mut panel = Sh1107::new();
        let mock = MockBus::new();
        for page in 0..PAGES {
            expect_page(&mock, &screen, page);
        }
        panel.flush(&mut mock.clone(), &screen).expect("first flush");
        screen.line(3, "a");
        screen.line(7, "b");
        // NEGATIVE: page 3's data is refused: page 7 is not reached, and both go next time
        let mut data = vec![DATA];
        data.extend_from_slice(screen.page(3));
        mock.expect_write(ADDRESS, &[COMMANDS, 0xB3, 0x00, 0x10])
            .expect_write(ADDRESS, &data)
            .then_fail();
        assert!(panel.flush(&mut mock.clone(), &screen).is_err());
        expect_page(&mock, &screen, 3);
        expect_page(&mock, &screen, 7);
        assert_eq!(panel.flush(&mut mock.clone(), &screen).ok(), Some(2));
        // a set-up (the panel replugged) makes the content unknown: everything again
        for command in SETUP {
            let mut write = vec![COMMANDS];
            write.extend_from_slice(command);
            mock.expect_write(ADDRESS, &write);
        }
        panel.setup(&mut mock.clone()).expect("setup");
        for page in 0..PAGES {
            expect_page(&mock, &screen, page);
        }
        assert_eq!(panel.flush(&mut mock.clone(), &screen).ok(), Some(16));
        mock.done();
    }
}
