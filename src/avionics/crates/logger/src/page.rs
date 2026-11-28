//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The beacon's page (doc/specs/logger.md "The beacon and its page"): where the logger is, in metres from the pad,
//! as far as an IMU and a barometer can tell. The strapdown's point at the ejection, the barometric apogee, the
//! descent and the rest, and the plain statement that the drift under the chute is not measured. Served by the
//! glider's captive portal (crates/beacon `esp`); it refreshes itself every 5 s.

use std::fmt::Write as _;

use crate::position::{Stop, Summary};

/// The page for boot `boot`'s `summary`, named `title` (the access point's name), with a `note` under the title
/// (the firmware's: a summary read back after a reset).
pub fn page(title: &str, boot: u32, summary: &Summary, note: Option<&str>) -> String {
    let mut page = String::with_capacity(2048);
    let _ = write!(
        page,
        "<!doctype html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" \
         content=\"width=device-width,initial-scale=1\"><meta http-equiv=\"refresh\" content=\"5\">\
         <title>{title}</title><style>body{{font-family:sans-serif;margin:16px;font-size:18px}}\
         h2{{margin:20px 0 6px}}</style></head><body><h1>{title}</h1><p>boot {boot}",
        title = escape(title)
    );
    if let Some(note) = note {
        let _ = write!(page, " (<i>{}</i>)", escape(note));
    }
    if summary.apogee.is_some() || summary.point.is_some() {
        let _ = write!(page, ", the launch {:.0} s ago", summary.now_s);
    } else {
        page.push_str(", no launch seen");
    }
    page.push_str("</p><h2>Where, from the pad</h2>");
    match summary.point {
        Some(point) => {
            let axis = if point.y_axis { "+y" } else { "+x" };
            let side = if point.y_axis { "its -x" } else { "its +y" };
            let why = match point.stop {
                Stop::Ejection => "the ejection",
                Stop::GyroRail => "the gyro hit its rail (the attitude was lost)",
                Stop::Limit => "the end of the strapdown",
                Stop::Rest => "the rest after the landing (no ejection seen)",
            };
            let _ = write!(
                page,
                "<p>At {why}, {:.1} s after the launch: <b>{:.0} m up, {:.0} m from the pad</b>: {:.0} m along the \
                 logger's {axis} as it lay on the pad, {:.0} m to its left ({side}); climbing {:.1} m/s.</p>",
                point.seconds,
                point.up,
                point.distance(),
                point.forward,
                point.left,
                point.climbing
            );
            page.push_str(
                "<p>The drift under the chute is not measured (an IMU does not see the wind): look downwind of that \
                 point, about the wind speed times the descent time.</p>",
            );
        }
        None => page.push_str("<p>no strapdown: the logger was not still on the pad before the launch</p>"),
    }
    page.push_str("<h2>How high</h2>");
    match summary.apogee {
        Some((height, at)) => {
            let _ = write!(
                page,
                "<p>apogee {height:.0} m above the pad, {at:.1} s after the launch</p>"
            );
        }
        None => page.push_str("<p>no apogee: no pressure after a launch</p>"),
    }
    if let Some(height) = summary.height {
        let _ = write!(page, "<p>now {height:+.1} m against the pad</p>");
    }
    if let (Some((height, at)), Some(rest)) = (summary.apogee, summary.rest_s) {
        let falling = rest - at;
        if falling > 0.0 {
            let _ = write!(
                page,
                "<h2>Descent</h2><p>{falling:.0} s from the apogee to the ground, about {:.1} m/s</p>",
                height / falling
            );
        }
        let _ = write!(
            page,
            "<h2>Ground</h2><p>at rest {rest:.0} s after the launch, {:.0} s ago</p>",
            (summary.now_s - rest).max(0.0)
        );
    }
    page.push_str("</body></html>");
    page
}

/// `text` safe inside HTML.
fn escape(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::position::Point;

    #[test]
    fn the_page_tells_the_flight() {
        let summary = Summary {
            now_s: 300.0,
            point: Some(Point {
                seconds: 8.5,
                forward: 150.0,
                left: -70.7,
                up: 463.0,
                climbing: 4.4,
                stop: Stop::Ejection,
                y_axis: false,
            }),
            apogee: Some((479.0, 9.1)),
            rest_s: Some(77.9),
            height: Some(-1.7),
        };
        let shown = page("glider_logger", 12, &summary, Some("read back after a reset"));
        for part in [
            "<title>glider_logger</title>",
            "boot 12 (<i>read back after a reset</i>), the launch 300 s ago",
            "At the ejection, 8.5 s after the launch: <b>463 m up, 166 m from the pad</b>: 150 m along the \
             logger's +x as it lay on the pad, -71 m to its left (its +y); climbing 4.4 m/s.",
            "not measured",
            "apogee 479 m above the pad, 9.1 s after the launch",
            "now -1.7 m against the pad",
            "69 s from the apogee to the ground, about 7.0 m/s",
            "at rest 78 s after the launch, 222 s ago",
        ] {
            assert!(shown.contains(part), "{part} in {shown}");
        }
    }

    #[test]
    fn an_empty_flight_says_so() {
        let shown = page("<x>", 3, &Summary::default(), None);
        assert!(shown.contains("no launch seen") && shown.contains("no strapdown") && shown.contains("no apogee"));
        assert!(!shown.contains("Descent") && !shown.contains("Ground"));
        assert!(shown.contains("&lt;x&gt;"));
    }
}
