//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! A servo's validate (doc/specs/proper.md "validate", P8): the flight drivers' probe sweep (`drivers::sg90`'s
//! [`Servo::probe_targets`], the pulse map, [`Servo::probe_verdict`] with the type's mW floor and ceiling), timed as
//! the flight firmware's fins.rs times it (neutral, [`PROBE_SETTLE_MS`], the baseline; then each stop sampled
//! [`PROBE_SAMPLES`] times [`PROBE_SAMPLE_MS`] apart), on proper's power: the INA226's true current times the 5 V it
//! measures. Beside the flight verdict: the current at rest (no pulses: a stalled or stripped gear holds current), the
//! holding current at neutral, the energy each stop's move took, and hunting at the held neutral (its draw swinging:
//! a worn pot). The firmware drives the pulses and samples; this judges, so the host tests pin the verdict.

use drivers::mg90s::MG90S;
use drivers::sg90::{self, SG90, Servo, ServoType, Settings};

use crate::validate::{Validation, Verdict};

pub use drivers::sg90::{PROBE_SAMPLE_MS, PROBE_SAMPLES, PROBE_SETTLE_MS};

/// The servo types validate knows, by the names `part=` takes.
pub const SERVOS: [&str; 2] = ["sg90", "mg90s"];

/// The sweep's half range, degrees: TMS-8's `fins.mixer.limit_deg`, the range the fins fly (the flight probe's own
/// limit). The full range drives into the end stops: MEASURED on the operator's servo, ~3.6 W at 500 and 2500 us, past
/// the SG90's 3500 mW ceiling; an MG90S stalls there (0 and 170 degrees and up).
pub const LIMIT_DEGREES: i32 = 45;

/// The held neutral's draw may swing this much over its last half (mW) before it reads as hunting.
const HUNTING_MW: i32 = 400;

/// The servo type named `name`, None for one validate does not know.
fn servo_type(name: &str) -> Option<&'static ServoType> {
    match name {
        "sg90" => Some(&SG90),
        "mg90s" => Some(&MG90S),
        _ => None,
    }
}

/// The flight driver for the type `name` with its default settings (no trim, the type's full range), None for an
/// unknown type.
pub fn servo(name: &str) -> Option<Servo> {
    let servo_type = servo_type(name)?;
    Some(Servo::new(
        servo_type,
        &Settings::from_config(&serde_json::json!({}), servo_type),
    ))
}

/// The sweep's stops as the flight probe takes them with the fleet's limit ([`LIMIT_DEGREES`]): the stop's
/// name, its angle and its pulse, us.
pub fn stops(servo: &Servo) -> [(&'static str, i32, i32); 3] {
    servo
        .probe_targets(Some(LIMIT_DEGREES))
        .map(|(name, degrees)| (name, degrees, servo.pulse(degrees)))
}

/// What the firmware measured through a sweep.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Sweep {
    /// The current before any pulse, uA.
    pub rest_ua: Option<i32>,
    /// The power holding neutral after the settle, mW: the baseline. None: no fresh reading (open loop).
    pub baseline_mw: Option<i32>,
    /// The holding current at neutral, uA.
    pub hold_ua: Option<i32>,
    /// Each stop's power samples, mW, in [`stops`]' order.
    pub samples_mw: Vec<Vec<i32>>,
    /// The power at the shunt's top, mW (its saturated current times the 5 V): a peak there is a floor, not a value.
    pub top_mw: Option<i32>,
}

/// One stop's energy over the baseline, mJ: the rise summed over its samples, each [`PROBE_SAMPLE_MS`] long.
fn energy_mj(samples: &[i32], baseline: i32) -> i32 {
    samples.iter().map(|power| (power - baseline).max(0)).sum::<i32>() * PROBE_SAMPLE_MS as i32 / 1000
}

/// A current in uA as the page shows it, mA.
fn milliamps(microamps: Option<i32>) -> String {
    microamps.map_or("?".into(), |microamps| format!("{:.1}", microamps as f32 / 1000.0))
}

/// The verdict on a sweep of the type `name` (one of [`SERVOS`]): the flight probe's (no draw rejects; a rise past
/// the type's ceiling passes with its flag, as in flight; no power readings is marginal: no verdict), and hunting at
/// the held neutral marginal. A peak at the shunt's top is told as such: every move's start clips there on proper's
/// 0.1 Ohm shunt (MEASURED ~3.7 W on the operator's servo), so it is a floor, not the peak.
pub fn validation(name: &str, sweep: &Sweep) -> Validation {
    let Some(servo) = servo(name) else {
        let reason = format!("no servo type {name}");
        return Validation {
            verdict: Verdict::Reject,
            reasons: vec![reason.clone()],
            lines: vec!["reject".into(), reason],
            detail: String::new(),
        };
    };
    let baseline = sweep.baseline_mw.unwrap_or(0);
    let sampled = sweep.samples_mw.iter().map(Vec::len).sum::<usize>() as u32;
    let peak = sweep
        .samples_mw
        .iter()
        .flatten()
        .map(|power| power - baseline)
        .max()
        .unwrap_or(0)
        .max(0);
    let verdict = servo.probe_verdict(sweep.baseline_mw.is_some(), sampled, peak);
    let mut reasons = Vec::new();
    let mut lines = vec![
        format!("{name} on wire 9"),
        format!("rest {} hold {} mA", milliamps(sweep.rest_ua), milliamps(sweep.hold_ua)),
    ];
    for ((stop, _, pulse_us), samples) in stops(&servo).iter().zip(&sweep.samples_mw) {
        let stop_peak = samples.iter().map(|power| power - baseline).max().unwrap_or(0).max(0);
        // `neutral` as `mid`: the line keeps to the screen's 25 columns
        let stop = if *stop == "neutral" { "mid" } else { stop };
        lines.push(format!(
            "{stop} {pulse_us}us +{stop_peak}mW {}mJ",
            energy_mj(samples, baseline)
        ));
    }
    lines.push(format!(
        "peak +{peak} mW ({}..{})",
        servo.engine_min_mw(),
        servo.engine_max_mw()
    ));
    let saturated = sweep
        .top_mw
        .is_some_and(|top| sweep.samples_mw.iter().flatten().any(|power| *power * 100 >= top * 95));
    if saturated {
        lines.push("at the shunt's top: more".into());
    }
    let mut marginal = false;
    match verdict {
        sg90::ProbeVerdict::NoDraw { .. } => reasons.push(format!("no draw (+{peak} mW): dead, pin lost?")),
        sg90::ProbeVerdict::Drew { high: true, .. } => {
            lines.push(format!("high: past {} mW", servo.engine_max_mw()));
        }
        sg90::ProbeVerdict::OpenLoop | sg90::ProbeVerdict::Stale => {
            marginal = true;
            reasons.push("no power readings".into());
        }
        sg90::ProbeVerdict::Drew { high: false, .. } => {}
    }
    // hunting: the held neutral (the last stop), its last half's swing
    if let Some(held) = sweep.samples_mw.last() {
        let settled = &held[held.len() / 2..];
        if let (Some(low), Some(high)) = (settled.iter().min(), settled.iter().max())
            && high - low > HUNTING_MW
        {
            marginal = true;
            reasons.push(format!("hunting at neutral ({} mW)", high - low));
        }
    }
    let verdict = if matches!(verdict, sg90::ProbeVerdict::NoDraw { .. }) {
        Verdict::Reject
    } else if marginal {
        Verdict::Marginal
    } else {
        Verdict::Pass
    };
    let mut page = vec![verdict.word().to_string()];
    page.extend(reasons.iter().cloned());
    page.extend(lines);
    Validation {
        verdict,
        detail: format!(
            "peak +{peak} mW, rest {} mA, hold {} mA",
            milliamps(sweep.rest_ua),
            milliamps(sweep.hold_ua)
        ),
        reasons,
        lines: page,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sweep: resting 6 mA, holding 1.0 W, each stop rising to `peak` mW over the first samples and settling back.
    fn sweep(peak: i32, settled_swing: i32) -> Sweep {
        let stop = |swing: i32| {
            (0..PROBE_SAMPLES as i32)
                .map(|index| {
                    if index < 6 {
                        1000 + peak
                    } else {
                        1000 + if index % 2 == 0 { swing } else { 0 }
                    }
                })
                .collect()
        };
        Sweep {
            rest_ua: Some(6_000),
            baseline_mw: Some(1000),
            hold_ua: Some(200_000),
            samples_mw: vec![stop(0), stop(0), stop(settled_swing)],
            top_mw: None,
        }
    }

    #[test]
    fn a_good_sg90_passes_on_the_flight_probe_s_floor_and_ceiling() {
        let servo = servo("sg90").unwrap();
        // the flight probe within the fleet's limit: 45, 135 and 90 degrees at the type's pulses
        assert_eq!(
            stops(&servo),
            [("min", 45, 1000), ("max", 135, 2000), ("neutral", 90, 1500)]
        );
        let validated = validation("sg90", &sweep(1800, 0));
        assert_eq!(validated.verdict, Verdict::Pass, "{:?}", validated.lines);
        assert_eq!(
            validated.lines,
            [
                "pass",
                "sg90 on wire 9",
                "rest 6.0 hold 200.0 mA",
                "min 1000us +1800mW 216mJ",
                "max 2000us +1800mW 216mJ",
                "mid 1500us +1800mW 216mJ",
                "peak +1800 mW (500..3500)"
            ]
        );
        assert!(validated.lines.iter().all(|line| line.len() <= crate::screen::COLUMNS));
    }

    #[test]
    fn a_dead_servo_a_binding_one_a_hunting_one_and_no_readings_are_named() {
        // NEGATIVE: no draw rejects; past the ceiling, hunting at neutral and no readings are marginal
        let dead = validation("sg90", &sweep(100, 0));
        assert_eq!(
            (dead.verdict, dead.reasons[0].as_str()),
            (Verdict::Reject, "no draw (+100 mW): dead, pin lost?")
        );
        // past the ceiling: a pass with its flag, as in flight; at the shunt's top, told so
        let high = validation(
            "sg90",
            &Sweep {
                top_mw: Some(4600),
                ..sweep(3600, 0)
            },
        );
        assert_eq!(high.verdict, Verdict::Pass);
        assert!(
            high.lines.contains(&"high: past 3500 mW".to_string()),
            "{:?}",
            high.lines
        );
        assert!(high.lines.contains(&"at the shunt's top: more".to_string()));
        let hunting = validation("mg90s", &sweep(1800, 600));
        assert_eq!(hunting.reasons, ["hunting at neutral (600 mW)"]);
        let blind = validation(
            "sg90",
            &Sweep {
                baseline_mw: None,
                ..sweep(1800, 0)
            },
        );
        assert_eq!(
            (blind.verdict, blind.reasons.clone()),
            (Verdict::Marginal, vec!["no power readings".to_string()])
        );
        assert_eq!(validation("ds3218", &Sweep::default()).verdict, Verdict::Reject);
    }
}
