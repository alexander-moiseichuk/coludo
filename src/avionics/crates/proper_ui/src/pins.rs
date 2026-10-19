//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The pin layer's arithmetic (doc/specs/proper.md "Pins"): the six signal wires by number (never by GPIO, so a typo
//! cannot reach the USB, the flash or the instrument bus), a PWM's resolution and duty on the C6's LEDC, a pulse train
//! as RMT symbols, and a received waveform summed up. The firmware drives the peripherals with these numbers.

/// The signal wires and their GPIOs, wire 4 first (XIAO D10, D9, D8, D7, D0, D1).
pub const WIRES: [(u8, i32); 6] = [(4, 18), (5, 20), (6, 19), (7, 17), (8, 0), (9, 1)];

/// A wire's GPIO; None for a number J1 has no signal wire at.
pub fn gpio(wire: u8) -> Option<i32> {
    WIRES.iter().find(|(number, _)| *number == wire).map(|(_, gpio)| *gpio)
}

/// A wire's index in [`WIRES`].
pub fn index(wire: u8) -> Option<usize> {
    WIRES.iter().position(|(number, _)| *number == wire)
}

/// The ADC1 channel of a wire that has one: wires 8 and 9 (GPIO0, GPIO1) only.
pub fn analog_channel(wire: u8) -> Option<u32> {
    match wire {
        8 => Some(0),
        9 => Some(1),
        _ => None,
    }
}

/// The LEDC's clock: the C6's PLL_F80M, Hz.
pub const PWM_CLOCK_HZ: u32 = 80_000_000;

/// The most bits of duty a PWM gets: 14 is a step of 0.006 %.
const PWM_MOST_BITS: u32 = 14;

/// The slowest PWM: 14 bits under the LEDC's largest divider (1024), Hz.
pub const PWM_LOWEST_HZ: u32 = 5;

/// The fastest PWM: 3 bits of duty left at 80 MHz, Hz.
pub const PWM_HIGHEST_HZ: u32 = 10_000_000;

/// A PWM as the LEDC runs it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PwmPlan {
    /// Its frequency, Hz.
    pub hz: u32,
    /// The timer's resolution, bits.
    pub bits: u32,
    /// The high time, in the timer's counts (0 ..= 2^bits).
    pub duty: u32,
}

/// A PWM at `hz` with its high time as a share (`duty_permille`) or a time (`high_us`), exactly one of them.
///
/// Errors: a frequency out of [`PWM_LOWEST_HZ`] ..= [`PWM_HIGHEST_HZ`], both or neither high time given, or a high
/// time longer than the period.
pub fn pwm_plan(hz: u32, duty_permille: Option<u32>, high_us: Option<u32>) -> Result<PwmPlan, String> {
    if !(PWM_LOWEST_HZ..=PWM_HIGHEST_HZ).contains(&hz) {
        return Err(format!("hz= takes {PWM_LOWEST_HZ}..{PWM_HIGHEST_HZ}, not {hz}"));
    }
    let bits = (PWM_CLOCK_HZ / hz).ilog2().clamp(1, PWM_MOST_BITS);
    let full = 1u64 << bits;
    let duty = match (duty_permille, high_us) {
        (Some(permille), None) if permille <= 1000 => (u64::from(permille) * full + 500) / 1000,
        (Some(permille), None) => return Err(format!("duty= takes 0..1000 (per mille), not {permille}")),
        (None, Some(micros)) => {
            let period_us = 1_000_000 / u64::from(hz);
            if u64::from(micros) > period_us {
                return Err(format!(
                    "high_us={micros} is longer than the {period_us} us period at {hz} Hz"
                ));
            }
            (u64::from(micros) * u64::from(hz) * full + 500_000) / 1_000_000
        }
        _ => return Err("pin pwm takes duty= or high_us=, one of them".into()),
    };
    Ok(PwmPlan {
        hz,
        bits,
        duty: duty.min(full) as u32,
    })
}

/// A pulse's tick on the RMT: 1 us.
pub const PULSE_TICK_HZ: u32 = 1_000_000;

/// The longest level one RMT half-symbol holds, ticks (15 bits).
const MOST_TICKS: u32 = 0x7FFF;

/// A pulse train in the active-high sense the RMT sends (the firmware inverts the output for a low pulse): `count`
/// pulses of `us`, each but the last followed by `gap_us` idle, as (level, ticks of [`PULSE_TICK_HZ`]); a level longer
/// than a half-symbol holds is split.
pub fn pulse_levels(us: u32, count: u32, gap_us: u32) -> Vec<(bool, u32)> {
    let mut levels = Vec::new();
    let mut push = |level: bool, mut ticks: u32| {
        while ticks > 0 {
            let part = ticks.min(MOST_TICKS);
            levels.push((level, part));
            ticks -= part;
        }
    };
    for pulse in 0..count {
        push(true, us);
        if pulse + 1 < count {
            push(false, gap_us);
        }
    }
    levels
}

/// Levels packed into RMT symbol words (two levels a word: duration0, level0, duration1, level1); an odd last level
/// gets an empty second half, which ends the transmission.
pub fn symbols(levels: &[(bool, u32)]) -> Vec<u32> {
    let half = |(level, ticks): (bool, u32)| (ticks & MOST_TICKS) | (u32::from(level) << 15);
    levels
        .chunks(2)
        .map(|pair| half(pair[0]) | pair.get(1).map_or(0, |second| half(*second) << 16))
        .collect()
}

/// Received RMT symbol words back into levels, (level, ticks); an empty half ends them.
pub fn levels(words: &[u32]) -> Vec<(bool, u32)> {
    let mut levels = Vec::new();
    for word in words {
        for half in [word & 0xFFFF, word >> 16] {
            let ticks = half & MOST_TICKS;
            if ticks == 0 {
                return levels;
            }
            levels.push((half >> 15 == 1, ticks));
        }
    }
    levels
}

/// A waveform summed up: the complete high and low times (the first and the last level are cut by the window).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waveform {
    /// Complete highs.
    pub highs: usize,
    /// Complete lows.
    pub lows: usize,
    /// The highs' mean, shortest and longest, ns.
    pub high_ns: (f64, f64, f64),
    /// The lows' mean, shortest and longest, ns.
    pub low_ns: (f64, f64, f64),
}

impl Waveform {
    /// The frequency of a periodic waveform (one mean high and one mean low a period), Hz; None without both.
    pub fn frequency_hz(&self) -> Option<f64> {
        (self.highs > 0 && self.lows > 0).then(|| 1e9 / (self.high_ns.0 + self.low_ns.0))
    }

    /// The share of the period high, per mille; None without both.
    pub fn duty_permille(&self) -> Option<f64> {
        (self.highs > 0 && self.lows > 0).then(|| self.high_ns.0 / (self.high_ns.0 + self.low_ns.0) * 1000.0)
    }
}

/// A bus clock from its clock line's levels at `tick_ns` a tick, Hz: the median of the complete high-then-low pairs'
/// periods, so a START, a STOP, an acknowledge's longer low or a clock stretch does not move it; None with fewer than
/// three pairs.
pub fn clock_hz(levels: &[(bool, u32)], tick_ns: f64) -> Option<f64> {
    if levels.len() < 3 {
        return None;
    }
    let inner = &levels[1..levels.len() - 1];
    let mut periods: Vec<f64> = inner
        .windows(2)
        .filter(|pair| pair[0].0 && !pair[1].0)
        .map(|pair| f64::from(pair[0].1 + pair[1].1) * tick_ns)
        .collect();
    if periods.len() < 3 {
        return None;
    }
    periods.sort_by(f64::total_cmp);
    Some(1e9 / periods[periods.len() / 2])
}

/// The levels received at `tick_ns` a tick, summed up; None when no complete level is among them.
pub fn waveform(levels: &[(bool, u32)], tick_ns: f64) -> Option<Waveform> {
    if levels.len() < 3 {
        return None;
    }
    let inner = &levels[1..levels.len() - 1];
    let stats = |wanted: bool| {
        let times: Vec<f64> = inner
            .iter()
            .filter(|(level, _)| *level == wanted)
            .map(|(_, ticks)| f64::from(*ticks) * tick_ns)
            .collect();
        let mean = if times.is_empty() {
            0.0
        } else {
            times.iter().sum::<f64>() / times.len() as f64
        };
        let least = times.iter().copied().fold(f64::INFINITY, f64::min);
        let most = times.iter().copied().fold(0.0, f64::max);
        (times.len(), (mean, if times.is_empty() { 0.0 } else { least }, most))
    };
    let (highs, high_ns) = stats(true);
    let (lows, low_ns) = stats(false);
    Some(Waveform {
        highs,
        lows,
        high_ns,
        low_ns,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wires_are_numbers_and_never_the_board_s_own_pins() {
        assert_eq!(gpio(4), Some(18));
        assert_eq!(gpio(9), Some(1));
        assert_eq!(index(6), Some(2));
        // NEGATIVE: the supply wires and anything past J1 are no signal wire
        for wire in [0, 1, 2, 3, 10, 255] {
            assert_eq!(gpio(wire), None, "{wire}");
        }
        // the USB (12, 13), the flash, the instrument bus (6, 7), the encoder (21..23) are never reachable
        assert!(
            WIRES
                .iter()
                .all(|(_, gpio)| ![6, 7, 12, 13, 21, 22, 23, 9, 15, 16].contains(gpio))
        );
        assert_eq!(analog_channel(8), Some(0));
        assert_eq!(analog_channel(9), Some(1));
        assert_eq!(analog_channel(4), None);
    }

    #[test]
    fn a_pwm_takes_the_most_bits_its_frequency_leaves() {
        assert_eq!(
            pwm_plan(1000, Some(500), None),
            Ok(PwmPlan {
                hz: 1000,
                bits: 14,
                duty: 8192
            })
        );
        assert_eq!(
            pwm_plan(1_000_000, Some(250), None),
            Ok(PwmPlan {
                hz: 1_000_000,
                bits: 6,
                duty: 16
            })
        );
        assert_eq!(pwm_plan(10_000_000, Some(500), None).map(|plan| plan.bits), Ok(3));
        // a servo's 1500 us at 50 Hz
        assert_eq!(
            pwm_plan(50, None, Some(1500)),
            Ok(PwmPlan {
                hz: 50,
                bits: 14,
                duty: 1229
            })
        );
        assert_eq!(
            pwm_plan(1000, Some(1000), None).map(|plan| plan.duty),
            Ok(16384),
            "always high"
        );
        assert_eq!(pwm_plan(1000, Some(0), None).map(|plan| plan.duty), Ok(0), "always low");
    }

    #[test]
    fn a_pwm_out_of_range_is_refused() {
        // NEGATIVE
        assert!(pwm_plan(4, Some(500), None).is_err());
        assert!(pwm_plan(20_000_000, Some(500), None).is_err());
        assert!(pwm_plan(1000, Some(1001), None).is_err());
        assert!(
            pwm_plan(1000, None, Some(1001))
                .expect_err("past the period")
                .contains("1000 us period")
        );
        assert!(pwm_plan(1000, Some(500), Some(100)).is_err(), "both");
        assert!(pwm_plan(1000, None, None).is_err(), "neither");
    }

    #[test]
    fn a_pulse_train_is_its_pulses_and_the_gaps_between() {
        assert_eq!(pulse_levels(10, 1, 50), [(true, 10)]);
        assert_eq!(
            pulse_levels(10, 3, 5),
            [(true, 10), (false, 5), (true, 10), (false, 5), (true, 10)]
        );
        // a 100 ms pulse is split into half-symbols of at most 32767 ticks
        assert_eq!(
            pulse_levels(100_000, 1, 0),
            [(true, 32767), (true, 32767), (true, 32767), (true, 1699)]
        );
        // NEGATIVE: no pulses, no levels
        assert!(pulse_levels(10, 0, 5).is_empty());
    }

    #[test]
    fn symbols_pack_two_levels_a_word_and_read_back() {
        let train = pulse_levels(10, 2, 5);
        let words = symbols(&train);
        assert_eq!(words.len(), 2);
        assert_eq!(words[0], 10 | 1 << 15 | 5 << 16);
        assert_eq!(words[1], 10 | 1 << 15, "the odd last level ends with an empty half");
        assert_eq!(levels(&words), train);
        // NEGATIVE: an empty half ends the reading, whatever follows
        assert_eq!(levels(&[3 | 1 << 15, 7 << 16]), [(true, 3)]);
    }

    #[test]
    fn a_waveform_is_summed_over_its_complete_levels() {
        // a 1 kHz 25 % PWM at 1 us ticks, cut by the window on both ends
        let mut received = vec![(false, 400)];
        for _ in 0..10 {
            received.push((true, 250));
            received.push((false, 750));
        }
        received.push((true, 100));
        let wave = waveform(&received, 1000.0).expect("a waveform");
        assert_eq!((wave.highs, wave.lows), (10, 10));
        assert_eq!(wave.high_ns, (250_000.0, 250_000.0, 250_000.0));
        assert!((wave.frequency_hz().unwrap_or(0.0) - 1000.0).abs() < 1e-6);
        assert!((wave.duty_permille().unwrap_or(0.0) - 250.0).abs() < 1e-6);
        // a single pulse: one high between two cut lows, no period
        let pulse = waveform(&[(false, 5000), (true, 10), (false, 30)], 1000.0).expect("one pulse");
        assert_eq!(pulse.highs, 1);
        assert_eq!(pulse.frequency_hz(), None);
        // NEGATIVE: under three levels nothing is complete
        assert_eq!(waveform(&[(true, 5), (false, 5)], 12.5), None);
    }

    #[test]
    fn a_clock_is_the_median_period_so_a_stretch_or_a_start_does_not_move_it() {
        // 80 MHz ticks: 2.5 us high + 2.5 us low = 200 kHz, with a START's long high, an ACK's long low and a stretch
        let mut levels = vec![(true, 40_000), (false, 400)];
        for _ in 0..9 {
            levels.push((true, 200));
            levels.push((false, 200));
        }
        levels.push((true, 200));
        levels.push((false, 4_000));
        levels.push((true, 200));
        levels.push((false, 200));
        levels.push((true, 40_000));
        let hz = clock_hz(&levels, 12.5).unwrap();
        assert!((hz - 200_000.0).abs() < 1.0, "{hz}");
        // NEGATIVE: two periods are not a clock
        assert_eq!(
            clock_hz(&[(true, 9), (false, 200), (true, 200), (false, 200), (true, 9)], 12.5),
            None
        );
    }
}
