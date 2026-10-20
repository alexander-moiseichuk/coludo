//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The pin layer (doc/specs/proper.md "Pins", milestone P3): the six signal wires under the console's `pin` commands
//! while the bus is `pins`, by wire number only (crates/proper_ui::pins maps them). A wire is floating (with the C6's
//! pull if asked), driven, or a PWM; a pulse train (RMT), an edge count (PCNT), a waveform (RMT) and a voltage (ADC1,
//! wires 8 and 9) are taken from a floating wire and leave it floating as it was.
//!
//! **Release**: when the bus leaves `pins`, or at an ALERT, the power thread floats every wire at the pad at once
//! (crate::wires) and leaves [`request_release`]'s flag; the next pin command first tidies the peripherals (the PWMs
//! stopped), so the power thread never waits on a command's measurement.
//!
//! **IDF's pull-up traps**: an RMT or PCNT channel turns its pin's pull-up on, and deleting one may reset the pin;
//! after each, the wire is set back to its own float. **And an inversion trap** (found by the first loop-back): a low
//! pulse inverts the RMT's output in the GPIO matrix, which outlives the channel and which `gpio_config` does not
//! clear, so `pin set` drove the opposite level after a pulse; every drive now connects the plain GPIO output itself.
//!
//! **The loop-back** (`pin loop from= to=`, P3's acceptance and a cable check after): one jumper between two wires, and
//! every layer checked across it, the receiver armed before the pulse train so the train is seen.

use core::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use esp_idf_svc::sys;
use proper_ui::pins::{PULSE_TICK_HZ, PwmPlan, WIRES, gpio, index, levels, pulse_levels, pwm_plan, symbols, waveform};

/// The LEDC timers.
const TIMERS: usize = 4;

/// The RMT memory a channel gets, symbols (one block on the C6).
const RMT_SYMBOLS: usize = 48;

/// The longest pulse train, us: the console waits for it.
const MOST_TRAIN_US: u64 = 10_000_000;

/// A wire's pull while it floats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    /// None of the C6's (the board's own pull-ups stay: wires 4, 5, 7).
    None,
    /// The C6's 45 kOhm up.
    Up,
    /// The C6's 45 kOhm down.
    Down,
}

/// What a wire does now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// An input.
    Float(Pull),
    /// Driven at a level.
    Driven,
    /// A PWM on the LEDC timer.
    Pwm(usize),
}

unsafe extern "C" {
    /// IDF's own release of pins reserved by a driver (esp_hw_support, esp_private/esp_gpio_reserve.h: not in the
    /// bindings). The LEDC reserves its pin at `ledc_channel_config` and never gives it back, so the next driver on that
    /// wire (the next PWM, an RMT pulse) warned "GPIO 18 is not usable"; a stopped PWM revokes it.
    fn esp_gpio_revoke(gpio_mask: u64) -> u64;
}

/// A servo's frame rate, Hz (drivers::sg90::PERIOD_US).
const SERVO_HZ: u32 = 50;

/// The release the power thread asked for (the bus left `pins`, or an ALERT).
static RELEASE: AtomicBool = AtomicBool::new(false);

/// Asks the pin layer to tidy up at its next command; the power thread floated the pads already.
pub fn request_release() {
    RELEASE.store(true, Ordering::Release);
}

/// One check of `pin loop`: its name, whether it passed, what it saw.
pub struct Check {
    /// The layer checked.
    pub name: &'static str,
    /// Whether the far wire saw what the near one did.
    pub pass: bool,
    /// What it saw, in one token.
    pub seen: String,
}

/// The wires' modes and the LEDC timers in use.
pub struct Pins {
    /// Each wire's mode, in [`WIRES`]'s order.
    modes: [Mode; WIRES.len()],
    /// Which wire (index) each LEDC timer runs.
    timers: [Option<usize>; TIMERS],
}

/// The pad's output as the plain GPIO's, not inverted: whatever peripheral routed it before (an inverted RMT pulse, a
/// PWM) leaves nothing behind.
fn plain_output(gpio: i32) {
    // SAFETY: a test wire's output routing, which this layer alone sets.
    unsafe { sys::esp_rom_gpio_connect_out_signal(gpio as u32, sys::SIG_GPIO_OUT_IDX, false, false) };
}

/// A pad driven at `level`, its input on (a read sees the pad), its output the plain GPIO's.
pub(crate) fn drive_pad(gpio: i32, level: bool) -> Result<(), String> {
    // SAFETY: the level first, so the pad comes out at it; then a filled config for a test wire.
    unsafe {
        check(sys::gpio_set_level(gpio, u32::from(level)), "gpio_set_level")?;
        let config = sys::gpio_config_t {
            pin_bit_mask: 1 << gpio,
            mode: sys::gpio_mode_t_GPIO_MODE_INPUT_OUTPUT,
            pull_up_en: 0,
            pull_down_en: 0,
            intr_type: sys::gpio_int_type_t_GPIO_INTR_DISABLE,
        };
        check(sys::gpio_config(&config), "gpio_config")?;
    }
    plain_output(gpio);
    Ok(())
}

/// IDF's answer as a Result with its name.
fn check(code: sys::esp_err_t, what: &str) -> Result<(), String> {
    if code == sys::ESP_OK {
        Ok(())
    } else {
        Err(format!(
            "{what}: {}",
            sys::EspError::from(code).map_or("?".into(), |error| error.to_string())
        ))
    }
}

/// A pad as an input with `pull`.
pub(crate) fn float_pad(gpio: i32, pull: Pull) -> Result<(), String> {
    let config = sys::gpio_config_t {
        pin_bit_mask: 1 << gpio,
        mode: sys::gpio_mode_t_GPIO_MODE_INPUT,
        pull_up_en: if pull == Pull::Up {
            sys::gpio_pullup_t_GPIO_PULLUP_ENABLE
        } else {
            0
        },
        pull_down_en: if pull == Pull::Down {
            sys::gpio_pulldown_t_GPIO_PULLDOWN_ENABLE
        } else {
            0
        },
        intr_type: sys::gpio_int_type_t_GPIO_INTR_DISABLE,
    };
    // SAFETY: a filled config for a test wire, which this layer alone drives.
    check(unsafe { sys::gpio_config(&config) }, "gpio_config")
}

/// The wire's GPIO and index, or why it has none.
fn wire_pin(wire: u8) -> Result<(i32, usize), String> {
    match (gpio(wire), index(wire)) {
        (Some(gpio), Some(index)) => Ok((gpio, index)),
        _ => Err(format!("wire {wire} is no signal wire (4..9)")),
    }
}

impl Default for Pins {
    fn default() -> Pins {
        Pins::new()
    }
}

impl Pins {
    /// Every wire floating, no PWM (as crate::wires leaves them at boot).
    pub fn new() -> Pins {
        Pins {
            modes: [Mode::Float(Pull::None); WIRES.len()],
            timers: [None; TIMERS],
        }
    }

    /// Every PWM stopped and every wire floating with no pull.
    pub fn release_all(&mut self) {
        RELEASE.store(false, Ordering::Release);
        for (index, (_, gpio)) in WIRES.iter().enumerate() {
            self.stop_pwm(index);
            if let Err(error) = float_pad(*gpio, Pull::None) {
                log::warn!("pins :: wire {} not floated: {error}", WIRES[index].0);
            }
            self.modes[index] = Mode::Float(Pull::None);
        }
    }

    /// Tidies up first if the power thread asked; every command starts here.
    fn settle(&mut self) {
        if RELEASE.load(Ordering::Acquire) {
            self.release_all();
        }
    }

    /// Stops the PWM on wire `index`, if any (the pad then idles low until the caller sets it).
    fn stop_pwm(&mut self, index: usize) {
        if let Mode::Pwm(timer) = self.modes[index] {
            // SAFETY: the channel and timer this layer configured, and the pin the LEDC reserved for it.
            unsafe {
                sys::ledc_stop(sys::ledc_mode_t_LEDC_LOW_SPEED_MODE, index as sys::ledc_channel_t, 0);
                sys::ledc_timer_pause(sys::ledc_mode_t_LEDC_LOW_SPEED_MODE, timer as sys::ledc_timer_t);
                esp_gpio_revoke(1 << WIRES[index].1);
            }
            self.timers[timer] = None;
            self.modes[index] = Mode::Float(Pull::None);
        }
    }

    /// `pin set`: drives the wire (its input stays on, so `pin get` reads the pad: a short shows).
    pub fn set(&mut self, wire: u8, level: bool) -> Result<(), String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        self.stop_pwm(index);
        drive_pad(gpio, level)?;
        self.modes[index] = Mode::Driven;
        Ok(())
    }

    /// `pin float`: the wire an input, with the C6's pull if asked.
    pub fn float(&mut self, wire: u8, pull: Pull) -> Result<(), String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        self.stop_pwm(index);
        float_pad(gpio, pull)?;
        self.modes[index] = Mode::Float(pull);
        Ok(())
    }

    /// `pin get`: the pad's level, whatever drives it.
    pub fn get(&mut self, wire: u8) -> Result<bool, String> {
        self.settle();
        let (gpio, _) = wire_pin(wire)?;
        // SAFETY: a plain level read; the pad's input is on in every mode this layer sets.
        Ok(unsafe { sys::gpio_get_level(gpio) } == 1)
    }

    /// The pull of a floating wire, or why the wire may not be read now.
    fn floating(&self, wire: u8, index: usize) -> Result<Pull, String> {
        match self.modes[index] {
            Mode::Float(pull) => Ok(pull),
            _ => Err(format!("wire {wire} is driven: float it first (pin float wire={wire})")),
        }
    }

    /// `pin pwm`: a steady PWM on the wire, on a free LEDC timer.
    pub fn pwm(&mut self, wire: u8, plan: PwmPlan) -> Result<(), String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        self.stop_pwm(index);
        let timer = self
            .timers
            .iter()
            .position(Option::is_none)
            .ok_or("every LEDC timer runs a PWM: stop one first (pin pwm wire=<n> off)")?;
        let timer_config = sys::ledc_timer_config_t {
            speed_mode: sys::ledc_mode_t_LEDC_LOW_SPEED_MODE,
            duty_resolution: plan.bits as sys::ledc_timer_bit_t,
            timer_num: timer as sys::ledc_timer_t,
            freq_hz: plan.hz,
            clk_cfg: sys::soc_periph_ledc_clk_src_legacy_t_LEDC_AUTO_CLK,
            deconfigure: false,
        };
        let channel_config = sys::ledc_channel_config_t {
            gpio_num: gpio,
            speed_mode: sys::ledc_mode_t_LEDC_LOW_SPEED_MODE,
            channel: index as sys::ledc_channel_t,
            timer_sel: timer as sys::ledc_timer_t,
            duty: plan.duty,
            ..Default::default()
        };
        // SAFETY: filled configs for a test wire's channel and a free timer.
        unsafe {
            check(sys::ledc_timer_config(&timer_config), "ledc_timer_config")?;
            check(sys::ledc_channel_config(&channel_config), "ledc_channel_config")?;
        }
        self.timers[timer] = Some(index);
        self.modes[index] = Mode::Pwm(timer);
        Ok(())
    }

    /// A servo's pulse: `high_us` at 50 Hz on `wire`, its duty changed in place when the wire already runs the 50 Hz
    /// PWM (no restart, so no stray pulse between two widths), else the PWM started.
    ///
    /// Errors: the width does not fit the period, no timer is free, or IDF refused.
    pub fn servo(&mut self, wire: u8, high_us: u32) -> Result<(), String> {
        let plan = proper_ui::pins::pwm_plan(SERVO_HZ, None, Some(high_us))?;
        self.settle();
        let (_, index) = wire_pin(wire)?;
        if matches!(self.modes[index], Mode::Pwm(_)) {
            let mode = sys::ledc_mode_t_LEDC_LOW_SPEED_MODE;
            // SAFETY: the channel this layer configured for the wire's PWM.
            unsafe {
                check(
                    sys::ledc_set_duty(mode, index as sys::ledc_channel_t, plan.duty),
                    "ledc_set_duty",
                )?;
                check(
                    sys::ledc_update_duty(mode, index as sys::ledc_channel_t),
                    "ledc_update_duty",
                )?;
            }
            return Ok(());
        }
        self.pwm(wire, plan)
    }

    /// `pin pwm off`: the PWM stopped, the wire floating.
    pub fn pwm_off(&mut self, wire: u8) -> Result<(), String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        if !matches!(self.modes[index], Mode::Pwm(_)) {
            return Err(format!("wire {wire} runs no PWM"));
        }
        self.stop_pwm(index);
        float_pad(gpio, Pull::None)
    }

    /// `pin pulse`: `count` pulses at `level` of `us`, `gap_us` apart, on the RMT at 1 us; the wire idles at the
    /// other level throughout (the RMT's output inverted for a low pulse), and floats again after. The train's length,
    /// us.
    pub fn pulse(&mut self, wire: u8, level: bool, us: u32, count: u32, gap_us: u32) -> Result<u64, String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        let pull = self.floating(wire, index)?;
        let train_us = u64::from(us) * u64::from(count) + u64::from(gap_us) * u64::from(count.saturating_sub(1));
        if train_us > MOST_TRAIN_US {
            return Err(format!("the train is {train_us} us: at most {MOST_TRAIN_US}"));
        }
        let words = symbols(&pulse_levels(us, count, gap_us));
        let mut config = sys::rmt_tx_channel_config_t {
            gpio_num: gpio,
            clk_src: sys::soc_periph_rmt_clk_src_t_RMT_CLK_SRC_DEFAULT,
            resolution_hz: PULSE_TICK_HZ,
            mem_block_symbols: RMT_SYMBOLS,
            trans_queue_depth: 1,
            ..Default::default()
        };
        config.flags.set_invert_out(u32::from(!level));
        let mut channel: sys::rmt_channel_handle_t = core::ptr::null_mut();
        let mut encoder: sys::rmt_encoder_handle_t = core::ptr::null_mut();
        let encoder_config = sys::rmt_copy_encoder_config_t::default();
        let mut transmit = sys::rmt_transmit_config_t::default();
        transmit.flags.set_eot_level(0);
        let timeout = i32::try_from(train_us / 1000 + 100).unwrap_or(i32::MAX);
        // SAFETY: filled configs and live outputs; `words` outlives the transmission, which is waited for before the
        // channel and the encoder are deleted.
        let sent = unsafe {
            check(sys::rmt_new_tx_channel(&config, &mut channel), "rmt_new_tx_channel")?;
            let sent = check(
                sys::rmt_new_copy_encoder(&encoder_config, &mut encoder),
                "rmt_new_copy_encoder",
            )
            .and_then(|()| check(sys::rmt_enable(channel), "rmt_enable"))
            .and_then(|()| {
                check(
                    sys::rmt_transmit(channel, encoder, words.as_ptr().cast(), words.len() * 4, &transmit),
                    "rmt_transmit",
                )
            })
            .and_then(|()| check(sys::rmt_tx_wait_all_done(channel, timeout), "rmt_tx_wait_all_done"));
            sys::rmt_disable(channel);
            sys::rmt_del_channel(channel);
            if !encoder.is_null() {
                sys::rmt_del_encoder(encoder);
            }
            sent
        };
        plain_output(gpio);
        float_pad(gpio, pull)?;
        sent.map(|()| train_us)
    }

    /// `pin count`: the wire's edges over `ms` (PCNT, accumulated past its 16 bits), rising, falling or both.
    pub fn count(&mut self, wire: u8, ms: u32, edge: &str) -> Result<i64, String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        let pull = self.floating(wire, index)?;
        let (rising, falling) = match edge {
            "rise" => (true, false),
            "fall" => (false, true),
            _ => (true, true),
        };
        let action = |counted: bool| {
            if counted {
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_INCREASE
            } else {
                sys::pcnt_channel_edge_action_t_PCNT_CHANNEL_EDGE_ACTION_HOLD
            }
        };
        const LIMIT: i32 = 30_000;
        let mut unit_config = sys::pcnt_unit_config_t {
            low_limit: -LIMIT,
            high_limit: LIMIT,
            ..Default::default()
        };
        unit_config.flags.set_accum_count(1);
        let channel_config = sys::pcnt_chan_config_t {
            edge_gpio_num: gpio,
            level_gpio_num: -1,
            ..Default::default()
        };
        let mut unit: sys::pcnt_unit_handle_t = core::ptr::null_mut();
        let mut channel: sys::pcnt_channel_handle_t = core::ptr::null_mut();
        let mut edges = 0;
        // SAFETY: filled configs and live outputs; the unit and channel are deleted before return.
        let counted = unsafe {
            check(sys::pcnt_new_unit(&unit_config, &mut unit), "pcnt_new_unit")?;
            let counted = check(
                sys::pcnt_new_channel(unit, &channel_config, &mut channel),
                "pcnt_new_channel",
            )
            .and_then(|()| {
                check(
                    sys::pcnt_channel_set_edge_action(channel, action(rising), action(falling)),
                    "pcnt_channel_set_edge_action",
                )
            })
            .and_then(|()| check(sys::pcnt_unit_add_watch_point(unit, LIMIT), "pcnt_unit_add_watch_point"))
            .and_then(|()| check(sys::pcnt_unit_enable(unit), "pcnt_unit_enable"))
            .and_then(|()| check(sys::pcnt_unit_clear_count(unit), "pcnt_unit_clear_count"))
            .and_then(|()| check(sys::pcnt_unit_start(unit), "pcnt_unit_start"))
            .map(|()| {
                std::thread::sleep(Duration::from_millis(u64::from(ms)));
                sys::pcnt_unit_get_count(unit, &mut edges);
                sys::pcnt_unit_stop(unit);
                sys::pcnt_unit_disable(unit);
            });
            if !channel.is_null() {
                sys::pcnt_del_channel(channel);
            }
            sys::pcnt_del_unit(unit);
            counted
        };
        float_pad(gpio, pull)?;
        counted.map(|()| i64::from(edges))
    }

    /// `pin measure`: the wire's levels over up to `ms`, at 12.5 ns ticks (levels up to 400 us), or at 1 us ticks (up
    /// to 32 ms) when the fine pass saw too little; the levels and the tick, ns.
    pub fn measure(&mut self, wire: u8, ms: u32) -> Result<(Vec<(bool, u32)>, f64), String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        let pull = self.floating(wire, index)?;
        let mut result = (Vec::new(), 12.5);
        for (resolution_hz, tick_ns, min_ns, max_ns) in
            [(80_000_000, 12.5, 50, 400_000), (1_000_000, 1000.0, 1000, 32_000_000)]
        {
            let received = receive(gpio, resolution_hz, min_ns, max_ns, ms);
            float_pad(gpio, pull)?;
            result = (received?, tick_ns);
            if result.0.len() >= 3 {
                break;
            }
        }
        Ok(result)
    }

    /// `pin loop`: a jumper from `from` to `to` checked by every layer, `to` floating: the levels, a 1 kHz 25 % PWM
    /// measured and counted, a 100 kHz PWM on the fine ticks, three 200 us low pulses (the receiver armed first), and
    /// with `analog` (when `to` is wire 8 or 9) its voltage at both levels. Both wires float after.
    ///
    /// Errors: the same wire twice, a wire that is none, or a peripheral that refused.
    pub fn loop_back(
        &mut self,
        from: u8,
        to: u8,
        analog: Option<&mut dyn FnMut() -> Option<i32>>,
    ) -> Result<Vec<Check>, String> {
        self.settle();
        if from == to {
            return Err("from= and to= are two wires, joined by the jumper".into());
        }
        let (to_gpio, _) = wire_pin(to)?;
        wire_pin(from)?;
        self.float(from, Pull::None)?;
        self.float(to, Pull::None)?;
        let mut checks = Vec::new();
        self.set(from, false)?;
        let low = self.get(to)?;
        self.set(from, true)?;
        let high = self.get(to)?;
        checks.push(Check {
            name: "level",
            pass: !low && high,
            seen: format!("{}{}", u8::from(low), u8::from(high)),
        });
        self.float(from, Pull::None)?;
        self.pwm(from, pwm_plan(1000, Some(250), None)?)?;
        let (levels, tick) = self.measure(to, 200)?;
        let wave = waveform(&levels, tick);
        let hz = wave.and_then(|wave| wave.frequency_hz()).unwrap_or(0.0);
        let duty = wave.and_then(|wave| wave.duty_permille()).unwrap_or(0.0);
        checks.push(Check {
            name: "pwm",
            pass: (hz - 1000.0).abs() < 10.0 && (duty - 250.0).abs() < 5.0,
            seen: format!("{hz:.1}Hz/{duty:.1}"),
        });
        let edges = self.count(to, 500, "rise")?;
        checks.push(Check {
            name: "count",
            pass: (edges - 500).abs() <= 2,
            seen: format!("{edges}/500ms"),
        });
        self.pwm(from, pwm_plan(100_000, Some(500), None)?)?;
        let (levels, tick) = self.measure(to, 200)?;
        let fast = waveform(&levels, tick)
            .and_then(|wave| wave.frequency_hz())
            .unwrap_or(0.0);
        checks.push(Check {
            name: "fast",
            pass: (fast - 100_000.0).abs() < 1000.0 && tick < 13.0,
            seen: format!("{fast:.0}Hz@{tick}ns"),
        });
        self.pwm_off(from)?;
        let receiver = Receiver::arm(to_gpio, PULSE_TICK_HZ, 1000, 1_000_000)?;
        let sent = self.pulse(from, false, 200, 3, 100);
        let received = receiver.finish(50);
        float_pad(to_gpio, Pull::None)?;
        sent?;
        let lows: Vec<u32> = received?
            .iter()
            .filter(|(level, _)| !level)
            .map(|(_, ticks)| *ticks)
            .collect();
        checks.push(Check {
            name: "pulse",
            pass: lows.len() == 3 && lows.iter().all(|ticks| ticks.abs_diff(200) <= 3),
            seen: format!("{}x{}us", lows.len(), lows.first().copied().unwrap_or(0)),
        });
        if let Some(read) = analog {
            self.set(from, true)?;
            let high_mv = self.analog(to, &mut *read)?.unwrap_or(-1);
            self.set(from, false)?;
            let low_mv = self.analog(to, &mut *read)?.unwrap_or(-1);
            checks.push(Check {
                name: "analog",
                pass: high_mv > 3000 && (0..200).contains(&low_mv),
                seen: format!("{low_mv}mV/{high_mv}mV"),
            });
        }
        self.float(from, Pull::None)?;
        self.float(to, Pull::None)?;
        Ok(checks)
    }

    /// `pin analog` (wires 8, 9): the pad readied for ADC1 (the reading is the senses'), then floating as it was.
    pub fn analog<T>(&mut self, wire: u8, read: impl FnOnce() -> T) -> Result<T, String> {
        self.settle();
        let (gpio, index) = wire_pin(wire)?;
        let pull = self.floating(wire, index)?;
        let value = read();
        float_pad(gpio, pull)?;
        Ok(value)
    }
}

/// The symbols a reception's first notice held, copied in the interrupt: with partial reception on, IDF reuses the
/// buffer from its start as the line goes on, so the buffer itself cannot be read after.
static COPIED: [AtomicU32; RMT_SYMBOLS] = [const { AtomicU32::new(0) }; RMT_SYMBOLS];

/// The RMT reception's end: its symbol count, set by the interrupt.
static RECEIVED: AtomicUsize = AtomicUsize::new(0);

/// The RMT reception ended.
static DONE: AtomicBool = AtomicBool::new(false);

/// The RMT's "received" interrupt callback: the first notice's symbols copied, its count, the end; later notices (a
/// steady line keeps filling the buffer) are ignored.
unsafe extern "C" fn received(
    _channel: sys::rmt_channel_handle_t,
    event: *const sys::rmt_rx_done_event_data_t,
    _context: *mut c_void,
) -> bool {
    if DONE.load(Ordering::Acquire) {
        return false;
    }
    // SAFETY: IDF hands a live event, whose symbols are valid for the call's length.
    let (symbols, count) = unsafe {
        (
            (*event).received_symbols.cast::<u32>(),
            (*event).num_symbols.min(RMT_SYMBOLS),
        )
    };
    for (index, slot) in COPIED.iter().enumerate().take(count) {
        // SAFETY: `index` < `count`, inside the event's symbols.
        slot.store(unsafe { symbols.add(index).read() }, Ordering::Relaxed);
    }
    RECEIVED.store(count, Ordering::Relaxed);
    DONE.store(true, Ordering::Release);
    false
}

/// One RMT reception at 12.5 ns ticks on `gpio` while another peripheral drives it (the test port's SCL, SPI's
/// lines): the receiver armed, the pad given back to `out_signal`, open-drain (I2C) or push-pull (SPI) (IDF 5.3's
/// receiver makes it input-only and reconnects the plain GPIO output), `during` run, the levels waited up to `ms`
/// for. IDF's teardown resets the pad after: the peripheral must make its pin again.
///
/// Errors: the RMT or the pad refused.
pub(crate) fn receive_around(
    gpio: i32,
    out_signal: u32,
    open_drain: bool,
    ms: u32,
    during: impl FnOnce(),
) -> Result<Vec<(bool, u32)>, String> {
    let receiver = Receiver::arm(gpio, 80_000_000, 50, 400_000)?;
    let mode = if open_drain {
        sys::gpio_mode_t_GPIO_MODE_INPUT_OUTPUT_OD
    } else {
        sys::gpio_mode_t_GPIO_MODE_INPUT_OUTPUT
    };
    // SAFETY: the pad back to its peripheral, its pull-up off (the board's resistors hold the line).
    unsafe {
        check(sys::gpio_set_direction(gpio, mode), "gpio_set_direction")?;
        check(sys::gpio_pullup_dis(gpio), "gpio_pullup_dis")?;
        sys::esp_rom_gpio_connect_out_signal(gpio as u32, out_signal, false, false);
    }
    during();
    receiver.finish(ms)
}

/// One RMT reception on `gpio` at `resolution_hz`, waiting up to `ms`: the levels received (none when nothing ended
/// the reception in time: a steady line).
fn receive(gpio: i32, resolution_hz: u32, min_ns: u32, max_ns: u32, ms: u32) -> Result<Vec<(bool, u32)>, String> {
    Receiver::arm(gpio, resolution_hz, min_ns, max_ns)?.finish(ms)
}

/// An RMT reception armed: it records from the next edge until a level outlasts its idle threshold.
struct Receiver {
    /// The RX channel.
    channel: sys::rmt_channel_handle_t,
    /// The symbols' landing place, alive until the channel is disabled.
    buffer: Vec<u32>,
}

impl Receiver {
    /// Arms a reception on `gpio`.
    fn arm(gpio: i32, resolution_hz: u32, min_ns: u32, max_ns: u32) -> Result<Receiver, String> {
        let config = sys::rmt_rx_channel_config_t {
            gpio_num: gpio,
            clk_src: sys::soc_periph_rmt_clk_src_t_RMT_CLK_SRC_DEFAULT,
            resolution_hz,
            mem_block_symbols: RMT_SYMBOLS,
            ..Default::default()
        };
        let callbacks = sys::rmt_rx_event_callbacks_t {
            on_recv_done: Some(received),
        };
        let mut receive_config = sys::rmt_receive_config_t {
            signal_range_min_ns: min_ns,
            signal_range_max_ns: max_ns,
            ..Default::default()
        };
        // a steady line (a PWM) never idles: the full buffer is the notice
        receive_config.flags.set_en_partial_rx(1);
        let mut receiver = Receiver {
            channel: core::ptr::null_mut(),
            buffer: vec![0u32; RMT_SYMBOLS],
        };
        DONE.store(false, Ordering::Release);
        // SAFETY: filled configs and live outputs; the buffer lives in the receiver, whose finish (or drop) disables
        // the channel before the buffer goes.
        unsafe {
            check(
                sys::rmt_new_rx_channel(&config, &mut receiver.channel),
                "rmt_new_rx_channel",
            )?;
            check(
                sys::rmt_rx_register_event_callbacks(receiver.channel, &callbacks, core::ptr::null_mut()),
                "rmt_rx_register_event_callbacks",
            )?;
            check(sys::rmt_enable(receiver.channel), "rmt_enable")?;
            check(
                sys::rmt_receive(
                    receiver.channel,
                    receiver.buffer.as_mut_ptr().cast(),
                    receiver.buffer.len() * 4,
                    &receive_config,
                ),
                "rmt_receive",
            )?;
        }
        Ok(receiver)
    }

    /// Waits up to `ms` for the reception's end; the levels (none if it did not end).
    fn finish(self, ms: u32) -> Result<Vec<(bool, u32)>, String> {
        let deadline = Instant::now() + Duration::from_millis(u64::from(ms));
        while !DONE.load(Ordering::Acquire) && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        if !DONE.load(Ordering::Acquire) {
            return Ok(Vec::new());
        }
        let count = RECEIVED.load(Ordering::Relaxed);
        let words: Vec<u32> = COPIED
            .iter()
            .take(count)
            .map(|slot| slot.load(Ordering::Relaxed))
            .collect();
        Ok(levels(&words))
    }
}

impl Drop for Receiver {
    fn drop(&mut self) {
        if !self.channel.is_null() {
            // SAFETY: the channel this receiver made; disabled first, so nothing writes the buffer after.
            unsafe {
                sys::rmt_disable(self.channel);
                sys::rmt_del_channel(self.channel);
            }
        }
    }
}
