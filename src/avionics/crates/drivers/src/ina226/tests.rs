//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Unit tests of the INA226 port beyond its golden fixture (tests/golden_ina226.rs): the conversions at their edges,
//! the re-arm's preconditions, and the settings.

use super::{ADDRESS, Ina226, Measurement, Settings, alert_limit, calibration};
use crate::device::{Device, Fault};
use crate::mock::MockBus;
use serde_json::json;

/// A monitor with these settings.
fn monitor(config: serde_json::Value, alert_wired: bool) -> Ina226 {
    Ina226::new(&Settings::from_config(&config, alert_wired))
}

/// Script a healthy setup: the die id, CONFIGURATION, CALIBRATION 3355.
fn healthy_setup(mock: &MockBus) {
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x60])
        .expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x0D, 0x1B]);
}

#[test]
fn conversions_floor_like_python() {
    let power = monitor(json!({}), false);
    assert_eq!(
        power.convert(0x0F95, -1, 1),
        Measurement {
            voltage_mv: 4986,
            current_ma: -1,
            power_mw: 0
        }
    );
    assert_eq!(power.convert(65535, -32768, 65535).current_ma, -5000);
    // NEGATIVE: a 64-bit product never wraps and an absurd full scale saturates instead of overflowing
    let absurd = monitor(json!({"max_current_ma": 1_000_000_000_000_i64}), false);
    assert_eq!(absurd.convert(0, 32767, 65535).power_mw, i32::MAX);
}

#[test]
fn the_calibration_and_the_alert_limit_at_their_edges() {
    assert_eq!(calibration(2561, 1), Some(65510));
    assert_eq!(calibration(2560, 1), None, "65536 does not fit the register");
    assert_eq!(calibration(0, 10), None);
    assert_eq!(calibration(-5000, 10), None);
    assert_eq!(
        calibration(i64::MAX, i64::MAX),
        Some(0),
        "plan B's integers never overflow: the quotient is 0"
    );
    assert_eq!(alert_limit(3000, 10), Some(12000));
    assert_eq!(alert_limit(16384, 10), None);
    // NEGATIVE: the limit is signed: past +81.92 mV (0x7FFF) it would read negative and hold the ALERT for good
    assert_eq!(alert_limit(8191, 10), Some(32764));
    assert_eq!(alert_limit(8192, 10), None);
    assert_eq!(alert_limit(1137, 100), None, "proper's 1 A servo trip on 0.1 Ohm");
    assert_eq!(alert_limit(-1, 10), None);
}

#[test]
fn a_rearm_before_any_setup_is_refused() {
    // NEGATIVE: there is no calibration to restore, so nothing is written
    let mock = MockBus::new();
    let outcome = monitor(json!({}), false).rearm(&mut mock.clone(), &mut mock.delay());
    assert_eq!(outcome, Err(Fault::Configuration));
    mock.done();
}

#[test]
fn rearm_writes_the_calibration_setup_wrote() {
    let mock = MockBus::new();
    healthy_setup(&mock);
    let mut power = monitor(json!({}), false);
    power.setup(&mut mock.clone(), &mut mock.delay()).expect("setup");
    assert_eq!(power.calibration(), Some(3355));
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x0D, 0x1B]);
    power.rearm(&mut mock.clone(), &mut mock.delay()).expect("rearm");
    mock.done();
}

#[test]
fn a_failed_alert_leaves_the_monitor_polling() {
    let mock = MockBus::new();
    healthy_setup(&mock);
    mock.expect_write(ADDRESS, &[0x07, 0x2E, 0xE0]).then_fail();
    let mut power = monitor(json!({"alert_ma": 3000}), true);
    assert_eq!(power.setup(&mut mock.clone(), &mut mock.delay()), Ok(()));
    assert_eq!(power.alert_ma(), 0, "poll only: no trip is reported");
    // the re-arm then restores the two plan B restored, and no alert
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x0D, 0x1B]);
    power.rearm(&mut mock.clone(), &mut mock.delay()).expect("rearm");
    mock.done();
}

/// Set a monitor up with the alert armed at 3000 mA (ALERT LIMIT 12000 = 0x2EE0, MASK/ENABLE SOL), then script the
/// re-arm's CONFIGURATION write.
fn armed_monitor(mock: &MockBus) -> Ina226 {
    healthy_setup(mock);
    mock.expect_write(ADDRESS, &[0x07, 0x2E, 0xE0])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    let mut power = monitor(json!({"alert_ma": 3000}), true);
    power.setup(&mut mock.clone(), &mut mock.delay()).expect("setup");
    assert_eq!(power.alert_ma(), 3000);
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27]);
    power
}

#[test]
fn a_rearm_whose_calibration_naks_is_reported() {
    // NEGATIVE: a CALIBRATION that silently failed to restore reads every current and power wrong, not absent
    let mock = MockBus::new();
    healthy_setup(&mock);
    let mut power = monitor(json!({}), false);
    power.setup(&mut mock.clone(), &mut mock.delay()).expect("setup");
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x0D, 0x1B])
        .then_fail();
    let outcome = power.rearm(&mut mock.clone(), &mut mock.delay());
    assert!(matches!(outcome, Err(Fault::Bus(_))), "{outcome:?}");
    mock.done();
}

#[test]
fn a_rearm_whose_alert_limit_naks_is_reported_and_writes_no_mask() {
    // NEGATIVE: the trip did not restore, so the SOL mask is not armed over a limit of 0
    let mock = MockBus::new();
    let mut power = armed_monitor(&mock);
    mock.expect_write(ADDRESS, &[0x05, 0x0D, 0x1B])
        .expect_write(ADDRESS, &[0x07, 0x2E, 0xE0])
        .then_fail();
    let outcome = power.rearm(&mut mock.clone(), &mut mock.delay());
    assert!(matches!(outcome, Err(Fault::Bus(_))), "{outcome:?}");
    mock.done();
}

#[test]
fn a_rearm_whose_mask_naks_is_reported() {
    // NEGATIVE: the alert stays disarmed after the general call, which the owner must hear about
    let mock = MockBus::new();
    let mut power = armed_monitor(&mock);
    mock.expect_write(ADDRESS, &[0x05, 0x0D, 0x1B])
        .expect_write(ADDRESS, &[0x07, 0x2E, 0xE0])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00])
        .then_fail();
    let outcome = power.rearm(&mut mock.clone(), &mut mock.delay());
    assert!(matches!(outcome, Err(Fault::Bus(_))), "{outcome:?}");
    mock.done();
}

#[test]
fn a_scaling_number_that_is_not_an_integer_fails_setup_after_the_configuration() {
    // NEGATIVE: plan B's struct.pack refused the float CALIBRATION; calibrating for the default 10 mOhm instead
    // would read ~4 % wrong without a word. 10.0 is a float to struct.pack too
    for block in [
        json!({"shunt_mohms": 10.4}),
        json!({"shunt_mohms": 10.0}),
        json!({"max_current_ma": 5000.5}),
        json!({"max_current_ma": "5000"}),
        json!({"shunt_mohms": null}),
    ] {
        let settings = Settings::from_config(&block, false);
        assert!(!settings.scaling_is_integer, "{block}");
        let mock = MockBus::new();
        mock.expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x60])
            .expect_write(ADDRESS, &[0x00, 0x43, 0x27]);
        let mut power = Ina226::new(&settings);
        let outcome = power.setup(&mut mock.clone(), &mut mock.delay());
        assert_eq!(outcome, Err(Fault::Configuration), "{block}");
        assert_eq!(power.calibration(), None, "{block}");
        mock.done();
    }
    // positive: an integer, or no key at all, calibrates
    assert!(Settings::from_config(&json!({"shunt_mohms": 2, "max_current_ma": 20000}), false).scaling_is_integer);
    assert!(Settings::from_config(&json!({}), false).scaling_is_integer);
}

#[test]
fn a_fractional_alert_trip_polls_only() {
    // NEGATIVE: plan B's alert block failed its pack and fell back to polling; no trip is armed or reported
    let settings = Settings::from_config(&json!({"alert_ma": 2500.5}), true);
    assert_eq!(settings.alert_ma, None);
    assert!(settings.scaling_is_integer, "the monitor itself still calibrates");
    let mock = MockBus::new();
    healthy_setup(&mock);
    let mut power = Ina226::new(&settings);
    assert_eq!(power.setup(&mut mock.clone(), &mut mock.delay()), Ok(()));
    assert_eq!(power.alert_ma(), 0);
    mock.done();
}

#[test]
fn settings_take_plan_b_s_defaults() {
    let defaults = Settings::from_config(&json!({}), false);
    assert_eq!(
        (
            defaults.address,
            defaults.period_ms,
            defaults.shunt_mohms,
            defaults.max_current_ma,
            defaults.alert_ma
        ),
        (0x40, 100, 10, 5000, None)
    );
    assert_eq!(Settings::from_config(&json!({}), true).alert_ma, Some(3000));
    // NEGATIVE: an alert trip with no pin wired arms nothing
    assert_eq!(Settings::from_config(&json!({"alert_ma": 2000}), false).alert_ma, None);
}

#[test]
fn either_die_revision_is_an_ina226() {
    // POSITIVE: both of TI's dies (0x2260 USA or Japan, 0x2261 USA) pass
    for die in [0x2260u16, 0x2261] {
        let mock = MockBus::new();
        mock.expect_write_read(ADDRESS, &[0xFF], &die.to_be_bytes());
        assert_eq!(monitor(json!({}), false).identify(&mut mock.clone()), Ok(()));
        mock.done();
    }
    // NEGATIVE: the INA260's device bits differ (0x2270), so it is still refused
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x70]);
    assert_eq!(
        monitor(json!({}), false).identify(&mut mock.clone()),
        Err(Fault::Identity {
            expected: 0x2260,
            read: 0x2270
        })
    );
    mock.done();
}

#[test]
fn a_wrong_die_is_named() {
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x54, 0x49]);
    let outcome = monitor(json!({}), false).identify(&mut mock.clone());
    assert_eq!(
        outcome,
        Err(Fault::Identity {
            expected: 0x2260,
            read: 0x5449
        })
    );
    mock.done();
}

#[test]
fn the_current_in_microamps_keeps_the_register_s_resolution() {
    // proper's R100 at 819 mA full scale: one LSB is 24.99 uA, floored as the milliamps are
    let proper = monitor(json!({"shunt_mohms": 100, "max_current_ma": 819}), false);
    assert_eq!(proper.convert_current_ua(1), 24);
    assert_eq!(
        proper.convert_current_ua(40),
        999,
        "1 mA reads 999 uA, not the 0 mA read() floors it to"
    );
    assert_eq!(proper.convert_current_ua(0), 0);
    assert_eq!(
        proper.convert_current_ua(-1),
        -25,
        "floored toward minus, as Python's //"
    );
    assert_eq!(proper.convert_current_ua(i16::MAX), 818_975);
    assert_eq!(
        proper.convert(0, 40, 0).current_ma,
        0,
        "the milliamp channel is unchanged"
    );
    // NEGATIVE: an absurd full scale saturates instead of overflowing
    let absurd = monitor(json!({"max_current_ma": 1_000_000_000_000_i64}), false);
    assert_eq!(absurd.convert_current_ua(i16::MAX), i32::MAX);
}

#[test]
fn the_current_in_microamps_is_one_read_of_the_current_register() {
    let proper = monitor(json!({"shunt_mohms": 100, "max_current_ma": 819}), false);
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0x04], &[0x00, 0x48]);
    assert_eq!(proper.current_ua(&mut mock.clone()).ok(), Some(1799), "72 LSB: 1.8 mA");
    mock.done();
    // NEGATIVE: a NAK is the bus's fault, reported
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0x04], &[0x00, 0x00]).then_fail();
    let outcome = proper.current_ua(&mut mock.clone());
    assert!(matches!(outcome, Err(Fault::Bus(_))), "{outcome:?}");
    mock.done();
}

/// proper's monitor, set up without an alert: R100 at 819 mA, CALIBRATION 2048.
fn proper_monitor(mock: &MockBus) -> Ina226 {
    let mut power = monitor(json!({"shunt_mohms": 100, "max_current_ma": 819}), false);
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x60])
        .expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x08, 0x00]);
    power.setup(&mut mock.clone(), &mut mock.delay()).expect("setup");
    power
}

#[test]
fn an_alert_armed_while_running_is_kept_for_the_rearm() {
    let mock = MockBus::new();
    let mut power = proper_monitor(&mock);
    assert_eq!(power.alert_ma(), 0, "no alert at setup");
    // 150 mA on 100 mOhm: 15 mV, 6000 LSB of 2.5 uV
    mock.expect_write(ADDRESS, &[0x07, 0x17, 0x70])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    power.arm(&mut mock.clone(), 150).expect("armed");
    assert_eq!(power.alert_ma(), 150);
    // moved to 5 mA: 200 LSB
    mock.expect_write(ADDRESS, &[0x07, 0x00, 0xC8])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    power.arm(&mut mock.clone(), 5).expect("moved");
    assert_eq!(power.alert_ma(), 5);
    // a general call later: the re-arm restores the moved trip
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x08, 0x00])
        .expect_write(ADDRESS, &[0x07, 0x00, 0xC8])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    power.rearm(&mut mock.clone(), &mut mock.delay()).expect("rearm");
    mock.done();
}

#[test]
fn an_alert_that_does_not_fit_or_fails_leaves_the_alert_as_it_was() {
    let mock = MockBus::new();
    let mut power = proper_monitor(&mock);
    // NEGATIVE: 1000 A on 100 mOhm is past the register: nothing is written
    let outcome = power.arm(&mut mock.clone(), 1_000_000);
    assert!(matches!(outcome, Err(Fault::Configuration)), "{outcome:?}");
    // NEGATIVE: a NAK on the mask: reported, and the trip not taken as armed
    mock.expect_write(ADDRESS, &[0x07, 0x17, 0x70])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00])
        .then_fail();
    let outcome = power.arm(&mut mock.clone(), 150);
    assert!(matches!(outcome, Err(Fault::Bus(_))), "{outcome:?}");
    assert_eq!(power.alert_ma(), 0);
    mock.done();
}

/// The fleet's monitor (TMS-8: 10 mOhm, 5 A, the trip at 3 A on a wired ALERT) after a healthy setup.
fn fleet_monitor(mock: &MockBus) -> Ina226 {
    let mut power = monitor(
        json!({"shunt_mohms": 10, "max_current_ma": 5000, "alert_ma": 3000}),
        true,
    );
    healthy_setup(mock);
    // the trip: 3000 mA x 10 mOhm = 30 mV = 12000 LSBs of 2.5 uV (0x2EE0), then SOL
    mock.expect_write(ADDRESS, &[0x07, 0x2E, 0xE0])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    power.setup(&mut mock.clone(), &mut mock.delay()).unwrap();
    power
}

#[test]
fn the_register_self_test_reads_the_ids_and_the_writes_back() {
    let mock = MockBus::new();
    let power = fleet_monitor(&mock);
    mock.expect_write_read(ADDRESS, &[0xFE], &[0x54, 0x49])
        .expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x61])
        .expect_write_read(ADDRESS, &[0x00], &[0x43, 0x27])
        .expect_write_read(ADDRESS, &[0x05], &[0x0D, 0x1B]);
    let tested = power.self_test(&mut mock.clone()).unwrap();
    mock.done();
    assert!(tested.failures().is_empty(), "{:?}", tested.failures());
    // NEGATIVE: another maker, a calibration lost (a general call), a configuration that did not take
    let wrong = super::SelfTest {
        manufacturer: 0x0000,
        calibration: 0,
        configuration: 0x4127,
        ..tested
    };
    assert_eq!(
        wrong.failures(),
        ["maker 0000, not ti", "config reads 4127", "calibration reads 0000"]
    );
}

/// Script the ALERT test with the line answering `levels` (idle, forced, released).
fn script_alert_test(mock: &MockBus, levels: [bool; 3]) {
    mock.expect_write(ADDRESS, &[0x06, 0x00, 0x00])
        .expect_write_read(ADDRESS, &[0x06], &[0x00, 0x00])
        .expect_level(levels[0])
        .expect_write(ADDRESS, &[0x07, 0x7F, 0xFF])
        .expect_write(ADDRESS, &[0x06, 0x10, 0x00])
        .expect_delay_ms(20)
        .expect_level(levels[1])
        .expect_write(ADDRESS, &[0x06, 0x00, 0x00])
        .expect_write_read(ADDRESS, &[0x06], &[0x00, 0x08])
        .expect_level(levels[2]);
}

#[test]
fn the_alert_line_is_forced_low_and_let_go_and_the_trip_armed_again() {
    let mock = MockBus::new();
    let mut power = fleet_monitor(&mock);
    script_alert_test(&mock, [true, false, true]);
    // the over-current trip as setup armed it
    mock.expect_write(ADDRESS, &[0x07, 0x2E, 0xE0])
        .expect_write(ADDRESS, &[0x06, 0x80, 0x00]);
    let tested = power
        .alert_test(&mut mock.clone(), &mut mock.delay(), &mut mock.pin())
        .unwrap();
    mock.done();
    assert!(tested.failures().is_empty(), "{:?}", tested.failures());
}

#[test]
fn a_dead_or_unwired_alert_line_is_named_and_an_unarmed_alert_is_left_off() {
    // NEGATIVE: never low (no wire, or a dead output), stuck low, low for good once forced
    let line = |idle, forced, released| super::AlertTest { idle, forced, released };
    assert_eq!(line(true, true, true).failures(), ["alert never low (wired?)"]);
    assert_eq!(line(false, false, false).failures(), ["alert stuck low"]);
    assert_eq!(line(true, false, false).failures(), ["alert stays low"]);
    // a monitor with no ALERT pin: the test runs, then leaves the alert off and its limit 0
    let mock = MockBus::new();
    let mut power = monitor(json!({}), false);
    healthy_setup(&mock);
    power.setup(&mut mock.clone(), &mut mock.delay()).unwrap();
    script_alert_test(&mock, [true, true, true]);
    mock.expect_write(ADDRESS, &[0x06, 0x00, 0x00])
        .expect_write(ADDRESS, &[0x07, 0x00, 0x00]);
    let tested = power
        .alert_test(&mut mock.clone(), &mut mock.delay(), &mut mock.pin())
        .unwrap();
    mock.done();
    assert_eq!(tested.failures(), ["alert never low (wired?)"]);
}

#[test]
fn a_disarmed_alert_stays_off_through_a_rearm() {
    let mock = MockBus::new();
    let mut power = fleet_monitor(&mock);
    mock.expect_write(ADDRESS, &[0x06, 0x00, 0x00])
        .expect_write(ADDRESS, &[0x07, 0x00, 0x00]);
    power.disarm(&mut mock.clone()).unwrap();
    assert_eq!(power.alert_ma(), 0);
    // the re-arm writes the configuration and the calibration, and no alert
    mock.expect_write(ADDRESS, &[0x00, 0x43, 0x27])
        .expect_write(ADDRESS, &[0x05, 0x0D, 0x1B]);
    power.rearm(&mut mock.clone(), &mut mock.delay()).unwrap();
    mock.done();
    // NEGATIVE: a refused write is a bus fault
    let mock = MockBus::new();
    let mut power = fleet_monitor(&mock);
    mock.expect_write(ADDRESS, &[0x06, 0x00, 0x00]).then_fail();
    assert!(matches!(power.disarm(&mut mock.clone()), Err(Fault::Bus(_))));
    mock.done();
}
