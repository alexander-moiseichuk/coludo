//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The INA3221's unit tests: the 12-bit-and-sign registers in both signs and the current from the shunt, the setup
//! that refuses an INA226 at the shared address, the six-read channel order, the register self-test and the CRITICAL
//! line test with its restore, each with the case that must fail.

use super::{ADDRESS, CONFIGURATION, Channel, CriticalTest, DEFAULT_SHUNT_MOHMS, Ina3221, SelfTest};
use crate::device::{Device, Fault};
use crate::mock::MockBus;

/// A monitor at the default address with the module's 0.1 Ohm shunts.
fn monitor() -> Ina3221 {
    Ina3221::new(ADDRESS, DEFAULT_SHUNT_MOHMS)
}

#[test]
fn the_registers_are_twelve_bits_and_a_sign_and_the_current_is_the_shunt_over_its_ohms() {
    // 0x0FA0 >> 3 = 500 steps: 20 000 uV, 200 mA on 0.1 Ohm; 0x2710 >> 3 = 1250 steps: 10 000 mV
    assert_eq!(
        monitor().convert(0x0FA0, 0x2710),
        Channel {
            bus_mv: 10_000,
            shunt_uv: 20_000,
            current_ma: 200
        }
    );
    // NEGATIVE: a reversed current keeps its sign (0xFFF8 is one step under zero) and floors, not truncates
    assert_eq!(
        monitor().convert(0xFFF8, 0),
        Channel {
            bus_mv: 0,
            shunt_uv: -40,
            current_ma: -1
        }
    );
    // the low three bits are not part of the value
    assert_eq!(monitor().convert(0x0FA7, 0x2717), monitor().convert(0x0FA0, 0x2710));
}

#[test]
fn setup_checks_the_die_and_writes_the_configuration() {
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x32, 0x20])
        .expect_write(ADDRESS, &[0x00, 0x73, 0x27]);
    monitor().setup(&mut mock.clone(), &mut mock.delay()).unwrap();
    mock.done();
    // NEGATIVE: an INA226 answers the same address and maker: refused on its die, nothing written
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0xFF], &[0x22, 0x60]);
    assert_eq!(
        monitor().setup(&mut mock.clone(), &mut mock.delay()),
        Err(Fault::Identity {
            expected: 0x3220,
            read: 0x2260
        })
    );
    mock.done();
}

#[test]
fn a_read_is_each_channel_s_shunt_then_bus() {
    let mock = MockBus::new();
    for (shunt, bus_voltage) in [(0x01u8, 0x02u8), (0x03, 0x04), (0x05, 0x06)] {
        mock.expect_write_read(ADDRESS, &[shunt], &[0x00, 0x28])
            .expect_write_read(ADDRESS, &[bus_voltage], &[0x13, 0x88]);
    }
    let channels = monitor().read(&mut mock.clone()).unwrap();
    mock.done();
    // 0x0028 >> 3 = 5 steps: 200 uV, 2 mA; 0x1388 >> 3 = 625 steps: 5000 mV
    assert!(channels.iter().all(|channel| *channel
        == Channel {
            bus_mv: 5000,
            shunt_uv: 200,
            current_ma: 2
        }));
}

#[test]
fn the_register_self_test_names_another_maker_die_or_configuration() {
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0xFE], &[0x54, 0x49])
        .expect_write_read(ADDRESS, &[0xFF], &[0x32, 0x20])
        .expect_write_read(ADDRESS, &[0x00], &CONFIGURATION.to_be_bytes());
    let tested = monitor().self_test(&mut mock.clone()).unwrap();
    mock.done();
    assert!(tested.failures().is_empty(), "{:?}", tested.failures());
    // NEGATIVE: the reset configuration (a general call since setup), an INA226's die, another maker
    let wrong = SelfTest {
        manufacturer: 0x0000,
        die: 0x2260,
        configuration: 0x7127,
    };
    assert_eq!(
        wrong.failures(),
        ["maker 0000, not ti", "die 2260", "config reads 7127"]
    );
}

/// Script the CRITICAL test with the line answering `levels` (idle, forced, released).
fn script_critical_test(mock: &MockBus, levels: [bool; 3]) {
    mock.expect_write_read(ADDRESS, &[0x0F], &[0x00, 0x02])
        .expect_level(levels[0])
        .expect_write(ADDRESS, &[0x07, 0x80, 0x00])
        .expect_delay_ms(60)
        .expect_level(levels[1])
        .expect_write(ADDRESS, &[0x07, 0x7F, 0xF8])
        .expect_delay_ms(60)
        .expect_write_read(ADDRESS, &[0x0F], &[0x02, 0x02])
        .expect_level(levels[2]);
}

#[test]
fn the_critical_line_is_forced_low_by_channel_one_s_limit_and_let_go() {
    let mock = MockBus::new();
    script_critical_test(&mock, [true, false, true]);
    mock.expect_write(ADDRESS, &[0x07, 0x7F, 0xF8]);
    let tested = monitor()
        .critical_test(&mut mock.clone(), &mut mock.delay(), &mut mock.pin())
        .unwrap();
    mock.done();
    assert!(tested.failures().is_empty(), "{:?}", tested.failures());
}

#[test]
fn a_dead_or_unwired_critical_line_is_named_and_the_limit_restored_after_a_failure() {
    // NEGATIVE: never low (no wire), stuck low, low for good once forced
    let line = |idle, forced, released| CriticalTest { idle, forced, released };
    assert_eq!(line(true, true, true).failures(), ["critical never low (wired?)"]);
    assert_eq!(line(false, false, false).failures(), ["critical stuck low"]);
    assert_eq!(line(true, false, false).failures(), ["critical stays low"]);
    // the forcing write fails: the limit is written back to its top all the same
    let mock = MockBus::new();
    mock.expect_write_read(ADDRESS, &[0x0F], &[0x00, 0x02])
        .expect_level(true)
        .expect_write(ADDRESS, &[0x07, 0x80, 0x00])
        .then_fail()
        .expect_write(ADDRESS, &[0x07, 0x7F, 0xF8]);
    assert!(matches!(
        monitor().critical_test(&mut mock.clone(), &mut mock.delay(), &mut mock.pin()),
        Err(Fault::Bus(_))
    ));
    mock.done();
}
