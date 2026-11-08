//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! coludo_bench on the RP2350 (doc/benches/coludo): its Cortex-M33 cores, no OS and no std. The portable suite runs
//! (cpu, memory over the SRAM, codec); the flight code does not -- its crates need std, and making them no_std is the
//! defeaturing step a cheaper board needs. One run, two stages, as on the ESP32s:
//!  1. the probe (src/probe.rs): the chip and package, the cores' ID registers, the RAM, the flash's XIP mode, the
//!     clock, the thermometer;
//!  2. the performance, with the code built as Cargo says (`meta;target_features`, `probe;dcp_f64_in_code`): the suite,
//!     the flash (src/storage.rs), then the timings (src/timing.rs), between two die temperatures.
//!
//! The console is USB CDC (src/console.rs); the result set is dumped, then again every 30 s, for tools/coludo_bench.py.
//! Build with `cargo build --release` here; flash with ./flash.sh (a UF2 onto the BOOTSEL drive).

#![no_std]
#![no_main]

extern crate alloc;

mod console;
mod guard;
mod probe;
mod storage;
mod timing;

use core::mem::MaybeUninit;

use coludo_bench::{Clock, Report, SUITE_VERSION, codec, cpu, memory};
use cortex_m::peripheral::DWT;
use embedded_alloc::LlffHeap as Heap;
use rp235x_hal as hal;

use hal::Clock as _;
use hal::pac;

use console::micros;

#[global_allocator]
static HEAP: Heap = Heap::empty();

/// Tells the bootrom this is a secure Arm executable.
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// The crystal: 12 MHz, as on the Pico 2 and the RP2350B boards here.
const XTAL_FREQ_HZ: u32 = 12_000_000;

/// The heap the suite's lines, samples and buffers live on.
const HEAP_BYTES: usize = 112 << 10;

/// The SRAM the memory group measures, 32-bit words.
const SRAM_WORDS: usize = (256 << 10) / 4;

/// That SRAM.
static mut SRAM: [u32; SRAM_WORDS] = [0; SRAM_WORDS];

/// How often the closing dump repeats, µs.
const DUMP_EVERY_US: u32 = 30_000_000;

/// The suite's clock: the DWT cycle counter (the core clock), or TIMER0's µs where it does not count.
struct Cycles {
    /// Its rate, Hz.
    hertz: u32,
    /// Whether TIMER0 stands in.
    fallback: bool,
}

impl Cycles {
    /// The cycle counter calibrated against TIMER0 over 100 ms.
    fn new() -> Cycles {
        let (start_cycles, start_us) = (DWT::cycle_count(), micros());
        while micros().wrapping_sub(start_us) < 100_000 {}
        let elapsed = DWT::cycle_count().wrapping_sub(start_cycles);
        let hertz = (u64::from(elapsed) * 1_000_000 / u64::from(micros().wrapping_sub(start_us).max(1))) as u32;
        if hertz < 1_000_000 {
            return Cycles {
                hertz: 1_000_000,
                fallback: true,
            };
        }
        Cycles { hertz, fallback: false }
    }
}

impl Clock for Cycles {
    #[inline(always)]
    fn ticks(&self) -> u32 {
        if self.fallback { micros() } else { DWT::cycle_count() }
    }

    fn hertz(&self) -> u32 {
        self.hertz
    }
}

/// The facts of the build and the clock (`system_mhz`, as configured).
fn meta(report: &mut Report, system_mhz: u32) {
    report.meta("suite", SUITE_VERSION);
    report.meta("platform", env!("BENCH_VARIANT"));
    report.meta("mcu", "rp2350");
    report.meta("commit", env!("BENCH_COMMIT"));
    report.meta("rustc", env!("BENCH_RUSTC"));
    report.meta("target_features", env!("BENCH_TARGET_FEATURES"));
    report.meta("cores", "2");
    report.meta("cpu_mhz_configured", &alloc::format!("{system_mhz}"));
}

/// The die in °C from the ADC's temperature sensor (the datasheet's 27 °C at 0.706 V, -1.721 mV/°C).
fn die(report: &mut Report, adc: &mut hal::adc::Adc, sensor: Option<&mut hal::adc::TempSense>, when: &str) {
    let celsius = sensor
        .and_then(|sensor| adc.read(sensor).ok())
        .map_or(f64::NAN, |raw: u16| {
            27.0 - (f64::from(raw) * 3.3 / 4096.0 - 0.706) / 0.001_721
        });
    report.value("thermal", &alloc::format!("die_{when}"), celsius, "C");
}

#[hal::entry]
fn main() -> ! {
    // SAFETY: the heap's memory, handed to the allocator once, before any allocation.
    unsafe {
        static mut MEMORY: [MaybeUninit<u8>; HEAP_BYTES] = [MaybeUninit::uninit(); HEAP_BYTES];
        HEAP.init(core::ptr::addr_of_mut!(MEMORY) as usize, HEAP_BYTES);
    }
    let (Some(mut pac), Some(mut core)) = (pac::Peripherals::take(), cortex_m::Peripherals::take()) else {
        panic!("the peripherals are taken");
    };
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let Ok(clocks) = hal::clocks::init_clocks_and_plls(
        XTAL_FREQ_HZ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    ) else {
        panic!("the clocks did not start");
    };
    let _timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);
    let system_mhz = clocks.system_clock.freq().to_MHz();
    console::start(pac.USB, pac.USB_DPRAM, clocks.usb_clock, &mut pac.RESETS);
    console::wait_for_host(15_000_000);
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let mut adc = hal::adc::Adc::new(pac.ADC, &mut pac.RESETS);
    let mut sensor = adc.take_temp_sensor();
    let mut sink = |line: &str| console::line(line);
    let mut report = Report::new(&mut sink);
    guard::start(&mut report, watchdog);
    meta(&mut report, system_mhz);
    probe::run(&mut report);
    report.probe("temperature_sensor", sensor.is_some(), "ADC input, on-die");
    let clock = Cycles::new();
    let rate = alloc::format!("{:.1} MHz", f64::from(clock.hertz()) / 1e6);
    report.probe("cycle_counter", !clock.fallback, &rate);
    report.value("meta", "cpu_clock_measured", f64::from(clock.hertz()) / 1e6, "MHz");
    report.note("stage 2: the performance");
    guard::case(&mut report, 11, |report| {
        die(report, &mut adc, sensor.as_mut(), "start")
    });
    guard::case(&mut report, 0, |report| cpu::run(&clock, report));
    guard::case(&mut report, 1, |report| {
        // SAFETY: the memory group's buffer, borrowed once here.
        memory::run(&clock, report, "sram", unsafe { &mut *core::ptr::addr_of_mut!(SRAM) });
    });
    guard::case(&mut report, 2, |report| codec::run(&clock, report));
    report.note("flight: not on this platform (its crates need std)");
    storage::run(&clock, &mut report);
    timing::run(&clock, &mut report, pac.PSM, pac.PPB, pac.SIO);
    guard::case(&mut report, 11, |report| die(report, &mut adc, sensor.as_mut(), "end"));
    guard::finish();
    report.note("done: the dump repeats every 30 s");
    loop {
        report.dump();
        let start = micros();
        while micros().wrapping_sub(start) < DUMP_EVERY_US {
            cortex_m::asm::wfi();
        }
    }
}

/// A panic prints where it was and reboots into BOOTSEL a second later, ready for the next flash.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let text = alloc::format!("coludo_bench;note;panic: {info}");
    console::line(&text);
    let start = micros();
    while micros().wrapping_sub(start) < 1_000_000 {}
    hal::reboot::reboot(
        hal::reboot::RebootKind::BootSel {
            picoboot_disabled: false,
            msd_disabled: false,
        },
        hal::reboot::RebootArch::Normal,
    );
}
