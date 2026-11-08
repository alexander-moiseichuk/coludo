//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Stage 1 on the RP2350 (doc/benches/coludo "Two stages"): what the chip says it is, from its own registers -- the
//! chip id and package (SYSINFO), the Cortex-M33's ID registers (the DSP extension's SIMD instructions, the FPU's
//! single and double precision, fused multiply-add, divide and square root), the RAM it has, the XIP read mode the
//! bootrom found for the flash (the QMI's command and clock divisor), and the thermometer. On Arm every extension is
//! readable, so nothing here has to trap.

use alloc::format;

use coludo_bench::Report;
use rp235x_hal::pac;

/// The QMI's base: the XIP flash interface.
pub const QMI: usize = 0x400d_0000;

/// A word of the system control space.
fn system(address: usize) -> u32 {
    // SAFETY: a read of an architectural ID register of the system control space.
    unsafe { core::ptr::read_volatile(address as *const u32) }
}

/// A 4-bit field of `word` at bit `lowest`.
fn field(word: u32, lowest: u32) -> u32 {
    (word >> lowest) & 0xF
}

/// Stage 1, in order.
pub fn run(report: &mut Report) {
    report.note("stage 1: the hardware probe");
    // SAFETY: reads of SYSINFO's read-only identity registers.
    let (chip, package) = unsafe {
        let sysinfo = &*pac::SYSINFO::ptr();
        (sysinfo.chip_id().read().bits(), sysinfo.package_sel().read().bits())
    };
    let revision = chip >> 28;
    report.fact(
        "probe",
        "chip_id",
        &format!("0x{chip:08x}"),
        &format!("part 0x{:04x}, revision {revision}", (chip >> 12) & 0xFFFF),
    );
    report.fact(
        "probe",
        "package",
        if package & 1 == 0 { "QFN80" } else { "QFN60" },
        &format!("PACKAGE_SEL {package} (QFN80: RP2350B, 48 GPIO)"),
    );
    cores(report);
    report.fact("probe", "internal_ram", "520", "KB SRAM (512 striped + 2 x 4 direct)");
    report.probe("psram", false, "not set up by this runner (QMI chip select 1)");
    // SAFETY: reads of the QMI's chip-select-0 read setup, which the bootrom wrote and nothing here changes yet.
    let (timing, command) = unsafe {
        (
            core::ptr::read_volatile((QMI + 0x0c) as *const u32),
            core::ptr::read_volatile((QMI + 0x14) as *const u32),
        )
    };
    report.fact(
        "probe",
        "flash_xip_read",
        &format!("{:02x}h", command & 0xFF),
        &format!("clkdiv {}, M0_TIMING 0x{timing:08x}", timing & 0xFF),
    );
}

/// The Cortex-M33: CPUID, the DSP extension, the FPU.
fn cores(report: &mut Report) {
    let cpuid = system(0xE000_ED00);
    report.fact(
        "probe",
        "cpuid",
        &format!("0x{cpuid:08x}"),
        &format!(
            "part 0x{:03x} (0xd21 = Cortex-M33), r{}p{}",
            (cpuid >> 4) & 0xFFF,
            field(cpuid, 20),
            cpuid & 0xF
        ),
    );
    report.fact(
        "probe",
        "cores",
        "2",
        "Cortex-M33 (and 2 Hazard3 RISC-V, not this build)",
    );
    let isar3 = system(0xE000_ED6C);
    report.probe(
        "arm_dsp_simd",
        field(isar3, 4) >= 3,
        &format!("ID_ISAR3.SIMD {}", field(isar3, 4)),
    );
    let mvfr0 = system(0xE000_EF40);
    let mvfr1 = system(0xE000_EF44);
    report.probe(
        "fpu_single",
        field(mvfr0, 4) >= 2,
        &format!("MVFR0.SP {}", field(mvfr0, 4)),
    );
    report.probe(
        "fpu_double",
        field(mvfr0, 8) >= 2,
        &format!("MVFR0.DP {} (the DCP coprocessor is apart)", field(mvfr0, 8)),
    );
    report.probe(
        "fpu_divide",
        field(mvfr0, 16) >= 1,
        &format!("MVFR0.Divide {}", field(mvfr0, 16)),
    );
    report.probe(
        "fpu_sqrt",
        field(mvfr0, 20) >= 1,
        &format!("MVFR0.Sqrt {}", field(mvfr0, 20)),
    );
    report.probe(
        "fpu_fma",
        field(mvfr1, 28) >= 1,
        &format!("MVFR1.FMAC {}", field(mvfr1, 28)),
    );
    report.probe(
        "dcp_f64_in_code",
        env!("BENCH_DCP_FAST_F64") == "true",
        "dcp-fast-f64 (f64 add/mul via the DCP)",
    );
}
