//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Stage 1 (doc/benches/coludo "Two stages"): what this board's hardware is, each as pass or fail, before a number is
//! taken -- the instruction set the core really runs, its identity CSRs, the flash and the PSRAM as the chip reports
//! them. The fleet's silicon differs here (the C6 is RV32IMAC with no FPU, the P4 v1.x runs Zcb and Zcmp and traps
//! on Zb*, the v3.x adds Zb per Espressif), and the code stage 2 runs is built from what this stage finds.
//!
//! Each instruction probe executes one instruction by its raw encoding (no assembler feature flag needed) and checks
//! its result: the encodings firmware/src/bin/isa.rs proved on v1.3, and more. An unimplemented one traps, and the
//! chip reboots (CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT); a crumb in RTC no-init memory names the probe that was
//! running and keeps every result so far, so the next boot counts it `trapped` and carries on. The last boot reports
//! all of them: a run with traps is one report, its reboots on the console before it.

use coludo_bench::Report;
use esp_idf_svc::sys;

use crate::platform::Thermometer;

/// What survives the panic reset a trapped probe causes.
#[repr(C)]
struct Crumb {
    /// [`MAGIC`] when this program wrote it, anything else after a power-on.
    magic: u32,
    /// 1 + the index of the probe running, 0 between probes.
    running: u32,
    /// The index of the next probe to run.
    next: u32,
    /// One bit per probe: it ran and gave the right answer.
    passed: u32,
    /// One bit per probe: it trapped (the reset came from it).
    trapped: u32,
}

/// The crumb, in RTC memory the bootloader and the startup leave alone.
#[unsafe(link_section = ".rtc_noinit")]
static mut CRUMB: Crumb = Crumb {
    magic: 0,
    running: 0,
    next: 0,
    passed: 0,
    trapped: 0,
};

/// Marks the crumb as written by this program, not left-over RTC noise.
const MAGIC: u32 = 0xC01D_BE4C;

/// One instruction probe: its name and the check (true = the instruction ran and gave the right answer).
type Probe = (&'static str, fn() -> bool);

/// The probes, in the order they run (at most 32: one bit each).
const PROBES: &[Probe] = &[
    ("rv_m_mul", isa::m_mul),
    ("rv_a_amoadd_w", isa::a_amoadd),
    ("rv_f_fadd_s", isa::f_fadd),
    ("rv_d_fadd_d", isa::d_fadd),
    ("rv_zba_sh1add", isa::zba),
    ("rv_zbb_cpop", isa::zbb),
    ("rv_zbs_bset", isa::zbs),
    ("rv_zbc_clmul", isa::zbc),
    ("rv_zbkb_pack", isa::zbkb),
    ("rv_zicond_czero_eqz", isa::zicond),
    ("rv_zcb_c_zext_b", isa::zcb),
    ("rv_zcmp_push_pop", isa::zcmp),
];

/// Stage 1, in order: the identity CSRs, the instruction probes (rebooting through any that trap), the memories and
/// the flash as the chip reports them, the thermometer.
pub fn run(report: &mut Report, thermometer: Option<&Thermometer>) {
    report.note("stage 1: the hardware probe");
    identity(report);
    instructions(report);
    memories(report);
    flash(report);
    report.probe(
        "temperature_sensor",
        thermometer.and_then(Thermometer::celsius).is_some(),
        "on-die",
    );
}

/// The machine information CSRs, and `misa`'s single-letter extensions.
fn identity(report: &mut Report) {
    let (isa, vendor, architecture, implementation): (u32, u32, u32, u32);
    // SAFETY: reads of the machine information CSRs; IDF runs the app in machine mode.
    unsafe {
        core::arch::asm!("csrr {0}, misa", out(reg) isa);
        core::arch::asm!("csrr {0}, mvendorid", out(reg) vendor);
        core::arch::asm!("csrr {0}, marchid", out(reg) architecture);
        core::arch::asm!("csrr {0}, mimpid", out(reg) implementation);
    }
    let letters: String = (0..26u8)
        .filter(|bit| isa & (1 << bit) != 0)
        .map(|bit| (b'a' + bit) as char)
        .collect();
    report.fact("probe", "misa", &format!("0x{isa:08x}"), &letters);
    report.fact("probe", "mvendorid", &format!("0x{vendor:08x}"), "");
    report.fact("probe", "marchid", &format!("0x{architecture:08x}"), "");
    report.fact("probe", "mimpid", &format!("0x{implementation:08x}"), "");
}

/// The instruction probes, resumed after a trap's reset, and each reported once all have run.
fn instructions(report: &mut Report) {
    // SAFETY: the crumb is this thread's alone (stage 1 runs on main before any other thread), and every write goes
    // through a raw pointer so it is in RTC memory before the probe's instruction runs.
    let crumb = unsafe { &mut *core::ptr::addr_of_mut!(CRUMB) };
    if crumb.magic != MAGIC || crumb.next as usize > PROBES.len() {
        *crumb = Crumb {
            magic: MAGIC,
            running: 0,
            next: 0,
            passed: 0,
            trapped: 0,
        };
    }
    if crumb.running != 0 {
        let index = crumb.running as usize - 1;
        crumb.trapped |= 1 << index;
        crumb.next = crumb.running;
        crumb.running = 0;
        report.note(&format!("probe {}: the reset came from it (trapped)", PROBES[index].0));
    }
    for (index, (_, probe)) in PROBES.iter().enumerate().skip(crumb.next as usize) {
        // SAFETY: a volatile store, so the crumb names this probe before its instruction can trap.
        unsafe { core::ptr::write_volatile(&mut crumb.running, index as u32 + 1) };
        let correct = probe();
        // SAFETY: as above.
        unsafe { core::ptr::write_volatile(&mut crumb.running, 0) };
        if correct {
            crumb.passed |= 1 << index;
        }
        crumb.next = index as u32 + 1;
    }
    for (index, (name, _)) in PROBES.iter().enumerate() {
        let bit = 1 << index;
        let detail = if crumb.passed & bit != 0 {
            "supported"
        } else if crumb.trapped & bit != 0 {
            "trapped"
        } else {
            "wrong-result"
        };
        report.probe(name, crumb.passed & bit != 0, detail);
    }
    // the next boot of this program starts a fresh probe
    crumb.magic = 0;
}

/// The RAM the chip has: internal SRAM, its DMA-capable part, and PSRAM (configured, and found).
fn memories(report: &mut Report) {
    let internal = sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_8BIT;
    // SAFETY: plain heap queries.
    let (total, dma) = unsafe {
        (
            sys::heap_caps_get_total_size(internal),
            sys::heap_caps_get_total_size(sys::MALLOC_CAP_DMA),
        )
    };
    report.fact("probe", "internal_ram", &format!("{}", total >> 10), "KB heap");
    report.fact("probe", "dma_ram", &format!("{}", dma >> 10), "KB heap");
    #[cfg(esp_idf_spiram)]
    {
        // SAFETY: a plain query of the PSRAM driver the startup initialised.
        let bytes = unsafe { sys::esp_psram_get_size() };
        report.probe("psram", bytes > 0, &format!("{} MB", bytes >> 20));
    }
    #[cfg(not(esp_idf_spiram))]
    report.probe("psram", false, "not in this variant");
}

/// The flash: its JEDEC id, its physical size against the image's, and (past 16 MB) a read with 4-byte addressing.
fn flash(report: &mut Report) {
    let (mut id, mut physical, mut configured) = (0u32, 0u32, 0u32);
    // SAFETY: queries of the default flash chip (a null chip means that one) into plain integers.
    let read = unsafe {
        sys::esp_flash_read_id(core::ptr::null_mut(), &mut id) == sys::ESP_OK
            && sys::esp_flash_get_physical_size(core::ptr::null_mut(), &mut physical) == sys::ESP_OK
            && sys::esp_flash_get_size(core::ptr::null_mut(), &mut configured) == sys::ESP_OK
    };
    if !read {
        report.probe("flash", false, "id or size unreadable");
        return;
    }
    report.fact("probe", "flash_id", &format!("0x{id:06x}"), "JEDEC");
    report.probe(
        "flash",
        physical >= configured,
        &format!("{} MB physical, {} MB in the image", physical >> 20, configured >> 20),
    );
    if configured > 16 << 20 {
        let mut word = [0u8; 4];
        // SAFETY: a 4-byte read of the default chip past 16 MB into a local buffer.
        let fine = unsafe {
            sys::esp_flash_read(
                core::ptr::null_mut(),
                word.as_mut_ptr().cast(),
                (16 << 20) + (64 << 10),
                word.len() as u32,
            )
        } == sys::ESP_OK;
        report.probe("flash_4byte_address", fine, "a read at 16 MB + 64 KB");
    }
}

/// The instruction probes: each runs one instruction by its raw encoding on a0/a1 and checks the answer.
mod isa {
    use core::hint::black_box;

    /// Run one R-type instruction (raw `word`) as `a0 = op(a0, a1)`.
    macro_rules! r_type {
        ($word:literal, $first:expr, $second:expr) => {{
            let mut first: u32 = black_box($first);
            let second: u32 = black_box($second);
            // SAFETY: one register-only instruction on a0, a1.
            unsafe { core::arch::asm!(concat!(".4byte ", $word), inout("a0") first, in("a1") second) };
            first
        }};
    }

    /// M `mul a0, a0, a1`: 6 x 7.
    pub fn m_mul() -> bool {
        r_type!("0x02b50533", 6, 7) == 42
    }

    /// A `amoadd.w a0, a1, (a2)`: the old 40 back, 42 left in memory.
    pub fn a_amoadd() -> bool {
        let mut word: u32 = 40;
        let old: u32;
        // SAFETY: one atomic add on a local word, a2 its address.
        unsafe { core::arch::asm!(".4byte 0x00b6252f", out("a0") old, in("a1") 2u32, in("a2") &mut word as *mut u32) };
        old == 40 && black_box(word) == 42
    }

    /// F: `fmv.w.x f10, a0`, `fadd.s f10, f10, f10`, `fmv.x.w a0, f10`: 1.0 + 1.0 = 2.0, as bits.
    pub fn f_fadd() -> bool {
        let mut bits: u32 = black_box(0x3f80_0000);
        // SAFETY: three instructions on a0 and f10, which the compiler is told is clobbered where it knows FP registers.
        #[cfg(target_feature = "f")]
        unsafe {
            core::arch::asm!(".4byte 0xf0050553", ".4byte 0x00a57553", ".4byte 0xe0050553",
                inout("a0") bits, out("f10") _)
        };
        // SAFETY: as above; a core without F has no FP registers to clobber, and traps on the first instruction.
        #[cfg(not(target_feature = "f"))]
        unsafe {
            core::arch::asm!(".4byte 0xf0050553", ".4byte 0x00a57553", ".4byte 0xe0050553", inout("a0") bits)
        };
        bits == 0x4000_0000
    }

    /// D: `fcvt.d.w f10, a0`, `fadd.d f10, f10, f10`, `fcvt.w.d a0, f10, rtz`: 21 doubled.
    pub fn d_fadd() -> bool {
        let mut value: u32 = black_box(21);
        // SAFETY: as f_fadd; f10 is the one FP register touched.
        #[cfg(target_feature = "f")]
        unsafe {
            core::arch::asm!(".4byte 0xd2050553", ".4byte 0x02a57553", ".4byte 0xc2051553",
                inout("a0") value, out("f10") _)
        };
        // SAFETY: as above.
        #[cfg(not(target_feature = "f"))]
        unsafe {
            core::arch::asm!(".4byte 0xd2050553", ".4byte 0x02a57553", ".4byte 0xc2051553", inout("a0") value)
        };
        value == 42
    }

    /// Zba `sh1add a0, a0, a1`: (5 << 1) + 100.
    pub fn zba() -> bool {
        r_type!("0x20b52533", 5, 100) == 110
    }

    /// Zbb `cpop a0, a0`: popcount(0xf0f0) = 8.
    pub fn zbb() -> bool {
        r_type!("0x60251513", 0xf0f0, 0) == 8
    }

    /// Zbs `bset a0, a0, a1`: 0 | 1 << 5.
    pub fn zbs() -> bool {
        r_type!("0x28b51533", 0, 5) == 32
    }

    /// Zbc `clmul a0, a0, a1`: 0b11 clmul 0b11 = 0b101.
    pub fn zbc() -> bool {
        r_type!("0x0ab51533", 3, 3) == 5
    }

    /// Zbkb `pack a0, a0, a1`: the low halves, a1's on top.
    pub fn zbkb() -> bool {
        r_type!("0x08b54533", 0x1234, 0x5678) == 0x5678_1234
    }

    /// Zicond `czero.eqz a0, a0, a1`: a1 == 0 -> 0.
    pub fn zicond() -> bool {
        r_type!("0x0eb55533", 42, 0) == 0
    }

    /// Zcb `c.zext.b a0` (0x9d61): 0x1234 -> 0x34.
    pub fn zcb() -> bool {
        let mut value: u32 = black_box(0x1234);
        // SAFETY: one register-only instruction on a0.
        unsafe { core::arch::asm!(".2byte 0x9d61", inout("a0") value) };
        value == 0x34
    }

    /// Zcmp `cm.push {ra}, -16` (0xb842) then `cm.pop {ra}, 16` (0xba42): sp comes back where it was.
    pub fn zcmp() -> bool {
        let (before, after): (u32, u32);
        // SAFETY: the pair stores ra below sp and reloads it; sp and ra end where they started.
        unsafe {
            core::arch::asm!("mv {0}, sp", ".2byte 0xb842", ".2byte 0xba42", "mv {1}, sp",
                out(reg) before, out(reg) after, out("ra") _)
        };
        before == after
    }
}
