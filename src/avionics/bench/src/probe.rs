//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! Stage 1 (doc/benches/coludo "Two stages"): what this board's hardware is, each as pass or fail, before a number is
//! taken -- the instruction set the core really runs, its identity registers, the flash and the PSRAM as the chip
//! reports them. The fleet's silicon differs here (the C6 is RV32IMAC with no FPU, the P4 v1.x runs Zcb and Zcmp and
//! traps on Zb*, the v3.x adds Zb per Espressif), and the code stage 2 runs is built from what this stage finds.
//!
//! Each instruction probe executes its instructions by their raw encoding (no assembler feature flag needed) and
//! checks the result: on RISC-V one instruction of each extension, the encodings firmware/src/bin/isa.rs proved on
//! v1.3, and more; on the S3's Xtensa LX7 cores one of each configuration option its core-isa.h lists, and
//! Espressif's PIE SIMD, the encodings xtensa-esp32s3-elf-as gives them. An unimplemented one traps, and the chip
//! reboots (CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT); a crumb in RTC no-init memory names the probe that was running and
//! keeps every result so far, so the next boot counts it `trapped` and carries on. The last boot reports all of them:
//! a run with traps is one report, its reboots on the console before it.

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

/// The probes, in the order they run (at most 32: one bit each): RISC-V's extensions.
#[cfg(target_arch = "riscv32")]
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

/// The probes, in the order they run (at most 32: one bit each): the Xtensa LX7 options the S3's core-isa.h lists
/// (`XCHAL_HAVE_<option>`), then Espressif's PIE, the S3's 128-bit SIMD.
#[cfg(target_arch = "xtensa")]
const PROBES: &[Probe] = &[
    ("xt_mul32_mull", isa::mul32),
    ("xt_mul32_high_mulsh", isa::mul32_high),
    ("xt_div32_quos", isa::div32),
    ("xt_mul16_mul16s", isa::mul16),
    ("xt_mac16_mul_aa_ll", isa::mac16),
    ("xt_fp_add_s", isa::fp_add),
    ("xt_fp_recip0_s", isa::fp_recip),
    ("xt_nsa_nsau", isa::nsa),
    ("xt_minmax_min", isa::minmax),
    ("xt_clamps", isa::clamps),
    ("xt_sext", isa::sext),
    ("xt_loops_loop", isa::zero_overhead_loop),
    ("xt_s32c1i", isa::s32c1i),
    ("xt_booleans_orb", isa::booleans),
    ("xt_pie_ee_vadds_s32", isa::pie),
];

/// Stage 1, in order: the identity registers, the instruction probes (rebooting through any that trap), the memories
/// and the flash as the chip reports them, the thermometer.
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
#[cfg(target_arch = "riscv32")]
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

/// The Xtensa core's identity: PRID (the core's own number, read on the core stage 1 runs on), and CONFIGID0 and
/// CONFIGID1, Cadence's fingerprint of the core's configuration (what RISC-V's misa and marchid say).
#[cfg(target_arch = "xtensa")]
fn identity(report: &mut Report) {
    let (processor, first, second): (u32, u32, u32);
    // SAFETY: reads of read-only special registers into a2; the app runs at the privileged ring.
    unsafe {
        core::arch::asm!(".byte 0x20, 0xeb, 0x03", out("a2") processor); // rsr.prid a2
        core::arch::asm!(".byte 0x20, 0xb0, 0x03", out("a2") first); // rsr.configid0 a2
        core::arch::asm!(".byte 0x20, 0xd0, 0x03", out("a2") second); // rsr.configid1 a2
    }
    report.fact("probe", "prid", &format!("0x{processor:08x}"), "this core's");
    report.fact("probe", "configid0", &format!("0x{first:08x}"), "");
    report.fact("probe", "configid1", &format!("0x{second:08x}"), "");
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
#[cfg(target_arch = "riscv32")]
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

/// The instruction probes on the S3's Xtensa LX7: each runs its instructions by their raw encodings (three bytes, two
/// for the narrow ones, as xtensa-esp32s3-elf-as encodes them) on fixed registers from a2 up, and checks the answer.
/// What the compiler may hold in a register a probe sets (f0, f1, the booleans, MAC16's accumulator) is saved first
/// and put back after.
#[cfg(target_arch = "xtensa")]
mod isa {
    use core::hint::black_box;

    /// Run one register-only instruction (its raw `bytes`) as `a2 = op(a2, a3)`.
    macro_rules! two_registers {
        ($bytes:literal, $first:expr, $second:expr) => {{
            let mut first: u32 = black_box($first);
            let second: u32 = black_box($second);
            // SAFETY: one register-only instruction on a2, a3.
            unsafe { core::arch::asm!(concat!(".byte ", $bytes), inout("a2") first, in("a3") second) };
            first
        }};
    }

    /// MUL32 `mull a2, a2, a3`: 6 x 7.
    pub fn mul32() -> bool {
        two_registers!("0x30, 0x22, 0x82", 6, 7) == 42
    }

    /// MUL32_HIGH `mulsh a2, a2, a3`: the high word of 0x10000 x 0x30000, 3 << 32.
    pub fn mul32_high() -> bool {
        two_registers!("0x30, 0x22, 0xb2", 0x1_0000, 0x3_0000) == 3
    }

    /// DIV32 `quos a2, a2, a3`: -84 / 2, signed.
    pub fn div32() -> bool {
        two_registers!("0x30, 0x22, 0xd2", -84i32 as u32, 2) == -42i32 as u32
    }

    /// MUL16 `mul16s a2, a2, a3`: the low halves, signed, -2 x 21.
    pub fn mul16() -> bool {
        two_registers!("0x30, 0x22, 0xd1", 0x1_fffe, 0x2_0015) == -42i32 as u32
    }

    /// MAC16 `mul.aa.ll a2, a3` (6 x 7 into the accumulator), then `rsr.acclo a2`; the accumulator as it was after.
    pub fn mac16() -> bool {
        let mut value: u32 = black_box(6);
        // SAFETY: the accumulator saved in a5 and a6 and put back; a2, a3, a5 and a6 are the only registers touched.
        unsafe {
            core::arch::asm!(
                ".byte 0x50, 0x10, 0x03", // rsr.acclo a5
                ".byte 0x60, 0x11, 0x03", // rsr.acchi a6
                ".byte 0x34, 0x02, 0x74", // mul.aa.ll a2, a3
                ".byte 0x20, 0x10, 0x03", // rsr.acclo a2
                ".byte 0x50, 0x10, 0x13", // wsr.acclo a5
                ".byte 0x60, 0x11, 0x13", // wsr.acchi a6
                inout("a2") value,
                in("a3") 7u32,
                out("a5") _,
                out("a6") _,
            )
        };
        value == 42
    }

    /// FP `wfr f0, a2`, `add.s f0, f0, f0`, `rfr a2, f0`: 1.0 + 1.0 = 2.0, as bits; f0 as it was after.
    pub fn fp_add() -> bool {
        let mut bits: u32 = black_box(0x3f80_0000);
        // SAFETY: f0 saved in a5 and put back; a2 and a5 are the other registers touched.
        unsafe {
            core::arch::asm!(
                ".byte 0x40, 0x50, 0xfa", // rfr a5, f0
                ".byte 0x50, 0x02, 0xfa", // wfr f0, a2
                ".byte 0x00, 0x00, 0x0a", // add.s f0, f0, f0
                ".byte 0x40, 0x20, 0xfa", // rfr a2, f0
                ".byte 0x50, 0x05, 0xfa", // wfr f0, a5
                inout("a2") bits,
                out("a5") _,
            )
        };
        bits == 0x4000_0000
    }

    /// FP_RECIP `recip0.s f1, f0`: the first approximation of 1 / 2.0, within 1% of 0.5 (the divide's and the
    /// square root's sequences start the same way); f0 and f1 as they were after.
    pub fn fp_recip() -> bool {
        let mut bits: u32 = black_box(0x4000_0000);
        // SAFETY: f0 and f1 saved in a5 and a6 and put back; a2, a5 and a6 are the other registers touched.
        unsafe {
            core::arch::asm!(
                ".byte 0x40, 0x50, 0xfa", // rfr a5, f0
                ".byte 0x40, 0x61, 0xfa", // rfr a6, f1
                ".byte 0x50, 0x02, 0xfa", // wfr f0, a2
                ".byte 0x80, 0x10, 0xfa", // recip0.s f1, f0
                ".byte 0x40, 0x21, 0xfa", // rfr a2, f1
                ".byte 0x50, 0x05, 0xfa", // wfr f0, a5
                ".byte 0x50, 0x16, 0xfa", // wfr f1, a6
                inout("a2") bits,
                out("a5") _,
                out("a6") _,
            )
        };
        (f32::from_bits(bits) - 0.5).abs() < 0.005
    }

    /// NSA `nsau a2, a3`: 31 leading zeros in 1.
    pub fn nsa() -> bool {
        two_registers!("0x20, 0xf3, 0x40", 0, 1) == 31
    }

    /// MINMAX `min a2, a2, a3`: min(-5, 3), signed.
    pub fn minmax() -> bool {
        two_registers!("0x30, 0x22, 0x43", -5i32 as u32, 3) == -5i32 as u32
    }

    /// CLAMPS `clamps a2, a2, 7`: 300 clamped to a signed byte.
    pub fn clamps() -> bool {
        two_registers!("0x00, 0x22, 0x33", 300, 0) == 127
    }

    /// SEXT `sext a2, a3, 7`: 0xff sign-extended from bit 7.
    pub fn sext() -> bool {
        two_registers!("0x00, 0x23, 0x23", 0, 0xff) == u32::MAX
    }

    /// LOOPS: `loop a2` five times round `addi.n a4, a4, 1`, a zero-overhead loop, in a function of its own: a
    /// windowed call's target is 4-byte aligned, so the body starts 4-byte aligned, where the assembler puts a loop's.
    pub fn zero_overhead_loop() -> bool {
        // SAFETY: `counted` takes a count and returns one, in a register window of its own.
        unsafe { counted(black_box(5)) == 5 }
    }

    /// `count` counted by a hardware loop: entry, a4 = 0, `loop a2` round a4 += 1, a2 = a4, retw.
    #[unsafe(naked)]
    unsafe extern "C" fn counted(count: u32) -> u32 {
        core::arch::naked_asm!(
            ".byte 0x36, 0x41, 0x00", // entry a1, 32
            ".byte 0x0c, 0x04",       // movi.n a4, 0
            ".byte 0x76, 0x82, 0x01", // loop a2, past the body's one instruction
            ".byte 0x1b, 0x44",       // addi.n a4, a4, 1
            ".byte 0x2d, 0x04",       // mov.n a2, a4
            ".byte 0x1d, 0xf0",       // retw.n
        )
    }

    /// S32C1I `wsr.scompare1 a3` (40), `s32c1i a2, a4, 0`: a word holding 40 takes a2's 42, and a2 gets the 40.
    pub fn s32c1i() -> bool {
        let mut word: u32 = 40;
        let mut value: u32 = black_box(42);
        // SAFETY: one conditional store to a local word, a4 its address; SCOMPARE1 is every S32C1I's own operand,
        // written before each (the compiler's atomics' too).
        unsafe {
            core::arch::asm!(
                ".byte 0x30, 0x0c, 0x13", // wsr.scompare1 a3
                ".byte 0x10, 0x20, 0x00", // rsync
                ".byte 0x22, 0xe4, 0x00", // s32c1i a2, a4, 0
                inout("a2") value,
                in("a3") 40u32,
                in("a4") &mut word as *mut u32,
            )
        };
        value == 40 && black_box(word) == 42
    }

    /// BOOLEANS: b1 set (BR = 0b010), `orb b0, b1, b2`, `movt a2, a3, b0`: a3's 42 moves into a2, b0 being true; the
    /// booleans as they were after.
    pub fn booleans() -> bool {
        let mut value: u32 = black_box(0);
        // SAFETY: BR saved in a5 and put back; a2, a3, a5 and a6 are the other registers touched.
        unsafe {
            core::arch::asm!(
                ".byte 0x50, 0x04, 0x03", // rsr.br a5
                ".byte 0x60, 0x04, 0x13", // wsr.br a6
                ".byte 0x10, 0x20, 0x00", // rsync
                ".byte 0x20, 0x01, 0x22", // orb b0, b1, b2
                ".byte 0x00, 0x23, 0xd3", // movt a2, a3, b0
                ".byte 0x50, 0x04, 0x13", // wsr.br a5
                ".byte 0x10, 0x20, 0x00", // rsync
                inout("a2") value,
                in("a3") 42u32,
                in("a6") 0b010u32,
                out("a5") _,
            )
        };
        value == 42
    }

    /// PIE, Espressif's 128-bit SIMD (coprocessor 3, enabled for a task at its first use, as the FPU is):
    /// `ee.zero.q q0`, `ee.movi.32.q q0, a3, 1` (21 into lane 1), `ee.vadds.s32 q1, q0, q0`, `ee.movi.32.a q1, a2, 1`:
    /// lane 1 doubled.
    pub fn pie() -> bool {
        let mut value: u32 = black_box(0);
        // SAFETY: q0 and q1 are PIE's, which compiled Rust never uses; a2 and a3 are the other registers touched.
        unsafe {
            core::arch::asm!(
                ".byte 0xa4, 0x7f, 0xcd", // ee.zero.q q0
                ".byte 0x34, 0x36, 0xcd", // ee.movi.32.q q0, a3, 1
                ".byte 0x74, 0x80, 0x8e", // ee.vadds.s32 q1, q0, q0
                ".byte 0x24, 0xf5, 0xcd", // ee.movi.32.a q1, a2, 1
                inout("a2") value,
                in("a3") 21u32,
            )
        };
        value == 42
    }
}
