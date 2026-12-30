//! CONTROL.FPCA, the FP context's active bit, as an RP2350 (A2, core 0) gave it on the bench: an
//! FP instruction sets it with FPCCR.ASPEN = 1 and leaves it alone with ASPEN = 0, and MSR CONTROL
//! writes it.

use rp2350_emu::{Config, EmulatorBuilder};

/// CONTROL after `vmov.f32 s0, s0`, and after `msr control` writes it back with FPCA clear.
fn control(aspen: bool) -> (u32, u32) {
    const CODE: u32 = 0x2000_0000;
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    // vmov.f32 s0, s0 ; mrs r0, control ; bic r1, r0, #4 ; msr control, r1 ; isb sy ;
    // mrs r2, control ; b .
    let code: [u16; 13] = [
        0xEEB0, 0x0A40, 0xF3EF, 0x8014, 0xF020, 0x0104, 0xF381, 0x8814, 0xF3BF, 0x8F6F, 0xF3EF,
        0x8214, 0xE7FE,
    ];
    let bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
    emu.load_image(CODE, &bytes);
    emu.mmio_write32(0xE000_ED88, 0x00F0_0000); // CPACR: CP10, CP11 full access
    emu.mmio_write32(0xE000_EF34, if aspen { 0xC000_0000 } else { 0x4000_0000 });
    emu.core_mut(1).halt();
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = 0x2000_1000;
        core.regs.msp = 0x2000_1000;
        core.regs.r[15] = CODE;
        core.regs.xpsr = 1 << 24;
    }
    for _ in 0..100 {
        emu.step().unwrap();
    }
    let regs = &emu.core(0).regs;
    assert_eq!(regs.r[15], CODE + 24, "at the closing b .");
    (regs.r[0], regs.r[2])
}

#[test]
fn an_fp_instruction_sets_fpca_only_with_aspen() {
    assert_eq!(control(true).0 & 4, 4);
    assert_eq!(control(false).0 & 4, 0);
}

#[test]
fn msr_control_clears_fpca() {
    assert_eq!(control(true).1 & 4, 0);
}
