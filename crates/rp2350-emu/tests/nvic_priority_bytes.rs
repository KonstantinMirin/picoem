//! Interrupt priorities written a byte at a time, as CMSIS's `NVIC_SetPriority` and cortex-m's
//! `NVIC::set_priority` write them: NVIC_IPRn is byte-accessible (Arm Cortex-M33 Devices Generic
//! User Guide, 100235, "Interrupt Priority Registers"), and SHPRn is written the same way. A byte
//! write that is dropped leaves every interrupt at priority 0, and none preempts another.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const VECTORS: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_0200;
const OUTER: u32 = 0x2000_0300;
const INNER: u32 = 0x2000_0320;
const STACK: u32 = 0x2000_1000;
const NVIC_ISER1: u32 = 0xE000_E104;
const NVIC_IPR12: u32 = 0xE000_E430;
const SHPR3: u32 = 0xE000_ED20;

/// Interrupt 48 (SWI_IRQ_1) is taken from thread code and pends 49 (SWI_IRQ_2) from its handler,
/// which adds 1 to r4 before the pend and, after it, copies r5 to r6; 49's handler adds 1 to r5.
/// So r6 is 1 if 49 preempted 48's handler, and 0 if it waited for its end.
fn nested(priorities: impl FnOnce(&mut Emulator)) -> u32 {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    let load = |emu: &mut Emulator, at: u32, code: &[u16]| {
        let bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
        emu.load_image(at, &bytes);
    };
    for (exception, handler) in [(16 + 48, OUTER), (16 + 49, INNER)] {
        emu.load_image(VECTORS + 4 * exception, &(handler | 1).to_le_bytes());
    }
    // str r1, [r0] ; nop ; nop ; b .     (r0 NVIC_ISPR1, r1 interrupt 48)
    load(&mut emu, CODE, &[0x6001, 0xBF00, 0xBF00, 0xE7FE]);
    // adds r4, #1 ; str r2, [r7] ; dsb sy ; isb sy ; mov r6, r5 ; bx lr   (r7 NVIC_ISPR1)
    load(
        &mut emu,
        OUTER,
        &[
            0x3401, 0x603A, 0xF3BF, 0x8F4F, 0xF3BF, 0x8F6F, 0x462E, 0x4770,
        ],
    );
    // adds r5, #1 ; bx lr
    load(&mut emu, INNER, &[0x3501, 0x4770]);
    emu.core_mut(1).halt();
    emu.mmio_write32(0xE000_ED08, VECTORS);
    emu.mmio_write32(NVIC_ISER1, 0b11 << 16);
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = STACK;
        core.regs.msp = STACK;
        core.regs.r[15] = CODE;
        core.regs.xpsr = 1 << 24;
    }
    priorities(&mut emu);
    {
        let core = emu.core_mut(0);
        core.regs.r[0] = 0xE000_E204;
        core.regs.r[7] = 0xE000_E204;
        core.regs.r[1] = 1 << 16;
        core.regs.r[2] = 1 << 17;
        core.regs.r[4] = 0;
        core.regs.r[5] = 0;
        core.regs.r[6] = 0xFF;
    }
    for _ in 0..400 {
        emu.step().unwrap();
    }
    let regs = &emu.core(0).regs;
    assert_eq!((regs.r[4], regs.r[5]), (1, 1), "each handler ran once");
    assert_eq!(regs.xpsr & 0x1FF, 0, "back in thread mode");
    assert_eq!(emu.core(0).ppb.fpccr & 1, 0, "no FP save left outstanding");
    regs.r[6]
}

/// Run `strb r1, [r0]` for each (address, byte) on core 0, as the firmware does.
fn store_bytes(emu: &mut Emulator, writes: &[(u32, u8)]) {
    const STRB: u32 = 0x2000_0400;
    emu.load_image(STRB, &[0x01, 0x70, 0x00, 0xBF]); // strb r1, [r0] ; nop
    let back = emu.core(0).regs.r[15];
    for &(address, byte) in writes {
        let core = emu.core_mut(0);
        core.regs.r[0] = address;
        core.regs.r[1] = u32::from(byte);
        core.regs.r[15] = STRB;
        while emu.core(0).regs.r[15] == STRB {
            emu.step().unwrap();
        }
    }
    emu.core_mut(0).regs.r[15] = back;
}

#[test]
fn a_higher_priority_interrupt_preempts_after_byte_writes() {
    // 48 at 0x20 (P1), 49 at 0 (P0): 49 preempts. Both at 0x20: it waits.
    assert_eq!(nested(|e| store_bytes(e, &[(NVIC_IPR12, 0x20)])), 1);
    assert_eq!(
        nested(|e| store_bytes(e, &[(NVIC_IPR12, 0x20), (NVIC_IPR12 + 1, 0x20)])),
        0
    );
}

#[test]
fn byte_and_word_writes_give_the_same_nesting() {
    assert_eq!(nested(|e| e.mmio_write32(NVIC_IPR12, 0x20)), 1);
    assert_eq!(nested(|_| ()), 0, "at reset both are at 0");
}

#[test]
fn a_byte_write_changes_its_byte_alone() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    emu.core_mut(1).halt();
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = STACK;
        core.regs.msp = STACK;
        core.regs.xpsr = 1 << 24;
    }
    for at in [NVIC_IPR12, SHPR3] {
        emu.mmio_write32(at, 0xE0C0_A080);
        store_bytes(&mut emu, &[(at + 2, 0x47)]);
        // The M33 has three priority bits: 0x47 reads back 0x40.
        assert_eq!(emu.mmio_read32(at) & 0xE0E0_E0E0, 0xE040_A080, "{at:#x}");
    }
}

/// Thread code with an active FP context (s0 = 1.5) takes 48, which stacks lazily and leaves the
/// save outstanding; 49 nests in 48's handler, uses no FP either, and returns. No fault, and s0
/// and the thread's FP context are as they were (Arm AN298: LSPACT stays set until the end of a
/// handler that does not use the FPU).
#[test]
fn an_interrupt_nested_in_a_handler_with_its_fp_save_outstanding_returns() {
    let preempted = nested(|e| {
        e.mmio_write32(NVIC_IPR12, 0x20);
        e.mmio_write32(0xE000_ED88, 0x00F0_0000); // CPACR: CP10, CP11 full access
        // vmov.f32 s0, #1.5 (eeb7 0a08) ; nop: CONTROL.FPCA is set by it.
        const FP: u32 = 0x2000_0440;
        e.load_image(FP, &[0xB7, 0xEE, 0x08, 0x0A, 0x00, 0xBF]);
        let back = e.core(0).regs.r[15];
        e.core_mut(0).regs.r[15] = FP;
        while e.core(0).regs.r[15] == FP {
            e.step().unwrap();
        }
        e.core_mut(0).regs.r[15] = back;
        assert_eq!(e.core(0).regs.control & 4, 4, "the FP context is active");
    });
    assert_eq!(preempted, 1);
}

/// A handler that ends in `pop.w {r4-r11, pc}` returns to the interrupted code: the frame is
/// popped from above the nine words, not from where they were.
#[test]
fn a_wide_pop_into_pc_returns_from_an_exception() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    emu.load_image(VECTORS + 4 * (16 + 48), &(OUTER | 1).to_le_bytes());
    // str r1, [r0] ; nop ; nop ; b .
    emu.load_image(CODE, &[0x01, 0x60, 0x00, 0xBF, 0x00, 0xBF, 0xFE, 0xE7]);
    // push.w {r4-r11, lr} ; movs r4, #9 ; adds r3, #1 ; pop.w {r4-r11, pc}
    emu.load_image(
        OUTER,
        &[
            0x2D, 0xE9, 0xF0, 0x4F, 0x09, 0x24, 0x01, 0x33, 0xBD, 0xE8, 0xF0, 0x8F,
        ],
    );
    emu.core_mut(1).halt();
    emu.mmio_write32(0xE000_ED08, VECTORS);
    emu.mmio_write32(NVIC_ISER1, 1 << 16);
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = STACK;
        core.regs.msp = STACK;
        core.regs.r[15] = CODE;
        core.regs.xpsr = 1 << 24;
        core.regs.r[0] = 0xE000_E204;
        core.regs.r[1] = 1 << 16;
        core.regs.r[4] = 44;
    }
    for _ in 0..200 {
        emu.step().unwrap();
    }
    let regs = &emu.core(0).regs;
    assert_eq!(regs.xpsr & 0x1FF, 0, "back in thread mode");
    assert_eq!((regs.r[13], regs.r[4]), (STACK, 44), "the stack and r4 as before");
    assert_eq!(regs.r[15], CODE + 6, "at the closing b .");
}
