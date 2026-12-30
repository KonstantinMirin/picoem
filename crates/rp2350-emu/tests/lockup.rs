//! A core whose exception entry can't stack its frame, and a core that faults in its HardFault
//! handler: both end a step, neither spins inside one.
//!
//! The rules, as QEMU v9.2.0 (ae35f033) writes them: `v7m_push_stack` in
//! target/arm/tcg/m_helper.c, "Stack limit failure: set SP to the limit value, and generate STKOF
//! UsageFault. Stack pushes below the limit must not be performed"; and in hw/intc/armv7m_nvic.c,
//! a fault that can't be taken escalates to HardFault, and "We want to escalate to HardFault but
//! we can't take the synchronous HardFault at this point either. This is a Lockup condition".

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const VECTORS: u32 = 0x2000_0000;
const THREAD: u32 = 0x2000_0400;
const HARD_FAULT: u32 = 0x2000_0500;
const USAGE_FAULT: u32 = 0x2000_0540;
const IRQ: u32 = 0x2000_0580;
/// The frame below the stack's top would end 16 bytes under the limit.
const SP: u32 = 0x2000_1010;
const LIMIT: u32 = 0x2000_1000;

const CFSR: u32 = 0xE000_ED28;
const HFSR: u32 = 0xE000_ED2C;
const STKOF: u32 = 1 << 20;
const FORCED: u32 = 1 << 30;

const SPIN: &[u16] = &[0xE7FE]; // b .
const UNDEFINED: &[u16] = &[0xDE00, 0xE7FE]; // udf #0 ; b .

/// Core 0 in thread mode at `thread`, core 1 halted, the given HardFault handler, the usual quantum.
fn board(thread: &[u16], hard_fault: &[u16]) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    let mut put = |at: u32, code: &[u16]| {
        let bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
        emu.load_image(at, &bytes);
    };
    put(THREAD, thread);
    put(HARD_FAULT, hard_fault);
    put(USAGE_FAULT, SPIN);
    put(IRQ, SPIN);
    for (exception, handler) in [(3, HARD_FAULT), (6, USAGE_FAULT), (16, IRQ)] {
        emu.mmio_write32(VECTORS + 4 * exception, handler | 1);
    }
    emu.core_mut(1).halt();
    let core = emu.core_mut(0);
    core.ppb.vtor = VECTORS;
    core.regs.r[13] = SP;
    core.regs.msp = SP;
    core.regs.msplim = LIMIT;
    core.regs.r[15] = THREAD;
    core.regs.xpsr = 1 << 24;
    emu
}

/// Marks the words below the limit, runs, and returns whether they were left alone.
fn run(emu: &mut Emulator) -> bool {
    for i in 1..=16 {
        emu.mmio_write32(LIMIT - 4 * i, 0x5AFE_0000 + i);
    }
    for _ in 0..50 {
        emu.step().unwrap();
    }
    (1..=16).all(|i| emu.peek(LIMIT - 4 * i) == 0x5AFE_0000 + i)
}

#[test]
fn a_fault_whose_frame_does_not_fit_is_a_hardfault_at_the_limit() {
    let mut emu = board(UNDEFINED, SPIN);
    assert!(run(&mut emu), "nothing written below the limit");
    let core = emu.core(0);
    assert_eq!((core.regs.r[15], core.regs.ipsr()), (HARD_FAULT, 3));
    assert_eq!(core.regs.r[13], LIMIT);
    assert!(!core.is_locked_up());
    assert_ne!(emu.mmio_read32(CFSR) & STKOF, 0);
    assert_ne!(emu.mmio_read32(HFSR) & FORCED, 0);
}

#[test]
fn an_interrupt_whose_frame_does_not_fit_stays_pending_behind_the_fault() {
    let mut emu = board(SPIN, SPIN);
    emu.mmio_write32(0xE000_E100, 1); // NVIC_ISER0
    emu.mmio_write32(0xE000_E200, 1); // NVIC_ISPR0
    assert!(run(&mut emu), "nothing written below the limit");
    assert_eq!(
        (emu.core(0).regs.r[15], emu.core(0).regs.ipsr()),
        (HARD_FAULT, 3)
    );
    assert_eq!(emu.mmio_read32(0xE000_E200) & 1, 1, "still pending");
    assert_eq!(emu.mmio_read32(0xE000_E300) & 1, 0, "not active");
}

#[test]
fn an_enabled_usagefault_takes_the_overflow() {
    let mut emu = board(UNDEFINED, SPIN);
    emu.mmio_write32(0xE000_ED24, 1 << 18); // SHCSR.USGFAULTENA
    assert!(run(&mut emu), "nothing written below the limit");
    assert_eq!(
        (emu.core(0).regs.r[15], emu.core(0).regs.ipsr()),
        (USAGE_FAULT, 6)
    );
    assert_eq!(emu.mmio_read32(HFSR) & FORCED, 0);
}

#[test]
fn a_fault_in_the_hardfault_handler_locks_the_core_up_for_good() {
    let mut emu = board(UNDEFINED, UNDEFINED);
    emu.core_mut(0).regs.msplim = 0;
    emu.mmio_write32(0xE000_E100, 1 << 8); // NVIC_ISER0: PWM_IRQ_WRAP_0
    for _ in 0..50 {
        emu.step().unwrap();
    }
    assert!(emu.core(0).is_locked_up());
    assert_eq!(emu.core(0).regs.r[15], HARD_FAULT, "left where it faulted");
    // An interrupt wakes a core from WFI, not from a lockup: woken, this one would now spin,
    // rather than fault again and look as if it had never woken.
    let spin: Vec<u8> = SPIN.iter().flat_map(|h| h.to_le_bytes()).collect();
    emu.load_image(HARD_FAULT, &spin);
    // Raised by a peripheral within the step, as on the part: PWM_IRQ_WRAP_0, forced.
    emu.mmio_write32(0x400A_8000 + 0xF8, 1); // INTE0
    emu.mmio_write32(0x400A_8000 + 0xFC, 1); // INTF0
    for _ in 0..50 {
        emu.step().unwrap();
    }
    assert!(emu.core(0).is_halted() && emu.core(0).is_locked_up());
}
