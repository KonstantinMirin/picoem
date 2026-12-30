//! SysTick pends its exception on the tick that takes the counter from 1 to 0, however the ticks
//! are handed to it, a cycle at a time included.

use rp2350_emu::{Config, EmulatorBuilder};

const SYST_CSR: u32 = 0xE000_E010;
const SYST_RVR: u32 = 0xE000_E014;
const SYST_CVR: u32 = 0xE000_E018;
const HANDLER: u32 = 0x2000_0500;

/// Cycles, one a step, until SysTick, started at `reload`, enters its handler over a `b .`.
fn cycles_to_handler(reload: u32) -> Option<u64> {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    for at in [0x2000_0400, HANDLER] {
        emu.load_image(at, &0xBF00_E7FEu32.to_le_bytes()); // b .
    }
    emu.mmio_write32(0x2000_0000 + 4 * 15, HANDLER | 1);
    emu.core_mut(1).halt();
    let core = emu.core_mut(0);
    core.ppb.vtor = 0x2000_0000;
    core.regs.r[13] = 0x2000_2000;
    core.regs.msp = 0x2000_2000;
    core.regs.r[15] = 0x2000_0400;
    core.regs.xpsr = 1 << 24;
    emu.mmio_write32(SYST_RVR, reload);
    emu.mmio_write32(SYST_CVR, 0);
    emu.mmio_write32(SYST_CSR, 7);
    for _ in 0..2000 {
        emu.step().unwrap();
        if emu.core(0).regs.ipsr() == 15 {
            return Some(emu.cycles());
        }
    }
    None
}

#[test]
fn every_reload_fires_a_cycle_at_a_time() {
    for reload in 1..=100 {
        let at = cycles_to_handler(reload);
        // The tick that loads the counter, then `reload` of them; then an instruction boundary
        // and the entry.
        let due = u64::from(reload) + 1;
        assert!(
            at.is_some_and(|at| (due..due + 24).contains(&at)),
            "reload {reload}: {at:?}"
        );
    }
}
