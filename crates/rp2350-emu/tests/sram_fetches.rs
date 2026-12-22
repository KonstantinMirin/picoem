//! `CoreCounters::sram_fetches`: an upper bound on a core's instruction fetches from SRAM, one
//! per instruction executed from it and two for a 4-byte one across two words.

use rp2350_emu::{Config, EmulatorBuilder};

const SRAM: u32 = 0x2000_0100;

#[test]
fn one_per_instruction_two_for_a_wide_one_across_words() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .expect("build");
    // NOP, NOP, NOP (bytes 0 to 5), NOP.W at bytes 6 to 9 (across words 1 and 2), then B .
    emu.poke(SRAM, 0xBF00_BF00);
    emu.poke(SRAM + 4, 0xF3AF_BF00);
    emu.poke(SRAM + 8, 0xE7FE_8000);
    emu.core_mut(1).halt();
    let core = emu.core_mut(0);
    core.regs.r[15] = SRAM;
    core.regs.r[13] = 0x2004_0000;
    core.regs.xpsr |= 1 << 24;
    core.counters.reset();
    while emu.core(0).regs.r[15] != SRAM + 10 {
        emu.step().expect("step");
    }
    assert_eq!(emu.core(0).counters.sram_fetches, 1 + 1 + 1 + 2);
}

#[test]
fn none_from_flash() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .expect("build");
    let code: Vec<u8> = [0xBF00u16, 0xBF00, 0xE7FE]
        .iter()
        .flat_map(|h| h.to_le_bytes())
        .collect();
    emu.load_flash(&code);
    emu.core_mut(1).halt();
    let core = emu.core_mut(0);
    core.regs.r[15] = 0x1000_0000;
    core.regs.r[13] = 0x2004_0000;
    core.regs.xpsr |= 1 << 24;
    core.counters.reset();
    for _ in 0..20 {
        emu.step().expect("step");
    }
    assert_eq!(emu.core(0).counters.sram_fetches, 0);
}
