//! SRAM bank contention between the cores (`Emulator::enable_sram_contention`): core 0 first on
//! the bus (RP2350 datasheet 2.1.1, BUS_PRIORITY.PROC0), core 1 waiting a cycle for each access
//! to a bank core 0 holds in a cycle its instruction overlaps.
//!
//! Core 0 loops on seven loads and a branch, holding its data's bank most cycles; core 1 on one
//! load and a branch. Their code sits in SRAM8 and SRAM9, so their fetches never meet; only their
//! data's banks decide.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

/// Core 0's code (SRAM8, bank 8) and core 1's (SRAM9, bank 9).
const CODE0: u32 = 0x2008_0000;
const CODE1: u32 = 0x2008_1000;
/// Data in bank 0 (striped: bank = word offset % 8), another word of bank 0, and one of bank 4.
const BANK0: u32 = 0x2000_0200;
const BANK0_TOO: u32 = 0x2000_0220;
const BANK4: u32 = 0x2000_0210;
/// `ldr r1, [r0]` then `b` back to it (core 1).
const LOOP: u32 = 0xE7FD_6801;
/// Seven `ldr r1, [r0]` then `b` back to the first (core 0): words of two halfwords, low first.
const DENSE: [u32; 4] = [0x6801_6801, 0x6801_6801, 0x6801_6801, 0xE7F7_6801];
const QUANTA: usize = 2000;

/// Both cores looping on their loads at `data0` and `data1` (core 1 halted if `None`), with or
/// without contention: each core's SRAM reads after `QUANTA` quanta, and core 1's waits.
fn run(data0: u32, data1: Option<u32>, contention: bool) -> (u64, u64, Option<u64>) {
    let mut emu: Emulator = EmulatorBuilder::new(Config::default())
        .build()
        .expect("build");
    if contention {
        emu.enable_sram_contention();
    }
    for (k, word) in DENSE.iter().enumerate() {
        emu.poke(CODE0 + 4 * k as u32, *word);
    }
    emu.poke(CODE1, LOOP);
    for (core, code, data) in [(0usize, CODE0, Some(data0)), (1, CODE1, data1)] {
        let c = emu.core_mut(core);
        match data {
            Some(d) => {
                c.regs.r[0] = d;
                c.regs.r[15] = code;
                c.regs.r[13] = 0x2004_0000 - 0x1000 * core as u32;
                c.regs.xpsr |= 1 << 24;
                c.wake();
            }
            None => c.halt(),
        }
        c.counters.reset();
    }
    for _ in 0..QUANTA {
        emu.step().expect("step");
    }
    (
        emu.core(0).counters.sram_reads,
        emu.core(1).counters.sram_reads,
        emu.sram_contention_waited(),
    )
}

/// The same bank: core 1 waits, and makes fewer loads in the same time; core 0 doesn't.
#[test]
fn the_same_bank_delays_core_1() {
    let (free0, free1, none) = run(BANK0, Some(BANK0_TOO), false);
    let (busy0, busy1, waited) = run(BANK0, Some(BANK0_TOO), true);
    assert_eq!(none, None, "off by default");
    let waited = waited.expect("on");
    assert!(waited > 0, "core 1 waited {waited} cycles");
    assert!(
        busy1 < free1,
        "core 1's loads: {busy1} contended, {free1} free"
    );
    assert_eq!(busy0, free0, "core 0 is first on the bus: never delayed");
}

/// Different banks: nobody waits, and nothing changes.
#[test]
fn different_banks_dont_contend() {
    let (free0, free1, _) = run(BANK0, Some(BANK4), false);
    let (busy0, busy1, waited) = run(BANK0, Some(BANK4), true);
    assert_eq!(waited, Some(0));
    assert_eq!((busy0, busy1), (free0, free1));
}

/// Core 1 halted: nothing to contend with, core 0 as without the model.
#[test]
fn a_halted_core_1_changes_nothing() {
    let (free0, _, _) = run(BANK0, None, false);
    let (busy0, busy1, waited) = run(BANK0, None, true);
    assert_eq!(waited, Some(0));
    assert_eq!(busy0, free0);
    assert_eq!(busy1, 0);
}
