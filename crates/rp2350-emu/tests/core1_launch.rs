//! Core 1's launch without the bootrom (`Emulator::enable_core1_launch`): core 0 sends the
//! bootrom's sequence `0, 0, 1, vector_table, stack_pointer, entry` through the SIO FIFO
//! (RP2350 datasheet 5.3, "Launching code on processor core 1"), each word echoed back, and
//! core 1 starts at the entry with VTOR and its stack pointer set, as embassy-rp's
//! `spawn_core1` and the pico-sdk's `multicore_launch_core1_raw` expect.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const SRAM_BASE: u32 = 0x2000_0000;
const SIO_BASE: u32 = 0xD000_0000;
const SIO_FIFO_ST: u32 = SIO_BASE + 0x050;
const SIO_FIFO_WR: u32 = SIO_BASE + 0x054;
const SIO_FIFO_RD: u32 = SIO_BASE + 0x058;
/// FIFO_ST.VLD: core 0's RX queue holds a word.
const FIFO_VLD: u32 = 1;

/// Core 1's program: `MOVS R0, #0x2A; PUSH {R0}; B .`, so its first push lands just under the
/// stack pointer it was launched with.
const ENTRY: u32 = SRAM_BASE + 0x100;
const VECTOR_TABLE: u32 = SRAM_BASE + 0x400;
const STACK: u32 = 0x2004_0000;

fn emulator(launch: bool) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .build()
        .expect("build");
    emu.poke(ENTRY, 0xB401_202A);
    emu.poke(ENTRY + 4, 0xBF00_E7FE);
    // Core 0 stays out of the way: the harness speaks for it.
    emu.core_mut(0).halt();
    emu.core_mut(1).halt();
    if launch {
        emu.enable_core1_launch();
    }
    emu
}

/// Send one word as core 0, step, and return core 1's echo, if any.
fn send(emu: &mut Emulator, word: u32) -> Option<u32> {
    emu.mmio_write32(SIO_FIFO_WR, word);
    emu.step().expect("step");
    (emu.mmio_read32(SIO_FIFO_ST) & FIFO_VLD != 0).then(|| emu.mmio_read32(SIO_FIFO_RD))
}

fn launch_words(entry: u32) -> [u32; 6] {
    [0, 0, 1, VECTOR_TABLE, STACK, entry | 1]
}

fn run(emu: &mut Emulator, quanta: usize) {
    for _ in 0..quanta {
        emu.step().expect("step");
    }
}

#[test]
fn core1_starts_at_the_entry_with_its_vector_table_and_stack() {
    let mut emu = emulator(true);
    for word in launch_words(ENTRY) {
        assert_eq!(send(&mut emu, word), Some(word), "each word echoed");
    }
    assert!(!emu.core(1).is_halted(), "core 1 launched");
    assert_eq!(emu.core(1).ppb.vtor, VECTOR_TABLE);
    run(&mut emu, 4);
    assert_eq!(
        emu.peek(STACK - 4),
        0x2A,
        "core 1 ran its entry on the given stack"
    );
    // The live stack pointer (the emulator keeps it in r13; msp is the banked copy).
    assert_eq!(emu.core(1).regs.r[13], STACK - 4);
}

#[test]
fn a_word_out_of_sequence_restarts_it() {
    let mut emu = emulator(true);
    // The seeded fault: a bad third word. Echoed (the bootrom echoes everything), not launched.
    for word in [0, 0, 2, VECTOR_TABLE, STACK, ENTRY | 1] {
        assert_eq!(send(&mut emu, word), Some(word));
    }
    assert!(emu.core(1).is_halted(), "no launch from a broken sequence");
    // embassy-rp's retry: the whole sequence again.
    for word in launch_words(ENTRY) {
        assert_eq!(send(&mut emu, word), Some(word));
    }
    assert!(!emu.core(1).is_halted());
    run(&mut emu, 4);
    assert_eq!(emu.peek(STACK - 4), 0x2A);
}

#[test]
fn off_by_default() {
    let mut emu = emulator(false);
    for word in launch_words(ENTRY) {
        assert_eq!(
            send(&mut emu, word),
            None,
            "nobody echoes without the launch"
        );
    }
    assert!(emu.core(1).is_halted());
    assert_eq!(emu.peek(STACK - 4), 0);
}

#[test]
fn a_running_core1_is_left_alone() {
    let mut emu = emulator(true);
    for word in launch_words(ENTRY) {
        send(&mut emu, word);
    }
    assert!(!emu.core(1).is_halted());
    // Once core 1 runs, its FIFO is its own: words for it wait in its queue, unechoed.
    assert_eq!(send(&mut emu, 0x1234_5678), None);
    assert_eq!(emu.bus.sio.fifo_0to1_snapshot(), vec![0x1234_5678]);
}
