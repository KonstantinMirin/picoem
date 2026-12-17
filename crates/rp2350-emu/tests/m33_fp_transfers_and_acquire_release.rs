//! Cortex-M33 instructions that rustc/LLVM emits for `thumbv8m.main-none-eabihf` and that 0.2.6
//! got wrong: doubleword FP transfers on cp11 (VPUSH/VPOP/VLDR/VSTR of D registers, VMOV core
//! pair <-> D), the D and cc fields of VSEL/VMAXNM/VMINNM, LDA/STL, and their exclusive forms
//! LDAEX/STLEX (byte, halfword, word). Each runs a few
//! instructions from SRAM on core 0; the encodings are llvm-objdump's (`--mcpu=cortex-m33`)
//! decoding of the halfwords given, the expected results the Armv8-M ARM's.

// The instructions move bits or select one input: their results are compared exactly.
#![allow(clippy::float_cmp)]

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const CODE: u32 = 0x2000_0000;
const DATA: u32 = 0x2000_0800;
const STACK: u32 = 0x2000_1000;
/// `b .`: the end of every snippet.
const HALT: [u16; 1] = [0xE7FE];

/// Load the 16-bit halfwords at CODE, FPU enabled, and run to the closing `b .`.
fn run(code: &[u16], setup: impl FnOnce(&mut Emulator)) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    let bytes: Vec<u8> = code
        .iter()
        .chain(&HALT)
        .flat_map(|h| h.to_le_bytes())
        .collect();
    let end = CODE + 2 * code.len() as u32;
    emu.load_image(CODE, &bytes);
    emu.mmio_write32(0xE000_ED88, 0x00F0_0000); // CPACR: CP10, CP11 full access
    emu.core_mut(1).halt();
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = STACK;
        core.regs.msp = STACK;
        core.regs.r[15] = CODE;
        core.regs.xpsr = 1 << 24;
    }
    setup(&mut emu);
    for _ in 0..1000 {
        if emu.core(0).regs.r[15] == end {
            return emu;
        }
        assert_eq!(
            emu.core(0).regs.xpsr & 0x1FF,
            0,
            "exception at pc {:#x}",
            emu.core(0).regs.r[15]
        );
        emu.step().unwrap();
    }
    panic!("never reached the end; pc {:#x}", emu.core(0).regs.r[15]);
}

#[test]
fn vmov_between_two_core_registers_and_a_d_register() {
    // vmov d0, r0, r1 ; vmov r2, r3, d0
    let emu = run(&[0xEC41, 0x0B10, 0xEC53, 0x2B10], |e| {
        e.core_mut(0).regs.r[0] = 1.5f32.to_bits();
        e.core_mut(0).regs.r[1] = (-2.25f32).to_bits();
    });
    let r = &emu.core(0).regs;
    assert_eq!(r.s[0], 1.5, "d0's low half is s0");
    assert_eq!(r.s[1], -2.25, "d0's high half is s1");
    assert_eq!((r.r[2], r.r[3]), (1.5f32.to_bits(), (-2.25f32).to_bits()));
}

#[test]
fn vpush_and_vpop_of_a_d_register() {
    // vpush {d8} ; vmov d8, r0, r0 (clobber) ; vpop {d8}
    let emu = run(&[0xED2D, 0x8B02, 0xEC40, 0x0B18, 0xECBD, 0x8B02], |e| {
        let c = e.core_mut(0);
        c.regs.s[16] = 3.0;
        c.regs.s[17] = 4.0;
        c.regs.r[0] = 0;
    });
    let r = &emu.core(0).regs;
    assert_eq!((r.s[16], r.s[17]), (3.0, 4.0), "restored");
    assert_eq!(r.r[13], STACK, "the stack pointer back");
    assert_eq!(
        emu.peek(STACK - 8),
        3.0f32.to_bits(),
        "s16 at the lower address"
    );
    assert_eq!(emu.peek(STACK - 4), 4.0f32.to_bits());
}

#[test]
fn vldr_and_vstr_of_a_d_register() {
    // vldr d1, [r0] ; vstr d1, [r0, #8]
    let emu = run(&[0xED90, 0x1B00, 0xED80, 0x1B02], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.poke(DATA, 5.0f32.to_bits());
        e.poke(DATA + 4, 6.0f32.to_bits());
    });
    assert_eq!((emu.core(0).regs.s[2], emu.core(0).regs.s[3]), (5.0, 6.0));
    assert_eq!(
        (emu.peek(DATA + 8), emu.peek(DATA + 12)),
        (5.0f32.to_bits(), 6.0f32.to_bits())
    );
}

#[test]
fn vminnm_with_an_odd_destination() {
    // vminnm.f32 s29, s0, s14
    let emu = run(&[0xFEC0, 0xEA47], |e| {
        e.core_mut(0).regs.s[0] = 2.0;
        e.core_mut(0).regs.s[14] = -1.0;
    });
    assert_eq!(emu.core(0).regs.s[29], -1.0);
}

#[test]
fn vselge_takes_ge() {
    // vselge.f32 s0, s0, s2: s0 if N == V, else s2.
    for (flags, want) in [(0u32, 7.0f32), (1 << 31, 9.0)] {
        let emu = run(&[0xFE20, 0x0A01], |e| {
            let c = e.core_mut(0);
            c.regs.s[0] = 7.0;
            c.regs.s[2] = 9.0;
            c.regs.xpsr = (1 << 24) | flags;
        });
        assert_eq!(emu.core(0).regs.s[0], want, "N {}", flags >> 31);
    }
}

#[test]
fn stl_stores_one_word() {
    // stl r8, [r0]
    let emu = run(&[0xE8C0, 0x8FAF], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.core_mut(0).regs.r[8] = 0x1234_5678;
        e.poke(DATA + 4, 0xAAAA_AAAA);
    });
    assert_eq!(emu.peek(DATA), 0x1234_5678);
    assert_eq!(emu.peek(DATA + 4), 0xAAAA_AAAA, "the next word untouched");
}

#[test]
fn ldaex_stlex_round_trip_through_the_monitor() {
    // ldaex r1, [r0]; adds r1, #1; stlex r2, r1, [r0]
    let emu = run(&[0xE8D0, 0x1FEF, 0x3101, 0xE8C0, 0x1FE2], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.core_mut(0).regs.r[2] = 0xFFFF_FFFF;
        e.poke(DATA, 41);
        e.poke(DATA + 4, 0xAAAA_AAAA);
    });
    assert_eq!(emu.core(0).regs.r[1], 42);
    assert_eq!(emu.core(0).regs.r[2], 0, "stlex succeeded");
    assert_eq!(emu.peek(DATA), 42);
    assert_eq!(emu.peek(DATA + 4), 0xAAAA_AAAA, "the next word untouched");
}

#[test]
fn stlex_without_ldaex_fails_and_stores_nothing() {
    // stlex r2, r1, [r0]
    let emu = run(&[0xE8C0, 0x1FE2], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.core_mut(0).regs.r[1] = 7;
        e.poke(DATA, 41);
    });
    assert_eq!(
        emu.core(0).regs.r[2],
        1,
        "stlex failed: the monitor was open"
    );
    assert_eq!(emu.peek(DATA), 41);
}

#[test]
fn byte_and_halfword_acquire_release_exclusives() {
    // ldaexb r1, [r0]; stlexb r2, r1, [r3]  (r3 = r0 + 1: same monitored word)
    let emu = run(&[0xE8D0, 0x1FCF, 0xE8C3, 0x1FC2], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.core_mut(0).regs.r[3] = DATA + 1;
        e.poke(DATA, 0x0000_00AB);
    });
    assert_eq!(emu.core(0).regs.r[1], 0xAB, "ldaexb zero-extends");
    assert_eq!(emu.core(0).regs.r[2], 0);
    assert_eq!(emu.peek(DATA), 0x0000_ABAB, "stlexb wrote one byte");
    // ldaexh r1, [r0]; stlexh r2, r1, [r3]  (r3 = r0 + 2)
    let emu = run(&[0xE8D0, 0x1FDF, 0xE8C3, 0x1FD2], |e| {
        e.core_mut(0).regs.r[0] = DATA;
        e.core_mut(0).regs.r[3] = DATA + 2;
        e.poke(DATA, 0x0000_BEEF);
    });
    assert_eq!(emu.core(0).regs.r[1], 0xBEEF, "ldaexh zero-extends");
    assert_eq!(emu.core(0).regs.r[2], 0);
    assert_eq!(emu.peek(DATA), 0xBEEF_BEEF, "stlexh wrote one halfword");
}
