//! An instruction that would take SP below MSPLIM or PSPLIM faults (UFSR.STKOF) with nothing
//! written and SP unchanged. Which ones: QEMU v9.2.0 (ae35f033), target/arm/tcg/translate.c,
//! `STREG_SP_CHECK` and `v8m_stackcheck`.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const VECTORS: u32 = 0x2000_0000;
const THREAD: u32 = 0x2000_0400;
const HARD_FAULT: u32 = 0x2000_0500;
const SP: u32 = 0x2000_1040;
const CFSR: u32 = 0xE000_ED28;
const STKOF: u32 = 1 << 20;

/// Each form and its halfwords. `r1` holds 16, `r2` SP - 16.
/// Each moves SP down by 16 or stores 16 bytes under it.
const DOWN: &[(&str, &[u16])] = &[
    ("sub sp, #16", &[0xB084]),
    ("push {r0-r3}", &[0xB40F]),
    ("push {r0-r2, lr}", &[0xB507]),
    ("mov sp, r2", &[0x4695]),
    ("add sp, r3", &[0x449D]),
    ("sub.w sp, sp, #16", &[0xF1AD, 0x0D10]),
    ("subw sp, sp, #16", &[0xF2AD, 0x0D10]),
    ("add.w sp, sp, #-16 (0xFFFFFFF0)", &[0xEB0D, 0x0D03]),
    ("sub.w sp, sp, r1", &[0xEBAD, 0x0D01]),
    ("mov.w sp, r2", &[0xEA4F, 0x0D02]),
    ("stmdb sp!, {r0-r3}", &[0xE92D, 0x000F]),
    ("str r0, [sp, #-16]!", &[0xF84D, 0x0D10]),
    ("strd r0, r1, [sp, #-16]!", &[0xE96D, 0x0104]),
    ("vpush {s0-s3}", &[0xED2D, 0x0A04]),
    ("vpush {d0-d1}", &[0xED2D, 0x0B04]),
];

fn board(code: &[u16], limit: u32, psp: bool) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .unwrap();
    let bytes = |code: &[u16]| -> Vec<u8> { code.iter().flat_map(|h| h.to_le_bytes()).collect() };
    emu.load_image(THREAD, &bytes(&[code, &[0xE7FE, 0xE7FE]].concat()));
    emu.load_image(HARD_FAULT, &bytes(&[0xE7FE, 0xE7FE]));
    emu.mmio_write32(VECTORS + 12, HARD_FAULT | 1);
    for i in 1..=8 {
        emu.mmio_write32(SP - 4 * i, 0x5AFE_0000 + i);
    }
    emu.mmio_write32(0xE000_ED88, 0xF << 20); // CPACR: the FPU on
    emu.core_mut(1).halt();
    let core = emu.core_mut(0);
    core.ppb.vtor = VECTORS;
    core.regs.r[1] = 16;
    core.regs.r[2] = SP - 16;
    core.regs.r[3] = 16u32.wrapping_neg();
    core.regs.r[13] = SP;
    if psp {
        // HardFault's own frame, on PSP, must fit: only SP's change is under test.
        core.regs.control = 2;
        core.regs.psp = SP;
        core.regs.psplim = limit;
        core.regs.msp = 0x2000_3000;
    } else {
        core.regs.msp = SP;
        core.regs.msplim = limit;
    }
    core.regs.r[15] = THREAD;
    core.regs.xpsr = 1 << 24;
    emu
}

/// Whether it faulted for the limit, and whether the words below SP down to `limit` are as they
/// were. The fault's own frame then goes there, or, as it can't fit, SP goes to the limit.
fn run(emu: &mut Emulator, code: &[u16]) -> bool {
    let end = THREAD + 2 * code.len() as u32;
    for _ in 0..100 {
        emu.step().unwrap();
        let pc = emu.core(0).regs.r[15];
        if pc == end || pc == HARD_FAULT {
            break;
        }
    }
    let faulted = emu.core(0).regs.r[15] == HARD_FAULT;
    let stkof = emu.mmio_read32(CFSR) & STKOF != 0;
    assert_eq!(faulted, stkof, "cfsr {:#x}", emu.mmio_read32(CFSR));
    faulted
}

#[test]
fn every_form_faults_one_doubleword_past_the_limit_and_not_at_it() {
    for psp in [false, true] {
        for (name, code) in DOWN {
            assert!(
                !run(&mut board(code, SP - 16, psp), code),
                "{name}: at the limit"
            );
            let mut emu = board(code, SP - 8, psp);
            assert!(run(&mut emu, code), "{name}: past the limit, psp {psp}");
            for i in 1..=8 {
                assert_eq!(
                    emu.peek(SP - 4 * i),
                    0x5AFE_0000 + i,
                    "{name}: word {i} written"
                );
            }
        }
    }
}

#[test]
fn the_fault_returns_to_the_instruction_with_sp_as_it_was() {
    // A limit the fault's own 32 bytes fit above, and the instruction's 48 don't.
    let code = &[0xB08C]; // sub sp, #48
    let mut emu = board(code, SP - 40, false);
    assert!(run(&mut emu, code));
    assert_eq!(
        emu.core(0).regs.r[13],
        SP - 32,
        "the frame just under the old SP"
    );
    assert_eq!(emu.peek(SP - 32 + 24), THREAD, "its return address");
}

#[test]
fn others_and_no_limit_are_left_alone() {
    // A store below SP without writeback, a load of SP's neighbour, an LDM of other registers.
    for code in [
        &[0xF84D, 0x0C10][..], // str r0, [sp, #-16]
        &[0xED0D, 0x0A04],     // vstr s0, [sp, #-16]
        &[0xF1A1, 0x0110],     // sub.w r1, r1, #16
        &[0xE922, 0x000F],     // stmdb r2!, {r0-r3}
    ] {
        assert!(!run(&mut board(code, SP - 8, false), code), "{code:x?}");
    }
    for (name, code) in DOWN {
        assert!(
            !run(&mut board(code, 0, false), code),
            "{name}: no limit set"
        );
    }
}

#[test]
fn an_instruction_its_condition_skips_does_not_fault() {
    let code = &[0xBF08, 0xB084]; // it eq ; subeq sp, #16 with Z clear
    assert!(!run(&mut board(code, SP - 8, false), code));
}
