//! The XIP cache's misses (`Emulator::enable_xip_cache`), RP2350 datasheet 4.4.1: 16 kB, two ways,
//! 8-byte lines, bits 12:3 selecting the set, bits 27:26 the view; a miss read over the QMI
//! (12.14), following on from the last while the chip select is held, else after its deselect.
//! Each program's extra clocks against the same program's with every read a hit, and against a
//! count worked by hand from `TIMING`.

use rp2350_emu::{Config, Emulator, EmulatorBuilder, XipStats, XipTiming};

const FLASH: u32 = 0x1000_0000;
const SRAM_CODE: u32 = 0x2000_0100;
/// Costs a hand can add: a line alone 100, one that follows on 7, the chip select held 40 after a
/// read, down 5 before the next, no following on across 1 kB.
const TIMING: XipTiming = XipTiming {
    line: 100,
    next_line: 7,
    cooldown: 40,
    deselect: 5,
    page: 1024,
};
/// A line read while the chip select is still up from the last read, not following on.
const AFTER: u64 = 100 + 5;
const NOP: u16 = 0xBF00;
/// `B .`
const SPIN: u16 = 0xE7FE;
/// 8 kB apart: the same set.
const WAY: usize = 8 * 1024;

fn emulator(flash: &[u16], timing: Option<XipTiming>) -> Emulator {
    let mut emu = both_cores(flash, timing);
    emu.core_mut(1).halt();
    emu
}

fn both_cores(flash: &[u16], timing: Option<XipTiming>) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .expect("build");
    let bytes: Vec<u8> = flash.iter().flat_map(|h| h.to_le_bytes()).collect();
    emu.load_flash(&bytes);
    start(&mut emu, FLASH);
    if let Some(timing) = timing {
        emu.enable_xip_cache(timing);
    }
    emu
}

/// Halfwords into SRAM at `addr`, word by word.
fn poke_code(emu: &mut Emulator, addr: u32, code: &[u16]) {
    let mut code = code.to_vec();
    code.resize(code.len().next_multiple_of(2), NOP);
    for (i, pair) in code.chunks(2).enumerate() {
        emu.poke(
            addr + 4 * i as u32,
            u32::from(pair[0]) | u32::from(pair[1]) << 16,
        );
    }
}

fn start(emu: &mut Emulator, pc: u32) {
    let core = emu.core_mut(0);
    core.regs.r[13] = 0x2004_0000;
    core.regs.r[15] = pc;
    core.regs.xpsr |= 1 << 24;
}

/// Core 0's clocks until it first reaches `end`.
fn clocks_to(emu: &mut Emulator, end: u32) -> u64 {
    for _ in 0..100_000 {
        if emu.core(0).regs.r[15] == end {
            return emu.core_cycles(0);
        }
        emu.step().expect("step");
    }
    panic!("never at {end:#x}");
}

/// What the misses add, from reset to `end`.
fn extra(flash: &[u16], end: u32) -> u64 {
    let hits = clocks_to(&mut emulator(flash, None), end);
    clocks_to(&mut emulator(flash, Some(TIMING)), end) - hits
}

/// Branch from halfword `from` to halfword `to` (B.W, encoding T4).
fn branch(flash: &mut [u16], from: usize, to: usize) {
    let offset = (to as i32 - from as i32 - 2) * 2;
    let s = u32::from(offset < 0);
    let bits = (offset as u32) >> 1;
    let (i1, i2) = ((bits >> 22) & 1, (bits >> 21) & 1);
    let (j1, j2) = ((i1 ^ 1) ^ s, (i2 ^ 1) ^ s);
    flash[from] = (0xF000 | s << 10 | (bits >> 11) & 0x3FF) as u16;
    flash[from + 1] = (0x9000 | j1 << 13 | j2 << 11 | bits & 0x7FF) as u16;
}

/// Code in SRAM loading a word from each of `addresses` in `order` (`LDR r5, [rN]`, the n-th
/// address in rN), with `pause` turns of a delay loop before the loads `order` marks with
/// `None`; what the misses add.
fn loads(addresses: &[u32], order: &[Option<usize>], pause: u8) -> u64 {
    let mut code = Vec::new();
    for o in order {
        match o {
            Some(n) => code.push(0x6805 | (*n as u16) << 3),
            // MOVS r6, #pause; SUBS r6, #1; BNE the SUBS.
            None => code.extend([0x2600 | u16::from(pause), 0x3E01, 0xD1FD]),
        }
    }
    code.push(SPIN);
    let end = SRAM_CODE + 2 * (code.len() as u32 - 1);
    let run = |timing| {
        let mut emu = emulator(&vec![NOP; 16 * 1024], timing);
        poke_code(&mut emu, SRAM_CODE, &code);
        start(&mut emu, SRAM_CODE);
        for (n, a) in addresses.iter().enumerate() {
            emu.core_mut(0).regs.r[n] = *a;
        }
        clocks_to(&mut emu, end)
    };
    run(Some(TIMING)) - run(None)
}

#[test]
fn a_straight_run_pays_one_line_and_then_only_data() {
    // Four 2-byte NOPs a line: 8 lines, then the spin in the ninth.
    let mut flash = vec![NOP; 40];
    flash[32] = SPIN;
    assert_eq!(extra(&flash, FLASH + 64), 100 + 7 * 7);
}

#[test]
fn a_loop_that_fits_pays_once() {
    let mut flash = vec![NOP; 64];
    // MOVS r0, #20; loop: 15 NOPs; SUBS r0, #1; BNE loop; spin.
    flash[0] = 0x2014;
    flash[16] = 0x3801;
    flash[17] = 0xD100 | (-18i16 as u16 & 0xFF);
    flash[18] = SPIN;
    // Halfwords 0 to 18: lines 0 to 4, once.
    assert_eq!(extra(&flash, FLASH + 36), 100 + 4 * 7);
}

/// Hop between `n` places one way apart, twenty rounds; each hop's line, once or every time.
fn hops(n: usize) -> u64 {
    let mut flash = vec![NOP; n * WAY / 2 + 64];
    flash[0] = 0x2014; // MOVS r0, #20
    for k in 0..n {
        let here = k * WAY / 2 + 4;
        if k + 1 < n {
            branch(&mut flash, here, here + WAY / 2);
        } else {
            // SUBS r0, #1; BEQ past the branch back; branch back to the first.
            flash[here] = 0x3801;
            flash[here + 1] = 0xD001;
            branch(&mut flash, here + 2, 4);
            flash[here + 4] = SPIN;
        }
    }
    let end = FLASH + 2 * ((n - 1) * WAY / 2 + 8) as u32;
    extra(&flash, end)
}

#[test]
fn two_ways_hold_two_lines_of_a_set_and_a_third_evicts() {
    // Line 0, line 1 after it, then line 1 of the next way, the chip select still up.
    assert_eq!(hops(2), 100 + 7 + AFTER);
    // Three lines of one set, the least recently used going each time: every hop misses.
    assert_eq!(hops(3), 100 + 7 + (20 * 3 - 1) * AFTER);
}

#[test]
fn a_hit_keeps_its_line_and_the_other_way_goes() {
    // A, B and C in one set: A B A C A. The hit on A makes B the one C evicts, and A stays.
    let a = FLASH + 0x100;
    let order = [0, 1, 0, 2, 0].map(Some);
    assert_eq!(loads(&[a, a + 8192, a + 16384], &order, 0), 100 + 2 * AFTER);
}

#[test]
fn bits_12_to_3_pick_the_set() {
    // 4 kB apart: A and C share a set, B has its own; all three stay.
    let a = FLASH + 0x100;
    let order = [0, 1, 2, 0, 1, 2].map(Some);
    assert_eq!(loads(&[a, a + 4096, a + 8192], &order, 0), 100 + 2 * AFTER);
}

#[test]
fn the_next_line_follows_on_only_while_the_chip_select_is_up() {
    let a = FLASH + 0x100;
    assert_eq!(loads(&[a, a + 8], &[Some(0), Some(1)], 0), 100 + 7);
    // A pause past the cooldown: the chip select went down, long enough ago.
    let paused = [Some(0), None, Some(1)];
    assert_eq!(loads(&[a, a + 8], &paused, 50), 100 + 100);
}

#[test]
fn nothing_follows_on_across_a_page() {
    let a = FLASH + 0x3F8;
    assert_eq!(loads(&[a, a + 8], &[Some(0), Some(1)], 0), 100 + AFTER);
}

#[test]
fn the_uncached_views_read_flash_every_time_and_allocate_nothing() {
    let offset = 0x100;
    let (cached, uncached, untranslated) = (0x1000_0000, 0x1400_0000, 0x1C00_8000);
    let addresses = [uncached + offset, cached + offset, untranslated + offset];
    // Twice uncached, then cached: its line not there yet; then a hit; then untranslated.
    let order = [0, 0, 1, 1, 2].map(Some);
    assert_eq!(loads(&addresses, &order, 0), 100 + 3 * AFTER);
}

#[test]
fn a_literal_in_flash_is_a_line_too() {
    // LDR r0, [pc, #64] from line 0: its literal's line; then the spin on line 0.
    let mut flash = vec![NOP; 64];
    flash[0] = 0x4810;
    flash[1] = SPIN;
    assert_eq!(extra(&flash, FLASH + 2), 100 + AFTER);
}

#[test]
fn a_four_byte_instruction_ending_in_the_next_line_reads_it() {
    // Three NOPs, then a B.W at bytes 6 to 9, to line 5: a NOP there, then the spin.
    let mut flash = vec![NOP; 64];
    branch(&mut flash, 3, 20);
    flash[21] = SPIN;
    assert_eq!(extra(&flash, FLASH + 42), 100 + 7 + AFTER);
}

/// Code in SRAM entering exception `number` (`code`, with r1 and r2 as given), its vector in a
/// table in flash at 4 kB to a handler in SRAM; what the misses add by the handler.
fn vector(number: usize, code: &[u16], r1: u32, r2: u32) -> u64 {
    let table = 0x1000;
    let mut flash = vec![NOP; table / 2 + 2 * 64];
    let handler = 0x2000_0200u32 | 1;
    flash[table / 2 + 2 * number] = handler as u16;
    flash[table / 2 + 2 * number + 1] = (handler >> 16) as u16;
    let run = |timing| {
        let mut emu = emulator(&flash, timing);
        poke_code(&mut emu, SRAM_CODE, code);
        poke_code(&mut emu, 0x2000_0200, &[SPIN]);
        start(&mut emu, SRAM_CODE);
        let core = emu.core_mut(0);
        core.ppb.vtor = FLASH + table as u32;
        (core.regs.r[1], core.regs.r[2]) = (r1, r2);
        clocks_to(&mut emu, 0x2000_0200)
    };
    run(Some(TIMING)) - run(None)
}

#[test]
fn an_exception_reads_its_vector_from_flash() {
    // SVC #0: taken by the instruction itself.
    assert_eq!(vector(11, &[0xDF00, SPIN], 0, 0), 100);
    // PendSV, pended through ICSR (STR r2, [r1]) and taken before the next instruction.
    assert_eq!(vector(14, &[0x600A, SPIN], 0xE000_ED04, 1 << 28), 100);
}

#[test]
fn the_other_cores_read_holds_this_one_up() {
    // Core 1 starts on another line at the same clock: the one QMI reads core 0's first.
    let mut flash = vec![NOP; 64];
    flash[1] = SPIN;
    flash[33] = SPIN;
    let mut emu = both_cores(&flash, Some(TIMING));
    let core = emu.core_mut(1);
    core.regs.r[13] = 0x2005_0000;
    core.regs.r[15] = FLASH + 64;
    core.regs.xpsr |= 1 << 24;
    for _ in 0..400 {
        emu.step().expect("step");
    }
    assert_eq!(emu.xip_stats().expect("enabled").waited, [100, 100 + AFTER]);
}

#[test]
fn a_reset_empties_the_cache_and_idles_the_qmi() {
    let mut flash = vec![NOP; 40];
    flash[32] = SPIN;
    let mut emu = emulator(&flash, Some(TIMING));
    clocks_to(&mut emu, FLASH + 64);
    for _ in 0..1000 {
        emu.step().expect("step");
    }
    emu.reset();
    assert_eq!(emu.xip_stats(), Some(XipStats::default()));
    emu.core_mut(1).halt();
    start(&mut emu, FLASH);
    let hits = clocks_to(&mut emulator(&flash, None), FLASH + 64);
    assert_eq!(clocks_to(&mut emu, FLASH + 64) - hits, 100 + 7 * 7);
}

#[test]
fn code_in_sram_and_a_run_without_it_pay_nothing() {
    let flash = vec![SPIN; 8];
    let mut emu = emulator(&flash, Some(TIMING));
    emu.poke(0x2000_0100, 0xBF00_BF00);
    emu.poke(0x2000_0104, 0xE7FE_BF00);
    start(&mut emu, 0x2000_0100);
    clocks_to(&mut emu, 0x2000_0106);
    assert_eq!(emu.xip_stats().expect("enabled").misses, 0);
    assert_eq!(emulator(&flash, None).xip_stats(), None);
}

#[test]
#[should_panic(expected = "exceeds a line's read")]
fn a_quantum_longer_than_a_read_is_refused() {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1000)
        .build()
        .expect("build");
    emu.enable_xip_cache(TIMING);
}

#[test]
fn the_bootroms_flash_costs_what_the_datasheet_says() {
    // Table 463's first mode, EBh quad at a third of the system clock: 36 serial clocks for a line,
    // of which 16 are its data; the bootrom's COOLDOWN 1, MIN_DESELECT 7 and PAGEBREAK 1024, each
    // after half a serial clock.
    assert_eq!(
        XipTiming::BOOTROM,
        XipTiming {
            line: 108,
            next_line: 48,
            cooldown: 66,
            deselect: 9,
            page: 1024,
        }
    );
}
