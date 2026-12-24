//! SRAM bank contention between the two cores (opt-in: `Emulator::enable_sram_contention`).
//!
//! RP2350 datasheet 2.1.1: the bus fabric arbitrates each SRAM bank (SRAM0-7 word-striped,
//! SRAM8, SRAM9: `memory::bank_for_address`) cycle by cycle; when two managers reach the same
//! bank in one clock, the one of higher priority goes first, the other waits ("high-priority
//! managers never experience delays caused by accesses from low-priority managers"). The image
//! this model is for sets core 0 high (BUS_PRIORITY.PROC0), and runs no DMA.
//!
//! The Serial driver runs a quantum of core 0, then the same quantum of core 1. So: core 0
//! records, over the cycles each of its instructions takes in the quantum, the banks that
//! instruction touched (its fetch and its data); core 1, run after, waits one cycle for each of
//! its accesses to a bank core 0 held in a cycle its instruction overlaps. Within one
//! instruction the cycle of each access isn't known, so an instruction's banks stand for all its
//! cycles: coarser than the part's per-cycle arbitration (it can charge a collision the part
//! wouldn't, within one instruction of core 0's, and never misses one the part would charge,
//! except where core 0's instruction runs past the quantum's end). Core 0 is never delayed.
//! Off, nothing here runs.

use crate::memory::bank_for_address;

/// The most SRAM accesses one instruction makes that are charged (an LDM or STM of all sixteen
/// registers, its fetch, and a vector table's read on an exception's entry stay under it).
const MOST_ACCESSES: usize = 40;

pub(crate) struct Contention {
    /// The quantum's first cycle.
    quantum_start: u64,
    /// Core 0's banks in each cycle of the quantum, bit k for bank k.
    core0: Vec<u16>,
    /// Per core: its instruction's first cycle and the word it was fetched from, and the banks of
    /// its SRAM accesses so far.
    start: [u64; 2],
    fetched: [u32; 2],
    banks: [[u8; MOST_ACCESSES]; 2],
    count: [usize; 2],
    /// The cycles core 1 has waited, all told.
    pub(crate) core1_waited: u64,
}

impl Contention {
    pub(crate) fn new(quantum: u32) -> Self {
        Contention {
            quantum_start: 0,
            core0: vec![0; quantum as usize],
            start: [0; 2],
            fetched: [0; 2],
            banks: [[0; MOST_ACCESSES]; 2],
            count: [0; 2],
            core1_waited: 0,
        }
    }

    /// A quantum begins at `start`: core 0's banks forgotten.
    pub(crate) fn quantum(&mut self, start: u64) {
        self.quantum_start = start;
        self.core0.fill(0);
    }

    /// Core `core`'s instruction at `pc` begins at its clock `now`: its fetch is its first access,
    /// one an instruction (`CoreCounters::sram_fetches`'s count, the core fetching even where the
    /// emulator's decode cache spares it the read).
    pub(crate) fn begin(&mut self, pc: u32, core: usize, now: u64) {
        self.start[core] = now;
        self.count[core] = 0;
        self.fetched[core] = pc & !3;
        self.push(pc, core);
    }

    /// Core `core` reads or writes `addr`; the bus's read of the instruction's own word is its
    /// fetch, counted at `begin`.
    pub(crate) fn note(&mut self, addr: u32, core: usize) {
        if addr & !3 != self.fetched[core] {
            self.push(addr, core);
        }
    }

    fn push(&mut self, addr: u32, core: usize) {
        if let Some(bank) = bank_for_address(addr)
            && self.count[core] < MOST_ACCESSES
        {
            self.banks[core][self.count[core]] = bank;
            self.count[core] += 1;
        }
    }

    /// Core `core`'s instruction has taken `cycles`: the cycles it waits for core 0. Core 0's
    /// banks are recorded over its cycles in the quantum, and it waits none.
    pub(crate) fn end(&mut self, cycles: u32, core: usize) -> u32 {
        let len = self.core0.len();
        let first = (self.start[core].saturating_sub(self.quantum_start) as usize).min(len);
        let last = (first + cycles.max(1) as usize).min(len);
        let accesses = &self.banks[core][..self.count[core]];
        if core == 0 {
            let mask = accesses.iter().fold(0u16, |m, &b| m | 1 << b);
            for c in &mut self.core0[first..last] {
                *c |= mask;
            }
            return 0;
        }
        let held = self.core0[first..last].iter().fold(0u16, |m, &c| m | c);
        let waits = accesses.iter().filter(|&&b| held & (1 << b) != 0).count() as u32;
        self.core1_waited += u64::from(waits);
        waits
    }
}
