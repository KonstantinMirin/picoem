//! The XIP cache and what a miss costs: flash read through the QMI.
//!
//! RP2350 datasheet 4.4.1: "16 kB, two-way set-associative, 1 cycle hit", 8-byte lines (4.4.1.1),
//! bits 12:3 of the address selecting the set, one cache for both cores. Bits 27:26 of the address
//! pick the view: 0x10 cached, 0x14 and 0x1c uncached (every read goes to flash and nothing is
//! allocated), 0x18 the maintenance writes. A miss reads its line from flash over the one QMI
//! (12.14). The QMI's timing is as the bootrom leaves it (`XipTiming::BOOTROM`): a line that
//! follows on from the last while the chip select is still held needs only its data; any other
//! waits for the chip select to come up and stay up its minimum time first.
//!
//! What it leaves out. Which way a miss evicts isn't documented: the least recently used one here.
//! The core waits for the whole line, its prefetch of the next line is not credited, and a 4-byte
//! instruction's second line is read after the instruction's data: each makes a miss dearer than
//! the part's. Writes to flash, the cache's maintenance window, pinned lines and DMA reads of
//! flash cost nothing and change nothing. The two cores run a quantum at a time, and only the last
//! read is remembered, so the quantum must not exceed a line's read (`Emulator::enable_xip_cache`).

/// The sets of a 16 kB, two-way cache of 8-byte lines.
const SETS: usize = 1024;

/// What the QMI's reads of flash cost, in system clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct XipTiming {
    /// A line on its own: command, address, dummy cycles and data.
    pub line: u32,
    /// A line that follows on from the last: its data alone.
    pub next_line: u32,
    /// How long the chip select stays up after a read, for a read that follows on.
    pub cooldown: u32,
    /// How long the chip select stays down before the next read, once it went down.
    pub deselect: u32,
    /// The boundary no read follows on across, in bytes (a power of two).
    pub page: u32,
}

impl XipTiming {
    /// As the bootrom leaves flash, at a third of the system clock (5.2.7, table 463's first
    /// mode, EBh quad): 8 serial clocks of command, 6 of address, 6 of mode and dummy bits, 16 of
    /// data. Its `M0_TIMING` (pico-bootrom-rp2350 c6cdb17, `varm_generic_flash.c`,
    /// `s_varm_api_crit_flash_select_xip_read_mode`): COOLDOWN 1, 64 clocks plus half a serial
    /// clock rounded up; MIN_DESELECT 7, after half a serial clock; PAGEBREAK 1024.
    pub const BOOTROM: XipTiming = XipTiming {
        line: 3 * (8 + 6 + 6 + 16),
        next_line: 3 * 16,
        cooldown: 64 + 2,
        deselect: 2 + 7,
        page: 1024,
    };
}

/// What the cache did since it was enabled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct XipStats {
    pub hits: u64,
    pub misses: u64,
    /// The misses that only paid for their data.
    pub followed_on: u64,
    /// The clocks each core waited.
    pub waited: [u64; 2],
}

/// The cache, its flash, and where each core stands with them.
#[derive(Clone)]
pub(crate) struct XipCache {
    timing: XipTiming,
    /// Each set's two lines, and which was used last.
    lines: Vec<[u32; 2]>,
    recent: Vec<u8>,
    /// The QMI: busy until, for whom and with how long a read; the line that would follow on;
    /// None before its first read.
    free_at: Option<u64>,
    reader: usize,
    reading: u64,
    next: u32,
    /// Per core: the line it fetches instructions from, its clock when the present instruction
    /// began, and what that instruction has waited so far, one read after the other.
    fetching: [u32; 2],
    began: [u64; 2],
    waited: [u64; 2],
    /// Where the present instruction is: reading it to decode it is not a data read.
    pc: [u32; 2],
    stats: XipStats,
}

const NONE: u32 = u32::MAX;
/// The "instruction" that enters an exception (`XipCache::begin`): not in flash.
pub(crate) const ENTRY: u32 = u32::MAX - 1;

/// A read of flash at `addr`: its downstream line, and whether the cache is looked up (bits
/// 27:26, 4.4.1). NONE for the maintenance view, which takes writes only.
fn view(addr: u32) -> (u32, bool) {
    let line = (addr & 0x03FF_FFFF) >> 3;
    match (addr >> 26) & 3 {
        0 => (line, true),
        2 => (NONE, false),
        _ => (line, false),
    }
}

impl XipCache {
    pub(crate) fn new(timing: XipTiming) -> Self {
        XipCache {
            timing,
            lines: vec![[NONE; 2]; SETS],
            recent: vec![0; SETS],
            free_at: None,
            reader: 0,
            reading: 0,
            next: NONE,
            fetching: [NONE; 2],
            began: [0; 2],
            waited: [0; 2],
            pc: [NONE; 2],
            stats: XipStats::default(),
        }
    }

    /// Empty, as the bootrom leaves it after a reset ("an invalidate by set/way on every line").
    pub(crate) fn reset(&mut self) {
        *self = XipCache::new(self.timing);
    }

    pub(crate) fn stats(&self) -> XipStats {
        self.stats
    }

    /// The clocks `core` waits at `now` for `line` (its downstream address over 8), through the
    /// cache if `cached`.
    fn read(&mut self, line: u32, cached: bool, now: u64, core: usize) -> u64 {
        if cached {
            let set = line as usize % SETS;
            if let Some(way) = self.lines[set].iter().position(|l| *l == line) {
                self.recent[set] = way as u8;
                self.stats.hits += 1;
                return 0;
            }
            let way = 1 - self.recent[set];
            self.lines[set][way as usize] = line;
            self.recent[set] = way;
        }
        self.stats.misses += 1;
        let t = self.timing;
        let start = match self.free_at {
            None => now,
            Some(free_at) => {
                // The cores run a quantum at a time, so their clocks can differ by more than a
                // read: the other core's holds this one up by its own length at most.
                let ahead = free_at.saturating_sub(now);
                let ready = now
                    + if core == self.reader {
                        ahead
                    } else {
                        ahead.min(self.reading)
                    };
                let held = ready <= free_at + u64::from(t.cooldown);
                let page = u64::from(t.page / 8);
                if held && line == self.next && u64::from(line) % page != 0 {
                    self.stats.followed_on += 1;
                    self.reading = u64::from(t.next_line);
                    self.reader = core;
                    self.free_at = Some(ready + self.reading);
                    self.next = line + 1;
                    return ready + self.reading - now;
                }
                // The chip select goes down when this read comes, or when the cooldown ends.
                let down = if held {
                    ready
                } else {
                    free_at + u64::from(t.cooldown)
                };
                ready.max(down + u64::from(t.deselect))
            }
        };
        self.reading = u64::from(t.line);
        self.reader = core;
        self.free_at = Some(start + self.reading);
        self.next = line + 1;
        start + self.reading - now
    }

    /// The present instruction waits for `line`.
    fn wait_for(&mut self, line: u32, cached: bool, core: usize) {
        let now = self.began[core] + self.waited[core];
        self.waited[core] += self.read(line, cached, now, core);
    }

    /// The present instruction is in `line`: read, unless the core has it from the one before.
    fn fetch(&mut self, line: u32, core: usize) {
        if line != self.fetching[core] {
            self.fetching[core] = line;
            let (line, cached) = view(line << 3);
            self.wait_for(line, cached, core);
        }
    }

    /// An instruction at `pc` begins on `core` at its clock `now`; at `ENTRY`, the entry to an
    /// exception, which reads its vector.
    pub(crate) fn begin(&mut self, pc: u32, core: usize, now: u64) {
        (self.began[core], self.waited[core], self.pc[core]) = (now, 0, pc);
        if pc == ENTRY {
            return;
        }
        if pc >> 28 == 1 {
            self.fetch(pc >> 3, core);
        } else {
            self.fetching[core] = NONE;
        }
    }

    /// A read of flash at `addr` by the present instruction.
    pub(crate) fn data(&mut self, addr: u32, core: usize) {
        // Not to decode it, nor by a DMA between two.
        if self.pc[core] != NONE && addr.wrapping_sub(self.pc[core]) >= 4 {
            let (line, cached) = view(addr);
            if line != NONE {
                self.wait_for(line, cached, core);
            }
        }
    }

    /// The clocks the present instruction waited, `wide` if it is four bytes long, which can end
    /// in the next line.
    pub(crate) fn end(&mut self, wide: bool, core: usize) -> u32 {
        let pc = std::mem::replace(&mut self.pc[core], NONE);
        if pc != ENTRY && pc >> 28 == 1 && wide {
            self.fetch((pc + 3) >> 3, core);
        }
        self.stats.waited[core] += self.waited[core];
        self.waited[core] as u32
    }
}
