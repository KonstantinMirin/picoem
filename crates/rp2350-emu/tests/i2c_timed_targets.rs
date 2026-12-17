//! Timed I2C with attached targets, through the public `Emulator` API.
//!
//! The register traffic replays embassy-rp 0.10's async I2C driver
//! (`embassy-rp-0.10.0/src/i2c.rs`): `set_config_inner`, `setup`,
//! `write_async_internal`, `read_async_internal`, `wait_stop_det` and
//! `read_and_clear_abort_reason`, with its interrupt handler (mask all,
//! wake) standing in for the NVIC. Where the driver awaits, the test steps
//! the emulator one `clk_sys` cycle at a time until the I2C interrupt line
//! (`IC_INTR_STAT != 0`) is high, so the elapsed cycles are exact.
//!
//! Oracle for the cycle counts: the RP2350 datasheet formulas, worked by
//! hand below; the test reads nothing back from the emulator's timing.

use std::sync::{Arc, Mutex};

use rp2350_emu::peripherals::i2c::*;
use rp2350_emu::{Config, Emulator, EmulatorBuilder, I2cTarget};

const SYS_CLK_HZ: u32 = 150_000_000;
const RESETS_CLR: u32 = 0x4002_0000 + 0x3000;
const RESET_I2C0: u32 = 1 << 4;
const RESET_I2C1: u32 = 1 << 5;
/// The MLX90393 address firmware uses on its first bus.
const ADDR: u8 = 0x0C;

// --- The hand computation -------------------------------------------------
//
// embassy-rp `set_config_inner` at clk_peri = clk_sys = 150 MHz, 400 kHz:
//   period = (150_000_000 + 400_000 / 2) / 400_000 = 375 (integer division)
//   lcnt   = 375 * 3 / 5 = 225
//   hcnt   = 375 - 225   = 150
//   spklen = lcnt / 16   = 14 (lcnt >= 16)
// IC_CON keeps its reset value: fast mode (Table 1109), restart enabled.
// Datasheet §12.2.14.1, Figure 94, ic_clk = clk_sys (§12.2.1.2):
//   SCL high = HCNT + SPKLEN + 7 = 150 + 14 + 7 = 171
//   SCL low  = LCNT + 1          = 226
//   bit      = 171 + 226         = 397
// Table 1105 (fast mode): tHD;STA = tSU;STA = tSU;STO = HCNT = 150.
//
// write_read(ADDR, [reg], [7 bytes]):
//   START hold                         150
//   address + W, 9 bits
//   reg byte, 9 bits
//   repeated START: low 226 + tSU;STA 150 + tHD;STA 150 = 526
//   address + R, 9 bits
//   7 data bytes, 63 bits
//   STOP: low 226 + tSU;STO 150        = 376
// bits = 9 + 9 + 9 + 63 = 90; 90 x 397 = 35730
// framing = 150 + 526 + 376 = 1052
// STOP_DET after 35730 + 1052 = 36782 cycles.
//
// The RX_FULL interrupt (RX_TL = 6) rises when the 7th byte is in, after
// its 8 bits: 150 + 526 + (9 + 9 + 9 + 6 x 9 + 8) x 397 = 676 + 89 x 397
// = 676 + 35333 = 36009.
const HCNT: u32 = 150;
const LCNT: u32 = 225;
const SPKLEN: u32 = 14;
const WRITE_READ_CYCLES: u64 = 36782;
const RX_FULL_CYCLES: u64 = 36009;

/// One target event.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Ev {
    Start(u8, bool),
    Write(u8),
    Read(u8),
    Stop,
}

/// A register-file target: a write sets the register pointer, reads
/// stream the bytes from there.
struct RegisterFile {
    log: Arc<Mutex<Vec<Ev>>>,
    regs: [u8; 16],
    ptr: usize,
    first_write: bool,
}

impl I2cTarget for RegisterFile {
    fn start(&mut self, address: u8, read: bool) -> bool {
        self.log.lock().unwrap().push(Ev::Start(address, read));
        self.first_write = true;
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        self.log.lock().unwrap().push(Ev::Write(byte));
        if self.first_write {
            self.ptr = byte as usize % self.regs.len();
            self.first_write = false;
        }
        true
    }
    fn read(&mut self) -> u8 {
        let b = self.regs[self.ptr % self.regs.len()];
        self.ptr += 1;
        self.log.lock().unwrap().push(Ev::Read(b));
        b
    }
    fn stop(&mut self) {
        self.log.lock().unwrap().push(Ev::Stop);
    }
}

fn register_file(log: &Arc<Mutex<Vec<Ev>>>) -> Box<RegisterFile> {
    let mut regs = [0u8; 16];
    for (i, r) in regs.iter_mut().enumerate() {
        *r = 0x10u8.wrapping_add(0x11u8.wrapping_mul(i as u8));
    }
    Box::new(RegisterFile {
        log: Arc::clone(log),
        regs,
        ptr: 0,
        first_write: false,
    })
}

/// A Serial emulator stepping one cycle per `step()`, cores halted.
fn emulator() -> Emulator {
    let mut emu = EmulatorBuilder::new(Config {
        sys_clk_hz: SYS_CLK_HZ,
    })
    .step_quantum(1)
    .build()
    .unwrap();
    emu.core_mut(0).halt();
    emu.core_mut(1).halt();
    // embassy-rp `new_inner`: reset::reset + unreset_wait for the block.
    emu.mmio_write32(RESETS_CLR, RESET_I2C0 | RESET_I2C1);
    emu
}

/// embassy-rp 0.10 async I2C, register for register.
struct Embassy<'a> {
    emu: &'a mut Emulator,
    base: u32,
    /// Cycles the bus has run since the first IC_DATA_CMD write.
    cycles: u64,
    /// When each interrupt the driver waited for arrived.
    irq_at: Vec<u64>,
}

#[derive(Debug, PartialEq, Eq)]
enum Error {
    NoAcknowledge,
    Other(u32),
}

impl<'a> Embassy<'a> {
    fn new(emu: &'a mut Emulator, bus: u32, hcnt: u32) -> Self {
        let base = if bus == 0 { I2C0_BASE } else { I2C1_BASE };
        let mut me = Self {
            emu,
            base,
            cycles: 0,
            irq_at: Vec::new(),
        };
        // set_config_inner
        me.w(IC_ENABLE, 0);
        me.w(IC_FS_SCL_HCNT, hcnt);
        me.w(IC_FS_SCL_LCNT, LCNT);
        me.w(IC_FS_SPKLEN, SPKLEN);
        let hold = me.r(IC_SDA_HOLD);
        // sda_tx_hold_count = 150e6 * 3 / 1e7 + 1 = 46
        me.w(IC_SDA_HOLD, (hold & !0xFFFF) | 46);
        me.w(IC_ENABLE, 1);
        // new_async: mask everything
        me.w(IC_INTR_MASK, 0);
        me
    }

    fn w(&mut self, off: u32, v: u32) {
        self.emu.mmio_write32(self.base + off, v);
    }
    fn r(&mut self, off: u32) -> u32 {
        self.emu.mmio_read32(self.base + off)
    }
    fn modify_mask(&mut self, set: u32) {
        let m = self.r(IC_INTR_MASK);
        self.w(IC_INTR_MASK, m | set);
    }

    /// The task sleeps until the interrupt; then the handler masks every
    /// source and wakes it.
    fn wait_irq(&mut self) {
        for _ in 0..1_000_000 {
            self.emu.step().unwrap();
            self.cycles += 1;
            if self.r(IC_INTR_STAT) != 0 {
                self.irq_at.push(self.cycles);
                self.w(IC_INTR_MASK, 0);
                return;
            }
        }
        panic!("no I2C interrupt");
    }

    fn setup(&mut self, addr: u16) {
        self.w(IC_ENABLE, 0);
        self.w(IC_TAR, addr as u32);
        self.w(IC_ENABLE, 1);
    }

    fn read_and_clear_abort_reason(&mut self) -> Result<(), Error> {
        let reason = self.r(IC_TX_ABRT_SOURCE);
        if reason != 0 {
            self.r(IC_CLR_TX_ABRT);
            if reason & 0b111 != 0 {
                Err(Error::NoAcknowledge)
            } else {
                Err(Error::Other(reason))
            }
        } else {
            Ok(())
        }
    }

    fn write_async_internal(&mut self, bytes: &[u8], send_stop: bool) -> Result<(), Error> {
        let mut it = bytes.iter().peekable();
        let res = 'xmit: loop {
            let space = 16 - self.r(IC_TXFLR);
            for _ in 0..space {
                if let Some(&b) = it.next() {
                    let last = it.peek().is_none();
                    let stop = if last && send_stop { 1 << 9 } else { 0 };
                    self.w(IC_DATA_CMD, stop | b as u32);
                } else {
                    break 'xmit Ok(());
                }
            }
            // wait_on: f first, then g, then sleep.
            loop {
                if let e @ Err(_) = self.read_and_clear_abort_reason() {
                    break 'xmit e;
                } else if self.r(IC_TXFLR) < 16 {
                    break;
                }
                self.w(IC_TX_TL, 1);
                self.modify_mask(INT_TX_EMPTY | INT_TX_ABRT);
                self.wait_irq();
            }
        };
        self.wait_stop_det(res, send_stop)
    }

    fn read_async_internal(
        &mut self,
        buffer: &mut [u8],
        restart: bool,
        send_stop: bool,
    ) -> Result<(), Error> {
        let mut remaining = buffer.len();
        let mut remaining_queue = buffer.len();
        let mut abort = Ok(());
        while remaining > 0 {
            let space = 16 - self.r(IC_TXFLR) as usize;
            let mut batch = 0u32;
            for _ in 0..remaining_queue.min(space) {
                remaining_queue -= 1;
                let last = remaining_queue == 0;
                batch += 1;
                let mut v = 1 << 8; // CMD = read
                if restart && remaining_queue == buffer.len() - 1 {
                    v |= 1 << 10;
                }
                if last && send_stop {
                    v |= 1 << 9;
                }
                self.w(IC_DATA_CMD, v);
            }
            let res = loop {
                let rxfifo = self.r(IC_RXFLR);
                if let Err(e) = self.read_and_clear_abort_reason() {
                    break Err(e);
                } else if rxfifo >= batch {
                    break Ok(rxfifo);
                }
                self.w(IC_RX_TL, batch - 1);
                self.modify_mask(INT_RX_FULL | INT_TX_ABRT);
                self.wait_irq();
            };
            match res {
                Err(e) => {
                    abort = Err(e);
                    break;
                }
                Ok(rxfifo) => {
                    let n = (rxfifo as usize).min(remaining);
                    let received = buffer.len() - remaining;
                    for b in &mut buffer[received..received + n] {
                        *b = self.r(IC_DATA_CMD) as u8;
                    }
                    remaining -= n;
                }
            }
        }
        self.wait_stop_det(abort, send_stop)
    }

    fn wait_stop_det(&mut self, had_abort: Result<(), Error>, do_stop: bool) -> Result<(), Error> {
        if had_abort.is_err() || do_stop {
            let had_abort2 = loop {
                let abort = self.read_and_clear_abort_reason();
                if had_abort.is_ok() && abort.is_err() {
                    break abort;
                } else if self.r(IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                    break Ok(());
                }
                self.modify_mask(INT_STOP_DET | INT_TX_ABRT);
                self.wait_irq();
            };
            self.r(IC_CLR_STOP_DET);
            had_abort.and(had_abort2)
        } else {
            had_abort
        }
    }

    fn write_read_async(
        &mut self,
        addr: u16,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        self.setup(addr);
        self.write_async_internal(bytes, false)?;
        self.read_async_internal(buffer, true, true)
    }
}

/// write_read of 1 byte out, 7 in on I2C`bus` with the given HCNT; the
/// bytes, the target's log, the elapsed cycles and the interrupt times.
fn write_read(bus: usize, hcnt: u32, rise: u32) -> ([u8; 7], Vec<Ev>, u64, Vec<u64>) {
    let log = Arc::new(Mutex::new(Vec::new()));
    let mut emu = emulator();
    assert!(
        emu.attach_i2c_target(bus, ADDR, register_file(&log))
            .is_none()
    );
    emu.set_i2c_scl_rise_cycles(bus, rise);
    let mut drv = Embassy::new(&mut emu, bus as u32, hcnt);
    let mut buf = [0u8; 7];
    drv.write_read_async(ADDR as u16, &[0x03], &mut buf)
        .unwrap();
    let (cycles, irqs) = (drv.cycles, drv.irq_at.clone());
    let events = log.lock().unwrap().clone();
    (buf, events, cycles, irqs)
}

#[test]
fn embassy_write_read_1_out_7_in_bytes_and_cycles() {
    let (buf, log, cycles, irqs) = write_read(0, HCNT, 0);
    // Register file: reg[i] = 0x10 + 0x11 i; pointer 3.
    assert_eq!(buf, [0x43, 0x54, 0x65, 0x76, 0x87, 0x98, 0xA9]);
    let mut expected = vec![
        Ev::Start(ADDR, false),
        Ev::Write(0x03),
        Ev::Start(ADDR, true),
    ];
    expected.extend(buf.iter().map(|&b| Ev::Read(b)));
    expected.push(Ev::Stop);
    assert_eq!(log, expected);
    // The driver slept twice: RX_FULL with all 7 bytes in, then STOP_DET.
    assert_eq!(irqs, vec![RX_FULL_CYCLES, WRITE_READ_CYCLES]);
    assert_eq!(cycles, WRITE_READ_CYCLES);
}

#[test]
fn embassy_write_read_on_bus_1() {
    let (buf, _, cycles, _) = write_read(1, HCNT, 0);
    assert_eq!(buf[0], 0x43);
    assert_eq!(cycles, WRITE_READ_CYCLES);
}

/// Seeded fault: HCNT one higher. Each of the 90 bits has one SCL high
/// (+1 each) and tHD;STA (x2: START and repeated START), tSU;STA and
/// tSU;STO are HCNT in fast mode (+4): 36782 + 94 = 36876.
#[test]
fn hcnt_plus_one_moves_the_measured_write_read_time() {
    let (_, _, cycles, _) = write_read(0, HCNT + 1, 0);
    assert_ne!(cycles, WRITE_READ_CYCLES);
    assert_eq!(cycles, WRITE_READ_CYCLES + 94);
}

/// SCL rise of 30 cycles: 90 bit highs + the repeated START's and the
/// STOP's rises = 92 rising edges: 36782 + 92 x 30 = 39542.
#[test]
fn scl_rise_adds_to_every_rising_edge() {
    let (_, _, cycles, _) = write_read(0, HCNT, 30);
    assert_eq!(cycles, WRITE_READ_CYCLES + 92 * 30);
}

/// No target at the address: embassy-rp sees ABRT_7B_ADDR_NOACK in
/// IC_TX_ABRT_SOURCE (kept until it reads IC_CLR_TX_ABRT) and returns
/// NoAcknowledge after the hardware STOP. Abort after START hold 150 + 9
/// x 397 = 3723; STOP_DET after STOP 226 + 150 = 376 more: 4099.
#[test]
fn embassy_write_read_to_an_absent_address_is_no_acknowledge() {
    let log = Arc::new(Mutex::new(Vec::new()));
    let mut emu = emulator();
    emu.attach_i2c_target(0, ADDR, register_file(&log));
    let mut drv = Embassy::new(&mut emu, 0, HCNT);
    let mut buf = [0u8; 7];
    let res = drv.write_read_async(0x0D, &[0x03], &mut buf);
    assert_eq!(res, Err(Error::NoAcknowledge));
    assert_eq!(drv.irq_at, vec![3723, 4099]);
    assert_eq!(drv.cycles, 4099);
    assert!(log.lock().unwrap().is_empty());
}

/// Two targets on one bus answer at their own addresses; the other bus
/// stays on the zero-time model and NACKs at once, as before.
#[test]
fn targets_per_bus_and_the_other_bus_unchanged() {
    let log_a = Arc::new(Mutex::new(Vec::new()));
    let log_b = Arc::new(Mutex::new(Vec::new()));
    let mut emu = emulator();
    emu.attach_i2c_target(1, 0x0C, register_file(&log_a));
    emu.attach_i2c_target(1, 0x0D, register_file(&log_b));
    {
        let mut drv = Embassy::new(&mut emu, 1, HCNT);
        let mut buf = [0u8; 2];
        drv.write_read_async(0x0D, &[0x05], &mut buf).unwrap();
        assert_eq!(buf, [0x65, 0x76]);
    }
    assert!(log_a.lock().unwrap().is_empty());
    assert_eq!(log_b.lock().unwrap().first(), Some(&Ev::Start(0x0D, false)));
    // I2C0, zero-time: the write NACKs before any cycle passes.
    emu.mmio_write32(I2C0_BASE + IC_TAR, 0x0C);
    emu.mmio_write32(I2C0_BASE + IC_ENABLE, 1);
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, (1 << 9) | 0x01);
    assert_ne!(
        emu.mmio_read32(I2C0_BASE + IC_RAW_INTR_STAT) & INT_TX_ABRT,
        0
    );
}

// --- Through the NVIC ------------------------------------------------------

/// A thread-mode core sleeping in a `wfe; b .-2` loop (embassy-executor's
/// thread `Executor::run` parks the same way) must take the I2C0
/// interrupt when RX_FULL rises: RP2350 datasheet Table 210 (M33 SCR),
/// SEVONPEND = 0: "Only enabled interrupts or events can wakeup the
/// processor". The handler does what embassy-rp's `InterruptHandler`
/// does first (IC_INTR_MASK = 0), then sets a flag.
///
/// Image at 0x2000_0000 (VTOR), hand-assembled Thumb:
///   0x200 main:    wfe                  bf20
///   0x202          b main               e7fd  (0x202 + 4 - 6 = 0x200)
///   0x210 handler: ldr r0, [pc, #12]    4803  (Align(0x214) + 12 = 0x220)
///   0x212          movs r1, #0          2100
///   0x214          str r1, [r0]         6001
///   0x216          ldr r0, [pc, #12]    4803  (Align(0x21a) + 12 = 0x224)
///   0x218          movs r1, #1          2101
///   0x21a          str r1, [r0]         6001
///   0x21c          bx lr                4770
///   0x21e          nop                  bf00
///   0x220          .word 0x4009_0030 (I2C0 IC_INTR_MASK)
///   0x224          .word 0x2000_1000 (flag)
/// Vector 16 + 36 = 52 (offset 0xd0) = handler | 1.
#[test]
fn i2c_rx_full_interrupt_wakes_a_core_sleeping_in_wfe() {
    const BASE: u32 = 0x2000_0000;
    const FLAG: u32 = 0x2000_1000;
    let mut image = vec![0u8; 0x228];
    let put32 = |img: &mut Vec<u8>, off: usize, v: u32| {
        img[off..off + 4].copy_from_slice(&v.to_le_bytes());
    };
    put32(&mut image, 0, BASE + 0x2000); // initial SP
    put32(&mut image, 4, BASE + 0x201); // reset
    put32(&mut image, 0xD0, BASE + 0x211); // IRQ 36: I2C0
    let code: [u16; 16] = [
        0xBF20, 0xE7FD, 0, 0, 0, 0, 0, 0, // main, pad to 0x210
        0x4803, 0x2100, 0x6001, 0x4803, 0x2101, 0x6001, 0x4770, 0xBF00,
    ];
    for (k, h) in code.iter().enumerate() {
        image[0x200 + 2 * k..0x202 + 2 * k].copy_from_slice(&h.to_le_bytes());
    }
    put32(&mut image, 0x220, I2C0_BASE + IC_INTR_MASK);
    put32(&mut image, 0x224, FLAG);

    let log = Arc::new(Mutex::new(Vec::new()));
    let mut emu = EmulatorBuilder::new(Config {
        sys_clk_hz: SYS_CLK_HZ,
    })
    .step_quantum(1)
    .build()
    .unwrap();
    emu.load_image(BASE, &image);
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = BASE + 0x2000;
        core.regs.msp = BASE + 0x2000;
        core.regs.r[15] = BASE + 0x200;
        core.regs.xpsr |= 1 << 24;
    }
    emu.core_mut(1).halt();
    emu.mmio_write32(0xE000_ED08, BASE); // VTOR
    emu.mmio_write32(0xE000_E104, 1 << (36 - 32)); // NVIC_ISER1: IRQ 36
    emu.attach_i2c_target(0, ADDR, register_file(&log));
    // embassy-rp `new_async`: mask everything, then unpend the NVIC line
    // (the reset mask 0x8FF may have latched it).
    for (off, v) in [
        (IC_INTR_MASK, 0),
        (IC_ENABLE, 0),
        (IC_FS_SCL_HCNT, HCNT),
        (IC_FS_SCL_LCNT, LCNT),
        (IC_FS_SPKLEN, SPKLEN),
        (IC_TAR, ADDR as u32),
        (IC_ENABLE, 1),
    ] {
        emu.mmio_write32(I2C0_BASE + off, v);
    }
    emu.mmio_write32(0xE000_E284, 1 << (36 - 32)); // NVIC_ICPR1
    // read_async_internal: commands, then RX_TL and the mask.
    for k in 0..7 {
        let stop = if k == 6 { 1 << 9 } else { 0 };
        emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, (1 << 8) | stop);
    }
    emu.mmio_write32(I2C0_BASE + IC_RX_TL, 6);
    emu.mmio_write32(I2C0_BASE + IC_INTR_MASK, INT_RX_FULL | INT_TX_ABRT);
    // Seven reads: START hold 150 + 8 x 9 bits - 1 bit = 71 bits x 397 =
    // 28187, so RX_FULL at 28337. Allow a generous margin for the core.
    let mut taken = None;
    for n in 1..=40_000u64 {
        emu.step().unwrap();
        if emu.peek(FLAG) == 1 {
            taken = Some(n);
            break;
        }
    }
    assert_eq!(emu.mmio_read32(I2C0_BASE + IC_RXFLR), 7);
    assert_eq!(emu.mmio_read32(I2C0_BASE + IC_INTR_MASK), 0, "handler ran");
    let taken = taken.expect("the I2C0 interrupt was never taken");
    assert!(
        (28_337..28_337 + 64).contains(&taken),
        "taken at {taken}, RX_FULL at 28337"
    );
}

/// Sleep is not banked: after the core wakes from WFE, the code it runs
/// takes emulated time like any other. The core sleeps in WFE until the
/// I2C0 handler sets a flag (RX_FULL, as above), then stores MARK = 1,
/// counts r4 down from 1000 (`subs; bne`: at least two cycles an
/// iteration, so at least 2000 cycles) and stores MARK = 2. Seen with a
/// 1-cycle step quantum, the two stores must be at least 2000 cycles
/// apart; a core that replays its sleep as a burst does both in one step.
///
/// Image at 0x2000_0000 (VTOR), hand-assembled Thumb:
///   0x200 wait:  wfe                  bf20
///   0x202        ldr r0, [pc, #24]    4806  (Align(0x206) + 24 = 0x21c: flag)
///   0x204        ldr r1, [r0]         6801
///   0x206        cmp r1, #0           2900
///   0x208        beq wait             d0fa  (0x208 + 4 - 12 = 0x200)
///   0x20a        ldr r2, [pc, #20]    4a05  (Align(0x20e) + 20 = 0x220: MARK)
///   0x20c        movs r3, #1          2301
///   0x20e        str r3, [r2]         6013
///   0x210        ldr r4, [pc, #16]    4c04  (Align(0x214) + 16 = 0x224: 1000)
///   0x212 loop:  subs r4, #1          3c01
///   0x214        bne loop             d1fd  (0x214 + 4 - 6 = 0x212)
///   0x216        movs r3, #2          2302
///   0x218        str r3, [r2]         6013
///   0x21a        b .                  e7fe
///   0x21c .word FLAG; 0x220 .word MARK; 0x224 .word 1000
///   0x240 handler: as in the test above, literals at 0x250 / 0x254.
#[test]
fn code_after_a_wfe_wake_takes_emulated_time() {
    const BASE: u32 = 0x2000_0000;
    const FLAG: u32 = 0x2000_1000;
    const MARK: u32 = 0x2000_1004;
    let mut image = vec![0u8; 0x258];
    let put32 = |img: &mut Vec<u8>, off: usize, v: u32| {
        img[off..off + 4].copy_from_slice(&v.to_le_bytes());
    };
    let put16s = |img: &mut Vec<u8>, off: usize, hs: &[u16]| {
        for (k, h) in hs.iter().enumerate() {
            img[off + 2 * k..off + 2 * k + 2].copy_from_slice(&h.to_le_bytes());
        }
    };
    put32(&mut image, 0, BASE + 0x2000);
    put32(&mut image, 4, BASE + 0x201);
    put32(&mut image, 0xD0, BASE + 0x241); // IRQ 36: I2C0
    put16s(
        &mut image,
        0x200,
        &[
            0xBF20, 0x4806, 0x6801, 0x2900, 0xD0FA, 0x4A05, 0x2301, 0x6013, 0x4C04, 0x3C01, 0xD1FD,
            0x2302, 0x6013, 0xE7FE,
        ],
    );
    put32(&mut image, 0x21C, FLAG);
    put32(&mut image, 0x220, MARK);
    put32(&mut image, 0x224, 1000);
    put16s(
        &mut image,
        0x240,
        &[
            0x4803, 0x2100, 0x6001, 0x4803, 0x2101, 0x6001, 0x4770, 0xBF00,
        ],
    );
    put32(&mut image, 0x250, I2C0_BASE + IC_INTR_MASK);
    put32(&mut image, 0x254, FLAG);

    let log = Arc::new(Mutex::new(Vec::new()));
    let mut emu = EmulatorBuilder::new(Config {
        sys_clk_hz: SYS_CLK_HZ,
    })
    .step_quantum(1)
    .build()
    .unwrap();
    emu.load_image(BASE, &image);
    {
        let core = emu.core_mut(0);
        core.regs.r[13] = BASE + 0x2000;
        core.regs.msp = BASE + 0x2000;
        core.regs.r[15] = BASE + 0x200;
        core.regs.xpsr |= 1 << 24;
    }
    emu.core_mut(1).halt();
    emu.mmio_write32(0xE000_ED08, BASE); // VTOR
    emu.mmio_write32(0xE000_E104, 1 << (36 - 32)); // NVIC_ISER1: IRQ 36
    emu.attach_i2c_target(0, ADDR, register_file(&log));
    for (off, v) in [
        (IC_INTR_MASK, 0),
        (IC_ENABLE, 0),
        (IC_FS_SCL_HCNT, HCNT),
        (IC_FS_SCL_LCNT, LCNT),
        (IC_FS_SPKLEN, SPKLEN),
        (IC_TAR, ADDR as u32),
        (IC_ENABLE, 1),
    ] {
        emu.mmio_write32(I2C0_BASE + off, v);
    }
    emu.mmio_write32(0xE000_E284, 1 << (36 - 32)); // NVIC_ICPR1
    for k in 0..7 {
        let stop = if k == 6 { 1 << 9 } else { 0 };
        emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, (1 << 8) | stop);
    }
    emu.mmio_write32(I2C0_BASE + IC_RX_TL, 6);
    emu.mmio_write32(I2C0_BASE + IC_INTR_MASK, INT_RX_FULL | INT_TX_ABRT);

    let (mut one, mut two) = (None, None);
    for _ in 0..60_000u64 {
        emu.step().unwrap();
        let m = emu.peek(MARK);
        if m >= 1 && one.is_none() {
            one = Some(emu.cycles());
        }
        if m == 2 {
            two = Some(emu.cycles());
            break;
        }
    }
    let (one, two) = (one.expect("MARK = 1"), two.expect("MARK = 2"));
    assert!(one >= 28_337, "woke at {one}, before RX_FULL at 28337");
    assert!(
        two - one >= 2000,
        "the 1000-iteration loop took {} cycles of emulated time",
        two - one
    );
}
