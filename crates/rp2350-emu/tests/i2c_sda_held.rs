//! SDA held low from outside (`Emulator::hold_i2c_sda_low`): a target stuck mid-byte or a shorted
//! line. The datasheet leaves the master's answer open (`SdaHeld`): it stalls, or it loses
//! arbitration at the first 1 it drives, with TX_ABRT and ARB_LOST and no STOP (RP2350 datasheet
//! 12.2.8, Table 1138). Either way nothing recovers by itself, and once let go the next transfer
//! ends.

use std::sync::{Arc, Mutex};

use rp2350_emu::peripherals::i2c::*;
use rp2350_emu::{Config, Emulator, EmulatorBuilder, I2cTarget};

const RESETS_CLR: u32 = 0x4002_0000 + 0x3000;
const RESET_I2C0: u32 = 1 << 4;
/// The address byte 0x18 (0x0C, write): its first 1 is its fourth bit.
const ADDR: u8 = 0x0C;
/// IC_DATA_CMD's STOP bit (RP2350 datasheet 12.2.17).
const DATA_CMD_STOP: u32 = 1 << 9;
/// IC_TX_ABRT_SOURCE's ARB_LOST bit (Table 1138), typed from the datasheet.
const ARB_LOST_BIT: u32 = 1 << 12;
/// IC_RAW_INTR_STAT's TX_ABRT bit (Table 1119).
const TX_ABRT_BIT: u32 = 1 << 6;
/// SCL counts, and the phases Table 1105 gives them in ic_clk (clk_sys) cycles: high HCNT +
/// SPKLEN + 7, low LCNT + 1, the START hold HCNT; no analog rise is set.
const HCNT: u32 = 100;
const LCNT: u32 = 150;
const SPKLEN: u32 = 5;
const HIGH: u64 = (HCNT + SPKLEN + 7) as u64;
const LOW: u64 = (LCNT + 1) as u64;
const HD_STA: u64 = HCNT as u64;

/// A target that records its STARTs.
struct Starts(Arc<Mutex<u32>>);

impl I2cTarget for Starts {
    fn start(&mut self, _address: u8, _read: bool) -> bool {
        *self.0.lock().unwrap() += 1;
        true
    }
    fn write(&mut self, _byte: u8) -> bool {
        true
    }
    fn read(&mut self) -> u8 {
        0
    }
    fn stop(&mut self) {}
}

fn bus() -> (Emulator, Arc<Mutex<u32>>) {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(1)
        .build()
        .expect("build");
    emu.core_mut(0).halt();
    emu.core_mut(1).halt();
    emu.mmio_write32(RESETS_CLR, RESET_I2C0);
    let starts = Arc::new(Mutex::new(0));
    emu.attach_i2c_target(0, ADDR, Box::new(Starts(starts.clone())));
    emu.mmio_write32(I2C0_BASE + IC_ENABLE, 0);
    emu.mmio_write32(I2C0_BASE + IC_TAR, u32::from(ADDR));
    // The same counts in both speeds, so the speed IC_CON resets to doesn't matter.
    for (hcnt, lcnt) in [
        (IC_SS_SCL_HCNT, IC_SS_SCL_LCNT),
        (IC_FS_SCL_HCNT, IC_FS_SCL_LCNT),
    ] {
        emu.mmio_write32(I2C0_BASE + hcnt, HCNT);
        emu.mmio_write32(I2C0_BASE + lcnt, LCNT);
    }
    emu.mmio_write32(I2C0_BASE + IC_FS_SPKLEN, SPKLEN);
    emu.mmio_write32(I2C0_BASE + IC_ENABLE, 1);
    (emu, starts)
}

fn raw(emu: &mut Emulator) -> u32 {
    emu.mmio_read32(I2C0_BASE + IC_RAW_INTR_STAT)
}

fn run(emu: &mut Emulator, steps: usize) {
    for _ in 0..steps {
        emu.step().expect("step");
    }
}

/// Steps until TX_ABRT or STOP_DET, at most `limit`; the steps taken.
fn until_done(emu: &mut Emulator, limit: usize) -> usize {
    (0..limit)
        .find(|_| {
            emu.step().expect("step");
            raw(emu) & (TX_ABRT_BIT | INT_STOP_DET) != 0
        })
        .unwrap_or(limit)
}

#[test]
fn stalling_the_transfer_never_ends_and_let_go_it_does() {
    let (mut emu, starts) = bus();
    emu.hold_i2c_sda_low(0, Some(SdaHeld::Stall));
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    run(&mut emu, 200_000);
    assert_eq!(
        raw(&mut emu) & (TX_ABRT_BIT | INT_STOP_DET),
        0,
        "neither STOP nor abort"
    );
    assert_eq!(*starts.lock().unwrap(), 0);
    emu.hold_i2c_sda_low(0, None);
    run(&mut emu, 200_000);
    assert_ne!(
        raw(&mut emu) & INT_STOP_DET,
        0,
        "the transfer ends once let go"
    );
    assert_eq!(*starts.lock().unwrap(), 1);
}

#[test]
fn losing_arbitration_aborts_at_the_first_one_without_a_stop() {
    let (mut emu, starts) = bus();
    emu.hold_i2c_sda_low(0, Some(SdaHeld::LoseArbitration));
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    let steps = until_done(&mut emu, 200_000) as u64 + 1;
    assert_ne!(raw(&mut emu) & TX_ABRT_BIT, 0, "TX_ABRT");
    assert_eq!(raw(&mut emu) & INT_STOP_DET, 0, "no STOP: it lost the bus");
    let source = emu.mmio_read32(I2C0_BASE + IC_TX_ABRT_SOURCE);
    assert_ne!(source & ARB_LOST_BIT, 0, "ARB_LOST, source {source:#x}");
    assert_eq!(*starts.lock().unwrap(), 0, "no target saw its address");
    // START hold, three 0 bits, then the 1's SCL low and rise: lost as SCL goes high.
    let lost = HD_STA + 3 * (LOW + HIGH) + LOW;
    assert!(
        steps.abs_diff(lost) <= 2,
        "lost after {steps} cycles, {lost} expected"
    );
    // The next transfer loses the same way; let go, one ends.
    emu.mmio_read32(I2C0_BASE + IC_CLR_TX_ABRT);
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    until_done(&mut emu, 200_000);
    assert_ne!(
        emu.mmio_read32(I2C0_BASE + IC_TX_ABRT_SOURCE) & ARB_LOST_BIT,
        0
    );
    emu.mmio_read32(I2C0_BASE + IC_CLR_TX_ABRT);
    emu.hold_i2c_sda_low(0, None);
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    until_done(&mut emu, 200_000);
    assert_ne!(raw(&mut emu) & INT_STOP_DET, 0);
    assert_eq!(*starts.lock().unwrap(), 1);
}

#[test]
fn not_held_the_same_transfer_ends() {
    let (mut emu, starts) = bus();
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    until_done(&mut emu, 200_000);
    assert_ne!(raw(&mut emu) & INT_STOP_DET, 0);
    assert_eq!(emu.mmio_read32(I2C0_BASE + IC_TX_ABRT_SOURCE), 0);
    assert_eq!(*starts.lock().unwrap(), 1);
}
