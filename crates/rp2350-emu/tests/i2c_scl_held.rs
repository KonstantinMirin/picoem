//! SCL held low from outside (`Emulator::hold_i2c_scl_low`): a shorted line or a target stuck
//! mid-byte. The timed master makes no progress while it is held, as DW_apb_i2c with its SCL
//! stuck-low timeout off, and finishes the transfer once it is let go.

use std::sync::{Arc, Mutex};

use rp2350_emu::peripherals::i2c::*;
use rp2350_emu::{Config, Emulator, EmulatorBuilder, I2cTarget};

const RESETS_CLR: u32 = 0x4002_0000 + 0x3000;
const RESET_I2C0: u32 = 1 << 4;
const ADDR: u8 = 0x0C;
/// IC_DATA_CMD's STOP bit (RP2350 datasheet 12.2.17).
const DATA_CMD_STOP: u32 = 1 << 9;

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

/// I2C0 with a target, a one-byte write with STOP queued, and the count of its STARTs.
fn write_queued() -> (Emulator, Arc<Mutex<u32>>) {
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
    emu.mmio_write32(I2C0_BASE + IC_ENABLE, 1);
    (emu, starts)
}

fn stopped(emu: &mut Emulator) -> bool {
    emu.mmio_read32(I2C0_BASE + IC_RAW_INTR_STAT) & INT_STOP_DET != 0
}

fn run(emu: &mut Emulator, steps: usize) {
    for _ in 0..steps {
        emu.step().expect("step");
    }
}

#[test]
fn held_the_transfer_never_ends_and_let_go_it_does() {
    let (mut emu, starts) = write_queued();
    emu.hold_i2c_scl_low(0, true);
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    run(&mut emu, 200_000);
    assert!(!stopped(&mut emu), "no STOP while SCL is held");
    assert_eq!(*starts.lock().unwrap(), 0, "no START reached the target");
    emu.hold_i2c_scl_low(0, false);
    run(&mut emu, 200_000);
    assert!(stopped(&mut emu), "the transfer ends once let go");
    assert_eq!(*starts.lock().unwrap(), 1);
}

#[test]
fn not_held_the_same_transfer_ends() {
    let (mut emu, starts) = write_queued();
    emu.mmio_write32(I2C0_BASE + IC_DATA_CMD, 0x42 | DATA_CMD_STOP);
    run(&mut emu, 200_000);
    assert!(stopped(&mut emu));
    assert_eq!(*starts.lock().unwrap(), 1);
}
