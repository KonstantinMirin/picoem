//! The second UART, SPI and I2C sit at the RP2350 datasheet's addresses
//! (§2.2 address map: UART1_BASE 0x40078000, SPI1_BASE 0x40088000,
//! I2C1_BASE 0x40098000; §12.1, §12.3, §12.2 repeat them). The addresses
//! here are typed from the datasheet, not read from the crate, so a wrong
//! crate constant can't hide itself.

use rp2350_emu::{Config, Emulator, I2cTarget};

const RESETS_CLR: u32 = 0x4002_0000 + 0x3000;
const RESET_SPI1: u32 = 1 << 19;
const RESET_I2C1: u32 = 1 << 5;
const RESET_UART1: u32 = 1 << 27;

fn emulator() -> Emulator {
    let mut emu = Emulator::new(Config::default());
    emu.mmio_write32(RESETS_CLR, RESET_SPI1 | RESET_I2C1 | RESET_UART1);
    emu
}

/// The block answers at its datasheet address: its read-only status
/// register has the datasheet reset value (an unmapped address reads 0),
/// and a register keeps what is written there, directly and through the
/// SET (+0x2000) and CLR (+0x3000) aliases embassy-rp uses.
fn check_block(base1: u32, base0: u32, status: u32, status_reset: u32, reg: u32, a: u32, b: u32) {
    let mut emu = emulator();
    assert_eq!(
        emu.mmio_read32(base1 + status) & status_reset,
        status_reset,
        "{base1:#x} + {status:#x}: reset status"
    );
    drop(emu);
    check(base1, base0, reg, a, b);
}

/// A register of each block at its datasheet address keeps what is
/// written there, directly and through the SET (+0x2000) and CLR
/// (+0x3000) aliases embassy-rp uses, and is a distinct instance from
/// the first block's.
fn check(base1: u32, base0: u32, reg: u32, a: u32, b: u32) {
    let mut emu = emulator();
    emu.mmio_write32(base1 + reg, a);
    assert_eq!(emu.mmio_read32(base1 + reg), a, "{base1:#x} + {reg:#x}");
    emu.mmio_write32(base1 + 0x2000 + reg, b);
    assert_eq!(emu.mmio_read32(base1 + reg), a | b, "SET alias");
    emu.mmio_write32(base1 + 0x3000 + reg, a);
    assert_eq!(emu.mmio_read32(base1 + reg), b, "CLR alias");
    assert_ne!(emu.mmio_read32(base0 + reg), b, "first instance untouched");
}

#[test]
fn i2c1_is_at_0x40098000() {
    // IC_STATUS (0x70) resets to TFNF | TFE = 0x6 (Table 1134); IC_TAR
    // (0x04): 10 bits, writable while disabled.
    check_block(0x4009_8000, 0x4009_0000, 0x70, 0x6, 0x04, 0x018, 0x040);
}

#[test]
fn spi1_is_at_0x40088000() {
    // SSPSR (0x0c) resets to TNF | TFE = 0x3; SSPCPSR (0x10): prescale.
    check_block(0x4008_8000, 0x4008_0000, 0x0C, 0x3, 0x10, 0x02, 0x40);
}

#[test]
fn uart1_is_at_0x40078000() {
    // UARTFR (0x18) resets with TXFE | RXFE = 0x90; UARTIBRD (0x24).
    check_block(0x4007_8000, 0x4007_0000, 0x18, 0x90, 0x24, 0x0011, 0x0100);
}

struct AckAll;

impl I2cTarget for AckAll {
    fn start(&mut self, _address: u8, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _byte: u8) -> bool {
        true
    }
    fn read(&mut self) -> u8 {
        0x5A
    }
    fn stop(&mut self) {}
}

/// A target attached to bus 1 answers a read issued at I2C1's datasheet
/// address: the byte arrives in I2C1's RX FIFO there.
#[test]
fn i2c1_transaction_at_0x40098000_reaches_bus_1_targets() {
    const I2C1: u32 = 0x4009_8000;
    let mut emu = emulator();
    emu.attach_i2c_target(1, 0x18, Box::new(AckAll));
    emu.mmio_write32(I2C1 + 0x04, 0x18); // IC_TAR
    emu.mmio_write32(I2C1 + 0x6C, 1); // IC_ENABLE
    emu.mmio_write32(I2C1 + 0x10, (1 << 8) | (1 << 9)); // read + STOP
    for _ in 0..100_000 {
        if emu.mmio_read32(I2C1 + 0x78) == 1 {
            break; // IC_RXFLR
        }
        emu.step().unwrap();
    }
    assert_eq!(emu.mmio_read32(I2C1 + 0x78), 1, "IC_RXFLR");
    assert_eq!(emu.mmio_read32(I2C1 + 0x10), 0x5A, "IC_DATA_CMD");
}
