//! The watchdog: its countdown in the microseconds of TICKS' WATCHDOG domain (RP2350 datasheet
//! 12.9.2, 8.5), and what its reset does to a board (`Emulator::take_watchdog_reset`): every PWM
//! output stops, the pins go back to their reset function, both cores stop. Addresses from the
//! datasheet's tables (2.2, 8.5.2, 12.9.7, 12.5, 9.11).

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const TICKS_BASE: u32 = 0x4010_8000;
const TICKS_WATCHDOG_CTRL: u32 = TICKS_BASE + 0x30;
const TICKS_WATCHDOG_CYCLES: u32 = TICKS_BASE + 0x34;
const WATCHDOG_BASE: u32 = 0x400D_8000;
const WATCHDOG_CTRL: u32 = WATCHDOG_BASE;
const WATCHDOG_LOAD: u32 = WATCHDOG_BASE + 0x04;
const CTRL_ENABLE: u32 = 1 << 30;
const PWM_BASE: u32 = 0x400A_8000;
const IO_BANK0_BASE: u32 = 0x4002_8000;
/// GPIO0_CTRL's FUNCSEL for PWM (datasheet 9.4, the function table: F4).
const FUNC_PWM: u32 = 4;
const SRAM: u32 = 0x2000_0000;
/// The system clock the default config runs.
const SYS_HZ: u64 = 150_000_000;

/// Both cores spinning (`B .`) in SRAM, the watchdog's tick at 1 us (12 cycles of the 12 MHz
/// reference, as embassy-rp and the pico-sdk set it), and the watchdog loaded with `load_us`.
fn emulator(quantum: u32, load_us: u32) -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default())
        .step_quantum(quantum)
        .build()
        .expect("build");
    emu.poke(SRAM, 0xE7FE_E7FE);
    for core in 0..2 {
        let c = emu.core_mut(core);
        c.regs.r[15] = SRAM;
        c.regs.r[13] = 0x2004_0000 - 0x1000 * core as u32;
        c.regs.xpsr |= 1 << 24;
    }
    emu.mmio_write32(TICKS_WATCHDOG_CYCLES, 12);
    emu.mmio_write32(TICKS_WATCHDOG_CTRL, 1);
    emu.mmio_write32(WATCHDOG_LOAD, load_us);
    emu.mmio_write32(WATCHDOG_CTRL, CTRL_ENABLE);
    emu
}

/// Run until `us` microseconds of the system clock have passed since the start.
fn run_to(emu: &mut Emulator, us: u64) {
    while emu.core_cycles(0) < us * SYS_HZ / 1_000_000 {
        emu.step().expect("step");
    }
}

#[test]
fn it_counts_microseconds_whatever_the_quantum() {
    for quantum in [1, 64] {
        let mut emu = emulator(quantum, 1000);
        run_to(&mut emu, 990);
        assert!(!emu.take_watchdog_reset(), "quantum {quantum}: early");
        run_to(&mut emu, 1010);
        assert!(emu.take_watchdog_reset(), "quantum {quantum}: late");
        assert!(!emu.take_watchdog_reset(), "once");
    }
}

#[test]
fn fed_it_never_fires() {
    let mut emu = emulator(64, 1000);
    for k in 1..=20 {
        run_to(&mut emu, 500 * k);
        emu.mmio_write32(WATCHDOG_LOAD, 1000);
    }
    assert!(!emu.take_watchdog_reset());
}

#[test]
fn not_enabled_it_never_fires() {
    let mut emu = emulator(64, 1000);
    emu.mmio_write32(WATCHDOG_CTRL, 0);
    run_to(&mut emu, 3000);
    assert!(!emu.take_watchdog_reset());
}

#[test]
fn its_reset_stops_the_pwm_and_the_cores() {
    let mut emu = emulator(64, 1000);
    // Slice 0 at duty 1/4 on GPIO0: TOP 99, CC.A 25, CSR.EN (12.5.3), GPIO0 on PWM.
    emu.mmio_write32(PWM_BASE + 0x10, 99);
    emu.mmio_write32(PWM_BASE + 0x0C, 25);
    emu.mmio_write32(PWM_BASE, 1);
    emu.mmio_write32(IO_BANK0_BASE + 0x04, FUNC_PWM);
    assert_eq!(emu.pwm_pin(0), Some(0.25));
    run_to(&mut emu, 500);
    assert!(!emu.take_watchdog_reset());
    assert_eq!(emu.pwm_pin(0), Some(0.25), "driving until it fires");
    run_to(&mut emu, 1010);
    assert!(emu.take_watchdog_reset());
    assert_eq!(emu.pwm_pin(0), None, "the output stopped");
    assert!(emu.core(0).is_halted() && emu.core(1).is_halted());
    // Each by itself: the pin left PWM, and the slice stopped (back on PWM, nothing drives it).
    assert_ne!(
        emu.mmio_read32(IO_BANK0_BASE + 0x04) & 0x1F,
        FUNC_PWM,
        "the pin's function"
    );
    emu.mmio_write32(IO_BANK0_BASE + 0x04, FUNC_PWM);
    assert_eq!(emu.pwm_pin(0), None, "the slice");
}

/// The reset's cores stay stopped: an interrupt armed before it doesn't wake them (TIMER0's alarm
/// 0 at 2 ms, enabled in NVIC; the reset at 1 ms resets the timer and the cores).
#[test]
fn nothing_armed_before_the_reset_wakes_a_core() {
    const TIMER0: u32 = 0x400B_0000;
    let mut emu = emulator(64, 1000);
    emu.mmio_write32(TICKS_BASE + 0x18, 1); // TIMER0's tick on (12 cycles after the bootrom)
    emu.mmio_write32(TIMER0 + 0x40, 1); // INTE: alarm 0
    emu.mmio_write32(TIMER0 + 0x10, 2000); // ALARM0 at 2000 us
    emu.mmio_write32(0xE000_E100, 1); // NVIC ISER0: TIMER0_IRQ_0
    run_to(&mut emu, 1010);
    assert!(emu.take_watchdog_reset());
    run_to(&mut emu, 3000);
    assert!(emu.core(0).is_halted() && emu.core(1).is_halted());
}

/// REASON says what fired (datasheet 12.9.7: bit 0 TIMER, bit 1 FORCE; zero after a hardware
/// reset).
#[test]
fn reason_says_what_fired() {
    let mut emu = emulator(64, 1000);
    assert_eq!(emu.mmio_read32(WATCHDOG_BASE + 0x08), 0);
    run_to(&mut emu, 1010);
    assert!(emu.take_watchdog_reset());
    assert_eq!(emu.mmio_read32(WATCHDOG_BASE + 0x08), 1, "the countdown");
    let mut emu = emulator(64, 1000);
    emu.mmio_write32(WATCHDOG_CTRL, CTRL_ENABLE | 1 << 31);
    assert!(emu.take_watchdog_reset());
    assert_eq!(emu.mmio_read32(WATCHDOG_BASE + 0x08), 2, "CTRL.TRIGGER");
}
