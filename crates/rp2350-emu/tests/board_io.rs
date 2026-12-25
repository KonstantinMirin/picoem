//! The board side of the chip at the public API: pins driven from outside and
//! their interrupt, ADC inputs, PWM read back at the pins, breakpoints.

use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const IO_BANK0: u32 = 0x4002_8000;
const PADS_BANK0: u32 = 0x4003_8000;
const PWM: u32 = 0x400A_8000;
const ADC: u32 = 0x400A_0000;
const RESETS_CLR: u32 = 0x4002_0000 + 0x3000;
const NVIC_ISPR0: u32 = 0xE000_E200;
const SRAM: u32 = 0x2000_0000;
const IO_IRQ_BANK0: u32 = 21;
const EDGE_HIGH: u32 = 8;

/// Both cores halted, so only the peripherals move.
fn chip() -> Emulator {
    let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
    emu.core_mut(0).halt();
    emu.core_mut(1).halt();
    emu.mmio_write32(RESETS_CLR, 0xFFFF_FFFF);
    emu
}

fn enable_input(emu: &mut Emulator, pin: u32) {
    emu.mmio_write32(PADS_BANK0 + 4 + 4 * pin, 1 << 6);
}

fn pended(emu: &mut Emulator) -> bool {
    // The cores are halted, so nothing merges the pending mask: read it there.
    emu.step().unwrap();
    emu.bus.atomics.take_irq_pending(0) >> IO_IRQ_BANK0 & 1 != 0
        || emu.mmio_read32(NVIC_ISPR0) >> IO_IRQ_BANK0 & 1 != 0
}

#[test]
fn a_driven_pin_interrupts_on_its_rising_edge_only() {
    let mut emu = chip();
    // GPIO 14: group 1, bits 27:24. Proc 0's enables at 0x248.
    let (inte, intr) = (IO_BANK0 + 0x248 + 4, IO_BANK0 + 0x230 + 4);
    enable_input(&mut emu, 14);
    emu.drive_gpio(14, Some(false));
    emu.mmio_write32(inte, EDGE_HIGH << 24);
    assert!(!pended(&mut emu));
    emu.drive_gpio(14, Some(true));
    assert!(pended(&mut emu), "the rising edge");
    // A level: pends until the edge is cleared.
    assert!(pended(&mut emu));
    emu.mmio_write32(intr, EDGE_HIGH << 24);
    assert!(!pended(&mut emu));
    emu.drive_gpio(14, Some(false));
    assert!(!pended(&mut emu), "the falling edge isn't enabled");
}

#[test]
fn a_pad_with_its_input_off_sees_nothing() {
    let mut emu = chip();
    emu.mmio_write32(IO_BANK0 + 0x248 + 4, EDGE_HIGH << 24);
    emu.drive_gpio(14, Some(false));
    assert!(!pended(&mut emu));
    emu.drive_gpio(14, Some(true));
    assert!(!pended(&mut emu), "IE is clear at reset");
}

#[test]
fn the_adc_converts_the_input_it_is_given() {
    let mut emu = chip();
    for (channel, counts) in [(2, 2631), (1, 7), (2, 4095)] {
        emu.set_adc_input(channel as usize, Some(counts));
        // CS: EN, START_ONCE, AINSEL.
        emu.mmio_write32(ADC, 1 | 1 << 2 | channel << 12);
        // A conversion is 96 cycles of the 48 MHz ADC clock: 2 us.
        for _ in 0..8 {
            emu.step().unwrap();
        }
        assert_eq!(emu.mmio_read32(ADC + 4), u32::from(counts));
    }
}

#[test]
fn a_pwm_pin_reads_back_its_own_slice_and_channel() {
    let mut emu = chip();
    emu.log_pwm_writes(true);
    // GPIO 2 and 3: slice 1, channels A and B.
    let slice1 = PWM + 0x14;
    emu.mmio_write32(slice1 + 0x10, 7499); // TOP
    emu.mmio_write32(slice1 + 0x0C, 7500 << 16 | 1875); // CC: B always high, A a quarter
    assert_eq!(emu.pwm_pin(2), None, "not switched to PWM");
    for pin in [2, 3] {
        emu.mmio_write32(IO_BANK0 + 8 * pin + 4, 4);
    }
    assert_eq!(emu.pwm_pin(2), None, "the slice is stopped");
    emu.mmio_write32(slice1, 1);
    assert_eq!((emu.pwm_pin(2), emu.pwm_pin(3)), (Some(0.25), Some(1.0)));
    assert_eq!(emu.pwm_pin(4), None);
    // Another write of the same value is still a write, with the time to the
    // wrap it takes effect at.
    emu.step().unwrap();
    emu.mmio_write32(slice1 + 0x0C, 7500 << 16 | 1875);
    let writes = emu.take_pwm_writes();
    assert_eq!(writes.len(), 2);
    assert_eq!((writes[0].slice, writes[0].until_wrap), (1, 0));
    assert_eq!(writes[1].until_wrap, 7500 - emu.cycles() as u32);
    assert!(emu.take_pwm_writes().is_empty());
}

#[test]
fn a_breakpoint_stops_before_its_instruction_and_costs_no_time() {
    // MOVS R0, #1; ADDS R0, #1; B .-2: R0 counts the passes over the ADDS.
    let run = |breakpoint: bool| {
        let mut emu = EmulatorBuilder::new(Config::default()).build().unwrap();
        emu.poke(SRAM, 0x3001_2001);
        emu.poke(SRAM + 4, 0xBF00_E7FD);
        emu.core_mut(1).halt();
        let core = emu.core_mut(0);
        core.regs.r[15] = SRAM;
        core.regs.xpsr = 1 << 24;
        emu.set_breakpoint(0, breakpoint.then_some(SRAM + 2));
        let mut seen = Vec::new();
        for _ in 0..40 {
            emu.step().unwrap();
            if emu.at_breakpoint(0) {
                assert_eq!(emu.core(0).regs.r[15], SRAM + 2);
                seen.push(emu.core(0).regs.r[0]);
            }
        }
        emu.set_breakpoint(0, None);
        emu.step().unwrap();
        (seen, emu.core(0).regs.r[0])
    };
    let (seen, count) = run(true);
    assert_eq!(seen, (1..=40).collect::<Vec<_>>(), "every pass, before it");
    // Stopped every few instructions for 40 quanta, the core still makes up
    // the cycles it owes once let go.
    let (none, free) = run(false);
    assert!(none.is_empty());
    assert_eq!(count, free);
}

/// Armv8-M ARM, NVIC_STIR: a write pends the interrupt its low nine bits name,
/// a software-only line (47) as well as a peripheral's, and no other.
#[test]
fn stir_pends_the_interrupt_it_names() {
    let mut emu = chip();
    let ispr = |emu: &mut Emulator| [emu.mmio_read32(NVIC_ISPR0), emu.mmio_read32(NVIC_ISPR0 + 4)];
    emu.mmio_write32(0xE000_EF00, 47);
    assert_eq!(ispr(&mut emu), [0, 1 << 15]);
    emu.mmio_write32(0xE000_EF00, 21);
    assert_eq!(ispr(&mut emu), [1 << 21, 1 << 15]);
    emu.mmio_write32(0xE000_EF00, 52);
    assert_eq!(ispr(&mut emu), [1 << 21, 1 << 15], "no interrupt 52");
}

/// A CDC serial device played by hand at the controller's registers, the way a
/// driver uses them (datasheet §12.7), against the attached host. The addresses
/// and bits are typed from the datasheet.
mod usb {
    use super::*;

    const DPRAM: u32 = 0x5010_0000;
    const REGS: u32 = 0x5011_0000;
    const ADDR_ENDP: u32 = REGS;
    const MAIN_CTRL: u32 = REGS + 0x40;
    const SIE_CTRL: u32 = REGS + 0x4C;
    const SIE_STATUS: u32 = REGS + 0x50;
    const BUFF_STATUS: u32 = REGS + 0x58;
    const INTE: u32 = REGS + 0x90;
    const INTS: u32 = REGS + 0x98;
    const INTR: u32 = REGS + 0x8C;
    const SUSPENDED: u32 = 1 << 4;
    const RESUME: u32 = 1 << 11;
    const DEV_SUSPEND: u32 = 1 << 14;
    const DEV_RESUME_FROM_HOST: u32 = 1 << 15;
    const CRC_ERROR: u32 = 1 << 24;
    const RX_TIMEOUT: u32 = 1 << 27;
    const DATA_SEQ_ERROR: u32 = 1 << 31;
    const SETUP_REC: u32 = 1 << 17;
    const BUS_RESET: u32 = 1 << 19;
    const AVAILABLE: u32 = 1 << 10;
    const DATA1: u32 = 1 << 13;
    const FULL: u32 = 1 << 15;
    const EP0: u32 = 0x100;

    const DEVICE: [u8; 18] = [18, 1, 0, 2, 2, 0, 0, 64, 1, 2, 3, 4, 0, 1, 0, 0, 0, 1];
    /// Configuration 7: a communication interface (2) and a data interface (10)
    /// with bulk OUT 3 and bulk IN 2.
    const CONFIGURATION: [u8; 41] = [
        9, 2, 41, 0, 2, 7, 0, 0x80, 50, // configuration
        9, 4, 5, 0, 0, 2, 2, 0, 0, // interface 5: communication
        9, 4, 6, 0, 2, 10, 0, 0, 0, // interface 6: data
        7, 5, 0x03, 2, 64, 0, 0, // endpoint 3 OUT, bulk
        7, 5, 0x82, 2, 64, 0, 0, // endpoint 2 IN, bulk
    ];

    struct Device {
        emu: Emulator,
        requests: Vec<[u8; 8]>,
    }

    impl Device {
        fn new() -> Self {
            let mut emu = chip();
            emu.attach_usb_host();
            emu.mmio_write32(MAIN_CTRL, 1);
            emu.mmio_write32(SIE_CTRL, 1 << 16 | 1 << 29); // pull-up, EP0 interrupts
            Device {
                emu,
                requests: Vec::new(),
            }
        }

        /// Step until a register has any of `bits`, for at most 200 ms.
        fn wait(&mut self, register: u32, bits: u32) {
            let until = self.emu.cycles() + 200 * 150_000;
            while self.emu.mmio_read32(register) & bits == 0 {
                assert!(
                    self.emu.cycles() < until,
                    "{register:#x} never had {bits:#x}"
                );
                self.emu.step().unwrap();
            }
        }

        fn bytes(&mut self, at: u32, n: usize) -> Vec<u8> {
            (0..n as u32)
                .map(|i| {
                    (self.emu.mmio_read32(DPRAM + ((at + i) & !3)) >> (8 * ((at + i) & 3))) as u8
                })
                .collect()
        }

        fn fill(&mut self, at: u32, bytes: &[u8]) {
            for (i, chunk) in bytes.chunks(4).enumerate() {
                let mut word = [0; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                self.emu
                    .mmio_write32(DPRAM + at + 4 * i as u32, u32::from_le_bytes(word));
            }
        }

        /// Hand a buffer to the controller and wait for the host to use it; its
        /// control word after.
        fn transfer(&mut self, ep: u32, out: bool, control: u32) -> u32 {
            let at = DPRAM + 0x80 + 8 * ep + 4 * u32::from(out);
            self.emu.mmio_write32(at, control | AVAILABLE);
            let bit = 1 << (2 * ep + u32::from(out));
            self.wait(BUFF_STATUS, bit);
            self.emu.mmio_write32(BUFF_STATUS, bit);
            let after = self.emu.mmio_read32(at);
            assert_eq!(after & AVAILABLE, 0, "the buffer is the CPU's again");
            after
        }

        /// Answer control requests until the port is open.
        fn enumerate(&mut self) {
            self.wait(SIE_STATUS, BUS_RESET);
            self.emu.mmio_write32(SIE_STATUS, BUS_RESET);
            while !self.emu.usb_host().unwrap().configured() {
                self.wait(SIE_STATUS, SETUP_REC);
                self.emu.mmio_write32(SIE_STATUS, SETUP_REC);
                let setup: [u8; 8] = self.bytes(0, 8).try_into().unwrap();
                self.requests.push(setup);
                let length = usize::from(u16::from_le_bytes([setup[6], setup[7]]));
                let answer: &[u8] = match setup {
                    [0x80, 6, 0, 1, ..] => &DEVICE,
                    [0x80, 6, 0, 2, ..] => &CONFIGURATION,
                    _ => &[],
                };
                if setup[0] & 0x80 != 0 {
                    let n = length.min(answer.len());
                    self.fill(EP0, &answer[..n]);
                    self.transfer(0, false, DATA1 | FULL | n as u32);
                    self.transfer(0, true, DATA1);
                } else {
                    if length > 0 {
                        let control = self.transfer(0, true, DATA1 | 64);
                        assert_eq!(control & 0x3FF, length as u32);
                    }
                    self.transfer(0, false, DATA1 | FULL);
                }
                if setup[1] == 5 {
                    self.emu.mmio_write32(ADDR_ENDP, setup[2].into());
                }
                if setup[1] == 9 {
                    // Endpoint 3 OUT at 0x180, endpoint 2 IN at 0x1C0: enabled, an
                    // interrupt per buffer, bulk.
                    let on = 1 << 31 | 1 << 29 | 2 << 26;
                    self.emu.mmio_write32(DPRAM + 8 * 3 + 4, on | 0x180);
                    self.emu.mmio_write32(DPRAM + 8 * 2, on | 0x1C0);
                }
                // The host's status stage is done once the buffer came back.
                self.emu.step().unwrap();
            }
        }
    }

    #[test]
    fn the_host_opens_a_serial_port_and_moves_bytes_both_ways() {
        let mut d = Device::new();
        d.enumerate();
        let codes: Vec<[u8; 2]> = d.requests.iter().map(|r| [r[0], r[1]]).collect();
        assert_eq!(
            codes,
            [
                [0x80, 6],
                [0, 5],
                [0x80, 6],
                [0x80, 6],
                [0, 9],
                [0x21, 0x20],
                [0x21, 0x22]
            ],
            "descriptor, address, configuration twice, set it, line coding, DTR"
        );
        assert_eq!(d.requests[4][2], 7, "the configuration's own value");
        assert_eq!(d.requests[6][4], 5, "to the communication interface");

        d.emu.usb_host().unwrap().send(b"hold 0.015 0\n");
        let control = d.transfer(3, true, 64);
        assert_eq!(control & 0x3FF, 13);
        assert_eq!(control & DATA1, 0, "the first packet is DATA0");
        assert_eq!(d.bytes(0x180, 13), b"hold 0.015 0\n");

        d.fill(0x1C0, b"ok\r\n");
        d.transfer(2, false, FULL | 4);
        d.fill(0x1C0, b"two");
        d.transfer(2, false, FULL | DATA1 | 3);
        assert_eq!(d.emu.usb_host().unwrap().take(), b"ok\r\ntwo");
        // A device that forgets to flip its toggle repeats itself: acknowledged
        // and dropped, as on a cable.
        d.fill(0x1C0, b"lost");
        d.transfer(2, false, FULL | DATA1 | 4);
        assert_eq!(d.emu.usb_host().unwrap().take(), b"");
    }

    /// USB 2.0 §7.1.7.6-7: a device suspends after 3 ms of idle bus and sees resume once the
    /// host has driven it for 20 ms; nothing moves in between, and the traffic goes on after.
    #[test]
    fn the_host_suspends_and_resumes_the_port() {
        let mut d = Device::new();
        d.enumerate();
        let ms = |n: u64| n * 150_000;
        d.emu.usb_host().unwrap().suspend();
        d.emu.usb_host().unwrap().send(b"x");
        // A buffer offered while suspended stays the controller's.
        let out = DPRAM + 0x80 + 8 * 3 + 4;
        d.emu.mmio_write32(out, 64 | AVAILABLE);
        let start = d.emu.cycles();
        while d.emu.cycles() < start + ms(2) {
            d.emu.step().unwrap();
        }
        assert_eq!(
            d.emu.mmio_read32(SIE_STATUS) & SUSPENDED,
            0,
            "not before 3 ms"
        );
        d.wait(SIE_STATUS, SUSPENDED);
        let at = d.emu.cycles() - start;
        assert!(
            (ms(3)..ms(3) + ms(1) / 10).contains(&at),
            "suspended at {at} cycles"
        );
        assert_ne!(d.emu.mmio_read32(INTR) & DEV_SUSPEND, 0);
        assert_eq!(d.emu.usb_host().unwrap().suspend_taken_cycles(), None);
        // Taken a millisecond after it was told.
        let told = d.emu.cycles();
        while d.emu.cycles() < told + ms(1) {
            d.emu.step().unwrap();
        }
        d.emu.mmio_write32(SIE_STATUS, SUSPENDED);
        d.emu.step().unwrap();
        let taken = d.emu.usb_host().unwrap().suspend_taken_cycles().unwrap();
        assert!(
            (ms(1)..ms(1) + 100).contains(&taken),
            "taken after {taken} cycles"
        );
        assert_eq!(
            d.emu.mmio_read32(INTR) & DEV_SUSPEND,
            0,
            "cleared by writing the bit"
        );
        while d.emu.cycles() < start + ms(30) {
            d.emu.step().unwrap();
        }
        assert_ne!(
            d.emu.mmio_read32(out) & AVAILABLE,
            0,
            "no traffic while suspended"
        );
        assert!(d.emu.usb_host().unwrap().suspended());

        d.emu.usb_host().unwrap().resume();
        let woken = d.emu.cycles();
        d.wait(SIE_STATUS, RESUME);
        let at = d.emu.cycles() - woken;
        assert!(
            (ms(20)..ms(20) + ms(1) / 10).contains(&at),
            "resumed at {at} cycles"
        );
        assert_ne!(d.emu.mmio_read32(INTR) & DEV_RESUME_FROM_HOST, 0);
        assert_eq!(d.emu.usb_host().unwrap().resume_taken_cycles(), None);
        d.emu.mmio_write32(SIE_STATUS, RESUME);
        d.emu.step().unwrap();
        assert!(d.emu.usb_host().unwrap().resume_taken_cycles().unwrap() < 100);
        assert_eq!(d.emu.mmio_read32(INTR) & DEV_RESUME_FROM_HOST, 0);
        assert!(!d.emu.usb_host().unwrap().suspended());
        // The packet sent while suspended arrives now.
        d.wait(BUFF_STATUS, 1 << 7);
        assert_eq!(d.bytes(0x180, 1), b"x");
    }

    /// USB 2.0 8.5.2: a corrupted data packet is retried, and the device sees only the error
    /// flags (CRC_ERROR for its OUT, RX_TIMEOUT for its IN, the buffer untouched); the data
    /// arrives once, whole, with its toggle; three errors in a row on one transaction fail it.
    #[test]
    fn corrupted_packets_are_retried_and_three_in_a_row_fail() {
        let mut d = Device::new();
        d.enumerate();
        let out = DPRAM + 0x80 + 8 * 3 + 4;
        // One corruption: an odd count, so a toggle flipped by an error would show.
        d.emu.usb_host().unwrap().corrupt_packets(1);
        d.emu.usb_host().unwrap().send(b"abc");
        d.emu.mmio_write32(out, 64 | AVAILABLE);
        d.wait(SIE_STATUS, CRC_ERROR);
        assert_ne!(
            d.emu.mmio_read32(out) & AVAILABLE,
            0,
            "a corrupted OUT leaves the buffer"
        );
        d.emu.mmio_write32(SIE_STATUS, CRC_ERROR);
        d.wait(BUFF_STATUS, 1 << 7);
        d.emu.mmio_write32(BUFF_STATUS, 1 << 7);
        let control = d.emu.mmio_read32(out);
        assert_eq!(control & 0x3FF, 3);
        assert_eq!(control & DATA1, 0, "still the first packet's DATA0");
        assert_eq!(d.bytes(0x180, 3), b"abc");
        assert_eq!(d.emu.usb_host().unwrap().retries(), 1);

        d.emu.usb_host().unwrap().corrupt_packets(2);
        d.fill(0x1C0, b"xyz");
        let at = DPRAM + 0x80 + 8 * 2;
        d.emu.mmio_write32(at, FULL | 3 | AVAILABLE);
        d.wait(SIE_STATUS, RX_TIMEOUT);
        assert_ne!(
            d.emu.mmio_read32(at) & AVAILABLE,
            0,
            "an IN not acknowledged stays to send again"
        );
        d.emu.mmio_write32(SIE_STATUS, RX_TIMEOUT);
        d.wait(BUFF_STATUS, 1 << 4);
        assert_eq!(d.emu.usb_host().unwrap().take(), b"xyz", "once, whole");
        assert_eq!(d.emu.usb_host().unwrap().retries(), 3);
        assert!(d.emu.usb_host().unwrap().error().is_none());

        d.emu.usb_host().unwrap().corrupt_packets(3);
        d.emu.usb_host().unwrap().send(b"lost");
        d.emu.mmio_write32(out, 64 | AVAILABLE | DATA1);
        let until = d.emu.cycles() + 150_000;
        while d.emu.cycles() < until {
            d.emu.step().unwrap();
        }
        let error = d.emu.usb_host().unwrap().error().map(str::to_owned);
        assert_eq!(
            error.as_deref(),
            Some("bulk OUT: 3 errors in a row, given up")
        );
        assert!(!d.emu.usb_host().unwrap().configured());
    }

    /// USB 2.0 8.6.4: a lost handshake makes the sender repeat itself, and the toggle drops the
    /// repeat: an OUT whose ACK is lost reaches the device once (the repeat flagged
    /// DATA_SEQ_ERROR and acknowledged), an IN whose ACK is lost reaches the host once.
    #[test]
    fn lost_handshakes_repeat_and_the_toggle_drops_the_repeat() {
        let mut d = Device::new();
        d.enumerate();
        let out = DPRAM + 0x80 + 8 * 3 + 4;
        d.emu.usb_host().unwrap().lose_handshakes(1);
        d.emu.usb_host().unwrap().send(b"abc");
        assert_eq!(d.transfer(3, true, 64) & 0x3FF, 3);
        assert_eq!(d.bytes(0x180, 3), b"abc");
        // Ready for the next packet, DATA1: the repeat of DATA0 comes first, and is dropped.
        d.emu.mmio_write32(out, 64 | DATA1 | AVAILABLE);
        d.wait(SIE_STATUS, DATA_SEQ_ERROR);
        assert_ne!(
            d.emu.mmio_read32(out) & AVAILABLE,
            0,
            "the repeat doesn't take the buffer"
        );
        d.emu.mmio_write32(SIE_STATUS, DATA_SEQ_ERROR);
        d.emu.usb_host().unwrap().send(b"de");
        d.wait(BUFF_STATUS, 1 << 7);
        d.emu.mmio_write32(BUFF_STATUS, 1 << 7);
        assert_eq!(d.emu.mmio_read32(out) & 0x3FF, 2);
        assert_eq!(d.bytes(0x180, 2), b"de", "then the next packet");

        d.emu.usb_host().unwrap().lose_handshakes(1);
        d.fill(0x1C0, b"xyz");
        let at = DPRAM + 0x80 + 8 * 2;
        d.emu.mmio_write32(at, FULL | 3 | AVAILABLE);
        d.wait(SIE_STATUS, RX_TIMEOUT);
        assert_ne!(
            d.emu.mmio_read32(at) & AVAILABLE,
            0,
            "no ACK: kept to send again"
        );
        d.wait(BUFF_STATUS, 1 << 4);
        assert_eq!(d.emu.usb_host().unwrap().take(), b"xyz", "once");
        assert!(d.emu.usb_host().unwrap().error().is_none());
    }

    #[test]
    fn the_interrupt_line_follows_the_status_bits() {
        let mut d = Device::new();
        let pended = |d: &mut Device| {
            d.emu.step().unwrap();
            d.emu.bus.atomics.take_irq_pending(0) >> 14 & 1 != 0
        };
        d.emu.mmio_write32(INTE, 1 << 12); // BUS_RESET
        assert!(!pended(&mut d));
        d.wait(SIE_STATUS, BUS_RESET);
        assert!(pended(&mut d));
        assert_eq!(d.emu.mmio_read32(INTS), 1 << 12);
        d.emu.mmio_write32(SIE_STATUS, BUS_RESET);
        pended(&mut d);
        assert!(!pended(&mut d), "cleared at its source");
    }

    #[test]
    fn without_a_host_nothing_is_attached() {
        let mut emu = chip();
        emu.mmio_write32(MAIN_CTRL, 1);
        emu.mmio_write32(SIE_CTRL, 1 << 16);
        for _ in 0..200_000 {
            emu.step().unwrap();
        }
        assert_eq!(emu.mmio_read32(SIE_STATUS), 0);
        assert!(emu.usb_host().is_none());
    }
}
