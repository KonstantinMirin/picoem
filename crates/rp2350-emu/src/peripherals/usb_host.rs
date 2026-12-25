//! A minimal full-speed USB host for a CDC-ACM (serial) device, on the other
//! end of [`super::usb::UsbCtrl`]'s cable.
//!
//! It does what a computer does to open a serial port: debounce the attach,
//! reset the bus, read the descriptors, set the address and configuration,
//! set the line coding and raise DTR; then it moves bytes over the two bulk
//! endpoints the configuration descriptor names. Every packet goes through
//! the controller's endpoint buffers with its DATA0/DATA1 toggle checked on
//! both sides, so a device that mishandles them loses data here as it would
//! on a cable.
//!
//! One transaction is tried per 50 µs slot (a 64-byte bulk packet takes about
//! that at 12 Mbit/s). A NAK is retried in a later slot.
//!
//! Suspend and resume (USB 2.0 §7.1.7.6 and 7): [`UsbHost::suspend`] stops the
//! traffic; after 3 ms of idle bus the device suspends (`SIE_STATUS.SUSPENDED`);
//! [`UsbHost::resume`] drives resume for 20 ms, then the device sees it
//! (`SIE_STATUS.RESUME`) and the traffic goes on.
//!
//! Transmission errors (USB 2.0 §8.5.2, §8.6.4): [`UsbHost::corrupt_packets`] corrupts the next
//! bulk data packets on the wire. A corrupted OUT packet is dropped by the device (no handshake,
//! `SIE_STATUS.CRC_ERROR`); a corrupted IN packet gets no ACK (the device times out,
//! `SIE_STATUS.RX_TIMEOUT`, and sends the same buffer again). The host retries the transaction in
//! a later slot; after three errors in a row on one transaction it gives up and the port fails.
//!
//! [`UsbHost::lose_handshakes`] loses the next bulk transactions' handshakes instead (§8.6.4):
//! an OUT's ACK lost on its way to the host, which sends the packet again with the same toggle
//! (the device acknowledges the repeat and drops it, `SIE_STATUS.DATA_SEQ_ERROR`); an IN's ACK
//! lost on its way to the device, which times out and sends the same data again (the host drops
//! the repeat by its toggle and acknowledges it). A lost OUT handshake is an error to the host and
//! counts toward the three.
//!
//! Not modelled: SOF, low-speed, hubs, isochronous and interrupt endpoints (the
//! CDC notification endpoint is never polled), corrupted tokens (a device ignores them, as it
//! does a corrupted OUT), and remote wakeup.

use std::collections::VecDeque;

use super::usb::{InReply, OutReply, UsbCtrl};

const US_PER_SLOT: u64 = 50;
/// Attach debounce (USB 2.0 §7.1.7.3, TATTDB), reset (§7.1.7.5, TDRSTR) and
/// reset recovery (TRSTRCY), and the address change's recovery (§9.2.6.3).
const DEBOUNCE_US: u64 = 100_000;
const RESET_US: u64 = 10_000;
const RECOVERY_US: u64 = 10_000;
const SET_ADDRESS_US: u64 = 2_000;
/// A transaction failed this many times in a row is given up (USB 2.0 §8.5.2: "three errors").
const STRIKES: u32 = 3;
/// A device must finish a request in 5 s (USB 2.0 §9.2.6.1).
const REQUEST_US: u64 = 5_000_000;
/// A device suspends after 3 ms of idle bus (§7.1.7.6); a host drives resume for at least
/// 20 ms (§7.1.7.7, TDRSMDN).
const IDLE_TO_SUSPEND_US: u64 = 3_000;
const RESUME_US: u64 = 20_000;

const ADDRESS: u8 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    DeviceDescriptor,
    SetAddress,
    ConfigurationHead,
    Configuration,
    SetConfiguration,
    LineCoding,
    ControlLines,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    Setup,
    Data,
    Status,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// No pull-up on D+.
    Detached,
    Debounce {
        until: u64,
    },
    Reset {
        until: u64,
    },
    Request {
        request: Request,
        stage: Stage,
        not_before: u64,
        deadline: u64,
    },
    Configured,
    /// The host stopped the traffic at `since`; the device has seen the suspend (`flagged`).
    Suspended {
        since: u64,
        flagged: bool,
    },
    /// The host drives resume, from `since`.
    Resuming {
        since: u64,
    },
    Failed,
}

/// The host's end of the cable. See the module docs.
pub struct UsbHost {
    cycles: u64,
    next_slot: u64,
    state: State,
    /// The address the host talks to: 0 until SET_ADDRESS completes.
    address: u8,
    toggle: bool,
    data: Vec<u8>,
    configuration_len: u16,
    configuration_value: u8,
    comm_interface: u8,
    bulk_in: u8,
    bulk_out: u8,
    in_toggle: bool,
    out_toggle: bool,
    out_turn: bool,
    to_device: VecDeque<u8>,
    from_device: Vec<u8>,
    error: Option<String>,
    /// When the device was told of the latest suspend and of the latest resume, and how many
    /// cycles later its firmware took each (wrote the status bit clear).
    suspend_told: Option<u64>,
    suspend_taken: Option<u64>,
    resume_told: Option<u64>,
    resume_taken: Option<u64>,
    /// Bulk data packets still to corrupt, the errors in a row on the current transaction of each
    /// direction (OUT, IN), and the retries made.
    corrupt: u32,
    strikes: [u32; 2],
    retries: u64,
    /// Bulk handshakes still to lose.
    lose: u32,
}

impl UsbHost {
    pub fn new() -> Self {
        UsbHost {
            cycles: 0,
            next_slot: 0,
            state: State::Detached,
            address: 0,
            toggle: false,
            data: Vec::new(),
            configuration_len: 0,
            configuration_value: 0,
            comm_interface: 0,
            bulk_in: 0,
            bulk_out: 0,
            in_toggle: false,
            out_toggle: false,
            out_turn: false,
            to_device: VecDeque::new(),
            from_device: Vec::new(),
            error: None,
            suspend_told: None,
            suspend_taken: None,
            resume_told: None,
            resume_taken: None,
            corrupt: 0,
            strikes: [0; 2],
            retries: 0,
            lose: 0,
        }
    }

    /// The serial port is open: enumerated, configured, DTR raised.
    /// Stop the traffic, as a computer going to sleep does: the device suspends 3 ms later.
    /// Only a configured port suspends; otherwise nothing changes.
    pub fn suspend(&mut self) {
        if self.state == State::Configured {
            (self.suspend_told, self.suspend_taken) = (None, None);
            (self.resume_told, self.resume_taken) = (None, None);
            self.state = State::Suspended {
                since: self.cycles,
                flagged: false,
            };
        }
    }

    /// Wake a suspended port: resume driven for 20 ms, then the device sees it and the traffic
    /// goes on. Otherwise nothing changes.
    pub fn resume(&mut self) {
        if let State::Suspended { .. } = self.state {
            self.state = State::Resuming { since: self.cycles };
        }
    }

    /// How many cycles after the device was told of the latest suspend its firmware took it
    /// (wrote `SIE_STATUS.SUSPENDED` clear); None: not told, or not taken yet.
    pub fn suspend_taken_cycles(&self) -> Option<u64> {
        self.suspend_taken
    }

    /// The same for the latest resume (`SIE_STATUS.RESUME`).
    pub fn resume_taken_cycles(&self) -> Option<u64> {
        self.resume_taken
    }

    /// Corrupt the next `n` bulk data packets on the wire, in either direction (module docs).
    pub fn corrupt_packets(&mut self, n: u32) {
        self.corrupt += n;
    }

    /// Lose the handshakes of the next `n` bulk transactions that would succeed (module docs).
    pub fn lose_handshakes(&mut self, n: u32) {
        self.lose += n;
    }

    /// The bulk transactions retried after an error so far.
    pub fn retries(&self) -> u64 {
        self.retries
    }

    /// One more error on the current transaction of direction `dir` (0 OUT, 1 IN): retried, or
    /// given up at the third.
    fn strike(&mut self, dir: usize) {
        self.strikes[dir] += 1;
        if self.strikes[dir] >= STRIKES {
            let name = ["OUT", "IN"][dir];
            self.fail(format!("bulk {name}: {STRIKES} errors in a row, given up"));
        } else {
            self.retries += 1;
        }
    }

    /// The port is suspended or resuming.
    pub fn suspended(&self) -> bool {
        matches!(self.state, State::Suspended { .. } | State::Resuming { .. })
    }

    pub fn configured(&self) -> bool {
        self.state == State::Configured
    }

    /// Why enumeration stopped, if it did.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    pub fn send(&mut self, bytes: &[u8]) {
        self.to_device.extend(bytes);
    }

    pub fn take(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.from_device)
    }

    fn fail(&mut self, why: String) {
        self.error = Some(why);
        self.state = State::Failed;
    }

    fn request(&mut self, request: Request, not_before: u64, us: u64) {
        self.data.clear();
        self.state = State::Request {
            request,
            stage: Stage::Setup,
            not_before,
            deadline: self.cycles + REQUEST_US * us,
        };
    }

    /// The setup packet: bmRequestType, bRequest, wValue, wIndex, wLength.
    fn setup_packet(&self, request: Request) -> [u8; 8] {
        let packet = |kind: u8, code: u8, value: u16, index: u16, length: u16| {
            let (v, i, l) = (
                value.to_le_bytes(),
                index.to_le_bytes(),
                length.to_le_bytes(),
            );
            [kind, code, v[0], v[1], i[0], i[1], l[0], l[1]]
        };
        match request {
            Request::DeviceDescriptor => packet(0x80, 6, 0x0100, 0, 18),
            Request::SetAddress => packet(0x00, 5, ADDRESS.into(), 0, 0),
            Request::ConfigurationHead => packet(0x80, 6, 0x0200, 0, 9),
            Request::Configuration => packet(0x80, 6, 0x0200, 0, self.configuration_len),
            Request::SetConfiguration => packet(0x00, 9, self.configuration_value.into(), 0, 0),
            // CDC PSTN: SET_LINE_CODING, SET_CONTROL_LINE_STATE (DTR and RTS).
            Request::LineCoding => packet(0x21, 0x20, 0, self.comm_interface.into(), 7),
            Request::ControlLines => packet(0x21, 0x22, 3, self.comm_interface.into(), 0),
        }
    }

    /// Advance by `cycles` of a `clk_sys` running at `sys_hz`.
    pub(super) fn tick(&mut self, usb: &mut UsbCtrl, cycles: u32, sys_hz: u64) {
        self.cycles += u64::from(cycles);
        let (suspended, resumed) = usb.suspend_resume_pending();
        if let (Some(told), None, false) = (self.suspend_told, self.suspend_taken, suspended) {
            self.suspend_taken = Some(self.cycles - told);
        }
        if let (Some(told), None, false) = (self.resume_told, self.resume_taken, resumed) {
            self.resume_taken = Some(self.cycles - told);
        }
        let us = sys_hz / 1_000_000;
        if !usb.attached() {
            if self.state != State::Detached {
                *self = UsbHost {
                    cycles: self.cycles,
                    to_device: std::mem::take(&mut self.to_device),
                    from_device: std::mem::take(&mut self.from_device),
                    ..UsbHost::new()
                };
            }
            return;
        }
        match self.state {
            State::Detached => {
                self.state = State::Debounce {
                    until: self.cycles + DEBOUNCE_US * us,
                };
            }
            State::Debounce { until } if self.cycles >= until => {
                usb.bus_reset();
                self.state = State::Reset {
                    until: self.cycles + RESET_US * us,
                };
            }
            State::Reset { until } if self.cycles >= until => {
                self.address = 0;
                self.request(
                    Request::DeviceDescriptor,
                    self.cycles + RECOVERY_US * us,
                    us,
                );
            }
            State::Request {
                request,
                stage,
                not_before,
                deadline,
            } => {
                if self.cycles >= deadline {
                    self.fail(format!("{request:?}: no answer in its {stage:?} stage"));
                } else if self.cycles >= not_before && self.slot(us) {
                    self.control(usb, request, stage, not_before, deadline, us);
                }
            }
            State::Configured => {
                if self.slot(us) {
                    self.bulk(usb);
                }
            }
            State::Suspended {
                since,
                flagged: false,
            } if self.cycles >= since + IDLE_TO_SUSPEND_US * us => {
                usb.enter_suspend();
                self.suspend_told = Some(self.cycles);
                self.state = State::Suspended {
                    since,
                    flagged: true,
                };
            }
            State::Resuming { since } if self.cycles >= since + RESUME_US * us => {
                usb.host_resume();
                self.resume_told = Some(self.cycles);
                self.state = State::Configured;
            }
            State::Debounce { .. }
            | State::Reset { .. }
            | State::Suspended { .. }
            | State::Resuming { .. }
            | State::Failed => {}
        }
    }

    /// Whether a transaction may start now; if so, the slot is taken.
    fn slot(&mut self, us: u64) -> bool {
        if self.cycles < self.next_slot {
            return false;
        }
        self.next_slot = self.cycles + US_PER_SLOT * us;
        true
    }

    /// One transaction of a control transfer.
    fn control(
        &mut self,
        usb: &mut UsbCtrl,
        request: Request,
        stage: Stage,
        not_before: u64,
        deadline: u64,
        us: u64,
    ) {
        let setup = self.setup_packet(request);
        let wanted = usize::from(u16::from_le_bytes([setup[6], setup[7]]));
        let reads = setup[0] & 0x80 != 0;
        let next = |stage| State::Request {
            request,
            stage,
            not_before,
            deadline,
        };
        match stage {
            Stage::Setup => {
                if usb.setup(self.address, setup) {
                    self.toggle = true;
                    self.state = next(if wanted > 0 {
                        Stage::Data
                    } else {
                        Stage::Status
                    });
                }
            }
            Stage::Data if reads => match usb.take_in(self.address, 0) {
                InReply::Data { pid, bytes } => {
                    // A repeated packet (the wrong toggle) is acknowledged and dropped.
                    if pid == self.toggle {
                        self.toggle = !self.toggle;
                        let short = bytes.len() < 64;
                        self.data.extend(bytes);
                        if short || self.data.len() >= wanted {
                            self.state = next(Stage::Status);
                        }
                    }
                }
                InReply::Stall => self.fail(format!("{request:?}: stalled")),
                InReply::Nak => {}
            },
            Stage::Data => {
                // 115200 baud, 8N1: the one request with data out.
                let mut coding = 115_200u32.to_le_bytes().to_vec();
                coding.extend([0, 0, 8]);
                match usb.put_out(self.address, 0, true, &coding) {
                    OutReply::Ack => self.state = next(Stage::Status),
                    OutReply::Stall => self.fail(format!("{request:?}: stalled")),
                    OutReply::Nak => {}
                }
            }
            // The status stage is a zero-length DATA1 the other way.
            Stage::Status if reads => match usb.put_out(self.address, 0, true, &[]) {
                OutReply::Ack => self.finish(request, us),
                OutReply::Stall => self.fail(format!("{request:?}: stalled")),
                OutReply::Nak => {}
            },
            Stage::Status => match usb.take_in(self.address, 0) {
                InReply::Data { pid: true, bytes } if bytes.is_empty() => {
                    self.finish(request, us);
                }
                InReply::Data { pid, bytes } => self.fail(format!(
                    "{request:?}: a status stage of {} bytes, DATA{}",
                    bytes.len(),
                    u8::from(pid)
                )),
                InReply::Stall => self.fail(format!("{request:?}: stalled")),
                InReply::Nak => {}
            },
        }
    }

    /// A request is complete: take what it answered and go on to the next.
    fn finish(&mut self, request: Request, us: u64) {
        let now = self.cycles;
        match request {
            Request::DeviceDescriptor => {
                if self.data.len() != 18 || self.data[1] != 1 {
                    return self.fail(format!("a device descriptor of {:02x?}", self.data));
                }
                self.request(Request::SetAddress, now, us);
            }
            Request::SetAddress => {
                self.address = ADDRESS;
                self.request(Request::ConfigurationHead, now + SET_ADDRESS_US * us, us);
            }
            Request::ConfigurationHead => {
                if self.data.len() != 9 || self.data[1] != 2 {
                    return self.fail(format!("a configuration descriptor of {:02x?}", self.data));
                }
                self.configuration_len = u16::from_le_bytes([self.data[2], self.data[3]]);
                self.configuration_value = self.data[5];
                self.request(Request::Configuration, now, us);
            }
            Request::Configuration => {
                if self.data.len() != usize::from(self.configuration_len) || !self.find_serial() {
                    return self.fail(format!("no CDC serial interface in {:02x?}", self.data));
                }
                self.request(Request::SetConfiguration, now, us);
            }
            Request::SetConfiguration => {
                (self.in_toggle, self.out_toggle) = (false, false);
                self.request(Request::LineCoding, now, us);
            }
            Request::LineCoding => self.request(Request::ControlLines, now, us),
            Request::ControlLines => self.state = State::Configured,
        }
    }

    /// The communication interface (class 2) and the data interface's (class
    /// 10) bulk endpoints, from the configuration descriptor.
    fn find_serial(&mut self) -> bool {
        let (mut class, mut comm) = (0, None);
        let mut rest = &self.data[..];
        while rest.len() >= 2 && usize::from(rest[0]) >= 2 && rest.len() >= usize::from(rest[0]) {
            let (d, after) = rest.split_at(usize::from(rest[0]));
            rest = after;
            match d[1] {
                4 if d.len() >= 9 => {
                    class = d[5];
                    if class == 2 {
                        comm = Some(d[2]);
                    }
                }
                5 if d.len() >= 7 && class == 10 && d[3] & 3 == 2 => {
                    if d[2] & 0x80 != 0 {
                        self.bulk_in = d[2] & 0xF;
                    } else {
                        self.bulk_out = d[2] & 0xF;
                    }
                }
                _ => {}
            }
        }
        self.comm_interface = comm.unwrap_or(0);
        comm.is_some() && self.bulk_in != 0 && self.bulk_out != 0
    }

    /// One bulk transaction, the two directions in turn.
    fn bulk(&mut self, usb: &mut UsbCtrl) {
        self.out_turn = !self.out_turn;
        if self.out_turn && !self.to_device.is_empty() {
            if self.corrupt > 0 {
                usb.corrupt_out();
                self.corrupt -= 1;
                self.strike(0);
                return;
            }
            let n = self.to_device.len().min(64);
            let packet: Vec<u8> = self.to_device.iter().take(n).copied().collect();
            if usb.put_out(self.address, self.bulk_out, self.out_toggle, &packet) == OutReply::Ack {
                if self.lose > 0 {
                    // The device took it; its ACK never arrived: sent again in a later slot.
                    self.lose -= 1;
                    self.strike(0);
                    return;
                }
                self.to_device.drain(..n);
                self.out_toggle = !self.out_toggle;
                self.strikes[0] = 0;
            }
        } else if self.corrupt > 0 {
            if let InReply::Data { .. } = usb.take_in_unacknowledged(self.address, self.bulk_in) {
                self.corrupt -= 1;
                self.strike(1);
            }
        } else if self.lose > 0 {
            // The host takes the data and acknowledges it; the ACK never reaches the device.
            if let InReply::Data { pid, bytes } =
                usb.take_in_unacknowledged(self.address, self.bulk_in)
            {
                self.lose -= 1;
                if pid == self.in_toggle {
                    self.in_toggle = !self.in_toggle;
                    self.from_device.extend(bytes);
                }
            }
        } else if let InReply::Data { pid, bytes } = usb.take_in(self.address, self.bulk_in) {
            self.strikes[1] = 0;
            if pid == self.in_toggle {
                self.in_toggle = !self.in_toggle;
                self.from_device.extend(bytes);
            }
        }
    }
}

impl Default for UsbHost {
    fn default() -> Self {
        Self::new()
    }
}
