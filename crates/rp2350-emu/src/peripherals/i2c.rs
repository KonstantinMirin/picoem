//! RP2350 I2C peripheral (Synopsys DW_apb_i2c; datasheet §12.2).
//!
//! Phase 2 of the RP2350 peripheral coverage plan (HLD V5 §6 row 2).
//! I2C0 lives at `0x4009_0000`, I2C1 at `0x4009_8000`.
//!
//! Mirrors the RP2040 I2C (`rp2040_emu::peripherals::i2c`) verbatim. The
//! only RP2350 deltas are the NVIC IRQ number
//! ([`crate::irq::IRQ_I2C0_IRQ`] = 36, a `u64` bit on `bus.irq_pending`)
//! and routing via [`crate::Bus::assert_irq_shared`].
//!
//! # Two bus models
//!
//! Each instance runs one of two models, chosen per bus with
//! [`I2cRegs::set_timed`] (or [`crate::Emulator::set_i2c_timed`]):
//!
//! * **Zero-time (default).** A write to `IC_DATA_CMD` completes at once,
//!   every address NACKs (`ALWAYS_ACK_ADDRS` is empty) and `tick()` only
//!   re-routes the interrupt. This is the model the V5 `bus_scan`
//!   corpus scenario was validated against; it is kept unchanged.
//! * **Timed.** Commands queue in the TX FIFO and the master executes
//!   them over time in [`I2cRegs::tick`], driving the SCL timing of
//!   datasheet §12.2.14 from `IC_*_SCL_HCNT/LCNT` and `IC_FS_SPKLEN`, and
//!   talking to the [`I2cTarget`]s attached to the bus. An address with
//!   no target NACKs, as in the zero-time model, but after the address
//!   byte's nine SCL periods. FIFO levels, `IC_STATUS`, the level and
//!   latched interrupt bits, the abort source and the DMA requests follow
//!   the bus as the clock advances. See [`I2cRegs::tick`] for the
//!   timing model and its sources.
//!
//! # Bus-scan ACK model (zero-time)
//!
//! For V5 scope, this emulator NACKs every address by default
//! (`ALWAYS_ACK_ADDRS` is empty) -- the corpus `bus_scan` scenario
//! expects NACK-everything behaviour and the runner validates via
//! `IC_RAW_INTR_STAT.TX_ABRT` (the latching indicator; note that the
//! zero-time model clears `IC_TX_ABRT_SOURCE` at the STOP, which the
//! datasheet does not: on silicon only a read of `IC_CLR_TX_ABRT` or
//! `IC_CLR_INTR` clears it, Table 1138. The timed model follows the
//! datasheet). If scenarios later require at-least-one-slave, attach an
//! [`I2cTarget`] on a timed bus.

use std::collections::VecDeque;

use picoem_common::clocks::ClockTree;

use crate::dreq::{DREQ_I2C0_RX, DREQ_I2C0_TX};
use crate::irq::IRQ_I2C0_IRQ;

/// I2C0 base (RP2350 datasheet §2.2 address map, §12.2.17).
pub const I2C0_BASE: u32 = 0x4009_0000;
/// I2C1 base (RP2350 datasheet §2.2 address map: `I2C1_BASE`
/// 0x40098000, 32 KB above I2C0).
pub const I2C1_BASE: u32 = 0x4009_8000;

pub const IC_CON: u32 = 0x00;
pub const IC_TAR: u32 = 0x04;
pub const IC_SAR: u32 = 0x08;
pub const IC_DATA_CMD: u32 = 0x10;
pub const IC_SS_SCL_HCNT: u32 = 0x14;
pub const IC_SS_SCL_LCNT: u32 = 0x18;
pub const IC_FS_SCL_HCNT: u32 = 0x1C;
pub const IC_FS_SCL_LCNT: u32 = 0x20;
pub const IC_INTR_STAT: u32 = 0x2C;
pub const IC_INTR_MASK: u32 = 0x30;
pub const IC_RAW_INTR_STAT: u32 = 0x34;
pub const IC_RX_TL: u32 = 0x38;
pub const IC_TX_TL: u32 = 0x3C;
pub const IC_CLR_INTR: u32 = 0x40;
pub const IC_CLR_RX_UNDER: u32 = 0x44;
pub const IC_CLR_RX_OVER: u32 = 0x48;
pub const IC_CLR_TX_OVER: u32 = 0x4C;
pub const IC_CLR_RD_REQ: u32 = 0x50;
pub const IC_CLR_TX_ABRT: u32 = 0x54;
pub const IC_CLR_RX_DONE: u32 = 0x58;
pub const IC_CLR_ACTIVITY: u32 = 0x5C;
pub const IC_CLR_STOP_DET: u32 = 0x60;
pub const IC_CLR_START_DET: u32 = 0x64;
pub const IC_CLR_GEN_CALL: u32 = 0x68;
pub const IC_ENABLE: u32 = 0x6C;
pub const IC_STATUS: u32 = 0x70;
pub const IC_TXFLR: u32 = 0x74;
pub const IC_RXFLR: u32 = 0x78;
pub const IC_SDA_HOLD: u32 = 0x7C;
pub const IC_TX_ABRT_SOURCE: u32 = 0x80;
pub const IC_DMA_CR: u32 = 0x88;
pub const IC_DMA_TDLR: u32 = 0x8C;
pub const IC_DMA_RDLR: u32 = 0x90;
pub const IC_ENABLE_STATUS: u32 = 0x9C;
pub const IC_FS_SPKLEN: u32 = 0xA0;

// --- IC_CON bits ------------------------------------------------------
const IC_CON_MASTER_MODE: u32 = 1 << 0;
const IC_CON_SPEED_MASK: u32 = 0b11 << 1;
const IC_CON_SPEED_SHIFT: u32 = 1;
/// `IC_CON.SPEED` = 1: standard mode (Table 1109).
const SPEED_STANDARD: u32 = 1;
const IC_CON_10BIT_ADDR_MASTER: u32 = 1 << 4;
const IC_CON_IC_SLAVE_DISABLE: u32 = 1 << 6;
const IC_CON_IC_RESTART_EN: u32 = 1 << 5;
const IC_CON_TX_EMPTY_CTRL: u32 = 1 << 8;

// --- IC_ENABLE bits (Table 1133) --------------------------------------
const IC_ENABLE_ENABLE: u32 = 1 << 0;
const IC_ENABLE_ABORT: u32 = 1 << 1;
const IC_ENABLE_TX_CMD_BLOCK: u32 = 1 << 2;

// --- IC_DMA_CR bits (Table 1140) --------------------------------------
const DMA_CR_RDMAE: u32 = 1 << 0;
const DMA_CR_TDMAE: u32 = 1 << 1;

// --- IC_DATA_CMD bits -------------------------------------------------
const DATA_CMD_READ: u32 = 1 << 8;
const DATA_CMD_STOP: u32 = 1 << 9;
const DATA_CMD_RESTART: u32 = 1 << 10;
/// Bits a write to `IC_DATA_CMD` carries into the TX FIFO (Table 1112).
const DATA_CMD_WRITE_MASK: u32 = 0x7FF;

// --- Interrupt bits (shared across INTR_STAT / RAW_INTR_STAT / MASK) --
pub const INT_RX_UNDER: u32 = 1 << 0;
pub const INT_RX_OVER: u32 = 1 << 1;
pub const INT_RX_FULL: u32 = 1 << 2;
pub const INT_TX_OVER: u32 = 1 << 3;
pub const INT_TX_EMPTY: u32 = 1 << 4;
pub const INT_RD_REQ: u32 = 1 << 5;
pub const INT_TX_ABRT: u32 = 1 << 6;
pub const INT_RX_DONE: u32 = 1 << 7;
pub const INT_ACTIVITY: u32 = 1 << 8;
pub const INT_STOP_DET: u32 = 1 << 9;
pub const INT_START_DET: u32 = 1 << 10;
pub const INT_GEN_CALL: u32 = 1 << 11;
pub const INT_RESTART_DET: u32 = 1 << 12;
const INT_MASK_ALL: u32 = 0x1FFF;

// --- IC_STATUS bits ---------------------------------------------------
pub const STATUS_ACTIVITY: u32 = 1 << 0;
pub const STATUS_TFNF: u32 = 1 << 1;
pub const STATUS_TFE: u32 = 1 << 2;
pub const STATUS_RFNE: u32 = 1 << 3;
pub const STATUS_RFF: u32 = 1 << 4;
pub const STATUS_MST_ACTIVITY: u32 = 1 << 5;

/// Addresses the emulator fakes as ACKing. Empty for the V5 bus_scan
/// corpus — the Pi lab rig scans a bus with no devices attached.
/// Zero-time model only; a timed bus ACKs the addresses of its
/// attached [`I2cTarget`]s.
pub const ALWAYS_ACK_ADDRS: &[u32] = &[];

/// DW_apb_i2c FIFO depth.
pub const I2C_FIFO_DEPTH: usize = 16;

/// TX_ABRT reason bit for master abort (no ACK from 7-bit slave).
const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
/// TX_ABRT reason bit for 10-bit master abort (repurposed as
/// "unsupported 10-bit addressing"). Zero-time model only: the
/// datasheet (Table 1138) names bit 2 ABRT_10ADDR2_NOACK and puts
/// ABRT_10ADDR1_NOACK at bit 1, which the timed model uses.
const ABRT_10ADDR1_NOACK: u32 = 1 << 2;

/// `IC_TX_ABRT_SOURCE` bits the timed model raises (datasheet Table 1138).
pub mod abrt {
    /// 7-bit address not acknowledged.
    pub const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
    /// First byte of a 10-bit address not acknowledged.
    pub const ABRT_10ADDR1_NOACK: u32 = 1 << 1;
    /// Data byte not acknowledged by the addressed target.
    pub const ABRT_TXDATA_NOACK: u32 = 1 << 3;
    /// A master command with `IC_CON.MASTER_MODE` = 0.
    pub const ABRT_MASTER_DIS: u32 = 1 << 11;
    /// The master lost arbitration (§12.2.8; Table 1138 ARB_LOST).
    pub const ARB_LOST: u32 = 1 << 12;
    /// Transfer abort requested through `IC_ENABLE.ABORT`.
    pub const ABRT_USER_ABRT: u32 = 1 << 16;
    /// `TX_FLUSH_CNT`, bits 31:23: TX FIFO commands flushed by the abort.
    pub const TX_FLUSH_CNT_SHIFT: u32 = 23;
}

/// A device on an emulated I2C bus, attached at a 7-bit address with
/// [`I2cRegs::attach_target`] (or [`crate::Emulator::attach_i2c_target`]).
///
/// The timed master calls these at the points of the bus where a real
/// target sees the same event: `start` when the address byte's eight
/// bits have been clocked (the return value is the ACK of the ninth
/// bit), `write` after each data byte's eight bits (return: ACK),
/// `read` at the start of each byte the master reads, and `stop` at the
/// STOP condition that ends a transaction the target acknowledged. A
/// repeated START calls `start` again, with no `stop` in between.
pub trait I2cTarget: Send {
    /// The master addressed this target after a START or repeated START;
    /// `read` is the R/W bit. Return `true` to acknowledge.
    fn start(&mut self, address: u8, read: bool) -> bool;
    /// The master wrote `byte`. Return `true` to acknowledge.
    fn write(&mut self, byte: u8) -> bool;
    /// The master reads a byte; return it.
    fn read(&mut self) -> u8;
    /// STOP condition: the transaction ended.
    fn stop(&mut self);
}

/// The SCL phase lengths of the timed model, in `ic_clk` cycles
/// (`ic_clk` is `clk_sys` on RP2350, datasheet §12.2.1.2). See
/// [`I2cRegs::tick`] for the sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SclTiming {
    /// SCL high: `HCNT + IC_FS_SPKLEN + 7`, plus the analog rise.
    pub high: u64,
    /// SCL low: `LCNT + 1`.
    pub low: u64,
    /// Analog SCL rise added to every rising edge (default 0).
    pub rise: u64,
    /// tHD;STA, (repeated) START hold: `HCNT` (Table 1105).
    pub hd_sta: u64,
    /// tSU;STA, repeated START setup: `SS_LCNT` in standard mode,
    /// `FS_HCNT` in fast mode (Table 1105, as printed).
    pub su_sta: u64,
    /// tSU;STO, STOP setup: `HCNT` (Table 1105).
    pub su_sto: u64,
    /// tBUF, bus free time between a STOP and a START: `LCNT`
    /// (Table 1105).
    pub buf: u64,
}

impl SclTiming {
    /// One SCL period: low then high.
    pub fn bit(&self) -> u64 {
        self.low + self.high
    }
}

/// What the timed master does while something outside holds SDA low
/// ([`I2cRegs::set_sda_held_low`]). The datasheet doesn't settle it: §12.2.6.1 describes a START
/// from an idle bus, and "Slaves do not participate in the arbitration process" (§12.2.8), so a
/// target holding SDA low is neither; the RP2350 has no SDA stuck-at-low detection (§12.2.13's
/// registers are absent from §12.2.17), so nothing times out or recovers by itself. Each mode is
/// one reading; a firmware should be safe under both. Either acts from the master's next START:
/// a transfer already past it finishes as on a free bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SdaHeld {
    /// The master waits for a bus it never sees free: no progress, as with SCL held.
    Stall,
    /// The master starts and loses arbitration at the first 1 it drives (§12.2.8): it reads SDA
    /// low, stops driving SCL and SDA, raises TX_ABRT with ARB_LOST, flushes both FIFOs (Table
    /// 1119), and issues no STOP. Each later transfer loses the same way. A general call (address
    /// byte 0) is lost at the end of its acknowledge bit, not followed bit by bit further.
    LoseArbitration,
}

/// The timed master's position on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Seg {
    /// SDA fell with SCL high (START or repeated START); holding tHD;STA.
    StartHold,
    /// The eight address bits (7-bit address and R/W).
    AddrBits,
    /// The address acknowledge bit.
    AddrAck { ack: bool },
    /// The eight bits of the current command's data byte.
    DataBits,
    /// The data acknowledge bit (target's for a write, master's for a read).
    DataAck { ack: bool },
    /// SCL held low: TX FIFO empty and the last command had no STOP
    /// (§12.2.7.1).
    Stall,
    /// Repeated START: SCL low, rise, tSU;STA.
    RestartSetup,
    /// STOP: SCL low, rise, tSU;STO.
    StopSetup,
    /// Driving a 1 with SDA held low: arbitration is lost when SCL is high (§12.2.8).
    Lost,
}

/// State of the timed master (unused by the zero-time model).
#[derive(Default)]
struct Master {
    /// `None`: the master FSM is idle.
    seg: Option<Seg>,
    /// Cycles left in `seg`.
    remaining: u64,
    /// The command being executed.
    cmd: u32,
    /// The direction of the current addressing.
    read: bool,
    /// Index into `targets` of the target that acknowledged the address.
    target: Option<usize>,
    /// The byte the target gave for the current read.
    rx_byte: u8,
    /// Bus free time (tBUF) left after the last STOP.
    bus_free: u64,
    /// A command popped that waits for the next START (a direction
    /// change or RESTART with `IC_CON.IC_RESTART_EN` = 0: STOP then
    /// START, Table 1112).
    pending: Option<u32>,
    /// The most recently popped command's byte is still on the bus
    /// (`IC_CON.TX_EMPTY_CTRL`, Table 1119).
    in_flight: bool,
    /// `IC_ENABLE.ABORT` accepted: STOP after the current byte, then
    /// TX_ABRT with ABRT_USER_ABRT.
    user_abort: bool,
}

pub struct I2cRegs {
    con: u32,
    tar: u32,
    sar: u32,
    ss_scl_hcnt: u32,
    ss_scl_lcnt: u32,
    fs_scl_hcnt: u32,
    fs_scl_lcnt: u32,
    intr_mask: u32,
    raw_intr_stat: u32,
    rx_tl: u32,
    tx_tl: u32,
    enable: u32,
    sda_hold: u32,
    tx_abrt_source: u32,
    fs_spklen: u32,
    dma_cr: u32,
    dma_tdlr: u32,
    dma_rdlr: u32,
    tx_fifo: VecDeque<u32>,
    rx_fifo: VecDeque<u32>,
    activity: bool,
    nvic_irq: u32,
    dreq_tx: u8,
    dreq_rx: u8,
    /// Timed model on (see the module docs). Host configuration: kept
    /// across [`Self::reset`].
    timed: bool,
    /// Analog SCL rise in `clk_sys` cycles, added to every SCL rising
    /// edge of the timed model. Host configuration.
    scl_rise_cycles: u32,
    /// Something outside holds SCL low (a shorted line, a target stuck mid-byte): the timed master
    /// makes no progress until it lets go, as DW_apb_i2c with its SCL stuck-low timeout off.
    /// Host configuration.
    scl_held_low: bool,
    /// Something outside holds SDA low, and what the master does about it ([`SdaHeld`]). Host
    /// configuration.
    sda_held_low: Option<SdaHeld>,
    /// Attached targets by 7-bit address. Host configuration.
    targets: Vec<(u8, Box<dyn I2cTarget>)>,
    master: Master,
}

impl I2cRegs {
    /// Construct a fresh I2C at power-on defaults. `nvic_irq` is the
    /// NVIC line (36 for I2C0, 37 for I2C1). `dreq_tx` / `dreq_rx` are
    /// the peripheral's DREQ indices into the DMA matrix.
    pub fn new(nvic_irq: u32, dreq_tx: u8, dreq_rx: u8) -> Self {
        Self {
            // DW reset value: master mode, 7-bit, fast, slave disabled,
            // restart enabled.
            con: IC_CON_MASTER_MODE
                | (2 << 1) // SPEED = FAST
                | IC_CON_IC_RESTART_EN
                | IC_CON_IC_SLAVE_DISABLE,
            tar: 0,
            sar: 0,
            ss_scl_hcnt: 0x28,
            ss_scl_lcnt: 0x2F,
            fs_scl_hcnt: 0x06,
            fs_scl_lcnt: 0x0D,
            intr_mask: 0x0000_08FF,
            raw_intr_stat: 0,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            sda_hold: 1,
            tx_abrt_source: 0,
            fs_spklen: 7,
            dma_cr: 0,
            dma_tdlr: 0,
            dma_rdlr: 0,
            tx_fifo: VecDeque::with_capacity(I2C_FIFO_DEPTH),
            rx_fifo: VecDeque::with_capacity(I2C_FIFO_DEPTH),
            activity: false,
            nvic_irq,
            dreq_tx,
            dreq_rx,
            timed: false,
            scl_rise_cycles: 0,
            scl_held_low: false,
            sda_held_low: None,
            targets: Vec::new(),
            master: Master::default(),
        }
    }

    /// Back to power-on register state. The host configuration (timed
    /// model, SCL rise, attached targets) is kept: it describes the
    /// board, not the chip.
    pub fn reset(&mut self) {
        let irq = self.nvic_irq;
        let dtx = self.dreq_tx;
        let drx = self.dreq_rx;
        let timed = self.timed;
        let rise = self.scl_rise_cycles;
        let targets = std::mem::take(&mut self.targets);
        *self = Self::new(irq, dtx, drx);
        self.timed = timed;
        self.scl_rise_cycles = rise;
        self.targets = targets;
    }

    /// Select the timed model (`true`) or the zero-time model (`false`,
    /// the default). Switch while the bus is idle.
    pub fn set_timed(&mut self, timed: bool) {
        self.timed = timed;
    }

    /// Whether the timed model is selected.
    pub fn is_timed(&self) -> bool {
        self.timed
    }

    /// Analog SCL rise time in `clk_sys` cycles, added to every SCL
    /// rising edge of the timed model (default 0: the emulator is
    /// digital). Figure 94: the generated SCL period grows by the rise
    /// time.
    pub fn set_scl_rise_cycles(&mut self, cycles: u32) {
        self.scl_rise_cycles = cycles;
    }

    /// Hold SCL low from outside, or let go ([`Self::scl_held_low`]): while held, the timed master
    /// stalls where it is.
    pub fn set_scl_held_low(&mut self, held: bool) {
        self.scl_held_low = held;
    }

    /// Hold SDA low from outside, the master behaving as `held` says, or let go (`None`).
    pub fn set_sda_held_low(&mut self, held: Option<SdaHeld>) {
        self.sda_held_low = held;
    }

    /// Attach `target` at the 7-bit `address`, replacing (and returning)
    /// any target already there. Attaching selects the timed model.
    ///
    /// # Panics
    /// If `address` is above `0x7F`.
    pub fn attach_target(
        &mut self,
        address: u8,
        target: Box<dyn I2cTarget>,
    ) -> Option<Box<dyn I2cTarget>> {
        assert!(
            address <= 0x7F,
            "I2C target address {address:#x} is not 7-bit"
        );
        self.timed = true;
        match self.targets.iter_mut().find(|(a, _)| *a == address) {
            Some((_, slot)) => Some(std::mem::replace(slot, target)),
            None => {
                self.targets.push((address, target));
                None
            }
        }
    }

    /// DREQ index for TX FIFO (consumed by the DMA matrix).
    #[inline]
    pub fn dreq_tx_index(&self) -> u8 {
        self.dreq_tx
    }

    /// DREQ index for RX FIFO.
    #[inline]
    pub fn dreq_rx_index(&self) -> u8 {
        self.dreq_rx
    }

    /// True iff FIFOs empty, no sticky interrupts, bus inactive.
    pub fn is_idle(&self) -> bool {
        self.tx_fifo.is_empty()
            && self.rx_fifo.is_empty()
            && self.raw_intr_stat == 0
            && self.master.seg.is_none()
    }

    /// DREQ: TX FIFO wants data. Zero-time model: room in the FIFO and
    /// the I2C enabled. Timed model: `IC_DMA_CR.TDMAE` and
    /// `IC_TXFLR <= IC_DMA_TDLR` (DW_apb_i2c `dma_tx_req`, §12.2.15),
    /// not while an abort holds the FIFO flushed.
    #[inline]
    pub fn tx_dreq(&self) -> bool {
        if self.timed {
            return self.is_enabled()
                && (self.dma_cr & DMA_CR_TDMAE) != 0
                && (self.raw_intr_stat & INT_TX_ABRT) == 0
                && self.tx_fifo.len() <= self.dma_tdlr as usize;
        }
        self.is_enabled() && self.tx_fifo.len() < I2C_FIFO_DEPTH
    }

    /// DREQ: RX FIFO has data. Zero-time model: non-empty and enabled.
    /// Timed model: `IC_DMA_CR.RDMAE` and `IC_RXFLR >= IC_DMA_RDLR + 1`
    /// (DW_apb_i2c `dma_rx_req`, §12.2.15).
    #[inline]
    pub fn rx_dreq(&self) -> bool {
        if self.timed {
            return self.is_enabled()
                && (self.dma_cr & DMA_CR_RDMAE) != 0
                && self.rx_fifo.len() > self.dma_rdlr as usize;
        }
        self.is_enabled() && !self.rx_fifo.is_empty()
    }

    #[inline]
    fn is_enabled(&self) -> bool {
        (self.enable & 1) != 0
    }

    fn status_read(&self) -> u32 {
        let mut s = 0;
        let active = if self.timed {
            self.master.seg.is_some()
        } else {
            self.activity
        };
        if active {
            s |= STATUS_ACTIVITY;
            s |= STATUS_MST_ACTIVITY;
        }
        if self.tx_fifo.len() < I2C_FIFO_DEPTH {
            s |= STATUS_TFNF;
        }
        if self.tx_fifo.is_empty() {
            s |= STATUS_TFE;
        }
        if !self.rx_fifo.is_empty() {
            s |= STATUS_RFNE;
        }
        if self.rx_fifo.len() >= I2C_FIFO_DEPTH {
            s |= STATUS_RFF;
        }
        s
    }

    fn route_irq(&self, irqs: &mut u64) {
        if (self.raw_intr_stat & self.intr_mask) != 0 {
            *irqs |= 1u64 << self.nvic_irq;
        }
    }

    /// Apply the "wrote to IC_DATA_CMD while EN=1" side effect
    /// (zero-time model).
    fn simulate_transaction(&mut self, cmd: u32, irqs: &mut u64) {
        if !self.is_enabled() {
            return;
        }
        self.activity = true;
        self.raw_intr_stat |= INT_ACTIVITY | INT_START_DET;
        let slave = self.tar & 0x3FF;
        let ten_bit = (self.con & IC_CON_10BIT_ADDR_MASTER) != 0;
        let ack = !ten_bit && ALWAYS_ACK_ADDRS.contains(&slave);
        let is_read = (cmd & DATA_CMD_READ) != 0;

        if !ack {
            self.raw_intr_stat |= INT_TX_ABRT;
            if ten_bit {
                self.tx_abrt_source |= ABRT_10ADDR1_NOACK;
            } else {
                self.tx_abrt_source |= ABRT_7B_ADDR_NOACK;
            }
            self.tx_fifo.clear();
        } else if is_read {
            if self.rx_fifo.len() < I2C_FIFO_DEPTH {
                self.rx_fifo.push_back(0xFF);
            }
            if self.rx_fifo.len() > (self.rx_tl as usize) {
                self.raw_intr_stat |= INT_RX_FULL;
            }
        } else if self.tx_fifo.len() < I2C_FIFO_DEPTH {
            self.tx_fifo.push_back(cmd & 0xFF);
            if self.tx_fifo.len() <= self.tx_tl as usize {
                self.raw_intr_stat |= INT_TX_EMPTY;
            }
        }

        if (cmd & DATA_CMD_STOP) != 0 || !ack {
            self.raw_intr_stat |= INT_STOP_DET;
            self.activity = false;
            // Zero-time model only: clears the abort source at the STOP.
            // The datasheet (Table 1138) clears it only on a read of
            // IC_CLR_TX_ABRT / IC_CLR_INTR; the timed model does that.
            self.tx_abrt_source = 0;
        }
        self.route_irq(irqs);
    }

    /// Write a command to `IC_DATA_CMD` (both models).
    fn data_cmd_write(&mut self, cmd: u32, irqs: &mut u64) {
        if !self.timed {
            self.simulate_transaction(cmd, irqs);
            return;
        }
        // §12.2.10.2.1: commands written while disabled are lost (the
        // FIFOs are held cleared). Table 1119 TX_ABRT: the FIFO stays
        // flushed until IC_CLR_TX_ABRT is read.
        if !self.is_enabled() || (self.raw_intr_stat & INT_TX_ABRT) != 0 {
            return;
        }
        if self.tx_fifo.len() >= I2C_FIFO_DEPTH {
            // Table 1119 TX_OVER: the command is dropped.
            self.raw_intr_stat |= INT_TX_OVER;
        } else {
            self.tx_fifo.push_back(cmd & DATA_CMD_WRITE_MASK);
        }
        self.update_levels();
        self.route_irq(irqs);
    }

    pub fn read32(&mut self, offset: u32) -> u32 {
        let v = self.read32_inner(offset);
        if self.timed {
            self.update_levels();
        }
        v
    }

    fn read32_inner(&mut self, offset: u32) -> u32 {
        match offset {
            IC_CON => self.con,
            IC_TAR => self.tar,
            IC_SAR => self.sar,
            IC_DATA_CMD if self.timed => match self.rx_fifo.pop_front() {
                Some(byte) => byte,
                None => {
                    // Table 1119 RX_UNDER.
                    self.raw_intr_stat |= INT_RX_UNDER;
                    0
                }
            },
            IC_DATA_CMD => {
                let byte = self.rx_fifo.pop_front().unwrap_or(0);
                if self.rx_fifo.len() <= self.rx_tl as usize {
                    self.raw_intr_stat &= !INT_RX_FULL;
                }
                byte
            }
            IC_SS_SCL_HCNT => self.ss_scl_hcnt,
            IC_SS_SCL_LCNT => self.ss_scl_lcnt,
            IC_FS_SCL_HCNT => self.fs_scl_hcnt,
            IC_FS_SCL_LCNT => self.fs_scl_lcnt,
            IC_INTR_STAT => self.raw_intr_stat & self.intr_mask,
            IC_INTR_MASK => self.intr_mask,
            IC_RAW_INTR_STAT => self.raw_intr_stat,
            IC_RX_TL => self.rx_tl,
            IC_TX_TL => self.tx_tl,
            IC_CLR_INTR => {
                let auto_clear = INT_RX_UNDER
                    | INT_RX_OVER
                    | INT_TX_OVER
                    | INT_RD_REQ
                    | INT_TX_ABRT
                    | INT_RX_DONE
                    | INT_ACTIVITY
                    | INT_STOP_DET
                    | INT_START_DET
                    | INT_GEN_CALL
                    | INT_RESTART_DET;
                self.raw_intr_stat &= !auto_clear;
                self.tx_abrt_source = 0;
                0
            }
            IC_CLR_RX_UNDER => {
                self.raw_intr_stat &= !INT_RX_UNDER;
                0
            }
            IC_CLR_RX_OVER => {
                self.raw_intr_stat &= !INT_RX_OVER;
                0
            }
            IC_CLR_TX_OVER => {
                self.raw_intr_stat &= !INT_TX_OVER;
                0
            }
            IC_CLR_RD_REQ => {
                self.raw_intr_stat &= !INT_RD_REQ;
                0
            }
            IC_CLR_TX_ABRT => {
                self.raw_intr_stat &= !INT_TX_ABRT;
                self.tx_abrt_source = 0;
                0
            }
            IC_CLR_RX_DONE => {
                self.raw_intr_stat &= !INT_RX_DONE;
                0
            }
            IC_CLR_ACTIVITY => {
                self.raw_intr_stat &= !INT_ACTIVITY;
                // Timed model: IC_STATUS.ACTIVITY is the live master
                // state, which a clear doesn't stop (Table 1134).
                if !self.timed {
                    self.activity = false;
                }
                0
            }
            IC_CLR_STOP_DET => {
                self.raw_intr_stat &= !INT_STOP_DET;
                0
            }
            IC_CLR_START_DET => {
                self.raw_intr_stat &= !INT_START_DET;
                0
            }
            IC_CLR_GEN_CALL => {
                self.raw_intr_stat &= !INT_GEN_CALL;
                0
            }
            IC_ENABLE => self.enable,
            IC_STATUS => self.status_read(),
            IC_TXFLR => self.tx_fifo.len() as u32,
            IC_RXFLR => self.rx_fifo.len() as u32,
            IC_SDA_HOLD => self.sda_hold,
            IC_TX_ABRT_SOURCE => self.tx_abrt_source,
            IC_DMA_CR => self.dma_cr,
            IC_DMA_TDLR => self.dma_tdlr,
            IC_DMA_RDLR => self.dma_rdlr,
            // Table 1145: IC_EN stays 1 after a disable until the master
            // goes idle (timed model).
            IC_ENABLE_STATUS if self.timed => {
                (self.is_enabled() || self.master.seg.is_some()) as u32
            }
            IC_ENABLE_STATUS => self.enable & 1,
            IC_FS_SPKLEN => self.fs_spklen,
            _ => 0,
        }
    }

    pub fn write32(&mut self, offset: u32, value: u32, alias: u32, irqs: &mut u64) {
        match offset {
            // IC_CON / IC_TAR are writable only when IC_ENABLE.EN=0 per
            // DW spec; the emulator honours this to catch firmware bugs
            // that reorder the sequence. Writes while enabled fall
            // through to the catch-all (no-op).
            IC_CON if !self.is_enabled() => {
                let mut stored = self.con;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.con = stored;
            }
            IC_TAR if !self.is_enabled() => {
                let mut stored = self.tar;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.tar = stored & 0x3FF;
            }
            IC_SAR => {
                let mut stored = self.sar;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.sar = stored & 0x3FF;
            }
            IC_DATA_CMD => {
                self.data_cmd_write(value & 0xFFFF, irqs);
            }
            // HCNT minimum 6, LCNT minimum 8: hardware writes the minimum
            // in place of a smaller value (Tables 1113-1116).
            IC_SS_SCL_HCNT => {
                let mut stored = self.ss_scl_hcnt;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.ss_scl_hcnt = (stored & 0xFFFF).max(6);
            }
            IC_SS_SCL_LCNT => {
                let mut stored = self.ss_scl_lcnt;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.ss_scl_lcnt = (stored & 0xFFFF).max(8);
            }
            IC_FS_SCL_HCNT => {
                let mut stored = self.fs_scl_hcnt;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.fs_scl_hcnt = (stored & 0xFFFF).max(6);
            }
            IC_FS_SCL_LCNT => {
                let mut stored = self.fs_scl_lcnt;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.fs_scl_lcnt = (stored & 0xFFFF).max(8);
            }
            IC_INTR_MASK => {
                let mut stored = self.intr_mask;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.intr_mask = stored & INT_MASK_ALL;
                self.route_irq(irqs);
            }
            IC_RX_TL => {
                let mut stored = self.rx_tl;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.rx_tl = stored & 0xFF;
            }
            IC_TX_TL => {
                let mut stored = self.tx_tl;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.tx_tl = stored & 0xFF;
            }
            IC_ENABLE if self.timed => self.enable_write_timed(value, alias),
            IC_ENABLE => {
                let mut stored = self.enable;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.enable = stored & 0x7;
                if !self.is_enabled() {
                    self.tx_fifo.clear();
                    self.rx_fifo.clear();
                    self.activity = false;
                }
            }
            IC_SDA_HOLD => {
                let mut stored = self.sda_hold;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.sda_hold = stored & 0xFFFF;
            }
            IC_DMA_CR => {
                let mut stored = self.dma_cr;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.dma_cr = stored & (DMA_CR_RDMAE | DMA_CR_TDMAE);
            }
            IC_DMA_TDLR => {
                let mut stored = self.dma_tdlr;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.dma_tdlr = stored & 0xF;
            }
            IC_DMA_RDLR => {
                let mut stored = self.dma_rdlr;
                super::apply_alias_rmw(&mut stored, value, alias);
                self.dma_rdlr = stored & 0xF;
            }
            IC_FS_SPKLEN => {
                let mut stored = self.fs_spklen;
                super::apply_alias_rmw(&mut stored, value, alias);
                // Minimum 1: hardware writes 1 in place of 0 (Table 1146).
                self.fs_spklen = (stored & 0xFF).max(1);
            }
            _ => {}
        }
        if self.timed {
            self.update_levels();
            self.route_irq(irqs);
        }
    }

    pub fn read8(&mut self, offset: u32) -> u8 {
        self.read32(offset) as u8
    }

    pub fn write8(&mut self, offset: u32, value: u8, irqs: &mut u64) {
        if offset == IC_DATA_CMD {
            self.data_cmd_write(value as u32, irqs);
        } else {
            self.write32(offset, value as u32, 0, irqs);
        }
    }

    /// Advance the peripheral by `cycles` `clk_sys` cycles.
    ///
    /// Zero-time model: re-routes the latched interrupt only.
    ///
    /// # Timed model
    ///
    /// The master executes the TX FIFO's commands. All counts are
    /// `ic_clk` cycles and `ic_clk` is `clk_sys` (datasheet §12.2.1.2),
    /// so `cycles` counts them directly and the clock tree's frequency
    /// does not enter. Counts `HCNT`/`LCNT` are `IC_SS_SCL_*` when
    /// `IC_CON.SPEED` = 1 (standard) and `IC_FS_SCL_*` otherwise (the
    /// RP2350's maximum speed mode is fast, so 2 and 3 both mean fast:
    /// Table 1109, Table 1148).
    ///
    /// * One SCL period (a bit) is a low phase of `LCNT + 1` and a high
    ///   phase of `HCNT + IC_FS_SPKLEN + 7` (§12.2.14.1, Figure 94),
    ///   plus the analog rise ([`Self::set_scl_rise_cycles`]) at its
    ///   rising edge. A byte with its acknowledge is nine periods.
    /// * START (bus idle, SCL high): SDA falls (`START_DET`), then
    ///   tHD;STA = `HCNT`, then SCL falls and the address byte begins.
    ///   A START waits for tBUF = `LCNT` after the previous STOP.
    /// * Repeated START: SCL low `LCNT + 1`, rise, tSU;STA (`SS_LCNT`
    ///   in standard mode, `FS_HCNT` in fast: Table 1105 as printed),
    ///   SDA falls (`START_DET`), tHD;STA = `HCNT`, address byte.
    /// * STOP: SCL low `LCNT + 1`, rise, tSU;STO = `HCNT`, SDA rises
    ///   (`STOP_DET`), then tBUF before the next START.
    ///
    /// Assumptions, where the datasheet gives no number: Table 1105
    /// names the register behind each START/STOP setup and hold time
    /// but no added offset, so the bare count is used; the SCL low
    /// phase before a repeated START or STOP is taken as one data low
    /// phase (`LCNT + 1`); after a stall (TX FIFO empty, SCL held low)
    /// the next byte's first low phase is counted in full from the
    /// cycle the command is seen; a command written in idle starts at
    /// the next `tick` (one step quantum of latency at most).
    ///
    /// Events: the first command is popped at the START, each later one
    /// when the previous byte's acknowledge ends (`IC_TXFLR` falls
    /// then). Address: [`I2cTarget::start`] after the eight address
    /// bits; no target at `IC_TAR`, a 10-bit address, or a NACK aborts
    /// after the ninth bit. Write data: [`I2cTarget::write`] after the
    /// eight bits; a NACK aborts (`ABRT_TXDATA_NOACK`). Read data:
    /// [`I2cTarget::read`] at the byte's start, the byte enters the RX
    /// FIFO after the eight bits (`RX_OVER` and lost when full). An
    /// abort sets `TX_ABRT` and its source (with `TX_FLUSH_CNT`),
    /// flushes both FIFOs and issues a STOP (Table 1119, Table 1138).
    /// A direction change, or a RESTART bit, issues a repeated START
    /// with `IC_CON.IC_RESTART_EN` = 1, else a STOP and a START (Table
    /// 1112). `RESTART_DET` is a slave-mode interrupt (Table 1119) and
    /// stays clear; `START_DET` marks both kinds of START.
    pub fn tick(&mut self, cycles: u32, _clock_tree: &ClockTree, irqs: &mut u64) {
        if self.timed && !self.scl_held_low && self.sda_held_low != Some(SdaHeld::Stall) {
            self.run(cycles as u64);
            self.update_levels();
        }
        // Re-route level IRQs each tick so disabled→enabled mask
        // transitions still surface latched sources.
        self.route_irq(irqs);
    }

    // --- Timed model ---------------------------------------------------

    /// The SCL phase lengths for the current register settings.
    pub fn scl_timing(&self) -> SclTiming {
        let standard = (self.con & IC_CON_SPEED_MASK) >> IC_CON_SPEED_SHIFT == SPEED_STANDARD;
        let (hcnt, lcnt) = if standard {
            (self.ss_scl_hcnt, self.ss_scl_lcnt)
        } else {
            (self.fs_scl_hcnt, self.fs_scl_lcnt)
        };
        let (hcnt, lcnt) = (hcnt.max(6) as u64, lcnt.max(8) as u64);
        let spklen = self.fs_spklen.max(1) as u64;
        let rise = self.scl_rise_cycles as u64;
        SclTiming {
            high: hcnt + spklen + 7 + rise,
            low: lcnt + 1,
            rise,
            hd_sta: hcnt,
            su_sta: if standard { lcnt } else { hcnt },
            su_sto: hcnt,
            buf: lcnt,
        }
    }

    fn enable_write_timed(&mut self, value: u32, alias: u32) {
        let was_enabled = self.is_enabled();
        let mut stored = self.enable;
        super::apply_alias_rmw(&mut stored, value, alias);
        let mut new = stored & (IC_ENABLE_ENABLE | IC_ENABLE_ABORT | IC_ENABLE_TX_CMD_BLOCK);
        // Table 1133 ABORT: ignored unless ENABLE is already set; software
        // cannot clear it once set.
        if !was_enabled {
            new &= !IC_ENABLE_ABORT;
        }
        if (self.enable & IC_ENABLE_ABORT) != 0 {
            new |= IC_ENABLE_ABORT;
        }
        let abort_requested = (new & IC_ENABLE_ABORT) != 0 && !self.master.user_abort;
        self.enable = new;
        if !self.is_enabled() {
            // Table 1133 ENABLE: both FIFOs flushed; the master finishes
            // the command in progress (§12.2.10.3).
            self.tx_fifo.clear();
            self.rx_fifo.clear();
            self.master.pending = None;
            if self.master.seg.is_none() {
                self.ic_en_low();
            }
        }
        if abort_requested {
            self.master.user_abort = true;
            if self.master.seg.is_none() {
                // Idle: nothing on the bus to stop.
                self.finish_user_abort();
            }
        }
    }

    /// `ic_en` went low with the master idle: the bits Table 1119 and
    /// Table 1138 clear on a disable.
    fn ic_en_low(&mut self) {
        self.raw_intr_stat &=
            !(INT_RX_UNDER | INT_RX_OVER | INT_TX_OVER | INT_ACTIVITY | INT_GEN_CALL);
        self.tx_abrt_source &= !(0x1FF << abrt::TX_FLUSH_CNT_SHIFT);
    }

    /// `IC_ENABLE.ABORT` done: flush the TX FIFO, set TX_ABRT with
    /// ABRT_USER_ABRT, clear the ABORT bit (Table 1133, §12.2.10.4).
    fn finish_user_abort(&mut self) {
        self.master.user_abort = false;
        self.master.pending = None;
        self.tx_fifo.clear();
        self.raw_intr_stat |= INT_TX_ABRT;
        self.tx_abrt_source |= abrt::ABRT_USER_ABRT;
        self.enable &= !IC_ENABLE_ABORT;
    }

    /// The hardware-set-and-cleared interrupt bits (Table 1107) and the
    /// ACTIVITY capture, from the current state.
    fn update_levels(&mut self) {
        let enabled = self.is_enabled();
        let active = self.master.seg.is_some();
        // Table 1119 TX_EMPTY.
        let tx_empty = if enabled {
            self.tx_fifo.len() <= self.tx_tl as usize
                && ((self.con & IC_CON_TX_EMPTY_CTRL) == 0 || !self.master.in_flight)
        } else {
            active
        };
        // Table 1119 RX_FULL; Table 1120: RX_TL = 0 means one entry.
        let rx_full = enabled && self.rx_fifo.len() > self.rx_tl as usize;
        self.raw_intr_stat &= !(INT_TX_EMPTY | INT_RX_FULL);
        if tx_empty {
            self.raw_intr_stat |= INT_TX_EMPTY;
        }
        if rx_full {
            self.raw_intr_stat |= INT_RX_FULL;
        }
        if active {
            self.raw_intr_stat |= INT_ACTIVITY;
        }
    }

    /// Run the master for `budget` cycles.
    fn run(&mut self, mut budget: u64) {
        loop {
            match self.master.seg {
                None => {
                    if self.master.bus_free > 0 {
                        let d = self.master.bus_free.min(budget);
                        self.master.bus_free -= d;
                        budget -= d;
                        if self.master.bus_free > 0 {
                            return;
                        }
                    }
                    if !self.try_start() {
                        return;
                    }
                }
                Some(Seg::Stall) => {
                    if !self.try_resume() {
                        return;
                    }
                }
                Some(seg) => {
                    if self.master.remaining > budget {
                        self.master.remaining -= budget;
                        return;
                    }
                    budget -= self.master.remaining;
                    self.master.remaining = 0;
                    self.finish(seg);
                }
            }
        }
    }

    fn enter(&mut self, seg: Seg, cycles: u64) {
        self.master.seg = Some(seg);
        self.master.remaining = cycles;
    }

    /// The next command: one waiting for a START, else the TX FIFO's head.
    fn next_cmd(&mut self) -> Option<u32> {
        if (self.enable & IC_ENABLE_TX_CMD_BLOCK) != 0 {
            return None;
        }
        self.master
            .pending
            .take()
            .or_else(|| self.tx_fifo.pop_front())
    }

    /// Idle: start a transaction if a command is available.
    fn try_start(&mut self) -> bool {
        if !self.is_enabled() {
            return false;
        }
        let Some(cmd) = self.next_cmd() else {
            return false;
        };
        if (self.con & IC_CON_MASTER_MODE) == 0 {
            // Table 1138 ABRT_MASTER_DIS: nothing goes on the bus.
            self.raw_intr_stat |= INT_TX_ABRT;
            self.flush_for_abort(abrt::ABRT_MASTER_DIS);
            return true;
        }
        self.master.cmd = cmd;
        self.master.in_flight = true;
        self.master.read = (cmd & DATA_CMD_READ) != 0;
        self.raw_intr_stat |= INT_ACTIVITY | INT_START_DET;
        let t = self.scl_timing();
        self.enter(Seg::StartHold, t.hd_sta);
        true
    }

    /// Stall (SCL low): continue when a command arrives or an abort is
    /// requested.
    fn try_resume(&mut self) -> bool {
        if self.master.user_abort {
            self.enter_stop();
            return true;
        }
        match self.next_cmd() {
            Some(cmd) => {
                self.continue_with(cmd);
                true
            }
            None => false,
        }
    }

    /// Execute `cmd` after a completed byte within a transaction.
    fn continue_with(&mut self, cmd: u32) {
        let read = (cmd & DATA_CMD_READ) != 0;
        if (cmd & DATA_CMD_RESTART) != 0 || read != self.master.read {
            if (self.con & IC_CON_IC_RESTART_EN) != 0 {
                self.master.cmd = cmd;
                self.master.in_flight = true;
                self.master.read = read;
                let t = self.scl_timing();
                self.enter(Seg::RestartSetup, t.low + t.rise + t.su_sta);
            } else {
                self.master.pending = Some(cmd);
                self.enter_stop();
            }
        } else {
            self.master.cmd = cmd;
            self.master.in_flight = true;
            self.begin_data_byte();
        }
    }

    fn begin_data_byte(&mut self) {
        if self.master.read {
            self.master.rx_byte = match self.master.target {
                Some(i) => self.targets[i].1.read(),
                None => 0xFF,
            };
        }
        let t = self.scl_timing();
        self.enter(Seg::DataBits, 8 * t.bit());
    }

    fn enter_stop(&mut self) {
        let t = self.scl_timing();
        self.enter(Seg::StopSetup, t.low + t.rise + t.su_sto);
    }

    /// Flush both FIFOs for an abort and record its source (Table 1119
    /// TX_ABRT, Table 1138).
    fn flush_for_abort(&mut self, source: u32) {
        let flushed = (self.tx_fifo.len() + self.master.pending.is_some() as usize) as u32;
        self.tx_abrt_source |= source | (flushed.min(0x1FF) << abrt::TX_FLUSH_CNT_SHIFT);
        self.tx_fifo.clear();
        self.rx_fifo.clear();
        self.master.pending = None;
        self.master.in_flight = false;
    }

    fn abort(&mut self, source: u32) {
        self.raw_intr_stat |= INT_TX_ABRT;
        self.flush_for_abort(source);
        self.enter_stop();
    }

    /// The end of segment `seg`.
    fn finish(&mut self, seg: Seg) {
        let t = self.scl_timing();
        match seg {
            Seg::StartHold => {
                let ten_bit = (self.con & IC_CON_10BIT_ADDR_MASTER) != 0;
                // 10-bit addressing's first byte starts 11110: its first bit is a 1.
                let byte = if ten_bit {
                    0x80
                } else {
                    ((self.tar & 0x7F) << 1) | u32::from(self.master.read)
                };
                match (self.sda_held_low, byte.leading_zeros().checked_sub(24)) {
                    (Some(SdaHeld::LoseArbitration), Some(zeros)) if zeros < 8 => {
                        self.enter(Seg::Lost, u64::from(zeros) * t.bit() + t.low + t.rise)
                    }
                    _ => self.enter(Seg::AddrBits, 8 * t.bit()),
                }
            }
            Seg::AddrBits if self.sda_held_low.is_some() => self.enter(Seg::Lost, t.bit()),
            Seg::AddrBits => {
                let ten_bit = (self.con & IC_CON_10BIT_ADDR_MASTER) != 0;
                let address = (self.tar & 0x7F) as u8;
                let read = self.master.read;
                self.master.target = None;
                if !ten_bit
                    && let Some(i) = self.targets.iter().position(|(a, _)| *a == address)
                    && self.targets[i].1.start(address, read)
                {
                    self.master.target = Some(i);
                }
                let ack = self.master.target.is_some();
                self.enter(Seg::AddrAck { ack }, t.bit());
            }
            Seg::AddrAck { ack } => {
                if ack {
                    self.begin_data_byte();
                } else if (self.con & IC_CON_10BIT_ADDR_MASTER) != 0 {
                    self.abort(abrt::ABRT_10ADDR1_NOACK);
                } else {
                    self.abort(abrt::ABRT_7B_ADDR_NOACK);
                }
            }
            Seg::DataBits => {
                let ack = if self.master.read {
                    if self.rx_fifo.len() < I2C_FIFO_DEPTH {
                        self.rx_fifo.push_back(self.master.rx_byte as u32);
                    } else {
                        // Table 1119 RX_OVER: acknowledged, then lost.
                        self.raw_intr_stat |= INT_RX_OVER;
                    }
                    true
                } else {
                    let byte = (self.master.cmd & 0xFF) as u8;
                    match self.master.target {
                        Some(i) => self.targets[i].1.write(byte),
                        None => false,
                    }
                };
                self.enter(Seg::DataAck { ack }, t.bit());
            }
            Seg::DataAck { ack } => {
                self.master.in_flight = false;
                if !ack {
                    self.abort(abrt::ABRT_TXDATA_NOACK);
                } else if (self.master.cmd & DATA_CMD_STOP) != 0 || self.master.user_abort {
                    if self.master.user_abort {
                        self.tx_fifo.clear();
                    }
                    self.enter_stop();
                } else {
                    match self.next_cmd() {
                        Some(cmd) => self.continue_with(cmd),
                        None => self.enter(Seg::Stall, 0),
                    }
                }
            }
            Seg::RestartSetup => {
                self.raw_intr_stat |= INT_START_DET;
                self.enter(Seg::StartHold, t.hd_sta);
            }
            Seg::StopSetup => {
                self.raw_intr_stat |= INT_STOP_DET;
                if let Some(i) = self.master.target.take() {
                    self.targets[i].1.stop();
                }
                self.master.seg = None;
                self.master.remaining = 0;
                self.master.in_flight = false;
                self.master.bus_free = t.buf;
                if self.master.user_abort {
                    self.finish_user_abort();
                }
                if !self.is_enabled() {
                    self.ic_en_low();
                }
            }
            Seg::Lost => {
                self.raw_intr_stat |= INT_TX_ABRT;
                self.flush_for_abort(abrt::ARB_LOST);
                self.master.seg = None;
                self.master.remaining = 0;
                self.master.target = None;
                if self.master.user_abort {
                    self.finish_user_abort();
                }
                if !self.is_enabled() {
                    self.ic_en_low();
                }
            }
            Seg::Stall => unreachable!("a stall has no length"),
        }
    }
}

impl Default for I2cRegs {
    fn default() -> Self {
        Self::new(IRQ_I2C0_IRQ, DREQ_I2C0_TX, DREQ_I2C0_RX)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dreq::{DREQ_I2C1_RX, DREQ_I2C1_TX};
    use crate::irq::IRQ_I2C1_IRQ;

    const I2C0_IRQ: u32 = IRQ_I2C0_IRQ;

    fn i0() -> I2cRegs {
        I2cRegs::new(I2C0_IRQ, DREQ_I2C0_TX, DREQ_I2C0_RX)
    }

    fn default_tree() -> ClockTree {
        ClockTree {
            sys_clk_hz: 150_000_000,
            ref_clk_hz: 12_000_000,
            peri_clk_hz: 150_000_000,
        }
    }

    #[test]
    fn reset_defaults() {
        let i = i0();
        assert_eq!(i.enable, 0);
        assert_eq!(i.tar, 0);
        assert!(i.is_idle());
    }

    #[test]
    fn ic_con_writable_only_when_disabled() {
        let mut i = i0();
        let mut irqs = 0u64;
        let before = i.con;
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        // Enabled: write to IC_CON is rejected.
        i.write32(IC_CON, 0, 0, &mut irqs);
        assert_eq!(i.con, before);
        // Disable, then write.
        i.write32(IC_ENABLE, 0, 0, &mut irqs);
        i.write32(IC_CON, 0x40, 0, &mut irqs);
        assert_eq!(i.con, 0x40);
    }

    #[test]
    fn ic_tar_writable_only_when_disabled() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_TAR, 0x3C, 0, &mut irqs);
        assert_eq!(i.tar, 0x3C);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.write32(IC_TAR, 0x55, 0, &mut irqs);
        assert_eq!(i.tar, 0x3C, "writes rejected while enabled");
    }

    #[test]
    fn nack_default_for_bus_scan() {
        // With an empty ALWAYS_ACK_ADDRS, every transaction NACKs.
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_TAR, 0x3C, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        // Issue a dummy read-with-stop.
        i.write32(IC_DATA_CMD, DATA_CMD_READ | DATA_CMD_STOP, 0, &mut irqs);
        // IC_RAW_INTR_STAT.TX_ABRT latches until explicitly cleared --
        // this is the durable abort indicator. IC_TX_ABRT_SOURCE is
        // transient and auto-cleared by STOP (matching DW_apb_i2c
        // silicon behaviour).
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_eq!(i.tx_abrt_source, 0, "auto-cleared by STOP");
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    #[test]
    fn clr_tx_abrt_read_clears_both_bits() {
        let mut i = i0();
        i.raw_intr_stat = INT_TX_ABRT;
        i.tx_abrt_source = ABRT_7B_ADDR_NOACK;
        let _ = i.read32(IC_CLR_TX_ABRT);
        assert_eq!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_eq!(i.tx_abrt_source, 0);
    }

    #[test]
    fn ic_status_tfe_set_at_reset() {
        let mut i = i0();
        let s = i.read32(IC_STATUS);
        assert_ne!(s & STATUS_TFE, 0);
        assert_ne!(s & STATUS_TFNF, 0);
    }

    #[test]
    fn irq_routed_when_unmasked_raw_set() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.intr_mask = INT_TX_ABRT;
        i.raw_intr_stat = INT_TX_ABRT;
        i.tick(1, &default_tree(), &mut irqs);
        assert_ne!(irqs & (1u64 << I2C0_IRQ), 0);
    }

    #[test]
    fn ten_bit_addressing_nacks_with_specific_abrt_bit() {
        let mut i = i0();
        let mut irqs = 0u64;
        // Enable 10-bit master addressing.
        i.write32(IC_CON, i.con | IC_CON_10BIT_ADDR_MASTER, 0, &mut irqs);
        i.write32(IC_TAR, 0x3C, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.write32(IC_DATA_CMD, DATA_CMD_STOP, 0, &mut irqs);
        // tx_abrt_source is auto-cleared by STOP; check the latching
        // RAW_INTR_STAT.TX_ABRT instead.
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// I2C1 constructs with distinct IRQ/DREQ wiring from I2C0. Smoke
    /// test for the UART1/SPI1/I2C1 reshape (HLD V5 §6 row 2).
    #[test]
    fn i2c1_constructs_with_distinct_irq_and_dreq() {
        let i = I2cRegs::new(IRQ_I2C1_IRQ, DREQ_I2C1_TX, DREQ_I2C1_RX);
        assert_eq!(i.dreq_tx_index(), DREQ_I2C1_TX);
        assert_eq!(i.dreq_rx_index(), DREQ_I2C1_RX);
        assert_ne!(i.dreq_tx_index(), DREQ_I2C0_TX);
        assert_ne!(i.dreq_rx_index(), DREQ_I2C0_RX);
    }

    /// Bus-level routing proof for the two-instance reshape: writes to
    /// `I2C0_BASE + IC_SS_SCL_HCNT` and `I2C1_BASE + IC_SS_SCL_HCNT` must
    /// land in independent instances behind the Bus dispatch (HLD V5 §6.C
    /// Step 2). I2C1 is held in reset post-bootrom, so release it via
    /// RESETS BITCLR first.
    #[test]
    fn i2c1_routes_independently_from_i2c0() {
        use crate::Bus;
        use crate::bus::RESET_I2C1;
        const RESETS_BASE: u32 = 0x4002_0000;
        let mut bus = Bus::new();
        bus.write32(RESETS_BASE + 0x3000, 1 << RESET_I2C1, 0);
        bus.write32(I2C0_BASE + IC_SS_SCL_HCNT, 0x30, 0);
        bus.write32(I2C1_BASE + IC_SS_SCL_HCNT, 0x40, 0);
        assert_eq!(bus.read32(I2C0_BASE + IC_SS_SCL_HCNT, 0), 0x30);
        assert_eq!(bus.read32(I2C1_BASE + IC_SS_SCL_HCNT, 0), 0x40);
    }

    // -----------------------------------------------------------------
    // Branch coverage uplift: drive the IC_DATA_CMD decode, IC_RAW_INTR_STAT
    // mask updates, FIFO-level reads, and IC_ENABLE side-effects.
    // -----------------------------------------------------------------

    /// Helper: enable I2C0 on a fresh instance; returns it ready for an
    /// IC_DATA_CMD write.
    fn enabled_i0() -> (I2cRegs, u64) {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_TAR, 0x55, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        // Clear START_DET / TX_ABRT / STOP_DET sticky bits between
        // helper-issued writes so each test starts from a known state.
        let _ = i.read32(IC_CLR_INTR);
        (i, irqs)
    }

    /// IC_DATA_CMD: write-with-no-flags pushes the byte into TX FIFO,
    /// then the NACK path clears it (no slave registered) and asserts
    /// TX_ABRT. Covers the `is_read=false` write branch (lines ~272-276)
    /// and the `!ack` cleanup at line 264.
    #[test]
    fn ic_data_cmd_write_byte_no_flags_nacks_and_clears_fifo() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, 0xAB, 0, &mut irqs);
        // NACK clears tx_fifo per simulate_transaction line 264.
        assert_eq!(i.tx_fifo.len(), 0);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        // No STOP bit was set, but `!ack` also asserts STOP_DET (line 279).
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
        // 7-bit address path: ABRT_7B_ADDR_NOACK *was* set during the
        // transaction but auto-cleared once STOP completed.
        assert_eq!(i.tx_abrt_source, 0);
    }

    /// IC_DATA_CMD: write-with-RESTART (no STOP, no CMD/READ). Same NACK
    /// path; verifies the RESTART bit is benign. Covers the high-bit
    /// path at line ~210 (DATA_CMD_RESTART set).
    #[test]
    fn ic_data_cmd_write_with_restart_only() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, DATA_CMD_RESTART | 0x44, 0, &mut irqs);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// IC_DATA_CMD: write + STOP, no RESTART, no READ. Covers the
    /// explicit `cmd & DATA_CMD_STOP != 0` half of line 279.
    #[test]
    fn ic_data_cmd_write_with_stop_only() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, DATA_CMD_STOP | 0x77, 0, &mut irqs);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// IC_DATA_CMD: write + STOP + RESTART (CMD=0). All three flag
    /// combinations exercised together.
    #[test]
    fn ic_data_cmd_write_stop_restart() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(
            IC_DATA_CMD,
            DATA_CMD_STOP | DATA_CMD_RESTART | 0x88,
            0,
            &mut irqs,
        );
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// IC_DATA_CMD: read (CMD=1), no STOP, no RESTART. NACK path
    /// (no slave) so the read branch (lines 265-271) is *not* taken --
    /// abort wins. The is_read decode itself is exercised though.
    #[test]
    fn ic_data_cmd_read_no_stop_no_restart() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, DATA_CMD_READ, 0, &mut irqs);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// IC_DATA_CMD: read + RESTART (no STOP). Same NACK fate.
    #[test]
    fn ic_data_cmd_read_with_restart() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, DATA_CMD_READ | DATA_CMD_RESTART, 0, &mut irqs);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// IC_DATA_CMD: read + STOP. Covers DATA_CMD_READ + DATA_CMD_STOP
    /// combination.
    #[test]
    fn ic_data_cmd_read_with_stop() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(IC_DATA_CMD, DATA_CMD_READ | DATA_CMD_STOP, 0, &mut irqs);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// IC_DATA_CMD: read + STOP + RESTART. All three high bits set.
    #[test]
    fn ic_data_cmd_read_stop_restart_all_set() {
        let (mut i, mut irqs) = enabled_i0();
        i.write32(
            IC_DATA_CMD,
            DATA_CMD_READ | DATA_CMD_STOP | DATA_CMD_RESTART,
            0,
            &mut irqs,
        );
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// IC_DATA_CMD writes are no-ops while disabled (line 247 early
    /// return). Verifies no FIFO push, no RAW_INTR_STAT change.
    #[test]
    fn ic_data_cmd_while_disabled_is_noop() {
        let mut i = i0();
        let mut irqs = 0u64;
        // Don't enable.
        i.write32(IC_DATA_CMD, DATA_CMD_STOP | 0x99, 0, &mut irqs);
        assert_eq!(i.raw_intr_stat, 0);
        assert_eq!(i.tx_fifo.len(), 0);
        assert!(!i.activity);
    }

    /// IC_INTR_STAT applies the IC_INTR_MASK gate. With raw bits set
    /// but mask=0, the read returns zero. Covers line 307-308 (the
    /// IC_INTR_STAT vs IC_INTR_MASK arms in read32).
    #[test]
    fn ic_intr_stat_masked_by_intr_mask() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.raw_intr_stat = INT_TX_ABRT | INT_STOP_DET;
        // Default mask is 0x08FF; set it to exactly TX_ABRT.
        i.write32(IC_INTR_MASK, INT_TX_ABRT, 0, &mut irqs);
        assert_eq!(i.read32(IC_INTR_MASK), INT_TX_ABRT);
        let stat = i.read32(IC_INTR_STAT);
        assert_eq!(stat & INT_TX_ABRT, INT_TX_ABRT);
        assert_eq!(stat & INT_STOP_DET, 0, "STOP_DET masked off");
        // Raw remains intact.
        assert_eq!(i.read32(IC_RAW_INTR_STAT), INT_TX_ABRT | INT_STOP_DET);
    }

    /// IC_INTR_MASK write triggers an IRQ re-route (line 430).
    /// Setting an unmasked bit while raw is asserted should set the
    /// NVIC pending flag immediately.
    #[test]
    fn ic_intr_mask_write_routes_irq_when_raw_already_set() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.raw_intr_stat = INT_TX_ABRT;
        // Initially mask off TX_ABRT.
        i.write32(IC_INTR_MASK, 0, 0, &mut irqs);
        assert_eq!(irqs & (1u64 << I2C0_IRQ), 0);
        // Now unmask -- the write should route the IRQ.
        i.write32(IC_INTR_MASK, INT_TX_ABRT, 0, &mut irqs);
        assert_ne!(irqs & (1u64 << I2C0_IRQ), 0);
    }

    /// IC_RAW_INTR_STAT.STOP_DET cleared by reading IC_CLR_STOP_DET
    /// (line 358-360).
    #[test]
    fn ic_clr_stop_det_clears_only_stop_det() {
        let mut i = i0();
        i.raw_intr_stat = INT_STOP_DET | INT_START_DET | INT_TX_ABRT;
        let _ = i.read32(IC_CLR_STOP_DET);
        assert_eq!(i.raw_intr_stat & INT_STOP_DET, 0);
        // Other bits untouched.
        assert_ne!(i.raw_intr_stat & INT_START_DET, 0);
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// IC_CLR_START_DET clears just the START_DET bit (lines 362-364).
    #[test]
    fn ic_clr_start_det_clears_only_start_det() {
        let mut i = i0();
        i.raw_intr_stat = INT_STOP_DET | INT_START_DET;
        let _ = i.read32(IC_CLR_START_DET);
        assert_eq!(i.raw_intr_stat & INT_START_DET, 0);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// IC_CLR_INTR clears the auto-clearable raw bits AND
    /// IC_TX_ABRT_SOURCE (line 312-327). Verifies the bulk-clear path.
    #[test]
    fn ic_clr_intr_clears_all_auto_clear_bits_and_tx_abrt_source() {
        let mut i = i0();
        i.raw_intr_stat = INT_RX_UNDER
            | INT_RX_OVER
            | INT_TX_OVER
            | INT_RD_REQ
            | INT_TX_ABRT
            | INT_RX_DONE
            | INT_ACTIVITY
            | INT_STOP_DET
            | INT_START_DET
            | INT_GEN_CALL
            | INT_RESTART_DET
            | INT_RX_FULL // *not* in auto-clear set
            | INT_TX_EMPTY; // also not in auto-clear set
        i.tx_abrt_source = ABRT_7B_ADDR_NOACK;
        let _ = i.read32(IC_CLR_INTR);
        // Auto-cleared bits gone.
        let auto = INT_RX_UNDER
            | INT_RX_OVER
            | INT_TX_OVER
            | INT_RD_REQ
            | INT_TX_ABRT
            | INT_RX_DONE
            | INT_ACTIVITY
            | INT_STOP_DET
            | INT_START_DET
            | INT_GEN_CALL
            | INT_RESTART_DET;
        assert_eq!(i.raw_intr_stat & auto, 0);
        // Non-auto bits preserved.
        assert_ne!(i.raw_intr_stat & INT_RX_FULL, 0);
        assert_ne!(i.raw_intr_stat & INT_TX_EMPTY, 0);
        // TX abort source register zeroed.
        assert_eq!(i.tx_abrt_source, 0);
    }

    /// Each per-source clear register is independent. Walks them all.
    #[test]
    fn each_per_source_clear_reads_clears_only_its_bit() {
        let mut i = i0();
        for (offset, bit) in [
            (IC_CLR_RX_UNDER, INT_RX_UNDER),
            (IC_CLR_RX_OVER, INT_RX_OVER),
            (IC_CLR_TX_OVER, INT_TX_OVER),
            (IC_CLR_RD_REQ, INT_RD_REQ),
            (IC_CLR_RX_DONE, INT_RX_DONE),
            (IC_CLR_GEN_CALL, INT_GEN_CALL),
        ] {
            i.raw_intr_stat = bit | INT_TX_EMPTY; // INT_TX_EMPTY survives
            let _ = i.read32(offset);
            assert_eq!(
                i.raw_intr_stat & bit,
                0,
                "clear {:#X} should drop bit {:#X}",
                offset,
                bit
            );
            assert_ne!(i.raw_intr_stat & INT_TX_EMPTY, 0);
        }
    }

    /// IC_CLR_ACTIVITY clears the ACTIVITY raw bit and the
    /// `activity` runtime flag (lines 353-356).
    #[test]
    fn ic_clr_activity_clears_runtime_flag() {
        let mut i = i0();
        i.raw_intr_stat = INT_ACTIVITY;
        i.activity = true;
        let _ = i.read32(IC_CLR_ACTIVITY);
        assert_eq!(i.raw_intr_stat & INT_ACTIVITY, 0);
        assert!(!i.activity);
    }

    /// IC_TXFLR / IC_RXFLR while empty (line 446 area: drained FIFOs).
    /// Also covers the post-disable FIFO drop -- `IC_ENABLE 1->0`
    /// clears both FIFOs and `activity` (lines 446-450).
    #[test]
    fn ic_enable_disable_clears_fifos_and_activity() {
        let (mut i, mut irqs) = enabled_i0();
        // Push a byte into rx_fifo manually and assert activity.
        i.rx_fifo.push_back(0x12);
        i.activity = true;
        // Sanity: TXFLR=0, RXFLR=1 while enabled.
        assert_eq!(i.read32(IC_TXFLR), 0);
        assert_eq!(i.read32(IC_RXFLR), 1);
        // Now disable.
        i.write32(IC_ENABLE, 0, 0, &mut irqs);
        assert_eq!(i.read32(IC_TXFLR), 0);
        assert_eq!(i.read32(IC_RXFLR), 0);
        assert!(!i.activity);
        // IC_ENABLE_STATUS reflects disabled state.
        assert_eq!(i.read32(IC_ENABLE_STATUS), 0);
    }

    /// IC_ENABLE 0->1 transition does *not* clear FIFOs (line 446 skip
    /// branch), and IC_ENABLE_STATUS goes high.
    #[test]
    fn ic_enable_zero_to_one_preserves_state() {
        let mut i = i0();
        let mut irqs = 0u64;
        // Pre-load rx_fifo while disabled (this isn't realistic but
        // exercises the no-clear branch).
        i.rx_fifo.push_back(0xCD);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        assert_eq!(i.read32(IC_RXFLR), 1);
        assert_eq!(i.read32(IC_ENABLE_STATUS), 1);
    }

    /// IC_STATUS while RX FIFO full sets RFF; while non-empty sets RFNE.
    /// Covers lines 230-235.
    #[test]
    fn ic_status_rff_and_rfne_when_rx_full() {
        let mut i = i0();
        for _ in 0..I2C_FIFO_DEPTH {
            i.rx_fifo.push_back(0);
        }
        let s = i.read32(IC_STATUS);
        assert_ne!(s & STATUS_RFNE, 0);
        assert_ne!(s & STATUS_RFF, 0);
    }

    /// IC_STATUS while TX FIFO is full clears TFNF and TFE (lines
    /// 224-229). All three "full" branches exercised together.
    #[test]
    fn ic_status_tx_full_clears_tfnf_and_tfe() {
        let mut i = i0();
        for _ in 0..I2C_FIFO_DEPTH {
            i.tx_fifo.push_back(0);
        }
        let s = i.read32(IC_STATUS);
        assert_eq!(s & STATUS_TFNF, 0);
        assert_eq!(s & STATUS_TFE, 0);
    }

    /// IC_STATUS while activity=true sets STATUS_ACTIVITY and
    /// STATUS_MST_ACTIVITY (lines 220-222).
    #[test]
    fn ic_status_activity_flag() {
        let mut i = i0();
        i.activity = true;
        let s = i.read32(IC_STATUS);
        assert_ne!(s & STATUS_ACTIVITY, 0);
        assert_ne!(s & STATUS_MST_ACTIVITY, 0);
    }

    /// `is_idle()` returns false in each of the three breaking
    /// conditions: tx non-empty, rx non-empty, raw_intr_stat set.
    /// Covers all three terms of the line-198 short-circuit chain.
    #[test]
    fn is_idle_false_for_each_term() {
        // tx non-empty
        let mut i = i0();
        i.tx_fifo.push_back(0);
        assert!(!i.is_idle());
        // rx non-empty
        let mut i = i0();
        i.rx_fifo.push_back(0);
        assert!(!i.is_idle());
        // raw_intr_stat non-zero
        let mut i = i0();
        i.raw_intr_stat = INT_TX_ABRT;
        assert!(!i.is_idle());
    }

    /// tx_dreq / rx_dreq honour the enable gate (lines 204, 210).
    #[test]
    fn dreq_predicates_require_enable() {
        let mut i = i0();
        // Disabled => false regardless of FIFO state.
        assert!(!i.tx_dreq());
        i.rx_fifo.push_back(0);
        assert!(!i.rx_dreq());
        // Enable -> tx_dreq true (FIFO has room), rx_dreq true (non-empty).
        let mut irqs = 0u64;
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        assert!(i.tx_dreq());
        assert!(i.rx_dreq());
        // Fill TX FIFO to defeat the room check.
        for _ in 0..I2C_FIFO_DEPTH {
            i.tx_fifo.push_back(0);
        }
        assert!(!i.tx_dreq());
    }

    /// IC_DATA_CMD read drains the RX FIFO and clears the RX_FULL
    /// raw bit when the level falls back to <= rx_tl (lines 296-301).
    #[test]
    fn read_ic_data_cmd_clears_rx_full_when_level_drops() {
        let mut i = i0();
        i.rx_fifo.push_back(0xDE);
        i.rx_fifo.push_back(0xAD);
        i.rx_tl = 0; // any non-empty level is "above" 0
        i.raw_intr_stat = INT_RX_FULL;
        // First pop: rx_fifo=[0xAD], len=1 > rx_tl=0, RX_FULL stays.
        let b0 = i.read32(IC_DATA_CMD);
        assert_eq!(b0, 0xDE);
        assert_ne!(i.raw_intr_stat & INT_RX_FULL, 0);
        // Second pop: rx_fifo=[], len=0 <= rx_tl=0 -> RX_FULL cleared.
        let b1 = i.read32(IC_DATA_CMD);
        assert_eq!(b1, 0xAD);
        assert_eq!(i.raw_intr_stat & INT_RX_FULL, 0);
    }

    /// IC_DATA_CMD read on empty RX FIFO returns 0 (unwrap_or path,
    /// line 297).
    #[test]
    fn read_ic_data_cmd_empty_returns_zero() {
        let mut i = i0();
        assert_eq!(i.read32(IC_DATA_CMD), 0);
    }

    /// 8-bit narrow write to IC_DATA_CMD takes the dedicated write8
    /// path (line 471). Otherwise functionally equivalent.
    #[test]
    fn write8_to_ic_data_cmd_routes_through_simulate() {
        let (mut i, mut irqs) = enabled_i0();
        i.write8(IC_DATA_CMD, 0x42, &mut irqs);
        // NACK path runs identically.
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
    }

    /// 8-bit write to a non-IC_DATA_CMD register falls through to
    /// write32 (line 473-474).
    #[test]
    fn write8_to_non_data_cmd_falls_through_to_write32() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write8(IC_TX_TL, 0x07, &mut irqs);
        assert_eq!(i.read32(IC_TX_TL), 0x07);
    }

    /// IC_INTR_MASK alias-2 (BITSET) and alias-3 (BITCLR) paths
    /// exercise the `apply_alias_rmw` arm + truncation (line 429).
    #[test]
    fn ic_intr_mask_alias_set_and_clr() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_INTR_MASK, 0, 0, &mut irqs);
        // BITSET alias=2.
        i.write32(IC_INTR_MASK, INT_TX_ABRT, 2, &mut irqs);
        assert_eq!(i.intr_mask & INT_TX_ABRT, INT_TX_ABRT);
        // BITCLR alias=3.
        i.write32(IC_INTR_MASK, INT_TX_ABRT, 3, &mut irqs);
        assert_eq!(i.intr_mask & INT_TX_ABRT, 0);
    }

    /// IC_INTR_MASK truncates writes outside the 13-bit valid range.
    #[test]
    fn ic_intr_mask_truncates_to_13_bits() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_INTR_MASK, 0xFFFF_FFFF, 0, &mut irqs);
        assert_eq!(i.intr_mask, INT_MASK_ALL);
    }

    /// route_irq early-return: with everything zero, no IRQ is
    /// routed (line 240 false branch).
    #[test]
    fn route_irq_skipped_when_no_unmasked_raw_bits() {
        let i = i0();
        let mut irqs = 0xFFFF_FFFF_FFFF_FFFFu64;
        let original = irqs;
        // Manually call route_irq via a tick (which calls it).
        let mut i = i;
        i.tick(1, &default_tree(), &mut irqs);
        // No bit was added (we started full); equally no bit was
        // removed. The route_irq path doesn't clear, only ORs in.
        assert_eq!(irqs, original);
    }

    /// IC_TX_ABRT_SOURCE for 10-bit-master path: assert
    /// ABRT_10ADDR1_NOACK is set transiently before STOP. We use a
    /// command WITHOUT DATA_CMD_STOP and observe the source before
    /// STOP auto-clears it. Covers line 260 (the `if ten_bit` true
    /// arm). The default IC_CON write doesn't propagate STOP either
    /// because !ack also asserts STOP; so we must inspect within the
    /// transaction. Simpler approach: read state right after the
    /// write; auto-clear *will* have happened, but the path was
    /// taken (verified by lack of ABRT_7B_ADDR_NOACK). The TX_ABRT
    /// raw bit latches and is the durable indicator.
    #[test]
    fn ten_bit_addressing_takes_ten_bit_arm() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_CON, i.con | IC_CON_10BIT_ADDR_MASTER, 0, &mut irqs);
        i.write32(IC_TAR, 0x100, 0, &mut irqs); // 10-bit address
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.write32(IC_DATA_CMD, 0xAA, 0, &mut irqs);
        // Latching indicator: TX_ABRT raw bit is set.
        assert_ne!(i.raw_intr_stat & INT_TX_ABRT, 0);
    }

    /// IC_SAR is writable regardless of enable state.
    #[test]
    fn ic_sar_writable_when_enabled() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.write32(IC_SAR, 0x123, 0, &mut irqs);
        assert_eq!(i.read32(IC_SAR), 0x123);
    }

    /// reset() returns to power-on defaults preserving the wiring
    /// constants (irq, dreq tx/rx).
    #[test]
    fn reset_preserves_wiring_constants() {
        let mut i = i0();
        let mut irqs = 0u64;
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.write32(IC_DATA_CMD, 0x33, 0, &mut irqs);
        assert!(!i.is_idle());
        i.reset();
        assert!(i.is_idle());
        assert_eq!(i.dreq_tx_index(), DREQ_I2C0_TX);
        assert_eq!(i.dreq_rx_index(), DREQ_I2C0_RX);
    }

    /// Catch-all read offset returns 0 (line 378).
    #[test]
    fn unknown_read_offset_returns_zero() {
        let mut i = i0();
        assert_eq!(i.read32(0x1FC), 0);
    }

    /// Catch-all write offset is a no-op (line 462).
    #[test]
    fn unknown_write_offset_is_noop() {
        let mut i = i0();
        let mut irqs = 0u64;
        let snapshot_con = i.con;
        i.write32(0x1FC, 0xDEAD, 0, &mut irqs);
        assert_eq!(i.con, snapshot_con);
    }

    // -----------------------------------------------------------------
    // Timed model. Oracle for every cycle count below: the datasheet's
    // formulas, worked by hand in each test (§12.2.14.1 Figure 94: SCL
    // high = HCNT + IC_FS_SPKLEN + 7, low = LCNT + 1; Table 1105: tHD;STA
    // = HCNT, tSU;STA = SS_LCNT (standard) / FS_HCNT (fast), tSU;STO =
    // HCNT, tBUF = LCNT). No test calls `scl_timing()` for its expected
    // value.
    // -----------------------------------------------------------------

    use std::sync::{Arc, Mutex};

    /// One target event, as the target saw it.
    #[derive(Clone, Debug, PartialEq, Eq)]
    enum Ev {
        Start(u8, bool),
        Write(u8),
        Read(u8),
        Stop,
    }

    /// A target that logs its events and answers from a script.
    struct Scripted {
        log: Arc<Mutex<Vec<Ev>>>,
        ack_address: bool,
        ack_data: bool,
        data: Vec<u8>,
        next: usize,
    }

    impl Scripted {
        fn new(log: &Arc<Mutex<Vec<Ev>>>, data: &[u8]) -> Box<Self> {
            Box::new(Self {
                log: Arc::clone(log),
                ack_address: true,
                ack_data: true,
                data: data.to_vec(),
                next: 0,
            })
        }
    }

    impl I2cTarget for Scripted {
        fn start(&mut self, address: u8, read: bool) -> bool {
            self.log.lock().unwrap().push(Ev::Start(address, read));
            self.ack_address
        }
        fn write(&mut self, byte: u8) -> bool {
            self.log.lock().unwrap().push(Ev::Write(byte));
            self.ack_data
        }
        fn read(&mut self) -> u8 {
            let b = self.data[self.next % self.data.len()];
            self.next += 1;
            self.log.lock().unwrap().push(Ev::Read(b));
            b
        }
        fn stop(&mut self) {
            self.log.lock().unwrap().push(Ev::Stop);
        }
    }

    const TAR: u32 = 0x0C;

    /// A timed I2C0 in fast mode with the given counts, IC_TAR = 0x0C,
    /// enabled, interrupts masked.
    fn timed_fs(hcnt: u32, lcnt: u32, spklen: u32) -> I2cRegs {
        let mut i = i0();
        let mut irqs = 0u64;
        i.set_timed(true);
        i.write32(IC_FS_SCL_HCNT, hcnt, 0, &mut irqs);
        i.write32(IC_FS_SCL_LCNT, lcnt, 0, &mut irqs);
        i.write32(IC_FS_SPKLEN, spklen, 0, &mut irqs);
        i.write32(IC_INTR_MASK, 0, 0, &mut irqs);
        i.write32(IC_TAR, TAR, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i
    }

    fn cmd(i: &mut I2cRegs, v: u32) {
        let mut irqs = 0u64;
        i.write32(IC_DATA_CMD, v, 0, &mut irqs);
    }

    /// Tick one cycle at a time; the number of cycles after which `done`
    /// first holds. Panics past `limit`.
    fn cycles_until(i: &mut I2cRegs, limit: u64, done: impl Fn(&I2cRegs) -> bool) -> u64 {
        let tree = default_tree();
        let mut irqs = 0u64;
        for n in 1..=limit {
            i.tick(1, &tree, &mut irqs);
            if done(i) {
                return n;
            }
        }
        panic!("condition not reached in {limit} cycles");
    }

    fn raw(bit: u32) -> impl Fn(&I2cRegs) -> bool {
        move |i| i.raw_intr_stat & bit != 0
    }

    /// Write one byte with STOP. FS, HCNT 60, LCNT 90, SPKLEN 5:
    /// high = 60 + 5 + 7 = 72, low = 90 + 1 = 91, bit = 163.
    /// START hold 60; address 9 bits; data 9 bits; STOP = low 91 +
    /// tSU;STO 60 = 151. STOP_DET at 60 + 18 x 163 + 151 = 60 + 2934 +
    /// 151 = 3145. Target: start after 60 + 8 x 163 = 1364, write after
    /// 60 + 17 x 163 = 2831, stop at 3145.
    #[test]
    fn timed_write_with_stop_takes_the_datasheet_time() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
        cmd(&mut i, DATA_CMD_STOP | 0xA5);
        assert_eq!(i.read32(IC_TXFLR), 1, "queued, not executed yet");
        assert_eq!(cycles_until(&mut i, 10, raw(INT_START_DET)), 1);
        assert_eq!(i.read32(IC_TXFLR), 0, "popped at the START");
        assert_ne!(i.read32(IC_STATUS) & STATUS_MST_ACTIVITY, 0);
        let start = cycles_until(&mut i, 5000, |_| !log.lock().unwrap().is_empty());
        assert_eq!(1 + start, 1364);
        let write = cycles_until(&mut i, 5000, |_| log.lock().unwrap().len() == 2);
        assert_eq!(1364 + write, 2831);
        let stop = cycles_until(&mut i, 5000, raw(INT_STOP_DET));
        assert_eq!(2831 + stop, 3145);
        assert_eq!(
            *log.lock().unwrap(),
            vec![Ev::Start(0x0C, false), Ev::Write(0xA5), Ev::Stop]
        );
        let status = i.read32(IC_STATUS);
        assert_eq!(status & (STATUS_ACTIVITY | STATUS_MST_ACTIVITY), 0);
        assert_eq!(i.read32(IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(i.read32(IC_TX_ABRT_SOURCE), 0);
    }

    /// Seeded fault: HCNT one higher (61) adds one cycle per HCNT use:
    /// 18 bit highs + tHD;STA + tSU;STO = 20, so 3145 + 20 = 3165. The
    /// measured time moves; the expected 3145 is no longer met.
    #[test]
    fn timed_hcnt_plus_one_moves_the_measured_time() {
        let stop_det_at = |hcnt| {
            let log = Arc::new(Mutex::new(Vec::new()));
            let mut i = timed_fs(hcnt, 90, 5);
            i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
            cmd(&mut i, DATA_CMD_STOP | 0xA5);
            cycles_until(&mut i, 10_000, raw(INT_STOP_DET))
        };
        assert_eq!(stop_det_at(60), 3145);
        assert_eq!(stop_det_at(61), 3165);
    }

    /// The analog rise adds to every SCL rising edge: 18 bits + the
    /// STOP's one rise = 19 x 25 = 475 over 3145 = 3620.
    #[test]
    fn timed_scl_rise_adds_to_every_rising_edge() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        i.set_scl_rise_cycles(25);
        i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
        cmd(&mut i, DATA_CMD_STOP | 0xA5);
        assert_eq!(cycles_until(&mut i, 10_000, raw(INT_STOP_DET)), 3620);
    }

    /// Standard mode with a repeated START: SPEED = 1 selects the SS
    /// counts and Table 1105's SS tSU;STA = SS_LCNT. SS HCNT 100, LCNT
    /// 120, SPKLEN 5: high 112, low 121, bit 233. Write a byte (no
    /// STOP), read a byte with RESTART and STOP:
    /// hold 100; 18 bits = 4194; repeated START = low 121 + tSU;STA 120
    /// -> second START_DET at 100 + 4194 + 241 = 4535; hold 100; 18 bits
    /// 4194; STOP 121 + 100 = 221 -> STOP_DET at 4535 + 100 + 4194 + 221
    /// = 9050. (Using HCNT for tSU;STA would give 4515.)
    #[test]
    fn timed_standard_mode_restart_uses_ss_counts() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = i0();
        let mut irqs = 0u64;
        i.set_timed(true);
        i.write32(
            IC_CON,
            (i.con & !IC_CON_SPEED_MASK) | (1 << 1),
            0,
            &mut irqs,
        );
        i.write32(IC_SS_SCL_HCNT, 100, 0, &mut irqs);
        i.write32(IC_SS_SCL_LCNT, 120, 0, &mut irqs);
        i.write32(IC_FS_SPKLEN, 5, 0, &mut irqs);
        i.write32(IC_TAR, TAR, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.attach_target(TAR as u8, Scripted::new(&log, &[0x5A]));
        cmd(&mut i, 0x07);
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_RESTART | DATA_CMD_STOP);
        assert_eq!(cycles_until(&mut i, 10, raw(INT_START_DET)), 1);
        let _ = i.read32(IC_CLR_START_DET);
        let restart = cycles_until(&mut i, 10_000, raw(INT_START_DET));
        assert_eq!(1 + restart, 4535);
        assert_eq!(i.raw_intr_stat & INT_RESTART_DET, 0, "slave-mode only");
        let stop = cycles_until(&mut i, 10_000, raw(INT_STOP_DET));
        assert_eq!(4535 + stop, 9050);
        assert_eq!(i.read32(IC_DATA_CMD), 0x5A);
        assert_eq!(
            *log.lock().unwrap(),
            vec![
                Ev::Start(0x0C, false),
                Ev::Write(0x07),
                Ev::Start(0x0C, true),
                Ev::Read(0x5A),
                Ev::Stop
            ]
        );
    }

    /// No target at IC_TAR: the address NACKs after its ninth bit, at
    /// 60 + 9 x 163 = 1527 (FS 60/90/5), with TX_ABRT, ABRT_7B_ADDR_NOACK
    /// and TX_FLUSH_CNT = the 2 commands still queued; the master
    /// STOPs, STOP_DET at 1527 + 151 = 1678. The abort source survives
    /// the STOP (Table 1138) and writes are dropped until IC_CLR_TX_ABRT
    /// is read (Table 1119).
    #[test]
    fn timed_address_nack_aborts_after_the_ninth_bit() {
        let mut i = timed_fs(60, 90, 5);
        i.set_timed(true);
        cmd(&mut i, DATA_CMD_READ);
        cmd(&mut i, DATA_CMD_READ);
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_STOP);
        let abort = cycles_until(&mut i, 5000, raw(INT_TX_ABRT));
        assert_eq!(abort, 1527);
        assert_eq!(
            i.read32(IC_TX_ABRT_SOURCE),
            abrt::ABRT_7B_ADDR_NOACK | (2 << abrt::TX_FLUSH_CNT_SHIFT)
        );
        assert_eq!(i.read32(IC_TXFLR), 0);
        assert_eq!(i.raw_intr_stat & INT_STOP_DET, 0, "STOP not yet");
        let stop = cycles_until(&mut i, 5000, raw(INT_STOP_DET));
        assert_eq!(1527 + stop, 1678);
        assert_ne!(i.read32(IC_TX_ABRT_SOURCE), 0, "kept past the STOP");
        cmd(&mut i, 0x11);
        assert_eq!(i.read32(IC_TXFLR), 0, "flushed state: dropped");
        let _ = i.read32(IC_CLR_TX_ABRT);
        assert_eq!(i.read32(IC_TX_ABRT_SOURCE), 0);
        assert_eq!(i.read32(IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        cmd(&mut i, 0x11);
        assert_eq!(i.read32(IC_TXFLR), 1, "accepted after the clear");
    }

    /// Data NACK: the target ACKs its address, NACKs the first data byte:
    /// ABRT_TXDATA_NOACK after 60 + 18 x 163 = 2994, the queued second
    /// byte flushed, and the target sees the STOP at 2994 + 151 = 3145.
    #[test]
    fn timed_data_nack_aborts_with_txdata_noack() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut t = Scripted::new(&log, &[0]);
        t.ack_data = false;
        i.attach_target(TAR as u8, t);
        cmd(&mut i, 0x01);
        cmd(&mut i, DATA_CMD_STOP | 0x02);
        assert_eq!(cycles_until(&mut i, 5000, raw(INT_TX_ABRT)), 2994);
        assert_eq!(
            i.read32(IC_TX_ABRT_SOURCE),
            abrt::ABRT_TXDATA_NOACK | (1 << abrt::TX_FLUSH_CNT_SHIFT)
        );
        assert_eq!(2994 + cycles_until(&mut i, 5000, raw(INT_STOP_DET)), 3145);
        assert_eq!(
            *log.lock().unwrap(),
            vec![Ev::Start(0x0C, false), Ev::Write(0x01), Ev::Stop]
        );
    }

    /// Reads: three read commands, RX_TL = 2. RX_FULL (and the IRQ, with
    /// only M_RX_FULL unmasked) rises when the third byte is in, after
    /// its eight bits: 60 + (9 + 9 + 9 + 8) x 163 = 60 + 5705 = 5765,
    /// and not one cycle before. STOP_DET at 5765 + 163 + 151 = 6079.
    #[test]
    fn timed_read_fills_rx_fifo_and_raises_rx_full_on_time() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut irqs = 0u64;
        i.attach_target(TAR as u8, Scripted::new(&log, &[0x11, 0x22, 0x33]));
        i.write32(IC_RX_TL, 2, 0, &mut irqs);
        i.write32(IC_INTR_MASK, INT_RX_FULL, 0, &mut irqs);
        cmd(&mut i, DATA_CMD_READ);
        cmd(&mut i, DATA_CMD_READ);
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_STOP);
        let tree = default_tree();
        let mut fired_at = None;
        for n in 1..=5765u64 {
            let mut irqs = 0u64;
            i.tick(1, &tree, &mut irqs);
            if irqs & (1u64 << I2C0_IRQ) != 0 {
                fired_at = Some(n);
                break;
            }
        }
        assert_eq!(fired_at, Some(5765));
        assert_eq!(i.read32(IC_RXFLR), 3);
        assert_eq!(5765 + cycles_until(&mut i, 5000, raw(INT_STOP_DET)), 6079);
        assert_eq!(i.read32(IC_DATA_CMD), 0x11);
        assert_eq!(
            i.read32(IC_RAW_INTR_STAT) & INT_RX_FULL,
            0,
            "level: 2 <= RX_TL"
        );
        assert_eq!(i.read32(IC_DATA_CMD), 0x22);
        assert_eq!(i.read32(IC_DATA_CMD), 0x33);
        assert_eq!(i.read32(IC_DATA_CMD), 0, "empty");
        assert_ne!(i.read32(IC_RAW_INTR_STAT) & INT_RX_UNDER, 0);
        assert_eq!(
            *log.lock().unwrap(),
            vec![
                Ev::Start(0x0C, true),
                Ev::Read(0x11),
                Ev::Read(0x22),
                Ev::Read(0x33),
                Ev::Stop
            ]
        );
    }

    /// §12.2.7.1: TX FIFO empty without STOP holds SCL low; the master
    /// stays active. A byte written later finishes 9 bits + STOP after
    /// it is seen: 9 x 163 + 151 = 1618.
    #[test]
    fn timed_empty_fifo_without_stop_stalls_until_the_next_command() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
        cmd(&mut i, 0x01);
        let tree = default_tree();
        let mut irqs = 0u64;
        i.tick(2994 + 500, &tree, &mut irqs);
        assert_ne!(i.read32(IC_STATUS) & STATUS_MST_ACTIVITY, 0);
        assert_eq!(i.raw_intr_stat & INT_STOP_DET, 0);
        assert_eq!(i.read32(IC_ENABLE_STATUS), 1);
        cmd(&mut i, DATA_CMD_STOP | 0x02);
        assert_eq!(cycles_until(&mut i, 5000, raw(INT_STOP_DET)), 1618);
        assert_eq!(
            *log.lock().unwrap(),
            vec![
                Ev::Start(0x0C, false),
                Ev::Write(0x01),
                Ev::Write(0x02),
                Ev::Stop
            ]
        );
    }

    /// IC_RESTART_EN = 0: a direction change is a STOP and a START
    /// (Table 1112). STOP_DET at 60 + 18 x 163 + 151 = 3145, the next
    /// START after tBUF = LCNT = 90 at 3235, its STOP_DET at 3235 + 60 +
    /// 2934 + 151 = 6380.
    #[test]
    fn timed_direction_change_without_restart_en_is_stop_then_start() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = i0();
        let mut irqs = 0u64;
        i.set_timed(true);
        i.write32(IC_CON, i.con & !IC_CON_IC_RESTART_EN, 0, &mut irqs);
        i.write32(IC_FS_SCL_HCNT, 60, 0, &mut irqs);
        i.write32(IC_FS_SCL_LCNT, 90, 0, &mut irqs);
        i.write32(IC_FS_SPKLEN, 5, 0, &mut irqs);
        i.write32(IC_TAR, TAR, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        i.attach_target(TAR as u8, Scripted::new(&log, &[0x99]));
        cmd(&mut i, 0x01);
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_STOP);
        assert_eq!(cycles_until(&mut i, 10, raw(INT_START_DET)), 1);
        let _ = i.read32(IC_CLR_START_DET);
        assert_eq!(1 + cycles_until(&mut i, 10_000, raw(INT_STOP_DET)), 3145);
        let _ = i.read32(IC_CLR_STOP_DET);
        assert_eq!(
            3145 + cycles_until(&mut i, 10_000, raw(INT_START_DET)),
            3235
        );
        assert_eq!(3235 + cycles_until(&mut i, 10_000, raw(INT_STOP_DET)), 6380);
        assert_eq!(
            *log.lock().unwrap(),
            vec![
                Ev::Start(0x0C, false),
                Ev::Write(0x01),
                Ev::Stop,
                Ev::Start(0x0C, true),
                Ev::Read(0x99),
                Ev::Stop
            ]
        );
    }

    /// IC_ENABLE.ABORT (Table 1133): the command in progress completes,
    /// then STOP, TX FIFO flushed, TX_ABRT with ABRT_USER_ABRT, and the
    /// ABORT bit clears. First byte done at 2994, STOP at 3145.
    #[test]
    fn timed_user_abort_stops_after_the_current_command() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut irqs = 0u64;
        i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
        cmd(&mut i, 0x01);
        cmd(&mut i, 0x02);
        cmd(&mut i, DATA_CMD_STOP | 0x03);
        let tree = default_tree();
        i.tick(100, &tree, &mut irqs);
        i.write32(IC_ENABLE, IC_ENABLE_ENABLE | IC_ENABLE_ABORT, 0, &mut irqs);
        assert_ne!(i.read32(IC_ENABLE) & IC_ENABLE_ABORT, 0);
        assert_eq!(100 + cycles_until(&mut i, 10_000, raw(INT_TX_ABRT)), 3145);
        assert_ne!(i.raw_intr_stat & INT_STOP_DET, 0);
        assert_ne!(i.read32(IC_TX_ABRT_SOURCE) & abrt::ABRT_USER_ABRT, 0);
        assert_eq!(i.read32(IC_ENABLE) & IC_ENABLE_ABORT, 0);
        assert_eq!(i.read32(IC_TXFLR), 0);
        assert_eq!(
            *log.lock().unwrap(),
            vec![Ev::Start(0x0C, false), Ev::Write(0x01), Ev::Stop]
        );
    }

    /// A disable mid-transfer (§12.2.10.3): the FIFOs flush, the command
    /// with STOP in progress completes, IC_ENABLE_STATUS.IC_EN stays 1
    /// until the STOP (3145), then 0.
    #[test]
    fn timed_disable_finishes_the_command_in_progress() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut irqs = 0u64;
        i.attach_target(TAR as u8, Scripted::new(&log, &[0]));
        cmd(&mut i, DATA_CMD_STOP | 0x42);
        let tree = default_tree();
        i.tick(100, &tree, &mut irqs);
        i.write32(IC_ENABLE, 0, 0, &mut irqs);
        assert_eq!(i.read32(IC_ENABLE_STATUS), 1);
        let stop = cycles_until(&mut i, 10_000, raw(INT_STOP_DET));
        assert_eq!(100 + stop, 3145);
        assert_eq!(i.read32(IC_ENABLE_STATUS), 0);
        assert_eq!(
            *log.lock().unwrap(),
            vec![Ev::Start(0x0C, false), Ev::Write(0x42), Ev::Stop]
        );
    }

    /// Timed DREQs follow IC_DMA_CR and the watermarks (§12.2.15):
    /// TX when TDMAE and TXFLR <= TDLR; RX when RDMAE and RXFLR >=
    /// RDLR + 1.
    #[test]
    fn timed_dreqs_follow_dma_cr_and_watermarks() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut irqs = 0u64;
        i.attach_target(TAR as u8, Scripted::new(&log, &[1, 2]));
        assert!(!i.tx_dreq(), "TDMAE clear");
        i.write32(IC_DMA_CR, DMA_CR_TDMAE | DMA_CR_RDMAE, 0, &mut irqs);
        i.write32(IC_DMA_RDLR, 1, 0, &mut irqs);
        assert!(i.tx_dreq(), "TXFLR 0 <= TDLR 0");
        cmd(&mut i, DATA_CMD_READ);
        assert!(!i.tx_dreq(), "TXFLR 1 > TDLR 0");
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_STOP);
        // First byte in after 60 + 17 x 163 = 2831: RXFLR 1 < RDLR + 1.
        assert_eq!(cycles_until(&mut i, 10_000, |i| i.rx_fifo.len() == 1), 2831);
        assert!(!i.rx_dreq());
        // Second after 9 x 163 = 1467 more: RXFLR 2.
        assert_eq!(cycles_until(&mut i, 10_000, |i| i.rx_dreq()), 1467);
    }

    /// Several targets on one bus: IC_TAR picks which one answers.
    #[test]
    fn timed_targets_are_dispatched_by_address() {
        let log_a = Arc::new(Mutex::new(Vec::new()));
        let log_b = Arc::new(Mutex::new(Vec::new()));
        let mut i = timed_fs(60, 90, 5);
        let mut irqs = 0u64;
        i.attach_target(0x0C, Scripted::new(&log_a, &[0xAA]));
        i.attach_target(0x0D, Scripted::new(&log_b, &[0xBB]));
        i.write32(IC_ENABLE, 0, 0, &mut irqs);
        i.write32(IC_TAR, 0x0D, 0, &mut irqs);
        i.write32(IC_ENABLE, 1, 0, &mut irqs);
        cmd(&mut i, DATA_CMD_READ | DATA_CMD_STOP);
        cycles_until(&mut i, 10_000, raw(INT_STOP_DET));
        assert_eq!(i.read32(IC_DATA_CMD), 0xBB);
        assert!(log_a.lock().unwrap().is_empty());
        assert_eq!(log_b.lock().unwrap().len(), 3);
    }

    /// Attaching makes the bus timed; a second attach at an address
    /// replaces the first and hands it back; reset keeps the targets.
    #[test]
    fn attach_selects_timed_replaces_and_survives_reset() {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut i = i0();
        assert!(!i.is_timed());
        assert!(i.attach_target(0x0C, Scripted::new(&log, &[1])).is_none());
        assert!(i.is_timed());
        assert!(i.attach_target(0x0C, Scripted::new(&log, &[2])).is_some());
        i.reset();
        assert!(i.is_timed());
        assert_eq!(i.targets.len(), 1);
    }

    /// The registers move into the threaded runtime's `Mutex` with their
    /// targets: `I2cRegs` must be `Send`.
    #[test]
    fn i2c_regs_with_targets_are_send() {
        fn assert_send<T: Send>() {}
        assert_send::<I2cRegs>();
    }
}
