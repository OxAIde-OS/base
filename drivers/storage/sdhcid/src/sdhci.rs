//! SD Host Controller (SDHCI) and SD card protocol, PIO. Waits for
//! controller status poll briefly, then sleep on the interrupt.
//!
//! Register layout and command flow from the SD Association's "SD Host
//! Controller Simplified Specification" (v3.00+) and "Physical Layer
//! Simplified Specification". Works on standard SDHCI 3.0 hosts such as the
//! Arasan 8.9a (Zynq UltraScale+) and the BCM2711 emmc2.

use std::cell::{Cell, RefCell};
use std::fs::File;
use std::io::{Read, Write};
use std::ptr;
use std::thread;
use std::time::{Duration, Instant};

use common::dma::Dma;
use driver_block::{Disk, PhysAddr};
use syscall::{Error, Result, EINVAL, EIO, ENODEV, EOPNOTSUPP, ETIMEDOUT};

use crate::barrier::{dma_rmb, dma_wmb, wmb};

// Registers
const BLOCK_SIZE: usize = 0x04; // u16
const BLOCK_COUNT: usize = 0x06; // u16
const ARGUMENT: usize = 0x08; // u32
const TRANSFER_MODE: usize = 0x0C; // u16, written with COMMAND as one u32
const RESPONSE: usize = 0x10; // 4 x u32
const BUFFER: usize = 0x20; // u32
const PRESENT_STATE: usize = 0x24; // u32
const HOST_CONTROL1: usize = 0x28; // u8
const POWER_CONTROL: usize = 0x29; // u8
const CLOCK_CONTROL: usize = 0x2C; // u16
const TIMEOUT_CONTROL: usize = 0x2E; // u8
const SOFTWARE_RESET: usize = 0x2F; // u8
const INT_STATUS: usize = 0x30; // u32: normal (low) + error (high)
const INT_STATUS_ENABLE: usize = 0x34; // u32
const INT_SIGNAL_ENABLE: usize = 0x38; // u32
const CAPABILITIES: usize = 0x40; // u32 (low half)
const ESDHC_WML: usize = 0x44; // u32 (watermark level on FSL eSDHC)
const ADMA_ERROR_STATUS: usize = 0x54; // u8
const ADMA_SYS_ADDR: usize = 0x58; // u32 (low half)
const ADMA_SYS_ADDR_HI: usize = 0x5C; // u32 (high half)
const ESDHC_HOST_VERSION: usize = 0xFC; // u32 (HOSTVER on FSL eSDHC)
const HOST_VERSION: usize = 0xFE; // u16
const ESDHC_DCR: usize = 0x40C; // u32 (DMA control / snoop on FSL eSDHC)

// PRESENT_STATE
const CMD_INHIBIT: u32 = 1 << 0;
const DAT_INHIBIT: u32 = 1 << 1;
const ESDHC_PRSSTAT_SDSTB: u32 = 1 << 3;
const ESDHC_PRSSTAT_DAT0: u32 = 1 << 24;
const PRSTATE_BWEN: u32 = 1 << 10;
const PRSTATE_BREN: u32 = 1 << 11;
const CARD_INSERTED: u32 = 1 << 16;

// NXP/Freescale eSDHC specifics
const ESDHC_PROCTL_EMODE_LE: u32 = 1 << 5;
const ESDHC_PROCTL_DTW_4BIT: u32 = 1 << 1;
const ESDHC_PROCTL_DTW_MASK: u32 = 0b11 << 1;
const ESDHC_SYSCTL_SDCLKEN: u32 = 1 << 3;
const ESDHC_SYSCTL_INITA: u32 = 1 << 27;
const ESDHC_SYSCTL_DTOCV_DEFAULT: u32 = 0xE << 16;
const ESDHC_DCR_SNOOP: u32 = 1 << 6;
/// Watermark words per PIO FIFO fill/drain cycle (16 words = 64 bytes).
const ESDHC_WML_WORDS: usize = 16;
const ESDHC_INT_ERROR_MASK: u32 = 0x117F_0000;

// INT_STATUS
const INT_CMD_COMPLETE: u32 = 1 << 0;
const INT_XFER_COMPLETE: u32 = 1 << 1;
const INT_BUF_WRITE_READY: u32 = 1 << 4;
const INT_BUF_READ_READY: u32 = 1 << 5;
const INT_ERROR: u32 = 1 << 15;
/// Interrupts signalled to the CPU: the completions the driver waits for and
/// the standard error bits (16-25). Card insert/remove stay status-only.
const INT_SIGNALS: u32 =
    INT_CMD_COMPLETE | INT_XFER_COMPLETE | INT_BUF_WRITE_READY | INT_BUF_READ_READY | 0x03FF_0000;
/// How long a wait polls before it sleeps on the interrupt. Covers command
/// responses and a block's buffer at 50 MHz (~22 us), where an interrupt
/// round trip through userspace would cost more than it saves.
const POLL_BEFORE_IRQ: Duration = Duration::from_micros(200);

// SOFTWARE_RESET
const RESET_ALL: u8 = 1 << 0;
const RESET_CMD: u8 = 1 << 1;
const RESET_DAT: u8 = 1 << 2;

// CLOCK_CONTROL
const CLK_INTERNAL_EN: u16 = 1 << 0;
const CLK_INTERNAL_STABLE: u16 = 1 << 1;
const CLK_SD_EN: u16 = 1 << 2;

// HOST_CONTROL1 (0x28) DMA Select
const HOST_CTRL_DMA_MASK: u8 = 0b11 << 3;
const HOST_CTRL_DMA_32BIT: u8 = 0b10 << 3;
const HOST_CTRL_DMA_64BIT: u8 = 0b11 << 3;

// CAPABILITIES (0x40)
const CAPS_ADMA2: u32 = 1 << 19;
const CAPS_HIGH_SPEED: u32 = 1 << 21;
const CAPS_64BIT: u32 = 1 << 28;

// TRANSFER_MODE
const XFER_DMA_EN: u16 = 1 << 0;
const XFER_BLOCK_COUNT_EN: u16 = 1 << 1;
const XFER_AUTO_CMD12: u16 = 1 << 2;
const XFER_READ: u16 = 1 << 4;
const XFER_MULTI: u16 = 1 << 5;

// ADMA2 Descriptor attributes
const ADMA2_VALID: u16 = 1 << 0;
const ADMA2_END: u16 = 1 << 1;
#[allow(dead_code)]
const ADMA2_INT: u16 = 1 << 2;
const ADMA2_ACT_TRAN: u16 = 2 << 4;
#[allow(dead_code)]
const ADMA2_ACT_LINK: u16 = 3 << 4;

/// 32-bit ADMA2 Descriptor (64 bits, 8 bytes).
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Adma2Desc32 {
    pub attr: u16,
    pub len: u16,
    pub addr: u32,
}

impl Adma2Desc32 {
    pub fn set(&mut self, attr: u16, len: u16, addr: u32) {
        self.attr = attr.to_le();
        self.len = len.to_le();
        self.addr = addr.to_le();
    }
}

/// 64-bit ADMA2 Descriptor (96 bits, 12 bytes per SDHCI 3.0).
#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Adma2Desc64 {
    pub attr: u16,
    pub len: u16,
    pub addr_lo: u32,
    pub addr_hi: u32,
}

impl Adma2Desc64 {
    pub fn set(&mut self, attr: u16, len: u16, addr: u64) {
        self.attr = attr.to_le();
        self.len = len.to_le();
        self.addr_lo = (addr as u32).to_le();
        self.addr_hi = ((addr >> 32) as u32).to_le();
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DmaMode {
    Adma32,
    Adma64,
}

impl DmaMode {
    pub fn name(self) -> &'static str {
        match self {
            DmaMode::Adma32 => "ADMA2 (32-bit)",
            DmaMode::Adma64 => "ADMA2 (64-bit)",
        }
    }
    pub fn select_bits(self) -> u8 {
        match self {
            DmaMode::Adma32 => HOST_CTRL_DMA_32BIT,
            DmaMode::Adma64 => HOST_CTRL_DMA_64BIT,
        }
    }
}

pub struct AdmaState {
    pub mode: DmaMode,
    pub desc32: Option<Dma<[Adma2Desc32; 1]>>,
    pub desc64: Option<Dma<[Adma2Desc64; 1]>>,
    pub buf: Dma<[u8; MAX_BLOCKS * BLOCK]>,
}

impl AdmaState {
    pub fn new(mode: DmaMode) -> Result<Self> {
        let (desc32, desc64) = match mode {
            DmaMode::Adma32 => {
                let d: Dma<[Adma2Desc32; 1]> = unsafe {
                    Dma::zeroed()
                        .map_err(|e| {
                            log::warn!("sdhcid: failed to allocate 32-bit ADMA2 descriptor: {e}");
                            Error::new(EIO)
                        })?
                        .assume_init()
                };
                (Some(d), None)
            }
            DmaMode::Adma64 => {
                let d: Dma<[Adma2Desc64; 1]> = unsafe {
                    Dma::zeroed()
                        .map_err(|e| {
                            log::warn!("sdhcid: failed to allocate 64-bit ADMA2 descriptor: {e}");
                            Error::new(EIO)
                        })?
                        .assume_init()
                };
                (None, Some(d))
            }
        };

        let buf: Dma<[u8; MAX_BLOCKS * BLOCK]> = unsafe {
            Dma::zeroed()
                .map_err(|e| {
                    log::warn!("sdhcid: failed to allocate DMA data buffer: {e}");
                    Error::new(EIO)
                })?
                .assume_init()
        };

        Ok(Self {
            mode,
            desc32,
            desc64,
            buf,
        })
    }
}

// COMMAND response/check bits
#[derive(Clone, Copy)]
enum Resp {
    None,
    R1,  // 48 bits, CRC + index (also R6, R7)
    R1b, // 48 bits with busy
    R2,  // 136 bits, CRC
    R3,  // 48 bits, no CRC/index (OCR)
}

impl Resp {
    fn bits(self) -> u16 {
        match self {
            Resp::None => 0,
            Resp::R1 => 0x02 | 0x08 | 0x10,
            Resp::R1b => 0x03 | 0x08 | 0x10,
            Resp::R2 => 0x01 | 0x08,
            Resp::R3 => 0x02,
        }
    }
}

const CMD_DATA_PRESENT: u16 = 1 << 5;

const BLOCK: usize = 512;
/// Blocks per read/write command (keeps a request's PIO loop short).
const MAX_BLOCKS: usize = 128;

/// The controller's interrupt line plus a timer, so a wait can sleep with a
/// deadline.
pub struct IrqWait {
    irq: File,
    timer: File,
    queue: event::RawEventQueue,
}

impl IrqWait {
    /// Opens everything up front: the driver later enters the null namespace.
    pub fn new(irq: File) -> std::io::Result<Self> {
        use std::os::fd::AsRawFd;
        let timer = File::options()
            .read(true)
            .write(true)
            .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))?;
        let queue = event::RawEventQueue::new()?;
        queue.subscribe(irq.as_raw_fd() as usize, 0, event::EventFlags::READ)?;
        queue.subscribe(timer.as_raw_fd() as usize, 1, event::EventFlags::READ)?;
        Ok(Self { irq, timer, queue })
    }

    /// Wake up no later than `after` from now (stale wake-ups are harmless).
    fn arm(&mut self, after: Duration) {
        let mut ts = syscall::TimeSpec::default();
        let size = core::mem::size_of::<syscall::TimeSpec>();
        let buf = unsafe { core::slice::from_raw_parts_mut(&mut ts as *mut _ as *mut u8, size) };
        if self.timer.read(buf).is_err() {
            return;
        }
        let nsec = ts.tv_nsec as i64 + after.subsec_nanos() as i64;
        ts.tv_sec += after.as_secs() as i64 + nsec / 1_000_000_000;
        ts.tv_nsec = (nsec % 1_000_000_000) as i32;
        let out = unsafe { core::slice::from_raw_parts(&ts as *const _ as *const u8, size) };
        let _ = self.timer.write(out);
    }

    /// Sleep until the interrupt or the timer fires; unmask the interrupt.
    fn sleep(&mut self) {
        let _ = self.queue.next_event();
        let mut count = [0u8; 8];
        if matches!(self.irq.read(&mut count), Ok(8)) {
            let _ = self.irq.write(&count);
        }
    }
}

pub struct Sdhci {
    irq: Option<RefCell<IrqWait>>,
    base: *mut u8,
    base_clock: u32,
    version: u16,
    rca: u32,
    /// SDHC/SDXC: block addressing (else byte addressing).
    high_capacity: bool,
    blocks: u64,
    dma: Option<AdmaState>,
    quirk_32bit: bool,
    quirk_write_delay: bool,
    is_esdhc: bool,
    esdhc_be: bool,
    shadow_blksz_and_count: Cell<u32>,
    need_update_blk: Cell<bool>,
    shadow_cmd_and_mode: Cell<u32>,
    func_block_sizes: [u16; 8],
}

unsafe impl Send for Sdhci {}

impl Sdhci {
    #[allow(dead_code)]
    pub fn is_quirk_32bit(&self) -> bool {
        self.quirk_32bit
    }

    #[allow(dead_code)]
    pub fn set_quirk_32bit(&mut self, quirk: bool) {
        self.quirk_32bit = quirk;
    }

    pub fn set_func_block_size(&mut self, function: u32, size: u16) -> Result<()> {
        let reg_base = if function == 0 { 0x10 } else { function * 0x100 + 0x10 };
        self.cmd52_write(0, reg_base, (size & 0xFF) as u8)?;
        self.cmd52_write(0, reg_base + 1, ((size >> 8) & 0xFF) as u8)?;
        let r_lsb = self.cmd52_read(0, reg_base).unwrap_or(0xFF);
        let r_msb = self.cmd52_read(0, reg_base + 1).unwrap_or(0xFF);
        let r_size = (r_msb as u16) << 8 | (r_lsb as u16);
        if (function as usize) < self.func_block_sizes.len() {
            self.func_block_sizes[function as usize] = size;
        }
        log::info!(
            "sdhcid: SDIO fn {function} block size: wrote {size}, readback {r_size} (FBR {reg_base:#x}={r_lsb:#04x}, {:#x}={r_msb:#04x})",
            reg_base + 1
        );
        Ok(())
    }

    pub fn func_block_size(&self, function: u32) -> u16 {
        self.func_block_sizes.get(function as usize).copied().filter(|&s| s != 0).unwrap_or(512)
    }

    fn set_dma_select(&self, mode: DmaMode) {
        let ctrl = self.r8(HOST_CONTROL1) & !HOST_CTRL_DMA_MASK;
        self.w8(HOST_CONTROL1, ctrl | mode.select_bits());
    }
    fn r8(&self, reg: usize) -> u8 {
        if self.quirk_32bit {
            let aligned = reg & !3;
            let shift = (reg & 3) * 8;
            ((self.r32(aligned) >> shift) & 0xFF) as u8
        } else {
            unsafe { ptr::read_volatile(self.base.add(reg)) }
        }
    }
    fn w8(&self, reg: usize, v: u8) {
        if self.quirk_32bit {
            let aligned = reg & !3;
            let shift = (reg & 3) * 8;
            let mut val32 = self.r32(aligned);
            val32 &= !(0xFF << shift);
            val32 |= u32::from(v) << shift;
            self.w32(aligned, val32);
        } else {
            unsafe { ptr::write_volatile(self.base.add(reg), v) }
        }
    }
    fn r16(&self, reg: usize) -> u16 {
        if self.quirk_32bit {
            if (reg == BLOCK_SIZE || reg == BLOCK_COUNT) && self.need_update_blk.get() {
                let shift = (reg & 3) * 8;
                ((self.shadow_blksz_and_count.get() >> shift) & 0xFFFF) as u16
            } else if reg == TRANSFER_MODE || reg == 0x0E { // COMMAND
                let shift = (reg & 3) * 8;
                ((self.shadow_cmd_and_mode.get() >> shift) & 0xFFFF) as u16
            } else {
                let aligned = reg & !3;
                let shift = (reg & 3) * 8;
                ((self.r32(aligned) >> shift) & 0xFFFF) as u16
            }
        } else {
            unsafe { ptr::read_volatile(self.base.add(reg) as *const u16) }
        }
    }
    fn w16(&self, reg: usize, v: u16) {
        if self.quirk_32bit {
            if reg == BLOCK_SIZE || reg == BLOCK_COUNT {
                let shift = (reg & 3) * 8;
                let mut val32 = if self.need_update_blk.get() {
                    self.shadow_blksz_and_count.get()
                } else {
                    self.r32(BLOCK_SIZE)
                };
                val32 &= !(0xFFFF << shift);
                val32 |= u32::from(v) << shift;
                self.shadow_blksz_and_count.set(val32);
                self.need_update_blk.set(true);
            } else if reg == TRANSFER_MODE {
                let mut val32 = self.shadow_cmd_and_mode.get();
                val32 &= !0xFFFF;
                val32 |= u32::from(v);
                self.shadow_cmd_and_mode.set(val32);
            } else if reg == 0x0E { // COMMAND
                let mut val32 = self.shadow_cmd_and_mode.get();
                val32 &= !0xFFFF_0000;
                val32 |= u32::from(v) << 16;
                self.shadow_cmd_and_mode.set(val32);

                if self.need_update_blk.get() {
                    self.w32(BLOCK_SIZE, self.shadow_blksz_and_count.get());
                    self.need_update_blk.set(false);
                }
                self.w32(TRANSFER_MODE, val32);
            } else {
                let aligned = reg & !3;
                let shift = (reg & 3) * 8;
                let mut val32 = self.r32(aligned);
                val32 &= !(0xFFFF << shift);
                val32 |= u32::from(v) << shift;
                self.w32(aligned, val32);
            }
        } else {
            unsafe { ptr::write_volatile(self.base.add(reg) as *mut u16, v) }
        }
    }
    fn error_mask(&self) -> u32 {
        if self.is_esdhc { ESDHC_INT_ERROR_MASK } else { INT_ERROR }
    }

    fn esdhc_clock_dividers(base_clock: u32, hz: u32) -> (u32, u32) {
        if base_clock <= hz {
            return (0, 0);
        }
        // sdhc_clk = base_clock / (prescaler * (dvs + 1)), where
        // prescaler = if sdclkfs == 0 { 1 } else { sdclkfs * 2 } for power-of-2 sdclkfs.
        let mut prescaler = 2u32;
        if base_clock / 16 > hz {
            while prescaler < 256 && (base_clock / prescaler) > (hz * 16) {
                prescaler *= 2;
            }
        }
        let mut dvs = 1u32;
        while dvs < 16 && (base_clock / (dvs * prescaler)) > hz {
            dvs += 1;
        }
        (prescaler >> 1, dvs - 1)
    }

    fn r32(&self, reg: usize) -> u32 {
        let v = unsafe { ptr::read_volatile(self.base.add(reg) as *const u32) };
        if self.esdhc_be { v.swap_bytes() } else { v }
    }
    fn w32(&self, reg: usize, v: u32) {
        let raw = if self.esdhc_be { v.swap_bytes() } else { v };
        unsafe { ptr::write_volatile(self.base.add(reg) as *mut u32, raw) };
        if self.quirk_write_delay {
            let clk = self.sd_clock().max(100_000);
            let delay_us = (((2 * 1_000_000) / clk) + 1).max(10);
            let start = Instant::now();
            let dur = Duration::from_micros(delay_us as u64);
            while start.elapsed() < dur {
                std::hint::spin_loop();
            }
        }
    }

    fn wait(&self, what: &str, timeout_ms: u64, mut done: impl FnMut(&Self) -> bool) -> Result<()> {
        let start = Instant::now();
        loop {
            if done(self) {
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(timeout_ms) {
                let status = self.r32(INT_STATUS);
                let state = self.r32(PRESENT_STATE);
                log::warn!("sdhcid: timeout waiting for {what}: INT_STATUS={status:#010x}, PRESENT_STATE={state:#010x}");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::yield_now();
        }
    }

    /// Wait for an INT_STATUS condition: poll briefly, then sleep on the
    /// interrupt (or poll on, without one).
    fn wait_irq(&self, what: &str, timeout_ms: u64, mut done: impl FnMut(&Self) -> bool) -> Result<()> {
        let start = Instant::now();
        while start.elapsed() < POLL_BEFORE_IRQ {
            if done(self) {
                return Ok(());
            }
            std::hint::spin_loop();
        }
        let Some(irq) = &self.irq else {
            return self.wait(what, timeout_ms, done);
        };
        let mut irq = irq.borrow_mut();
        let timeout = Duration::from_millis(timeout_ms);
        irq.arm(timeout.saturating_sub(start.elapsed()));
        loop {
            if done(self) {
                return Ok(());
            }
            if start.elapsed() > timeout {
                let status = self.r32(INT_STATUS);
                let state = self.r32(PRESENT_STATE);
                log::warn!("sdhcid: timeout waiting for {what}: INT_STATUS={status:#010x}, PRESENT_STATE={state:#010x}");
                return Err(Error::new(ETIMEDOUT));
            }
            irq.sleep();
        }
    }

    fn reset(&self, bits: u8) -> Result<()> {
        if self.is_esdhc {
            let mask = u32::from(bits) << 24;
            self.w32(CLOCK_CONTROL, self.r32(CLOCK_CONTROL) | mask);
            return self.wait("reset", 100, |s| s.r32(CLOCK_CONTROL) & mask == 0);
        }
        self.w8(SOFTWARE_RESET, bits);
        self.wait("reset", 100, |s| s.r8(SOFTWARE_RESET) & bits == 0)
    }

    /// Set the SD clock to at most `hz`.
    pub fn set_clock(&self, hz: u32) -> Result<()> {
        if self.is_esdhc {
            let (sdclkfs, dvs) = Self::esdhc_clock_dividers(self.base_clock, hz);
            let upper = self.r32(CLOCK_CONTROL) & 0xFFF0_0000;
            let cfg = upper | ESDHC_SYSCTL_DTOCV_DEFAULT | (sdclkfs << 8) | (dvs << 4);
            self.w32(CLOCK_CONTROL, cfg);
            self.wait("esdhc clock stable", 100, |s| {
                s.r32(PRESENT_STATE) & ESDHC_PRSSTAT_SDSTB != 0
            })?;
            self.w32(CLOCK_CONTROL, cfg | ESDHC_SYSCTL_SDCLKEN);
            self.wait("esdhc sd clock enable", 100, |s| {
                s.r32(PRESENT_STATE) & ESDHC_PRSSTAT_SDSTB != 0
            })?;
            let actual = self.sd_clock();
            log::debug!(
                "sdhcid: eSDHC clock {} Hz (base {}, sdclkfs {}, dvs {})",
                actual,
                self.base_clock,
                sdclkfs,
                dvs
            );
            thread::sleep(Duration::from_millis(1));
            return Ok(());
        }
        self.w16(CLOCK_CONTROL, 0);
        let div: u32 = if self.base_clock <= hz {
            0
        } else if self.version >= 2 {
            // SDHCI 3.0 10-bit divided clock: f = base / (2 * N)
            self.base_clock.div_ceil(2 * hz).min(0x3FF)
        } else {
            // SDHCI 2.0: N is a power of two, f = base / (2 * N)
            let mut n = 1;
            while n < 0x80 && self.base_clock / (2 * n) > hz {
                n <<= 1;
            }
            n
        };
        let ctrl = (((div & 0xFF) << 8) | ((div >> 8) & 0x3) << 6) as u16 | CLK_INTERNAL_EN;
        self.w16(CLOCK_CONTROL, ctrl);
        self.wait("clock stable", 100, |s| s.r16(CLOCK_CONTROL) & CLK_INTERNAL_STABLE != 0)?;
        self.w16(CLOCK_CONTROL, ctrl | CLK_SD_EN);
        let actual = self.sd_clock();
        log::debug!("sdhcid: SD clock {} Hz (base {}, div {})", actual, self.base_clock, div);
        thread::sleep(Duration::from_millis(1));
        Ok(())
    }

    /// The SD clock currently programmed in CLOCK_CONTROL.
    fn sd_clock(&self) -> u32 {
        if self.is_esdhc {
            let c = self.r32(CLOCK_CONTROL);
            let sdclkfs = (c >> 8) & 0xFF;
            let dvs = (c >> 4) & 0xF;
            let prescaler = if sdclkfs == 0 { 1 } else { sdclkfs * 2 };
            return self.base_clock / (prescaler * (dvs + 1));
        }
        let c = u32::from(self.r16(CLOCK_CONTROL));
        let div = if self.version >= 2 { ((c >> 8) & 0xFF) | (((c >> 6) & 0x3) << 8) } else { (c >> 8) & 0xFF };
        if div == 0 { self.base_clock } else { self.base_clock / (2 * div) }
    }

    fn command(&self, index: u16, arg: u32, resp: Resp, data: Option<u16>) -> Result<[u32; 4]> {
        let mut inhibit = CMD_INHIBIT;
        if data.is_some() || matches!(resp, Resp::R1b) {
            inhibit |= DAT_INHIBIT;
        }
        let pre_state = self.r32(PRESENT_STATE);
        self.wait("command line", 1000, |s| {
            let st = s.r32(PRESENT_STATE);
            st & inhibit == 0 && (!s.is_esdhc || inhibit & DAT_INHIBIT == 0 || st & ESDHC_PRSSTAT_DAT0 != 0)
        })?;
        self.w32(INT_STATUS, 0xFFFF_FFFF);
        self.w32(ARGUMENT, arg);
        let mut cmd = (index << 8) | resp.bits();
        let mode = match data {
            Some(mode) => {
                cmd |= CMD_DATA_PRESENT;
                mode
            }
            None => 0,
        };
        if self.quirk_32bit {
            if self.need_update_blk.get() {
                self.w32(BLOCK_SIZE, self.shadow_blksz_and_count.get());
                self.need_update_blk.set(false);
            }
            let val32 = (u32::from(cmd) << 16) | u32::from(mode);
            self.shadow_cmd_and_mode.set(val32);
            self.w32(TRANSFER_MODE, val32);
        } else {
            self.w32(TRANSFER_MODE, (u32::from(cmd) << 16) | u32::from(mode));
        }

        let mut status = 0;
        let err_mask = self.error_mask();
        let r = self.wait_irq("command complete", 1000, |s| {
            status = s.r32(INT_STATUS);
            status & (INT_CMD_COMPLETE | err_mask) != 0
        });
        if r.is_err() || status & err_mask != 0 {
            let state = self.r32(PRESENT_STATE);
            log::warn!(
                "sdhcid: CMD{} arg {arg:#010x} error: status={status:#010x}, state={state:#010x} (pre={pre_state:#010x})",
                index
            );
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            return Err(Error::new(EIO));
        }
        self.w32(INT_STATUS, INT_CMD_COMPLETE);
        let out = [self.r32(RESPONSE), self.r32(RESPONSE + 4), self.r32(RESPONSE + 8), self.r32(RESPONSE + 12)];
        if matches!(resp, Resp::R1b) {
            if self.is_esdhc {
                self.wait("esdhc R1b busy clear", 2000, |s| {
                    s.r32(PRESENT_STATE) & (CMD_INHIBIT | DAT_INHIBIT) == 0
                })?;
            } else {
                self.wait_xfer_complete()?;
            }
        }
        Ok(out)
    }

    fn wait_xfer_complete(&self) -> Result<()> {
        let mut status = 0;
        let err_mask = self.error_mask();
        let r = self.wait_irq("transfer complete", 2000, |s| {
            status = s.r32(INT_STATUS);
            status & (INT_XFER_COMPLETE | err_mask) != 0
        });
        if r.is_err() || status & err_mask != 0 {
            let adma_err = self.r8(ADMA_ERROR_STATUS);
            let state = self.r32(PRESENT_STATE);
            log::warn!(
                "sdhcid: transfer complete failed, status {status:#010x}, state {state:#010x}, adma error {adma_err:#02x}"
            );
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            if let Some(ref dma) = self.dma {
                self.set_dma_select(dma.mode);
            }
            return Err(r.err().unwrap_or_else(|| Error::new(EIO)));
        }
        self.w32(INT_STATUS, INT_XFER_COMPLETE);
        if self.is_esdhc {
            // Wait for Auto-CMD12 and card DAT0 busy programming to clear before
            // the next command can be issued (NXP eSDHC PRSSTAT_DAT0).
            self.wait("esdhc transfer idle", 2000, |s| {
                let st = s.r32(PRESENT_STATE);
                st & (CMD_INHIBIT | DAT_INHIBIT) == 0 && st & ESDHC_PRSSTAT_DAT0 != 0
            })?;
        }
        Ok(())
    }

    fn app_command(&self, index: u16, arg: u32, resp: Resp) -> Result<[u32; 4]> {
        self.command(55, self.rca << 16, Resp::R1, None)?;
        self.command(index, arg, resp, None)
    }

    /// Reset the controller, power the card at 3.3 V and run SD
    /// identification up to 4-bit transfer mode.
    /// Reset the controller, power the bus and run the 400 kHz
    /// identification clock: everything before the first card command.
    pub fn controller(base: *mut u8, dt_clock: Option<u32>, irq: Option<IrqWait>) -> Result<Self> {
        let dt_dev = dt_interface::DtDevice::from_env();
        let is_bcm2835 = std::env::var("SDHCI_BCM2835").is_ok()
            || dt_dev.as_ref().map_or(false, |dev| {
                dev.compatible.iter().any(|c| c == "brcm,bcm2835-sdhci" || c == "brcm,bcm2835-mmc")
            });
        let is_esdhc = dt_dev.as_ref().map_or(false, |dev| {
            dev.compatible.iter().any(|c| c == "fsl,ls1046a-esdhc" || c == "fsl,esdhc")
        });
        let is_ls1046a_esdhc = dt_dev.as_ref().map_or(false, |dev| {
            dev.compatible.iter().any(|c| c == "fsl,ls1046a-esdhc")
        });
        let esdhc_be = if is_esdhc {
            let little_endian = dt_dev
                .as_ref()
                .and_then(|dev| {
                    let dtb = dt_interface::read_dtb().ok()?;
                    let tree = dt_interface::Tree::parse(&dtb).ok()?;
                    let node = tree.find_path(&dev.path)?;
                    Some(tree.nodes[node].props.iter().any(|(k, _)| *k == "little-endian"))
                })
                .unwrap_or(false);
            !little_endian
        } else {
            false
        };
        let quirk_32bit = is_bcm2835 || is_esdhc;
        let signals = if irq.is_some() {
            INT_SIGNALS | if is_esdhc { ESDHC_INT_ERROR_MASK } else { 0 }
        } else {
            0
        };
        let initial_clock = if is_bcm2835 {
            250_000_000
        } else if is_esdhc {
            700_000_000
        } else {
            0
        };
        let mut this = Self {
            irq: irq.map(RefCell::new),
            base,
            base_clock: initial_clock,
            version: 0,
            rca: 0,
            high_capacity: false,
            blocks: 0,
            dma: None,
            quirk_32bit,
            quirk_write_delay: is_bcm2835,
            is_esdhc,
            esdhc_be,
            shadow_blksz_and_count: Cell::new(0),
            need_update_blk: Cell::new(false),
            shadow_cmd_and_mode: Cell::new(0),
            func_block_sizes: [512; 8],
        };
        this.reset(RESET_ALL)?;
        if is_esdhc {
            // Configure LE data byte ordering on CCSR eSDHC, cache snoop, and 64B PIO watermarks.
            this.w32(HOST_CONTROL1, ESDHC_PROCTL_EMODE_LE);
            this.w32(ESDHC_DCR, this.r32(ESDHC_DCR) | ESDHC_DCR_SNOOP);
            let wml = (ESDHC_WML_WORDS as u32) | ((ESDHC_WML_WORDS as u32) << 16);
            this.w32(ESDHC_WML, wml);
            this.version = (this.r32(ESDHC_HOST_VERSION) & 0xFF) as u16;
        } else {
            this.version = this.r16(HOST_VERSION) & 0xFF;
        }
        let caps = this.r32(CAPABILITIES);
        let caps_clock = ((caps >> 8) & 0xFF) * 1_000_000;
        // On LS1046A FRWY (HWA_CGA_M2_CLK_SEL=1, CGA_PLL2=1400 MHz), eSDHC input
        // clock is 700 MHz (U-Boot uses /14 for 50 MHz), but U-Boot's FDT fixup
        // injects clock-frequency = 300 MHz (platform/2), which would overclock SD.
        let effective_dt_clock = if is_ls1046a_esdhc && dt_clock == Some(300_000_000) {
            log::info!("sdhcid: ignoring LS1046A DTB clock-frequency 300 MHz; using 700 MHz CGA2/2");
            Some(700_000_000)
        } else {
            dt_clock
        };
        this.base_clock = effective_dt_clock.filter(|&c| c != 0).unwrap_or(caps_clock);
        if this.base_clock == 0 && is_bcm2835 {
            this.base_clock = 250_000_000;
            log::info!("sdhcid: base clock fell back to 250 MHz for BCM2835 SDHCI");
        } else if this.base_clock == 0 && is_esdhc {
            this.base_clock = 700_000_000;
            log::info!("sdhcid: base clock fell back to 700 MHz for FSL eSDHC");
        }
        log::info!(
            "sdhcid: SDHCI spec v{}, capabilities {:#010x}, base clock {} Hz{}",
            this.version + 1,
            caps,
            this.base_clock,
            if is_esdhc { " (eSDHC)" } else { "" }
        );
        if this.base_clock == 0 {
            log::error!("sdhcid: unknown base clock (no clock-frequency, capabilities say 0)");
            return Err(Error::new(ENODEV));
        }
        if this.r32(PRESENT_STATE) & CARD_INSERTED == 0 {
            log::warn!("sdhcid: no card detected (trying anyway)");
        }

        if !is_esdhc {
            // 3.3 V, bus power on
            this.w8(POWER_CONTROL, (0b111 << 1) | 1);
            this.w8(TIMEOUT_CONTROL, 0x0E);
        }
        this.w32(INT_STATUS_ENABLE, 0xFFFF_FFFF);
        this.w32(INT_SIGNAL_ENABLE, signals);
        if is_esdhc {
            this.w32(HOST_CONTROL1, ESDHC_PROCTL_EMODE_LE); // 1-bit, default speed
        } else {
            this.w8(HOST_CONTROL1, 0); // 1-bit, default speed
        }
        this.set_clock(400_000)?;
        if is_esdhc {
            this.w32(CLOCK_CONTROL, this.r32(CLOCK_CONTROL) | ESDHC_SYSCTL_INITA);
            let _ = this.wait("esdhc init clocks", 50, |s| {
                s.r32(CLOCK_CONTROL) & ESDHC_SYSCTL_INITA == 0
            });
        }
        thread::sleep(Duration::from_millis(10));
        Ok(this)
    }

    pub fn new(base: *mut u8, dt_clock: Option<u32>, irq: Option<IrqWait>) -> Result<Self> {
        let mut this = Self::controller(base, dt_clock, irq)?;
        let caps = this.r32(CAPABILITIES);

        // Identification
        this.command(0, 0, Resp::None, None)?;
        let v2 = match this.command(8, 0x1AA, Resp::R1, None) {
            Ok(r) if r[0] & 0xFFF == 0x1AA => true,
            Ok(r) => {
                log::warn!("sdhcid: CMD8 echo {:#x}", r[0]);
                false
            }
            Err(_) => false,
        };
        let hcs = if v2 { 1 << 30 } else { 0 };
        let start = Instant::now();
        let ocr = loop {
            let ocr = this.app_command(41, hcs | 0x00FF_8000, Resp::R3)?[0];
            if ocr & (1 << 31) != 0 {
                break ocr;
            }
            if start.elapsed() > Duration::from_secs(2) {
                log::error!("sdhcid: card stays busy (ACMD41)");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(10));
        };
        this.high_capacity = ocr & (1 << 30) != 0;
        this.command(2, 0, Resp::R2, None)?; // CID
        this.rca = this.command(3, 0, Resp::R1, None)?[0] >> 16;
        let csd = this.command(9, this.rca << 16, Resp::R2, None)?;
        this.blocks = csd_blocks(&csd);
        this.command(7, this.rca << 16, Resp::R1b, None)?; // select: transfer state
        // 4-bit bus
        this.app_command(6, 2, Resp::R1)?;
        if this.is_esdhc {
            let proctl = (this.r32(HOST_CONTROL1) & !ESDHC_PROCTL_DTW_MASK) | ESDHC_PROCTL_DTW_4BIT;
            this.w32(HOST_CONTROL1, proctl);
        } else {
            this.w8(HOST_CONTROL1, this.r8(HOST_CONTROL1) | (1 << 1));
        }
        if !this.high_capacity {
            this.command(16, BLOCK as u32, Resp::R1, None)?;
        }
        // High speed (50 MHz) when the card, the host and the bus allow it.
        let host_hs = caps & CAPS_HIGH_SPEED != 0;
        let mode = if host_hs && this.enable_high_speed() {
            if !this.is_esdhc {
                // On eSDHC, bit 2 of PROCTL is 8-bit bus width, not high speed enable.
                this.w8(HOST_CONTROL1, this.r8(HOST_CONTROL1) | (1 << 2));
            }
            this.set_clock(50_000_000)?;
            "high speed"
        } else {
            this.set_clock(25_000_000)?;
            "default speed"
        };
        log::info!("sdhcid: 4-bit {}, SD clock {} Hz", mode, this.sd_clock());
        log::info!(
            "sdhcid: card RCA {:#x}, {} ({} MiB)",
            this.rca,
            if this.high_capacity { "SDHC/SDXC" } else { "SDSC" },
            this.blocks * BLOCK as u64 / (1024 * 1024)
        );

        this.setup_dma(caps);

        Ok(this)
    }

    fn setup_dma(&mut self, caps: u32) {
        let dma_mode = if std::env::var("SDHCI_PIO").is_ok() || std::env::var("SDHCI_NO_DMA").is_ok() {
            log::info!("sdhcid: DMA disabled by environment (SDHCI_PIO/SDHCI_NO_DMA); using PIO fallback");
            None
        } else if caps & CAPS_ADMA2 == 0 {
            log::info!("sdhcid: controller lacks ADMA2 capability; using PIO fallback");
            None
        } else if caps & CAPS_64BIT != 0 && std::env::var("SDHCI_32BIT").is_err() {
            Some(DmaMode::Adma64)
        } else {
            Some(DmaMode::Adma32)
        };

        self.dma = match dma_mode {
            Some(mode) => match AdmaState::new(mode) {
                Ok(dma_state) => {
                    self.set_dma_select(mode);
                    log::info!("sdhcid: using {} for transfers", mode.name());
                    Some(dma_state)
                }
                Err(err) => {
                    log::warn!("sdhcid: DMA allocation failed ({err}); falling back to PIO");
                    None
                }
            },
            None => None,
        };
    }

    fn card_address(&self, block: u64) -> u32 {
        if self.high_capacity { block as u32 } else { (block * BLOCK as u64) as u32 }
    }

    fn transfer_adma2_phys(
        &mut self,
        block: u64,
        data_phys: usize,
        count: usize,
        read: bool,
    ) -> Result<()> {
        let bytes = count * BLOCK;
        let desc_len = if bytes == 65536 { 0 } else { bytes as u16 };
        let attr = ADMA2_VALID | ADMA2_END | ADMA2_ACT_TRAN;

        let (desc_phys, dma_mode) = {
            let Some(ref mut dma) = self.dma else {
                return Err(Error::new(EIO));
            };
            let desc_phys = match dma.mode {
                DmaMode::Adma32 => {
                    let desc = &mut dma.desc32.as_mut().unwrap()[0];
                    desc.set(attr, desc_len, data_phys as u32);
                    dma.desc32.as_ref().unwrap().physical()
                }
                DmaMode::Adma64 => {
                    let desc = &mut dma.desc64.as_mut().unwrap()[0];
                    desc.set(attr, desc_len, data_phys as u64);
                    dma.desc64.as_ref().unwrap().physical()
                }
            };
            (desc_phys, dma.mode)
        };

        // DMA write memory barrier: descriptor and payload must be committed before MMIO trigger
        dma_wmb();
        wmb();

        self.w32(ADMA_SYS_ADDR, (desc_phys & 0xFFFF_FFFF) as u32);
        if dma_mode == DmaMode::Adma64 {
            self.w32(ADMA_SYS_ADDR_HI, ((desc_phys >> 32) & 0xFFFF_FFFF) as u32);
        }

        self.w16(BLOCK_SIZE, BLOCK as u16);
        self.w16(BLOCK_COUNT, count as u16);

        let mut mode = XFER_DMA_EN | XFER_BLOCK_COUNT_EN;
        if read {
            mode |= XFER_READ;
        }
        if count > 1 {
            mode |= XFER_MULTI | XFER_AUTO_CMD12;
        }

        let index = match (read, count > 1) {
            (true, false) => 17,
            (true, true) => 18,
            (false, false) => 24,
            (false, true) => 25,
        };

        self.command(index, self.card_address(block), Resp::R1, Some(mode))?;
        self.wait_xfer_complete()?;

        // DMA read memory barrier: data written by DMA engine must be visible before CPU reads
        dma_rmb();

        Ok(())
    }

    fn transfer(&mut self, block: u64, buf: *mut u8, count: usize, read: bool) -> Result<()> {
        if self.dma.is_some() {
            let bytes = count * BLOCK;
            if !read {
                let dma_buf_ptr = self.dma.as_mut().unwrap().buf.as_mut_ptr() as *mut u8;
                unsafe {
                    ptr::copy_nonoverlapping(buf, dma_buf_ptr, bytes);
                }
            }
            let data_phys = self.dma.as_ref().unwrap().buf.physical();
            self.transfer_adma2_phys(block, data_phys, count, read)?;
            if read {
                let dma_buf_ptr = self.dma.as_ref().unwrap().buf.as_ptr() as *const u8;
                unsafe {
                    ptr::copy_nonoverlapping(dma_buf_ptr, buf, bytes);
                }
            }
            return Ok(());
        }

        // PIO fallback path
        self.w16(BLOCK_SIZE, BLOCK as u16);
        self.w16(BLOCK_COUNT, count as u16);
        let mut mode = XFER_BLOCK_COUNT_EN;
        if read {
            mode |= XFER_READ;
        }
        if count > 1 {
            mode |= XFER_MULTI | XFER_AUTO_CMD12;
        }
        let index = match (read, count > 1) {
            (true, false) => 17,
            (true, true) => 18,
            (false, false) => 24,
            (false, true) => 25,
        };
        self.command(index, self.card_address(block), Resp::R1, Some(mode))?;

        let ready = if read { INT_BUF_READ_READY } else { INT_BUF_WRITE_READY };
        let ready_state = if read { PRSTATE_BREN } else { PRSTATE_BWEN };
        let err_mask = self.error_mask();
        for b in 0..count {
            let mut status = 0;
            let r = self.wait_irq("buffer ready", 1000, |s| {
                status = s.r32(INT_STATUS);
                if status & err_mask != 0 {
                    return true;
                }
                if s.is_esdhc {
                    s.r32(PRESENT_STATE) & ready_state != 0
                } else {
                    status & ready != 0
                }
            });
            if r.is_err() || status & err_mask != 0 {
                log::warn!(
                    "sdhcid: CMD{index} blk {block}+{b}/{count} buffer error: status={status:#010x}, state={:#010x}",
                    self.r32(PRESENT_STATE)
                );
                self.w32(INT_STATUS, 0xFFFF_FFFF);
                let _ = self.reset(RESET_CMD | RESET_DAT);
                return Err(r.err().unwrap_or_else(|| Error::new(EIO)));
            }
            self.w32(INT_STATUS, ready);
            let words = unsafe { buf.add(b * BLOCK) } as *mut u32;
            let total_words = BLOCK / 4;
            let chunk_words = if self.is_esdhc { ESDHC_WML_WORDS } else { total_words };
            let mut w = 0;
            while w < total_words {
                if self.is_esdhc && w > 0 {
                    let mut err_status = 0;
                    let wr = self.wait("esdhc fifo ready", 1000, |s| {
                        err_status = s.r32(INT_STATUS);
                        (err_status & err_mask != 0) || (s.r32(PRESENT_STATE) & ready_state != 0)
                    });
                    if wr.is_err() || err_status & err_mask != 0 {
                        log::warn!(
                            "sdhcid: CMD{index} blk {block}+{b}/{count} w={w} fifo fail: status={err_status:#010x}, state={:#010x}",
                            self.r32(PRESENT_STATE)
                        );
                        self.w32(INT_STATUS, 0xFFFF_FFFF);
                        let _ = self.reset(RESET_CMD | RESET_DAT);
                        return Err(wr.err().unwrap_or_else(|| Error::new(EIO)));
                    }
                }
                let end = (w + chunk_words).min(total_words);
                for idx in w..end {
                    unsafe {
                        if read {
                            ptr::write_unaligned(words.add(idx), self.r32(BUFFER));
                        } else {
                            self.w32(BUFFER, ptr::read_unaligned(words.add(idx)));
                        }
                    }
                }
                w = end;
            }
        }
        self.wait_xfer_complete()
    }
}

/// What an SDIO card says about itself (SDIO Simplified Specification:
/// CMD5 OCR, CCCR, common CIS).
#[derive(Debug)]
pub struct SdioId {
    pub functions: u8,
    pub cccr_rev: u8,
    pub sdio_rev: u8,
    /// CISTPL_MANFID: (TPLMID_MANF, TPLMID_CARD)
    pub manfid: Option<(u16, u16)>,
}

impl Sdhci {
    /// Identify an SDIO card (Wi-Fi modules): CMD5 until ready, CMD3, CMD7,
    /// then CMD52 reads of the CCCR and the common CIS. Polled; leaves the
    /// card selected and idle.
    pub fn probe_sdio(base: *mut u8, dt_clock: Option<u32>) -> Result<SdioId> {
        let mut this = Self::controller(base, dt_clock, None)?;
        // CMD0 is ignored by I/O-only cards but resets a combo card's memory part.
        let _ = this.command(0, 0, Resp::None, None);
        // CMD5 with argument 0 asks for the OCR (R4: no CRC, no index).
        let ocr = this.command(5, 0, Resp::R3, None)?[0];
        let functions = ((ocr >> 28) & 0x7) as u8;
        let start = Instant::now();
        loop {
            let r = this.command(5, ocr & 0x00FF_FF00, Resp::R3, None)?[0];
            if r & (1 << 31) != 0 {
                break;
            }
            if start.elapsed() > Duration::from_secs(1) {
                log::warn!("sdhcid: SDIO card stays busy (CMD5 {:#010x})", r);
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(10));
        }
        this.rca = this.command(3, 0, Resp::R1, None)?[0] >> 16;
        this.command(7, this.rca << 16, Resp::R1b, None)?;

        let cccr = this.cmd52_read(0, 0x00)?;
        let sdio_rev = this.cmd52_read(0, 0x01)?;
        let cis = u32::from(this.cmd52_read(0, 0x09)?)
            | u32::from(this.cmd52_read(0, 0x0A)?) << 8
            | u32::from(this.cmd52_read(0, 0x0B)?) << 16;
        // Walk the tuple chain (code, link, body) for CISTPL_MANFID (0x20).
        let mut manfid = None;
        let mut at = cis;
        for _ in 0..64 {
            let code = this.cmd52_read(0, at)?;
            if code == 0xFF {
                break;
            }
            if code == 0x00 {
                at += 1;
                continue;
            }
            let link = this.cmd52_read(0, at + 1)?;
            if code == 0x20 && link >= 4 {
                let mut b = [0u8; 4];
                for (i, v) in b.iter_mut().enumerate() {
                    *v = this.cmd52_read(0, at + 2 + i as u32)?;
                }
                manfid = Some((u16::from_le_bytes([b[0], b[1]]), u16::from_le_bytes([b[2], b[3]])));
                break;
            }
            if link == 0xFF {
                break;
            }
            at += 2 + u32::from(link);
        }
        Ok(SdioId { functions, cccr_rev: cccr, sdio_rev, manfid })
    }

    /// CMD52 IO_RW_DIRECT read of one byte (R5: flags in 15:8, data in 7:0).
    pub fn cmd52_read(&self, function: u32, addr: u32) -> Result<u8> {
        let arg = (function & 7) << 28 | (addr & 0x1_FFFF) << 9;
        let r = match self.command(52, arg, Resp::R1, None) {
            Ok(resp) => resp[0],
            Err(err) => {
                log::warn!("sdhcid: CMD52 read fn {function}:{addr:#x} command failed: {err}");
                return Err(err);
            }
        };
        let flags = (r >> 8) as u8;
        let data = r as u8;
        log::debug!("sdhcid: CMD52 read fn {function}:{addr:#x} (arg {arg:#010x}) -> data {data:#04x}, R5 flags {flags:#04x}");
        if r & 0xCB00 != 0 {
            log::warn!("sdhcid: CMD52 read fn {function}:{addr:#x} flags error {flags:#04x} (resp {r:#010x})");
            return Err(Error::new(EIO));
        }
        Ok(data)
    }

    #[allow(dead_code)]
    /// CMD52 IO_RW_DIRECT write of one byte (R5: flags in 15:8, data in 7:0).
    pub fn cmd52_write(&self, function: u32, addr: u32, val: u8) -> Result<u8> {
        let arg = (1 << 31) | (function & 7) << 28 | (addr & 0x1_FFFF) << 9 | (val as u32);
        let r = match self.command(52, arg, Resp::R1, None) {
            Ok(resp) => resp[0],
            Err(err) => {
                log::warn!("sdhcid: CMD52 write fn {function}:{addr:#x} val {val:#04x} command failed: {err}");
                return Err(err);
            }
        };
        let flags = (r >> 8) as u8;
        let data = r as u8;
        log::debug!("sdhcid: CMD52 write fn {function}:{addr:#x} val {val:#04x} (arg {arg:#010x}) -> flags {flags:#04x}");
        if r & 0xCB00 != 0 {
            log::warn!("sdhcid: CMD52 write fn {function}:{addr:#x} val {val:#04x} flags error {flags:#04x} (resp {r:#010x})");
            return Err(Error::new(EIO));
        }
        Ok(data)
    }

    /// Wait for buffer read/write ready status.
    fn wait_buffer(&mut self, read: bool) -> Result<()> {
        let ready_status = if read { INT_BUF_READ_READY } else { INT_BUF_WRITE_READY };
        let ready_state = if read { 1 << 11 } else { 1 << 10 }; // Buffer Read Enable / Buffer Write Enable
        let mut status = 0;
        let r = self.wait_irq("buffer ready", 1000, |s| {
            status = s.r32(INT_STATUS);
            let state = s.r32(PRESENT_STATE);
            (status & (ready_status | INT_ERROR) != 0) || (state & ready_state != 0)
        });
        if r.is_err() || status & INT_ERROR != 0 {
            let state = self.r32(PRESENT_STATE);
            let reg28 = self.r32(HOST_CONTROL1);
            let clk = self.r16(CLOCK_CONTROL);
            let int_en = self.r32(INT_STATUS_ENABLE);
            let sig_en = self.r32(INT_SIGNAL_ENABLE);
            log::warn!(
                "sdhcid: buffer ready failed: status {status:#010x}, state {state:#010x} (DAT[3:0]={:#x}, BRE={}, BWE={}, ACT={}), reg28={reg28:#010x} (HC1={:#04x}), clk={clk:#06x} (SD_EN={}), int_en={int_en:#010x}, sig_en={sig_en:#010x}",
                (state >> 20) & 0xf,
                (state >> 11) & 1,
                (state >> 10) & 1,
                (state >> 9) & 1,
                (reg28 & 0xff) as u8,
                clk & CLK_SD_EN != 0
            );
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            return Err(r.err().unwrap_or_else(|| Error::new(EIO)));
        }
        self.w32(INT_STATUS, ready_status);
        Ok(())
    }

    /// Abort an in-progress transfer on the SDIO card by writing to CCCR 0x06 (I/O Abort).
    pub fn io_abort(&self, function: u32) {
        let arg = (1 << 31) | (0x06 << 9) | ((function & 7) as u32);
        match self.command(52, arg, Resp::R1, None) {
            Ok(resp) => {
                let flags = (resp[0] >> 8) as u8;
                log::debug!("sdhcid: IO abort fn {function} sent, flags {flags:#04x}");
            }
            Err(err) => {
                log::warn!("sdhcid: IO abort fn {function} command error: {err}");
            }
        }
    }

    /// Reset host CMD/DAT state machines and abort the transfer on the card.
    pub fn reset_and_abort(&mut self, function: u32) {
        let orig_host_ctrl = self.r8(HOST_CONTROL1);
        self.w8(HOST_CONTROL1, orig_host_ctrl & !HOST_CTRL_DMA_MASK);
        let _ = self.reset(RESET_CMD | RESET_DAT);
        self.w32(INT_STATUS, 0xFFFF_FFFF);
        self.io_abort(function);
        thread::sleep(Duration::from_millis(1));
        let _ = self.reset(RESET_CMD | RESET_DAT);
        self.w32(INT_STATUS, 0xFFFF_FFFF);
        if let Some(ref dma) = self.dma {
            self.set_dma_select(dma.mode);
        } else {
            self.w8(HOST_CONTROL1, orig_host_ctrl);
        }
    }

    /// Single byte-mode CMD53 transfer (up to 512 bytes), using PIO.
    fn cmd53_transfer_bytes(
        &mut self,
        function: u32,
        addr: u32,
        inc: bool,
        buf: &mut [u8],
        read: bool,
    ) -> Result<()> {
        let count = buf.len();
        assert!(count > 0 && count <= 512);

        let byte_count_arg = if count == 512 { 0 } else { count as u32 };
        let mut arg = (function & 7) << 28 | (addr & 0x1_FFFF) << 9 | (byte_count_arg & 0x1FF);
        if !read {
            arg |= 1 << 31;
        }
        if inc {
            arg |= 1 << 26;
        }

        // Verify that SD clock is enabled
        let clk_ctrl = self.r16(CLOCK_CONTROL);
        if clk_ctrl & CLK_SD_EN == 0 {
            log::warn!("sdhcid: SD clock disabled in CLOCK_CONTROL ({clk_ctrl:#06x}); re-enabling CLK_SD_EN");
            self.w16(CLOCK_CONTROL, clk_ctrl | CLK_SD_EN);
        }

        let orig_host_ctrl = self.r8(HOST_CONTROL1);
        let reg28 = self.r32(HOST_CONTROL1);
        let pstate = self.r32(PRESENT_STATE);
        log::debug!(
            "sdhcid: CMD53 PIO fn {function}:{addr:#x} len {count} (read={read}): reg28={reg28:#010x} (HC1={:#04x}, PWR={:#04x}), CLK_CTRL={clk_ctrl:#06x} (SD_EN={}), PSTATE={pstate:#010x}",
            (reg28 & 0xff) as u8,
            ((reg28 >> 8) & 0xff) as u8,
            clk_ctrl & CLK_SD_EN != 0
        );

        // Only clear DMA select in HOST_CONTROL1 if DMA is configured and active
        if self.dma.is_some() && (orig_host_ctrl & HOST_CTRL_DMA_MASK != 0) {
            self.w8(HOST_CONTROL1, orig_host_ctrl & !HOST_CTRL_DMA_MASK);
        }

        // Ensure interrupt status and signals are enabled for buffer ready
        self.w32(INT_STATUS_ENABLE, 0xFFFF_FFFF);
        self.w32(INT_SIGNAL_ENABLE, INT_SIGNALS);

        self.w16(BLOCK_SIZE, count as u16);
        self.w16(BLOCK_COUNT, 1);

        // For byte-mode CMD53, block count enable is disabled (length is in command arg)
        let mut mode = 0;
        if read {
            mode |= XFER_READ;
        }

        let r = self.command(53, arg, Resp::R1, Some(mode));
        if let Err(e) = r {
            log::warn!("sdhcid: CMD53 PIO command failed: {e}");
            self.reset_and_abort(function);
            return Err(e);
        }
        let resp = r.unwrap();
        let r5_flags = (resp[0] >> 8) as u8;
        log::debug!("sdhcid: CMD53 R5 flags: {:#04x}", r5_flags);
        if resp[0] & 0xCB00 != 0 {
            log::warn!("sdhcid: CMD53 PIO fn {function}:{addr:#x} flags error {r5_flags:#04x}");
            self.reset_and_abort(function);
            return Err(Error::new(EIO));
        }

        let words = (count + 3) / 4;
        if read {
            if let Err(e) = self.wait_buffer(true) {
                log::warn!("sdhcid: CMD53 PIO read wait_buffer failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
            for i in 0..words {
                let w = self.r32(BUFFER);
                let bytes = w.to_le_bytes();
                let start = i * 4;
                let end = (start + 4).min(count);
                buf[start..end].copy_from_slice(&bytes[..end - start]);
            }
            if let Err(e) = self.wait_xfer_complete() {
                log::warn!("sdhcid: CMD53 PIO read wait_xfer_complete failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
        } else {
            if let Err(e) = self.wait_buffer(false) {
                log::warn!("sdhcid: CMD53 PIO write wait_buffer failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
            for i in 0..words {
                let start = i * 4;
                let end = (start + 4).min(count);
                let mut b = [0u8; 4];
                b[..end - start].copy_from_slice(&buf[start..end]);
                self.w32(BUFFER, u32::from_le_bytes(b));
            }
            if let Err(e) = self.wait_xfer_complete() {
                log::warn!("sdhcid: CMD53 PIO write wait_xfer_complete failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
        }

        // Restore HOST_CONTROL1 if DMA is configured
        if let Some(ref dma) = self.dma {
            self.set_dma_select(dma.mode);
        }

        Ok(())
    }

    /// Block-mode CMD53 transfer (in configured block size, using ADMA2 or PIO fallback).
    fn cmd53_transfer_blocks(
        &mut self,
        function: u32,
        addr: u32,
        inc: bool,
        buf: &mut [u8],
        num_blocks: usize,
        read: bool,
    ) -> Result<()> {
        let blk = self.func_block_size(function) as usize;
        let bytes = num_blocks * blk;
        assert!(num_blocks > 0 && num_blocks <= 511);
        assert!(buf.len() >= bytes);

        let mut arg = (1 << 27) /* block mode */
            | (function & 7) << 28
            | (addr & 0x1_FFFF) << 9
            | (num_blocks as u32 & 0x1FF);
        if !read {
            arg |= 1 << 31;
        }
        if inc {
            arg |= 1 << 26;
        }

        if self.dma.is_some() {
            if !read {
                let dma_buf_ptr = self.dma.as_mut().unwrap().buf.as_mut_ptr() as *mut u8;
                unsafe {
                    ptr::copy_nonoverlapping(buf.as_ptr(), dma_buf_ptr, bytes);
                }
            }
            let data_phys = self.dma.as_ref().unwrap().buf.physical();
            let desc_len = if bytes == 65536 { 0 } else { bytes as u16 };
            let attr = ADMA2_VALID | ADMA2_END | ADMA2_ACT_TRAN;

            let (desc_phys, dma_mode) = {
                let dma = self.dma.as_mut().unwrap();
                let desc_phys = match dma.mode {
                    DmaMode::Adma32 => {
                        let desc = &mut dma.desc32.as_mut().unwrap()[0];
                        desc.set(attr, desc_len, data_phys as u32);
                        dma.desc32.as_ref().unwrap().physical()
                    }
                    DmaMode::Adma64 => {
                        let desc = &mut dma.desc64.as_mut().unwrap()[0];
                        desc.set(attr, desc_len, data_phys as u64);
                        dma.desc64.as_ref().unwrap().physical()
                    }
                };
                (desc_phys, dma.mode)
            };

            dma_wmb();
            wmb();

            self.w32(ADMA_SYS_ADDR, (desc_phys & 0xFFFF_FFFF) as u32);
            if dma_mode == DmaMode::Adma64 {
                self.w32(ADMA_SYS_ADDR_HI, ((desc_phys >> 32) & 0xFFFF_FFFF) as u32);
            }

            self.w16(BLOCK_SIZE, blk as u16);
            self.w16(BLOCK_COUNT, num_blocks as u16);

            let mut mode = XFER_DMA_EN | XFER_BLOCK_COUNT_EN;
            if read {
                mode |= XFER_READ;
            }
            if num_blocks > 1 {
                mode |= XFER_MULTI;
            }

            let r = self.command(53, arg, Resp::R1, Some(mode));
            if let Err(e) = r {
                log::warn!("sdhcid: CMD53 block DMA command failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
            let resp = r.unwrap();
            let r5_flags = (resp[0] >> 8) as u8;
            log::debug!("sdhcid: CMD53 block R5 flags: {:#04x}", r5_flags);
            if resp[0] & 0xCB00 != 0 {
                log::warn!("sdhcid: CMD53 block fn {function}:{addr:#x} flags error {r5_flags:#04x}");
                self.reset_and_abort(function);
                return Err(Error::new(EIO));
            }

            if let Err(e) = self.wait_xfer_complete() {
                log::warn!("sdhcid: CMD53 block DMA wait_xfer_complete failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }

            dma_rmb();

            if read {
                let dma_buf_ptr = self.dma.as_ref().unwrap().buf.as_ptr() as *const u8;
                unsafe {
                    ptr::copy_nonoverlapping(dma_buf_ptr, buf.as_mut_ptr(), bytes);
                }
            }
            return Ok(());
        }

        // PIO path fallback
        self.w32(INT_STATUS_ENABLE, 0xFFFF_FFFF);
        self.w32(INT_SIGNAL_ENABLE, INT_SIGNALS);

        self.w16(BLOCK_SIZE, blk as u16);
        self.w16(BLOCK_COUNT, num_blocks as u16);

        let mut mode = XFER_BLOCK_COUNT_EN;
        if read {
            mode |= XFER_READ;
        }
        if num_blocks > 1 {
            mode |= XFER_MULTI;
        }

        let r = self.command(53, arg, Resp::R1, Some(mode));
        if let Err(e) = r {
            log::warn!("sdhcid: CMD53 block PIO command failed: {e}");
            self.reset_and_abort(function);
            return Err(e);
        }
        let resp = r.unwrap();
        let r5_flags = (resp[0] >> 8) as u8;
        log::debug!("sdhcid: CMD53 block PIO R5 flags: {:#04x}", r5_flags);
        if resp[0] & 0xCB00 != 0 {
            log::warn!("sdhcid: CMD53 block PIO fn {function}:{addr:#x} flags error {r5_flags:#04x}");
            self.reset_and_abort(function);
            return Err(Error::new(EIO));
        }

        let words_per_block = blk / 4;
        let mut word_idx = 0;
        let buf_words = buf.as_mut_ptr() as *mut u32;
        for _ in 0..num_blocks {
            if let Err(e) = self.wait_buffer(read) {
                log::warn!("sdhcid: CMD53 block PIO wait_buffer failed: {e}");
                self.reset_and_abort(function);
                return Err(e);
            }
            for _ in 0..words_per_block {
                unsafe {
                    if read {
                        ptr::write_unaligned(buf_words.add(word_idx), self.r32(BUFFER));
                    } else {
                        self.w32(BUFFER, ptr::read_unaligned(buf_words.add(word_idx)));
                    }
                    word_idx += 1;
                }
            }
        }

        if let Err(e) = self.wait_xfer_complete() {
            log::warn!("sdhcid: CMD53 block PIO wait_xfer_complete failed: {e}");
            self.reset_and_abort(function);
            return Err(e);
        }
        Ok(())
    }

    #[allow(dead_code)]
    /// CMD53 IO_RW_EXTENDED read of arbitrary length (block + byte mode).
    pub fn cmd53_read(&mut self, function: u32, addr: u32, inc: bool, buf: &mut [u8]) -> Result<()> {
        let total = buf.len();
        if total == 0 {
            return Ok(());
        }

        let block_size = self.func_block_size(function) as usize;
        let mut offset = 0;

        while offset + block_size <= total {
            let chunk_bytes = ((total - offset) / block_size * block_size).min(MAX_BLOCKS * block_size);
            let num_blocks = chunk_bytes / block_size;
            let dest_buf = &mut buf[offset..offset + chunk_bytes];
            let cur_addr = if inc { addr + offset as u32 } else { addr };

            self.cmd53_transfer_blocks(function, cur_addr, inc, dest_buf, num_blocks, true)?;
            offset += chunk_bytes;
        }

        let rem = total - offset;
        if rem > 0 {
            let cur_addr = if inc { addr + offset as u32 } else { addr };
            let dest_buf = &mut buf[offset..total];
            self.cmd53_transfer_bytes(function, cur_addr, inc, dest_buf, true)?;
        }

        Ok(())
    }

    #[allow(dead_code)]
    /// CMD53 IO_RW_EXTENDED write of arbitrary length (block + byte mode).
    pub fn cmd53_write(&mut self, function: u32, addr: u32, inc: bool, buf: &[u8]) -> Result<()> {
        let total = buf.len();
        if total == 0 {
            return Ok(());
        }

        let mut scratch = buf.to_vec();
        let block_size = self.func_block_size(function) as usize;
        let mut offset = 0;

        while offset + block_size <= total {
            let chunk_bytes = ((total - offset) / block_size * block_size).min(MAX_BLOCKS * block_size);
            let num_blocks = chunk_bytes / block_size;
            let src_buf = &mut scratch[offset..offset + chunk_bytes];
            let cur_addr = if inc { addr + offset as u32 } else { addr };

            self.cmd53_transfer_blocks(function, cur_addr, inc, src_buf, num_blocks, false)?;
            offset += chunk_bytes;
        }

        let rem = total - offset;
        if rem > 0 {
            let cur_addr = if inc { addr + offset as u32 } else { addr };
            let src_buf = &mut scratch[offset..total];
            self.cmd53_transfer_bytes(function, cur_addr, inc, src_buf, false)?;
        }

        Ok(())
    }

    #[allow(dead_code)]
    /// Initialize controller and SDIO card up to transfer state, 4-bit bus,
    /// 512-byte blocks (or 64-byte for BCM F1), and negotiated DMA.
    pub fn init_sdio(base: *mut u8, dt_clock: Option<u32>, irq: Option<IrqWait>) -> Result<Self> {
        let mut this = Self::controller(base, dt_clock, irq)?;
        let caps = this.r32(CAPABILITIES);

        // I/O reset (CCCR 0x06 RES): the card may already be initialised and
        // selected (sdhcid's probe_sdio ran CMD5/CMD3/CMD7 before handing over),
        // and CMD0 does not reset an SDIO card's I/O part. The card may not
        // answer the write that resets it, so the result is ignored.
        let _ = this.cmd52_write(0, 0x06, 0x08);
        thread::sleep(Duration::from_millis(10));

        // CMD0: reset card
        let _ = this.command(0, 0, Resp::None, None);

        // CMD5: query OCR (arg = 0)
        let ocr = this.command(5, 0, Resp::R3, None)?[0];
        let functions = ((ocr >> 28) & 0x7) as u8;
        let start = Instant::now();
        loop {
            let r = this.command(5, ocr & 0x00FF_FF00, Resp::R3, None)?[0];
            if r & (1 << 31) != 0 {
                break;
            }
            if start.elapsed() > Duration::from_secs(2) {
                log::warn!("sdhcid: SDIO card stays busy (CMD5 {:#010x})", r);
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(10));
        }

        // CMD3: get RCA
        this.rca = this.command(3, 0, Resp::R1, None)?[0] >> 16;
        log::info!("sdhcid: SDIO card RCA {:#x}, {} function(s)", this.rca, functions);

        // CMD7: select card
        this.command(7, this.rca << 16, Resp::R1b, None)?;

        if this.quirk_32bit {
            // Broadcom BCM4345 SDIO initialization
            this.set_func_block_size(0, 64)?;
            this.set_func_block_size(1, 64)?;
            this.set_func_block_size(2, 512)?;

            // Enable Function 1: CCCR 0x02 (IO Enable)
            let io_en = this.cmd52_read(0, 0x02)?;
            this.cmd52_write(0, 0x02, io_en | (1 << 1))?;
            let io_start = Instant::now();
            loop {
                let io_ready = this.cmd52_read(0, 0x03)?;
                if io_ready & (1 << 1) != 0 {
                    break;
                }
                if io_start.elapsed() > Duration::from_secs(1) {
                    log::error!("sdhcid: Function 1 failed to become ready");
                    return Err(Error::new(ETIMEDOUT));
                }
                thread::sleep(Duration::from_millis(5));
            }
        } else {
            // Set block size for Function 0 and Function 1 to 512 bytes
            this.cmd52_write(0, 0x10, 0x00)?;
            this.cmd52_write(0, 0x11, 0x02)?;
            this.cmd52_write(0, 0x110, 0x00)?;
            this.cmd52_write(0, 0x111, 0x02)?;

            // Enable Function 1 Code Storage Area (CSA): FBR 0x100 bit 7
            this.wilc_enable_csa()?;

            // Enable Function 1: CCCR 0x02 (IO Enable)
            let io_en = this.cmd52_read(0, 0x02)?;
            this.cmd52_write(0, 0x02, io_en | (1 << 1))?;
            let io_start = Instant::now();
            loop {
                let io_ready = this.cmd52_read(0, 0x03)?;
                if io_ready & (1 << 1) != 0 {
                    break;
                }
                if io_start.elapsed() > Duration::from_secs(1) {
                    log::error!("sdhcid: Function 1 failed to become ready");
                    return Err(Error::new(ETIMEDOUT));
                }
                thread::sleep(Duration::from_millis(5));
            }
        }

        // Enable SDIO card interrupts: CCCR 0x04 (Master Interrupt Enable + Function 1)
        let ien = this.cmd52_read(0, 0x04).unwrap_or(0);
        if let Err(e) = this.cmd52_write(0, 0x04, ien | 0x03) {
            log::warn!("sdhcid: failed to enable SDIO card interrupts (CCCR 0x04): {e}");
        } else {
            let ien_after = this.cmd52_read(0, 0x04).unwrap_or(0);
            log::info!("sdhcid: SDIO card interrupts enabled: CCCR 0x04 {ien:#04x} -> {ien_after:#04x}");
        }

        // Log SDIO card and Function 1 capabilities
        let cccr8 = this.cmd52_read(0, 0x08).unwrap_or(0xFF);
        let fbr1_if = this.cmd52_read(0, 0x100).unwrap_or(0xFF);
        let fbr1_cap = this.cmd52_read(0, 0x102).unwrap_or(0xFF);
        log::info!(
            "sdhcid: SDIO capabilities: CCCR 0x08={cccr8:#04x} (SMB={}, SDC={}), FBR1 0x100={fbr1_if:#04x}, 0x102={fbr1_cap:#04x}",
            (cccr8 >> 1) & 1,
            cccr8 & 1
        );

        // Bus width configuration: support forced 1-bit mode via environment (SDIO_1BIT/SDHCI_1BIT)
        let force_1bit = std::env::var("SDIO_1BIT").is_ok() || std::env::var("SDHCI_1BIT").is_ok();
        let bus_ctrl = this.cmd52_read(0, 0x07)?;
        let hc1_before = this.r8(HOST_CONTROL1);
        if force_1bit {
            log::info!("sdhcid: forcing 1-bit bus mode (SDIO_1BIT/SDHCI_1BIT set)");
            this.cmd52_write(0, 0x07, bus_ctrl & !0x03)?;
            this.w8(HOST_CONTROL1, hc1_before & !(1 << 1));
        } else {
            // 4-bit bus mode: CCCR 0x07 bits [1:0] = 0b10
            this.cmd52_write(0, 0x07, (bus_ctrl & !0x03) | 0x02)?;
            this.w8(HOST_CONTROL1, hc1_before | (1 << 1));
        }
        let cccr7_after = this.cmd52_read(0, 0x07)?;
        let hc1_after = this.r8(HOST_CONTROL1);
        log::info!(
            "sdhcid: bus width config (force_1bit={force_1bit}): CCCR 0x07 {bus_ctrl:#04x} -> {cccr7_after:#04x} (card width bits={:#04b}), HOST_CONTROL1 {hc1_before:#04x} -> {hc1_after:#04x} (host bit 1={})",
            cccr7_after & 0x03,
            (hc1_after >> 1) & 1
        );

        // Switch to high-speed (50 MHz) if the card and host both support it.
        // Per SDIO spec 3.0: set CCCR 0x13 EHS bit (bit 1) to enable high-speed
        // mode on the card, then configure host HC1 bit 2 for high-speed timing.
        // Only attempt on BCM4345 SDIO (quirk_32bit) since non-BCM path (WILC)
        // uses different bus timing and already runs at the correct speed.
        pub const OPT_SDIO_HIGH_SPEED: bool = false;

        let sdio_hs_enabled = if this.quirk_32bit && OPT_SDIO_HIGH_SPEED {
            let cccr13 = this.cmd52_read(0, 0x13).unwrap_or(0);
            let card_supports_hs = (cccr13 & 0x01) != 0; // SHS bit: card supports high-speed
            if card_supports_hs {
                // Set EHS (Enable High Speed) bit
                if let Err(e) = this.cmd52_write(0, 0x13, cccr13 | 0x02) {
                    log::warn!("sdhcid: failed to enable SDIO card high-speed (CCCR 0x13): {e}");
                    false
                } else {
                    let cccr13_after = this.cmd52_read(0, 0x13).unwrap_or(0);
                    let enabled = (cccr13_after & 0x02) != 0;
                    if enabled {
                        // Set host high-speed bit in HOST_CONTROL1 bit 2
                        let hc1 = this.r8(HOST_CONTROL1);
                        this.w8(HOST_CONTROL1, hc1 | (1 << 2));
                        log::info!("sdhcid: SDIO high-speed mode enabled (CCCR 0x13 {cccr13:#04x} -> {cccr13_after:#04x})");
                    } else {
                        log::warn!("sdhcid: SDIO high-speed enable write did not stick (CCCR 0x13 {cccr13_after:#04x})");
                    }
                    enabled
                }
            } else {
                log::info!("sdhcid: SDIO card does not advertise high-speed support (CCCR 0x13={cccr13:#04x})");
                false
            }
        } else {
            false
        };

        // Switch clock: 50 MHz in high-speed mode, 25 MHz otherwise
        if sdio_hs_enabled {
            this.set_clock(50_000_000)?;
        } else {
            this.set_clock(25_000_000)?;
        }
        log::info!(
            "sdhcid: SDIO initialized ({}, 512-byte blocks, clock {} Hz, high-speed={})",
            if (this.r8(HOST_CONTROL1) & (1 << 1)) != 0 { "4-bit" } else { "1-bit" },
            this.sd_clock(),
            sdio_hs_enabled,
        );

        // Setup DMA/ADMA2
        this.setup_dma(caps);

        Ok(this)
    }

    #[allow(dead_code)]
    /// Enable Function 1 Code Storage Area (CSA) via FBR 0x100 bit 7 (CSA Enable).
    pub fn wilc_enable_csa(&mut self) -> Result<()> {
        let fbr0 = self.cmd52_read(0, 0x100).unwrap_or(0);
        self.cmd52_write(0, 0x100, fbr0 | 0x80)?;
        let fbr_after = self.cmd52_read(0, 0x100).unwrap_or(0);
        log::info!("sdhcid: Function 1 CSA enabled: FBR 0x100 {fbr0:#04x} -> {fbr_after:#04x}");
        Ok(())
    }

    #[allow(dead_code)]
    /// Set Code Storage Area (CSA) pointer on Function 0 (registers 0x10C..0x10E).
    pub fn wilc_set_csa_address(&mut self, addr: u32) -> Result<()> {
        self.cmd52_write(0, 0x10C, addr as u8)?;
        self.cmd52_write(0, 0x10D, (addr >> 8) as u8)?;
        self.cmd52_write(0, 0x10E, (addr >> 16) as u8)?;
        Ok(())
    }

    #[allow(dead_code)]
    /// Read 32-bit register from WILC chip.
    pub fn wilc_read_reg(&mut self, addr: u32) -> Result<u32> {
        if addr >= 0xF0 && addr <= 0xFF {
            let b = self.cmd52_read(0, addr)?;
            return Ok(b as u32);
        }
        self.wilc_set_csa_address(addr)?;
        let mut buf = [0u8; 4];
        match self.cmd53_read(0, 0x10F, true, &mut buf) {
            Ok(()) => Ok(u32::from_le_bytes(buf)),
            Err(err) => {
                log::warn!("sdhcid: CMD53 read of {addr:#010x} (inc=true) failed ({err}); trying inc=false");
                self.reset_and_abort(0);
                self.wilc_set_csa_address(addr)?;
                match self.cmd53_read(0, 0x10F, false, &mut buf) {
                    Ok(()) => Ok(u32::from_le_bytes(buf)),
                    Err(err2) => {
                        log::error!("sdhcid: CMD53 read of {addr:#010x} (inc=false) failed ({err2})");
                        self.reset_and_abort(0);
                        Err(err2)
                    }
                }
            }
        }
    }

    #[allow(dead_code)]
    /// Write 32-bit register to WILC chip.
    pub fn wilc_write_reg(&mut self, addr: u32, val: u32) -> Result<()> {
        if addr >= 0xF0 && addr <= 0xFF {
            self.cmd52_write(0, addr, val as u8)?;
            return Ok(());
        }
        self.wilc_set_csa_address(addr)?;
        let bytes = val.to_le_bytes();
        match self.cmd53_write(0, 0x10F, true, &bytes) {
            Ok(()) => Ok(()),
            Err(err) => {
                log::warn!("sdhcid: CMD53 write of {addr:#010x} (inc=true) failed ({err}); trying inc=false");
                self.reset_and_abort(0);
                self.wilc_set_csa_address(addr)?;
                match self.cmd53_write(0, 0x10F, false, &bytes) {
                    Ok(()) => Ok(()),
                    Err(err2) => {
                        log::error!("sdhcid: CMD53 write of {addr:#010x} (inc=false) failed ({err2})");
                        self.reset_and_abort(0);
                        Err(err2)
                    }
                }
            }
        }
    }

    #[allow(dead_code)]
    /// Write contiguous data block to WILC internal memory.
    /// Handles full 512-byte blocks via CMD53 block mode, and cleanly programs the
    /// CSA address pointer for any non-block remainder tail (total % 512 != 0).
    pub fn wilc_write_block(&mut self, addr: u32, data: &[u8]) -> Result<()> {
        let total = data.len();
        if total == 0 {
            return Ok(());
        }

        let mut scratch = data.to_vec();
        let full_blocks = total / BLOCK;
        let mut block_idx = 0;

        // 1. Transfer full 512-byte blocks (in chunks of up to 8 blocks = 4096 bytes)
        while block_idx < full_blocks {
            let blocks_left = full_blocks - block_idx;
            let num_blocks = blocks_left.min(8);
            let chunk_bytes = num_blocks * BLOCK;
            let chunk_addr = addr + (block_idx * BLOCK) as u32;

            self.wilc_set_csa_address(chunk_addr)?;

            let start = block_idx * BLOCK;
            let end = start + chunk_bytes;
            self.cmd53_transfer_blocks(0, 0x10F, true, &mut scratch[start..end], num_blocks, false)?;

            block_idx += num_blocks;
        }

        // 2. Transfer remainder bytes (tail: total % 512 != 0)
        let rem_start = full_blocks * BLOCK;
        let rem_bytes = total - rem_start;
        if rem_bytes > 0 {
            let tail_addr = addr + rem_start as u32;
            let tail_data = &scratch[rem_start..total];
            let mut tail_buf = tail_data.to_vec();

            // Explicitly set the CSA address for the tail!
            self.wilc_set_csa_address(tail_addr)?;

            let byte_mode_ok = match self.cmd53_transfer_bytes(0, 0x10F, true, &mut tail_buf, false) {
                Ok(()) if rem_bytes >= 4 => {
                    let head_word = self.wilc_read_reg(tail_addr)?;
                    let exp_head = u32::from_le_bytes(tail_data[0..4].try_into().unwrap());

                    let last_w_idx = (rem_bytes / 4) - 1;
                    let last_w_addr = tail_addr + (last_w_idx * 4) as u32;
                    let tail_word = self.wilc_read_reg(last_w_addr)?;
                    let exp_tail = u32::from_le_bytes(tail_data[last_w_idx * 4..last_w_idx * 4 + 4].try_into().unwrap());

                    if head_word == exp_head && tail_word == exp_tail {
                        log::info!(
                            "sdhcid: tail of {rem_bytes} bytes at {tail_addr:#010x} written and verified via CMD53 byte mode"
                        );
                        true
                    } else {
                        log::warn!(
                            "sdhcid: CMD53 byte mode tail write to {tail_addr:#010x} verification failed (head: exp {exp_head:#010x} got {head_word:#010x}, tail: exp {exp_tail:#010x} got {tail_word:#010x}); falling back to word writes"
                        );
                        false
                    }
                }
                Ok(()) => false,
                Err(err) => {
                    log::warn!(
                        "sdhcid: CMD53 byte mode transfer of {rem_bytes} bytes to {tail_addr:#010x} failed: {err}; falling back to word writes"
                    );
                    false
                }
            };

            if !byte_mode_ok {
                // Fallback: write the remainder 32-bit word by word using wilc_write_reg
                let words = rem_bytes / 4;
                for w in 0..words {
                    let w_offset = w * 4;
                    let val = u32::from_le_bytes(tail_data[w_offset..w_offset + 4].try_into().unwrap());
                    self.wilc_write_reg(tail_addr + w_offset as u32, val)?;
                }
                let byte_rem = rem_bytes % 4;
                if byte_rem > 0 {
                    let b_offset = words * 4;
                    for b in 0..byte_rem {
                        self.wilc_set_csa_address(tail_addr + (b_offset + b) as u32)?;
                        self.cmd52_write(0, 0x10F, tail_data[b_offset + b])?;
                    }
                }
                log::info!("sdhcid: tail of {rem_bytes} bytes at {tail_addr:#010x} written via word fallback");
            }
        }

        Ok(())
    }

    /// CMD6 SWITCH_FUNC with a 64-byte status block read back.
    fn switch_function(&self, arg: u32) -> Result<[u8; 64]> {
        self.w16(BLOCK_SIZE, 64);
        self.w16(BLOCK_COUNT, 1);
        self.command(6, arg, Resp::R1, Some(XFER_BLOCK_COUNT_EN | XFER_READ))?;
        let err_mask = self.error_mask();
        let mut status = 0;
        self.wait_irq("CMD6 status", 1000, |s| {
            status = s.r32(INT_STATUS);
            (status & (INT_BUF_READ_READY | err_mask) != 0)
                || (s.is_esdhc && (s.r32(PRESENT_STATE) & PRSTATE_BREN != 0))
        })?;
        if status & err_mask != 0 {
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            return Err(Error::new(EIO));
        }
        self.w32(INT_STATUS, INT_BUF_READ_READY);
        let mut out = [0u8; 64];
        for w in 0..16 {
            out[w * 4..w * 4 + 4].copy_from_slice(&self.r32(BUFFER).to_le_bytes());
        }
        self.wait_xfer_complete()?;
        Ok(out)
    }

    /// Switch the card to high speed (SDR25, 50 MHz) if it supports it.
    /// CMD6 status: function group 1 support at bits 415:400 (bytes 12-13),
    /// selected function at bits 379:376 (low nibble of byte 16).
    fn enable_high_speed(&self) -> bool {
        let Ok(query) = self.switch_function(0x00FF_FFF1) else { return false };
        if query[13] & (1 << 1) == 0 {
            log::info!("sdhcid: card has no high-speed mode");
            return false;
        }
        match self.switch_function(0x80FF_FFF1) {
            Ok(set) if set[16] & 0xF == 1 => true,
            Ok(set) => {
                log::warn!("sdhcid: high-speed switch refused ({:#x})", set[16]);
                false
            }
            Err(err) => {
                log::warn!("sdhcid: high-speed switch failed: {}", err);
                false
            }
        }
    }
}

/// Card capacity in 512-byte blocks from the CSD register. The SDHCI R2
/// response holds CSD bits 127:8 in RESPONSE bits 119:0.
fn csd_blocks(r: &[u32; 4]) -> u64 {
    let bit = |n: u32| -> u64 {
        let n = n - 8;
        u64::from((r[(n / 32) as usize] >> (n % 32)) & 1)
    };
    let field = |hi: u32, lo: u32| (lo..=hi).rev().fold(0u64, |acc, n| (acc << 1) | bit(n));
    match field(127, 126) {
        0 => {
            // CSD 1.0
            let c_size = field(73, 62);
            let mult = field(49, 47);
            let read_bl_len = field(83, 80);
            ((c_size + 1) << (mult + 2)) << read_bl_len >> 9
        }
        _ => {
            // CSD 2.0 (SDHC/SDXC): (C_SIZE + 1) * 512 KiB
            (field(69, 48) + 1) * 1024
        }
    }
}

impl Disk for Sdhci {
    fn block_size(&self) -> u32 {
        BLOCK as u32
    }

    fn size(&self) -> u64 {
        self.blocks * BLOCK as u64
    }

    async fn read(&mut self, block: u64, buffer: &mut [u8]) -> Result<usize> {
        if buffer.len() % BLOCK != 0 {
            return Err(Error::new(EINVAL));
        }
        let total = buffer.len() / BLOCK;
        let mut done = 0;
        while done < total {
            let n = (total - done).min(MAX_BLOCKS);
            let ptr = buffer[done * BLOCK..].as_mut_ptr();
            self.transfer(block + done as u64, ptr, n, true)?;
            done += n;
        }
        Ok(buffer.len())
    }

    async fn write(&mut self, block: u64, buffer: &[u8]) -> Result<usize> {
        if buffer.len() % BLOCK != 0 {
            return Err(Error::new(EINVAL));
        }
        let total = buffer.len() / BLOCK;
        let mut done = 0;
        while done < total {
            let n = (total - done).min(MAX_BLOCKS);
            let ptr = buffer[done * BLOCK..].as_ptr() as *mut u8;
            self.transfer(block + done as u64, ptr, n, false)?;
            done += n;
        }
        Ok(buffer.len())
    }

    async unsafe fn read_dma(
        &mut self,
        block: u64,
        physical_buffer: PhysAddr,
        num_sectors: u32,
    ) -> Result<()> {
        if self.dma.is_some() {
            let mut done = 0;
            let total = num_sectors as usize;
            while done < total {
                let n = (total - done).min(MAX_BLOCKS);
                let phys = physical_buffer.as_usize() + done * BLOCK;
                self.transfer_adma2_phys(block + done as u64, phys, n, true)?;
                done += n;
            }
            Ok(())
        } else {
            Err(Error::new(EOPNOTSUPP))
        }
    }

    async unsafe fn write_dma(
        &mut self,
        block: u64,
        physical_buffer: PhysAddr,
        num_sectors: u32,
    ) -> Result<()> {
        if self.dma.is_some() {
            let mut done = 0;
            let total = num_sectors as usize;
            while done < total {
                let n = (total - done).min(MAX_BLOCKS);
                let phys = physical_buffer.as_usize() + done * BLOCK;
                self.transfer_adma2_phys(block + done as u64, phys, n, false)?;
                done += n;
            }
            Ok(())
        } else {
            Err(Error::new(EOPNOTSUPP))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[no_mangle]
    pub extern "C" fn redox_munmap_v1(_addr: *mut (), _size: usize) -> isize {
        0
    }

    #[no_mangle]
    pub extern "C" fn redox_event_queue_destroy_v1(_fd: usize) -> isize {
        0
    }

    #[test]
    fn test_adma2_desc32_layout() {
        assert_eq!(core::mem::size_of::<Adma2Desc32>(), 8);
        let mut desc = Adma2Desc32::default();
        desc.set(ADMA2_VALID | ADMA2_END | ADMA2_ACT_TRAN, 512, 0x1234_5678);

        let bytes = unsafe {
            core::slice::from_raw_parts(&desc as *const _ as *const u8, 8)
        };
        // Attr: 0x0023, Len: 0x0200, Addr: 0x12345678 in LE
        assert_eq!(bytes, &[0x23, 0x00, 0x00, 0x02, 0x78, 0x56, 0x34, 0x12]);
    }

    #[test]
    fn test_adma2_desc64_layout() {
        assert_eq!(core::mem::size_of::<Adma2Desc64>(), 12);
        let mut desc = Adma2Desc64::default();
        desc.set(ADMA2_VALID | ADMA2_END | ADMA2_ACT_TRAN, 0, 0x0000_0001_8765_4321);

        let bytes = unsafe {
            core::slice::from_raw_parts(&desc as *const _ as *const u8, 12)
        };
        // Attr: 0x0023, Len: 0x0000 (64 KiB), Addr_lo: 0x87654321, Addr_hi: 0x00000001
        assert_eq!(
            bytes,
            &[0x23, 0x00, 0x00, 0x00, 0x21, 0x43, 0x65, 0x87, 0x01, 0x00, 0x00, 0x00]
        );
    }

    #[test]
    fn test_adma2_constants() {
        assert_eq!(ADMA_SYS_ADDR, 0x58);
        assert_eq!(ADMA_SYS_ADDR_HI, 0x5C);
        assert_eq!(ADMA_ERROR_STATUS, 0x54);
        assert_eq!(XFER_DMA_EN, 0x01);
        assert_eq!(CAPS_ADMA2, 1 << 19);
        assert_eq!(CAPS_64BIT, 1 << 28);
        assert_eq!(HOST_CTRL_DMA_32BIT, 0x10);
        assert_eq!(HOST_CTRL_DMA_64BIT, 0x18);
    }

    #[test]
    fn test_bcm2835_32bit_quirks() {
        let mut mock_regs = [0u32; 64]; // 256 bytes
        let base_ptr = mock_regs.as_mut_ptr() as *mut u8;

        let sdhci = Sdhci {
            irq: None,
            base: base_ptr,
            base_clock: 250_000_000,
            version: 2,
            rca: 0,
            high_capacity: false,
            blocks: 0,
            dma: None,
            quirk_32bit: true,
            quirk_write_delay: true,
            is_esdhc: false,
            esdhc_be: false,
            shadow_blksz_and_count: Cell::new(0),
            need_update_blk: Cell::new(false),
            shadow_cmd_and_mode: Cell::new(0),
            func_block_sizes: [64, 64, 512, 512, 512, 512, 512, 512],
        };

        assert!(sdhci.is_quirk_32bit());
        assert_eq!(sdhci.func_block_size(0), 64);
        assert_eq!(sdhci.func_block_size(1), 64);
        assert_eq!(sdhci.func_block_size(2), 512);

        // Test 8-bit read-modify-write:
        // Word at 0x28 contains: 0x28 (byte 0), 0x29 (byte 1), 0x2A (byte 2), 0x2B (byte 3)
        sdhci.w32(0x28, 0x1122_3344);
        assert_eq!(sdhci.r8(0x28), 0x44);
        assert_eq!(sdhci.r8(0x29), 0x33);
        assert_eq!(sdhci.r8(0x2A), 0x22);
        assert_eq!(sdhci.r8(0x2B), 0x11);

        // Modify byte 1 (0x29) only
        sdhci.w8(0x29, 0xAA);
        assert_eq!(sdhci.r32(0x28), 0x1122_AA44);
        assert_eq!(sdhci.r8(0x28), 0x44);
        assert_eq!(sdhci.r8(0x29), 0xAA);

        // Test 16-bit TRANSFER_MODE and COMMAND shadow (FreeBSD bcm2835_sdhci model):
        // Writing TRANSFER_MODE (0x0C) should be shadowed
        sdhci.w16(TRANSFER_MODE, 0x1234);
        assert_eq!(sdhci.r16(TRANSFER_MODE), 0x1234);
        // Word at 0x0C should not have been updated in hardware yet
        assert_eq!(sdhci.r32(TRANSFER_MODE), 0);

        // Writing BLOCK_SIZE and BLOCK_COUNT: queued until command
        sdhci.w16(BLOCK_SIZE, 64);
        sdhci.w16(BLOCK_COUNT, 10);
        assert_eq!(sdhci.r16(BLOCK_SIZE), 64);
        assert_eq!(sdhci.r16(BLOCK_COUNT), 10);
        assert_eq!(sdhci.r32(BLOCK_SIZE), 0);

        // Writing COMMAND (0x0E) writes queued BLOCK_SIZE (0x04) and TRANSFER_MODE (0x0C)
        sdhci.w16(0x0E, 0x5678);
        assert_eq!(sdhci.r32(BLOCK_SIZE), (10 << 16) | 64);
        assert_eq!(sdhci.r32(TRANSFER_MODE), 0x5678_1234);
        assert_eq!(sdhci.r16(0x0E), 0x5678);
    }

    #[test]
    fn test_cmd53_chunk_address_stepping() {
        let block_size = 64usize;
        let total = 32768usize;
        let base_addr = 0x8000u32;
        let inc = true;

        let mut offset = 0;
        let mut addrs = Vec::new();
        while offset + block_size <= total {
            let chunk_bytes = ((total - offset) / block_size * block_size).min(MAX_BLOCKS * block_size);
            let cur_addr = if inc { base_addr + offset as u32 } else { base_addr };
            addrs.push((cur_addr, chunk_bytes));
            offset += chunk_bytes;
        }
        let rem = total - offset;
        if rem > 0 {
            let cur_addr = if inc { base_addr + offset as u32 } else { base_addr };
            addrs.push((cur_addr, rem));
        }

        // 32768 bytes with MAX_BLOCKS=128, block_size=64 (8192 bytes per chunk):
        // 4 chunks of 8192 bytes each, with incremental addresses stepping by 0x2000
        assert_eq!(addrs.len(), 4);
        assert_eq!(addrs[0], (0x8000, 8192));
        assert_eq!(addrs[1], (0xa000, 8192));
        assert_eq!(addrs[2], (0xc000, 8192));
        assert_eq!(addrs[3], (0xe000, 8192));
    }

    #[test]
    fn test_esdhc_be_and_clock_dividers() {
        assert_eq!(Sdhci::esdhc_clock_dividers(700_000_000, 50_000_000), (1, 6));
        assert_eq!(Sdhci::esdhc_clock_dividers(700_000_000, 25_000_000), (1, 13));
        assert_eq!(Sdhci::esdhc_clock_dividers(700_000_000, 400_000), (64, 13));

        let mut mock_regs = [0u32; 64];
        let sdhci = Sdhci {
            irq: None,
            base: mock_regs.as_mut_ptr() as *mut u8,
            base_clock: 700_000_000,
            version: 2,
            rca: 0,
            high_capacity: false,
            blocks: 0,
            dma: None,
            quirk_32bit: true,
            quirk_write_delay: false,
            is_esdhc: true,
            esdhc_be: true,
            shadow_blksz_and_count: Cell::new(0),
            need_update_blk: Cell::new(false),
            shadow_cmd_and_mode: Cell::new(0),
            func_block_sizes: [512; 8],
        };
        sdhci.w32(CLOCK_CONTROL, 0x000E_0168);
        assert_eq!(mock_regs[CLOCK_CONTROL / 4], 0x6801_0E00);
        assert_eq!(sdhci.sd_clock(), 50_000_000);
    }
}
