//! SD Host Controller (SDHCI) and SD card protocol, PIO. Waits for
//! controller status poll briefly, then sleep on the interrupt.
//!
//! Register layout and command flow from the SD Association's "SD Host
//! Controller Simplified Specification" (v3.00+) and "Physical Layer
//! Simplified Specification". Works on standard SDHCI 3.0 hosts such as the
//! Arasan 8.9a (Zynq UltraScale+) and the BCM2711 emmc2.

use std::cell::RefCell;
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
const ADMA_ERROR_STATUS: usize = 0x54; // u8
const ADMA_SYS_ADDR: usize = 0x58; // u32 (low half)
const ADMA_SYS_ADDR_HI: usize = 0x5C; // u32 (high half)
const HOST_VERSION: usize = 0xFE; // u16

// PRESENT_STATE
const CMD_INHIBIT: u32 = 1 << 0;
const DAT_INHIBIT: u32 = 1 << 1;
const CARD_INSERTED: u32 = 1 << 16;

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
}

unsafe impl Send for Sdhci {}

impl Sdhci {
    fn set_dma_select(&self, mode: DmaMode) {
        let ctrl = self.r8(HOST_CONTROL1) & !HOST_CTRL_DMA_MASK;
        self.w8(HOST_CONTROL1, ctrl | mode.select_bits());
    }
    fn r8(&self, reg: usize) -> u8 {
        unsafe { ptr::read_volatile(self.base.add(reg)) }
    }
    fn w8(&self, reg: usize, v: u8) {
        unsafe { ptr::write_volatile(self.base.add(reg), v) }
    }
    fn r16(&self, reg: usize) -> u16 {
        unsafe { ptr::read_volatile(self.base.add(reg) as *const u16) }
    }
    fn w16(&self, reg: usize, v: u16) {
        unsafe { ptr::write_volatile(self.base.add(reg) as *mut u16, v) }
    }
    fn r32(&self, reg: usize) -> u32 {
        unsafe { ptr::read_volatile(self.base.add(reg) as *const u32) }
    }
    fn w32(&self, reg: usize, v: u32) {
        unsafe { ptr::write_volatile(self.base.add(reg) as *mut u32, v) }
    }

    fn wait(&self, what: &str, timeout_ms: u64, mut done: impl FnMut(&Self) -> bool) -> Result<()> {
        let start = Instant::now();
        loop {
            if done(self) {
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(timeout_ms) {
                log::warn!("sdhcid: timeout waiting for {what}");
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
                log::warn!("sdhcid: timeout waiting for {what}");
                return Err(Error::new(ETIMEDOUT));
            }
            irq.sleep();
        }
    }

    fn reset(&self, bits: u8) -> Result<()> {
        self.w8(SOFTWARE_RESET, bits);
        self.wait("reset", 100, |s| s.r8(SOFTWARE_RESET) & bits == 0)
    }

    /// Set the SD clock to at most `hz`.
    fn set_clock(&self, hz: u32) -> Result<()> {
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
        let c = u32::from(self.r16(CLOCK_CONTROL));
        let div = if self.version >= 2 { ((c >> 8) & 0xFF) | (((c >> 6) & 0x3) << 8) } else { (c >> 8) & 0xFF };
        if div == 0 { self.base_clock } else { self.base_clock / (2 * div) }
    }

    fn command(&self, index: u16, arg: u32, resp: Resp, data: Option<u16>) -> Result<[u32; 4]> {
        let mut inhibit = CMD_INHIBIT;
        if data.is_some() || matches!(resp, Resp::R1b) {
            inhibit |= DAT_INHIBIT;
        }
        self.wait("command line", 1000, |s| s.r32(PRESENT_STATE) & inhibit == 0)?;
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
        self.w32(TRANSFER_MODE, (u32::from(cmd) << 16) | u32::from(mode));

        let mut status = 0;
        let r = self.wait_irq("command complete", 1000, |s| {
            status = s.r32(INT_STATUS);
            status & (INT_CMD_COMPLETE | INT_ERROR) != 0
        });
        if r.is_err() || status & INT_ERROR != 0 {
            log::debug!("sdhcid: CMD{} arg {:#x}: status {:#010x}", index, arg, status);
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            return Err(Error::new(EIO));
        }
        self.w32(INT_STATUS, INT_CMD_COMPLETE);
        let out = [self.r32(RESPONSE), self.r32(RESPONSE + 4), self.r32(RESPONSE + 8), self.r32(RESPONSE + 12)];
        if matches!(resp, Resp::R1b) {
            self.wait_xfer_complete()?;
        }
        Ok(out)
    }

    fn wait_xfer_complete(&self) -> Result<()> {
        let mut status = 0;
        self.wait_irq("transfer complete", 2000, |s| {
            status = s.r32(INT_STATUS);
            status & (INT_XFER_COMPLETE | INT_ERROR) != 0
        })?;
        if status & INT_ERROR != 0 {
            let adma_err = self.r8(ADMA_ERROR_STATUS);
            log::warn!("sdhcid: data error, status {:#010x}, adma error {:#02x}", status, adma_err);
            self.w32(INT_STATUS, 0xFFFF_FFFF);
            let _ = self.reset(RESET_CMD | RESET_DAT);
            if let Some(ref dma) = self.dma {
                self.set_dma_select(dma.mode);
            }
            return Err(Error::new(EIO));
        }
        self.w32(INT_STATUS, INT_XFER_COMPLETE);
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
    fn controller(base: *mut u8, dt_clock: Option<u32>, irq: Option<IrqWait>) -> Result<Self> {
        let signals = if irq.is_some() { INT_SIGNALS } else { 0 };
        let mut this = Self { irq: irq.map(RefCell::new), base, base_clock: 0, version: 0, rca: 0, high_capacity: false, blocks: 0, dma: None };
        this.reset(RESET_ALL)?;
        this.version = this.r16(HOST_VERSION) & 0xFF;
        let caps = this.r32(CAPABILITIES);
        let caps_clock = ((caps >> 8) & 0xFF) * 1_000_000;
        this.base_clock = dt_clock.filter(|&c| c != 0).unwrap_or(caps_clock);
        log::info!(
            "sdhcid: SDHCI spec v{}, capabilities {:#010x}, base clock {} Hz",
            this.version + 1,
            caps,
            this.base_clock
        );
        if this.base_clock == 0 {
            log::error!("sdhcid: unknown base clock (no clock-frequency, capabilities say 0)");
            return Err(Error::new(ENODEV));
        }
        if this.r32(PRESENT_STATE) & CARD_INSERTED == 0 {
            log::warn!("sdhcid: no card detected (trying anyway)");
        }

        // 3.3 V, bus power on
        this.w8(POWER_CONTROL, (0b111 << 1) | 1);
        this.w8(TIMEOUT_CONTROL, 0x0E);
        this.w32(INT_STATUS_ENABLE, 0xFFFF_FFFF);
        this.w32(INT_SIGNAL_ENABLE, signals);
        this.w8(HOST_CONTROL1, 0); // 1-bit, default speed
        this.set_clock(400_000)?;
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
        this.w8(HOST_CONTROL1, this.r8(HOST_CONTROL1) | (1 << 1));
        if !this.high_capacity {
            this.command(16, BLOCK as u32, Resp::R1, None)?;
        }
        // High speed (50 MHz) when the card, the host and the bus allow it.
        let host_hs = caps & CAPS_HIGH_SPEED != 0;
        let mode = if host_hs && this.enable_high_speed() {
            this.w8(HOST_CONTROL1, this.r8(HOST_CONTROL1) | (1 << 2));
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

        this.dma = match dma_mode {
            Some(mode) => match AdmaState::new(mode) {
                Ok(dma_state) => {
                    this.set_dma_select(mode);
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

        Ok(this)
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
        for b in 0..count {
            let mut status = 0;
            self.wait_irq("buffer ready", 1000, |s| {
                status = s.r32(INT_STATUS);
                status & (ready | INT_ERROR) != 0
            })?;
            if status & INT_ERROR != 0 {
                log::warn!("sdhcid: CMD{index} block {}: status {:#010x}", block + b as u64, status);
                self.w32(INT_STATUS, 0xFFFF_FFFF);
                let _ = self.reset(RESET_CMD | RESET_DAT);
                return Err(Error::new(EIO));
            }
            self.w32(INT_STATUS, ready);
            let words = unsafe { buf.add(b * BLOCK) } as *mut u32;
            for w in 0..BLOCK / 4 {
                unsafe {
                    if read {
                        ptr::write_unaligned(words.add(w), self.r32(BUFFER));
                    } else {
                        self.w32(BUFFER, ptr::read_unaligned(words.add(w)));
                    }
                }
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
    fn cmd52_read(&self, function: u32, addr: u32) -> Result<u8> {
        let arg = (function & 7) << 28 | (addr & 0x1_FFFF) << 9;
        let r = self.command(52, arg, Resp::R1, None)?[0];
        if r & 0xCB00 != 0 {
            log::warn!("sdhcid: CMD52 {function}:{addr:#x} flags {:#04x}", (r >> 8) & 0xFF);
            return Err(Error::new(EIO));
        }
        Ok(r as u8)
    }

    /// CMD6 SWITCH_FUNC with a 64-byte status block read back.
    fn switch_function(&self, arg: u32) -> Result<[u8; 64]> {
        self.w16(BLOCK_SIZE, 64);
        self.w16(BLOCK_COUNT, 1);
        self.command(6, arg, Resp::R1, Some(XFER_BLOCK_COUNT_EN | XFER_READ))?;
        let mut status = 0;
        self.wait_irq("CMD6 status", 1000, |s| {
            status = s.r32(INT_STATUS);
            status & (INT_BUF_READ_READY | INT_ERROR) != 0
        })?;
        if status & INT_ERROR != 0 {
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
}
