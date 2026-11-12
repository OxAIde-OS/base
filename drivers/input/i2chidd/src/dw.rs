//! Intel Serial-IO I2C (Synopsys DesignWare core with LPSS private
//! registers) on Haswell/Lynx Point-LP, polled master transfers.
//!
//! Register map and the Haswell bring-up steps (enable the functional
//! clock, pulse the LPSS reset, software mode) follow FreeBSD's ig4(4)
//! driver (BSD-2-Clause, sys/dev/ichiic), except the reset polarity,
//! which on the SP3's Lynx Point-LP is 0 = reset, 3 = running.

use std::time::{Duration, Instant};

pub const CTL: usize = 0x00;
pub const TAR: usize = 0x04;
pub const DATA_CMD: usize = 0x10;
pub const SS_SCL_HCNT: usize = 0x14;
pub const SS_SCL_LCNT: usize = 0x18;
pub const FS_SCL_HCNT: usize = 0x1C;
pub const FS_SCL_LCNT: usize = 0x20;
pub const INTR_MASK: usize = 0x30;
pub const RAW_INTR_STAT: usize = 0x34;
pub const RX_TL: usize = 0x38;
pub const TX_TL: usize = 0x3C;
pub const CLR_INTR: usize = 0x40;
pub const CLR_TX_ABORT: usize = 0x54;
pub const I2C_EN: usize = 0x6C;
pub const I2C_STA: usize = 0x70;
pub const RXFLR: usize = 0x78;
pub const SDA_HOLD: usize = 0x7C;
pub const TX_ABRT_SOURCE: usize = 0x80;
pub const ENABLE_STATUS: usize = 0x9C;
pub const COMP_PARAM1: usize = 0xF4;
pub const COMP_VER: usize = 0xF8;
pub const COMP_TYPE: usize = 0xFC;
pub const CLK_PARMS: usize = 0x800;
pub const RESETS_HSW: usize = 0x804;
pub const GENERAL: usize = 0x808;

const CTL_MASTER: u32 = 0x01;
const CTL_SPEED_STD: u32 = 0x02;
const CTL_SPEED_FAST: u32 = 0x04;
const CTL_RESTARTEN: u32 = 0x20;
const CTL_SLAVE_DISABLE: u32 = 0x40;
const DATA_RESTART: u32 = 0x400;
const DATA_STOP: u32 = 0x200;
const DATA_READ: u32 = 0x100;
const INTR_TX_ABRT: u32 = 0x40;
const INTR_STOP_DET: u32 = 0x200;
const STATUS_TX_NOTFULL: u32 = 0x02;
const COMP_TYPE_DW: u32 = 0x4457_0140;
const COMP_MIN_VER: u32 = 0x3131_352A;
const GENERAL_SWMODE: u32 = 0x04;

pub struct Timing {
    pub hcnt: u32,
    pub lcnt: u32,
    pub hold: u32,
    pub fast: bool,
}

pub struct Dw {
    base: *mut u8,
    /// Target address the enabled controller is set up for. TAR can only be
    /// written while disabled, and toggling enable costs milliseconds, so it
    /// is done only when the address changes.
    tar: core::cell::Cell<Option<u16>>,
}

#[derive(Debug)]
#[allow(dead_code)] // fields are for Debug output
pub enum Error {
    NotDesignWare(u32),
    OldCore(u32),
    EnableTimeout,
    Abort(u32),
    Timeout(&'static str),
}

fn delay(d: Duration) {
    let until = Instant::now() + d;
    while Instant::now() < until {
        std::thread::yield_now();
    }
}

impl Dw {
    /// # Safety
    /// `base` must map the controller's 4 KiB MMIO window (uncached).
    pub unsafe fn new(base: *mut u8) -> Self {
        Dw { base, tar: core::cell::Cell::new(None) }
    }
    pub fn read(&self, off: usize) -> u32 {
        unsafe { core::ptr::read_volatile(self.base.add(off) as *const u32) }
    }
    pub fn write(&self, off: usize, v: u32) {
        unsafe { core::ptr::write_volatile(self.base.add(off) as *mut u32, v) }
    }

    fn set_enable(&self, on: bool) -> Result<(), Error> {
        if !on {
            self.tar.set(None);
        }
        self.write(INTR_MASK, 0);
        if on {
            self.read(CLR_INTR);
        }
        self.write(I2C_EN, on as u32);
        for _ in 0..100 {
            if (self.read(ENABLE_STATUS) & 1) == on as u32 {
                return Ok(());
            }
            delay(Duration::from_millis(1));
        }
        Err(Error::EnableTimeout)
    }

    /// Haswell LPSS bring-up and master configuration.
    pub fn init(&self, t: &Timing) -> Result<(), Error> {
        let clk = self.read(CLK_PARMS);
        if clk & 1 == 0 {
            self.write(CLK_PARMS, clk | 1); // functional clock on
        }
        // LPSS private reset register: 0 holds the core in reset, 3 runs it
        // (measured on the SP3: it reads 3 while the core answers).
        self.write(RESETS_HSW, 0);
        delay(Duration::from_micros(10));
        self.write(RESETS_HSW, 3);
        let mut ty = self.read(COMP_TYPE);
        for _ in 0..100 {
            if ty == COMP_TYPE_DW {
                break;
            }
            delay(Duration::from_micros(10));
            ty = self.read(COMP_TYPE);
        }
        if ty != COMP_TYPE_DW {
            return Err(Error::NotDesignWare(ty));
        }
        let general = self.read(GENERAL);
        if general & GENERAL_SWMODE == 0 {
            self.write(GENERAL, general | GENERAL_SWMODE);
        }
        let ver = self.read(COMP_VER);
        if ver < COMP_MIN_VER {
            return Err(Error::OldCore(ver));
        }
        self.set_enable(false)?;
        self.read(CLR_INTR);
        self.write(INTR_MASK, 0);
        if t.fast {
            self.write(FS_SCL_HCNT, t.hcnt);
            self.write(FS_SCL_LCNT, t.lcnt);
        } else {
            self.write(SS_SCL_HCNT, t.hcnt);
            self.write(SS_SCL_LCNT, t.lcnt);
        }
        self.write(SDA_HOLD, t.hold);
        self.write(RX_TL, 0);
        self.write(TX_TL, 0);
        self.write(
            CTL,
            CTL_MASTER
                | CTL_SLAVE_DISABLE
                | CTL_RESTARTEN
                | if t.fast { CTL_SPEED_FAST } else { CTL_SPEED_STD },
        );
        Ok(())
    }

    /// Write `w`, then (repeated start) read `rlen` bytes from 7-bit `addr`.
    pub fn xfer(&self, addr: u16, w: &[u8], rlen: usize) -> Result<Vec<u8>, Error> {
        if self.tar.get() != Some(addr) || self.read(ENABLE_STATUS) & 1 == 0 {
            self.tar.set(None);
            self.set_enable(false)?;
            self.write(TAR, u32::from(addr));
            self.set_enable(true)?;
            self.tar.set(Some(addr));
        }
        self.read(CLR_INTR);

        let deadline = Instant::now() + Duration::from_millis(200);
        let wait_tx = |dw: &Dw| -> Result<(), Error> {
            while dw.read(I2C_STA) & STATUS_TX_NOTFULL == 0 {
                if dw.read(RAW_INTR_STAT) & INTR_TX_ABRT != 0 {
                    return Err(dw.abort());
                }
                if Instant::now() > deadline {
                    return Err(Error::Timeout("tx fifo"));
                }
                core::hint::spin_loop(); // a byte takes ~25 us at 400 kHz; yielding costs far more
            }
            Ok(())
        };

        for (i, &b) in w.iter().enumerate() {
            wait_tx(self)?;
            let stop = if rlen == 0 && i + 1 == w.len() { DATA_STOP } else { 0 };
            self.write(DATA_CMD, u32::from(b) | stop);
        }

        let mut out = Vec::with_capacity(rlen);
        let mut issued = 0usize;
        while out.len() < rlen {
            // Keep a few read commands queued, without overrunning the RX FIFO.
            while issued < rlen && issued - out.len() < 8 {
                wait_tx(self)?;
                let mut cmd = DATA_READ;
                if issued == 0 && !w.is_empty() {
                    cmd |= DATA_RESTART;
                }
                if issued + 1 == rlen {
                    cmd |= DATA_STOP;
                }
                self.write(DATA_CMD, cmd);
                issued += 1;
            }
            if self.read(RAW_INTR_STAT) & INTR_TX_ABRT != 0 {
                return Err(self.abort());
            }
            if self.read(RXFLR) > 0 {
                out.push((self.read(DATA_CMD) & 0xff) as u8);
                continue;
            }
            if Instant::now() > deadline {
                return Err(Error::Timeout("rx"));
            }
            core::hint::spin_loop(); // a byte takes ~25 us at 400 kHz; yielding costs far more
        }
        // Wait for the STOP condition.
        while self.read(RAW_INTR_STAT) & INTR_STOP_DET == 0 {
            if self.read(RAW_INTR_STAT) & INTR_TX_ABRT != 0 {
                return Err(self.abort());
            }
            if Instant::now() > deadline {
                return Err(Error::Timeout("stop"));
            }
            core::hint::spin_loop(); // a byte takes ~25 us at 400 kHz; yielding costs far more
        }
        self.read(CLR_INTR);
        Ok(out)
    }

    fn abort(&self) -> Error {
        let src = self.read(TX_ABRT_SOURCE);
        self.read(CLR_TX_ABORT);
        self.read(CLR_INTR);
        Error::Abort(src)
    }
}
