//! Synopsys DesignWare USB 2.0 OTG core ("DWC2") in host mode, slave (FIFO, no DMA) operation.
//!
//! Register layout and host channel semantics: FreeBSD `sys/dev/usb/controller/dwc_otgreg.h` (BSD-2-Clause,
//! (c) Hans Petter Selasky) and the register map in Zephyr's `drivers/usb/udc/udc_dwc2.h` (Apache-2.0).
//! Only non-split high-speed transactions are implemented: one packet per channel enable, polled.

use std::ptr::{read_volatile, write_volatile};
use std::sync::Mutex;

use common::dma::Dma;
use std::thread;
use std::time::{Duration, Instant};

const GOTGCTL: usize = 0x000;
const GAHBCFG: usize = 0x008;
const GUSBCFG: usize = 0x00C;
const GRSTCTL: usize = 0x010;
const GINTSTS: usize = 0x014;
const GINTMSK: usize = 0x018;
const GRXSTSP: usize = 0x020;
const GRXFSIZ: usize = 0x024;
const GNPTXFSIZ: usize = 0x028;
const GNPTXSTS: usize = 0x02C;
const GSNPSID: usize = 0x040;
const GHWCFG2: usize = 0x048;
const GHWCFG3: usize = 0x04C;
const GHWCFG4: usize = 0x050;
const HPTXFSIZ: usize = 0x100;
const HCFG: usize = 0x400;
const HFNUM: usize = 0x408;
const HAINTMSK: usize = 0x418;
const HPRT: usize = 0x440;
const PCGCCTL: usize = 0xE00;
const fn hcchar(ch: usize) -> usize { 0x500 + 32 * ch }
const fn hcsplt(ch: usize) -> usize { 0x504 + 32 * ch }
const fn hcint(ch: usize) -> usize { 0x508 + 32 * ch }
const fn hcintmsk(ch: usize) -> usize { 0x50C + 32 * ch }
const fn hctsiz(ch: usize) -> usize { 0x510 + 32 * ch }
const fn dfifo(n: usize) -> usize { 0x1000 + 0x1000 * n }

const GAHBCFG_DMAEN: u32 = 1 << 5;
/// HBstLen = INCR4.
const GAHBCFG_HBSTLEN_INCR4: u32 = 3 << 1;
const fn hcdma(ch: usize) -> usize { 0x514 + 32 * ch }
/// BCM283x: the DWC2 DMA master sees RAM through the VideoCore bus alias (uncached) at 0xC0000000.
const DMA_BUS_OFFSET: u64 = 0xC000_0000;
/// Bounce buffer: MAX_PKTS packets of 512 bytes plus one packet of slack.
const DMA_BUF_SIZE: usize = (MAX_PKTS + 1) * 512;
const GUSBCFG_FORCEDEVMODE: u32 = 1 << 30;
const GUSBCFG_FORCEHOSTMODE: u32 = 1 << 29;
const GUSBCFG_ULPI_UTMI_SEL: u32 = 1 << 4;
const GUSBCFG_PHYSEL: u32 = 1 << 6;
const GUSBCFG_PHYIF: u32 = 1 << 3;
const GUSBCFG_HNPCAP: u32 = 1 << 9;
const GUSBCFG_SRPCAP: u32 = 1 << 8;
const GUSBCFG_TRDTIM_MASK: u32 = 0xF << 10;
const GRSTCTL_AHBIDLE: u32 = 1 << 31;
const GRSTCTL_TXFFLSH: u32 = 1 << 5;
const GRSTCTL_RXFFLSH: u32 = 1 << 4;
const GRSTCTL_CSFTRST: u32 = 1 << 0;
const GINTSTS_RXFLVL: u32 = 1 << 4;
const HPRT_PRTSPD_SHIFT: u32 = 17;
const HPRT_PRTPWR: u32 = 1 << 12;
const HPRT_PRTRST: u32 = 1 << 8;
const HPRT_PRTENCHNG: u32 = 1 << 3;
const HPRT_PRTENA: u32 = 1 << 2;
const HPRT_PRTCONNDET: u32 = 1 << 1;
const HPRT_PRTCONNSTS: u32 = 1 << 0;
const HPRT_PRTOVRCURRCHNG: u32 = 1 << 5;
const HPRT_W1C: u32 = HPRT_PRTENA | HPRT_PRTCONNDET | HPRT_PRTENCHNG | HPRT_PRTOVRCURRCHNG;
const HCCHAR_CHENA: u32 = 1 << 31;
const HCCHAR_CHDIS: u32 = 1 << 30;
const HCCHAR_EPDIR_IN: u32 = 1 << 15;
const HCINT_DATATGLERR: u32 = 1 << 10;
const HCINT_FRMOVRUN: u32 = 1 << 9;
const HCINT_BBLERR: u32 = 1 << 8;
const HCINT_XACTERR: u32 = 1 << 7;
const HCINT_NYET: u32 = 1 << 6;
const HCINT_ACK: u32 = 1 << 5;
const HCINT_NAK: u32 = 1 << 4;
const HCINT_STALL: u32 = 1 << 3;
const HCINT_AHBERR: u32 = 1 << 2;
const HCINT_CHHLTD: u32 = 1 << 1;
const HCINT_XFERCOMPL: u32 = 1 << 0;

/// PID encodings of HCTSIZ.
pub const PID_DATA0: u8 = 0;
pub const PID_DATA1: u8 = 2;
pub const PID_SETUP: u8 = 3;

/// Endpoint types of HCCHAR.
pub const TY_CONTROL: u8 = 0;
pub const TY_BULK: u8 = 2;

#[derive(Clone, Copy, Debug)]
pub struct Xact {
    pub addr: u8,
    pub ep: u8,
    pub dir_in: bool,
    pub ty: u8,
    pub mps: u16,
    pub pid: u8,
    pub low_speed: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub enum XactResult {
    /// Packet transferred (bytes for IN, bytes written for OUT).
    Ok(usize),
    Nak,
    Stall,
    /// CRC/timeout/bus error; the caller may retry.
    Error(u32),
    /// The channel never halted.
    Timeout,
}

/// Most packets per channel enable (64 x 512 B = 32 KiB).
pub const MAX_PKTS: usize = 64;

/// Outcome of a multi-packet transfer with its progress: bytes moved and packets accepted/received.
#[derive(Debug)]
pub struct XactN {
    pub res: XactResult,
    pub bytes: usize,
    pub pkts: u32,
    /// HCTSIZ.Pid after the transfer: the data toggle the core expects next (valid when `pkts > 0`).
    pub next_pid: u8,
}

/// How long a bulk IN waits in the core (which retries NAKed tokens by itself) before the channel is given back.
const NAK_WAIT: Duration = Duration::from_micros(50);
/// Threads waiting for the channel for an OUT or control transfer.
static WAITERS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

const SPIN_LIMIT: Duration = Duration::from_micros(300);

struct DmaBuf {
    mem: Dma<[u8]>,
    bus: u32,
}

pub struct Hw {
    base: *mut u8,
    /// Serializes the (single) channel; holds the DMA bounce buffer when internal DMA is in use.
    /// One per DMA channel (0 bulk IN, 1 bulk OUT, 2 control; only [0] is used without DMA, for everything).
    locks: [Mutex<Option<DmaBuf>>; 3],
    nchan: usize,
    dma_on: bool,
}

unsafe impl Send for Hw {}
unsafe impl Sync for Hw {}

#[derive(Clone, Copy, Debug, Default)]
pub struct PortStatus {
    pub connected: bool,
    pub enabled: bool,
    /// 0 high, 1 full, 2 low
    pub speed: u8,
}

impl Hw {
    pub fn new(base: *mut u8) -> Self {
        Self { base, locks: [Mutex::new(None), Mutex::new(None), Mutex::new(None)], nchan: 8, dma_on: false }
    }

    fn r(&self, off: usize) -> u32 {
        unsafe { read_volatile(self.base.add(off) as *const u32) }
    }
    fn w(&self, off: usize, v: u32) {
        unsafe { write_volatile(self.base.add(off) as *mut u32, v) }
    }

    fn wait(&self, what: &str, ms: u64, mut done: impl FnMut(&Self) -> bool) -> Result<(), String> {
        let start = Instant::now();
        loop {
            if done(self) {
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(ms) {
                return Err(format!("dwc2: timeout waiting for {what}"));
            }
            thread::yield_now();
        }
    }

    /// Core reset and host-mode setup.
    pub fn init(&mut self) -> Result<(), String> {
        let id = self.r(GSNPSID);
        let hw2 = self.r(GHWCFG2);
        let hw3 = self.r(GHWCFG3);
        let hw4 = self.r(GHWCFG4);
        self.nchan = (((hw2 >> 14) & 0xF) + 1) as usize;
        log::info!(
            "dwc2: GSNPSID {id:#010x} GHWCFG2 {hw2:#010x} GHWCFG3 {hw3:#010x} GHWCFG4 {hw4:#010x}, {} host channels, GUSBCFG {:#010x} GOTGCTL {:#010x}",
            self.nchan,
            self.r(GUSBCFG),
            self.r(GOTGCTL)
        );
        if id >> 16 != 0x4f54 {
            return Err(format!("dwc2: unexpected GSNPSID {id:#x}"));
        }
        // Slave mode, interrupts off (everything is polled).
        self.w(GAHBCFG, 0);
        self.w(GINTMSK, 0);
        self.w(PCGCCTL, 0); // power clamps / gate off

        self.wait("AHB idle", 100, |s| s.r(GRSTCTL) & GRSTCTL_AHBIDLE != 0)?;
        self.w(GRSTCTL, GRSTCTL_CSFTRST);
        self.wait("core reset", 100, |s| s.r(GRSTCTL) & GRSTCTL_CSFTRST == 0)?;
        self.wait("AHB idle after reset", 100, |s| s.r(GRSTCTL) & GRSTCTL_AHBIDLE != 0)?;
        thread::sleep(Duration::from_millis(100));

        // UTMI+ PHY, 8 or 16 bit; no OTG negotiation; force host mode.
        let width16 = (hw4 >> 14) & 3 == 1;
        let mut usbcfg = self.r(GUSBCFG);
        usbcfg &= !(GUSBCFG_FORCEDEVMODE
            | GUSBCFG_ULPI_UTMI_SEL
            | GUSBCFG_PHYSEL
            | GUSBCFG_PHYIF
            | GUSBCFG_HNPCAP
            | GUSBCFG_SRPCAP
            | GUSBCFG_TRDTIM_MASK);
        usbcfg |= GUSBCFG_FORCEHOSTMODE;
        if width16 {
            usbcfg |= GUSBCFG_PHYIF | (5 << 10);
        } else {
            usbcfg |= 9 << 10;
        }
        self.w(GUSBCFG, usbcfg);
        thread::sleep(Duration::from_millis(50));
        self.w(GAHBCFG, self.r(GAHBCFG) & !GAHBCFG_DMAEN);
        // Internal DMA (GHWCFG2.OtgArch == 2) moves bulk data without CPU FIFO accesses, which are slow on the BCM2837.
        if (hw2 >> 3) & 3 == 2 && std::env::var_os("DWC2_PIO").is_none() {
            let mut bufs = Vec::new();
            for _ in 0..3 {
                match Dma::<[u8]>::zeroed_slice(DMA_BUF_SIZE) {
                    Ok(m) => {
                        let m = unsafe { m.assume_init() };
                        let bus = m.physical() as u64 + DMA_BUS_OFFSET;
                        if bus >= (1 << 32) {
                            break;
                        }
                        bufs.push(DmaBuf { mem: m, bus: bus as u32 });
                    }
                    Err(e) => {
                        log::warn!("dwc2: no DMA buffer ({e}), using FIFO access");
                        break;
                    }
                }
            }
            if bufs.len() == 3 {
                self.w(GAHBCFG, GAHBCFG_DMAEN | GAHBCFG_HBSTLEN_INCR4);
                for (i, b) in bufs.into_iter().enumerate() {
                    log::info!("dwc2: internal DMA, channel {i} bounce buffer at bus {:#x}", b.bus);
                    *self.locks[i].get_mut().unwrap() = Some(b);
                }
                self.dma_on = true;
            }
        }

        // FIFOs (words): receive, non-periodic transmit, periodic transmit.
        let depth = hw3 >> 16;
        let rx = depth * 5 / 16;
        let nptx = depth * 5 / 16;
        let ptx = depth * 5 / 16;
        self.w(GRXFSIZ, rx);
        self.w(GNPTXFSIZ, (nptx << 16) | rx);
        self.w(HPTXFSIZ, (ptx << 16) | (rx + nptx));
        self.w(GRSTCTL, GRSTCTL_TXFFLSH | (0x10 << 6));
        self.wait("TX FIFO flush", 100, |s| s.r(GRSTCTL) & GRSTCTL_TXFFLSH == 0)?;
        self.w(GRSTCTL, GRSTCTL_RXFFLSH);
        self.wait("RX FIFO flush", 100, |s| s.r(GRSTCTL) & GRSTCTL_RXFFLSH == 0)?;

        self.w(GINTSTS, 0xFFFF_FFFF);
        self.w(HAINTMSK, 0);
        self.w(HCFG, 0); // 30/60 MHz PHY clock, HS capable
        for ch in 0..self.nchan {
            self.w(hcint(ch), 0xFFFF_FFFF);
            self.w(hcintmsk(ch), 0);
        }
        self.halt_all_channels();
        self.port_modify(HPRT_PRTPWR, 0);
        log::info!("dwc2: host mode up, FIFO rx/nptx/ptx {rx}/{nptx}/{ptx} words, HPRT {:#010x}", self.r(HPRT));
        Ok(())
    }

    fn halt_all_channels(&self) {
        for ch in 0..self.nchan {
            let c = self.r(hcchar(ch));
            if c & HCCHAR_CHENA != 0 {
                self.w(hcchar(ch), (c & !HCCHAR_EPDIR_IN) | HCCHAR_CHDIS | HCCHAR_CHENA);
                let _ = self.wait("channel halt", 20, |s| s.r(hcint(ch)) & HCINT_CHHLTD != 0);
            }
            self.w(hcint(ch), 0xFFFF_FFFF);
        }
    }

    fn port_modify(&self, set: u32, clear: u32) {
        let v = self.r(HPRT) & !HPRT_W1C;
        self.w(HPRT, (v | set) & !clear);
    }

    pub fn port_status(&self) -> PortStatus {
        let v = self.r(HPRT);
        PortStatus {
            connected: v & HPRT_PRTCONNSTS != 0,
            enabled: v & HPRT_PRTENA != 0,
            speed: ((v >> HPRT_PRTSPD_SHIFT) & 3) as u8,
        }
    }

    /// Acknowledge the change bits and reset + enable the port; returns the new status.
    pub fn port_reset(&self) -> Result<PortStatus, String> {
        self.w(HPRT, (self.r(HPRT) & !HPRT_PRTENA) | HPRT_PRTCONNDET | HPRT_PRTENCHNG | HPRT_PRTOVRCURRCHNG);
        self.port_modify(HPRT_PRTPWR, 0);
        self.port_modify(HPRT_PRTRST, 0);
        thread::sleep(Duration::from_millis(60));
        self.port_modify(0, HPRT_PRTRST);
        thread::sleep(Duration::from_millis(30));
        self.wait("port enable", 500, |s| s.r(HPRT) & HPRT_PRTENA != 0)?;
        self.w(HPRT, (self.r(HPRT) & !HPRT_PRTENA) | HPRT_PRTCONNDET | HPRT_PRTENCHNG);
        Ok(self.port_status())
    }

    pub fn frame(&self) -> u32 {
        self.r(HFNUM) & 0xFFFF
    }

    /// One transaction (one packet) on channel 0. `buf` is the data to send (OUT/SETUP) or the destination (IN);
    /// `len` the number of bytes to send or the maximum to receive (at most `mps`).
    /// One transaction (a single packet of at most `mps` bytes); used for control transfers.
    /// True when transfers use the internal DMA engine (multi-packet IN works only then).
    pub fn is_dma(&self) -> bool {
        self.dma_on
    }

    pub fn xact(&self, x: &Xact, buf: &mut [u8], len: usize) -> XactResult {
        debug_assert!(len <= x.mps as usize);
        let r = self.xact_n(x, buf, len);
        match r.res {
            XactResult::Ok(_) => XactResult::Ok(r.bytes),
            other => other,
        }
    }

    /// A transfer of up to `MAX_PKTS` packets on one channel enable. `bytes`/`pkts` report the progress made even
    /// when the transfer stops early (NAK/NYET after some packets were accepted).
    pub fn xact_n(&self, x: &Xact, buf: &mut [u8], len: usize) -> XactN {
        let r = self.xact_inner(x, buf, len);
        if !matches!(r.res, XactResult::Ok(_) | XactResult::Nak) {
            static LOGS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if LOGS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 40 {
                log::warn!(
                    "dwc2: xact {x:?} len {len} -> {:?}; HCINT {:#x} HCCHAR {:#x} HCTSIZ {:#x} GINTSTS {:#x} HPRT {:#x}",
                    r.res, self.r(hcint(0)), self.r(hcchar(0)), self.r(hctsiz(0)), self.r(GINTSTS), self.r(HPRT)
                );
            }
        }
        r
    }

    /// Pop one packet's bytes from the receive FIFO into `dst` (the rest of the last word is discarded).
    fn read_fifo(&self, dst: &mut [u8], bcnt: usize) {
        for i in 0..bcnt.div_ceil(4) {
            let w = self.r(dfifo(0)).to_le_bytes();
            let off = i * 4;
            let n = (bcnt - off).min(4).min(dst.len().saturating_sub(off));
            dst[off..off + n].copy_from_slice(&w[..n]);
        }
    }

    /// Internal-DMA transfer: the core moves the packets between the bounce buffer and the FIFOs by itself and
    /// halts the channel when the transfer completes, NAKs, stalls or fails.
    fn xact_dma(&self, ch: usize, x: &Xact, buf: &mut [u8], len: usize, dma: &mut DmaBuf) -> XactN {
        let mps = x.mps as usize;
        let npkt = if len == 0 { 1 } else { len.div_ceil(mps) };
        debug_assert!(npkt <= MAX_PKTS && len <= buf.len());
        if self.r(hcchar(ch)) & HCCHAR_CHENA != 0 {
            self.abort(ch);
        }
        // IN transfers are programmed in whole packets; the bounce buffer has room for them.
        let xfer = if x.dir_in { npkt * mps } else { len };
        if !x.dir_in {
            dma.mem[..len].copy_from_slice(&buf[..len]);
        }
        self.w(hcint(ch), 0xFFFF_FFFF);
        // In DMA mode the core halts the channel itself on every unmasked event (but not on ACK, which ends each
        // packet): a masked NAK would make it retry the token until the device answers.
        self.w(
            hcintmsk(ch),
            HCINT_XFERCOMPL
                | HCINT_CHHLTD
                | HCINT_STALL
                | HCINT_NAK
                | HCINT_NYET
                | HCINT_XACTERR
                | HCINT_BBLERR
                | HCINT_DATATGLERR
                | HCINT_FRMOVRUN
                | HCINT_AHBERR,
        );
        self.w(hcsplt(ch), 0);
        self.w(hctsiz(ch), ((x.pid as u32) << 29) | ((npkt as u32) << 19) | xfer as u32);
        self.w(hcdma(ch), dma.bus);
        let mut chr = x.mps as u32
            | ((x.ep as u32 & 0xF) << 11)
            | (1 << 20)
            | ((x.ty as u32) << 18)
            | ((x.addr as u32 & 0x7F) << 22);
        if x.dir_in {
            chr |= HCCHAR_EPDIR_IN;
        }
        if x.low_speed {
            chr |= 1 << 17;
        }
        #[cfg(target_arch = "aarch64")]
        unsafe {
            core::arch::asm!("dsb sy", options(nostack, preserves_flags))
        };
        self.w(hcchar(ch), chr | HCCHAR_CHENA);

        let start = Instant::now();
        let deadline = Duration::from_millis(1000);
        let mut acc = 0u32;
        let mut halting = false;
        let nak_budget = NAK_WAIT;
        loop {
            let now = self.r(hcint(ch));
            if now != 0 {
                self.w(hcint(ch), now);
                acc |= now;
            }
            if acc & HCINT_CHHLTD != 0 {
                break;
            }
            // The core retries a NAKed token by itself in DMA mode and does not halt: stop the channel so the
            // caller can back off and the other direction gets its turn.
            // A bulk IN that was NAKed keeps being retried by the core, which picks up data the moment the device has
            // it: while the stream is active wait up to NAK_WAIT for that before giving the channel back.
            const STOPPERS: u32 = HCINT_NYET | HCINT_STALL | HCINT_XACTERR | HCINT_BBLERR | HCINT_DATATGLERR | HCINT_FRMOVRUN;
            let nak_stop = acc & HCINT_NAK != 0 && (!x.dir_in || x.ty == TY_CONTROL || start.elapsed() > nak_budget);
            if !halting && (acc & STOPPERS != 0 || nak_stop) {
                halting = true;
                let c = self.r(hcchar(ch));
                if c & HCCHAR_CHENA != 0 {
                    self.w(hcchar(ch), c | HCCHAR_CHDIS);
                }
            }
            if start.elapsed() > deadline {
                self.abort(ch);
                return XactN { res: XactResult::Timeout, bytes: 0, pkts: 0, next_pid: 0 };
            }
            if start.elapsed() > SPIN_LIMIT {
                thread::sleep(Duration::from_micros(100));
            } else {
                std::hint::spin_loop();
            }
        }
        #[cfg(target_arch = "aarch64")]
        unsafe {
            core::arch::asm!("dsb sy", options(nostack, preserves_flags))
        };
        let hi = acc;
        let tsiz = self.r(hctsiz(ch));
        let rem_bytes = (tsiz & 0x7FFFF) as usize;
        let pkts = npkt.saturating_sub(((tsiz >> 19) & 0x3FF) as usize);
        // IN: bytes from the remaining transfer size; OUT: from the packets the device accepted (ACK or NYET).
        let bytes = if x.dir_in { (xfer.saturating_sub(rem_bytes)).min(len) } else { len.min(pkts * mps) };
        if x.dir_in && bytes > 0 {
            buf[..bytes].copy_from_slice(&dma.mem[..bytes]);
        }
        let res = if hi & HCINT_STALL != 0 {
            XactResult::Stall
        } else if hi & (HCINT_XACTERR | HCINT_BBLERR | HCINT_AHBERR | HCINT_FRMOVRUN | HCINT_DATATGLERR) != 0 {
            XactResult::Error(hi)
        } else if hi & HCINT_XFERCOMPL != 0 {
            XactResult::Ok(if x.dir_in { bytes } else { len })
        } else if hi & (HCINT_NAK | HCINT_NYET) != 0 {
            XactResult::Nak
        } else {
            XactResult::Error(hi | 0x8000_0000)
        };
        let ok = matches!(res, XactResult::Ok(_));
        if !x.dir_in && !ok {
            self.w(GRSTCTL, GRSTCTL_TXFFLSH | (0x10 << 6));
            let _ = self.wait("TX FIFO flush", 20, |s| s.r(GRSTCTL) & GRSTCTL_TXFFLSH == 0);
        }
        XactN { res, bytes: if ok && !x.dir_in { len } else { bytes }, pkts: pkts as u32, next_pid: ((tsiz >> 29) & 3) as u8 }
    }

    fn xact_inner(&self, x: &Xact, buf: &mut [u8], len: usize) -> XactN {
        // One channel for everything: with a channel per direction the halt request of a NAKing bulk IN did not
        // complete while a bulk OUT was in flight.
        let ch = 0;
        // The std mutex is not fair, and a bulk IN polling for data would take the channel back at once: an OUT or
        // control transfer waiting for it says so, and the IN gives way after a NAK.
        if !x.dir_in {
            WAITERS.fetch_add(1, std::sync::atomic::Ordering::AcqRel);
        }
        let mut guard = self.locks[ch].lock().unwrap_or_else(|e| e.into_inner());
        if !x.dir_in {
            WAITERS.fetch_sub(1, std::sync::atomic::Ordering::AcqRel);
        }
        if let Some(dma) = guard.as_mut() {
            let r = self.xact_dma(ch, x, buf, len, dma);
            drop(guard);
            if x.dir_in && matches!(r.res, XactResult::Nak) {
                let t = Instant::now();
                while WAITERS.load(std::sync::atomic::Ordering::Acquire) > 0 && t.elapsed() < Duration::from_micros(500) {
                    thread::yield_now();
                }
            }
            return r;
        }
        let ch = 0;
        let mps = x.mps as usize;
        let npkt = if len == 0 { 1 } else { len.div_ceil(mps) };
        debug_assert!(npkt <= MAX_PKTS && len <= buf.len());
        // Channel must be idle.
        if self.r(hcchar(ch)) & HCCHAR_CHENA != 0 {
            self.halt_all_channels();
        }
        self.w(hcint(ch), 0xFFFF_FFFF);
        self.w(
            hcintmsk(ch),
            HCINT_XFERCOMPL
                | HCINT_CHHLTD
                | HCINT_STALL
                | HCINT_NAK
                | HCINT_ACK
                | HCINT_NYET
                | HCINT_XACTERR
                | HCINT_BBLERR
                | HCINT_DATATGLERR
                | HCINT_FRMOVRUN
                | HCINT_AHBERR,
        );
        self.w(hcsplt(ch), 0);
        self.w(hctsiz(ch), ((x.pid as u32) << 29) | ((npkt as u32) << 19) | len as u32);
        let mut chr = x.mps as u32
            | ((x.ep as u32 & 0xF) << 11)
            | (1 << 20)
            | ((x.ty as u32) << 18)
            | ((x.addr as u32 & 0x7F) << 22);
        if x.dir_in {
            chr |= HCCHAR_EPDIR_IN;
        }
        if x.low_speed {
            chr |= 1 << 17;
        }
        self.w(hcchar(ch), chr | HCCHAR_CHENA);

        let start = Instant::now();
        let deadline = Duration::from_millis(1000);
        let mut got = 0usize; // IN: bytes received
        let mut rx_pkts = 0u32; // IN: data packets received
        let mut fed = 0usize; // OUT: bytes written to the transmit FIFO
        let mut acc = 0u32;
        let mut halting = false;

        loop {
            // OUT: keep the non-periodic transmit FIFO fed, one packet at a time as space frees up.
            if !x.dir_in && !halting && fed < len {
                let pk = (len - fed).min(mps);
                let words = pk.div_ceil(4);
                let sts = self.r(GNPTXSTS);
                if (sts & 0xFFFF) as usize >= words && ((sts >> 16) & 0xFF) != 0 {
                    let mut chunks = buf[fed..fed + pk].chunks_exact(4);
                    for c in &mut chunks {
                        self.w(dfifo(ch), u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
                    }
                    let rem = chunks.remainder();
                    if !rem.is_empty() {
                        let mut w = [0u8; 4];
                        w[..rem.len()].copy_from_slice(rem);
                        self.w(dfifo(ch), u32::from_le_bytes(w));
                    }
                    fed += pk;
                }
            }
            // In slave mode the core reports channel events through the RX FIFO (also for OUT), and only raises
            // HCINT.CHHLTD after the status entry has been popped.
            if self.r(GINTSTS) & GINTSTS_RXFLVL != 0 {
                let st = self.r(GRXSTSP);
                let pktsts = (st >> 17) & 0xF;
                let bcnt = ((st >> 4) & 0x7FF) as usize;
                if x.dir_in && pktsts == 2 {
                    if bcnt > 0 {
                        let room = buf.len() - got;
                        self.read_fifo(&mut buf[got..], bcnt.min(room));
                        got += bcnt.min(room);
                    }
                    rx_pkts += 1;
                }
                continue;
            }
            let now = self.r(hcint(ch));
            if now != 0 {
                self.w(hcint(ch), now);
                acc |= now;
            }
            // Slave mode: the core does not halt the channel on transfer complete / NAK / errors; do it here.
            const TERMINAL: u32 = HCINT_XFERCOMPL
                | HCINT_STALL
                | HCINT_NAK
                | HCINT_NYET
                | HCINT_XACTERR
                | HCINT_BBLERR
                | HCINT_FRMOVRUN
                | HCINT_AHBERR
                | HCINT_DATATGLERR;
            if !halting && acc & TERMINAL != 0 {
                halting = true;
                let c = self.r(hcchar(ch));
                self.w(hcchar(ch), c | HCCHAR_CHDIS | HCCHAR_CHENA);
            }
            if acc & HCINT_CHHLTD != 0 {
                let hi = acc;
                // Drain any packet that arrived together with the halt.
                if x.dir_in {
                    while self.r(GINTSTS) & GINTSTS_RXFLVL != 0 {
                        let st = self.r(GRXSTSP);
                        let pktsts = (st >> 17) & 0xF;
                        let bcnt = ((st >> 4) & 0x7FF) as usize;
                        if pktsts == 2 {
                            if bcnt > 0 {
                                let room = buf.len() - got;
                                self.read_fifo(&mut buf[got..], bcnt.min(room));
                                got += bcnt.min(room);
                            }
                            rx_pkts += 1;
                        }
                    }
                }
                // OUT progress: XFERCOMPL means every packet was accepted; otherwise the core's remaining packet count
                // tells how many were (ACK or NYET).
                let tsiz = self.r(hctsiz(ch));
                let (bytes, pkts) = if x.dir_in {
                    (got, rx_pkts as usize)
                } else if hi & HCINT_XFERCOMPL != 0 {
                    (len, npkt)
                } else {
                    let p = npkt.saturating_sub(((tsiz >> 19) & 0x3FF) as usize);
                    (len.min(p * mps), p)
                };
                let res = if hi & HCINT_STALL != 0 {
                    XactResult::Stall
                } else if hi & (HCINT_XACTERR | HCINT_BBLERR | HCINT_AHBERR | HCINT_FRMOVRUN | HCINT_DATATGLERR) != 0 {
                    XactResult::Error(hi)
                } else if (x.dir_in && hi & HCINT_XFERCOMPL != 0)
                    || (!x.dir_in && pkts == npkt && hi & (HCINT_XFERCOMPL | HCINT_ACK | HCINT_NYET) != 0)
                {
                    XactResult::Ok(if x.dir_in { got } else { len })
                } else if hi & (HCINT_NAK | HCINT_NYET | HCINT_XFERCOMPL) != 0 {
                    XactResult::Nak
                } else {
                    XactResult::Error(hi | 0x8000_0000)
                };
                if !x.dir_in && !matches!(res, XactResult::Ok(_)) && fed > bytes {
                    // Packets queued in the FIFO that the core did not send must not stay there.
                    self.w(GRSTCTL, GRSTCTL_TXFFLSH | (0x10 << 6));
                    let _ = self.wait("TX FIFO flush", 20, |s| s.r(GRSTCTL) & GRSTCTL_TXFFLSH == 0);
                }
                return XactN { res, bytes, pkts: pkts as u32, next_pid: ((tsiz >> 29) & 3) as u8 };
            }
            if start.elapsed() > deadline {
                self.abort(ch);
                return XactN { res: XactResult::Timeout, bytes: 0, pkts: 0, next_pid: 0 };
            }
            // Bounded spin (a transaction normally completes within a few microframes), then give the CPU
            // away with a short sleep instead of a full-slice yield.
            if start.elapsed() > SPIN_LIMIT {
                thread::sleep(Duration::from_micros(200));
            } else {
                std::hint::spin_loop();
            }
        }
    }

    fn abort(&self, ch: usize) {
        let c = self.r(hcchar(ch));
        self.w(hcchar(ch), c | HCCHAR_CHDIS | HCCHAR_CHENA);
        let _ = self.wait("channel halt (abort)", 20, |s| s.r(hcint(ch)) & HCINT_CHHLTD != 0);
        self.w(hcint(ch), 0xFFFF_FFFF);
        // Flush the receive FIFO of whatever is left.
        self.w(GRSTCTL, GRSTCTL_RXFFLSH);
        let _ = self.wait("RX FIFO flush", 20, |s| s.r(GRSTCTL) & GRSTCTL_RXFFLSH == 0);
    }
}
