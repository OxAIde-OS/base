//! Synopsys DesignWare USB 2.0 OTG core ("DWC2") in host mode, slave (FIFO, no DMA) operation.
//!
//! Register layout and host channel semantics: FreeBSD `sys/dev/usb/controller/dwc_otgreg.h` (BSD-2-Clause,
//! (c) Hans Petter Selasky) and the register map in Zephyr's `drivers/usb/udc/udc_dwc2.h` (Apache-2.0).
//! Only non-split high-speed transactions are implemented: one packet per channel enable, polled.

use std::ptr::{read_volatile, write_volatile};
use std::sync::Mutex;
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

const SPIN_LIMIT: Duration = Duration::from_micros(300);

pub struct Hw {
    base: *mut u8,
    lock: Mutex<()>,
    nchan: usize,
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
        Self { base, lock: Mutex::new(()), nchan: 8 }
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
    pub fn xact(&self, x: &Xact, buf: &mut [u8], len: usize) -> XactResult {
        let r = self.xact_inner(x, buf, len);
        if !matches!(r, XactResult::Ok(_) | XactResult::Nak) {
            static LOGS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if LOGS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 40 {
                log::warn!(
                    "dwc2: xact {x:?} len {len} -> {r:?}; HCINT {:#x} HCCHAR {:#x} HCTSIZ {:#x} GINTSTS {:#x} HPRT {:#x}",
                    self.r(hcint(0)), self.r(hcchar(0)), self.r(hctsiz(0)), self.r(GINTSTS), self.r(HPRT)
                );
            }
        }
        r
    }

    fn xact_inner(&self, x: &Xact, buf: &mut [u8], len: usize) -> XactResult {
        let _guard = self.lock.lock().unwrap_or_else(|e| e.into_inner());
        let ch = 0;
        debug_assert!(len <= x.mps as usize && len <= buf.len());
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
        self.w(hctsiz(ch), ((x.pid as u32) << 29) | (1 << 19) | len as u32);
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
        let mut got = 0usize;
        let mut trace: Vec<String> = Vec::new();
        let mut last = (0u32, 0u32);
        let mut acc = 0u32;
        let mut halting = false;

        if !x.dir_in {
            // Fill the non-periodic transmit FIFO.
            let words = len.div_ceil(4);
            if words > 0 {
                let mut sent = 0usize;
                while sent < words {
                    let sts = self.r(GNPTXSTS);
                    let space = (sts & 0xFFFF) as usize;
                    let qspace = (sts >> 16) & 0xFF;
                    if space < words || qspace == 0 {
                        if start.elapsed() > deadline {
                            self.abort(ch);
                            return XactResult::Timeout;
                        }
                        std::hint::spin_loop();
                        continue;
                    }
                    for i in 0..words {
                        let mut w = [0u8; 4];
                        let off = i * 4;
                        let n = (len - off).min(4);
                        w[..n].copy_from_slice(&buf[off..off + n]);
                        self.w(dfifo(ch), u32::from_le_bytes(w));
                    }
                    sent = words;
                }
            }
        }

        loop {
            // In slave mode the core reports channel events through the RX FIFO (also for OUT), and only raises
            // HCINT.CHHLTD after the status entry has been popped.
            let (gi, hc) = (self.r(GINTSTS), self.r(hcint(ch)));
            if (gi, hc) != last && trace.len() < 24 {
                trace.push(format!("{}us gint={gi:#x} hcint={hc:#x}", start.elapsed().as_micros()));
                last = (gi, hc);
            }
            if gi & GINTSTS_RXFLVL != 0 {
                let st = self.r(GRXSTSP);
                if trace.len() < 24 {
                    trace.push(format!("  rxsts={st:#x}"));
                }
                let pktsts = (st >> 17) & 0xF;
                let bcnt = ((st >> 4) & 0x7FF) as usize;
                if x.dir_in && pktsts == 2 && bcnt > 0 {
                    let words = bcnt.div_ceil(4);
                    for i in 0..words {
                        let w = self.r(dfifo(0)).to_le_bytes();
                        let off = got + i * 4;
                        for (k, b) in w.iter().enumerate() {
                            if off + k < got + bcnt && off + k < buf.len() {
                                buf[off + k] = *b;
                            }
                        }
                    }
                    got += bcnt.min(buf.len() - got);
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
                        if pktsts == 2 && bcnt > 0 {
                            for i in 0..bcnt.div_ceil(4) {
                                let w = self.r(dfifo(0)).to_le_bytes();
                                let off = got + i * 4;
                                for (k, b) in w.iter().enumerate() {
                                    if off + k < got + bcnt && off + k < buf.len() {
                                        buf[off + k] = *b;
                                    }
                                }
                            }
                            got += bcnt.min(buf.len() - got);
                        }
                    }
                }
                return if hi & HCINT_STALL != 0 {
                    XactResult::Stall
                } else if hi & (HCINT_XACTERR | HCINT_BBLERR | HCINT_AHBERR | HCINT_FRMOVRUN) != 0 {
                    XactResult::Error(hi)
                } else if hi & HCINT_NAK != 0 {
                    XactResult::Nak
                } else if hi & HCINT_XFERCOMPL != 0 || (!x.dir_in && hi & (HCINT_ACK | HCINT_NYET) != 0) {
                    XactResult::Ok(if x.dir_in { got } else { len })
                } else if hi & HCINT_DATATGLERR != 0 {
                    XactResult::Error(hi)
                } else {
                    XactResult::Error(hi | 0x8000_0000)
                };
            }
            if start.elapsed() > deadline {
                log::warn!("dwc2: xact timeout trace: {trace:?}");
                self.abort(ch);
                return XactResult::Timeout;
            }
            // Bounded spin (a transaction normally completes within a few microframes), then give the single CPU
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
