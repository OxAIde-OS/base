//! `smscd`: USB 2.0 Ethernet driver for the SMSC/Microchip LAN9500/LAN9500A/LAN9512/LAN9514 family (USB ID
//! 0424:9500/9505/9e00/ec00, e.g. the on-board NIC of the Raspberry Pi 3B). Registers `network.smsc`.
//!
//! The programming model (vendor register read/write control requests, MII access through MII_ADDR/MII_DATA,
//! 4-byte RX status word + 2-byte alignment pad per received frame, two 32-bit TX command words per transmitted
//! frame, bulk IN/OUT only, link polled through the PHY) follows the FreeBSD `if_smsc` driver
//! (sys/dev/usb/net/if_smsc.c, BSD-2-Clause, Copyright (c) 2012 Ben Gray <bgray@freebsd.org>); register names
//! and values are taken from its if_smscreg.h. Written for Redox's xhcid-style `usb.*` scheme.
//!
//! Spawned through `drivers.toml` as `smscd <scheme> <port> <interface>`.

use std::collections::{BTreeSet, VecDeque};
use std::fs::File;
use std::io::{PipeWriter, Read, Write};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};
use std::{env, process, thread};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventQueue};
use syscall::Result;
use xhcid_interface::{
    ConfigureEndpointsReq, DeviceReqData, EndpDirection, EndpointTy, PortId, PortReqRecipient, PortReqTy,
    XhciClientHandle, XhciEndpHandle,
};

// ---- registers (FreeBSD if_smscreg.h) ----
const UR_WRITE_REG: u8 = 0xA0;
const UR_READ_REG: u8 = 0xA1;

const ID_REV: u16 = 0x000;
const INTR_STATUS: u16 = 0x008;
const TX_CFG: u16 = 0x010;
const HW_CFG: u16 = 0x014;
const PM_CTRL: u16 = 0x020;
const LED_GPIO_CFG: u16 = 0x024;
const AFC_CFG: u16 = 0x02C;
const BURST_CAP: u16 = 0x038;
const BULK_IN_DLY: u16 = 0x06C;
const MAC_CSR: u16 = 0x100;
const MAC_ADDRH: u16 = 0x104;
const MAC_ADDRL: u16 = 0x108;
const HASHH: u16 = 0x10C;
const HASHL: u16 = 0x110;
const MII_ADDR: u16 = 0x114;
const MII_DATA: u16 = 0x118;
const FLOW: u16 = 0x11C;
const VLAN1: u16 = 0x120;
const COE_CTRL: u16 = 0x130;

const HW_CFG_BIR: u32 = 1 << 12;
const HW_CFG_RXDOFF: u32 = 0x3 << 9;
const HW_CFG_LRST: u32 = 1 << 3;
const HW_CFG_PSEL: u32 = 1 << 2;
const HW_CFG_MEF: u32 = 1 << 5;
const HW_CFG_BCE: u32 = 1 << 1;
const PM_CTRL_PHY_RST: u32 = 1 << 4;
const LED_SPD: u32 = 1 << 24;
const LED_LNK: u32 = 1 << 20;
const LED_FDX: u32 = 1 << 16;
const AFC_CFG_DEFAULT: u32 = 0x00F8_30A1;
const TX_CFG_ON: u32 = 1 << 2;
const MAC_CSR_RCVOWN: u32 = 1 << 23;
const MAC_CSR_FDPX: u32 = 1 << 20;
const MAC_CSR_MCPAS: u32 = 1 << 19;
const MAC_CSR_PRMS: u32 = 1 << 18;
const MAC_CSR_HPFILT: u32 = 1 << 13;
const MAC_CSR_TXEN: u32 = 1 << 3;
const MAC_CSR_RXEN: u32 = 1 << 2;
const MII_WRITE: u32 = 1 << 1;
const MII_BUSY: u32 = 1 << 0;

const TX_CMD_A_FIRST_SEG: u32 = 1 << 13;
const TX_CMD_A_LAST_SEG: u32 = 1 << 12;
const RX_STAT_ERROR: u32 = 1 << 15;
const ETHER_ALIGN: usize = 2;

// MII registers
const MII_BMCR: u8 = 0;
const MII_BMSR: u8 = 1;
const MII_ANAR: u8 = 4;
const MII_ANLPAR: u8 = 5;
const BMCR_RESET: u16 = 1 << 15;
const BMCR_ANENABLE: u16 = 1 << 12;
const BMCR_STARTNEG: u16 = 1 << 9;
const BMSR_LSTATUS: u16 = 1 << 2;
const ANAR_ALL: u16 = 0x0001 /* CSMA */ | 0x0020 /* 10 */ | 0x0040 /* 10FD */ | 0x0080 /* TX */ | 0x0100 /* TXFD */ | 0x0400 /* pause */ | 0x0800 /* asym pause */;
const PHY_INTR_STAT: u8 = 29;
const PHY_INTR_MASK: u8 = 30;

const RX_BUF_SIZE: usize = 24 * 1024; // must exceed BURST_CAP (37 x 512 = 18944): a smaller buffer splits a burst mid-frame
const RX_QUEUE_MAX: usize = 1024;
const RX_MAX_FAILURES: u32 = 50;
/// Bulk IN transfers kept queued on the endpoint (through stateless `xfer` handles): while one is parsed and
/// delivered the next is already running, instead of one idle gap per scheme round trip.
const RX_INFLIGHT: usize = 2;
const MIN_FRAME: usize = 14;
const MAX_FRAME: usize = 1522;
const STATS_INTERVAL: Duration = Duration::from_secs(5);
const PHY_ADDR: u8 = 1; // internal PHY

static T0: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
fn now_us() -> u64 {
    T0.get_or_init(Instant::now).elapsed().as_micros() as u64
}
// lag diagnostics (reset every stats line): sum/max/count of rx delivery lag, tx queue lag, tx transfer time, rx wait time
static RXLAG: [AtomicU64; 3] = [const { AtomicU64::new(0) }; 3];
static TXLAG: [AtomicU64; 3] = [const { AtomicU64::new(0) }; 3];
static TXXF: [AtomicU64; 3] = [const { AtomicU64::new(0) }; 3];
static RXXF: [AtomicU64; 3] = [const { AtomicU64::new(0) }; 3];
fn lag(a: &[AtomicU64; 3], us: u64) {
    a[0].fetch_add(us, Ordering::Relaxed);
    a[1].fetch_max(us, Ordering::Relaxed);
    a[2].fetch_add(1, Ordering::Relaxed);
}
fn lag_take(a: &[AtomicU64; 3]) -> String {
    let (s, m, n) = (a[0].swap(0, Ordering::Relaxed), a[1].swap(0, Ordering::Relaxed), a[2].swap(0, Ordering::Relaxed));
    format!("n={n} avg={}us max={m}us", if n > 0 { s / n } else { 0 })
}

static RX_XFERS: AtomicU64 = AtomicU64::new(0);
static RX_BYTES: AtomicU64 = AtomicU64::new(0);
static RX_FRAMES: AtomicU64 = AtomicU64::new(0);
static RX_DROPPED: AtomicU64 = AtomicU64::new(0);
static RX_ERRORS: AtomicU64 = AtomicU64::new(0);
static TX_FRAMES: AtomicU64 = AtomicU64::new(0);
static TX_BYTES: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED: AtomicU64 = AtomicU64::new(0);
static TX_ERRORS: AtomicU64 = AtomicU64::new(0);

/// Register access to the chip through vendor control requests. Shared by the init code, the link-poll thread
/// and nothing else, so one lock serialises it.
struct Chip {
    handle: XhciClientHandle,
}

impl Chip {
    fn read(&self, off: u16) -> std::result::Result<u32, String> {
        let mut buf = [0u8; 4];
        self.handle
            .device_request(PortReqTy::Vendor, PortReqRecipient::Device, UR_READ_REG, 0, off, DeviceReqData::In(&mut buf))
            .map_err(|e| format!("read reg {off:#x}: {e}"))?;
        Ok(u32::from_le_bytes(buf))
    }

    fn write(&self, off: u16, val: u32) -> std::result::Result<(), String> {
        let buf = val.to_le_bytes();
        self.handle
            .device_request(PortReqTy::Vendor, PortReqRecipient::Device, UR_WRITE_REG, 0, off, DeviceReqData::Out(&buf))
            .map_err(|e| format!("write reg {off:#x}: {e}"))
    }

    /// Wait until none of `bits` is set in `reg` (FreeBSD smsc_wait_for_bits).
    fn wait_clear(&self, reg: u16, bits: u32) -> std::result::Result<(), String> {
        let start = Instant::now();
        loop {
            if self.read(reg)? & bits == 0 {
                return Ok(());
            }
            if start.elapsed() > Duration::from_secs(1) {
                return Err(format!("timeout waiting for reg {reg:#x} bits {bits:#x}"));
            }
            thread::sleep(Duration::from_millis(10));
        }
    }

    fn mii_read(&self, phy: u8, reg: u8) -> std::result::Result<u16, String> {
        self.wait_clear(MII_ADDR, MII_BUSY)?;
        self.write(MII_ADDR, (u32::from(phy) << 11) | (u32::from(reg) << 6) | MII_BUSY)?;
        self.wait_clear(MII_ADDR, MII_BUSY)?;
        Ok(self.read(MII_DATA)? as u16)
    }

    fn mii_write(&self, phy: u8, reg: u8, val: u16) -> std::result::Result<(), String> {
        self.wait_clear(MII_ADDR, MII_BUSY)?;
        self.write(MII_DATA, u32::from(val))?;
        self.write(MII_ADDR, (u32::from(phy) << 11) | (u32::from(reg) << 6) | MII_WRITE | MII_BUSY)?;
        self.wait_clear(MII_ADDR, MII_BUSY)
    }

    fn set_mac(&self, mac: &[u8; 6]) -> std::result::Result<(), String> {
        let l = u32::from(mac[3]) << 24 | u32::from(mac[2]) << 16 | u32::from(mac[1]) << 8 | u32::from(mac[0]);
        let h = u32::from(mac[5]) << 8 | u32::from(mac[4]);
        self.write(MAC_ADDRL, l)?;
        self.write(MAC_ADDRH, h)
    }

    /// FreeBSD smsc_chip_init, with the burst/"turbo" receive mode left off (one frame per bulk transfer).
    fn init(&self, mac: &[u8; 6]) -> std::result::Result<u32, String> {
        self.write(HW_CFG, HW_CFG_LRST)?;
        self.wait_clear(HW_CFG, HW_CFG_LRST)?;
        self.write(PM_CTRL, PM_CTRL_PHY_RST)?;
        self.wait_clear(PM_CTRL, PM_CTRL_PHY_RST)?;
        self.set_mac(mac)?;

        let hw = self.read(HW_CFG)? | HW_CFG_BIR;
        self.write(HW_CFG, hw)?;
        self.write(BURST_CAP, 37)?; // high speed: several frames per bulk-in transfer
        self.write(BULK_IN_DLY, 0x0000_2000)?;

        let mut hw = self.read(HW_CFG)?;
        hw &= !HW_CFG_RXDOFF;
        hw |= ((ETHER_ALIGN as u32) << 9) & HW_CFG_RXDOFF;
        hw |= HW_CFG_MEF | HW_CFG_BCE;
        self.write(HW_CFG, hw)?;
        self.write(INTR_STATUS, 0xFFFF_FFFF)?;
        let rev = self.read(ID_REV)?;

        let led = self.read(LED_GPIO_CFG).unwrap_or(0) | LED_SPD | LED_LNK | LED_FDX;
        self.write(LED_GPIO_CFG, led)?;
        self.write(FLOW, 0)?;
        self.write(AFC_CFG, AFC_CFG_DEFAULT)?;
        self.write(VLAN1, 0x8100)?;
        self.write(COE_CTRL, 0)?; // no checksum offload

        if hw & HW_CFG_PSEL == 0 {
            // internal PHY (FreeBSD smsc_phy_init)
            self.mii_write(PHY_ADDR, MII_BMCR, BMCR_RESET)?;
            let start = Instant::now();
            loop {
                thread::sleep(Duration::from_millis(10));
                if self.mii_read(PHY_ADDR, MII_BMCR)? & BMCR_RESET == 0 {
                    break;
                }
                if start.elapsed() > Duration::from_secs(1) {
                    return Err("PHY reset timed out".into());
                }
            }
            self.mii_write(PHY_ADDR, MII_ANAR, ANAR_ALL)?;
            let _ = self.mii_read(PHY_ADDR, PHY_INTR_STAT)?;
            self.mii_write(PHY_ADDR, PHY_INTR_MASK, (1 << 6) | (1 << 4))?;
            let bmcr = self.mii_read(PHY_ADDR, MII_BMCR)? | BMCR_ANENABLE | BMCR_STARTNEG;
            self.mii_write(PHY_ADDR, MII_BMCR, bmcr)?;
        }

        // Receive all multicast + own unicast + broadcast (BCAST bit clear = receive), no hash filter.
        let csr = (self.read(MAC_CSR)? & !(MAC_CSR_PRMS | MAC_CSR_HPFILT)) | MAC_CSR_MCPAS;
        self.write(HASHH, 0)?;
        self.write(HASHL, 0)?;
        self.write(MAC_CSR, csr | MAC_CSR_TXEN)?;
        self.write(TX_CFG, TX_CFG_ON)?;
        self.write(MAC_CSR, csr | MAC_CSR_TXEN | MAC_CSR_RXEN)?;
        Ok(rev)
    }

    /// Poll the PHY; on a link change set the MAC duplex like smsc_miibus_statchg. Returns link state.
    fn link_poll(&self, last: bool) -> std::result::Result<bool, String> {
        // BMSR latches link-down: read twice.
        let _ = self.mii_read(PHY_ADDR, MII_BMSR)?;
        let bmsr = self.mii_read(PHY_ADDR, MII_BMSR)?;
        let up = bmsr & BMSR_LSTATUS != 0;
        if up && !last {
            let anar = self.mii_read(PHY_ADDR, MII_ANAR)?;
            let anlpar = self.mii_read(PHY_ADDR, MII_ANLPAR)?;
            let common = anar & anlpar;
            let full = common & (0x0100 | 0x0040) != 0;
            let speed = if common & (0x0100 | 0x0080) != 0 { 100 } else { 10 };
            let mut csr = self.read(MAC_CSR)?;
            let mut afc = self.read(AFC_CFG)?;
            if full {
                csr &= !MAC_CSR_RCVOWN;
                csr |= MAC_CSR_FDPX;
                afc &= !0xF;
            } else {
                csr &= !MAC_CSR_FDPX;
                csr |= MAC_CSR_RCVOWN;
                afc |= 0xF;
            }
            self.write(MAC_CSR, csr)?;
            self.write(FLOW, 0)?;
            self.write(AFC_CFG, afc)?;
            let scsr = self.mii_read(PHY_ADDR, 31).unwrap_or(0);
            let (pspeed, pfull) = match (scsr >> 2) & 7 {
                1 => (10, false),
                5 => (10, true),
                2 => (100, false),
                6 => (100, true),
                _ => (0, false),
            };
            log::info!(
                "smscd: link up (ANAR {anar:#06x} ANLPAR {anlpar:#06x}: {speed} Mb/s {}; PHY special status {scsr:#06x}: {pspeed} Mb/s {})",
                if full { "full duplex" } else { "half duplex" },
                if pfull { "full duplex" } else { "half duplex" }
            );
        } else if !up && last {
            log::info!("smscd: link down");
        }
        Ok(up)
    }
}

/// Frames waiting for the TX thread; each entry already carries its two TX command words.
struct TxQueue {
    q: Mutex<VecDeque<(Vec<u8>, u64)>>,
    cv: Condvar,
}

const TX_QUEUE_MAX: usize = 256;
const TX_BATCH_MAX: usize = 32 * 1024;

struct SmscAdapter {
    mac: [u8; 6],
    tx: Arc<TxQueue>,
    rx_queue: Arc<Mutex<VecDeque<(Vec<u8>, u64)>>>,
    link_up: Arc<AtomicBool>,
}

impl NetworkAdapter for SmscAdapter {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.link_up.load(Ordering::Relaxed))
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.lock().unwrap().front().map_or(0, |(f, _)| f.len())
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        let Some((frame, t)) = self.rx_queue.lock().unwrap().pop_front() else {
            return Ok(None);
        };
        lag(&RXLAG, now_us().saturating_sub(t));
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Ok(Some(n))
    }

    /// Queue the frame for the TX thread so the netstack is not held up for the USB transfer.
    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.link_up.load(Ordering::Relaxed) {
            TX_DROPPED.fetch_add(1, Ordering::Relaxed);
            return Ok(buf.len());
        }
        // TX command A/B words, then the frame, padded to a 4-byte boundary (FreeBSD smsc_bulk_write_callback).
        let mut out = Vec::with_capacity(8 + buf.len() + 3);
        out.extend_from_slice(&((buf.len() as u32 & 0x7FF) | TX_CMD_A_FIRST_SEG | TX_CMD_A_LAST_SEG).to_le_bytes());
        out.extend_from_slice(&(buf.len() as u32 & 0x7FF).to_le_bytes());
        out.extend_from_slice(buf);
        while out.len() % 4 != 0 {
            out.push(0);
        }
        let mut q = self.tx.q.lock().unwrap();
        if q.len() >= TX_QUEUE_MAX {
            TX_DROPPED.fetch_add(1, Ordering::Relaxed);
            return Ok(buf.len());
        }
        q.push_back((out, now_us()));
        drop(q);
        self.tx.cv.notify_one();
        Ok(buf.len())
    }
}

fn tx_loop(mut bulk_out: XhciEndpHandle, out_max_packet: usize, tx: Arc<TxQueue>) {
    let mut batch: Vec<u8> = Vec::with_capacity(TX_BATCH_MAX + 2048);
    loop {
        batch.clear();
        let mut frames = 0u64;
        {
            let mut q = tx.q.lock().unwrap();
            while q.is_empty() {
                q = tx.cv.wait(q).unwrap();
            }
            while let Some((f, t)) = q.front() {
                if !batch.is_empty() && batch.len() + f.len() > TX_BATCH_MAX {
                    break;
                }
                lag(&TXLAG, now_us().saturating_sub(*t));
                batch.extend_from_slice(f);
                q.pop_front();
                frames += 1;
            }
        }
        let t_wr = now_us();
        let r_wr = bulk_out.transfer_write(&batch);
        lag(&TXXF, now_us().saturating_sub(t_wr));
        match r_wr {
            Ok(_) => {
                if out_max_packet != 0 && batch.len() % out_max_packet == 0 {
                    let _ = bulk_out.transfer_write(&[]);
                }
                TX_FRAMES.fetch_add(frames, Ordering::Relaxed);
                TX_BYTES.fetch_add(batch.len() as u64, Ordering::Relaxed);
            }
            Err(err) => {
                TX_ERRORS.fetch_add(frames, Ordering::Relaxed);
                log::warn!("smscd: tx failed: {err}");
                if let Err(rerr) = bulk_out.reset(false) {
                    log::warn!("smscd: tx endpoint reset failed: {rerr}");
                }
                thread::sleep(Duration::from_millis(5));
            }
        }
    }
}

/// Parse one bulk-in transfer: [status:4 LE][pad:2][frame incl. 4-byte CRC], possibly several, 4-byte aligned.
fn parse_rx(buf: &[u8], q: &mut VecDeque<(Vec<u8>, u64)>) -> usize {
    let tnow = now_us();
    let mut off = 0;
    let mut frames = 0;
    while off < buf.len() {
        off = (off + 3) & !3;
        if off + 4 > buf.len() {
            break;
        }
        let hdr = u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]);
        off += 4 + ETHER_ALIGN;
        let pktlen = ((hdr >> 16) & 0x3FFF) as usize;
        if hdr & RX_STAT_ERROR != 0 {
            if RX_ERRORS.fetch_add(1, Ordering::Relaxed) < 12 {
                log::warn!("smscd: rx frame error status {hdr:#010x} (transfer {} B, offset {off})", buf.len());
            }
        } else {
            if pktlen < 4 + MIN_FRAME || off + pktlen > buf.len() {
                break;
            }
            let n = pktlen - 4; // strip the CRC
            if n <= MAX_FRAME {
                q.push_back((buf[off..off + n].to_vec(), tnow));
                frames += 1;
            }
        }
        off += pktlen;
    }
    frames
}

fn rx_loop(mut bulk_in: XhciEndpHandle, rx_queue: Arc<Mutex<VecDeque<(Vec<u8>, u64)>>>, mut wake: PipeWriter) {
    let mut buf = vec![0u8; RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        let t_rd = now_us();
        let r_rd = bulk_in.transfer_read(&mut buf);
        lag(&RXXF, now_us().saturating_sub(t_rd));
        match r_rd {
            Ok(st) => {
                failures = 0;
                let n = (st.bytes_transferred as usize).min(buf.len());
                RX_XFERS.fetch_add(1, Ordering::Relaxed);
                RX_BYTES.fetch_add(n as u64, Ordering::Relaxed);
                let mut q = rx_queue.lock().unwrap();
                if q.len() >= RX_QUEUE_MAX {
                    RX_DROPPED.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
                let got = parse_rx(&buf[..n], &mut q);
                drop(q);
                if got > 0 {
                    RX_FRAMES.fetch_add(got as u64, Ordering::Relaxed);
                    let _ = wake.write(&[1]);
                }
            }
            Err(err) => {
                failures += 1;
                RX_ERRORS.fetch_add(1, Ordering::Relaxed);
                if failures <= 5 || failures % 10 == 0 {
                    log::warn!("smscd: rx error ({failures}/{RX_MAX_FAILURES}): {err}");
                }
                let _ = bulk_in.reset(false);
                if failures >= RX_MAX_FAILURES {
                    log::error!("smscd: too many rx errors; stopping rx thread");
                    return;
                }
                thread::sleep(Duration::from_millis(20));
            }
        }
    }
}

/// Ordered delivery for the pipelined receive: transfers complete on the endpoint in order, but the threads that
/// waited for them may wake in any order. Each carries the driver's per-endpoint sequence number (assigned in
/// completion order); frames are delivered in sequence.
struct RxGate {
    state: Mutex<RxGateState>,
    cv: Condvar,
}

struct RxGateState {
    /// The first transfer fixes `next`; the other workers only start once it is known.
    primed: bool,
    next: Option<u64>,
    ready: BTreeSet<u64>,
}

fn rx_worker(
    index: usize,
    mut xfer: File,
    ctl: Arc<Mutex<XhciEndpHandle>>,
    gate: Arc<RxGate>,
    rx_queue: Arc<Mutex<VecDeque<(Vec<u8>, u64)>>>,
    mut wake: PipeWriter,
) {
    if index > 0 {
        let mut st = gate.state.lock().unwrap();
        while !st.primed {
            st = gate.cv.wait(st).unwrap();
        }
    }
    let mut buf = vec![0u8; 8 + RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        let t_rd = now_us();
        let r_rd = xfer.read(&mut buf);
        lag(&RXXF, now_us().saturating_sub(t_rd));
        let n = match r_rd {
            Ok(n) if n >= 8 => {
                failures = 0;
                n
            }
            res => {
                failures += 1;
                RX_ERRORS.fetch_add(1, Ordering::Relaxed);
                if failures <= 5 || failures % 10 == 0 {
                    match res {
                        Ok(n) => log::warn!("smscd: rx short xfer read of {n} bytes ({failures}/{RX_MAX_FAILURES})"),
                        Err(err) => log::warn!("smscd: rx error ({failures}/{RX_MAX_FAILURES}): {err}"),
                    }
                }
                {
                    // The sequence of the failed transfer is lost: the lowest ready one goes next.
                    let mut st = gate.state.lock().unwrap();
                    st.primed = true;
                    st.next = None;
                    gate.cv.notify_all();
                }
                let _ = ctl.lock().unwrap().reset(false);
                if failures >= RX_MAX_FAILURES {
                    log::error!("smscd: too many rx errors; stopping rx thread {index}");
                    return;
                }
                thread::sleep(Duration::from_millis(20));
                continue;
            }
        };
        let seq = u64::from_le_bytes(buf[..8].try_into().unwrap());
        let len = (n - 8).min(RX_BUF_SIZE);
        RX_XFERS.fetch_add(1, Ordering::Relaxed);
        RX_BYTES.fetch_add(len as u64, Ordering::Relaxed);

        let mut st = gate.state.lock().unwrap();
        st.ready.insert(seq);
        let mut waited = Duration::ZERO;
        loop {
            let lowest = st.ready.first() == Some(&seq);
            let mut my_turn = match st.next {
                Some(next) => seq <= next,
                None => lowest,
            };
            // A sequence number that never shows up would hold the others for good: after 20 ms the lowest goes.
            if !my_turn && lowest && waited >= Duration::from_millis(20) {
                my_turn = true;
            }
            if my_turn {
                break;
            }
            let (g, res) = gate.cv.wait_timeout(st, Duration::from_millis(10)).unwrap();
            st = g;
            if res.timed_out() {
                waited += Duration::from_millis(10);
            }
        }
        // Parse and queue while holding the gate so the next transfer cannot pass this one.
        {
            let mut q = rx_queue.lock().unwrap();
            if q.len() >= RX_QUEUE_MAX {
                RX_DROPPED.fetch_add(1, Ordering::Relaxed);
            } else {
                let got = parse_rx(&buf[8..8 + len], &mut q);
                drop(q);
                if got > 0 {
                    RX_FRAMES.fetch_add(got as u64, Ordering::Relaxed);
                    let _ = wake.write(&[1]);
                }
            }
        }
        st.ready.remove(&seq);
        st.next = Some(seq + 1);
        st.primed = true;
        drop(st);
        gate.cv.notify_all();
    }
}

fn set_nonblock(fd: std::os::fd::RawFd) {
    if let Err(err) = syscall::fcntl(fd as usize, syscall::F_SETFL, syscall::O_NONBLOCK) {
        log::warn!("smscd: cannot set O_NONBLOCK on pipe fd {fd}: {err}");
    }
}

/// MAC address from the devicetree (the Pi firmware fills `local-mac-address` into the LAN95xx node).
fn mac_from_dt() -> Option<[u8; 6]> {
    let dtb = dt_interface::read_dtb().ok()?;
    let tree = dt_interface::Tree::parse(&dtb).ok()?;
    for node in 0..tree.nodes.len() {
        let is_usb_eth = tree.strings(node, "compatible").iter().any(|c| c.starts_with("usb424,"));
        if !is_usb_eth {
            continue;
        }
        for name in ["local-mac-address", "mac-address"] {
            if let Some(v) = tree.prop(node, name) {
                if v.len() == 6 && v.iter().any(|&b| b != 0) && v[0] & 1 == 0 {
                    let mut mac = [0u8; 6];
                    mac.copy_from_slice(v);
                    return Some(mac);
                }
            }
        }
    }
    None
}

fn valid_mac(m: &[u8; 6]) -> bool {
    m != &[0xff; 6] && m != &[0; 6] && m[0] & 1 == 0
}

fn daemon(daemon: daemon::Daemon) -> ! {
    const USAGE: &str = "usage: smscd <scheme> <port> <interface>";
    let mut args = env::args().skip(1);
    let scheme_name = args.next().expect(USAGE);
    let port: PortId = args.next().expect(USAGE).parse().expect("smscd: invalid port id");
    let _interface: u8 = args.next().expect(USAGE).parse().expect("smscd: invalid interface number");

    let log_name = format!("{}_{}_smsc", scheme_name.trim_start_matches("usb."), port);
    common::setup_logging("net", "usb", &log_name, common::output_level(), common::file_level());
    log::info!("smscd: starting on {scheme_name} port {port}");

    let handle = match XhciClientHandle::new(scheme_name.clone(), port) {
        Ok(h) => h,
        Err(err) => {
            log::error!("smscd: open port failed: {err}");
            process::exit(1);
        }
    };
    let dev = match handle.get_standard_descs() {
        Ok(d) => d,
        Err(err) => {
            log::error!("smscd: descriptors: {err}");
            process::exit(1);
        }
    };
    log::info!("smscd: device {:04x}:{:04x}", dev.vendor, dev.product);

    // Configuration 1, interface 0: bulk IN, bulk OUT (the interrupt endpoint is not used: the link is polled).
    let Some(cfg) = dev.config_descs.first() else {
        log::error!("smscd: no configuration");
        process::exit(1);
    };
    let Some(ifd) = cfg.interface_descs.iter().find(|i| i.alternate_setting == 0) else {
        log::error!("smscd: no interface");
        process::exit(1);
    };
    let (mut bulk_in, mut bulk_out, mut out_mps) = (None, None, 512usize);
    let mut idx = 0u8;
    for i in &cfg.interface_descs {
        for ep in &i.endpoints {
            idx += 1;
            if i.number != ifd.number || i.alternate_setting != 0 {
                continue;
            }
            match (ep.ty(), ep.direction()) {
                (EndpointTy::Bulk, EndpDirection::In) => bulk_in = Some(idx),
                (EndpointTy::Bulk, EndpDirection::Out) => {
                    bulk_out = Some(idx);
                    out_mps = usize::from(ep.max_packet_size & 0x7FF);
                }
                _ => {}
            }
        }
    }
    let (Some(bulk_in), Some(bulk_out)) = (bulk_in, bulk_out) else {
        log::error!("smscd: bulk endpoints not found");
        process::exit(1);
    };
    log::info!("smscd: bulk in ep {bulk_in} out ep {bulk_out} (mps {out_mps})");

    if let Err(err) = handle.configure_endpoints(&ConfigureEndpointsReq {
        config_desc: cfg.configuration_value,
        interface_desc: Some(ifd.number),
        alternate_setting: Some(ifd.alternate_setting),
        hub_ports: None,
    }) {
        log::error!("smscd: configure_endpoints failed: {err}");
        process::exit(1);
    }

    let chip = Arc::new(Mutex::new(Chip { handle }));

    // MAC: devicetree, then whatever the chip holds (EEPROM autoload), else a locally administered fallback.
    let mac = {
        let c = chip.lock().unwrap();
        if let Some(m) = mac_from_dt() {
            log::info!("smscd: MAC from devicetree");
            m
        } else {
            let l = c.read(MAC_ADDRL).unwrap_or(0xFFFF_FFFF);
            let h = c.read(MAC_ADDRH).unwrap_or(0xFFFF);
            let m = [l as u8, (l >> 8) as u8, (l >> 16) as u8, (l >> 24) as u8, h as u8, (h >> 8) as u8];
            if valid_mac(&m) {
                log::info!("smscd: MAC from chip registers");
                m
            } else {
                log::warn!("smscd: no MAC address found; using a fixed locally administered one");
                [0x02, 0x00, 0x24, 0x95, (dev.product >> 8) as u8, dev.product as u8]
            }
        }
    };
    log::info!("smscd: MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    match chip.lock().unwrap().init(&mac) {
        Ok(rev) => log::info!("smscd: chip {:04x} rev {:04x} initialised", rev >> 16, rev & 0xFFFF),
        Err(err) => {
            log::error!("smscd: chip init failed: {err}");
            process::exit(1);
        }
    }

    let (bulk_in_h, bulk_out_h) = {
        let c = chip.lock().unwrap();
        (
            c.handle.open_endpoint(bulk_in).expect("smscd: open bulk IN failed"),
            c.handle.open_endpoint(bulk_out).expect("smscd: open bulk OUT failed"),
        )
    };

    // Link poll thread (the chip's interrupt endpoint is not used).
    let link_up = Arc::new(AtomicBool::new(false));
    {
        let (chip, link) = (Arc::clone(&chip), Arc::clone(&link_up));
        thread::Builder::new()
            .name("smscd-link".into())
            .spawn(move || {
                let mut last = false;
                loop {
                    match chip.lock().unwrap().link_poll(last) {
                        Ok(up) => {
                            last = up;
                            link.store(up, Ordering::Relaxed);
                        }
                        Err(err) => log::warn!("smscd: link poll: {err}"),
                    }
                    thread::sleep(Duration::from_millis(500));
                }
            })
            .expect("smscd: spawn link thread");
    }

    let (mut rx_wake_r, rx_wake_w) = std::io::pipe().expect("smscd: create rx wake pipe");
    // Non-blocking: a blocking drain read after a stale event would stall the whole event loop.
    set_nonblock(rx_wake_r.as_raw_fd());
    set_nonblock(rx_wake_w.as_raw_fd());
    let rx_queue = Arc::new(Mutex::new(VecDeque::with_capacity(64)));
    let rx_xfers: Vec<File> = {
        let c = chip.lock().unwrap();
        (0..RX_INFLIGHT).map_while(|_| c.handle.open_endpoint_xfer(bulk_in).ok()).collect()
    };
    if rx_xfers.len() < RX_INFLIGHT {
        // No stateless xfer handles: one blocking read at a time.
        log::info!("smscd: rx in flight: 1");
        let rx_q = Arc::clone(&rx_queue);
        thread::Builder::new()
            .name("smscd-rx".into())
            .spawn(move || rx_loop(bulk_in_h, rx_q, rx_wake_w))
            .expect("smscd: spawn rx thread");
    } else {
        log::info!("smscd: rx in flight: {}", rx_xfers.len());
        let ctl = Arc::new(Mutex::new(bulk_in_h));
        let gate = Arc::new(RxGate {
            state: Mutex::new(RxGateState { primed: false, next: None, ready: BTreeSet::new() }),
            cv: Condvar::new(),
        });
        for (i, xfer) in rx_xfers.into_iter().enumerate() {
            let (ctl, gate, q) = (Arc::clone(&ctl), Arc::clone(&gate), Arc::clone(&rx_queue));
            let wake = rx_wake_w.try_clone().expect("smscd: clone rx wake pipe");
            thread::Builder::new()
                .name(format!("smscd-rx{i}"))
                .spawn(move || rx_worker(i, xfer, ctl, gate, q, wake))
                .expect("smscd: spawn rx thread");
        }
    }

    let (mut tick_r, mut tick_w) = std::io::pipe().expect("smscd: create tick pipe");
    set_nonblock(tick_r.as_raw_fd());
    thread::Builder::new()
        .name("smscd-stats".into())
        .spawn(move || loop {
            thread::sleep(STATS_INTERVAL);
            if tick_w.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("smscd: spawn stats thread");

    let tx = Arc::new(TxQueue { q: Mutex::new(VecDeque::new()), cv: Condvar::new() });
    {
        let tx = Arc::clone(&tx);
        thread::Builder::new()
            .name("smscd-tx".into())
            .spawn(move || tx_loop(bulk_out_h, out_mps, tx))
            .expect("smscd: spawn tx thread");
    }
    let adapter = SmscAdapter { mac, tx, rx_queue, link_up: Arc::clone(&link_up) };
    let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.smsc".to_string());

    user_data! {
        enum Source {
            Rx,
            Tick,
            Scheme,
        }
    }
    let mut event_queue = EventQueue::<Source>::new().expect("smscd: event queue");
    event_queue.subscribe(rx_wake_r.as_raw_fd() as usize, Source::Rx, event::EventFlags::READ).expect("smscd: watch rx pipe");
    event_queue.subscribe(tick_r.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ).expect("smscd: watch tick pipe");
    event_queue.subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ).expect("smscd: watch scheme");

    let mut drain = [0u8; 64];
    loop {
        let ev = match event_queue.next() {
            Some(Ok(ev)) => ev,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("smscd: event queue error: {e}"),
            None => break,
        };
        match ev.user_data {
            Source::Rx => {
                let _ = rx_wake_r.read(&mut drain);
            }
            Source::Tick => {
                let _ = tick_r.read(&mut drain);
                log::info!(
                    "smscd stats: rx {} ({}B, xfers={}, drop={}, err={}); tx {} ({}B, drop={}, err={}); link {}; rxdeliver[{}] rxxfer[{}] txqueue[{}] txxfer[{}]",
                    RX_FRAMES.load(Ordering::Relaxed),
                    RX_BYTES.load(Ordering::Relaxed),
                    RX_XFERS.load(Ordering::Relaxed),
                    RX_DROPPED.load(Ordering::Relaxed),
                    RX_ERRORS.load(Ordering::Relaxed),
                    TX_FRAMES.load(Ordering::Relaxed),
                    TX_BYTES.load(Ordering::Relaxed),
                    TX_DROPPED.load(Ordering::Relaxed),
                    TX_ERRORS.load(Ordering::Relaxed),
                    if link_up.load(Ordering::Relaxed) { "up" } else { "down" },
                    lag_take(&RXLAG),
                    lag_take(&RXXF),
                    lag_take(&TXLAG),
                    lag_take(&TXXF)
                );
            }
            Source::Scheme => {}
        }
        scheme.tick().expect("smscd: scheme tick failed");
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new_unsupervised(daemon);
}
