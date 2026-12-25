//! CPSW2G host port over the MCU NAVSS UDMA: CPPI5 host packet descriptors in DMA memory, rings driven
//! through the ring accelerator's real-time registers, everything register-side through the kernel's batched
//! MMIO call (EL0 accesses to those pages are rejected by the interconnect).
//!
//! CPPI5 host packet descriptor layout (words): 0 desc info (type 1 << 30, EPIB present << 29, PS word count
//! << 22, packet length), 1 packet info 1 (packet id << 14, flow id), 2 packet info 2 (packet type << 27,
//! return queue), 3 src/dst tag, 4-5 next descriptor, 6-7 buffer pointer, 8 buffer length, 9 original buffer
//! length, 10-11 original buffer pointer, 12-15 EPIB, 16-19 PS data; 128 bytes per descriptor in total.
//! (Field positions: TI's BSD-3 MCU+ SDK csl_udmap_cppi5.h; register facts as noted in regs.rs.)

use std::collections::VecDeque;
use std::ptr;
use std::sync::atomic::{fence, Ordering};
use std::time::{Duration, Instant};

use common::dma::Dma;
use driver_network::NetworkAdapter;
use navss_mmio::Op;
use syscall::error::Result;

use crate::mii::{Link, Mii};
use crate::regs::*;
use crate::tisci::{self, Done, Plan};
use crate::Regs;

const DESC: usize = 128;
const TX_N: usize = 64;
const RX_N: usize = 128;
const BUF: usize = 2048;
const MAX_FRAME: usize = 1536;
const MIN_FRAME: usize = 60;
const RING_PAGE: usize = 0x1000;
const OFF_RING: [usize; 4] = [0, RING_PAGE, 2 * RING_PAGE, 3 * RING_PAGE];
const OFF_TX_DESC: usize = 0x4000;
const OFF_RX_DESC: usize = 0x6000;
const OFF_TX_BUF: usize = 0x10000;
const OFF_RX_BUF: usize = 0x30000;
const DMA_BYTES: usize = 0x80000;
const RING_COUNT: [u32; 4] = [TX_N as u32, TX_N as u32, RX_N as u32, RX_N as u32];
const PKT_TYPE_CPSW: u32 = 7;
/// RX queue limit before frames are dropped (the netstack reads them out).
const RX_QUEUE_MAX: usize = 256;
/// Log this many received frames in detail (bring-up).
const RX_LOG: u32 = 30;

#[derive(Default, Debug)]
pub struct Stats {
    /// Interrupts taken, and completions the slow poll found that no interrupt had reported.
    pub irqs: u64,
    pub poll_found: u64,
    pub rx_frames: u64,
    pub rx_bytes: u64,
    pub rx_dropped: u64,
    pub rx_bad: u64,
    pub tx_frames: u64,
    pub tx_nolink: u64,
    pub tx_full: u64,
    pub tx_oversize: u64,
}

struct Ring {
    mem: *mut u64,
    count: u32,
    pos: u32,
    rt: u64,
}

impl Ring {
    /// Next element of a ring the hardware fills (completion rings); appends the "-1" doorbell write.
    fn pop(&mut self, ops: &mut Vec<Op>) -> u64 {
        let v = unsafe { ptr::read_volatile(self.mem.add(self.pos as usize)) };
        self.pos = (self.pos + 1) % self.count;
        ops.push(Op::write(self.rt + RING_DB, 0xffff_ffff));
        v
    }

    /// Queue an element the hardware consumes; appends the "+1" doorbell write.
    fn push(&mut self, v: u64, ops: &mut Vec<Op>) {
        unsafe { ptr::write_volatile(self.mem.add(self.pos as usize), v) };
        self.pos = (self.pos + 1) % self.count;
        ops.push(Op::write(self.rt + RING_DB, 1));
    }
}

pub struct Cpsw {
    regs: Regs,
    plan: Plan,
    done: Done,
    dma: Dma<[u8]>,
    base: u64,
    mac: [u8; 6],
    phy: u32,
    tx_sub: Ring,
    tx_cq: Ring,
    rx_fdq: Ring,
    rx_cq: Ring,
    tx_free: Vec<usize>,
    rx_queue: VecDeque<Vec<u8>>,
    link: Option<Link>,
    pub stats: Stats,
    logged: u32,
}

pub struct PhyParams {
    pub addr: u32,
    pub rx_delay: u32,
    pub tx_delay: u32,
    pub fifo_depth: u32,
}

fn flush(regs: &Regs, ops: &mut Vec<Op>) {
    fence(Ordering::SeqCst);
    for chunk in ops.chunks_mut(navss_mmio::MAX_BATCH) {
        regs.batch(chunk);
    }
    ops.clear();
}

impl Cpsw {
    pub fn new(regs: Regs, phy: &PhyParams, caps: (u32, u32)) -> Result<Cpsw, String> {
        let (tchan_cnt, echan_cnt) = caps;
        log::info!("cpswd: power up (NAVSS, ringacc, UDMAP, CPSW2G)");
        tisci::power_up()?;

        // The very first access to the CPSW2G block, after power-on: ONE read of its version register, printed
        // before and after (an EL0 SError here means the block needs the kernel call: CPSWD_MMIO=kernel).
        eprintln!("cpswd: first access: {} read of the CPSW2G ID/version register {CPSW_BASE:#x}", if regs.is_direct() { "EL0" } else { "kernel-mediated" });
        let ver = regs.rd(CPSW_BASE);
        eprintln!("cpswd: CPSW2G ID/version register = {ver:#x}");
        log::info!("cpswd: CPSW2G ID/version register = {ver:#x} ({})", if regs.is_direct() { "EL0 read" } else { "kernel read" });

        // RGMII on port 1, then the MAC address from the efuse.
        regs.wr(GMII_SEL_PORT1, GMII_SEL_RGMII);
        let sel = regs.rd(GMII_SEL_PORT1);
        log::info!("cpswd: gmii-sel port 1 = {sel:#x} (RGMII = {GMII_SEL_RGMII})");
        let (lo, hi) = (regs.rd(MAC_EFUSE), regs.rd(MAC_EFUSE + 4));
        let mac = [(hi >> 8) as u8, hi as u8, (lo >> 24) as u8, (lo >> 16) as u8, (lo >> 8) as u8, lo as u8];
        log::info!(
            "cpswd: MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} from the efuse",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
        );
        log::info!(
            "cpswd: CPSW versions: nuss {:#x} cpsw {:#x} ale {:#x}",
            regs.rd(CPSW_BASE),
            regs.rd(NU),
            regs.rd(ALE)
        );

        let plan = Plan::new(tchan_cnt, echan_cnt)?;
        log::info!("cpswd: plan {plan:?}");
        let dma = unsafe { Dma::<[u8]>::zeroed_slice(DMA_BYTES).map_err(|e| format!("dma: {e}"))?.assume_init() };
        let base = dma.physical() as u64;
        let virt = dma.as_ptr() as *mut u8;
        let ring = |i: usize| Ring {
            mem: unsafe { virt.add(OFF_RING[i]) as *mut u64 },
            count: RING_COUNT[i],
            pos: 0,
            rt: RING_RT + u64::from(plan.rings[i]) * 0x1000,
        };
        let mut s = Cpsw {
            tx_sub: ring(0),
            tx_cq: ring(1),
            rx_fdq: ring(2),
            rx_cq: ring(3),
            regs,
            plan,
            done: Done::default(),
            dma,
            base,
            mac,
            phy: phy.addr,
            tx_free: (0..TX_N).rev().collect(),
            rx_queue: VecDeque::new(),
            link: None,
            stats: Stats::default(),
            logged: 0,
        };
        if let Err(e) = s.start(phy) {
            tisci::release(&s.plan, &s.done);
            return Err(e);
        }
        Ok(s)
    }

    fn start(&mut self, phy: &PhyParams) -> Result<(), String> {
        let ring_phys = [
            self.base + OFF_RING[0] as u64,
            self.base + OFF_RING[1] as u64,
            self.base + OFF_RING[2] as u64,
            self.base + OFF_RING[3] as u64,
        ];
        tisci::configure(&self.plan, ring_phys, RING_COUNT, &mut self.done)?;
        log::info!("cpswd: rings, channels, flow and PSI-L threads configured");

        // Post every RX descriptor on the free-descriptor ring.
        let mut ops = Vec::new();
        for i in 0..RX_N {
            self.prep_rx(i);
            let p = self.rx_desc_phys(i);
            self.rx_fdq.push(p, &mut ops);
        }
        flush(&self.regs, &mut ops);
        log::info!("cpswd: {RX_N} receive descriptors posted");

        // Channels: RX channel then its peer, TX peer then the TX channel.
        let t = TCHAN_RT + u64::from(self.plan.tchan) * 0x1000;
        let r = RCHAN_RT + u64::from(self.plan.rchan) * 0x1000;
        let mut en = vec![
            Op::write(t + RT_CTL, 0),
            Op::write(t + RT_PEER_EN, 0),
            Op::write(r + RT_PEER_EN, 0),
            Op::write(r + RT_CTL, 0),
            Op::write(r + RT_CTL, CTL_EN),
            Op::write(r + RT_PEER_EN, PEER_ENABLE),
            Op::write(t + RT_PEER_EN, PEER_ENABLE),
            Op::write(t + RT_CTL, CTL_EN),
        ];
        flush(&self.regs, &mut en);
        log::info!(
            "cpswd: channels enabled: tx {:#x}/{:#x} rx {:#x}/{:#x}",
            self.regs.rd(t + RT_CTL),
            self.regs.rd(t + RT_PEER_EN),
            self.regs.rd(r + RT_CTL),
            self.regs.rd(r + RT_PEER_EN)
        );

        // CPSW: host port on, flow base, ALE in bypass (every frame to the host), port 1 MAC-only.
        let rg = &self.regs;
        rg.wr(NU_CTL, CTL_P0_ENABLE | CTL_P0_TX_CRC_REMOVE | CTL_P0_RX_PAD);
        rg.wr(NU_PTYPE, 0);
        rg.wr(NU_STAT_PORT_EN, 1 | (1 << 1));
        rg.wr(port(0) + PN_RX_MAXLEN, MAX_FRAME as u32);
        rg.wr(port(0) + P0_FLOW_ID, self.plan.flow);
        rg.wr(ALE_CTL, ALE_CTL_ENABLE | ALE_CTL_RESET_TABLE | ALE_CTL_BYPASS);
        rg.wr(ale_port_ctl(0), ALE_PORT_FORWARD);
        rg.wr(ALE_THREADMAPDEF, ALE_DEFTHREAD_EN);
        rg.wr(port(1) + PN_RX_MAXLEN, MAX_FRAME as u32);
        let m = self.mac;
        rg.wr(port(1) + PN_SA_H, u32::from(m[0]) | u32::from(m[1]) << 8 | u32::from(m[2]) << 16 | u32::from(m[3]) << 24);
        rg.wr(port(1) + PN_SA_L, u32::from(m[4]) | u32::from(m[5]) << 8);
        rg.wr(ale_port_ctl(1), ALE_PORT_MAC_ONLY | ALE_PORT_FORWARD);
        rg.wr(macsl(1) + MACSL_RESET, 1);
        let t0 = Instant::now();
        while rg.rd(macsl(1) + MACSL_RESET) & 1 != 0 {
            if t0.elapsed() > Duration::from_millis(100) {
                return Err("port 1 MAC sliver reset did not finish".into());
            }
            std::thread::yield_now();
        }
        rg.wr(macsl(1) + MACSL_CTL, 0);
        log::info!("cpswd: CPSW configured (ALE bypass, port 1 MAC-only)");

        let mii = Mii { regs: &self.regs, phy: self.phy, pin: Default::default() };
        mii.enable()?;
        log::info!("cpswd: MDIO alive mask {:#x}", self.regs.rd(MDIO_ALIVE));
        // Manual mode as TI opens it; if the PHY does not answer, retry once with CONTROL.ENABLE set (the other
        // behaviour seen in TI's sources).
        if mii.read(MII_PHYID2).is_err() {
            log::warn!("cpswd: PHY {} did not ACK in manual mode; retrying with MDIO CONTROL.ENABLE set", self.phy);
            mii.enable_state_machine();
        }
        let (id1, id2) = mii.init(phy.rx_delay, phy.tx_delay, phy.fifo_depth)?;
        log::info!("cpswd: PHY {} id {id1:#06x}:{id2:#06x}, DP83867 RGMII delays set, autonegotiation started", self.phy);
        Ok(())
    }

    fn tx_desc_phys(&self, i: usize) -> u64 {
        self.base + (OFF_TX_DESC + i * DESC) as u64
    }
    fn rx_desc_phys(&self, i: usize) -> u64 {
        self.base + (OFF_RX_DESC + i * DESC) as u64
    }
    fn desc_ptr(&self, off: usize) -> *mut u32 {
        unsafe { (self.dma.as_ptr() as *mut u8).add(off) as *mut u32 }
    }

    fn prep_rx(&mut self, i: usize) {
        let d = self.desc_ptr(OFF_RX_DESC + i * DESC);
        let buf = self.base + (OFF_RX_BUF + i * BUF) as u64;
        unsafe {
            for w in 0..(DESC / 4) {
                ptr::write_volatile(d.add(w), 0);
            }
            ptr::write_volatile(d, (1 << 30) | (1 << 29) | (4 << 22));
            ptr::write_volatile(d.add(2), self.plan.rings[3]);
            ptr::write_volatile(d.add(6), buf as u32);
            ptr::write_volatile(d.add(7), (buf >> 32) as u32);
            ptr::write_volatile(d.add(8), BUF as u32);
            ptr::write_volatile(d.add(9), BUF as u32);
            ptr::write_volatile(d.add(10), buf as u32);
            ptr::write_volatile(d.add(11), (buf >> 32) as u32);
        }
    }

    fn reclaim_tx(&mut self, ops: &mut Vec<Op>, n: u32) {
        for _ in 0..n {
            let addr = self.tx_cq.pop(ops);
            let off = addr.wrapping_sub(self.base + OFF_TX_DESC as u64);
            let idx = (off / DESC as u64) as usize;
            if off % DESC as u64 == 0 && idx < TX_N {
                self.tx_free.push(idx);
            } else {
                log::warn!("cpswd: odd TX completion {addr:#x}");
            }
        }
    }

    /// Hardware occupancy of the RX and TX completion rings (diagnostic).
    pub fn occupancy(&self) -> (u32, u32) {
        let mut occ = [Op::read(self.rx_cq.rt + RING_OCC), Op::read(self.tx_cq.rt + RING_OCC)];
        self.regs.batch(&mut occ);
        (occ[0].value & RING_OCC_MASK, occ[1].value & RING_OCC_MASK)
    }

    /// Drain the completion rings. Called from the tick and after every event.
    pub fn service(&mut self) -> usize {
        let mut occ = [Op::read(self.rx_cq.rt + RING_OCC), Op::read(self.tx_cq.rt + RING_OCC)];
        self.regs.batch(&mut occ);
        let rx_n = (occ[0].value & RING_OCC_MASK).min(RX_N as u32 / 2);
        let tx_n = (occ[1].value & RING_OCC_MASK).min(TX_N as u32);
        if rx_n == 0 && tx_n == 0 {
            return 0;
        }
        let mut ops = Vec::with_capacity((tx_n + 2 * rx_n) as usize);
        self.reclaim_tx(&mut ops, tx_n);
        for _ in 0..rx_n {
            let addr = self.rx_cq.pop(&mut ops);
            let off = addr.wrapping_sub(self.base + OFF_RX_DESC as u64);
            let idx = (off / DESC as u64) as usize;
            if off % DESC as u64 != 0 || idx >= RX_N {
                log::warn!("cpswd: odd RX completion {addr:#x}");
                self.stats.rx_bad += 1;
                continue;
            }
            let d = self.desc_ptr(OFF_RX_DESC + idx * DESC);
            let (w0, w1) = unsafe { (ptr::read_volatile(d), ptr::read_volatile(d.add(1))) };
            let len = (w0 & 0x3f_ffff) as usize;
            if len == 0 || len > BUF || w1 >> 28 != 0 {
                self.stats.rx_bad += 1;
                if self.logged < RX_LOG {
                    self.logged += 1;
                    log::warn!("cpswd: bad RX descriptor {idx}: info {w0:#x} {w1:#x}");
                }
            } else if self.rx_queue.len() >= RX_QUEUE_MAX {
                self.stats.rx_dropped += 1;
            } else {
                let mut frame = vec![0u8; len];
                unsafe { ptr::copy_nonoverlapping((self.dma.as_ptr() as *const u8).add(OFF_RX_BUF + idx * BUF), frame.as_mut_ptr(), len) };
                if self.logged < RX_LOG {
                    self.logged += 1;
                    log::info!(
                        "cpswd: rx {len} bytes dst {:02x?} src {:02x?} type {:02x}{:02x}",
                        &frame[0..6],
                        &frame[6..12],
                        frame[12],
                        frame[13]
                    );
                }
                self.stats.rx_frames += 1;
                self.stats.rx_bytes += len as u64;
                self.rx_queue.push_back(frame);
            }
            self.prep_rx(idx);
            let p = self.rx_desc_phys(idx);
            self.rx_fdq.push(p, &mut ops);
        }
        flush(&self.regs, &mut ops);
        (rx_n + tx_n) as usize
    }

    pub fn regs(&self) -> &Regs {
        &self.regs
    }

    pub fn plan(&self) -> &Plan {
        &self.plan
    }

    pub fn update_link(&mut self) -> bool {
        let mii = Mii { regs: &self.regs, phy: self.phy, pin: Default::default() };
        let now = match mii.link() {
            Ok(l) => l,
            Err(e) => {
                log::warn!("cpswd: link read failed: {e}");
                return false;
            }
        };
        if now == self.link {
            return false;
        }
        match now {
            Some(l) => {
                let mut c = MACSL_CTL_GMII_EN;
                match l.speed {
                    1000 => c |= MACSL_CTL_GIG,
                    100 => c |= MACSL_CTL_IFCTL_A,
                    _ => c |= MACSL_CTL_EXT_EN,
                }
                if l.full {
                    c |= MACSL_CTL_FULL_DUPLEX;
                }
                self.regs.wr(macsl(1) + MACSL_CTL, c);
                log::info!("cpswd: link up, {} Mb/s {} duplex (MAC control {c:#x})", l.speed, if l.full { "full" } else { "half" });
            }
            None => {
                self.regs.wr(macsl(1) + MACSL_CTL, 0);
                log::info!("cpswd: link down");
            }
        }
        self.link = now;
        true
    }

    pub fn is_up(&self) -> bool {
        self.link.is_some()
    }
}

impl NetworkAdapter for Cpsw {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.link.is_some())
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        let Some(frame) = self.rx_queue.pop_front() else {
            return Ok(None);
        };
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Ok(Some(n))
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if self.link.is_none() {
            self.stats.tx_nolink += 1;
            return Ok(buf.len());
        }
        if buf.len() > MAX_FRAME {
            self.stats.tx_oversize += 1;
            return Ok(buf.len());
        }
        let mut ops = Vec::with_capacity(8);
        if self.tx_free.is_empty() {
            let mut occ = [Op::read(self.tx_cq.rt + RING_OCC)];
            self.regs.batch(&mut occ);
            let n = occ[0].value & RING_OCC_MASK;
            self.reclaim_tx(&mut ops, n.min(TX_N as u32));
        }
        let Some(idx) = self.tx_free.pop() else {
            self.stats.tx_full += 1;
            flush(&self.regs, &mut ops);
            return Ok(buf.len());
        };
        let len = buf.len().max(MIN_FRAME);
        let data = unsafe { (self.dma.as_ptr() as *mut u8).add(OFF_TX_BUF + idx * BUF) };
        let bphys = self.base + (OFF_TX_BUF + idx * BUF) as u64;
        unsafe {
            ptr::copy_nonoverlapping(buf.as_ptr(), data, buf.len());
            ptr::write_bytes(data.add(buf.len()), 0, len - buf.len());
        }
        let d = self.desc_ptr(OFF_TX_DESC + idx * DESC);
        unsafe {
            for w in 0..(DESC / 4) {
                ptr::write_volatile(d.add(w), 0);
            }
            ptr::write_volatile(d, (1 << 30) | (1 << 29) | (4 << 22) | len as u32);
            ptr::write_volatile(d.add(1), (self.plan.tchan << 14) | 0x3fff);
            ptr::write_volatile(d.add(2), (PKT_TYPE_CPSW << 27) | self.plan.rings[1]);
            ptr::write_volatile(d.add(3), 1); // destination tag: port 1
            ptr::write_volatile(d.add(6), bphys as u32);
            ptr::write_volatile(d.add(7), (bphys >> 32) as u32);
            ptr::write_volatile(d.add(8), len as u32);
            ptr::write_volatile(d.add(9), len as u32);
            ptr::write_volatile(d.add(10), bphys as u32);
            ptr::write_volatile(d.add(11), (bphys >> 32) as u32);
        }
        let p = self.tx_desc_phys(idx);
        self.tx_sub.push(p, &mut ops);
        flush(&self.regs, &mut ops);
        self.stats.tx_frames += 1;
        Ok(buf.len())
    }
}
