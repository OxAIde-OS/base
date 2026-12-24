//! `DpaaNet` implements `driver_network::NetworkAdapter` over BMan/QMan/FMan.

use std::collections::VecDeque;
use std::time::Instant;

use driver_network::NetworkAdapter;
use syscall::Result;

use crate::ccsr::{CcsrResources, BUF_SIZE, RX_BPID, RX_POOL_COUNT, TX_BPID, TX_POOL_COUNT};
use crate::fman::{FmanController, FmanPortIds};
use crate::portal::{BmanPortal, QmanPortal};
use crate::regs::*;

const RX_FQID: u32 = 1;
const RX_ERR_FQID: u32 = 2;
const TX_FQID: u32 = 3;
const TX_ERR_FQID: u32 = 4;

const TX_OFFSET: u16 = 64;
const RX_QUEUE_MAX: usize = 512;
const MIN_FRAME: usize = 60;

#[derive(Default)]
pub struct Stats {
    pub rx_frames: u64,
    pub rx_bytes: u64,
    pub rx_errors: u64,
    pub rx_drops: u64,
    pub tx_frames: u64,
    pub tx_bytes: u64,
    pub tx_nolink: u64,
    pub tx_no_buf: u64,
    pub tx_eq_full: u64,
    pub irqs: u64,
    pub irq_recovered: u64,
}

/// Stall detector state: rx stops while the drop counter grows (the rx queue is full because nothing reads it, or
/// the hardware stopped delivering). Dumps once per boot.
#[derive(Default)]
struct StallWatch {
    last_rx: u64,
    last_drops: u64,
    last_irqs: u64,
    dumped: bool,
}

pub struct DpaaNet {
    mac: [u8; 6],
    ccsr: CcsrResources,
    bman: BmanPortal,
    qman: QmanPortal,
    fman: FmanController,
    rx_queue: VecDeque<Vec<u8>>,
    free_rx_bufs: VecDeque<Vec<u8>>,
    tx_free_addrs: Vec<u64>,
    pub stats: Stats,
    last_read: Option<Instant>,
    stall: StallWatch,
}

impl DpaaNet {
    pub unsafe fn new(
        bman_phys: usize,
        bportal_ce: usize,
        bportal_ci: usize,
        qman_phys: usize,
        qportal_ce: usize,
        qportal_ci: usize,
        fman_phys: usize,
        ids: FmanPortIds,
        mac: [u8; 6],
    ) -> std::result::Result<Self, String> {
        let ccsr = CcsrResources::init(bman_phys, qman_phys, fman_phys)?;
        let mut bman = BmanPortal::new(bportal_ce, bportal_ci)?;
        let mut qman = QmanPortal::new(qportal_ce, qportal_ci, 0)?;

        // Seed RX and TX BMan buffer pools in batches of 8 via RCR.
        let mut seed_pool = |bpid: u8, phys_base: u64, count: usize| -> std::result::Result<(), String> {
            let mut idx = 0usize;
            while idx < count {
                let batch = (count - idx).min(8);
                let mut addrs = [0u64; 8];
                for i in 0..batch {
                    addrs[i] = phys_base + ((idx + i) * BUF_SIZE) as u64;
                }
                bman.release(bpid, &addrs[..batch])
                    .map_err(|e| format!("BMan seed bpid={bpid} at {idx}: {e}"))?;
                idx += batch;
            }
            Ok(())
        };

        seed_pool(RX_BPID, ccsr.rx_slab.physical() as u64, RX_POOL_COUNT)?;
        seed_pool(TX_BPID, ccsr.tx_slab.physical() as u64, TX_POOL_COUNT)?;

        // Sanity-check BMan TX pool acquire/release roundtrip
        let test_buf = bman.acquire(TX_BPID, 1);
        if test_buf.len() != 1 {
            return Err("BMan acquire sanity check failed on TX pool".into());
        }
        bman.release(TX_BPID, &test_buf)
            .map_err(|e| format!("BMan release sanity check failed: {e}"))?;

        // Initialize QMan Frame Queues
        qman.init_fq(
            RX_FQID,
            qman.channel,
            1,
            QM_FQCTRL_PREFERINCACHE | QM_FQCTRL_HOLDACTIVE,
            RX_FQID,
            None,
        )?;
        qman.init_fq(
            RX_ERR_FQID,
            qman.channel,
            2,
            QM_FQCTRL_PREFERINCACHE,
            RX_ERR_FQID,
            None,
        )?;
        qman.init_fq(
            TX_FQID,
            ids.tx_qman_channel,
            0,
            QM_FQCTRL_PREFERINCACHE,
            0,
            // OVOM=1, A2V=1, A0V=1, B0V=1, EBD=1 (FMan releases to fd.bpid)
            Some(0x1e00_0000_8000_0000),
        )?;
        qman.init_fq(
            TX_ERR_FQID,
            qman.channel,
            4,
            QM_FQCTRL_PREFERINCACHE,
            TX_ERR_FQID,
            None,
        )?;

        let fman = FmanController::init(
            ccsr.fman_ccsr,
            ids,
            mac,
            RX_BPID,
            BUF_SIZE as u16,
            RX_FQID,
            RX_ERR_FQID,
            TX_ERR_FQID,
        )?;

        Ok(Self {
            mac,
            ccsr,
            bman,
            qman,
            fman,
            rx_queue: VecDeque::with_capacity(64),
            free_rx_bufs: VecDeque::with_capacity(64),
            tx_free_addrs: Vec::with_capacity(8),
            stats: Stats::default(),
            last_read: None,
            stall: StallWatch::default(),
        })
    }

    pub unsafe fn enable_irq(&mut self) {
        self.qman.enable_dqri_irq();
    }

    pub unsafe fn clear_irq(&mut self) {
        self.qman.clear_dqri_irq();
    }

    pub fn service(&mut self) {
        let mut rel_rx = [0u64; 8];
        let mut rel_len = 0usize;

        for _ in 0..128 {
            let Some((fqid, stat, fd)) = (unsafe { self.qman.poll_dqrr() }) else {
                break;
            };
            if (stat & QM_DQRR_STAT_FD_VALID) == 0 {
                continue;
            }
            let addr = fd.addr();
            let bpid = fd.bpid();
            let len = fd.length20();
            let off = fd.offset();

            if fqid == RX_FQID && fd.format() == 0 && len > 0 && off + len <= BUF_SIZE {
                if let Some(vaddr) = self.ccsr.rx_buf_vaddr(addr) {
                    if self.rx_queue.len() < RX_QUEUE_MAX {
                        let pkt = unsafe { core::slice::from_raw_parts(vaddr.add(off), len) };
                        let mut buf = self
                            .free_rx_bufs
                            .pop_front()
                            .unwrap_or_else(|| Vec::with_capacity(BUF_SIZE));
                        buf.clear();
                        buf.extend_from_slice(pkt);
                        self.rx_queue.push_back(buf);
                        self.stats.rx_frames += 1;
                        self.stats.rx_bytes += len as u64;
                    } else {
                        self.stats.rx_drops += 1;
                    }
                }
            } else {
                self.stats.rx_errors += 1;
                log::warn!(
                    "dpaad: non-RX/error FD fqid={fqid} status={:#010x} fmt={} len={len} bpid={bpid}",
                    fd.status(),
                    fd.format()
                );
            }

            if bpid == RX_BPID {
                rel_rx[rel_len] = addr;
                rel_len += 1;
                if rel_len == rel_rx.len() {
                    let _ = unsafe { self.bman.release(RX_BPID, &rel_rx) };
                    rel_len = 0;
                }
            } else if bpid == TX_BPID {
                let _ = unsafe { self.bman.release(TX_BPID, &[addr]) };
            }
        }

        if rel_len > 0 {
            let _ = unsafe { self.bman.release(RX_BPID, &rel_rx[..rel_len]) };
        }
    }

    /// Called once per stats interval. When no frame was accepted since the last call but the drop counter grew, logs a
    /// one-shot dump of the queue, portal, pool, frame queue and FMan state (read-only apart from the MC queries).
    pub fn stall_check(&mut self) {
        let s = &self.stats;
        let stalled = s.rx_frames == self.stall.last_rx && s.rx_drops > self.stall.last_drops;
        let (rx, drops, irqs) = (s.rx_frames, s.rx_drops, s.irqs);
        let irqs_delta = irqs - self.stall.last_irqs;
        self.stall.last_rx = rx;
        self.stall.last_drops = drops;
        self.stall.last_irqs = irqs;
        if !stalled || self.stall.dumped {
            return;
        }
        self.stall.dumped = true;
        let idle = self
            .last_read
            .map_or("never".to_string(), |t| format!("{} ms ago", t.elapsed().as_millis()));
        log::error!(
            "dpaad: STALL: rx stuck at {rx} while drops grew to {drops} (irqs +{irqs_delta} in the last interval); rx_queue={}/{} free_rx_bufs={} tx_free={} last read_packet {idle}",
            self.rx_queue.len(),
            RX_QUEUE_MAX,
            self.free_rx_bufs.len(),
            self.tx_free_addrs.len(),
        );
        unsafe {
            log::error!("dpaad: STALL: {}", self.qman.dump());
            log::error!("dpaad: STALL: {}", self.bman.dump());
            let (be, qe) = self.ccsr.err_status();
            log::error!("dpaad: STALL: ccsr err bman={be:#x} qman={qe:#x}");
            for (name, fqid) in [("rx", RX_FQID), ("rx_err", RX_ERR_FQID), ("tx", TX_FQID), ("tx_err", TX_ERR_FQID)] {
                match self.qman.query_fq_np(fqid) {
                    Ok((state, link, bytes, frames)) => log::error!(
                        "dpaad: STALL: fq {name} (fqid {fqid}) state={state:#x} fqd_link={link:#x} frames={frames} bytes={bytes}"
                    ),
                    Err(e) => log::error!("dpaad: STALL: fq {name}: {e}"),
                }
            }
            match self.bman.query_pools_raw() {
                Some(b) => {
                    let hex = |s: &[u8]| s.iter().map(|x| format!("{x:02x}")).collect::<String>();
                    log::error!(
                        "dpaad: STALL: bman query pool availability={} depletion={} (bpid rx={RX_BPID} tx={TX_BPID})",
                        hex(&b[..16]),
                        hex(&b[16..])
                    );
                }
                None => log::error!("dpaad: STALL: bman QUERY timed out"),
            }
            log::error!("dpaad: STALL: {}", self.fman.dump());
        }
    }

    pub fn update_link(&mut self) -> bool {
        unsafe { self.fman.update_link() }
    }

    pub fn is_up(&self) -> bool {
        self.fman.is_up()
    }

    pub fn fman(&self) -> &FmanController {
        &self.fman
    }
}

impl NetworkAdapter for DpaaNet {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.fman.is_up())
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        if self.rx_queue.is_empty() {
            self.service();
        }
        self.rx_queue.front().map_or(0, Vec::len)
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        if self.rx_queue.is_empty() {
            self.service();
        }
        let Some(mut pkt) = self.rx_queue.pop_front() else {
            return Ok(None);
        };
        self.last_read = Some(Instant::now());
        let n = pkt.len().min(buf.len());
        buf[..n].copy_from_slice(&pkt[..n]);
        pkt.clear();
        if self.free_rx_bufs.len() < RX_QUEUE_MAX {
            self.free_rx_bufs.push_back(pkt);
        }
        Ok(Some(n))
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.fman.is_up() {
            self.stats.tx_nolink += 1;
            return Ok(buf.len());
        }
        let tx_len = buf.len().max(MIN_FRAME);
        if TX_OFFSET as usize + tx_len > BUF_SIZE {
            return Ok(0);
        }

        if self.tx_free_addrs.is_empty() {
            let mut batch = [0u64; 8];
            let got = unsafe { self.bman.acquire_into(TX_BPID, 8, &mut batch) };
            for &addr in &batch[..got] {
                self.tx_free_addrs.push(addr);
            }
        }
        let Some(phys) = self.tx_free_addrs.pop() else {
            self.stats.tx_no_buf += 1;
            return Ok(0);
        };

        let Some(vaddr) = self.ccsr.tx_buf_vaddr(phys) else {
            let _ = unsafe { self.bman.release(TX_BPID, &[phys]) };
            return Ok(0);
        };

        unsafe {
            let dst = core::slice::from_raw_parts_mut(vaddr.add(TX_OFFSET as usize), tx_len);
            dst[..buf.len()].copy_from_slice(buf);
            if buf.len() < MIN_FRAME {
                dst[buf.len()..MIN_FRAME].fill(0);
            }
            core::arch::asm!("dsb st", options(nostack, preserves_flags));
        }

        let fd = QmFdHw::contig(0, TX_BPID, phys, TX_OFFSET, tx_len as u32, 0);
        if unsafe { self.qman.enqueue(TX_FQID, &fd) }.is_err() {
            self.stats.tx_eq_full += 1;
            let _ = unsafe { self.bman.release(TX_BPID, &[phys]) };
            return Ok(0);
        }

        self.stats.tx_frames += 1;
        self.stats.tx_bytes += buf.len() as u64;
        Ok(buf.len())
    }
}
