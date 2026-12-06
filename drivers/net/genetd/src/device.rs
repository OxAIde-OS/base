//! GENET v5 programming: reset, default ring (16) rx/tx, MDIO and the PHY.
//!
//! The sequence follows FreeBSD's if_genet.c (BSD-2-Clause): gen_reset,
//! gen_dma_disable, gen_init_locked (PORT_CTRL, MAC address, rx filter,
//! tx/rx ring 16, gen_enable, gen_enable_offload) and gen_update_link_locked.
//! With `/etc/genetd-trace` present every register write of the setup is
//! logged (`wr <offset> <value>`) for comparison with FreeBSD.

use std::collections::VecDeque;
use std::ptr;
use std::time::{Duration, Instant};

use common::dma::Dma;
use driver_network::NetworkAdapter;
use syscall::Result;

use crate::regs::*;

/// Bytes per rx/tx buffer (FreeBSD's MCLBYTES).
const BUF_SIZE: usize = 2048;
/// Rx buffers start with 2 bytes of padding (RBUF_ALIGN_2B), as in FreeBSD.
const RX_PAD: usize = 2;
const MAX_FRAME: u32 = 1536;
/// Frames held for netstack before new ones are dropped.
const RX_QUEUE_MAX: usize = 1024;
const MIN_FRAME: usize = 60;
const Q: usize = DMA_DEFAULT_QUEUE;
const COUNT: u32 = DMA_DESC_COUNT as u32;
/// Frames that may stay in the DMA buffers waiting for netstack to read them (the rest is copied out so
/// the hardware keeps free buffers when netstack is slow).
const RX_HOLD_MAX: usize = (DMA_DESC_COUNT as usize) / 2;

/// A received frame: still in its DMA buffer (read in place into the batch), or copied out.
enum RxItem {
    Dma { idx: usize, len: usize },
    Copy(Vec<u8>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhyMode {
    Rgmii,
    RgmiiId,
    RgmiiRxId,
    RgmiiTxId,
}

impl PhyMode {
    pub fn from_dt(s: &str) -> Option<Self> {
        Some(match s {
            "rgmii" => Self::Rgmii,
            "rgmii-id" => Self::RgmiiId,
            "rgmii-rxid" => Self::RgmiiRxId,
            "rgmii-txid" => Self::RgmiiTxId,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    pub speed: u32,
    pub full: bool,
}

#[derive(Default)]
pub struct Stats {
    pub rx_frames: u64,
    pub rx_bytes: u64,
    pub rx_errors: u64,
    pub rx_queue_drops: u64,
    /// Times the rx ring was found completely full (hardware had stalled).
    pub rx_ring_full: u64,
    pub tx_frames: u64,
    pub tx_nolink: u64,
    pub tx_ring_full: u64,
    pub tx_oversize: u64,
    pub irqs: u64,
    pub unexpected_irq_bits: u64,
    pub irq_recovered: u64,
}

#[inline(always)]
fn dma_wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshst", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Before an MMIO write that starts DMA.
#[inline(always)]
fn wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dsb st", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// After the device says data is there, before reading it.
#[inline(always)]
fn dma_rmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Busy-wait: timed sleeps are unreliable on an idle Redox system.
fn udelay(us: u64) {
    let start = Instant::now();
    while start.elapsed() < Duration::from_micros(us) {
        std::hint::spin_loop();
    }
}

pub fn flag_file(name: &str) -> bool {
    std::path::Path::new(name).exists()
}

pub struct Genet {
    base: usize,
    trace: bool,
    pub mac: [u8; 6],
    phy: u32,
    mode: PhyMode,
    rx_dma: Dma<[u8]>,
    tx_dma: Dma<[u8]>,
    /// Next rx descriptor to examine.
    rx_cons: u32,
    /// Next rx descriptor to hand back to the hardware (trails rx_cons while frames are still read in place).
    rx_ret: u32,
    /// Per descriptor: its buffer is no longer needed (copied out, dropped or consumed).
    rx_done: Vec<bool>,
    /// Frames in rx_queue that still point into the DMA buffers.
    rx_held: usize,
    tx_prod: u32,
    tx_cons: u32,
    rx_queue: VecDeque<RxItem>,
    link: Option<Link>,
    pub stats: Stats,
}

impl Genet {
    /// # Safety
    /// `base` is the mapped GENET register block, owned by this driver.
    pub unsafe fn new(base: usize, mac: [u8; 6], phy: u32, mode: PhyMode) -> std::result::Result<Self, String> {
        let alloc = |what: &str| -> std::result::Result<Dma<[u8]>, String> {
            let dma = Dma::<[u8]>::zeroed_slice(DMA_DESC_COUNT * BUF_SIZE)
                .map_err(|e| format!("{what} dma buffers: {e}"))?;
            Ok(unsafe { dma.assume_init() })
        };
        let rx_dma = alloc("rx")?;
        let tx_dma = alloc("tx")?;
        let mut dev = Self {
            base,
            trace: flag_file("/etc/genetd-trace"),
            mac,
            phy,
            mode,
            rx_dma,
            tx_dma,
            rx_cons: 0,
            rx_ret: 0,
            rx_done: vec![false; COUNT as usize],
            rx_held: 0,
            tx_prod: 0,
            tx_cons: 0,
            rx_queue: VecDeque::new(),
            link: None,
            stats: Stats::default(),
        };
        dev.init()?;
        dev.trace = false;
        Ok(dev)
    }

    fn rd(&self, off: usize) -> u32 {
        unsafe { ptr::read_volatile((self.base + off) as *const u32) }
    }

    fn wr(&self, off: usize, val: u32) {
        if self.trace && off != MDIO_CMD {
            log::info!("genetd: wr {off:#06x} {val:#010x}");
        }
        unsafe { ptr::write_volatile((self.base + off) as *mut u32, val) }
    }

    // ---- bring-up (FreeBSD gen_attach / gen_init_locked order) ----

    fn init(&mut self) -> std::result::Result<(), String> {
        let rev = self.rd(SYS_REV_CTRL);
        let major = (rev & REV_MAJOR) >> REV_MAJOR_SHIFT;
        let minor = (rev & REV_MINOR) >> REV_MINOR_SHIFT;
        log::info!("genetd: GENET version {major}.{minor} phy {:#06x}", rev & REV_PHY);
        if major != REV_MAJOR_V5 {
            return Err(format!("GENET major version {major} is not supported (expected {REV_MAJOR_V5})"));
        }

        self.reset();
        self.dma_disable();

        // Nothing may fire while the rings are set up.
        self.wr(INTRL2_CPU_SET_MASK, 0xffff_ffff);
        self.wr(INTRL2_CPU_CLEAR, 0xffff_ffff);

        // RGMII to an external PHY.
        self.wr(SYS_PORT_CTRL, SYS_PORT_MODE_EXT_GPHY);

        self.set_enaddr();
        self.setup_rxfilter();
        self.init_txring();
        self.init_rxring();
        self.enable();
        self.enable_offload();
        self.phy_init();
        Ok(())
    }

    fn reset(&self) {
        let mut val = self.rd(SYS_RBUF_FLUSH_CTRL);
        val |= SYS_RBUF_FLUSH_RESET;
        self.wr(SYS_RBUF_FLUSH_CTRL, val);
        udelay(10);

        val &= !SYS_RBUF_FLUSH_RESET;
        self.wr(SYS_RBUF_FLUSH_CTRL, val);
        udelay(10);

        self.wr(SYS_RBUF_FLUSH_CTRL, 0);
        udelay(10);

        self.wr(UMAC_CMD, 0);
        self.wr(UMAC_CMD, UMAC_CMD_LCL_LOOP_EN | UMAC_CMD_SW_RESET);
        udelay(10);
        self.wr(UMAC_CMD, 0);

        self.wr(UMAC_MIB_CTRL, UMAC_MIB_RESET_RUNT | UMAC_MIB_RESET_RX | UMAC_MIB_RESET_TX);
        self.wr(UMAC_MIB_CTRL, 0);
    }

    fn dma_disable(&self) {
        let mut val = self.rd(TX_DMA_CTRL);
        val &= !DMA_CTRL_EN;
        val &= !dma_ctrl_rbuf_en(Q);
        self.wr(TX_DMA_CTRL, val);

        let mut val = self.rd(RX_DMA_CTRL);
        val &= !DMA_CTRL_EN;
        val &= !dma_ctrl_rbuf_en(Q);
        self.wr(RX_DMA_CTRL, val);
    }

    fn set_enaddr(&self) {
        let m = &self.mac;
        self.wr(
            UMAC_MAC0,
            m[3] as u32 | ((m[2] as u32) << 8) | ((m[1] as u32) << 16) | ((m[0] as u32) << 24),
        );
        self.wr(UMAC_MAC1, m[5] as u32 | ((m[4] as u32) << 8));
    }

    /// FreeBSD's "all multicast" path: promiscuous bit set, MDF filters off.
    /// Everything is accepted; netstack's own address check does the rest.
    fn setup_rxfilter(&self) {
        let cmd = self.rd(UMAC_CMD) | UMAC_CMD_PROMISC;
        self.wr(UMAC_CMD, cmd);
        self.wr(UMAC_MDF_CTRL, 0);
    }

    fn init_txring(&mut self) {
        self.tx_prod = 0;
        self.tx_cons = 0;
        self.wr(TX_SCB_BURST_SIZE, 0x08);

        self.wr(tx_dma_read_ptr_lo(Q), 0);
        self.wr(tx_dma_read_ptr_hi(Q), 0);
        self.wr(tx_dma_cons_index(Q), 0);
        self.wr(tx_dma_prod_index(Q), 0);
        self.wr(
            tx_dma_ring_buf_size(Q),
            (COUNT << RING_BUF_SIZE_DESC_SHIFT) | (BUF_SIZE as u32 & RING_BUF_SIZE_BUF_LEN_MASK),
        );
        self.wr(tx_dma_start_addr_lo(Q), 0);
        self.wr(tx_dma_start_addr_hi(Q), 0);
        self.wr(tx_dma_end_addr_lo(Q), (DMA_DESC_COUNT * DMA_DESC_SIZE / 4 - 1) as u32);
        self.wr(tx_dma_end_addr_hi(Q), 0);
        self.wr(tx_dma_mbuf_done_thres(Q), 1);
        self.wr(tx_dma_flow_period(Q), 0);
        self.wr(tx_dma_write_ptr_lo(Q), 0);
        self.wr(tx_dma_write_ptr_hi(Q), 0);

        self.wr(TX_DMA_RING_CFG, bit(Q as u32));

        let mut val = self.rd(TX_DMA_CTRL);
        val |= DMA_CTRL_EN;
        val |= dma_ctrl_rbuf_en(Q);
        self.wr(TX_DMA_CTRL, val);
    }

    fn init_rxring(&mut self) {
        self.rx_cons = 0;
        self.rx_ret = 0;
        self.rx_held = 0;
        self.rx_queue.clear();
        self.rx_done.iter_mut().for_each(|d| *d = false);
        self.wr(RX_SCB_BURST_SIZE, 0x08);

        self.wr(rx_dma_write_ptr_lo(Q), 0);
        self.wr(rx_dma_write_ptr_hi(Q), 0);
        self.wr(rx_dma_prod_index(Q), 0);
        self.wr(rx_dma_cons_index(Q), 0);
        self.wr(
            rx_dma_ring_buf_size(Q),
            (COUNT << RING_BUF_SIZE_DESC_SHIFT) | (BUF_SIZE as u32 & RING_BUF_SIZE_BUF_LEN_MASK),
        );
        self.wr(rx_dma_start_addr_lo(Q), 0);
        self.wr(rx_dma_start_addr_hi(Q), 0);
        self.wr(rx_dma_end_addr_lo(Q), (DMA_DESC_COUNT * DMA_DESC_SIZE / 4 - 1) as u32);
        self.wr(rx_dma_end_addr_hi(Q), 0);
        self.wr(
            rx_dma_xon_xoff_thres(Q),
            (5 << RX_DMA_XON_XOFF_THRES_LO_SHIFT) | ((DMA_DESC_COUNT as u32) >> 4),
        );
        self.wr(rx_dma_read_ptr_lo(Q), 0);
        self.wr(rx_dma_read_ptr_hi(Q), 0);

        self.wr(RX_DMA_RING_CFG, bit(Q as u32));

        // Fill the ring: descriptor i points at buffer i, for good.
        let phys = self.rx_dma.physical() as u64;
        let trace = std::mem::replace(&mut self.trace, false);
        for i in 0..DMA_DESC_COUNT {
            let addr = phys + (i * BUF_SIZE) as u64;
            self.wr(rx_desc_address_lo(i), addr as u32);
            self.wr(rx_desc_address_hi(i), (addr >> 32) as u32);
        }
        self.trace = trace;
        if trace {
            log::info!("genetd: wr rx_desc_address_lo/hi(0..{DMA_DESC_COUNT}) = {phys:#x} + i * {BUF_SIZE}");
        }
        dma_wmb();

        let mut val = self.rd(RX_DMA_CTRL);
        val |= DMA_CTRL_EN;
        val |= dma_ctrl_rbuf_en(Q);
        self.wr(RX_DMA_CTRL, val);
    }

    fn enable(&self) {
        self.wr(UMAC_MAX_FRAME_LEN, MAX_FRAME);

        let val = self.rd(RBUF_CTRL) | RBUF_ALIGN_2B;
        self.wr(RBUF_CTRL, val);

        self.wr(RBUF_TBUF_SIZE_CTRL, 1);

        // Transmitter and receiver.
        let val = self.rd(UMAC_CMD) | UMAC_CMD_TXEN | UMAC_CMD_RXEN;
        self.wr(UMAC_CMD, val);

        // Interrupts: tx and rx DMA done.
        self.wr(INTRL2_CPU_CLEAR_MASK, IRQ_TXDMA_DONE | IRQ_RXDMA_DONE);
    }

    /// No checksum offload, no 64-byte status blocks.
    fn enable_offload(&self) {
        let check = self.rd(RBUF_CHECK_CTRL) & !RBUF_CHECK_CTRL_EN;
        let buf = self.rd(RBUF_CTRL) & !RBUF_64B_EN;
        self.wr(RBUF_CHECK_CTRL, check);
        self.wr(RBUF_CTRL, buf);

        let tbuf = self.rd(TBUF_CTRL) & !RBUF_64B_EN;
        self.wr(TBUF_CTRL, tbuf);
    }

    // ---- MDIO / PHY ----

    fn mdio_read(&self, phy: u32, reg: u16) -> Option<u16> {
        self.wr(MDIO_CMD, MDIO_READ | (phy << MDIO_ADDR_SHIFT) | ((reg as u32) << MDIO_REG_SHIFT));
        let val = self.rd(MDIO_CMD);
        self.wr(MDIO_CMD, val | MDIO_START_BUSY);
        for _ in 0..1000 {
            let val = self.rd(MDIO_CMD);
            if val & MDIO_START_BUSY == 0 {
                if val & MDIO_READ_FAILED != 0 {
                    return None;
                }
                return Some((val & MDIO_VAL_MASK) as u16);
            }
            udelay(10);
        }
        log::warn!("genetd: phy read timeout, phy={phy} reg={reg}");
        None
    }

    fn mdio_write(&self, phy: u32, reg: u16, val: u16) {
        if self.trace {
            log::info!("genetd: mdio wr phy {phy} reg {reg:#04x} = {val:#06x}");
        }
        self.wr(
            MDIO_CMD,
            MDIO_WRITE | (phy << MDIO_ADDR_SHIFT) | ((reg as u32) << MDIO_REG_SHIFT) | val as u32,
        );
        let v = self.rd(MDIO_CMD);
        self.wr(MDIO_CMD, v | MDIO_START_BUSY);
        for _ in 0..1000 {
            if self.rd(MDIO_CMD) & MDIO_START_BUSY == 0 {
                return;
            }
            udelay(10);
        }
        log::warn!("genetd: phy write timeout, phy={phy} reg={reg}");
    }

    fn phy_id(&self, phy: u32) -> Option<u32> {
        let a = self.mdio_read(phy, MII_PHYID1)?;
        let b = self.mdio_read(phy, MII_PHYID2)?;
        if a == 0xffff || (a == 0 && b == 0) {
            return None;
        }
        Some(((a as u32) << 16) | b as u32)
    }

    /// Reset the PHY and start autonegotiation with everything advertised.
    fn phy_init(&mut self) {
        let id = match self.phy_id(self.phy) {
            Some(id) => Some((self.phy, id)),
            None => {
                log::warn!("genetd: no PHY answers at MDIO address {}; scanning", self.phy);
                (0..32).find_map(|a| self.phy_id(a).map(|id| (a, id)))
            }
        };
        let Some((addr, id)) = id else {
            log::error!("genetd: no PHY found on the MDIO bus");
            return;
        };
        self.phy = addr;
        log::info!("genetd: PHY at MDIO address {addr}, id {id:#010x}, mode {:?}", self.mode);

        self.mdio_write(addr, MII_BMCR, BMCR_RESET);
        let mut done = false;
        for _ in 0..50_000 {
            if self.mdio_read(addr, MII_BMCR).is_some_and(|v| v & BMCR_RESET == 0) {
                done = true;
                break;
            }
            udelay(10);
        }
        if !done {
            log::warn!("genetd: PHY reset did not complete");
        }

        // Broadcom PHY RGMII clock delays, as FreeBSD's brgphy
        // (brgphy_bcm54xx_clock_delay) sets them for MIIF_RX_DELAY/TX_DELAY.
        if self.mode != PhyMode::Rgmii {
            self.bcm54xx_clock_delay(addr);
        }

        self.mdio_write(addr, MII_ANAR, ANAR_CSMA | ANAR_10HALF | ANAR_10FULL | ANAR_100HALF | ANAR_100FULL);
        self.mdio_write(addr, MII_CTRL1000, CTRL1000_FULL | CTRL1000_HALF);
        self.mdio_write(addr, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
    }

    fn mode_has_tx_delay(&self) -> bool {
        matches!(self.mode, PhyMode::RgmiiId | PhyMode::RgmiiTxId)
    }

    /// BCM54xx RGMII delays (FreeBSD brgphy_bcm54xx_clock_delay):
    /// aux control 0x18 shadow 7 ("misc") bit 9 = RXC skew (PHY adds the rx
    /// delay), shadow register 0x1c selector 3 ("clock control") bit 9 =
    /// GTXCLK delay (PHY adds the tx delay). "rgmii-rxid": rx on, tx off
    /// (GENET adds the tx delay itself, ID mode).
    fn bcm54xx_clock_delay(&self, addr: u32) {
        const AUXCTL: u16 = 0x18;
        const SHADOW_1C: u16 = 0x1c;
        let rx = matches!(self.mode, PhyMode::RgmiiRxId | PhyMode::RgmiiId);
        let tx = self.mode_has_tx_delay();

        self.mdio_write(addr, AUXCTL, 0x0007 | (0x0007 << 12));
        let Some(misc) = self.mdio_read(addr, AUXCTL) else {
            log::warn!("genetd: PHY aux control read failed; RGMII delays not set");
            return;
        };
        let mut val = misc & 0x7ff8;
        if rx { val |= 0x0200 } else { val &= !0x0200 }
        self.mdio_write(addr, AUXCTL, 0x8000 | 0x0007 | val);

        self.mdio_write(addr, SHADOW_1C, 0x03 << 10);
        let Some(clk) = self.mdio_read(addr, SHADOW_1C) else {
            log::warn!("genetd: PHY shadow 0x1c read failed; tx delay not set");
            return;
        };
        let mut cval = clk & 0x03ff;
        if tx { cval |= 0x0200 } else { cval &= !0x0200 }
        self.mdio_write(addr, SHADOW_1C, 0x8000 | (0x03 << 10) | cval);
        log::info!(
            "genetd: PHY RGMII delays rx {rx} tx {tx} (misc {misc:#06x} -> {:#06x}, clk {clk:#06x} -> {:#06x})",
            0x0007 | val,
            (0x03 << 10) | cval
        );
    }

    /// Link state from the PHY, once autonegotiation is complete.
    pub fn poll_link(&self) -> Option<Link> {
        let phy = self.phy;
        // BMSR's link bit latches low: read twice.
        let _ = self.mdio_read(phy, MII_BMSR)?;
        let bmsr = self.mdio_read(phy, MII_BMSR)?;
        if bmsr & BMSR_LSTATUS == 0 || bmsr & BMSR_ANEGCOMPLETE == 0 {
            return None;
        }
        let ctrl = self.mdio_read(phy, MII_CTRL1000).unwrap_or(0);
        let stat = self.mdio_read(phy, MII_STAT1000).unwrap_or(0);
        if ctrl & CTRL1000_FULL != 0 && stat & STAT1000_LP_FULL != 0 {
            return Some(Link { speed: 1000, full: true });
        }
        if ctrl & CTRL1000_HALF != 0 && stat & STAT1000_LP_HALF != 0 {
            return Some(Link { speed: 1000, full: false });
        }
        let anar = self.mdio_read(phy, MII_ANAR).unwrap_or(0);
        let lpa = self.mdio_read(phy, MII_ANLPAR).unwrap_or(0);
        let common = anar & lpa;
        Some(if common & ANAR_100FULL != 0 {
            Link { speed: 100, full: true }
        } else if common & ANAR_100HALF != 0 {
            Link { speed: 100, full: false }
        } else if common & ANAR_10FULL != 0 {
            Link { speed: 10, full: true }
        } else {
            Link { speed: 10, full: false }
        })
    }

    /// Re-read the PHY and reprogram the MAC when it changed (FreeBSD
    /// gen_update_link_locked). Returns true if the state changed.
    pub fn update_link(&mut self) -> bool {
        let new = self.poll_link();
        if new == self.link {
            return false;
        }
        if let Some(link) = new {
            let mut val = self.rd(EXT_RGMII_OOB_CTRL);
            val &= !EXT_RGMII_OOB_OOB_DISABLE;
            val |= EXT_RGMII_OOB_RGMII_LINK;
            val |= EXT_RGMII_OOB_RGMII_MODE_EN;
            if self.mode == PhyMode::Rgmii {
                val |= EXT_RGMII_OOB_ID_MODE_DISABLE;
            } else {
                val &= !EXT_RGMII_OOB_ID_MODE_DISABLE;
            }
            self.wr(EXT_RGMII_OOB_CTRL, val);

            let speed = match link.speed {
                1000 => UMAC_CMD_SPEED_1000,
                100 => UMAC_CMD_SPEED_100,
                _ => UMAC_CMD_SPEED_10,
            };
            let mut cmd = self.rd(UMAC_CMD);
            cmd &= !(UMAC_CMD_SPEED | UMAC_CMD_HD_EN);
            cmd |= speed;
            if !link.full {
                cmd |= UMAC_CMD_HD_EN;
            }
            self.wr(UMAC_CMD, cmd);
            log::info!(
                "genetd: link up {} Mb/s {}",
                link.speed,
                if link.full { "full duplex" } else { "half duplex" }
            );
        } else {
            log::info!("genetd: link down");
        }
        self.link = new;
        true
    }

    // ---- interrupts, rx, tx ----

    pub fn irq_status(&mut self) -> u32 {
        let val = self.rd(INTRL2_CPU_STAT) & !self.rd(INTRL2_CPU_STAT_MASK);
        if val != 0 {
            self.wr(INTRL2_CPU_CLEAR, val);
        }
        val
    }

    /// Handle everything pending: called after an interrupt and from the
    /// slow tick. Returns true if frames are waiting for netstack.
    pub fn service(&mut self) -> bool {
        self.rx_return();
        self.rx_drain();
        self.tx_reclaim();
        !self.rx_queue.is_empty()
    }

    fn rx_drain(&mut self) {
        let _p = driver_network::prof::span(driver_network::prof::S::DrvRxDrain);
        let prod = self.rd(rx_dma_prod_index(Q)) & DMA_PROD_CONS_MASK;
        let total = prod.wrapping_sub(self.rx_cons) & DMA_PROD_CONS_MASK;
        if total == 0 {
            return;
        }
        if total >= COUNT {
            self.stats.rx_ring_full += 1;
        }
        for _ in 0..total.min(COUNT) {
            let idx = (self.rx_cons & (COUNT - 1)) as usize;
            let status = self.rd(rx_desc_status(idx));
            dma_rmb();
            let len = ((status & RX_DESC_STATUS_BUFLEN_MASK) >> RX_DESC_STATUS_BUFLEN_SHIFT) as usize;
            let want = RX_DESC_STATUS_SOP | RX_DESC_STATUS_EOP;
            if status & (want | RX_DESC_STATUS_RX_ERROR) != want || len <= RX_PAD || len > BUF_SIZE {
                self.stats.rx_errors += 1;
                self.rx_done[idx] = true;
            } else if self.rx_queue.len() >= RX_QUEUE_MAX {
                self.stats.rx_queue_drops += 1;
                self.rx_done[idx] = true;
            } else {
                let src = unsafe { (self.rx_dma.virt() as *const u8).add(idx * BUF_SIZE + RX_PAD) };
                let flen = len - RX_PAD;
                self.stats.rx_frames += 1;
                self.stats.rx_bytes += flen as u64;
                driver_network::lat::frame("d_rx", unsafe { std::slice::from_raw_parts(src, flen) });
                if self.rx_held < RX_HOLD_MAX {
                    // Leave the frame in its DMA buffer: read_packet packs it straight into the batch.
                    self.rx_held += 1;
                    self.rx_queue.push_back(RxItem::Dma { idx, len: flen });
                } else {
                    let frame = unsafe { std::slice::from_raw_parts(src, flen) }.to_vec();
                    self.rx_done[idx] = true;
                    self.rx_queue.push_back(RxItem::Copy(frame));
                }
            }
            self.rx_cons = (self.rx_cons + 1) & DMA_PROD_CONS_MASK;
        }
        self.rx_return();
    }

    /// Hand every finished rx buffer, in ring order, back to the hardware.
    fn rx_return(&mut self) {
        let before = self.rx_ret;
        while self.rx_ret != self.rx_cons {
            let i = (self.rx_ret & (COUNT - 1)) as usize;
            if !self.rx_done[i] {
                break;
            }
            self.rx_done[i] = false;
            self.rx_ret = (self.rx_ret + 1) & DMA_PROD_CONS_MASK;
        }
        if self.rx_ret != before {
            self.wr(rx_dma_cons_index(Q), self.rx_ret);
        }
    }

    fn tx_reclaim(&mut self) {
        let cons = self.rd(tx_dma_cons_index(Q)) & DMA_PROD_CONS_MASK;
        let done = cons.wrapping_sub(self.tx_cons) & DMA_PROD_CONS_MASK;
        self.stats.tx_frames += done as u64;
        self.tx_cons = cons;
    }

    pub fn is_up(&self) -> bool {
        self.link.is_some()
    }

    pub fn link(&self) -> Option<Link> {
        self.link
    }
}

impl NetworkAdapter for Genet {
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
        match self.rx_queue.pop_front() {
            None => Ok(None),
            Some(RxItem::Copy(frame)) => {
                let n = frame.len().min(buf.len());
                buf[..n].copy_from_slice(&frame[..n]);
                Ok(Some(n))
            }
            Some(RxItem::Dma { idx, len }) => {
                let n = len.min(buf.len());
                let src = unsafe { (self.rx_dma.virt() as *const u8).add(idx * BUF_SIZE + RX_PAD) };
                buf[..n].copy_from_slice(unsafe { std::slice::from_raw_parts(src, n) });
                self.rx_held -= 1;
                self.rx_done[idx] = true;
                Ok(Some(n))
            }
        }
    }

    fn read_done(&mut self) {
        self.rx_return();
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if self.link.is_none() {
            self.stats.tx_nolink += 1;
            return Ok(buf.len());
        }
        if buf.len() > BUF_SIZE {
            self.stats.tx_oversize += 1;
            return Ok(buf.len());
        }
        self.tx_reclaim();
        if self.tx_prod.wrapping_sub(self.tx_cons) & DMA_PROD_CONS_MASK >= COUNT {
            self.stats.tx_ring_full += 1;
            return Ok(buf.len());
        }

        let idx = (self.tx_prod & (COUNT - 1)) as usize;
        let len = buf.len().max(MIN_FRAME);
        unsafe {
            let dst = (self.tx_dma.virt() as *mut u8).add(idx * BUF_SIZE);
            ptr::copy_nonoverlapping(buf.as_ptr(), dst, buf.len());
            // Short frames: zero the padding, the buffer is reused.
            ptr::write_bytes(dst.add(buf.len()), 0, len - buf.len());
        }
        dma_wmb();

        let addr = (self.tx_dma.physical() + idx * BUF_SIZE) as u64;
        self.wr(tx_desc_address_lo(idx), addr as u32);
        self.wr(tx_desc_address_hi(idx), (addr >> 32) as u32);
        self.wr(
            tx_desc_status(idx),
            TX_DESC_STATUS_QTAG_MASK
                | TX_DESC_STATUS_SOP
                | TX_DESC_STATUS_EOP
                | TX_DESC_STATUS_CRC
                | ((len as u32) << TX_DESC_STATUS_BUFLEN_SHIFT),
        );

        self.tx_prod = (self.tx_prod + 1) & DMA_PROD_CONS_MASK;
        wmb();
        self.wr(tx_dma_prod_index(Q), self.tx_prod);
        Ok(buf.len())
    }
}
