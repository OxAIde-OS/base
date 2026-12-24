// ---- Derived in part from FreeBSD sys/dev/eqos/if_eqos.c (https://github.com/freebsd/freebsd-src), BSD-2-Clause
//
// SPDX-License-Identifier: BSD-2-Clause
//
// Copyright (c) 2022 Soren Schmidt <sos@deepcore.dk>
// Copyright (c) 2022 Jared McNeill <jmcneill@invisible.ca>
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
// IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
// OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
// IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
// AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
// OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
// SUCH DAMAGE.
//
// $Id: eqos.c 1059 2022-12-08 19:32:32Z sos $
//
// ---- Derived in part from edk2-nvidia EqosDeviceDxe/nvethernetrm osi/core/eqos_core.c and eqos_core.h, MIT
//
// SPDX-FileCopyrightText: Copyright (c) 2018-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
// DEALINGS IN THE SOFTWARE.
//
// ---- Derived in part from edk2-nvidia (Drivers/EqosDeviceDxe, Drivers/BpmpIpc*), BSD-2-Clause-Patent; licence text of the edk2-nvidia LICENSE file
//
// Copyright (c) 2018-2023 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// Subject to the terms and conditions of this license, each copyright holder
// and contributor hereby grants to those receiving rights under this license
// a perpetual, worldwide, non-exclusive, no-charge, royalty-free, irrevocable
// (except for failure to satisfy the conditions of this license) patent
// license to make, have made, use, offer to sell, sell, import, and otherwise
// transfer this software, where such license applies only to those patent
// claims, already acquired or hereafter acquired, licensable by such copyright
// holder or contributor that are necessarily infringed by:
//
// (a) their Contribution(s) (the licensed copyrights of copyright holders and
//     non-copyrightable additions of contributors, in source or binary form)
//     alone; or
//
// (b) combination of their Contribution(s) with the work of authorship to
//     which such Contribution(s) was added by such copyright holder or
//     contributor, if, at the time the Contribution is added, such addition
//     causes such combination to be necessarily infringed. The patent license
//     shall not apply to any other combinations which include the
//     Contribution.
//
// Except as expressly stated above, no rights or licenses from any copyright
// holder or contributor is granted under this license, whether expressly, by
// implication, estoppel or otherwise.
//
// DISCLAIMER
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//

//! Synopsys DesignWare EQOS (Tegra194) bring-up, rings and PHY.
//!
//! The register sequence follows FreeBSD's if_eqos.c (BSD-2-Clause, Soren
//! Schmidt and Jared McNeill): eqos_reset, eqos_axi_configure, eqos_init,
//! the descriptor formats and the tail-pointer handling. The Tegra wrapper
//! (pad calibration, TX clock per speed) follows edk2-nvidia's EqosDeviceDxe
//! and nvethernetrm (BSD-2-Clause-Patent / MIT). The MDIO and link
//! resolution code mirrors genetd.

use std::collections::VecDeque;
use std::ptr;
use std::time::{Duration, Instant};

use common::dma::Dma;
use driver_network::NetworkAdapter;
use syscall::Result;

use crate::bpmp;
use crate::regs::*;

pub const COUNT: usize = 64;
const BUF_SIZE: usize = 2048;
const DESC_SIZE: usize = 16;
const TX_RING_OFF: usize = 0;
const RX_RING_OFF: usize = 2048;
const RX_QUEUE_MAX: usize = 1024;
const MIN_FRAME: usize = 60;
const ETHER_CRC_LEN: usize = 4;
const FALLBACK_MAC: [u8; 6] = [0x02, 0x52, 0x44, 0x58, 0x45, 0x51];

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
    pub tx_frames: u64,
    pub tx_errors: u64,
    pub tx_nolink: u64,
    pub tx_ring_full: u64,
    pub tx_oversize: u64,
    pub irqs: u64,
    pub irq_recovered: u64,
    pub irq_empty: u64,
}

#[inline(always)]
fn dma_wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshst", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

#[inline(always)]
fn wmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dsb st", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

#[inline(always)]
fn dma_rmb() {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("dmb oshld", options(nostack, preserves_flags));
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Busy-wait: timed sleeps are unreliable on an idle Redox system.
pub fn udelay(us: u64) {
    let start = Instant::now();
    while start.elapsed() < Duration::from_micros(us) {
        std::hint::spin_loop();
    }
}

pub struct Config {
    pub phy_addr: u32,
    /// Rate of the CSR (slave_bus) clock, for the MDIO divider and the 1 us tick.
    pub csr_clock: u64,
    /// BPMP id of the `tx` clock, retuned at link-up (125/25/2.5 MHz).
    pub tx_clk: Option<u32>,
    pub txpbl: u32,
    pub rxpbl: u32,
}

pub struct Eqos {
    base: usize,
    cfg: Config,
    csr_range: u32,
    pub mac: [u8; 6],
    desc: Dma<[u8]>,
    rx_buf: Dma<[u8]>,
    tx_buf: Dma<[u8]>,
    rx_head: usize,
    tx_head: usize,
    tx_tail: usize,
    rx_queue: VecDeque<Vec<u8>>,
    link: Option<Link>,
    pub stats: Stats,
}

impl Eqos {
    /// # Safety
    /// `base` is the mapped EQOS register block (with clocks running and the
    /// block out of reset), owned by this driver.
    pub unsafe fn new(base: usize, cfg: Config) -> std::result::Result<Self, String> {
        let alloc = |what: &str, len: usize| -> std::result::Result<Dma<[u8]>, String> {
            let dma = Dma::<[u8]>::zeroed_slice(len).map_err(|e| format!("{what} dma: {e}"))?;
            Ok(unsafe { dma.assume_init() })
        };
        let desc = alloc("descriptor", 4096)?;
        let rx_buf = alloc("rx buffer", COUNT * BUF_SIZE)?;
        let tx_buf = alloc("tx buffer", COUNT * BUF_SIZE)?;
        let csr_range = csr_clock_range(cfg.csr_clock);
        let mut dev = Self {
            base,
            cfg,
            csr_range,
            mac: FALLBACK_MAC,
            desc,
            rx_buf,
            tx_buf,
            rx_head: 0,
            tx_head: 0,
            tx_tail: 0,
            rx_queue: VecDeque::new(),
            link: None,
            stats: Stats::default(),
        };
        dev.init()?;
        Ok(dev)
    }

    fn rd(&self, off: usize) -> u32 {
        unsafe { ptr::read_volatile((self.base + off) as *const u32) }
    }

    fn wr(&self, off: usize, val: u32) {
        unsafe { ptr::write_volatile((self.base + off) as *mut u32, val) }
    }

    fn init(&mut self) -> std::result::Result<(), String> {
        let ver = self.rd(MAC_VERSION);
        let snps = ver & 0xff;
        log::info!(
            "eqosd: DesignWare EQOS version {:#04x} (user {:#04x}), hw features {:08x} {:08x} {:08x} {:08x}",
            snps,
            (ver >> 8) & 0xff,
            self.rd(MAC_HW_FEATURE0),
            self.rd(MAC_HW_FEATURE0 + 4),
            self.rd(MAC_HW_FEATURE0 + 8),
            self.rd(MAC_HW_FEATURE0 + 12)
        );
        if !(0x40..=0x52).contains(&snps) {
            return Err(format!("unexpected MAC version {ver:#x}: register access not working?"));
        }
        self.mac = self.mac_from_registers();
        log::info!(
            "eqosd: MAC {}",
            self.mac.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":")
        );

        // Software reset of the DMA/MAC core (needs the RX clock; the PHY
        // supplies it, so this can time out without a link on some boards).
        self.wr(DMA_MODE, DMA_MODE_SWR);
        let mut ok = false;
        for _ in 0..5000 {
            udelay(1000);
            if self.rd(DMA_MODE) & DMA_MODE_SWR == 0 {
                ok = true;
                break;
            }
        }
        if !ok {
            return Err("DMA software reset timed out".into());
        }

        self.pad_calibrate();

        // AXI: outstanding request limits, burst lengths (eqos_axi_configure).
        let mut val = self.rd(DMA_SYSBUS_MODE);
        val &= !(0x3 << 24);
        val |= 0x3 << 24;
        val &= !(0x7 << 16);
        val |= 0x7 << 16;
        val |= (1 << 3) | (1 << 2) | (1 << 1); // BLEN16 | BLEN8 | BLEN4
        val |= 1 << 14; // MB
        self.wr(DMA_SYSBUS_MODE, val);

        self.init_rings();
        self.setup_rxfilter();
        self.wr(MAC_1US_TIC_COUNTER, (self.cfg.csr_clock / 1_000_000).saturating_sub(1) as u32);

        // DMA channel 0: descriptor skip length 0, PBLx8; start TX and RX.
        let mut val = self.rd(DMA_CHAN0_CONTROL);
        val &= !(0x7 << 18);
        val |= DMA_CHAN0_CONTROL_PBLX8;
        self.wr(DMA_CHAN0_CONTROL, val);
        let mut val = self.rd(DMA_CHAN0_TX_CONTROL);
        val |= self.cfg.txpbl << 16;
        val |= DMA_CHAN0_TX_CONTROL_OSP | DMA_CHAN0_TX_CONTROL_START;
        self.wr(DMA_CHAN0_TX_CONTROL, val);
        let mut val = self.rd(DMA_CHAN0_RX_CONTROL);
        val |= self.cfg.rxpbl << 16;
        val &= !(0x3fff << DMA_CHAN0_RX_CONTROL_RBSZ_SHIFT);
        val |= (BUF_SIZE as u32) << DMA_CHAN0_RX_CONTROL_RBSZ_SHIFT;
        val |= DMA_CHAN0_RX_CONTROL_START;
        self.wr(DMA_CHAN0_RX_CONTROL, val);

        self.wr(MMC_CONTROL, MMC_CONTROL_CNTFREEZ | MMC_CONTROL_CNTPRST | MMC_CONTROL_CNTPRSTLVL);

        // Store-and-forward queues.
        // Queue sizes as nvethernetrm eqos_configure_mtl_queue sets them for
        // this MAC (9 KiB each, in units of 256 bytes minus one); the reset
        // value is too small to store-and-forward a full frame.
        let q = (9 * 1024 / 256) - 1;
        self.wr(MTL_TXQ0_OPERATION_MODE, MTL_TXQ0_TSF | MTL_TXQ0_TXQEN_EN | q << 16);
        self.wr(MTL_RXQ0_OPERATION_MODE, MTL_RXQ0_RSF | MTL_RXQ0_FEP | MTL_RXQ0_FUP | q << 20);
        // RX queue 0 in DCB mode.
        self.wr(RXQ_CTRL0, (0x3 << 16) | 0x2);

        // Transmitter and receiver on.
        let mut val = self.rd(MAC_CONFIGURATION);
        val |= MAC_CONFIGURATION_BE
            | MAC_CONFIGURATION_JD
            | MAC_CONFIGURATION_JE
            | MAC_CONFIGURATION_DCRS
            | MAC_CONFIGURATION_TE
            | MAC_CONFIGURATION_RE;
        self.wr(MAC_CONFIGURATION, val);

        self.wr(DMA_CHAN0_INTR_ENABLE, INTR_NIE | INTR_AIE | INTR_FBE | INTR_RIE | INTR_TIE);

        self.phy_init();
        Ok(())
    }

    fn mac_from_registers(&self) -> [u8; 6] {
        let lo = self.rd(MAC_ADDRESS0_LOW);
        let hi = self.rd(MAC_ADDRESS0_HIGH) & 0xffff;
        let mac = [lo as u8, (lo >> 8) as u8, (lo >> 16) as u8, (lo >> 24) as u8, hi as u8, (hi >> 8) as u8];
        let all_ff = mac.iter().all(|&b| b == 0xff);
        let zero = mac.iter().all(|&b| b == 0);
        if all_ff || zero || mac[0] & 1 != 0 {
            log::warn!("eqosd: no usable MAC address in the controller; using the fallback");
            FALLBACK_MAC
        } else {
            mac
        }
    }

    /// PAD auto calibration (nvethernetrm eqos_pad_calibrate, offsets 0). The
    /// RX pad pins are not gated here: the MAC is still stopped.
    fn pad_calibrate(&self) {
        let mut v = self.rd(WRAP_PAD_CRTL);
        v |= PAD_CRTL_E_INPUT_OR_E_PWRD;
        self.wr(WRAP_PAD_CRTL, v);
        udelay(1);
        let mut v = self.rd(WRAP_PAD_AUTO_CAL_CFG);
        v &= !0x1f1f; // PU and PD offsets
        v |= PAD_AUTO_CAL_CFG_START | PAD_AUTO_CAL_CFG_ENABLE;
        self.wr(WRAP_PAD_AUTO_CAL_CFG, v);
        let mut done = false;
        for _ in 0..1000 {
            udelay(10);
            if self.rd(WRAP_PAD_AUTO_CAL_STAT) & PAD_AUTO_CAL_STAT_ACTIVE == 0 {
                done = true;
                break;
            }
        }
        let mut v = self.rd(WRAP_PAD_CRTL);
        v &= !PAD_CRTL_E_INPUT_OR_E_PWRD;
        self.wr(WRAP_PAD_CRTL, v);
        log::info!(
            "eqosd: pad calibration {} (stat {:#x}, cfg {:#x})",
            if done { "done" } else { "did not finish" },
            self.rd(WRAP_PAD_AUTO_CAL_STAT),
            self.rd(WRAP_PAD_AUTO_CAL_CFG)
        );
    }

    fn desc_word(&self, ring: usize, idx: usize, word: usize) -> *mut u32 {
        unsafe { (self.desc.virt() as *mut u8).add(ring + idx * DESC_SIZE + word * 4) as *mut u32 }
    }

    fn desc_write(&self, ring: usize, idx: usize, w: [u32; 4]) {
        for (i, v) in w.iter().enumerate().take(3) {
            unsafe { ptr::write_volatile(self.desc_word(ring, idx, i), v.to_le()) };
        }
        // des3 carries OWN: published last.
        dma_wmb();
        unsafe { ptr::write_volatile(self.desc_word(ring, idx, 3), w[3].to_le()) };
    }

    fn des3(&self, ring: usize, idx: usize) -> u32 {
        u32::from_le(unsafe { ptr::read_volatile(self.desc_word(ring, idx, 3)) })
    }

    fn ring_phys(&self, ring: usize) -> u64 {
        (self.desc.physical() + ring) as u64
    }

    fn arm_rx(&self, idx: usize) {
        let addr = (self.rx_buf.physical() + idx * BUF_SIZE) as u64;
        self.desc_write(RX_RING_OFF, idx, [addr as u32, (addr >> 32) as u32, 0, RDES3_OWN | RDES3_IOC | RDES3_BUF1V]);
    }

    fn init_rings(&mut self) {
        let tx = self.ring_phys(TX_RING_OFF);
        let rx = self.ring_phys(RX_RING_OFF);
        for i in 0..COUNT {
            self.desc_write(TX_RING_OFF, i, [0; 4]);
            self.arm_rx(i);
        }
        self.wr(DMA_CHAN0_TX_BASE_ADDR_HI, (tx >> 32) as u32);
        self.wr(DMA_CHAN0_TX_BASE_ADDR, tx as u32);
        self.wr(DMA_CHAN0_TX_RING_LEN, (COUNT - 1) as u32);
        self.wr(DMA_CHAN0_RX_BASE_ADDR_HI, (rx >> 32) as u32);
        self.wr(DMA_CHAN0_RX_BASE_ADDR, rx as u32);
        self.wr(DMA_CHAN0_RX_RING_LEN, (COUNT - 1) as u32);
        wmb();
        self.wr(DMA_CHAN0_RX_END_ADDR, (rx as u32).wrapping_add((COUNT * DESC_SIZE) as u32));
    }

    fn setup_rxfilter(&self) {
        // Unicast to our address, broadcast, all multicast (hash filter
        // all-ones would also work; pass-all-multicast is simpler).
        let m = &self.mac;
        self.wr(MAC_ADDRESS0_HIGH, m[4] as u32 | (m[5] as u32) << 8);
        self.wr(MAC_ADDRESS0_LOW, m[0] as u32 | (m[1] as u32) << 8 | (m[2] as u32) << 16 | (m[3] as u32) << 24);
        self.wr(MAC_HASH_TABLE_REG0, 0xffff_ffff);
        self.wr(MAC_HASH_TABLE_REG1, 0xffff_ffff);
        self.wr(MAC_PACKET_FILTER, MAC_PACKET_FILTER_PM);
    }

    // ---- MDIO / PHY ----

    fn mdio_wait(&self) -> bool {
        for _ in 0..1000 {
            if self.rd(MAC_MDIO_ADDRESS) & MDIO_GB == 0 {
                return true;
            }
            udelay(10);
        }
        false
    }

    pub fn mdio_read(&self, phy: u32, reg: u32) -> Option<u16> {
        if !self.mdio_wait() {
            return None;
        }
        self.wr(
            MAC_MDIO_ADDRESS,
            self.csr_range | phy << MDIO_PA_SHIFT | reg << MDIO_RDA_SHIFT | MDIO_GOC_READ | MDIO_GB,
        );
        udelay(100);
        if !self.mdio_wait() {
            return None;
        }
        Some((self.rd(MAC_MDIO_DATA) & 0xffff) as u16)
    }

    pub fn mdio_write(&self, phy: u32, reg: u32, val: u16) {
        if !self.mdio_wait() {
            return;
        }
        self.wr(MAC_MDIO_DATA, val as u32);
        self.wr(
            MAC_MDIO_ADDRESS,
            self.csr_range | phy << MDIO_PA_SHIFT | reg << MDIO_RDA_SHIFT | MDIO_GOC_WRITE | MDIO_GB,
        );
        udelay(100);
        self.mdio_wait();
    }

    fn phy_id(&self, addr: u32) -> Option<u32> {
        let a = self.mdio_read(addr, MII_PHYSID1)?;
        let b = self.mdio_read(addr, MII_PHYSID2)?;
        if (a == 0xffff && b == 0xffff) || (a == 0 && b == 0) {
            return None;
        }
        Some((a as u32) << 16 | b as u32)
    }

    fn phy_init(&mut self) {
        let start = self.cfg.phy_addr;
        let found = match self.phy_id(start) {
            Some(id) => Some((start, id)),
            None => {
                log::warn!("eqosd: no PHY answers at MDIO address {start}; scanning");
                (0..32).find_map(|a| self.phy_id(a).map(|id| (a, id)))
            }
        };
        let Some((addr, id)) = found else {
            log::error!("eqosd: no PHY found on the MDIO bus");
            return;
        };
        self.cfg.phy_addr = addr;
        log::info!("eqosd: PHY at MDIO address {addr}, id {id:#010x}");

        self.mdio_write(addr, MII_BMCR, BMCR_RESET);
        for _ in 0..50_000 {
            if self.mdio_read(addr, MII_BMCR).is_some_and(|v| v & BMCR_RESET == 0) {
                break;
            }
            udelay(10);
        }
        self.mdio_write(
            addr,
            MII_ANAR,
            ANAR_CSMA | ANAR_10HALF | ANAR_10FULL | ANAR_100HALF | ANAR_100FULL | ANAR_PAUSE,
        );
        self.mdio_write(addr, MII_CTRL1000, CTRL1000_FULL | CTRL1000_HALF);
        self.mdio_write(addr, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
    }

    pub fn poll_link(&self) -> Option<Link> {
        let phy = self.cfg.phy_addr;
        let _ = self.mdio_read(phy, MII_BMSR)?; // latched low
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
        let common = self.mdio_read(phy, MII_ANAR).unwrap_or(0) & self.mdio_read(phy, MII_ANLPAR).unwrap_or(0);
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

    /// Re-read the PHY; true if the link state changed.
    pub fn update_link(&mut self) -> bool {
        let new = self.poll_link();
        if new == self.link {
            return false;
        }
        if let Some(link) = new {
            // The TX clock follows the speed (RGMII: 125/25/2.5 MHz).
            if let Some(id) = self.cfg.tx_clk {
                let hz = match link.speed {
                    1000 => 125_000_000,
                    100 => 25_000_000,
                    _ => 2_500_000,
                };
                if let Err(e) = bpmp::clk_set_rate(id, hz) {
                    log::warn!("eqosd: setting the tx clock to {hz} Hz: {e}");
                }
            }
            let mut cfg = self.rd(MAC_CONFIGURATION);
            cfg &= !(MAC_CONFIGURATION_PS | MAC_CONFIGURATION_FES | MAC_CONFIGURATION_DM);
            match link.speed {
                1000 => {}
                100 => cfg |= MAC_CONFIGURATION_PS | MAC_CONFIGURATION_FES,
                _ => cfg |= MAC_CONFIGURATION_PS,
            }
            if link.full {
                cfg |= MAC_CONFIGURATION_DM;
            }
            self.wr(MAC_CONFIGURATION, cfg);
            log::info!("eqosd: link up {} Mb/s {}", link.speed, if link.full { "full duplex" } else { "half duplex" });
        } else {
            log::info!("eqosd: link down");
        }
        self.link = new;
        true
    }

    pub fn is_up(&self) -> bool {
        self.link.is_some()
    }

    pub fn link(&self) -> Option<Link> {
        self.link
    }

    // ---- interrupts and rings ----

    /// Acknowledge and return the enabled DMA channel 0 status bits.
    pub fn irq_status(&mut self) -> u32 {
        let st = self.rd(DMA_CHAN0_STATUS) & self.rd(DMA_CHAN0_INTR_ENABLE);
        if st != 0 {
            self.wr(DMA_CHAN0_STATUS, st);
        }
        // Queue overflow/underflow flags (write-1-to-clear), as eqos_intr_mtl.
        let mtl = self.rd(MTL_INTERRUPT_STATUS);
        if mtl & 1 != 0 {
            let q = self.rd(MTL_Q0_INTERRUPT_CTRL_STATUS);
            let clear = q & ((1 << 16) | (1 << 0));
            if clear != 0 {
                self.wr(MTL_Q0_INTERRUPT_CTRL_STATUS, clear | (q & ((1 << 24) | (1 << 8))));
            }
        }
        st
    }

    pub fn service(&mut self) -> bool {
        // Polled mode never calls irq_status otherwise: clear latched bits.
        let _ = self.irq_status();
        self.rx_drain();
        self.tx_reclaim();
        !self.rx_queue.is_empty()
    }

    fn rx_drain(&mut self) {
        loop {
            let idx = self.rx_head;
            let des3 = self.des3(RX_RING_OFF, idx);
            if des3 & RDES3_OWN != 0 {
                break;
            }
            dma_rmb();
            let len = (des3 & RDES3_LENGTH_MASK) as usize;
            let good = des3 & (RDES3_RE | RDES3_OE) == 0 && des3 & RDES3_LD != 0;
            if !good || len <= ETHER_CRC_LEN || len > BUF_SIZE {
                self.stats.rx_errors += 1;
            } else if self.rx_queue.len() >= RX_QUEUE_MAX {
                self.stats.rx_queue_drops += 1;
            } else {
                let src = unsafe { (self.rx_buf.virt() as *const u8).add(idx * BUF_SIZE) };
                let frame = unsafe { std::slice::from_raw_parts(src, len - ETHER_CRC_LEN) }.to_vec();
                self.stats.rx_frames += 1;
                self.stats.rx_bytes += frame.len() as u64;
                self.rx_queue.push_back(frame);
            }
            self.arm_rx(idx);
            wmb();
            // As FreeBSD: the tail pointer is the descriptor just given back.
            self.wr(DMA_CHAN0_RX_END_ADDR, (self.ring_phys(RX_RING_OFF) as u32).wrapping_add((idx * DESC_SIZE) as u32));
            self.rx_head = (idx + 1) % COUNT;
        }
    }

    fn tx_reclaim(&mut self) {
        while self.tx_tail != self.tx_head {
            let des3 = self.des3(TX_RING_OFF, self.tx_tail);
            if des3 & TDES3_OWN != 0 {
                break;
            }
            // Bit 15 (ES) and 23 (DE) in the write-back status.
            if des3 & ((1 << 15) | (1 << 23)) != 0 {
                self.stats.tx_errors += 1;
            } else {
                self.stats.tx_frames += 1;
            }
            self.desc_write(TX_RING_OFF, self.tx_tail, [0; 4]);
            self.tx_tail = (self.tx_tail + 1) % COUNT;
        }
    }

    pub fn dump_state(&self) -> String {
        let d = |i| unsafe { u32::from_le(ptr::read_volatile(self.desc_word(TX_RING_OFF, 0, i))) };
        format!(
            "dma status {:#x} dbg {:#x} mac cfg {:#x} tx head {} tail {} rx head {} cur tx {:#x} cur rx {:#x} txctl {:#x} txend {:#x} txbase {:#x} txlen {} mtltx {:#x} mtldbg {:#x} tx0 {:08x} {:08x} {:08x} {:08x}",
            self.rd(DMA_CHAN0_STATUS),
            self.rd(0x100c),
            self.rd(MAC_CONFIGURATION),
            self.tx_head,
            self.tx_tail,
            self.rx_head,
            self.rd(0x1144),
            self.rd(0x114c),
            self.rd(DMA_CHAN0_TX_CONTROL),
            self.rd(DMA_CHAN0_TX_END_ADDR),
            self.rd(DMA_CHAN0_TX_BASE_ADDR),
            self.rd(DMA_CHAN0_TX_RING_LEN),
            self.rd(MTL_TXQ0_OPERATION_MODE),
            self.rd(0x0d08),
            d(0),
            d(1),
            d(2),
            d(3)
        )
    }
}

fn csr_clock_range(hz: u64) -> u32 {
    let cr = if hz < 35_000_000 {
        2
    } else if hz < 60_000_000 {
        3
    } else if hz < 100_000_000 {
        0
    } else if hz < 150_000_000 {
        1
    } else if hz < 250_000_000 {
        4
    } else if hz < 300_000_000 {
        5
    } else if hz < 500_000_000 {
        6
    } else {
        7
    };
    cr << 8
}

impl NetworkAdapter for Eqos {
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
        if buf.len() > BUF_SIZE {
            self.stats.tx_oversize += 1;
            return Ok(buf.len());
        }
        self.tx_reclaim();
        let next = (self.tx_head + 1) % COUNT;
        if next == self.tx_tail {
            self.stats.tx_ring_full += 1;
            return Ok(buf.len());
        }
        let idx = self.tx_head;
        let len = buf.len().max(MIN_FRAME);
        unsafe {
            let dst = (self.tx_buf.virt() as *mut u8).add(idx * BUF_SIZE);
            ptr::copy_nonoverlapping(buf.as_ptr(), dst, buf.len());
            ptr::write_bytes(dst.add(buf.len()), 0, len - buf.len());
        }
        let addr = (self.tx_buf.physical() + idx * BUF_SIZE) as u64;
        self.desc_write(
            TX_RING_OFF,
            idx,
            [addr as u32, (addr >> 32) as u32, TDES2_IOC | len as u32, TDES3_OWN | TDES3_FD | TDES3_LD | len as u32],
        );
        self.tx_head = next;
        wmb();
        self.wr(DMA_CHAN0_TX_END_ADDR, (self.ring_phys(TX_RING_OFF) as u32).wrapping_add((next * DESC_SIZE) as u32));
        Ok(buf.len())
    }
}
