/*
 * Copyright (c) 2010-2016 Broadcom Corporation
 * Copyright (c) 2018 Patrick Wildt <patrick@blueri.se>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

//! Broadcom Silicon Backplane and Core Management.
//! Ported from OpenBSD sys/dev/ic/bwfm.c and if_bwfm_sdio.c.

use std::thread;
use std::time::{Duration, Instant};
use syscall::{Error, Result, EIO, ETIMEDOUT};

use sdhcid::sdhci::Sdhci;

// Function 1 registers
pub const BWFM_SDIO_FUNC1_SBADDRLOW: u32 = 0x1000A;
pub const BWFM_SDIO_FUNC1_SBADDRMID: u32 = 0x1000B;
pub const BWFM_SDIO_FUNC1_SBADDRHIGH: u32 = 0x1000C;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR: u32 = 0x1000E;
#[allow(dead_code)]
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_ALP: u8 = 0x01;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HT: u8 = 0x02;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ: u8 = 0x08;
#[allow(dead_code)]
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL_REQ: u8 = 0x10;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF: u8 = 0x20;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL: u8 = 0x40;
pub const BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL: u8 = 0x80;

pub const BWFM_SDIO_SB_OFT_ADDR_MASK: u32 = 0x07FFF;
pub const BWFM_SDIO_SB_ACCESS_2_4B_FLAG: u32 = 0x08000;
pub const BWFM_SDIO_SB_OFT_ADDR_PAGE: u32 = 0x08000;

// PL-368 DMP (Device Management Peninsula) descriptor definitions
// Ported from OpenBSD sys/dev/ic/bwfmreg.h and FreeBSD sys/dev/bhnd/bcma/bcma_eromreg.h
pub const BWFM_DMP_DESC_MASK: u32 = 0x0000_000F;
#[allow(dead_code)]
pub const BWFM_DMP_DESC_EMPTY: u32 = 0x0000_0000;
#[allow(dead_code)]
pub const BWFM_DMP_DESC_VALID: u32 = 0x0000_0001;
pub const BWFM_DMP_DESC_COMPONENT: u32 = 0x0000_0001;
pub const BWFM_DMP_DESC_MASTER_PORT: u32 = 0x0000_0003;
pub const BWFM_DMP_DESC_ADDRESS: u32 = 0x0000_0005;
pub const BWFM_DMP_DESC_ADDRSIZE_GT32: u32 = 0x0000_0008;
pub const BWFM_DMP_DESC_EOT: u32 = 0x0000_000F;

// Component descriptor CI A & CI B
pub const BWFM_DMP_COMP_DESIGNER: u32 = 0xFFF0_0000;
pub const BWFM_DMP_COMP_DESIGNER_S: u32 = 20;
pub const BWFM_DMP_COMP_PARTNUM: u32 = 0x000F_FF00;
pub const BWFM_DMP_COMP_PARTNUM_S: u32 = 8;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_CLASS: u32 = 0x0000_00F0;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_CLASS_S: u32 = 4;

pub const BWFM_DMP_COMP_REVISION: u32 = 0xFF00_0000;
pub const BWFM_DMP_COMP_REVISION_S: u32 = 24;
pub const BWFM_DMP_COMP_NUM_SWRAP: u32 = 0x00F8_0000;
pub const BWFM_DMP_COMP_NUM_SWRAP_S: u32 = 19;
pub const BWFM_DMP_COMP_NUM_MWRAP: u32 = 0x0007_C000;
pub const BWFM_DMP_COMP_NUM_MWRAP_S: u32 = 14;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_NUM_SPORT: u32 = 0x0000_3E00;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_NUM_SPORT_S: u32 = 9;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_NUM_MPORT: u32 = 0x0000_01F0;
#[allow(dead_code)]
pub const BWFM_DMP_COMP_NUM_MPORT_S: u32 = 4;

// Master port descriptor
pub const BWFM_DMP_MASTER_PORT_NUM: u32 = 0x0000_0F00;
pub const BWFM_DMP_MASTER_PORT_NUM_S: u32 = 8;

// Slave address descriptor
pub const BWFM_DMP_SLAVE_ADDR_BASE: u32 = 0xFFFF_F000;
#[allow(dead_code)]
pub const BWFM_DMP_SLAVE_ADDR_BASE_S: u32 = 12;
#[allow(dead_code)]
pub const BWFM_DMP_SLAVE_PORT_NUM: u32 = 0x0000_0F00;
#[allow(dead_code)]
pub const BWFM_DMP_SLAVE_PORT_NUM_S: u32 = 8;
pub const BWFM_DMP_SLAVE_TYPE: u32 = 0x0000_00C0;
pub const BWFM_DMP_SLAVE_TYPE_S: u32 = 6;
pub const BWFM_DMP_SLAVE_TYPE_SLAVE: u8 = 0;
#[allow(dead_code)]
pub const BWFM_DMP_SLAVE_TYPE_BRIDGE: u8 = 1;
pub const BWFM_DMP_SLAVE_TYPE_SWRAP: u8 = 2;
pub const BWFM_DMP_SLAVE_TYPE_MWRAP: u8 = 3;

pub const BWFM_DMP_SLAVE_SIZE_TYPE: u32 = 0x0000_0030;
pub const BWFM_DMP_SLAVE_SIZE_TYPE_S: u32 = 4;
pub const BWFM_DMP_SLAVE_SIZE_4K: u8 = 0;
pub const BWFM_DMP_SLAVE_SIZE_8K: u8 = 1;
#[allow(dead_code)]
pub const BWFM_DMP_SLAVE_SIZE_16K: u8 = 2;
pub const BWFM_DMP_SLAVE_SIZE_DESC: u8 = 3;

// ChipCommon registers
pub const BWFM_CHIP_BASE: u32 = 0x18000000;
pub const BWFM_CHIP_REG_CHIPID: u32 = 0x00;
pub const BWFM_CHIP_REG_EROMPTR: u32 = 0xFC;

// Agent (core wrapper) registers
pub const BWFM_AGENT_IOCTL: u32 = 0x0408;
pub const  BWFM_AGENT_IOCTL_CLK: u32 = 0x0001;
pub const  BWFM_AGENT_IOCTL_FGC: u32 = 0x0002;
pub const  BWFM_AGENT_IOCTL_ARMCR4_CPUHALT: u32 = 0x0020;
pub const BWFM_AGENT_RESET_CTL: u32 = 0x0800;
pub const  BWFM_AGENT_RESET_CTL_RESET: u32 = 0x0001;

// Core IDs
pub const BWFM_AGENT_CORE_CHIPCOMMON: u16 = 0x800;
pub const BWFM_AGENT_INTERNAL_MEM: u16 = 0x80E;
pub const BWFM_AGENT_CORE_80211: u16 = 0x812;
pub const BWFM_AGENT_CORE_PMU: u16 = 0x827;
pub const BWFM_AGENT_CORE_SDIO_DEV: u16 = 0x829;
#[allow(dead_code)]
pub const BWFM_AGENT_CORE_ARM_CM3: u16 = 0x82A;
pub const BWFM_AGENT_CORE_ARM_CR4: u16 = 0x83E;
pub const BWFM_AGENT_CORE_GCI: u16 = 0x840;
#[allow(dead_code)]
pub const BWFM_AGENT_CORE_ARM_CA7: u16 = 0x847;

/// Map Broadcom Core ID to human-readable core name.
pub fn core_name(part_num: u16) -> &'static str {
    match part_num {
        BWFM_AGENT_CORE_CHIPCOMMON => "ChipCommon",
        BWFM_AGENT_CORE_ARM_CR4 => "ARM CR4",
        BWFM_AGENT_CORE_SDIO_DEV => "SDIO Device",
        BWFM_AGENT_CORE_80211 => "802.11 D11 MAC",
        BWFM_AGENT_CORE_PMU => "PMU",
        BWFM_AGENT_CORE_GCI => "GCI",
        BWFM_AGENT_INTERNAL_MEM => "Internal Memory",
        0x83C => "RAM Core",
        _ => "Unknown Core",
    }
}

// ARM CR4 registers
pub const BWFM_ARMCR4_CAP: u32 = 0x0004;
pub const BWFM_ARMCR4_BANKIDX: u32 = 0x0040;
pub const BWFM_ARMCR4_BANKINFO: u32 = 0x0044;
pub const  BWFM_ARMCR4_BANKINFO_BSZ_MASK: u32 = 0x7f;
pub const  BWFM_ARMCR4_BANKINFO_BLK_1K_MASK: u32 = 0x200;

// 802.11 D11 MAC core registers / IOCTL
pub const BWFM_AGENT_D11_IOCTL_PHYCLOCKEN: u32 = 0x0004;
pub const BWFM_AGENT_D11_IOCTL_PHYRESET: u32 = 0x0008;

// SDPCM Device core registers
pub const BWFM_SDPCMD_INTSTATUS: u32 = 0x0020;
pub const BWFM_SDPCMD_HOSTINTMASK: u32 = 0x0024;
pub const BWFM_SDPCMD_TOSBMAILBOXDATA: u32 = 0x0048;
pub const BWFM_SDPCMD_TOHOSTMAILBOXDATA: u32 = 0x004C;
pub const SDPCMD_INTSTATUS_HMB_SW_MASK: u32 = 0x0000_00F0;
#[allow(dead_code)]
pub const SDPCMD_INTSTATUS_HMB_DATA_AVAIL: u32 = 1 << 4;
#[allow(dead_code)]
pub const SDPCMD_INTSTATUS_HMB_FC_CHANGE: u32 = 1 << 5;
#[allow(dead_code)]
pub const SDPCMD_INTSTATUS_HMB_FRAME_IND: u32 = 1 << 6;
#[allow(dead_code)]
pub const SDPCMD_INTSTATUS_HMB_HOST_INT: u32 = 1 << 7;
pub const SDPCMD_INTSTATUS_CHIPACTIVE: u32 = 1 << 29;

#[derive(Clone, Copy, Debug)]
pub struct CoreInfo {
    pub id: u16,
    #[allow(dead_code)]
    pub rev: u8,
    pub base: u32,
    pub wrapbase: u32,
}

pub struct Backplane {
    current_bar0: u32,
    pub cores: Vec<CoreInfo>,
    pub chip_id: u16,
    pub chip_rev: u8,
    pub rambase: u32,
    pub ramsize: usize,
}

impl Backplane {
    pub fn new() -> Self {
        Self {
            current_bar0: 0xFFFF_FFFF,
            cores: Vec::new(),
            chip_id: 0,
            chip_rev: 0,
            rambase: 0x198000,
            ramsize: 0,
        }
    }

    /// Set Function 1 backplane window pointer (SBADDR registers).
    pub fn set_window(&mut self, sdhci: &mut Sdhci, bar0: u32) -> Result<()> {
        if self.current_bar0 == bar0 {
            return Ok(());
        }
        let w_low = ((bar0 >> 8) & 0x80) as u8;
        let w_mid = ((bar0 >> 16) & 0xff) as u8;
        let w_high = ((bar0 >> 24) & 0xff) as u8;

        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRLOW, w_low)?;
        let r_low = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_SBADDRLOW).unwrap_or(0xFF);

        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRMID, w_mid)?;
        let r_mid = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_SBADDRMID).unwrap_or(0xFF);

        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRHIGH, w_high)?;
        let r_high = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_SBADDRHIGH).unwrap_or(0xFF);

        log::info!(
            "bwfmd: [DIAG] SBADDR set_window({bar0:#010x}): LOW(0x1000A) wrote {w_low:#04x} read {r_low:#04x}, MID(0x1000B) wrote {w_mid:#04x} read {r_mid:#04x}, HIGH(0x1000C) wrote {w_high:#04x} read {r_high:#04x}"
        );
        self.current_bar0 = bar0;
        Ok(())
    }

    /// Read 32-bit register from the backplane via Function 1.
    pub fn read_reg32(&mut self, sdhci: &mut Sdhci, addr: u32) -> Result<u32> {
        let bar0 = addr & !BWFM_SDIO_SB_OFT_ADDR_MASK;
        self.set_window(sdhci, bar0)?;

        let oft = addr & BWFM_SDIO_SB_OFT_ADDR_MASK;
        let sdaddr = oft | BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
        let mut buf = [0u8; 4];
        match sdhci.cmd53_read(1, sdaddr, true, &mut buf) {
            Ok(()) => Ok(u32::from_le_bytes(buf)),
            Err(e) => {
                log::warn!("bwfmd: CMD53 byte read @{sdaddr:#x} failed ({e}); checking window bounds for fallback...");
                let window_rem = (BWFM_SDIO_SB_OFT_ADDR_PAGE - oft) as usize;
                // Only attempt 64-byte block read if it does not cross the 32 KiB window boundary
                if window_rem >= 64 {
                    let mut blk = vec![0u8; 64];
                    if let Ok(()) = sdhci.cmd53_read(1, sdaddr, true, &mut blk) {
                        let val = u32::from_le_bytes([blk[0], blk[1], blk[2], blk[3]]);
                        log::info!("bwfmd: CMD53 block read fallback SUCCEEDED! val={val:#010x}");
                        return Ok(val);
                    }
                }
                log::warn!("bwfmd: trying CMD52 byte reads fallback @{sdaddr:#x}...");
                let b0 = sdhci.cmd52_read(1, sdaddr)?;
                let b1 = sdhci.cmd52_read(1, sdaddr + 1)?;
                let b2 = sdhci.cmd52_read(1, sdaddr + 2)?;
                let b3 = sdhci.cmd52_read(1, sdaddr + 3)?;
                let val = u32::from_le_bytes([b0, b1, b2, b3]);
                log::info!("bwfmd: CMD52 byte reads fallback SUCCEEDED! val={val:#010x}");
                Ok(val)
            }
        }
    }

    /// Write 32-bit register to the backplane via Function 1.
    pub fn write_reg32(&mut self, sdhci: &mut Sdhci, addr: u32, val: u32) -> Result<()> {
        let bar0 = addr & !BWFM_SDIO_SB_OFT_ADDR_MASK;
        self.set_window(sdhci, bar0)?;

        let sdaddr = (addr & BWFM_SDIO_SB_OFT_ADDR_MASK) | BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
        sdhci.cmd53_write(1, sdaddr, true, &val.to_le_bytes())?;
        Ok(())
    }

    /// Write contiguous memory buffer to the chip via Function 1.
    pub fn write_mem(&mut self, sdhci: &mut Sdhci, mut addr: u32, data: &[u8]) -> Result<()> {
        let mut off = 0;
        let total = data.len();

        while off < total {
            let bar0 = addr & !BWFM_SDIO_SB_OFT_ADDR_MASK;
            self.set_window(sdhci, bar0)?;

            let sdaddr = (addr & BWFM_SDIO_SB_OFT_ADDR_MASK) | BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
            let window_rem = (BWFM_SDIO_SB_OFT_ADDR_PAGE - (addr & BWFM_SDIO_SB_OFT_ADDR_MASK)) as usize;
            let chunk_len = (total - off).min(window_rem);

            // Pad chunk to 4-byte boundary if needed
            let aligned_len = (chunk_len + 3) & !3;
            if aligned_len == chunk_len {
                sdhci.cmd53_write(1, sdaddr, true, &data[off..off + chunk_len])?;
            } else {
                let mut pad_buf = vec![0u8; aligned_len];
                pad_buf[..chunk_len].copy_from_slice(&data[off..off + chunk_len]);
                sdhci.cmd53_write(1, sdaddr, true, &pad_buf)?;
            }

            off += chunk_len;
            addr += chunk_len as u32;
        }
        Ok(())
    }

    #[allow(dead_code)]
    /// Read contiguous memory buffer from the chip via Function 1.
    pub fn read_mem(&mut self, sdhci: &mut Sdhci, mut addr: u32, buf: &mut [u8]) -> Result<()> {
        let mut off = 0;
        let total = buf.len();

        while off < total {
            let bar0 = addr & !BWFM_SDIO_SB_OFT_ADDR_MASK;
            self.set_window(sdhci, bar0)?;

            let sdaddr = (addr & BWFM_SDIO_SB_OFT_ADDR_MASK) | BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
            let window_rem = (BWFM_SDIO_SB_OFT_ADDR_PAGE - (addr & BWFM_SDIO_SB_OFT_ADDR_MASK)) as usize;
            let chunk_len = (total - off).min(window_rem);

            let aligned_len = (chunk_len + 3) & !3;
            if aligned_len == chunk_len {
                sdhci.cmd53_read(1, sdaddr, true, &mut buf[off..off + chunk_len])?;
            } else {
                let mut pad_buf = vec![0u8; aligned_len];
                sdhci.cmd53_read(1, sdaddr, true, &mut pad_buf)?;
                buf[off..off + chunk_len].copy_from_slice(&pad_buf[..chunk_len]);
            }

            off += chunk_len;
            addr += chunk_len as u32;
        }
        Ok(())
    }

    /// Request ALP clock and poll until available.
    pub fn request_alp_clock(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        // Force PLL off and request ALP
        sdhci.cmd52_write(
            1,
            BWFM_SDIO_FUNC1_CHIPCLKCSR,
            BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF | BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL_REQ,
        )?;

        let start = Instant::now();
        loop {
            let clk = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR)?;
            if clk & BWFM_SDIO_FUNC1_CHIPCLKCSR_ALP_AVAIL != 0 {
                log::info!("bwfmd: ALP clock available (CHIPCLKCSR={clk:#04x})");
                break;
            }
            if start.elapsed() > Duration::from_millis(100) {
                log::error!("bwfmd: timeout waiting for ALP clock (CHIPCLKCSR={clk:#04x})");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(1));
        }

        // OpenBSD if_bwfm_sdio: Force ALP clock and disable chip internal SDIO pullups
        sdhci.cmd52_write(
            1,
            BWFM_SDIO_FUNC1_CHIPCLKCSR,
            BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HW_CLKREQ_OFF | BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_ALP,
        )?;
        thread::sleep(Duration::from_micros(65));
        sdhci.cmd52_write(1, 0x1000F /* BWFM_SDIO_FUNC1_SDIOPULLUP */, 0)?;
        let post_clk = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR).unwrap_or(0);
        let pullup = sdhci.cmd52_read(1, 0x1000F).unwrap_or(0);
        log::info!("bwfmd: ALP clock active (CHIPCLKCSR={post_clk:#04x}, SDIOPULLUP={pullup:#04x})");
        Ok(())
    }

    /// Release ALP clock and request HT clock, polling until available (matching OpenBSD bwfm_sdio_htclk).
    pub fn request_ht_clock(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        // Step 1: Release forced ALP and FORCE_HW_CLKREQ_OFF by writing 0 to CHIPCLKCSR
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_CHIPCLKCSR, 0)?;
        thread::sleep(Duration::from_millis(2));

        // Step 2: Request HT clock (BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL_REQ = 0x10)
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_CHIPCLKCSR, BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL_REQ)?;

        // Step 3: Poll for HT_AVAIL (0x80) for up to 2000 ms with periodic progress logging
        let start = Instant::now();
        let mut last_log = Instant::now();
        loop {
            let clk = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR)?;
            if clk & BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL != 0 {
                log::info!(
                    "bwfmd: HT clock available (CHIPCLKCSR={clk:#04x}) after {} ms",
                    start.elapsed().as_millis()
                );
                // Step 4: Once available, force HT clock as OpenBSD does
                sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_CHIPCLKCSR, clk | BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HT)?;
                let final_clk = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR).unwrap_or(0);
                log::info!("bwfmd: HT clock active (CHIPCLKCSR={final_clk:#04x})");
                return Ok(());
            }

            if last_log.elapsed() >= Duration::from_millis(250) {
                log::info!(
                    "bwfmd: waiting for HT clock... elapsed={}ms, CHIPCLKCSR={clk:#04x}",
                    start.elapsed().as_millis()
                );
                last_log = Instant::now();
            }

            if start.elapsed() > Duration::from_millis(2000) {
                log::error!("bwfmd: timeout waiting for HT clock (CHIPCLKCSR={clk:#04x})");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(5));
        }
    }

    /// Find core by core ID.
    pub fn get_core(&self, core_id: u16) -> Option<CoreInfo> {
        self.cores.iter().find(|c| c.id == core_id).copied()
    }

    /// Parse component register base and wrapper base from EROM.
    /// Ported from OpenBSD sys/dev/ic/bwfm.c (bwfm_chip_dmp_get_regaddr).
    fn dmp_get_regaddr(
        &mut self,
        sdhci: &mut Sdhci,
        erom: &mut u32,
        base: &mut u32,
        wrap: &mut u32,
    ) -> Result<bool> {
        *base = 0;
        *wrap = 0;

        let val = self.read_reg32(sdhci, *erom)?;
        let mut desc_type = val & BWFM_DMP_DESC_MASK;
        let wraptype: u8;

        if desc_type == BWFM_DMP_DESC_MASTER_PORT {
            let mpnum = ((val & BWFM_DMP_MASTER_PORT_NUM) >> BWFM_DMP_MASTER_PORT_NUM_S) as u8;
            wraptype = BWFM_DMP_SLAVE_TYPE_MWRAP;
            log::debug!("bwfmd: [EROM] Master port descriptor: {val:#010x} (port {mpnum})");
            *erom += 4;
        } else if (desc_type & !BWFM_DMP_DESC_ADDRSIZE_GT32) == BWFM_DMP_DESC_ADDRESS {
            wraptype = BWFM_DMP_SLAVE_TYPE_SWRAP;
        } else {
            log::warn!("bwfmd: [EROM] Unexpected descriptor {val:#010x} (type={desc_type:#x}) at start of regaddr scan");
            return Ok(false);
        }

        for _ in 0..64 {
            let addr_val: u32;
            loop {
                let v = self.read_reg32(sdhci, *erom)?;
                desc_type = v & BWFM_DMP_DESC_MASK;
                if desc_type == BWFM_DMP_DESC_COMPONENT {
                    // Reached next component descriptor without consuming it
                    return Ok(true);
                }
                if desc_type == BWFM_DMP_DESC_EOT {
                    return Ok(false);
                }
                *erom += 4;
                if (desc_type & !BWFM_DMP_DESC_ADDRSIZE_GT32) == BWFM_DMP_DESC_ADDRESS {
                    addr_val = v;
                    break;
                }
            }

            if desc_type & BWFM_DMP_DESC_ADDRSIZE_GT32 != 0 {
                // Skip high 32 bits of 64-bit address descriptor
                *erom += 4;
            }

            let sztype = ((addr_val & BWFM_DMP_SLAVE_SIZE_TYPE) >> BWFM_DMP_SLAVE_SIZE_TYPE_S) as u8;
            if sztype == BWFM_DMP_SLAVE_SIZE_DESC {
                let sz_val = self.read_reg32(sdhci, *erom)?;
                let sz_type = sz_val & BWFM_DMP_DESC_MASK;
                if sz_type & BWFM_DMP_DESC_ADDRSIZE_GT32 != 0 {
                    *erom += 8;
                } else {
                    *erom += 4;
                }
            }

            if sztype != BWFM_DMP_SLAVE_SIZE_4K && sztype != BWFM_DMP_SLAVE_SIZE_8K {
                continue;
            }

            let stype = ((addr_val & BWFM_DMP_SLAVE_TYPE) >> BWFM_DMP_SLAVE_TYPE_S) as u8;
            if *base == 0 && stype == BWFM_DMP_SLAVE_TYPE_SLAVE {
                *base = addr_val & BWFM_DMP_SLAVE_ADDR_BASE;
            }
            if *wrap == 0 && stype == wraptype {
                *wrap = addr_val & BWFM_DMP_SLAVE_ADDR_BASE;
            }

            if *base != 0 && *wrap != 0 {
                break;
            }
        }

        Ok(true)
    }

    /// Scan EROM table to discover all cores.
    /// Ported from OpenBSD sys/dev/ic/bwfm.c (bwfm_chip_dmp_erom_scan).
    pub fn scan_erom(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        log::info!(
            "bwfmd: [M1] Reading chip ID at {:#010x}...",
            BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID
        );
        let sig = self.read_reg32(sdhci, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID)?;
        self.chip_id = (sig & 0xffff) as u16;
        self.chip_rev = ((sig >> 16) & 0xf) as u8;
        log::info!(
            "bwfmd: [M1] Chip ID register at 0x18000000 = {sig:#010x} (Chip ID {:#06x}, Rev {})",
            self.chip_id,
            self.chip_rev
        );

        let erom_ptr = self.read_reg32(sdhci, BWFM_CHIP_BASE + BWFM_CHIP_REG_EROMPTR)?;
        log::info!("bwfmd: EROM pointer = {erom_ptr:#010x}");

        // Dump first 32 raw EROM words for hardware diagnostic
        log::info!("bwfmd: [DIAG] Raw EROM dump (first 32 words from {erom_ptr:#010x}):");
        for i in 0..32 {
            let w_addr = erom_ptr + (i as u32) * 4;
            let w_val = self.read_reg32(sdhci, w_addr)?;
            log::info!(
                "bwfmd: [DIAG] EROM[{i:02}] @{w_addr:#010x} = {w_val:#010x} (type={:#x})",
                w_val & BWFM_DMP_DESC_MASK
            );
        }

        self.cores.clear();
        let mut erom = erom_ptr;
        let mut desc_type = 0u32;

        for _ in 0..64 {
            if desc_type == BWFM_DMP_DESC_EOT {
                break;
            }

            let mut val = self.read_reg32(sdhci, erom)?;
            desc_type = val & BWFM_DMP_DESC_MASK;
            erom += 4;

            if desc_type == BWFM_DMP_DESC_EOT || val == 0 || val == 0xFFFF_FFFF {
                break;
            }
            if desc_type != BWFM_DMP_DESC_COMPONENT {
                continue;
            }

            // Component descriptor word 1 (CI A):
            // Bits [31:20] Designer, [19:8] Part Number, [7:4] Class, [3:0] Type (1)
            let part_num = ((val & BWFM_DMP_COMP_PARTNUM) >> BWFM_DMP_COMP_PARTNUM_S) as u16;
            let designer = ((val & BWFM_DMP_COMP_DESIGNER) >> BWFM_DMP_COMP_DESIGNER_S) as u16;

            // Only Broadcom backplane components belong to the Wi-Fi subsystem.
            // When reaching non-Broadcom designer (e.g. 0x43b ARM CoreSight debug components)
            // or padding, stop scanning.
            if designer != 0x424 && designer != 0x4bf {
                log::info!(
                    "bwfmd: [EROM] End of Broadcom components (encountered designer {designer:#05x}); stopping scan"
                );
                break;
            }

            // Component descriptor word 2 (CI B):
            // Bits [31:24] Revision, [23:19] Slave Wrappers, [18:14] Master Wrappers, [3:0] Type (1)
            val = self.read_reg32(sdhci, erom)?;
            desc_type = val & BWFM_DMP_DESC_MASK;
            erom += 4;

            if desc_type != BWFM_DMP_DESC_COMPONENT {
                log::warn!(
                    "bwfmd: CI B at {:#010x} is not component descriptor ({val:#010x}, type={desc_type:#x})",
                    erom - 4
                );
                return Err(Error::new(EIO));
            }

            let rev = ((val & BWFM_DMP_COMP_REVISION) >> BWFM_DMP_COMP_REVISION_S) as u8;
            let nmw = ((val & BWFM_DMP_COMP_NUM_MWRAP) >> BWFM_DMP_COMP_NUM_MWRAP_S) as u8;
            let nsw = ((val & BWFM_DMP_COMP_NUM_SWRAP) >> BWFM_DMP_COMP_NUM_SWRAP_S) as u8;

            log::info!(
                "bwfmd: [EROM] Component: core {part_num:#05x} (designer {designer:#05x}) rev {rev}, nmw={nmw}, nsw={nsw}"
            );

            if nmw + nsw == 0 && part_num != BWFM_AGENT_CORE_PMU && part_num != BWFM_AGENT_CORE_GCI {
                log::info!("bwfmd: [EROM] Skipping core {part_num:#05x} (no wrappers and not PMU/GCI)");
                continue;
            }

            let mut base = 0u32;
            let mut wrap = 0u32;
            if !self.dmp_get_regaddr(sdhci, &mut erom, &mut base, &mut wrap)? {
                log::warn!("bwfmd: [EROM] dmp_get_regaddr failed for core {part_num:#05x}");
                continue;
            }

            let name = core_name(part_num);
            log::info!(
                "bwfmd: core {part_num:#05x} ({name}) rev {rev}: base {base:#010x}, wrap {wrap:#010x}"
            );

            self.cores.push(CoreInfo {
                id: part_num,
                rev,
                base,
                wrapbase: wrap,
            });
        }

        Ok(())
    }

    /// Reset a core through its agent wrapper.
    pub fn reset_core(&mut self, sdhci: &mut Sdhci, core: CoreInfo, prereset: u32, reset: u32, postreset: u32) -> Result<()> {
        if core.wrapbase == 0 {
            return Ok(());
        }

        // Disable core
        let rst_ctl = self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL)?;
        if rst_ctl & BWFM_AGENT_RESET_CTL_RESET == 0 {
            self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_IOCTL, prereset | BWFM_AGENT_IOCTL_FGC | BWFM_AGENT_IOCTL_CLK)?;
            self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL, BWFM_AGENT_RESET_CTL_RESET)?;
            thread::sleep(Duration::from_micros(20));

            for _ in 0..300 {
                if self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL)? & BWFM_AGENT_RESET_CTL_RESET != 0 {
                    break;
                }
                thread::sleep(Duration::from_micros(10));
            }
        }

        self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_IOCTL, reset | BWFM_AGENT_IOCTL_FGC | BWFM_AGENT_IOCTL_CLK)?;

        // Clear reset
        for _ in 0..50 {
            if self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL)? & BWFM_AGENT_RESET_CTL_RESET == 0 {
                break;
            }
            self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL, 0)?;
            thread::sleep(Duration::from_micros(60));
        }

        self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_IOCTL, postreset | BWFM_AGENT_IOCTL_CLK)?;
        Ok(())
    }

    /// Disable a core through its agent wrapper (matching OpenBSD bwfm_chip_ai_disable).
    pub fn disable_core(&mut self, sdhci: &mut Sdhci, core: CoreInfo, prereset: u32, reset: u32) -> Result<()> {
        if core.wrapbase == 0 {
            return Ok(());
        }

        let rst_ctl = self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL)?;
        if rst_ctl & BWFM_AGENT_RESET_CTL_RESET == 0 {
            self.write_reg32(
                sdhci,
                core.wrapbase + BWFM_AGENT_IOCTL,
                prereset | BWFM_AGENT_IOCTL_FGC | BWFM_AGENT_IOCTL_CLK,
            )?;
            let _ = self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_IOCTL)?;

            self.write_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL, BWFM_AGENT_RESET_CTL_RESET)?;
            thread::sleep(Duration::from_micros(20));

            for _ in 0..300 {
                if self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_RESET_CTL)? & BWFM_AGENT_RESET_CTL_RESET != 0 {
                    break;
                }
                thread::sleep(Duration::from_micros(10));
            }
        }

        self.write_reg32(
            sdhci,
            core.wrapbase + BWFM_AGENT_IOCTL,
            reset | BWFM_AGENT_IOCTL_FGC | BWFM_AGENT_IOCTL_CLK,
        )?;
        let _ = self.read_reg32(sdhci, core.wrapbase + BWFM_AGENT_IOCTL)?;
        Ok(())
    }

    /// Halt ARM CR4 core, disable D11 cores, and determine RAM size.
    /// Matching OpenBSD bwfm_chip_cr4_set_passive.
    pub fn halt_cr4_and_size_ram(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        let cr4 = self.get_core(BWFM_AGENT_CORE_ARM_CR4).ok_or_else(|| {
            log::error!("bwfmd: ARM CR4 core not found");
            Error::new(EIO)
        })?;

        // Halt CR4 core (matching OpenBSD bwfm_chip_cr4_set_passive)
        log::info!("bwfmd: halting ARM CR4 core...");
        let cur_ioctl = self.read_reg32(sdhci, cr4.wrapbase + BWFM_AGENT_IOCTL).unwrap_or(0);
        self.reset_core(
            sdhci,
            cr4,
            cur_ioctl & BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
            BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
            BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
        )?;

        // Disable all 802.11 D11 MAC cores (matching OpenBSD bwfm_chip_cr4_set_passive)
        let d11_cores: Vec<CoreInfo> = self.cores.iter().filter(|c| c.id == BWFM_AGENT_CORE_80211).copied().collect();
        for d11 in d11_cores {
            log::info!("bwfmd: disabling D11 core at wrapbase {:#010x}...", d11.wrapbase);
            self.disable_core(
                sdhci,
                d11,
                BWFM_AGENT_D11_IOCTL_PHYRESET | BWFM_AGENT_D11_IOCTL_PHYCLOCKEN,
                BWFM_AGENT_D11_IOCTL_PHYCLOCKEN,
            )?;
        }

        // Size TCM RAM from CR4 banks
        let cap = self.read_reg32(sdhci, cr4.base + BWFM_ARMCR4_CAP)?;
        let nab = cap & 0x0f;
        let nbb = (cap >> 4) & 0x0f;
        let totb = nab + nbb;

        let mut ramsize = 0usize;
        for i in 0..totb {
            self.write_reg32(sdhci, cr4.base + BWFM_ARMCR4_BANKIDX, i)?;
            let bxinfo = self.read_reg32(sdhci, cr4.base + BWFM_ARMCR4_BANKINFO)?;
            let blksize = if bxinfo & BWFM_ARMCR4_BANKINFO_BLK_1K_MASK != 0 { 1024 } else { 8192 };
            let bsz = ((bxinfo & BWFM_ARMCR4_BANKINFO_BSZ_MASK) + 1) as usize * blksize;
            ramsize += bsz;
        }

        if ramsize == 0 {
            // Fallback for 43455: 512 KiB
            ramsize = 512 * 1024;
        }

        self.rambase = 0x198000;
        self.ramsize = ramsize;
        log::info!(
            "bwfmd: TCM RAM base {:#010x}, size {} KiB (totb banks: {})",
            self.rambase,
            self.ramsize / 1024,
            totb
        );

        Ok(())
    }

    /// Start ARM CR4 core with reset vector.
    /// Matching OpenBSD bwfm_chip_cr4_set_active.
    pub fn start_cr4(&mut self, sdhci: &mut Sdhci, rstvec: u32) -> Result<()> {
        let cr4 = self.get_core(BWFM_AGENT_CORE_ARM_CR4).ok_or_else(|| {
            log::error!("bwfmd: ARM CR4 core not found");
            Error::new(EIO)
        })?;

        // Clear SDIO device core interrupts
        if let Some(sdio_dev) = self.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
            self.write_reg32(sdhci, sdio_dev.base + BWFM_SDPCMD_INTSTATUS, 0xFFFF_FFFF)?;
        }

        // Write reset vector to address 0 if non-zero, and verify readback
        if rstvec != 0 {
            log::info!("bwfmd: writing reset vector {rstvec:#010x} to RAM address 0");
            self.write_mem(sdhci, 0, &rstvec.to_le_bytes())?;
            let mut rst_check = [0u8; 4];
            self.read_mem(sdhci, 0, &mut rst_check)?;
            let rst_read = u32::from_le_bytes(rst_check);
            log::info!("bwfmd: reset vector readback @0x00000000 = {rst_read:#010x} (expected {rstvec:#010x})");
            if rst_read != rstvec {
                log::error!("bwfmd: reset vector readback mismatch: got {rst_read:#010x}, expected {rstvec:#010x}");
                return Err(Error::new(EIO));
            }
        }

        // Kickstart CR4 core (unhalt, matching OpenBSD bwfm_chip_cr4_set_active)
        log::info!("bwfmd: releasing ARM CR4 from halt...");
        self.reset_core(sdhci, cr4, BWFM_AGENT_IOCTL_ARMCR4_CPUHALT, 0, 0)?;

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_dmp_constants() {
        assert_eq!(BWFM_DMP_DESC_MASK, 0x0F);
        assert_eq!(BWFM_DMP_DESC_COMPONENT, 0x01);
        assert_eq!(BWFM_DMP_DESC_MASTER_PORT, 0x03);
        assert_eq!(BWFM_DMP_DESC_ADDRESS, 0x05);
        assert_eq!(BWFM_DMP_DESC_ADDRSIZE_GT32, 0x08);
        assert_eq!(BWFM_DMP_DESC_EOT, 0x0F);

        assert_eq!(core_name(BWFM_AGENT_CORE_CHIPCOMMON), "ChipCommon");
        assert_eq!(core_name(BWFM_AGENT_CORE_ARM_CR4), "ARM CR4");
        assert_eq!(core_name(BWFM_AGENT_CORE_SDIO_DEV), "SDIO Device");
        assert_eq!(core_name(BWFM_AGENT_CORE_80211), "802.11 D11 MAC");
        assert_eq!(core_name(BWFM_AGENT_CORE_PMU), "PMU");
    }

    #[test]
    fn test_dmp_ci_parsing() {
        // CI A: Designer=0x424 (Broadcom), PartNum=0x800 (ChipCommon), Type=1 (Component)
        let ci_a: u32 = (0x424 << 20) | (0x800 << 8) | 0x01;
        let part_num = ((ci_a & BWFM_DMP_COMP_PARTNUM) >> BWFM_DMP_COMP_PARTNUM_S) as u16;
        let designer = ((ci_a & BWFM_DMP_COMP_DESIGNER) >> BWFM_DMP_COMP_DESIGNER_S) as u16;
        assert_eq!(part_num, 0x800);
        assert_eq!(designer, 0x424);

        // CI B: Rev=6, nsw=1, nmw=0, Type=1
        let ci_b: u32 = (6 << 24) | (1 << 19) | (0 << 14) | 0x01;
        let rev = ((ci_b & BWFM_DMP_COMP_REVISION) >> BWFM_DMP_COMP_REVISION_S) as u8;
        let nsw = ((ci_b & BWFM_DMP_COMP_NUM_SWRAP) >> BWFM_DMP_COMP_NUM_SWRAP_S) as u8;
        let nmw = ((ci_b & BWFM_DMP_COMP_NUM_MWRAP) >> BWFM_DMP_COMP_NUM_MWRAP_S) as u8;
        assert_eq!(rev, 6);
        assert_eq!(nsw, 1);
        assert_eq!(nmw, 0);

        // Address descriptor: Base 0x18000000, 4K, Slave
        let addr_desc: u32 = 0x1800_0000 | (BWFM_DMP_SLAVE_TYPE_SLAVE as u32) << 6 | (BWFM_DMP_SLAVE_SIZE_4K as u32) << 4 | BWFM_DMP_DESC_ADDRESS;
        assert_eq!(addr_desc & BWFM_DMP_DESC_MASK, BWFM_DMP_DESC_ADDRESS);
        assert_eq!(addr_desc & BWFM_DMP_SLAVE_ADDR_BASE, 0x1800_0000);

        // Wrapper descriptor: Base 0x18100000, 4K, SWRAP
        let wrap_desc: u32 = 0x1810_0000 | (BWFM_DMP_SLAVE_TYPE_SWRAP as u32) << 6 | (BWFM_DMP_SLAVE_SIZE_4K as u32) << 4 | BWFM_DMP_DESC_ADDRESS;
        assert_eq!(wrap_desc & BWFM_DMP_DESC_MASK, BWFM_DMP_DESC_ADDRESS);
        assert_eq!(wrap_desc & BWFM_DMP_SLAVE_ADDR_BASE, 0x1810_0000);
        assert_eq!(((wrap_desc & BWFM_DMP_SLAVE_TYPE) >> BWFM_DMP_SLAVE_TYPE_S) as u8, BWFM_DMP_SLAVE_TYPE_SWRAP);
    }
}
