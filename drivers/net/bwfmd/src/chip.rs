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
#[allow(dead_code)]
pub const BWFM_AGENT_CORE_ARM_CA7: u16 = 0x847;

// ARM CR4 registers
pub const BWFM_ARMCR4_CAP: u32 = 0x0004;
pub const BWFM_ARMCR4_BANKIDX: u32 = 0x0040;
pub const BWFM_ARMCR4_BANKINFO: u32 = 0x0044;
pub const  BWFM_ARMCR4_BANKINFO_BSZ_MASK: u32 = 0x7f;
pub const  BWFM_ARMCR4_BANKINFO_BLK_1K_MASK: u32 = 0x200;

// SDPCM Device core registers
pub const BWFM_SDPCMD_INTSTATUS: u32 = 0x0020;
pub const BWFM_SDPCMD_TOSBMAILBOXDATA: u32 = 0x0048;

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
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRLOW, ((bar0 >> 8) & 0x80) as u8)?;
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRMID, ((bar0 >> 16) & 0xff) as u8)?;
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_SBADDRHIGH, ((bar0 >> 24) & 0xff) as u8)?;
        self.current_bar0 = bar0;
        Ok(())
    }

    /// Read 32-bit register from the backplane via Function 1.
    pub fn read_reg32(&mut self, sdhci: &mut Sdhci, addr: u32) -> Result<u32> {
        let bar0 = addr & !BWFM_SDIO_SB_OFT_ADDR_MASK;
        self.set_window(sdhci, bar0)?;

        let sdaddr = (addr & BWFM_SDIO_SB_OFT_ADDR_MASK) | BWFM_SDIO_SB_ACCESS_2_4B_FLAG;
        let mut buf = [0u8; 4];
        sdhci.cmd53_read(1, sdaddr, true, &mut buf)?;
        Ok(u32::from_le_bytes(buf))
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
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(100) {
                log::error!("bwfmd: timeout waiting for ALP clock (CHIPCLKCSR={clk:#04x})");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// Request HT clock and poll until available.
    pub fn request_ht_clock(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        let cur = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR).unwrap_or(0);
        sdhci.cmd52_write(1, BWFM_SDIO_FUNC1_CHIPCLKCSR, cur | BWFM_SDIO_FUNC1_CHIPCLKCSR_FORCE_HT)?;

        let start = Instant::now();
        loop {
            let clk = sdhci.cmd52_read(1, BWFM_SDIO_FUNC1_CHIPCLKCSR)?;
            if clk & BWFM_SDIO_FUNC1_CHIPCLKCSR_HT_AVAIL != 0 {
                log::info!("bwfmd: HT clock available (CHIPCLKCSR={clk:#04x})");
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(200) {
                log::error!("bwfmd: timeout waiting for HT clock (CHIPCLKCSR={clk:#04x})");
                return Err(Error::new(ETIMEDOUT));
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// Find core by core ID.
    pub fn get_core(&self, core_id: u16) -> Option<CoreInfo> {
        self.cores.iter().find(|c| c.id == core_id).copied()
    }

    /// Scan EROM table to discover all cores.
    pub fn scan_erom(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        let sig = self.read_reg32(sdhci, BWFM_CHIP_BASE + BWFM_CHIP_REG_CHIPID)?;
        self.chip_id = (sig & 0xffff) as u16;
        self.chip_rev = ((sig >> 16) & 0xf) as u8;
        log::info!(
            "bwfmd: signature at 0x18000000 = {sig:#010x} (Chip ID {:#06x}, Rev {})",
            self.chip_id,
            self.chip_rev
        );

        let mut erom = self.read_reg32(sdhci, BWFM_CHIP_BASE + BWFM_CHIP_REG_EROMPTR)?;
        log::info!("bwfmd: EROM pointer = {erom:#010x}");

        self.cores.clear();

        for _ in 0..64 {
            let val = self.read_reg32(sdhci, erom)?;
            let desc_type = val & 0x03;
            erom += 4;

            if desc_type == 0x03 {
                // End of table (EOT)
                break;
            }

            if desc_type != 0x01 {
                continue;
            }

            // Component descriptor
            let part_num = ((val >> 16) & 0x3fff) as u16;

            let val2 = self.read_reg32(sdhci, erom)?;
            erom += 4;
            let rev = ((val2 >> 24) & 0xff) as u8;
            let nmw = ((val2 >> 0) & 0x1f) as u8;
            let nsw = ((val2 >> 5) & 0x3f) as u8;

            if nmw + nsw == 0 && part_num != BWFM_AGENT_CORE_PMU {
                continue;
            }

            // Discover register base and wrap base
            let mut base = 0u32;
            let mut wrap = 0u32;
            let wraptype = if nmw > 0 { 2u8 } else { 0u8 }; // MWRAP or SWRAP

            for _ in 0..32 {
                let addr_val = self.read_reg32(sdhci, erom)?;
                let a_type = addr_val & 0x03;
                if a_type == 0x01 {
                    // Next component
                    erom -= 4;
                    break;
                }
                if a_type == 0x03 {
                    // EOT
                    break;
                }
                erom += 4;

                if a_type == 0x00 {
                    let stype = ((addr_val >> 6) & 0x07) as u8;
                    let addr_base = addr_val & 0xffff_f000;
                    if base == 0 && stype == 0 {
                        base = addr_base;
                    }
                    if wrap == 0 && stype == wraptype {
                        wrap = addr_base;
                    }
                }
                if base != 0 && wrap != 0 {
                    break;
                }
            }

            let core_name = match part_num {
                BWFM_AGENT_CORE_CHIPCOMMON => "ChipCommon",
                BWFM_AGENT_CORE_ARM_CR4 => "ARM CR4",
                BWFM_AGENT_CORE_SDIO_DEV => "SDIO Device",
                BWFM_AGENT_CORE_80211 => "802.11 D11 MAC",
                BWFM_AGENT_CORE_PMU => "PMU",
                BWFM_AGENT_INTERNAL_MEM => "Internal Memory",
                _ => "Unknown Core",
            };

            log::info!(
                "bwfmd: core {part_num:#05x} ({core_name}) rev {rev}: base {base:#010x}, wrap {wrap:#010x}"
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

    /// Halt ARM CR4 core and determine RAM size.
    pub fn halt_cr4_and_size_ram(&mut self, sdhci: &mut Sdhci) -> Result<()> {
        let cr4 = self.get_core(BWFM_AGENT_CORE_ARM_CR4).ok_or_else(|| {
            log::error!("bwfmd: ARM CR4 core not found");
            Error::new(EIO)
        })?;

        // Halt CR4 core
        log::info!("bwfmd: halting ARM CR4 core...");
        self.reset_core(
            sdhci,
            cr4,
            BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
            BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
            BWFM_AGENT_IOCTL_ARMCR4_CPUHALT,
        )?;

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
    pub fn start_cr4(&mut self, sdhci: &mut Sdhci, rstvec: u32) -> Result<()> {
        let cr4 = self.get_core(BWFM_AGENT_CORE_ARM_CR4).ok_or_else(|| {
            log::error!("bwfmd: ARM CR4 core not found");
            Error::new(EIO)
        })?;

        // Clear SDIO device core interrupts
        if let Some(sdio_dev) = self.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
            self.write_reg32(sdhci, sdio_dev.base + BWFM_SDPCMD_INTSTATUS, 0xFFFF_FFFF)?;
        }

        // Write reset vector to address 0 if non-zero
        if rstvec != 0 {
            log::info!("bwfmd: writing reset vector {rstvec:#010x} to RAM address 0");
            self.write_mem(sdhci, 0, &rstvec.to_le_bytes())?;
        }

        // Kickstart CR4 core (unhalt)
        log::info!("bwfmd: releasing ARM CR4 from halt...");
        self.reset_core(sdhci, cr4, BWFM_AGENT_IOCTL_ARMCR4_CPUHALT, 0, 0)?;

        Ok(())
    }
}
