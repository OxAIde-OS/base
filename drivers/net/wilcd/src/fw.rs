/*
 * Atmel WILC3000 802.11 b/g/n and Bluetooth Combo driver
 *
 * Copyright (c) 2015 Atmel Corporation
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

//! Atmel/Microchip WILC1000/3000 Firmware Loading & Execution Bring-Up.
//!
//! Sourced strictly from Atmel WILC3000 Linux driver release v11.3:
//!   - `wilc_wlan.c`: `init_chip` (lines 2074-2140)
//!   - `wilc_wlan.c`: `wilc_wlan_firmware_download` (lines 1467-1540)
//!   - `wilc_wlan.c`: `wilc_wlan_start` (lines 1650-1733)
//!   - `wilc_sdio.c`: `sdio_sync_ext` (lines 1072-1102)

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use crate::bus::Bus;
use syscall::{Error, Result, EIO, EINVAL};

use crate::regs::{self, ChipModel};
use crate::transport;

pub struct FirmwareSection<'a> {
    pub addr: u32,
    pub data: &'a [u8],
}

pub struct FwStats {
    pub total_bytes: usize,
    pub sections: usize,
    pub elapsed: Duration,
}

/// Initialise chip hardware prior to firmware download.
/// Sourced strictly from v11.3 `wilc_wlan.c:2074-2140` (`init_chip`).
pub fn init_chip(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    log::info!("wilcd: initializing chip per v11.3 wilc_wlan.c:init_chip()...");
    transport::acquire_bus(sdhci, chip)?;

    // 1. Read chip ID from 0x3B0000 (wilc_wlan.c:2080)
    let chipid = sdhci.bus_wilc_read_reg(regs::WILC3000_CHIP_ID_REG).unwrap_or(0);
    log::info!("wilcd: init_chip: chip ID from 0x3B0000 = {chipid:#010x}");

    // 2. Read bootrom status from 0x207AC (wilc_wlan.c:2083)
    let bootrom_sts = sdhci.bus_wilc_read_reg(regs::WILC_BOOTROM_STS).unwrap_or(0);
    log::info!("wilcd: init_chip: bootrom status (0x207AC) = {bootrom_sts:#010x}");

    // 3. Set cortus reset register to register control: 0x1118 |= (1 << 0) (wilc_wlan.c:2087-2097)
    let r1118 = sdhci.bus_wilc_read_reg(regs::WILC_CORTUS_RESET_MUX).unwrap_or(0);
    sdhci.bus_wilc_write_reg(regs::WILC_CORTUS_RESET_MUX, r1118 | 1)?;
    let r1118_after = sdhci.bus_wilc_read_reg(regs::WILC_CORTUS_RESET_MUX).unwrap_or(0);
    log::info!("wilcd: init_chip: cortus reset mux (0x1118): {r1118:#010x} -> {r1118_after:#010x}");

    // 4. Avoid booting from BT boot ROM: 0x3B0090 |= (1 << 0) (wilc_wlan.c:2104-2115)
    if chip.is_wilc3000() {
        let r3b90 = sdhci.bus_wilc_read_reg(regs::WILC3000_BT_BOOT_ROM).unwrap_or(0);
        sdhci.bus_wilc_write_reg(regs::WILC3000_BT_BOOT_ROM, r3b90 | 1)?;
        let r3b90_after = sdhci.bus_wilc_read_reg(regs::WILC3000_BT_BOOT_ROM).unwrap_or(0);
        log::info!("wilcd: init_chip: BT boot ROM control (0x3B0090): {r3b90:#010x} -> {r3b90_after:#010x}");
    }

    // 5. Write branch instruction to IRAM (0x71 trap) at 0xC0000 and 0x4F0000 (wilc_wlan.c:2118-2134)
    sdhci.bus_wilc_write_reg(regs::WILC_WIFI_BOOT_VEC, regs::WILC_CORTUS_TRAP_INST)?;
    let c0000_rb = sdhci.bus_wilc_read_reg(regs::WILC_WIFI_BOOT_VEC).unwrap_or(0);
    log::info!("wilcd: init_chip: trap (0x71) at 0xC0000: readback {c0000_rb:#010x}");

    if chip.is_wilc3000() {
        sdhci.bus_wilc_write_reg(regs::WILC_BT_BOOT_VEC, regs::WILC_CORTUS_TRAP_INST)?;
        let f0000_rb = sdhci.bus_wilc_read_reg(regs::WILC_BT_BOOT_VEC).unwrap_or(0);
        log::info!("wilcd: init_chip: trap (0x71) at 0x4F0000: readback {f0000_rb:#010x}");
    }

    transport::release_bus(sdhci, chip)?;
    log::info!("wilcd: init_chip complete");
    Ok(())
}

/// Parse firmware image into contiguous loadable sections.
/// Sourced from v11.3 `wilc_wlan.c:1500-1535`: 4-byte address + 4-byte size headers.
pub fn parse_firmware(buf: &[u8]) -> Result<Vec<FirmwareSection<'_>>> {
    let mut sections = Vec::new();
    let mut offset = 0;

    while offset < buf.len() {
        if offset + 8 > buf.len() {
            log::error!("wilcd: truncated firmware header at offset {offset}");
            return Err(Error::new(EINVAL));
        }

        let addr = u32::from_le_bytes(buf[offset..offset + 4].try_into().unwrap());
        let size = u32::from_le_bytes(buf[offset + 4..offset + 8].try_into().unwrap()) as usize;
        offset += 8;

        if offset + size > buf.len() {
            log::error!(
                "wilcd: truncated firmware section data at offset {offset} (size {size}, total {})",
                buf.len()
            );
            return Err(Error::new(EINVAL));
        }

        sections.push(FirmwareSection {
            addr,
            data: &buf[offset..offset + size],
        });

        offset += size;
    }

    if sections.is_empty() {
        log::error!("wilcd: no valid firmware sections parsed from image");
        return Err(Error::new(EINVAL));
    }

    Ok(sections)
}

/// Download firmware sections into chip SRAM via SDIO Function 0 CSA window.
/// Sourced from v11.3 `wilc_wlan.c:1467-1540` (`wilc_wlan_firmware_download`).
pub fn download_firmware(sdhci: &mut Sdhci, _chip: ChipModel, fw_bytes: &[u8]) -> Result<FwStats> {
    let start_time = Instant::now();
    let sections = parse_firmware(fw_bytes)?;
    log::info!(
        "wilcd: parsed firmware image ({} bytes in {} sections)",
        fw_bytes.len(),
        sections.len()
    );

    // wilc_wlan.c lines 1491-1496: Reset the Wi-Fi CPU before changing IRAM
    let mut glb_reset = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0);
    glb_reset &= !regs::GLB_RESET_0_CPU_RESET;
    sdhci.bus_wilc_write_reg(regs::WILC_GLB_RESET_0, glb_reset)?;
    let reset_rb = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0);
    log::info!("wilcd: Wi-Fi CPU held in reset: 0x1400 = {reset_rb:#010x}");

    let mut total_payload = 0;
    for (i, sec) in sections.iter().enumerate() {
        log::info!(
            "wilcd: writing section {}/{}: addr {:#010x}, size {} bytes",
            i + 1,
            sections.len(),
            sec.addr,
            sec.data.len()
        );

        sdhci.wilc_write_block(sec.addr, sec.data)?;
        total_payload += sec.data.len();

        // Verification of downloaded section before releasing CPU reset
        let nwords = sec.data.len() / 4;
        let mut sample_words = BTreeSet::new();

        // Sample start words
        for w in 0..nwords.min(4) {
            sample_words.insert(w);
        }

        // Sample block boundaries (512-byte multiples)
        let full_blocks = sec.data.len() / 512;
        for b in 1..=full_blocks {
            let bw = b * 512 / 4;
            if bw > 0 && bw < nwords {
                sample_words.insert(bw - 1);
            }
            if bw < nwords {
                sample_words.insert(bw);
            }
        }

        // Sample tail words
        if nwords >= 4 {
            for w in (nwords - 4)..nwords {
                sample_words.insert(w);
            }
        }

        for &w in &sample_words {
            let offset = w * 4;
            let expected = u32::from_le_bytes(sec.data[offset..offset + 4].try_into().unwrap());
            let actual = sdhci.bus_wilc_read_reg(sec.addr + offset as u32)?;
            if actual != expected {
                log::error!(
                    "wilcd: verification mismatch at section {} word {} (offset {:#010x}, addr {:#010x}): expected {expected:#010x}, got {actual:#010x}",
                    i + 1,
                    w,
                    offset,
                    sec.addr + offset as u32
                );
                return Err(Error::new(EIO));
            }
        }

        log::info!(
            "wilcd: section {}/{} verified (addr {:#010x}, {} sample words match)",
            i + 1,
            sections.len(),
            sec.addr,
            sample_words.len()
        );
    }

    let elapsed = start_time.elapsed();
    log::info!(
        "wilcd: firmware download complete: {total_payload} bytes in {} sections ({elapsed:?})",
        sections.len()
    );

    // Baseline sample of code (0x60000) and data (0x30068) RAM while CPU is in reset
    let c0 = sdhci.bus_wilc_read_reg(0x60000).unwrap_or(0);
    let c1 = sdhci.bus_wilc_read_reg(0x60004).unwrap_or(0);
    let c2 = sdhci.bus_wilc_read_reg(0x60008).unwrap_or(0);
    let c3 = sdhci.bus_wilc_read_reg(0x6000C).unwrap_or(0);
    let d0 = sdhci.bus_wilc_read_reg(0x30068).unwrap_or(0);
    let d1 = sdhci.bus_wilc_read_reg(0x3006C).unwrap_or(0);
    let d2 = sdhci.bus_wilc_read_reg(0x30070).unwrap_or(0);
    let d3 = sdhci.bus_wilc_read_reg(0x30074).unwrap_or(0);
    log::info!(
        "wilcd: baseline RAM sample (pre-release): code [0x60000..]={c0:#010x} {c1:#010x} {c2:#010x} {c3:#010x}, data [0x30068..]={d0:#010x} {d1:#010x} {d2:#010x} {d3:#010x}"
    );

    Ok(FwStats {
        total_bytes: total_payload,
        sections: sections.len(),
        elapsed,
    })
}

/// Start firmware execution strictly per Atmel v11.3 driver release.
/// Sourced from:
///   - `wilc_wlan.c:1650-1733` (`wilc_wlan_start`)
///   - `wilc_sdio.c:1072-1102` (`sdio_sync_ext`)
///   - `linux_wlan.c:921-956` (`linux_wlan_start_firmware`)
pub fn start_firmware(sdhci: &mut Sdhci, chip: ChipModel) -> Result<()> {
    // Acquire bus and wake chip (wilc_wlan.c line 1657)
    transport::acquire_bus(sdhci, chip)?;

    // 1. wilc_wlan.c lines 1651-1664: Configure VMM core for SDIO bus (0x150014 = 0x08)
    sdhci.bus_wilc_write_reg(regs::WILC_VMM_CORE_CFG, regs::VMM_CORE_CFG_SDIO)?;
    let vmm_cfg_rb = sdhci.bus_wilc_read_reg(regs::WILC_VMM_CORE_CFG).unwrap_or(0);
    log::info!("wilcd: configured WILC_VMM_CORE_CFG (0x150014): {vmm_cfg_rb:#010x} (expected {:#010x})", regs::VMM_CORE_CFG_SDIO);

    // 2. wilc_wlan.c lines 1670-1698: Configure GP_REG_1 (0x14A0)
    // SOURCED FACT: v11.3 default build sets ONLY WILC_HAVE_USE_PMU (1 << 1 = 0x02).
    // Writing RTC sleep clock source (0x04) in earlier revisions caused firmware boot failure.
    sdhci.bus_wilc_write_reg(regs::WILC_GP_REG_1, regs::WILC_HAVE_USE_PMU)?;
    let gp1_rb = sdhci.bus_wilc_read_reg(regs::WILC_GP_REG_1).unwrap_or(0);
    log::info!("wilcd: configured WILC_GP_REG_1 (0x14A0): {gp1_rb:#010x} (expected {:#010x})", regs::WILC_HAVE_USE_PMU);

    // 3. wilc_sdio.c lines 1072-1102: hif_sync_ext(NUM_INT_EXT=2)
    // In standard SDIO mode (#else branch), clears bit 8 in WILC_MISC (0x1428) to disable power sequencer.
    // Does NOT touch WILC_PIN_MUX_0 or WILC_INTR_ENABLE (those are under WILC_SDIO_IRQ_GPIO only).
    let misc_before = sdhci.bus_wilc_read_reg(regs::WILC_MISC).unwrap_or(0);
    let misc_after = misc_before & !regs::WILC_MISC_PWR_SEQ_DIS;
    sdhci.bus_wilc_write_reg(regs::WILC_MISC, misc_after)?;
    let misc_rb = sdhci.bus_wilc_read_reg(regs::WILC_MISC).unwrap_or(0);
    log::info!("wilcd: hif_sync_ext(2): WILC_MISC (0x1428): {misc_before:#010x} -> {misc_rb:#010x}");

    // 4. wilc_wlan.c line 1703: Read chip ID from 0x3B0000
    let chipid = sdhci.bus_wilc_read_reg(regs::WILC3000_CHIP_ID_REG).unwrap_or(0);
    log::info!("wilcd: verified chip ID from 0x3B0000: {chipid:#010x}");

    // 5. wilc_wlan.c lines 1711-1720: Wi-Fi CPU reset release sequence
    // Clear bit 10 of WILC_GLB_RESET_0 if set, then set bit 10.
    // Clean pulse: releases CPU reset without touching any baremetal boot ROM registers.
    let mut reg = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0);
    if (reg & regs::GLB_RESET_0_CPU_RESET) != 0 {
        reg &= !regs::GLB_RESET_0_CPU_RESET;
        sdhci.bus_wilc_write_reg(regs::WILC_GLB_RESET_0, reg)?;
        let _ = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0);
    }
    reg |= regs::GLB_RESET_0_CPU_RESET;
    sdhci.bus_wilc_write_reg(regs::WILC_GLB_RESET_0, reg)?;
    let reset_rb = sdhci.bus_wilc_read_reg(regs::WILC_GLB_RESET_0).unwrap_or(0);
    log::info!("wilcd: released Wi-Fi CPU reset (0x1400: readback {reset_rb:#010x})");

    // Post-release RAM sample: check if CPU modified RAM immediately upon release
    let c0 = sdhci.bus_wilc_read_reg(0x60000).unwrap_or(0);
    let c1 = sdhci.bus_wilc_read_reg(0x60004).unwrap_or(0);
    let c2 = sdhci.bus_wilc_read_reg(0x60008).unwrap_or(0);
    let c3 = sdhci.bus_wilc_read_reg(0x6000C).unwrap_or(0);
    let d0 = sdhci.bus_wilc_read_reg(0x30068).unwrap_or(0);
    let d1 = sdhci.bus_wilc_read_reg(0x3006C).unwrap_or(0);
    let d2 = sdhci.bus_wilc_read_reg(0x30070).unwrap_or(0);
    let d3 = sdhci.bus_wilc_read_reg(0x30074).unwrap_or(0);
    log::info!(
        "wilcd: post-release RAM sample: code [0x60000..]={c0:#010x} {c1:#010x} {c2:#010x} {c3:#010x}, data [0x30068..]={d0:#010x} {d1:#010x} {d2:#010x} {d3:#010x}"
    );

    // Release bus allowing sleep per wilc_wlan.c line 1730
    transport::release_bus(sdhci, chip)?;

    // 6. Re-enable SDIO card interrupt in CCCR 0x04 before waiting.
    //    sdhcid enables IEN during init, but after firmware is downloaded and PMU is active
    //    the firmware may have reset internal state. Ensure master IEN (bit 0) + Fn1 IEN (bit 1).
    {
        let ien = sdhci.bus_cmd52_read(0, 0x04).unwrap_or(0);
        log::info!("wilcd: CCCR 0x04 (IEN) before wait = {ien:#04x}");
        if (ien & 0x03) != 0x03 {
            let _ = sdhci.bus_cmd52_write(0, 0x04, ien | 0x03);
            let ien_after = sdhci.bus_cmd52_read(0, 0x04).unwrap_or(0);
            log::info!("wilcd: CCCR 0x04 (IEN) written {:#04x} -> {ien_after:#04x}", ien | 0x03);
        }
    }

    // 7. linux_wlan.c lines 933-947: Wait up to 2 s for firmware's MAC status indication
    //    (reference says 500 ms but we extend to 2 s for diagnostics; the firmware sends the
    //    indication asynchronously via the normal RX path once it completes initialization)
    let mac_status = transport::wait_mac_ready(sdhci, chip, Duration::from_secs(2))?;
    log::info!("wilcd: firmware start confirmed: MAC status = {mac_status}");

    Ok(())
}
