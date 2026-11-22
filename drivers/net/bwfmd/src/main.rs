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

//! Broadcom FullMAC SDIO Wi-Fi driver daemon for Raspberry Pi 4 (BCM43455).
//!
//! Milestones M1 & M2:
//! - M1: SDIO bring-up, F1 backplane window access, chip identification, EROM scan, ALP clock.
//! - M2: ARM CR4 halt, RAM sizing, firmware & NVRAM download, CR4 startup, HT clock, F2 enable,
//!       SDPCM/BCDC control channel, CLM blob upload, firmware version & MAC address query.

use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;
use std::thread;
use std::time::{Duration, Instant};

use dt_interface::{DtDevice, Tree};
use sdhcid::sdhci::{IrqWait, Sdhci};
use syscall::{Error, Result, EIO, ETIMEDOUT};

mod bcdc;
mod chip;
mod nvram;
mod sdpcm;

use chip::{
    Backplane, BWFM_AGENT_CORE_CHIPCOMMON, BWFM_AGENT_CORE_SDIO_DEV,
    BWFM_SDPCMD_HOSTINTMASK, BWFM_SDPCMD_INTSTATUS, BWFM_SDPCMD_TOHOSTMAILBOXDATA,
    BWFM_SDPCMD_TOSBMAILBOXDATA, SDPCMD_INTSTATUS_CHIPACTIVE, SDPCMD_INTSTATUS_HMB_SW_MASK,
};

/// Find firmware file (.bin, .txt, .clm_blob) across standard search paths.
fn find_firmware_file(filename: &str) -> Option<PathBuf> {
    let candidates = [
        format!("/usr/lib/firmware/brcm/{filename}"),
        format!("/lib/firmware/brcm/{filename}"),
        format!("/scheme/initfs/lib/firmware/{filename}"),
        format!("/scheme/initfs/lib/firmware/brcm/{filename}"),
        format!("/usr/lib/firmware/{filename}"),
    ];

    for path in &candidates {
        let p = Path::new(path);
        if p.exists() {
            return Some(p.to_path_buf());
        }
    }
    None
}

/// Poll the SDIO device core INTSTATUS register.
/// Acknowledges any active HMB SW interrupt bits by writing them back.
/// Returns (raw intstat, has_frame).
fn poll_sdio_intstatus(
    bp: &mut Backplane,
    sdhci: &mut Sdhci,
    sdio_dev_base: u32,
) -> (u32, bool) {
    let intstat = bp
        .read_reg32(sdhci, sdio_dev_base + BWFM_SDPCMD_INTSTATUS)
        .unwrap_or(0);
    let active = intstat & (SDPCMD_INTSTATUS_HMB_SW_MASK | SDPCMD_INTSTATUS_CHIPACTIVE);
    if active != 0 {
        let _ = bp.write_reg32(sdhci, sdio_dev_base + BWFM_SDPCMD_INTSTATUS, active);
    }
    let has_frame = (intstat & SDPCMD_INTSTATUS_HMB_SW_MASK) != 0;
    (intstat, has_frame)
}

/// Send a BCDC control command over SDPCM on Function 2 and return the response payload.
fn bcdc_transceive(
    sdhci: &mut Sdhci,
    cc_base: u32,
    tx_seq: &mut u8,
    msg: &[u8],
    mut event_sink: Option<&mut Vec<Vec<u8>>>,
) -> Result<Vec<u8>> {
    let frame = sdpcm::pack_control_frame(*tx_seq, msg);
    *tx_seq = tx_seq.wrapping_add(1);

    // Send control frame on Function 2 (FIFO address from ChipCommon base)
    sdhci.cmd53_write(2, cc_base, false, &frame)?;

    // Wait and read response frame
    let mut rx_buf = vec![0u8; 1536];
    for _ in 0..100 {
        thread::sleep(Duration::from_millis(5));
        match sdhci.cmd53_read(2, cc_base, false, &mut rx_buf) {
            Ok(()) => {
                if let Ok((chan, _seq, payload)) = sdpcm::unpack_frame(&rx_buf) {
                    if chan == sdpcm::SDPCM_CHANNEL_CONTROL {
                        let (status, data) = bcdc::parse_dcmd_response(&payload)
                            .map_err(|e| {
                                log::warn!("bwfmd: BCDC parse error: {e}");
                                Error::new(EIO)
                            })?;
                        if status != 0 {
                            log::warn!("bwfmd: BCDC dcmd returned error status {status}");
                            return Err(Error::new(EIO));
                        }
                        return Ok(data);
                    } else if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                        if let Some(sink) = event_sink.as_mut() {
                            sink.push(payload);
                        }
                    }
                }
            }
            Err(e) => {
                log::debug!("bwfmd: waiting for BCDC response: {e}");
            }
        }
    }

    log::error!("bwfmd: timeout waiting for BCDC response");
    Err(Error::new(ETIMEDOUT))
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("net", "bwfm", "bwfmd", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("bwfmd: not started by hwd (no HWD_DT_PATH)");
    log::info!("bwfmd: starting Broadcom Wi-Fi driver for {}", device.path);

    // Ensure PIO mode is used for BCM2835 SDHCI
    unsafe { env::set_var("SDHCI_PIO", "1") };

    let dt_clock = dt_interface::read_dtb().ok().and_then(|dtb| {
        let tree = Tree::parse(&dtb).ok()?;
        let node = tree.find_path(&device.path)?;
        tree.prop_u32(node, "clock-frequency")
    });

    let base = unsafe { device.map_reg(0) }.expect("bwfmd: failed to map registers");
    // GIC SPI 126 is shared with emmc2 (root SD) and devicetree IRQs are
    // exclusive: leave it to the root card and poll (see sdhcid main.rs).
    let irq: Option<IrqWait> = None;
    log::info!("bwfmd: {}: polling (interrupt line shared with emmc2)", device.path);

    // =========================================================================
    // MILESTONE 1: SDIO Bring-up and Chip Identification
    // =========================================================================
    log::info!("bwfmd: [M1] Initializing SDIO controller and card...");
    let mut sdhci = match Sdhci::init_sdio(base, dt_clock, irq) {
        Ok(s) => s,
        Err(err) => {
            log::error!("bwfmd: init_sdio failed: {err}");
            daemon.ready();
            process::exit(1);
        }
    };

    // =========================================================================
    // DIAGNOSTIC (Suspect 4): Test CMD53 byte read on Function 0 (CCCR 0x00, 4 bytes)
    // =========================================================================
    log::info!("bwfmd: [DIAG] Step 1: Testing CMD53 byte read on Function 0 (CCCR 0x00, 4 bytes)...");
    let mut cccr_buf = [0u8; 4];
    match sdhci.cmd53_read(0, 0x00, true, &mut cccr_buf) {
        Ok(()) => {
            log::info!(
                "bwfmd: [DIAG] CMD53 on Function 0 SUCCEEDED: {:02x?} (CCCR rev={:#x}, SD rev={:#x}, IOE={:#x}, IOR={:#x})",
                cccr_buf,
                cccr_buf[0],
                cccr_buf[1],
                cccr_buf[2],
                cccr_buf[3]
            );
        }
        Err(err) => {
            log::error!("bwfmd: [DIAG] CMD53 on Function 0 FAILED: {err}");
        }
    }

    let mut bp = Backplane::new();

    // =========================================================================
    // DIAGNOSTIC (Suspect 2): Verify Function 1 ready state (CCCR 0x02/0x03)
    // =========================================================================
    let io_en = sdhci.cmd52_read(0, 0x02).unwrap_or(0xFF);
    let io_rdy = sdhci.cmd52_read(0, 0x03).unwrap_or(0xFF);
    log::info!("bwfmd: [M1] Function status before ALP request: IOEx (0x02)={io_en:#04x}, IORx (0x03)={io_rdy:#04x}");

    // Request ALP clock
    log::info!("bwfmd: [M1] Requesting ALP clock...");
    if let Err(err) = bp.request_alp_clock(&mut sdhci) {
        log::error!("bwfmd: failed to obtain ALP clock: {err}");
        daemon.ready();
        process::exit(1);
    }

    let io_en_post = sdhci.cmd52_read(0, 0x02).unwrap_or(0xFF);
    let io_rdy_post = sdhci.cmd52_read(0, 0x03).unwrap_or(0xFF);
    log::info!("bwfmd: [M1] Function status after ALP request: IOEx (0x02)={io_en_post:#04x}, IORx (0x03)={io_rdy_post:#04x}");
    if io_rdy_post & (1 << 1) == 0 {
        log::warn!("bwfmd: Function 1 not ready in CCCR 0x03 ({io_rdy_post:#04x})! Waiting up to 1s...");
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(1) {
            let rdy = sdhci.cmd52_read(0, 0x03).unwrap_or(0xFF);
            if rdy & (1 << 1) != 0 {
                log::info!("bwfmd: Function 1 became ready (IORx={rdy:#04x}) in {:?}", start.elapsed());
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
    }

    // =========================================================================
    // DIAGNOSTIC (Rev4 Point 1): SBADDR set_window to 0x18000000
    // =========================================================================
    log::info!("bwfmd: [DIAG] Step 2: Setting SBADDR window to 0x18000000...");
    if let Err(e) = bp.set_window(&mut sdhci, 0x18000000) {
        log::error!("bwfmd: [DIAG] Step 2 set_window failed: {e}");
    }

    // =========================================================================
    // DIAGNOSTIC (Rev4 Point 3): Test CMD52 byte reads of Chip ID (0x0000 vs 0x8000)
    // =========================================================================
    log::info!("bwfmd: [DIAG] Step 4: Testing CMD52 byte reads on Function 1 at 0x0000 and 0x8000...");
    let c52_0 = [
        sdhci.cmd52_read(1, 0x0000).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x0001).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x0002).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x0003).unwrap_or(0xff),
    ];
    let c52_8k = [
        sdhci.cmd52_read(1, 0x8000).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x8001).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x8002).unwrap_or(0xff),
        sdhci.cmd52_read(1, 0x8003).unwrap_or(0xff),
    ];
    let val_0 = u32::from_le_bytes(c52_0);
    let val_8k = u32::from_le_bytes(c52_8k);
    log::info!(
        "bwfmd: [DIAG] CMD52 @0x0000: {:02x?} (val={val_0:#010x}, id={:#06x}), @0x8000: {:02x?} (val={val_8k:#010x}, id={:#06x})",
        c52_0, (val_0 & 0xffff) as u16,
        c52_8k, (val_8k & 0xffff) as u16
    );

    // =========================================================================
    // DIAGNOSTIC (Rev4 Point 5): Test CMD53 block-mode read on Function 1 (0x8000, 64 bytes)
    // =========================================================================
    log::info!("bwfmd: [DIAG] Step 5: Testing CMD53 block read on Function 1 (0x8000, 1 block = 64 bytes)...");
    let mut block_buf = vec![0u8; 64];
    match sdhci.cmd53_read(1, 0x8000, true, &mut block_buf) {
        Ok(()) => {
            let sig = u32::from_le_bytes([block_buf[0], block_buf[1], block_buf[2], block_buf[3]]);
            log::info!(
                "bwfmd: [DIAG] CMD53 block read on Function 1 SUCCEEDED: 1st word = {sig:#010x} (Chip ID {:#06x}, Rev {})",
                (sig & 0xffff) as u16,
                ((sig >> 16) & 0xf) as u8
            );
            log::info!("bwfmd: [DIAG] 64-byte block dump (first 16 bytes): {:02x?}", &block_buf[..16]);
        }
        Err(err) => {
            log::error!("bwfmd: [DIAG] CMD53 block read on Function 1 FAILED: {err}");
        }
    }

    // =========================================================================
    // DIAGNOSTIC (Rev4 Point 2): Test CMD53 byte read on Function 1 at 0x0000 (no 0x8000 flag, 4 bytes)
    // =========================================================================
    log::info!("bwfmd: [DIAG] Step 6: Testing CMD53 byte read on Function 1 at 0x0000 (no 0x8000 flag, 4 bytes)...");
    let mut no_flag_buf = [0u8; 4];
    match sdhci.cmd53_read(1, 0x0000, true, &mut no_flag_buf) {
        Ok(()) => {
            let sig = u32::from_le_bytes(no_flag_buf);
            log::info!(
                "bwfmd: [DIAG] CMD53 byte read @0x0000 SUCCEEDED: {sig:#010x} (Chip ID {:#06x})",
                (sig & 0xffff) as u16
            );
        }
        Err(err) => {
            log::error!("bwfmd: [DIAG] CMD53 byte read @0x0000 FAILED: {err}");
        }
    }

    // Read chip ID and scan EROM table
    log::info!("bwfmd: [M1] Scanning EROM table and identifying chip...");
    if let Err(err) = bp.scan_erom(&mut sdhci) {
        log::error!("bwfmd: EROM scan failed: {err}");
        daemon.ready();
        process::exit(1);
    }

    log::info!(
        "bwfmd: [M1] Chip ID {:#06x} Rev {}, {} cores discovered",
        bp.chip_id,
        bp.chip_rev,
        bp.cores.len()
    );

    let cc_core = match bp.get_core(BWFM_AGENT_CORE_CHIPCOMMON) {
        Some(c) => c,
        None => {
            log::error!("bwfmd: ChipCommon core not found");
            daemon.ready();
            process::exit(1);
        }
    };

    log::info!("bwfmd: M1 complete");

    // Report readiness to initfs daemon manager before waiting for rootfs firmware files
    daemon.ready();

    // =========================================================================
    // MILESTONE 2: Firmware Download, Execution, and Verification
    // =========================================================================
    log::info!("bwfmd: [M2] Locating firmware files...");

    // Wait up to 60 seconds for firmware files if booting early from initfs
    let mut bin_path = None;
    let mut txt_path = None;
    let mut clm_path = None;

    for _ in 0..60 {
        bin_path = find_firmware_file("brcmfmac43455-sdio.bin");
        txt_path = find_firmware_file("brcmfmac43455-sdio.txt");
        clm_path = find_firmware_file("brcmfmac43455-sdio.clm_blob");

        if bin_path.is_some() && txt_path.is_some() && clm_path.is_some() {
            break;
        }
        thread::sleep(Duration::from_secs(1));
    }

    let bin_path = match bin_path {
        Some(p) => p,
        None => {
            log::error!("bwfmd: firmware binary brcmfmac43455-sdio.bin not found");
            process::exit(1);
        }
    };
    let txt_path = match txt_path {
        Some(p) => p,
        None => {
            log::error!("bwfmd: NVRAM text file brcmfmac43455-sdio.txt not found");
            process::exit(1);
        }
    };
    let clm_path = match clm_path {
        Some(p) => p,
        None => {
            log::error!("bwfmd: CLM blob file brcmfmac43455-sdio.clm_blob not found");
            process::exit(1);
        }
    };

    log::info!("bwfmd: [M2] Firmware binary: {}", bin_path.display());
    log::info!("bwfmd: [M2] NVRAM file:       {}", txt_path.display());
    log::info!("bwfmd: [M2] CLM blob:        {}", clm_path.display());

    let bin_data = match fs::read(&bin_path) {
        Ok(d) => d,
        Err(err) => {
            log::error!("bwfmd: failed to read {}: {err}", bin_path.display());
            process::exit(1);
        }
    };
    let txt_data = match fs::read(&txt_path) {
        Ok(d) => d,
        Err(err) => {
            log::error!("bwfmd: failed to read {}: {err}", txt_path.display());
            process::exit(1);
        }
    };
    let clm_data = match fs::read(&clm_path) {
        Ok(d) => d,
        Err(err) => {
            log::error!("bwfmd: failed to read {}: {err}", clm_path.display());
            process::exit(1);
        }
    };

    // Halt ARM CR4 core and calculate RAM size
    if let Err(err) = bp.halt_cr4_and_size_ram(&mut sdhci) {
        log::error!("bwfmd: failed to halt CR4 and size RAM: {err}");
        process::exit(1);
    }

    // Download firmware binary to RAM
    log::info!("bwfmd: [M2] Downloading firmware ({} bytes) to RAM {:#010x}...", bin_data.len(), bp.rambase);
    if let Err(err) = bp.write_mem(&mut sdhci, bp.rambase, &bin_data) {
        log::error!("bwfmd: firmware download failed: {err}");
        process::exit(1);
    }

    // Verify firmware download with samples
    log::info!("bwfmd: [M2] Verifying firmware download samples...");
    let mut fw_start = [0u8; 16];
    if let Err(err) = bp.read_mem(&mut sdhci, bp.rambase, &mut fw_start) {
        log::error!("bwfmd: failed to read back firmware start sample: {err}");
        process::exit(1);
    }
    log::info!(
        "bwfmd: [M2] FW sample start @{:#010x}: read {:02x?} (expected {:02x?})",
        bp.rambase,
        fw_start,
        &bin_data[..16]
    );
    if fw_start != bin_data[..16] {
        log::error!("bwfmd: firmware start verification failed!");
        process::exit(1);
    }

    if bin_data.len() > 0x10010 {
        let mid_addr = bp.rambase + 0x10000;
        let mut fw_mid = [0u8; 16];
        if let Err(err) = bp.read_mem(&mut sdhci, mid_addr, &mut fw_mid) {
            log::error!("bwfmd: failed to read back firmware mid sample: {err}");
            process::exit(1);
        }
        log::info!(
            "bwfmd: [M2] FW sample mid @{mid_addr:#010x}: read {:02x?} (expected {:02x?})",
            fw_mid,
            &bin_data[0x10000..0x10010]
        );
        if fw_mid != bin_data[0x10000..0x10010] {
            log::error!("bwfmd: firmware mid verification failed!");
            process::exit(1);
        }
    }

    let end_offset = (bin_data.len() - 16) & !3;
    let end_addr = bp.rambase + end_offset as u32;
    let mut fw_end = [0u8; 16];
    if let Err(err) = bp.read_mem(&mut sdhci, end_addr, &mut fw_end) {
        log::error!("bwfmd: failed to read back firmware end sample: {err}");
        process::exit(1);
    }
    log::info!(
        "bwfmd: [M2] FW sample end @{end_addr:#010x}: read {:02x?} (expected {:02x?})",
        fw_end,
        &bin_data[end_offset..end_offset + 16]
    );
    if fw_end != bin_data[end_offset..end_offset + 16] {
        log::error!("bwfmd: firmware end verification failed!");
        process::exit(1);
    }
    log::info!("bwfmd: [M2] Firmware download verified (all samples match)");

    // Convert and download NVRAM to top of RAM
    let nvram_bin = nvram::nvram_convert(&txt_data);
    let nvram_addr = (bp.rambase + bp.ramsize as u32).saturating_sub(nvram_bin.len() as u32);
    log::info!(
        "bwfmd: [M2] Downloading NVRAM ({} bytes converted) to RAM {:#010x}...",
        nvram_bin.len(),
        nvram_addr
    );
    if let Err(err) = bp.write_mem(&mut sdhci, nvram_addr, &nvram_bin) {
        log::error!("bwfmd: NVRAM download failed: {err}");
        process::exit(1);
    }

    // Verify NVRAM download and length token
    log::info!("bwfmd: [M2] Verifying NVRAM download and length token...");
    let mut nv_start = [0u8; 16];
    if let Err(err) = bp.read_mem(&mut sdhci, nvram_addr, &mut nv_start) {
        log::error!("bwfmd: failed to read back NVRAM start sample: {err}");
        process::exit(1);
    }
    log::info!(
        "bwfmd: [M2] NVRAM sample start @{nvram_addr:#010x}: read {:02x?} (expected {:02x?})",
        nv_start,
        &nvram_bin[..16]
    );
    if nv_start != nvram_bin[..16] {
        log::error!("bwfmd: NVRAM start verification failed!");
        process::exit(1);
    }

    let token_addr = nvram_addr + nvram_bin.len() as u32 - 4;
    let mut token_buf = [0u8; 4];
    if let Err(err) = bp.read_mem(&mut sdhci, token_addr, &mut token_buf) {
        log::error!("bwfmd: failed to read back NVRAM length token: {err}");
        process::exit(1);
    }
    let read_token = u32::from_le_bytes(token_buf);
    let exp_token = u32::from_le_bytes(nvram_bin[nvram_bin.len() - 4..].try_into().unwrap());
    log::info!(
        "bwfmd: [M2] NVRAM token @{token_addr:#010x}: read {read_token:#010x} (expected {exp_token:#010x})"
    );
    if read_token != exp_token {
        log::error!("bwfmd: NVRAM token verification failed!");
        process::exit(1);
    }
    log::info!("bwfmd: [M2] NVRAM download verified (token matched)");

    // Extract reset vector from the first 4 bytes of the firmware binary
    let rstvec = if bin_data.len() >= 4 {
        u32::from_le_bytes(bin_data[0..4].try_into().unwrap())
    } else {
        0
    };

    // Kickstart CR4 core (writes rstvec to RAM address 0, verifies readback, unhalts CR4)
    log::info!("bwfmd: [M2] Starting ARM CR4 core (rstvec={rstvec:#010x})...");
    if let Err(err) = bp.start_cr4(&mut sdhci, rstvec) {
        log::error!("bwfmd: failed to start ARM CR4 core: {err}");
        process::exit(1);
    }

    // Inspect initial SDIO device core mailbox and interrupt state
    if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
        let intstat = bp.read_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_INTSTATUS).unwrap_or(0);
        let tohost = bp.read_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_TOHOSTMAILBOXDATA).unwrap_or(0);
        log::info!("bwfmd: [M2] SDIO dev status after CR4 kickstart: INTSTATUS={intstat:#010x}, TOHOSTMAILBOX={tohost:#010x}");
    }

    // Request HT clock
    log::info!("bwfmd: [M2] Requesting HT clock...");
    if let Err(err) = bp.request_ht_clock(&mut sdhci) {
        log::error!("bwfmd: failed to obtain HT clock: {err}");
        if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
            let intstat = bp.read_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_INTSTATUS).unwrap_or(0);
            let tohost = bp.read_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_TOHOSTMAILBOXDATA).unwrap_or(0);
            log::error!("bwfmd: [DIAG] SDIO dev on HT fail: INTSTATUS={intstat:#010x}, TOHOSTMAILBOX={tohost:#010x}");
        }
        process::exit(1);
    }

    // Write protocol version 4 to SDIO device core mailbox (matching OpenBSD bwfm_sdio_attach)
    if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
        let proto_ver_token = 4u32 << 16;
        log::info!("bwfmd: [M2] Writing SDPCM mailbox version 4 ({proto_ver_token:#010x}) to core {:#010x}...", sdio_dev.base);
        if let Err(err) = bp.write_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_TOSBMAILBOXDATA, proto_ver_token) {
            log::warn!("bwfmd: mailbox write failed: {err}");
        }
    }

    // Enable Function 2
    log::info!("bwfmd: [M2] Enabling Function 2 (WLAN data)...");
    let f2_en = sdhci.cmd52_read(0, 0x02).unwrap_or(0);
    if let Err(err) = sdhci.cmd52_write(0, 0x02, f2_en | (1 << 2)) {
        log::error!("bwfmd: failed to enable Function 2: {err}");
        process::exit(1);
    }

    let f2_start = std::time::Instant::now();
    loop {
        let ready = sdhci.cmd52_read(0, 0x03).unwrap_or(0);
        if ready & (1 << 2) != 0 {
            log::info!("bwfmd: [M2] Function 2 ready (CCCR 0x03={ready:#04x})");
            break;
        }
        if f2_start.elapsed() > Duration::from_secs(2) {
            log::error!("bwfmd: timeout waiting for Function 2 ready");
            process::exit(1);
        }
        thread::sleep(Duration::from_millis(10));
    }

    // Configure SDIO core host interrupt mask (matching OpenBSD bwfm_sdio_attach)
    if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
        let intmask = SDPCMD_INTSTATUS_HMB_SW_MASK | SDPCMD_INTSTATUS_CHIPACTIVE;
        log::info!("bwfmd: [M2] Configuring SDIO core HOSTINTMASK = {intmask:#010x}...");
        if let Err(err) = bp.write_reg32(&mut sdhci, sdio_dev.base + BWFM_SDPCMD_HOSTINTMASK, intmask) {
            log::warn!("bwfmd: failed to write HOSTINTMASK: {err}");
        }
    }

    // Set watermark on Function 1 (matching OpenBSD bwfm_sdio_attach)
    let _ = sdhci.cmd52_write(1, 0x10008, 8);

    // Read shared structure pointer at top of RAM (rambase + ramsize - 4)
    let shaddr = bp.rambase + bp.ramsize as u32 - 4;
    let mut shaddr_buf = [0u8; 4];
    if let Ok(()) = bp.read_mem(&mut sdhci, shaddr, &mut shaddr_buf) {
        let sh_ptr = u32::from_le_bytes(shaddr_buf);
        log::info!("bwfmd: [M2] Shared structure pointer @{shaddr:#010x} = {sh_ptr:#010x}");
    }

    // Setup SDPCM/BCDC control communication
    let mut tx_seq = 0u8;
    let mut reqid = 1u16;

    // Upload CLM blob in chunks
    log::info!("bwfmd: [M2] Uploading CLM blob ({} bytes)...", clm_data.len());
    let mut clm_off = 0;
    let clm_total = clm_data.len();
    while clm_off < clm_total {
        let chunk_len = (clm_total - clm_off).min(bcdc::BWFM_DLOAD_MAX_LEN);
        let chunk = &clm_data[clm_off..clm_off + chunk_len];
        let is_first = clm_off == 0;
        let is_last = clm_off + chunk_len == clm_total;

        let clm_msg = bcdc::create_clmload_chunk(reqid, chunk, is_first, is_last);
        reqid = reqid.wrapping_add(1);

        if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &clm_msg, None) {
            log::error!("bwfmd: clmload chunk at offset {clm_off} failed: {err}");
            process::exit(1);
        }

        clm_off += chunk_len;
    }
    log::info!("bwfmd: [M2] CLM blob uploaded successfully ({clm_total} bytes)");

    // Query firmware version
    let ver_req = bcdc::create_iovar_get("ver", reqid, 256);
    reqid = reqid.wrapping_add(1);
    match bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &ver_req, None) {
        Ok(ver_data) => {
            let ver_str = String::from_utf8_lossy(&ver_data);
            let cleaned = ver_str.trim_matches(char::from(0)).trim();
            log::info!("bwfmd: firmware version: {cleaned}");
        }
        Err(err) => {
            log::warn!("bwfmd: failed to query firmware version: {err}");
        }
    }

    // Query MAC address
    let mac_req = bcdc::create_iovar_get("cur_etheraddr", reqid, 6);
    match bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mac_req, None) {
        Ok(mac_data) if mac_data.len() >= 6 => {
            log::info!(
                "bwfmd: MAC address: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                mac_data[0], mac_data[1], mac_data[2], mac_data[3], mac_data[4], mac_data[5]
            );
        }
        Ok(_) => {
            log::warn!("bwfmd: cur_etheraddr response was too short");
        }
        Err(err) => {
            log::warn!("bwfmd: failed to query cur_etheraddr: {err}");
        }
    }

    log::info!("bwfmd: M2 complete");

    // =========================================================================
    // MILESTONE 3: Broadcom Wi-Fi Scan (escan)
    // =========================================================================
    log::info!("bwfmd: [M3] Initializing firmware for scan...");

    let mut early_events: Vec<Vec<u8>> = Vec::new();

    // 1. Disable MPC (Minimum Power Consumption) to keep radio awake during scan
    log::info!("bwfmd: [M3] Disabling MPC (mpc=0)...");
    let mpc_req = bcdc::create_iovar_set_u32("mpc", reqid, 0);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mpc_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set mpc=0: {err}");
    }

    // 2. Disable TX glomming
    log::info!("bwfmd: [M3] Disabling TX glomming (bus:txglom=0)...");
    let txglom_req = bcdc::create_iovar_set_u32("bus:txglom", reqid, 0);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &txglom_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set bus:txglom=0: {err}");
    }

    // 3. Set event mask to enable ESCAN_RESULT (69) and standard events
    log::info!("bwfmd: [M3] Setting event mask for escan results...");
    let evmask = bcdc::build_event_mask(&[
        bcdc::BWFM_E_IF,
        bcdc::BWFM_E_LINK,
        bcdc::BWFM_E_AUTH,
        bcdc::BWFM_E_ASSOC,
        bcdc::BWFM_E_DEAUTH,
        bcdc::BWFM_E_DISASSOC,
        bcdc::BWFM_E_EAPOL_MSG,
        bcdc::BWFM_E_ESCAN_RESULT,
    ]);
    let evmask_req = bcdc::create_iovar_set("event_msgs", reqid, &evmask);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &evmask_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set event_msgs: {err}");
    }

    // 4. Configure scan timing and power management
    log::info!("bwfmd: [M3] Configuring scan timing parameters...");
    let scan_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_CHANNEL_TIME, reqid, 40);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &scan_time_req, Some(&mut early_events));

    let unassoc_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_UNASSOC_TIME, reqid, 40);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &unassoc_time_req, Some(&mut early_events));

    let passive_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_PASSIVE_TIME, reqid, 110);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &passive_time_req, Some(&mut early_events));

    let pm_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_PM, reqid, 0); // BWFM_PM_CAM
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &pm_req, Some(&mut early_events));

    // 5. Query and optionally set country
    let country_req = bcdc::create_iovar_get("country", reqid, 16);
    reqid = reqid.wrapping_add(1);
    if let Ok(cdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &country_req, Some(&mut early_events)) {
        let cstr = String::from_utf8_lossy(&cdata);
        let cleaned = cstr.trim_matches(char::from(0)).trim();
        log::info!("bwfmd: [M3] Current country code: {cleaned}");
    }
    if let Ok(target_country) = env::var("BWFM_COUNTRY") {
        log::info!("bwfmd: [M3] Setting country to {target_country}...");
        let country_set_req = bcdc::create_iovar_set("country", reqid, target_country.as_bytes());
        reqid = reqid.wrapping_add(1);
        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &country_set_req, Some(&mut early_events));
    }

    // Optional: enable txbf
    let txbf_req = bcdc::create_iovar_set_u32("txbf", reqid, 1);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &txbf_req, Some(&mut early_events));

    // 6. Bring interface UP
    log::info!("bwfmd: [M3] Bringing interface UP (BWFM_C_UP=0)...");
    let up_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_UP, reqid, 0);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &up_req, Some(&mut early_events)) {
        log::warn!("bwfmd: BWFM_C_UP returned error: {err}");
    }

    let infra_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_INFRA, reqid, 1);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &infra_req, Some(&mut early_events));

    let ap_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_AP, reqid, 0);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &ap_req, Some(&mut early_events));

    thread::sleep(Duration::from_millis(50));

    // 7. Query scan_ver
    let mut scan_ver = 0u32;
    let scan_ver_req = bcdc::create_iovar_get("scan_ver", reqid, 4);
    reqid = reqid.wrapping_add(1);
    if let Ok(vdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &scan_ver_req, Some(&mut early_events)) {
        if vdata.len() >= 4 {
            scan_ver = u32::from_le_bytes(vdata[..4].try_into().unwrap());
            log::info!("bwfmd: [M3] Firmware scan_ver = {scan_ver}");
        }
    }

    // 8. Issue all-channel escan
    let scan_type = match env::var("BWFM_SCAN_TYPE").as_deref() {
        Ok("active") => bcdc::BWFM_SCANTYPE_ACTIVE,
        _ => bcdc::BWFM_SCANTYPE_PASSIVE,
    };
    log::info!(
        "bwfmd: [M3] Initiating all-channel escan (scan_ver={}, scan_type={})...",
        scan_ver,
        if scan_type == bcdc::BWFM_SCANTYPE_ACTIVE { "active" } else { "passive" }
    );

    let escan_bytes: Vec<u8> = if scan_ver == 2 {
        bcdc::BwfmEscanParamsV2::new_all_channel(0x1234, scan_type).to_bytes().to_vec()
    } else {
        bcdc::BwfmEscanParamsV0::new_all_channel(0x1234, scan_type).to_bytes().to_vec()
    };

    let escan_req = bcdc::create_iovar_set("escan", reqid, &escan_bytes);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &escan_req, Some(&mut early_events)) {
        log::error!("bwfmd: failed to issue escan: {err}");
        process::exit(1);
    }
    log::info!("bwfmd: [M3] Escan request accepted, waiting for scan events...");

    // 9. Event reception loop
    let scan_start = Instant::now();
    let scan_timeout = Duration::from_secs(15);
    let mut found_channels = BTreeSet::new();
    let mut network_count = 0usize;
    let mut scan_completed = false;
    let mut rx_buf = vec![0u8; 2048];

    let mut handle_event_payload = |payload: &[u8]| -> bool {
        match bcdc::parse_event_payload(payload) {
            Ok((hdr, body)) => {
                log::debug!(
                    "bwfmd: [M3] Event type={}, status={}, datalen={}",
                    hdr.event_type,
                    hdr.status,
                    hdr.datalen
                );
                if hdr.event_type == bcdc::BWFM_E_ESCAN_RESULT {
                    if hdr.status == bcdc::BWFM_E_STATUS_PARTIAL {
                        match bcdc::parse_escan_channels(body) {
                            Ok(chans) => {
                                let count = chans.len();
                                for ch in chans {
                                    found_channels.insert(ch);
                                    network_count += 1;
                                }
                                log::info!(
                                    "bwfmd: [M3] Escan partial result: {} network(s) in batch (total so far: {})",
                                    count,
                                    network_count
                                );
                            }
                            Err(e) => {
                                log::debug!("bwfmd: parse_escan_channels: {e}");
                            }
                        }
                        false
                    } else if hdr.status == bcdc::BWFM_E_STATUS_SUCCESS {
                        if let Ok(chans) = bcdc::parse_escan_channels(body) {
                            for ch in chans {
                                found_channels.insert(ch);
                                network_count += 1;
                            }
                        }
                        log::info!("bwfmd: [M3] Escan completed (status SUCCESS)");
                        true
                    } else if hdr.status == bcdc::BWFM_E_STATUS_NO_NETWORKS {
                        log::info!("bwfmd: [M3] Escan completed (status NO_NETWORKS)");
                        true
                    } else if hdr.status == bcdc::BWFM_E_STATUS_ABORT {
                        log::warn!("bwfmd: [M3] Escan aborted by card");
                        true
                    } else {
                        log::warn!("bwfmd: [M3] Escan event with status {}", hdr.status);
                        false
                    }
                } else {
                    log::debug!("bwfmd: [M3] Non-scan event type {}", hdr.event_type);
                    false
                }
            }
            Err(e) => {
                log::debug!("bwfmd: parse_event_payload error: {e}");
                false
            }
        }
    };

    // Drain early events buffered during command dispatch
    for ev in early_events {
        if handle_event_payload(&ev) {
            scan_completed = true;
            break;
        }
    }

    // 9. Poll SDIO core INTSTATUS until scan finishes or times out
    let mut idle_poll_count = 0usize;
    while !scan_completed && scan_start.elapsed() < scan_timeout {
        let (intstat, has_frame) = if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
            poll_sdio_intstatus(&mut bp, &mut sdhci, sdio_dev.base)
        } else {
            (0, true)
        };

        if has_frame {
            idle_poll_count = 0;
            log::debug!("bwfmd: [M3] INTSTATUS={intstat:#010x} signals pending frame");
            // Drain all available frames from Function 2 FIFO
            loop {
                match sdhci.cmd53_read(2, cc_core.base, false, &mut rx_buf) {
                    Ok(()) => {
                        match sdpcm::unpack_frame(&rx_buf) {
                            Ok((chan, _seq, payload)) => {
                                if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                                    if handle_event_payload(&payload) {
                                        scan_completed = true;
                                        break;
                                    }
                                }
                                // Drained a frame successfully, check for another
                                continue;
                            }
                            Err(_) => {
                                // No more valid frames in FIFO
                                break;
                            }
                        }
                    }
                    Err(_) => {
                        break;
                    }
                }
            }
        } else {
            idle_poll_count += 1;
            // Every ~100 ms (10 idle polls), do a periodic fallback check on Function 2
            if idle_poll_count >= 10 {
                idle_poll_count = 0;
                match sdhci.cmd53_read(2, cc_core.base, false, &mut rx_buf) {
                    Ok(()) => {
                        if let Ok((chan, _seq, payload)) = sdpcm::unpack_frame(&rx_buf) {
                            if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                                if handle_event_payload(&payload) {
                                    scan_completed = true;
                                    break;
                                }
                            }
                        }
                    }
                    Err(_) => {}
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
    }

    if !scan_completed {
        log::warn!("bwfmd: [M3] Escan timed out after 15s");
    }

    // 10. Privacy rule: Log ONLY network count and channel list
    let channels: Vec<u8> = found_channels.into_iter().collect();
    log::info!(
        "bwfmd: [M3] Scan complete: found {} networks across channels: {:?}",
        network_count,
        channels
    );

    // Driver parked waiting for future M4 events
    loop {
        thread::park();
    }
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}

#[cfg(test)]
#[no_mangle]
pub extern "C" fn redox_munmap_v1(_addr: *mut (), _size: usize) -> isize {
    0
}

#[cfg(test)]
#[no_mangle]
pub extern "C" fn redox_event_queue_destroy_v1(_fd: usize) -> isize {
    0
}
