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
//! Milestones M1, M2, M3 & M4:
//! - M1: SDIO bring-up, F1 backplane window access, chip identification, EROM scan, ALP clock.
//! - M2: ARM CR4 halt, RAM sizing, firmware & NVRAM download, CR4 startup, HT clock, F2 enable,
//!       SDPCM/BCDC control channel, CLM blob upload, firmware version & MAC address query.
//! - M3: FullMAC escan, chanspec decoding, privacy-compliant network discovery logging.
//! - M4: WPA2-PSK network association via firmware supplicant, SDPCM data framing with BDC headers,
//!       credit-based flow control, NetworkAdapter implementation serving `network.bwfm`.

use std::collections::{BTreeSet, VecDeque};
use std::env;
use std::fs;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::process;
use std::thread;
use std::time::{Duration, Instant};

use driver_network::{NetworkAdapter, NetworkScheme};
use dt_interface::{DtDevice, Tree};
use event::{user_data, EventFlags, EventQueue};
use sdhcid::sdhci::{IrqWait, Sdhci};
use syscall::{Error, Result, EIO, ETIMEDOUT};

mod bcdc;
mod chip;
mod crypto;
mod eapol;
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
    tx_max: &mut u8,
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
                if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&rx_buf) {
                    *tx_max = maxseq;
                    if chan == sdpcm::SDPCM_CHANNEL_CONTROL {
                        let (status, data) = bcdc::parse_dcmd_response(&payload)
                            .map_err(|e| {
                                log::warn!("bwfmd: BCDC parse error: {e}");
                                Error::new(EIO)
                            })?;
                        if status != 0 {
                            let cmd = if msg.len() >= 4 {
                                u32::from_ne_bytes(msg[0..4].try_into().unwrap())
                            } else {
                                0
                            };
                            if cmd == bcdc::BWFM_C_GET_VAR || cmd == bcdc::BWFM_C_SET_VAR {
                                let var_name = if msg.len() > 16 {
                                    let payload = &msg[16..];
                                    let nul_pos = payload.iter().position(|&b| b == 0).unwrap_or(payload.len());
                                    std::str::from_utf8(&payload[..nul_pos]).unwrap_or("<unknown>")
                                } else {
                                    "<missing>"
                                };
                                log::warn!(
                                    "bwfmd: BCDC iovar '{var_name}' (cmd {cmd} {}) returned error status {status} ({}: {})",
                                    bcdc::dcmd_name(cmd),
                                    status as i32,
                                    bcdc::status_name(status)
                                );
                            } else {
                                log::warn!(
                                    "bwfmd: BCDC dcmd {} (cmd {cmd}) returned error status {status} ({}: {})",
                                    bcdc::dcmd_name(cmd),
                                    status as i32,
                                    bcdc::status_name(status)
                                );
                            }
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

/// Hardware adapter representing Broadcom FullMAC WLAN device for NetworkScheme.
struct BwfmdAdapter {
    sdhci: Sdhci,
    bp: Backplane,
    cc_base: u32,
    sdio_dev_base: u32,
    mac: [u8; 6],
    associated: bool,
    wpa_authenticated: bool,
    #[allow(dead_code)]
    associated_channel: u8,
    tx_seq: u8,
    tx_max: u8,
    rx_queue: VecDeque<Vec<u8>>,
    supplicant: Option<eapol::Wpa2Supplicant>,

    // Traffic statistics (per-ethertype TX and RX, dropped by credits)
    tx_ipv4: u64,
    tx_arp: u64,
    tx_eapol: u64,
    tx_other: u64,
    tx_dropped_credits: u64,

    rx_ipv4: u64,
    rx_arp: u64,
    rx_eapol: u64,
    rx_other: u64,

    last_stats_log: Instant,
}

impl BwfmdAdapter {
    pub fn poll_hw(&mut self) {
        let (_intstat, has_frame) = poll_sdio_intstatus(&mut self.bp, &mut self.sdhci, self.sdio_dev_base);
        if has_frame {
            let mut rx_buf = vec![0u8; 2048];
            while let Ok(()) = self.sdhci.cmd53_read(2, self.cc_base, false, &mut rx_buf) {
                match sdpcm::unpack_frame_info(&rx_buf) {
                    Ok((chan, _seq, maxseq, payload)) => {
                        self.tx_max = maxseq;
                        if chan == sdpcm::SDPCM_CHANNEL_DATA {
                            match sdpcm::unpack_data_payload(&payload) {
                                Ok(eth) => {
                                    let ethertype = if eth.len() >= 14 {
                                        u16::from_be_bytes([eth[12], eth[13]])
                                    } else {
                                        0
                                    };
                                    match ethertype {
                                        0x0800 => self.rx_ipv4 += 1,
                                        0x0806 => self.rx_arp += 1,
                                        0x888e => self.rx_eapol += 1,
                                        _ => self.rx_other += 1,
                                    }

                                    if ethertype == eapol::ETHERTYPE_EAPOL {
                                        if let Some(supp) = self.supplicant.as_mut() {
                                            if let Ok((group_msg2, new_gtk, gtk_id)) =
                                                supp.handle_group_msg1(eth)
                                            {
                                                log::info!("bwfmd: WPA2: received group rekey msg 1/2");
                                                let gkey = bcdc::BwfmWsecKey::new_group(gtk_id, &new_gtk);
                                                let gkey_req = bcdc::create_wsec_key_set(100, &gkey);
                                                let _ = bcdc_transceive(
                                                    &mut self.sdhci,
                                                    self.cc_base,
                                                    &mut self.tx_seq,
                                                    &mut self.tx_max,
                                                    &gkey_req,
                                                    None,
                                                );
                                                log::info!("bwfmd: WPA2: updated group key");
                                                if self.tx_ok() {
                                                    let credits = sdpcm::tx_credits(self.tx_seq, self.tx_max);
                                                    let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &group_msg2);
                                                    log::info!(
                                                        "bwfmd: WPA2: tx group msg 2/2: len={}, seq={}, max_seq={}, credits={}",
                                                        frame.len(),
                                                        self.tx_seq,
                                                        self.tx_max,
                                                        credits
                                                    );
                                                    self.tx_seq = self.tx_seq.wrapping_add(1);
                                                    let _ = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
                                                    log::info!("bwfmd: WPA2: sent group rekey msg 2/2");
                                                }
                                            }
                                        }
                                    } else {
                                        self.rx_queue.push_back(eth.to_vec());
                                    }
                                }
                                Err(e) => {
                                    log::warn!("bwfmd: unpack data payload error: {e}");
                                }
                            }
                        } else if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                            if let Ok((hdr, _)) = bcdc::parse_event_payload(&payload) {
                                if hdr.event_type == bcdc::BWFM_E_LINK {
                                    log::debug!("bwfmd: LINK event status={}, reason={}", hdr.status, hdr.reason);
                                } else if hdr.event_type == bcdc::BWFM_E_DEAUTH || hdr.event_type == bcdc::BWFM_E_DISASSOC {
                                    log::warn!("bwfmd: disconnected from network");
                                    self.associated = false;
                                    self.wpa_authenticated = false;
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        }

        // Periodic 10-second traffic statistics log
        if self.last_stats_log.elapsed() >= Duration::from_secs(10) {
            let credits = sdpcm::tx_credits(self.tx_seq, self.tx_max);
            log::info!(
                "bwfmd: [STATS 10s] TX: ipv4={}, arp={}, eapol={}, other={}, dropped_credits={} | RX: ipv4={}, arp={}, eapol={}, other={} | credits={}, seq={}, max_seq={}",
                self.tx_ipv4,
                self.tx_arp,
                self.tx_eapol,
                self.tx_other,
                self.tx_dropped_credits,
                self.rx_ipv4,
                self.rx_arp,
                self.rx_eapol,
                self.rx_other,
                credits,
                self.tx_seq,
                self.tx_max,
            );
            self.last_stats_log = Instant::now();
        }
    }

    fn tx_ok(&self) -> bool {
        sdpcm::tx_has_credits(self.tx_seq, self.tx_max)
    }
}

impl NetworkAdapter for BwfmdAdapter {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.associated && self.wpa_authenticated)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        if let Some(pkt) = self.rx_queue.pop_front() {
            let len = pkt.len().min(buf.len());
            buf[..len].copy_from_slice(&pkt[..len]);
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.associated || !self.wpa_authenticated {
            return Err(Error::new(syscall::ENETDOWN));
        }

        // If credits exhausted, attempt to poll hardware to read any pending frames with credit updates
        if !self.tx_ok() {
            self.poll_hw();
        }

        if !self.tx_ok() {
            self.tx_dropped_credits += 1;
            return Err(Error::new(syscall::EAGAIN));
        }

        let ethertype = if buf.len() >= 14 {
            u16::from_be_bytes([buf[12], buf[13]])
        } else {
            0
        };
        match ethertype {
            0x0800 => self.tx_ipv4 += 1,
            0x0806 => self.tx_arp += 1,
            0x888e => self.tx_eapol += 1,
            _ => self.tx_other += 1,
        }

        let frame = sdpcm::pack_data_frame(self.tx_seq, 0, buf);
        self.tx_seq = self.tx_seq.wrapping_add(1);

        match self.sdhci.cmd53_write(2, self.cc_base, false, &frame) {
            Ok(()) => Ok(buf.len()),
            Err(e) => {
                log::error!("bwfmd: write_packet cmd53 error: {e}");
                Err(Error::new(syscall::EIO))
            }
        }
    }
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

    // Report readiness to initfs daemon manager right after controller setup/M1.
    // This releases hwd promptly so emmc2 (root SD) can be probed and mounted.
    daemon.ready();

    // =========================================================================
    // MILESTONE 2: Firmware Download, Execution, and Verification
    // =========================================================================
    log::info!("bwfmd: [M2] Waiting for firmware binary in /usr/lib/firmware/brcm/ (up to 120s)...");

    // Wait up to 120 seconds (polling every 500ms) for firmware files on the root filesystem
    let mut bin_path = None;
    let mut txt_path = None;
    let mut clm_path = None;

    let wait_start = Instant::now();
    let max_wait = Duration::from_secs(120);

    while wait_start.elapsed() < max_wait {
        bin_path = find_firmware_file("brcmfmac43455-sdio.bin");
        txt_path = find_firmware_file("brcmfmac43455-sdio.txt");
        clm_path = find_firmware_file("brcmfmac43455-sdio.clm_blob");

        if bin_path.is_some() && txt_path.is_some() && clm_path.is_some() {
            break;
        }
        thread::sleep(Duration::from_millis(500));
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
    // Initial values per OpenBSD bwfm_sdio: seq=0xff, max=0 (yielding 1 initial credit)
    let mut tx_seq = sdpcm::SDPCM_TX_SEQ_INIT;
    let mut tx_max = sdpcm::SDPCM_TX_MAX_INIT;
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

        if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &clm_msg, None) {
            log::error!("bwfmd: clmload chunk at offset {clm_off} failed: {err}");
            process::exit(1);
        }

        clm_off += chunk_len;
    }
    log::info!("bwfmd: [M2] CLM blob uploaded successfully ({clm_total} bytes)");

    // Query firmware version
    let ver_req = bcdc::create_iovar_get("ver", reqid, 256);
    reqid = reqid.wrapping_add(1);
    match bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ver_req, None) {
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
    let mut mac = [0u8; 6];
    let mac_req = bcdc::create_iovar_get("cur_etheraddr", reqid, 6);
    reqid = reqid.wrapping_add(1);
    match bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &mac_req, None) {
        Ok(mac_data) if mac_data.len() >= 6 => {
            mac.copy_from_slice(&mac_data[..6]);
            log::info!(
                "bwfmd: MAC address: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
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

    // 1. Bring interface DOWN to configure regulatory and operational parameters
    log::info!("bwfmd: [M3] Setting interface DOWN (BWFM_C_DOWN)...");
    let down_req = bcdc::create_dcmd_set(bcdc::BWFM_C_DOWN, reqid, &[]);
    reqid = reqid.wrapping_add(1);
    if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &down_req, Some(&mut early_events)) {
        let down_fallback = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_DOWN, reqid, 1);
        reqid = reqid.wrapping_add(1);
        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &down_fallback, Some(&mut early_events));
    }

    // 2. Disable MPC (Minimum Power Consumption) to keep radio awake during scan
    log::info!("bwfmd: [M3] Disabling MPC (mpc=0)...");
    let mpc_req = bcdc::create_iovar_set_u32("mpc", reqid, 0);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &mpc_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set mpc=0: {err}");
    }

    // 3. Disable TX glomming
    log::info!("bwfmd: [M3] Disabling TX glomming (bus:txglom=0)...");
    let txglom_req = bcdc::create_iovar_set_u32("bus:txglom", reqid, 0);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &txglom_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set bus:txglom=0: {err}");
    }

    // 4. Set event mask to enable ESCAN_RESULT (69) and standard events
    log::info!("bwfmd: [M3] Setting event mask for escan results...");
    let evmask = bcdc::build_event_mask(&[
        bcdc::BWFM_E_SET_SSID,
        bcdc::BWFM_E_JOIN,
        bcdc::BWFM_E_AUTH,
        bcdc::BWFM_E_AUTH_IND,
        bcdc::BWFM_E_DEAUTH,
        bcdc::BWFM_E_DEAUTH_IND,
        bcdc::BWFM_E_ASSOC,
        bcdc::BWFM_E_ASSOC_IND,
        bcdc::BWFM_E_DISASSOC,
        bcdc::BWFM_E_DISASSOC_IND,
        bcdc::BWFM_E_LINK,
        bcdc::BWFM_E_EAPOL_MSG,
        bcdc::BWFM_E_IF,
        bcdc::BWFM_E_ESCAN_RESULT,
    ]);
    let evmask_req = bcdc::create_iovar_set("event_msgs", reqid, &evmask);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &evmask_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set event_msgs: {err}");
    }

    // 5. Configure scan timing and power management
    log::info!("bwfmd: [M3] Configuring scan timing parameters...");
    let scan_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_CHANNEL_TIME, reqid, 40);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &scan_time_req, Some(&mut early_events));

    let unassoc_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_UNASSOC_TIME, reqid, 40);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &unassoc_time_req, Some(&mut early_events));

    let passive_time_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_SCAN_PASSIVE_TIME, reqid, 110);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &passive_time_req, Some(&mut early_events));

    let pm_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_PM, reqid, 0); // BWFM_PM_CAM
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pm_req, Some(&mut early_events));

    let infra_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_INFRA, reqid, 1);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &infra_req, Some(&mut early_events));

    let ap_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_AP, reqid, 0);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ap_req, Some(&mut early_events));

    // 6. Query and optionally set country
    let country_req = bcdc::create_iovar_get("country", reqid, 16);
    reqid = reqid.wrapping_add(1);
    if let Ok(cdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &country_req, Some(&mut early_events)) {
        let cstr = String::from_utf8_lossy(&cdata);
        let cleaned = cstr.trim_matches(char::from(0)).trim();
        log::info!("bwfmd: [M3] Current country code: {cleaned}");
    }
    if let Ok(target_country) = env::var("BWFM_COUNTRY") {
        log::info!("bwfmd: [M3] Setting country to {target_country}...");
        let c_struct = bcdc::BwfmCountry::new(&target_country, -1);
        let country_set_req = bcdc::create_iovar_set("country", reqid, &c_struct.to_bytes());
        reqid = reqid.wrapping_add(1);
        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &country_set_req, Some(&mut early_events));
    }

    // 7. Bring interface UP
    log::info!("bwfmd: [M3] Bringing interface UP (BWFM_C_UP)...");
    let up_req = bcdc::create_dcmd_set(bcdc::BWFM_C_UP, reqid, &[]);
    reqid = reqid.wrapping_add(1);
    if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &up_req, Some(&mut early_events)) {
        // Fallback to u32=0 (OpenBSD bwfm) or u32=1
        let up_fallback = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_UP, reqid, 0);
        reqid = reqid.wrapping_add(1);
        if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &up_fallback, Some(&mut early_events)) {
            log::warn!("bwfmd: BWFM_C_UP returned error: {err}");
        }
    }

    thread::sleep(Duration::from_millis(50));

    // 8. Query scan_ver
    let mut scan_ver = 0u32;
    let scan_ver_req = bcdc::create_iovar_get("scan_ver", reqid, 4);
    reqid = reqid.wrapping_add(1);
    if let Ok(vdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &scan_ver_req, Some(&mut early_events)) {
        if vdata.len() >= 4 {
            scan_ver = u32::from_le_bytes(vdata[..4].try_into().unwrap());
            log::info!("bwfmd: [M3] Firmware scan_ver = {scan_ver}");
        }
    }

    // 9. Issue all-channel escan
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
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &escan_req, Some(&mut early_events)) {
        log::error!("bwfmd: failed to issue escan: {err}");
        process::exit(1);
    }
    log::info!("bwfmd: [M3] Escan request accepted, waiting for scan events...");

    // Event reception loop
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

    // Poll SDIO core INTSTATUS until scan finishes or times out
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
                        match sdpcm::unpack_frame_info(&rx_buf) {
                            Ok((chan, _seq, maxseq, payload)) => {
                                tx_max = maxseq;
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
                        if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&rx_buf) {
                            tx_max = maxseq;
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

    // =========================================================================
    // MILESTONE 4: WPA2-PSK Network Association via Firmware Supplicant
    // =========================================================================
    let wifi_creds = match fs::read_to_string("/etc/net/wifi.toml") {
        Ok(s) => match bcdc::parse_wifi_config(&s) {
            Ok((ssid, psk)) => match bcdc::BwfmWsecPmk::new(&psk) {
                Ok(pmk) => {
                    log::info!(
                        "bwfmd: credentials loaded: ssid len {}, key type {}",
                        ssid.len(),
                        pmk.key_type()
                    );
                    Some((ssid, pmk))
                }
                Err(e) => {
                    log::warn!("bwfmd: failed to validate Wi-Fi PSK: {e}");
                    None
                }
            },
            Err(e) => {
                log::warn!("bwfmd: failed to parse /etc/net/wifi.toml: {e}");
                None
            }
        },
        Err(_) => {
            log::info!("bwfmd: /etc/net/wifi.toml not present (only wifi.toml.example installed)");
            None
        }
    };

    let mut associated = false;
    let mut wpa_authenticated = false;
    let mut associated_channel = 0u8;
    let mut ap_bssid = [0u8; 6];
    let mut active_supplicant: Option<eapol::Wpa2Supplicant> = None;

    if let Some((ssid, pmk)) = wifi_creds {
        log::info!("bwfmd: [M4] Joining network (WPA2-PSK)...");

        // 1. Set INFRA = 1 (DCMD 20)
        let infra_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_INFRA, reqid, 1);
        reqid = reqid.wrapping_add(1);
        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &infra_req, None);

        // 2. Set auth = OPEN (0) via DCMD BWFM_C_SET_AUTH (22), fallback to iovar "auth"
        let auth_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_AUTH, reqid, bcdc::BWFM_AUTH_OPEN);
        reqid = reqid.wrapping_add(1);
        if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &auth_req, None) {
            let auth_iovar = bcdc::create_iovar_set_u32("auth", reqid, bcdc::BWFM_AUTH_OPEN);
            reqid = reqid.wrapping_add(1);
            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &auth_iovar, None);
        }

        // 3. Set wsec = AES (4) via bsscfg:wsec (BSS 0), fallback to DCMD BWFM_C_SET_WSEC (134) or iovar "wsec"
        let wsec_req = bcdc::create_bsscfg_iovar_set_u32("wsec", reqid, 0, bcdc::BWFM_WSEC_AES);
        reqid = reqid.wrapping_add(1);
        if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wsec_req, None) {
            let wsec_dcmd = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_WSEC, reqid, bcdc::BWFM_WSEC_AES);
            reqid = reqid.wrapping_add(1);
            if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wsec_dcmd, None) {
                let wsec_plain = bcdc::create_iovar_set_u32("wsec", reqid, bcdc::BWFM_WSEC_AES);
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wsec_plain, None);
            }
        }

        // 4. Set wpa_auth = WPA2-PSK (0x80) via bsscfg:wpa_auth (BSS 0), fallback to DCMD BWFM_C_SET_WPA_AUTH (165) or iovar "wpa_auth"
        let wpa_req = bcdc::create_bsscfg_iovar_set_u32("wpa_auth", reqid, 0, bcdc::BWFM_WPA2_AUTH_PSK);
        reqid = reqid.wrapping_add(1);
        if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wpa_req, None) {
            let wpa_dcmd = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_WPA_AUTH, reqid, bcdc::BWFM_WPA2_AUTH_PSK);
            reqid = reqid.wrapping_add(1);
            if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wpa_dcmd, None) {
                let wpa_plain = bcdc::create_iovar_set_u32("wpa_auth", reqid, bcdc::BWFM_WPA2_AUTH_PSK);
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wpa_plain, None);
            }
        }

        // 5. Configure wpaie with our 22-byte RSN IE (matches Association Request)
        let wpaie_req = bcdc::create_iovar_set("wpaie", reqid, &eapol::WPA2_RSN_IE);
        reqid = reqid.wrapping_add(1);
        if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wpaie_req, None) {
            let wpaie_bsscfg = bcdc::create_bsscfg_iovar_set("wpaie", reqid, 0, &eapol::WPA2_RSN_IE);
            reqid = reqid.wrapping_add(1);
            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &wpaie_bsscfg, None);
        }
        log::info!("bwfmd: configured wpaie (len {})", eapol::WPA2_RSN_IE.len());

        // 6. Set BWFM_C_SET_SSID (26) with 48-byte BwfmJoinParams (OpenBSD struct bwfm_join_params), fallback to 36-byte BwfmSsid
        match bcdc::BwfmJoinParams::new(&ssid) {
            Ok(join_params) => {
                let join_bytes = join_params.to_bytes();
                let ssid_req = bcdc::create_dcmd_set(bcdc::BWFM_C_SET_SSID, reqid, &join_bytes);
                reqid = reqid.wrapping_add(1);
                if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ssid_req, None) {
                    if let Ok(ssid_struct) = bcdc::BwfmSsid::new(&ssid) {
                        let ssid_fallback = bcdc::create_dcmd_set(bcdc::BWFM_C_SET_SSID, reqid, &ssid_struct.to_bytes());
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ssid_fallback, None);
                    }
                }

                // Wait for LINK / SET_SSID events (up to 10 seconds)
                let join_start = Instant::now();
                let mut join_done = false;
                let mut rx_buf = vec![0u8; 2048];

                while !join_done && join_start.elapsed() < Duration::from_secs(10) {
                    let (_intstat, has_frame) = if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
                        poll_sdio_intstatus(&mut bp, &mut sdhci, sdio_dev.base)
                    } else {
                        (0, true)
                    };

                    if has_frame {
                        while let Ok(()) = sdhci.cmd53_read(2, cc_core.base, false, &mut rx_buf) {
                            if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&rx_buf) {
                                tx_max = maxseq;
                                if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                                    if let Ok((hdr, _)) = bcdc::parse_event_payload(&payload) {
                                        if hdr.event_type == bcdc::BWFM_E_SET_SSID {
                                            if hdr.status == bcdc::BWFM_E_STATUS_SUCCESS {
                                                associated = true;
                                                ap_bssid = hdr.addr;
                                                join_done = true;
                                            } else {
                                                log::warn!("bwfmd: association failed: status {}, reason {}", hdr.status, hdr.reason);
                                                join_done = true;
                                            }
                                        } else if hdr.event_type == bcdc::BWFM_E_LINK {
                                            log::debug!("bwfmd: [M4] LINK event status={}, reason={}", hdr.status, hdr.reason);
                                        }
                                    }
                                }
                            } else {
                                break;
                            }
                        }
                    } else {
                        thread::sleep(Duration::from_millis(20));
                    }
                }

                if associated {
                    // Query current channel via chanspec iovar
                    let ch_req = bcdc::create_iovar_get("chanspec", reqid, 4);
                    if let Ok(cdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ch_req, None) {
                        if cdata.len() >= 2 {
                            let cspec = u16::from_le_bytes(cdata[0..2].try_into().unwrap());
                            associated_channel = bcdc::chanspec_to_channel(cspec);
                        }
                    }
                    log::info!("bwfmd: associated on channel {}", associated_channel);

                    // Confirm BSSID via BWFM_C_GET_BSSID
                    let bssid_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_BSSID, reqid, 6);
                    reqid = reqid.wrapping_add(1);
                    if let Ok(bdata) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &bssid_req, None) {
                        if bdata.len() >= 6 && bdata[..6] != [0u8; 6] && bdata[..6] != [0xff; 6] {
                            ap_bssid.copy_from_slice(&bdata[..6]);
                            log::info!("bwfmd: retrieved BSSID via BWFM_C_GET_BSSID");
                        }
                    }

                    // Active RSN IE configured during join (wpaie)
                    let active_rsn_ie = eapol::WPA2_RSN_IE.to_vec();

                    // =========================================================================
                    // MILESTONE 5: Host-Side WPA2-PSK 4-Way Handshake
                    // =========================================================================
                    let raw_pmk = if pmk.is_pmk() {
                        let hex_str = std::str::from_utf8(&pmk.key[..64]).unwrap_or("");
                        match crypto::parse_hex_pmk(hex_str) {
                            Some(k) => {
                                log::info!("bwfmd: WPA2: decoded 32-byte binary PMK from 64 hex characters");
                                k
                            }
                            None => {
                                log::error!("bwfmd: WPA2: failed to decode 64 hex characters into binary PMK");
                                [0u8; 32]
                            }
                        }
                    } else {
                        let pass_len = u16::from_le(pmk.key_len) as usize;
                        let pass_bytes = &pmk.key[..pass_len];
                        let mut derived = [0u8; 32];
                        crypto::pbkdf2_sha1(pass_bytes, ssid.as_bytes(), 4096, &mut derived);
                        log::info!("bwfmd: WPA2: derived 32-byte binary PMK via PBKDF2 (ssid len {})", ssid.len());
                        derived
                    };

                    let mut supplicant = eapol::Wpa2Supplicant::new(mac, ap_bssid, raw_pmk);
                    supplicant.rsn_ie = active_rsn_ie;
                    let hs_start = Instant::now();
                    let mut hs_rx_buf = vec![0u8; 2048];

                    while !wpa_authenticated && hs_start.elapsed() < Duration::from_secs(10) {
                        let (_intstat, has_frame) = if let Some(sdio_dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
                            poll_sdio_intstatus(&mut bp, &mut sdhci, sdio_dev.base)
                        } else {
                            (0, true)
                        };

                        if has_frame {
                            while let Ok(()) = sdhci.cmd53_read(2, cc_core.base, false, &mut hs_rx_buf) {
                                if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&hs_rx_buf) {
                                    tx_max = maxseq;
                                    if chan == sdpcm::SDPCM_CHANNEL_DATA {
                                        if let Ok(eth) = sdpcm::unpack_data_payload(&payload) {
                                            if eth.len() >= 14 && u16::from_be_bytes(eth[12..14].try_into().unwrap_or([0, 0])) == eapol::ETHERTYPE_EAPOL {
                                                let src_mac: [u8; 6] = eth[6..12].try_into().unwrap_or([0; 6]);
                                                if src_mac != [0u8; 6] && src_mac != mac {
                                                    if ap_bssid != src_mac {
                                                        ap_bssid = src_mac;
                                                        supplicant.ap_mac = ap_bssid;
                                                        log::info!("bwfmd: WPA2: synced AP BSSID from EAPOL frame source");
                                                    }
                                                }

                                                if supplicant.state == eapol::SupplicantState::WaitingMsg1 {
                                                    match supplicant.handle_msg1(eth) {
                                                        Ok(msg2) => {
                                                            log::info!("bwfmd: WPA2: received msg 1/4");

                                                            // Ensure TX credit available
                                                            let wait_start = Instant::now();
                                                            while !sdpcm::tx_has_credits(tx_seq, tx_max) && wait_start.elapsed() < Duration::from_millis(500) {
                                                                if let Ok(()) = sdhci.cmd53_read(2, cc_core.base, false, &mut hs_rx_buf) {
                                                                    if let Ok((_, _, rx_maxseq, _)) = sdpcm::unpack_frame_info(&hs_rx_buf) {
                                                                        tx_max = rx_maxseq;
                                                                    }
                                                                } else {
                                                                    thread::sleep(Duration::from_millis(5));
                                                                }
                                                            }

                                                            let credits = sdpcm::tx_credits(tx_seq, tx_max);
                                                            let frame = sdpcm::pack_data_frame(tx_seq, 0, &msg2);
                                                            log::info!(
                                                                "bwfmd: WPA2: tx msg 2/4: len={}, seq={}, max_seq={}, credits={}",
                                                                frame.len(),
                                                                tx_seq,
                                                                tx_max,
                                                                credits
                                                            );
                                                            tx_seq = tx_seq.wrapping_add(1);
                                                            match sdhci.cmd53_write(2, cc_core.base, false, &frame) {
                                                                Ok(()) => {
                                                                    log::info!("bwfmd: WPA2: sent msg 2/4: status=ok");
                                                                }
                                                                Err(e) => {
                                                                    log::warn!("bwfmd: WPA2: sent msg 2/4 failed: {e:?}");
                                                                }
                                                            }
                                                        }
                                                        Err(e) => {
                                                            log::warn!("bwfmd: WPA2: msg 1/4 error: {e}");
                                                        }
                                                    }
                                                } else if supplicant.state == eapol::SupplicantState::WaitingMsg3 {
                                                    let is_msg1 = eth.len() >= 21 && (u16::from_be_bytes(eth[19..21].try_into().unwrap()) & eapol::KEY_INFO_KEY_MIC) == 0;
                                                    if is_msg1 {
                                                        log::info!("bwfmd: WPA2: received retransmitted msg 1/4");
                                                        match supplicant.handle_msg1(eth) {
                                                            Ok(msg2) => {
                                                                let credits = sdpcm::tx_credits(tx_seq, tx_max);
                                                                let frame = sdpcm::pack_data_frame(tx_seq, 0, &msg2);
                                                                log::info!(
                                                                    "bwfmd: WPA2: tx retransmitted msg 2/4: len={}, seq={}, max_seq={}, credits={}",
                                                                    frame.len(),
                                                                    tx_seq,
                                                                    tx_max,
                                                                    credits
                                                                );
                                                                tx_seq = tx_seq.wrapping_add(1);
                                                                let _ = sdhci.cmd53_write(2, cc_core.base, false, &frame);
                                                            }
                                                            Err(e) => {
                                                                log::warn!("bwfmd: WPA2: retransmitted msg 1/4 error: {e}");
                                                            }
                                                        }
                                                    } else {
                                                        match supplicant.handle_msg3(eth) {
                                                            Ok((msg4, tk, gtk, gtk_id)) => {
                                                                log::info!("bwfmd: WPA2: received msg 3/4");

                                                                let wait_start = Instant::now();
                                                                while !sdpcm::tx_has_credits(tx_seq, tx_max) && wait_start.elapsed() < Duration::from_millis(500) {
                                                                    if let Ok(()) = sdhci.cmd53_read(2, cc_core.base, false, &mut hs_rx_buf) {
                                                                        if let Ok((_, _, rx_maxseq, _)) = sdpcm::unpack_frame_info(&hs_rx_buf) {
                                                                            tx_max = rx_maxseq;
                                                                        }
                                                                    } else {
                                                                        thread::sleep(Duration::from_millis(5));
                                                                    }
                                                                }

                                                                let credits = sdpcm::tx_credits(tx_seq, tx_max);
                                                                let frame = sdpcm::pack_data_frame(tx_seq, 0, &msg4);
                                                                log::info!(
                                                                    "bwfmd: WPA2: tx msg 4/4: len={}, seq={}, max_seq={}, credits={}",
                                                                    frame.len(),
                                                                    tx_seq,
                                                                    tx_max,
                                                                    credits
                                                                );
                                                                tx_seq = tx_seq.wrapping_add(1);
                                                                match sdhci.cmd53_write(2, cc_core.base, false, &frame) {
                                                                    Ok(()) => {
                                                                        log::info!("bwfmd: WPA2: sent msg 4/4: status=ok");
                                                                    }
                                                                    Err(e) => {
                                                                        log::warn!("bwfmd: WPA2: sent msg 4/4 failed: {e:?}");
                                                                    }
                                                                }

                                                                // Install pairwise key
                                                                let pkey = bcdc::BwfmWsecKey::new_pairwise(ap_bssid, &tk);
                                                                let pkey_req = bcdc::create_wsec_key_set(reqid, &pkey);
                                                                reqid = reqid.wrapping_add(1);
                                                                if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pkey_req, None) {
                                                                    let pkey_dcmd = bcdc::create_wsec_key_dcmd(reqid, &pkey);
                                                                    reqid = reqid.wrapping_add(1);
                                                                    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pkey_dcmd, None);
                                                                }
                                                                log::info!("bwfmd: WPA2: installed pairwise key");

                                                                // Install group key
                                                                let gkey = bcdc::BwfmWsecKey::new_group(gtk_id, &gtk);
                                                                let gkey_req = bcdc::create_wsec_key_set(reqid, &gkey);
                                                                reqid = reqid.wrapping_add(1);
                                                                if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &gkey_req, None) {
                                                                    let gkey_dcmd = bcdc::create_wsec_key_dcmd(reqid, &gkey);
                                                                    reqid = reqid.wrapping_add(1);
                                                                    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &gkey_dcmd, None);
                                                                }
                                                                log::info!("bwfmd: WPA2: installed group key");

                                                                wpa_authenticated = true;
                                                                log::info!("bwfmd: WPA2: 4-way handshake complete");
                                                            }
                                                            Err(e) => {
                                                                log::warn!("bwfmd: WPA2: msg 3/4 error: {e}");
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                } else {
                                    break;
                                }
                            }
                        } else {
                            thread::sleep(Duration::from_millis(10));
                        }
                    }

                    if wpa_authenticated {
                        active_supplicant = Some(supplicant);
                    } else {
                        log::warn!("bwfmd: WPA2: 4-way handshake timed out");
                    }
                } else if !join_done {
                    log::warn!("bwfmd: association timed out after 10s");
                }
            }
            Err(e) => {
                log::error!("bwfmd: invalid SSID: {e}");
            }
        }
    } else {
        log::warn!("bwfmd: credentials not available in /etc/net/wifi.toml; interface will start unassociated");
    }

    // =========================================================================
    // MILESTONE 4: Network Scheme Serving (network.bwfm)
    // =========================================================================
    log::info!("bwfmd: [M4] Starting network scheme (network.bwfm)...");

    let sdio_dev_base = bp
        .get_core(BWFM_AGENT_CORE_SDIO_DEV)
        .map(|c| c.base)
        .unwrap_or(0);

    let adapter = BwfmdAdapter {
        sdhci,
        bp,
        cc_base: cc_core.base,
        sdio_dev_base,
        mac,
        associated,
        wpa_authenticated,
        associated_channel,
        tx_seq,
        tx_max,
        rx_queue: VecDeque::new(),
        supplicant: active_supplicant,
        tx_ipv4: 0,
        tx_arp: 0,
        tx_eapol: 0,
        tx_other: 0,
        tx_dropped_credits: 0,
        rx_ipv4: 0,
        rx_arp: 0,
        rx_eapol: 0,
        rx_other: 0,
        last_stats_log: Instant::now(),
    };

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("bwfmd: failed to create tick pipe");
    thread::Builder::new()
        .name("bwfmd-tick".into())
        .spawn(move || loop {
            thread::sleep(Duration::from_millis(5));
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("bwfmd: failed to spawn tick thread");

    daemon::Daemon::new_unsupervised(move |daemon| {
        let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.bwfm".to_string());

        user_data! {
            enum Source {
                Tick,
                Scheme,
            }
        }

        let event_queue = EventQueue::<Source>::new().expect("bwfmd: failed to create event queue");
        event_queue
            .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, EventFlags::READ)
            .expect("bwfmd: failed to watch tick pipe");
        event_queue
            .subscribe(scheme.event_handle().raw(), Source::Scheme, EventFlags::READ)
            .expect("bwfmd: failed to watch scheme");

        let _ = libredox::call::setrens(0, 0);

        scheme.adapter_mut().poll_hw();
        let _ = scheme.tick();

        let mut drain = [0u8; 64];
        let mut event_queue = event_queue;
        loop {
            let event = match event_queue.next() {
                Some(Ok(event)) => event,
                Some(Err(e)) if e.errno() == syscall::EINTR => continue,
                Some(Err(e)) => panic!("bwfmd: event queue error: {e}"),
                None => break,
            };

            match event.user_data {
                Source::Tick => {
                    let _ = tick_rx.read(&mut drain);
                }
                Source::Scheme => {}
            }

            scheme.adapter_mut().poll_hw();
            let _ = scheme.tick();
        }

        process::exit(0);
    });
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
