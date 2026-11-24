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
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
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

/// Optimization switch 1: Tick interval (true = 1 ms, false = 5 ms).
pub const OPT_TICK_1MS: bool = true;

/// Optimization switch 2: Multi-frame drain loop in poll_hw (up to 32 frames per poll).
pub const OPT_MULTI_FRAME_DRAIN: bool = true;

/// Optimization switch 3: Nextlen prefetch buffer sizing (suspect 2; false = fixed 2048-byte buffer).
pub const OPT_NEXTLEN_PREFETCH: bool = false;

/// Optimization switch 4: Busy-poll window skipping INTSTATUS check (suspect 1; false = always check INTSTATUS).
pub const OPT_BUSY_POLL_SKIP_INTSTATUS: bool = true;

/// Debug switch: Force association to a specific channel (e.g. Some(6) or Some(11)).
/// None = auto-select candidate BSS with strongest RSSI. Can also be overridden by BWFM_FORCE_CHANNEL env var.
pub const OPT_FORCE_CHANNEL: Option<u8> = None;

/// Optimization switch 6: Set PM=0 (CAM, constantly awake) after association & handshake,
/// and disable firmware offloading (arp_ol, arpoe, ndoe, toe) and MPC.
pub const OPT_FORCE_PM_CAM: bool = true;

/// Optimization switch 7: Disable 802.11v WNM and BSS transition management (wnm=0, wnm_bsstrans_resp=0, bsstrans=0).
pub const OPT_DISABLE_WNM: bool = true;

/// Optimization switch 8: Band locking (lock to 2.4 GHz via WLC_SET_BAND when joining a 2.4 GHz candidate).
pub const OPT_BAND_LOCK_2G: bool = true;

/// Optimization switch 9: Restrict association params to selected candidate BSSID and chanspec.
pub const OPT_RESTRICT_BSSID_CHANSPEC: bool = true;

/// Maximum number of Ethernet frames waiting for an SDPCM TX credit. A full queue drops frames
/// (counted) instead of blocking the scheme, so smolnetd and the other adapters never stall on us.
const TX_QUEUE_MAX: usize = 64;
/// Frames sent from the TX queue per poll_hw call (keeps one call bounded).
const TX_DRAIN_PER_POLL: usize = 16;

// Main-thread progress markers, read by the hang monitor thread (see `spawn_hang_monitor`).
static PHASE: AtomicU32 = AtomicU32::new(0);
static PHASE_SINCE_MS: AtomicU64 = AtomicU64::new(0);
/// Set by poll_hw while traffic is active (RX within 100 ms or frames queued for TX): the tick thread then
/// ticks fast, otherwise slowly so an idle poll loop (~3 ms of SDIO PIO per poll) does not keep the single
/// driver thread busy and every scheme read waits behind a poll in progress.
static TICK_FAST: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// Longest a control request (DCMD) may wait for its response, wall clock.
const BCDC_TIMEOUT: Duration = Duration::from_millis(600);
/// Same for the bring-up path (`bcdc_transceive`), which keeps its old ~500 ms-per-100-tries budget but now as a hard limit.
const BCDC_TIMEOUT_SETUP: Duration = Duration::from_secs(3);

static EPOCH: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();

const PH_IDLE: u32 = 1; // waiting in the event queue
const PH_POLL: u32 = 2; // poll_hw (misc)
const PH_INTSTATUS: u32 = 3; // backplane INTSTATUS read
const PH_RX_READ: u32 = 4; // CMD53 read from F2
const PH_TX_WRITE: u32 = 5; // CMD53 write to F2
const PH_SCHEME: u32 = 6; // scheme.tick(): requests, write_packet, responses
const PH_DIAG: u32 = 7; // firmware diagnostics (DCMD round trips)

fn mark(phase: u32) {
    let now = EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64;
    PHASE.store(phase, Ordering::Relaxed);
    PHASE_SINCE_MS.store(now, Ordering::Relaxed);
}

/// Separate thread: logs once per stall when the main thread has stayed in one phase for 3 s
/// (it can't log itself if it is stuck inside a call), and again when it recovers.
fn spawn_hang_monitor() {
    let _ = thread::Builder::new().name("bwfmd-hang".into()).spawn(|| {
        let mut reported_since: u64 = u64::MAX;
        loop {
            thread::sleep(Duration::from_millis(500));
            let now = EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64;
            let since = PHASE_SINCE_MS.load(Ordering::Relaxed);
            let phase = PHASE.load(Ordering::Relaxed);
            if phase == 0 {
                continue;
            }
            if now.saturating_sub(since) >= 3000 && reported_since != since {
                reported_since = since;
                log::error!(
                    "bwfmd: [HANG] main thread has been in phase {} ({}) for {} ms",
                    phase,
                    match phase {
                        PH_IDLE => "event queue wait",
                        PH_POLL => "poll_hw",
                        PH_INTSTATUS => "INTSTATUS read",
                        PH_RX_READ => "CMD53 RX read",
                        PH_TX_WRITE => "CMD53 TX write",
                        PH_SCHEME => "scheme tick/write_packet",
                        PH_DIAG => "firmware diagnostics",
                        _ => "?",
                    },
                    now - since
                );
            } else if now.saturating_sub(since) < 3000 && reported_since != u64::MAX {
                log::warn!("bwfmd: [HANG] main thread is moving again (phase {phase})");
                reported_since = u64::MAX;
            }
        }
    });
}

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
    mark(PH_INTSTATUS);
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
/// Re-run an all-channel escan (used between join attempts) and return the BSS candidates.
fn rescan_candidates(
    bp: &mut Backplane,
    sdhci: &mut Sdhci,
    cc_base: u32,
    tx_seq: &mut u8,
    tx_max: &mut u8,
    reqid: &mut u16,
    scan_ver: u32,
    scan_type: u8,
) -> Vec<bcdc::BssCandidate> {
    let mut out: Vec<bcdc::BssCandidate> = Vec::new();
    let bytes: Vec<u8> = if scan_ver == 2 {
        bcdc::BwfmEscanParamsV2::new_all_channel(0x1235, scan_type).to_bytes().to_vec()
    } else {
        bcdc::BwfmEscanParamsV0::new_all_channel(0x1235, scan_type).to_bytes().to_vec()
    };
    let req = bcdc::create_iovar_set("escan", *reqid, &bytes);
    *reqid = reqid.wrapping_add(1);
    let mut events: Vec<Vec<u8>> = Vec::new();
    if bcdc_transceive(sdhci, cc_base, tx_seq, tx_max, &req, Some(&mut events)).is_err() {
        log::warn!("bwfmd: rescan: escan request failed");
        return out;
    }
    let mut rx_buf = vec![0u8; 2048];
    let start = Instant::now();
    let mut done = false;
    let handle = |payload: &[u8], out: &mut Vec<bcdc::BssCandidate>| -> bool {
        if let Ok((hdr, body)) = bcdc::parse_event_payload(payload) {
            if hdr.event_type == bcdc::BWFM_E_ESCAN_RESULT {
                if hdr.status == bcdc::BWFM_E_STATUS_PARTIAL || hdr.status == bcdc::BWFM_E_STATUS_SUCCESS {
                    if let Ok(c) = bcdc::parse_escan_candidates(body) {
                        out.extend(c);
                    }
                }
                return hdr.status != bcdc::BWFM_E_STATUS_PARTIAL;
            }
        }
        false
    };
    for ev in events {
        if handle(&ev, &mut out) {
            done = true;
            break;
        }
    }
    while !done && start.elapsed() < Duration::from_secs(8) {
        let (_st, has_frame) = if let Some(dev) = bp.get_core(BWFM_AGENT_CORE_SDIO_DEV) {
            poll_sdio_intstatus(bp, sdhci, dev.base)
        } else {
            (0, true)
        };
        if has_frame {
            while sdhci.cmd53_read(2, cc_base, false, &mut rx_buf).is_ok() {
                match sdpcm::unpack_frame_info(&rx_buf) {
                    Ok((chan, _seq, maxseq, payload)) => {
                        *tx_max = maxseq;
                        if chan == sdpcm::SDPCM_CHANNEL_EVENT && handle(&payload, &mut out) {
                            done = true;
                            break;
                        }
                    }
                    Err(_) => break,
                }
            }
        } else {
            thread::sleep(Duration::from_millis(10));
        }
    }
    log::info!("bwfmd: rescan: {} BSS result(s)", out.len());
    out
}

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
    // bring-up requests (firmware/CLM setup) may legitimately take longer than runtime ones
    let deadline = Instant::now() + BCDC_TIMEOUT_SETUP;
    for _ in 0..600 {
        if Instant::now() >= deadline {
            log::warn!("bwfmd: BCDC response timed out after {:?}", BCDC_TIMEOUT_SETUP);
            break;
        }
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
    ap_bssid: [u8; 6],
    tx_seq: u8,
    tx_max: u8,
    rx_queue: VecDeque<Vec<u8>>,
    supplicant: Option<eapol::Wpa2Supplicant>,

    // Traffic statistics (per-ethertype TX and RX, dropped by credits)
    tx_bytes: u64,
    tx_ipv4: u64,
    tx_arp: u64,
    tx_eapol: u64,
    tx_other: u64,
    tx_dropped_credits: u64,
    /// Frames waiting for an SDPCM TX credit (bounded by TX_QUEUE_MAX).
    tx_queue: VecDeque<Vec<u8>>,
    /// Times a frame had to be queued because no credit was available.
    tx_credit_stalls: u64,
    /// Frames dropped because the TX queue was full or the bus write failed.
    tx_queue_drops: u64,

    rx_bytes: u64,
    rx_ipv4: u64,
    rx_arp: u64,
    rx_eapol: u64,
    rx_other: u64,

    last_stats_log: Instant,
    /// Instant of the last received or transmitted data frame; used to gate the busy-poll window.
    last_rx_active: Instant,
    /// Instant of the last received frame; used by the stall watchdog.
    last_rx_frame: Instant,
    /// Whether the stall watchdog has logged for the current stall event.
    watchdog_stall_logged: bool,
    /// Number of data frames received across poll_hw calls; logged in stats.
    poll_frames: u64,
}

impl BwfmdAdapter {
    pub fn poll_hw(&mut self) {
        TICK_FAST.store(
            self.last_rx_active.elapsed() < Duration::from_millis(100) || !self.tx_queue.is_empty(),
            std::sync::atomic::Ordering::Relaxed,
        );
        mark(PH_POLL);
        // Stall watchdog: If link is up and no RX frame has arrived for 3 s,
        // log INTSTATUS, CCCR F2 ready/enable, credit/seq, rx_queue, tx_dropped,
        // and attempt recovery (ack INTSTATUS, verify F2 enable, trial read).
        let link_up = self.associated && self.wpa_authenticated;
        if link_up && self.last_rx_frame.elapsed() >= Duration::from_secs(3) {
            if !self.watchdog_stall_logged {
                let (intstat, _hf) = poll_sdio_intstatus(&mut self.bp, &mut self.sdhci, self.sdio_dev_base);
                let io_enable = self.sdhci.cmd52_read(0, 0x02).unwrap_or(0xff);
                let io_ready = self.sdhci.cmd52_read(0, 0x03).unwrap_or(0xff);
                let credits = sdpcm::tx_credits(self.tx_seq, self.tx_max);

                // Query firmware PM mode during stall
                let pm_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_PM, 201, 4);
                let pm_val = if let Ok(data) = bcdc_transceive(&mut self.sdhci, self.cc_base, &mut self.tx_seq, &mut self.tx_max, &pm_req, None) {
                    if data.len() >= 4 { u32::from_le_bytes(data[..4].try_into().unwrap()) } else { 0xffffffff }
                } else {
                    0xffffffff
                };

                log::warn!(
                    "bwfmd: [WATCHDOG] RX stall detected (3s without RX): INTSTATUS={:#010x}, CCCR IOE={:#04x}, CCCR IOR={:#04x}, PM={}, credits={}, seq={}, max_seq={}, rx_queue_len={}, tx_dropped_credits={}",
                    intstat,
                    io_enable,
                    io_ready,
                    pm_val,
                    credits,
                    self.tx_seq,
                    self.tx_max,
                    self.rx_queue.len(),
                    self.tx_dropped_credits
                );
                self.watchdog_stall_logged = true;
                self.query_firmware_diagnostics("WATCHDOG");

                // Recovery action 1: poll_sdio_intstatus already read & acknowledged active interrupt bits.
                // Recovery action 2: Ensure CCCR Function 2 is enabled.
                if (io_enable & 0x04) == 0 {
                    log::info!("bwfmd: [WATCHDOG] re-enabling CCCR F2 (IOE was {:#04x})", io_enable);
                    let _ = self.sdhci.cmd52_write(0, 0x02, io_enable | 0x04);
                }
                // Recovery action 3: Re-assert PM=0 (CAM) if firmware entered power-save
                if pm_val != 0 && pm_val != 0xffffffff {
                    log::info!("bwfmd: [WATCHDOG] re-asserting PM=0 (was {pm_val})");
                    let pm_set = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_PM, 202, bcdc::BWFM_PM_CAM);
                    let _ = bcdc_transceive(&mut self.sdhci, self.cc_base, &mut self.tx_seq, &mut self.tx_max, &pm_set, None);
                }
                // Recovery action 4: Trial read from F2 FIFO to check for pending un-signaled data.
                let mut trial_buf = vec![0u8; 2048];
                if let Ok(()) = self.sdhci.cmd53_read(2, self.cc_base, false, &mut trial_buf) {
                    if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&trial_buf) {
                        self.tx_max = maxseq;
                        log::info!("bwfmd: [WATCHDOG] trial read recovered frame on chan {chan}, max_seq={maxseq}");
                        self.last_rx_frame = Instant::now();
                        self.watchdog_stall_logged = false;
                        self.poll_frames += 1;
                        if chan == sdpcm::SDPCM_CHANNEL_DATA {
                            if let Ok(eth) = sdpcm::unpack_data_payload(&payload) {
                                self.rx_bytes += eth.len() as u64;
                                self.rx_queue.push_back(eth.to_vec());
                            }
                        }
                    }
                }
            }
        }

        // Prompt RX polling mechanisms:
        // 1. Busy-poll window: if traffic was active recently (within 100 ms), attempt reading
        //    F2 directly without checking backplane INTSTATUS on every tick.
        let busy_window = OPT_BUSY_POLL_SKIP_INTSTATUS
            && (self.last_rx_active.elapsed() < Duration::from_millis(100));

        // 2. CCCR 0x05 (Interrupt Pending): bit 2 (0x04) indicates Function 2 has data waiting.
        //    A single CMD52 byte read is much faster than backplane register access.
        let intpend = self.sdhci.cmd52_read(0, 0x05).unwrap_or(0);
        let f2_pending = (intpend & 0x04) != 0;

        // 3. Periodic trial read: if no frame received for 20 ms, probe F2 directly so frames
        //    never sit waiting in hardware FIFO longer than 20 ms.
        let periodic_trial = self.last_rx_frame.elapsed() >= Duration::from_millis(20);

        // 4. Backplane SDIO device core INTSTATUS check (fallback for mailbox interrupts).
        let has_frame = if busy_window || f2_pending || periodic_trial {
            true
        } else {
            let (_intstat, hf) = poll_sdio_intstatus(&mut self.bp, &mut self.sdhci, self.sdio_dev_base);
            hf
        };

        if has_frame {
            // Maximum frames to drain per poll call; prevents starvation of
            // the TX path under sustained RX traffic.
            const MAX_FRAMES_PER_POLL: usize = 32;
            let max_frames = if OPT_MULTI_FRAME_DRAIN { MAX_FRAMES_PER_POLL } else { 1 };

            // Work buffer sized for one max-MTU Ethernet frame with headers.
            // 12 (SDPCM) + 4 (BDC) + 1500 (MTU) + padding rounds to 1536.
            // Allocate 2048 so a 512-padded 1500-byte frame always fits.
            let mut rx_buf = vec![0u8; 2048];
            let mut frames_this_poll = 0usize;
            let mut nextlen: usize = 0; // prefetch hint from previous frame's SW header

            loop {
                if frames_this_poll >= max_frames {
                    break;
                }

                if OPT_NEXTLEN_PREFETCH {
                    let req_len = if nextlen > 64 {
                        ((nextlen + 511) & !511).min(2048)
                    } else if nextlen > 0 {
                        (nextlen + 3) & !3
                    } else {
                        2048
                    };
                    rx_buf.resize(req_len, 0);
                } else {
                    rx_buf.resize(2048, 0);
                }

                mark(PH_RX_READ);
                let rd = self.sdhci.cmd53_read(2, self.cc_base, false, &mut rx_buf);
                mark(PH_POLL);
                match rd {
                    Ok(()) => {}
                    Err(_) => break,
                }

                match sdpcm::unpack_frame_info(&rx_buf) {
                    Ok((chan, _seq, maxseq, payload)) => {
                        self.tx_max = maxseq;
                        if OPT_NEXTLEN_PREFETCH {
                            nextlen = if rx_buf.len() >= sdpcm::SDPCM_HDR_LEN {
                                (rx_buf[6] as usize) << 4
                            } else {
                                0
                            };
                        }

                        // Received a valid frame: update watchdog and activity timers
                        self.last_rx_frame = Instant::now();
                        self.watchdog_stall_logged = false;
                        self.last_rx_active = Instant::now();
                        frames_this_poll += 1;
                        self.poll_frames += 1;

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
                                            match supp.state {
                                                eapol::SupplicantState::WaitingMsg1 => {
                                                    match supp.handle_msg1(eth) {
                                                        Ok(msg2) => {
                                                            log::info!("bwfmd: WPA2: received msg 1/4, sent msg 2/4");
                                                            let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &msg2);
                                                            self.tx_seq = self.tx_seq.wrapping_add(1);
                                                            let _ = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
                                                        }
                                                        Err(e) => {
                                                            log::warn!("bwfmd: WPA2: msg 1/4 error: {e}");
                                                        }
                                                    }
                                                }
                                                eapol::SupplicantState::WaitingMsg3 => {
                                                    match supp.handle_msg3(eth) {
                                                        Ok((msg4, _tk, gtk, gtk_id)) => {
                                                            log::info!("bwfmd: WPA2: received msg 3/4");

                                                            // 1. Transmit msg 4/4 unencrypted FIRST before installing keys
                                                            log::info!("bwfmd: WPA2: transmitting msg 4/4...");
                                                            let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &msg4);
                                                            self.tx_seq = self.tx_seq.wrapping_add(1);
                                                            let _ = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
                                                            log::info!("bwfmd: WPA2: sent msg 4/4: status=ok");

                                                            // Ensure msg 4/4 has cleared the TX FIFO before activating encryption
                                                            thread::sleep(Duration::from_millis(20));

                                                            // 2. Install Pairwise Key (index 0, algo AES-CCM)
                                                            log::info!("bwfmd: WPA2: installing pairwise key (index=0)...");
                                                            let pkey = bcdc::BwfmWsecKey::new_pairwise(supp.ap_mac, &supp.tk);
                                                            let pkey_req = bcdc::create_wsec_key_set(101, &pkey);
                                                            let _ = bcdc_transceive(&mut self.sdhci, self.cc_base, &mut self.tx_seq, &mut self.tx_max, &pkey_req, None);
                                                            log::info!("bwfmd: WPA2: pairwise key installed (index=0)");

                                                            // 3. Install Group Key (index=gtk_id, algo AES-CCM)
                                                            log::info!("bwfmd: WPA2: installing group key (index={gtk_id})...");
                                                            let gkey = bcdc::BwfmWsecKey::new_group(gtk_id, &gtk);
                                                            let gkey_req = bcdc::create_wsec_key_set(102, &gkey);
                                                            let _ = bcdc_transceive(&mut self.sdhci, self.cc_base, &mut self.tx_seq, &mut self.tx_max, &gkey_req, None);
                                                            log::info!("bwfmd: WPA2: group key installed (index={gtk_id})");

                                                            self.wpa_authenticated = true;
                                                            log::info!("bwfmd: WPA2: 4-way handshake complete, keys installed");
                                                        }
                                                        Err(e) => {
                                                            log::warn!("bwfmd: WPA2: msg 3/4 error: {e}");
                                                        }
                                                    }
                                                }
                                                eapol::SupplicantState::Authenticated => {
                                                    // Check if this is a group rekey (msg 1/2) or a retransmitted msg 3/4 or re-auth msg 1/4
                                                    if let Ok((group_msg2, new_gtk, gtk_id)) = supp.handle_group_msg1(eth) {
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
                                                        let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &group_msg2);
                                                        self.tx_seq = self.tx_seq.wrapping_add(1);
                                                        let _ = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
                                                        log::info!("bwfmd: WPA2: sent group rekey msg 2/2");
                                                    } else if let Ok(msg4) = supp.handle_retransmitted_msg3(eth) {
                                                        log::info!("bwfmd: WPA2: received retransmitted msg 3/4, answering with msg 4/4");
                                                        let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &msg4);
                                                        self.tx_seq = self.tx_seq.wrapping_add(1);
                                                        match self.sdhci.cmd53_write(2, self.cc_base, false, &frame) {
                                                            Ok(()) => log::info!("bwfmd: WPA2: sent retransmitted msg 4/4: status=ok"),
                                                            Err(e) => log::warn!("bwfmd: WPA2: sent retransmitted msg 4/4 failed: {e:?}"),
                                                        }
                                                    } else if let Ok(msg2) = supp.handle_msg1(eth) {
                                                        log::info!("bwfmd: WPA2: received re-authentication msg 1/4, sent msg 2/4");
                                                        let frame = sdpcm::pack_data_frame(self.tx_seq, 0, &msg2);
                                                        self.tx_seq = self.tx_seq.wrapping_add(1);
                                                        let _ = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
                                                    }
                                                }
                                                _ => {}
                                            }
                                        }
                                    } else {
                                        self.rx_bytes += eth.len() as u64;
                                        self.rx_queue.push_back(eth.to_vec());
                                    }
                                }
                                Err(e) => {
                                    log::warn!("bwfmd: unpack data payload error: {e}");
                                }
                            }
                        } else if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                            if let Ok((hdr, body)) = bcdc::parse_event_payload(&payload) {
                                if hdr.event_type == bcdc::BWFM_E_MULTICAST_DECODE_ERROR {
                                    if self.wpa_authenticated {
                                        log::warn!(
                                            "bwfmd: EVENT type=51 (MULTICAST_DECODE_ERROR), status={}, reason={}, flags={}, auth_type={}, datalen={}, authenticated={}",
                                            hdr.status,
                                            hdr.reason,
                                            hdr.flags,
                                            hdr.auth_type,
                                            hdr.datalen,
                                            self.wpa_authenticated
                                        );
                                        if hdr.datalen > 0 {
                                            let dump_len = hdr.datalen.min(16).min(body.len());
                                            log::warn!("bwfmd: MULTICAST_DECODE_ERROR payload snippet: {:02x?}", &body[..dump_len]);
                                        }
                                    } else {
                                        log::debug!(
                                            "bwfmd: EVENT type=51 (MULTICAST_DECODE_ERROR pre-handshake), status={}, reason={}, flags={}, datalen={}",
                                            hdr.status,
                                            hdr.reason,
                                            hdr.flags,
                                            hdr.datalen
                                        );
                                    }
                                } else {
                                    log::info!(
                                        "bwfmd: EVENT type={} ({}), status={}, reason={}, flags={}",
                                        hdr.event_type,
                                        bcdc::event_name(hdr.event_type),
                                        hdr.status,
                                        hdr.reason,
                                        hdr.flags
                                    );
                                }
                                match hdr.event_type {
                                    bcdc::BWFM_E_ROAM => {
                                        log::warn!("bwfmd: ROAM event status={}, reason={}", hdr.status, hdr.reason);
                                        if hdr.addr != [0u8; 6] && hdr.addr != [0xff; 6] {
                                            self.ap_bssid = hdr.addr;
                                        }
                                        self.wpa_authenticated = false;
                                        if let Some(supp) = self.supplicant.as_mut() {
                                            supp.reset_for_reassoc(self.ap_bssid);
                                        }
                                        // Query current channel via chanspec iovar
                                        let ch_req = bcdc::create_iovar_get("chanspec", 310, 4);
                                        if let Ok(data) = self.bcdc_dcmd(&ch_req) {
                                            if data.len() >= 2 {
                                                let cspec = u16::from_le_bytes(data[0..2].try_into().unwrap());
                                                self.associated_channel = bcdc::chanspec_to_channel(cspec);
                                                log::info!("bwfmd: roamed to channel {}", self.associated_channel);
                                            }
                                        }
                                    }
                                    bcdc::BWFM_E_LINK => {
                                        log::info!("bwfmd: LINK event status={}, reason={}", hdr.status, hdr.reason);
                                    }
                                    bcdc::BWFM_E_SET_SSID => {
                                        log::info!("bwfmd: SET_SSID event status={}, reason={}", hdr.status, hdr.reason);
                                    }
                                    bcdc::BWFM_E_DEAUTH
                                    | bcdc::BWFM_E_DEAUTH_IND
                                    | bcdc::BWFM_E_DISASSOC
                                    | bcdc::BWFM_E_DISASSOC_IND => {
                                        log::warn!(
                                            "bwfmd: disconnected from network: event {} ({}), status={}, reason={}",
                                            hdr.event_type,
                                            bcdc::event_name(hdr.event_type),
                                            hdr.status,
                                            hdr.reason
                                        );
                                        self.associated = false;
                                        self.wpa_authenticated = false;
                                    }
                                    _ => {}
                                }
                            }
                        }

                        // For multi-frame drain: re-check INTSTATUS before reading the next frame
                        // so we never attempt a read on an empty FIFO.
                        if OPT_MULTI_FRAME_DRAIN {
                            if !OPT_BUSY_POLL_SKIP_INTSTATUS || nextlen == 0 {
                                let (_is, hf) = poll_sdio_intstatus(&mut self.bp, &mut self.sdhci, self.sdio_dev_base);
                                if !hf {
                                    break;
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        }

        // RX processing may have returned credits (max_seq): send queued frames.
        self.drain_tx_queue();

        // Periodic 10-second traffic statistics log
        if self.last_stats_log.elapsed() >= Duration::from_secs(10) {
            let credits = sdpcm::tx_credits(self.tx_seq, self.tx_max);
            log::info!(
                "bwfmd: [STATS 10s] TX: bytes={}, ipv4={}, arp={}, eapol={}, other={}, dropped_credits={} | RX: bytes={}, ipv4={}, arp={}, eapol={}, other={} | credits={}, seq={}, max_seq={}, poll_frames={} | txq={}, credit_stalls={}, txq_drops={}",
                self.tx_bytes,
                self.tx_ipv4,
                self.tx_arp,
                self.tx_eapol,
                self.tx_other,
                self.tx_dropped_credits,
                self.rx_bytes,
                self.rx_ipv4,
                self.rx_arp,
                self.rx_eapol,
                self.rx_other,
                credits,
                self.tx_seq,
                self.tx_max,
                self.poll_frames,
                self.tx_queue.len(),
                self.tx_credit_stalls,
                self.tx_queue_drops,
            );
            self.last_stats_log = Instant::now();
            if self.associated && self.wpa_authenticated {
                mark(PH_DIAG);
                self.query_firmware_diagnostics("STATS 10s");
                mark(PH_POLL);
            }
        }
    }

    /// Put one Ethernet frame on the bus. Caller has checked for a TX credit.
    fn send_data_frame(&mut self, buf: &[u8]) -> Result<()> {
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

        mark(PH_TX_WRITE);
        let r = self.sdhci.cmd53_write(2, self.cc_base, false, &frame);
        mark(PH_SCHEME);
        match r {
            Ok(()) => {
                self.tx_bytes += buf.len() as u64;
                self.last_rx_active = Instant::now();
                Ok(())
            }
            Err(e) => {
                log::error!("bwfmd: write_packet cmd53 error: {e}");
                Err(Error::new(EIO))
            }
        }
    }

    /// Send queued frames while credits last (at most TX_DRAIN_PER_POLL per call). A bus write
    /// error drops that frame (counted) and ends the drain.
    fn drain_tx_queue(&mut self) {
        let mut sent = 0;
        while sent < TX_DRAIN_PER_POLL && self.tx_ok() {
            let Some(frame) = self.tx_queue.pop_front() else { break };
            if self.send_data_frame(&frame).is_err() {
                self.tx_queue_drops += 1;
                break;
            }
            sent += 1;
        }
    }

    fn tx_ok(&self) -> bool {
        sdpcm::tx_has_credits(self.tx_seq, self.tx_max)
    }

    fn bcdc_dcmd(&mut self, msg: &[u8]) -> Result<Vec<u8>> {
        let frame = sdpcm::pack_control_frame(self.tx_seq, msg);
        self.tx_seq = self.tx_seq.wrapping_add(1);

        self.sdhci.cmd53_write(2, self.cc_base, false, &frame)?;

        let mut rx_buf = vec![0u8; 2048];
        // Hard wall-clock limit: each failed F2 read may itself wait up to a second inside sdhcid, so counting
        // iterations (100 x 5 ms) is not a bound. Give up and let the caller recover.
        let deadline = Instant::now() + BCDC_TIMEOUT;
        for _ in 0..100 {
            if Instant::now() >= deadline {
                log::warn!("bwfmd: BCDC response timed out after {:?}", BCDC_TIMEOUT);
                break;
            }
            thread::sleep(Duration::from_millis(5));
            match self.sdhci.cmd53_read(2, self.cc_base, false, &mut rx_buf) {
                Ok(()) => {
                    if let Ok((chan, _seq, maxseq, payload)) = sdpcm::unpack_frame_info(&rx_buf) {
                        self.tx_max = maxseq;
                        if chan == sdpcm::SDPCM_CHANNEL_CONTROL {
                            let (status, data) = bcdc::parse_dcmd_response(&payload)
                                .map_err(|e| {
                                    log::warn!("bwfmd: BCDC parse error: {e}");
                                    Error::new(EIO)
                                })?;
                            if status != 0 {
                                log::debug!(
                                    "bwfmd: bcdc_dcmd status error {} ({}: {})",
                                    status,
                                    status as i32,
                                    bcdc::status_name(status)
                                );
                                return Err(Error::new(EIO));
                            }
                            return Ok(data);
                        } else if chan == sdpcm::SDPCM_CHANNEL_DATA {
                            if let Ok(eth) = sdpcm::unpack_data_payload(&payload) {
                                self.rx_bytes += eth.len() as u64;
                                self.rx_queue.push_back(eth.to_vec());
                            }
                        }
                    }
                }
                Err(e) => {
                    log::debug!("bwfmd: waiting for BCDC response: {e}");
                }
            }
        }

        Err(Error::new(ETIMEDOUT))
    }

    fn query_firmware_diagnostics(&mut self, context: &str) {
        // Periodic firmware diagnostics (RSSI/channel/counters DCMDs) are OFF by default: they block the only thread
        // (and so the scheme and smolnetd) on firmware round trips, and one never answered (Pi: [HANG] phase 7 for
        // good). Create /etc/net/bwfm-diag to turn them back on for debugging.
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if !*ON.get_or_init(|| std::path::Path::new("/etc/net/bwfm-diag").exists()) {
            return;
        }
        // Every DCMD can wait up to 500 ms for its response while data frames keep arriving, and a full
        // pass is up to six of them: that held the main thread (and with it the scheme) for 3+ s under load
        // ([HANG] phase 7). Stop issuing DCMDs after a 300 ms budget; the rest is optional detail.
        let diag_start = Instant::now();
        let late = || diag_start.elapsed() > Duration::from_millis(300);
        // 1. BWFM_C_GET_BSSID: non-zero = still associated; update ap_bssid
        let bssid_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_BSSID, 301, 6);
        let bssid_assoc = if let Ok(data) = self.bcdc_dcmd(&bssid_req) {
            if data.len() >= 6 && data[..6] != [0u8; 6] && data[..6] != [0xff; 6] {
                self.ap_bssid.copy_from_slice(&data[..6]);
                true
            } else {
                false
            }
        } else {
            false
        };

        // 2. RSSI (BWFM_C_GET_RSSI): returns int32 in first 4 bytes of scb_val buffer
        let rssi_req_ap = bcdc::create_scb_dcmd_get(bcdc::BWFM_C_GET_RSSI, 302, self.ap_bssid);
        let mut rssi = if let Ok(data) = self.bcdc_dcmd(&rssi_req_ap) {
            if data.len() >= 4 {
                i32::from_le_bytes(data[0..4].try_into().unwrap())
            } else {
                0
            }
        } else {
            0
        };

        if rssi == 0 && !late() {
            // Fallback 1: scb_val with ea=0 (wildcard / current BSS)
            let rssi_req_zero = bcdc::create_scb_dcmd_get(bcdc::BWFM_C_GET_RSSI, 302, [0u8; 6]);
            if let Ok(data) = self.bcdc_dcmd(&rssi_req_zero) {
                if data.len() >= 4 {
                    rssi = i32::from_le_bytes(data[0..4].try_into().unwrap());
                }
            }
        }

        if rssi == 0 && !late() {
            // Fallback 2: 16-byte scb_val buffer
            let rssi_req_16 = bcdc::create_scb_dcmd_get_len(bcdc::BWFM_C_GET_RSSI, 302, self.ap_bssid, 16);
            if let Ok(data) = self.bcdc_dcmd(&rssi_req_16) {
                if data.len() >= 4 {
                    rssi = i32::from_le_bytes(data[0..4].try_into().unwrap());
                }
            }
        }

        // 3. Channel: BWFM_C_GET_CHANNEL (cmd 29, 12 bytes: struct channel_info { int hw_channel, target_channel, scan_channel })
        let chan_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_CHANNEL, 303, 12);
        let mut hw_chan = 0i32;
        let mut target_chan = 0i32;
        let mut scan_chan = 0i32;
        if late() {
            // out of budget
        } else if let Ok(data) = self.bcdc_dcmd(&chan_req) {
            if data.len() >= 4 {
                hw_chan = i32::from_le_bytes(data[0..4].try_into().unwrap());
            }
            if data.len() >= 8 {
                target_chan = i32::from_le_bytes(data[4..8].try_into().unwrap());
            }
            if data.len() >= 12 {
                scan_chan = i32::from_le_bytes(data[8..12].try_into().unwrap());
            }
        }
        let channel = if hw_chan > 0 {
            hw_chan as u32
        } else {
            let chanspec_req = bcdc::create_iovar_get("chanspec", 304, 4);
            if late() {
                self.associated_channel as u32
            } else if let Ok(data) = self.bcdc_dcmd(&chanspec_req) {
                if data.len() >= 4 {
                    u32::from_le_bytes(data[0..4].try_into().unwrap()) & 0xff
                } else {
                    self.associated_channel as u32
                }
            } else {
                self.associated_channel as u32
            }
        };
        if target_chan > 0 {
            self.associated_channel = target_chan as u8;
        } else if channel > 0 {
            self.associated_channel = channel as u8;
        }

        // 4. "counters" iovar: dump numbers only
        let cnt_req = bcdc::create_iovar_get("counters", 305, 1024);
        let counters = if let Ok(data) = self.bcdc_dcmd(&cnt_req) {
            bcdc::FirmwareCounters::parse(&data)
        } else {
            None
        };

        if let Some(cnt) = counters {
            log::info!(
                "bwfmd: [{context} FW-DIAG] associated={}, rssi={} dBm, channel={} (hw={}, target={}, scan={}), fw_counters(v={}, len={}): rxframe={}, rxucast={}, rxbcast={}, rxmulti={}, rxbeacon={}, rxbadfcs={}, txframe={}, txerror={}, rxerror={}, rxoflo={}",
                bssid_assoc,
                rssi,
                channel,
                hw_chan,
                target_chan,
                scan_chan,
                cnt.version,
                cnt.length,
                cnt.rxframe,
                cnt.rxucast,
                cnt.rxbcast,
                cnt.rxmulti,
                cnt.rxbeacon,
                cnt.rxbadfcs,
                cnt.txframe,
                cnt.txerror,
                cnt.rxerror,
                cnt.rxoflo
            );
        } else {
            log::info!(
                "bwfmd: [{context} FW-DIAG] associated={}, rssi={} dBm, channel={}, fw_counters=<unavailable>",
                bssid_assoc,
                rssi,
                channel
            );
        }
    }
}

impl NetworkAdapter for BwfmdAdapter {
    fn link_up(&mut self) -> Option<bool> {
        let up = self.associated && self.wpa_authenticated;
        log::info!("bwfmd: scheme call: link_up() -> {up}");
        Some(up)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        log::info!("bwfmd: scheme call: mac_address()");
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

    /// Never blocks: with no TX credit the frame is queued (bounded); when the queue is full the
    /// frame is dropped and counted, and Ok is returned so the caller is not stalled.
    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.associated || !self.wpa_authenticated {
            return Err(Error::new(syscall::ENETDOWN));
        }

        // Keep ordering: older queued frames go first.
        if !self.tx_queue.is_empty() {
            self.drain_tx_queue();
        }

        if self.tx_queue.is_empty() && self.tx_ok() {
            return match self.send_data_frame(buf) {
                Ok(()) => Ok(buf.len()),
                Err(e) => Err(e),
            };
        }

        self.tx_credit_stalls += 1;
        if self.tx_queue.len() >= TX_QUEUE_MAX {
            self.tx_queue_drops += 1;
            self.tx_dropped_credits += 1;
            return Ok(buf.len());
        }
        self.tx_queue.push_back(buf.to_vec());
        Ok(buf.len())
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

    // Enable Function 1 and Function 2 interrupts in CCCR 0x04 (IEN0 master | IEN1 | IEN2 = 0x07)
    let _ = sdhci.cmd52_write(0, 0x04, 0x07);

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

    // 4. Set event mask to enable ESCAN_RESULT (69) and standard diagnostic events
    log::info!("bwfmd: [M3] Setting event mask for escan results and link events...");
    let evmask = bcdc::build_event_mask(&[
        bcdc::BWFM_E_SET_SSID,
        bcdc::BWFM_E_JOIN,
        bcdc::BWFM_E_AUTH,
        bcdc::BWFM_E_AUTH_IND,
        bcdc::BWFM_E_DEAUTH,
        bcdc::BWFM_E_DEAUTH_IND,
        bcdc::BWFM_E_ASSOC,
        bcdc::BWFM_E_ASSOC_IND,
        bcdc::BWFM_E_REASSOC,
        bcdc::BWFM_E_REASSOC_IND,
        bcdc::BWFM_E_DISASSOC,
        bcdc::BWFM_E_DISASSOC_IND,
        bcdc::BWFM_E_LINK,
        bcdc::BWFM_E_MIC_ERROR,
        bcdc::BWFM_E_ROAM,
        bcdc::BWFM_E_TXFAIL,
        bcdc::BWFM_E_EAPOL_MSG,
        bcdc::BWFM_E_BCNLOST_MSG,
        bcdc::BWFM_E_RADIO,
        bcdc::BWFM_E_PSM_WATCHDOG,
        bcdc::BWFM_E_ICV_ERROR,
        bcdc::BWFM_E_UNICAST_DECODE_ERROR,
        bcdc::BWFM_E_MULTICAST_DECODE_ERROR,
        bcdc::BWFM_E_IF,
        bcdc::BWFM_E_RSSI,
        bcdc::BWFM_E_ESCAN_RESULT,
    ]);
    let evmask_req = bcdc::create_iovar_set("event_msgs", reqid, &evmask);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &evmask_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set event_msgs: {err}");
    }
    let evmask_bsscfg = bcdc::create_bsscfg_iovar_set("event_msgs", reqid, 0, &evmask);
    reqid = reqid.wrapping_add(1);
    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &evmask_bsscfg, Some(&mut early_events));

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

    // Disable firmware auto-roaming (roam_off=1) before bringing interface UP
    log::info!("bwfmd: [M3] Disabling firmware roaming (roam_off=1)...");
    let roam_off_req = bcdc::create_iovar_set_u32("roam_off", reqid, 1);
    reqid = reqid.wrapping_add(1);
    if let Err(err) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &roam_off_req, Some(&mut early_events)) {
        log::warn!("bwfmd: failed to set roam_off=1: {err}");
    }

    // Disable 802.11v WNM and BSS transition management (Task 1)
    if OPT_DISABLE_WNM {
        log::info!("bwfmd: [M3] Disabling 802.11v WNM / BTM (wnm=0, wnm_bsstrans_resp=0)...");
        for var_name in &["wnm", "wnm_bsstrans_resp"] {
            let set_req = bcdc::create_iovar_set_u32(var_name, reqid, 0);
            reqid = reqid.wrapping_add(1);
            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &set_req, Some(&mut early_events));

            let get_req = bcdc::create_iovar_get(var_name, reqid, 4);
            reqid = reqid.wrapping_add(1);
            if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &get_req, Some(&mut early_events)) {
                if data.len() >= 4 {
                    let val = u32::from_le_bytes(data[..4].try_into().unwrap());
                    log::info!("bwfmd: [M3] iovar '{var_name}' confirmed value: {val}");
                }
            }
        }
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
    let mut discovered_candidates: Vec<bcdc::BssCandidate> = Vec::new();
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
                        match bcdc::parse_escan_candidates(body) {
                            Ok(cands) => {
                                let count = cands.len();
                                for c in cands {
                                    found_channels.insert(c.channel);
                                    discovered_candidates.push(c);
                                    network_count += 1;
                                }
                                log::info!(
                                    "bwfmd: [M3] Escan partial result: {} network(s) in batch (total so far: {})",
                                    count,
                                    network_count
                                );
                            }
                            Err(e) => {
                                log::debug!("bwfmd: parse_escan_candidates: {e}");
                            }
                        }
                        false
                    } else if hdr.status == bcdc::BWFM_E_STATUS_SUCCESS {
                        if let Ok(cands) = bcdc::parse_escan_candidates(body) {
                            for c in cands {
                                found_channels.insert(c.channel);
                                discovered_candidates.push(c);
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

        // Ensure firmware roaming is disabled (roam_off=1) prior to join
        let roam_req = bcdc::create_iovar_set_u32("roam_off", reqid, 1);
        reqid = reqid.wrapping_add(1);
        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &roam_req, None);

        // Disable 802.11v WNM and BTM prior to join (Task 1)
        if OPT_DISABLE_WNM {
            for var_name in &["wnm", "wnm_bsstrans_resp"] {
                let set_req = bcdc::create_iovar_set_u32(var_name, reqid, 0);
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &set_req, None);

                let get_req = bcdc::create_iovar_get(var_name, reqid, 4);
                reqid = reqid.wrapping_add(1);
                if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &get_req, None) {
                    if data.len() >= 4 {
                        let val = u32::from_le_bytes(data[..4].try_into().unwrap());
                        log::info!("bwfmd: [M4] iovar '{var_name}' confirmed value: {val}");
                    }
                }
            }
        }

        // 6. Channel & Candidate BSS selection, join with up to 3 attempts
        //    attempt 1: band lock + BSSID + 20 MHz control-channel chanspec
        //    attempt 2: band lock, SSID only (firmware picks the BSS)
        //    attempt 3: band auto, SSID only (as M6.6 without restrictions)
        //    A rescan runs between attempts.
        let max_join_attempts = 3usize;
        let mut join_attempt = 0usize;
        let mut join_done = false;
        loop {
        join_attempt += 1;
        let restrict_this = OPT_RESTRICT_BSSID_CHANSPEC && join_attempt == 1;
        let lock_this = join_attempt <= 2;
        log::info!("bwfmd: join attempt {join_attempt}/{max_join_attempts}");
        let matching_candidates: Vec<&bcdc::BssCandidate> = discovered_candidates
            .iter()
            .filter(|c| c.ssid == ssid)
            .collect();

        log::info!("bwfmd: found {} candidate BSS(es) for target network", matching_candidates.len());
        for cand in &matching_candidates {
            log::info!(
                "bwfmd: candidate: channel={}, chanspec={:#06x}, rssi={} dBm, capability={:#06x}",
                cand.channel,
                cand.chanspec,
                cand.rssi,
                cand.capability
            );
        }

        let force_ch = env::var("BWFM_FORCE_CHANNEL")
            .ok()
            .and_then(|s| s.parse::<u8>().ok())
            .or(OPT_FORCE_CHANNEL);

        let chosen_candidate: Option<&bcdc::BssCandidate> = if let Some(forced) = force_ch {
            log::info!("bwfmd: OPT_FORCE_CHANNEL / BWFM_FORCE_CHANNEL active: forcing channel {forced}");
            matching_candidates
                .iter()
                .copied()
                .find(|c| c.channel == forced)
                .or_else(|| {
                    log::warn!("bwfmd: candidate on forced channel {forced} not found, selecting strongest RSSI");
                    matching_candidates.iter().copied().max_by_key(|c| c.rssi)
                })
        } else {
            matching_candidates.iter().copied().max_by_key(|c| c.rssi)
        };

        if !lock_this {
            log::info!("bwfmd: releasing band lock (WLC_SET_BAND=auto)");
            let band_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_BAND, reqid, bcdc::BWFM_BAND_AUTO);
            reqid = reqid.wrapping_add(1);
            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &band_req, None);
        }

        let join_dcmd_buf = if let Some(cand) = chosen_candidate {
            log::info!(
                "bwfmd: selected candidate on channel {}, chanspec={:#06x}, rssi={} dBm",
                cand.channel,
                cand.chanspec,
                cand.rssi
            );
            ap_bssid = cand.bssid;

            // Band locking (Task 2): restrict to 2.4 GHz when joining 2.4 GHz candidate
            let do_band_lock = lock_this && env::var("BWFM_BAND_LOCK").map(|v| v != "0").unwrap_or(OPT_BAND_LOCK_2G);
            if do_band_lock && cand.channel <= 14 {
                log::info!("bwfmd: locking band to 2.4 GHz (BWFM_BAND_2G / WLC_SET_BAND=142)...");
                let set_band_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_BAND, reqid, bcdc::BWFM_BAND_2G);
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &set_band_req, None);

                // Set join_pref to prefer 2.4 GHz band
                let pref = bcdc::create_join_pref_band(bcdc::BWFM_BAND_2G as u8);
                let pref_req = bcdc::create_iovar_set("join_pref", reqid, &pref);
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pref_req, None);

                // Query confirmed band
                let get_band_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_BAND, reqid, 4);
                reqid = reqid.wrapping_add(1);
                if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &get_band_req, None) {
                    if data.len() >= 4 {
                        let bval = u32::from_le_bytes(data[..4].try_into().unwrap());
                        log::info!("bwfmd: confirmed active band mode: {bval} (2=2.4GHz)");
                    }
                }
            }

            // Set assoc_listen to 10
            let assoc_listen_req = bcdc::create_iovar_set_u32("assoc_listen", reqid, 10);
            reqid = reqid.wrapping_add(1);
            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &assoc_listen_req, None);

            // Restrict join parameters to candidate BSSID & chanspec (Task 2)
            if restrict_this {
                let cs = bcdc::chanspec_20mhz(cand.channel);
                log::info!("bwfmd: restricting association to BSSID and 20 MHz chanspec={:#06x} (scan chanspec {:#06x})", cs, cand.chanspec);
                bcdc::create_join_dcmd(reqid, &ssid, Some(cand.bssid), Some(cs))
                    .unwrap_or_else(|_| bcdc::create_join_dcmd(reqid, &ssid, None, None).unwrap())
            } else {
                bcdc::create_join_dcmd(reqid, &ssid, None, None).unwrap()
            }
        } else {
            bcdc::create_join_dcmd(reqid, &ssid, None, None).unwrap()
        };

        // Set BWFM_C_SET_SSID (26) with serialized join params
        reqid = reqid.wrapping_add(1);
        if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &join_dcmd_buf, None) {
            if let Ok(ssid_struct) = bcdc::BwfmSsid::new(&ssid) {
                let ssid_fallback = bcdc::create_dcmd_set(bcdc::BWFM_C_SET_SSID, reqid, &ssid_struct.to_bytes());
                reqid = reqid.wrapping_add(1);
                let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ssid_fallback, None);
            }
        }

                // Wait for LINK / SET_SSID events (up to 10 seconds)
                let join_start = Instant::now();
                join_done = false;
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
                                                if hdr.addr != [0u8; 6] && hdr.addr != [0xff; 6] && hdr.addr != mac {
                                                    ap_bssid = hdr.addr;
                                                }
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

                if !associated {
                    log::warn!(
                        "bwfmd: join attempt {join_attempt}/{max_join_attempts} failed ({})",
                        if join_done { "firmware reported failure" } else { "timeout" }
                    );
                    if join_attempt < max_join_attempts {
                        thread::sleep(Duration::from_millis(500));
                        discovered_candidates = rescan_candidates(
                            &mut bp, &mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max,
                            &mut reqid, scan_ver, scan_type,
                        );
                        continue;
                    }
                }
                break;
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

                    if OPT_FORCE_PM_CAM {
                        // Query PM mode right after association
                        let pm_get_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_PM, reqid, 4);
                        reqid = reqid.wrapping_add(1);
                        let pm_assoc = if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pm_get_req, None) {
                            if data.len() >= 4 { u32::from_le_bytes(data[..4].try_into().unwrap()) } else { 0xffffffff }
                        } else {
                            0xffffffff
                        };
                        log::info!("bwfmd: firmware PM mode after association: {pm_assoc}");

                        // Force PM=0 (CAM, constantly awake: AP will never buffer frames for us)
                        let pm_set_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_PM, reqid, bcdc::BWFM_PM_CAM);
                        reqid = reqid.wrapping_add(1);
                        if let Err(e) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pm_set_req, None) {
                            log::warn!("bwfmd: failed to set PM=0: {e}");
                        } else {
                            log::info!("bwfmd: set PM=0 (CAM, constantly awake)");
                        }

                        // Disable firmware offloads (arp_ol, arpoe, ndoe) and MPC so host handles all packets
                        for &ol_var in &["arp_ol", "arpoe", "ndoe"] {
                            let ol_req = bcdc::create_iovar_set_u32(ol_var, reqid, 0);
                            reqid = reqid.wrapping_add(1);
                            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &ol_req, None);
                        }
                        let mpc_req = bcdc::create_iovar_set_u32("mpc", reqid, 0);
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &mpc_req, None);

                        // Enable allmulti so broadcast/multicast packets (ARP, etc.) are always forwarded
                        let allmulti_req = bcdc::create_iovar_set_u32("allmulti", reqid, 1);
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &allmulti_req, None);

                        // Re-assert event mask on interface to ensure link/deauth/roam events are reported
                        let evmask_req = bcdc::create_iovar_set("event_msgs", reqid, &evmask);
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &evmask_req, None);

                        let evmask_bsscfg = bcdc::create_bsscfg_iovar_set("event_msgs", reqid, 0, &evmask);
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &evmask_bsscfg, None);

                        // Enforce roam_off=1 post-association
                        let roam_req = bcdc::create_iovar_set_u32("roam_off", reqid, 1);
                        reqid = reqid.wrapping_add(1);
                        let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &roam_req, None);

                        let roam_get_req = bcdc::create_iovar_get("roam_off", reqid, 4);
                        reqid = reqid.wrapping_add(1);
                        if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &roam_get_req, None) {
                            if data.len() >= 4 {
                                let rval = u32::from_le_bytes(data[..4].try_into().unwrap());
                                log::info!("bwfmd: confirmed firmware roam_off mode: {rval}");
                            }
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

                                                                // 1. Transmit msg 4/4 unencrypted FIRST before installing keys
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

                                                                // Wait 20 ms to ensure msg 4/4 has physically cleared the TX FIFO over the air
                                                                thread::sleep(Duration::from_millis(20));

                                                                // 2. Install Pairwise Key (PTK)
                                                                log::info!("bwfmd: WPA2: installing pairwise key (index=0, len=16, algo=AES-CCM)...");
                                                                let pkey = bcdc::BwfmWsecKey::new_pairwise(ap_bssid, &tk);
                                                                let pkey_req = bcdc::create_wsec_key_set(reqid, &pkey);
                                                                reqid = reqid.wrapping_add(1);
                                                                if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pkey_req, None) {
                                                                    let pkey_dcmd = bcdc::create_wsec_key_dcmd(reqid, &pkey);
                                                                    reqid = reqid.wrapping_add(1);
                                                                    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pkey_dcmd, None);
                                                                }
                                                                log::info!("bwfmd: WPA2: pairwise key installed (index=0)");

                                                                // 3. Install Group Key (GTK)
                                                                log::info!("bwfmd: WPA2: installing group key (index={gtk_id}, len=16, algo=AES-CCM)...");
                                                                let gkey = bcdc::BwfmWsecKey::new_group(gtk_id, &gtk);
                                                                let gkey_req = bcdc::create_wsec_key_set(reqid, &gkey);
                                                                reqid = reqid.wrapping_add(1);
                                                                if let Err(_) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &gkey_req, None) {
                                                                    let gkey_dcmd = bcdc::create_wsec_key_dcmd(reqid, &gkey);
                                                                    reqid = reqid.wrapping_add(1);
                                                                    let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &gkey_dcmd, None);
                                                                }
                                                                log::info!("bwfmd: WPA2: group key installed (index={gtk_id})");

                                                                wpa_authenticated = true;
                                                                log::info!("bwfmd: WPA2: 4-way handshake complete");
                                                            }
                                                            Err(e) => {
                                                                log::warn!("bwfmd: WPA2: msg 3/4 error: {e}");
                                                            }
                                                        }
                                                    }
                                                } else if supplicant.state == eapol::SupplicantState::Authenticated {
                                                    if let Ok(msg4) = supplicant.handle_retransmitted_msg3(eth) {
                                                        log::info!("bwfmd: WPA2: received retransmitted msg 3/4, answering with msg 4/4");
                                                        let frame = sdpcm::pack_data_frame(tx_seq, 0, &msg4);
                                                        tx_seq = tx_seq.wrapping_add(1);
                                                        match sdhci.cmd53_write(2, cc_core.base, false, &frame) {
                                                            Ok(()) => log::info!("bwfmd: WPA2: sent retransmitted msg 4/4: status=ok"),
                                                            Err(e) => log::warn!("bwfmd: WPA2: sent retransmitted msg 4/4 failed: {e:?}"),
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    } else if chan == sdpcm::SDPCM_CHANNEL_EVENT {
                                        if let Ok((hdr, _)) = bcdc::parse_event_payload(&payload) {
                                            if hdr.event_type == bcdc::BWFM_E_MULTICAST_DECODE_ERROR {
                                                log::debug!(
                                                    "bwfmd: WPA2: EVENT type=51 (MULTICAST_DECODE_ERROR pre-handshake), status={}, reason={}, flags={}, datalen={}",
                                                    hdr.status,
                                                    hdr.reason,
                                                    hdr.flags,
                                                    hdr.datalen
                                                );
                                            } else {
                                                log::info!(
                                                    "bwfmd: WPA2: EVENT type={} ({}), status={}, reason={}, flags={}",
                                                    hdr.event_type,
                                                    bcdc::event_name(hdr.event_type),
                                                    hdr.status,
                                                    hdr.reason,
                                                    hdr.flags
                                                );
                                            }
                                            if hdr.event_type == bcdc::BWFM_E_DEAUTH
                                                || hdr.event_type == bcdc::BWFM_E_DEAUTH_IND
                                                || hdr.event_type == bcdc::BWFM_E_DISASSOC
                                                || hdr.event_type == bcdc::BWFM_E_DISASSOC_IND
                                            {
                                                log::warn!(
                                                    "bwfmd: WPA2: AP dropped association: event {} ({}), reason {}",
                                                    hdr.event_type,
                                                    bcdc::event_name(hdr.event_type),
                                                    hdr.reason
                                                );
                                                break;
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
                        if OPT_FORCE_PM_CAM {
                            // Enforce PM=0 (CAM) after handshake completes
                            let pm_req = bcdc::create_dcmd_set_u32(bcdc::BWFM_C_SET_PM, reqid, bcdc::BWFM_PM_CAM);
                            reqid = reqid.wrapping_add(1);
                            let _ = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pm_req, None);

                            let pm_check_req = bcdc::create_dcmd_get(bcdc::BWFM_C_GET_PM, reqid, 4);
                            let confirmed_pm = if let Ok(data) = bcdc_transceive(&mut sdhci, cc_core.base, &mut tx_seq, &mut tx_max, &pm_check_req, None) {
                                if data.len() >= 4 { u32::from_le_bytes(data[..4].try_into().unwrap()) } else { 0xffffffff }
                            } else {
                                0xffffffff
                            };
                            log::info!("bwfmd: WPA2: confirmed firmware PM mode: {confirmed_pm}");
                        }
                        active_supplicant = Some(supplicant);
                    } else {
                        log::warn!("bwfmd: WPA2: 4-way handshake timed out");
                    }
                } else if !join_done {
                    log::warn!("bwfmd: association timed out after 10s");
                }
    } else {
        log::warn!("bwfmd: credentials not available in /etc/net/wifi.toml; interface will start unassociated");
    }

    // =========================================================================
    // MILESTONE 4: Network Scheme Serving (network.wlan.bwfm)
    // =========================================================================
    log::info!("bwfmd: [M4] Starting network scheme (network.wlan.bwfm)...");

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
        ap_bssid,
        tx_seq,
        tx_max,
        rx_queue: VecDeque::new(),
        supplicant: active_supplicant,
        tx_bytes: 0,
        tx_ipv4: 0,
        tx_arp: 0,
        tx_eapol: 0,
        tx_other: 0,
        tx_dropped_credits: 0,
        tx_queue: VecDeque::new(),
        tx_credit_stalls: 0,
        tx_queue_drops: 0,
        rx_bytes: 0,
        rx_ipv4: 0,
        rx_arp: 0,
        rx_eapol: 0,
        rx_other: 0,
        last_stats_log: Instant::now(),
        last_rx_active: Instant::now() - Duration::from_secs(1),
        last_rx_frame: Instant::now(),
        watchdog_stall_logged: false,
        poll_frames: 0,
    };

    let tick_interval = if OPT_TICK_1MS {
        Duration::from_millis(1)
    } else {
        Duration::from_millis(5)
    };
    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("bwfmd: failed to create tick pipe");
    thread::Builder::new()
        .name("bwfmd-tick".into())
        .spawn(move || {
            let idle = std::fs::read_to_string("/etc/net/wifi-tick-ms")
                .ok()
                .and_then(|t| t.trim().parse::<u64>().ok())
                .unwrap_or(20)
                .clamp(1, 1000);
            loop {
            // /etc/net/wifi-tick-ms overrides the idle tick (default 20): test knob, see wilcd.
            thread::sleep(if TICK_FAST.load(std::sync::atomic::Ordering::Relaxed) {
                tick_interval
            } else {
                Duration::from_millis(idle)
            });
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
            }
        })
        .expect("bwfmd: failed to spawn tick thread");

    daemon::Daemon::new_unsupervised(move |daemon| {
        let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.wlan.bwfm".to_string());

        user_data! {
            enum Source {
                Tick,
                Scheme,
            }
        }

        // The tick pipe must be NON-blocking: events are edge-style and can be stale (the byte was already
        // drained by an earlier read), and a blocking read here then parks the scheme thread until the next tick
        // (kernel `sys:wakeup` showed the handler blocked in PipeRead::read while netstack requests waited ~3 ticks).
        let _ = syscall::fcntl(tick_rx.as_raw_fd() as usize, syscall::F_SETFL, syscall::O_NONBLOCK);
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
        let (mut ev_tick, mut ev_scheme, mut tick_us, mut poll_us) = (0u64, 0u64, 0u64, 0u64);
        // Diagnostics: /etc/net/wifi-nopoll (exists) = never poll the bus from the loop (measures pure wake latency).
        let nopoll = std::path::Path::new("/etc/net/wifi-nopoll").exists();
        let mut last_ev_log = Instant::now();
        let mut event_queue = event_queue;
        spawn_hang_monitor();
        loop {
            mark(PH_IDLE);
            let event = match event_queue.next() {
                Some(Ok(event)) => event,
                Some(Err(e)) if e.errno() == syscall::EINTR => continue,
                Some(Err(e)) => panic!("bwfmd: event queue error: {e}"),
                None => break,
            };

            // A scheme request is answered at once: poll_hw() is ~6 ms of SDIO PIO work, so running it before
            // every tick() made each netstack read wait for it (rtt p50 2.25 ms, which cost smolnetd a
            // round trip per poll). The bus work (RX, TX queue drain, stats) runs on the 1-5 ms tick only.
            match event.user_data {
                Source::Tick => {
                    ev_tick += 1;
                    let _ = tick_rx.read(&mut drain);
                    if !nopoll {
                        let t0 = Instant::now();
                        scheme.adapter_mut().poll_hw();
                        poll_us += t0.elapsed().as_micros() as u64;
                    }
                }
                Source::Scheme => ev_scheme += 1,
            }
            mark(PH_SCHEME);
            let t0 = Instant::now();
            let _ = scheme.tick();
            tick_us += t0.elapsed().as_micros() as u64;
            if last_ev_log.elapsed() >= Duration::from_secs(10) {
                log::info!(
                    "bwfmd: main loop wakeups in {} s: tick {} scheme {}; scheme.tick() total {} us; poll_hw total {} us",
                    last_ev_log.elapsed().as_secs(), ev_tick, ev_scheme, tick_us, poll_us
                );
                poll_us = 0;
                last_ev_log = Instant::now();
                ev_tick = 0;
                ev_scheme = 0;
                tick_us = 0;
            }
            if matches!(event.user_data, Source::Scheme) && !scheme.adapter().tx_queue.is_empty() {
                // Frames just written by netstack: put them on the bus now, not on the next tick.
                scheme.adapter_mut().drain_tx_queue();
            }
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
