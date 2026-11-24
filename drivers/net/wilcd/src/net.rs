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

//! Network Scheme serving for Atmel/Microchip ATWILC1000/3000 Wi-Fi.
//!
//! Milestone 4: Serves `network.wlan0` to the Redox network stack using `driver-network`.
//! Allows `dhcpd` to configure an IP address over Wi-Fi.
//!
//! Sourced from Atmel WILC3000 Linux driver release v11.3 (wilc_wlan.c:1114-1152, 1240-1300).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::process;
use std::thread;
use std::time::{Duration, Instant};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventFlags, EventQueue};
use sdhcid::sdhci::Sdhci;
use syscall::{Error, Result};

/// Frames waiting for the poll loop to put them on the bus (write_packet never touches the bus).
const TX_QUEUE_MAX: usize = 64;
/// Upper bound on bus time spent sending queued frames per poll_hw call.
const TX_BUDGET: Duration = Duration::from_millis(30);

// Progress markers for the hang monitor. wilcd runs two threads: the I/O thread owns the SDIO bus (RX, TX
// drain, stats, firmware queries) and the scheme thread serves smolnetd from shared queues only, so no
// netstack request can ever wait for the bus.
static IO_PHASE: AtomicU32 = AtomicU32::new(0);
static IO_SINCE_MS: AtomicU64 = AtomicU64::new(0);
static SCH_PHASE: AtomicU32 = AtomicU32::new(0);
static SCH_SINCE_MS: AtomicU64 = AtomicU64::new(0);
static SCH_OP: AtomicU32 = AtomicU32::new(0);
static EPOCH: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
// I/O thread phases
const IO_SLEEP: u32 = 1;
const IO_RX: u32 = 2;
const IO_TX: u32 = 3;
const IO_STATS: u32 = 4;
const IO_FWQ: u32 = 5;
// scheme thread phases
const SC_IDLE: u32 = 1;
const SC_TICK: u32 = 2;
// scheme operations (SCH_OP)
const OP_NONE: u32 = 0;
const OP_LINK: u32 = 10;
const OP_MAC: u32 = 11;
const OP_READ: u32 = 12;
const OP_WRITE: u32 = 13;
const OP_AVAIL: u32 = 14;

fn now_ms() -> u64 {
    EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64
}

fn mark_io(phase: u32) {
    IO_PHASE.store(phase, Ordering::Relaxed);
    IO_SINCE_MS.store(now_ms(), Ordering::Relaxed);
}

fn mark_sch(phase: u32) {
    SCH_PHASE.store(phase, Ordering::Relaxed);
    SCH_SINCE_MS.store(now_ms(), Ordering::Relaxed);
}

fn io_phase_name(p: u32) -> &'static str {
    match p {
        IO_SLEEP => "io sleep",
        IO_RX => "RX poll (bus)",
        IO_TX => "TX drain (bus)",
        IO_STATS => "stats",
        IO_FWQ => "firmware counter query (bus)",
        _ => "?",
    }
}

fn op_name(o: u32) -> &'static str {
    match o {
        OP_LINK => "link_up",
        OP_MAC => "mac_address",
        OP_READ => "read_packet",
        OP_WRITE => "write_packet",
        OP_AVAIL => "available_for_read",
        _ => "driver-network tick internals (request/response socket I/O)",
    }
}

/// Separate thread: reports once per stall when the I/O thread or the scheme thread stays in one
/// phase for 3 s. The report goes to the notes files (std::fs only) and to the async log.
fn spawn_hang_monitor(shared: Arc<Shared>) {
    let _ = thread::Builder::new().name("wilcd-hang".into()).spawn(move || {
        let mut rep_io: u64 = u64::MAX;
        let mut rep_sc: u64 = u64::MAX;
        loop {
            thread::sleep(Duration::from_millis(500));
            let now = now_ms();
            // I/O thread
            let (ph, since) = (IO_PHASE.load(Ordering::Relaxed), IO_SINCE_MS.load(Ordering::Relaxed));
            if ph != 0 && ph != IO_SLEEP {
                if now.saturating_sub(since) >= 3000 && rep_io != since {
                    rep_io = since;
                    let m = format!("[HANG] I/O thread in phase {ph} ({}) for {} ms", io_phase_name(ph), now - since);
                    crate::bus::note(&m);
                    log::error!("wilcd: {m}");
                } else if now.saturating_sub(since) < 3000 && rep_io != u64::MAX {
                    rep_io = u64::MAX;
                    crate::bus::note(&format!("[HANG] I/O thread moving again (phase {ph})"));
                }
            }
            // scheme thread
            let (ph, since) = (SCH_PHASE.load(Ordering::Relaxed), SCH_SINCE_MS.load(Ordering::Relaxed));
            if ph == SC_TICK {
                if now.saturating_sub(since) >= 3000 && rep_sc != since {
                    rep_sc = since;
                    let op = SCH_OP.load(Ordering::Relaxed);
                    let m = format!(
                        "[HANG] scheme thread in tick for {} ms, last op {} ({}); write calls {}, read calls {}, rx queue {}, tx queue {}",
                        now - since,
                        op,
                        op_name(op),
                        shared.write_calls.load(Ordering::Relaxed),
                        shared.read_calls.load(Ordering::Relaxed),
                        shared.rx.lock().map(|q| q.len()).unwrap_or(0),
                        shared.tx.lock().map(|q| q.len()).unwrap_or(0),
                    );
                    crate::bus::note(&m);
                    log::error!("wilcd: {m}");
                } else if now.saturating_sub(since) < 3000 && rep_sc != u64::MAX {
                    rep_sc = u64::MAX;
                    crate::bus::note("[HANG] scheme thread moving again");
                }
            }
        }
    });
}

/// State shared between the I/O thread and the scheme thread (never held across bus or socket calls).
pub struct Shared {
    pub rx: Mutex<VecDeque<Vec<u8>>>,
    pub tx: Mutex<VecDeque<Vec<u8>>>,
    pub link: AtomicBool,
    pub write_calls: AtomicU64,
    pub read_calls: AtomicU64,
    pub tx_queue_drops: AtomicU64,
    pub rx_queue_drops: AtomicU64,
    /// The I/O thread, unparked by the scheme thread when a frame is queued for TX.
    pub io_thread: std::sync::OnceLock<thread::Thread>,
}

impl Shared {
    fn new() -> Self {
        Self {
            rx: Mutex::new(VecDeque::new()),
            tx: Mutex::new(VecDeque::new()),
            link: AtomicBool::new(false),
            write_calls: AtomicU64::new(0),
            read_calls: AtomicU64::new(0),
            tx_queue_drops: AtomicU64::new(0),
            rx_queue_drops: AtomicU64::new(0),
            io_thread: std::sync::OnceLock::new(),
        }
    }
}

/// Frames the scheme thread may have queued for the I/O thread / the I/O thread for the stack.
const RX_QUEUE_MAX: usize = 512;

use crate::bus::Bus;
use crate::regs::ChipModel;
use crate::transport;
use crate::wid;

pub struct WilcdAdapter {
    pub sdhci: Sdhci,
    pub chip: ChipModel,
    pub mac: [u8; 6],
    pub associated: bool,
    pub bssid: [u8; 6],
    pub shared: Arc<Shared>,
    pub tx_bytes: usize,
    /// Last time a frame went to the AP (data or keep-alive): the AP drops stations that stay silent (the u96's
    /// association was torn down with reason 9 after ~320 s without traffic).
    pub last_tx_frame: Instant,
    pub keepalives: u64,
    pub rx_bytes: usize,
    pub last_stats_log: Instant,
    /// Host WPA2 supplicant (None when the firmware's internal supplicant is used).
    pub wpa: Option<crate::wpa::Wpa>,
    pub tx_errors: u64,
    pub last_rx_data: Instant,
    pub poll_calls: u64,
    pub stats_prev_rx_polls: u64,
    /// RX polling strategy (see PollMode).
    pub poll_mode: PollMode,
    pub last_wake_poll: Instant,
    pub irq_checks: u64,
    pub irq_hits: u64,
    pub fallback_polls: u64,
}

/// How poll_hw looks for received frames. /etc/net/wilc-poll: `wake` (default) | `irq` | `slow`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PollMode {
    /// Wake the chip and read size + flag on every poll (what steps 1-12 did, ~150 times a second).
    Wake,
    /// Like Linux: leave the chip asleep and read the SDIO card-interrupt-pending bit (CCCR 0x05,
    /// function 1) without waking it; only wake and read when it is set, plus a 50 ms fallback poll.
    Irq,
    /// Wake and read only every 50 ms.
    Slow,
}

impl PollMode {
    pub fn from_file() -> Self {
        match std::fs::read_to_string("/etc/net/wilc-poll").map(|t| t.trim().to_string()).as_deref() {
            Ok("irq") => PollMode::Irq,
            Ok("slow") => PollMode::Slow,
            _ => PollMode::Wake,
        }
    }
}

const FALLBACK_POLL: Duration = Duration::from_millis(50);

impl WilcdAdapter {
    pub fn new(
        sdhci: Sdhci,
        chip: ChipModel,
        mac: [u8; 6],
        associated: bool,
        bssid: [u8; 6],
        wpa: Option<crate::wpa::Wpa>,
    ) -> Self {
        Self {
            sdhci,
            chip,
            mac,
            associated,
            bssid,
            shared: Arc::new(Shared::new()),
            tx_bytes: 0,
            last_tx_frame: Instant::now(),
            keepalives: 0,
            rx_bytes: 0,
            last_stats_log: Instant::now(),
            wpa,
            tx_errors: 0,
            last_rx_data: Instant::now() - Duration::from_secs(1),
            poll_calls: 0,
            stats_prev_rx_polls: 0,
            poll_mode: PollMode::from_file(),
            last_wake_poll: Instant::now() - FALLBACK_POLL,
            irq_checks: 0,
            irq_hits: 0,
            fallback_polls: 0,
        }
    }

    pub fn poll_hw(&mut self) {
        mark_io(IO_RX);
        self.poll_calls += 1;
        let mut packets = 0;
        let mut reads = 0;
        let mut stashed = transport::take_stash();
        // Decide whether this poll touches the chip's RX side at all.
        let do_rx = if !stashed.is_empty() {
            true
        } else {
            match self.poll_mode {
                PollMode::Wake => true,
                PollMode::Slow => {
                    let due = self.last_wake_poll.elapsed() >= FALLBACK_POLL;
                    if due {
                        self.fallback_polls += 1;
                    }
                    due
                }
                PollMode::Irq => {
                    self.irq_checks += 1;
                    // INT pending register (CCCR 0x05), bit 1 = function 1; no wake-up needed.
                    let pend = self.sdhci.bus_cmd52_read(0, 0x05).unwrap_or(0);
                    if pend & 0x02 != 0 {
                        self.irq_hits += 1;
                        true
                    } else if self.last_wake_poll.elapsed() >= FALLBACK_POLL {
                        self.fallback_polls += 1;
                        true
                    } else {
                        false
                    }
                }
            }
        };
        if do_rx && stashed.is_empty() {
            self.last_wake_poll = Instant::now();
        }
        while do_rx && packets < 16 && reads < 16 {
            reads += 1;
            // Let the scheme thread answer a pending netstack request between bus operations: a whole
            // poll is ~6 ms of PIO register access and the thread would otherwise only get the CPU when
            // the I/O thread's time slice ends (rtt of a read on network.wlan0 was 6.75 ms).
            thread::yield_now();
            let rx = if stashed.is_empty() {
                transport::rx_packet(&mut self.sdhci, self.chip)
            } else {
                Ok(Some(Vec::new()))
            };
            match rx {
                Ok(Some(buf)) => {
                    let mut chunks = std::mem::take(&mut stashed);
                    let parsed = transport::parse_rx_chunks(&buf);
                    if buf.len() > 1600 {
                        static BIG: AtomicU32 = AtomicU32::new(0);
                        if BIG.fetch_add(1, Ordering::Relaxed) < 30 {
                            let data = parsed.iter().filter(|c| !c.is_cfg).count();
                            let bytes: usize = parsed.iter().filter(|c| !c.is_cfg).map(|c| c.payload.len()).sum();
                            let h = if buf.len() >= 4 { u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) } else { 0 };
                            crate::bus::note(&format!(
                                "big RX buffer {} bytes: first header {h:#010x} -> {} chunks ({} data frames, {} data bytes)",
                                buf.len(), parsed.len(), data, bytes
                            ));
                        }
                    }
                    chunks.extend(parsed);
                    for chunk in chunks {
                        if !chunk.is_cfg && !chunk.payload.is_empty() {
                            if crate::wpa::is_eapol(&chunk.payload) {
                                if let Some(mut w) = self.wpa.take() {
                                    w.on_eapol(&mut self.sdhci, self.chip, &chunk.payload);
                                    self.associated = w.authenticated;
                                    self.wpa = Some(w);
                                    continue;
                                }
                            }
                            self.rx_bytes += chunk.payload.len();
                            self.last_rx_data = Instant::now();
                            if let Ok(mut q) = self.shared.rx.lock() {
                                if q.len() >= RX_QUEUE_MAX {
                                    self.shared.rx_queue_drops.fetch_add(1, Ordering::Relaxed);
                                } else {
                                    q.push_back(chunk.payload);
                                }
                            }
                            packets += 1;
                        } else if chunk.is_cfg && chunk.msg_type == wid::MSG_TYPE_STATUS_INFO && chunk.payload.len() >= 8 {
                            let wid_id = u16::from_le_bytes([chunk.payload[4], chunk.payload[5]]);
                            let status = chunk.payload[7];
                            if wid_id == wid::WID_STATUS {
                                if status == 1 {
                                    // With the host supplicant the link is only usable once keys are in.
                                    self.associated = self.wpa.as_ref().map(|w| w.authenticated).unwrap_or(true);
                                } else {
                                    let reason = chunk.payload.get(8).copied().unwrap_or(0);
                                    let info = chunk.payload.get(9).copied().unwrap_or(0);
                                    let m = format!(
                                        "firmware reports disconnected (status {status}, reason {reason}, info {info}) after {} bytes RX / {} bytes TX",
                                        self.rx_bytes, self.tx_bytes
                                    );
                                    crate::bus::note(&m);
                                    log::warn!("wilcd: {m}");
                                    self.associated = false;
                                    if let Some(w) = self.wpa.as_mut() {
                                        w.authenticated = false;
                                    }
                                }
                            }
                        }
                    }
                }
                Ok(None) => break,
                Err(e) => {
                    log::warn!("wilcd: poll_hw error: {e}");
                    break;
                }
            }
        }

        // Put queued frames on the bus (bounded by count and time).
        mark_io(IO_TX);
        let tx_start = Instant::now();
        let mut sent = 0;
        while sent < 8 && tx_start.elapsed() < TX_BUDGET && self.associated {
            let frame = match self.shared.tx.lock() {
                Ok(mut q) => q.pop_front(),
                Err(_) => None,
            };
            let Some(frame) = frame else { break };
            thread::yield_now();
            match transport::vmm_tx_data_packet(&mut self.sdhci, self.chip, &frame, &self.bssid) {
                Ok(()) => {
                    self.tx_bytes += frame.len();
                    self.last_tx_frame = Instant::now();
                }
                Err(e) => {
                    self.tx_errors += 1;
                    if self.tx_errors <= 20 {
                        crate::bus::note(&format!("data TX failed ({e}) after {} ok, frame {} bytes, error #{}", self.tx_bytes, frame.len(), self.tx_errors));
                    }
                    if self.tx_errors <= 5 {
                        log::warn!("wilcd: data TX failed ({e}); frame dropped");
                    }
                }
            }
            sent += 1;
        }
        // Keep-alive: an idle station is dropped by many APs (inactivity timeout, ~5 min seen). Every 20 s of silence
        // send one small data frame to the AP itself (local-experimental ethertype 0x88b5, padded to the minimum
        // Ethernet size); the AP counts it as station activity and does not forward it.
        if self.associated && self.last_tx_frame.elapsed() >= Duration::from_secs(20) {
            let mut frame = vec![0u8; 60];
            frame[0..6].copy_from_slice(&self.bssid);
            frame[6..12].copy_from_slice(&self.mac);
            frame[12..14].copy_from_slice(&0x88b5u16.to_be_bytes());
            frame[14..14 + 15].copy_from_slice(b"wilcd-keepalive");
            self.last_tx_frame = Instant::now();
            match transport::vmm_tx_data_packet(&mut self.sdhci, self.chip, &frame, &self.bssid) {
                Ok(()) => {
                    self.tx_bytes += frame.len();
                    self.keepalives += 1;
                }
                Err(e) => log::warn!("wilcd: keep-alive TX failed ({e})"),
            }
        }
        self.shared.link.store(self.associated, Ordering::Relaxed);
        mark_io(IO_STATS);

        if self.last_stats_log.elapsed() >= Duration::from_secs(10) {
            self.last_stats_log = Instant::now();
            log::info!(
                "wilcd: [STATS 10s] TX: {} bytes | RX: {} bytes | pending_rx: {} | associated: {} | txq {} drops {} errors {} | scheme calls: write {} read {}",
                self.tx_bytes,
                self.rx_bytes,
                self.shared.rx.lock().map(|q| q.len()).unwrap_or(0),
                self.associated,
                self.shared.tx.lock().map(|q| q.len()).unwrap_or(0),
                self.shared.tx_queue_drops.load(Ordering::Relaxed),
                self.tx_errors,
                self.shared.write_calls.load(Ordering::Relaxed),
                self.shared.read_calls.load(Ordering::Relaxed)
            );
            if self.shared.rx_queue_drops.load(Ordering::Relaxed) > 0 {
                log::warn!("wilcd: RX frames dropped because the stack did not read them: {}", self.shared.rx_queue_drops.load(Ordering::Relaxed));
            }
            {
                use std::sync::atomic::Ordering::Relaxed;
                let polls = transport::RX_POLLS.load(Relaxed);
                log::info!(
                    "wilcd: [STATS 10s RX] poll_hw calls {} | rx polls since last STATS {} (total {}) | idle {} | size>0 with flag 0 (skipped) {} | last size {} words, last flag {:#04x}",
                    self.poll_calls,
                    polls - self.stats_prev_rx_polls,
                    polls,
                    transport::RX_IDLE.load(Relaxed),
                    transport::RX_FLAG0_SIZE.load(Relaxed),
                    transport::RX_LAST_SIZE.load(Relaxed),
                    transport::RX_LAST_FLAG.load(Relaxed)
                );
                self.stats_prev_rx_polls = polls;
                self.poll_calls = 0;
                // The counter query is a full config round trip on the bus: only do it while no data is
                // flowing (a query during a transfer burst coincided with the step 16 stall).
                if self.associated && self.last_rx_data.elapsed() >= Duration::from_millis(500) {
                    mark_io(IO_FWQ);
                    self.log_firmware_counters();
                    mark_io(IO_STATS);
                }
                if self.poll_mode != PollMode::Wake {
                    log::info!(
                        "wilcd: [STATS 10s POLL] mode {:?} | CCCR 0x05 checks {} (fn1 pending {}) | 50 ms fallback polls {}",
                        self.poll_mode,
                        self.irq_checks,
                        self.irq_hits,
                        self.fallback_polls
                    );
                }
            }
        }
    }
}

impl WilcdAdapter {
    /// Firmware-side radio counters (one multi-WID query, ~0.1 s, every 10 s): frames the firmware sent and
    /// had ACKed, failures, received fragments and RSSI. Tells whether our data frames leave the radio and
    /// whether anything is received over the air at all (regardless of what reaches the host).
    fn log_firmware_counters(&mut self) {
        let seq = transport::alloc_seq();
        let q = wid::build_multi_query_cmd(
            seq,
            &[wid::WID_SUCCESS_FRAME_COUNT, wid::WID_FAILED_COUNT, wid::WID_RECEIVED_FRAGMENT_COUNT, wid::WID_RSSI_CFG],
        );
        match transport::send_cmd_wait_resp_list(&mut self.sdhci, self.chip, &q, seq, Duration::from_millis(500)) {
            Ok(list) => {
                let get = |w: u16| -> Option<i64> {
                    list.iter().find(|(id, _)| *id == w).map(|(_, v)| match v.len() {
                        4.. => u32::from_le_bytes([v[0], v[1], v[2], v[3]]) as i64,
                        1 => v[0] as i8 as i64,
                        _ => -1,
                    })
                };
                log::info!(
                    "wilcd: [STATS 10s FW] tx acked frames {:?} | tx failed {:?} | rx fragments {:?} | rssi {:?} dBm",
                    get(wid::WID_SUCCESS_FRAME_COUNT),
                    get(wid::WID_FAILED_COUNT),
                    get(wid::WID_RECEIVED_FRAGMENT_COUNT),
                    get(wid::WID_RSSI_CFG)
                );
            }
            Err(e) => {
                log::warn!("wilcd: firmware counter query failed ({e})");
                // The chip stopped answering: keep the evidence (recent RX reads, polling stats) in the notes file.
                use std::sync::atomic::Ordering::Relaxed;
                crate::bus::note(&format!(
                    "firmware counter query failed ({e}); rx polls {} idle {} size>0/flag0 {} last size {} words last flag {:#04x}; rx_bytes {} tx_bytes {}",
                    transport::RX_POLLS.load(Relaxed),
                    transport::RX_IDLE.load(Relaxed),
                    transport::RX_FLAG0_SIZE.load(Relaxed),
                    transport::RX_LAST_SIZE.load(Relaxed),
                    transport::RX_LAST_FLAG.load(Relaxed),
                    self.rx_bytes,
                    self.tx_bytes
                ));
                transport::dump_rx_log("counter query failed");
            }
        }
    }
}

/// The scheme-facing adapter: touches only the shared queues and atomics, never the SDIO bus.
pub struct SchemeAdapter {
    shared: Arc<Shared>,
    mac: [u8; 6],
}

impl NetworkAdapter for SchemeAdapter {
    fn link_up(&mut self) -> Option<bool> {
        SCH_OP.store(OP_LINK, Ordering::Relaxed);
        let up = self.shared.link.load(Ordering::Relaxed);
        log::info!("wilcd: scheme call: link_up() -> {up}");
        Some(up)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        SCH_OP.store(OP_MAC, Ordering::Relaxed);
        log::info!("wilcd: scheme call: mac_address()");
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        SCH_OP.store(OP_AVAIL, Ordering::Relaxed);
        self.shared.rx.lock().map(|q| q.len()).unwrap_or(0)
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        SCH_OP.store(OP_READ, Ordering::Relaxed);
        let pkt = self.shared.rx.lock().ok().and_then(|mut q| q.pop_front());
        if let Some(pkt) = pkt {
            let n = self.shared.read_calls.fetch_add(1, Ordering::Relaxed) + 1;
            if n <= 5 {
                log::info!("wilcd: scheme call: read_packet() -> {} bytes", pkt.len());
            }
            let len = pkt.len().min(buf.len());
            buf[..len].copy_from_slice(&pkt[..len]);
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }

    /// Never touches the bus: frames are queued and sent by the I/O thread, so smolnetd (and with it
    /// the other adapters) can never be blocked by this driver. A full queue drops the frame.
    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        SCH_OP.store(OP_WRITE, Ordering::Relaxed);
        let n = self.shared.write_calls.fetch_add(1, Ordering::Relaxed) + 1;
        if n <= 5 || n % 100 == 0 {
            let et = if buf.len() >= 14 { u16::from_be_bytes([buf[12], buf[13]]) } else { 0 };
            log::info!("wilcd: scheme call: write_packet({} bytes, ethertype {et:#06x}) [call #{n}]", buf.len());
        }
        if !self.shared.link.load(Ordering::Relaxed) {
            if n <= 10 {
                log::warn!("wilcd: write_packet #{n} rejected: link down (ENETDOWN)");
            }
            return Err(Error::new(syscall::ENETDOWN));
        }
        let Ok(mut q) = self.shared.tx.lock() else {
            return Ok(buf.len());
        };
        if q.len() >= TX_QUEUE_MAX {
            let d = self.shared.tx_queue_drops.fetch_add(1, Ordering::Relaxed) + 1;
            if d <= 10 {
                log::warn!("wilcd: write_packet #{n} dropped: TX queue full ({TX_QUEUE_MAX})");
            }
            return Ok(buf.len());
        }
        q.push_back(buf.to_vec());
        drop(q);
        if let Some(t) = self.shared.io_thread.get() {
            t.unpark();
        }
        Ok(buf.len())
    }
}

pub fn run_network_scheme(adapter: WilcdAdapter, daemon: daemon::Daemon) -> ! {
    log::info!("wilcd: starting network scheme serving network.wlan0...");
    let shared = adapter.shared.clone();
    shared.link.store(adapter.associated, Ordering::Relaxed);
    let sch_adapter = SchemeAdapter { shared: shared.clone(), mac: adapter.mac };

    // I/O thread: the only user of the SDIO bus from now on.
    let io_shared = shared.clone();
    let io = thread::Builder::new()
        .name("wilcd-io".into())
        .spawn(move || {
            let mut adapter = adapter;
            // Diagnostics: /etc/net/wifi-nopoll (exists) = never touch the bus after startup, to measure
            // scheme wake-up latency with no polling at all; the busy share is logged either way.
            let nopoll = std::path::Path::new("/etc/net/wifi-nopoll").exists();
            let (mut polls, mut busy_us, mut last_log) = (0u64, 0u64, Instant::now());
            loop {
                if nopoll {
                    thread::sleep(Duration::from_millis(1000));
                    continue;
                }
                let t0 = Instant::now();
                adapter.poll_hw();
                polls += 1;
                busy_us += t0.elapsed().as_micros() as u64;
                if last_log.elapsed() >= Duration::from_secs(10) {
                    log::info!(
                        "wilcd: I/O thread: {} polls, {} ms inside poll_hw in {} ms wall",
                        polls, busy_us / 1000, last_log.elapsed().as_millis()
                    );
                    polls = 0;
                    busy_us = 0;
                    last_log = Instant::now();
                }
                mark_io(IO_SLEEP);
                // Poll fast while traffic is active; idle, poll every 20 ms (a TX frame unparks us). A poll is
                // ~6 ms of PIO register access, so polling back to back kept this core busy ~85% of the
                // time and every netstack read to the scheme thread waited for a time slice (rtt 6.75 ms).
                let busy = adapter.last_rx_data.elapsed() < Duration::from_millis(100)
                    || io_shared.tx.lock().map(|q| !q.is_empty()).unwrap_or(true);
                thread::park_timeout(Duration::from_millis(if busy { 1 } else { 20 }));
            }
        })
        .expect("wilcd: failed to spawn I/O thread");
    let _ = shared.io_thread.set(io.thread().clone());

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("wilcd: failed to create tick pipe");
    thread::Builder::new()
        .name("wilcd-tick".into())
        .spawn(move || {
            let ms = std::fs::read_to_string("/etc/net/wifi-tick-ms")
                .ok()
                .and_then(|t| t.trim().parse::<u64>().ok())
                .unwrap_or(5)
                .clamp(1, 1000);
            loop {
            // /etc/net/wifi-tick-ms (default 5): test knob. If a scheme read's round trip follows this
            // period (back-to-back reads each wait one tick), requests are only served on the tick.
            thread::sleep(Duration::from_millis(ms));
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
            }
        })
        .expect("wilcd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || sch_adapter, daemon, "network.wlan0".to_string());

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
    let event_queue = EventQueue::<Source>::new().expect("wilcd: failed to create event queue");
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, EventFlags::READ)
        .expect("wilcd: failed to watch tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, EventFlags::READ)
        .expect("wilcd: failed to watch scheme");

    let _ = libredox::call::setrens(0, 0);

    SCH_OP.store(OP_NONE, Ordering::Relaxed);
    let _ = scheme.tick();

    let mut drain = [0u8; 64];
    let (mut ev_tick, mut ev_scheme, mut tick_us) = (0u64, 0u64, 0u64);
    let mut last_ev_log = Instant::now();
    let mut event_queue = event_queue;
    spawn_hang_monitor(shared);
    loop {
        mark_sch(SC_IDLE);
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("wilcd: event queue error: {e}"),
            None => break,
        };

        match event.user_data {
            Source::Tick => {
                ev_tick += 1;
                let _ = tick_rx.read(&mut drain);
            }
            Source::Scheme => ev_scheme += 1,
        }

        SCH_OP.store(OP_NONE, Ordering::Relaxed);
        mark_sch(SC_TICK);
        let t0 = Instant::now();
        let _ = scheme.tick();
        tick_us += t0.elapsed().as_micros() as u64;
        if last_ev_log.elapsed() >= Duration::from_secs(10) {
            // Which event woke the scheme thread: if requests are served on Tick events while Scheme
            // events stay ~0, the scheme fd does not wake the event queue.
            log::info!(
                "wilcd: scheme thread wakeups in {} s: tick {} scheme {}; tick() total {} us",
                last_ev_log.elapsed().as_secs(), ev_tick, ev_scheme, tick_us
            );
            last_ev_log = Instant::now();
            ev_tick = 0;
            ev_scheme = 0;
            tick_us = 0;
        }
    }

    process::exit(0);
}
