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
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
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

// Main-thread progress markers for the hang monitor.
static PHASE: AtomicU32 = AtomicU32::new(0);
static PHASE_SINCE_MS: AtomicU64 = AtomicU64::new(0);
static EPOCH: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
const PH_IDLE: u32 = 1;
const PH_RX: u32 = 2;
const PH_TX: u32 = 3;
const PH_SCHEME: u32 = 4;

fn mark(phase: u32) {
    let now = EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64;
    PHASE.store(phase, Ordering::Relaxed);
    PHASE_SINCE_MS.store(now, Ordering::Relaxed);
}

/// Separate thread: logs once per stall when the main loop stays in one phase for 3 s.
fn spawn_hang_monitor() {
    let _ = thread::Builder::new().name("wilcd-hang".into()).spawn(|| {
        let mut reported: u64 = u64::MAX;
        loop {
            thread::sleep(Duration::from_millis(500));
            let now = EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64;
            let since = PHASE_SINCE_MS.load(Ordering::Relaxed);
            let phase = PHASE.load(Ordering::Relaxed);
            if phase == 0 {
                continue;
            }
            if now.saturating_sub(since) >= 3000 && reported != since {
                reported = since;
                log::error!(
                    "wilcd: [HANG] main loop in phase {} ({}) for {} ms",
                    phase,
                    match phase {
                        PH_IDLE => "event queue wait",
                        PH_RX => "RX poll",
                        PH_TX => "TX drain",
                        PH_SCHEME => "scheme tick",
                        _ => "?",
                    },
                    now - since
                );
            } else if now.saturating_sub(since) < 3000 && reported != u64::MAX {
                log::warn!("wilcd: [HANG] main loop moving again (phase {phase})");
                reported = u64::MAX;
            }
        }
    });
}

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
    pub rx_queue: VecDeque<Vec<u8>>,
    pub tx_bytes: usize,
    pub rx_bytes: usize,
    pub last_stats_log: Instant,
    /// Host WPA2 supplicant (None when the firmware's internal supplicant is used).
    pub wpa: Option<crate::wpa::Wpa>,
    pub tx_queue: VecDeque<Vec<u8>>,
    pub tx_queue_drops: u64,
    pub tx_errors: u64,
    pub write_calls: u64,
    pub read_calls: u64,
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
            rx_queue: VecDeque::new(),
            tx_bytes: 0,
            rx_bytes: 0,
            last_stats_log: Instant::now(),
            wpa,
            tx_queue: VecDeque::new(),
            tx_queue_drops: 0,
            tx_errors: 0,
            write_calls: 0,
            read_calls: 0,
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
        mark(PH_RX);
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
            let rx = if stashed.is_empty() {
                transport::rx_packet(&mut self.sdhci, self.chip)
            } else {
                Ok(Some(Vec::new()))
            };
            match rx {
                Ok(Some(buf)) => {
                    let mut chunks = std::mem::take(&mut stashed);
                    chunks.extend(transport::parse_rx_chunks(&buf));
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
                            self.rx_queue.push_back(chunk.payload);
                            packets += 1;
                        } else if chunk.is_cfg && chunk.msg_type == wid::MSG_TYPE_STATUS_INFO && chunk.payload.len() >= 8 {
                            let wid_id = u16::from_le_bytes([chunk.payload[4], chunk.payload[5]]);
                            let status = chunk.payload[7];
                            if wid_id == wid::WID_STATUS {
                                if status == 1 {
                                    // With the host supplicant the link is only usable once keys are in.
                                    self.associated = self.wpa.as_ref().map(|w| w.authenticated).unwrap_or(true);
                                } else {
                                    log::warn!("wilcd: firmware reports disconnected (status {status})");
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
        mark(PH_TX);
        let tx_start = Instant::now();
        let mut sent = 0;
        while sent < 8 && tx_start.elapsed() < TX_BUDGET && self.associated {
            let Some(frame) = self.tx_queue.pop_front() else { break };
            match transport::vmm_tx_data_packet(&mut self.sdhci, self.chip, &frame, &self.bssid) {
                Ok(()) => self.tx_bytes += frame.len(),
                Err(e) => {
                    self.tx_errors += 1;
                    if self.tx_errors <= 5 {
                        log::warn!("wilcd: data TX failed ({e}); frame dropped");
                    }
                }
            }
            sent += 1;
        }
        mark(PH_SCHEME);

        if self.last_stats_log.elapsed() >= Duration::from_secs(10) {
            self.last_stats_log = Instant::now();
            log::info!(
                "wilcd: [STATS 10s] TX: {} bytes | RX: {} bytes | pending_rx: {} | associated: {} | txq {} drops {} errors {} | scheme calls: write {} read {}",
                self.tx_bytes,
                self.rx_bytes,
                self.rx_queue.len(),
                self.associated,
                self.tx_queue.len(),
                self.tx_queue_drops,
                self.tx_errors,
                self.write_calls,
                self.read_calls
            );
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
                if self.associated {
                    self.log_firmware_counters();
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
            Err(e) => log::warn!("wilcd: firmware counter query failed ({e})"),
        }
    }
}

impl NetworkAdapter for WilcdAdapter {
    fn link_up(&mut self) -> Option<bool> {
        log::info!("wilcd: scheme call: link_up() -> {}", self.associated);
        Some(self.associated)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        log::info!("wilcd: scheme call: mac_address()");
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        if let Some(pkt) = self.rx_queue.pop_front() {
            self.read_calls += 1;
            if self.read_calls <= 5 {
                log::info!("wilcd: scheme call: read_packet() -> {} bytes", pkt.len());
            }
            let len = pkt.len().min(buf.len());
            buf[..len].copy_from_slice(&pkt[..len]);
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }

    /// Never touches the bus: frames are queued and sent from the poll loop, so smolnetd (and with it
    /// the other adapters) can never be blocked by this driver. A full queue drops the frame.
    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        self.write_calls += 1;
        if self.write_calls <= 5 || self.write_calls % 100 == 0 {
            let et = if buf.len() >= 14 { u16::from_be_bytes([buf[12], buf[13]]) } else { 0 };
            log::info!(
                "wilcd: scheme call: write_packet({} bytes, ethertype {et:#06x}) [call #{}]",
                buf.len(),
                self.write_calls
            );
        }
        if !self.associated {
            return Err(Error::new(syscall::ENETDOWN));
        }
        if self.tx_queue.len() >= TX_QUEUE_MAX {
            self.tx_queue_drops += 1;
            return Ok(buf.len());
        }
        self.tx_queue.push_back(buf.to_vec());
        Ok(buf.len())
    }
}

pub fn run_network_scheme(adapter: WilcdAdapter, daemon: daemon::Daemon) -> ! {
    log::info!("wilcd: starting network scheme serving network.wlan0...");

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("wilcd: failed to create tick pipe");
    thread::Builder::new()
        .name("wilcd-tick".into())
        .spawn(move || loop {
            thread::sleep(Duration::from_millis(5));
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("wilcd: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.wlan0".to_string());

    user_data! {
        enum Source {
            Tick,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("wilcd: failed to create event queue");
    event_queue
        .subscribe(tick_rx.as_raw_fd() as usize, Source::Tick, EventFlags::READ)
        .expect("wilcd: failed to watch tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, EventFlags::READ)
        .expect("wilcd: failed to watch scheme");

    let _ = libredox::call::setrens(0, 0);

    scheme.adapter_mut().poll_hw();
    let _ = scheme.tick();

    let mut drain = [0u8; 64];
    let mut event_queue = event_queue;
    spawn_hang_monitor();
    loop {
        mark(PH_IDLE);
        let event = match event_queue.next() {
            Some(Ok(event)) => event,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("wilcd: event queue error: {e}"),
            None => break,
        };

        match event.user_data {
            Source::Tick => {
                let _ = tick_rx.read(&mut drain);
            }
            Source::Scheme => {}
        }

        scheme.adapter_mut().poll_hw();
        mark(PH_SCHEME);
        let _ = scheme.tick();
    }

    process::exit(0);
}
