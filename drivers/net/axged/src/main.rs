//! axged: USB 3.0 gigabit Ethernet driver for ASIX AX88178A / AX88179 /
//! AX88179A based adapters (including the Microsoft Surface USB 3.0 Gigabit
//! Ethernet Adapter).
//!
//! Ported from the design of FreeBSD's if_axge(4) by Kevin Lo
//! (sys/dev/usb/net/if_axge.c, BSD-2-Clause). Spawned by xhcid via
//! drivers.toml as `axged <scheme> <port> <interface>`.
//!
//! Threads:
//! * main: serves the `network.*` scheme for netstack; TX frames go into a
//!   bounded queue (dropped when full), so a stalled USB transfer never
//!   blocks netstack.
//! * tx: bulk-out writes from that queue.
//! * rx: blocking bulk-in reads, splits aggregated frames into a queue, then
//!   wakes main through a pipe.
//! * link: polls the PHY once a second and reprograms the MAC on changes.
//! * watchdog: a bulk-out write that does not complete for TX_STALL_AFTER
//!   (seen on the SP3 under heavy shared-bus load: one TX transfer never
//!   completed, TX froze for good while RX kept working) takes the link
//!   down for netstack (routes fail over to the other interface), abandons
//!   the stuck tx thread, resets the endpoint, and restarts TX on a fresh
//!   stateless transfer handle. The link comes back after a probe frame
//!   goes out.

use std::collections::VecDeque;
use std::io::{PipeWriter, Read, Write};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use std::{env, process, thread};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventQueue};
use syscall::{Error, Result, EIO};
use xhcid_interface::{
    ConfigureEndpointsReq, EndpDirection, EndpointTy, PortId, XhciClientHandle, XhciEndpHandle,
};

/// Traffic counters, logged periodically by the link thread.
static RX_XFERS: AtomicU64 = AtomicU64::new(0);
static RX_BYTES: AtomicU64 = AtomicU64::new(0);
static RX_FRAMES: AtomicU64 = AtomicU64::new(0);
static RX_BAD: AtomicU64 = AtomicU64::new(0);
static TX_FRAMES: AtomicU64 = AtomicU64::new(0);
static TX_ERRORS: AtomicU64 = AtomicU64::new(0);
static TX_CALLS: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED: AtomicU64 = AtomicU64::new(0);
static MAIN_EVENTS: AtomicU64 = AtomicU64::new(0);
static MAIN_EVENTS_RX: AtomicU64 = AtomicU64::new(0);
static RX_DELIVERED: AtomicU64 = AtomicU64::new(0);

mod device;
mod framing;
mod regs;

use device::Axge;

/// Bulk-in buffer. The largest RX aggregation we program (BULK_SIZE) is
/// about 26 KiB, so 32 KiB always holds a whole transfer.
const RX_BUF_SIZE: usize = 32 * 1024;
/// Upper bound on queued RX frames before we start dropping.
const RX_QUEUE_MAX: usize = 1024;
/// Consecutive bulk-in failures before assuming the device is gone.
const RX_MAX_FAILURES: u32 = 50;

/// TX frames queued for the tx thread before new ones are dropped.
const TX_QUEUE_MAX: usize = 64;
/// A bulk-out write pending this long is considered lost.
const TX_STALL_AFTER: Duration = Duration::from_secs(3);
/// Give up after this many abandoned tx threads (each leaks a blocked thread).
const TX_MAX_RECOVERIES: u32 = 10;

/// Set by the watchdog when resetting the endpoint did not help: the link
/// thread re-initialises the chip (MAC and PHY, which also restarts
/// autonegotiation) and then re-applies the link.
static REINIT_REQ: AtomicBool = AtomicBool::new(false);
static TX_STALLS: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED_NO_LINK: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED_FULL: AtomicU64 = AtomicU64::new(0);
static TX_LAST_DROP_LOG_MS: AtomicU64 = AtomicU64::new(0);
static TX_QDEPTH: AtomicUsize = AtomicUsize::new(0);
/// Milliseconds since start when the current bulk-out write began; 0 = idle.
static TX_BUSY_SINCE_MS: AtomicU64 = AtomicU64::new(0);
/// Generation of the live tx thread; an abandoned thread exits when its
/// stuck write finally returns.
static TX_GEN: AtomicU64 = AtomicU64::new(0);

fn note_tx_drop(reason: &str) {
    let total = TX_DROPPED.fetch_add(1, Ordering::Relaxed) + 1;
    match reason {
        "no_link" => {
            TX_DROPPED_NO_LINK.fetch_add(1, Ordering::Relaxed);
        }
        _ => {
            TX_DROPPED_FULL.fetch_add(1, Ordering::Relaxed);
        }
    }
    let now = now_ms();
    let last = TX_LAST_DROP_LOG_MS.load(Ordering::Relaxed);
    if now.saturating_sub(last) >= 2000
        && TX_LAST_DROP_LOG_MS
            .compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed)
            .is_ok()
    {
        let qd = TX_QDEPTH.load(Ordering::Relaxed);
        let nl = TX_DROPPED_NO_LINK.load(Ordering::Relaxed);
        let fl = TX_DROPPED_FULL.load(Ordering::Relaxed);
        log::warn!(
            "axged: tx drop reason={reason} qdepth={qd}/{TX_QUEUE_MAX} total_dropped={total} (no_link={nl} full={fl})"
        );
    }
}

fn now_ms() -> u64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    // +1 so that 0 stays "idle"
    START.get_or_init(std::time::Instant::now).elapsed().as_millis() as u64 + 1
}

struct UsbEthernet {
    mac: [u8; 6],
    /// Swapped by the watchdog when it restarts the tx thread.
    tx: Arc<Mutex<std::sync::mpsc::SyncSender<Vec<u8>>>>,
    out_max_packet: usize,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    /// PHY link state (link thread)
    link_up: Arc<AtomicBool>,
    /// TX path declared dead by the watchdog and not yet proven alive again
    tx_stalled: Arc<AtomicBool>,
}

impl NetworkAdapter for UsbEthernet {
    fn link_up(&mut self) -> Option<bool> {
        // A dead TX path counts as link down so netstack fails over.
        Some(self.link_up.load(Ordering::Relaxed) && !self.tx_stalled.load(Ordering::Relaxed))
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.lock().unwrap().len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        let Some(frame) = self.rx_queue.lock().unwrap().pop_front() else {
            return Ok(None);
        };
        RX_DELIVERED.fetch_add(1, Ordering::Relaxed);
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Ok(Some(n))
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        TX_CALLS.fetch_add(1, Ordering::Relaxed);
        if !self.link_up.load(Ordering::Relaxed) {
            note_tx_drop("no_link");
            // No carrier: drop like a real NIC would.
            return Ok(buf.len());
        }
        let mut frame = Vec::with_capacity(buf.len() + 8);
        framing::build_tx(buf, self.out_max_packet, &mut frame);
        match self.tx.lock().unwrap().try_send(frame) {
            Ok(()) => {
                TX_QDEPTH.fetch_add(1, Ordering::Relaxed);
                Ok(buf.len())
            }
            Err(std::sync::mpsc::TrySendError::Full(_)) => {
                note_tx_drop("queue_full");
                Ok(buf.len())
            }
            // The tx thread is gone: the device is.
            Err(std::sync::mpsc::TrySendError::Disconnected(_)) => Err(Error::new(EIO)),
        }
    }
}

/// How a tx thread sends one frame.
trait TxSink: Send {
    fn send(&mut self, frame: &[u8]) -> std::result::Result<(), String>;
    /// Called after a failed send.
    fn recover(&mut self);
}

/// The first tx thread: the endpoint's ctl+data pair.
struct CtlSink(XhciEndpHandle);

impl TxSink for CtlSink {
    fn send(&mut self, frame: &[u8]) -> std::result::Result<(), String> {
        self.0.transfer_write(frame).map(|_| ()).map_err(|e| e.to_string())
    }
    fn recover(&mut self) {
        if let Err(err) = self.0.reset(false) {
            log::warn!("tx endpoint reset failed: {}", err);
        }
    }
}

/// Replacement tx threads: a stateless xfer file (several may exist per
/// endpoint, so it works while the stuck thread still holds ctl/data).
struct XferSink(std::fs::File);

impl TxSink for XferSink {
    fn send(&mut self, frame: &[u8]) -> std::result::Result<(), String> {
        match self.0.write(frame) {
            Ok(n) if n == frame.len() => Ok(()),
            Ok(n) => Err(format!("short write {} of {}", n, frame.len())),
            Err(err) => Err(err.to_string()),
        }
    }
    fn recover(&mut self) {}
}

fn tx_thread(
    mut sink: impl TxSink,
    frames: std::sync::mpsc::Receiver<Vec<u8>>,
    generation: u64,
    alive: Arc<AtomicBool>,
) {
    for frame in frames {
        TX_QDEPTH.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |v| Some(v.saturating_sub(1))).ok();
        if TX_GEN.load(Ordering::Acquire) != generation {
            return; // abandoned by the watchdog
        }
        TX_BUSY_SINCE_MS.store(now_ms(), Ordering::Release);
        let res = sink.send(&frame);
        if TX_GEN.load(Ordering::Acquire) != generation {
            return; // the write returned after we were replaced
        }
        TX_BUSY_SINCE_MS.store(0, Ordering::Release);
        match res {
            Ok(()) => {
                TX_FRAMES.fetch_add(1, Ordering::Relaxed);
                // a completed write proves the path works
                alive.store(true, Ordering::Release);
            }
            Err(err) => {
                TX_ERRORS.fetch_add(1, Ordering::Relaxed);
                log::warn!("tx failed: {}", err);
                sink.recover();
            }
        }
    }
}

/// Minimal broadcast frame (local experimental ethertype 0x88b5) used to
/// find out whether a restarted TX path completes transfers.
fn probe_frame(mac: [u8; 6], out_max_packet: usize) -> Vec<u8> {
    let mut eth = Vec::with_capacity(60);
    eth.extend_from_slice(&[0xff; 6]);
    eth.extend_from_slice(&mac);
    eth.extend_from_slice(&[0x88, 0xb5]);
    eth.resize(60, 0);
    let mut frame = Vec::new();
    framing::build_tx(&eth, out_max_packet, &mut frame);
    frame
}

/// Watches the tx thread. See the module docs.
fn tx_watchdog(
    scheme: String,
    port: PortId,
    bulk_out: u8,
    mac: [u8; 6],
    out_max_packet: usize,
    tx: Arc<Mutex<std::sync::mpsc::SyncSender<Vec<u8>>>>,
    tx_stalled: Arc<AtomicBool>,
    alive: Arc<AtomicBool>,
) {
    let mut recoveries = 0u32;
    loop {
        thread::sleep(Duration::from_millis(500));
        let since = TX_BUSY_SINCE_MS.load(Ordering::Acquire);
        if since == 0 {
            continue;
        }
        let pending = Duration::from_millis(now_ms().saturating_sub(since));
        if pending < TX_STALL_AFTER {
            continue;
        }
        TX_STALLS.fetch_add(1, Ordering::Relaxed);
        tx_stalled.store(true, Ordering::Release);
        log::error!(
            "tx write pending for {:?}: bulk-out stalled (tx calls {} frames {} dropped {}); \
             taking the link down and restarting TX (recovery {}/{})",
            pending,
            TX_CALLS.load(Ordering::Relaxed),
            TX_FRAMES.load(Ordering::Relaxed),
            TX_DROPPED.load(Ordering::Relaxed),
            recoveries + 1,
            TX_MAX_RECOVERIES
        );
        if recoveries >= TX_MAX_RECOVERIES {
            log::error!("tx keeps stalling: leaving the link down");
            // Stay down; nothing more to try.
            loop {
                thread::sleep(Duration::from_secs(3600));
            }
        }
        recoveries += 1;

        let handle = match XhciClientHandle::new(scheme.clone(), port) {
            Ok(h) => h,
            Err(err) => {
                log::error!("tx recovery: cannot reopen port: {}", err);
                thread::sleep(Duration::from_secs(5));
                continue;
            }
        };
        // Reset the endpoint (best effort): drops the lost transfer from the
        // ring and clears a halt.
        match handle.open_endpoint(bulk_out) {
            Ok(mut ep) => {
                if let Err(err) = ep.reset(false) {
                    log::warn!("tx recovery: endpoint reset failed: {}", err);
                }
            }
            Err(err) => log::warn!("tx recovery: cannot open the endpoint control: {}", err),
        }
        let file = match handle.open_endpoint_xfer(bulk_out) {
            Ok(f) => f,
            Err(err) => {
                log::error!("tx recovery: cannot open an xfer handle: {}", err);
                thread::sleep(Duration::from_secs(5));
                continue;
            }
        };

        // Replace the tx thread: new generation, new queue.
        let generation = TX_GEN.fetch_add(1, Ordering::AcqRel) + 1;
        TX_BUSY_SINCE_MS.store(0, Ordering::Release);
        alive.store(false, Ordering::Release);
        let (new_tx, new_rx) = std::sync::mpsc::sync_channel(TX_QUEUE_MAX);
        TX_QDEPTH.store(0, Ordering::Relaxed);
        let alive2 = alive.clone();
        thread::Builder::new()
            .name(format!("axged-tx{generation}"))
            .spawn(move || tx_thread(XferSink(file), new_rx, generation, alive2))
            .expect("axged: failed to spawn tx thread");
        let probe = probe_frame(mac, out_max_packet);
        let _ = new_tx.try_send(probe);
        *tx.lock().unwrap() = new_tx; // the old sender drops: the old thread ends
        // Wait for the probe to complete.
        let started = std::time::Instant::now();
        while !alive.load(Ordering::Acquire) && started.elapsed() < Duration::from_secs(10) {
            thread::sleep(Duration::from_millis(100));
        }
        if alive.load(Ordering::Acquire) {
            log::warn!("tx recovered after {:?}; link restored", started.elapsed());
            tx_stalled.store(false, Ordering::Release);
        }
        else {
            // The new path is stuck too: the chip itself is wedged.
            log::error!("tx still stuck after the endpoint reset: re-initialising the chip");
            REINIT_REQ.store(true, Ordering::Release);
        }
    }
}

struct Endpoints {
    config_value: u8,
    alternate: u8,
    bulk_in: u8,
    bulk_out: u8,
    out_max_packet: usize,
}

/// Find the bulk endpoints of `interface`. Endpoint numbers passed to
/// xhcid's open_endpoint are 1-based indices over all endpoints of the
/// configuration, as in usbhidd.
fn find_endpoints(handle: &XhciClientHandle, interface: u8) -> Option<(Endpoints, u16, u16)> {
    let desc = match handle.get_standard_descs() {
        Ok(d) => d,
        Err(err) => {
            log::error!("failed to get descriptors: {}", err);
            return None;
        }
    };
    log::info!(
        "{:04x}:{:04x} rev {:04x} {:?} {:?}",
        desc.vendor,
        desc.product,
        desc.release,
        desc.manufacturer_str.as_deref().unwrap_or(""),
        desc.product_str.as_deref().unwrap_or(""),
    );

    for conf in desc.config_descs.iter() {
        let mut index = 0u8;
        for if_desc in conf.interface_descs.iter() {
            if if_desc.number != interface {
                index += if_desc.endpoints.len() as u8;
                continue;
            }
            let mut bulk_in = None;
            let mut bulk_out = None;
            for ep in if_desc.endpoints.iter() {
                index += 1;
                match (ep.ty(), ep.direction()) {
                    (EndpointTy::Bulk, EndpDirection::In) if bulk_in.is_none() => {
                        bulk_in = Some(index)
                    }
                    (EndpointTy::Bulk, EndpDirection::Out) if bulk_out.is_none() => {
                        bulk_out = Some((index, ep.max_packet_size as usize))
                    }
                    _ => {}
                }
            }
            if let (Some(bulk_in), Some((bulk_out, out_max_packet))) = (bulk_in, bulk_out) {
                return Some((
                    Endpoints {
                        config_value: conf.configuration_value,
                        alternate: if_desc.alternate_setting,
                        bulk_in,
                        bulk_out,
                        out_max_packet,
                    },
                    desc.product,
                    desc.release,
                ));
            }
        }
    }
    None
}

/// Generation of the live rx thread; an abandoned thread exits when its read returns.
static RX_GEN: AtomicU64 = AtomicU64::new(0);
static RX_STALLS: AtomicU64 = AtomicU64::new(0);

/// Where an rx thread reads bulk-in transfers from.
enum RxSource {
    /// The endpoint's ctl+data pair.
    Ctl(XhciEndpHandle),
    /// A stateless xfer file (8-byte sequence number, then the data).
    Xfer(std::fs::File, Vec<u8>),
}

impl RxSource {
    fn read(&mut self, buf: &mut [u8]) -> std::result::Result<usize, String> {
        match self {
            RxSource::Ctl(ep) => ep
                .transfer_read(buf)
                .map(|st| st.bytes_transferred as usize)
                .map_err(|e| e.to_string()),
            RxSource::Xfer(file, tmp) => {
                tmp.resize(buf.len() + 8, 0);
                let n = file.read(tmp).map_err(|e| e.to_string())?;
                let data = n.saturating_sub(8);
                buf[..data].copy_from_slice(&tmp[8..8 + data]);
                Ok(data)
            }
        }
    }
    fn recover(&mut self) {
        if let RxSource::Ctl(ep) = self {
            let _ = ep.reset(false);
        }
    }
}

fn rx_thread(
    mut source: RxSource,
    generation: u64,
    queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    mut wake: PipeWriter,
    wake_pending: Arc<AtomicBool>,
) {
    let mut buf = vec![0u8; RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        let res = source.read(&mut buf);
        if RX_GEN.load(Ordering::Acquire) != generation {
            return; // abandoned by the rx watchdog
        }
        let len = match res {
            Ok(n) => {
                failures = 0;
                RX_XFERS.fetch_add(1, Ordering::Relaxed);
                RX_BYTES.fetch_add(n as u64, Ordering::Relaxed);
                n
            }
            Err(err) => {
                failures += 1;
                log::warn!("rx failed ({}/{}): {}", failures, RX_MAX_FAILURES, err);
                if failures >= RX_MAX_FAILURES {
                    log::error!("too many rx failures, assuming adapter was unplugged");
                    process::exit(1);
                }
                source.recover();
                thread::sleep(Duration::from_millis(100));
                continue;
            }
        };

        let mut new_frames = 0;
        {
            let mut q = queue.lock().unwrap();
            let stats = framing::parse_rx(&buf[..len.min(buf.len())], |frame| {
                if q.len() < RX_QUEUE_MAX {
                    q.push_back(frame.to_vec());
                    new_frames += 1;
                }
            });
            RX_FRAMES.fetch_add(stats.frames as u64, Ordering::Relaxed);
            if stats.malformed {
                RX_BAD.fetch_add(1, Ordering::Relaxed);
                log::debug!("malformed rx transfer of {} bytes", len);
            }
        }
        // Wake the scheme loop, at most one byte in flight so the pipe can
        // never fill up and block this thread.
        if new_frames > 0 && !wake_pending.swap(true, Ordering::AcqRel) {
            if let Err(err) = wake.write_all(&[1]) {
                log::error!("failed to wake main loop: {}", err);
            }
        }
    }
}

/// RX has no per-transfer deadline (an idle network legitimately leaves the bulk-in read pending), so
/// a stall is detected statistically: TX keeps completing frames while not one RX transfer
/// completes. Seen on the SP3 during a bulk scp upload (#16): `rx xfers` frozen, `tx calls` rising.
/// First reset the bulk-in endpoint (drops a lost transfer), then, if RX still does not move,
/// replace the rx thread with one reading through a fresh stateless xfer handle.
fn rx_watchdog(
    scheme: String,
    port: PortId,
    bulk_in: u8,
    queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    wake: PipeWriter,
    wake_pending: Arc<AtomicBool>,
    link_up: Arc<AtomicBool>,
) {
    let (mut last_tx, mut last_rx) = (TX_CALLS.load(Ordering::Relaxed), RX_XFERS.load(Ordering::Relaxed));
    let mut quiet = 0u32;
    // 0: armed, 1: endpoint reset done, 2: rx thread replaced (wait until RX moves again)
    let mut stage = 0u32;
    loop {
        thread::sleep(Duration::from_secs(1));
        let (tx, rx) = (TX_CALLS.load(Ordering::Relaxed), RX_XFERS.load(Ordering::Relaxed));
        // The stall seen on the SP3 (#16) left TX nearly idle (no data to ACK any more, only the
        // netlog), so any TX activity with zero RX completions counts as starved.
        let starving = link_up.load(Ordering::Relaxed) && rx == last_rx && tx != last_tx;
        let idle = rx == last_rx && tx == last_tx;
        let moved = rx != last_rx;
        (last_tx, last_rx) = (tx, rx);
        if moved {
            quiet = 0;
            stage = 0;
            continue;
        }
        if !starving {
            if !idle {
                quiet = 0;
            }
            continue;
        }
        quiet += 1;
        let wait = if stage == 0 { 5 } else { 10 };
        if quiet < wait || stage >= 2 {
            continue;
        }
        quiet = 0;
        RX_STALLS.fetch_add(1, Ordering::Relaxed);
        log::error!(
            "rx starved: no bulk-in transfer completed for {} s while tx calls rose to {} (rx xfers {}, frames {}); recovery stage {}",
            wait, tx, rx, RX_FRAMES.load(Ordering::Relaxed), stage
        );
        let handle = match XhciClientHandle::new(scheme.clone(), port) {
            Ok(h) => h,
            Err(err) => {
                log::error!("rx recovery: cannot reopen port: {}", err);
                continue;
            }
        };
        log::warn!("rx recovery: stage {} starting", stage);
        if stage == 0 {
            match handle.open_endpoint(bulk_in) {
                Ok(mut ep) => {
                    match ep.status() {
                        Ok(st) => log::warn!("rx recovery: bulk-in endpoint state {:?}", st),
                        Err(err) => log::warn!("rx recovery: endpoint status failed: {}", err),
                    }
                    log::warn!("rx recovery: resetting the bulk-in endpoint");
                    if let Err(err) = ep.reset(false) {
                        log::warn!("rx recovery: endpoint reset failed: {}", err);
                    } else {
                        log::warn!("rx recovery: endpoint reset done");
                    }
                }
                Err(err) => log::warn!("rx recovery: cannot open the endpoint control: {}", err),
            }
            stage = 1;
            continue;
        }
        // The endpoint reset did not bring RX back: new generation, new handle.
        if RX_GEN.load(Ordering::Relaxed) >= 8 {
            log::error!("rx keeps stalling: giving up");
            continue;
        }
        let file = match handle.open_endpoint_xfer(bulk_in) {
            Ok(f) => f,
            Err(err) => {
                log::error!("rx recovery: cannot open an xfer handle: {}", err);
                continue;
            }
        };
        let generation = RX_GEN.fetch_add(1, Ordering::AcqRel) + 1;
        let (q, w, pending) = (queue.clone(), match wake.try_clone() {
            Ok(w) => w,
            Err(err) => {
                log::error!("rx recovery: cannot clone the wake pipe: {}", err);
                continue;
            }
        }, wake_pending.clone());
        thread::Builder::new()
            .name(format!("axged-rx{generation}"))
            .spawn(move || rx_thread(RxSource::Xfer(file, Vec::new()), generation, q, w, pending))
            .expect("axged: failed to spawn rx thread");
        log::warn!("rx recovery: restarted RX on a fresh xfer handle (generation {})", generation);
        stage = 2;
    }
}

fn link_thread(dev: Axge, link_up: Arc<AtomicBool>, initial: Option<device::Link>) {
    let mut current = initial;
    let mut ticks = 0u32;
    loop {
        if REINIT_REQ.swap(false, Ordering::AcqRel) {
            match dev.init() {
                Ok(_) => log::warn!("chip re-initialised"),
                Err(err) => log::error!("chip re-init failed: {}", err),
            }
            // autonegotiation restarted: let the poll below re-apply the link
            current = None;
            link_up.store(false, Ordering::Relaxed);
        }
        ticks += 1;
        if ticks % 30 == 0 {
            log::info!(
                "stats: rx xfers {} bytes {} frames {} malformed {} delivered {}; tx calls {} dropped {} frames {} errors {} stalls {}; rx stalls {}; main events {} (rx pipe {}) link {}",
                RX_XFERS.load(Ordering::Relaxed),
                RX_BYTES.load(Ordering::Relaxed),
                RX_FRAMES.load(Ordering::Relaxed),
                RX_BAD.load(Ordering::Relaxed),
                RX_DELIVERED.load(Ordering::Relaxed),
                TX_CALLS.load(Ordering::Relaxed),
                TX_DROPPED.load(Ordering::Relaxed),
                TX_FRAMES.load(Ordering::Relaxed),
                TX_ERRORS.load(Ordering::Relaxed),
                TX_STALLS.load(Ordering::Relaxed),
                RX_STALLS.load(Ordering::Relaxed),
                MAIN_EVENTS.load(Ordering::Relaxed),
                MAIN_EVENTS_RX.load(Ordering::Relaxed),
                link_up.load(Ordering::Relaxed),
            );
        }
        match dev.poll_link() {
            Ok(link) if link != current => {
                match link {
                    Some(l) => {
                        log::info!(
                            "link up: {:?} {} duplex{}",
                            l.speed,
                            if l.full_duplex { "full" } else { "half" },
                            if l.pause { ", flow control" } else { "" }
                        );
                        if let Err(err) = dev.apply_link(l) {
                            log::warn!("failed to apply link settings: {}", err);
                        }
                        link_up.store(true, Ordering::Relaxed);
                    }
                    None => {
                        log::info!("link down");
                        link_up.store(false, Ordering::Relaxed);
                    }
                }
                current = link;
            }
            Ok(_) => {}
            Err(err) => log::warn!("failed to poll PHY: {}", err),
        }
        thread::sleep(Duration::from_secs(1));
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    const USAGE: &str = "axged <scheme> <port> <interface>";
    let mut args = env::args().skip(1);
    let scheme = args.next().expect(USAGE);
    let port: PortId = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("axged: invalid port id");
    let interface: u8 = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("axged: invalid interface number");

    let name = format!(
        "{}_{}_axge",
        scheme.trim_start_matches("usb."),
        port
    );
    common::setup_logging(
        "net",
        "usb",
        &name,
        common::output_level(),
        common::file_level(),
    );
    log::info!("ASIX AX88179 driver on {} port {} interface {}", scheme, port, interface);

    let handle = XhciClientHandle::new(scheme.clone(), port).expect("axged: failed to open port");
    let Some((eps, product, bcd)) = find_endpoints(&handle, interface) else {
        log::error!("no bulk in/out endpoint pair on interface {}", interface);
        process::exit(1);
    };

    handle
        .configure_endpoints(&ConfigureEndpointsReq {
            config_desc: eps.config_value,
            interface_desc: Some(interface),
            alternate_setting: Some(eps.alternate),
            hub_ports: None,
        })
        .expect("axged: failed to configure endpoints");

    let bulk_in = handle
        .open_endpoint(eps.bulk_in)
        .expect("axged: failed to open bulk in endpoint");
    let bulk_out = handle
        .open_endpoint(eps.bulk_out)
        .expect("axged: failed to open bulk out endpoint");

    let dev = Axge::new(handle, product, bcd);
    let mac = match dev.init() {
        Ok(mac) => mac,
        Err(err) => {
            log::error!("chip init failed: {}", err);
            process::exit(1);
        }
    };
    log::info!(
        "MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, bulk in {} out {} (max packet {})",
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5],
        eps.bulk_in,
        eps.bulk_out,
        eps.out_max_packet
    );

    // Wait for autonegotiation before netstack/dhcpd see the adapter, so
    // DHCP's first packets aren't dropped for lack of carrier (dhcpd doesn't
    // retry). Poll the PHY with yield_now instead of sleeping: timed sleeps on
    // Redox can overshoot by seconds or not return when the system is idle.
    let link_up = Arc::new(AtomicBool::new(false));
    let start = std::time::Instant::now();
    let mut initial_link = None;
    while start.elapsed() < Duration::from_secs(6) {
        match dev.poll_link() {
            Ok(Some(link)) => {
                initial_link = Some(link);
                break;
            }
            Ok(None) => {}
            Err(err) => log::warn!("failed to poll PHY: {}", err),
        }
        for _ in 0..1000 {
            thread::yield_now();
        }
    }
    match initial_link {
        Some(link) => {
            if let Err(err) = dev.apply_link(link) {
                log::warn!("failed to apply link settings: {}", err);
            }
            link_up.store(true, Ordering::Relaxed);
            log::info!("link up after {:?}: {:?}", start.elapsed(), link);
        }
        None => log::info!("no link yet (cable unplugged?), continuing"),
    }

    let rx_queue = Arc::new(Mutex::new(VecDeque::new()));
    let (mut wake_rx, wake_tx) = std::io::pipe().expect("axged: failed to create pipe");
    let wake_pending = Arc::new(AtomicBool::new(false));
    let wake_tx_wd = wake_tx.try_clone().expect("axged: failed to clone the wake pipe");

    {
        let q = rx_queue.clone();
        let pending = wake_pending.clone();
        thread::Builder::new()
            .name("axged-rx".into())
            .spawn(move || rx_thread(RxSource::Ctl(bulk_in), 0, q, wake_tx, pending))
            .expect("axged: failed to spawn rx thread");
    }
    {
        let (scheme, q, pending, up) = (scheme.clone(), rx_queue.clone(), wake_pending.clone(), link_up.clone());
        let wake = wake_tx_wd;
        let bulk_in_num = eps.bulk_in;
        thread::Builder::new()
            .name("axged-rxwd".into())
            .spawn(move || rx_watchdog(scheme, port, bulk_in_num, q, wake, pending, up))
            .expect("axged: failed to spawn rx watchdog");
    }
    {
        let up = link_up.clone();
        thread::Builder::new()
            .name("axged-link".into())
            .spawn(move || link_thread(dev, up, initial_link))
            .expect("axged: failed to spawn link thread");
    }

    let (tx, tx_frames) = std::sync::mpsc::sync_channel(TX_QUEUE_MAX);
    let tx = Arc::new(Mutex::new(tx));
    let tx_alive = Arc::new(AtomicBool::new(true));
    let tx_stalled = Arc::new(AtomicBool::new(false));
    {
        let alive = tx_alive.clone();
        thread::Builder::new()
            .name("axged-tx".into())
            .spawn(move || tx_thread(CtlSink(bulk_out), tx_frames, 0, alive))
            .expect("axged: failed to spawn tx thread");
    }
    {
        let (scheme, tx, stalled, alive) =
            (scheme.clone(), tx.clone(), tx_stalled.clone(), tx_alive.clone());
        let (bulk_out, out_max_packet) = (eps.bulk_out, eps.out_max_packet);
        thread::Builder::new()
            .name("axged-txwd".into())
            .spawn(move || {
                tx_watchdog(scheme, port, bulk_out, mac, out_max_packet, tx, stalled, alive)
            })
            .expect("axged: failed to spawn tx watchdog");
    }

    let adapter = UsbEthernet {
        mac,
        tx,
        out_max_packet: eps.out_max_packet,
        rx_queue,
        link_up,
        tx_stalled,
    };
    let mut scheme = NetworkScheme::new(move || adapter, daemon, format!("network.{name}"));

    user_data! {
        enum Source {
            Rx,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("axged: failed to create event queue");
    event_queue
        .subscribe(
            wake_rx.as_raw_fd() as usize,
            Source::Rx,
            event::EventFlags::READ,
        )
        .expect("axged: failed to watch rx pipe");
    event_queue
        .subscribe(
            scheme.event_handle().raw(),
            Source::Scheme,
            event::EventFlags::READ,
        )
        .expect("axged: failed to watch scheme");

    scheme.tick().expect("axged: scheme tick failed");

    let mut drain = [0u8; 1];
    for event in event_queue.map(|e| e.expect("axged: failed to get next event")) {
        MAIN_EVENTS.fetch_add(1, Ordering::Relaxed);
        if let Source::Rx = event.user_data {
            MAIN_EVENTS_RX.fetch_add(1, Ordering::Relaxed);
            // Clear the flag before consuming the byte: if rx sets it again in
            // between, its new byte keeps the pipe readable for the next event.
            wake_pending.store(false, Ordering::Release);
            let _ = wake_rx.read(&mut drain);
        }
        scheme.tick().expect("axged: scheme tick failed");
    }
    unreachable!()
}

fn main() {
    daemon::Daemon::new_unsupervised(daemon);
}
