//! lan75xxd: USB 2.0 gigabit Ethernet driver for the Microchip (SMSC)
//! LAN7500 / LAN7505 (e.g. the Ultra96-V2's onboard USB Ethernet).
//!
//! Chip programming from OpenBSD's mue(4) (sys/dev/usb/if_mue.c, ISC,
//! Copyright (c) 2018 Kevin Lo); driver structure from axged. Spawned by
//! xhcid via drivers.toml as `lan75xxd <scheme> <port> <interface>`.
//!
//! Threads:
//! * main: serves the `network.*` scheme for netstack; TX queues the frame.
//! * tx: packs queued frames into bulk-out transfers. Each USB transfer is
//!   several round trips to xhcid, so netstack must not wait for it, and one
//!   transfer should carry as many frames as are waiting.
//! * rx: blocking bulk-in reads, splits aggregated frames into a queue, then
//!   wakes main through a pipe.
//! * link: polls the PHY once a second and reprograms the MAC on changes.

use std::collections::{BTreeSet, VecDeque};
use std::fs::File;
use std::io::{PipeWriter, Read, Write};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;
use std::{env, process, thread};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventQueue};
use syscall::{Error, Result, EIO};
use xhcid_interface::{
    ConfigureEndpointsReq, EndpDirection, EndpointTy, PortId, XhciClientHandle, XhciEndpHandle,
};

/// Traffic counters, logged periodically by the link thread.
/// Software FCS check of received frames (off: trust the chip's RX error bit); LAN75XX_RX_SWCRC=1 enables it.
static RX_SW_CRC: AtomicBool = AtomicBool::new(false);
static RX_XFERS: AtomicU64 = AtomicU64::new(0);
static RX_BYTES: AtomicU64 = AtomicU64::new(0);
static RX_FRAMES: AtomicU64 = AtomicU64::new(0);
static RX_BAD: AtomicU64 = AtomicU64::new(0);
static RX_BAD_FCS: AtomicU64 = AtomicU64::new(0);
static RX_ERRORS: AtomicU64 = AtomicU64::new(0);
static TX_FRAMES: AtomicU64 = AtomicU64::new(0);
static TX_ERRORS: AtomicU64 = AtomicU64::new(0);
static TX_CALLS: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED: AtomicU64 = AtomicU64::new(0);
static TX_TRANSFERS: AtomicU64 = AtomicU64::new(0);
static MAIN_EVENTS: AtomicU64 = AtomicU64::new(0);
static MAIN_EVENTS_RX: AtomicU64 = AtomicU64::new(0);
static RX_DELIVERED: AtomicU64 = AtomicU64::new(0);
/// Pipelined rx order gate (see RxOrder): workers waiting for their turn,
/// next sequence expected (0 = unknown), highest sequence completed, and
/// deliveries that skipped a missing sequence number.
static GATE_WAITING: AtomicU64 = AtomicU64::new(0);
static GATE_NEXT: AtomicU64 = AtomicU64::new(0);
static GATE_MAX_SEQ: AtomicU64 = AtomicU64::new(0);
static GATE_FORCED: AtomicU64 = AtomicU64::new(0);
/// Queue depth gauges for the stats line (old-tracker#27): current rx/tx queue lengths (updated when frames
/// are queued), their peaks per 30 s, the gate's ready-set size (peak), and the time rx workers spent waiting
/// at the order gate (sum / count / max, microseconds).
static RXQ_LEN: AtomicU64 = AtomicU64::new(0);
static RXQ_PEAK: AtomicU64 = AtomicU64::new(0);
static TXQ_LEN: AtomicU64 = AtomicU64::new(0);
static TXQ_PEAK: AtomicU64 = AtomicU64::new(0);
static GATE_READY_PEAK: AtomicU64 = AtomicU64::new(0);
static GATE_WAIT_US: AtomicU64 = AtomicU64::new(0);
static GATE_WAIT_N: AtomicU64 = AtomicU64::new(0);
static GATE_WAIT_MAX_US: AtomicU64 = AtomicU64::new(0);

mod device;
mod framing;
mod regs;

use device::Lan75xx;

/// Transfers kept in flight (the LAN75XX_*_INFLIGHT environment variables override; the daemon has no environment on a board).
const DEFAULT_TX_INFLIGHT: usize = 4;
const DEFAULT_RX_INFLIGHT: usize = 2;

/// Bulk-in buffer: larger than the burst cap at high speed (37 x 512 bytes)
/// plus a maximum frame.
const RX_BUF_SIZE: usize = 32 * 1024;
/// Upper bound on queued RX frames before we start dropping.
const RX_QUEUE_MAX: usize = 1024;
/// Consecutive bulk-in failures before assuming the device is gone.
const RX_MAX_FAILURES: u32 = 50;

/// Frames waiting for the tx thread. Bounded like a NIC's ring: when full,
/// new frames are dropped and TCP recovers.
const TX_QUEUE_FRAMES: usize = 128;
/// Bytes per bulk-out transfer (the LAN7500's TX FIFO is far larger).
const TX_BATCH_BYTES: usize = 24 * 1024;
/// A bulk-out costs ~1.4 ms on the u96 whatever its size (xhcid round trip), so frames are collected: a worker starts
/// a transfer at once only when none is in flight; otherwise it waits until TX_MIN_FRAMES are queued (and fewer than
/// TX_MAX_INFLIGHT transfers run), or until a transfer completes (which wakes every worker).
const TX_MIN_FRAMES: usize = 8;
const TX_MAX_INFLIGHT: usize = 2;

struct TxQueue {
    frames: Mutex<VecDeque<Vec<u8>>>,
    ready: Condvar,
    /// Pipelined transfers submitted and not yet completed (changed with `frames` locked).
    inflight: AtomicUsize,
}

struct UsbEthernet {
    mac: [u8; 6],
    tx: Arc<TxQueue>,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    link_up: Arc<AtomicBool>,
}

impl NetworkAdapter for UsbEthernet {
    /// Carrier from the link thread's PHY poll (once a second), so netstack
    /// can fail routes over when the cable is pulled.
    fn link_up(&mut self) -> Option<bool> {
        Some(self.link_up.load(Ordering::Relaxed))
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.lock().unwrap().len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        let (popped, left) = {
            let mut q = self.rx_queue.lock().unwrap();
            (q.pop_front(), q.len() as u64)
        };
        RXQ_LEN.store(left, Ordering::Relaxed);
        let Some(frame) = popped else {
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
            TX_DROPPED.fetch_add(1, Ordering::Relaxed);
            // No carrier: drop like a real NIC would.
            return Ok(buf.len());
        }
        let mut frames = self.tx.frames.lock().unwrap();
        if frames.len() >= TX_QUEUE_FRAMES {
            TX_DROPPED.fetch_add(1, Ordering::Relaxed);
            return Ok(buf.len());
        }
        frames.push_back(buf.to_vec());
        TXQ_LEN.store(frames.len() as u64, Ordering::Relaxed);
        TXQ_PEAK.fetch_max(frames.len() as u64, Ordering::Relaxed);
        drop(frames);
        self.tx.ready.notify_one();
        Ok(buf.len())
    }
}

fn tx_thread(mut bulk_out: XhciEndpHandle, out_max_packet: usize, tx: Arc<TxQueue>) {
    let mut transfer = Vec::with_capacity(TX_BATCH_BYTES + 2048);
    loop {
        transfer.clear();
        let mut count = 0u64;
        {
            let mut frames = tx.frames.lock().unwrap();
            while frames.is_empty() {
                frames = tx.ready.wait(frames).unwrap();
            }
            while let Some(frame) = frames.front() {
                if count > 0 && transfer.len() + 8 + frame.len() > TX_BATCH_BYTES {
                    break;
                }
                let frame = frames.pop_front().unwrap();
                driver_network::lat::frame("d_txs", &frame);
                framing::append_tx(&frame, &mut transfer);
                count += 1;
            }
        }
        if transfer.len() % out_max_packet == 0 {
            // Would need a zero-length packet to end the transfer, which
            // xhcid does not send; the chip delimits frames by TX_CMD_A anyway.
            log::debug!("tx of {} bytes is a multiple of the max packet", transfer.len());
        }
        let _pu = driver_network::prof::span(driver_network::prof::S::DrvUsbTx);
        let res = bulk_out.transfer_write(&transfer);
        drop(_pu);
        match res {
            Ok(_) => {
                if transfer.len() > 8 {
                    driver_network::lat::frame("d_txd", &transfer[8..]);
                }
                TX_FRAMES.fetch_add(count, Ordering::Relaxed);
                TX_TRANSFERS.fetch_add(1, Ordering::Relaxed);
            }
            Err(err) => {
                TX_ERRORS.fetch_add(count, Ordering::Relaxed);
                log::warn!("tx of {count} frames failed: {err}");
                if let Err(err) = bulk_out.reset(false) {
                    log::warn!("tx endpoint reset failed: {err}");
                }
            }
        }
    }
}

/// Pipelined transmit: several of these run at once, each with its own stateless xhcid `xfer` handle, so the next
/// bulk-out transfer is queued while the previous one is still on the wire (a single blocking transfer_write cost ~1 ms
/// per call on the u96, 56% of the wall time while sending). They share the frame queue; each takes whatever is
/// queued when it is free. Frames of two concurrently built transfers may swap places on the ring if a worker is
/// preempted between taking its batch and submitting it; TCP copes with that rarely-seen reordering.
fn tx_worker_xfer(mut xfer: File, ctl: Arc<Mutex<XhciEndpHandle>>, tx: Arc<TxQueue>) {
    let mut transfer = Vec::with_capacity(TX_BATCH_BYTES + 2048);
    loop {
        transfer.clear();
        let mut count = 0u64;
        {
            let mut frames = tx.frames.lock().unwrap();
            loop {
                let inflight = tx.inflight.load(Ordering::Relaxed);
                if !frames.is_empty()
                    && (inflight == 0 || (inflight < TX_MAX_INFLIGHT && frames.len() >= TX_MIN_FRAMES))
                {
                    break;
                }
                frames = tx.ready.wait(frames).unwrap();
            }
            tx.inflight.fetch_add(1, Ordering::Relaxed);
            while let Some(frame) = frames.front() {
                if count > 0 && transfer.len() + 8 + frame.len() > TX_BATCH_BYTES {
                    break;
                }
                let frame = frames.pop_front().unwrap();
                driver_network::lat::frame("d_txs", &frame);
                framing::append_tx(&frame, &mut transfer);
                count += 1;
            }
            // More queued than this transfer took: let a sibling worker start on the rest.
            if !frames.is_empty() {
                tx.ready.notify_one();
            }
        }
        let _pu = driver_network::prof::span(driver_network::prof::S::DrvUsbTx);
        let res = xfer.write(&transfer);
        drop(_pu);
        {
            // Completed: workers waiting for this slot (or for more frames) re-check.
            let _frames = tx.frames.lock().unwrap();
            tx.inflight.fetch_sub(1, Ordering::Relaxed);
            tx.ready.notify_all();
        }
        match res {
            Ok(_) => {
                if transfer.len() > 8 {
                    driver_network::lat::frame("d_txd", &transfer[8..]);
                }
                TX_FRAMES.fetch_add(count, Ordering::Relaxed);
                TX_TRANSFERS.fetch_add(1, Ordering::Relaxed);
            }
            Err(err) => {
                TX_ERRORS.fetch_add(count, Ordering::Relaxed);
                log::warn!("tx of {count} frames failed: {err}");
                if let Err(err) = ctl.lock().unwrap().reset(false) {
                    log::warn!("tx endpoint reset failed: {err}");
                }
            }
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

fn rx_thread(
    mut bulk_in: XhciEndpHandle,
    queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    mut wake: PipeWriter,
    wake_pending: Arc<AtomicBool>,
) {
    let mut buf = vec![0u8; RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        let len = match bulk_in.transfer_read(&mut buf) {
            Ok(status) => {
                failures = 0;
                RX_XFERS.fetch_add(1, Ordering::Relaxed);
                RX_BYTES.fetch_add(u64::from(status.bytes_transferred), Ordering::Relaxed);
                status.bytes_transferred as usize
            }
            Err(err) => {
                failures += 1;
                log::warn!("rx failed ({}/{}): {}", failures, RX_MAX_FAILURES, err);
                if failures >= RX_MAX_FAILURES {
                    log::error!("too many rx failures, assuming adapter was unplugged");
                    process::exit(1);
                }
                let _ = bulk_in.reset(false);
                thread::sleep(Duration::from_millis(100));
                continue;
            }
        };

        driver_network::lat::mark("d_irq");
        rx_deliver(&buf[..len.min(buf.len())], &queue, &mut wake, &wake_pending);
    }
}

/// Split one bulk-in transfer into frames, queue them and wake the main loop.
fn rx_deliver(
    data: &[u8],
    queue: &Mutex<VecDeque<Vec<u8>>>,
    wake: &mut PipeWriter,
    wake_pending: &AtomicBool,
) {
    let _p = driver_network::prof::span(driver_network::prof::S::DrvRxDeliver);
    let len = data.len();
    let mut new_frames = 0;
    {
        let mut q = queue.lock().unwrap();
        let stats = framing::parse_rx(data, RX_SW_CRC.load(Ordering::Relaxed), |frame| {
            if q.len() < RX_QUEUE_MAX {
                driver_network::lat::frame("d_rx", frame);
                q.push_back(frame.to_vec());
                new_frames += 1;
                RXQ_LEN.store(q.len() as u64, Ordering::Relaxed);
                RXQ_PEAK.fetch_max(q.len() as u64, Ordering::Relaxed);
            }
        });
        RX_FRAMES.fetch_add(stats.frames as u64, Ordering::Relaxed);
        RX_BAD_FCS.fetch_add(stats.bad_fcs as u64, Ordering::Relaxed);
        RX_ERRORS.fetch_add(stats.errors as u64, Ordering::Relaxed);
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

/// Ordered delivery for the pipelined receive: transfers complete on the ring
/// in order, but the threads that waited for them may wake in any order.
/// Each carries xhcid's queue sequence number; frames are delivered in
/// sequence. `next` is unknown at start and after an error (sequence numbers
/// of failed transfers are lost); then the lowest completed one goes first.
struct RxOrder {
    state: Mutex<RxOrderState>,
    cv: Condvar,
    /// Number of workers: when all of them are waiting at the gate, the
    /// missing sequence number can't be coming and the lowest goes ahead.
    workers: usize,
}

struct RxOrderState {
    /// Other workers wait until the first transfer has completed, so `next`
    /// is known before more than one is in flight.
    primed: bool,
    next: Option<u64>,
    ready: BTreeSet<u64>,
}

fn rx_pipeline_worker(
    index: usize,
    mut xfer: File,
    ctl: Arc<Mutex<XhciEndpHandle>>,
    order: Arc<RxOrder>,
    queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    mut wake: PipeWriter,
    wake_pending: Arc<AtomicBool>,
) {
    if index > 0 {
        let mut st = order.state.lock().unwrap();
        while !st.primed {
            st = order.cv.wait(st).unwrap();
        }
    }
    let mut buf = vec![0u8; 8 + RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        let n = match xfer.read(&mut buf) {
            Ok(n) if n >= 8 => {
                failures = 0;
                n
            }
            res => {
                failures += 1;
                match res {
                    Ok(n) => log::warn!("rx short xfer read of {n} bytes ({}/{})", failures, RX_MAX_FAILURES),
                    Err(err) => log::warn!("rx failed ({}/{}): {}", failures, RX_MAX_FAILURES, err),
                }
                if failures >= RX_MAX_FAILURES {
                    log::error!("too many rx failures, assuming adapter was unplugged");
                    process::exit(1);
                }
                {
                    // Sequence numbers are lost with the failed transfer.
                    let mut st = order.state.lock().unwrap();
                    st.primed = true;
                    st.next = None;
                    GATE_NEXT.store(0, Ordering::Relaxed);
                    order.cv.notify_all();
                }
                let _ = ctl.lock().unwrap().reset(false);
                thread::sleep(Duration::from_millis(100));
                continue;
            }
        };
        driver_network::lat::mark("d_irq");
        let seq = u64::from_le_bytes(buf[..8].try_into().unwrap());
        let len = n - 8;
        RX_XFERS.fetch_add(1, Ordering::Relaxed);
        RX_BYTES.fetch_add(len as u64, Ordering::Relaxed);

        let mut st = order.state.lock().unwrap();
        st.ready.insert(seq);
        GATE_MAX_SEQ.fetch_max(seq, Ordering::Relaxed);
        GATE_READY_PEAK.fetch_max(st.ready.len() as u64, Ordering::Relaxed);
        let gate_t0 = std::time::Instant::now();
        let mut waited = Duration::ZERO;
        loop {
            let lowest = st.ready.first() == Some(&seq);
            let all_here = st.ready.len() >= order.workers;
            let my_turn = match st.next {
                Some(next) => seq <= next || (lowest && all_here),
                None => lowest,
            };
            // A sequence number that never shows up (a transfer lost by xhcid) would keep every worker at
            // the gate for good if only "all workers waiting" could release it, and under load not all
            // of them ever wait at once: after 20 ms the lowest ready transfer goes ahead.
            let timed_out = waited >= Duration::from_millis(20);
            let my_turn = my_turn || (lowest && timed_out && st.next.is_some());
            if my_turn {
                if matches!(st.next, Some(next) if seq > next) {
                    GATE_FORCED.fetch_add(1, Ordering::Relaxed);
                    log::warn!("rx order gate: sequence {} missing, delivering {}", st.next.unwrap(), seq);
                }
                break;
            }
            GATE_WAITING.fetch_add(1, Ordering::Relaxed);
            let (g, res) = order.cv.wait_timeout(st, Duration::from_millis(10)).unwrap();
            st = g;
            if res.timed_out() {
                waited += Duration::from_millis(10);
            }
            GATE_WAITING.fetch_sub(1, Ordering::Relaxed);
        }
        {
            let us = gate_t0.elapsed().as_micros() as u64;
            GATE_WAIT_US.fetch_add(us, Ordering::Relaxed);
            GATE_WAIT_N.fetch_add(1, Ordering::Relaxed);
            GATE_WAIT_MAX_US.fetch_max(us, Ordering::Relaxed);
        }
        // Deliver while holding the order lock so the next one can't pass us.
        rx_deliver(&buf[8..8 + len], &queue, &mut wake, &wake_pending);
        st.ready.remove(&seq);
        st.next = Some(seq + 1);
        GATE_NEXT.store(seq + 1, Ordering::Relaxed);
        st.primed = true;
        drop(st);
        // Wake everyone: only the thread holding `next` may go on.
        order.cv.notify_all();
    }
}

fn link_thread(dev: Lan75xx, link_up: Arc<AtomicBool>, initial: Option<device::Link>) {
    let mut current = initial;
    let mut ticks = 0u32;
    loop {
        ticks += 1;
        if ticks % 30 == 0 {
            log::info!(
                "stats: rx xfers {} bytes {} frames {} malformed {} bad-fcs {} errors {} delivered {}; tx calls {} dropped {} frames {} in {} transfers, errors {}; main events {} (rx pipe {}) link {}; rx gate: waiting {} next {} max seq {} forced {}; queues: rx {} (peak {}) tx {} (peak {}); gate ready peak {}, wait avg {} us max {} us over {} transfers",
                RX_XFERS.load(Ordering::Relaxed),
                RX_BYTES.load(Ordering::Relaxed),
                RX_FRAMES.load(Ordering::Relaxed),
                RX_BAD.load(Ordering::Relaxed),
                RX_BAD_FCS.load(Ordering::Relaxed),
                RX_ERRORS.load(Ordering::Relaxed),
                RX_DELIVERED.load(Ordering::Relaxed),
                TX_CALLS.load(Ordering::Relaxed),
                TX_DROPPED.load(Ordering::Relaxed),
                TX_FRAMES.load(Ordering::Relaxed),
                TX_TRANSFERS.load(Ordering::Relaxed),
                TX_ERRORS.load(Ordering::Relaxed),
                MAIN_EVENTS.load(Ordering::Relaxed),
                MAIN_EVENTS_RX.load(Ordering::Relaxed),
                link_up.load(Ordering::Relaxed),
                GATE_WAITING.load(Ordering::Relaxed),
                GATE_NEXT.load(Ordering::Relaxed),
                GATE_MAX_SEQ.load(Ordering::Relaxed),
                GATE_FORCED.load(Ordering::Relaxed),
                RXQ_LEN.load(Ordering::Relaxed),
                RXQ_PEAK.swap(0, Ordering::Relaxed),
                TXQ_LEN.load(Ordering::Relaxed),
                TXQ_PEAK.swap(0, Ordering::Relaxed),
                GATE_READY_PEAK.swap(0, Ordering::Relaxed),
                {
                    let (s, n) = (GATE_WAIT_US.swap(0, Ordering::Relaxed), GATE_WAIT_N.swap(0, Ordering::Relaxed));
                    if n == 0 { 0 } else { s / n }
                },
                GATE_WAIT_MAX_US.swap(0, Ordering::Relaxed),
                GATE_WAIT_N.load(Ordering::Relaxed),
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
    const USAGE: &str = "lan75xxd <scheme> <port> <interface>";
    let mut args = env::args().skip(1);
    let scheme = args.next().expect(USAGE);
    let port: PortId = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("lan75xxd: invalid port id");
    let interface: u8 = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("lan75xxd: invalid interface number");

    let name = format!(
        "{}_{}_lan75xx",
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
    log::info!("Microchip LAN7500 driver on {} port {} interface {}", scheme, port, interface);

    let handle = XhciClientHandle::new(scheme.clone(), port).expect("lan75xxd: failed to open port");
    let Some((eps, _product, _bcd)) = find_endpoints(&handle, interface) else {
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
        .expect("lan75xxd: failed to configure endpoints");

    let bulk_in = handle
        .open_endpoint(eps.bulk_in)
        .expect("lan75xxd: failed to open bulk in endpoint");
    let bulk_out = handle
        .open_endpoint(eps.bulk_out)
        .expect("lan75xxd: failed to open bulk out endpoint");

    // Pipelined receive: N bulk-in reads queued at once through xhcid's
    // stateless `xfer` handles (the ctl/data pair allows one transfer at a
    // time per endpoint). LAN75XX_RX_INFLIGHT=1 keeps the single ctl/data read.
    if env::var("LAN75XX_RX_SWCRC").map(|v| v == "1").unwrap_or(false) {
        RX_SW_CRC.store(true, Ordering::Relaxed);
    }
    let rx_inflight: usize = env::var("LAN75XX_RX_INFLIGHT")
        .ok()
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(DEFAULT_RX_INFLIGHT)
        .clamp(1, 8);
    let mut rx_xfers: Vec<File> = Vec::new();
    if rx_inflight > 1 {
        for _ in 0..rx_inflight {
            match handle.open_endpoint_xfer(eps.bulk_in) {
                Ok(f) => rx_xfers.push(f),
                Err(err) => {
                    log::warn!("cannot open xfer handle ({err}); rx not pipelined");
                    rx_xfers.clear();
                    break;
                }
            }
        }
    }
    // Pipelined transmit (see tx_worker_xfer). LAN75XX_TX_INFLIGHT=1 keeps the single blocking transfer_write.
    let tx_inflight: usize = env::var("LAN75XX_TX_INFLIGHT")
        .ok()
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(DEFAULT_TX_INFLIGHT)
        .clamp(1, 8);
    let mut tx_xfers: Vec<File> = Vec::new();
    if tx_inflight > 1 {
        for _ in 0..tx_inflight {
            match handle.open_endpoint_xfer(eps.bulk_out) {
                Ok(f) => tx_xfers.push(f),
                Err(err) => {
                    log::warn!("cannot open tx xfer handle ({err}); tx not pipelined");
                    tx_xfers.clear();
                    break;
                }
            }
        }
    }
    log::info!("tx in flight: {}", if tx_xfers.is_empty() { 1 } else { tx_xfers.len() });
    log::info!(
        "rx in flight: {}",
        if rx_xfers.is_empty() { 1 } else { rx_xfers.len() }
    );

    // The LAN7500 is a USB 2.0 device: always high speed when it works well.
    let dev = Lan75xx::new(handle, true);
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
    let (mut wake_rx, wake_tx) = std::io::pipe().expect("lan75xxd: failed to create pipe");
    let wake_pending = Arc::new(AtomicBool::new(false));

    if rx_xfers.is_empty() {
        let q = rx_queue.clone();
        let pending = wake_pending.clone();
        thread::Builder::new()
            .name("lan75xxd-rx".into())
            .spawn(move || rx_thread(bulk_in, q, wake_tx, pending))
            .expect("lan75xxd: failed to spawn rx thread");
    } else {
        let ctl = Arc::new(Mutex::new(bulk_in));
        let order = Arc::new(RxOrder {
            state: Mutex::new(RxOrderState {
                primed: false,
                next: None,
                ready: BTreeSet::new(),
            }),
            cv: Condvar::new(),
            workers: rx_xfers.len(),
        });
        for (i, xfer) in rx_xfers.into_iter().enumerate() {
            let (ctl, order) = (ctl.clone(), order.clone());
            let (q, pending) = (rx_queue.clone(), wake_pending.clone());
            let wake = wake_tx.try_clone().expect("lan75xxd: failed to clone wake pipe");
            thread::Builder::new()
                .name(format!("lan75xxd-rx{i}"))
                .spawn(move || rx_pipeline_worker(i, xfer, ctl, order, q, wake, pending))
                .expect("lan75xxd: failed to spawn rx thread");
        }
    }
    {
        let up = link_up.clone();
        thread::Builder::new()
            .name("lan75xxd-link".into())
            .spawn(move || link_thread(dev, up, initial_link))
            .expect("lan75xxd: failed to spawn link thread");
    }

    let tx = Arc::new(TxQueue { frames: Mutex::new(VecDeque::new()), ready: Condvar::new(), inflight: AtomicUsize::new(0) });
    {
        let tx = tx.clone();
        let out_max_packet = eps.out_max_packet;
        if tx_xfers.is_empty() {
            thread::Builder::new()
                .name("lan75xxd-tx".into())
                .spawn(move || tx_thread(bulk_out, out_max_packet, tx))
                .expect("lan75xxd: failed to spawn tx thread");
        } else {
            let ctl = Arc::new(Mutex::new(bulk_out));
            for (i, xfer) in tx_xfers.into_iter().enumerate() {
                let (ctl, tx) = (ctl.clone(), tx.clone());
                thread::Builder::new()
                    .name(format!("lan75xxd-tx{i}"))
                    .spawn(move || tx_worker_xfer(xfer, ctl, tx))
                    .expect("lan75xxd: failed to spawn tx thread");
            }
        }
    }

    let adapter = UsbEthernet { mac, tx, rx_queue, link_up };
    let mut scheme = NetworkScheme::new(move || adapter, daemon, format!("network.{name}"));

    user_data! {
        enum Source {
            Rx,
            Scheme,
        }
    }

    let event_queue = EventQueue::<Source>::new().expect("lan75xxd: failed to create event queue");
    event_queue
        .subscribe(
            wake_rx.as_raw_fd() as usize,
            Source::Rx,
            event::EventFlags::READ,
        )
        .expect("lan75xxd: failed to watch rx pipe");
    event_queue
        .subscribe(
            scheme.event_handle().raw(),
            Source::Scheme,
            event::EventFlags::READ,
        )
        .expect("lan75xxd: failed to watch scheme");

    scheme.tick().expect("lan75xxd: scheme tick failed");

    let mut drain = [0u8; 1];
    for event in event_queue.map(|e| e.expect("lan75xxd: failed to get next event")) {
        driver_network::lat::mark("d_evt");
        driver_network::prof::ev(driver_network::prof::E::DEvt);
        MAIN_EVENTS.fetch_add(1, Ordering::Relaxed);
        if let Source::Rx = event.user_data {
            MAIN_EVENTS_RX.fetch_add(1, Ordering::Relaxed);
            // Clear the flag before consuming the byte: if rx sets it again in
            // between, its new byte keeps the pipe readable for the next event.
            wake_pending.store(false, Ordering::Release);
            let _ = wake_rx.read(&mut drain);
        }
        scheme.tick().expect("lan75xxd: scheme tick failed");
        driver_network::lat::mark("d_tickd");
    }
    unreachable!()
}

fn main() {
    daemon::Daemon::new_unsupervised(daemon);
}
