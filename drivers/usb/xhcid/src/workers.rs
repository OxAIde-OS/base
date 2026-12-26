//! Low-overhead per-worker state table, watchdog, and `/scheme/usb.*/workers`
//! snapshot formatter for `xhcid`'s fixed `SCHEME_WORKERS = 32` pool.
//!
//! Fast path uses only relaxed atomics (no mutexes, no heap allocation, no logging).

use std::cell::Cell;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::sync::OnceLock;
use std::thread;
use std::time::{Duration, Instant};

pub const MAX_WORKERS: usize = 32;
pub const HIGH_WATER_THRESHOLD: usize = 24;
const HIGH_WATER_RESET: usize = 20;
const STUCK_AFTER_MS: u64 = 5_000;

/// Request kind codes stored in `WorkerSlot::kind`.
pub const KIND_IDLE: u8 = 0;
pub const KIND_OPENAT: u8 = 1;
pub const KIND_READ: u8 = 2;
pub const KIND_WRITE: u8 = 3;
pub const KIND_FSTAT: u8 = 4;
pub const KIND_FPATH: u8 = 5;
pub const KIND_CLOSE: u8 = 6;
pub const KIND_OTHER: u8 = 7;

fn kind_name(k: u8) -> &'static str {
    match k {
        KIND_IDLE => "idle",
        KIND_OPENAT => "openat",
        KIND_READ => "read",
        KIND_WRITE => "write",
        KIND_FSTAT => "fstat",
        KIND_FPATH => "fpath",
        KIND_CLOSE => "close",
        _ => "other",
    }
}

/// Best-effort client class codes stored in `WorkerSlot::client_kind`.
pub const CLIENT_UNKNOWN: u8 = 0;
pub const CLIENT_AXGED: u8 = 1;
pub const CLIENT_USBSCSID: u8 = 2;
pub const CLIENT_USBHIDD: u8 = 3;
pub const CLIENT_BTUSBD: u8 = 4;
pub const CLIENT_USBHUBD: u8 = 5;

fn client_name(c: u8) -> &'static str {
    match c {
        CLIENT_AXGED => "axged",
        CLIENT_USBSCSID => "usbscsid",
        CLIENT_USBHIDD => "usbhidd",
        CLIENT_BTUSBD => "btusbd",
        CLIENT_USBHUBD => "usbhubd",
        _ => "?",
    }
}

pub fn classify_client(vendor_id: u16, if_class: u8) -> u8 {
    match if_class {
        0x03 => CLIENT_USBHIDD,
        0x08 => CLIENT_USBSCSID,
        0x09 => CLIENT_USBHUBD,
        0xe0 => CLIENT_BTUSBD,
        0x02 | 0x0a => CLIENT_AXGED,
        _ if vendor_id == 0x0b95 => CLIENT_AXGED, // ASIX USB ethernet
        _ => CLIENT_UNKNOWN,
    }
}

// Endpoint flag bits in `WorkerSlot::ep_flags`.
const EP_KNOWN: u8 = 1 << 0;
const EP_IN: u8 = 1 << 1;
const EP_INTR: u8 = 1 << 2;
const EP_CTL: u8 = 1 << 3;

struct WorkerSlot {
    busy_since_ms: AtomicU64, // 0 = idle; >0 = ms since driver start
    gen: AtomicU64,
    reported_gen: AtomicU64,
    kind: AtomicU8,
    fd: AtomicU64,
    len: AtomicU32,
    client_pid: AtomicU32,
    client_kind: AtomicU8,
    slot: AtomicU8,
    ep: AtomicU8,
    dci: AtomicU8,
    ep_flags: AtomicU8,
    ring_enq: AtomicU64,
}

impl WorkerSlot {
    const fn new() -> Self {
        Self {
            busy_since_ms: AtomicU64::new(0),
            gen: AtomicU64::new(0),
            reported_gen: AtomicU64::new(0),
            kind: AtomicU8::new(KIND_IDLE),
            fd: AtomicU64::new(0),
            len: AtomicU32::new(0),
            client_pid: AtomicU32::new(0),
            client_kind: AtomicU8::new(CLIENT_UNKNOWN),
            slot: AtomicU8::new(0),
            ep: AtomicU8::new(0),
            dci: AtomicU8::new(0),
            ep_flags: AtomicU8::new(0),
            ring_enq: AtomicU64::new(0),
        }
    }
}

struct RingSlot {
    enq: AtomicU64,
    deq: AtomicU64,
    last_cc: AtomicU8,
}

impl RingSlot {
    const fn new() -> Self {
        Self {
            enq: AtomicU64::new(0),
            deq: AtomicU64::new(0),
            last_cc: AtomicU8::new(0),
        }
    }
}

static WORKERS: [WorkerSlot; MAX_WORKERS] = [const { WorkerSlot::new() }; MAX_WORKERS];
// Lockless per-(slot, dci) ring state table (32 slots * 32 dcis = 1024 entries).
static RINGS: [RingSlot; 1024] = [const { RingSlot::new() }; 1024];
static HIGH_WATER_REPORTED: AtomicBool = AtomicBool::new(false);
static HIGH_WATER_PEAK: AtomicU32 = AtomicU32::new(0);

thread_local! {
    static WORKER_ID: Cell<usize> = const { Cell::new(usize::MAX) };
}

fn ring_idx(slot: u8, dci: u8) -> usize {
    (((slot as usize) & 31) << 5) | ((dci as usize) & 31)
}

pub fn now_ms() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    // +1 so 0 remains the "idle" sentinel.
    START.get_or_init(Instant::now).elapsed().as_millis() as u64 + 1
}

/// Assign this thread its fixed worker index (0..MAX_WORKERS).
pub fn set_worker_id(id: usize) {
    WORKER_ID.with(|c| c.set(id));
}

fn current_slot() -> Option<&'static WorkerSlot> {
    let id = WORKER_ID.with(|c| c.get());
    WORKERS.get(id)
}

/// Record a transfer submit's ring enqueue pointer/index (lockless).
pub fn record_ring_enq(slot: u8, dci: u8, enq: u64) {
    RINGS[ring_idx(slot, dci)].enq.store(enq, Ordering::Relaxed);
    if let Some(w) = current_slot() {
        w.ring_enq.store(enq, Ordering::Relaxed);
    }
}

/// Record a transfer event completion's dequeue pointer and completion code (lockless).
pub fn record_ring_event(slot: u8, dci: u8, deq: u64, cc: u8) {
    let r = &RINGS[ring_idx(slot, dci)];
    r.deq.store(deq, Ordering::Relaxed);
    r.last_cc.store(cc, Ordering::Relaxed);
}

/// Annotate the current worker with endpoint and client metadata (lockless).
pub fn set_endpoint(
    slot: u8,
    ep: u8,
    dci: u8,
    is_in: bool,
    is_intr: bool,
    is_ctl: bool,
    client_kind: u8,
) {
    let Some(w) = current_slot() else {
        return;
    };
    let mut flags = EP_KNOWN;
    if is_in {
        flags |= EP_IN;
    }
    if is_intr {
        flags |= EP_INTR;
    }
    if is_ctl {
        flags |= EP_CTL;
    }
    w.slot.store(slot, Ordering::Relaxed);
    w.ep.store(ep, Ordering::Relaxed);
    w.dci.store(dci, Ordering::Relaxed);
    w.client_kind.store(client_kind, Ordering::Relaxed);
    w.ep_flags.store(flags, Ordering::Relaxed);
}

/// RAII guard marking the current worker busy for the duration of one scheme request.
pub struct WorkerGuard(Option<&'static WorkerSlot>);

impl WorkerGuard {
    #[inline]
    pub fn enter(kind: u8, fd: usize, len: usize, client_pid: usize) -> Self {
        let Some(w) = current_slot() else {
            return Self(None);
        };
        w.kind.store(kind, Ordering::Relaxed);
        w.fd.store(fd as u64, Ordering::Relaxed);
        w.len.store(len.min(u32::MAX as usize) as u32, Ordering::Relaxed);
        w.client_pid.store(client_pid as u32, Ordering::Relaxed);
        w.client_kind.store(CLIENT_UNKNOWN, Ordering::Relaxed);
        w.slot.store(0, Ordering::Relaxed);
        w.ep.store(0, Ordering::Relaxed);
        w.dci.store(0, Ordering::Relaxed);
        w.ep_flags.store(0, Ordering::Relaxed);
        w.ring_enq.store(0, Ordering::Relaxed);
        w.gen.fetch_add(1, Ordering::Relaxed);
        w.busy_since_ms.store(now_ms(), Ordering::Release);
        Self(Some(w))
    }
}

impl Drop for WorkerGuard {
    #[inline]
    fn drop(&mut self) {
        if let Some(w) = self.0 {
            w.busy_since_ms.store(0, Ordering::Release);
            w.kind.store(KIND_IDLE, Ordering::Relaxed);
        }
    }
}

fn format_worker_line(out: &mut String, idx: usize, w: &WorkerSlot, now: u64) {
    let since = w.busy_since_ms.load(Ordering::Acquire);
    if since == 0 {
        let _ = writeln!(out, "w{idx:02} idle");
        return;
    }
    let elapsed = now.saturating_sub(since);
    let kind = kind_name(w.kind.load(Ordering::Relaxed));
    let pid = w.client_pid.load(Ordering::Relaxed);
    let client = client_name(w.client_kind.load(Ordering::Relaxed));
    let fd = w.fd.load(Ordering::Relaxed);
    let len = w.len.load(Ordering::Relaxed);
    let flags = w.ep_flags.load(Ordering::Relaxed);
    if flags & EP_KNOWN != 0 {
        let slot = w.slot.load(Ordering::Relaxed);
        let ep = w.ep.load(Ordering::Relaxed);
        let dci = w.dci.load(Ordering::Relaxed);
        let dir = if flags & EP_IN != 0 { "IN" } else { "OUT" };
        let ty = if flags & EP_CTL != 0 {
            "ctl"
        } else if flags & EP_INTR != 0 {
            "intr"
        } else {
            "bulk"
        };
        let r = &RINGS[ring_idx(slot, dci)];
        let enq = w.ring_enq.load(Ordering::Relaxed);
        let ring_enq = r.enq.load(Ordering::Relaxed);
        let deq = r.deq.load(Ordering::Relaxed);
        let cc = r.last_cc.load(Ordering::Relaxed);
        let show_enq = if enq != 0 { enq } else { ring_enq };
        let _ = writeln!(
            out,
            "w{idx:02} BUSY {elapsed}ms {kind} client={client}(pid={pid}) slot={slot} ep={ep} dci={dci} {dir}/{ty} enq={show_enq:#x} deq={deq:#x} last_cc={cc} fd={fd} len={len}"
        );
    } else {
        let _ = writeln!(
            out,
            "w{idx:02} BUSY {elapsed}ms {kind} client={client}(pid={pid}) fd={fd} len={len}"
        );
    }
}

/// Format a snapshot of all 32 workers for `/scheme/usb.*/workers`.
pub fn format_snapshot() -> String {
    let now = now_ms();
    let busy = WORKERS
        .iter()
        .filter(|w| w.busy_since_ms.load(Ordering::Acquire) != 0)
        .count();
    let peak = HIGH_WATER_PEAK.load(Ordering::Relaxed);
    let mut out = String::with_capacity(2048);
    let _ = writeln!(
        out,
        "xhcid workers busy={busy}/{MAX_WORKERS} peak={peak} high_water={HIGH_WATER_THRESHOLD} uptime_ms={now}"
    );
    for (i, w) in WORKERS.iter().enumerate() {
        format_worker_line(&mut out, i, w, now);
    }
    out
}

/// Start the low-overhead request watchdog thread (`xhcid-wwatch`).
pub fn start_watchdog() {
    thread::Builder::new()
        .name("xhcid-wwatch".into())
        .spawn(|| loop {
            thread::sleep(Duration::from_secs(1));
            let now = now_ms();
            let busy = WORKERS
                .iter()
                .filter(|w| w.busy_since_ms.load(Ordering::Acquire) != 0)
                .count();
            // Track peak busy count atomically.
            let mut cur_peak = HIGH_WATER_PEAK.load(Ordering::Relaxed);
            while (busy as u32) > cur_peak {
                match HIGH_WATER_PEAK.compare_exchange_weak(
                    cur_peak,
                    busy as u32,
                    Ordering::Relaxed,
                    Ordering::Relaxed,
                ) {
                    Ok(_) => break,
                    Err(v) => cur_peak = v,
                }
            }
            if busy >= HIGH_WATER_THRESHOLD {
                if !HIGH_WATER_REPORTED.swap(true, Ordering::Relaxed) {
                    log::warn!(
                        "xhcid workers high water: {busy}/{MAX_WORKERS} busy (threshold {HIGH_WATER_THRESHOLD})"
                    );
                }
            } else if busy < HIGH_WATER_RESET {
                HIGH_WATER_REPORTED.store(false, Ordering::Relaxed);
            }
            for (i, w) in WORKERS.iter().enumerate() {
                let since = w.busy_since_ms.load(Ordering::Acquire);
                if since == 0 {
                    continue;
                }
                let elapsed = now.saturating_sub(since);
                if elapsed < STUCK_AFTER_MS {
                    continue;
                }
                let gen = w.gen.load(Ordering::Relaxed);
                if w.reported_gen.load(Ordering::Relaxed) == gen {
                    continue;
                }
                w.reported_gen.store(gen, Ordering::Relaxed);
                let mut line = String::with_capacity(192);
                format_worker_line(&mut line, i, w, now);
                log::warn!(
                    "xhcid slow request ({busy}/{MAX_WORKERS} busy): {}",
                    line.trim_end()
                );
            }
        })
        .expect("xhcid: failed to start worker watchdog");
}
