//! Counters for finding where USB throughput goes. Counters only; they change
//! no behaviour. Reported (and reset) every 30 s by the IRQ reactor as a
//! `stats:` line at info level. Relaxed atomics: updated from the request
//! worker threads and the reactor thread.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::OnceLock;
use std::time::Instant;

macro_rules! counters {
    ($($name:ident),* $(,)?) => { $(pub static $name: AtomicU64 = AtomicU64::new(0);)* };
}

counters!(
    // Client requests (scheme read/write on endpoint handles).
    REQ_XFER_IN, REQ_XFER_OUT, REQ_XFER_NODATA, REQ_CTL_OTHER,
    DATA_READS, DATA_WRITES, BYTES_IN, BYTES_OUT,
    JSON_DE, JSON_SER,
    // IRQ reactor.
    WAKE_IRQ, WAKE_TIMER, EVENTS, XFER_EVENTS,
    XFER_MATCHED_WAITING, XFER_EARLY_BUFFERED, XFER_EARLY_CLAIMED,
    // Transfer events that matched no waiter (kept as early events), and early
    // events dropped unclaimed by the 2 s retention.
    UNMATCHED_TRANSFER_EVENTS, EARLY_DROPPED,
    // Completions that finished before the doorbell time was recorded.
    TIMING_SKIPPED,
    // Reactor gauges (old-tracker#27): current lengths of `states` / `early_events` (not reset), their maxima,
    // the ack scan length (= states.len() at each `acknowledge`), per-event processing time and busy time per
    // reactor wake-up. Max/sum/n counters are reset at each report.
    STATES_LEN, EARLY_LEN, STATES_MAX, EARLY_MAX,
    SCAN_SUM, SCAN_N, SCAN_MAX,
    EV_NS_SUM, EV_N, EV_NS_MAX,
    LOOP_NS_SUM, LOOP_N, LOOP_NS_MAX,
    OLDEST_WAITER_MS,
);

pub fn max(c: &AtomicU64, v: u64) {
    c.fetch_max(v, Relaxed);
}

/// Transfer timing buckets: bulk/interrupt IN, OUT, and other (control).
pub const DIR_IN: usize = 0;
pub const DIR_OUT: usize = 1;
pub const DIR_OTHER: usize = 2;
const DIR_NAMES: [&str; 3] = ["in", "out", "other"];

/// (count, sum ns, max ns) per direction: doorbell -> waker called, and
/// waker called -> request thread resumed.
struct Bucket {
    n: AtomicU64,
    sum: AtomicU64,
    max: AtomicU64,
}
#[allow(clippy::declare_interior_mutable_const)]
const BUCKET: Bucket = Bucket {
    n: AtomicU64::new(0),
    sum: AtomicU64::new(0),
    max: AtomicU64::new(0),
};
static DB_TO_WAKE: [Bucket; 3] = [BUCKET; 3];
static WAKE_TO_RUN: [Bucket; 3] = [BUCKET; 3];

thread_local! {
    /// Direction of the transfer being queued on this thread; set by
    /// `Xhci::transfer` just before `execute_transfer`, consumed when the
    /// transfer future is created. Control transfers leave it at DIR_OTHER.
    static NEXT_DIR: std::cell::Cell<usize> = const { std::cell::Cell::new(DIR_OTHER) };
}

pub fn set_next_dir(dir: usize) {
    NEXT_DIR.with(|d| d.set(dir));
}

pub fn take_next_dir() -> usize {
    NEXT_DIR.with(|d| d.replace(DIR_OTHER))
}

#[inline]
pub fn inc(c: &AtomicU64) {
    c.fetch_add(1, Relaxed);
}

#[inline]
pub fn add(c: &AtomicU64, n: u64) {
    c.fetch_add(n, Relaxed);
}

/// Monotonic nanoseconds since first use, +1 so that 0 means "unset".
pub fn now_ns() -> u64 {
    static BASE: OnceLock<Instant> = OnceLock::new();
    BASE.get_or_init(Instant::now).elapsed().as_nanos() as u64 + 1
}

/// Per-transfer timestamps shared between the request thread and the reactor.
#[derive(Debug)]
pub struct Timing {
    pub rung: AtomicU64,
    pub woken: AtomicU64,
    pub dir: usize,
}

impl Timing {
    pub fn new(dir: usize) -> Self {
        Self {
            rung: AtomicU64::new(0),
            woken: AtomicU64::new(0),
            dir,
        }
    }
}

impl Default for Timing {
    fn default() -> Self {
        Self::new(DIR_OTHER)
    }
}

fn rec(b: &Bucket, ns: u64) {
    b.n.fetch_add(1, Relaxed);
    b.sum.fetch_add(ns, Relaxed);
    b.max.fetch_max(ns, Relaxed);
}

/// Called on the request thread when its transfer completion is picked up.
pub fn record_timing(t: &Timing) {
    let resumed = now_ns();
    let rung = t.rung.load(Relaxed);
    let woken = t.woken.load(Relaxed);
    if rung == 0 || woken == 0 || woken < rung {
        inc(&TIMING_SKIPPED);
        return;
    }
    rec(&DB_TO_WAKE[t.dir], woken - rung);
    rec(&WAKE_TO_RUN[t.dir], resumed.saturating_sub(woken));
}

/// Pass-through helpers for the data read/write results.
pub fn data_in(r: syscall::Result<usize>) -> syscall::Result<usize> {
    inc(&DATA_READS);
    if let Ok(n) = &r {
        add(&BYTES_IN, *n as u64);
    }
    r
}

pub fn data_out(r: syscall::Result<usize>) -> syscall::Result<usize> {
    inc(&DATA_WRITES);
    if let Ok(n) = &r {
        add(&BYTES_OUT, *n as u64);
    }
    r
}

/// Log and reset (max values are per interval).
/// Histogram of the events the controller posted since the last report, keyed by
/// (TRB type, slot, endpoint id, completion code). Idle-interrupt diagnosis: shows what fires.
static EVENT_KINDS: std::sync::Mutex<Vec<((u8, u8, u8, u8), u64)>> = std::sync::Mutex::new(Vec::new());

pub fn event_kind(trb_type: u8, slot: u8, endpoint: u8, code: u8) {
    if let Ok(mut v) = EVENT_KINDS.lock() {
        let key = (trb_type, slot, endpoint, code);
        match v.iter_mut().find(|e| e.0 == key) {
            Some(e) => e.1 += 1,
            None => {
                if v.len() < 64 {
                    v.push((key, 1));
                }
            }
        }
    }
}

fn report_event_kinds() {
    let mut v = EVENT_KINDS.lock().map(|mut g| std::mem::take(&mut *g)).unwrap_or_default();
    v.sort_by(|a, b| b.1.cmp(&a.1));
    let top: Vec<String> = v
        .iter()
        .take(10)
        .map(|((t, s, e, c), n)| format!("type {t} slot {s} ep {e} code {c}: {n}"))
        .collect();
    log::info!("events by kind (TRB type 32 transfer, 34 port status, 33 command, 37 host ctrl, 39 mfindex wrap; code 1 success 13 short packet): {}", top.join("; "));
}

pub fn report() {
    report_event_kinds();
    let t = |c: &AtomicU64| c.swap(0, Relaxed);
    let avg = |s: u64, n: u64| if n == 0 { 0 } else { s / n / 1000 };
    let mut timing = String::new();
    for (name, set) in [("doorbell->wake", &DB_TO_WAKE), ("wake->run", &WAKE_TO_RUN)] {
        for d in 0..3 {
            let (n, sum, max) = (t(&set[d].n), t(&set[d].sum), t(&set[d].max));
            timing += &format!(
                "; {name} {} n {n} avg {} us max {} us",
                DIR_NAMES[d],
                avg(sum, n),
                max / 1000
            );
        }
    }
    let (sn, sm) = (t(&SCAN_N), t(&SCAN_MAX));
    let ss = t(&SCAN_SUM);
    let (en, es, em) = (t(&EV_N), t(&EV_NS_SUM), t(&EV_NS_MAX));
    let (ln, ls, lm) = (t(&LOOP_N), t(&LOOP_NS_SUM), t(&LOOP_NS_MAX));
    let gauges = format!(
        "; reactor gauges: states {} (max {}) early {} (max {}) oldest waiter {} ms; ack scan avg {} max {} over {} events; per-event avg {} us max {} us over {}; loop busy {} ms total, avg {} us max {} us over {} wakes",
        STATES_LEN.load(Relaxed), t(&STATES_MAX), EARLY_LEN.load(Relaxed), t(&EARLY_MAX),
        OLDEST_WAITER_MS.load(Relaxed),
        if sn == 0 { 0 } else { ss / sn }, sm, sn,
        avg(es, en), em / 1000, en,
        ls / 1_000_000, avg(ls, ln), lm / 1000, ln,
    );
    log::info!(
        "stats: requests xfer-in {} xfer-out {} nodata {} other-ctl {}; data reads {} ({} B) writes {} ({} B); json de {} ser {}; reactor wakes irq {} timer {}, events {} (transfer {}: matched waiting {}, buffered early {}, claimed early {}; unmatched {}, early dropped {}){} (timing skipped {}){}",
        t(&REQ_XFER_IN), t(&REQ_XFER_OUT), t(&REQ_XFER_NODATA), t(&REQ_CTL_OTHER),
        t(&DATA_READS), t(&BYTES_IN), t(&DATA_WRITES), t(&BYTES_OUT),
        t(&JSON_DE), t(&JSON_SER),
        t(&WAKE_IRQ), t(&WAKE_TIMER), t(&EVENTS), t(&XFER_EVENTS),
        t(&XFER_MATCHED_WAITING), t(&XFER_EARLY_BUFFERED), t(&XFER_EARLY_CLAIMED),
        t(&UNMATCHED_TRANSFER_EVENTS), t(&EARLY_DROPPED),
        timing,
        t(&TIMING_SKIPPED),
        gauges,
    );
}
