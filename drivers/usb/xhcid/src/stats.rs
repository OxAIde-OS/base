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
    // Transfer timing (ns): doorbell -> waker called, waker -> request resumed.
    DB_TO_WAKE_N, DB_TO_WAKE_SUM, DB_TO_WAKE_MAX,
    WAKE_TO_RUN_N, WAKE_TO_RUN_SUM, WAKE_TO_RUN_MAX,
    // Completions that finished before the doorbell time was recorded.
    TIMING_SKIPPED,
);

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
#[derive(Default, Debug)]
pub struct Timing {
    pub rung: AtomicU64,
    pub woken: AtomicU64,
}

fn rec(n: &AtomicU64, sum: &AtomicU64, max: &AtomicU64, ns: u64) {
    n.fetch_add(1, Relaxed);
    sum.fetch_add(ns, Relaxed);
    max.fetch_max(ns, Relaxed);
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
    rec(&DB_TO_WAKE_N, &DB_TO_WAKE_SUM, &DB_TO_WAKE_MAX, woken - rung);
    rec(
        &WAKE_TO_RUN_N,
        &WAKE_TO_RUN_SUM,
        &WAKE_TO_RUN_MAX,
        resumed.saturating_sub(woken),
    );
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
pub fn report() {
    let t = |c: &AtomicU64| c.swap(0, Relaxed);
    let (n1, s1, m1) = (t(&DB_TO_WAKE_N), t(&DB_TO_WAKE_SUM), t(&DB_TO_WAKE_MAX));
    let (n2, s2, m2) = (t(&WAKE_TO_RUN_N), t(&WAKE_TO_RUN_SUM), t(&WAKE_TO_RUN_MAX));
    let avg = |s: u64, n: u64| if n == 0 { 0 } else { s / n / 1000 };
    log::info!(
        "stats: requests xfer-in {} xfer-out {} nodata {} other-ctl {}; data reads {} ({} B) writes {} ({} B); json de {} ser {}; reactor wakes irq {} timer {}, events {} (transfer {}: matched waiting {}, buffered early {}, claimed early {}); doorbell->wake n {} avg {} us max {} us; wake->run n {} avg {} us max {} us (timing skipped {})",
        t(&REQ_XFER_IN), t(&REQ_XFER_OUT), t(&REQ_XFER_NODATA), t(&REQ_CTL_OTHER),
        t(&DATA_READS), t(&BYTES_IN), t(&DATA_WRITES), t(&BYTES_OUT),
        t(&JSON_DE), t(&JSON_SER),
        t(&WAKE_IRQ), t(&WAKE_TIMER), t(&EVENTS), t(&XFER_EVENTS),
        t(&XFER_MATCHED_WAITING), t(&XFER_EARLY_BUFFERED), t(&XFER_EARLY_CLAIMED),
        n1, avg(s1, n1), m1 / 1000,
        n2, avg(s2, n2), m2 / 1000,
        t(&TIMING_SKIPPED),
    );
}
