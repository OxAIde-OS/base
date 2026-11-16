//! Cheap runtime counters, logged every `LOG_INTERVAL` at info level, and the
//! optional rx gate switch (`/etc/net/rx_gate`).
//!
//! netstack is single threaded; relaxed atomics are used only so the counters
//! can be plain statics shared between modules.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

pub const LOG_INTERVAL: Duration = Duration::from_secs(30);

pub static WAKE_NETWORK: AtomicU64 = AtomicU64::new(0);
pub static WAKE_TIME: AtomicU64 = AtomicU64::new(0);
pub static WAKE_IP: AtomicU64 = AtomicU64::new(0);
pub static WAKE_UDP: AtomicU64 = AtomicU64::new(0);
pub static WAKE_TCP: AtomicU64 = AtomicU64::new(0);
pub static WAKE_ICMP: AtomicU64 = AtomicU64::new(0);
pub static WAKE_NETCFG: AtomicU64 = AtomicU64::new(0);

pub static POLL_CALLS: AtomicU64 = AtomicU64::new(0);
pub static POLL_ITERS: AtomicU64 = AtomicU64::new(0);
pub static POLL_NANOS: AtomicU64 = AtomicU64::new(0);

pub static DEV_READS: AtomicU64 = AtomicU64::new(0);
pub static DEV_READ_FRAMES: AtomicU64 = AtomicU64::new(0);
pub static DEV_READ_WOULDBLOCK: AtomicU64 = AtomicU64::new(0);
pub static DEV_READ_SKIPPED_GATE: AtomicU64 = AtomicU64::new(0);
pub static FRAMES_SENT: AtomicU64 = AtomicU64::new(0);

/// Runtime switch: only read the device after a network scheme event.
pub static RX_GATE_ENABLED: AtomicBool = AtomicBool::new(false);
/// Set when the network scheme signals readable (or the timer safety net
/// fires), cleared when a device read returns WouldBlock. Only consulted when
/// `RX_GATE_ENABLED`.
pub static RX_MAYBE_READY: AtomicBool = AtomicBool::new(true);

#[inline]
pub fn inc(c: &AtomicU64) {
    c.store(c.load(Relaxed).wrapping_add(1), Relaxed);
}

/// Read `/etc/net/rx_gate` existence once and log the active mode.
pub fn init() {
    let on = std::path::Path::new("/etc/net/rx_gate").exists();
    RX_GATE_ENABLED.store(on, Relaxed);
    // warn!: netstack's console logger filters below Warn.
    warn!(
        "rx gate {} (/etc/net/rx_gate {})",
        if on { "ENABLED" } else { "disabled" },
        if on { "present" } else { "absent" }
    );
}

pub struct StatsLogger {
    last: Instant,
}

impl StatsLogger {
    pub fn new() -> Self {
        Self {
            last: Instant::now(),
        }
    }

    /// Call after each event; logs at most once per `LOG_INTERVAL`.
    pub fn maybe_log(&mut self) {
        let now = Instant::now();
        if now.duration_since(self.last) < LOG_INTERVAL {
            return;
        }
        self.last = now;
        let g = |c: &AtomicU64| c.load(Relaxed);
        warn!(
            "stats: wakes net {} time {} ip {} udp {} tcp {} icmp {} netcfg {}; poll calls {} iters {} in {} ms; dev reads {} (frames {} wouldblock {} gate-skipped {}); frames sent {}; rx gate {}",
            g(&WAKE_NETWORK),
            g(&WAKE_TIME),
            g(&WAKE_IP),
            g(&WAKE_UDP),
            g(&WAKE_TCP),
            g(&WAKE_ICMP),
            g(&WAKE_NETCFG),
            g(&POLL_CALLS),
            g(&POLL_ITERS),
            g(&POLL_NANOS) / 1_000_000,
            g(&DEV_READS),
            g(&DEV_READ_FRAMES),
            g(&DEV_READ_WOULDBLOCK),
            g(&DEV_READ_SKIPPED_GATE),
            g(&FRAMES_SENT),
            if RX_GATE_ENABLED.load(Relaxed) { "on" } else { "off" },
        );
    }
}
