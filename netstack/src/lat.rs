//! Opt-in per-hop latency trace for ICMP echo packets (task 10, part A).
//!
//! Off unless FORCE_ON is set at build time (drivers), or the file /etc/netlat exists (netstack only) (looked for again every 16th call until found). The same file is
//! included by driver-network (via #[path]) so the netstack and the network drivers stamp on one clock
//! (CLOCK_MONOTONIC, ns). Records are keyed by the ICMP echo id/seq/type; marks without a packet use key 0.
//! They are kept in a ring and printed once, after 3 s without traffic:  `LAT <proc> stage,key,t_ns;...`
//! `tools-local/lat-join.py` joins the lines from all processes into per-hop medians/p90.
#![allow(dead_code)]

use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Mutex;

/// Set to true (tools-local/build-lat-images.sh does it temporarily) for the trace-enabled image variants: the
/// drivers run in a namespace without the file scheme, so they can't see /etc/netlat.
const FORCE_ON: bool = false;

static STATE: AtomicU8 = AtomicU8::new(0); // 0 unknown, 1 off, 2 on

static CALLS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Daemons started from the initfs run before /etc is mounted: while off, look for the file again
/// on every 16th call (a stat per 16 packets), and stay on once it was seen.
pub fn on() -> bool {
    // Build-time switch (NETLAT=1 in the environment of the base build): the drivers run in a namespace without
    // the file scheme, so they can't see /etc/netlat.
    if FORCE_ON {
        return true;
    }
    if STATE.load(Ordering::Relaxed) == 2 {
        return true;
    }
    if CALLS.fetch_add(1, Ordering::Relaxed) & 15 != 0 {
        return false;
    }
    if std::path::Path::new("/etc/netlat").exists() {
        STATE.store(2, Ordering::Relaxed);
        return true;
    }
    false
}

fn now_ns() -> u64 {
    let mut ts = syscall::TimeSpec::default();
    let _ = syscall::clock_gettime(syscall::CLOCK_MONOTONIC, &mut ts);
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// ICMP echo key of an Ethernet frame (ethertype IPv4, protocol 1, type 8 or 0): type<<32 | id<<16 | seq.
fn key_of_frame(f: &[u8]) -> Option<u64> {
    // Ethernet 14, IPv4 header (ihl), ICMP: type, code, csum(2), id(2), seq(2)
    if f.len() < 14 + 20 + 8 || f[12] != 0x08 || f[13] != 0x00 {
        return None;
    }
    key_of_ip(&f[14..])
}

fn key_of_ip(ip: &[u8]) -> Option<u64> {
    if ip.len() < 20 || ip[0] >> 4 != 4 || ip[9] != 1 {
        return None;
    }
    let ihl = (ip[0] & 15) as usize * 4;
    let icmp = ip.get(ihl..ihl + 8)?;
    if icmp[0] != 8 && icmp[0] != 0 {
        return None;
    }
    Some((icmp[0] as u64) << 32 | (icmp[4] as u64) << 24 | (icmp[5] as u64) << 16 | (icmp[6] as u64) << 8 | icmp[7] as u64)
}

/// Records go to a ring in memory; a background thread prints them only after the traffic has been quiet for
/// QUIET_SECS (printing to the serial console blocks for tens of ms and masks interrupts while it runs, which
/// would distort the very latencies being measured).
const RING: usize = 32768;
const QUIET_SECS: u64 = 3;
struct Ring {
    recs: Vec<(&'static str, u64, u64)>,
    next: usize,
    wrapped: bool,
    last_t: u64,
    started: bool,
}
static RING_BUF: Mutex<Ring> = Mutex::new(Ring { recs: Vec::new(), next: 0, wrapped: false, last_t: 0, started: false });

fn push(stage: &'static str, key: u64, t: u64) {
    let Ok(mut r) = RING_BUF.lock() else { return };
    if r.recs.is_empty() {
        r.recs = vec![("", 0, 0); RING];
    }
    let i = r.next;
    r.recs[i] = (stage, key, t);
    r.next = (i + 1) % RING;
    if r.next == 0 {
        r.wrapped = true;
    }
    if key != 0 {
        r.last_t = t; // only packet records count as traffic: unkeyed marks (timer wake-ups) never stop on a live board
    }
    if !r.started {
        r.started = true;
        drop(r);
        let _ = std::thread::Builder::new().name("lat-dump".into()).spawn(dump_thread);
    }
}

fn dump_thread() {
    let name = std::env::args().next().unwrap_or_default();
    let name = name.rsplit('/').next().unwrap_or("?").to_string();
    loop {
        std::thread::sleep(std::time::Duration::from_secs(1));
        let batch = {
            let Ok(mut r) = RING_BUF.lock() else { continue };
            if r.recs.is_empty() || r.last_t == 0 || now_ns().saturating_sub(r.last_t) < QUIET_SECS * 1_000_000_000 {
                continue;
            }
            let (start, n) = if r.wrapped { (r.next, RING) } else { (0, r.next) };
            if n == 0 {
                continue;
            }
            let mut v = Vec::with_capacity(n);
            for k in 0..n {
                let rec = r.recs[(start + k) % RING];
                if !rec.0.is_empty() {
                    v.push(rec);
                }
            }
            r.next = 0;
            r.wrapped = false;
            v
        };
        for chunk in batch.chunks(40) {
            let mut line = String::with_capacity(40 * 32);
            for (s, k, t) in chunk {
                use std::fmt::Write;
                let _ = write!(line, "{s},{k:x},{t};");
            }
            log::info!("LAT {name} {line}");
        }
    }
}

/// Stamp `stage` for an Ethernet frame, only if it is an ICMP echo request/reply.
pub fn frame(stage: &'static str, f: &[u8]) {
    if !on() {
        return;
    }
    if let Some(k) = key_of_frame(f) {
        push(stage, k, now_ns());
    }
}

/// Same for an IP packet (no Ethernet header).
pub fn ip(stage: &'static str, p: &[u8]) {
    if !on() {
        return;
    }
    if let Some(k) = key_of_ip(p) {
        push(stage, k, now_ns());
    }
}

/// Unkeyed mark (interrupt, event wake-up).
pub fn mark(stage: &'static str) {
    if !on() {
        return;
    }
    push(stage, 0, now_ns());
}
