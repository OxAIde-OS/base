//! Opt-in CPU-time profile of the packet path (task 10): where does a batch of frames spend its time?
//! Compiled in only when PROF_ON is true (tools-local/build-prof-images.sh flips it for the profile images); a no-op
//! otherwise. Spans accumulate cycles of the aarch64 virtual counter (a register read, no syscall) per stage; the
//! totals are printed every 4 s window that carried traffic: `PROF <proc> wall_ms=.. stage=count,total_us;...`.
//! Shared with driver-network via #[path], like lat.rs.
#![allow(dead_code)]

use std::sync::atomic::{AtomicU64, Ordering};

pub const PROF_ON: bool = false;

#[derive(Clone, Copy)]
#[repr(usize)]
pub enum S {
    Event, EvNet, EvTime, EvTcp, EvOther,
    RouterRx, Smoltcp, Dispatch, Notify, Arm, App,
    ReadSys, WriteSys, ReadEmpty,
    DrvRead, DrvWrite, DrvTick, DrvRxDrain, DrvRxDeliver, DrvUsbTx,
    // extra counters (value-valued: the "total" is a sum of quantities, not time)
    XRxFrames, XRxBatches, XRxBytes, XTxFrames, XTxBatches, XTxBytes,
    N,
}
const NAMES: [&str; S::N as usize] = [
    "event", "ev_net", "ev_time", "ev_tcp", "ev_other",
    "router_rx", "smoltcp", "dispatch", "notify", "arm_timer", "app_sched",
    "read_sys", "write_sys", "read_empty",
    "drv_read", "drv_write", "drv_tick", "drv_rx_drain", "drv_rx_deliver", "drv_usb_tx",
    "rx_frames", "rx_batches", "rx_bytes", "tx_frames", "tx_batches", "tx_bytes",
];
const IS_VALUE: usize = S::XRxFrames as usize;

static CNT: [AtomicU64; S::N as usize] = [const { AtomicU64::new(0) }; S::N as usize];
static VAL: [AtomicU64; S::N as usize] = [const { AtomicU64::new(0) }; S::N as usize];
static FIRST: AtomicU64 = AtomicU64::new(0);
static LAST: AtomicU64 = AtomicU64::new(0);
static STARTED: AtomicU64 = AtomicU64::new(0);

#[inline(always)]
fn now() -> u64 {
    let t: u64;
    #[cfg(target_arch = "aarch64")]
    unsafe {
        core::arch::asm!("mrs {}, cntvct_el0", out(reg) t, options(nomem, nostack));
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos() as u64).unwrap_or(0);
    }
    t
}

fn freq() -> u64 {
    #[cfg(target_arch = "aarch64")]
    {
        let f: u64;
        unsafe { core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack)) };
        f.max(1)
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        1_000_000_000
    }
}

/// Raw event stamps (for the request-arrival -> read analysis, tools-local/prof-trace.py): the first TRACE_MAX events of
/// each 4 s window with traffic are printed as `PTR <proc> kind,cycles;...`.
#[derive(Clone, Copy)]
#[repr(u8)]
pub enum E {
    NReadStart = 1, NReadEnd, NWriteStart, NWriteEnd,
    DEvt, DTickStart, DReadEnter, DReadExit, DWriteEnter, DWriteExit, DTickEnd,
}
const TRACE_MAX: usize = 600;
static TR_N: AtomicU64 = AtomicU64::new(0);
static TR_KIND: [AtomicU64; TRACE_MAX] = [const { AtomicU64::new(0) }; TRACE_MAX];
static TR_T: [AtomicU64; TRACE_MAX] = [const { AtomicU64::new(0) }; TRACE_MAX];

#[inline(always)]
pub fn ev(e: E) {
    if !PROF_ON {
        return;
    }
    let i = TR_N.fetch_add(1, Ordering::Relaxed) as usize;
    if i < TRACE_MAX {
        TR_T[i].store(now(), Ordering::Relaxed);
        TR_KIND[i].store(e as u64, Ordering::Release);
    }
}

pub struct Span(usize, u64);

impl Span {
    /// Account this span to another stage (e.g. a read that turned out empty).
    #[inline(always)]
    pub fn retag(&mut self, s: S) {
        if self.0 != usize::MAX {
            self.0 = s as usize;
        }
    }
}

#[inline(always)]
pub fn span(s: S) -> Span {
    if !PROF_ON {
        return Span(usize::MAX, 0);
    }
    Span(s as usize, now())
}

impl Drop for Span {
    #[inline(always)]
    fn drop(&mut self) {
        if self.0 == usize::MAX {
            return;
        }
        let t = now();
        CNT[self.0].fetch_add(1, Ordering::Relaxed);
        VAL[self.0].fetch_add(t.wrapping_sub(self.1), Ordering::Relaxed);
    }
}

/// Count a quantity (frames, bytes, batches).
#[inline(always)]
pub fn add(s: S, v: u64) {
    if !PROF_ON {
        return;
    }
    CNT[s as usize].fetch_add(1, Ordering::Relaxed);
    VAL[s as usize].fetch_add(v, Ordering::Relaxed);
    // Only frames count as activity: timer wake-ups happen all the time and must not keep the summary from printing.
    if matches!(s, S::XRxFrames | S::XTxFrames) {
        touch(now());
    }
}

#[inline(always)]
fn touch(t: u64) {
    if FIRST.load(Ordering::Relaxed) == 0 {
        FIRST.store(t, Ordering::Relaxed);
    }
    LAST.store(t, Ordering::Relaxed);
    if STARTED.swap(1, Ordering::Relaxed) == 0 {
        let _ = std::thread::Builder::new().name("prof-dump".into()).spawn(dump_thread);
    }
}

fn dump_thread() {
    // Windows of WINDOW_SECS: print a summary for every window that carried traffic (>= 100 frames), then reset. A quiet
    // trigger does not work on a live LAN (broadcasts never stop) and per-window lines also show ramp-up and steady state.
    const WINDOW_SECS: u64 = 4;
    let name = std::env::args().next().unwrap_or_default();
    let name = name.rsplit('/').next().unwrap_or("?").to_string();
    let f = freq();
    let mut t0 = now();
    loop {
        std::thread::sleep(std::time::Duration::from_secs(WINDOW_SECS));
        let t1 = now();
        let wall_us = t1.saturating_sub(t0) * 1_000_000 / f;
        t0 = t1;
        let frames = CNT[S::XRxFrames as usize].load(Ordering::Relaxed) + CNT[S::XTxFrames as usize].load(Ordering::Relaxed);
        let mut line = String::new();
        for i in 0..S::N as usize {
            let c = CNT[i].swap(0, Ordering::Relaxed);
            let v = VAL[i].swap(0, Ordering::Relaxed);
            if c == 0 {
                continue;
            }
            use std::fmt::Write;
            if i >= IS_VALUE {
                let _ = write!(line, "{}={},{};", NAMES[i], c, v);
            } else {
                let _ = write!(line, "{}={},{};", NAMES[i], c, v * 1_000_000 / f);
            }
        }
        let n = (TR_N.swap(0, Ordering::Relaxed) as usize).min(TRACE_MAX);
        if frames >= 100 && !line.is_empty() {
            log::info!("PROF {name} wall_us={wall_us} {line}");
            let mut tr = String::new();
            for i in 0..n {
                use std::fmt::Write;
                let _ = write!(tr, "{},{};", TR_KIND[i].load(Ordering::Acquire), TR_T[i].load(Ordering::Relaxed));
                if tr.len() > 700 || i + 1 == n {
                    log::info!("PTR {name} f={f} {tr}");
                    tr.clear();
                }
            }
        }
        for i in 0..TRACE_MAX {
            TR_KIND[i].store(0, Ordering::Relaxed);
        }
    }
}
