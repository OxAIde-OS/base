//! cpugov: CPU frequency cap for the Tegra194 CPU cores (first version: cap only).
//!
//! The firmware leaves the per-core NDIV requests (12.8 MHz per step) at its own values, up to 149
//! (1907.2 MHz). NVIDIA's power modes size the supply and the cooling for 1907.2 MHz only with at most
//! 4 cores online; with 5 or 6 online cores the top is 1420.8 MHz (NDIV 111). Redox brings all cores
//! online, so this daemon, through the kernel nodes `/scheme/sys/cpufreq` (read) and
//! `/scheme/sys/cpufreq_set` (write; kernel#22, the kernel itself refuses anything above the core's
//! firmware value or outside the BPMP's NDIV range):
//!
//! * reads each core's request and measured MHz (the thread pins itself to the core first),
//! * keeps every core at min(firmware value, cap): cap NDIV 111 with 5 or more cores (149 with 4 or
//!   fewer), NDIV 93 (1190.4 MHz) while the hottest BPMP thermal zone is at or above 80 C, back to the
//!   normal cap after 30 s under 70 C; a failed temperature read counts as hot and nothing is raised
//!   for 10 s after one;
//! * never raises above the firmware's value and does not scale on load;
//! * verifies each change with the feedback counters (a cluster runs at the maximum of its cores'
//!   requests; the measured MHz must be within 115.2 MHz of that) and stops changing anything when
//!   it does not match.
//!
//! Cores are grouped in pairs of logical ids ({0,1}, {2,3}, {4,5}), the devicetree's clusters.
//! `cpugov measure` prints the per-core values and a multiply-chain speed; `cpugov ndiv <cpu> <n>`
//! is the manual write used by the tests.

use std::fs;
use std::time::{Duration, Instant};

const NDIV_HOT: u64 = 93;
const NDIV_6CORE: u64 = 111;
const NDIV_4CORE: u64 = 149;
const MHZ_PER_NDIV_X10: u64 = 128;
const MATCH_MHZ: i64 = 115;
const HOT_MC: i32 = 80_000;
const COOL_MC: i32 = 70_000;
const COOL_HOLD: Duration = Duration::from_secs(30);
const FAIL_HOLD: Duration = Duration::from_secs(10);
const PERIOD: Duration = Duration::from_secs(2);
const HEARTBEAT: Duration = Duration::from_secs(60);

/// Online CPU count. std's available_parallelism() reports 1 on Redox; the kernel's own count is in
/// /scheme/sys/cpu ("CPUs: 6").
fn cpu_count() -> usize {
    fs::read_to_string("/scheme/sys/cpu")
        .ok()
        .and_then(|s| s.lines().find_map(|l| l.strip_prefix("CPUs:")?.trim().parse().ok()))
        .unwrap_or(1)
}

fn bpmp_read(path: &str) -> Option<String> {
    fs::read_to_string(format!("/scheme/bpmp/{path}")).ok()
}

/// (zone, millicelsius) for every valid BPMP zone; None if any read fails.
fn read_temps() -> Option<Vec<(u32, i32)>> {
    let zones = bpmp_read("thermal/zones")?;
    let valid = zones.split("valid=").nth(1)?.trim();
    let mut out = Vec::new();
    for z in valid.split(',').filter(|s| !s.is_empty()) {
        let id: u32 = z.parse().ok()?;
        let line = bpmp_read(&format!("thermal/{z}"))?;
        let t: i32 = line.split("temp_mc=").nth(1)?.split_whitespace().next()?.parse().ok()?;
        out.push((id, t));
    }
    if out.is_empty() { None } else { Some(out) }
}

/// What the kernel node says about the CPU the caller was pinned to.
#[derive(Debug, Clone, Copy)]
struct CoreState {
    req: u64,
    init: u64,
    mhz: i64,
}

fn field(line: &str, name: &str) -> Option<String> {
    line.split_whitespace().find_map(|w| w.strip_prefix(name)?.strip_prefix('=').map(|v| v.to_string()))
}

fn hex(s: &str) -> Option<u64> {
    u64::from_str_radix(s.trim_start_matches("0x"), 16).ok()
}

fn read_core(cpu: usize) -> Result<CoreState, String> {
    measure::pin(cpu)?;
    std::thread::sleep(Duration::from_millis(50));
    let line = fs::read_to_string("/scheme/sys/cpufreq").map_err(|e| format!("read /scheme/sys/cpufreq: {e}"))?;
    if field(&line, "cpu").and_then(|c| c.parse::<usize>().ok()) != Some(cpu) {
        return Err(format!("not running on cpu {cpu}: {line}"));
    }
    let req = field(&line, "req").and_then(|v| hex(&v)).ok_or("no req")? & 0x1ff;
    let init = field(&line, "init").and_then(|v| hex(&v)).ok_or("no init")? & 0x1ff;
    let mhz = field(&line, "mhz").and_then(|v| v.parse().ok()).ok_or("no mhz")?;
    Ok(CoreState { req, init, mhz })
}

fn write_core(cpu: usize, ndiv: u64) -> Result<(), String> {
    measure::pin(cpu)?;
    std::thread::sleep(Duration::from_millis(50));
    fs::write("/scheme/sys/cpufreq_set", format!("cpu {cpu} ndiv {ndiv}")).map_err(|e| format!("cpu {cpu} ndiv {ndiv}: {e}"))
}

fn run() -> Result<(), String> {
    let cores = cpu_count();
    let normal = if cores <= 4 { NDIV_4CORE } else { NDIV_6CORE };

    let mut waited = 0;
    while bpmp_read("thermal/zones").is_none() {
        if waited >= 120 {
            return Err("bpmp thermal service never appeared; nothing changed".into());
        }
        std::thread::sleep(Duration::from_secs(1));
        waited += 1;
    }

    // First access of the kernel node (always a read), the firmware's values and the BPMP range.
    let mut state: Vec<CoreState> = Vec::new();
    for cpu in 0..cores {
        state.push(read_core(cpu)?);
    }
    let (mut lo, mut hi) = (9u64, 149u64);
    for cl in 0..cores.div_ceil(2) {
        let Some(t) = bpmp_read(&format!("ndiv/{cl}")) else { continue };
        let get = |k: &str| field(&t, k).and_then(|v| v.parse::<u64>().ok());
        if let (Some(a), Some(b)) = (get("ndiv_min"), get("ndiv_max")) {
            lo = lo.max(a);
            hi = hi.min(b);
        }
    }
    fs::write("/scheme/sys/cpufreq_set", format!("limits {lo} {hi}")).map_err(|e| format!("limits {lo} {hi}: {e}"))?;
    log::info!(
        "cpugov: {cores} cores, normal cap ndiv {normal}, hot cap ndiv {NDIV_HOT}, bpmp range {lo}..{hi}, firmware requests {:?}, measured MHz {:?}",
        state.iter().map(|s| s.init).collect::<Vec<_>>(),
        state.iter().map(|s| s.mhz).collect::<Vec<_>>()
    );

    let mut hot = false;
    let mut cool_since: Option<Instant> = None;
    let mut last_fail: Option<Instant> = None;
    let mut last_beat = Instant::now() - HEARTBEAT;
    loop {
        let temps = read_temps();
        let max_t = temps.as_ref().and_then(|t| t.iter().map(|x| x.1).max());
        match max_t {
            None => {
                last_fail = Some(Instant::now());
                hot = true;
                cool_since = None;
            }
            Some(t) if t >= HOT_MC => {
                hot = true;
                cool_since = None;
            }
            Some(t) if hot && t < COOL_MC => {
                let since = *cool_since.get_or_insert_with(Instant::now);
                if since.elapsed() >= COOL_HOLD {
                    hot = false;
                    cool_since = None;
                }
            }
            Some(_) => {
                if hot {
                    cool_since = None; // between 70 and 80 C: stay hot
                }
            }
        }
        let cap = if hot { NDIV_HOT.max(lo) } else { normal.min(hi) };
        let may_raise = last_fail.map_or(true, |t| t.elapsed() >= FAIL_HOLD);

        let mut changed = false;
        for cpu in 0..cores {
            let want = state[cpu].init.min(cap);
            let cur = state[cpu].req;
            if cur == want || (want > cur && !may_raise) {
                continue;
            }
            write_core(cpu, want)?;
            state[cpu].req = want;
            changed = true;
            log::info!("cpugov: cpu {cpu}: ndiv {cur} -> {want} (cap {cap}, hot={hot}, max temp {max_t:?} mC)");
        }
        if changed || last_beat.elapsed() >= HEARTBEAT {
            // Verify with the feedback counters: a cluster runs at the max of its two cores' requests.
            let mut ok = true;
            for cpu in 0..cores {
                let s = read_core(cpu)?;
                let pair = cpu & !1;
                let top = state[pair].req.max(state.get(pair + 1).map_or(0, |c| c.req));
                let expect = (top * MHZ_PER_NDIV_X10 / 10) as i64;
                if s.req != state[cpu].req || (s.mhz - expect).abs() > MATCH_MHZ {
                    ok = false;
                    log::warn!("cpugov: cpu {cpu}: request {} (expected {}), measured {} MHz, expected about {expect} MHz", s.req, state[cpu].req, s.mhz);
                }
                state[cpu].mhz = s.mhz;
            }
            if !ok {
                return Err("measured frequency does not match the request; stopping".into());
            }
            last_beat = Instant::now();
            log::info!(
                "cpugov: max temp {max_t:?} mC hot={hot} cap ndiv {cap}; requests {:?}, measured MHz {:?}",
                state.iter().map(|s| s.req).collect::<Vec<_>>(),
                state.iter().map(|s| s.mhz).collect::<Vec<_>>()
            );
        }
        std::thread::sleep(PERIOD);
    }
}

// ---- measure ----

#[cfg(target_arch = "aarch64")]
mod measure {
    use super::*;

    extern "C" {
        fn pthread_self() -> usize;
        fn redox_sched_set_affinity_v0(thread: usize, cpuset: *const u8, len: usize) -> isize;
    }

    pub fn pin(cpu: usize) -> Result<(), String> {
        let mut words = [0usize; 2];
        words[cpu / 64] |= 1usize << (cpu % 64);
        let r = unsafe { redox_sched_set_affinity_v0(pthread_self(), words.as_ptr().cast(), std::mem::size_of_val(&words)) };
        if r < 0 { Err(format!("pin to cpu {cpu} failed: {r}")) } else { Ok(()) }
    }

    fn cnt() -> (u64, u64) {
        let (t, f): (u64, u64);
        unsafe {
            core::arch::asm!("mrs {}, cntvct_el0", out(reg) t);
            core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f);
        }
        (t, f)
    }

    /// A chain of 16 dependent operations per iteration; returns operations per second. A plain chain
    /// of `add #1` is useless here: Carmel's dynamic code optimizer folds it away (12 G adds/s were
    /// measured). The chains below depend on a runtime value (`mul`) or on a load, so they cannot be
    /// folded; the rate is proportional to the core clock, not equal to it (the latency is not 1).
    fn ops_per_sec(window_ms: u64, load: bool) -> f64 {
        let (_, f) = cnt();
        let cell: Box<u64> = Box::new(0);
        let addr = &*cell as *const u64 as u64;
        let mut iters: u64 = 1 << 18;
        loop {
            let w0 = Instant::now();
            let t0 = cnt().0;
            let mut x: u64 = if load { addr } else { 1 };
            let y: u64 = std::hint::black_box(3);
            let mut n = iters;
            unsafe {
                if load {
                    // *cell holds 0, x = address of cell: ldr x,[x] would lose the pointer, so the
                    // loaded zero is added back to the address: x = [x] + addr, a load-to-use chain.
                    core::arch::asm!(
                        "2:",
                        "ldr {t}, [{x}]", "add {x}, {t}, {a}", "ldr {t}, [{x}]", "add {x}, {t}, {a}",
                        "ldr {t}, [{x}]", "add {x}, {t}, {a}", "ldr {t}, [{x}]", "add {x}, {t}, {a}",
                        "ldr {t}, [{x}]", "add {x}, {t}, {a}", "ldr {t}, [{x}]", "add {x}, {t}, {a}",
                        "ldr {t}, [{x}]", "add {x}, {t}, {a}", "ldr {t}, [{x}]", "add {x}, {t}, {a}",
                        "subs {n}, {n}, #1",
                        "b.ne 2b",
                        x = inout(reg) x, n = inout(reg) n, t = out(reg) _, a = in(reg) addr,
                        options(nostack),
                    );
                } else {
                    core::arch::asm!(
                        "2:",
                        "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}",
                        "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}",
                        "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}",
                        "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}", "mul {x}, {x}, {y}",
                        "subs {n}, {n}, #1",
                        "b.ne 2b",
                        x = inout(reg) x, y = in(reg) y, n = inout(reg) n,
                        options(nostack),
                    );
                }
            }
            std::hint::black_box(x);
            let dt = cnt().0 - t0;
            let ms = dt as f64 * 1000.0 / f as f64;
            if std::env::var_os("CPUGOV_DEBUG").is_some() {
                eprintln!("  iters {iters} ticks {dt} counter-ms {ms:.1} wall-ms {:.1}", w0.elapsed().as_secs_f64() * 1000.0);
            }
            if ms >= window_ms as f64 {
                return (iters * 16) as f64 / (dt as f64 / f as f64);
            }
            iters *= 2;
        }
    }

    /// `cpugov ndiv <cpu> <n>`: pin to <cpu>, then write "cpu <cpu> ndiv <n>" to the kernel node.
    pub fn set_ndiv(cpu: usize, n: u64) -> Result<(), String> {
        pin(cpu)?;
        std::thread::sleep(Duration::from_millis(50));
        fs::write("/scheme/sys/cpufreq_set", format!("cpu {cpu} ndiv {n}")).map_err(|e| format!("write cpu {cpu} ndiv {n}: {e}"))
    }

    pub fn run() -> Result<(), String> {
        let cores = cpu_count();
        let (_, f) = cnt();
        println!("cntfrq {f} Hz, {cores} cpus");
        for cpu in 0..cores {
            pin(cpu)?;
            // The affinity takes effect when the thread is next scheduled: sleep so it moves.
            std::thread::sleep(Duration::from_millis(50));
            if let Ok(line) = fs::read_to_string("/scheme/sys/cpufreq") {
                print!("cpu {cpu} cpufreq: {line}");
            }
            let mut mul: Vec<f64> = (0..5).map(|_| ops_per_sec(100, false) / 1e6).collect();
            let mut ld: Vec<f64> = (0..5).map(|_| ops_per_sec(100, true) / 1e6).collect();
            mul.sort_by(|a, b| a.partial_cmp(b).unwrap());
            ld.sort_by(|a, b| a.partial_cmp(b).unwrap());
            println!(
                "cpu {cpu}: mul chain median {:.1} M/s (min {:.1} max {:.1}), load chain median {:.1} M/s (min {:.1} max {:.1})",
                mul[2], mul[0], mul[4], ld[2], ld[0], ld[4]
            );
        }
        Ok(())
    }
}

#[cfg(not(target_arch = "aarch64"))]
mod measure {
    pub fn pin(_cpu: usize) -> Result<(), String> {
        Err("aarch64 only".into())
    }
    pub fn run() -> Result<(), String> {
        Err("measure is aarch64 only".into())
    }
    pub fn set_ndiv(_cpu: usize, _n: u64) -> Result<(), String> {
        Err("aarch64 only".into())
    }
}

fn main() {
    common::init();
    if std::env::args().nth(1).as_deref() == Some("measure") {
        if let Err(e) = measure::run() {
            eprintln!("cpugov: {e}");
            std::process::exit(1);
        }
        return;
    }
    if std::env::args().nth(1).as_deref() == Some("ndiv") {
        let a: Vec<String> = std::env::args().collect();
        let (Some(cpu), Some(n)) = (a.get(2).and_then(|s| s.parse().ok()), a.get(3).and_then(|s| s.parse().ok())) else {
            eprintln!("usage: cpugov ndiv <cpu> <ndiv>");
            std::process::exit(2);
        };
        if let Err(e) = measure::set_ndiv(cpu, n) {
            eprintln!("cpugov: {e}");
            std::process::exit(1);
        }
        return;
    }
    daemon::Daemon::new(|d| {
        common::setup_logging("misc", "tegra", "cpugov", common::output_level(), common::file_level());
        d.ready();
        if let Err(e) = run() {
            log::error!("cpugov: {e}");
            std::process::exit(1);
        }
        std::process::exit(0);
    });
}
