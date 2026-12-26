//! Opt-in request trace (OxAIde-OS/base#43): enabled when /etc/udsd.trace exists at start.
//! Every 2 s one line per scheme with the loop iterations and the requests per (op, socket id).
use std::collections::BTreeMap;
use std::io::Write;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

pub static ON: AtomicBool = AtomicBool::new(false);
pub static LOOPS: AtomicU64 = AtomicU64::new(0);
static OPS: Mutex<BTreeMap<(&'static str, usize, usize), u64>> = Mutex::new(BTreeMap::new());
static FILE: Mutex<Option<std::fs::File>> = Mutex::new(None);
static LAST: Mutex<Option<Instant>> = Mutex::new(None);

pub fn init() {
    // udsd starts from the initfs, before the root filesystem (/etc) exists: always on in this diagnostic branch
    {
        // opened now: udsd drops its namespace (setrens 0) right after start
        let f = std::fs::OpenOptions::new().create(true).append(true).open("/scheme/shm/udsd-trace.log").ok();
        if f.is_none() {
            eprintln!("udsd-trace: cannot open /scheme/shm/udsd-trace.log");
        }
        *FILE.lock().unwrap() = f;
        ON.store(true, Ordering::Relaxed);
    }
}

#[inline]
pub fn op(name: &'static str, id: usize, pid: usize) {
    if ON.load(Ordering::Relaxed) {
        *OPS.lock().unwrap().entry((name, id, pid)).or_insert(0) += 1;
    }
}

pub fn tick() {
    if !ON.load(Ordering::Relaxed) {
        return;
    }
    LOOPS.fetch_add(1, Ordering::Relaxed);
    let mut last = LAST.lock().unwrap();
    let now = Instant::now();
    match *last {
        None => *last = Some(now),
        Some(t) if now.duration_since(t) >= Duration::from_secs(2) => {
            *last = Some(now);
            let mut ops = OPS.lock().unwrap();
            let mut line = format!("udsd-trace loops {} ops", LOOPS.swap(0, Ordering::Relaxed));
            for ((n, id, pid), c) in ops.iter() {
                line.push_str(&format!(" {n}:{id}@{pid}={c}"));
            }
            ops.clear();
            line.push('\n');
            if let Some(f) = FILE.lock().unwrap().as_mut() {
                let _ = f.write_all(line.as_bytes());
            }
            eprint!("{line}");
        }
        _ => {}
    }
}
