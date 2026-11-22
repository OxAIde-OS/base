//! Diagnostics: track in-flight scheme requests and log any that take more
//! than a few seconds, with the operation, handle/path and the last stage
//! reached. On the Surface Pro 3 new opens into xhcid hung while existing
//! handles kept working, and each stuck request held one of the worker
//! threads forever; this shows which call and where.

use std::collections::HashMap;
use std::sync::{Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

/// Stage for requests that legitimately wait (device data reads).
pub const EXPECTED_WAIT: &str = "waiting for device data";

type DumpFn = Box<dyn Fn(u8) -> String + Send + Sync>;
static DUMP: OnceLock<DumpFn> = OnceLock::new();

/// Install a function that describes a slot's hardware state (for stuck reports).
pub fn set_dump(f: DumpFn) {
    let _ = DUMP.set(f);
}

/// Record which slot / TD the request on this thread is waiting for.
pub fn set_ctl_info(slot: u8, first: u64, last: u64) {
    if let Some(e) = table().lock().unwrap().get_mut(&thread_key()) {
        e.ctl = Some((slot, first, last));
    }
}

struct Entry {
    ctl: Option<(u8, u64, u64)>,
    what: String,
    stage: &'static str,
    start: Instant,
    reported: bool,
}

fn table() -> &'static Mutex<HashMap<u64, Entry>> {
    static T: OnceLock<Mutex<HashMap<u64, Entry>>> = OnceLock::new();
    T.get_or_init(|| Mutex::new(HashMap::new()))
}

fn thread_key() -> u64 {
    // ThreadId has no stable integer accessor; hash its Debug form.
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    thread::current().id().hash(&mut h);
    h.finish()
}

/// Set the stage of the request running on this thread (no-op if none).
pub fn set_stage(stage: &'static str) {
    if let Some(e) = table().lock().unwrap().get_mut(&thread_key()) {
        // Device-data reads may legitimately wait forever; keep that marker.
        if e.stage != EXPECTED_WAIT {
            e.stage = stage;
        }
    }
}

static DUMP_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static DUMP_REASONS: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// Ask the IRQ reactor to dump controller and waiter state (it owns the
/// waiter list). Called by the watchdog when a request is stuck.
pub fn request_dump(reason: String) {
    DUMP_REASONS.lock().unwrap().push(reason);
    DUMP_SEQ.fetch_add(1, std::sync::atomic::Ordering::Release);
}

/// Reactor side: returns the pending reasons if a dump was requested since
/// `last_seen` (one atomic load when idle).
pub fn take_dump_requests(last_seen: &mut u64) -> Option<Vec<String>> {
    let seq = DUMP_SEQ.load(std::sync::atomic::Ordering::Acquire);
    if seq == *last_seen {
        return None;
    }
    *last_seen = seq;
    Some(std::mem::take(&mut *DUMP_REASONS.lock().unwrap()))
}

/// Registers the current request; removed when dropped.
pub struct Track(u64);

impl Track {
    pub fn start(what: String) -> Self {
        let key = thread_key();
        table().lock().unwrap().insert(
            key,
            Entry { ctl: None, what, stage: "start", start: Instant::now(), reported: false },
        );
        Track(key)
    }
    /// Append what the request is about (e.g. "attach port 1.1").
    pub fn label(&self, label: String) {
        if let Some(e) = table().lock().unwrap().get_mut(&self.0) {
            e.what.push_str(" [");
            e.what.push_str(&label);
            e.what.push(']');
        }
    }
    pub fn stage(&self, stage: &'static str) {
        if let Some(e) = table().lock().unwrap().get_mut(&self.0) {
            e.stage = stage;
        }
    }
}

impl Drop for Track {
    fn drop(&mut self) {
        let e = table().lock().unwrap().remove(&self.0);
        if let Some(e) = e {
            if e.reported {
                log::warn!(
                    "slow request finished after {:?}: {} (stage {})",
                    e.start.elapsed(), e.what, e.stage
                );
            }
        }
    }
}

/// Start the monitor thread (call once).
pub fn start_monitor() {
    thread::Builder::new()
        .name("xhcid-reqwatch".into())
        .spawn(|| loop {
            thread::sleep(Duration::from_secs(2));
            let mut t = table().lock().unwrap();
            let busy = t.len();
            for e in t.values_mut() {
                if !e.reported && e.stage != EXPECTED_WAIT && e.start.elapsed() > Duration::from_secs(3) {
                    e.reported = true;
                    log::warn!(
                        "request stuck {:?}: {} (stage {}); {} requests in flight",
                        e.start.elapsed(), e.what, e.stage, busy
                    );
                    crate::req_track::request_dump(format!(
                        "{} (stage {}, waited {:?})",
                        e.what, e.stage, e.start.elapsed()
                    ));
                    if let (Some((slot, first, last)), Some(dump)) = (e.ctl, DUMP.get()) {
                        log::warn!(
                            "  waiting for TD {:#x}..{:#x} on slot {}: {}",
                            first, last, slot, dump(slot)
                        );
                    }
                }
            }
        })
        .expect("xhcid: failed to start request watchdog");
}
