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
                if !e.reported && e.stage != EXPECTED_WAIT && e.start.elapsed() > Duration::from_secs(5) {
                    e.reported = true;
                    log::warn!(
                        "request stuck {:?}: {} (stage {}); {} requests in flight",
                        e.start.elapsed(), e.what, e.stage, busy
                    );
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
