//! Adapter I/O off the event loop.
//!
//! A scheme call on a driver that is stopped or wedged does not return until the driver answers (the kernel can
//! not cancel it, the driver has to acknowledge the cancellation), whatever `O_NONBLOCK` says. When the event loop
//! made those calls, one dead USB NIC froze every interface. So each adapter has two worker threads and the event
//! loop never calls its driver:
//!
//! - the reader sits in a blocking read on the adapter (the driver parks the request until frames arrive) and
//!   hands every finished batch to the event loop;
//! - the writer sends what the event loop queued, and reads the link state when asked.
//!
//! The event loop takes finished batches and wakes up for them through one pipe shared by all adapters. There is no
//! event subscription on the adapter's file (subscribing and unsubscribing also make the kernel call the driver).
//!
//! Frames travel in the driver's batch framing, `[u16 le len][frame]...`, in both directions. For a driver without
//! a batch path the threads convert, one frame per scheme call.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{ErrorKind, Read, Write};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

pub const BATCH_BUF: usize = 64 * 1024;
/// A frame plus its length prefix at most.
pub const MAX_FRAME: usize = 2 + 2048;
/// Read buffers per adapter (one is being filled by the reader, the others are queued or being processed).
const RX_BUFS: usize = 3;
/// More queued for transmit than this and new frames are dropped (the adapter is not taking them).
const TX_QUEUE_MAX: usize = 256 * 1024;
/// A single write or link read that takes longer than this means the driver is stuck.
pub const STUCK_AFTER: Duration = Duration::from_secs(3);
/// Consecutive I/O errors after which the adapter counts as gone.
pub const MAX_ERRORS: u32 = 8;
/// Pause after a failed read (it would fail again at once) and after a read that returned nothing.
const RX_ERROR_PAUSE: Duration = Duration::from_millis(100);
const RX_EMPTY_PAUSE: Duration = Duration::from_millis(2);

struct State {
    /// Idle read buffers for the reader.
    bufs: Vec<Vec<u8>>,
    /// Finished reads: the buffer and how many bytes of it are valid.
    done: VecDeque<(Vec<u8>, usize)>,
    /// Batches (whole frames) waiting for the writer, their total size, and emptied buffers to reuse.
    tx_q: VecDeque<Vec<u8>>,
    tx_bytes: usize,
    tx_free: Vec<Vec<u8>>,
    want_link: bool,
    /// Last link state read: None = never read; Some(None) = the file said nothing usable.
    link: Option<Option<bool>>,
    /// Start of the write or link read the writer is in right now.
    busy_since: Option<Instant>,
    errors: u32,
    first_error: Option<String>,
    closed: bool,
    /// The writer is waiting on `tx_cv` (and has to be woken); otherwise it is running.
    tx_sleeping: bool,
}

struct Shared {
    st: Mutex<State>,
    /// The reader waits here for a buffer.
    rx_cv: Condvar,
    /// The writer waits here for work.
    tx_cv: Condvar,
    wake: Arc<File>,
}

/// The event loop's handle to an adapter's worker threads. Dropping it stops them (the reader after its current
/// read: it is parked in the driver until a frame arrives or the driver goes away).
pub struct AdapterIo {
    sh: Arc<Shared>,
}

impl AdapterIo {
    /// `wake` is the write end of the (non-blocking) pipe the event loop listens on. `file` is open without
    /// O_NONBLOCK: reads wait for frames.
    pub fn spawn(name: &str, file: File, link: Option<File>, batch: bool, wake: Arc<File>) -> Self {
        let sh = Arc::new(Shared {
            st: Mutex::new(State {
                bufs: (0..RX_BUFS).map(|_| vec![0u8; BATCH_BUF]).collect(),
                done: VecDeque::new(),
                tx_q: VecDeque::new(),
                tx_bytes: 0,
                tx_free: Vec::new(),
                want_link: link.is_some(),
                link: None,
                busy_since: None,
                errors: 0,
                first_error: None,
                closed: false,
                tx_sleeping: false,
            }),
            rx_cv: Condvar::new(),
            tx_cv: Condvar::new(),
            wake,
        });
        let file = Arc::new(file);
        let (r, w) = (Arc::clone(&sh), Arc::clone(&file));
        let rx = std::thread::Builder::new()
            .name(format!("rx-{name}"))
            .spawn(move || reader(r, w, batch));
        let (r, w) = (Arc::clone(&sh), file);
        let tx = std::thread::Builder::new()
            .name(format!("tx-{name}"))
            .spawn(move || writer(r, w, link, batch));
        if let Err(e) = rx.and(tx) {
            // No thread: the adapter reports itself failed and is removed at the next scan.
            sh.st.lock().unwrap().errors = MAX_ERRORS;
            warn!("{name}: cannot start I/O threads: {e}");
        }
        Self { sh }
    }

    /// A finished read is waiting.
    pub fn read_ready(&self) -> bool {
        !self.sh.st.lock().unwrap().done.is_empty()
    }

    /// The oldest finished read: the buffer and the number of valid bytes in it.
    pub fn take_read(&self) -> Option<(Vec<u8>, usize)> {
        self.sh.st.lock().unwrap().done.pop_front()
    }

    /// Hand a used buffer back to the reader.
    pub fn give_buf(&self, buf: Vec<u8>) {
        if buf.len() < BATCH_BUF {
            return;
        }
        let mut st = self.sh.st.lock().unwrap();
        st.bufs.push(buf);
        self.sh.rx_cv.notify_one();
    }

    /// Queue `batch` (whole frames, batch framing) for transmit and leave an empty buffer in its place: no copy.
    /// Never blocks; drops the frames when the adapter is not taking them.
    pub fn queue_tx(&self, batch: &mut Vec<u8>) {
        let mut st = self.sh.st.lock().unwrap();
        if st.tx_bytes + batch.len() > TX_QUEUE_MAX {
            if st.first_error.is_none() {
                st.first_error = Some("transmit queue full, dropping frames".to_string());
            }
            batch.clear();
            return;
        }
        let fresh = st.tx_free.pop().unwrap_or_else(|| Vec::with_capacity(BATCH_BUF));
        let full = std::mem::replace(batch, fresh);
        st.tx_bytes += full.len();
        st.tx_q.push_back(full);
        if st.tx_sleeping {
            self.sh.tx_cv.notify_one();
        }
    }

    pub fn request_link(&self) {
        let mut st = self.sh.st.lock().unwrap();
        st.want_link = true;
        if st.tx_sleeping {
            self.sh.tx_cv.notify_one();
        }
    }

    pub fn link(&self) -> Option<Option<bool>> {
        self.sh.st.lock().unwrap().link
    }

    /// Too many consecutive errors, or stuck in one write. Returns why.
    pub fn failure(&self) -> Option<String> {
        let st = self.sh.st.lock().unwrap();
        if let Some(t) = st.busy_since {
            if t.elapsed() >= STUCK_AFTER {
                return Some(format!("driver not answering for {} s", t.elapsed().as_secs()));
            }
        }
        if st.errors >= MAX_ERRORS {
            return Some("I/O keeps failing".to_string());
        }
        None
    }

    /// The first error since the last call (for one log line per outage).
    pub fn take_error(&self) -> Option<String> {
        self.sh.st.lock().unwrap().first_error.take()
    }
}

impl Drop for AdapterIo {
    fn drop(&mut self) {
        let mut st = self.sh.st.lock().unwrap();
        st.closed = true;
        self.sh.rx_cv.notify_one();
        self.sh.tx_cv.notify_one();
    }
}

fn wake(sh: &Shared) {
    // The pipe is non-blocking: full means the event loop is already awake.
    let _ = (&*sh.wake).write(&[1]);
}

fn note_ok(sh: &Shared) {
    sh.st.lock().unwrap().errors = 0;
}

/// ENODEV, ESRCH, EBADF: the driver is gone (a read parked in a driver that dies is never answered, so the
/// other calls are what shows it).
fn driver_gone(e: &std::io::Error) -> bool {
    matches!(e.raw_os_error(), Some(c) if c == syscall::ENODEV as i32 || c == syscall::ESRCH as i32 || c == syscall::EBADF as i32)
}

fn note_err(sh: &Shared, what: &str, e: &std::io::Error) {
    let mut st = sh.st.lock().unwrap();
    st.errors = if driver_gone(e) { MAX_ERRORS } else { st.errors + 1 };
    if st.first_error.is_none() && st.errors == 1 {
        st.first_error = Some(format!("{what} failed: {e}"));
    }
}

/// One blocking read: how many bytes of `buf` are valid (batch framing). 0 is end of file: the driver closed or
/// went away (a driver never answers a blocking read with nothing).
fn read_once(file: &File, buf: &mut [u8], batch: bool) -> std::io::Result<usize> {
    let mut f = file;
    let r = if batch {
        f.read(buf)
    } else {
        // One frame per call: wrap it in a length prefix.
        f.read(&mut buf[2..MAX_FRAME]).map(|n| {
            if n > 0 {
                buf[..2].copy_from_slice(&(n as u16).to_le_bytes());
                2 + n
            } else {
                0
            }
        })
    };
    r
}

fn reader(sh: Arc<Shared>, file: Arc<File>, batch: bool) {
    loop {
        let mut buf = {
            let mut st = sh.st.lock().unwrap();
            loop {
                if st.closed {
                    return;
                }
                if let Some(b) = st.bufs.pop() {
                    break b;
                }
                st = sh.rx_cv.wait(st).unwrap();
            }
        };
        let r = read_once(&file, &mut buf, batch);
        let mut st = sh.st.lock().unwrap();
        if st.closed {
            // Dropped while reading: the frames go nowhere and the file closes with this thread.
            return;
        }
        let pause = match r {
            Ok(n) if n > 0 => {
                st.errors = 0;
                st.done.push_back((buf, n));
                drop(st);
                wake(&sh);
                None
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                // A driver that answers "would block" to a blocking read: poll it.
                st.bufs.push(buf);
                Some(RX_EMPTY_PAUSE)
            }
            Ok(_) => {
                st.bufs.push(buf);
                drop(st);
                note_err(&sh, "read", &std::io::Error::from(ErrorKind::UnexpectedEof));
                Some(RX_ERROR_PAUSE)
            }
            Err(e) => {
                st.bufs.push(buf);
                drop(st);
                note_err(&sh, "read", &e);
                Some(RX_ERROR_PAUSE)
            }
        };
        if let Some(p) = pause {
            std::thread::sleep(p);
        }
    }
}

fn read_link(file: &File) -> std::io::Result<Option<bool>> {
    use std::os::unix::fs::FileExt;
    let mut b = [0u8; 16];
    let n = file.read_at(&mut b, 0)?;
    Ok(match b[..n].trim_ascii() {
        b"up" => Some(true),
        b"down" => Some(false),
        _ => None,
    })
}

fn write_chunk(sh: &Shared, file: &File, chunk: &[u8], batch: bool) {
    let mut f = file;
    let mut send = |bytes: &[u8]| {
        sh.st.lock().unwrap().busy_since = Some(Instant::now());
        let r = f.write_all(bytes);
        sh.st.lock().unwrap().busy_since = None;
        match r {
            Ok(()) => note_ok(sh),
            Err(e) if e.kind() == ErrorKind::WouldBlock => {}
            Err(e) => note_err(sh, "write", &e),
        }
    };
    if batch {
        send(chunk);
        return;
    }
    let mut pos = 0;
    while pos + 2 <= chunk.len() {
        let len = u16::from_le_bytes([chunk[pos], chunk[pos + 1]]) as usize;
        let Some(frame) = chunk.get(pos + 2..pos + 2 + len) else {
            break;
        };
        send(frame);
        pos += 2 + len;
    }
}

fn writer(sh: Arc<Shared>, file: Arc<File>, link: Option<File>, batch: bool) {
    loop {
        let (chunk, want_link) = {
            let mut st = sh.st.lock().unwrap();
            loop {
                if st.closed {
                    return;
                }
                if !st.tx_q.is_empty() || (st.want_link && link.is_some()) {
                    break;
                }
                st.tx_sleeping = true;
                st = sh.tx_cv.wait(st).unwrap();
                st.tx_sleeping = false;
            }
            let c = st.tx_q.pop_front();
            if let Some(c) = &c {
                st.tx_bytes -= c.len();
            }
            let l = std::mem::take(&mut st.want_link);
            (c, l)
        };
        if let Some(mut chunk) = chunk {
            if !chunk.is_empty() {
                write_chunk(&sh, &file, &chunk, batch);
            }
            chunk.clear();
            let mut st = sh.st.lock().unwrap();
            if st.tx_free.len() < 8 {
                st.tx_free.push(chunk);
            }
        }
        if want_link {
            if let Some(f) = link.as_ref() {
                sh.st.lock().unwrap().busy_since = Some(Instant::now());
                let up = read_link(f);
                let mut st = sh.st.lock().unwrap();
                st.busy_since = None;
                match up {
                    Ok(up) => st.link = Some(up),
                    Err(e) => {
                        drop(st);
                        note_err(&sh, "link read", &e);
                        continue;
                    }
                }
                drop(st);
                wake(&sh);
            }
        }
    }
}
