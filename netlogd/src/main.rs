//! netlogd: keep the system log beyond a crash or reboot.
//!
//!     netlogd [HOST:PORT] [--file DIR] [--keep N] [--redact FILE]...
//!
//! Subscribes to logd (/scheme/log/add_sink: every daemon's log lines and
//! the kernel log, after a replay of the last 1000 lines) and
//!
//! - `HOST:PORT`: sends each line as one UDP datagram, prefixed with the
//!   host name. Lines are plain text, so any syslog-style receiver or
//!   `nc -lu PORT` can read them. UDP: a hang on either side never blocks
//!   the other; what reaches the receiver before a freeze is what matters.
//!   Until the network can carry a datagram, up to 2000 lines are queued.
//! - `--file DIR`: appends them to DIR/boot.0.log, one file per boot: at
//!   start the older files move up (boot.0 -> boot.1 ...) and those past
//!   `--keep` (default 10) are deleted. Lines are written once a second
//!   (small writes are slow on an SD card); warnings and errors at once,
//!   since those are what a freeze would otherwise lose. A file stops
//!   growing at 32 MiB.
//! - `--redact FILE`: the contents of FILE (e.g. the Wi-Fi SSID and key)
//!   are replaced with "<redacted>" in every line, in both outputs.
//!
//! The pipe from logd is non-blocking on logd's side: if this daemon
//! stalls, logd drops lines for this sink instead of blocking its other
//! outputs.

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, BufReader, Write};
use std::net::UdpSocket;
use std::os::fd::{AsRawFd, IntoRawFd};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

const UDP_BACKLOG: usize = 2000;

/// Set by SIGTERM (shutdown): from then on every line is written at once,
/// and the daemon keeps logging until it is killed for good, so the
/// shutdown itself ends up in the file.
static SHUTTING_DOWN: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

extern "C" fn on_term(_sig: libc::c_int) {
    SHUTTING_DOWN.store(true, std::sync::atomic::Ordering::SeqCst);
}
const FILE_LIMIT: u64 = 32 << 20;
const FLUSH_EVERY: Duration = Duration::from_secs(1);

fn usage() -> ! {
    eprintln!("usage: netlogd [HOST:PORT] [--file DIR] [--keep N] [--redact FILE]...");
    std::process::exit(2)
}

struct LogFile {
    file: File,
    path: PathBuf,
    buf: Vec<u8>,
    written: u64,
    last_flush: Instant,
    full: bool,
}

impl LogFile {
    /// Rotate DIR/boot.N.log and start a new boot.0.log.
    fn open(dir: &Path, keep: usize) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let name = |n: usize| dir.join(format!("boot.{n}.log"));
        let _ = fs::remove_file(name(keep.saturating_sub(1)));
        for n in (0..keep.saturating_sub(1)).rev() {
            if name(n).exists() {
                fs::rename(name(n), name(n + 1))?;
            }
        }
        let path = name(0);
        let file = OpenOptions::new().create(true).write(true).truncate(true).open(&path)?;
        Ok(LogFile { file, path, buf: Vec::with_capacity(64 << 10), written: 0, last_flush: Instant::now(), full: false })
    }

    fn push(&mut self, line: &[u8]) {
        if self.full {
            return;
        }
        self.buf.extend_from_slice(line);
        self.buf.push(b'\n');
        let urgent = SHUTTING_DOWN.load(std::sync::atomic::Ordering::Relaxed)
            || is_urgent(line);
        if urgent || self.buf.len() >= 64 << 10 {
            self.flush();
        }
    }

    fn flush(&mut self) {
        self.last_flush = Instant::now();
        if self.buf.is_empty() || self.full {
            return;
        }
        if self.written + self.buf.len() as u64 > FILE_LIMIT {
            self.buf.clear();
            self.buf.extend_from_slice(b"netlogd: log file limit reached, not writing more this boot\n");
            self.full = true;
        }
        match self.file.write_all(&self.buf) {
            Ok(()) => self.written += self.buf.len() as u64,
            Err(e) => {
                eprintln!("netlogd: {}: {e}; file logging off", self.path.display());
                self.full = true;
            }
        }
        self.buf.clear();
    }
}

fn main() {
    let mut target = None;
    let mut dir = None;
    let mut keep = 10usize;
    let mut redact: Vec<Vec<u8>> = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--redact" => {
                let path = args.next().unwrap_or_else(|| usage());
                match std::fs::read(&path) {
                    Ok(data) => {
                        let s = data.trim_ascii().to_vec();
                        if !s.is_empty() {
                            // Both the raw value and, for hex keys, its other case.
                            redact.push(s.to_ascii_lowercase());
                            redact.push(s.to_ascii_uppercase());
                            redact.push(s);
                        }
                    }
                    Err(e) => eprintln!("netlogd: {path}: {e} (not redacted)"),
                }
            }
            "--file" => dir = Some(PathBuf::from(args.next().unwrap_or_else(|| usage()))),
            "--keep" => keep = args.next().and_then(|n| n.parse().ok()).filter(|n| *n >= 1).unwrap_or_else(|| usage()),
            s if s.starts_with('-') => usage(),
            _ if target.is_none() => target = Some(a),
            _ => usage(),
        }
    }
    if target.is_none() && dir.is_none() {
        usage();
    }
    redact.sort();
    redact.dedup();
    // Longest first, so a value containing another is replaced whole.
    redact.sort_by_key(|r| std::cmp::Reverse(r.len()));

    let host = std::fs::read_to_string("/etc/hostname")
        .map(|h| h.trim().to_string())
        .unwrap_or_else(|_| "redox".into());

    let file = dir.and_then(|d| match LogFile::open(&d, keep) {
        Ok(f) => {
            eprintln!("netlogd: writing the system log to {}", f.path.display());
            Some(Arc::new(Mutex::new(f)))
        }
        Err(e) => {
            eprintln!("netlogd: {}: {e}; no log file", d.display());
            None
        }
    });
    if let Some(f) = file.clone() {
        // Write the batch once a second even when no new line arrives.
        unsafe {
            libc::signal(libc::SIGTERM, on_term as extern "C" fn(libc::c_int) as libc::sighandler_t);
        }
        std::thread::spawn(move || loop {
            std::thread::sleep(Duration::from_millis(100));
            let mut f = f.lock().unwrap();
            if f.last_flush.elapsed() >= FLUSH_EVERY || SHUTTING_DOWN.load(std::sync::atomic::Ordering::Relaxed) {
                f.flush();
            }
        });
    }

    // The network comes up after this daemon may start: connect in the
    // background; lines wait in a bounded queue meanwhile.
    let socket: Arc<OnceLock<UdpSocket>> = Arc::new(OnceLock::new());
    if let Some(target) = target.clone() {
        let socket = socket.clone();
        let host = host.clone();
        std::thread::spawn(move || loop {
            let hello = format!("{host} netlogd: sending the system log to {target}");
            match UdpSocket::bind("0.0.0.0:0")
                .and_then(|s| s.connect(&target).map(|()| s))
                .and_then(|s| s.send(hello.as_bytes()).map(|_| s))
            {
                Ok(s) => {
                    eprintln!("netlogd: sending the system log to {target}");
                    let _ = socket.set(s);
                    return;
                }
                Err(e) => {
                    eprintln!("netlogd: {target}: {e}; retrying");
                    std::thread::sleep(Duration::from_secs(5));
                }
            }
        });
    }

    let (reader, writer) = io::pipe().unwrap_or_else(|e| fail("pipe", e));
    unsafe {
        let fd = writer.as_raw_fd();
        let fl = libc::fcntl(fd, libc::F_GETFL);
        libc::fcntl(fd, libc::F_SETFL, fl | libc::O_NONBLOCK);
    }
    let sink = libredox::Fd::open(
        "/scheme/log/add_sink",
        libredox::flag::O_WRONLY | libredox::flag::O_CLOEXEC,
        0,
    )
    .unwrap_or_else(|e| fail("/scheme/log/add_sink", e.into()));
    sink.call_wo(
        &(writer.into_raw_fd() as usize).to_ne_bytes(),
        syscall::CallFlags::FD,
        &[],
    )
    .unwrap_or_else(|e| fail("sending the log pipe to logd", e.into()));

    let mut reader = BufReader::new(reader);
    let mut line = Vec::new();
    let mut text = Vec::with_capacity(1024);
    let mut backlog: VecDeque<Vec<u8>> = VecDeque::new();
    loop {
        line.clear();
        match reader.read_until(b'\n', &mut line) {
            Ok(0) => fail("logd closed the log pipe", io::ErrorKind::UnexpectedEof.into()),
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => fail("reading the log pipe", e),
        }
        text.clear();
        text.extend_from_slice(line.trim_ascii_end());
        for r in &redact {
            replace_all(&mut text, r, b"<redacted>");
        }
        if let Some(f) = &file {
            f.lock().unwrap().push(&text);
        }
        if target.is_some() {
            let mut out = Vec::with_capacity(host.len() + 1 + text.len());
            out.extend_from_slice(host.as_bytes());
            out.push(b' ');
            out.extend_from_slice(&text);
            // Datagrams stay well under any MTU worth worrying about on a LAN.
            out.truncate(1400);
            match socket.get() {
                Some(s) => {
                    while let Some(old) = backlog.pop_front() {
                        let _ = s.send(&old);
                    }
                    let _ = s.send(&out);
                }
                None => {
                    if backlog.len() == UDP_BACKLOG {
                        backlog.pop_front();
                    }
                    backlog.push_back(out);
                }
            }
        }
    }
}

/// Warnings, errors and panics are written at once. Daemons log
/// "[@target:line LEVEL]", the kernel "kernel::path:LEVEL -- msg".
fn is_urgent(line: &[u8]) -> bool {
    [&b" WARN]"[..], b" ERROR]", b":WARN --", b":ERROR --", b"panic", b"PANIC"]
        .iter()
        .any(|n| contains(line, n))
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

fn replace_all(buf: &mut Vec<u8>, from: &[u8], to: &[u8]) {
    if from.is_empty() {
        return;
    }
    let mut i = 0;
    while i + from.len() <= buf.len() {
        if &buf[i..i + from.len()] == from {
            buf.splice(i..i + from.len(), to.iter().copied());
            i += to.len();
        } else {
            i += 1;
        }
    }
}

fn fail(what: &str, e: io::Error) -> ! {
    eprintln!("netlogd: {what}: {e}");
    std::process::exit(1)
}
