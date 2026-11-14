//! netlogd: forward the system log to another machine over UDP.
//!
//!     netlogd HOST:PORT [--redact FILE]...
//!
//! Subscribes to logd (/scheme/log/add_sink: every daemon's log lines and
//! the kernel log, after a replay of the last 1000 lines) and sends each
//! line as one UDP datagram, prefixed with the host name. Lines are plain
//! text, so any syslog-style receiver or `nc -lu PORT` can read them.
//!
//! - The pipe from logd is non-blocking on logd's side: if the network
//!   stalls, logd drops lines for this sink instead of blocking its other
//!   outputs.
//! - UDP: a hang on either side never blocks the other; what reaches the
//!   receiver before a freeze is what matters.
//! - `--redact FILE`: the contents of FILE (e.g. the Wi-Fi SSID and key)
//!   are replaced with "<redacted>" in every line before it leaves.

use std::io::{self, BufRead, BufReader};
use std::net::UdpSocket;
use std::os::fd::{AsRawFd, IntoRawFd};
use std::time::Duration;

fn usage() -> ! {
    eprintln!("usage: netlogd HOST:PORT [--redact FILE]...");
    std::process::exit(2)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let target = args.next().unwrap_or_else(|| usage());
    let mut redact: Vec<Vec<u8>> = Vec::new();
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
            _ => usage(),
        }
    }
    redact.sort();
    redact.dedup();
    // Longest first, so a value containing another is replaced whole.
    redact.sort_by_key(|r| std::cmp::Reverse(r.len()));

    let host = std::fs::read_to_string("/etc/hostname")
        .map(|h| h.trim().to_string())
        .unwrap_or_else(|_| "redox".into());

    // Wait until the network can carry a datagram, then subscribe: logd
    // replays its last 1000 lines to a new sink, so the boot log arrives.
    let socket = loop {
        let hello = format!("{host} netlogd: sending the system log to {target}");
        match UdpSocket::bind("0.0.0.0:0")
            .and_then(|s| s.connect(&target).map(|()| s))
            .and_then(|s| s.send(hello.as_bytes()).map(|_| s))
        {
            Ok(s) => break s,
            Err(e) => {
                eprintln!("netlogd: {target}: {e}; retrying");
                std::thread::sleep(Duration::from_secs(5));
            }
        }
    };
    eprintln!("netlogd: sending the system log to {target}");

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
    let mut out = Vec::with_capacity(1024);
    loop {
        line.clear();
        match reader.read_until(b'\n', &mut line) {
            Ok(0) => fail("logd closed the log pipe", io::ErrorKind::UnexpectedEof.into()),
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => fail("reading the log pipe", e),
        }
        out.clear();
        out.extend_from_slice(host.as_bytes());
        out.push(b' ');
        out.extend_from_slice(line.trim_ascii_end());
        for r in &redact {
            replace_all(&mut out, r, b"<redacted>");
        }
        // Datagrams stay well under any MTU worth worrying about on a LAN.
        out.truncate(1400);
        let _ = socket.send(&out);
    }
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
