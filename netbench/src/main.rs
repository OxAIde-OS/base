//! netbench: a dependency-free TCP throughput tool for Redox (and any host).
//!
//! No crypto, no HTTP stack, no disk: just std::net sockets, so what it measures is the network stack
//! and the driver path. Every run prints one parseable line:
//!   RESULT test=<name> bytes=<n> secs=<t> MiB/s=<r> Mbit/s=<r> [ttfb_ms=<t>]
//!
//! Usage:
//!   netbench serve [PORT] BYTES        accept connections, send BYTES to each (peer measures "down")
//!   netbench sink  [PORT] [BYTES]      accept connections, read until EOF (or BYTES), report (peer "up")
//!   netbench fetch HOST:PORT BYTES     connect and read BYTES (or until EOF): download rate
//!   netbench push  HOST:PORT BYTES     connect and write BYTES, then wait for the peer to close: upload rate
//!   netbench http  HOST:PORT /path     HTTP/1.0 GET, body rate
//!   netbench loop  BYTES               loopback ceiling: 127.0.0.1 down and up, no driver involved
//!   netbench acceptloop [PORT] [N] [MODE]  sshd-like server: poll, accept, fork, child closes listener, parent loops.
//!                                      MODE (words, combinable): nofork (serve inline), nopoll (blocking accept only)
//! Options (before the command): -b KiB   transfer chunk size (default 64)   -v   progress every second
//! Default port 5001. Sizes accept K/M/G suffixes (binary), e.g. 32M.

// Status output must never abort the tool: a closed stdout/stderr (e.g. the ssh session that started it was
// killed) makes the std macros panic on EPIPE. Shadow them with versions that ignore write errors.
macro_rules! println {
    ($($a:tt)*) => {{
        use std::io::Write as _;
        let _ = writeln!(std::io::stdout(), $($a)*);
    }};
}
macro_rules! eprintln {
    ($($a:tt)*) => {{
        use std::io::Write as _;
        let _ = writeln!(std::io::stderr(), $($a)*);
    }};
}

use std::io::{Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::time::{Duration, Instant};

// App-side syscall accounting for the #23 split measurement: calls and cycles spent inside read()/write() on the data
// socket (aarch64 virtual counter, no syscall). Printed as an `APP` line by report().
static SYS_CALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SYS_CYC: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SYS_SHORT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
#[inline(always)]
fn cyc() -> u64 {
    #[cfg(target_arch = "aarch64")]
    {
        let t: u64;
        unsafe { std::arch::asm!("mrs {}, cntvct_el0", out(reg) t, options(nomem, nostack)) };
        t
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        0
    }
}
fn cfreq() -> u64 {
    #[cfg(target_arch = "aarch64")]
    {
        let f: u64;
        unsafe { std::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack)) };
        f.max(1)
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        1
    }
}
fn sys_account(t0: u64, asked: usize, got: usize) {
    use std::sync::atomic::Ordering::Relaxed;
    SYS_CALLS.fetch_add(1, Relaxed);
    SYS_CYC.fetch_add(cyc().wrapping_sub(t0), Relaxed);
    if got < asked {
        SYS_SHORT.fetch_add(1, Relaxed);
    }
}

struct Opts {
    chunk: usize,
    verbose: bool,
}

fn parse_size(s: &str) -> Option<u64> {
    let s = s.trim();
    let (num, mul) = match s.chars().last()? {
        'k' | 'K' => (&s[..s.len() - 1], 1u64 << 10),
        'm' | 'M' => (&s[..s.len() - 1], 1u64 << 20),
        'g' | 'G' => (&s[..s.len() - 1], 1u64 << 30),
        _ => (s, 1),
    };
    num.parse::<u64>().ok().map(|n| n * mul)
}

fn report(test: &str, bytes: u64, dur: Duration, ttfb: Option<Duration>) {
    let secs = dur.as_secs_f64().max(1e-9);
    {
        use std::sync::atomic::Ordering::Relaxed;
        let c = SYS_CALLS.swap(0, Relaxed);
        let y = SYS_CYC.swap(0, Relaxed);
        let sh = SYS_SHORT.swap(0, Relaxed);
        if c > 0 {
            let us = y as f64 * 1e6 / cfreq() as f64;
            println!(
                "APP test={test} calls={c} short={sh} bytes_per_call={} sys_ms={:.1} us_per_call={:.1} sys_pct_wall={:.1}",
                bytes / c, us / 1000.0, us / c as f64, us / 1e6 / secs * 100.0
            );
        }
    }
    let mib = bytes as f64 / (1024.0 * 1024.0) / secs;
    let mbit = bytes as f64 * 8.0 / 1e6 / secs;
    match ttfb {
        Some(t) => println!(
            "RESULT test={test} bytes={bytes} secs={secs:.3} MiB/s={mib:.3} Mbit/s={mbit:.2} ttfb_ms={:.1}",
            t.as_secs_f64() * 1000.0
        ),
        None => println!("RESULT test={test} bytes={bytes} secs={secs:.3} MiB/s={mib:.3} Mbit/s={mbit:.2}"),
    }
}

/// Read until `want` bytes (None = until EOF). Returns (bytes, time of first byte).
fn read_all(s: &mut TcpStream, want: Option<u64>, o: &Opts, start: Instant) -> std::io::Result<(u64, Option<Duration>)> {
    let mut buf = vec![0u8; o.chunk];
    let mut total = 0u64;
    let mut first = None;
    let mut last_report = Instant::now();
    let mut last_bytes = 0u64;
    loop {
        if let Some(w) = want {
            if total >= w {
                break;
            }
        }
        let max = match want {
            Some(w) => ((w - total) as usize).min(buf.len()),
            None => buf.len(),
        };
        let t0 = cyc();
        let n = s.read(&mut buf[..max])?;
        sys_account(t0, max, n);
        if n == 0 {
            break;
        }
        if first.is_none() {
            first = Some(start.elapsed());
        }
        total += n as u64;
        if o.verbose && last_report.elapsed() >= Duration::from_secs(1) {
            let dt = last_report.elapsed().as_secs_f64();
            eprintln!("  .. {} bytes so far, {:.3} MiB/s", total, (total - last_bytes) as f64 / 1048576.0 / dt);
            last_report = Instant::now();
            last_bytes = total;
        }
    }
    Ok((total, first))
}

fn write_all_n(s: &mut TcpStream, bytes: u64, o: &Opts) -> std::io::Result<u64> {
    let pattern: Vec<u8> = (0..o.chunk).map(|i| (i % 251) as u8).collect();
    let mut left = bytes;
    let mut last_report = Instant::now();
    let mut last_bytes = 0u64;
    let mut sent = 0u64;
    while left > 0 {
        let n = (left as usize).min(pattern.len());
        let mut off = 0;
        while off < n {
            let t0 = cyc();
            let w = s.write(&pattern[off..n])?;
            sys_account(t0, n - off, w);
            if w == 0 {
                return Err(std::io::ErrorKind::WriteZero.into());
            }
            off += w;
        }
        left -= n as u64;
        sent += n as u64;
        if o.verbose && last_report.elapsed() >= Duration::from_secs(1) {
            let dt = last_report.elapsed().as_secs_f64();
            eprintln!("  .. {} bytes queued, {:.3} MiB/s", sent, (sent - last_bytes) as f64 / 1048576.0 / dt);
            last_report = Instant::now();
            last_bytes = sent;
        }
    }
    s.flush()?;
    Ok(sent)
}

fn do_fetch(addr: &str, bytes: Option<u64>, test: &str, o: &Opts) -> std::io::Result<()> {
    let start = Instant::now();
    let mut s = TcpStream::connect(addr)?;
    let _ = s.set_nodelay(true);
    let connected = start.elapsed();
    let (n, ttfb) = read_all(&mut s, bytes, o, start)?;
    let dur = start.elapsed();
    eprintln!("connect took {:.1} ms", connected.as_secs_f64() * 1000.0);
    report(test, n, dur, ttfb);
    Ok(())
}

fn do_push(addr: &str, bytes: u64, test: &str, o: &Opts) -> std::io::Result<()> {
    let start = Instant::now();
    let mut s = TcpStream::connect(addr)?;
    let _ = s.set_nodelay(true);
    let sent = write_all_n(&mut s, bytes, o)?;
    let written = start.elapsed();
    // Tell the peer we are done and wait until it closes: then the data has really been delivered.
    let _ = s.shutdown(Shutdown::Write);
    let mut sink = [0u8; 64];
    let _ = s.set_read_timeout(Some(Duration::from_secs(30)));
    while let Ok(n) = s.read(&mut sink) {
        if n == 0 {
            break;
        }
    }
    let dur = start.elapsed();
    eprintln!("all data handed to the stack after {:.3} s, peer closed after {:.3} s", written.as_secs_f64(), dur.as_secs_f64());
    report(test, sent, dur, None);
    Ok(())
}

fn do_serve(port: u16, bytes: u64, o: &Opts) -> std::io::Result<()> {
    let l = TcpListener::bind(("0.0.0.0", port))?;
    eprintln!("serving {bytes} bytes per connection on port {port}");
    loop {
        let (mut s, peer) = l.accept()?;
        let _ = s.set_nodelay(true);
        let start = Instant::now();
        match write_all_n(&mut s, bytes, o) {
            Ok(n) => {
                let _ = s.shutdown(Shutdown::Write);
                // wait for the peer to close so the time covers delivery
                let mut b = [0u8; 16];
                let _ = s.set_read_timeout(Some(Duration::from_secs(30)));
                while let Ok(k) = s.read(&mut b) {
                    if k == 0 {
                        break;
                    }
                }
                eprintln!("sent to {peer}");
                report("serve", n, start.elapsed(), None);
            }
            Err(e) => eprintln!("connection from {peer} failed: {e}"),
        }
    }
}

fn do_sink(port: u16, want: Option<u64>, o: &Opts) -> std::io::Result<()> {
    let l = TcpListener::bind(("0.0.0.0", port))?;
    eprintln!("sinking on port {port}");
    loop {
        let (mut s, peer) = l.accept()?;
        let _ = s.set_nodelay(true);
        let start = Instant::now();
        match read_all(&mut s, want, o, start) {
            Ok((n, ttfb)) => {
                eprintln!("received from {peer}");
                report("sink", n, start.elapsed(), ttfb);
                let _ = s.shutdown(Shutdown::Both);
            }
            Err(e) => eprintln!("connection from {peer} failed: {e}"),
        }
    }
}

fn do_http(addr: &str, path: &str, o: &Opts) -> std::io::Result<()> {
    let start = Instant::now();
    let mut s = TcpStream::connect(addr)?;
    let _ = s.set_nodelay(true);
    let host = addr.split(':').next().unwrap_or(addr);
    s.write_all(format!("GET {path} HTTP/1.0\r\nHost: {host}\r\nConnection: close\r\n\r\n").as_bytes())?;
    // read headers byte-wise until the blank line, then count the body
    let mut hdr = Vec::new();
    let mut b = [0u8; 1];
    while !hdr.ends_with(b"\r\n\r\n") {
        if s.read(&mut b)? == 0 {
            break;
        }
        hdr.push(b[0]);
        if hdr.len() > 16384 {
            break;
        }
    }
    let first_line = String::from_utf8_lossy(&hdr).lines().next().unwrap_or("").to_string();
    eprintln!("response: {first_line}");
    let body_start = Instant::now();
    let (n, ttfb) = read_all(&mut s, None, o, body_start)?;
    report("http", n, body_start.elapsed(), ttfb);
    eprintln!("(total incl. connect+headers: {:.3} s)", start.elapsed().as_secs_f64());
    Ok(())
}

fn stage(t0: Instant, what: &str) {
    eprintln!("[{:8.3}] {what}", t0.elapsed().as_secs_f64());
}

fn do_loop(bytes: u64, o: &Opts) -> std::io::Result<()> {
    let t0 = Instant::now();
    // down: a server thread sends, this thread reads
    let l = TcpListener::bind(("127.0.0.1", 0))?;
    stage(t0, "listener bound");
    let addr = l.local_addr()?;
    stage(t0, &format!("local_addr = {addr}"));
    let chunk = o.chunk;
    let h = std::thread::spawn(move || {
        let oo = Opts { chunk, verbose: false };
        for i in 0..2 {
            let t0 = Instant::now();
            eprintln!("  server: waiting in accept #{}", i + 1);
            let (mut s, _) = l.accept().expect("accept");
            stage(t0, "server: accepted");
            let _ = s.set_nodelay(true);
            // first connection: send `bytes`; second: read until EOF
            let _ = (&mut s, &oo);
            yield_work(&mut s, bytes, &oo);
        }
    });
    let a = addr.to_string();
    stage(t0, "client: starting fetch (down)");
    do_fetch(&a, Some(bytes), "loop-down", o)?;
    stage(t0, "client: fetch done, starting push (up)");
    do_push(&a, bytes, "loop-up", o)?;
    stage(t0, "client: push done, joining server thread");
    let _ = h.join();
    stage(t0, "done");
    Ok(())
}

/// Server side of `loop`: connection 1 sends, connection 2 sinks (decided by who closes first is
/// awkward, so the helper keeps a static counter).
fn yield_work(s: &mut TcpStream, bytes: u64, o: &Opts) {
    use std::sync::atomic::{AtomicU32, Ordering};
    static N: AtomicU32 = AtomicU32::new(0);
    if N.fetch_add(1, Ordering::SeqCst) == 0 {
        let _ = write_all_n(s, bytes, o);
        let _ = s.shutdown(Shutdown::Write);
    } else {
        let start = Instant::now();
        let _ = read_all(s, None, o, start);
        let _ = s.shutdown(Shutdown::Both);
    }
}

/// Single-threaded loopback stage test: every step is timed and printed.
fn do_lo1() -> std::io::Result<()> {
    let t0 = Instant::now();
    let l = TcpListener::bind(("127.0.0.1", 0))?;
    stage(t0, "bind 127.0.0.1:0 ok");
    let addr = l.local_addr()?;
    stage(t0, &format!("local_addr {addr}"));
    let mut c = TcpStream::connect(addr)?;
    stage(t0, "connect() returned");
    let (mut sv, peer) = l.accept()?;
    stage(t0, &format!("accept() returned (peer {peer})"));
    c.write_all(b"ping")?;
    stage(t0, "client wrote 4 bytes");
    let mut b = [0u8; 16];
    let n = sv.read(&mut b)?;
    stage(t0, &format!("server read {n} bytes"));
    sv.write_all(b"pong!")?;
    stage(t0, "server wrote 5 bytes");
    let n = c.read(&mut b)?;
    stage(t0, &format!("client read {n} bytes"));
    // a bulk transfer in one thread: alternate small chunks both ways
    let chunk = vec![1u8; 4096];
    let mut total = 0usize;
    let start = Instant::now();
    sv.set_nonblocking(true)?;
    c.set_nonblocking(true)?;
    let mut rbuf = vec![0u8; 65536];
    while total < 1 << 20 {
        let mut moved = false;
        match c.write(&chunk) {
            Ok(n) => moved |= n > 0,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(e) => return Err(e),
        }
        match sv.read(&mut rbuf) {
            Ok(n) => {
                total += n;
                moved |= n > 0;
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(e) => return Err(e),
        }
        if !moved {
            std::thread::sleep(Duration::from_millis(1));
        }
        if start.elapsed() > Duration::from_secs(30) {
            stage(t0, &format!("bulk: gave up after 30 s with {total} bytes"));
            break;
        }
    }
    stage(t0, &format!("bulk: {total} bytes in {:.3} s", start.elapsed().as_secs_f64()));
    Ok(())
}

/// Latency of non-blocking reads on scheme files: tells scheme-call cost apart from scheduling delay.
#[cfg(target_os = "redox")]
fn do_rtt(args: &[String]) -> std::io::Result<()> {
    use libredox::flag::{O_NONBLOCK, O_RDWR};
    let mut n = 500usize;
    let mut hogs = 0usize;
    let mut paths: Vec<String> = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "-n" => n = it.next().and_then(|v| v.parse().ok()).unwrap_or(500),
            "-H" => hogs = it.next().and_then(|v| v.parse().ok()).unwrap_or(1),
            p => paths.push(p.to_string()),
        }
    }
    if paths.is_empty() {
        paths.push("/scheme/zero".to_string());
        if let Ok(rd) = std::fs::read_dir("/scheme") {
            let mut v: Vec<String> = rd
                .filter_map(|e| e.ok()?.file_name().into_string().ok())
                .filter(|s| s.starts_with("network."))
                .collect();
            v.sort();
            paths.extend(v.into_iter().map(|s| format!("/scheme/{s}")));
        }
    }
    for _ in 0..hogs {
        std::thread::spawn(|| {
            let mut x = 0u64;
            loop {
                x = x.wrapping_add(1);
                std::hint::black_box(x);
            }
        });
    }
    println!("rtt: {n} non-blocking reads per path, {hogs} busy thread(s)");
    for p in paths {
        let fd = match libredox::Fd::open(&p, O_RDWR | O_NONBLOCK, 0) {
            Ok(f) => f,
            Err(e) => {
                println!("{p}: open failed: {e}");
                continue;
            }
        };
        let mut buf = vec![0u8; 2048];
        let mut us: Vec<u64> = Vec::with_capacity(n);
        let mut data = 0usize;
        for _ in 0..n {
            let t = Instant::now();
            if let Ok(k) = fd.read(&mut buf) {
                if k > 0 {
                    data += 1;
                }
            }
            us.push(t.elapsed().as_micros() as u64);
        }
        us.sort_unstable();
        let sum: u64 = us.iter().sum();
        println!(
            "RTT path={p} n={n} min={} avg={} p50={} p90={} p99={} max={} us (reads that returned data: {data})",
            us[0],
            sum / n as u64,
            us[n / 2],
            us[n * 9 / 10],
            us[(n * 99 / 100).min(n - 1)],
            us[n - 1]
        );
    }
    Ok(())
}

#[cfg(not(target_os = "redox"))]
fn do_rtt(_args: &[String]) -> std::io::Result<()> {
    eprintln!("rtt is only available on Redox");
    Ok(())
}

/// `acceptloop [PORT] [N]`: serve like sshd does, to reproduce listener problems without sshd: `poll()` on the
/// listening socket, `accept()`, `fork()`; the child closes its copy of the listener, sends a banner, reads one line
/// from the client and exits; the parent closes the accepted fd, reaps children and loops. Prints one line per
/// connection and `acceptloop: poll timed out ... listener not ready` when poll() times out (60 s) with nobody connecting.
#[cfg(target_os = "redox")]
fn do_acceptloop(port: u16, max: u64, mode: &str) -> std::io::Result<()> {
    use std::os::fd::AsRawFd;
    #[repr(C)]
    struct PollFd {
        fd: i32,
        events: i16,
        revents: i16,
    }
    extern "C" {
        fn fork() -> i32;
        fn _exit(code: i32) -> !;
        fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
        fn poll(fds: *mut PollFd, n: u64, timeout_ms: i32) -> i32;
    }
    const POLLIN: i16 = 1;
    const WNOHANG: i32 = 1;
    let listener = TcpListener::bind(("0.0.0.0", port))?;
    println!("acceptloop: listening on port {port}");
    let t0 = Instant::now();
    let mut n = 0u64;
    while max == 0 || n < max {
        let mut pfd = PollFd { fd: listener.as_raw_fd(), events: POLLIN, revents: 0 };
        let r = if mode.contains("nopoll") { 1 } else { unsafe { poll(&mut pfd, 1, 60_000) } };
        if r == 0 {
            eprintln!("acceptloop: poll timed out after 60 s ({n} connections so far)");
            continue;
        }
        if r < 0 {
            eprintln!("acceptloop: poll failed: {}", std::io::Error::last_os_error());
            continue;
        }
        let (mut conn, peer) = match listener.accept() {
            Ok(c) => c,
            Err(e) => {
                eprintln!("acceptloop: accept failed after {n} connections: {e}");
                return Err(e);
            }
        };
        n += 1;
        if mode.contains("nofork") {
            // serve inline in the parent: no fork at all
            let _ = conn.write_all(b"SSH-2.0-netbench\r\n");
            let mut b = [0u8; 64];
            let _ = conn.set_read_timeout(Some(Duration::from_secs(10)));
            let _ = conn.read(&mut b);
            println!("acceptloop: #{n} from {peer} (inline) at {:.1}s", t0.elapsed().as_secs_f64());
            continue;
        }
        let pid = unsafe { fork() };
        if pid == 0 {
            // child: like sshd's, close the listening socket first
            drop(listener);
            let _ = conn.write_all(b"SSH-2.0-netbench\r\n");
            let mut b = [0u8; 64];
            let _ = conn.set_read_timeout(Some(Duration::from_secs(10)));
            let _ = conn.read(&mut b);
            unsafe { _exit(0) };
        }
        drop(conn);
        println!("acceptloop: #{n} from {peer} child {pid} at {:.1}s", t0.elapsed().as_secs_f64());
        while unsafe { waitpid(-1, std::ptr::null_mut(), WNOHANG) } > 0 {}
    }
    Ok(())
}

#[cfg(not(target_os = "redox"))]
fn do_acceptloop(_port: u16, _max: u64, _mode: &str) -> std::io::Result<()> {
    eprintln!("netbench: acceptloop is Redox-only");
    Ok(())
}

/// `rstread [PORT=2223] [N=0] [SECS=130]`: blocked readers and RST. Accepts connections; for each, a thread sends a
/// banner and blocks in a plain read() (no timeout). Prints `rstread: #k read returned <result> after <t> s`.
/// The client (tools-local/rst-read-client.py) resets or FINs the connection; read() must return at once (ECONNRESET /
/// 0), not when the login grace of sshd (120 s) ends. A read still blocked after SECS prints `STUCK`.
fn do_rstread(port: u16, max: u64, secs: u64, mode: &str) -> std::io::Result<()> {
    let listener = TcpListener::bind(("0.0.0.0", port))?;
    println!("rstread: listening on port {port}");
    let mut n = 0u64;
    let mut hs = Vec::new();
    while max == 0 || n < max {
        let (mut conn, peer) = listener.accept()?;
        n += 1;
        let k = n;
        let mode = mode.to_string();
        hs.push(std::thread::spawn(move || {
            let _ = conn.write_all(b"SSH-2.0-netbench\r\n");
            let t0 = Instant::now();
            // a reader blocked in read(): a helper timer reports STUCK but cannot interrupt it
            let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
            let d2 = done.clone();
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_secs(secs));
                if !d2.load(std::sync::atomic::Ordering::SeqCst) {
                    println!("rstread: #{k} STUCK: read() still blocked after {secs} s");
                }
            });
            let mut b = [0u8; 64];
            #[cfg(target_os = "redox")]
            if mode == "poll" {
                use std::os::fd::AsRawFd;
                #[repr(C)]
                struct PollFd { fd: i32, events: i16, revents: i16 }
                extern "C" { fn poll(fds: *mut PollFd, n: u64, timeout_ms: i32) -> i32; }
                let mut pfd = PollFd { fd: conn.as_raw_fd(), events: 1, revents: 0 };
                let pr = unsafe { poll(&mut pfd, 1, -1) };
                println!("rstread: #{k} poll returned {pr} revents {:#x} after {:.3} s", pfd.revents, t0.elapsed().as_secs_f64());
            }
            let r = conn.read(&mut b);
            done.store(true, std::sync::atomic::Ordering::SeqCst);
            match r {
                Ok(m) => println!("rstread: #{k} {peer} read returned {m} bytes after {:.3} s", t0.elapsed().as_secs_f64()),
                Err(e) => println!("rstread: #{k} {peer} read returned error {e} after {:.3} s", t0.elapsed().as_secs_f64()),
            }
        }));
    }
    for h in hs { let _ = h.join(); }
    Ok(())
}

/// `forkcow [ROUNDS=200] [MIB=8] [MODE=write|exit|exec]`: copy-on-write check for fork(). The parent fills a heap buffer (and many small
/// allocations) with a pattern; each round it forks, the child overwrites everything with another pattern after a
/// short random delay (so it may run on another CPU) and `_exit`s; the parent keeps touching its memory while the
/// child runs, then verifies. Any mismatch means a child write reached the parent (broken CoW / stale TLB).
#[cfg(target_os = "redox")]
fn do_forkcow(rounds: u64, mib: usize, mode: &str) -> std::io::Result<()> {
    if mode == "lazy" {
        return do_lazycow(rounds, 0);
    }
    if mode == "lazysig" {
        return do_lazycow(rounds, 1);
    }
    if mode == "lazysig0" {
        return do_lazycow(rounds, 2);
    }
    extern "C" {
        fn fork() -> i32;
        fn _exit(code: i32) -> !;
        fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
        fn usleep(us: u32) -> i32;
        fn execv(path: *const std::os::raw::c_char, argv: *const *const std::os::raw::c_char) -> i32;
    }
    let mut big = vec![0xA5u8; mib << 20];
    let mut small: Vec<Box<[u64; 8]>> = (0..4096u64).map(|i| Box::new([i; 8])).collect();
    let mut bad = 0u64;
    let mut regions: Vec<(usize, u8)> = Vec::new();
    for round in 1..=rounds {
        let pid = unsafe { fork() };
        if pid == 0 {
            unsafe { usleep(((round * 7919) % 5000) as u32) };
            if mode == "exec" {
                // like sshd's child: exec another image right away without touching memory
                let path = b"/usr/bin/netbench\0";
                let a0 = b"netbench\0";
                let a1 = b"noop\0";
                let argv = [a0.as_ptr().cast(), a1.as_ptr().cast(), std::ptr::null()];
                unsafe { execv(path.as_ptr().cast(), argv.as_ptr()) };
                unsafe { _exit(127) };
            }
            if mode == "churn" {
                // like sshd's child: exec right away
                let path = b"/usr/bin/netbench\0";
                let a0 = b"netbench\0";
                let a1 = b"noop\0";
                let argv = [a0.as_ptr().cast(), a1.as_ptr().cast(), std::ptr::null()];
                unsafe { execv(path.as_ptr().cast(), argv.as_ptr()) };
                unsafe { _exit(127) };
            }
            if mode == "exit" {
                unsafe { _exit(0) };
            }
            for b in big.iter_mut() {
                *b = 0x5A;
            }
            for s in small.iter_mut() {
                s.fill(0xDEAD_BEEF);
            }
            unsafe { _exit(0) };
        }
        if mode == "churn" {
            // sshd's parent: while the child runs/execs, mmap fresh 16 KiB regions, fill them, unmap the older ones
            // (the sshkey prekeys), and check that every live region still has its pattern.
            extern "C" {
                fn mmap(addr: *mut u8, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut u8;
                fn munmap(addr: *mut u8, len: usize) -> i32;
            }
            for k in 0..6u64 {
                let p = unsafe { mmap(std::ptr::null_mut(), 16384, 6 /* PROT_READ|PROT_WRITE on Redox */, 0x22 /* MAP_ANON|MAP_PRIVATE */, -1, 0) };
                if (p as isize) == -1 || p.is_null() {
                    continue;
                }
                let pat = ((round * 31 + k) & 0xff) as u8 | 1;
                unsafe { std::ptr::write_bytes(p, pat, 16384) };
                regions.push((p as usize, pat));
                if regions.len() > 9 {
                    let (old, _) = regions.remove(0);
                    unsafe { munmap(old as *mut u8, 16384) };
                }
            }
            for &(addr, pat) in &regions {
                let sl = unsafe { std::slice::from_raw_parts(addr as *const u8, 16384) };
                if sl.iter().any(|&b| b != pat) {
                    bad += 1;
                    println!("forkcow: round {round}: mmap region {addr:#x} CORRUPTED (pattern {pat:#x}, first bad at {:?})", sl.iter().position(|&b| b != pat));
                    unsafe { std::ptr::write_bytes(addr as *mut u8, pat, 16384) };
                }
            }
        }
        // parent: keep writing its own data while the child runs
        for (i, s) in small.iter_mut().enumerate() {
            s[0] = i as u64;
        }
        big[0] = 0xA5;
        let mut st = 0i32;
        unsafe { waitpid(pid, &mut st, 0) };
        let bad_big = big.iter().position(|&b| b != 0xA5);
        let bad_small = small.iter().enumerate().position(|(i, s)| s[0] != i as u64 || s[1..].iter().any(|&v| v != i as u64));
        if bad_big.is_some() || bad_small.is_some() {
            bad += 1;
            println!("forkcow: round {round}: PARENT MEMORY CORRUPTED (big at {:?}, small at {:?})", bad_big, bad_small);
            big.fill(0xA5);
            for (i, s) in small.iter_mut().enumerate() {
                s.fill(i as u64);
            }
        }
    }
    println!("forkcow: {rounds} rounds, {bad} corrupted");
    Ok(())
}

/// `forkcow ROUNDS 0 lazy`: arc4random-like pattern. Each round: a fresh 4-page anonymous private mmap, only some pages
/// written (the others read-only touched or untouched = lazy/zero), fork, the child exits at once, the parent keeps
/// writing the remaining pages and then checks every page (written ones must hold their pattern, never-written ones zero).
#[cfg(target_os = "redox")]
fn do_lazycow(rounds: u64, sigmode: u8) -> std::io::Result<()> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static CHLD: AtomicU64 = AtomicU64::new(0);
    extern "C" fn on_chld(_sig: i32) {
        extern "C" {
            fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
        }
        let mut st = 0i32;
        // like sshd's main_sigchld_handler: reap whatever is there
        while unsafe { waitpid(-1, &mut st, 1 /* WNOHANG */) } > 0 {}
        CHLD.fetch_add(1, Ordering::Relaxed);
    }
    #[repr(C)]
    struct SigAction {
        handler: Option<extern "C" fn(i32)>,
        flags: i32,
        restorer: usize,
        mask: u64,
    }
    extern "C" {
        fn sigaction(sig: i32, act: *const SigAction, old: *mut SigAction) -> i32;
        fn usleep(us: u32) -> i32;
    }
    if sigmode != 0 {
        let act = SigAction {
            handler: Some(on_chld),
            flags: if sigmode == 1 { 0x0800_0000 /* SA_RESTART (redox) */ } else { 0 },
            restorer: 0,
            mask: 0,
        };
        let rc = unsafe { sigaction(17, &act, std::ptr::null_mut()) };
        println!("lazycow: SIGCHLD handler installed rc={rc} restart={}", sigmode == 1);
    }
    let mut sigbad = 0u64;
    extern "C" {
        fn fork() -> i32;
        fn _exit(code: i32) -> !;
        fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
        fn mmap(addr: *mut u8, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut u8;
        fn munmap(addr: *mut u8, len: usize) -> i32;
    }
    const PG: usize = 4096;
    let mut bad = 0u64;
    for round in 1..=rounds {
        let p = unsafe { mmap(std::ptr::null_mut(), 4 * PG, 6, 0x22, -1, 0) };
        if (p as isize) == -1 || p.is_null() {
            println!("lazycow: mmap failed");
            break;
        }
        let pat = |pg: usize| (((round as usize) * 7 + pg * 13) & 0xff) as u8 | 1;
        // per-page state before the fork: bit pg of `wmask` = written, bit pg of `rmask` = only read
        let wmask = (round as usize) % 16;
        let rmask = ((round as usize) / 16) % 16 & !wmask;
        let mut sink = 0u8;
        for pg in 0..4 {
            if wmask & (1 << pg) != 0 {
                unsafe { std::ptr::write_bytes(p.add(pg * PG), pat(pg), PG) };
            } else if rmask & (1 << pg) != 0 {
                sink ^= unsafe { std::ptr::read_volatile(p.add(pg * PG)) };
            }
        }
        let _ = sink;
        let pid = unsafe { fork() };
        if pid == 0 {
            unsafe { _exit(0) };
        }
        if sigmode != 0 {
            // pure-register work while SIGCHLD arrives asynchronously: any register/stack damage on signal
            // delivery or return changes the result. Also interruptible syscalls.
            let canary = [0x1122_3344_5566_7788u64 ^ round; 8];
            let mut x = round.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            let (mut a, mut b, mut c, mut d, mut e, mut f) = (1u64, 2u64, 3u64, 4u64, 5u64, 6u64);
            for i in 0..20000u64 {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                a = a.wrapping_add(x);
                b ^= a.rotate_left(5);
                c = c.wrapping_add(b ^ i);
                d ^= c.rotate_left(11);
                e = e.wrapping_add(d);
                f ^= e.rotate_left(3);
                if i % 5000 == 0 {
                    unsafe { usleep(100) };
                }
            }
            // recompute independently
            let mut x2 = round.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            let (mut a2, mut b2, mut c2, mut d2, mut e2, mut f2) = (1u64, 2u64, 3u64, 4u64, 5u64, 6u64);
            for i in 0..20000u64 {
                x2 ^= x2 << 13;
                x2 ^= x2 >> 7;
                x2 ^= x2 << 17;
                a2 = a2.wrapping_add(x2);
                b2 ^= a2.rotate_left(5);
                c2 = c2.wrapping_add(b2 ^ i);
                d2 ^= c2.rotate_left(11);
                e2 = e2.wrapping_add(d2);
                f2 ^= e2.rotate_left(3);
            }
            let ok = (a, b, c, d, e, f, x) == (a2, b2, c2, d2, e2, f2, x2)
                && canary.iter().all(|&w| std::hint::black_box(w) == 0x1122_3344_5566_7788u64 ^ round);
            if !ok {
                sigbad += 1;
                println!("lazycow: round {round}: REGISTER/STACK STATE DAMAGED around SIGCHLD");
            }
        }
        // parent, racing the child's exit: write the not-yet-written pages that are not 'never touched'
        let mut expect: [Option<u8>; 4] = [None; 4];
        for pg in 0..4 {
            if wmask & (1 << pg) != 0 {
                expect[pg] = Some(pat(pg));
            } else if (round as usize + pg) % 2 == 0 {
                unsafe { std::ptr::write_bytes(p.add(pg * PG), pat(pg) ^ 0x80, PG) };
                expect[pg] = Some(pat(pg) ^ 0x80);
            }
        }
        for pg in 0..4 {
            let sl = unsafe { std::slice::from_raw_parts(p.add(pg * PG), PG) };
            let want = expect[pg].unwrap_or(0);
            if let Some(i) = sl.iter().position(|&b| b != want) {
                bad += 1;
                println!("lazycow: round {round} page {pg} (w={wmask:x} r={rmask:x}) byte {i} is {:#x}, expected {want:#x}", sl[i]);
            }
        }
        let mut st = 0i32;
        unsafe { waitpid(pid, &mut st, 0) };
        unsafe { munmap(p, 4 * PG) };
    }
    println!("lazycow: {rounds} rounds, {bad} corrupted pages, {sigbad} damaged register/stack states, {} SIGCHLD handled", CHLD.load(Ordering::Relaxed));
    Ok(())
}

#[cfg(not(target_os = "redox"))]
fn do_forkcow(_rounds: u64, _mib: usize, _mode: &str) -> std::io::Result<()> {
    eprintln!("netbench: forkcow is Redox-only");
    Ok(())
}

#[cfg(target_os = "redox")]
fn do_scmfd(mode: &str) -> std::io::Result<()> {
    // Reproducer for udsd recvfd accounting: send 1 fd with SCM_RIGHTS, then shut down; the receiver offers
    // cmsg space for 4 fds. Expect exactly 1 valid fd with cmsg_len == CMSG_LEN(4), then a second recvmsg of 0 bytes, no fds.
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
    use std::os::unix::net::{UnixListener, UnixStream};
    #[repr(C)]
    struct Iov { base: *mut u8, len: usize }
    #[repr(C)]
    struct Msghdr { name: *mut u8, namelen: u32, iov: *mut Iov, iovlen: usize, control: *mut u8, controllen: usize, flags: i32 }
    extern "C" {
        fn sendmsg(fd: i32, m: *const Msghdr, flags: i32) -> isize;
        fn recvmsg(fd: i32, m: *mut Msghdr, flags: i32) -> isize;
        fn fcntl(fd: i32, cmd: i32, arg: i32) -> i32;
        fn read(fd: i32, buf: *mut u8, n: usize) -> isize;
    }
    let nsend: usize = if mode == "two" { 2 } else { 1 };
    let path = "/tmp/scmfd.sock";
    let _ = std::fs::remove_file(path);
    let data = "/tmp/scmfd.dat";
    std::fs::write(data, b"hello-scmfd")?;
    let l = UnixListener::bind(path)?;
    eprintln!("scmfd: bound");
    let th = std::thread::spawn(move || UnixStream::connect(path));
    let (s, _) = l.accept()?;
    eprintln!("scmfd: accepted");
    let c = th.join().unwrap()?;
    eprintln!("scmfd: connected");
    let files: Vec<std::fs::File> = (0..nsend).map(|_| std::fs::File::open(data)).collect::<Result<_, _>>()?;
    // sender: one message, nsend fds
    let mut cbuf = [0u64; 16];
    let cb = cbuf.as_mut_ptr() as *mut u8;
    unsafe {
        *(cb as *mut usize) = 16 + 4 * nsend;
        *(cb.add(8) as *mut i32) = 1; // SOL_SOCKET
        *(cb.add(12) as *mut i32) = 1; // SCM_RIGHTS
        for (i, f) in files.iter().enumerate() {
            *(cb.add(16 + 4 * i) as *mut i32) = f.as_raw_fd();
        }
    }
    let mut b = [b'x'];
    let mut iov = Iov { base: b.as_mut_ptr(), len: 1 };
    let m = Msghdr { name: std::ptr::null_mut(), namelen: 0, iov: &mut iov, iovlen: 1, control: cb, controllen: (16 + 4 * nsend + 7) & !7, flags: 0 };
    eprintln!("scmfd: sending");
    let r = unsafe { sendmsg(c.as_raw_fd(), &m, 0) };
    println!("scmfd: sendmsg -> {r} ({nsend} fds)");
    drop(files);
    drop(c);
    let mut bad = 0;
    for pass in 1..=2 {
        let mut rb = [0u8; 8];
        let mut riov = Iov { base: rb.as_mut_ptr(), len: 8 };
        let mut rc = [0u64; 16];
        let rm0 = Msghdr { name: std::ptr::null_mut(), namelen: 0, iov: &mut riov, iovlen: 1, control: rc.as_mut_ptr() as *mut u8, controllen: 16 + 4 * 4 + 4, flags: 0 };
        let mut rm = rm0;
        let n = unsafe { recvmsg(s.as_raw_fd(), &mut rm, 0) };
        let cl = rm.controllen;
        let (clen, lvl, ty) = unsafe { (rc[0] as usize, *((rc.as_ptr() as *const u8).add(8) as *const i32), *((rc.as_ptr() as *const u8).add(12) as *const i32)) };
        let nfds = if cl >= 16 { (clen - 16) / 4 } else { 0 };
        println!("scmfd: pass {pass}: recvmsg -> {n} controllen={cl} cmsg_len={clen} level={lvl} type={ty} nfds={nfds}");
        let mut good = 0;
        for i in 0..nfds {
            let fd = unsafe { *((rc.as_ptr() as *const u8).add(16 + 4 * i) as *const i32) };
            let valid = fd >= 0 && unsafe { fcntl(fd, 1, 0) } >= 0;
            let mut buf = [0u8; 16];
            let got = if valid { unsafe { read(fd, buf.as_mut_ptr(), 16) } } else { -1 };
            let ok = valid && &buf[..got.max(0) as usize] == b"hello-scmfd";
            println!("scmfd:   fd[{i}]={fd} valid={valid} read={got} ok={ok}");
            if ok { good += 1 }
            if valid { drop(unsafe { OwnedFd::from_raw_fd(fd) }); }
        }
        let expect_fds = if pass == 1 { nsend } else { 0 };
        if good != expect_fds || nfds != expect_fds || (pass == 2 && n != 0) { bad += 1; println!("scmfd:   pass {pass} BAD (expected {expect_fds} valid fds)"); }
    }
    let _ = std::fs::remove_file(path);
    println!("RESULT test=scmfd {}", if bad == 0 { "PASS" } else { "FAIL" });
    Ok(())
}
#[cfg(not(target_os = "redox"))]
fn do_scmfd(_mode: &str) -> std::io::Result<()> { eprintln!("netbench: scmfd is Redox-only"); Ok(()) }


/// `schemert [-n N] [-b BYTES]`: cost of a bare scheme round trip on this machine. A server thread hosts a trivial scheme
/// (read returns BYTES, write accepts), the main thread does N blocking read()/write() calls on it. Modes: both threads
/// on one CPU, on two different CPUs (0 and 1), unpinned; plus a read of a kernel scheme as the "syscall only" reference.
/// Prints min/p50/avg/p90/p99/max in ns per call. Context-switch cost shows in the same-CPU number.
#[cfg(target_os = "redox")]
mod schemert {
    use redox_scheme::scheme::SchemeSync;
    use redox_scheme::{CallerCtx, OpenResult, Socket};
    use scheme_utils::Blocking;
    use syscall::error::*;
    use syscall::schemev2::NewFdFlags;

    struct Bench(usize);
    impl SchemeSync for Bench {
        fn scheme_root(&mut self) -> Result<usize> {
            Ok(1)
        }
        fn openat(&mut self, _dirfd: usize, _path: &str, _flags: usize, _fcntl_flags: u32, _ctx: &CallerCtx) -> Result<OpenResult> {
            Ok(OpenResult::ThisScheme { number: 0, flags: NewFdFlags::empty() })
        }
        fn read(&mut self, _id: usize, buf: &mut [u8], _offset: u64, _flags: u32, _ctx: &CallerCtx) -> Result<usize> {
            let n = self.0.min(buf.len());
            buf[..n].fill(0x5a);
            Ok(n)
        }
        fn write(&mut self, _id: usize, buf: &[u8], _offset: u64, _flags: u32, _ctx: &CallerCtx) -> Result<usize> {
            Ok(buf.len())
        }
    }

    extern "C" {
        fn pthread_self() -> usize;
        // relibc: sets the scheduler affinity of a thread; the mask is syscall::CpuSet (CPU_SET_WORDS = 2 usize on 64 bit).
        fn redox_sched_set_affinity_v0(thread: usize, cpuset: *const u8, len: usize) -> isize;
    }

    fn pin(cpu: Option<usize>) {
        if let Some(c) = cpu {
            let mut words = [0usize; 2];
            words[c / 64] |= 1usize << (c % 64);
            let r = unsafe { redox_sched_set_affinity_v0(pthread_self(), words.as_ptr().cast(), std::mem::size_of_val(&words)) };
            if r < 0 {
                eprintln!("schemert: pin to cpu {c} failed: {r}");
            }
        }
    }

    fn now_ns() -> u64 {
        let (t, f): (u64, u64);
        #[cfg(target_arch = "aarch64")]
        unsafe {
            core::arch::asm!("mrs {}, cntvct_el0", out(reg) t);
            core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f);
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let _ = &f;
            t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos() as u64).unwrap_or(0);
            f = 1_000_000_000;
        }
        (t as u128 * 1_000_000_000 / f as u128) as u64
    }

    fn stats(label: &str, mut v: Vec<u64>) {
        v.sort_unstable();
        let n = v.len();
        let avg = v.iter().sum::<u64>() / n as u64;
        println!(
            "SCHEMERT {label}: n={n} min={} p50={} avg={avg} p90={} p99={} max={} ns",
            v[0], v[n / 2], v[n * 9 / 10], v[(n * 99 / 100).min(n - 1)], v[n - 1]
        );
    }

    fn run_mode(label: &str, server_cpu: Option<usize>, client_cpu: Option<usize>, n: usize, bytes: usize, id: usize) {
        let name = format!("rtbench{}x{}", std::process::id(), id);
        let name2 = name.clone();
        std::thread::spawn(move || {
            pin(server_cpu);
            let socket = Socket::create().expect("schemert: create scheme socket");
            let mut scheme = Bench(bytes);
            let handler = Blocking::new(Box::new(socket), 16);
            redox_scheme::scheme::register_sync_scheme(handler.socket(), &name2, &mut scheme).expect("schemert: register");
            let _ = handler.process_requests_blocking(scheme);
        });
        pin(client_cpu);
        let path = format!("/scheme/{name}/x");
        let mut fd = None;
        for _ in 0..200 {
            if let Ok(f) = libredox::Fd::open(&path, libredox::flag::O_RDWR, 0) {
                fd = Some(f);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let Some(fd) = fd else {
            println!("SCHEMERT {label}: could not open {path}");
            return;
        };
        let mut buf = vec![0u8; bytes.max(1)];
        for _ in 0..200 {
            let _ = fd.read(&mut buf); // warm up
        }
        let mut rd = Vec::with_capacity(n);
        let mut dumped = false;
        for _ in 0..n {
            let t = now_ns();
            let _ = fd.read(&mut buf);
            let d = now_ns() - t;
            rd.push(d);
            if d > 300_000_000 && !dumped {
                // A request took >300 ms: grab the kernel's scheduler trace (feature sched_trace) right away.
                dumped = true;
                match std::fs::read("/scheme/sys/schedtrace") {
                    Ok(v) => {
                        let _ = std::fs::write("/tmp/sched.dump", &v);
                        println!("SCHEMERT STALL {} ms: request started at {t} ns, trace of {} bytes saved to /tmp/sched.dump", d / 1_000_000, v.len());
                    }
                    Err(e) => println!("SCHEMERT STALL {} ms (no schedtrace: {e})", d / 1_000_000),
                }
            }
        }
        stats(&format!("{label} read({bytes}B)"), rd);
        let mut wr = Vec::with_capacity(n);
        for _ in 0..n {
            let t = now_ns();
            let _ = fd.write(&buf);
            wr.push(now_ns() - t);
        }
        stats(&format!("{label} write({bytes}B)"), wr);
    }

    pub fn run(args: &[String]) {
        let mut n = 5000usize;
        let mut bytes = 64usize;
        let mut cpus_arg: Option<usize> = None;
        let mut mode = String::new();
        let mut hogs = 0usize;
        let mut it = args.iter();
        while let Some(a) = it.next() {
            match a.as_str() {
                "-n" => n = it.next().and_then(|v| v.parse().ok()).unwrap_or(5000),
                "-b" => bytes = it.next().and_then(|v| v.parse().ok()).unwrap_or(64),
                "-m" => mode = it.next().cloned().unwrap_or_default(),
                "-H" => hogs = it.next().and_then(|v| v.parse().ok()).unwrap_or(1),
                "-C" => cpus_arg = it.next().and_then(|v| v.parse().ok()),
                _ => {}
            }
        }
        // available_parallelism() reports 1 on Redox; pass -C <cpus> on a multi-CPU machine.
        let cpus = cpus_arg.unwrap_or_else(|| std::thread::available_parallelism().map(|p| p.get()).unwrap_or(1));
        println!("SCHEMERT cpus={cpus} n={n} bytes={bytes}");
        // reference: a kernel scheme read (time of day): one syscall, no daemon involved
        if let Ok(fd) = libredox::Fd::open("/scheme/time/1", libredox::flag::O_RDWR, 0) {
            let mut b = [0u8; 16];
            let mut v = Vec::with_capacity(n);
            for _ in 0..n {
                let t = now_ns();
                let _ = fd.read(&mut b);
                v.push(now_ns() - t);
            }
            stats("kernel scheme read (syscall only)", v);
        }
        // CPU hogs next to the ping-pong (starvation / livelock test): each counts its loop iterations; the totals are
        // printed per second of the run so a scheduler change that starves either side shows up on both.
        let hog_count = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        for _ in 0..hogs {
            let c = hog_count.clone();
            std::thread::spawn(move || loop {
                for _ in 0..10_000 {
                    std::hint::black_box(0u64);
                }
                c.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            });
        }
        let hog_t0 = std::time::Instant::now();
        let want = |m: &str| mode.is_empty() || mode == m;
        if want("free") {
            run_mode("unpinned", None, None, n, bytes, 2);
        }
        if want("same") {
            run_mode("same cpu 0", Some(0), Some(0), n, bytes, 0);
        }
        if want("cross") && cpus > 1 {
            run_mode("cross cpu 1->0", Some(1), Some(0), n, bytes, 1);
        }
        if hogs > 0 {
            let secs = hog_t0.elapsed().as_secs_f64();
            println!(
                "SCHEMERT hogs={hogs}: {:.0} hog loop units/s per hog over {secs:.1} s (compare between kernels; 0 = starved)",
                hog_count.load(std::sync::atomic::Ordering::Relaxed) as f64 / secs / hogs as f64
            );
        }
    }
}

fn main() {
    #[cfg(unix)]
    {
        extern "C" {
            fn signal(sig: i32, handler: usize) -> usize;
        }
        // SIGPIPE (13) ignored: writes to a dead stdout/peer return EPIPE instead of killing us.
        unsafe { signal(13, 1) };
    }
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut o = Opts { chunk: 64 * 1024, verbose: false };
    loop {
        match args.first().map(|s| s.as_str()) {
            Some("-b") if args.len() >= 2 => {
                o.chunk = (args[1].parse::<usize>().unwrap_or(64) * 1024).clamp(512, 8 << 20);
                args.drain(..2);
            }
            Some("-v") => {
                o.verbose = true;
                args.remove(0);
            }
            _ => break,
        }
    }
    let usage = || -> ! {
        eprintln!("usage: netbench [-b KiB] [-v] serve [PORT] BYTES | sink [PORT] [BYTES] | fetch HOST:PORT BYTES | push HOST:PORT BYTES | http HOST:PORT /path | loop BYTES");
        std::process::exit(2);
    };
    let Some(cmd) = args.first().cloned() else { usage() };
    let rest = &args[1..];
    let res = match cmd.as_str() {
        "serve" => {
            let (port, bytes) = match rest {
                [b] => (5001, parse_size(b)),
                [p, b] => (p.parse().unwrap_or(5001), parse_size(b)),
                _ => usage(),
            };
            do_serve(port, bytes.unwrap_or_else(|| usage()), &o)
        }
        "sink" => {
            let (port, want) = match rest {
                [] => (5001, None),
                [p] => (p.parse().unwrap_or(5001), None),
                [p, b] => (p.parse().unwrap_or(5001), parse_size(b)),
                _ => usage(),
            };
            do_sink(port, want, &o)
        }
        "fetch" => match rest {
            [a, b] => do_fetch(a, parse_size(b), "fetch", &o),
            _ => usage(),
        },
        "push" => match rest {
            [a, b] => do_push(a, parse_size(b).unwrap_or_else(|| usage()), "push", &o),
            _ => usage(),
        },
        "http" => match rest {
            [a, p] => do_http(a, p, &o),
            _ => usage(),
        },
        "acceptloop" => {
            let (port, max, mode) = match rest {
                [] => (2222, 0, ""),
                [p] => (p.parse().unwrap_or(2222), 0, ""),
                [p, n] => (p.parse().unwrap_or(2222), n.parse().unwrap_or(0), ""),
                [p, n, m] => (p.parse().unwrap_or(2222), n.parse().unwrap_or(0), m.as_str()),
                _ => usage(),
            };
            do_acceptloop(port, max, mode)
        }
        "rstread" => {
            let a: Vec<u64> = rest.iter().filter_map(|x| x.parse().ok()).collect();
            let mode = rest.iter().find(|x| x.parse::<u64>().is_err()).map(|x| x.as_str()).unwrap_or("");
            do_rstread(a.first().copied().unwrap_or(2223) as u16, a.get(1).copied().unwrap_or(0), a.get(2).copied().unwrap_or(130), mode)
        }
        "noop" => Ok(()),
        // `pipes N [SECS]`: create N pipes and keep both ends open for SECS seconds (default: forever); a stand-in
        // for the pipes leaked by every ssh login (old-tracker#27), to see whether live pipes slow the system.
        "pipes" => {
            let n: usize = rest.first().and_then(|s| s.parse().ok()).unwrap_or(1000);
            let secs: u64 = rest.get(1).and_then(|s| s.parse().ok()).unwrap_or(u64::MAX / 4);
            let mut held = Vec::with_capacity(n);
            for _ in 0..n {
                match std::io::pipe() {
                    Ok(p) => held.push(p),
                    Err(e) => {
                        eprintln!("pipes: created {} then failed: {e}", held.len());
                        break;
                    }
                }
            }
            println!("pipes: holding {} pipes", held.len());
            std::thread::sleep(Duration::from_secs(secs));
            Ok(())
        }
        "mapxfer" => {
            #[cfg(target_os = "redox")]
            do_mapxfer(rest.first().and_then(|s| s.parse().ok()).unwrap_or(2000));
            #[cfg(not(target_os = "redox"))]
            eprintln!("mapxfer is Redox-only");
            Ok(())
        }
        "schemert" => {
            #[cfg(target_os = "redox")]
            schemert::run(rest);
            #[cfg(not(target_os = "redox"))]
            eprintln!("schemert is Redox-only");
            Ok(())
        }
        "scmfd" => do_scmfd(rest.first().map(|s| s.as_str()).unwrap_or("one")),
        "forkcow" => {
            let (r, m, mode) = match rest {
                [] => (200, 8, "write"),
                [r] => (r.parse().unwrap_or(200), 8, "write"),
                [r, m] => (r.parse().unwrap_or(200), m.parse().unwrap_or(8), "write"),
                [r, m, md] => (r.parse().unwrap_or(200), m.parse().unwrap_or(8), md.as_str()),
                _ => usage(),
            };
            do_forkcow(r, m, mode)
        }
        "lo1" => do_lo1(),
        "rtt" => do_rtt(rest),
        "loop" => match rest {
            [b] => do_loop(parse_size(b).unwrap_or_else(|| usage()), &o),
            _ => usage(),
        },
        _ => usage(),
    };
    if let Err(e) = res {
        eprintln!("netbench: error: {e}");
        std::process::exit(1);
    }
}

/// `mapxfer [N]`: cost of handing a 32 KiB buffer group from one owner to another by mapping (copy plan step 3,
/// old-tracker#8): per hand-off, mmap of a scheme-backed file (shm: a scheme round trip for mmap_prep), touching
/// each of its 8 pages (page faults), and munmap (TLB shootdown). Compared with an anonymous mapping, and followed by
/// the stale-pointer test: a write through a pointer after munmap must fault (the child dies by a signal).
#[cfg(target_os = "redox")]
fn do_mapxfer(n: usize) {
    use std::os::fd::AsRawFd;
    extern "C" {
        fn mmap(addr: *mut u8, len: usize, prot: i32, flags: i32, fd: i32, off: i64) -> *mut u8;
        fn munmap(addr: *mut u8, len: usize) -> i32;
        fn fork() -> i32;
        fn _exit(code: i32) -> !;
        fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
    }
    const LEN: usize = 32768;
    const RW: i32 = 6; // PROT_READ | PROT_WRITE on Redox
    let now = || {
        let mut ts = [0i64; 2];
        extern "C" {
            fn clock_gettime(id: i32, ts: *mut i64) -> i32;
        }
        unsafe { clock_gettime(1, ts.as_mut_ptr()) };
        ts[0] as u64 * 1_000_000_000 + ts[1] as u64
    };
    let file = match std::fs::OpenOptions::new().read(true).write(true).create(true).open("/scheme/shm/mapxfer") {
        Ok(f) => f,
        Err(e) => {
            println!("mapxfer: cannot open /scheme/shm/mapxfer: {e}");
            return;
        }
    };
    if let Err(e) = file.set_len(LEN as u64) {
        println!("mapxfer: set_len: {e}");
        return;
    }
    let fd = file.as_raw_fd();
    let med = |v: &mut Vec<u64>| {
        v.sort();
        (v[v.len() / 2], v[v.len() * 9 / 10])
    };
    for (label, flags, mfd) in [("shm (scheme-backed, MAP_SHARED)", 1, fd), ("anonymous", 0x22, -1)] {
        let (mut tm, mut tt, mut tu) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..n {
            let t0 = now();
            let p = unsafe { mmap(std::ptr::null_mut(), LEN, RW, flags, mfd, 0) };
            let t1 = now();
            if (p as isize) == -1 || p.is_null() {
                println!("mapxfer: mmap failed for {label}");
                break;
            }
            for page in 0..LEN / 4096 {
                unsafe { std::ptr::write_volatile(p.add(page * 4096), 1) };
            }
            let t2 = now();
            unsafe { munmap(p, LEN) };
            let t3 = now();
            tm.push(t1 - t0);
            tt.push(t2 - t1);
            tu.push(t3 - t2);
        }
        if tm.is_empty() {
            continue;
        }
        let (m50, m90) = med(&mut tm);
        let (t50, t90) = med(&mut tt);
        let (u50, u90) = med(&mut tu);
        println!(
            "mapxfer {label}: 32 KiB, {n} hand-offs: mmap p50={m50} p90={m90} ns | touch 8 pages p50={t50} p90={t90} ns | munmap p50={u50} p90={u90} ns | total p50={} ns",
            m50 + t50 + u50
        );
    }
    // Stale pointer: after munmap, a write must fault. A control child writes through a pointer that was never
    // mapped; the stale-pointer child must end exactly like the control (and not like a clean exit).
    let run_child = |stale: bool| -> i32 {
        let pid = unsafe { fork() };
        if pid == 0 {
            if stale {
                let p = unsafe { mmap(std::ptr::null_mut(), LEN, RW, 1, fd, 0) };
                if (p as isize) == -1 || p.is_null() {
                    unsafe { _exit(3) };
                }
                unsafe { std::ptr::write_volatile(p, 1) };
                unsafe { munmap(p, LEN) };
                unsafe { std::ptr::write_volatile(p, 2) }; // must fault
            } else {
                unsafe { std::ptr::write_volatile(0x5000_0000_0000usize as *mut u8, 2) }; // never mapped: faults
            }
            unsafe { _exit(0) } // only if the write succeeded
        }
        let mut status = 0i32;
        unsafe { waitpid(pid, &mut status, 0) };
        status
    };
    let control = run_child(false);
    let stale = run_child(true);
    println!("mapxfer stale-pointer test: control (write to unmapped address) status={control:#x}, stale write status={stale:#x}");
    if stale != 0 && stale == control {
        println!("mapxfer stale-pointer test: write after munmap FAULTED like the control: PASS");
    } else {
        println!("mapxfer stale-pointer test: write after munmap did NOT fault like the control: FAIL");
    }
}
