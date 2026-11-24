//! Traced SDIO bus access. Every CMD52/CMD53 wilcd issues is recorded in memory (a ring of up to
//! 200 000 entries, a few hundred ns per command) and a background thread writes them to a FILE
//! (never to the log/serial console, so tracing does not change the timing):
//! `/var/log/wilc-trace.txt` (root fs, survives a reboot), else `/tmp/wilc-trace.txt`. Lines use the decode-mmc-trace.py format
//! (`    12.345 ms  CMD52 W fn0 0x000f1 <= 0x06 -> 0x06`, time = ms since wilcd start). Only arguments and
//! the CMD52 byte are recorded, never CMD53 data (so no SSID, BSSID, PSK, PMK or key bytes).
//!
//! The writer is enabled by /etc/net/wilc-trace (looked for every second; the root fs, and so that
//! file, appears after wilcd has started, but recording runs from the start):
//!   `full` (or any content other than `post`): write everything recorded since wilcd start
//!                      (as long as it is still in the ring), then keep appending;
//!   `post`             write only commands after the handshake completed (`start_recording`).
//! Log output is limited to one line when the file is opened and one line a minute with the count.

use std::collections::VecDeque;
use std::io::Write;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

use sdhcid::sdhci::Sdhci;
use syscall::Result;

const RING_MAX: usize = 200_000;
static T0: OnceLock<Instant> = OnceLock::new();
static ENTRIES_TOTAL: AtomicU64 = AtomicU64::new(0);

/// One recorded bus command (formatted only when written to the file).
#[derive(Clone, Copy)]
struct Rec {
    t_us: u64,
    kind: u8, // 0 CMD52 R, 1 CMD52 W, 2 CMD53 R, 3 CMD53 W
    func: u8,
    inc: bool,
    err: bool,
    block: u16,
    addr: u32,
    a: u32, // CMD52: written value; CMD53: byte count
    b: u32, // CMD52: response byte
}

struct Recorder {
    buf: VecDeque<Rec>,
    /// Sequence number of buf[0]; the next entry gets base_seq + buf.len().
    base_seq: u64,
    /// In 'post' mode: sequence number at which recording of interest started.
    post_start: Option<u64>,
}
static REC: Mutex<Recorder> = Mutex::new(Recorder { buf: VecDeque::new(), base_seq: 0, post_start: None });

/// Append a timestamped line to /tmp/wilc-notes.txt (else /var/log/wilc-notes.txt) and echo it on stderr.
/// Independent of the async logger and of the trace writer, so it still works when those are stuck.
/// Never pass SSID/BSSID/key material.
pub fn note(msg: &str) {
    let line = format!("{:10.3} ms  {msg}\n", now_us() as f64 / 1000.0);
    eprint!("wilcd-note: {line}");
    // Both: /var/log is on the root fs (survives a reboot), /tmp is RAM but may be the only writable place.
    for path in ["/var/log/wilc-notes.txt", "/tmp/wilc-notes.txt"] {
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = f.write_all(line.as_bytes());
        }
    }
}

pub fn init_trace() {
    T0.get_or_init(Instant::now);
    let _ = std::thread::Builder::new().name("wilcd-trace-writer".into()).spawn(writer_thread);
}

fn now_us() -> u64 {
    T0.get_or_init(Instant::now).elapsed().as_micros() as u64
}

fn emit(r: Rec) {
    ENTRIES_TOTAL.fetch_add(1, Ordering::Relaxed);
    if let Ok(mut g) = REC.lock() {
        if g.buf.len() >= RING_MAX {
            g.buf.pop_front();
            g.base_seq += 1;
        }
        g.buf.push_back(r);
    }
}

/// Call right after the handshake completes ('post' mode writes only what follows).
pub fn start_recording() {
    if let Ok(mut g) = REC.lock() {
        let end = g.base_seq + g.buf.len() as u64;
        g.post_start = Some(end);
    }
}

fn format_rec(r: &Rec) -> String {
    let t = r.t_us as f64 / 1000.0;
    match r.kind {
        0 => format!("{t:10.3} ms  CMD52 R fn{} 0x{:05x} -> 0x{:02x}{}", r.func, r.addr, r.b, if r.err { " ERR" } else { "" }),
        1 => format!("{t:10.3} ms  CMD52 W fn{} 0x{:05x} <= 0x{:02x} -> 0x{:02x}{}", r.func, r.addr, r.a, r.b, if r.err { " ERR" } else { "" }),
        k => {
            let rw = if k == 2 { 'R' } else { 'W' };
            format!(
                "{t:10.3} ms  {}{}",
                desc53(rw, r.func as u32, r.addr, r.inc, r.a as usize, r.block as usize),
                if r.err { " ERR" } else { "" }
            )
        }
    }
}

fn open_trace_file() -> Option<(std::fs::File, &'static str)> {
    for path in ["/var/log/wilc-trace.txt", "/tmp/wilc-trace.txt"] {
        if let Ok(f) = std::fs::OpenOptions::new().create(true).write(true).truncate(true).open(path) {
            return Some((f, path));
        }
    }
    None
}

fn writer_thread() {
    let mut post = false;
    let mut enabled = false;
    let mut file: Option<(std::io::BufWriter<std::fs::File>, &'static str)> = None;
    let mut next_seq: Option<u64> = None;
    let mut written: u64 = 0;
    let mut last_report = Instant::now();
    loop {
        std::thread::sleep(Duration::from_millis(200));
        if !enabled {
            match std::fs::read_to_string("/etc/net/wilc-trace") {
                Ok(t) => {
                    post = t.trim().starts_with("post");
                    enabled = true;
                }
                Err(_) => continue,
            }
        }
        if file.is_none() {
            match open_trace_file() {
                Some((f, path)) => {
                    log::info!(
                        "wilcd: bus trace file {path} opened (mode {})",
                        if post { "post-handshake" } else { "full" }
                    );
                    file = Some((std::io::BufWriter::with_capacity(1 << 16, f), path));
                }
                None => continue, // fs not writable yet; keep recording in memory
            }
        }
        // Collect the entries to write (copy under the lock, format and write outside it).
        let batch: Vec<Rec> = {
            let Ok(g) = REC.lock() else { continue };
            let start = if post {
                match g.post_start {
                    Some(s) => s,
                    None => continue,
                }
            } else {
                0
            };
            let from = next_seq.unwrap_or(start).max(start).max(g.base_seq);
            let end = g.base_seq + g.buf.len() as u64;
            let to = end.min(from + 50_000);
            let b: Vec<Rec> = g.buf.range((from - g.base_seq) as usize..(to - g.base_seq) as usize).copied().collect();
            next_seq = Some(to);
            b
        };
        if let Some((w, path)) = file.as_mut() {
            for r in &batch {
                let _ = writeln!(w, "{}", format_rec(r));
            }
            let _ = w.flush();
            written += batch.len() as u64;
            if last_report.elapsed() >= Duration::from_secs(60) || (written == batch.len() as u64 && !batch.is_empty()) {
                last_report = Instant::now();
                log::info!("wilcd: bus trace: {written} entries written to {path}");
            }
        }
    }
}

/// CMD53 description like the decoder: byte mode below the function block size, else block mode.
fn desc53(rw: char, func: u32, addr: u32, inc: bool, len: usize, block: usize) -> String {
    let (mode, count) = if block > 0 && len >= block {
        ("block", len.div_ceil(block))
    } else {
        ("byte", len)
    };
    format!(
        "CMD53 {rw} fn{func} 0x{addr:05x} {mode} {} count={count} bytes={len}",
        if inc { "inc" } else { "fix" }
    )
}

fn tracing() -> bool {
    true
}

/// Linux reads/writes the function 1 FIFO port at address 0 as whole 512-byte BLOCKS first and then
/// the remainder in BYTE mode, BOTH at address 0 (trace-scan: `block inc count=2 bytes=1024` then
/// `byte inc count=168`). sdhcid's cmd53_read/write would advance the address for the tail (+0x400),
/// which is not what the chip's FIFO port expects, so the two parts are issued as separate calls.
pub fn fn1_read(sdhci: &mut Sdhci, buf: &mut [u8]) -> Result<()> {
    let n = buf.len() / 512 * 512;
    if n > 0 {
        sdhci.bus_cmd53_read(1, 0, true, &mut buf[..n])?;
    }
    if n < buf.len() {
        sdhci.bus_cmd53_read(1, 0, true, &mut buf[n..])?;
    }
    Ok(())
}

pub fn fn1_write(sdhci: &mut Sdhci, buf: &[u8]) -> Result<()> {
    let n = buf.len() / 512 * 512;
    if n > 0 {
        sdhci.bus_cmd53_write(1, 0, true, &buf[..n])?;
    }
    if n < buf.len() {
        sdhci.bus_cmd53_write(1, 0, true, &buf[n..])?;
    }
    Ok(())
}

pub trait Bus {
    fn bus_cmd52_read(&self, function: u32, addr: u32) -> Result<u8>;
    fn bus_cmd52_write(&self, function: u32, addr: u32, val: u8) -> Result<u8>;
    fn bus_cmd53_read(&mut self, function: u32, addr: u32, inc: bool, buf: &mut [u8]) -> Result<()>;
    fn bus_cmd53_write(&mut self, function: u32, addr: u32, inc: bool, buf: &[u8]) -> Result<()>;
    fn bus_wilc_read_reg(&mut self, addr: u32) -> Result<u32>;
    fn bus_wilc_write_reg(&mut self, addr: u32, val: u32) -> Result<()>;
}

/// Every bus operation is a point where the scheme thread may take the CPU: a poll is many small PIO operations
/// (~6 ms in total) and without yields a netstack read waits for the whole time slice of the I/O thread.
#[inline]
fn yield_to_scheme() {
    std::thread::yield_now();
}

impl Bus for Sdhci {
    fn bus_cmd52_read(&self, function: u32, addr: u32) -> Result<u8> {
        yield_to_scheme();
        let r = self.cmd52_read(function, addr);
        if tracing() {
            emit(Rec { t_us: now_us(), kind: 0, func: function as u8, inc: false, err: r.is_err(), block: 0, addr, a: 0, b: *r.as_ref().unwrap_or(&0) as u32 });
        }
        r
    }

    fn bus_cmd52_write(&self, function: u32, addr: u32, val: u8) -> Result<u8> {
        yield_to_scheme();
        let r = self.cmd52_write(function, addr, val);
        if tracing() {
            emit(Rec { t_us: now_us(), kind: 1, func: function as u8, inc: false, err: r.is_err(), block: 0, addr, a: val as u32, b: *r.as_ref().unwrap_or(&0) as u32 });
        }
        r
    }

    fn bus_cmd53_read(&mut self, function: u32, addr: u32, inc: bool, buf: &mut [u8]) -> Result<()> {
        yield_to_scheme();
        let len = buf.len();
        let block = self.func_block_size(function);
        let r = self.cmd53_read(function, addr, inc, buf);
        if tracing() {
            emit(Rec { t_us: now_us(), kind: 2, func: function as u8, inc, err: r.is_err(), block, addr, a: len as u32, b: 0 });
        }
        r
    }

    fn bus_cmd53_write(&mut self, function: u32, addr: u32, inc: bool, buf: &[u8]) -> Result<()> {
        yield_to_scheme();
        let len = buf.len();
        let block = self.func_block_size(function);
        let r = self.cmd53_write(function, addr, inc, buf);
        if tracing() {
            emit(Rec { t_us: now_us(), kind: 3, func: function as u8, inc, err: r.is_err(), block, addr, a: len as u32, b: 0 });
        }
        r
    }

    fn bus_wilc_read_reg(&mut self, addr: u32) -> Result<u32> {
        if !tracing() || (0xF0..=0xFF).contains(&addr) {
            if (0xF0..=0xFF).contains(&addr) {
                return self.bus_cmd52_read(0, addr).map(|b| b as u32);
            }
            return self.wilc_read_reg(addr);
        }
        // Same sequence as sdhcid::wilc_read_reg: CSA address bytes, then a 4-byte CMD53 on fn0 0x10f.
        let traced = (|| -> Result<u32> {
            self.bus_cmd52_write(0, 0x10C, addr as u8)?;
            self.bus_cmd52_write(0, 0x10D, (addr >> 8) as u8)?;
            self.bus_cmd52_write(0, 0x10E, (addr >> 16) as u8)?;
            let mut b = [0u8; 4];
            self.bus_cmd53_read(0, 0x10F, true, &mut b)?;
            Ok(u32::from_le_bytes(b))
        })();
        match traced {
            Ok(v) => Ok(v),
            Err(_) => self.wilc_read_reg(addr), // original path incl. its fallbacks (untraced)
        }
    }

    fn bus_wilc_write_reg(&mut self, addr: u32, val: u32) -> Result<()> {
        if !tracing() || (0xF0..=0xFF).contains(&addr) {
            if (0xF0..=0xFF).contains(&addr) {
                return self.bus_cmd52_write(0, addr, val as u8).map(|_| ());
            }
            return self.wilc_write_reg(addr, val);
        }
        let traced = (|| -> Result<()> {
            self.bus_cmd52_write(0, 0x10C, addr as u8)?;
            self.bus_cmd52_write(0, 0x10D, (addr >> 8) as u8)?;
            self.bus_cmd52_write(0, 0x10E, (addr >> 16) as u8)?;
            self.bus_cmd53_write(0, 0x10F, true, &val.to_le_bytes())
        })();
        match traced {
            Ok(()) => Ok(()),
            Err(_) => self.wilc_write_reg(addr, val),
        }
    }
}
