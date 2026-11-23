//! Traced SDIO bus access. With /etc/net/wilc-trace present, every CMD52/CMD53 wilcd issues is
//! logged in the format of tools-local/decode-mmc-trace.py so it can be diffed against the Linux
//! traces (handoff/wilc-trace/*.decoded.txt). Only arguments and the CMD52 byte are logged, never
//! CMD53 data. Register accesses through the CSA window appear as the same CMD52 0x10c/d/e writes
//! plus CMD53 fn0 0x10f as in the Linux traces.
//!
//! Log lines look like: `wtrace      12.345 ms  CMD52 W fn0 0x000f1 <= 0x06 -> 0x06`.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::OnceLock;
use std::time::Instant;

use sdhcid::sdhci::Sdhci;
use syscall::Result;

static TRACE: AtomicBool = AtomicBool::new(false);
static T0: OnceLock<Instant> = OnceLock::new();

/// Compile-time switch: set to true to trace from the very first access (initfs, before /etc exists).
const TRACE_ALWAYS: bool = false;
static LAST_CHECK_MS: AtomicU64 = AtomicU64::new(0);

pub fn init_trace() {
    T0.get_or_init(Instant::now);
    if TRACE_ALWAYS {
        TRACE.store(true, Ordering::Relaxed);
    }
    check_trace_file();
}

fn check_trace_file() {
    if std::path::Path::new("/etc/net/wilc-trace").exists() && !TRACE.swap(true, Ordering::Relaxed) {
        log::info!("wilcd: bus trace enabled (/etc/net/wilc-trace): logging every CMD52/CMD53 as 'wtrace'");
    }
}

/// wilcd starts from initfs, before the root filesystem (and /etc/net/wilc-trace) is mounted, so
/// until the trace is on the file is looked for again every 2 s.
fn tracing() -> bool {
    if TRACE.load(Ordering::Relaxed) {
        return true;
    }
    let now = ms() as u64;
    if now.saturating_sub(LAST_CHECK_MS.load(Ordering::Relaxed)) >= 2000 {
        LAST_CHECK_MS.store(now, Ordering::Relaxed);
        check_trace_file();
    }
    TRACE.load(Ordering::Relaxed)
}

fn ms() -> f64 {
    T0.get_or_init(Instant::now).elapsed().as_secs_f64() * 1000.0
}

/// CMD53 description like the decoder: byte mode below the function block size, else block mode.
fn desc53(rw: char, func: u32, addr: u32, inc: bool, len: usize, block: usize) -> String {
    let (mode, count) = if len >= block {
        ("block", len.div_ceil(block))
    } else {
        ("byte", len)
    };
    format!(
        "CMD53 {rw} fn{func} 0x{addr:05x} {mode} {} count={count} bytes={len}",
        if inc { "inc" } else { "fix" }
    )
}

pub trait Bus {
    fn bus_cmd52_read(&self, function: u32, addr: u32) -> Result<u8>;
    fn bus_cmd52_write(&self, function: u32, addr: u32, val: u8) -> Result<u8>;
    fn bus_cmd53_read(&mut self, function: u32, addr: u32, inc: bool, buf: &mut [u8]) -> Result<()>;
    fn bus_cmd53_write(&mut self, function: u32, addr: u32, inc: bool, buf: &[u8]) -> Result<()>;
    fn bus_wilc_read_reg(&mut self, addr: u32) -> Result<u32>;
    fn bus_wilc_write_reg(&mut self, addr: u32, val: u32) -> Result<()>;
}

impl Bus for Sdhci {
    fn bus_cmd52_read(&self, function: u32, addr: u32) -> Result<u8> {
        let r = self.cmd52_read(function, addr);
        if tracing() {
            match &r {
                Ok(v) => log::info!("wtrace {:10.3} ms  CMD52 R fn{function} 0x{addr:05x} -> 0x{v:02x}", ms()),
                Err(e) => log::info!("wtrace {:10.3} ms  CMD52 R fn{function} 0x{addr:05x} ERR {e}", ms()),
            }
        }
        r
    }

    fn bus_cmd52_write(&self, function: u32, addr: u32, val: u8) -> Result<u8> {
        let r = self.cmd52_write(function, addr, val);
        if tracing() {
            match &r {
                Ok(v) => log::info!("wtrace {:10.3} ms  CMD52 W fn{function} 0x{addr:05x} <= 0x{val:02x} -> 0x{v:02x}", ms()),
                Err(e) => log::info!("wtrace {:10.3} ms  CMD52 W fn{function} 0x{addr:05x} <= 0x{val:02x} ERR {e}", ms()),
            }
        }
        r
    }

    fn bus_cmd53_read(&mut self, function: u32, addr: u32, inc: bool, buf: &mut [u8]) -> Result<()> {
        let len = buf.len();
        let block = self.func_block_size(function) as usize;
        let r = self.cmd53_read(function, addr, inc, buf);
        if tracing() {
            let d = desc53('R', function, addr, inc, len, block);
            match &r {
                Ok(()) => log::info!("wtrace {:10.3} ms  {d}", ms()),
                Err(e) => log::info!("wtrace {:10.3} ms  {d} ERR {e}", ms()),
            }
        }
        r
    }

    fn bus_cmd53_write(&mut self, function: u32, addr: u32, inc: bool, buf: &[u8]) -> Result<()> {
        let len = buf.len();
        let block = self.func_block_size(function) as usize;
        let r = self.cmd53_write(function, addr, inc, buf);
        if tracing() {
            let d = desc53('W', function, addr, inc, len, block);
            match &r {
                Ok(()) => log::info!("wtrace {:10.3} ms  {d}", ms()),
                Err(e) => log::info!("wtrace {:10.3} ms  {d} ERR {e}", ms()),
            }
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
