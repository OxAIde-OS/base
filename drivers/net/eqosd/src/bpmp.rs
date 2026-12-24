//! Client of the `bpmp` scheme (bpmpd): clocks and resets of this device.

use std::fs;
use std::thread;
use std::time::{Duration, Instant};

const SCHEME: &str = "/scheme/bpmp";

/// bpmpd starts concurrently with the other hwd drivers: wait for its scheme.
pub fn wait_for_bpmpd(timeout: Duration) -> Result<(), String> {
    let start = Instant::now();
    while !std::path::Path::new(&format!("{SCHEME}/ping")).exists() {
        if start.elapsed() > timeout {
            return Err("the bpmp scheme did not appear (is bpmpd running?)".into());
        }
        thread::sleep(Duration::from_millis(50));
    }
    Ok(())
}

fn write(path: String, cmd: &str) -> Result<(), String> {
    fs::write(&path, cmd).map_err(|e| format!("{path} <- {cmd:?}: {e}"))
}

pub fn clk_enable(id: u32) -> Result<(), String> {
    write(format!("{SCHEME}/clk/{id}"), "enable")
}

pub fn clk_set_rate(id: u32, hz: u64) -> Result<(), String> {
    write(format!("{SCHEME}/clk/{id}"), &format!("rate {hz}"))
}

/// Current rate in Hz.
pub fn clk_rate(id: u32) -> Result<u64, String> {
    let path = format!("{SCHEME}/clk/{id}");
    let text = fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
    text.split_whitespace()
        .find_map(|w| w.strip_prefix("rate="))
        .and_then(|r| r.parse::<i64>().ok())
        .map(|r| r.max(0) as u64)
        .ok_or_else(|| format!("{path}: unexpected reply {text:?}"))
}

pub fn clk_status(id: u32) -> String {
    fs::read_to_string(format!("{SCHEME}/clk/{id}")).unwrap_or_else(|e| format!("error {e}")).trim().to_string()
}

pub fn reset_assert(id: u32) -> Result<(), String> {
    write(format!("{SCHEME}/reset/{id}"), "assert")
}

pub fn reset_deassert(id: u32) -> Result<(), String> {
    write(format!("{SCHEME}/reset/{id}"), "deassert")
}
