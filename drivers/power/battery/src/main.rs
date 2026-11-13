//! `battery`: battery and AC adapter status from ACPI, through acpid.
//!
//!   battery              one line per present battery, plus AC
//!   battery --raw PATH   print what acpid returns for one method
//!                        (e.g. _SB.PCI0.BAT0._BST)
//!
//! Control method batteries (PNP0C0A) at _SB.PCI0.BATn and the power
//! source (ACPI0003) at _SB.PCI0.AC0, as on the Surface Pro 3.

use syscall::CallFlags;

/// Evaluate an ACPI method with no arguments; acpid answers in RON text.
fn eval(path: &str) -> Result<String, String> {
    let fd = libredox::Fd::open(&format!("/scheme/acpi/symbols/{path}"), libredox::flag::O_RDWR, 0)
        .map_err(|e| format!("{path}: {e}"))?;
    let mut buf = vec![b' '; 8192];
    buf[..2].copy_from_slice(b"[]");
    let n = fd
        .call_rw(&mut buf, CallFlags::empty(), &[])
        .map_err(|e| format!("{path}: {e}"))?;
    Ok(String::from_utf8_lossy(&buf[..n]).into_owned())
}

/// The integers of an acpid answer, in order (`Integer(..)`; strings and
/// buffers are skipped).
fn integers(ron: &str) -> Vec<u64> {
    ron.split("Integer(")
        .skip(1)
        .filter_map(|t| t.split(')').next()?.trim().parse().ok())
        .collect()
}

const UNKNOWN: u64 = 0xFFFF_FFFF;

fn report() -> bool {
    let mut any = false;
    match eval("_SB.PCI0.AC0._PSR").map(|s| integers(&s)) {
        Ok(v) if !v.is_empty() => println!("AC: {}", if v[0] != 0 { "connected" } else { "not connected" }),
        _ => println!("AC: unknown"),
    }
    for n in 0..4 {
        let base = format!("_SB.PCI0.BAT{n}");
        let Ok(sta) = eval(&format!("{base}._STA")).map(|s| integers(&s)) else { continue };
        if sta.first().is_none_or(|s| s & 0x10 == 0) {
            continue; // not present
        }
        any = true;
        let bix = eval(&format!("{base}._BIX")).map(|s| integers(&s));
        let bst = eval(&format!("{base}._BST")).map(|s| integers(&s));
        let (Ok(bix), Ok(bst)) = (bix, bst) else {
            println!("BAT{n}: present, status unavailable");
            continue;
        };
        // _BIX: [revision, power unit (0 mW/mWh, 1 mA/mAh), design capacity,
        // last full charge capacity, ...]; _BST: [state, rate, remaining, mV].
        let (Some(&unit), Some(&full)) = (bix.get(1), bix.get(3)) else { continue };
        let (Some(&state), Some(&rate), Some(&left), Some(&mv)) = (bst.first(), bst.get(1), bst.get(2), bst.get(3)) else {
            continue;
        };
        let pct = if full != 0 && full != UNKNOWN && left != UNKNOWN { format!("{}%", (left * 100 / full).min(100)) } else { "?%".into() };
        let what = match state & 3 {
            1 => "discharging",
            2 => "charging",
            _ => "idle",
        };
        let power = if rate == UNKNOWN || mv == UNKNOWN {
            String::new()
        } else if unit == 0 {
            format!(", {:.1} W", rate as f64 / 1000.0)
        } else {
            format!(", {:.1} W", rate as f64 * mv as f64 / 1e6)
        };
        let volts = if mv == UNKNOWN { String::new() } else { format!(", {:.2} V", mv as f64 / 1000.0) };
        let critical = if state & 4 != 0 { ", CRITICAL" } else { "" };
        println!("BAT{n}: {pct} {what}{power}{volts}{critical}");
    }
    any
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() == 3 && args[1] == "--raw" {
        match eval(&args[2]) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("battery: {e}");
                std::process::exit(1);
            }
        }
        return;
    }
    if args.len() > 1 {
        eprintln!("usage: battery [--raw ACPI.PATH]");
        std::process::exit(2);
    }
    if !report() {
        println!("no battery found");
    }
}
