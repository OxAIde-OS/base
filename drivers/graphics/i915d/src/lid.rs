//! Backlight off while the laptop lid (the SP3's Type Cover) is closed.
//!
//! The lid comes from ACPI `_LID` through acpid (`\_SB.PCI0.SBRG.LID0`,
//! kept current by the EC's `_Q36`/`_Q37`), polled twice a second as the
//! `backlight --lid` service did before i915d owned the GPU. The backlight
//! is set through i915's own backlight device (lkpi_backlight_*), so i915's
//! idea of the brightness stays right.

use std::time::Duration;

use syscall::CallFlags;

extern "C" {
    fn lkpi_backlight_get() -> i32;
    fn lkpi_backlight_set(percent: i32) -> i32;
}

const LID: &str = "/scheme/acpi/symbols/_SB.PCI0.SBRG.LID0._LID";

/// Some(true) when open, Some(false) when closed, None without a lid.
fn lid_open() -> Option<bool> {
    let fd = libredox::Fd::open(LID, libredox::flag::O_RDWR, 0).ok()?;
    let mut buf = [b' '; 256];
    let args = b"[]";
    buf[..args.len()].copy_from_slice(args);
    let n = fd.call_rw(&mut buf, CallFlags::empty(), &[]).ok()?;
    let s = core::str::from_utf8(&buf[..n]).ok()?;
    let digits: String = s.chars().filter(|c| c.is_ascii_digit()).collect();
    Some(digits.parse::<u64>().ok()? != 0)
}

/// Start the watcher if there is both a lid and a backlight to control.
pub fn spawn_watcher() {
    if unsafe { lkpi_backlight_get() } < 0 {
        log::info!("i915d: no backlight device; lid watcher not started");
        return;
    }
    let Some(mut last) = lid_open() else {
        log::info!("i915d: no lid ({LID}); lid watcher not started");
        return;
    };
    let _ = std::thread::Builder::new().name("i915d-lid".into()).spawn(move || {
        let mut saved: Option<i32> = None;
        loop {
            std::thread::sleep(Duration::from_millis(500));
            let Some(open) = lid_open() else { continue };
            if open == last {
                continue;
            }
            last = open;
            if !open {
                let cur = unsafe { lkpi_backlight_get() };
                if cur > 0 {
                    saved = Some(cur);
                }
                let r = unsafe { lkpi_backlight_set(0) };
                log::info!("i915d: lid closed, backlight off ({r})");
            } else {
                let to = saved.take().unwrap_or(100);
                let r = unsafe { lkpi_backlight_set(to) };
                log::info!("i915d: lid open, backlight back to {to}% ({r})");
            }
        }
    });
}
