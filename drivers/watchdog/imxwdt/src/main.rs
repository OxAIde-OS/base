//! `imxwdt`: Freescale/NXP LS1046A WDOG1 (`fsl,ls1046a-wdt`, `fsl,imx21-wdt`)
//! hardware watchdog petting daemon.
//!
//! Register layout (16-bit big-endian, NXP QorIQ LS1046A RM / FreeBSD
//! `sys/arm/freescale/imx/imx_wdog.c`, BSD-2-Clause):
//! - `0x00` `WCR`: Control register (`WDE` = bit 2 enable, `WT` = bits 15:8 timeout in 0.5 s units).
//! - `0x02` `WSR`: Service register (write `0x5555`, then `0xAAAA` to kick).
//! - `0x04` `WRSR`: Reset Status Register (`TOUT` = bit 1 last reset was watchdog timeout).
//!
//! If firmware (U-Boot) enabled `WDOG1` before booting a `TEST` image, `imxwdt`
//! pets it every 10 s for up to `CONFIRM_DEADLINE` (90 s) waiting for
//! `/tmp/ab-healthy` (created by `90_ab-confirm.service` once `eth0` has IPv4 and
//! `sshd` is running). Once confirmed, it keeps petting indefinitely so runtime
//! wedges also trigger a hardware reset. If unconfirmed at the deadline, it
//! stops petting so `WDOG1` resets back into U-Boot for automatic A/B fallback.

use std::path::Path;
use std::time::{Duration, Instant};
use std::{process, ptr, thread};

use dt_interface::DtDevice;

const WDOG_WCR: usize = 0x00;
const WDOG_WSR: usize = 0x02;
const WDOG_WRSR: usize = 0x04;

const WCR_WDE: u16 = 1 << 2;
const WCR_WDA: u16 = 1 << 5;
const WCR_SRS: u16 = 1 << 4;
const WRSR_TOUT: u16 = 1 << 1;
const WSR_SEQ1: u16 = 0x5555;
const WSR_SEQ2: u16 = 0xAAAA;

const PET_INTERVAL: Duration = Duration::from_secs(10);
const CONFIRM_DEADLINE: Duration = Duration::from_secs(90);
const HEALTHY_FLAG: &str = "/tmp/ab-healthy";

#[inline]
unsafe fn rd_be16(base: *mut u8, off: usize) -> u16 {
    u16::from_be(unsafe { ptr::read_volatile(base.add(off) as *const u16) })
}

#[inline]
unsafe fn wr_be16(base: *mut u8, off: usize, val: u16) {
    unsafe { ptr::write_volatile(base.add(off) as *mut u16, val.to_be()) };
}

#[inline]
unsafe fn pet(base: *mut u8) {
    unsafe {
        wr_be16(base, WDOG_WSR, WSR_SEQ1);
        wr_be16(base, WDOG_WSR, WSR_SEQ2);
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging(
        "misc",
        "watchdog",
        "imxwdt",
        common::output_level(),
        common::file_level(),
    );

    let device = DtDevice::from_env().expect("imxwdt: no HWD_DT_PATH");
    let base = unsafe { device.map_reg(0) }.expect("imxwdt: failed to map WDOG1");

    let wcr = unsafe { rd_be16(base, WDOG_WCR) };
    let wrsr = unsafe { rd_be16(base, WDOG_WRSR) };
    let enabled = (wcr & WCR_WDE) != 0;
    let tout_reset = (wrsr & WRSR_TOUT) != 0;
    let timeout_half_s = (wcr >> 8) + 1;
    log::info!(
        "imxwdt: {} WCR={wcr:#06x} WRSR={wrsr:#06x} (enabled={enabled}, timeout={}s, prev_tout_reset={tout_reset})",
        device.path,
        f32::from(timeout_half_s) * 0.5
    );

    daemon.ready();

    if !enabled {
        // Firmware did not arm the watchdog (normal GOOD boot, or `--arm`): arm it ourselves (128 s) so that a hung
        // boot or shutdown/reboot resets the board instead of needing a power cycle.
        log::info!("imxwdt: WDOG1 not enabled by firmware; arming 128 s");
        unsafe {
            wr_be16(base, WDOG_WCR, 0xFF00 | WCR_WDE | WCR_SRS | WCR_WDA);
            pet(base);
        }
    }

    // Immediate first pet so the full hardware window covers service startup.
    unsafe { pet(base) };
    let start = Instant::now();
    let mut confirmed = false;

    loop {
        thread::sleep(PET_INTERVAL);
        if !confirmed {
            if Path::new(HEALTHY_FLAG).exists() {
                confirmed = true;
                log::info!(
                    "imxwdt: {HEALTHY_FLAG} seen after {:.1}s; petting indefinitely",
                    start.elapsed().as_secs_f32()
                );
            } else if start.elapsed() >= CONFIRM_DEADLINE {
                log::warn!(
                    "imxwdt: {HEALTHY_FLAG} missing after {:.1}s; stopping watchdog petting to trigger reset",
                    start.elapsed().as_secs_f32()
                );
                process::exit(1);
            }
        }
        unsafe { pet(base) };
    }
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
