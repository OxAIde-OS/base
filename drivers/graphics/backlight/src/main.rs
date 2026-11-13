//! Panel backlight brightness on Intel Haswell ULT graphics (Surface Pro 3).
//!
//! `backlight`        print the level in percent
//! `backlight 40`     set 40 %
//! `backlight +10`    / `-10` step up or down
//! `backlight raw`    print the PWM registers
//! `backlight --lid`  daemon: backlight off while the Type Cover is closed
//!                    (ACPI \_SB.PCI0.SBRG.LID0._LID, kept current by
//!                    acpid's EC event polling), restored when opened
//!
//! On the SP3 the panel follows the CPU-side PWM, BLC_PWM_CPU_CTL (MMIO
//! 0x48254): period in the high half, duty cycle in the low half (tested
//! on the device; the PCH register BLC_PWM_PCH_CTL2 has the same layout
//! and value but no visible effect). Offsets from Intel's public Haswell
//! PRM; firmware leaves period 0x3a9 and duty 100 %.

use std::path::Path;

use common::MemoryType;
use pcid_interface::{PciBar, PciFunctionHandle};

const GPU: &str = "0000--00--02.0";
const BLC_PWM_PCH_CTL1: usize = 0xC8250;
const BLC_PWM_PCH_CTL2: usize = 0xC8254;
const BLC_PWM_CPU_CTL2: usize = 0x48250;
const BLC_PWM_CPU_CTL: usize = 0x48254;
/// Never go fully dark by accident.
const MIN_PERCENT: u32 = 5;

struct Regs {
    ptr: *mut u8,
    len: usize,
}

impl Regs {
    fn read(&self, off: usize) -> u32 {
        assert!(off + 4 <= self.len);
        unsafe { core::ptr::read_volatile(self.ptr.add(off) as *const u32) }
    }
    fn write(&self, off: usize, v: u32) {
        assert!(off + 4 <= self.len);
        unsafe { core::ptr::write_volatile(self.ptr.add(off) as *mut u32, v) }
    }
}

fn percent(reg: u32) -> u32 {
    let period = reg >> 16;
    let duty = reg & 0xffff;
    if period == 0 {
        return 0;
    }
    (duty * 100 + period / 2) / period
}

fn main() {
    common::init();
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // --pch: use the PCH PWM register instead (diagnostics).
    let reg = if args.first().map(String::as_str) == Some("--pch") {
        args.remove(0);
        BLC_PWM_PCH_CTL2
    } else {
        BLC_PWM_CPU_CTL
    };
    let arg = args.first().cloned();
    if arg.as_deref() == Some("--lid") {
        // Opens the GPU only when the lid changes: pcid gives a device's
        // channel to one client at a time, and a permanent holder would
        // make every `backlight N` fail with ENOLCK.
        watch_lid(reg);
    }

    let mut handle = match PciFunctionHandle::connect_by_path(&Path::new("/scheme/pci").join(GPU)) {
        Ok(h) => h,
        Err(err) => {
            eprintln!("backlight: cannot open the GPU ({GPU}): {err}");
            std::process::exit(1);
        }
    };
    let func = handle.config().func;
    let id = &func.full_device_id;
    if id.vendor_id != 0x8086 {
        eprintln!("backlight: {GPU} is not Intel graphics");
        std::process::exit(1);
    }
    if matches!(func.bars[0], PciBar::None | PciBar::Port(_)) {
        eprintln!("backlight: BAR0 is not a memory BAR");
        std::process::exit(1);
    }
    let bar = unsafe { handle.map_bar(0, MemoryType::Uncacheable) };
    let regs = Regs {
        ptr: bar.ptr.as_ptr(),
        len: bar.bar_size,
    };

    let ctl2 = regs.read(reg);
    let period = ctl2 >> 16;
    let current = percent(ctl2);

    let target = match arg.as_deref() {
        None => {
            println!("{current}");
            return;
        }
        Some("lid") => {
            match lid_open() {
                Some(true) => println!("open"),
                Some(false) => println!("closed"),
                None => println!("unknown"),
            }
            return;
        }
        Some("raw") => {
            for (name, off) in [
                ("BLC_PWM_PCH_CTL1", BLC_PWM_PCH_CTL1),
                ("BLC_PWM_PCH_CTL2", BLC_PWM_PCH_CTL2),
                ("BLC_PWM_CPU_CTL2", BLC_PWM_CPU_CTL2),
                ("BLC_PWM_CPU_CTL", BLC_PWM_CPU_CTL),
            ] {
                println!("{name:17} {off:#07x} = {:#010x}", regs.read(off));
            }
            return;
        }
        Some(s) => {
            let (rel, num) = match s.as_bytes().first() {
                Some(b'+') => (1i64, &s[1..]),
                Some(b'-') => (-1i64, &s[1..]),
                _ => (0, s),
            };
            let Ok(n) = num.trim_end_matches('%').parse::<i64>() else {
                eprintln!("usage: backlight [PERCENT | +N | -N | raw]");
                std::process::exit(2);
            };
            let t = if rel == 0 { n } else { i64::from(current) + rel * n };
            t.clamp(i64::from(MIN_PERCENT), 100) as u32
        }
    };

    if period == 0 {
        eprintln!("backlight: PWM period is 0 (backlight not set up by firmware)");
        std::process::exit(1);
    }
    let duty = (period * target + 50) / 100;
    regs.write(reg, (period << 16) | duty);
    println!("{}", percent(regs.read(reg)));
}

/// `_LID` via acpid: Some(true) when open, Some(false) when closed.
fn lid_open() -> Option<bool> {
    use syscall::CallFlags;
    let fd = libredox::Fd::open(
        "/scheme/acpi/symbols/_SB.PCI0.SBRG.LID0._LID",
        libredox::flag::O_RDWR,
        0,
    )
    .ok()?;
    let mut buf = [0u8; 256];
    let args = b"[]";
    buf[..args.len()].copy_from_slice(args);
    // acpid parses the RON argument list from the whole payload; pad with
    // spaces so trailing bytes are whitespace.
    for b in buf[args.len()..].iter_mut() {
        *b = b' ';
    }
    let n = fd.call_rw(&mut buf, CallFlags::empty(), &[]).ok()?;
    let s = core::str::from_utf8(&buf[..n]).ok()?;
    let digits: String = s.chars().filter(|c| c.is_ascii_digit()).collect();
    Some(digits.parse::<u64>().ok()? != 0)
}

/// Open the GPU's register BAR, run `f`, and release the GPU again.
fn with_regs<T>(f: impl FnOnce(&Regs) -> T) -> Result<T, String> {
    let mut handle = PciFunctionHandle::connect_by_path(&Path::new("/scheme/pci").join(GPU))
        .map_err(|e| format!("cannot open the GPU ({GPU}): {e}"))?;
    let func = handle.config().func;
    if func.full_device_id.vendor_id != 0x8086
        || matches!(func.bars[0], PciBar::None | PciBar::Port(_))
    {
        return Err(format!("{GPU} is not Intel graphics with a memory BAR0"));
    }
    let bar = unsafe { handle.map_bar(0, MemoryType::Uncacheable) };
    let regs = Regs {
        ptr: bar.ptr.as_ptr(),
        len: bar.bar_size,
    };
    Ok(f(&regs))
}

fn watch_lid(reg: usize) -> ! {
    let mut saved: Option<u32> = None;
    let mut last: Option<bool> = None;
    loop {
        if let Some(open) = lid_open() {
            if last.is_some() && last != Some(open) {
                let r = with_regs(|regs| {
                    let cur = regs.read(reg);
                    if !open {
                        saved = Some(cur);
                        regs.write(reg, cur & 0xffff_0000); // duty 0: backlight off
                        "lid closed, backlight off".to_string()
                    } else if let Some(v) = saved.take() {
                        regs.write(reg, v);
                        format!("lid open, backlight restored to {}%", percent(v))
                    } else {
                        "lid open".to_string()
                    }
                });
                match r {
                    Ok(msg) => println!("backlight: {msg}"),
                    // ENOLCK: a GPU driver (i915d) owns the device, and it
                    // turns the backlight off on lid close itself.
                    Err(err) if err.contains("os error 37") => {
                        println!("backlight: the GPU's driver owns the backlight and handles the lid; exiting");
                        std::process::exit(0);
                    }
                    Err(err) => eprintln!("backlight: {err}"),
                }
            }
            last = Some(open);
        } else if last.is_none() {
            eprintln!("backlight: cannot read the lid state from acpid");
            last = Some(true);
        }
        std::thread::sleep(std::time::Duration::from_millis(500));
    }
}
