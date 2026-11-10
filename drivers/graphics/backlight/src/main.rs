//! Panel backlight brightness on Intel Haswell ULT graphics (Surface Pro 3).
//!
//! `backlight`        print the level in percent
//! `backlight 40`     set 40 %
//! `backlight +10`    / `-10` step up or down
//! `backlight raw`    print the PWM registers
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
