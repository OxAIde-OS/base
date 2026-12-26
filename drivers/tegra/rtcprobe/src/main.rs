//! rtcprobe: read-only look at the Tegra194 SoC RTC block (`rtc@c2a0000`, `nvidia,tegra20-rtc`, clock CLK_32K = 289).
//!
//! The live firmware devicetree may not carry the node; the L4T devicetree of the Xavier NX module (p3668) does, so
//! on that board the address is taken from there. The battery-backed clock is the PMIC RTC (max20024 on the BPMP I2C
//! bus 5), which needs the BPMP I2C service and is not read here.
//!
//! Layout used (Tegra20-family RTC block, assumed until the raw dump confirms it): 0x04 busy flag, 0x08 seconds,
//! 0x0c shadow seconds (latched when the milliseconds are read), 0x10 milliseconds, 0x14 alarm0 seconds,
//! 0x28 interrupt mask, 0x2c interrupt status. The probe dumps the first 0x40 bytes raw and prints the decoded
//! time next to it; it writes nothing (the clock is turned on through the BPMP only if it was off).
//!
//! Usage: rtcprobe          (needs /scheme/bpmp for the clock and physical@dev for the registers)

use dt_interface::Tree;
use std::fs;

const BASE: usize = 0x0c2a_0000;
const CLK_32K: u32 = 289;

fn main() {
    common::init();
    let dtb = match dt_interface::read_dtb() {
        Ok(d) => d,
        Err(e) => return eprintln!("rtcprobe: devicetree: {e}"),
    };
    let tree = match Tree::parse(&dtb) {
        Ok(t) => t,
        Err(e) => return eprintln!("rtcprobe: devicetree: {e}"),
    };
    let from_dt = tree
        .find_path("/rtc@c2a0000")
        .filter(|&n| tree.strings(n, "compatible").iter().any(|c| *c == "nvidia,tegra20-rtc"));
    let board = tree.strings(0, "compatible");
    let (base, clk) = match from_dt {
        Some(n) => {
            let regs = tree.regs(n);
            let clk = tree
                .prop(n, "clocks")
                .and_then(|v| v.chunks_exact(4).nth(1).map(|c| u32::from_be_bytes(c.try_into().unwrap())))
                .unwrap_or(CLK_32K);
            (regs.first().map(|r| r.0 as usize).unwrap_or(BASE), clk)
        }
        None if board.iter().any(|c| c.contains("p3668")) => (BASE, CLK_32K),
        None => return println!("rtcprobe: no SoC RTC node and not a p3668 board ({board:?}); nothing to read"),
    };
    println!("rtcprobe: RTC at {base:#x}, clock {clk}");

    let state = fs::read_to_string(format!("/scheme/bpmp/clk/{clk}")).unwrap_or_default();
    println!("rtcprobe: clock {clk}: {}", state.trim());
    if !state.contains("enabled=1") {
        match fs::write(format!("/scheme/bpmp/clk/{clk}"), "enable") {
            Ok(()) => println!("rtcprobe: clock was off, enabled it"),
            Err(e) => return eprintln!("rtcprobe: cannot enable the clock ({e}); not reading an unclocked block"),
        }
    }

    let regs = match unsafe { common::physmap(base, 0x1000, common::Prot::RO, common::MemoryType::DeviceMemory) } {
        Ok(p) => p as *const u32,
        Err(e) => return eprintln!("rtcprobe: physmap {base:#x}: {e}"),
    };
    let rd = |off: usize| unsafe { std::ptr::read_volatile(regs.add(off / 4)) };
    for off in (0..0x40).step_by(4) {
        println!("rtcprobe: [{off:#04x}] = {:#010x}", rd(off));
    }
    // Milliseconds first: reading them latches the seconds into the shadow register.
    let busy = rd(0x04);
    let ms = rd(0x10);
    let sec_shadow = rd(0x0c);
    let sec = rd(0x08);
    println!(
        "rtcprobe: busy {busy:#x}, seconds {sec}, shadow seconds {sec_shadow}, ms {ms} -> {} (UTC, if the layout above is right)",
        utc(u64::from(sec_shadow))
    );
    if sec_shadow == 0 && sec == 0 {
        println!("rtcprobe: the counter is 0: the RTC was never set (or lost its state), time unknown");
    }

    // The battery-backed PMIC RTC: read-only through bpmpd (MRQ_I2C, registers read as they stand, NOT latched).
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    match fs::read_to_string("/scheme/bpmp/pmic-rtc") {
        Ok(t) => {
            for l in t.lines() {
                println!("rtcprobe: pmic-rtc: {l}");
            }
        }
        Err(e) => println!("rtcprobe: pmic-rtc: cannot read /scheme/bpmp/pmic-rtc: {e} (see the bpmpd log for the BPMP error)"),
    }
    println!("rtcprobe: system clock now {} (UTC; Redox time, not set from any RTC)", utc(now));
}

/// seconds since 1970 as `YYYY-MM-DD hh:mm:ss`.
fn utc(t: u64) -> String {
    let (days, rem) = (t / 86400, t % 86400);
    // civil-from-days (Howard Hinnant's algorithm)
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}", rem / 3600, rem % 3600 / 60, rem % 60)
}

#[cfg(test)]
mod tests {
    #[test]
    fn utc_known_values() {
        assert_eq!(super::utc(0), "1970-01-01 00:00:00");
        assert_eq!(super::utc(1_766_707_200), "2025-12-26 00:00:00");
        assert_eq!(super::utc(1_709_164_799), "2024-02-28 23:59:59");
    }
}
