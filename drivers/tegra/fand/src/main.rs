//! fand: fan control for the Tegra194 PWM controller named by the devicetree's `pwm-fan` node.
//!
//! Register facts (Tegra186/194 PWM block): channel `n` has one control word at offset `n * 0x10`;
//! bit 31 enables the channel, bits 23:16 are the duty (0..255) and bits 12:0 the frequency divider.
//! The divider is never changed here: the frequency stays as the firmware left it, only the duty
//! moves.
//!
//! Fail-safe rules:
//! * The control word is read and logged first. The duty the firmware left is the floor: fand never
//!   drives the duty below it.
//! * Any zone over 85 C, a failed temperature read (3 in a row), a panic: duty 255.
//! * Temperature to duty follows the devicetree: thermal-zones/*/cooling-maps name a trip of the
//!   zone and a cooling state of the fan, `cooling-levels` give the duty of each state.
//! * If the PWM clock is off (so the registers must not be read), fand turns the clock on and
//!   deasserts the reset. Firmware had the fan off then (Linux idles at duty 0 as well), so the floor
//!   is 0 and the temperature rules apply from the start.
//! * Every duty change is logged, plus a heartbeat (temperatures, duty, control word read back) each 60 s.
//! * Without the BPMP thermal service the fan is left alone (firmware value).

mod tach;

use dt_interface::{DtDevice, Tree};
use std::fs;
use std::sync::atomic::{AtomicPtr, Ordering};
use std::time::Duration;

const DUTY_SHIFT: u32 = 16;
const DUTY_MASK: u32 = 0xff << DUTY_SHIFT;
const ENABLE: u32 = 1 << 31;
const OVERTEMP_MC: i32 = 85_000;

static CSR: AtomicPtr<u32> = AtomicPtr::new(std::ptr::null_mut());

/// Anti-flap: every trip falls only 5 C below its temperature (the DT's 2 C made the fan toggle every ~30 s at
/// the 50 C step), and a duty is held at least 60 s before it steps down. Over-temperature (255) is never delayed.
const MIN_HYST_MC: i32 = 5_000;
const MIN_HOLD: Duration = Duration::from_secs(60);

fn write_full_speed() {
    let p = CSR.load(Ordering::SeqCst);
    if !p.is_null() {
        unsafe {
            let v = std::ptr::read_volatile(p);
            std::ptr::write_volatile(p, (v & !DUTY_MASK) | (255 << DUTY_SHIFT) | ENABLE);
        }
    }
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn bpmp_read(path: &str) -> Option<String> {
    fs::read_to_string(format!("/scheme/bpmp/{path}")).ok()
}

fn run(daemon: daemon::Daemon) -> Result<(), String> {
    let device = DtDevice::from_env().ok_or("not started by hwd")?;
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let me = tree.find_path(&device.path).ok_or("node not found")?;

    // pwm-fan: pwms = <&pwm channel period_ns>; cooling-levels = <duty ...>.
    let fan = tree.find_path("/pwm-fan").ok_or("no pwm-fan node")?;
    let pwms = cells(&tree, fan, "pwms");
    if pwms.len() < 2 || tree.by_phandle(pwms[0]) != Some(me) {
        daemon.ready();
        return Ok(()); // this PWM block is not the fan's
    }
    let chan = pwms[1] as usize;
    let levels: Vec<u32> = cells(&tree, fan, "cooling-levels");
    let clk = cells(&tree, me, "clocks").get(1).copied();
    let rst = cells(&tree, me, "resets").get(1).copied();

    // Wait for bpmpd (thermal and clock): without it, leave the fan to the firmware.
    let mut waited = 0;
    while bpmp_read("thermal/zones").is_none() {
        if waited >= 120 {
            daemon.ready();
            return Err("bpmp thermal service never appeared; fan left as the firmware set it".into());
        }
        std::thread::sleep(Duration::from_secs(1));
        waited += 1;
    }

    // The registers may only be read with the clock on.
    let mut clock_was_off = false;
    if let Some(id) = clk {
        let state = bpmp_read(&format!("clk/{id}")).unwrap_or_default();
        log::info!("fand: pwm clock {id:#x}: {}", state.trim());
        if !state.contains("enabled=1") {
            clock_was_off = true;
            fs::write(format!("/scheme/bpmp/clk/{id}"), "enable").map_err(|e| format!("clk enable: {e}"))?;
            if let Some(r) = rst {
                fs::write(format!("/scheme/bpmp/reset/{r}"), "deassert").map_err(|e| format!("reset: {e}"))?;
            }
        }
    }

    let base = unsafe { device.map_reg(0)? };
    let csr = unsafe { (base as *mut u32).add(chan * 4) }; // 0x10 bytes per channel
    CSR.store(csr, Ordering::SeqCst);
    std::panic::set_hook(Box::new(|info| {
        write_full_speed();
        eprintln!("fand: panic, fan to full speed: {info}");
    }));

    let fw = unsafe { std::ptr::read_volatile(csr) };
    let fw_duty = ((fw & DUTY_MASK) >> DUTY_SHIFT) as u8;
    let floor = if clock_was_off || fw & ENABLE == 0 { 0 } else { fw_duty };
    log::info!(
        "fand: channel {chan}, firmware control word {fw:#010x} (enabled {}, duty {fw_duty}, divider {:#x}), floor {floor}, levels {levels:?}",
        fw & ENABLE != 0,
        fw & 0x1fff
    );
    daemon.ready();

    let set = |duty: u8| {
        let d = duty.max(floor);
        unsafe {
            let v = std::ptr::read_volatile(csr);
            std::ptr::write_volatile(csr, (v & !DUTY_MASK) | ((d as u32) << DUTY_SHIFT) | ENABLE);
        }
        d
    };
    let readback = || unsafe { std::ptr::read_volatile(csr) };

    // Tachometer (read-only): logged next to the duty. Never changes the fan; any failure just means no RPM.
    let tach = tach::Tach::open(&tree);
    let mut stalled_beats = 0u32;

    // Rules from the devicetree: thermal-zones/<z>/cooling-maps/* point at a trip of the zone and
    // name the fan's cooling state; the trip's temperature and hysteresis come from trips/*.
    let mut rules = thermal_rules(&tree, &levels);
    for r in &rules {
        log::info!(
            "fand: rule zone {} trip {} mC (hyst {} mC) -> level {} = duty {}",
            r.zone, r.temp_mc, r.hyst_mc, r.level, levels.get(r.level).copied().unwrap_or(255)
        );
    }
    if rules.is_empty() {
        log::warn!("fand: no cooling maps in the devicetree, using built-in steps 50/70 C");
        rules = vec![
            Rule { zone: 2, temp_mc: 50_000, hyst_mc: MIN_HYST_MC, level: 1, active: false },
            Rule { zone: 2, temp_mc: 70_000, hyst_mc: MIN_HYST_MC, level: 2, active: false },
        ];
    }
    if clock_was_off {
        log::info!("fand: the PWM clock was off, so the firmware had the fan off (Linux idles at duty 0 too); following the temperature rules from duty 0");
    }

    let mut cur: i32 = -1;
    let mut last_change = std::time::Instant::now() - Duration::from_secs(3600);
    let mut fails = 0;
    let mut last_beat = std::time::Instant::now() - Duration::from_secs(3600);
    loop {
        let temps = read_temps();
        let duty = match &temps {
            None => {
                fails += 1;
                if fails >= 3 { Some(255u8) } else { None }
            }
            Some(t) => {
                fails = 0;
                let max = t.iter().map(|&(_, v)| v).max().unwrap_or(0);
                if max > OVERTEMP_MC {
                    Some(255)
                } else {
                    let mut level = 0usize;
                    for r in rules.iter_mut() {
                        if let Some(&(_, v)) = t.iter().find(|&&(z, _)| z == r.zone) {
                            // Rises at the trip, falls only below trip - hysteresis.
                            if v >= r.temp_mc {
                                r.active = true;
                            } else if v <= r.temp_mc - r.hyst_mc {
                                r.active = false;
                            }
                        }
                        if r.active {
                            level = level.max(r.level);
                        }
                    }
                    let want = levels.get(level).map(|&v| v.min(255) as u8).unwrap_or(255);
                    // Minimum on-time: step down only after MIN_HOLD at the current duty (rises are immediate).
                    if cur >= 0 && (want as i32) < cur && last_change.elapsed() < MIN_HOLD {
                        Some(cur as u8)
                    } else {
                        Some(want)
                    }
                }
            }
        };
        if let Some(d) = duty {
            let applied = set(d);
            let changed = applied as i32 != cur;
            if changed || last_beat.elapsed() >= Duration::from_secs(60) {
                log::info!(
                    "fand: {} temps_mC {:?} -> duty {applied} (asked {d}, floor {floor}), control word {:#010x}",
                    if changed { "change" } else { "heartbeat" },
                    temps,
                    readback()
                );
                if let Some(t) = &tach {
                    // A changed duty needs a few seconds for the fan to settle: only the heartbeat judges a stall.
                    let r = t.read();
                    log::info!(
                        "fand: tach TACH0 {:#010x} TACH1 {:#010x} -> {} RPM at duty {applied} {}",
                        r.tach0,
                        r.tach1,
                        r.rpm.map(|v| v.to_string()).unwrap_or_else(|| "?".into()),
                        r.note
                    );
                    if !changed {
                        if applied > 0 && r.rpm == Some(0) {
                            stalled_beats += 1;
                            if stalled_beats >= 2 {
                                log::warn!("fand: duty {applied} but the tachometer reads 0 RPM for {stalled_beats} heartbeats (log only; the fan duty is not changed by this)");
                            }
                        } else {
                            stalled_beats = 0;
                        }
                    }
                }
                last_beat = std::time::Instant::now();
                if changed {
                    last_change = std::time::Instant::now();
                }
                cur = applied as i32;
            }
        } else if last_beat.elapsed() >= Duration::from_secs(60) {
            log::warn!("fand: thermal read failed ({fails}), duty unchanged, control word {:#010x}", readback());
            last_beat = std::time::Instant::now();
        }
        std::thread::sleep(Duration::from_secs(2));
    }
}

struct Rule {
    zone: u32,
    temp_mc: i32,
    hyst_mc: i32,
    level: usize,
    active: bool,
}

/// (zone, millicelsius) for every valid BPMP zone; None if any read fails.
fn read_temps() -> Option<Vec<(u32, i32)>> {
    let zones = bpmp_read("thermal/zones")?;
    let valid = zones.split("valid=").nth(1)?.trim();
    let mut out = Vec::new();
    for z in valid.split(',').filter(|s| !s.is_empty()) {
        let id: u32 = z.parse().ok()?;
        let line = bpmp_read(&format!("thermal/{z}"))?;
        let t: i32 = line.split("temp_mc=").nth(1)?.split_whitespace().next()?.parse().ok()?;
        out.push((id, t));
    }
    if out.is_empty() { None } else { Some(out) }
}

fn thermal_rules(tree: &Tree, levels: &[u32]) -> Vec<Rule> {
    let mut rules = Vec::new();
    let Some(zones) = tree.find_path("/thermal-zones") else { return rules };
    for &z in &tree.nodes[zones].children {
        if !tree.is_enabled(z) {
            continue;
        }
        let Some(&bpmp_zone) = cells(tree, z, "thermal-sensors").get(1) else { continue };
        let Some(&maps) = tree.nodes[z].children.iter().find(|&&c| tree.nodes[c].name == "cooling-maps") else { continue };
        for &m in &tree.nodes[maps].children {
            let trip = cells(tree, m, "trip").first().and_then(|&ph| tree.by_phandle(ph));
            let cd = cells(tree, m, "cooling-device");
            let (Some(trip), Some(&max_state)) = (trip, cd.get(2)) else { continue };
            let temp = tree.prop_u32(trip, "temperature");
            let hyst = tree.prop_u32(trip, "hysteresis").unwrap_or(0);
            let Some(temp) = temp else { continue };
            // cooling-device state 0 is the first cooling level; the last is "as high as possible".
            let level = if max_state == u32::MAX { levels.len().saturating_sub(1) } else { max_state as usize };
            if level == 0 {
                continue; // level 0 is duty 0 = the idle state, nothing to trigger
            }
            rules.push(Rule { zone: bpmp_zone, temp_mc: temp as i32, hyst_mc: (hyst as i32).max(MIN_HYST_MC), level, active: false });
        }
    }
    rules
}

fn main() {
    common::init();
    daemon::Daemon::new(|d| {
        common::setup_logging("misc", "tegra", "fand", common::output_level(), common::file_level());
        if let Err(e) = run(d) {
            log::error!("fand: {e}");
            write_full_speed();
            std::process::exit(1);
        }
        std::process::exit(0);
    });
}
