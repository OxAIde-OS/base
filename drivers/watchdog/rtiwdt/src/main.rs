//! `rtiwdt`: TI K3 RTI digital windowed watchdog (`ti,j7-rti-wdt`, J721E main RTI0/RTI1).
//!
//! Register offsets, key values and the preload formula were checked against U-Boot's
//! `drivers/watchdog/rti_wdt.c` (GPL-2.0+, facts only; U-Boot itself arms with reaction NMI,
//! 50 % window and relies on an R5F firmware to turn the NMI into a reset).
//! Registers (32-bit): `0x90` DWDCTRL (write `0xA98559DA` to
//! enable, it cannot be disabled again), `0x94` DWDPRLD (preload, counter ticks = value << 13),
//! `0x98` WDSTATUS, `0x9c` WDKEY (write `0xE51A` then `0xA35C` to service), `0xa0` DWDCNTR,
//! `0xa4` WWDRXNCTRL (reaction: `0x5` reset, anything else NMI), `0xa8` WWDSIZECTRL (window:
//! `0x5` = 100 %, `0x50` 50 %, `0x500` 25 %, ...).
//!
//! On the AI-64 an RTI expiry does not reset the board (measured), so the default mode is `r5`: a
//! heartbeat to the Cortex-R5F listener (`tools/ai64-r5-reset`), which sends TISCI SYS_RESET when the
//! counter stops. The RTI code is kept (`mode=rti`) but is off unless asked for.
//!
//! Never armed by default. The daemon reads `/etc/rtiwdt.conf` (`key=value` lines):
//! `arm=<unit address, e.g. 2200000>` (or `all`) selects the hwd instance that runs the watchdog
//! (hwd starts one per RTI node); `mode=r5|rti` (default r5); `timeout=<s>` (default 60);
//! r5 mode: `r5_btcm=<hex system address of the R5F BTCM>` (default 0x5e10000, R5F address 0x41010000
//! with loczrama = 1); rti mode: `reaction=reset|nmi` (default reset), `window=100|50|25` (default 100).
//! Without `arm=` it only logs and exits. r5 mode does nothing (and exits) if the listener's mailbox magic is
//! absent, so Debian/U-Boot-only boots and boots without the R5F program are never at risk.
//! After arming, it is petted every few seconds until `/tmp/rtiwdt-stop` appears (then it stops, so
//! the expiry can be tested) or the daemon dies.
//!
//! The functional clock and power domain come from the DT (`power-domains`, `clocks`,
//! `assigned-clocks`/`assigned-clock-parents`) through `tiscid`.

use std::fs::OpenOptions;
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};
use std::{ptr, thread};

use dt_interface::{DtDevice, Tree};

const DWDCTRL: usize = 0x90;
const DWDPRLD: usize = 0x94;
const WDSTATUS: usize = 0x98;
const WDKEY: usize = 0x9c;
const DWDCNTR: usize = 0xa0;
const WWDRXNCTRL: usize = 0xa4;
const WWDSIZECTRL: usize = 0xa8;

const ENABLE_MAGIC: u32 = 0xA985_59DA;
const KEY1: u32 = 0xE51A;
const KEY2: u32 = 0xA35C;
const PRELOAD_SHIFT: u32 = 13;
const PRELOAD_MAX: u64 = 0xfff;
const REACTION_RESET: u32 = 0x5;
const REACTION_NMI: u32 = 0xa;

// R5F listener mailbox (tools/ai64-r5-reset), words in the BTCM
const R5_BTCM: u64 = 0x5e1_0000;
const MB_MAGIC: usize = 0;
const MB_MAGIC_VAL: u32 = 0x0A64_0001;
const MB_WD_ARM: usize = 32;
const MB_WD_COUNT: usize = 33;
const MB_WD_TIMEOUT: usize = 34;
const MB_WD_STATE: usize = 35;
const MB_WD_SINCE: usize = 36;
const MB_WD_FIRES: usize = 37;
const WD_MAGIC: u32 = 0x5744_4F47;

const CONF: &str = "/etc/rtiwdt.conf";
const STOP_FLAG: &str = "/tmp/rtiwdt-stop";

struct Rti(*mut u8);

impl Rti {
    fn rd(&self, off: usize) -> u32 {
        unsafe { ptr::read_volatile(self.0.add(off) as *const u32) }
    }
    fn wr(&self, off: usize, v: u32) {
        unsafe { ptr::write_volatile(self.0.add(off) as *mut u32, v) }
    }
    fn pet(&self) {
        self.wr(WDKEY, KEY1);
        self.wr(WDKEY, KEY2);
    }
    fn dump(&self, what: &str) {
        log::info!(
            "rtiwdt: {what}: DWDCTRL={:#x} DWDPRLD={:#x} WDSTATUS={:#x} DWDCNTR={:#x} WWDRXNCTRL={:#x} WWDSIZECTRL={:#x}",
            self.rd(DWDCTRL),
            self.rd(DWDPRLD),
            self.rd(WDSTATUS),
            self.rd(DWDCNTR),
            self.rd(WWDRXNCTRL),
            self.rd(WWDSIZECTRL)
        );
    }
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn put(path: &str, cmd: &str) -> Result<(), String> {
    let mut f = OpenOptions::new().write(true).open(path).map_err(|e| format!("{path}: {e}"))?;
    f.write_all(cmd.as_bytes()).map_err(|e| format!("{path} <- {cmd}: {e}"))
}

fn wait_tisci() -> Result<(), String> {
    let start = Instant::now();
    while !Path::new("/scheme/tisci/version").exists() {
        if start.elapsed() > Duration::from_secs(10) {
            return Err("no /scheme/tisci".into());
        }
        thread::sleep(Duration::from_millis(50));
    }
    Ok(())
}

/// Power domain on, functional clock parented as the DT assigns and enabled. Returns the clock rate in Hz.
fn power_and_clock(device: &DtDevice) -> Result<u64, String> {
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let node = tree.find_path(&device.path).ok_or("node not found")?;
    let pd = cells(&tree, node, "power-domains");
    let clocks = cells(&tree, node, "clocks");
    let (&dev, &clk) = (pd.get(1).ok_or("no power-domains")?, clocks.get(2).ok_or("no clocks")?);
    let clk_dev = *clocks.get(1).ok_or("no clocks")?;
    wait_tisci()?;
    put(&format!("/scheme/tisci/dev/{dev}"), "on")?;
    let assigned = cells(&tree, node, "assigned-clocks");
    let parents = cells(&tree, node, "assigned-clock-parents");
    if assigned.get(2) == Some(&clk) && assigned.get(1) == Some(&clk_dev) {
        if let Some(&p) = parents.get(2) {
            put(&format!("/scheme/tisci/clk/{clk_dev}/{clk}"), &format!("parent {p}"))?;
        }
    }
    put(&format!("/scheme/tisci/clk/{clk_dev}/{clk}"), "enable")?;
    let st = std::fs::read_to_string(format!("/scheme/tisci/dev/{dev}")).unwrap_or_default();
    let cs = std::fs::read_to_string(format!("/scheme/tisci/clk/{clk_dev}/{clk}")).map_err(|e| format!("clk state: {e}"))?;
    log::info!("rtiwdt: TI-SCI dev {dev}: {}; clk {clk_dev}/{clk}: {}", st.trim(), cs.trim());
    let rate = cs
        .split_whitespace()
        .find_map(|w| w.strip_prefix("rate="))
        .and_then(|r| r.parse::<u64>().ok())
        .ok_or("no clock rate")?;
    Ok(rate)
}

struct Conf {
    arm: String,
    rti: bool,
    r5_btcm: u64,
    timeout: u64,
    reaction: u32,
    window: u32,
}

fn read_conf() -> Conf {
    let mut c = Conf { arm: String::new(), rti: false, r5_btcm: R5_BTCM, timeout: 60, reaction: REACTION_RESET, window: 0x5 };
    let Ok(text) = std::fs::read_to_string(CONF) else { return c };
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else { continue };
        let v = v.trim();
        match k.trim() {
            "arm" => c.arm = v.to_string(),
            "mode" => c.rti = v == "rti",
            "r5_btcm" => c.r5_btcm = u64::from_str_radix(v.trim_start_matches("0x"), 16).unwrap_or(c.r5_btcm),
            "timeout" => c.timeout = v.parse().unwrap_or(c.timeout),
            "reaction" => c.reaction = if v == "nmi" { REACTION_NMI } else { REACTION_RESET },
            "window" => {
                c.window = match v {
                    "50" => 0x50,
                    "25" => 0x500,
                    _ => 0x5,
                }
            }
            _ => {}
        }
    }
    c
}

/// Tell hwd we are up without panicking when nobody listens (started by hand, or hwd gone).
fn ready(d: daemon::Daemon) {
    use std::os::fd::FromRawFd;
    let mut f = unsafe { std::fs::File::from_raw_fd(d.into_raw_fd()) };
    let _ = f.write_all(&[0]);
}

fn run_r5(conf: &Conf, d: daemon::Daemon) -> ! {
    let base = match unsafe {
        common::physmap(conf.r5_btcm as usize, 0x1000, common::Prot::RW, common::MemoryType::DeviceMemory)
    } {
        Ok(p) => p as *mut u8,
        Err(e) => {
            log::error!("rtiwdt: physmap {:#x}: {e}", conf.r5_btcm);
            ready(d);
            std::process::exit(1);
        }
    };
    let rd = |i: usize| unsafe { ptr::read_volatile(base.add(i * 4) as *const u32) };
    let wr = |i: usize, v: u32| unsafe { ptr::write_volatile(base.add(i * 4) as *mut u32, v) };
    let magic = rd(MB_MAGIC);
    if magic != MB_MAGIC_VAL {
        log::warn!("rtiwdt: no R5F listener at {:#x} (mailbox word 0 = {magic:#x}); not arming", conf.r5_btcm);
        ready(d);
        std::process::exit(0);
    }
    let timeout = conf.timeout.clamp(10, 3600) as u32;
    let mut count = rd(MB_WD_COUNT).wrapping_add(1);
    wr(MB_WD_TIMEOUT, timeout);
    wr(MB_WD_COUNT, count);
    wr(MB_WD_ARM, WD_MAGIC);
    let start = Instant::now();
    while rd(MB_WD_STATE) != 1 && start.elapsed() < Duration::from_secs(3) {
        thread::sleep(Duration::from_millis(50));
    }
    log::info!(
        "rtiwdt: R5F heartbeat armed: timeout {timeout} s, listener state {} (1 = armed), since {}",
        rd(MB_WD_STATE),
        rd(MB_WD_SINCE)
    );
    ready(d);
    let interval = Duration::from_secs((timeout as u64 / 6).clamp(1, 5));
    let mut stopped = false;
    loop {
        thread::sleep(interval);
        if Path::new(STOP_FLAG).exists() {
            if !stopped {
                log::warn!("rtiwdt: {STOP_FLAG} present: heartbeat stopped; the R5F should reset the board in about {timeout} s");
                stopped = true;
            }
            log::info!("rtiwdt: stopped: listener state {:#x}, since {} half s, fires {}", rd(MB_WD_STATE), rd(MB_WD_SINCE), rd(MB_WD_FIRES));
            continue;
        }
        count = count.wrapping_add(1);
        wr(MB_WD_COUNT, count);
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("misc", "watchdog", "rtiwdt", common::output_level(), common::file_level());
    let device = DtDevice::from_env().expect("rtiwdt: no HWD_DT_PATH");
    let unit = device.path.rsplit_once('@').map(|(_, u)| u.to_string()).unwrap_or_default();
    let conf = read_conf();
    let armed = conf.arm == "all" || (!unit.is_empty() && conf.arm == unit);
    log::info!("rtiwdt: {} (arm in {CONF}: {:?}) -> {}", device.path, conf.arm, if armed { "arming" } else { "not armed" });
    if !armed {
        ready(daemon);
        std::process::exit(0);
    }
    if !conf.rti {
        run_r5(&conf, daemon);
    }
    let rate = match power_and_clock(&device) {
        Ok(r) if r > 0 => r,
        other => {
            log::error!("rtiwdt: clock: {other:?}; not arming");
            ready(daemon);
            std::process::exit(1);
        }
    };
    let preload = (conf.timeout * rate) >> PRELOAD_SHIFT;
    if preload == 0 || preload > PRELOAD_MAX {
        log::error!("rtiwdt: timeout {} s at {rate} Hz gives preload {preload} (max {PRELOAD_MAX}); not arming", conf.timeout);
        ready(daemon);
        std::process::exit(1);
    }
    let rti = match unsafe { device.map_reg(0) } {
        Ok(b) => Rti(b),
        Err(e) => {
            log::error!("rtiwdt: {e}");
            ready(daemon);
            std::process::exit(1);
        }
    };
    rti.dump("before");
    if rti.rd(DWDCTRL) == ENABLE_MAGIC {
        // Already running (firmware): the preload cannot be changed, only serviced.
        log::warn!("rtiwdt: already enabled by firmware; keeping its configuration");
    } else {
        rti.wr(WWDSIZECTRL, conf.window);
        rti.wr(WWDRXNCTRL, conf.reaction);
        rti.wr(DWDPRLD, preload as u32);
        let _ = rti.rd(WWDSIZECTRL);
        rti.wr(DWDCTRL, ENABLE_MAGIC);
    }
    rti.pet();
    rti.dump("armed");
    log::info!(
        "rtiwdt: armed: clock {rate} Hz, timeout {} s (preload {preload}), window {:#x}, reaction {}",
        conf.timeout,
        conf.window,
        if conf.reaction == REACTION_RESET { "reset" } else { "nmi" }
    );
    ready(daemon);

    let interval = Duration::from_secs((conf.timeout / 6).max(1));
    loop {
        thread::sleep(interval);
        if Path::new(STOP_FLAG).exists() {
            log::warn!("rtiwdt: {STOP_FLAG} present: no longer petting; expiry in <= {} s", conf.timeout);
            rti.dump("stopped");
            loop {
                thread::sleep(Duration::from_secs(5));
                rti.dump("counting");
            }
        }
        rti.pet();
    }
}

fn main() {
    common::init();
    if std::env::var_os("INIT_NOTIFY").is_some() {
        daemon::Daemon::new(daemon);
    } else {
        // started by hand: no notify pipe
        daemon::Daemon::new_unsupervised(daemon);
    }
}
