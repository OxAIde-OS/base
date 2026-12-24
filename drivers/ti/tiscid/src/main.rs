//! tiscid: scheme `tisci`, the TI K3 System Firmware (DMSC) client. Started by
//! hwd for the `ti,k2g-sci` node. Powers peripherals and sets clocks over the
//! Secure Proxy mailbox, as the Linux `ti,sci-pm-domain` / `ti,k2g-sci-clk`
//! drivers do for their consumers (ids are the SoC's TI-SCI device and clock
//! ids, as in `power-domains = <&k3_pds 289 ..>` and `clocks = <&k3_clks 289 15>`).
//!
//! | path               | read                                              | write (root)                                        |
//! |--------------------|---------------------------------------------------|-----------------------------------------------------|
//! | `version`          | firmware description and ABI                      | -                                                   |
//! | `dev/<id>`         | `programmed=<0 auto-off/1 retention/2 on> hw=<0 off/1 on/2 trans>` | `on`, `off`, `retention`           |
//! | `host`             | `host=<TI-SCI host id of this client>`            | -                                                   |
//! | `rm/<dev>/<subtype>` | `start=<first> num=<count>` (Resource Manager range of the device's subtype assigned to this host; read-only) | - |
//! | `ring/<idx>`       | write-only (root): `cfg addr=<hex> count=<n> mode=<0 ring> size=<enc>` or `free`  (RM_RING_CFG, nav 0xeb) | |
//! | `tchan/<idx>`, `rchan/<idx>`, `flow/<idx>` | write-only (root): UDMAP channel / flow config, see `command()`  (nav 0xec) | |
//! | `psil`             | write-only (root): `pair src=<hex> dst=<hex>` / `unpair ...`  (nav 0xe8) | |
//! | `irq`              | write-only (root): `set\|release src=<dev> idx=<n> [dst=<dev> host=<n> ia=<dev> vint=<n> event=<n> bit=<n>]`; the keys given are the valid bits (RM_IRQ_SET) | |
//! | `clk/<dev>/<clk>`  | `rate=<Hz> programmed=<s> current=<s> parent=<id>` | `enable`, `disable`, `rate <Hz>`, `parent <id>`    |

use dt_interface::{DtDevice, Tree};
use redox_scheme::scheme::{register_sync_scheme, SchemeSync};
use redox_scheme::{CallerCtx, OpenResult, Socket};
use scheme_utils::{Blocking, FpathWriter, HandleMap};
use syscall::data::Stat;
use syscall::schemev2::NewFdFlags;
use syscall::{Error, Result, EACCES, EBADF, EINVAL, EIO, ENOENT, ETIMEDOUT, MODE_FILE};

mod ipc;

use ipc::Sci;

#[derive(Clone, Copy)]
enum Kind {
    Version,
    Host,
    Rm(u32, u32),
    Ring(u32),
    Fwl(u32, u32),
    FwlScan,
    Tchan(u32),
    Rchan(u32),
    Flow(u32),
    Psil,
    Irq,
    Dev(u32),
    Clk(u32, u32),
}

enum Handle {
    Root,
    Node(Kind, Vec<u8>, usize),
}

struct SciScheme {
    sci: Sci,
    handles: HandleMap<Handle>,
}

fn map_err(e: ipc::Error) -> Error {
    log::warn!("tiscid: {e}");
    match e {
        ipc::Error::Timeout => Error::new(ETIMEDOUT),
        ipc::Error::Nack => Error::new(EINVAL),
        _ => Error::new(EIO),
    }
}

/// J721E MCU NAVSS TI-SCI device ids: the NAVSS itself (PSI-L config proxy), the UDMAP and the ringacc.
const NAV_NAVSS: u32 = 0xe8;
const NAV_UDMAP: u32 = 0xec;
const NAV_RINGACC: u32 = 0xeb;

/// The words of `cmd` after the verb.
fn words_after(cmd: &str) -> impl Iterator<Item = &str> {
    cmd.split_whitespace().skip(1)
}

/// `key=value` words (values decimal or 0x hex).
struct KeyVals(Vec<(String, u64)>);

impl KeyVals {
    fn parse<'a>(words: impl Iterator<Item = &'a str>) -> Result<Self> {
        let mut v = Vec::new();
        for w in words {
            let (k, val) = w.split_once('=').ok_or(Error::new(EINVAL))?;
            let n = match val.strip_prefix("0x") {
                Some(h) => u64::from_str_radix(h, 16).ok(),
                None => val.parse().ok(),
            }
            .ok_or(Error::new(EINVAL))?;
            v.push((k.to_string(), n));
        }
        Ok(KeyVals(v))
    }
    fn has(&self, k: &str) -> bool {
        self.0.iter().any(|(n, _)| n == k)
    }
    fn get(&self, k: &str) -> Result<u64> {
        self.0.iter().find(|(n, _)| n == k).map(|(_, v)| *v).ok_or(Error::new(EINVAL))
    }
    fn opt(&self, k: &str, default: u64) -> u64 {
        self.get(k).unwrap_or(default)
    }
    fn nav(&self, default: u32) -> u32 {
        self.opt("nav", default as u64) as u32
    }
}

fn parse_id(s: &str) -> Option<u32> {
    match s.strip_prefix("0x") {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

impl SciScheme {
    fn render(&mut self, kind: Kind) -> Result<String> {
        let s = &mut self.sci;
        match kind {
            Kind::Version => {
                let (maj, min, rev, desc) = s.version().map_err(map_err)?;
                Ok(format!("abi={maj}.{min} rev={rev:#x} {desc}\n"))
            }
            Kind::Ring(i) => {
                let (addr, count, mode, size, order) = s.ring_get_cfg(NAV_RINGACC, i).map_err(map_err)?;
                Ok(format!("addr={addr:#x} count={count} mode={mode} size={size} order_id={order}\n"))
            }
            Kind::Fwl(id, region) => {
                let (c, p, start, end) = s.fwl_get(id, region).map_err(map_err)?;
                Ok(format!("fwl {id:#x} region {region}: control={c:#x} perm=[{:#x},{:#x},{:#x}] start={start:#x} end={end:#x}\n", p[0], p[1], p[2]))
            }
            Kind::FwlScan => {
                // Read-only walk over the firewall ids, region 0; NACKs (no such firewall) are silent.
                let mut out = String::new();
                for id in 0..0x1000u32 {
                    if let Ok((c, p, start, end)) = s.fwl_get(id, 0) {
                        out.push_str(&format!("fwl {id:#x} region 0: control={c:#x} perm=[{:#x},{:#x},{:#x}] start={start:#x} end={end:#x}\n", p[0], p[1], p[2]));
                    }
                }
                Ok(out)
            }
            Kind::Tchan(_) | Kind::Rchan(_) | Kind::Flow(_) | Kind::Psil | Kind::Irq => Ok("write-only\n".to_string()),
            Kind::Host => Ok(format!("host={}\n", s.host())),
            Kind::Rm(dev, sub) => {
                let (start, num) = s.resource_range(dev, sub).map_err(map_err)?;
                Ok(format!("start={start} num={num}\n"))
            }
            Kind::Dev(id) => {
                let (prog, hw, loss, resets) = s.get_device(id).map_err(map_err)?;
                Ok(format!("programmed={prog} hw={hw} context_loss={loss} resets={resets:#x}\n"))
            }
            Kind::Clk(dev, clk) => {
                let rate = s.get_clock_freq(dev, clk).map_err(map_err)?;
                let (prog, cur) = s.get_clock_state(dev, clk).map_err(map_err)?;
                let parent = s.get_clock_parent(dev, clk).map(|p| p.to_string()).unwrap_or_else(|_| "-".into());
                Ok(format!("rate={rate} programmed={prog} current={cur} parent={parent}\n"))
            }
        }
    }

    fn command(&mut self, kind: Kind, cmd: &str) -> Result<()> {
        let s = &mut self.sci;
        let mut words = cmd.split_whitespace();
        let verb = words.next().ok_or(Error::new(EINVAL))?;
        let arg = words.next();
        log::info!("tiscid: {:?} {cmd}", match kind {
            Kind::Version => "version".to_string(),
            Kind::Host => "host".to_string(),
            Kind::Ring(i) => format!("ring {i}"),
            Kind::Fwl(i, r) => format!("fwl {i}/{r}"),
            Kind::FwlScan => "fwl scan".to_string(),
            Kind::Tchan(i) => format!("tchan {i}"),
            Kind::Rchan(i) => format!("rchan {i}"),
            Kind::Flow(i) => format!("flow {i}"),
            Kind::Psil => "psil".to_string(),
            Kind::Irq => "irq".to_string(),
            Kind::Rm(d, s) => format!("rm {d}/{s}"),
            Kind::Dev(d) => format!("dev {d}"),
            Kind::Clk(d, c) => format!("clk {d}/{c}"),
        });
        let r = match (kind, verb) {
            (Kind::Dev(id), "on") => s.set_device(id, ipc::DEV_ON),
            (Kind::Dev(id), "off") => s.set_device(id, ipc::DEV_AUTO_OFF),
            (Kind::Dev(id), "retention") => s.set_device(id, ipc::DEV_RETENTION),
            (Kind::Clk(d, c), "enable") => s.set_clock_state(d, c, ipc::CLK_REQ),
            (Kind::Clk(d, c), "disable") => s.set_clock_state(d, c, ipc::CLK_UNREQ),
            (Kind::Clk(d, c), "rate") => {
                let hz: u64 = arg.and_then(|a| a.parse().ok()).ok_or(Error::new(EINVAL))?;
                s.set_clock_freq(d, c, hz)
            }
            (Kind::Clk(d, c), "parent") => {
                let p = arg.and_then(parse_id).ok_or(Error::new(EINVAL))?;
                s.set_clock_parent(d, c, p)
            }
            (Kind::Ring(i), "free") => s.ring_cfg(NAV_RINGACC, i, 0, 0, 0, 0),
            (Kind::Ring(i), "cfg") => {
                let kv = KeyVals::parse(words_after(cmd))?;
                s.ring_cfg(
                    kv.nav(NAV_RINGACC),
                    i,
                    kv.get("addr")?,
                    kv.get("count")? as u32,
                    kv.opt("mode", 0) as u8,
                    kv.opt("size", 1) as u8,
                )
            }
            (Kind::Tchan(i), "cfg") => {
                let kv = KeyVals::parse(words_after(cmd))?;
                s.udmap_tx_cfg(kv.nav(NAV_UDMAP), i, kv.opt("type", 2) as u8, kv.get("fetch")? as u16, kv.get("cq")? as u16)
            }
            (Kind::Rchan(i), "cfg") => {
                let kv = KeyVals::parse(words_after(cmd))?;
                let flow = if kv.has("flow") { Some(kv.get("flow")? as u16) } else { None };
                s.udmap_rx_cfg(kv.nav(NAV_UDMAP), i, kv.opt("type", 2) as u8, kv.get("fetch")? as u16, kv.get("cq")? as u16, flow)
            }
            (Kind::Flow(i), "cfg") => {
                let kv = KeyVals::parse(words_after(cmd))?;
                s.udmap_flow_cfg(
                    kv.nav(NAV_UDMAP),
                    i,
                    kv.opt("einfo", 1) != 0,
                    kv.opt("psinfo", 1) != 0,
                    kv.get("dest")? as u16,
                    kv.get("fdq")? as u16,
                )
            }
            (Kind::Irq, "set" | "release") => {
                // Keys present decide the valid bits: dst, host (dst_host_irq), ia, vint, event, bit.
                let kv = KeyVals::parse(words_after(cmd))?;
                let mut valid = 0u32;
                for (i, k) in ["dst", "host", "ia", "vint", "event", "bit"].iter().enumerate() {
                    if kv.has(k) {
                        valid |= 1 << i;
                    }
                }
                let f = [
                    kv.get("src")? as u16,
                    kv.get("idx")? as u16,
                    kv.opt("dst", 0) as u16,
                    kv.opt("host", 0) as u16,
                    kv.opt("ia", 0) as u16,
                    kv.opt("vint", 0) as u16,
                    kv.opt("event", 0) as u16,
                ];
                s.irq(verb == "set", valid, f, kv.opt("bit", 0) as u8)
            }
            (Kind::Psil, "pair" | "unpair") => {
                let kv = KeyVals::parse(words_after(cmd))?;
                s.psil(kv.nav(NAV_NAVSS), kv.get("src")? as u32, kv.get("dst")? as u32, verb == "pair")
            }
            _ => return Err(Error::new(EINVAL)),
        };
        r.map_err(map_err)
    }
}

impl SchemeSync for SciScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.insert(Handle::Root))
    }

    fn openat(&mut self, dirfd: usize, path: &str, _flags: usize, _fcntl_flags: u32, _ctx: &CallerCtx) -> Result<OpenResult> {
        if !matches!(self.handles.get(dirfd)?, Handle::Root) {
            return Err(Error::new(EACCES));
        }
        let parts: Vec<&str> = path.trim_matches('/').split('/').collect();
        let kind = match parts.as_slice() {
            ["version"] => Kind::Version,
            ["host"] => Kind::Host,
            ["psil"] => Kind::Psil,
            ["irq"] => Kind::Irq,
            ["fwl", "scan"] => Kind::FwlScan,
            ["fwl", id, region] => Kind::Fwl(parse_id(id).ok_or(Error::new(ENOENT))?, parse_id(region).ok_or(Error::new(ENOENT))?),
            ["ring", i] => Kind::Ring(parse_id(i).ok_or(Error::new(ENOENT))?),
            ["tchan", i] => Kind::Tchan(parse_id(i).ok_or(Error::new(ENOENT))?),
            ["rchan", i] => Kind::Rchan(parse_id(i).ok_or(Error::new(ENOENT))?),
            ["flow", i] => Kind::Flow(parse_id(i).ok_or(Error::new(ENOENT))?),
            ["rm", dev, sub] => Kind::Rm(
                parse_id(dev).ok_or(Error::new(ENOENT))?,
                parse_id(sub).ok_or(Error::new(ENOENT))?,
            ),
            ["dev", id] => Kind::Dev(parse_id(id).ok_or(Error::new(ENOENT))?),
            ["clk", dev, clk] => Kind::Clk(
                parse_id(dev).ok_or(Error::new(ENOENT))?,
                parse_id(clk).ok_or(Error::new(ENOENT))?,
            ),
            _ => return Err(Error::new(ENOENT)),
        };
        let number = self.handles.insert(Handle::Node(kind, Vec::new(), 0));
        Ok(OpenResult::ThisScheme { number, flags: NewFdFlags::empty() })
    }

    fn read(&mut self, id: usize, buf: &mut [u8], offset: u64, _fcntl_flags: u32, _ctx: &CallerCtx) -> Result<usize> {
        let (kind, pos) = match self.handles.get(id)? {
            Handle::Node(kind, _, pos) => (*kind, *pos),
            Handle::Root => return Err(Error::new(EBADF)),
        };
        let start = if offset == u64::MAX { pos } else { offset as usize };
        let text = if start == 0 { Some(self.render(kind)?.into_bytes()) } else { None };
        let Handle::Node(_, cached, pos) = self.handles.get_mut(id)? else {
            return Err(Error::new(EBADF));
        };
        if let Some(t) = text {
            *cached = t;
        }
        let n = cached.len().saturating_sub(start).min(buf.len());
        buf[..n].copy_from_slice(&cached[start.min(cached.len())..][..n]);
        *pos = start + n;
        Ok(n)
    }

    fn write(&mut self, id: usize, buf: &[u8], _offset: u64, _fcntl_flags: u32, ctx: &CallerCtx) -> Result<usize> {
        let kind = match self.handles.get(id)? {
            Handle::Node(kind, _, _) => *kind,
            Handle::Root => return Err(Error::new(EBADF)),
        };
        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }
        let cmd = std::str::from_utf8(buf).map_err(|_| Error::new(EINVAL))?;
        self.command(kind, cmd)?;
        Ok(buf.len())
    }

    fn fpath(&mut self, _id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        FpathWriter::with(buf, "tisci", |_| Ok(()))
    }

    fn fstat(&mut self, _id: usize, stat: &mut Stat, _ctx: &CallerCtx) -> Result<()> {
        stat.st_mode = 0o644 | MODE_FILE;
        Ok(())
    }

    fn on_close(&mut self, id: usize) {
        self.handles.remove(id);
    }
}

/// Map `size` bytes at physical `addr` as Device memory.
unsafe fn map_dev(addr: u64, size: u64) -> std::result::Result<*mut u8, String> {
    let base = addr & !0xfff;
    let len = (addr + size).next_multiple_of(0x1000) - base;
    let p = unsafe {
        common::physmap(base as usize, len as usize, common::Prot::RW, common::MemoryType::DeviceMemory)
    }
    .map_err(|e| format!("physmap {addr:#x}: {e}"))?;
    Ok(unsafe { (p as *mut u8).add((addr - base) as usize) })
}

fn cells(tree: &Tree, node: usize, prop: &str) -> Vec<u32> {
    tree.prop(node, prop)
        .map(|v| v.chunks_exact(4).map(|c| u32::from_be_bytes(c.try_into().unwrap())).collect())
        .unwrap_or_default()
}

fn setup() -> std::result::Result<Sci, String> {
    let device = DtDevice::from_env().ok_or("not started by hwd (no HWD_DT_PATH)")?;
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let node = tree.find_path(&device.path).ok_or("node not found")?;

    let host = *cells(&tree, node, "ti,host-id").first().ok_or("no ti,host-id")? as u8;
    // mbox-names = "rx", "tx"; mboxes = <&secure_proxy thread>, <&secure_proxy thread>.
    let mboxes = cells(&tree, node, "mboxes");
    if mboxes.len() < 4 {
        return Err("mboxes: expected two <phandle thread> pairs".into());
    }
    let names: Vec<String> = tree.strings(node, "mbox-names").iter().map(|s| s.to_string()).collect();
    let find = |want: &str| -> std::result::Result<(u32, u32), String> {
        let i = names.iter().position(|n| n == want).ok_or(format!("mbox-names: no {want}"))?;
        Ok((mboxes[2 * i], mboxes[2 * i + 1]))
    };
    let (rx_ph, rx_thread) = find("rx")?;
    let (tx_ph, tx_thread) = find("tx")?;
    if rx_ph != tx_ph {
        return Err("rx and tx use different mailboxes".into());
    }
    let sp = tree.by_phandle(rx_ph).ok_or("mboxes: bad phandle")?;
    // reg-names = "target_data", "rt", "scfg" (the DT lists the regions in this order).
    let regs = tree.regs(sp);
    if regs.len() < 3 {
        return Err("secure proxy: expected target_data, rt and scfg regions".into());
    }
    let (data, rt) = (regs[0].0, regs[1].0);
    log::info!(
        "tiscid: host {host}, secure proxy target_data {data:#x} rt {rt:#x}, rx thread {rx_thread}, tx thread {tx_thread}"
    );
    let page = |base: u64, thread: u32| -> std::result::Result<*mut u8, String> {
        unsafe { map_dev(base + ipc::thread_offset(thread) as u64, 0x1000) }
    };
    let mut sci = unsafe { Sci::new(host, page(rt, tx_thread)?, page(data, tx_thread)?, page(rt, rx_thread)?, page(data, rx_thread)?) };
    log::info!("tiscid: tx credit {}, rx pending {}", sci.tx_credit(), sci.rx_pending());
    let (maj, min, rev, desc) = sci.version().map_err(|e| format!("version: {e}"))?;
    log::info!("tiscid: System Firmware ABI {maj}.{min} rev {rev:#x} {desc:?}");
    probe_rm(&mut sci);
    Ok(sci)
}

/// Read-only: log the Resource Manager ranges this host owns in the AI-64 (J721E) MCU NAVSS
/// (UDMAP device 0xec: tchan 0x0d/0x0f, rchan 0x0a/0x0b, rflow 0x00; ringacc 0xeb: GP rings 0x01).
/// Other SoCs answer with NACKs, logged at debug level.
fn probe_rm(sci: &mut Sci) {
    log::info!("tiscid: this host's TI-SCI id is {}", sci.host());
    let list: [(u32, u32, &str); 6] = [
        (0xec, 0x0d, "udmap tchan"),
        (0xec, 0x0f, "udmap tchan"),
        (0xec, 0x0a, "udmap rchan"),
        (0xec, 0x0b, "udmap rchan"),
        (0xec, 0x00, "udmap rflow"),
        (0xeb, 0x01, "ringacc gp rings"),
    ];
    for (dev, sub, what) in list {
        match sci.resource_range(dev, sub) {
            Ok((start, num)) => log::info!("tiscid: rm dev {dev:#x} subtype {sub:#x} ({what}): start {start} num {num}"),
            Err(e) => log::debug!("tiscid: rm dev {dev:#x} subtype {sub:#x} ({what}): {e}"),
        }
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("misc", "ti", "tiscid", common::output_level(), common::file_level());
    let sci = match setup() {
        Ok(s) => s,
        Err(e) => {
            log::error!("tiscid: {e}");
            daemon.ready();
            std::process::exit(1);
        }
    };
    let mut scheme = SciScheme { sci, handles: HandleMap::new() };
    let socket = Socket::create().expect("tiscid: failed to create the scheme socket");
    register_sync_scheme(&socket, "tisci", &mut scheme).expect("tiscid: failed to register the tisci scheme");
    daemon.ready();
    libredox::call::setrens(0, 0).expect("tiscid: failed to enter the null namespace");
    Blocking::new(Box::new(socket), 16)
        .process_requests_blocking(scheme)
        .expect("tiscid: failed to process requests");
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
