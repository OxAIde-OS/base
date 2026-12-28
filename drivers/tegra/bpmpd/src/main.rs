//! bpmpd: scheme `bpmp`, the clock, reset and power-gate service of the
//! Tegra BPMP firmware. Started by hwd for the `nvidia,tegra186-bpmp` node.
//!
//! Paths (text files; ids are the BPMP's own, as in the devicetree
//! `clocks = <&bpmp id>`, `resets = <&bpmp id>`, `power-domains = <&bpmp id>`):
//!
//! | path          | read                                  | write (root)                                   |
//! |---------------|---------------------------------------|------------------------------------------------|
//! | `ping`        | `ok`                                  | -                                              |
//! | `clk/<id>`    | `rate=<Hz> enabled=<0/1> parent=<id>` | `enable`, `disable`, `rate <Hz>`, `parent <id>` |
//! | `reset/<id>`  | -                                     | `assert`, `deassert`, `module`                 |
//! | `pg/<id>`     | `state=<0 off/1 on> name=<name>`      | `on`, `off`                                    |
//! | `uphy/<ctrl>` | -                                     | `on`, `off` (PCIe controller state, MRQ_UPHY)  |
//! | `thermal/zones` | `zones=<N> valid=<ids>`                         | -                                              |
//! | `thermal/<z>` | `temp_mc=<millicelsius> thermtrip_mc=<m>` | - (MRQ_THERMAL, read only)                  |
//!
//! | `pmic-rtc`   | PMIC RTC regs 0x02..0x0D, unlatched, decoded (MRQ_I2C, bus 5, addr 0x68, read only) | - (never) |
//! | `pmic-rtc-latched` | the same after the RTC read-buffer latch (the one PMIC write: UPDATE0 0x04 = (old & !0x01) | 0x10, then 16 ms), with `epoch=` | - (never) |
//!
//! At start bpmpd latches and reads the PMIC RTC once and, if the time is plausible, sets the system wall clock from it
//! (`/scheme/sys/update_time_offset`); a later NTP client can correct it.
//!
//! Read-only inspection nodes (no setter is reachable through them):
//!
//! | path                    | read                                                        |
//! |-------------------------|-------------------------------------------------------------|
//! | `clkinfo/<id>`          | `name=<n> flags=<hex> parent=<id> parents=<ids>` (GET_ALL_INFO) |
//! | `clkround/<id>/<Hz>`    | `rate=<Hz>`: the rate the BPMP would pick (ROUND_RATE; does not change the clock) |
//! | `clkfmax/<id>`          | `rate=<Hz>` (GET_FMAX_AT_VMIN)                              |
//! | `clkmax`                | `max_id=<n>` (GET_MAX_CLK_ID)                               |
//! | `ndiv/<cluster>`        | `ref_clk_hz= pdiv= mdiv= ndiv_min= ndiv_max=` and the derived min/max kHz (MRQ_CPU_NDIV_LIMITS) |
//! | `abi/<mrq>`             | `status=<n>` (MRQ_QUERY_ABI; 0 = supported)                  |
//!
//! A write returns an error if the BPMP rejects the request.

use dt_interface::{DtDevice, Tree};
use redox_scheme::scheme::{register_sync_scheme, SchemeSync};
use redox_scheme::{CallerCtx, OpenResult, Socket};
use scheme_utils::{Blocking, FpathWriter, HandleMap};
use syscall::data::Stat;
use syscall::schemev2::NewFdFlags;
use syscall::{Error, Result, EACCES, EBADF, EINVAL, EIO, ENODEV, ENOENT, ETIMEDOUT, MODE_FILE};

mod ipc;

use ipc::Bpmp;

#[derive(Clone, Copy)]
enum Kind {
    Ping,
    Clk,
    Reset,
    Pg,
    Uphy,
    Thermal,
    /// Read-only PMIC RTC registers over MRQ_I2C (unlatched).
    PmicRtc,
    /// The same registers after the read-buffer latch (the only PMIC write).
    PmicRtcLatched,
    ClkInfo,
    /// ROUND_RATE with the requested rate.
    ClkRound(i64),
    ClkFmax,
    ClkMax,
    Ndiv,
    Abi,
}

enum Handle {
    Root,
    /// kind, id, the text rendered at the start of the read, and the read position.
    Node(Kind, u32, Vec<u8>, usize),
}

struct BpmpScheme {
    bpmp: Bpmp,
    handles: HandleMap<Handle>,
}

fn map_err(e: ipc::Error) -> Error {
    log::warn!("bpmpd: {e}");
    match e {
        ipc::Error::Timeout => Error::new(ETIMEDOUT),
        ipc::Error::TooBig | ipc::Error::Bpmp(_) => Error::new(EINVAL),
        ipc::Error::NoDoorbell(_) => Error::new(EIO),
    }
}

/// The PMIC RTC registers 0x02..0x0D as they stand: NOT latched (no read-buffer update strobe is written), so the time
/// bytes may be stale. Decoded as BCD/24h per the control register, year base 2000.
fn render_pmic_rtc(b: &mut Bpmp) -> String {
    let n = usize::from(ipc::PMIC_RTC_REG_LAST - ipc::PMIC_RTC_REG_FIRST) + 1;
    match b.pmic_rtc_read(ipc::PMIC_RTC_REG_FIRST, n) {
        Err(e) => format!("error: {e}\n"),
        Ok(r) => {
            let hex: Vec<String> = r.iter().map(|v| format!("{v:02x}")).collect();
            let mut out = format!("addr={:#x} regs {:02x}..{:02x} (unlatched): {}\n", ipc::PMIC_RTC_ADDR, ipc::PMIC_RTC_REG_FIRST, ipc::PMIC_RTC_REG_LAST, hex.join(" "));
            // r[1] = CONTROL (0x03): bit0 BCD, bit1 24h. Time registers 0x07.. = r[5..12]
            let bcd = r[1] & 1 != 0;
            let dec = |v: u8, mask: u8| -> u32 {
                let v = v & mask;
                if bcd { u32::from(v >> 4) * 10 + u32::from(v & 0xf) } else { u32::from(v) }
            };
            out.push_str(&format!(
                "time={:04}-{:02}-{:02} {:02}:{:02}:{:02} (unlatched, may be stale; control {:#04x}: bcd={} 24h={})\n",
                2000 + dec(r[10], 0x7f), dec(r[9], 0x1f), dec(r[11], 0x3f), dec(r[7], 0x3f), dec(r[6], 0x7f), dec(r[5], 0x7f),
                r[1], bcd as u8, (r[1] >> 1) & 1
            ));
            out
        }
    }
}

/// Latch, then read the PMIC RTC registers 0x02..0x0D. Returns the registers and the plausible epoch, if any.
fn pmic_rtc_latched_read(b: &mut Bpmp) -> Result<(Vec<u8>, Option<u64>), String> {
    b.pmic_rtc_latch().map_err(|e| format!("latch: {e}"))?;
    let n = usize::from(ipc::PMIC_RTC_REG_LAST - ipc::PMIC_RTC_REG_FIRST) + 1;
    let r = b.pmic_rtc_read(ipc::PMIC_RTC_REG_FIRST, n).map_err(|e| format!("read: {e}"))?;
    let epoch = ipc::pmic_rtc_epoch(&r);
    Ok((r, epoch))
}

fn render_pmic_rtc_latched(b: &mut Bpmp) -> String {
    match pmic_rtc_latched_read(b) {
        Err(e) => format!("error: {e}\n"),
        Ok((r, epoch)) => {
            let hex: Vec<String> = r.iter().map(|v| format!("{v:02x}")).collect();
            format!("addr={:#x} regs 02..0d (latched): {}\nepoch={}\n", ipc::PMIC_RTC_ADDR, hex.join(" "), epoch.map_or("none".to_string(), |e| e.to_string()))
        }
    }
}

/// Set the system wall clock to `epoch` (seconds, UTC): the kernel keeps `start = wall - monotonic`.
fn set_wall_clock(epoch: u64) -> Result<(), String> {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) } != 0 {
        return Err("clock_gettime(CLOCK_MONOTONIC) failed".into());
    }
    let mono_ns = ts.tv_sec as u128 * 1_000_000_000 + ts.tv_nsec as u128;
    let wall_ns = u128::from(epoch) * 1_000_000_000;
    let start = wall_ns.checked_sub(mono_ns).ok_or("monotonic clock is ahead of the RTC time")?;
    std::fs::write("/scheme/sys/update_time_offset", start.to_ne_bytes()).map_err(|e| format!("update_time_offset: {e}"))
}

fn parse_id(s: &str) -> Option<u32> {
    match s.strip_prefix("0x") {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

impl BpmpScheme {
    fn render(&mut self, kind: Kind, id: u32) -> Result<String> {
        let b = &mut self.bpmp;
        match kind {
            Kind::Ping => Ok("ok\n".to_string()),
            Kind::Clk => {
                let rate = b.clk_get_rate(id).map_err(map_err)?;
                let en = b.clk_is_enabled(id).map_err(map_err)?;
                // Not every clock has a settable parent.
                let parent = b.clk_get_parent(id).map(|p| p.to_string()).unwrap_or_else(|_| "-".into());
                Ok(format!("rate={rate} enabled={} parent={parent}\n", en as u8))
            }
            Kind::Pg => {
                let state = b.pg_get_state(id).map_err(map_err)?;
                let name = b.pg_get_name(id).map_err(map_err)?;
                Ok(format!("state={state} name={name}\n"))
            }
            // Zone id u32::MAX stands for the `zones` file.
            Kind::Thermal if id == u32::MAX => {
                // BPMP reports a zone count, but not every id below it is a
                // real zone (Xavier NX: 0 reads 0, 1 and 7 are rejected), so
                // list only the ids that answer with a plausible temperature.
                let n = b.thermal_num_zones().map_err(map_err)?;
                let valid: Vec<String> = (0..n)
                    .filter(|&z| matches!(b.thermal_get_temp(z), Ok(t) if t != 0))
                    .map(|z| z.to_string())
                    .collect();
                Ok(format!("zones={n} valid={}\n", valid.join(",")))
            }
            Kind::Thermal => {
                let t = b.thermal_get_temp(id).map_err(map_err)?;
                if t == 0 {
                    return Err(Error::new(ENODEV)); // not a real zone
                }
                let trip = b.thermal_get_thermtrip(id).map(|v| v.to_string()).unwrap_or_else(|_| "-".into());
                Ok(format!("temp_mc={t} thermtrip_mc={trip}\n"))
            }
            Kind::PmicRtc => Ok(render_pmic_rtc(b)),
            Kind::PmicRtcLatched => Ok(render_pmic_rtc_latched(b)),
            Kind::Reset | Kind::Uphy => Ok(String::new()),
            Kind::ClkInfo => {
                let i = b.clk_get_all_info(id).map_err(map_err)?;
                let ps: Vec<String> = i.parents.iter().map(|p| p.to_string()).collect();
                Ok(format!("name={} flags={:#x} parent={} parents={}\n", i.name, i.flags, i.parent, ps.join(",")))
            }
            Kind::ClkRound(rate) => {
                let r = b.clk_round_rate(id, rate).map_err(map_err)?;
                Ok(format!("rate={r}\n"))
            }
            Kind::ClkFmax => {
                let r = b.clk_get_fmax_at_vmin(id).map_err(map_err)?;
                Ok(format!("rate={r}\n"))
            }
            Kind::ClkMax => Ok(format!("max_id={}\n", b.clk_get_max_id().map_err(map_err)?)),
            Kind::Ndiv => {
                let l = b.cpu_ndiv_limits(id).map_err(map_err)?;
                // freq = ref_clk * ndiv / (mdiv * pdiv)
                let khz = |n: u16| {
                    let d = l.mdiv as u64 * l.pdiv as u64;
                    if d == 0 { 0 } else { l.ref_clk_hz as u64 * n as u64 / d / 1000 }
                };
                Ok(format!(
                    "ref_clk_hz={} pdiv={} mdiv={} ndiv_min={} ndiv_max={} min_khz={} max_khz={}\n",
                    l.ref_clk_hz, l.pdiv, l.mdiv, l.ndiv_min, l.ndiv_max, khz(l.ndiv_min), khz(l.ndiv_max)
                ))
            }
            Kind::Abi => Ok(format!("status={}\n", b.query_abi(id).map_err(map_err)?)),
        }
    }

    fn command(&mut self, kind: Kind, id: u32, cmd: &str) -> Result<()> {
        let b = &mut self.bpmp;
        let mut words = cmd.split_whitespace();
        let verb = words.next().ok_or(Error::new(EINVAL))?;
        let arg = words.next();
        log::info!("bpmpd: {} {id:#x}: {cmd}", match kind {
            Kind::Ping => "ping",
            Kind::Clk => "clk",
            Kind::Reset => "reset",
            Kind::Pg => "pg",
            Kind::Uphy => "uphy",
            Kind::Thermal => "thermal",
            Kind::PmicRtc | Kind::PmicRtcLatched => return Err(Error::new(EACCES)), // read only
            _ => "ro",
        });
        let r = match (kind, verb) {
            (Kind::Clk, "enable") => b.clk_enable(id),
            (Kind::Clk, "disable") => b.clk_disable(id),
            (Kind::Clk, "rate") => {
                let rate: i64 = arg.and_then(|a| a.parse().ok()).ok_or(Error::new(EINVAL))?;
                b.clk_set_rate(id, rate).map(|_| ())
            }
            (Kind::Clk, "parent") => {
                let p = arg.and_then(parse_id).ok_or(Error::new(EINVAL))?;
                b.clk_set_parent(id, p)
            }
            (Kind::Reset, "assert") => b.reset_assert(id),
            (Kind::Reset, "deassert") => b.reset_deassert(id),
            (Kind::Reset, "module") => b.reset_module(id),
            (Kind::Pg, "on") => b.pg_set_state(id, true),
            (Kind::Pg, "off") => b.pg_set_state(id, false),
            (Kind::Uphy, "on") => b.uphy_pcie_controller_state(id as u8, true),
            (Kind::Uphy, "off") => b.uphy_pcie_controller_state(id as u8, false),
            (Kind::Thermal, _) => return Err(Error::new(EACCES)), // read only
            // The inspection nodes are read-only.
            _ => return Err(Error::new(EINVAL)),
        };
        r.map_err(map_err)
    }
}

impl SchemeSync for BpmpScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.insert(Handle::Root))
    }

    fn openat(
        &mut self,
        dirfd: usize,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<OpenResult> {
        if !matches!(self.handles.get(dirfd)?, Handle::Root) {
            return Err(Error::new(EACCES));
        }
        let path = path.trim_matches('/');
        let mut parts = path.splitn(2, '/');
        let (kind, id) = match (parts.next(), parts.next()) {
            (Some("ping"), None) => (Kind::Ping, 0),
            (Some("pmic-rtc"), None) => (Kind::PmicRtc, 0),
            (Some("pmic-rtc-latched"), None) => (Kind::PmicRtcLatched, 0),
            (Some("thermal"), Some("zones")) => (Kind::Thermal, u32::MAX),
            (Some(k @ ("clk" | "reset" | "pg" | "uphy" | "thermal")), Some(id)) => {
                let id = parse_id(id).ok_or(Error::new(ENOENT))?;
                (
                    match k {
                        "clk" => Kind::Clk,
                        "reset" => Kind::Reset,
                        "uphy" => Kind::Uphy,
                        "thermal" => Kind::Thermal,
                        _ => Kind::Pg,
                    },
                    id,
                )
            }
            (Some("clkmax"), None) => (Kind::ClkMax, 0),
            (Some(k @ ("clkinfo" | "clkfmax" | "ndiv" | "abi")), Some(id)) => {
                let id = parse_id(id).ok_or(Error::new(ENOENT))?;
                (
                    match k {
                        "clkinfo" => Kind::ClkInfo,
                        "clkfmax" => Kind::ClkFmax,
                        "ndiv" => Kind::Ndiv,
                        _ => Kind::Abi,
                    },
                    id,
                )
            }
            (Some("clkround"), Some(rest)) => {
                let mut it = rest.splitn(2, '/');
                let id = it.next().and_then(parse_id).ok_or(Error::new(ENOENT))?;
                let rate: i64 = it.next().and_then(|r| r.parse().ok()).ok_or(Error::new(ENOENT))?;
                (Kind::ClkRound(rate), id)
            }
            _ => return Err(Error::new(ENOENT)),
        };
        let number = self.handles.insert(Handle::Node(kind, id, Vec::new(), 0));
        Ok(OpenResult::ThisScheme { number, flags: NewFdFlags::empty() })
    }

    fn read(
        &mut self,
        id: usize,
        buf: &mut [u8],
        offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let (kind, nid, pos) = match self.handles.get(id)? {
            Handle::Node(kind, nid, _, pos) => (*kind, *nid, *pos),
            Handle::Root => return Err(Error::new(EBADF)),
        };
        // A plain read() passes no meaningful offset (u64::MAX): use the
        // handle's own position. The text is rendered when a read starts at 0.
        let start = if offset == u64::MAX { pos } else { offset as usize };
        let text = if start == 0 { Some(self.render(kind, nid)?.into_bytes()) } else { None };
        let Handle::Node(_, _, cached, pos) = self.handles.get_mut(id)? else {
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

    fn write(
        &mut self,
        id: usize,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> Result<usize> {
        let (kind, nid) = match self.handles.get(id)? {
            Handle::Node(kind, nid, _, _) => (*kind, *nid),
            Handle::Root => return Err(Error::new(EBADF)),
        };
        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }
        let cmd = std::str::from_utf8(buf).map_err(|_| Error::new(EINVAL))?;
        self.command(kind, nid, cmd)?;
        Ok(buf.len())
    }

    fn fpath(&mut self, _id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        FpathWriter::with(buf, "bpmp", |_| Ok(()))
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

fn setup() -> std::result::Result<Bpmp, String> {
    let device = DtDevice::from_env().ok_or("not started by hwd (no HWD_DT_PATH)")?;
    let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
    let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
    let node = tree.find_path(&device.path).ok_or("node not found")?;

    // mboxes = <&hsp type master>: the HSP block. The BPMP's doorbell is
    // fixed (index 3) for every Tegra with a doorbell-based BPMP.
    let mboxes = cells(&tree, node, "mboxes");
    let hsp = tree.by_phandle(*mboxes.first().ok_or("no mboxes")?).ok_or("mboxes: bad phandle")?;
    let hsp_base = tree.regs(hsp).first().ok_or("hsp: no reg")?.0;

    // shmem = <&tx &rx>: IVC frames, CPU to BPMP then BPMP to CPU.
    let shmem = cells(&tree, node, "shmem");
    let frame = |i: usize| -> std::result::Result<u64, String> {
        let n = tree.by_phandle(*shmem.get(i).ok_or("no shmem")?).ok_or("shmem: bad phandle")?;
        Ok(tree.regs(n).first().ok_or("shmem: no reg")?.0)
    };
    let (tx_phys, rx_phys) = (frame(0)?, frame(1)?);

    let dim = unsafe {
        let p = map_dev(hsp_base, 0x1000)?;
        std::ptr::read_volatile(p.add(ipc::HSP_DIMENSIONING_OFFSET) as *const u32)
    };
    let db_phys = hsp_base
        + ipc::doorbell_block_offset(dim) as u64
        + (ipc::DB_INDEX_BPMP * ipc::DOORBELL_STRIDE) as u64;
    log::info!(
        "bpmpd: HSP {hsp_base:#x} (dimensioning {dim:#x}), doorbell {db_phys:#x}, IVC tx {tx_phys:#x} rx {rx_phys:#x}"
    );

    let mut bpmp = unsafe {
        Bpmp::new(map_dev(db_phys, 0x100)?, map_dev(tx_phys, 0x1000)?, map_dev(rx_phys, 0x1000)?)
    };
    log::info!("bpmpd: IVC state (tx w r s, rx w r s): {:?}", bpmp.tx_rx_state());
    let reply = bpmp.ping(0x1234).map_err(|e| format!("ping: {e}"))?;
    if reply != 0x2468 {
        return Err(format!("ping: reply {reply:#x}, expected 0x2468"));
    }
    log::info!("bpmpd: BPMP answers ping");
    Ok(bpmp)
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("misc", "tegra", "bpmpd", common::output_level(), common::file_level());
    let bpmp = match setup() {
        Ok(b) => b,
        Err(e) => {
            log::error!("bpmpd: {e}");
            daemon.ready();
            std::process::exit(1);
        }
    };
    let mut scheme = BpmpScheme { bpmp, handles: HandleMap::new() };
    // Onboard time first (the battery-backed PMIC RTC), before the null namespace is entered below.
    match pmic_rtc_latched_read(&mut scheme.bpmp) {
        Ok((_, Some(epoch))) => match set_wall_clock(epoch) {
            Ok(()) => log::info!("bpmpd: wall clock set from the PMIC RTC: epoch {epoch}"),
            Err(e) => log::warn!("bpmpd: PMIC RTC time {epoch} not applied: {e}"),
        },
        Ok((r, None)) => log::warn!("bpmpd: PMIC RTC time not plausible (never set?): regs {r:02x?}; wall clock left alone"),
        Err(e) => log::warn!("bpmpd: PMIC RTC not read: {e}; wall clock left alone"),
    }
    let socket = Socket::create().expect("bpmpd: failed to create the scheme socket");
    register_sync_scheme(&socket, "bpmp", &mut scheme).expect("bpmpd: failed to register the bpmp scheme");
    daemon.ready();
    libredox::call::setrens(0, 0).expect("bpmpd: failed to enter the null namespace");
    Blocking::new(Box::new(socket), 16)
        .process_requests_blocking(scheme)
        .expect("bpmpd: failed to process requests");
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
