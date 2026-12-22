//! Device-level USB: control/bulk transfers over `Hw`, enumeration, descriptor parsing, subdriver spawning.

use std::collections::{BTreeMap, HashMap};
use std::convert::TryFrom;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde::Deserialize;
use xhcid_interface::smallvec::SmallVec;
use xhcid_interface::{
    ConfDesc, DevDesc, EndpDesc, EndpointStatus, IfDesc, PortId, PortState, PortTransferStatus, UnknownDesc,
};

use crate::hw::{Hw, Xact, XactN, XactResult, MAX_PKTS, PID_DATA0, PID_DATA1, PID_SETUP, TY_BULK, TY_CONTROL};

#[derive(Debug)]
pub enum XferErr {
    Stall,
    Io,
    Gone,
}

#[derive(Debug, Clone, Copy)]
pub enum IfState {
    Init,
    WaitingForStatus,
    WaitingForDataPipe { dir_in: Option<bool>, total: u32, done: u32 },
    WaitingForResult(PortTransferStatus),
}

#[derive(Debug)]
pub struct Ep {
    pub toggle: u8,
    pub halted: bool,
    pub st: IfState,
}

pub struct Dev {
    pub addr: u8,
    pub low_speed: bool,
    pub desc: DevDesc,
    pub mps0: u16,
    pub state: PortState,
    pub config_value: u8,
    pub eps: HashMap<u8, Ep>,
    pub gone: AtomicBool,
    pub children: Vec<Child>,
}

impl Dev {
    /// Endpoint descriptor for xhcid-style endpoint number `n`: the 1-based position among all endpoints of the
    /// active configuration, interfaces and alternate settings in descriptor order (0 is the control endpoint).
    pub fn endpoint(&self, n: u8) -> Option<EndpDesc> {
        let cfg = self
            .desc
            .config_descs
            .iter()
            .find(|c| c.configuration_value == self.config_value)
            .or_else(|| self.desc.config_descs.first())?;
        let idx = (n as usize).checked_sub(1)?;
        cfg.interface_descs.iter().flat_map(|i| i.endpoints.iter()).nth(idx).copied()
    }
}

fn u16le(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

fn ctrl_setup(req_type: u8, request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let mut s = [0u8; 8];
    s[0] = req_type;
    s[1] = request;
    s[2..4].copy_from_slice(&value.to_le_bytes());
    s[4..6].copy_from_slice(&index.to_le_bytes());
    s[6..8].copy_from_slice(&length.to_le_bytes());
    s
}

/// Microseconds (since first use) of the last bulk packet that moved data.
static LAST_OK_US: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
fn mono_us() -> u64 {
    static T0: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    T0.get_or_init(Instant::now).elapsed().as_micros() as u64 + 1
}

pub static ST: [std::sync::atomic::AtomicU64; 8] = [const { std::sync::atomic::AtomicU64::new(0) }; 8];

/// One packet with retries: NAK is retried until `nak_deadline`, bus errors three times.
fn packet_inner(hw: &Hw, x: &Xact, buf: &mut [u8], len: usize, nak_deadline: Option<Instant>, gone: &AtomicBool, intr: bool) -> Result<(usize, u32, bool, u8), XferErr> {
    let mut errors = 0;
    let mut naks = 0u32;
    let t0 = Instant::now();
    loop {
        if gone.load(Ordering::Relaxed) {
            return Err(XferErr::Gone);
        }
        let XactN { res, bytes: part, pkts: part_pkts, next_pid } = hw.xact_n(x, buf, len);
        match res {
            XactResult::Ok(n) => {
                if !intr && x.ep != 0 && n > 0 {
                    LAST_OK_US.store(mono_us(), Ordering::Relaxed);
                }
                if !intr && (naks > 20 || t0.elapsed() > Duration::from_millis(50)) {
                    static L: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                    if L.fetch_add(1, Ordering::Relaxed) < 60 {
                        log::warn!(
                            "dwc2: slow packet addr {} ep {} in={} len {} naks {} errors {} took {:?}",
                            x.addr, x.ep, x.dir_in, len, naks, errors, t0.elapsed()
                        );
                    }
                }
                return Ok((n, part_pkts, true, next_pid));
            }
            XactResult::Stall => return Err(XferErr::Stall),
            XactResult::Nak => {
                if part_pkts > 0 {
                    // Some packets went through before the NAK: report the progress, the caller continues.
                    return Ok((part, part_pkts, false, next_pid));
                }
                naks += 1;
                if let Some(d) = nak_deadline {
                    if Instant::now() > d {
                        return Err(XferErr::Io);
                    }
                }
                // Fast retry first, then back off so an idle endpoint doesn't hold the CPU.
                if intr {
                    // Interrupt endpoint: poll at a modest fixed interval, like a bInterval of ~16 ms.
                    thread::sleep(Duration::from_millis(16));
                } else if !intr && x.ep != 0 && mono_us().saturating_sub(LAST_OK_US.load(Ordering::Relaxed)) < 6_000 {
                    // The stream is running (data within the last few ms): poll again at once instead of sleeping
                    // a scheduler tick (~2 ms), but let the other direction take the channel in between.
                    thread::yield_now();
                } else if naks > 2 {
                    thread::sleep(Duration::from_millis(1));
                } else {
                    std::hint::spin_loop();
                }
            }
            XactResult::Error(e) => {
                errors += 1;
                if errors >= 3 {
                    log::warn!("dwc2: addr {} ep {} bus error {e:#x}", x.addr, x.ep);
                    return Err(XferErr::Io);
                }
            }
            XactResult::Timeout => {
                errors += 1;
                if errors >= 3 {
                    log::warn!("dwc2: addr {} ep {} timeout", x.addr, x.ep);
                    return Err(XferErr::Io);
                }
            }
        }
    }
}

fn packet(hw: &Hw, x: &Xact, buf: &mut [u8], len: usize, nak_deadline: Option<Instant>, gone: &AtomicBool, intr: bool) -> Result<usize, XferErr> {
    packet_n(hw, x, buf, len, nak_deadline, gone, intr).map(|(n, _, _, _)| n)
}

/// A (multi-packet) transfer: (bytes, packets, whole transfer done).
fn packet_n(hw: &Hw, x: &Xact, buf: &mut [u8], len: usize, nak_deadline: Option<Instant>, gone: &AtomicBool, intr: bool) -> Result<(usize, u32, bool, u8), XferErr> {
    let t = Instant::now();
    let r = packet_inner(hw, x, buf, len, nak_deadline, gone, intr);
    if !intr && x.ep != 0 {
        let i = if x.dir_in { 0 } else { 3 };
        ST[i].fetch_add(1, Ordering::Relaxed);
        ST[i].fetch_add(len.div_ceil(x.mps as usize).max(1) as u64 - 1, Ordering::Relaxed);
        ST[i + 1].fetch_add(len as u64, Ordering::Relaxed);
        ST[i + 2].fetch_add(t.elapsed().as_micros() as u64, Ordering::Relaxed);
    }
    r
}

/// Control transfer with up to three attempts for transient bus errors / NAK timeouts.
pub fn control(
    hw: &Hw,
    addr: u8,
    mps: u16,
    low_speed: bool,
    req_type: u8,
    request: u8,
    value: u16,
    index: u16,
    data: &mut [u8],
    gone: &AtomicBool,
) -> Result<usize, XferErr> {
    let mut last = XferErr::Io;
    for _ in 0..3 {
        match control_once(hw, addr, mps, low_speed, req_type, request, value, index, data, gone) {
            Err(XferErr::Io) => {
                last = XferErr::Io;
                thread::sleep(Duration::from_millis(5));
            }
            r => return r,
        }
    }
    Err(last)
}

/// Control transfer on endpoint 0; `data` is read into (device-to-host) or sent (host-to-device).
fn control_once(
    hw: &Hw,
    addr: u8,
    mps: u16,
    low_speed: bool,
    req_type: u8,
    request: u8,
    value: u16,
    index: u16,
    data: &mut [u8],
    gone: &AtomicBool,
) -> Result<usize, XferErr> {
    let dir_in = req_type & 0x80 != 0;
    let deadline = Some(Instant::now() + Duration::from_millis(1500));
    let mut setup = ctrl_setup(req_type, request, value, index, data.len() as u16);
    let base = Xact { addr, ep: 0, dir_in: false, ty: TY_CONTROL, mps, pid: PID_SETUP, low_speed };
    packet(hw, &base, &mut setup, 8, deadline, gone, false)?;
    let mut total = 0usize;
    let mut pid = PID_DATA1;
    if !data.is_empty() {
        let x = Xact { dir_in, pid, ..base };
        let mut x = x;
        while total < data.len() {
            let n = (data.len() - total).min(mps as usize);
            x.pid = pid;
            let got = packet(hw, &x, &mut data[total..], n, deadline, gone, false)?;
            pid = if pid == PID_DATA1 { PID_DATA0 } else { PID_DATA1 };
            total += got;
            if dir_in && got < n {
                break;
            }
        }
    }
    // Status stage: ZLP in the opposite direction, DATA1.
    let x = Xact { dir_in: !dir_in, pid: PID_DATA1, ..base };
    let mut none = [0u8; 0];
    packet(hw, &x, &mut none, 0, deadline, gone, false)?;
    Ok(total)
}

/// IN transfer on a bulk/interrupt endpoint. Reads until `buf` is full or a short packet ends it.
/// Returns (bytes, short packet seen). NAKs retry until the device goes away (blocking read).
/// One transfer at a time per endpoint direction: serializes data-toggle handling and stops N parked readers
/// from all polling the same NAKing endpoint.
/// Per-endpoint-direction lock; the value counts the transfers completed on it (the `xfer` sequence number).
fn ep_lock(addr: u8, ep: u8, dir_in: bool) -> Arc<Mutex<u64>> {
    static LOCKS: std::sync::OnceLock<Mutex<HashMap<(u8, u8, bool), Arc<Mutex<u64>>>>> = std::sync::OnceLock::new();
    LOCKS.get_or_init(|| Mutex::new(HashMap::new())).lock().unwrap().entry((addr, ep, dir_in)).or_default().clone()
}

pub fn bulk_in(hw: &Hw, dev: &Mutex<Dev>, ep: u8, dci: u8, mps: u16, buf: &mut [u8]) -> Result<(usize, bool), XferErr> {
    bulk_in_seq(hw, dev, ep, dci, mps, buf).map(|(n, short, _)| (n, short))
}

/// Like `bulk_in`, also returning the sequence number of this transfer on the endpoint (assigned while the
/// endpoint is held, so it is the order the data came off the wire).
pub fn bulk_in_seq(hw: &Hw, dev: &Mutex<Dev>, ep: u8, dci: u8, mps: u16, buf: &mut [u8]) -> Result<(usize, bool, u64), XferErr> {
    let (addr, ls, gone_flag) = {
        let d = dev.lock().unwrap();
        (d.addr, d.low_speed, &d.gone as *const AtomicBool)
    };
    // SAFETY: the Dev is kept alive by the caller's Arc for the duration of this call.
    let gone = unsafe { &*gone_flag };
    let intr = dev.lock().unwrap().endpoint(dci).map(|e| e.attributes & 3 == 3).unwrap_or(false);
    let lock = ep_lock(addr, ep, true);
    let mut g = lock.lock().unwrap();
    let mut total = 0;
    let mut short = false;
    loop {
        let remaining = buf.len() - total;
        if remaining == 0 && total != 0 {
            break;
        }
        // Multi-packet IN needs the DMA engine (FIFO-popping multi-packet IN is not reliable).
        let n = remaining.min(if hw.is_dma() { MAX_PKTS } else { 1 } * mps as usize);
        let toggle = dev.lock().unwrap().eps.get(&dci).map(|e| e.toggle).unwrap_or(0);
        let x = Xact { addr, ep, dir_in: true, ty: TY_BULK, mps, pid: if toggle == 0 { PID_DATA0 } else { PID_DATA1 }, low_speed: ls };
        let r = packet_n(hw, &x, &mut buf[total..], n, None, gone, intr);
        match r {
            Ok((got, pkts, done, next_pid)) => {
                if pkts > 0 {
                    if let Some(e) = dev.lock().unwrap().eps.get_mut(&dci) {
                        e.toggle = (next_pid == PID_DATA1) as u8;
                    }
                }
                total += got;
                if done && got < n {
                    // A short packet (or ZLP) ended the transfer.
                    short = true;
                    break;
                }
                if total == buf.len() {
                    break;
                }
            }
            Err(XferErr::Stall) => {
                if let Some(e) = dev.lock().unwrap().eps.get_mut(&dci) {
                    e.halted = true;
                }
                return Err(XferErr::Stall);
            }
            Err(e) => return Err(e),
        }
    }
    let seq = *g;
    *g += 1;
    Ok((total, short, seq))
}

pub fn bulk_out(hw: &Hw, dev: &Mutex<Dev>, ep: u8, dci: u8, mps: u16, data: &[u8]) -> Result<usize, XferErr> {
    let (addr, ls, gone_flag) = {
        let d = dev.lock().unwrap();
        (d.addr, d.low_speed, &d.gone as *const AtomicBool)
    };
    let gone = unsafe { &*gone_flag };
    let lock = ep_lock(addr, ep, false);
    let _g = lock.lock().unwrap();
    let mut total = 0;
    let mut buf = data.to_vec();
    let mut first = true;
    // A zero-length write sends one ZLP; a multiple of mps gets no trailing ZLP (the caller asks for it explicitly).
    while total < data.len() || (first && data.is_empty()) {
        first = false;
        let n = (data.len() - total).min(MAX_PKTS * mps as usize);
        let toggle = dev.lock().unwrap().eps.get(&dci).map(|e| e.toggle).unwrap_or(0);
        let x = Xact { addr, ep, dir_in: false, ty: TY_BULK, mps, pid: if toggle == 0 { PID_DATA0 } else { PID_DATA1 }, low_speed: ls };
        match packet_n(hw, &x, &mut buf[total..], n, None, gone, false) {
            Ok((done_bytes, pkts, _, next_pid)) => {
                if pkts > 0 {
                    if let Some(e) = dev.lock().unwrap().eps.get_mut(&dci) {
                        e.toggle = (next_pid == PID_DATA1) as u8;
                    }
                }
                total += done_bytes;
            }
            Err(XferErr::Stall) => {
                if let Some(e) = dev.lock().unwrap().eps.get_mut(&dci) {
                    e.halted = true;
                }
                return Err(XferErr::Stall);
            }
            Err(e) => return Err(e),
        }
    }
    Ok(total)
}

// ---- descriptors ----

fn parse_config(raw: &[u8]) -> Option<ConfDesc> {
    if raw.len() < 9 || raw[1] != 2 {
        return None;
    }
    let mut conf = ConfDesc {
        kind: raw[1],
        configuration_value: raw[5],
        configuration: None,
        attributes: raw[7],
        max_power: raw[8],
        interface_descs: SmallVec::new(),
        unknown_descs: SmallVec::new(),
    };
    let mut i = raw[0] as usize;
    let mut cur: Option<IfDesc> = None;
    while i + 2 <= raw.len() {
        let len = raw[i] as usize;
        let kind = raw[i + 1];
        if len < 2 || i + len > raw.len() {
            break;
        }
        let d = &raw[i..i + len];
        match kind {
            4 if len >= 9 => {
                if let Some(c) = cur.take() {
                    conf.interface_descs.push(c);
                }
                cur = Some(IfDesc {
                    kind,
                    number: d[2],
                    alternate_setting: d[3],
                    class: d[5],
                    sub_class: d[6],
                    protocol: d[7],
                    interface_str: None,
                    endpoints: SmallVec::new(),
                    unknown_descs: SmallVec::new(),
                });
            }
            5 if len >= 7 => {
                if let Some(c) = cur.as_mut() {
                    let e = EndpDesc {
                        kind,
                        address: d[2],
                        attributes: d[3],
                        max_packet_size: u16le(d, 4),
                        interval: d[6],
                        ssc: None,
                        sspc: None,
                    };
                    if !c.endpoints.contains(&e) {
                        c.endpoints.push(e);
                    }
                }
            }
            _ => {
                let u = UnknownDesc { len: d[0], kind, all_bytes: d.to_vec() };
                match cur.as_mut() {
                    Some(c) => c.unknown_descs.push(u),
                    None => conf.unknown_descs.push(u),
                }
            }
        }
        i += len;
    }
    if let Some(c) = cur.take() {
        if !conf.interface_descs.contains(&c) {
            conf.interface_descs.push(c);
        }
    }
    Some(conf)
}

/// Address a device sitting at address 0 (just reset) and read its descriptors.
fn e(what: &'static str) -> impl Fn(XferErr) -> String {
    move |err| format!("{what}: {err:?}")
}

pub fn enumerate(hw: &Hw, new_addr: u8, low_speed: bool) -> Result<Dev, String> {
    let gone = AtomicBool::new(false);
    let mut d8 = [0u8; 8];
    control(hw, 0, 64, low_speed, 0x80, 0x06, 0x0100, 0, &mut d8, &gone).map_err(e("GET_DESCRIPTOR(8) at address 0"))?;
    let mps0 = if d8[7] == 0 { 64 } else { d8[7] as u16 };
    control(hw, 0, mps0, low_speed, 0x00, 0x05, new_addr as u16, 0, &mut [], &gone).map_err(e("SET_ADDRESS"))?;
    thread::sleep(Duration::from_millis(10));
    let mut d = [0u8; 18];
    control(hw, new_addr, mps0, low_speed, 0x80, 0x06, 0x0100, 0, &mut d, &gone).map_err(e("GET_DESCRIPTOR(device)"))?;
    let nconf = d[17].max(1);
    let mut config_descs = SmallVec::new();
    for idx in 0..nconf {
        let mut h = [0u8; 9];
        control(hw, new_addr, mps0, low_speed, 0x80, 0x06, 0x0200 | idx as u16, 0, &mut h, &gone).map_err(e("GET_DESCRIPTOR(config hdr)"))?;
        let total = (u16le(&h, 2) as usize).clamp(9, 4096);
        let mut raw = vec![0u8; total];
        control(hw, new_addr, mps0, low_speed, 0x80, 0x06, 0x0200 | idx as u16, 0, &mut raw, &gone).map_err(e("GET_DESCRIPTOR(config)"))?;
        config_descs.push(parse_config(&raw).ok_or("bad configuration descriptor")?);
    }
    let desc = DevDesc {
        kind: d[1],
        usb: u16le(&d, 2),
        class: d[4],
        sub_class: d[5],
        protocol: d[6],
        packet_size: d[7],
        vendor: u16le(&d, 8),
        product: u16le(&d, 10),
        release: u16le(&d, 12),
        manufacturer_str: None,
        product_str: None,
        serial_str: None,
        config_descs,
    };
    log::info!(
        "dwc2: device at address {new_addr}: {:04x}:{:04x} class {}.{}.{} usb {:x}, {} config(s), ep0 mps {mps0}",
        desc.vendor, desc.product, desc.class, desc.sub_class, desc.protocol, desc.usb, desc.config_descs.len()
    );
    let mut eps = HashMap::new();
    eps.insert(1u8, Ep { toggle: 0, halted: false, st: IfState::Init });
    Ok(Dev {
        addr: new_addr,
        low_speed,
        desc,
        mps0,
        state: PortState::Addressed,
        config_value: 0,
        eps,
        gone,
        children: Vec::new(),
    })
}

pub fn endpoint_status(ep: &Ep) -> EndpointStatus {
    if ep.halted {
        EndpointStatus::Halted
    } else {
        EndpointStatus::Enabled
    }
}

// ---- subdriver spawning (drivers.toml of xhcid) ----

#[derive(Clone, Deserialize)]
struct DriverConfig {
    name: String,
    class: u8,
    subclass: i16,
    protocol: Option<u8>,
    ids: Option<BTreeMap<String, Vec<u16>>>,
    command: Vec<String>,
}

#[derive(Clone, Deserialize)]
struct DriversConfig {
    drivers: Vec<DriverConfig>,
}

fn load_drivers_config() -> Vec<DriverConfig> {
    let mut out = Vec::new();
    let files = config::config("xhcid").unwrap_or_default().into_iter().chain(config::config_for_initfs("xhcid").unwrap_or_default());
    for file in files {
        match std::fs::read(&file).map_err(|e| e.to_string()).and_then(|b| toml::from_slice::<DriversConfig>(&b).map_err(|e| e.to_string())) {
            Ok(c) => out.extend(c.drivers),
            Err(err) => log::warn!("dwc2: config {}: {err}", file.display()),
        }
    }
    out
}

static SPAWN_LOCK: Mutex<()> = Mutex::new(());

/// Start the class drivers matching each interface (alternate setting 0) of the first configuration.
pub fn spawn_drivers(scheme: &str, port: PortId, dev: &DevDesc) -> Vec<Child> {
    let drivers = load_drivers_config();
    let mut children = Vec::new();
    let Some(conf) = dev.config_descs.first() else { return children };
    for ifd in conf.interface_descs.iter().filter(|i| i.alternate_setting == 0) {
        let Some(driver) = drivers.iter().find(|d| {
            if let Some(ids) = &d.ids {
                let found = ids.iter().any(|(v, devs)| {
                    i64::from_str_radix(v.trim_start_matches("0x"), 16).map(|v| v as u16 == dev.vendor).unwrap_or(false)
                        && devs.contains(&dev.product)
                });
                if !found {
                    return false;
                }
            }
            d.class == ifd.class
                && u8::try_from(d.subclass).map(|s| s == ifd.sub_class).unwrap_or(true)
                && d.protocol.map(|p| p == ifd.protocol).unwrap_or(true)
        }) else {
            log::debug!("dwc2: no driver for port {port} iface {} class {}.{}.{}", ifd.number, ifd.class, ifd.sub_class, ifd.protocol);
            continue;
        };
        log::info!("dwc2: loading subdriver \"{}\" for port {port} iface {}", driver.name, ifd.number);
        let Some((cmd, args)) = driver.command.split_first() else { continue };
        let cmd = if cmd.starts_with('/') { cmd.clone() } else { format!("/usr/lib/drivers/{cmd}") };
        let args: Vec<String> = args
            .iter()
            .map(|a| {
                a.replace("$SCHEME", scheme)
                    .replace("$PORT", &port.to_string())
                    .replace("$IF_NUM", &ifd.number.to_string())
                    .replace("$IF_PROTO", &ifd.protocol.to_string())
            })
            .collect();
        let _g = SPAWN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let stdin = std::fs::File::open("/scheme/null").map(Stdio::from).unwrap_or_else(|_| Stdio::inherit());
        match Command::new(&cmd).args(&args).stdin(stdin).spawn() {
            Ok(c) => children.push(c),
            Err(err) => log::warn!("dwc2: failed to spawn {cmd}: {err}"),
        }
    }
    children
}
