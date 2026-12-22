//! The `usb.*` scheme, same layout and protocol as xhcid (port<n>/{descriptors,state,request,configure,attach,
//! detach,endpoints/<dci>/{ctl,data,xfer}}), so the hub, HID, storage and network class drivers work unchanged.

use std::collections::HashMap;
use std::io::Write;
use std::sync::atomic::{AtomicU8, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::thread;
use std::time::Duration;

use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use scheme_utils::FpathWriter;
use syscall::schemev2::NewFdFlags;
use syscall::{
    Error, Result, Stat, EACCES, EBADF, EBADMSG, EINVAL, EIO, EISDIR, ENOENT, EOPNOTSUPP, EPIPE, MODE_CHR, MODE_DIR,
    MODE_FILE, O_DIRECTORY, O_STAT,
};
use xhcid_interface::{
    ConfigureEndpointsReq, PortId, PortReq, PortReqDirection, PortReqRecipient, PortReqTy, PortState,
    PortTransferStatus, PortTransferStatusKind, XhciEndpCtlDirection, XhciEndpCtlReq, XhciEndpCtlRes,
};

use crate::hw::Hw;
use crate::usbdev::{self, Dev, Ep, IfState, XferErr};

static INFLIGHT: AtomicUsize = AtomicUsize::new(0);

pub struct Dwc2 {
    pub hw: Hw,
    pub scheme_name: String,
    devs: Mutex<HashMap<PortId, Arc<Mutex<Dev>>>>,
    handles: Mutex<HashMap<usize, Handle>>,
    next_handle: AtomicUsize,
    next_addr: AtomicU8,
    me: Weak<Dwc2>,
}

#[derive(Debug, Clone)]
enum ReqState {
    Init,
    DevBytes(PortReq),
    HostBytes(PortReq),
}

#[derive(Debug, Clone)]
enum Handle {
    Root,
    Top,
    Port(PortId),
    Desc(PortId, Vec<u8>),
    State(PortId),
    Req(PortId, ReqState),
    Configure(PortId),
    Attach(PortId),
    Detach(PortId),
    Endpoints(PortId),
    EpRoot(PortId, u8),
    Ctl(PortId, u8),
    Data(PortId, u8),
    Xfer(PortId, u8),
}

impl Handle {
    fn path(&self) -> String {
        match self {
            Handle::Root | Handle::Top => String::new(),
            Handle::Port(p) => format!("port{p}"),
            Handle::Desc(p, _) => format!("port{p}/descriptors"),
            Handle::State(p) => format!("port{p}/state"),
            Handle::Req(p, _) => format!("port{p}/request"),
            Handle::Configure(p) => format!("port{p}/configure"),
            Handle::Attach(p) => format!("port{p}/attach"),
            Handle::Detach(p) => format!("port{p}/detach"),
            Handle::Endpoints(p) => format!("port{p}/endpoints"),
            Handle::EpRoot(p, e) => format!("port{p}/endpoints/{e}"),
            Handle::Ctl(p, e) => format!("port{p}/endpoints/{e}/ctl"),
            Handle::Data(p, e) => format!("port{p}/endpoints/{e}/data"),
            Handle::Xfer(p, e) => format!("port{p}/endpoints/{e}/xfer"),
        }
    }
    fn is_dir(&self) -> bool {
        matches!(self, Handle::Root | Handle::Top | Handle::Port(_) | Handle::Endpoints(_) | Handle::EpRoot(_, _))
    }
}

fn xerr(e: XferErr) -> Error {
    match e {
        XferErr::Stall => Error::new(EPIPE),
        XferErr::Gone => Error::new(ENOENT),
        XferErr::Io => Error::new(EIO),
    }
}

impl Dwc2 {
    pub fn new(hw: Hw, scheme_name: String) -> Arc<Self> {
        Arc::new_cyclic(|me| Self {
            me: me.clone(),
            hw,
            scheme_name,
            devs: Mutex::new(HashMap::new()),
            handles: Mutex::new(HashMap::new()),
            next_handle: AtomicUsize::new(1),
            next_addr: AtomicU8::new(1),
        })
    }

    fn dev(&self, port: PortId) -> Result<Arc<Mutex<Dev>>> {
        self.devs.lock().unwrap().get(&port).cloned().ok_or(Error::new(ENOENT))
    }

    fn alloc_addr(&self) -> u8 {
        let a = self.next_addr.fetch_add(1, Ordering::Relaxed);
        if a >= 127 {
            self.next_addr.store(1, Ordering::Relaxed);
        }
        (a % 127).max(1)
    }

    fn add_device(&self, port: PortId, dev: Dev) {
        let desc = dev.desc.clone();
        let dev = Arc::new(Mutex::new(dev));
        self.devs.lock().unwrap().insert(port, dev.clone());
        // Class drivers open the port right away (configure request): spawn off the request thread.
        let this = self.me.upgrade().expect("dwc2d alive");
        thread::spawn(move || {
            let children = usbdev::spawn_drivers(&this.scheme_name, port, &desc);
            dev.lock().unwrap().children.extend(children);
        });
    }

    /// Root port watcher: enumerates a device when one connects, drops it when it goes away.
    pub fn watch_root_port(self: &Arc<Self>) -> ! {
        let port = PortId { root_hub_port_num: 1, route_string: 0 };
        let mut failed_at_connect = false;
        let mut tick = 0u32;
        loop {
            let slept = std::time::Instant::now();
            thread::sleep(Duration::from_millis(200));
            let el = slept.elapsed();
            if el > Duration::from_millis(500) {
                static LATE: AtomicUsize = AtomicUsize::new(0);
                if LATE.fetch_add(1, Ordering::Relaxed) < 60 {
                    log::warn!("dwc2: scheduler stall: 200 ms sleep took {el:?}");
                }
            }
            tick += 1;
            if tick % 25 == 0 {
                let mut r = [0u128; 3];
                for (i, ms) in [1u64, 10, 50].iter().enumerate() {
                    let t = std::time::Instant::now();
                    for _ in 0..5 {
                        thread::sleep(Duration::from_millis(*ms));
                    }
                    r[i] = t.elapsed().as_micros() / 5;
                }
                log::info!("dwc2: sleep probe: 1ms->{}us 10ms->{}us 50ms->{}us", r[0], r[1], r[2]);
                let g = |i: usize| usbdev::ST[i].swap(0, Ordering::Relaxed);
                let (ip, ib, it, op, ob, ot, wc, wt) = (g(0), g(1), g(2), g(3), g(4), g(5), g(6), g(7));
                if ip + op > 0 {
                    log::info!("dwc2: 5s: IN {ip} pkts {ib} B {it} us; OUT {op} pkts {ob} B {ot} us; writes {wc} {wt} us; parked reads {}", INFLIGHT.load(Ordering::Relaxed));
                }
            }
            let st = self.hw.port_status();
            let have = self.devs.lock().unwrap().contains_key(&port);
            if st.connected && !have && !failed_at_connect {
                match self.hw.port_reset() {
                    Ok(st) => {
                        log::info!("dwc2: root port connected, speed {}", ["high", "full", "low", "?"][st.speed as usize & 3]);
                        let addr = self.alloc_addr();
                        match usbdev::enumerate(&self.hw, addr, st.speed == 2) {
                            Ok(dev) => self.add_device(port, dev),
                            Err(err) => {
                                log::error!("dwc2: enumeration failed: {err}");
                                failed_at_connect = true;
                            }
                        }
                    }
                    Err(err) => {
                        log::error!("dwc2: port reset failed: {err}");
                        failed_at_connect = true;
                    }
                }
            } else if !st.connected {
                failed_at_connect = false;
                if have {
                    log::info!("dwc2: root port disconnected");
                    self.remove_device(port);
                }
            }
        }
    }

    fn remove_device(&self, port: PortId) {
        let removed: Vec<(PortId, Arc<Mutex<Dev>>)> = {
            let mut devs = self.devs.lock().unwrap();
            let doomed: Vec<PortId> = devs
                .keys()
                .filter(|p| p.root_hub_port_num == port.root_hub_port_num && is_descendant_or_self(**p, port))
                .copied()
                .collect();
            doomed.into_iter().filter_map(|p| devs.remove(&p).map(|d| (p, d))).collect()
        };
        for (_, d) in removed {
            let mut d = d.lock().unwrap();
            d.gone.store(true, Ordering::Relaxed);
            for c in d.children.iter_mut() {
                let _ = c.kill();
            }
        }
    }

    fn top_listing(&self) -> Vec<u8> {
        let mut out = Vec::new();
        let mut ports: Vec<PortId> = self.devs.lock().unwrap().keys().copied().collect();
        ports.sort();
        for p in ports {
            writeln!(out, "port{p}").unwrap();
        }
        out
    }

    fn parse_port(s: &str) -> Result<PortId> {
        s.strip_prefix("port").ok_or(Error::new(ENOENT))?.parse::<PortId>().map_err(|_| Error::new(ENOENT))
    }

    fn open_path(&self, path: &str) -> Result<Handle> {
        let path = path.trim_matches('/');
        if path.is_empty() {
            return Ok(Handle::Top);
        }
        let parts: Vec<&str> = path.split('/').collect();
        let port = Self::parse_port(parts[0])?;
        // attach on a hub's downstream port has no device yet.
        if parts.len() == 2 && (parts[1] == "attach" || parts[1] == "detach") {
            return Ok(if parts[1] == "attach" { Handle::Attach(port) } else { Handle::Detach(port) });
        }
        let dev = self.dev(port)?;
        Ok(match parts.as_slice() {
            [_] => Handle::Port(port),
            [_, "descriptors"] => {
                let d = dev.lock().unwrap();
                Handle::Desc(port, serde_json::to_vec(&d.desc).map_err(|_| Error::new(EIO))?)
            }
            [_, "state"] => Handle::State(port),
            [_, "request"] => Handle::Req(port, ReqState::Init),
            [_, "configure"] => Handle::Configure(port),
            [_, "endpoints"] => Handle::Endpoints(port),
            [_, "endpoints", n] => Handle::EpRoot(port, n.parse().map_err(|_| Error::new(ENOENT))?),
            [_, "endpoints", n, kind] => {
                let n: u8 = n.parse().map_err(|_| Error::new(ENOENT))?;
                if n != 0 && dev.lock().unwrap().endpoint(n).is_none() {
                    return Err(Error::new(ENOENT));
                }
                match *kind {
                    "ctl" => Handle::Ctl(port, n),
                    "data" => Handle::Data(port, n),
                    "xfer" => Handle::Xfer(port, n),
                    _ => return Err(Error::new(ENOENT)),
                }
            }
            _ => return Err(Error::new(ENOENT)),
        })
    }

    fn dir_listing(&self, h: &Handle) -> Vec<u8> {
        let mut out = Vec::new();
        match h {
            Handle::Top => out = self.top_listing(),
            Handle::Port(_) => {
                out.extend_from_slice(b"descriptors\nendpoints\nstate\nrequest\nconfigure\n");
            }
            Handle::Endpoints(p) => {
                if let Ok(d) = self.dev(*p) {
                    let d = d.lock().unwrap();
                    let cfg = d
                        .desc
                        .config_descs
                        .iter()
                        .find(|c| c.configuration_value == d.config_value)
                        .or_else(|| d.desc.config_descs.first());
                    let count = cfg.map(|c| c.interface_descs.iter().map(|i| i.endpoints.len()).sum::<usize>()).unwrap_or(0);
                    let v: Vec<u8> = (0..=count as u8).collect();
                    for n in v {
                        writeln!(out, "{n}").unwrap();
                    }
                }
            }
            Handle::EpRoot(..) => out.extend_from_slice(b"ctl\ndata\nxfer\n"),
            _ => {}
        }
        out
    }

    fn state_text(&self, p: PortId) -> Result<String> {
        Ok(self.dev(p)?.lock().unwrap().state.as_str().to_string())
    }

    // ---- request ----

    fn do_request(&self, port: PortId, req: &PortReq, data: &mut [u8]) -> Result<usize> {
        let dev = self.dev(port)?;
        let (addr, mps0, ls, gone) = {
            let d = dev.lock().unwrap();
            (d.addr, d.mps0, d.low_speed, &d.gone as *const std::sync::atomic::AtomicBool)
        };
        let gone = unsafe { &*gone };
        let dir = if req.direction == PortReqDirection::DeviceToHost { 0x80 } else { 0 };
        let ty = match req.req_type {
            PortReqTy::Standard => 0,
            PortReqTy::Class => 1,
            PortReqTy::Vendor => 2,
        } << 5;
        let rcpt = match req.req_recipient {
            PortReqRecipient::Device => 0,
            PortReqRecipient::Interface => 1,
            PortReqRecipient::Endpoint => 2,
            PortReqRecipient::Other => 3,
            PortReqRecipient::VendorSpecific => 31,
        };
        let n = if req.transfers_data { data.len().min(req.length as usize) } else { 0 };
        let r = usbdev::control(&self.hw, addr, mps0, ls, dir | ty | rcpt, req.request, req.value, req.index, &mut data[..n], gone)
            .map_err(xerr)?;
        // SET_CONFIGURATION through the request file keeps the port state right.
        if req.request == 9 && dir == 0 && ty == 0 && rcpt == 0 {
            let mut d = dev.lock().unwrap();
            d.config_value = req.value as u8;
            d.state = if req.value != 0 { PortState::Configured } else { PortState::Addressed };
        }
        Ok(r)
    }

    // ---- configure ----

    fn configure(&self, port: PortId, buf: &[u8]) -> Result<()> {
        let req: ConfigureEndpointsReq = serde_json::from_slice(buf).map_err(|_| Error::new(EBADMSG))?;
        let dev = self.dev(port)?;
        let (addr, mps0, ls, value, eps, gone) = {
            let d = dev.lock().unwrap();
            // Clients pass the configuration *value* (xhcid accepts that); fall back to an index.
            let conf = d
                .desc
                .config_descs
                .iter()
                .find(|c| c.configuration_value == req.config_desc)
                .or_else(|| d.desc.config_descs.get(req.config_desc as usize))
                .ok_or(Error::new(EINVAL))?;
            let mut eps: Vec<u8> = Vec::new();
            let mut n = 0u8;
            for i in &conf.interface_descs {
                let sel = req.interface_desc.map(|x| x == i.number).unwrap_or(true)
                    && req.alternate_setting.map(|a| a == i.alternate_setting).unwrap_or(i.alternate_setting == 0);
                for _ in &i.endpoints {
                    n += 1;
                    if sel {
                        eps.push(n);
                    }
                }
            }
            (d.addr, d.mps0, d.low_speed, conf.configuration_value, eps, &d.gone as *const std::sync::atomic::AtomicBool)
        };
        let gone = unsafe { &*gone };
        let current = dev.lock().unwrap().config_value;
        if current != value {
            usbdev::control(&self.hw, addr, mps0, ls, 0x00, 0x09, value as u16, 0, &mut [], gone).map_err(xerr)?;
        }
        if let (Some(i), Some(a)) = (req.interface_desc, req.alternate_setting) {
            if a != 0 || current == value {
                usbdev::control(&self.hw, addr, mps0, ls, 0x01, 0x0B, a as u16, i as u16, &mut [], gone).map_err(xerr)?;
            }
        }
        let mut d = dev.lock().unwrap();
        d.config_value = value;
        d.state = PortState::Configured;
        for e in eps {
            d.eps.entry(e).or_insert(Ep { toggle: 0, halted: false, st: IfState::Init });
            // new alternate setting: fresh data toggles
            if let Some(ep) = d.eps.get_mut(&e) {
                ep.toggle = 0;
                ep.halted = false;
                ep.st = IfState::Init;
            }
        }
        Ok(())
    }

    // ---- attach / detach ----

    fn attach(&self, port: PortId, speed: Option<u8>) -> Result<()> {
        if port.route_string == 0 {
            return Ok(()); // the root port is handled by the watcher
        }
        if self.devs.lock().unwrap().contains_key(&port) {
            return Ok(());
        }
        let ls = match speed {
            Some(3) | None => false,
            Some(s) => {
                log::error!("dwc2: port {port}: speed id {s} device behind a hub needs split transactions (unsupported)");
                return Err(Error::new(EOPNOTSUPP));
            }
        };
        let addr = self.alloc_addr();
        match usbdev::enumerate(&self.hw, addr, ls) {
            Ok(dev) => {
                self.add_device(port, dev);
                Ok(())
            }
            Err(err) => {
                log::error!("dwc2: attach {port} failed: {err}");
                Err(Error::new(EIO))
            }
        }
    }

    // ---- endpoint ctl/data ----

    fn ep_params(&self, port: PortId, dci: u8) -> Result<(Arc<Mutex<Dev>>, u8, u16, bool)> {
        let dev = self.dev(port)?;
        let (ep_addr, mps, dir_in) = if dci == 0 {
            (0u8, dev.lock().unwrap().mps0, true)
        } else {
            let e = dev.lock().unwrap().endpoint(dci).ok_or(Error::new(ENOENT))?;
            (e.address & 0x7F, e.max_packet_size & 0x7FF, e.address & 0x80 != 0)
        };
        Ok((dev, ep_addr, mps, dir_in))
    }

    fn ctl_write(&self, port: PortId, dci: u8, buf: &[u8]) -> Result<usize> {
        let (dev, ep_addr, mps, dir_in) = self.ep_params(port, dci)?;
        let req: XhciEndpCtlReq = serde_json::from_slice(buf).map_err(|_| Error::new(EBADMSG))?;
        match req {
            XhciEndpCtlReq::Transfer { direction, count } => {
                match direction {
                    XhciEndpCtlDirection::NoData => {
                        // zero-length packet
                        let r = if dir_in {
                            usbdev::bulk_in(&self.hw, &dev, ep_addr, dci, mps, &mut [])
                                .map(|_| PortTransferStatus { kind: PortTransferStatusKind::Success, bytes_transferred: 0 })
                        } else {
                            usbdev::bulk_out(&self.hw, &dev, ep_addr, dci, mps, &[])
                                .map(|_| PortTransferStatus { kind: PortTransferStatusKind::Success, bytes_transferred: 0 })
                        };
                        let status = match r {
                            Ok(s) => s,
                            Err(XferErr::Stall) => PortTransferStatus { kind: PortTransferStatusKind::Stalled, bytes_transferred: 0 },
                            Err(e) => return Err(xerr(e)),
                        };
                        set_st(&dev, dci, IfState::WaitingForResult(status));
                    }
                    d => {
                        let dir = Some(d == XhciEndpCtlDirection::In);
                        set_st(&dev, dci, IfState::WaitingForDataPipe { dir_in: dir, total: count, done: 0 });
                    }
                }
                Ok(buf.len())
            }
            XhciEndpCtlReq::Reset { no_clear_feature } => {
                if !no_clear_feature {
                    let d = dev.lock().unwrap();
                    let (addr, mps0, ls, gone) = (d.addr, d.mps0, d.low_speed, &d.gone as *const std::sync::atomic::AtomicBool);
                    drop(d);
                    let epaddr = if dci == 0 { 0 } else { ep_addr | if dir_in { 0x80 } else { 0 } };
                    let _ = usbdev::control(&self.hw, addr, mps0, ls, 0x02, 0x01, 0, epaddr as u16, &mut [], unsafe { &*gone });
                }
                if let Some(e) = dev.lock().unwrap().eps.get_mut(&dci) {
                    e.toggle = 0;
                    e.halted = false;
                    e.st = IfState::Init;
                }
                Ok(buf.len())
            }
            XhciEndpCtlReq::Status => {
                set_st(&dev, dci, IfState::WaitingForStatus);
                Ok(buf.len())
            }
            _ => Err(Error::new(EBADMSG)),
        }
    }

    fn ctl_read(&self, port: PortId, dci: u8, buf: &mut [u8]) -> Result<usize> {
        let dev = self.dev(port)?;
        let res = {
            let mut d = dev.lock().unwrap();
            let ep = d.eps.get_mut(&dci).ok_or(Error::new(EBADF))?;
            match ep.st {
                IfState::Init => XhciEndpCtlRes::Idle,
                IfState::WaitingForStatus => {
                    ep.st = IfState::Init;
                    XhciEndpCtlRes::Status(usbdev::endpoint_status(ep))
                }
                IfState::WaitingForDataPipe { .. } => XhciEndpCtlRes::Pending,
                IfState::WaitingForResult(s) => {
                    ep.st = IfState::Init;
                    XhciEndpCtlRes::TransferResult(s)
                }
            }
        };
        let json = serde_json::to_vec(&res).map_err(|_| Error::new(EIO))?;
        let n = json.len().min(buf.len());
        buf[..n].copy_from_slice(&json[..n]);
        Ok(n)
    }

    fn data_io(&self, port: PortId, dci: u8, buf: &mut [u8], write: bool) -> Result<usize> {
        let (dev, ep_addr, mps, _) = self.ep_params(port, dci)?;
        let (dir_in, total, done) = {
            let d = dev.lock().unwrap();
            match d.eps.get(&dci).map(|e| e.st) {
                Some(IfState::WaitingForDataPipe { dir_in: Some(i), total, done }) => (i, total, done),
                _ => return Err(Error::new(EBADF)),
            }
        };
        if write == dir_in {
            return Err(Error::new(EBADF));
        }
        let left = (total - done) as usize;
        let n = buf.len().min(left);
        let (moved, short, stalled) = if write {
            match usbdev::bulk_out(&self.hw, &dev, ep_addr, dci, mps, &buf[..n]) {
                Ok(m) => (m, false, false),
                Err(XferErr::Stall) => (0, false, true),
                Err(e) => {
                    set_st(&dev, dci, IfState::Init);
                    return Err(xerr(e));
                }
            }
        } else {
            match usbdev::bulk_in(&self.hw, &dev, ep_addr, dci, mps, &mut buf[..n]) {
                Ok((m, s)) => (m, s, false),
                Err(XferErr::Stall) => (0, false, true),
                Err(e) => {
                    set_st(&dev, dci, IfState::Init);
                    return Err(xerr(e));
                }
            }
        };
        let done = done + moved as u32;
        if stalled || short || done >= total {
            let kind = if stalled {
                PortTransferStatusKind::Stalled
            } else if short && done < total {
                PortTransferStatusKind::ShortPacket
            } else {
                PortTransferStatusKind::Success
            };
            set_st(&dev, dci, IfState::WaitingForResult(PortTransferStatus { kind, bytes_transferred: done }));
        } else {
            set_st(&dev, dci, IfState::WaitingForDataPipe { dir_in: Some(dir_in), total, done });
        }
        Ok(moved)
    }
}

fn set_st(dev: &Mutex<Dev>, dci: u8, st: IfState) {
    let mut d = dev.lock().unwrap();
    d.eps.entry(dci).or_insert(Ep { toggle: 0, halted: false, st: IfState::Init }).st = st;
}

fn is_descendant_or_self(p: PortId, anc: PortId) -> bool {
    let depth = anc.hub_depth() as u32;
    let mask = if depth == 0 { 0 } else { (1u32 << (4 * depth)) - 1 };
    p.route_string & mask == anc.route_string
}

impl SchemeSync for &Dwc2 {
    fn scheme_root(&mut self) -> Result<usize> {
        let fd = self.next_handle.fetch_add(1, Ordering::Relaxed);
        self.handles.lock().unwrap().insert(fd, Handle::Root);
        Ok(fd)
    }

    fn openat(&mut self, dirfd: usize, path: &str, flags: usize, fcntl_flags: u32, ctx: &CallerCtx) -> Result<OpenResult> {
        let base = match self.handles.lock().unwrap().get(&dirfd).ok_or(Error::new(EBADF))? {
            Handle::Root => String::new(),
            Handle::Port(p) => format!("port{p}/"),
            _ => return Err(Error::new(EACCES)),
        };
        if ctx.uid != 0 {
            return Err(Error::new(EACCES));
        }
        let flags = flags | fcntl_flags as usize;
        let h = self.open_path(&format!("{base}{}", path.trim_start_matches('/')))?;
        if h.is_dir() && flags & (O_DIRECTORY | O_STAT) == 0 {
            return Err(Error::new(EISDIR));
        }
        let fd = self.next_handle.fetch_add(1, Ordering::Relaxed);
        self.handles.lock().unwrap().insert(fd, h);
        Ok(OpenResult::ThisScheme { number: fd, flags: NewFdFlags::POSITIONED })
    }

    fn fstat(&mut self, id: usize, stat: &mut Stat, _ctx: &CallerCtx) -> Result<()> {
        let h = self.handles.lock().unwrap().get(&id).cloned().ok_or(Error::new(EBADF))?;
        stat.st_mode = if h.is_dir() {
            MODE_DIR
        } else if matches!(h, Handle::Desc(..)) {
            MODE_FILE
        } else {
            MODE_CHR
        };
        stat.st_size = match &h {
            Handle::Desc(_, b) => b.len() as u64,
            Handle::State(p) => self.state_text(*p).map(|s| s.len() as u64).unwrap_or(0),
            Handle::Top | Handle::Port(_) | Handle::Endpoints(_) | Handle::EpRoot(..) => self.dir_listing(&h).len() as u64,
            _ => stat.st_size,
        };
        if matches!(h, Handle::Configure(_) | Handle::Attach(_) | Handle::Detach(_)) {
            stat.st_mode |= 0o200;
        }
        Ok(())
    }

    fn fpath(&mut self, fd: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        let h = self.handles.lock().unwrap().get(&fd).cloned().ok_or(Error::new(EBADF))?;
        FpathWriter::with(buf, "dwc2", |w| {
            write!(w, "{}", h.path()).unwrap();
            Ok(())
        })
    }

    fn read(&mut self, fd: usize, buf: &mut [u8], offset: u64, fcntl_flags: u32, ctx: &CallerCtx) -> Result<usize> {
        INFLIGHT.fetch_add(1, Ordering::Relaxed);
        let r = self.read_inner(fd, buf, offset, fcntl_flags, ctx);
        INFLIGHT.fetch_sub(1, Ordering::Relaxed);
        r
    }

    fn write(&mut self, fd: usize, buf: &[u8], offset: u64, fcntl_flags: u32, ctx: &CallerCtx) -> Result<usize> {
        let t = std::time::Instant::now();
        let r = self.write_inner(fd, buf, offset, fcntl_flags, ctx);
        usbdev::ST[6].fetch_add(1, Ordering::Relaxed);
        usbdev::ST[7].fetch_add(t.elapsed().as_micros() as u64, Ordering::Relaxed);
        r
    }

    fn on_close(&mut self, fd: usize) {
        self.handles.lock().unwrap().remove(&fd);
    }
}

impl Dwc2 {
    fn read_inner(&self, fd: usize, buf: &mut [u8], offset: u64, _fcntl_flags: u32, _ctx: &CallerCtx) -> Result<usize> {
        let h = self.handles.lock().unwrap().get(&fd).cloned().ok_or(Error::new(EBADF))?;
        let offset = offset as usize;
        let copy = |src: &[u8], buf: &mut [u8]| {
            let n = src.len().saturating_sub(offset).min(buf.len());
            buf[..n].copy_from_slice(&src[offset.min(src.len())..offset.min(src.len()) + n]);
            Ok(n)
        };
        match h {
            Handle::Desc(_, b) => copy(&b, buf),
            Handle::State(p) => copy(self.state_text(p)?.as_bytes(), buf),
            Handle::Top | Handle::Port(_) | Handle::Endpoints(_) | Handle::EpRoot(..) => copy(&self.dir_listing(&h), buf),
            Handle::Ctl(p, e) => self.ctl_read(p, e, buf),
            Handle::Data(p, e) => self.data_io(p, e, buf, false),
            Handle::Xfer(p, e) => {
                // 8-byte sequence number, then one IN transfer
                let (dev, ep_addr, mps, _) = self.ep_params(p, e)?;
                if buf.len() < 8 {
                    return Err(Error::new(EINVAL));
                }
                static SEQ: AtomicUsize = AtomicUsize::new(0);
                let (head, body) = buf.split_at_mut(8);
                let (n, _) = usbdev::bulk_in(&self.hw, &dev, ep_addr, e, mps, body).map_err(xerr)?;
                head.copy_from_slice(&(SEQ.fetch_add(1, Ordering::Relaxed) as u64).to_le_bytes());
                Ok(n + 8)
            }
            Handle::Req(p, ReqState::DevBytes(req)) => {
                if buf.len() != req.length as usize {
                    return Err(Error::new(EINVAL));
                }
                let n = self.do_request(p, &req, buf)?;
                self.handles.lock().unwrap().insert(fd, Handle::Req(p, ReqState::Init));
                Ok(n.max(buf.len().min(n)))
            }
            _ => Err(Error::new(EBADF)),
        }
    }

    fn write_inner(&self, fd: usize, buf: &[u8], _offset: u64, _fcntl_flags: u32, _ctx: &CallerCtx) -> Result<usize> {
        let h = self.handles.lock().unwrap().get(&fd).cloned().ok_or(Error::new(EBADF))?;
        match h {
            Handle::Configure(p) => {
                self.configure(p, buf)?;
                Ok(buf.len())
            }
            Handle::Attach(p) => {
                self.attach(p, buf.first().copied().filter(|&s| (1..=15).contains(&s)))?;
                Ok(buf.len())
            }
            Handle::Detach(p) => {
                self.remove_device(p);
                Ok(buf.len())
            }
            Handle::Ctl(p, e) => self.ctl_write(p, e, buf),
            Handle::Data(p, e) => {
                let mut tmp = buf.to_vec();
                self.data_io(p, e, &mut tmp, true)
            }
            Handle::Xfer(p, e) => {
                let (dev, ep_addr, mps, _) = self.ep_params(p, e)?;
                usbdev::bulk_out(&self.hw, &dev, ep_addr, e, mps, buf).map_err(xerr)
            }
            Handle::Req(p, ReqState::Init) => {
                let req: PortReq = serde_json::from_slice(buf).map_err(|_| Error::new(EBADMSG))?;
                if !req.transfers_data {
                    self.do_request(p, &req, &mut [])?;
                } else {
                    let st = if req.direction == PortReqDirection::DeviceToHost {
                        ReqState::DevBytes(req)
                    } else {
                        ReqState::HostBytes(req)
                    };
                    self.handles.lock().unwrap().insert(fd, Handle::Req(p, st));
                }
                Ok(buf.len())
            }
            Handle::Req(p, ReqState::HostBytes(req)) => {
                if buf.len() != req.length as usize {
                    return Err(Error::new(EINVAL));
                }
                let mut tmp = buf.to_vec();
                self.do_request(p, &req, &mut tmp)?;
                self.handles.lock().unwrap().insert(fd, Handle::Req(p, ReqState::Init));
                Ok(buf.len())
            }
            _ => Err(Error::new(EBADF)),
        }
    }
}
