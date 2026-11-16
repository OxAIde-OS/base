#[macro_use]
mod nodes;
mod notifier;

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::ops::ControlFlow;
use std::rc::Rc;
use std::str::FromStr;
use std::{mem, str};

use redox_scheme::scheme::{register_scheme_inner, SchemeSync};
use redox_scheme::{CallerCtx, OpenResult, Socket};
use scheme_utils::{Blocking, HandleMap};
use smoltcp::wire::{EthernetAddress, IpAddress, IpCidr, Ipv4Address};
use syscall::data::Stat;
use syscall::dirent::{DirEntry, DirentBuf, DirentKind};
use syscall::flag::{MODE_DIR, MODE_FILE};
use syscall::schemev2::NewFdFlags;
use syscall::{
    self, Error as SyscallError, EventFlags as SyscallEventFlags, Result as SyscallResult,
};

use self::nodes::*;
use self::notifier::*;
use super::{post_fevent, Interface};
use crate::error::{Error, Result};
use crate::link::DeviceList;
use crate::router::route_table::{RouteTable, Rule};

const WRITE_BUFFER_MAX_SIZE: usize = 0xffff;

fn gateway_cidr() -> IpCidr {
    // TODO: const fn
    IpCidr::new(IpAddress::v4(0, 0, 0, 0), 0)
}

fn parse_cidr(s: &str) -> SyscallResult<IpCidr> {
    match s {
        "default" => Ok(gateway_cidr()),
        s => s.parse().map_err(|_| SyscallError::new(syscall::EINVAL)),
    }
}

/// `CIDR|default via GATEWAY [dev IFACE] [metric N]`. Without `dev`, the
/// interface is the one that currently reaches GATEWAY.
fn parse_route(value: &str, route_table: &RouteTable) -> SyscallResult<Rule> {
    let einval = || SyscallError::new(syscall::EINVAL);
    let mut parts = value.split_whitespace();
    let cidr = parse_cidr(parts.next().ok_or_else(einval)?)?;

    let via: IpAddress = match parts.next().ok_or_else(einval)? {
        "via" => parts
            .next()
            .ok_or_else(einval)?
            .parse()
            .map_err(|_| einval())?,
        _ => return Err(einval()),
    };

    if !via.is_unicast() {
        return Err(einval());
    }

    let mut dev = None;
    let mut metric = None;
    while let Some(key) = parts.next() {
        let value = parts.next().ok_or_else(einval)?;
        match key {
            "dev" => dev = Some(value),
            "metric" => metric = Some(value.parse::<u32>().map_err(|_| einval())?),
            _ => return Err(einval()),
        }
    }

    // The on-link rule that reaches the gateway gives device and source.
    let rule = match dev {
        Some(dev) => route_table.lookup_rule_on(&via, dev),
        None => route_table.lookup_rule(&via),
    }
    .ok_or_else(einval)?;

    let mut new = Rule::new(cidr, Some(via), rule.dev.clone(), rule.src);
    if let Some(metric) = metric {
        new = new.with_metric(metric);
    }
    Ok(new)
}

/// `CIDR|default [dev IFACE]`
fn parse_route_rm(value: &str) -> SyscallResult<(IpCidr, Option<String>)> {
    let einval = || SyscallError::new(syscall::EINVAL);
    let mut parts = value.split_whitespace();
    let cidr = parse_cidr(parts.next().ok_or_else(einval)?)?;
    let dev = match (parts.next(), parts.next()) {
        (None, _) => None,
        (Some("dev"), Some(dev)) => Some(dev.to_string()),
        _ => return Err(einval()),
    };
    Ok((cidr, dev))
}

fn mk_root_node(
    iface: Interface,
    notifier: NotifierRef,
    dns_config: DNSConfigRef,
    route_table: Rc<RefCell<RouteTable>>,
    devices: Rc<RefCell<DeviceList>>,
) -> CfgNodeRef {
    cfg_node! {
        "resolv" => {
            "nameserver" => {
                rw [dns_config, notifier] (Option<Ipv4Address>, None)
                || {
                    format!("{}\n", dns_config.borrow().name_server)
                }
                |cur_value, line| {
                    if cur_value.is_none() {
                        let ip = Ipv4Address::from_str(line.trim())
                            .map_err(|_| SyscallError::new(syscall::EINVAL))?;
                        if ip.is_broadcast() || ip.is_multicast() || ip.is_unspecified() {
                            return Err(SyscallError::new(syscall::EINVAL));
                        }
                        *cur_value = Some(ip);
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
                |cur_value| {
                    if let Some(ip) = *cur_value {
                        dns_config.borrow_mut().name_server = ip;
                        notifier.borrow_mut().schedule_notify("resolv/nameserver");
                    }
                    Ok(())
                }
            }
        },
        "route" => {
            "list" => {
                ro [route_table] || {
                    format!("{}", route_table.borrow())
                }
            },
            "add" => {
                wo [iface, notifier, route_table] (Option<Rule>, None)
                |cur_value, line| {
                    if cur_value.is_none() {
                        let route = parse_route(line, &route_table.borrow())?;
                        *cur_value = Some(route);
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
                |cur_value| {
                    if let Some(route) = cur_value.take() {
                        route_table.borrow_mut().insert_rule(route);
                        notifier.borrow_mut().schedule_notify("route/list");
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
            },
            "rm" => {
                wo [iface, notifier, route_table] (Option<(IpCidr, Option<String>)>, None)
                |cur_value, line| {
                    if cur_value.is_none() {
                        *cur_value = Some(parse_route_rm(line)?);
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
                |cur_value| {
                    if let Some((cidr, dev)) = cur_value.take() {
                        route_table.borrow_mut().remove_rule(cidr, dev.as_deref());
                        notifier.borrow_mut().schedule_notify("route/list");
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
            },
        },
        "ifaces" => {
            val IfacesNode::new_ref(iface, notifier, route_table, devices)
        }
    }
}

/// `ifaces/`: one directory per network device (not loopback), made on
/// open, so adapters that appear later show up here too.
struct IfacesNode {
    iface: Interface,
    notifier: NotifierRef,
    route_table: Rc<RefCell<RouteTable>>,
    devices: Rc<RefCell<DeviceList>>,
}

impl IfacesNode {
    fn new_ref(
        iface: Interface,
        notifier: NotifierRef,
        route_table: Rc<RefCell<RouteTable>>,
        devices: Rc<RefCell<DeviceList>>,
    ) -> CfgNodeRef {
        Rc::new(RefCell::new(IfacesNode {
            iface,
            notifier,
            route_table,
            devices,
        }))
    }
}

impl CfgNode for IfacesNode {
    fn is_dir(&self) -> bool {
        true
    }

    fn read(&self) -> String {
        let devices = self.devices.borrow();
        let names: Vec<&str> = devices
            .iter()
            .map(|dev| dev.name().as_ref())
            .filter(|name| *name != "loopback")
            .collect();
        names.join("\n")
    }

    fn open(&self, file: &str) -> Option<CfgNodeRef> {
        let name: Rc<str> = self.devices.borrow().get(file)?.name().clone();
        Some(mk_iface_node(
            name,
            self.iface.clone(),
            self.notifier.clone(),
            self.route_table.clone(),
            self.devices.clone(),
        ))
    }
}

fn mk_iface_node(
    name: Rc<str>,
    iface: Interface,
    notifier: NotifierRef,
    route_table: Rc<RefCell<RouteTable>>,
    devices: Rc<RefCell<DeviceList>>,
) -> CfgNodeRef {
    cfg_node! {
        "link" => {
            ro [route_table, name] || {
                if route_table.borrow().link_up(&name) { "up\n".into() } else { "down\n".into() }
            }
        },
        "mac" => {
            rw [iface, notifier, devices, name] (Option<EthernetAddress>, None)
            || {
                match devices.borrow().get(&name) {
                    Some(dev) => {
                        match dev.mac_address() {
                            Some(addr) => format!("{addr}\n"),
                            None => "Not configured\n".into(),
                        }
                    }
                    None => "Device not found\n".into(),
                }
            }
            |cur_value, line| {
                if cur_value.is_none() {
                    let mac = EthernetAddress::from_str(line).
                        map_err(|_| SyscallError::new(syscall::EINVAL))?;
                    if !mac.is_unicast() {
                        return Err(SyscallError::new(syscall::EINVAL));
                    }
                    *cur_value = Some(mac);
                    Ok(())
                } else {
                    Err(SyscallError::new(syscall::EINVAL))
                }
            }
            |cur_value| {
                if let Some(mac) = *cur_value {
                    if let Some(dev) = devices.borrow_mut().get_mut(&name) {
                        dev.set_mac_address(mac);
                        notifier.borrow_mut().schedule_notify(&format!("ifaces/{name}/mac"));
                    }
                }
                Ok(())
            }
        },
        "addr" => {
            "list" => {
                ro [devices, name]
                || {
                    let res = match devices.borrow().get(&name) {
                        Some(dev) => {
                            match dev.ip_address() {
                                Some(addr) => format!("{addr}\n"),
                                None => "Not configured\n".into(),
                            }
                        }
                        None => "Device not found\n".into(),
                    };
                    res
                }
            },
            "set" => {
                wo [iface, notifier, devices, route_table, name] (Option<IpCidr>, None)
                |cur_value, line| {
                    if cur_value.is_none() {
                        let cidr = IpCidr::from_str(line)
                            .map_err(|_| SyscallError::new(syscall::EINVAL))?;
                        if !cidr.address().is_unicast() {
                            return Err(SyscallError::new(syscall::EINVAL));
                        }
                        *cur_value = Some(cidr);
                        Ok(())
                    } else {
                        Err(SyscallError::new(syscall::EINVAL))
                    }
                }
                |cur_value| {
                    // TODO: Multiple IPs
                    if let Some(cidr) = cur_value.take() {
                        if let Some(dev) = devices.borrow_mut().get_mut(&name) {

                            let mut route_table = route_table.borrow_mut();
                            if let Some(old_addr) = dev.ip_address() {
                                let IpCidr::Ipv4(old_v4_cidr) = old_addr;
                                let old_network = IpCidr::Ipv4(old_v4_cidr.network());

                                route_table.remove_rule(old_network, Some(dev.name()));
                                route_table.change_src(dev.name(), old_addr.address(), cidr.address());
                                iface.borrow_mut().update_ip_addrs(|addrs| addrs.retain(|addr| *addr != old_addr))
                            }

                            dev.set_ip_address(cidr);
                            // Placed by order_iface_addrs below.
                            iface.borrow_mut().update_ip_addrs(|addrs| { let _ = addrs.push(cidr); });

                            let IpCidr::Ipv4(v4_cidr) = cidr;
                            let network_cidr = IpCidr::Ipv4(v4_cidr.network());
                            route_table.insert_rule(Rule::new(network_cidr, None, dev.name().clone(), cidr.address()))
                        }
                        crate::scheme::order_iface_addrs(&iface, &devices, &route_table);
                        notifier.borrow_mut().schedule_notify(&format!("ifaces/{name}/addr/list"));
                        notifier.borrow_mut().schedule_notify("route/list");
                    }
                    Ok(())
                }
            },
        }
    }
}

struct DNSConfig {
    name_server: Ipv4Address,
}

type DNSConfigRef = Rc<RefCell<DNSConfig>>;

struct NetCfgFile {
    path: String,
    is_dir: bool,
    is_writable: bool,
    is_readable: bool,
    node_writer: Option<Box<dyn NodeWriter>>,
    read_buf: Vec<u8>,
    write_buf: Vec<u8>,
    pos: usize,
    uid: u32,
    done: bool,
}

impl NetCfgFile {
    fn commit(&mut self) -> SyscallResult<()> {
        if let Some(ref mut node_writer) = self.node_writer {
            if !self.write_buf.is_empty() {
                let line = str::from_utf8(&self.write_buf)
                    .or_else(|_| Err(SyscallError::new(syscall::EINVAL)))?;
                node_writer.write_line(line)?;
            }
            node_writer.commit()?;
            self.write_buf.clear();
        }
        Ok(())
    }

    fn consume_lines(&mut self) -> SyscallResult<()> {
        if let Some(ref mut node_writer) = self.node_writer {
            let mut swap_with = None;
            {
                let mut lines = self.write_buf.split(|&c| c == b'\n');
                if let Some(mut cur_line) = lines.next() {
                    let mut consumed = false;
                    for next_line in lines {
                        let line = str::from_utf8(cur_line)
                            .or_else(|_| Err(SyscallError::new(syscall::EINVAL)))?;
                        trace!("writing line {}", line);
                        node_writer.write_line(line)?;
                        cur_line = next_line;
                        consumed = true;
                    }
                    if consumed {
                        swap_with = Some(From::from(cur_line))
                    }
                }
            }
            if let Some(ref mut new_vec) = swap_with {
                mem::swap(&mut self.write_buf, new_vec);
            }
            Ok(())
        } else {
            Err(SyscallError::new(syscall::EBADF))
        }
    }
}

pub struct NetCfgScheme {
    inner: NetCfgSchemeInner,
    handler: Blocking<Box<Socket>>,
}

impl NetCfgScheme {
    pub fn new(
        iface: Interface,
        scheme_file: Socket,
        route_table: Rc<RefCell<RouteTable>>,
        devices: Rc<RefCell<DeviceList>>,
    ) -> Result<NetCfgScheme> {
        let notifier = Notifier::new_ref();
        let dns_config = Rc::new(RefCell::new(DNSConfig {
            name_server: Ipv4Address::new(8, 8, 8, 8),
        }));
        let mut inner = NetCfgSchemeInner {
            handles: HandleMap::new(),
            root_node: mk_root_node(
                iface,
                Rc::clone(&notifier),
                dns_config,
                route_table,
                devices,
            ),
            notifier,
        };
        let cap_id = inner
            .scheme_root()
            .map_err(|e| Error::from_syscall_error(e, "failed to get scheme root id"))?;
        register_scheme_inner(&scheme_file, "netcfg", cap_id).map_err(|e| {
            Error::from_syscall_error(e, "failed to register netcfg scheme to namespace")
        })?;
        Ok(Self {
            inner,
            handler: Blocking::new(Box::new(scheme_file), 16),
        })
    }

    pub fn on_scheme_event(&mut self) -> Result<()> {
        loop {
            match self
                .handler
                .process_requests_nonblocking(&mut self.inner)
                .expect("netstack: failed to process requests")
            {
                ControlFlow::Continue(()) => {}
                ControlFlow::Break(()) => break,
            }
        }

        let fds_to_notify = self.inner.notifier.borrow_mut().get_notified_fds();
        for fd in fds_to_notify {
            let _ = post_fevent(self.handler.socket(), fd, syscall::EVENT_READ.bits());
        }

        Ok(())
    }
}

enum Handle {
    SchemeRoot,
    File(NetCfgFile),
}

struct NetCfgSchemeInner {
    handles: HandleMap<Handle>,
    root_node: CfgNodeRef,
    notifier: NotifierRef,
}

impl SchemeSync for NetCfgSchemeInner {
    fn scheme_root(&mut self) -> SyscallResult<usize> {
        Ok(self.handles.insert(Handle::SchemeRoot))
    }

    fn openat(
        &mut self,
        dirfd: usize,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        ctx: &CallerCtx,
    ) -> SyscallResult<OpenResult> {
        {
            let handle = self.handles.get(dirfd)?;

            if !matches!(handle, Handle::SchemeRoot) {
                return Err(SyscallError::new(syscall::EACCES));
            }
        }

        let mut current_node = Rc::clone(&self.root_node);
        for part in path.split('/') {
            if part.is_empty() {
                continue;
            }
            let next_node = current_node
                .borrow_mut()
                .open(part)
                .ok_or_else(|| SyscallError::new(syscall::EINVAL))?;
            current_node = next_node;
        }
        let current_node = current_node.borrow();
        let read_buf = Vec::from(current_node.read());
        let fd = self.handles.insert(Handle::File(NetCfgFile {
            path: path.to_owned(),
            is_dir: current_node.is_dir(),
            is_writable: current_node.is_writable(),
            is_readable: current_node.is_readable(),
            node_writer: if current_node.is_writable() {
                current_node.new_writer()
            } else {
                None
            },
            uid: ctx.uid,
            pos: 0,
            read_buf,
            write_buf: vec![],
            done: false,
        }));
        trace!("open {} {}", fd, path);
        Ok(OpenResult::ThisScheme {
            number: fd,
            flags: NewFdFlags::empty(),
        })
    }

    fn on_close(&mut self, fd: usize) {
        trace!("close {}", fd);
        if let Some(handle) = self.handles.remove(fd) {
            match handle {
                Handle::SchemeRoot => {
                    // SchemeRoot closed, nothing specific to clean up
                }
                Handle::File(mut file) => {
                    self.notifier.borrow_mut().unsubscribe(&file.path, fd);
                    if !file.done {
                        let _ = file.commit().map(|_| 0);
                    }
                }
            }
        }
    }

    fn write(
        &mut self,
        fd: usize,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        let handle = self.handles.get_mut(fd)?;

        let file = match handle {
            Handle::File(file) => file,
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
        };

        if file.done {
            return Err(SyscallError::new(syscall::EBADF));
        }

        if file.uid != 0 {
            return Err(SyscallError::new(syscall::EACCES));
        }

        if (WRITE_BUFFER_MAX_SIZE - file.write_buf.len()) < buf.len() {
            return Err(SyscallError::new(syscall::EMSGSIZE));
        }

        file.write_buf.extend_from_slice(buf);

        if let Err(e) = file.consume_lines() {
            trace!("Failed write {} {}", fd, e);
            file.done = true;
            return Err(e);
        }

        Ok(buf.len())
    }

    fn read(
        &mut self,
        fd: usize,
        buf: &mut [u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> SyscallResult<usize> {
        let handle = self.handles.get_mut(fd)?;

        let file = match handle {
            Handle::File(file) => file,
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
        };

        let mut i = 0;
        while i < buf.len() && file.pos < file.read_buf.len() {
            buf[i] = file.read_buf[file.pos];
            i += 1;
            file.pos += 1;
        }
        Ok(i)
    }

    fn getdents<'buf>(
        &mut self,
        fd: usize,
        mut buf: DirentBuf<&'buf mut [u8]>,
        opaque_offset: u64,
    ) -> SyscallResult<DirentBuf<&'buf mut [u8]>> {
        let Ok(offset) = usize::try_from(opaque_offset) else {
            return Ok(buf);
        };

        let handle = self.handles.get(fd)?;

        let file = match handle {
            Handle::File(file) => file,
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
        };

        if !file.is_dir {
            return Err(SyscallError::new(syscall::ENOTDIR));
        }

        let Ok(content) = str::from_utf8(&file.read_buf) else {
            return Ok(buf);
        };

        for (i, name) in content.lines().filter(|l| !l.is_empty()).enumerate().skip(offset) {
            buf.entry(DirEntry {
                inode: i as u64 + 1,
                name,
                kind: DirentKind::Unspecified,
                next_opaque_id: i as u64 + 1,
            })?;
        }

        Ok(buf)
    }

    fn fstat(&mut self, fd: usize, stat: &mut Stat, _ctx: &CallerCtx) -> SyscallResult<()> {
        let handle = self.handles.get_mut(fd)?;

        match handle {
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
            Handle::File(file) => {
                stat.st_mode = if file.is_dir { MODE_DIR } else { MODE_FILE };
                if file.is_writable {
                    stat.st_mode |= 0o222;
                }
                if file.is_readable {
                    stat.st_mode |= 0o444;
                }
                stat.st_uid = 0;
                stat.st_gid = 0;
                stat.st_size = file.read_buf.len() as u64;
            }
        }

        Ok(())
    }

    fn fevent(
        &mut self,
        fd: usize,
        events: SyscallEventFlags,
        _ctx: &CallerCtx,
    ) -> SyscallResult<SyscallEventFlags> {
        let handle = self.handles.get_mut(fd)?;

        match handle {
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
            Handle::File(file) => {
                if events.contains(syscall::EVENT_READ) {
                    self.notifier.borrow_mut().subscribe(&file.path, fd);
                } else {
                    self.notifier.borrow_mut().unsubscribe(&file.path, fd);
                }
            }
        }
        Ok(SyscallEventFlags::empty())
    }

    fn fsync(&mut self, fd: usize, _ctx: &CallerCtx) -> SyscallResult<()> {
        let handle = self.handles.get_mut(fd)?;

        let file = match handle {
            Handle::File(file) => file,
            Handle::SchemeRoot => return Err(SyscallError::new(syscall::EBADF)),
        };

        if !file.done {
            let res = file.commit();
            file.done = true;
            res
        } else {
            Err(SyscallError::new(syscall::EBADF))
        }
    }
}
