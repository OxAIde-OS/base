//! Network adapters come and go: USB Ethernet is enumerated late or
//! unplugged, Wi-Fi registers its scheme once associated. Every couple of
//! seconds netstack looks at the `network.*` schemes, opens new adapters
//! as interfaces (wired `ethN`, Wi-Fi `wlanN`; the same MAC gets the same
//! name back), drops vanished or failing ones, and follows each adapter's
//! link state (`/scheme/network.*/link`) so routes through a link that is
//! down lose to routes through one that is up.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::os::fd::{FromRawFd, RawFd};
use std::os::unix::fs::FileExt;
use std::rc::Rc;
use std::time::{Duration, Instant};

use event::EventFlags;
use libredox::flag::{O_NONBLOCK, O_RDWR};
use libredox::Fd;
use smoltcp::wire::EthernetAddress;

use super::Smolnetd;
use crate::link::ethernet::EthernetLink;
use crate::link::LinkDevice;
use crate::EventSource;

const SCAN_EVERY: Duration = Duration::from_secs(2);
/// After a failed open, leave an adapter alone this long.
const RETRY_AFTER: Duration = Duration::from_secs(10);

struct Adapter {
    scheme: String,
    name: Rc<str>,
    fd: usize,
    link_file: Option<File>,
    /// None until the first read of the link file.
    up: Option<bool>,
}

#[derive(Default)]
pub struct Adapters {
    list: Vec<Adapter>,
    names: BTreeMap<[u8; 6], Rc<str>>,
    failed_open: BTreeMap<String, Instant>,
    last_scan: Option<Instant>,
}

impl Adapters {
    pub fn scan_due(&self) -> bool {
        self.last_scan.map_or(true, |t| t.elapsed() >= SCAN_EVERY)
    }

    pub fn name_of_fd(&self, fd: usize) -> Option<Rc<str>> {
        self.list.iter().find(|a| a.fd == fd).map(|a| a.name.clone())
    }

    fn name_for(&mut self, mac: [u8; 6], wireless: bool) -> Rc<str> {
        if let Some(name) = self.names.get(&mac) {
            if !self.list.iter().any(|a| &a.name == name) {
                return name.clone();
            }
        }
        let prefix = if wireless { "wlan" } else { "eth" };
        let name: Rc<str> = (0..)
            .map(|i| format!("{prefix}{i}"))
            .find(|n| {
                !self.names.values().any(|v| &**v == n) && !self.list.iter().any(|a| &*a.name == n)
            })
            .unwrap()
            .into();
        self.names.insert(mac, name.clone());
        name
    }
}

fn list_network_schemes() -> Vec<String> {
    let Ok(dir) = fs::read_dir("/scheme") else {
        return Vec::new();
    };
    let mut list: Vec<String> = dir
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|s| s.starts_with("network."))
        .collect();
    list.sort();
    list
}

fn read_link(file: &File) -> Option<bool> {
    let mut buf = [0u8; 16];
    let n = file.read_at(&mut buf, 0).ok()?;
    match buf[..n].trim_ascii() {
        b"up" => Some(true),
        b"down" => Some(false),
        _ => None,
    }
}

impl Smolnetd {
    pub fn scan_adapters(&mut self) {
        self.adapters.last_scan = Some(Instant::now());
        let present = list_network_schemes();

        // Drop adapters whose scheme went away or whose I/O keeps failing.
        let gone: Vec<Rc<str>> = self
            .adapters
            .list
            .iter()
            .filter(|a| {
                !present.contains(&a.scheme)
                    || self
                        .devices
                        .borrow()
                        .get(&a.name)
                        .map_or(true, |d| d.failed())
            })
            .map(|a| a.name.clone())
            .collect();
        for name in gone {
            self.remove_adapter(&name);
        }

        for scheme in present {
            if self.adapters.list.iter().any(|a| a.scheme == scheme) {
                continue;
            }
            if let Some(t) = self.adapters.failed_open.get(&scheme) {
                if t.elapsed() < RETRY_AFTER {
                    continue;
                }
            }
            match self.add_adapter(&scheme) {
                Ok(()) => {
                    self.adapters.failed_open.remove(&scheme);
                }
                Err(e) => {
                    if !self.adapters.failed_open.contains_key(&scheme) {
                        warn!("{scheme}: {e}; retrying every {}s", RETRY_AFTER.as_secs());
                    }
                    self.adapters.failed_open.insert(scheme, Instant::now());
                }
            }
        }

        // Link state.
        let mut changes = Vec::new();
        for a in self.adapters.list.iter_mut() {
            let up = match &a.link_file {
                Some(f) => read_link(f),
                None => None,
            };
            if up != a.up {
                a.up = up;
                changes.push((a.name.clone(), up));
            }
        }
        let changed = !changes.is_empty();
        for (name, up) in changes {
            match up {
                Some(true) => info!("{name}: link up"),
                Some(false) => info!("{name}: link down"),
                None => info!("{name}: link state unknown"),
            }
            // Unknown counts as up: an adapter that can't tell is used.
            self.route_table
                .borrow_mut()
                .set_link(&name, up.unwrap_or(true));
        }
        if changed {
            super::order_iface_addrs(&self.iface, &self.devices, &self.route_table);
        }
    }

    fn add_adapter(&mut self, scheme: &str) -> Result<(), String> {
        let mac = fs::read(format!("/scheme/{scheme}/mac")).map_err(|e| format!("mac: {e}"))?;
        let mac: [u8; 6] = mac
            .get(..6)
            .and_then(|m| m.try_into().ok())
            .ok_or_else(|| "short mac".to_string())?;
        // "batch": several frames per scheme read/write (drivers built on driver-network); plain path otherwise.
        let (fd, batch) = match Fd::open(&format!("/scheme/{scheme}/batch"), O_RDWR | O_NONBLOCK, 0) {
            Ok(fd) => (fd, true),
            Err(_) => (
                Fd::open(&format!("/scheme/{scheme}"), O_RDWR | O_NONBLOCK, 0).map_err(|e| format!("open: {e}"))?,
                false,
            ),
        };
        let raw = fd.into_raw();
        let file = unsafe { File::from_raw_fd(raw as RawFd) };
        if let Err(e) = self
            .event_queue
            .subscribe(raw, EventSource::Network, EventFlags::READ)
        {
            return Err(format!("event subscribe: {e:?}"));
        }
        let link_file = File::open(format!("/scheme/{scheme}/link")).ok();

        let wireless = scheme.starts_with("network.wlan");
        let name = self.adapters.name_for(mac, wireless);
        let mut dev = EthernetLink::new(&name, file);
        if batch {
            dev.set_batch();
        }
        dev.set_mac_address(EthernetAddress(mac));
        self.devices.borrow_mut().push(dev);
        info!(
            "{name}: added {scheme} ({})",
            EthernetAddress(mac)
        );
        self.adapters.list.push(Adapter {
            scheme: scheme.to_string(),
            name,
            fd: raw,
            link_file,
            up: None,
        });
        Ok(())
    }

    fn remove_adapter(&mut self, name: &Rc<str>) {
        let Some(i) = self.adapters.list.iter().position(|a| &a.name == name) else {
            return;
        };
        let a = self.adapters.list.remove(i);
        let _ = self.event_queue.unsubscribe(a.fd);
        if let Some(dev) = self.devices.borrow_mut().remove(name) {
            if let Some(addr) = dev.ip_address() {
                self.iface
                    .borrow_mut()
                    .update_ip_addrs(|addrs| addrs.retain(|a| *a != addr));
            }
            // Dropping the device closes the adapter's fd.
        }
        self.route_table.borrow_mut().remove_dev(name);
        info!("{name}: {} removed", a.scheme);
    }
}
