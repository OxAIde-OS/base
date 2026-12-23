//! Network adapters come and go: USB Ethernet is enumerated late or
//! unplugged, Wi-Fi registers its scheme once associated. Every couple of
//! seconds netstack looks at the `network.*` schemes, opens new adapters
//! as interfaces (wired `ethN`, Wi-Fi `wlanN`; the same MAC gets the same
//! name back), drops vanished or failing ones, and follows each adapter's
//! link state (`/scheme/network.*/link`) so routes through a link that is
//! down lose to routes through one that is up.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::rc::Rc;
use std::sync::mpsc::{self, TryRecvError};
use std::sync::Arc;
use std::time::{Duration, Instant};

use event::EventFlags;
use libredox::flag::{O_NONBLOCK, O_RDWR};
use libredox::Fd;
use smoltcp::wire::EthernetAddress;

use super::Smolnetd;
use crate::link::ethernet::EthernetLink;
use crate::link::io::AdapterIo;
use crate::link::LinkDevice;
use crate::EventSource;

const SCAN_EVERY: Duration = Duration::from_secs(2);
/// After a failed open, leave an adapter alone this long.
const RETRY_AFTER: Duration = Duration::from_secs(10);
/// An open that has not finished after this long is reported once (the driver is not answering).
const OPEN_SLOW: Duration = Duration::from_secs(5);

struct Adapter {
    scheme: String,
    name: Rc<str>,
    /// None until the first read of the link file.
    up: Option<bool>,
}

/// What opening an adapter produced (done off the event loop: every call can wait for the driver).
struct Opened {
    mac: [u8; 6],
    file: File,
    batch: bool,
    link: Option<File>,
}

struct Opening {
    done: mpsc::Receiver<Result<Opened, String>>,
    since: Instant,
    warned: bool,
}

#[derive(Default)]
pub struct Adapters {
    list: Vec<Adapter>,
    names: BTreeMap<[u8; 6], Rc<str>>,
    failed_open: BTreeMap<String, Instant>,
    opening: BTreeMap<String, Opening>,
    last_scan: Option<Instant>,
    /// Pipe the adapters' worker threads write to when they have a result (read end here, listened to by the
    /// event loop).
    wake_rd: Option<File>,
    wake_wr: Option<Arc<File>>,
}

impl Adapters {
    pub fn scan_due(&self) -> bool {
        self.last_scan.map_or(true, |t| t.elapsed() >= SCAN_EVERY)
    }

    pub fn wake_fd(&self) -> Option<usize> {
        self.wake_rd.as_ref().map(|f| f.as_raw_fd() as usize)
    }

    pub fn drain_wake(&self) {
        if let Some(mut f) = self.wake_rd.as_ref() {
            let mut buf = [0u8; 64];
            // One read takes what is there (a short read means the pipe is empty).
            while matches!((&mut f).read(&mut buf), Ok(n) if n == buf.len()) {}
        }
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

fn set_nonblock(f: &File) {
    let _ = libredox::call::fcntl(f.as_raw_fd() as usize, syscall::F_SETFL, O_NONBLOCK as usize);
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

/// Open an adapter's files. Runs on its own thread: a driver that does not answer holds it, not the event loop.
fn open_adapter(scheme: &str) -> Result<Opened, String> {
    let mac = fs::read(format!("/scheme/{scheme}/mac")).map_err(|e| format!("mac: {e}"))?;
    let mac: [u8; 6] = mac
        .get(..6)
        .and_then(|m| m.try_into().ok())
        .ok_or_else(|| "short mac".to_string())?;
    // "batch": several frames per scheme read/write (drivers built on driver-network); plain path otherwise. Opened
    // blocking: the adapter's reader thread waits in the driver for frames.
    let (fd, batch) = match Fd::open(&format!("/scheme/{scheme}/batch"), O_RDWR, 0) {
        Ok(fd) => (fd, true),
        Err(_) => (
            Fd::open(&format!("/scheme/{scheme}"), O_RDWR, 0).map_err(|e| format!("open: {e}"))?,
            false,
        ),
    };
    let file = unsafe { File::from_raw_fd(fd.into_raw() as i32) };
    let link = File::open(format!("/scheme/{scheme}/link")).ok();
    Ok(Opened { mac, file, batch, link })
}

impl Smolnetd {
    fn ensure_wake(&mut self) {
        if self.adapters.wake_rd.is_some() {
            return;
        }
        let Ok((rd, wr)) = std::io::pipe() else {
            warn!("adapters: cannot create the wake-up pipe");
            return;
        };
        let rd = File::from(OwnedFd::from(rd));
        let wr = File::from(OwnedFd::from(wr));
        set_nonblock(&rd);
        set_nonblock(&wr);
        if let Err(e) = self
            .event_queue
            .subscribe(rd.as_raw_fd() as usize, EventSource::Network, EventFlags::READ)
        {
            warn!("adapters: wake-up pipe event subscribe: {e:?}");
            return;
        }
        self.adapters.wake_rd = Some(rd);
        self.adapters.wake_wr = Some(Arc::new(wr));
    }

    /// A worker thread or an opener finished something: take what is ready.
    pub fn on_adapter_wake(&mut self) {
        self.adapters.drain_wake();
        self.finish_opens();
        self.apply_link_states();
    }

    pub fn scan_adapters(&mut self) {
        self.adapters.last_scan = Some(Instant::now());
        self.ensure_wake();
        let present = list_network_schemes();

        // Drop adapters whose scheme went away, whose I/O keeps failing, or whose driver stopped answering.
        let gone: Vec<(Rc<str>, String)> = self
            .adapters
            .list
            .iter()
            .filter_map(|a| {
                if !present.contains(&a.scheme) {
                    return Some((a.name.clone(), "scheme gone".to_string()));
                }
                match self.devices.borrow().get(&a.name) {
                    None => Some((a.name.clone(), "device gone".to_string())),
                    Some(d) => d.failure().map(|why| (a.name.clone(), why)),
                }
            })
            .collect();
        for (name, why) in gone {
            let scheme = self.adapters.list.iter().find(|a| a.name == name).map(|a| a.scheme.clone());
            self.remove_adapter(&name, &why);
            // A failing adapter is not opened again at once (it would be removed again a few seconds later); a
            // scheme that went away and came back is.
            if let (Some(scheme), false) = (scheme, why == "scheme gone") {
                self.adapters.failed_open.insert(scheme, Instant::now());
            }
        }

        for scheme in present {
            if self.adapters.list.iter().any(|a| a.scheme == scheme) || self.adapters.opening.contains_key(&scheme) {
                continue;
            }
            if let Some(t) = self.adapters.failed_open.get(&scheme) {
                if t.elapsed() < RETRY_AFTER {
                    continue;
                }
            }
            self.start_open(scheme);
        }
        self.finish_opens();

        // Link state: ask every adapter's worker to re-read it; the answers come back through the wake-up pipe.
        for a in self.adapters.list.iter() {
            if let Some(d) = self.devices.borrow().get(&a.name) {
                d.request_link();
            }
        }
        self.apply_link_states();
    }

    fn open_failed(&mut self, scheme: String, e: String) {
        if !self.adapters.failed_open.contains_key(&scheme) {
            warn!("{scheme}: {e}; retrying every {}s", RETRY_AFTER.as_secs());
        }
        self.adapters.failed_open.insert(scheme, Instant::now());
    }

    fn start_open(&mut self, scheme: String) {
        let Some(wake) = self.adapters.wake_wr.clone() else {
            return;
        };
        let (tx, rx) = mpsc::channel();
        let s = scheme.clone();
        let res = std::thread::Builder::new().name(format!("open-{scheme}")).spawn(move || {
            let r = open_adapter(&s);
            let _ = tx.send(r);
            let _ = (&*wake).write(&[1]);
        });
        match res {
            Ok(_) => {
                self.adapters.opening.insert(
                    scheme,
                    Opening {
                        done: rx,
                        since: Instant::now(),
                        warned: false,
                    },
                );
            }
            Err(e) => self.open_failed(scheme, format!("cannot start open thread: {e}")),
        }
    }

    fn finish_opens(&mut self) {
        let schemes: Vec<String> = self.adapters.opening.keys().cloned().collect();
        for scheme in schemes {
            let Some(op) = self.adapters.opening.get_mut(&scheme) else {
                continue;
            };
            match op.done.try_recv() {
                Ok(res) => {
                    self.adapters.opening.remove(&scheme);
                    match res {
                        Ok(o) => match self.add_adapter(&scheme, o) {
                            Ok(()) => {
                                self.adapters.failed_open.remove(&scheme);
                            }
                            Err(e) => self.open_failed(scheme, e),
                        },
                        Err(e) => self.open_failed(scheme, e),
                    }
                }
                Err(TryRecvError::Empty) => {
                    if !op.warned && op.since.elapsed() >= OPEN_SLOW {
                        op.warned = true;
                        warn!("{scheme}: driver not answering to open (waiting)");
                    }
                }
                Err(TryRecvError::Disconnected) => {
                    self.adapters.opening.remove(&scheme);
                    self.open_failed(scheme, "open thread died".to_string());
                }
            }
        }
    }

    fn apply_link_states(&mut self) {
        let mut changes = Vec::new();
        for a in self.adapters.list.iter_mut() {
            // None: the worker has not read the link file yet.
            let Some(up) = self.devices.borrow().get(&a.name).and_then(|d| d.link_state()) else {
                continue;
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

    fn add_adapter(&mut self, scheme: &str, o: Opened) -> Result<(), String> {
        let Some(wake) = self.adapters.wake_wr.clone() else {
            return Err("no wake-up pipe".to_string());
        };
        let wireless = scheme.starts_with("network.wlan");
        let name = self.adapters.name_for(o.mac, wireless);
        let io = AdapterIo::spawn(&name, o.file, o.link, o.batch, wake);
        let mut dev = EthernetLink::new(&name, io);
        dev.set_mac_address(EthernetAddress(o.mac));
        self.devices.borrow_mut().push(dev);
        info!(
            "{name}: added {scheme} ({})",
            EthernetAddress(o.mac)
        );
        self.adapters.list.push(Adapter {
            scheme: scheme.to_string(),
            name,
            up: None,
        });
        Ok(())
    }

    fn remove_adapter(&mut self, name: &Rc<str>, why: &str) {
        let Some(i) = self.adapters.list.iter().position(|a| &a.name == name) else {
            return;
        };
        let a = self.adapters.list.remove(i);
        if let Some(dev) = self.devices.borrow_mut().remove(name) {
            if let Some(addr) = dev.ip_address() {
                self.iface
                    .borrow_mut()
                    .update_ip_addrs(|addrs| addrs.retain(|a| *a != addr));
            }
            // Dropping the device stops the adapter's worker thread; it closes the adapter's fd when its current
            // scheme call returns (at once, or when a stopped driver answers).
        }
        self.route_table.borrow_mut().remove_dev(name);
        info!("{name}: {} removed ({why})", a.scheme);
    }
}
