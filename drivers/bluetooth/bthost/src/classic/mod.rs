//! Classic (BR/EDR) host, written from the Bluetooth Core specification
//! (Vol 4 Part E for HCI, Vol 3 Part A for L2CAP, Vol 3 Part B for SDP).
//!
//! Single-threaded async: `Host` lives in an `Rc` on the bthost executor.
//! The dispatcher task feeds every classic packet from the mux through
//! `Host::handle`, which answers what needs no decision (link key and IO
//! capability requests, L2CAP signalling) and wakes whatever awaits the
//! rest (command completions, connection events, channel data).

pub mod a2dp;
pub mod avrcp;
pub mod hid;
pub mod l2cap;
pub mod sdp;
pub mod sdp_server;

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::rc::Rc;
use std::sync::Arc;

use embassy_time::{with_timeout, Duration};
use futures::channel::{mpsc, oneshot};
use futures::StreamExt;

use crate::hci::{self, ev, le16, op, BdAddr};
use crate::keys::{KeyStore, LinkKey};
use crate::mux::{Client, Mux, Packet};

pub use l2cap::Channel;

#[derive(Debug)]
pub enum Error {
    Timeout(&'static str),
    Hci(u16, u8),
    Status(&'static str, u8),
    NotConnected,
    L2cap(String),
    Sdp(String),
    Closed,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Timeout(what) => write!(f, "timed out waiting for {what}"),
            Error::Hci(op, s) => write!(f, "HCI command {op:#06x}: {} ({s:#04x})", hci::status_name(*s)),
            Error::Status(what, s) => write!(f, "{what}: {} ({s:#04x})", hci::status_name(*s)),
            Error::NotConnected => write!(f, "not connected"),
            Error::L2cap(e) => write!(f, "L2CAP: {e}"),
            Error::Sdp(e) => write!(f, "SDP: {e}"),
            Error::Closed => write!(f, "host stopped"),
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;

/// A device found by inquiry.
#[derive(Clone, Debug, Default)]
pub struct Found {
    pub addr: BdAddr,
    pub class: u32,
    pub rssi: Option<i8>,
    pub name: Option<String>,
    pub page_scan_mode: u8,
    pub clock_offset: u16,
}

struct EventWaiter {
    pred: Box<dyn Fn(&[u8]) -> bool>,
    tx: oneshot::Sender<Vec<u8>>,
}

pub(crate) struct Conn {
    pub addr: BdAddr,
    pub encrypted: bool,
    /// ACL reassembly buffer (L2CAP frame in progress).
    rx: Vec<u8>,
    pub(crate) l2: l2cap::ConnState,
}

#[derive(Default)]
struct State {
    cmd_waiters: HashMap<u16, VecDeque<oneshot::Sender<Vec<u8>>>>,
    ev_waiters: Vec<EventWaiter>,
    conns: HashMap<u16, Conn>,
    inquiry: Option<BTreeMap<BdAddr, Found>>,
    credit_waiters: VecDeque<oneshot::Sender<()>>,
    /// PSMs on which incoming L2CAP connections are accepted.
    listeners: HashMap<u16, mpsc::UnboundedSender<Channel>>,
    /// Page scan repetition mode and clock offset from the last inquiry,
    /// so paging a device it found takes its own parameters.
    paging_hints: HashMap<BdAddr, (u8, u16)>,
}

pub struct Host {
    mux: Arc<Mux>,
    st: RefCell<State>,
    credits: Cell<u16>,
    acl_len: usize,
    pub keys: RefCell<KeyStore>,
    /// Let devices we have no key for pair (Just Works) when they connect.
    pub pairable: Cell<bool>,
    /// Test hook: when set, raw incoming ACL packets go here instead of L2CAP.
    pub acl_tap: RefCell<Option<mpsc::UnboundedSender<Vec<u8>>>>,
}

impl Host {
    /// Attach to the mux. Returns the host and the dispatcher future, which
    /// must be polled on the same executor for as long as the host is used.
    pub fn new(mux: Arc<Mux>, keys: KeyStore) -> (Rc<Host>, impl std::future::Future<Output = ()>) {
        let (tx, mut rx) = mpsc::unbounded::<Packet>();
        mux.set_classic(Box::new(move |p| {
            let _ = tx.unbounded_send(p);
        }));
        let b = mux.buffers();
        let host = Rc::new(Host {
            mux,
            st: RefCell::new(State::default()),
            credits: Cell::new(b.classic_num.max(1)),
            acl_len: b.acl_len.max(27) as usize,
            keys: RefCell::new(keys),
            pairable: Cell::new(true),
            acl_tap: RefCell::new(None),
        });
        let h = host.clone();
        let dispatcher = async move {
            while let Some(p) = rx.next().await {
                h.handle(p);
            }
        };
        (host, dispatcher)
    }

    // ---------------------------------------------------------------- HCI

    fn send_cmd(&self, opcode: u16, params: &[u8]) {
        self.mux.send_command(Client::Classic, hci::command(opcode, params));
    }

    /// Send a command and wait for its Command Complete; returns the return
    /// parameters after the status byte.
    pub async fn cmd(&self, opcode: u16, params: &[u8]) -> Result<Vec<u8>> {
        let ev = self.cmd_raw(opcode, params).await?;
        if ev[0] == ev::COMMAND_STATUS {
            return if ev[2] == 0 { Ok(Vec::new()) } else { Err(Error::Hci(opcode, ev[2])) };
        }
        let status = ev.get(5).copied().unwrap_or(0xff);
        if status != 0 {
            return Err(Error::Hci(opcode, status));
        }
        Ok(ev[6..].to_vec())
    }

    async fn cmd_raw(&self, opcode: u16, params: &[u8]) -> Result<Vec<u8>> {
        let (tx, rx) = oneshot::channel();
        self.st.borrow_mut().cmd_waiters.entry(opcode).or_default().push_back(tx);
        self.send_cmd(opcode, params);
        match with_timeout(Duration::from_secs(5), rx).await {
            Ok(Ok(ev)) => Ok(ev),
            Ok(Err(_)) => Err(Error::Closed),
            Err(_) => Err(Error::Timeout("command completion")),
        }
    }

    /// Wait for an event matching `pred`. Register before triggering it.
    fn event_waiter(&self, pred: impl Fn(&[u8]) -> bool + 'static) -> oneshot::Receiver<Vec<u8>> {
        let (tx, rx) = oneshot::channel();
        self.st.borrow_mut().ev_waiters.push(EventWaiter { pred: Box::new(pred), tx });
        rx
    }

    async fn wait(&self, rx: oneshot::Receiver<Vec<u8>>, secs: u64, what: &'static str) -> Result<Vec<u8>> {
        match with_timeout(Duration::from_secs(secs), rx).await {
            Ok(Ok(ev)) => Ok(ev),
            Ok(Err(_)) => Err(Error::Closed),
            Err(_) => Err(Error::Timeout(what)),
        }
    }

    // ---------------------------------------------------------- dispatch

    fn handle(self: &Rc<Self>, p: Packet) {
        match p {
            Packet::Event(e) => self.on_event(e),
            Packet::Acl(a) => self.on_acl(a),
        }
    }

    fn on_event(self: &Rc<Self>, e: Vec<u8>) {
        if e.len() < 2 {
            return;
        }
        match e[0] {
            ev::COMMAND_COMPLETE | ev::COMMAND_STATUS => {
                let opcode = if e[0] == ev::COMMAND_COMPLETE { le16(&e, 3) } else { le16(&e, 4) };
                let w = self.st.borrow_mut().cmd_waiters.get_mut(&opcode).and_then(|q| q.pop_front());
                match w {
                    Some(tx) => {
                        let _ = tx.send(e.clone());
                    }
                    None => {
                        let status = if e[0] == ev::COMMAND_COMPLETE { e.get(5) } else { e.get(2) };
                        if let Some(&s) = status.filter(|s| **s != 0) {
                            log::warn!("bthost: command {opcode:#06x}: {} ({s:#04x})", hci::status_name(s));
                        }
                    }
                }
                // Command Status also ends some waits (e.g. a refused Create Connection).
                if e[0] == ev::COMMAND_STATUS {
                    self.wake_waiters(&e);
                }
                return;
            }
            ev::NUMBER_OF_COMPLETED_PACKETS => {
                let n = e[2] as usize;
                let mut done = 0;
                for i in 0..n {
                    if e.len() >= 3 + i * 4 + 4 {
                        done += le16(&e, 3 + i * 4 + 2);
                    }
                }
                self.credits.set(self.credits.get() + done);
                let mut st = self.st.borrow_mut();
                for _ in 0..done {
                    match st.credit_waiters.pop_front() {
                        Some(tx) => {
                            let _ = tx.send(());
                        }
                        None => break,
                    }
                }
                return;
            }
            ev::CONNECTION_COMPLETE if e.len() >= 13 => {
                let addr = BdAddr::from_slice(&e[5..]).unwrap_or_default();
                if e[2] == 0 {
                    let h = le16(&e, 3) & 0x0fff;
                    log::info!("bthost: connected to {addr} (handle {h:#05x}, encryption {})", e[12]);
                    self.st.borrow_mut().conns.insert(
                        h,
                        Conn { addr, encrypted: e[12] != 0, rx: Vec::new(), l2: l2cap::ConnState::default() },
                    );
                } else {
                    log::info!("bthost: connection to {addr} failed: {}", hci::status_name(e[2]));
                }
            }
            ev::CONNECTION_REQUEST if e.len() >= 12 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                let link_type = e[11];
                let known = self.keys.borrow().get(&addr).is_some();
                let mut p = addr.0.to_vec();
                if link_type == 1 && (known || self.pairable.get()) {
                    log::info!("bthost: accepting connection from {addr}{}", if known { " (bonded)" } else { "" });
                    p.push(0x01); // stay peripheral; the device may switch roles
                    self.send_cmd(op::ACCEPT_CONNECTION_REQUEST, &p);
                } else {
                    log::info!("bthost: rejecting connection from {addr} (link type {link_type})");
                    p.push(0x0f); // unacceptable BD_ADDR
                    self.send_cmd(op::REJECT_CONNECTION_REQUEST, &p);
                }
                return;
            }
            ev::DISCONNECTION_COMPLETE if e.len() >= 6 => {
                let h = le16(&e, 3) & 0x0fff;
                if let Some(c) = self.st.borrow_mut().conns.remove(&h) {
                    log::info!("bthost: {} disconnected: {}", c.addr, hci::status_name(e[5]));
                    c.l2.close_all();
                }
            }
            ev::ENCRYPTION_CHANGE if e.len() >= 6 => {
                let h = le16(&e, 3) & 0x0fff;
                if let Some(c) = self.st.borrow_mut().conns.get_mut(&h) {
                    c.encrypted = e[2] == 0 && e[5] != 0;
                }
            }
            ev::LINK_KEY_REQUEST if e.len() >= 8 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                let key = self.keys.borrow().get(&addr).map(|k| k.key);
                match key {
                    Some(k) => {
                        let mut p = addr.0.to_vec();
                        p.extend_from_slice(&k);
                        self.send_cmd(op::LINK_KEY_REQUEST_REPLY, &p);
                    }
                    None => self.send_cmd(op::LINK_KEY_REQUEST_NEGATIVE_REPLY, &addr.0),
                }
                return;
            }
            ev::LINK_KEY_NOTIFICATION if e.len() >= 25 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                let mut key = [0u8; 16];
                key.copy_from_slice(&e[8..24]);
                let kind = e[24];
                // Debug keys (type 3) are public; never keep them.
                if kind != 3 {
                    let name = self.keys.borrow().get(&addr).map(|k| k.name.clone()).unwrap_or_default();
                    self.keys.borrow_mut().insert(addr, LinkKey { key, kind, name });
                    log::info!("bthost: bonded with {addr} (key type {kind})");
                }
            }
            ev::IO_CAPABILITY_REQUEST if e.len() >= 8 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                let mut p = addr.0.to_vec();
                // NoInputNoOutput, no OOB data, general bonding without MITM:
                // Just Works. No display or keyboard on the daemon side yet.
                p.extend_from_slice(&[0x03, 0x00, 0x04]);
                self.send_cmd(op::IO_CAPABILITY_REQUEST_REPLY, &p);
                return;
            }
            ev::USER_CONFIRMATION_REQUEST if e.len() >= 8 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                self.send_cmd(op::USER_CONFIRMATION_REQUEST_REPLY, &addr.0);
                return;
            }
            ev::USER_PASSKEY_REQUEST if e.len() >= 8 => {
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                log::warn!("bthost: {addr} wants a passkey; not supported yet");
                self.send_cmd(op::USER_PASSKEY_REQUEST_NEGATIVE_REPLY, &addr.0);
                return;
            }
            ev::PIN_CODE_REQUEST if e.len() >= 8 => {
                // Legacy pairing (pre-2.1 devices): most accept "0000".
                let addr = BdAddr::from_slice(&e[2..]).unwrap_or_default();
                let mut p = addr.0.to_vec();
                p.push(4);
                let mut pin = [0u8; 16];
                pin[..4].copy_from_slice(b"0000");
                p.extend_from_slice(&pin);
                self.send_cmd(op::PIN_CODE_REQUEST_REPLY, &p);
                return;
            }
            ev::SIMPLE_PAIRING_COMPLETE if e.len() >= 9 => {
                let addr = BdAddr::from_slice(&e[3..]).unwrap_or_default();
                if e[2] != 0 {
                    log::info!("bthost: pairing with {addr} failed: {}", hci::status_name(e[2]));
                }
            }
            ev::INQUIRY_RESULT_RSSI | ev::EXTENDED_INQUIRY_RESULT | ev::INQUIRY_RESULT => {
                self.on_inquiry_result(&e);
                return;
            }
            ev::REMOTE_NAME_REQUEST_COMPLETE | ev::INQUIRY_COMPLETE | ev::AUTHENTICATION_COMPLETE => {}
            ev::MODE_CHANGE if e.len() >= 8 => {
                // status, handle, mode (0 active, 2 sniff), interval
                let mode = ["active", "hold", "sniff", "park"].get(e[5] as usize).copied().unwrap_or("?");
                log::info!("bthost: link {:#05x} now {mode} (status {:#04x}, interval {} slots)", le16(&e, 3), e[2], le16(&e, 6));
            }
            ev::ROLE_CHANGE | ev::MODE_CHANGE | ev::MAX_SLOTS_CHANGE | ev::IO_CAPABILITY_RESPONSE => {}
            code => log::debug!("bthost: classic event {code:#04x} ({} bytes)", e.len()),
        }
        self.wake_waiters(&e);
    }

    fn wake_waiters(&self, e: &[u8]) {
        let mut st = self.st.borrow_mut();
        let mut i = 0;
        while i < st.ev_waiters.len() {
            if st.ev_waiters[i].tx.is_canceled() {
                st.ev_waiters.swap_remove(i);
            } else if (st.ev_waiters[i].pred)(e) {
                let w = st.ev_waiters.swap_remove(i);
                let _ = w.tx.send(e.to_vec());
            } else {
                i += 1;
            }
        }
    }

    fn on_inquiry_result(&self, e: &[u8]) {
        let mut st = self.st.borrow_mut();
        let Some(found) = st.inquiry.as_mut() else { return };
        let has_rssi = e[0] != ev::INQUIRY_RESULT;
        let count = if e[0] == ev::EXTENDED_INQUIRY_RESULT { 1 } else { e[2] as usize };
        for i in 0..count {
            let at = 3 + i * 14;
            if e.len() < at + 14 {
                break;
            }
            let addr = BdAddr::from_slice(&e[at..]).unwrap_or_default();
            let f = found.entry(addr).or_insert_with(|| Found { addr, ..Default::default() });
            f.page_scan_mode = e[at + 6];
            // Standard result: mode, reserved x2, class, clock; RSSI variants: mode, reserved, class, clock, rssi.
            let (class_at, clock_at) = if has_rssi { (at + 8, at + 11) } else { (at + 9, at + 12) };
            f.class = e[class_at] as u32 | (e[class_at + 1] as u32) << 8 | (e[class_at + 2] as u32) << 16;
            f.clock_offset = le16(e, clock_at) | 0x8000;
            if has_rssi {
                f.rssi = Some(e[at + 13] as i8);
            }
            if e[0] == ev::EXTENDED_INQUIRY_RESULT {
                if let Some(name) = crate::le::adv_name(&e[at + 14..]) {
                    f.name = Some(name);
                }
            }
        }
    }

    fn on_acl(self: &Rc<Self>, a: Vec<u8>) {
        if let Some(tap) = self.acl_tap.borrow().as_ref() {
            let _ = tap.unbounded_send(a);
            return;
        }
        let h = hci::acl_handle(&a);
        let pb = hci::acl_pb(&a);
        let data = &a[4..];
        let frame = {
            let mut st = self.st.borrow_mut();
            let Some(c) = st.conns.get_mut(&h) else { return };
            if pb == 0b10 || pb == 0b00 {
                c.rx.clear();
            }
            c.rx.extend_from_slice(data);
            if c.rx.len() < 4 || c.rx.len() < 4 + le16(&c.rx, 0) as usize {
                return;
            }
            std::mem::take(&mut c.rx)
        };
        l2cap::on_frame(self, h, &frame);
    }

    // ------------------------------------------------------------ ACL out

    /// Send one L2CAP frame (already with its basic header), fragmented to
    /// the controller's ACL size, honouring the classic share of buffers.
    pub(crate) async fn send_frame(&self, handle: u16, frame: &[u8]) -> Result<()> {
        for (i, chunk) in frame.chunks(self.acl_len).enumerate() {
            while self.credits.get() == 0 {
                let (tx, rx) = oneshot::channel();
                self.st.borrow_mut().credit_waiters.push_back(tx);
                if with_timeout(Duration::from_secs(10), rx).await.is_err() {
                    return Err(Error::Timeout("ACL buffer"));
                }
            }
            if !self.st.borrow().conns.contains_key(&handle) {
                return Err(Error::NotConnected);
            }
            self.credits.set(self.credits.get() - 1);
            self.mux
                .send_acl(&hci::acl(handle, i == 0, chunk))
                .map_err(|e| Error::L2cap(format!("ACL write: {e}")))?;
        }
        Ok(())
    }

    // ------------------------------------------------------------ actions

    /// General inquiry for `secs` seconds (rounded to 1.28 s units).
    pub async fn inquiry(&self, secs: u64) -> Result<Vec<Found>> {
        let units = ((secs * 100 + 127) / 128).clamp(1, 0x30) as u8;
        self.st.borrow_mut().inquiry = Some(BTreeMap::new());
        let done = self.event_waiter(|e| e[0] == ev::INQUIRY_COMPLETE);
        let r = self.cmd(op::INQUIRY, &[0x33, 0x8b, 0x9e, units, 0]).await;
        if let Err(e) = r {
            self.st.borrow_mut().inquiry = None;
            return Err(e);
        }
        let _ = self.wait(done, secs + 5, "inquiry").await;
        let found = self.st.borrow_mut().inquiry.take().unwrap_or_default();
        {
            let mut st = self.st.borrow_mut();
            for f in found.values() {
                st.paging_hints.insert(f.addr, (f.page_scan_mode, f.clock_offset));
            }
        }
        Ok(found.into_values().collect())
    }

    pub async fn remote_name(&self, addr: BdAddr, mode: u8, clock: u16) -> Result<String> {
        let done = self.event_waiter(move |e| {
            e[0] == ev::REMOTE_NAME_REQUEST_COMPLETE && e.len() >= 9 && e[3..9] == addr.0
        });
        let mut p = addr.0.to_vec();
        p.push(mode);
        p.push(0);
        p.extend_from_slice(&clock.to_le_bytes());
        self.cmd(op::REMOTE_NAME_REQUEST, &p).await?;
        let e = self.wait(done, 15, "remote name").await?;
        if e[2] != 0 {
            return Err(Error::Status("remote name", e[2]));
        }
        let name = &e[9..];
        Ok(String::from_utf8_lossy(name.split(|&b| b == 0).next().unwrap_or(&[])).into_owned())
    }

    pub fn addr_of(&self, handle: u16) -> Option<BdAddr> {
        self.st.borrow().conns.get(&handle).map(|c| c.addr)
    }

    /// Open ACL links: (handle, address, encrypted).
    pub fn connections(&self) -> Vec<(u16, BdAddr, bool)> {
        self.st.borrow().conns.iter().map(|(h, c)| (*h, c.addr, c.encrypted)).collect()
    }

    pub fn handle_of(&self, addr: &BdAddr) -> Option<u16> {
        self.st.borrow().conns.iter().find(|(_, c)| c.addr == *addr).map(|(h, _)| *h)
    }

    /// Connect (page) a device; returns the ACL handle.
    pub async fn connect(&self, addr: BdAddr) -> Result<u16> {
        if let Some(h) = self.handle_of(&addr) {
            return Ok(h);
        }
        let done = self.event_waiter(move |e| {
            (e[0] == ev::CONNECTION_COMPLETE && e.len() >= 11 && e[5..11] == addr.0)
                || (e[0] == ev::COMMAND_STATUS && e.len() >= 6 && le16(e, 4) == op::CREATE_CONNECTION && e[2] != 0)
        });
        let mut p = addr.0.to_vec();
        // DM1, DH1, DM3, DH3, DM5, DH5; the page scan repetition mode and
        // clock offset from inquiry if we have them (R1 / unknown otherwise:
        // a mouse in R2 then never answered the page); role switch allowed.
        let (mode, clock) = self.st.borrow().paging_hints.get(&addr).copied().unwrap_or((0x01, 0));
        p.extend_from_slice(&0xcc18u16.to_le_bytes());
        p.push(mode);
        p.push(0);
        p.extend_from_slice(&clock.to_le_bytes());
        p.push(0x01);
        self.send_cmd(op::CREATE_CONNECTION, &p);
        let e = self.wait(done, 30, "connection").await?;
        if e[0] == ev::COMMAND_STATUS {
            return Err(Error::Hci(op::CREATE_CONNECTION, e[2]));
        }
        if e[2] != 0 {
            return Err(Error::Status("connect", e[2]));
        }
        Ok(le16(&e, 3) & 0x0fff)
    }

    /// Authenticate (pairing if no key is stored) and encrypt the link.
    pub async fn secure(&self, handle: u16) -> Result<()> {
        let auth = self.event_waiter(move |e| {
            e[0] == ev::AUTHENTICATION_COMPLETE && e.len() >= 5 && le16(e, 3) & 0x0fff == handle
        });
        self.cmd(op::AUTHENTICATION_REQUESTED, &handle.to_le_bytes()).await?;
        let e = self.wait(auth, 60, "authentication").await?;
        if e[2] != 0 {
            return Err(Error::Status("authentication", e[2]));
        }
        if self.st.borrow().conns.get(&handle).is_some_and(|c| c.encrypted) {
            return Ok(());
        }
        let enc = self.event_waiter(move |e| {
            e[0] == ev::ENCRYPTION_CHANGE && e.len() >= 6 && le16(e, 3) & 0x0fff == handle
        });
        let mut p = handle.to_le_bytes().to_vec();
        p.push(1);
        self.cmd(op::SET_CONNECTION_ENCRYPTION, &p).await?;
        let e = self.wait(enc, 20, "encryption").await?;
        if e[2] != 0 || e[5] == 0 {
            return Err(Error::Status("encryption", e[2]));
        }
        Ok(())
    }

    pub async fn disconnect(&self, handle: u16) -> Result<()> {
        if !self.st.borrow().conns.contains_key(&handle) {
            return Ok(());
        }
        let done = self.event_waiter(move |e| {
            e[0] == ev::DISCONNECTION_COMPLETE && e.len() >= 5 && le16(e, 3) & 0x0fff == handle
        });
        let mut p = handle.to_le_bytes().to_vec();
        p.push(0x13); // remote user terminated connection
        self.cmd(op::DISCONNECT, &p).await?;
        let _ = self.wait(done, 10, "disconnection").await;
        Ok(())
    }

    /// Make the adapter connectable (page scan) and optionally discoverable
    /// (inquiry scan).
    pub async fn set_scan(&self, connectable: bool, discoverable: bool) -> Result<()> {
        let v = (connectable as u8) << 1 | discoverable as u8;
        self.cmd(op::WRITE_SCAN_ENABLE, &[v]).await.map(|_| ())
    }

    /// Accept incoming L2CAP connections on `psm`.
    pub fn listen(&self, psm: u16) -> mpsc::UnboundedReceiver<Channel> {
        let (tx, rx) = mpsc::unbounded();
        self.st.borrow_mut().listeners.insert(psm, tx);
        rx
    }

    /// Controller loopback: every ACL packet sent comes back. Exercises the
    /// whole ACL path (bulk OUT and IN) without a peer.
    pub async fn loopback_test(&self) -> Result<String> {
        let (tx, mut rx) = mpsc::unbounded();
        *self.acl_tap.borrow_mut() = Some(tx);
        let conn = self.event_waiter(|e| e[0] == ev::CONNECTION_COMPLETE);
        self.cmd(op::WRITE_LOOPBACK_MODE, &[1]).await?;
        let e = self.wait(conn, 5, "loopback connection").await;
        let mut report = String::new();
        let r = async {
            let e = e?;
            if e[2] != 0 {
                return Err(Error::Status("loopback connection", e[2]));
            }
            let h = le16(&e, 3) & 0x0fff;
            for len in [12usize, 300, self.acl_len] {
                let data: Vec<u8> = (0..len).map(|i| i as u8).collect();
                // One ACL packet carrying `len` bytes (an L2CAP-looking frame).
                self.send_frame(h, &data).await?;
                let mut got = Vec::new();
                while got.len() < len {
                    match with_timeout(Duration::from_secs(3), rx.next()).await {
                        Ok(Some(p)) => got.extend_from_slice(&p[4..]),
                        _ => return Err(Error::Timeout("looped-back ACL data")),
                    }
                }
                report.push_str(&format!("{len} bytes {}; ", if got == data { "ok" } else { "CORRUPT" }));
            }
            Ok(())
        }
        .await;
        let _ = self.cmd(op::WRITE_LOOPBACK_MODE, &[0]).await;
        *self.acl_tap.borrow_mut() = None;
        r.map(|_| report)
    }

    pub fn forget(&self, addr: &BdAddr) -> bool {
        self.keys.borrow_mut().remove(addr)
    }
}
