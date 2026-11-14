//! L2CAP basic mode over BR/EDR (Core spec Vol 3 Part A): the signalling
//! channel (connect, configure, disconnect, information, echo) and
//! connection-oriented channels.
//!
//! A channel is open when both directions are configured: our
//! Configuration Request was accepted and we accepted the peer's. Incoming
//! channels are handed to the PSM's listener once open.

use std::collections::HashMap;
use std::rc::Rc;

use embassy_time::{with_timeout, Duration};
use futures::channel::{mpsc, oneshot};
use futures::StreamExt;

use super::{Error, Host, Result};
use crate::hci::le16;

pub const PSM_SDP: u16 = 0x0001;
pub const PSM_HID_CONTROL: u16 = 0x0011;
pub const PSM_HID_INTERRUPT: u16 = 0x0013;
pub const PSM_AVDTP: u16 = 0x0019;

const CID_SIGNALING: u16 = 0x0001;
const OUR_MTU: u16 = 1024;

mod code {
    pub const COMMAND_REJECT: u8 = 0x01;
    pub const CONN_REQ: u8 = 0x02;
    pub const CONN_RSP: u8 = 0x03;
    pub const CONFIG_REQ: u8 = 0x04;
    pub const CONFIG_RSP: u8 = 0x05;
    pub const DISCONN_REQ: u8 = 0x06;
    pub const DISCONN_RSP: u8 = 0x07;
    pub const ECHO_REQ: u8 = 0x08;
    pub const ECHO_RSP: u8 = 0x09;
    pub const INFO_REQ: u8 = 0x0a;
    pub const INFO_RSP: u8 = 0x0b;
}

struct ChanState {
    psm: u16,
    dcid: u16,
    remote_mtu: u16,
    local_done: bool,
    remote_done: bool,
    incoming: bool,
    tx: mpsc::UnboundedSender<Vec<u8>>,
    /// Receiving end, until the channel is open and handed out.
    rx: Option<mpsc::UnboundedReceiver<Vec<u8>>>,
    open_tx: Option<oneshot::Sender<Channel>>,
}

#[derive(Default)]
pub(crate) struct ConnState {
    chans: HashMap<u16, ChanState>,
    next_cid: u16,
    next_id: u8,
    sig_waiters: Vec<(u8, oneshot::Sender<Vec<u8>>)>,
}

impl ConnState {
    pub(crate) fn close_all(self) {
        // Dropping the senders ends every channel's receive stream.
    }

    fn alloc_cid(&mut self) -> u16 {
        loop {
            self.next_cid = if self.next_cid < 0x0040 || self.next_cid == 0xffff { 0x0040 } else { self.next_cid + 1 };
            if !self.chans.contains_key(&self.next_cid) {
                return self.next_cid;
            }
        }
    }

    fn alloc_id(&mut self) -> u8 {
        self.next_id = if self.next_id == 0xff { 1 } else { self.next_id + 1 };
        self.next_id
    }
}

/// An open L2CAP channel.
pub struct Channel {
    host: Rc<Host>,
    pub handle: u16,
    pub psm: u16,
    pub scid: u16,
    dcid: u16,
    pub remote_mtu: u16,
    rx: mpsc::UnboundedReceiver<Vec<u8>>,
}

impl Channel {
    pub async fn send(&self, data: &[u8]) -> Result<()> {
        if data.len() > self.remote_mtu as usize {
            return Err(Error::L2cap(format!("{} bytes exceed the peer's MTU {}", data.len(), self.remote_mtu)));
        }
        self.host.send_frame(self.handle, &frame(self.dcid, data)).await
    }

    /// Next SDU; None when the channel or link closed.
    pub async fn recv(&mut self) -> Option<Vec<u8>> {
        self.rx.next().await
    }

    pub async fn recv_timeout(&mut self, secs: u64) -> Result<Vec<u8>> {
        match with_timeout(Duration::from_secs(secs), self.rx.next()).await {
            Ok(Some(d)) => Ok(d),
            Ok(None) => Err(Error::L2cap("channel closed".into())),
            Err(_) => Err(Error::Timeout("L2CAP data")),
        }
    }

    pub async fn close(self) {
        let id = {
            let mut st = self.host.st.borrow_mut();
            let Some(c) = st.conns.get_mut(&self.handle) else { return };
            c.l2.chans.remove(&self.scid);
            c.l2.alloc_id()
        };
        let rx = sig_waiter(&self.host, self.handle, id);
        let mut d = self.dcid.to_le_bytes().to_vec();
        d.extend_from_slice(&self.scid.to_le_bytes());
        send_sig(&self.host, self.handle, code::DISCONN_REQ, id, &d);
        let _ = with_timeout(Duration::from_secs(3), rx).await;
    }
}

fn frame(cid: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(4 + payload.len());
    f.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    f.extend_from_slice(&cid.to_le_bytes());
    f.extend_from_slice(payload);
    f
}

/// Signalling replies are small and sent from the dispatcher, which cannot
/// wait for ACL credits; send them straight away.
fn send_sig(host: &Host, handle: u16, code: u8, id: u8, data: &[u8]) {
    let mut p = vec![code, id];
    p.extend_from_slice(&(data.len() as u16).to_le_bytes());
    p.extend_from_slice(data);
    log::debug!("bthost: L2CAP signal out: code {code:#04x} id {id} {data:02x?}");
    let f = frame(CID_SIGNALING, &p);
    host.credits.set(host.credits.get().saturating_sub(1));
    for (i, chunk) in f.chunks(host.acl_len).enumerate() {
        if let Err(e) = host.mux.send_acl(&crate::hci::acl(handle, i == 0, chunk)) {
            log::warn!("bthost: L2CAP signalling write: {e}");
        }
    }
}

fn sig_waiter(host: &Host, handle: u16, id: u8) -> oneshot::Receiver<Vec<u8>> {
    let (tx, rx) = oneshot::channel();
    if let Some(c) = host.st.borrow_mut().conns.get_mut(&handle) {
        c.l2.sig_waiters.push((id, tx));
    }
    rx
}

async fn sig_wait(rx: oneshot::Receiver<Vec<u8>>) -> Result<Vec<u8>> {
    match with_timeout(Duration::from_secs(10), rx).await {
        Ok(Ok(r)) => Ok(r),
        Ok(Err(_)) => Err(Error::NotConnected),
        Err(_) => Err(Error::Timeout("L2CAP signalling response")),
    }
}

fn config_req(host: &Host, handle: u16, dcid: u16, id: u8) {
    let mut d = dcid.to_le_bytes().to_vec();
    d.extend_from_slice(&0u16.to_le_bytes()); // flags
    d.extend_from_slice(&[0x01, 0x02]); // MTU option
    d.extend_from_slice(&OUR_MTU.to_le_bytes());
    send_sig(host, handle, code::CONFIG_REQ, id, &d);
}

impl Host {
    /// Open an L2CAP channel to `psm` on an ACL link.
    pub async fn l2cap_connect(self: &Rc<Self>, handle: u16, psm: u16) -> Result<Channel> {
        let (scid, id, open_rx) = {
            let mut st = self.st.borrow_mut();
            let c = st.conns.get_mut(&handle).ok_or(Error::NotConnected)?;
            let scid = c.l2.alloc_cid();
            let (tx, rx) = mpsc::unbounded();
            let (open_tx, open_rx) = oneshot::channel();
            c.l2.chans.insert(
                scid,
                ChanState {
                    psm,
                    dcid: 0,
                    remote_mtu: 672,
                    local_done: false,
                    remote_done: false,
                    incoming: false,
                    tx,
                    rx: Some(rx),
                    open_tx: Some(open_tx),
                },
            );
            (scid, c.l2.alloc_id(), open_rx)
        };
        let fail = |host: &Host| {
            if let Some(c) = host.st.borrow_mut().conns.get_mut(&handle) {
                c.l2.chans.remove(&scid);
            }
        };
        let mut d = psm.to_le_bytes().to_vec();
        d.extend_from_slice(&scid.to_le_bytes());
        let mut rsp_rx = sig_waiter(self, handle, id);
        send_sig(self, handle, code::CONN_REQ, id, &d);
        let dcid = loop {
            let r = match sig_wait(rsp_rx).await {
                Ok(r) => r,
                Err(e) => {
                    fail(self);
                    return Err(e);
                }
            };
            if r[0] == code::COMMAND_REJECT || r.len() < 12 {
                fail(self);
                return Err(Error::L2cap("connection request rejected".into()));
            }
            let (dcid, result, status) = (le16(&r, 4), le16(&r, 8), le16(&r, 10));
            match result {
                0 => break dcid,
                1 => {
                    log::debug!("bthost: L2CAP PSM {psm:#06x} pending (status {status})");
                    rsp_rx = sig_waiter(self, handle, id);
                }
                2 => {
                    fail(self);
                    return Err(Error::L2cap(format!("PSM {psm:#06x} not supported")));
                }
                3 => {
                    fail(self);
                    return Err(Error::L2cap("security block (pair first)".into()));
                }
                r => {
                    fail(self);
                    return Err(Error::L2cap(format!("connection refused ({r})")));
                }
            }
        };
        let id = {
            let mut st = self.st.borrow_mut();
            let c = st.conns.get_mut(&handle).ok_or(Error::NotConnected)?;
            if let Some(ch) = c.l2.chans.get_mut(&scid) {
                ch.dcid = dcid;
            }
            c.l2.alloc_id()
        };
        config_req(self, handle, dcid, id);
        match with_timeout(Duration::from_secs(10), open_rx).await {
            Ok(Ok(ch)) => Ok(ch),
            Ok(Err(_)) => Err(Error::NotConnected),
            Err(_) => {
                fail(self);
                Err(Error::Timeout("L2CAP configuration"))
            }
        }
    }
}

/// A complete L2CAP frame from an ACL link.
pub(crate) fn on_frame(host: &Rc<Host>, handle: u16, f: &[u8]) {
    let len = le16(f, 0) as usize;
    let cid = le16(f, 2);
    let payload = &f[4..(4 + len).min(f.len())];
    if cid == CID_SIGNALING {
        let mut p = payload;
        while p.len() >= 4 {
            let n = 4 + le16(p, 2) as usize;
            if p.len() < n {
                break;
            }
            on_signal(host, handle, &p[..n]);
            p = &p[n..];
        }
        return;
    }
    let st = host.st.borrow();
    match st.conns.get(&handle).and_then(|c| c.l2.chans.get(&cid)) {
        Some(ch) => {
            let _ = ch.tx.unbounded_send(payload.to_vec());
        }
        None => log::debug!("bthost: L2CAP data for unknown CID {cid:#06x}"),
    }
}

fn on_signal(host: &Rc<Host>, handle: u16, s: &[u8]) {
    let (c, id) = (s[0], s[1]);
    let d = &s[4..];
    log::debug!("bthost: L2CAP signal in: code {c:#04x} id {id} {d:02x?}");
    match c {
        code::COMMAND_REJECT | code::CONN_RSP | code::CONFIG_RSP | code::DISCONN_RSP | code::INFO_RSP | code::ECHO_RSP => {
            if c == code::CONFIG_RSP && d.len() >= 6 {
                let (scid, result) = (le16(d, 0), le16(d, 4));
                if result == 0 {
                    mark(host, handle, scid, |ch| ch.local_done = true);
                } else {
                    log::warn!("bthost: L2CAP configuration of CID {scid:#06x} refused ({result})");
                }
            }
            let mut st = host.st.borrow_mut();
            if let Some(conn) = st.conns.get_mut(&handle) {
                if let Some(i) = conn.l2.sig_waiters.iter().position(|(wid, _)| *wid == id) {
                    let (_, tx) = conn.l2.sig_waiters.swap_remove(i);
                    let _ = tx.send(s.to_vec());
                }
            }
        }
        code::CONN_REQ if d.len() >= 4 => {
            let (psm, rcid) = (le16(d, 0), le16(d, 2));
            let listening = host.st.borrow().listeners.contains_key(&psm);
            let mut rsp = Vec::new();
            if !listening {
                log::info!("bthost: refusing L2CAP connection to PSM {psm:#06x}");
                rsp.extend_from_slice(&0u16.to_le_bytes());
                rsp.extend_from_slice(&rcid.to_le_bytes());
                rsp.extend_from_slice(&2u16.to_le_bytes()); // PSM not supported
                rsp.extend_from_slice(&0u16.to_le_bytes());
                send_sig(host, handle, code::CONN_RSP, id, &rsp);
                return;
            }
            let (scid, cfg_id) = {
                let mut st = host.st.borrow_mut();
                let Some(conn) = st.conns.get_mut(&handle) else { return };
                let scid = conn.l2.alloc_cid();
                let (tx, rx) = mpsc::unbounded();
                conn.l2.chans.insert(
                    scid,
                    ChanState {
                        psm,
                        dcid: rcid,
                        remote_mtu: 672,
                        local_done: false,
                        remote_done: false,
                        incoming: true,
                        tx,
                        rx: Some(rx),
                        open_tx: None,
                    },
                );
                (scid, conn.l2.alloc_id())
            };
            rsp.extend_from_slice(&scid.to_le_bytes());
            rsp.extend_from_slice(&rcid.to_le_bytes());
            rsp.extend_from_slice(&[0, 0, 0, 0]); // success
            send_sig(host, handle, code::CONN_RSP, id, &rsp);
            config_req(host, handle, rcid, cfg_id);
        }
        code::CONFIG_REQ if d.len() >= 4 => {
            let dcid = le16(d, 0);
            let mut opts = &d[4..];
            let mut mtu = None;
            while opts.len() >= 2 {
                let (t, l) = (opts[0] & 0x7f, opts[1] as usize);
                if opts.len() < 2 + l {
                    break;
                }
                if t == 0x01 && l == 2 {
                    mtu = Some(le16(opts, 2));
                }
                opts = &opts[2 + l..];
            }
            let rcid = host
                .st
                .borrow()
                .conns
                .get(&handle)
                .and_then(|c| c.l2.chans.get(&dcid))
                .map(|ch| ch.dcid);
            let Some(rcid) = rcid else {
                // Invalid CID in request.
                let mut r = 2u16.to_le_bytes().to_vec();
                r.extend_from_slice(&dcid.to_le_bytes());
                r.extend_from_slice(&0u16.to_le_bytes());
                send_sig(host, handle, code::COMMAND_REJECT, id, &r);
                return;
            };
            let mut r = rcid.to_le_bytes().to_vec();
            r.extend_from_slice(&0u16.to_le_bytes()); // flags
            r.extend_from_slice(&0u16.to_le_bytes()); // success
            send_sig(host, handle, code::CONFIG_RSP, id, &r);
            mark(host, handle, dcid, |ch| {
                if let Some(m) = mtu {
                    ch.remote_mtu = m.max(48);
                }
                ch.remote_done = true;
            });
        }
        code::DISCONN_REQ if d.len() >= 4 => {
            let (dcid, scid) = (le16(d, 0), le16(d, 2));
            if let Some(conn) = host.st.borrow_mut().conns.get_mut(&handle) {
                conn.l2.chans.remove(&dcid);
            }
            send_sig(host, handle, code::DISCONN_RSP, id, &[d[0], d[1], d[2], d[3]]);
            log::debug!("bthost: L2CAP CID {dcid:#06x} closed by peer (their {scid:#06x})");
        }
        code::ECHO_REQ => send_sig(host, handle, code::ECHO_RSP, id, d),
        code::INFO_REQ if d.len() >= 2 => {
            let ty = le16(d, 0);
            let mut r = ty.to_le_bytes().to_vec();
            match ty {
                1 => {
                    r.extend_from_slice(&0u16.to_le_bytes());
                    r.extend_from_slice(&672u16.to_le_bytes());
                }
                2 => {
                    // Extended features: fixed channels only.
                    r.extend_from_slice(&0u16.to_le_bytes());
                    r.extend_from_slice(&0x0000_0080u32.to_le_bytes());
                }
                3 => {
                    // Fixed channels: the signalling channel.
                    r.extend_from_slice(&0u16.to_le_bytes());
                    r.extend_from_slice(&0x02u64.to_le_bytes());
                }
                _ => r.extend_from_slice(&1u16.to_le_bytes()), // not supported
            }
            send_sig(host, handle, code::INFO_RSP, id, &r);
        }
        _ => {
            send_sig(host, handle, code::COMMAND_REJECT, id, &[0, 0]);
        }
    }
}

/// Update a channel; when both directions are configured, hand it out.
fn mark(host: &Rc<Host>, handle: u16, scid: u16, f: impl FnOnce(&mut ChanState)) {
    let ready = {
        let mut guard = host.st.borrow_mut();
        let st = &mut *guard;
        let Some(conn) = st.conns.get_mut(&handle) else { return };
        let Some(ch) = conn.l2.chans.get_mut(&scid) else { return };
        f(ch);
        if !(ch.local_done && ch.remote_done) {
            return;
        }
        let Some(rx) = ch.rx.take() else { return };
        let chan =
            Channel { host: host.clone(), handle, psm: ch.psm, scid, dcid: ch.dcid, remote_mtu: ch.remote_mtu, rx };
        if ch.incoming {
            match st.listeners.get(&chan.psm) {
                Some(l) => {
                    let _ = l.unbounded_send(chan);
                }
                None => {}
            }
            None
        } else {
            ch.open_tx.take().map(|tx| (tx, chan))
        }
    };
    if let Some((tx, chan)) = ready {
        let _ = tx.send(chan);
    }
}
