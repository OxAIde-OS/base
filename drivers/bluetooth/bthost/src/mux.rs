//! HCI multiplexer: one controller, two hosts.
//!
//! The classic host (ours) and the LE host (TrouBLE) each believe they own
//! the controller. The mux sits between them and the transport:
//!
//! - It does the controller-wide setup once (reset, event masks, Secure
//!   Simple Pairing, LE host support) and answers the LE host's own reset,
//!   event-mask and host-buffer commands itself, so TrouBLE cannot undo the
//!   classic setup.
//! - It serialises commands to the controller's command credits and routes
//!   each Command Complete / Command Status back to the client that sent
//!   that opcode.
//! - It routes events and ACL data by connection handle: LE connection
//!   complete events register a handle for the LE host, classic connection
//!   complete events for the classic host.
//! - It splits the ACL buffer pool when the controller shares one pool
//!   between BR/EDR and LE (LE Read Buffer Size returns 0 packets), and
//!   answers TrouBLE's LE Read Buffer Size with the LE share.

use std::collections::{HashMap, VecDeque};
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;

use crate::hci::{self, ev, le16, op, BdAddr};

/// The link to the controller (USB in btusbd). Packets without H4 indicator.
pub trait HciTransport: Send + Sync + 'static {
    fn send_command(&self, pkt: &[u8]) -> Result<(), String>;
    fn send_acl(&self, pkt: &[u8]) -> Result<(), String>;
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Client {
    Mux,
    Classic,
    Le,
}

#[derive(Debug)]
pub enum Packet {
    Event(Vec<u8>),
    Acl(Vec<u8>),
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Buffers {
    /// Largest ACL payload the controller accepts for BR/EDR.
    pub acl_len: u16,
    /// Packets the classic host may have in flight.
    pub classic_num: u16,
    pub le_len: u16,
    pub le_num: u16,
}

#[derive(Clone, Debug, Default)]
pub struct ControllerInfo {
    pub address: BdAddr,
    pub hci_version: u8,
    pub manufacturer: u16,
    pub buffers: Buffers,
}

struct State {
    credits: u8,
    queue: VecDeque<(Client, Vec<u8>)>,
    inflight: VecDeque<(u16, Client)>,
    handles: HashMap<u16, Client>,
    buffers: Buffers,
    mux: Option<mpsc::Sender<Vec<u8>>>,
    classic: Option<Box<dyn Fn(Packet) + Send>>,
    /// H4-framed (indicator byte first) packets for TrouBLE.
    le: Option<futures::channel::mpsc::UnboundedSender<Vec<u8>>>,
}

pub struct Mux {
    transport: Arc<dyn HciTransport>,
    state: Mutex<State>,
    mux_rx: Mutex<mpsc::Receiver<Vec<u8>>>,
}

/// Commands the LE host may not send to the controller because they would
/// change controller-wide state the classic host depends on. The mux
/// answers them with success (the setup they ask for is already done).
const LE_SWALLOWED: &[u16] = &[
    op::RESET,
    op::SET_EVENT_MASK,
    op::SET_EVENT_MASK_PAGE_2,
    op::HOST_BUFFER_SIZE,
    op::SET_CONTROLLER_TO_HOST_FLOW_CONTROL,
    op::WRITE_LE_HOST_SUPPORTED,
    // Controller-based address resolution (resolving list, privacy mode):
    // TrouBLE reprograms it right after a bond, while the link is up, and on
    // the SP3's Marvell (Bluetooth 4.2) the connection then went silent
    // (supervision timeout). Redox resolves nothing in the controller; the
    // mux answers these itself.
    0x2027, // LE Add Device To Resolving List
    0x2028, // LE Remove Device From Resolving List
    0x2029, // LE Clear Resolving List
    0x202d, // LE Set Address Resolution Enable
    0x202e, // LE Set Resolvable Private Address Timeout
    0x204e, // LE Set Privacy Mode
];

/// Linux's default event mask for Bluetooth 4.x controllers: everything
/// the classic host needs (SSP, link keys, EIR inquiry results, encryption
/// key refresh) plus LE Meta.
const EVENT_MASK: u64 = 0x3dbf_f807_fffb_ffff;

impl Mux {
    pub fn new(transport: Arc<dyn HciTransport>) -> Arc<Self> {
        let (tx, rx) = mpsc::channel();
        Arc::new(Mux {
            transport,
            state: Mutex::new(State {
                credits: 1,
                queue: VecDeque::new(),
                inflight: VecDeque::new(),
                handles: HashMap::new(),
                buffers: Buffers::default(),
                mux: Some(tx),
                classic: None,
                le: None,
            }),
            mux_rx: Mutex::new(rx),
        })
    }

    pub fn set_classic(&self, sink: Box<dyn Fn(Packet) + Send>) {
        self.state.lock().unwrap().classic = Some(sink);
    }

    pub fn set_le(&self, tx: futures::channel::mpsc::UnboundedSender<Vec<u8>>) {
        self.state.lock().unwrap().le = Some(tx);
    }

    pub fn buffers(&self) -> Buffers {
        self.state.lock().unwrap().buffers
    }

    /// Queue a command (raw: opcode, length, parameters) from a client.
    pub fn send_command(&self, client: Client, cmd: Vec<u8>) {
        if cmd.len() < 3 {
            return;
        }
        let opcode = hci::opcode_of(&cmd);
        let mut st = self.state.lock().unwrap();
        if client == Client::Le {
            if LE_SWALLOWED.contains(&opcode) {
                log::debug!("bthost: mux answers LE host command {opcode:#06x}");
                st.deliver(Client::Le, Packet::Event(hci::command_complete(opcode, 0, &[])));
                return;
            }
            if opcode == op::LE_READ_BUFFER_SIZE {
                let b = st.buffers;
                let mut ret = b.le_len.to_le_bytes().to_vec();
                ret.push(b.le_num.min(255) as u8);
                st.deliver(Client::Le, Packet::Event(hci::command_complete(opcode, 0, &ret)));
                return;
            }
        }
        st.queue.push_back((client, cmd));
        self.pump(&mut st);
    }

    pub fn send_acl(&self, pkt: &[u8]) -> Result<(), String> {
        self.transport.send_acl(pkt)
    }

    fn pump(&self, st: &mut State) {
        while st.credits > 0 {
            let Some((client, cmd)) = st.queue.pop_front() else { break };
            let opcode = hci::opcode_of(&cmd);
            st.credits -= 1;
            st.inflight.push_back((opcode, client));
            if let Err(e) = self.transport.send_command(&cmd) {
                log::error!("bthost: sending command {opcode:#06x}: {e}");
                // Fail it as the controller would, so the sender doesn't hang.
                st.inflight.pop_back();
                st.credits += 1;
                st.deliver(client, Packet::Event(hci::command_complete(opcode, 0x1f, &[])));
            }
        }
    }

    /// An event from the controller (code, length, parameters).
    pub fn on_event(&self, ev: Vec<u8>) {
        if ev.len() < 2 {
            return;
        }
        let mut st = self.state.lock().unwrap();
        match ev[0] {
            ev::COMMAND_COMPLETE | ev::COMMAND_STATUS => {
                let (ncmd, opcode) = if ev[0] == ev::COMMAND_COMPLETE {
                    (ev.get(2).copied().unwrap_or(1), if ev.len() >= 5 { le16(&ev, 3) } else { 0 })
                } else {
                    (ev.get(3).copied().unwrap_or(1), if ev.len() >= 6 { le16(&ev, 4) } else { 0 })
                };
                st.credits = ncmd;
                if opcode != 0 {
                    match st.inflight.iter().position(|(o, _)| *o == opcode) {
                        Some(i) => {
                            let (_, client) = st.inflight.remove(i).unwrap();
                            st.deliver(client, Packet::Event(ev));
                        }
                        None => log::warn!("bthost: completion for {opcode:#06x} that nobody sent"),
                    }
                }
                self.pump(&mut st);
            }
            ev::LE_META => {
                let sub = ev.get(2).copied().unwrap_or(0);
                if matches!(
                    sub,
                    ev::LE_CONNECTION_COMPLETE | ev::LE_ENHANCED_CONNECTION_COMPLETE | ev::LE_ENHANCED_CONNECTION_COMPLETE_V2
                ) && ev.len() >= 6
                    && ev[3] == 0
                {
                    st.handles.insert(le16(&ev, 4) & 0x0fff, Client::Le);
                }
                st.deliver(Client::Le, Packet::Event(ev));
            }
            ev::CONNECTION_COMPLETE => {
                if ev.len() >= 5 && ev[2] == 0 {
                    st.handles.insert(le16(&ev, 3) & 0x0fff, Client::Classic);
                }
                st.deliver(Client::Classic, Packet::Event(ev));
            }
            ev::DISCONNECTION_COMPLETE => {
                let client = if ev.len() >= 5 {
                    let h = le16(&ev, 3) & 0x0fff;
                    let c = st.handles.get(&h).copied().unwrap_or(Client::Classic);
                    if ev[2] == 0 {
                        st.handles.remove(&h);
                    }
                    c
                } else {
                    Client::Classic
                };
                st.deliver(client, Packet::Event(ev));
            }
            ev::NUMBER_OF_COMPLETED_PACKETS => {
                // Interleaved (handle, count) pairs; split per client.
                let n = ev.get(2).copied().unwrap_or(0) as usize;
                let mut per: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
                for i in 0..n {
                    let at = 3 + i * 4;
                    if ev.len() < at + 4 {
                        break;
                    }
                    let h = le16(&ev, at) & 0x0fff;
                    let idx = if st.handles.get(&h) == Some(&Client::Le) { 1 } else { 0 };
                    per[idx].extend_from_slice(&ev[at..at + 4]);
                }
                for (idx, client) in [(0, Client::Classic), (1, Client::Le)] {
                    let body = &per[idx];
                    if !body.is_empty() {
                        let mut e = vec![ev::NUMBER_OF_COMPLETED_PACKETS, (1 + body.len()) as u8, (body.len() / 4) as u8];
                        e.extend_from_slice(body);
                        st.deliver(client, Packet::Event(e));
                    }
                }
            }
            ev::ENCRYPTION_CHANGE
            | ev::ENCRYPTION_CHANGE_V2
            | ev::ENCRYPTION_KEY_REFRESH_COMPLETE
            | ev::READ_REMOTE_VERSION_COMPLETE
            | ev::READ_REMOTE_FEATURES_COMPLETE
            | ev::READ_REMOTE_EXT_FEATURES_COMPLETE
            | ev::AUTHENTICATION_COMPLETE
            | ev::MODE_CHANGE => {
                let c = if ev.len() >= 5 { st.client_of(le16(&ev, 3)) } else { Client::Classic };
                st.deliver(c, Packet::Event(ev));
            }
            ev::AUTHENTICATED_PAYLOAD_TIMEOUT_EXPIRED | ev::MAX_SLOTS_CHANGE => {
                let c = if ev.len() >= 4 { st.client_of(le16(&ev, 2)) } else { Client::Classic };
                st.deliver(c, Packet::Event(ev));
            }
            ev::VENDOR => log::debug!("bthost: vendor event {:02x?}", &ev[..ev.len().min(24)]),
            ev::HARDWARE_ERROR => {
                log::error!("bthost: controller hardware error {:#04x}", ev.get(2).copied().unwrap_or(0));
                st.deliver(Client::Classic, Packet::Event(ev));
            }
            _ => st.deliver(Client::Classic, Packet::Event(ev)),
        }
    }

    /// ACL data from the controller.
    pub fn on_acl(&self, pkt: Vec<u8>) {
        if pkt.len() < 4 {
            return;
        }
        let mut st = self.state.lock().unwrap();
        let h = hci::acl_handle(&pkt);
        match st.handles.get(&h).copied() {
            Some(c) => st.deliver(c, Packet::Acl(pkt)),
            None => log::debug!("bthost: ACL for unknown handle {h:#05x}"),
        }
    }

    /// Run a command for the mux itself and wait for its Command Complete;
    /// returns the return parameters after the status byte.
    pub fn call(&self, opcode: u16, params: &[u8]) -> Result<Vec<u8>, String> {
        let rx = self.mux_rx.lock().unwrap();
        while rx.try_recv().is_ok() {}
        self.send_command(Client::Mux, hci::command(opcode, params));
        let ev = match rx.recv_timeout(Duration::from_secs(5)) {
            Ok(ev) => ev,
            Err(_) => {
                // Forget the command and give the credit back, so a retry
                // can go out.
                let mut st = self.state.lock().unwrap();
                if let Some(i) = st.inflight.iter().position(|(o, c)| *o == opcode && *c == Client::Mux) {
                    st.inflight.remove(i);
                }
                st.credits = st.credits.max(1);
                self.pump(&mut st);
                return Err(format!("HCI command {opcode:#06x}: no answer"));
            }
        };
        let status = if ev[0] == ev::COMMAND_COMPLETE { ev.get(5) } else { ev.get(2) }.copied().unwrap_or(0xff);
        if status != 0 {
            return Err(format!("HCI command {opcode:#06x}: {} ({status:#04x})", hci::status_name(status)));
        }
        Ok(if ev[0] == ev::COMMAND_COMPLETE { ev[6..].to_vec() } else { Vec::new() })
    }

    /// Controller-wide setup, done once before either host starts.
    pub fn init(&self, local_name: &str) -> Result<ControllerInfo, String> {
        // The first event can be lost when a previous client left a stale
        // transfer on the event endpoint; reset again in that case.
        let mut reset = self.call(op::RESET, &[]);
        for _ in 0..2 {
            if reset.is_ok() {
                break;
            }
            log::warn!("bthost: {}; resetting again", reset.as_ref().unwrap_err());
            reset = self.call(op::RESET, &[]);
        }
        reset?;
        let mut info = ControllerInfo::default();
        let v = self.call(op::READ_LOCAL_VERSION, &[])?;
        if v.len() >= 6 {
            info.hci_version = v[0];
            info.manufacturer = le16(&v, 4);
        }
        info.address = BdAddr::from_slice(&self.call(op::READ_BD_ADDR, &[])?).unwrap_or_default();

        let b = self.call(op::READ_BUFFER_SIZE, &[])?;
        if b.len() < 7 {
            return Err("Read Buffer Size: short answer".into());
        }
        let (acl_len, acl_num) = (le16(&b, 0), le16(&b, 3));
        let le = self.call(op::LE_READ_BUFFER_SIZE, &[])?;
        let (le_len, le_num) = if le.len() >= 3 { (le16(&le, 0), le[2] as u16) } else { (0, 0) };
        let buffers = if le_num == 0 || le_len == 0 {
            // Shared pool: give LE a quarter (at least one), classic the rest.
            let share = (acl_num / 4).max(1);
            Buffers {
                acl_len,
                classic_num: acl_num.saturating_sub(share).max(1),
                le_len: acl_len.min(251),
                le_num: share,
            }
        } else {
            Buffers { acl_len, classic_num: acl_num, le_len: le_len.min(251), le_num }
        };
        log::info!(
            "bthost: ACL buffers {acl_num} x {acl_len} (LE {le_num} x {le_len}): classic {} x {}, LE {} x {}",
            buffers.classic_num,
            buffers.acl_len,
            buffers.le_num,
            buffers.le_len
        );
        info.buffers = buffers;
        self.state.lock().unwrap().buffers = buffers;

        self.call(op::SET_EVENT_MASK, &EVENT_MASK.to_le_bytes())?;
        self.call(op::WRITE_SIMPLE_PAIRING_MODE, &[1])?;
        self.call(op::WRITE_LE_HOST_SUPPORTED, &[1, 0])?;
        let _ = self.call(op::WRITE_INQUIRY_MODE, &[2]);
        if let Err(e) = self.call(op::WRITE_SECURE_CONNECTIONS_HOST_SUPPORT, &[1]) {
            log::info!("bthost: no Secure Connections: {e}");
        }
        // Page timeout 0x4000 slots (10.24 s; default 5.12 s).
        let _ = self.call(op::WRITE_PAGE_TIMEOUT, &0x4000u16.to_le_bytes());
        // Role switch allowed; sniff mode only with BTUSBD_SNIFF=1 (testing
        // whether headphones go silent in sniff after a pause).
        let policy = if std::env::var("BTUSBD_SNIFF").as_deref() == Ok("1") { 0x05 } else { 0x01 };
        let _ = self.call(op::WRITE_DEFAULT_LINK_POLICY, &[policy, 0x00]);
        // Class of device: computer / laptop.
        let _ = self.call(op::WRITE_CLASS_OF_DEVICE, &[0x0c, 0x01, 0x00]);
        let mut name = [0u8; 248];
        let n = local_name.len().min(247);
        name[..n].copy_from_slice(&local_name.as_bytes()[..n]);
        let _ = self.call(op::WRITE_LOCAL_NAME, &name);
        Ok(info)
    }
}

impl State {
    fn client_of(&self, handle: u16) -> Client {
        self.handles.get(&(handle & 0x0fff)).copied().unwrap_or(Client::Classic)
    }

    fn deliver(&mut self, client: Client, p: Packet) {
        match client {
            Client::Mux => {
                if let (Some(tx), Packet::Event(e)) = (&self.mux, p) {
                    let _ = tx.send(e);
                }
            }
            Client::Classic => {
                if let Some(sink) = &self.classic {
                    sink(p);
                }
            }
            Client::Le => {
                if let Some(tx) = &self.le {
                    let framed = match p {
                        Packet::Event(mut e) => {
                            e.insert(0, 4);
                            e
                        }
                        Packet::Acl(mut a) => {
                            a.insert(0, 2);
                            a
                        }
                    };
                    let _ = tx.unbounded_send(framed);
                }
            }
        }
    }
}
