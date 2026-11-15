//! LE host: TrouBLE on top of the mux.
//!
//! TrouBLE talks to a `bt_hci` controller; `LeTransport` is the
//! `bt_hci::transport::Transport` that feeds it the mux's LE share of the
//! controller (H4-framed packets on a channel) and hands its commands and
//! ACL data back to the mux.

use std::cell::Cell;
use std::convert::Infallible;
use std::sync::Arc;

use bt_hci::controller::ExternalController;
use bt_hci::param::LeAdvReportsIter;
use bt_hci::transport::Transport;
use bt_hci::{PacketKind, ReadHciError};
use bt_hci_transport::{PacketToController, PacketToHost};
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Timer};
use futures::channel::mpsc::{unbounded, UnboundedReceiver};
use futures::StreamExt;
use trouble_host::prelude::*;

use crate::mux::{Client, Mux};

#[derive(Debug)]
pub enum LeError {
    Closed,
    Hci,
    Io(String),
}

impl std::fmt::Display for LeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for LeError {}

impl embedded_io::Error for LeError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

impl<E: embedded_io::Error> From<ReadHciError<E>> for LeError {
    fn from(_: ReadHciError<E>) -> Self {
        LeError::Hci
    }
}

pub struct LeTransport {
    mux: Arc<Mux>,
    rx: futures::lock::Mutex<UnboundedReceiver<Vec<u8>>>,
    /// Earliest time for the next LE ACL write (BTUSBD_LE_PACE_MS pacing).
    next_acl: std::cell::Cell<Option<embassy_time::Instant>>,
}

impl LeTransport {
    /// Attach to the mux; from now on LE events and ACL go to this transport.
    pub fn new(mux: Arc<Mux>) -> Self {
        let (tx, rx) = unbounded();
        mux.set_le(tx);
        LeTransport { mux, rx: futures::lock::Mutex::new(rx), next_acl: std::cell::Cell::new(None) }
    }
}

impl embedded_io::ErrorType for LeTransport {
    type Error = LeError;
}

struct VecWriter<'a>(&'a mut Vec<u8>);

impl embedded_io::ErrorType for VecWriter<'_> {
    type Error = Infallible;
}

impl embedded_io::Write for VecWriter<'_> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        self.0.extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

impl Transport for LeTransport {
    async fn read<'a, P: PacketToHost<'a>>(&self, rx: &'a mut [u8]) -> Result<P, LeError> {
        loop {
            let pkt = self.rx.lock().await.next().await.ok_or(LeError::Closed)?;
            let kind = match pkt.first() {
                Some(2) => PacketKind::AclData,
                Some(4) => PacketKind::Event,
                _ => continue,
            };
            let mut r: &[u8] = &pkt[1..];
            return P::read_hci(kind, &mut r, rx).map_err(LeError::from);
        }
    }

    async fn write<P: PacketToController>(&self, tx: &P) -> Result<(), LeError> {
        let mut v = Vec::with_capacity(tx.size());
        let _ = tx.write_hci(VecWriter(&mut v));
        match P::KIND {
            PacketKind::Cmd => {
                self.mux.send_command(Client::Le, v);
                Ok(())
            }
            PacketKind::AclData => {
                // Experiment: space LE ACL writes (a burst of SMP key
                // distribution packets hung the Nano's Mbed stack).
                let pace = std::env::var("BTUSBD_LE_PACE_MS").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(40);
                if pace > 0 {
                    if let Some(t) = self.next_acl.get() {
                        Timer::at(t).await;
                    }
                    self.next_acl.set(Some(embassy_time::Instant::now() + Duration::from_millis(pace)));
                }
                self.mux.send_acl(&v).map_err(LeError::Io)
            }
            _ => Err(LeError::Io("unsupported packet kind".into())),
        }
    }
}

pub type LeController = ExternalController<LeTransport, 10>;

/// Counts advertising reports (number of distinct advertisers and the best
/// RSSI); addresses and names of neighbours are not kept or printed.
#[derive(Default)]
struct ScanCounter {
    seen: std::cell::RefCell<std::collections::HashSet<[u8; 6]>>,
    best: Cell<Option<i8>>,
    named: std::cell::RefCell<Option<(String, [u8; 6], u8, i8)>>,
    want: Option<String>,
}

impl EventHandler for ScanCounter {
    fn on_adv_reports(&self, reports: LeAdvReportsIter) {
        for r in reports.flatten() {
            self.seen.borrow_mut().insert(r.addr.into_inner());
            self.best.set(Some(self.best.get().map_or(r.rssi, |b| b.max(r.rssi))));
            if let Some(want) = &self.want {
                let addr = r.addr.into_inner();
                let by_addr = crate::hci::BdAddr::parse(want).map_or(false, |a| a.0 == addr);
                let name = adv_name(r.data);
                if by_addr || name.as_deref() == Some(want.as_str()) {
                    let mut named = self.named.borrow_mut();
                    let keep = named.as_ref().map(|n| n.0.clone()).filter(|n| !n.is_empty());
                    *named = Some((name.or(keep).unwrap_or_default(), addr, r.addr_kind.into_inner(), r.rssi));
                }
            }
        }
    }
}

/// Complete or shortened local name from advertising data.
pub fn adv_name(data: &[u8]) -> Option<String> {
    let mut d = data;
    while d.len() >= 2 {
        let len = d[0] as usize;
        if len == 0 || d.len() < 1 + len {
            break;
        }
        if d[1] == 0x09 || d[1] == 0x08 {
            return Some(String::from_utf8_lossy(&d[2..1 + len]).into_owned());
        }
        d = &d[1 + len..];
    }
    None
}

/// LE scan through TrouBLE: prints how many advertisers were seen and, when
/// `want` names a device, whether that device was found (with its address:
/// the user named it, so it is theirs).
pub fn scan(mux: Arc<Mux>, secs: u64, want: Option<String>) -> Result<(), String> {
    let controller: LeController = ExternalController::new(LeTransport::new(mux));
    let mut resources: HostResources<DefaultPacketPool, 2, 4> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).build();
    let mut runner = stack.runner();
    let mut central = stack.central();
    let handler = ScanCounter { want, ..Default::default() };

    let result = futures::executor::block_on(async {
        let work = async {
            let mut scanner = Scanner::new(&mut central);
            let config = ScanConfig {
                active: true,
                interval: Duration::from_millis(60),
                window: Duration::from_millis(30),
                ..Default::default()
            };
            let session = scanner.scan(&config).await.map_err(|e| format!("LE scan: {e:?}"))?;
            Timer::after(Duration::from_secs(secs)).await;
            drop(session);
            Ok::<(), String>(())
        };
        match select(runner.run_with_handler(&handler), work).await {
            Either::First(r) => r.map_err(|e| format!("LE host stopped: {e:?}")),
            Either::Second(r) => r,
        }
    });
    result?;
    let n = handler.seen.borrow().len();
    println!(
        "bthost: LE scan via TrouBLE ({secs} s): {n} advertiser(s){}",
        handler.best.get().map(|r| format!(", strongest {r} dBm")).unwrap_or_default()
    );
    if let Some(want) = &handler.want {
        match handler.named.borrow().as_ref() {
            Some((name, addr, kind, rssi)) => println!(
                "bthost: found {name:?} at {} ({}) {rssi} dBm",
                crate::hci::BdAddr(*addr).full(),
                if *kind == 0 { "public" } else { "random" }
            ),
            None => println!("bthost: {want:?} not seen"),
        }
    }
    Ok(())
}

const UUID_HID_SERVICE: u16 = 0x1812;
const UUID_REPORT_MAP: u16 = 0x2a4b;
const UUID_REPORT: u16 = 0x2a4d;
const UUID_PROTOCOL_MODE: u16 = 0x2a4e;

/// What an LE HID session delivers: the report map once, then input reports.
pub enum HidEvent<'a> {
    ReportMap(&'a [u8]),
    Input(&'a [u8]),
}

/// Connect to an LE HID device (HID over GATT), pair (Just Works), read its
/// report map and stream input reports to `sink` for `secs` seconds
/// (0 = until disconnected). Standalone: runs its own TrouBLE stack.
pub fn hid(mux: Arc<Mux>, addr: crate::hci::BdAddr, random: bool, secs: u64, sink: &mut dyn FnMut(HidEvent)) -> Result<(), String> {
    let controller: LeController = ExternalController::new(LeTransport::new(mux));
    let mut resources: HostResources<DefaultPacketPool, 2, 4> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_io_capabilities(IoCapabilities::NoInputNoOutput)
        .build();
    let mut runner = stack.runner();
    futures::executor::block_on(async {
        match select(runner.run(), hid_session(&stack, addr, random, secs, sink)).await {
            Either::First(r) => r.map_err(|e| format!("LE host stopped: {e:?}")),
            Either::Second(r) => r,
        }
    })
}

pub type LeStack<'a> = Stack<'a, LeController, DefaultPacketPool>;
pub type Resources = HostResources<DefaultPacketPool, 4, 8>;

pub fn new_controller(mux: Arc<Mux>) -> LeController {
    ExternalController::new(LeTransport::new(mux))
}

/// The daemon's LE stack: central role, Just Works pairing.
pub fn build_stack<'a>(controller: LeController, resources: &'a mut Resources) -> LeStack<'a> {
    trouble_host::new(controller, resources).set_io_capabilities(IoCapabilities::NoInputNoOutput).build()
}

/// One LE HID session on a running stack (its runner polled elsewhere).
pub async fn hid_session(
    stack: &LeStack<'_>,
    addr: crate::hci::BdAddr,
    random: bool,
    secs: u64,
    sink: &mut dyn FnMut(HidEvent),
) -> Result<(), String> {
    let mut central = stack.central();
    let target = Address {
        kind: if random { AddrKind::RANDOM } else { AddrKind::PUBLIC },
        addr: BdAddr::new(addr.0),
    };
    let sink = std::cell::RefCell::new(sink);
    let config = ConnectConfig {
        scan_config: ScanConfig { filter_accept_list: &[target], ..Default::default() },
        connect_params: Default::default(),
    };
    let conn = embassy_time::with_timeout(Duration::from_secs(30), central.connect(&config))
        .await
        .map_err(|_| "LE connect: device not found within 30 s".to_string())?
        .map_err(|e| format!("LE connect: {e:?}"))?;
    log::info!("bthost: LE connected to {addr}");
    // Bond, so a reconnect re-encrypts with the stored key instead of
    // pairing again (TrouBLE connections are not bondable by default).
    let bond = std::env::var_os("BTUSBD_LE_NOBOND").is_none();
    conn.set_bondable(bond).map_err(|e| format!("set bondable: {e:?}"))?;
    // Many peripherals (the Nano's Mbed stack) send their own Security
    // Request right after connecting. Starting encryption ourselves at the
    // same time made TrouBLE reject that request (InvalidState) and drop the
    // link. Let the peripheral go first; ask only if it stays quiet.
    let mut asked = false;
    loop {
        let wait = if asked { Duration::from_secs(30) } else { Duration::from_millis(1500) };
        let ev = match embassy_time::with_timeout(wait, conn.next()).await {
            Err(_) if !asked => {
                conn.request_security().map_err(|e| format!("request security: {e:?}"))?;
                asked = true;
                continue;
            }
            other => other,
        };
        match ev {
            Err(_) => return Err("pairing timed out".to_string()),
            Ok(ConnectionEvent::PairingComplete { security_level, bond }) => {
                log::info!(
                    "bthost: paired ({security_level:?}){}",
                    if bond.is_some() { ", bonded" } else { "" }
                );
                // Store the final bond (legacy pairing: the peripheral's
                // LTK/EDIV/Rand). TrouBLE kept an earlier copy otherwise and
                // the reconnect's encryption failed (MIC failure).
                if let Some(b) = bond {
                    if let Err(e) = stack.add_bond_information(b) {
                        log::warn!("bthost: storing LE bond: {e:?}");
                    }
                }
                break;
            }
            Ok(ConnectionEvent::Encrypted { security_level, .. }) => {
                log::info!("bthost: link encrypted ({security_level:?})");
                // During a (bonding) pairing this comes before the key
                // distribution finishes. Starting GATT then put ATT traffic
                // into the peer's SMP key exchange, and the Nano's Mbed stack
                // hung. Give PairingComplete a moment before GATT.
                let wait = embassy_time::with_timeout(Duration::from_secs(3), async {
                    loop {
                        match conn.next().await {
                            ConnectionEvent::PairingComplete { bond, .. } => return Some(bond),
                            ConnectionEvent::Disconnected { .. } => return None,
                            _ => {}
                        }
                    }
                })
                .await;
                if let Ok(Some(Some(b))) = wait {
                    log::info!(
                        "bthost: paired, bonded (EDIV {}, Rand {}, key length {})",
                        if b.ediv != 0 { "set" } else { "zero" },
                        if b.rand != [0; 8] { "set" } else { "zero" },
                        b.encryption_key_len
                    );
                    if let Err(e) = stack.add_bond_information(b) {
                        log::warn!("bthost: storing LE bond: {e:?}");
                    }
                }
                break;
            }
            Ok(ConnectionEvent::PairingFailed(e)) => return Err(format!("pairing failed: {e:?}")),
            Ok(ConnectionEvent::Disconnected { reason }) => return Err(format!("disconnected: {reason:?}")),
            Ok(ConnectionEvent::PassKeyConfirm(_)) | Ok(ConnectionEvent::PassKeyDisplay(_)) => {
                return Err("device wants passkey confirmation; not supported yet".to_string())
            }
            Ok(_) => {}
        }
    }

    let client = GattClient::<LeController, DefaultPacketPool, 10>::new(&stack, &conn)
        .await
        .map_err(|e| format!("GATT: {e:?}"))?;
    let gatt = async {
        let services = client
            .services_by_uuid(&Uuid::new_short(UUID_HID_SERVICE))
            .await
            .map_err(|e| format!("service discovery: {e:?}"))?;
        let service = services.first().ok_or("no HID service")?;
        let chars: heapless::Vec<Characteristic<[u8]>, 16> =
            client.characteristics(service).await.map_err(|e| format!("characteristics: {e:?}"))?;
        println!("bthost: HID service with {} characteristics", chars.len());
        // Report Protocol mode (1), in case the device booted in boot mode.
        if let Some(pm) = chars.iter().find(|c| c.uuid == Uuid::new_short(UUID_PROTOCOL_MODE)) {
            let _ = client.write_characteristic_without_response(pm, &[1]).await;
        }
        if let Some(map) = chars.iter().find(|c| c.uuid == Uuid::new_short(UUID_REPORT_MAP)) {
            let mut buf = [0u8; 512];
            let n = client
                .read_handle_blob(map.handle, 0, &mut buf)
                .await
                .map_err(|e| format!("read report map: {e:?}"))?;
            println!("bthost: report map {n} bytes");
            (sink.borrow_mut())(HidEvent::ReportMap(&buf[..n]));
        }
        let mut listeners = Vec::new();
        for c in chars.iter().filter(|c| c.uuid == Uuid::new_short(UUID_REPORT) && c.cccd_handle.is_some()) {
            match client.subscribe(c, false).await {
                Ok(l) => listeners.push(l),
                Err(e) => log::warn!("bthost: subscribing to report {:#06x}: {e:?}", c.handle),
            }
        }
        println!("bthost: listening on {} input report(s)", listeners.len());
        let mut listener = listeners.into_iter().next().ok_or("no input report characteristic")?;
        let stream = async {
            loop {
                let n = listener.next().await;
                (sink.borrow_mut())(HidEvent::Input(n.as_ref()));
            }
        };
        let gone = async {
            loop {
                if let ConnectionEvent::Disconnected { reason } = conn.next().await {
                    log::info!("bthost: LE HID {addr} disconnected: {reason:?}");
                    break;
                }
            }
        };
        let live = select(stream, gone);
        if secs == 0 {
            live.await;
        } else {
            let _ = embassy_time::with_timeout(Duration::from_secs(secs), live).await;
        }
        Ok::<(), String>(())
    };
    let r = match select(client.task(), gatt).await {
        Either::First(r) => r.map_err(|e| format!("GATT client stopped: {e:?}")),
        Either::Second(r) => r,
    };
    conn.disconnect();
    Timer::after(Duration::from_millis(200)).await;
    r
}

/// Advertising reports collected while a scan is active (daemon use: the
/// runner is started with this as its event handler).
#[derive(Default)]
pub struct ScanCollector {
    found: std::cell::RefCell<Option<std::collections::BTreeMap<[u8; 6], LeFound>>>,
}

#[derive(Clone, Debug)]
pub struct LeFound {
    pub addr: crate::hci::BdAddr,
    pub random: bool,
    pub rssi: i8,
    pub name: Option<String>,
}

impl EventHandler for ScanCollector {
    fn on_adv_reports(&self, reports: LeAdvReportsIter) {
        if let Some(m) = self.found.borrow_mut().as_mut() {
            for r in reports.flatten() {
                let addr = r.addr.into_inner();
                let e = m.entry(addr).or_insert_with(|| LeFound {
                    addr: crate::hci::BdAddr(addr),
                    random: r.addr_kind.into_inner() != 0,
                    rssi: r.rssi,
                    name: None,
                });
                e.rssi = r.rssi;
                if let Some(n) = adv_name(r.data) {
                    e.name = Some(n);
                }
            }
        }
    }
}

/// Scan for `secs` seconds on a running stack whose runner uses `collector`.
pub async fn scan_with(stack: &LeStack<'_>, collector: &ScanCollector, secs: u64) -> Result<Vec<LeFound>, String> {
    let mut central = stack.central();
    let mut scanner = Scanner::new(&mut central);
    *collector.found.borrow_mut() = Some(Default::default());
    let config = ScanConfig {
        active: true,
        interval: Duration::from_millis(60),
        window: Duration::from_millis(30),
        ..Default::default()
    };
    let r = match scanner.scan(&config).await {
        Ok(session) => {
            Timer::after(Duration::from_secs(secs)).await;
            session.stop().await;
            Ok(())
        }
        Err(e) => Err(format!("LE scan: {e:?}")),
    };
    let found = collector.found.borrow_mut().take().unwrap_or_default();
    r.map(|_| found.into_values().collect())
}
