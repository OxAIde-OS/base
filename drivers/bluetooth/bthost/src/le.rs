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
}

impl LeTransport {
    /// Attach to the mux; from now on LE events and ACL go to this transport.
    pub fn new(mux: Arc<Mux>) -> Self {
        let (tx, rx) = unbounded();
        mux.set_le(tx);
        LeTransport { mux, rx: futures::lock::Mutex::new(rx) }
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
            PacketKind::AclData => self.mux.send_acl(&v).map_err(LeError::Io),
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
