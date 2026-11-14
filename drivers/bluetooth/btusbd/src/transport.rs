//! USB HCI transport for bthost: commands as class requests on the control
//! endpoint, events from the interrupt IN endpoint, ACL data on the bulk
//! endpoints. One reader thread per IN endpoint feeds the mux.

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use bthost::{HciTransport, Mux};
use xhcid_interface::{DeviceReqData, PortReqRecipient, PortReqTy, XhciClientHandle, XhciEndpHandle};

use crate::Hci;

pub struct UsbHci {
    handle: Mutex<XhciClientHandle>,
    interface: u16,
    /// ACL writes go to a writer thread: a USB transfer that never
    /// completes must not block the host stack's executor.
    acl_tx: Mutex<std::sync::mpsc::Sender<Vec<u8>>>,
}

impl HciTransport for UsbHci {
    fn send_command(&self, pkt: &[u8]) -> Result<(), String> {
        self.handle
            .lock()
            .unwrap()
            .device_request(
                PortReqTy::Class,
                PortReqRecipient::Interface,
                0,
                0,
                self.interface,
                DeviceReqData::Out(pkt),
            )
            .map_err(|e| e.to_string())
    }

    fn send_acl(&self, pkt: &[u8]) -> Result<(), String> {
        self.acl_tx.lock().unwrap().send(pkt.to_vec()).map_err(|_| "ACL writer stopped".to_string())
    }
}

/// Start the transport: returns the mux with reader threads running.
pub fn start(hci: Hci) -> Result<Arc<Mux>, String> {
    let Hci { handle, events, interface, bulk_in, bulk_out } = hci;
    let bulk_in = handle.open_endpoint(bulk_in).map_err(|e| format!("bulk IN endpoint: {e}"))?;
    let bulk_out = handle.open_endpoint(bulk_out).map_err(|e| format!("bulk OUT endpoint: {e}"))?;
    let (acl_tx, acl_rx) = std::sync::mpsc::channel::<Vec<u8>>();
    thread::Builder::new()
        .name("hci-acl-out".into())
        .spawn(move || acl_writer(bulk_out, acl_rx))
        .map_err(|e| e.to_string())?;
    let usb = Arc::new(UsbHci { handle: Mutex::new(handle), interface, acl_tx: Mutex::new(acl_tx) });
    let mux = Mux::new(usb);

    let m = mux.clone();
    thread::Builder::new()
        .name("hci-events".into())
        .spawn(move || event_reader(events, m))
        .map_err(|e| e.to_string())?;
    let m = mux.clone();
    thread::Builder::new()
        .name("hci-acl".into())
        .spawn(move || acl_reader(bulk_in, m))
        .map_err(|e| e.to_string())?;
    Ok(mux)
}

fn event_reader(mut ep: XhciEndpHandle, mux: Arc<Mux>) {
    let mut ev: Vec<u8> = Vec::new();
    let mut buf = [0u8; 64];
    let mut failures = 0;
    loop {
        let n = match ep.transfer_read(&mut buf) {
            Ok(st) => {
                failures = 0;
                (st.bytes_transferred as usize).min(buf.len())
            }
            Err(e) => {
                failures += 1;
                log::warn!("btusbd: event read: {e}");
                if failures > 20 {
                    log::error!("btusbd: event endpoint keeps failing, controller gone?");
                    std::process::exit(1);
                }
                let _ = ep.reset(false);
                ev.clear();
                thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        ev.extend_from_slice(&buf[..n]);
        // An event spans one or more interrupt packets; a short packet ends it.
        while ev.len() >= 2 && ev.len() >= 2 + ev[1] as usize {
            let rest = ev.split_off(2 + ev[1] as usize);
            mux.on_event(std::mem::replace(&mut ev, rest));
        }
        if n < buf.len() && !ev.is_empty() && ev.len() < 2 + ev.get(1).copied().unwrap_or(0) as usize {
            log::warn!("btusbd: dropping truncated event ({} bytes)", ev.len());
            ev.clear();
        }
    }
}

fn acl_reader(mut ep: XhciEndpHandle, mux: Arc<Mux>) {
    let mut acc: Vec<u8> = Vec::new();
    let mut buf = vec![0u8; 4096];
    let mut failures = 0;
    loop {
        let n = match ep.transfer_read(&mut buf) {
            Ok(st) => {
                failures = 0;
                (st.bytes_transferred as usize).min(buf.len())
            }
            Err(e) => {
                failures += 1;
                log::warn!("btusbd: ACL read: {e}");
                if failures > 20 {
                    log::error!("btusbd: ACL endpoint keeps failing");
                    return;
                }
                let _ = ep.reset(false);
                acc.clear();
                thread::sleep(Duration::from_millis(50));
                continue;
            }
        };
        log::debug!("btusbd: ACL in {n} bytes");
        acc.extend_from_slice(&buf[..n]);
        while acc.len() >= 4 {
            let len = 4 + u16::from_le_bytes([acc[2], acc[3]]) as usize;
            if acc.len() < len {
                break;
            }
            let rest = acc.split_off(len);
            mux.on_acl(std::mem::replace(&mut acc, rest));
        }
    }
}

fn acl_writer(mut ep: XhciEndpHandle, rx: std::sync::mpsc::Receiver<Vec<u8>>) {
    while let Ok(pkt) = rx.recv() {
        log::debug!("btusbd: ACL out {} bytes", pkt.len());
        match ep.transfer_write(&pkt) {
            Ok(st) => log::debug!("btusbd: ACL out done: {st:?}"),
            Err(e) => {
                log::warn!("btusbd: ACL write: {e}");
                let _ = ep.reset(false);
            }
        }
    }
}
