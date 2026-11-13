//! btusbd: Bluetooth HCI over USB (Bluetooth Core spec, Vol 4 Part B).
//!
//!   btusbd --probe SCHEME PORT   reset the controller and print its
//!                                version and address, then exit
//!
//! USB transport: HCI commands are class requests to the interface
//! (bmRequestType 0x20, bRequest 0), events arrive on the interrupt IN
//! endpoint, ACL data on the bulk endpoints. First step of C1 in
//! docs/SP3-ROADMAP.md; the Surface Pro 3's controller is a Marvell 88W8897
//! (1286:204B) that appears on xHCI port 6 once mrvl8897d has loaded the
//! combined Wi-Fi/Bluetooth firmware.

use std::str::FromStr;

use xhcid_interface::{
    ConfigureEndpointsReq, DeviceReqData, PortId, PortReqRecipient, PortReqTy, XhciClientHandle, XhciEndpHandle,
};

const OP_RESET: u16 = 0x0c03;
const OP_READ_LOCAL_NAME: u16 = 0x0c14;
const OP_READ_LOCAL_VERSION: u16 = 0x1001;
const OP_READ_BD_ADDR: u16 = 0x1009;
const EV_COMMAND_COMPLETE: u8 = 0x0e;
const EV_COMMAND_STATUS: u8 = 0x0f;

struct Hci {
    handle: XhciClientHandle,
    events: XhciEndpHandle,
    interface: u16,
}

impl Hci {
    fn command(&self, opcode: u16, params: &[u8]) -> Result<(), String> {
        let mut pkt = vec![opcode as u8, (opcode >> 8) as u8, params.len() as u8];
        pkt.extend_from_slice(params);
        self.handle
            .device_request(
                PortReqTy::Class,
                PortReqRecipient::Interface,
                0,
                0,
                self.interface,
                DeviceReqData::Out(&pkt),
            )
            .map_err(|e| format!("HCI command {opcode:#06x}: {e}"))
    }

    /// One whole event: [code, length, params...]; may span several
    /// interrupt packets.
    fn event(&mut self) -> Result<Vec<u8>, String> {
        let mut ev = Vec::new();
        let mut buf = [0u8; 64];
        loop {
            let st = self.events.transfer_read(&mut buf).map_err(|e| format!("event read: {e}"))?;
            let n = st.bytes_transferred as usize;
            ev.extend_from_slice(&buf[..n.min(buf.len())]);
            if ev.len() >= 2 && ev.len() >= 2 + ev[1] as usize {
                ev.truncate(2 + ev[1] as usize);
                return Ok(ev);
            }
            if n == 0 && ev.is_empty() {
                continue;
            }
        }
    }

    /// Send a command and return the Command Complete parameters after the
    /// status byte. Other events in between are logged and skipped.
    fn call(&mut self, opcode: u16, params: &[u8]) -> Result<Vec<u8>, String> {
        self.command(opcode, params)?;
        for _ in 0..16 {
            let ev = self.event()?;
            match ev[0] {
                EV_COMMAND_COMPLETE if ev.len() >= 6 && u16::from_le_bytes([ev[3], ev[4]]) == opcode => {
                    if ev[5] != 0 {
                        return Err(format!("HCI command {opcode:#06x} failed: status {:#04x}", ev[5]));
                    }
                    return Ok(ev[6..].to_vec());
                }
                EV_COMMAND_STATUS if ev.len() >= 6 && u16::from_le_bytes([ev[4], ev[5]]) == opcode && ev[2] != 0 => {
                    return Err(format!("HCI command {opcode:#06x}: status {:#04x}", ev[2]));
                }
                code => log::debug!("btusbd: skipping event {code:#04x} ({} bytes)", ev.len()),
            }
        }
        Err(format!("HCI command {opcode:#06x}: no Command Complete"))
    }
}

fn open(scheme: &str, port: &str) -> Result<Hci, String> {
    let port = PortId::from_str(port).map_err(|e| format!("port {port}: {e:?}"))?;
    let handle = XhciClientHandle::new(scheme.to_string(), port).map_err(|e| format!("opening {scheme} port {port}: {e}"))?;
    let desc = handle.get_standard_descs().map_err(|e| format!("descriptors: {e}"))?;
    let conf = desc.config_descs.first().ok_or("no configuration")?;
    let iface = conf
        .interface_descs
        .iter()
        .find(|i| i.class == 0xe0 && i.sub_class == 1 && i.protocol == 1 && i.alternate_setting == 0)
        .ok_or("no Bluetooth HCI interface (E0/01/01)")?;
    // Endpoints are numbered from 1 in descriptor order within the interface.
    let event_ep = iface
        .endpoints
        .iter()
        .position(|e| e.address & 0x80 != 0 && e.attributes & 3 == 3)
        .ok_or("no interrupt IN endpoint")? as u8
        + 1;
    log::info!(
        "btusbd: {} {} ({:04x}:{:04x}), interface {}, event endpoint {}",
        desc.manufacturer_str.as_deref().unwrap_or("?"),
        desc.product_str.as_deref().unwrap_or("?"),
        desc.vendor,
        desc.product,
        iface.number,
        event_ep
    );
    handle
        .configure_endpoints(&ConfigureEndpointsReq {
            config_desc: conf.configuration_value,
            interface_desc: Some(iface.number),
            alternate_setting: Some(0),
            hub_ports: None,
        })
        .map_err(|e| format!("configure: {e}"))?;
    let events = handle.open_endpoint(event_ep).map_err(|e| format!("event endpoint: {e}"))?;
    Ok(Hci { handle, events, interface: iface.number.into() })
}

fn probe(scheme: &str, port: &str) -> Result<(), String> {
    let mut hci = open(scheme, port)?;
    hci.call(OP_RESET, &[])?;
    println!("btusbd: HCI reset ok");
    let v = hci.call(OP_READ_LOCAL_VERSION, &[])?;
    if v.len() >= 8 {
        println!(
            "btusbd: HCI version {} rev {:#06x}, LMP version {}, manufacturer {} , LMP subversion {:#06x}",
            v[0],
            u16::from_le_bytes([v[1], v[2]]),
            v[3],
            u16::from_le_bytes([v[4], v[5]]),
            u16::from_le_bytes([v[6], v[7]])
        );
    }
    let a = hci.call(OP_READ_BD_ADDR, &[])?;
    if a.len() >= 6 {
        println!(
            "btusbd: address {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            a[5], a[4], a[3], a[2], a[1], a[0]
        );
    }
    let n = hci.call(OP_READ_LOCAL_NAME, &[])?;
    let name = String::from_utf8_lossy(n.split(|&b| b == 0).next().unwrap_or(&[]));
    println!("btusbd: local name {name:?}");
    Ok(())
}

fn main() {
    common::setup_logging("bluetooth", "usb", "btusbd", common::output_level(), common::file_level());
    let args: Vec<String> = std::env::args().collect();
    if args.len() == 4 && args[1] == "--probe" {
        if let Err(e) = probe(&args[2], &args[3]) {
            eprintln!("btusbd: {e}");
            std::process::exit(1);
        }
        return;
    }
    eprintln!("usage: btusbd --probe SCHEME PORT");
    std::process::exit(2);
}
