//! btusbd: Bluetooth HCI over USB (Bluetooth Core spec, Vol 4 Part B).
//!
//!   btusbd --probe SCHEME PORT   reset the controller and print its
//!                                version and address, then exit
//!   btusbd --scan SCHEME PORT    classic inquiry and LE scan; prints how
//!                                many devices answered (no addresses or
//!                                names: they are the neighbours')
//!
//! USB transport: HCI commands are class requests to the interface
//! (bmRequestType 0x20, bRequest 0), events arrive on the interrupt IN
//! endpoint, ACL data on the bulk endpoints. First step of C1 in
//! docs/SP3-ROADMAP.md; the Surface Pro 3's controller is a Marvell 88W8897
//! (1286:204B) that appears on xHCI port 6 once mrvl8897d has loaded the
//! combined Wi-Fi/Bluetooth firmware.

mod daemon;
mod transport;

use std::str::FromStr;

use xhcid_interface::{
    ConfigureEndpointsReq, DeviceReqData, PortId, PortReqRecipient, PortReqTy, XhciClientHandle, XhciEndpHandle,
};

const OP_RESET: u16 = 0x0c03;
const OP_READ_LOCAL_NAME: u16 = 0x0c14;
const OP_READ_LOCAL_VERSION: u16 = 0x1001;
const OP_READ_BD_ADDR: u16 = 0x1009;
const OP_SET_EVENT_MASK: u16 = 0x0c01;
const OP_WRITE_INQUIRY_MODE: u16 = 0x0c45;
const OP_WRITE_LE_HOST_SUPPORTED: u16 = 0x0c6d;
const OP_INQUIRY: u16 = 0x0401;
const OP_LE_SET_SCAN_PARAMETERS: u16 = 0x200b;
const OP_LE_SET_SCAN_ENABLE: u16 = 0x200c;
const EV_INQUIRY_COMPLETE: u8 = 0x01;
const EV_INQUIRY_RESULT: u8 = 0x02;
const EV_INQUIRY_RESULT_RSSI: u8 = 0x22;
const EV_EXTENDED_INQUIRY_RESULT: u8 = 0x2f;
const EV_LE_META: u8 = 0x3e;
const EV_COMMAND_COMPLETE: u8 = 0x0e;
const EV_COMMAND_STATUS: u8 = 0x0f;

pub struct Hci {
    handle: XhciClientHandle,
    events: XhciEndpHandle,
    interface: u16,
    bulk_in: u8,
    bulk_out: u8,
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
    for i in &conf.interface_descs {
        for e in &i.endpoints {
            log::debug!(
                "btusbd: if {} alt {} class {:02x}/{:02x}/{:02x}: ep {:#04x} attr {:#04x} maxpkt {} interval {}",
                i.number, i.alternate_setting, i.class, i.sub_class, i.protocol, e.address, e.attributes, e.max_packet_size, e.interval
            );
        }
    }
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
    let bulk = |dir_in: bool| {
        iface
            .endpoints
            .iter()
            .position(|e| (e.address & 0x80 != 0) == dir_in && e.attributes & 3 == 2)
            .map(|i| i as u8 + 1)
    };
    let bulk_in = bulk(true).ok_or("no bulk IN endpoint")?;
    let bulk_out = bulk(false).ok_or("no bulk OUT endpoint")?;
    log::info!(
        "btusbd: {} {} ({:04x}:{:04x}), interface {}, endpoints: event {}, bulk in {bulk_in}, bulk out {bulk_out}",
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
            // BTUSBD_NOSETIF: skip SET_INTERFACE (Linux never sends it here).
            interface_desc: if std::env::var_os("BTUSBD_NOSETIF").is_some() { None } else { Some(iface.number) },
            alternate_setting: if std::env::var_os("BTUSBD_NOSETIF").is_some() { None } else { Some(0) },
            hub_ports: None,
        })
        .map_err(|e| format!("configure: {e}"))?;
    let events = handle.open_endpoint(event_ep).map_err(|e| format!("event endpoint: {e}"))?;
    Ok(Hci { handle, events, interface: iface.number.into(), bulk_in, bulk_out })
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

/// Classic inquiry, then an LE scan; count distinct devices.
fn scan(scheme: &str, port: &str) -> Result<(), String> {
    use std::collections::HashMap;
    use std::time::{Duration, Instant};
    let mut hci = open(scheme, port)?;
    hci.call(OP_RESET, &[])?;
    // Linux's default mask, which includes LE Meta (bit 61).
    hci.call(OP_SET_EVENT_MASK, &0x3dbf_f807_fffb_ffffu64.to_le_bytes())?;
    let _ = hci.call(OP_WRITE_LE_HOST_SUPPORTED, &[1, 0]);
    let _ = hci.call(OP_WRITE_INQUIRY_MODE, &[2]); // results with RSSI and EIR

    // Classic: general inquiry access code, 5 x 1.28 s, unlimited responses.
    let mut classic: HashMap<[u8; 6], i8> = HashMap::new();
    hci.command(OP_INQUIRY, &[0x33, 0x8b, 0x9e, 5, 0])?;
    let t0 = Instant::now();
    loop {
        let ev = hci.event()?;
        match ev[0] {
            EV_INQUIRY_COMPLETE => break,
            EV_INQUIRY_RESULT_RSSI | EV_EXTENDED_INQUIRY_RESULT if ev.len() >= 3 => {
                // One response per event for EIR; RSSI variant: n x 14 bytes.
                let n = if ev[0] == EV_EXTENDED_INQUIRY_RESULT { 1 } else { ev[2] as usize };
                let stride = if ev[0] == EV_EXTENDED_INQUIRY_RESULT { 0 } else { 14 };
                for i in 0..n {
                    let at = 3 + i * stride;
                    if ev.len() >= at + 14 {
                        let mut a = [0u8; 6];
                        a.copy_from_slice(&ev[at..at + 6]);
                        classic.insert(a, ev[at + 13] as i8);
                    }
                }
            }
            EV_INQUIRY_RESULT if ev.len() >= 3 => {
                for i in 0..ev[2] as usize {
                    let at = 3 + i * 6;
                    if ev.len() >= at + 6 {
                        let mut a = [0u8; 6];
                        a.copy_from_slice(&ev[at..at + 6]);
                        classic.entry(a).or_insert(0);
                    }
                }
            }
            EV_COMMAND_STATUS if ev.len() >= 3 && ev[2] != 0 => {
                return Err(format!("inquiry refused: status {:#04x}", ev[2]));
            }
            _ => {}
        }
        if t0.elapsed() > Duration::from_secs(20) {
            break;
        }
    }
    let best = classic.values().filter(|r| **r != 0).max();
    println!(
        "btusbd: classic inquiry ({:?}): {} device(s){}",
        t0.elapsed(),
        classic.len(),
        best.map(|r| format!(", strongest {r} dBm")).unwrap_or_default()
    );

    // LE: passive scan, 10 ms interval/window, duplicates filtered.
    hci.call(OP_LE_SET_SCAN_PARAMETERS, &[0, 0x10, 0, 0x10, 0, 0, 0])?;
    hci.call(OP_LE_SET_SCAN_ENABLE, &[1, 1])?;
    let mut le: HashMap<[u8; 6], i8> = HashMap::new();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(8) {
        let ev = hci.event()?;
        // LE Meta, subevent 2 (advertising report): num, then per report
        // event type, address type, address, data length, data, RSSI.
        if ev[0] == EV_LE_META && ev.len() >= 4 && ev[2] == 0x02 {
            let mut at = 4;
            for _ in 0..ev[3] {
                if ev.len() < at + 9 {
                    break;
                }
                let mut a = [0u8; 6];
                a.copy_from_slice(&ev[at + 2..at + 8]);
                let dlen = ev[at + 8] as usize;
                let rssi = ev.get(at + 9 + dlen).copied().unwrap_or(0) as i8;
                le.insert(a, rssi);
                at += 10 + dlen;
            }
        }
    }
    hci.call(OP_LE_SET_SCAN_ENABLE, &[0, 0])?;
    let best = le.values().max();
    println!(
        "btusbd: LE scan (8 s): {} device(s){}",
        le.len(),
        best.map(|r| format!(", strongest {r} dBm")).unwrap_or_default()
    );
    Ok(())
}

/// The first Report ID (item 0x85) in a HID report descriptor.
fn first_report_id(map: &[u8]) -> Option<u8> {
    let mut i = 0;
    while i < map.len() {
        let prefix = map[i];
        if prefix == 0xfe {
            // Long item: size in the next byte.
            i += 3 + *map.get(i + 1)? as usize;
            continue;
        }
        let size = [0, 1, 2, 4][(prefix & 3) as usize];
        if prefix & 0xfc == 0x84 && size == 1 {
            return map.get(i + 1).copied();
        }
        i += 1 + size;
    }
    None
}

/// Leave without running exit handlers: with reader threads blocked in xhcid
/// and the logger, a plain exit() hung after the result was printed, and the
/// lingering process then clashed with the next run.
fn quit(code: i32) -> ! {
    use std::io::Write;
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
    unsafe { libc::_exit(code) }
}

/// Only one btusbd may drive the controller: two at once wedge xhcid's
/// endpoint state until reboot. The lock holds the owner's pid.
fn take_lock() -> Result<(), String> {
    const LOCK: &str = "/tmp/btusbd.lock";
    if let Ok(pid) = std::fs::read_to_string(LOCK) {
        let pid = pid.trim();
        // Live processes are listed in /scheme/sys/context (first column).
        let alive = std::fs::read_to_string("/scheme/sys/context")
            .map(|t| t.lines().any(|l| l.split_whitespace().next() == Some(pid)))
            .unwrap_or(false);
        if !pid.is_empty() && pid != std::process::id().to_string() && alive {
            return Err(format!("another btusbd (pid {pid}) is running"));
        }
    }
    std::fs::write(LOCK, std::process::id().to_string()).map_err(|e| format!("{LOCK}: {e}"))
}

fn main() {
    let level = if std::env::var_os("BTUSBD_DEBUG").is_some() { log::LevelFilter::Debug } else { common::output_level() };
    common::setup_logging("bluetooth", "usb", "btusbd", level, level);
    let args: Vec<String> = std::env::args().collect();
    let wants_device = args.len() >= 3;
    if wants_device {
        if let Err(e) = take_lock() {
            eprintln!("btusbd: {e}");
            quit(1);
        }
    }
    if args.len() == 4 && args[1] == "--probe" {
        if let Err(e) = probe(&args[2], &args[3]) {
            eprintln!("btusbd: {e}");
            quit(1);
        }
        return;
    }
    if args.len() == 4 && args[1] == "--scan" {
        if let Err(e) = scan(&args[2], &args[3]) {
            eprintln!("btusbd: {e}");
            quit(1);
        }
        return;
    }
    if args.len() >= 4 && args[1] == "--le-scan" {
        let secs = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(8);
        let want = args.get(5).cloned();
        let r = open(&args[2], &args[3]).and_then(transport::start).and_then(|mux| {
            let info = mux.init("Redox")?;
            println!(
                "btusbd: controller ready: HCI version {}, manufacturer {}",
                info.hci_version, info.manufacturer
            );
            bthost::le::scan(mux, secs, want)
        });
        if let Err(e) = r {
            eprintln!("btusbd: {e}");
            quit(1);
        }
        quit(0);
    }
    if args.len() >= 5 && args[1] == "--le-hid" {
        let random = args.iter().any(|a| a == "random");
        let secs = args.get(5).and_then(|s| s.parse().ok()).unwrap_or(20);
        let r = bthost::hci::BdAddr::parse(&args[4]).ok_or("bad address".to_string()).and_then(|addr| {
            let mux = open(&args[2], &args[3]).and_then(transport::start)?;
            mux.init("Redox")?;
            let mut n = 0usize;
            let mut hid: Option<hidinput::HidInput> = None;
            let mut report_id: Option<u8> = None;
            let mut display = if args.iter().any(|a| a == "input") {
                Some(inputd::ProducerHandle::new().map_err(|e| format!("inputd: {e}"))?)
            } else {
                None
            };
            bthost::le::hid(mux, addr, random, secs, &mut |e| match e {
                bthost::le::HidEvent::ReportMap(m) => {
                    println!("report map: {m:02x?}");
                    report_id = first_report_id(m);
                    match hidinput::HidInput::new(m) {
                        Ok(h) => hid = Some(h),
                        Err(e) => eprintln!("btusbd: {e}"),
                    }
                }
                bthost::le::HidEvent::Input(r) => {
                    n += 1;
                    if n <= 5 || n % 50 == 0 {
                        println!("input report #{n}: {r:02x?}");
                    }
                    // GATT reports carry no report ID; the map's (single)
                    // input report ID goes in front.
                    let mut buf = Vec::with_capacity(r.len() + 1);
                    buf.extend(report_id);
                    buf.extend_from_slice(r);
                    if let (Some(h), Some(d)) = (hid.as_mut(), display.as_mut()) {
                        h.handle_report(&buf, d, &mut |_| {});
                    }
                }
            })
        });
        if let Err(e) = r {
            eprintln!("btusbd: {e}");
            quit(1);
        }
        quit(0);
    }
    if args.len() >= 4 && args[1] == "--classic" {
        let r = open(&args[2], &args[3]).and_then(transport::start).and_then(|mux| {
            mux.init("Redox")?;
            bthost::tool::classic(mux, &args[4..])
        });
        if let Err(e) = r {
            eprintln!("btusbd: {e}");
            quit(1);
        }
        quit(0);
    }
    if args.len() >= 3 && !args[1].starts_with("--") {
        // Spawned by xhcid: btusbd SCHEME PORT [IF_NUM]. Opt-in while the
        // stack is young: /etc/bluetooth/autostart, or run it by hand.
        if args.len() >= 4 && std::env::var_os("BTUSBD_FORCE").is_none() && !std::path::Path::new("/etc/bluetooth/autostart").exists() {
            log::info!("btusbd: /etc/bluetooth/autostart missing; not starting the Bluetooth host");
            return;
        }
        let mux = match open(&args[1], &args[2]).and_then(transport::start) {
            Ok(m) => m,
            Err(e) => {
                log::error!("btusbd: {e}");
                quit(1);
            }
        };
        match mux.init("Redox") {
            Ok(info) => log::info!(
                "btusbd: controller ready (HCI version {}, manufacturer {})",
                info.hci_version,
                info.manufacturer
            ),
            Err(e) => {
                log::error!("btusbd: controller init: {e}");
                quit(1);
            }
        }
        let (tx, rx) = futures::channel::mpsc::unbounded();
        let audio: daemon::Audio = Default::default();
        let audio2 = audio.clone();
        let audio3 = audio.clone();
        std::thread::Builder::new().name("bt-audio".into()).spawn(move || daemon::audio_pump(audio3)).expect("audio thread");
        std::thread::Builder::new()
            .name("bt-host".into())
            .spawn(move || {
                daemon::run(mux, rx, audio2);
                quit(1);
            })
            .expect("host thread");
        daemon::serve(tx, audio);
    }
    eprintln!("usage: btusbd --probe|--scan SCHEME PORT");
    eprintln!("       btusbd SCHEME PORT [IF_NUM]   (daemon; /scheme/bluetooth/ctl)");
    eprintln!("       btusbd --classic SCHEME PORT inquiry|sdp|pair|forget|listen ...");
    eprintln!("       btusbd --le-scan SCHEME PORT [SECS] [NAME]");
    std::process::exit(2);
}
