//! `cdcecmd`: generic USB CDC-ECM (Communications Device Class - Ethernet
//! Networking Control Model 1.2) network driver.
//!
//! For multi-configuration adapters such as the Realtek RTL8153 (`0bda:8153`),
//! scans all configuration descriptors for CDC-ECM (class 2/6/0 + CDC Data
//! class 10/0/0 with bulk IN/OUT), selects that configuration immediately,
//! reads `iMACAddress` from the Ethernet Networking Functional Descriptor
//! (`0x24`/`0x0F`), enables packet reception via `SET_ETHERNET_PACKET_FILTER`,
//! and registers `network.cdcecm`.
//!
//! Spawned by `xhcid` via `drivers.toml` as `cdcecmd <scheme> <port> <interface>`.

use std::collections::VecDeque;
use std::io::{PipeWriter, Read, Write};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use std::{env, process, thread};

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventQueue};
use syscall::{Error, Result, EIO};
use xhcid_interface::{
    ConfigureEndpointsReq, DeviceReqData, EndpDirection, EndpointTy, PortId, PortReqRecipient,
    PortReqTy, XhciClientHandle, XhciEndpHandle,
};

const USB_REQ_GET_DESCRIPTOR: u8 = 0x06;
const USB_DESC_CONFIGURATION: u8 = 0x02;
const USB_DESC_STRING: u8 = 0x03;
const USB_DESC_CS_INTERFACE: u8 = 0x24;
const CDC_SUBTYPE_ETHERNET_FUNC: u8 = 0x0F;

const CDC_REQ_SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
const CDC_PACKET_TYPE_ALL_MULTICAST: u16 = 0x0002;
const CDC_PACKET_TYPE_DIRECTED: u16 = 0x0004;
const CDC_PACKET_TYPE_BROADCAST: u16 = 0x0008;

const CDC_NOTIF_NETWORK_CONNECTION: u8 = 0x00;
const CDC_NOTIF_CONNECTION_SPEED_CHANGE: u8 = 0x2A;

const RX_BUF_SIZE: usize = 2048;
const RX_QUEUE_MAX: usize = 1024;
const RX_MAX_FAILURES: u32 = 50;
const MIN_FRAME: usize = 14;
const MAX_FRAME: usize = 1522;
const STATS_INTERVAL: Duration = Duration::from_secs(30);

static RX_XFERS: AtomicU64 = AtomicU64::new(0);
static RX_BYTES: AtomicU64 = AtomicU64::new(0);
static RX_FRAMES: AtomicU64 = AtomicU64::new(0);
static RX_DROPPED: AtomicU64 = AtomicU64::new(0);
static RX_ERRORS: AtomicU64 = AtomicU64::new(0);
static TX_FRAMES: AtomicU64 = AtomicU64::new(0);
static TX_BYTES: AtomicU64 = AtomicU64::new(0);
static TX_DROPPED: AtomicU64 = AtomicU64::new(0);
static TX_ERRORS: AtomicU64 = AtomicU64::new(0);

struct CdcEcmAdapter {
    mac: [u8; 6],
    bulk_out: XhciEndpHandle,
    out_max_packet: usize,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    link_up: Arc<AtomicBool>,
}

impl NetworkAdapter for CdcEcmAdapter {
    fn link_up(&mut self) -> Option<bool> {
        Some(self.link_up.load(Ordering::Relaxed))
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.rx_queue.lock().unwrap().front().map_or(0, Vec::len)
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> Result<Option<usize>> {
        let Some(frame) = self.rx_queue.lock().unwrap().pop_front() else {
            return Ok(None);
        };
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Ok(Some(n))
    }

    fn write_packet(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.link_up.load(Ordering::Relaxed) {
            TX_DROPPED.fetch_add(1, Ordering::Relaxed);
            return Ok(buf.len());
        }
        match self.bulk_out.transfer_write(buf) {
            Ok(_) => {
                // CDC-ECM frames are delimited by short packets or ZLPs.
                if self.out_max_packet != 0 && !buf.is_empty() && buf.len() % self.out_max_packet == 0
                {
                    let _ = self.bulk_out.transfer_write(&[]);
                }
                TX_FRAMES.fetch_add(1, Ordering::Relaxed);
                TX_BYTES.fetch_add(buf.len() as u64, Ordering::Relaxed);
                Ok(buf.len())
            }
            Err(err) => {
                TX_ERRORS.fetch_add(1, Ordering::Relaxed);
                log::warn!("cdcecmd: tx failed: {err}");
                if let Err(rerr) = self.bulk_out.reset(false) {
                    log::warn!("cdcecmd: tx endpoint reset failed: {rerr}");
                }
                Err(Error::new(EIO))
            }
        }
    }
}

struct CdcEcmSelection {
    config_index: u8,
    config_value: u8,
    ctrl_if: u8,
    data_if: u8,
    data_alt: u8,
    intr_in: Option<u8>,
    bulk_in: u8,
    bulk_out: u8,
    out_max_packet: usize,
    in_max_packet: usize,
}

fn find_cdcecm(handle: &XhciClientHandle) -> Option<(u16, u16, CdcEcmSelection)> {
    let dev = handle.get_standard_descs().ok()?;
    log::info!(
        "cdcecmd: device {:04x}:{:04x} rev {:04x} {:?} {:?} configs {}",
        dev.vendor,
        dev.product,
        dev.release,
        dev.manufacturer_str.as_deref().unwrap_or(""),
        dev.product_str.as_deref().unwrap_or(""),
        dev.config_descs.len()
    );

    for (cfg_idx, cfg) in dev.config_descs.iter().enumerate() {
        log::info!(
            "cdcecmd:  config[{cfg_idx}] val={} interfaces={}",
            cfg.configuration_value,
            cfg.interface_descs.len()
        );
        for ifd in &cfg.interface_descs {
            log::info!(
                "cdcecmd:   if {} alt {} class {:02x}.{:02x}.{:02x} eps={}",
                ifd.number,
                ifd.alternate_setting,
                ifd.class,
                ifd.sub_class,
                ifd.protocol,
                ifd.endpoints.len()
            );
        }
    }

    for (cfg_idx, cfg) in dev.config_descs.iter().enumerate() {
        let mut ctrl_if = None;
        let mut intr_in = None;
        let mut data_if = None;

        // Compute 1-based endpoint indices matching xhcid's PortState::get_endp_desc.
        let mut ep_num = 0u8;
        for ifd in &cfg.interface_descs {
            let mut if_intr = None;
            let mut if_in = None;
            let mut if_out = None;
            let mut if_in_mps = 0usize;
            let mut if_out_mps = 0usize;

            for ep in &ifd.endpoints {
                ep_num = ep_num.checked_add(1)?;
                match (ep.ty(), ep.direction()) {
                    (EndpointTy::Interrupt, EndpDirection::In) => if_intr = Some(ep_num),
                    (EndpointTy::Bulk, EndpDirection::In) => {
                        if_in = Some(ep_num);
                        if_in_mps = usize::from(ep.max_packet_size & 0x07FF);
                    }
                    (EndpointTy::Bulk, EndpDirection::Out) => {
                        if_out = Some(ep_num);
                        if_out_mps = usize::from(ep.max_packet_size & 0x07FF);
                    }
                    _ => {}
                }
            }

            if ifd.class == 2 && ifd.sub_class == 6 && ifd.alternate_setting == 0 {
                ctrl_if = Some(ifd.number);
                if intr_in.is_none() {
                    intr_in = if_intr;
                }
            }
            if ifd.class == 10 {
                if let (Some(bi), Some(bo)) = (if_in, if_out) {
                    // Prefer a non-zero alternate setting if present (standard ECM).
                    if data_if.is_none() || ifd.alternate_setting != 0 {
                        data_if = Some((ifd.number, ifd.alternate_setting, bi, bo, if_in_mps, if_out_mps));
                    }
                }
            }
        }

        if let (Some(ctrl_if), Some((data_if, data_alt, bulk_in, bulk_out, in_mps, out_mps))) =
            (ctrl_if, data_if)
        {
            return Some((
                dev.vendor,
                dev.product,
                CdcEcmSelection {
                    config_index: cfg_idx as u8,
                    config_value: cfg.configuration_value,
                    ctrl_if,
                    data_if,
                    data_alt,
                    intr_in,
                    bulk_in,
                    bulk_out,
                    out_max_packet: out_mps,
                    in_max_packet: in_mps,
                },
            ));
        }
    }
    None
}

fn read_raw_config_desc(handle: &XhciClientHandle, config_index: u8) -> std::result::Result<Vec<u8>, String> {
    let mut hdr = [0u8; 4];
    handle
        .device_request(
            PortReqTy::Standard,
            PortReqRecipient::Device,
            USB_REQ_GET_DESCRIPTOR,
            (u16::from(USB_DESC_CONFIGURATION) << 8) | u16::from(config_index),
            0,
            DeviceReqData::In(&mut hdr),
        )
        .map_err(|e| format!("GET_DESCRIPTOR(CFG header): {e}"))?;
    let total_len = u16::from_le_bytes([hdr[2], hdr[3]]) as usize;
    if total_len < 9 {
        return Err(format!("short config descriptor total_len={total_len}"));
    }
    let mut buf = vec![0u8; total_len];
    handle
        .device_request(
            PortReqTy::Standard,
            PortReqRecipient::Device,
            USB_REQ_GET_DESCRIPTOR,
            (u16::from(USB_DESC_CONFIGURATION) << 8) | u16::from(config_index),
            0,
            DeviceReqData::In(&mut buf),
        )
        .map_err(|e| format!("GET_DESCRIPTOR(CFG {total_len}B): {e}"))?;
    Ok(buf)
}

fn parse_ecm_mac_string_index(raw_cfg: &[u8]) -> Option<u8> {
    let mut off = 0usize;
    while off + 2 <= raw_cfg.len() {
        let len = raw_cfg[off] as usize;
        if len < 2 || off + len > raw_cfg.len() {
            break;
        }
        let desc = &raw_cfg[off..off + len];
        if desc[1] == USB_DESC_CS_INTERFACE && len >= 13 && desc[2] == CDC_SUBTYPE_ETHERNET_FUNC {
            return Some(desc[3]);
        }
        off += len;
    }
    None
}

fn read_mac_string(handle: &XhciClientHandle, index: u8) -> std::result::Result<[u8; 6], String> {
    if index == 0 {
        return Err("iMACAddress is 0".into());
    }
    let mut lang_hdr = [0u8; 2];
    handle
        .device_request(
            PortReqTy::Standard,
            PortReqRecipient::Device,
            USB_REQ_GET_DESCRIPTOR,
            (u16::from(USB_DESC_STRING) << 8) | u16::from(index),
            0x0409,
            DeviceReqData::In(&mut lang_hdr),
        )
        .map_err(|e| format!("GET_DESCRIPTOR(STR {index} header): {e}"))?;
    let len = lang_hdr[0] as usize;
    if len < 26 {
        return Err(format!("MAC string descriptor too short: {len}"));
    }
    let mut buf = vec![0u8; len];
    handle
        .device_request(
            PortReqTy::Standard,
            PortReqRecipient::Device,
            USB_REQ_GET_DESCRIPTOR,
            (u16::from(USB_DESC_STRING) << 8) | u16::from(index),
            0x0409,
            DeviceReqData::In(&mut buf),
        )
        .map_err(|e| format!("GET_DESCRIPTOR(STR {index} {len}B): {e}"))?;

    let mut hex = String::with_capacity(12);
    for ch in buf[2..].chunks_exact(2) {
        let code = u16::from_le_bytes([ch[0], ch[1]]);
        if let Some(c) = char::from_u32(u32::from(code)) {
            hex.push(c);
        }
    }
    if hex.len() < 12 {
        return Err(format!("decoded MAC string too short: {hex:?}"));
    }
    let mut mac = [0u8; 6];
    for (i, slot) in mac.iter_mut().enumerate() {
        *slot = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16)
            .map_err(|e| format!("bad hex in MAC string {hex:?}: {e}"))?;
    }
    Ok(mac)
}

fn rx_loop(
    mut bulk_in: XhciEndpHandle,
    rx_queue: Arc<Mutex<VecDeque<Vec<u8>>>>,
    mut wake: PipeWriter,
) {
    let mut buf = vec![0u8; RX_BUF_SIZE];
    let mut failures = 0u32;
    loop {
        match bulk_in.transfer_read(&mut buf) {
            Ok(st) => {
                failures = 0;
                let n = st.bytes_transferred as usize;
                RX_XFERS.fetch_add(1, Ordering::Relaxed);
                RX_BYTES.fetch_add(n as u64, Ordering::Relaxed);
                if (MIN_FRAME..=MAX_FRAME).contains(&n) {
                    let mut q = rx_queue.lock().unwrap();
                    if q.len() < RX_QUEUE_MAX {
                        q.push_back(buf[..n].to_vec());
                        RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                        drop(q);
                        let _ = wake.write(&[1]);
                    } else {
                        RX_DROPPED.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            Err(err) => {
                failures += 1;
                RX_ERRORS.fetch_add(1, Ordering::Relaxed);
                if failures <= 5 || failures % 10 == 0 {
                    log::warn!("cdcecmd: rx error ({failures}/{RX_MAX_FAILURES}): {err}");
                }
                let _ = bulk_in.reset(false);
                if failures >= RX_MAX_FAILURES {
                    log::error!("cdcecmd: too many rx errors; stopping rx thread");
                    return;
                }
                thread::sleep(Duration::from_millis(20));
            }
        }
    }
}

fn intr_loop(mut intr_in: XhciEndpHandle, link_up: Arc<AtomicBool>) {
    let mut buf = [0u8; 64];
    let mut last_speed: Option<(u32, u32)> = None;
    loop {
        match intr_in.transfer_read(&mut buf) {
            Ok(st) => {
                let n = st.bytes_transferred as usize;
                if n >= 8 && buf[0] == 0xA1 {
                    match buf[1] {
                        CDC_NOTIF_NETWORK_CONNECTION => {
                            let up = u16::from_le_bytes([buf[2], buf[3]]) != 0;
                            let prev = link_up.swap(up, Ordering::Relaxed);
                            if prev != up {
                                log::info!("cdcecmd: link {}", if up { "UP" } else { "DOWN" });
                            }
                        }
                        CDC_NOTIF_CONNECTION_SPEED_CHANGE if n >= 16 => {
                            let down = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
                            let up = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
                            if last_speed != Some((down, up)) {
                                last_speed = Some((down, up));
                                log::info!(
                                    "cdcecmd: speed down={} Mb/s up={} Mb/s",
                                    down / 1_000_000,
                                    up / 1_000_000
                                );
                            }
                            // Some adapters (e.g. RTL8153 config 2) report link up via
                            // non-zero CONNECTION_SPEED_CHANGE without resending
                            // NETWORK_CONNECTION(1).
                            let speed_up = down > 0 || up > 0;
                            let prev = link_up.swap(speed_up, Ordering::Relaxed);
                            if prev != speed_up {
                                log::info!(
                                    "cdcecmd: link {} (from speed notification)",
                                    if speed_up { "UP" } else { "DOWN" }
                                );
                            }
                        }
                        other => {
                            log::debug!("cdcecmd: notification {other:#x} ({n}B)");
                        }
                    }
                }
            }
            Err(err) => {
                log::warn!("cdcecmd: intr error: {err}");
                let _ = intr_in.reset(false);
                thread::sleep(Duration::from_millis(250));
            }
        }
    }
}

fn set_nonblock(fd: std::os::fd::RawFd) {
    if let Err(err) = syscall::fcntl(fd as usize, syscall::F_SETFL, syscall::O_NONBLOCK) {
        log::warn!("cdcecmd: cannot set O_NONBLOCK on pipe fd {fd}: {err}");
    }
}

/// Realtek adapters boot as a one-LUN "driver CD" (class 8/6/80, 0bda:8151); ejecting the
/// medium makes them re-enumerate as the Ethernet persona. Bulk-Only Transport (USB Mass
/// Storage BOT spec): CBW with SCSI START STOP UNIT (LoEj=1, Start=0), then read the CSW.
fn eject_driver_cd(handle: &XhciClientHandle, dev: &xhcid_interface::DevDesc) {
    let Some(cfg) = dev.config_descs.first() else {
        log::error!("cdcecmd: driver-CD persona without a configuration");
        return;
    };
    let mut ep_num = 0u8;
    let mut found = None;
    for ifd in &cfg.interface_descs {
        let (mut bi, mut bo) = (None, None);
        for ep in &ifd.endpoints {
            ep_num += 1;
            match (ep.ty(), ep.direction()) {
                (EndpointTy::Bulk, EndpDirection::In) => bi = Some(ep_num),
                (EndpointTy::Bulk, EndpDirection::Out) => bo = Some(ep_num),
                _ => {}
            }
        }
        if ifd.class == 8 && ifd.alternate_setting == 0 {
            if let (Some(i), Some(o)) = (bi, bo) {
                found = Some((ifd.number, i, o));
                break;
            }
        }
    }
    let Some((ifnum, ep_in, ep_out)) = found else {
        log::error!("cdcecmd: driver-CD persona: no bulk endpoints on the mass-storage interface");
        return;
    };
    log::info!(
        "cdcecmd: Realtek driver-CD persona (0bda:8151): ejecting to switch to Ethernet (if {ifnum}, bulk in {ep_in} out {ep_out})"
    );
    if let Err(err) = handle.configure_endpoints(&ConfigureEndpointsReq {
        config_desc: cfg.configuration_value,
        interface_desc: Some(ifnum),
        alternate_setting: Some(0),
        hub_ports: None,
    }) {
        log::error!("cdcecmd: configure_endpoints for eject failed: {err}");
        return;
    }
    let (Ok(mut bin), Ok(mut bout)) = (handle.open_endpoint(ep_in), handle.open_endpoint(ep_out))
    else {
        log::error!("cdcecmd: cannot open the mass-storage endpoints");
        return;
    };
    let mut cbw = [0u8; 31];
    cbw[0..4].copy_from_slice(&0x4342_5355u32.to_le_bytes()); // "USBC"
    cbw[4..8].copy_from_slice(&0x4A55_5354u32.to_le_bytes()); // tag
    // data transfer length 0, flags 0 (host to device), LUN 0
    cbw[14] = 6; // CB length
    cbw[15..21].copy_from_slice(&[0x1B, 0x00, 0x00, 0x00, 0x02, 0x00]); // START STOP UNIT, LoEj
    if let Err(err) = bout.transfer_write(&cbw) {
        log::warn!("cdcecmd: eject CBW failed: {err}");
        return;
    }
    let mut csw = [0u8; 13];
    match bin.transfer_read(&mut csw) {
        Ok(st) => log::info!("cdcecmd: eject CSW read {:?}, CSW status byte {:#04x}", st, csw[12]),
        // The adapter may drop off the bus before answering: that is the expected outcome.
        Err(err) => log::info!("cdcecmd: no CSW after eject ({err}); device probably re-enumerating"),
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    const USAGE: &str = "usage: cdcecmd <scheme> <port> <interface>";
    let mut args = env::args().skip(1);
    let scheme_name = args.next().expect(USAGE);
    let port: PortId = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("cdcecmd: invalid port id");
    let interface: u8 = args
        .next()
        .expect(USAGE)
        .parse()
        .expect("cdcecmd: invalid interface number");

    let log_name = format!(
        "{}_{}_cdcecm",
        scheme_name.trim_start_matches("usb."),
        port
    );
    common::setup_logging(
        "net",
        "usb",
        &log_name,
        common::output_level(),
        common::file_level(),
    );
    log::info!("cdcecmd: starting on {scheme_name} port {port} iface {interface}");

    let handle = match XhciClientHandle::new(scheme_name.clone(), port) {
        Ok(h) => h,
        Err(err) => {
            log::error!("cdcecmd: open port failed: {err}");
            process::exit(1);
        }
    };

    if let Ok(dev) = handle.get_standard_descs() {
        if dev.vendor == 0x0bda && dev.product == 0x8151 {
            eject_driver_cd(&handle, &dev);
            // The adapter re-enumerates as Ethernet; xhcid spawns us again for that persona.
            process::exit(0);
        }
    }

    let Some((vendor, product, sel)) = find_cdcecm(&handle) else {
        log::error!("cdcecmd: no CDC-ECM configuration found on {scheme_name} port {port}");
        process::exit(1);
    };
    log::info!(
        "cdcecmd: selected {vendor:04x}:{product:04x} cfg[{}]={}: ctrl_if={} data_if={} alt={} intr={:?} bi={}({}) bo={}({})",
        sel.config_index,
        sel.config_value,
        sel.ctrl_if,
        sel.data_if,
        sel.data_alt,
        sel.intr_in,
        sel.bulk_in,
        sel.in_max_packet,
        sel.bulk_out,
        sel.out_max_packet
    );

    if let Err(err) = handle.configure_endpoints(&ConfigureEndpointsReq {
        config_desc: sel.config_value,
        interface_desc: Some(sel.data_if),
        alternate_setting: Some(sel.data_alt),
        hub_ports: None,
    }) {
        log::error!("cdcecmd: configure_endpoints failed: {err}");
        process::exit(1);
    }

    let mac = match read_raw_config_desc(&handle, sel.config_index)
        .and_then(|raw| {
            let idx = parse_ecm_mac_string_index(&raw)
                .ok_or_else(|| "CDC Ethernet functional descriptor missing".to_string())?;
            read_mac_string(&handle, idx)
        }) {
        Ok(mac) => mac,
        Err(err) => {
            log::warn!("cdcecmd: failed to read iMACAddress ({err}); using fallback locally-administered MAC");
            [0x02, 0x00, (vendor >> 8) as u8, vendor as u8, (product >> 8) as u8, product as u8]
        }
    };
    log::info!(
        "cdcecmd: MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );

    let filter = CDC_PACKET_TYPE_ALL_MULTICAST | CDC_PACKET_TYPE_DIRECTED | CDC_PACKET_TYPE_BROADCAST;
    if let Err(err) = handle.device_request(
        PortReqTy::Class,
        PortReqRecipient::Interface,
        CDC_REQ_SET_ETHERNET_PACKET_FILTER,
        filter,
        u16::from(sel.ctrl_if),
        DeviceReqData::NoData,
    ) {
        log::warn!("cdcecmd: SET_ETHERNET_PACKET_FILTER failed: {err}");
    }

    let bulk_in = handle
        .open_endpoint(sel.bulk_in)
        .expect("cdcecmd: open bulk IN failed");
    let bulk_out = handle
        .open_endpoint(sel.bulk_out)
        .expect("cdcecmd: open bulk OUT failed");
    let intr_in = sel.intr_in.and_then(|ep| match handle.open_endpoint(ep) {
        Ok(h) => Some(h),
        Err(err) => {
            log::warn!("cdcecmd: open intr IN ep {ep} failed: {err}");
            None
        }
    });

    let link_up = Arc::new(AtomicBool::new(true));
    if let Some(intr) = intr_in {
        let link_flag = Arc::clone(&link_up);
        thread::Builder::new()
            .name("cdcecmd-intr".into())
            .spawn(move || intr_loop(intr, link_flag))
            .expect("cdcecmd: spawn intr thread");
    }

    let (mut rx_wake_r, rx_wake_w) = std::io::pipe().expect("cdcecmd: create rx wake pipe");
    // The event loop reads these pipes after an event; a second event for bytes that were already drained would
    // otherwise block the whole loop (and the netstack write waiting on it) until the next frame/tick arrives.
    set_nonblock(rx_wake_r.as_raw_fd());
    set_nonblock(rx_wake_w.as_raw_fd());
    let rx_queue = Arc::new(Mutex::new(VecDeque::with_capacity(64)));
    let rx_q = Arc::clone(&rx_queue);
    thread::Builder::new()
        .name("cdcecmd-rx".into())
        .spawn(move || rx_loop(bulk_in, rx_q, rx_wake_w))
        .expect("cdcecmd: spawn rx thread");

    let (mut tick_r, mut tick_w) = std::io::pipe().expect("cdcecmd: create tick pipe");
    set_nonblock(tick_r.as_raw_fd());
    thread::Builder::new()
        .name("cdcecmd-stats".into())
        .spawn(move || loop {
            thread::sleep(STATS_INTERVAL);
            if tick_w.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("cdcecmd: spawn stats thread");

    let adapter = CdcEcmAdapter {
        mac,
        bulk_out,
        out_max_packet: sel.out_max_packet,
        rx_queue,
        link_up: Arc::clone(&link_up),
    };
    let mut scheme = NetworkScheme::new(move || adapter, daemon, "network.cdcecm".to_string());

    user_data! {
        enum Source {
            Rx,
            Tick,
            Scheme,
        }
    }
    let mut event_queue = EventQueue::<Source>::new().expect("cdcecmd: event queue");
    event_queue
        .subscribe(rx_wake_r.as_raw_fd() as usize, Source::Rx, event::EventFlags::READ)
        .expect("cdcecmd: watch rx pipe");
    event_queue
        .subscribe(tick_r.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ)
        .expect("cdcecmd: watch tick pipe");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("cdcecmd: watch scheme");

    let mut drain = [0u8; 64];
    loop {
        let ev = match event_queue.next() {
            Some(Ok(ev)) => ev,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("cdcecmd: event queue error: {e}"),
            None => break,
        };
        match ev.user_data {
            Source::Rx => {
                // Drain until empty (the pipe is non-blocking), then post EVENT_READ to the
                // readers: driver-network only does that from notify_readers() (base#63).
                while matches!(rx_wake_r.read(&mut drain), Ok(n) if n > 0) {}
                scheme.notify_readers().expect("cdcecmd: failed to notify readers");
                continue;
            }
            Source::Tick => {
                let _ = tick_r.read(&mut drain);
                log::info!(
                    "cdcecmd stats: rx {} ({}B, xfers={}, drop={}, err={}); tx {} ({}B, drop={}, err={}); link {}",
                    RX_FRAMES.load(Ordering::Relaxed),
                    RX_BYTES.load(Ordering::Relaxed),
                    RX_XFERS.load(Ordering::Relaxed),
                    RX_DROPPED.load(Ordering::Relaxed),
                    RX_ERRORS.load(Ordering::Relaxed),
                    TX_FRAMES.load(Ordering::Relaxed),
                    TX_BYTES.load(Ordering::Relaxed),
                    TX_DROPPED.load(Ordering::Relaxed),
                    TX_ERRORS.load(Ordering::Relaxed),
                    if link_up.load(Ordering::Relaxed) { "up" } else { "down" }
                );
            }
            Source::Scheme => {}
        }
        scheme.tick().expect("cdcecmd: scheme tick failed");
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new_unsupervised(daemon);
}
