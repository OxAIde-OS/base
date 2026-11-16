use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::mem::size_of;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;
use std::{env, process, thread, time};

use dhcp::Dhcp;

mod dhcp;

macro_rules! try_fmt {
    ($e:expr, $m:expr) => {
        match $e {
            Ok(ok) => ok,
            Err(err) => return Err(format!("{}: {}", $m, err)),
        }
    };
}

fn get_cfg_value(path: &str) -> Result<String, String> {
    let path = format!("/scheme/netcfg/{path}");
    let mut file = File::open(&path).map_err(|_| format!("Can't open {path}"))?;
    let mut result = String::new();
    file.read_to_string(&mut result)
        .map_err(|_| format!("Can't read {path}"))?;
    Ok(result)
}

fn get_iface_cfg_value(iface: &str, cfg: &str) -> Result<String, String> {
    let path = format!("ifaces/{iface}/{cfg}");
    get_cfg_value(&path)
}

fn set_cfg_value(path: &str, value: &str) -> Result<(), String> {
    let path = format!("/scheme/netcfg/{path}");
    let mut file = OpenOptions::new()
        .read(false)
        .write(true)
        .create(false)
        .open(&path)
        .map_err(|_| format!("Can't open {path}"))?;
    file.write(value.as_bytes())
        .map(|_| ())
        .map_err(|_| format!("Can't write {value} to {path}"))?;
    file.sync_data()
        .map_err(|_| format!("Can't commit {value} to {path}"))
}

fn set_iface_cfg_value(iface: &str, cfg: &str, value: &str) -> Result<(), String> {
    let path = format!("ifaces/{iface}/{cfg}");
    set_cfg_value(&path, value)
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, Ord, PartialOrd, Default)]
struct MacAddr {
    bytes: [u8; 6],
}

impl MacAddr {
    fn from_str(string: &str) -> Self {
        MacAddr::try_parse_with_delimeter(string, ':')
            .or_else(|| MacAddr::try_parse_with_delimeter(string, '-'))
            .unwrap_or_default()
    }

    fn try_parse_with_delimeter(string: &str, delimeter: char) -> Option<MacAddr> {
        let mut addr = MacAddr::default();
        let mut segments = 0;

        for part in string.split(delimeter) {
            if segments >= addr.bytes.len() {
                return None;
            }
            addr.bytes[segments] = match u8::from_str_radix(part, 16) {
                Ok(b) => b,
                _ => return None,
            };
            segments += 1;
        }

        if segments == addr.bytes.len() {
            Some(addr)
        } else {
            None
        }
    }

    fn to_string(&self) -> String {
        format!(
            "{:>02X}-{:>02X}-{:>02X}-{:>02X}-{:>02X}-{:>02X}",
            self.bytes[0],
            self.bytes[1],
            self.bytes[2],
            self.bytes[3],
            self.bytes[4],
            self.bytes[5]
        )
    }
}

#[derive(Default, Debug)]
struct DhcpOptions {
    msg_type: Option<u8>,
    subnet: Option<[u8; 4]>,
    router: Option<[u8; 4]>,
    dns: Option<[u8; 4]>,
    lease_time: Option<u32>,
    server_id: Option<[u8; 4]>,
}

fn parse_options(raw_options: &[u8], verbose: bool) -> DhcpOptions {
    let mut parsed = DhcpOptions::default();
    let mut options = raw_options.iter();
    while let Some(option) = options.next() {
        match *option {
            0 => (),
            255 => break,
            _ => {
                if let Some(len) = options.next() {
                    let len = *len as usize;
                    if len <= options.as_slice().len() {
                        let data = &options.as_slice()[..len];
                        for _ in 0..len {
                            options.next();
                        }
                        match *option {
                            1 => {
                                if verbose {
                                    println!("DHCP: Subnet Mask: {data:?}");
                                }
                                if data.len() == 4 && parsed.subnet.is_none() {
                                    parsed.subnet = Some([data[0], data[1], data[2], data[3]]);
                                }
                            }
                            3 => {
                                if verbose {
                                    println!("DHCP: Router: {data:?}");
                                }
                                if data.len() >= 4 && parsed.router.is_none() {
                                    parsed.router = Some([data[0], data[1], data[2], data[3]]);
                                }
                            }
                            6 => {
                                if verbose {
                                    println!("DHCP: Domain Name Server: {data:?}");
                                }
                                if data.len() >= 4 && parsed.dns.is_none() {
                                    parsed.dns = Some([data[0], data[1], data[2], data[3]]);
                                }
                            }
                            51 => {
                                if verbose {
                                    println!("DHCP: Lease Time: {data:?}");
                                }
                                if data.len() == 4 && parsed.lease_time.is_none() {
                                    parsed.lease_time = Some(u32::from_be_bytes([
                                        data[0], data[1], data[2], data[3],
                                    ]));
                                }
                            }
                            53 => {
                                if verbose {
                                    println!("DHCP: Message Type: {data:?}");
                                }
                                if data.len() == 1 {
                                    parsed.msg_type = Some(data[0]);
                                }
                            }
                            54 => {
                                if verbose {
                                    println!("DHCP: Server ID: {data:?}");
                                }
                                if data.len() == 4 && parsed.server_id.is_none() {
                                    parsed.server_id = Some([data[0], data[1], data[2], data[3]]);
                                }
                            }
                            _ => {
                                if verbose {
                                    println!("DHCP: {option}: {data:?}");
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    parsed
}

struct Lease {
    ip: [u8; 4],
    mask_len: u32,
    router: Option<[u8; 4]>,
    lease_secs: u32,
}

static TID_COUNTER: AtomicU32 = AtomicU32::new(0);

fn dhcp(iface: &str, verbose: bool) -> Result<Lease, String> {
    let current_mac = MacAddr::from_str(get_iface_cfg_value(iface, "mac")?.trim());

    let current_ip = get_iface_cfg_value(iface, "addr/list")?
        .lines()
        .next()
        .map(|l| l.to_owned())
        .unwrap_or("0.0.0.0".to_string());

    if verbose {
        println!(
            "DHCP: MAC: {} Current IP: {}",
            current_mac.to_string(),
            current_ip.trim()
        );
    }

    let time_nanos = try_fmt!(
        time::SystemTime::now().duration_since(time::UNIX_EPOCH),
        "failed to get time"
    )
    .subsec_nanos();
    let tid = time_nanos ^ TID_COUNTER.fetch_add(1, Ordering::Relaxed);

    let socket = try_fmt!(UdpSocket::bind(("0.0.0.0", 68)), "failed to bind udp");
    try_fmt!(
        socket.connect(SocketAddr::from(([255, 255, 255, 255], 67))),
        "failed to connect udp"
    );
    try_fmt!(
        socket.set_write_timeout(Some(Duration::from_secs(5))),
        "failed to set write timeout"
    );

    let discover_bytes: Vec<u8> = {
        let mut discover = Dhcp {
            op: 1,
            htype: 1,
            hlen: 6,
            hops: 0,
            tid,
            secs: 0,
            flags: 0x8000u16.to_be(),
            ciaddr: [0, 0, 0, 0],
            yiaddr: [0, 0, 0, 0],
            siaddr: [0, 0, 0, 0],
            giaddr: [0, 0, 0, 0],
            chaddr: [
                current_mac.bytes[0],
                current_mac.bytes[1],
                current_mac.bytes[2],
                current_mac.bytes[3],
                current_mac.bytes[4],
                current_mac.bytes[5],
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
            ],
            sname: [0; 64],
            file: [0; 128],
            magic: 0x63825363u32.to_be(),
            options: [0; 308],
        };

        for (s, d) in [
            // DHCP Message Type (Discover)
            53, 1, 1, // End
            255,
        ]
        .iter()
        .zip(discover.options.iter_mut())
        {
            *d = *s;
        }

        let discover_data = unsafe {
            std::slice::from_raw_parts((&discover as *const Dhcp) as *const u8, size_of::<Dhcp>())
        };

        let _sent = try_fmt!(socket.send(discover_data), "failed to send discover");

        if verbose {
            println!("DHCP: {iface}: sent DISCOVER xid {tid:#x}");
        }
        discover_data.to_vec()
    };

    // Servers may take a few seconds (some probe the address first), and
    // a DISCOVER can be lost: resend it every 3 s for up to 10 s.
    let start = time::Instant::now();
    let total_timeout = Duration::from_secs(10);
    let resend_every = Duration::from_secs(3);
    let mut last_send = time::Instant::now();
    let offer_packet;

    loop {
        let elapsed = start.elapsed();
        if elapsed >= total_timeout {
            return Err("timeout waiting for DHCP offer".to_string());
        }
        if last_send.elapsed() >= resend_every {
            let _ = socket.send(&discover_bytes);
            last_send = time::Instant::now();
        }
        let remaining = (total_timeout - elapsed)
            .min(resend_every.saturating_sub(last_send.elapsed()))
            .max(Duration::from_millis(100));
        try_fmt!(
            socket.set_read_timeout(Some(remaining)),
            "failed to set read timeout"
        );

        let mut offer_data = [0u8; 65536];
        let n = match socket.recv(&mut offer_data) {
            Ok(n) => n,
            Err(err) => {
                if err.kind() == std::io::ErrorKind::WouldBlock
                    || err.kind() == std::io::ErrorKind::TimedOut
                {
                    // Resend or give up at the top of the loop.
                    continue;
                }
                return Err(format!("failed to receive offer: {err}"));
            }
        };

        if n < 240 {
            if verbose {
                println!("DHCP: {iface}: skipped a short {n}-byte packet");
            }
            continue;
        }

        let offer = unsafe { &*(offer_data.as_ptr() as *const Dhcp) };
        if offer.magic != 0x63825363u32.to_be() || offer.tid != tid {
            if verbose {
                println!(
                    "DHCP: {iface}: skipped a {n}-byte packet (xid {:#x}, ours {:#x}, magic ok {})",
                    { offer.tid },
                    tid,
                    offer.magic == 0x63825363u32.to_be()
                );
            }
            continue;
        }

        let options = parse_options(&offer.options, verbose);
        if options.msg_type == Some(2) {
            if verbose {
                println!(
                    "DHCP: Offer IP: {:?}, Server IP: {:?}",
                    offer.yiaddr, offer.siaddr
                );
            }
            offer_packet = Some((offer.yiaddr, options));
            break;
        }
    }

    let (offer_yiaddr, offer_options) = offer_packet.unwrap();

    {
        let mut request = Dhcp {
            op: 1,
            htype: 1,
            hlen: 6,
            hops: 0,
            tid,
            secs: 0,
            // Broadcast reply: the ACK is addressed to an IP we only take
            // after it arrives (routers unicast it otherwise).
            flags: 0x8000u16.to_be(),
            ciaddr: [0; 4],
            yiaddr: [0; 4],
            siaddr: [0; 4],
            giaddr: [0; 4],
            chaddr: [
                current_mac.bytes[0],
                current_mac.bytes[1],
                current_mac.bytes[2],
                current_mac.bytes[3],
                current_mac.bytes[4],
                current_mac.bytes[5],
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
                0x00,
            ],
            sname: [0; 64],
            file: [0; 128],
            magic: 0x63825363u32.to_be(),
            options: [0; 308],
        };

        // If the server_id was None, use "0.0.0.0"
        let server_id = offer_options.server_id.unwrap_or([0, 0, 0, 0]);

        for (s, d) in [
            // DHCP Message Type (Request)
            53,
            1,
            3,
            // Requested IP Address
            50,
            4,
            offer_yiaddr[0],
            offer_yiaddr[1],
            offer_yiaddr[2],
            offer_yiaddr[3],
            // Server Identifier - use Option 54 from the Offer
            54,
            4,
            server_id[0],
            server_id[1],
            server_id[2],
            server_id[3],
            // End
            255,
        ]
        .iter()
        .zip(request.options.iter_mut())
        {
            *d = *s;
        }

        let request_data = unsafe {
            std::slice::from_raw_parts((&request as *const Dhcp) as *const u8, size_of::<Dhcp>())
        };

        let _sent = try_fmt!(socket.send(request_data), "failed to send request");

        if verbose {
            println!("DHCP: Sent Request");
        }
    }

    let start = time::Instant::now();
    let total_timeout = Duration::from_secs(10);
    let ack_packet;

    loop {
        let elapsed = start.elapsed();
        if elapsed >= total_timeout {
            return Err("timeout waiting for DHCP ack".to_string());
        }
        let remaining = total_timeout - elapsed;
        try_fmt!(
            socket.set_read_timeout(Some(remaining)),
            "failed to set read timeout"
        );

        let mut ack_data = [0u8; 65536];
        let n = match socket.recv(&mut ack_data) {
            Ok(n) => n,
            Err(err) => {
                if err.kind() == std::io::ErrorKind::WouldBlock
                    || err.kind() == std::io::ErrorKind::TimedOut
                {
                    return Err("timeout waiting for DHCP ack".to_string());
                }
                return Err(format!("failed to receive ack: {err}"));
            }
        };

        if n < 240 {
            if verbose {
                println!("DHCP: {iface}: skipped a short {n}-byte packet");
            }
            continue;
        }

        let ack = unsafe { &*(ack_data.as_ptr() as *const Dhcp) };
        if ack.magic != 0x63825363u32.to_be() || ack.tid != tid {
            if verbose {
                println!(
                    "DHCP: {iface}: skipped a {n}-byte packet (xid {:#x}, ours {:#x}, magic ok {})",
                    { ack.tid },
                    tid,
                    ack.magic == 0x63825363u32.to_be()
                );
            }
            continue;
        }

        let options = parse_options(&ack.options, verbose);
        if options.msg_type == Some(6) {
            return Err("DHCP NAK received".to_string());
        }
        if options.msg_type == Some(5) {
            if verbose {
                println!(
                    "DHCP: Ack IP: {:?}, Server IP: {:?}",
                    ack.yiaddr, ack.siaddr
                );
            }
            ack_packet = Some((ack.yiaddr, options));
            break;
        }
    }

    let (ack_yiaddr, ack_options) = ack_packet.unwrap();

    let assigned_ip = if ack_yiaddr != [0, 0, 0, 0] {
        ack_yiaddr
    } else {
        offer_yiaddr
    };

    let subnet_option = ack_options.subnet.or(offer_options.subnet);
    let router_option = ack_options.router.or(offer_options.router);
    let dns_option = ack_options.dns.or(offer_options.dns);
    let lease_secs = ack_options
        .lease_time
        .or(offer_options.lease_time)
        .unwrap_or(3600);

    let mask_len = if let Some(subnet) = subnet_option {
        let mut subnet: u32 = (subnet[0] as u32) << 24
            | (subnet[1] as u32) << 16
            | (subnet[2] as u32) << 8
            | subnet[3] as u32;
        subnet = !subnet;
        subnet.leading_zeros()
    } else {
        println!("DHCP: No subnet mask");
        0
    };

    let new_ips = format!(
        "{}.{}.{}.{}/{}\n",
        assigned_ip[0], assigned_ip[1], assigned_ip[2], assigned_ip[3], mask_len
    );
    try_fmt!(
        set_iface_cfg_value(iface, "addr/set", &new_ips),
        "failed to set ip"
    );

    if verbose {
        let new_ip = try_fmt!(get_iface_cfg_value(iface, "addr/list"), "failed to get ip");
        println!("DHCP: New IP: {}", new_ip.trim());
    }

    if let Some(router) = router_option {
        let default_route = format!(
            "default via {}.{}.{}.{} dev {}",
            router[0], router[1], router[2], router[3], iface
        );

        try_fmt!(
            set_cfg_value("route/add", &default_route),
            "failed to set default route"
        );

        if verbose {
            let new_router = try_fmt!(get_cfg_value("route/list"), "failed to get ip router");
            println!("DHCP: New Router: {}", new_router.trim());
        }
    } else {
        println!("DHCP: No router");
    }

    if let Some(mut dns) = dns_option {
        if dns[0] == 127 {
            let quad9 = [9, 9, 9, 9];
            if verbose {
                println!(
                    "DHCP: Received sarcastic DNS suggestion {}.{}.{}.{}, using {}.{}.{}.{} instead",
                    dns[0], dns[1], dns[2], dns[3], quad9[0], quad9[1], quad9[2], quad9[3]
                );
            }
            dns = quad9;
        }

        let nameserver = format!("{}.{}.{}.{}", dns[0], dns[1], dns[2], dns[3]);

        try_fmt!(
            set_cfg_value("resolv/nameserver", &nameserver),
            "failed to set name server"
        );

        if verbose {
            let new_dns = try_fmt!(get_cfg_value("resolv/nameserver"), "failed to get dns");
            println!("DHCP: New DNS: {}", new_dns.trim());
        }
    } else {
        println!("DHCP: No DNS resolver");
    }

    Ok(Lease {
        ip: assigned_ip,
        mask_len,
        router: router_option,
        lease_secs,
    })
}

struct IfaceState {
    configured: bool,
    next_renew: time::Instant,
    backoff: Duration,
    backoff_deadline: time::Instant,
    last_link: String,
    failure_logged: bool,
}

fn run_daemon(verbose: bool) -> ! {
    let mut ifaces_map: HashMap<String, IfaceState> = HashMap::new();

    loop {
        if let Ok(ifaces_content) = get_cfg_value("ifaces") {
            let current_ifaces: Vec<String> = ifaces_content
                .lines()
                .map(|l| l.trim().to_string())
                .filter(|l| !l.is_empty())
                .collect();

            ifaces_map.retain(|name, _| current_ifaces.contains(name));

            for name in &current_ifaces {
                let state = ifaces_map.entry(name.clone()).or_insert_with(|| IfaceState {
                    configured: false,
                    next_renew: time::Instant::now(),
                    backoff: Duration::from_secs(2),
                    backoff_deadline: time::Instant::now(),
                    last_link: String::new(),
                    failure_logged: false,
                });

                let link = match get_iface_cfg_value(name, "link") {
                    Ok(s) => s.trim().to_string(),
                    Err(_) => continue,
                };

                state.last_link = link.clone();

                if link == "down" {
                    if state.configured {
                        state.configured = false;
                        println!("dhcpd: {name}: link down");
                    }
                    state.failure_logged = false;
                    state.backoff = Duration::from_secs(2);
                    state.backoff_deadline = time::Instant::now();
                    continue;
                }

                let now = time::Instant::now();
                if link == "up" && (!state.configured || now >= state.next_renew) && now >= state.backoff_deadline {
                    match dhcp(name, verbose) {
                        Ok(lease) => {
                            state.configured = true;
                            state.next_renew = time::Instant::now() + Duration::from_secs(lease.lease_secs as u64 / 2);
                            state.backoff = Duration::from_secs(2);
                            state.backoff_deadline = time::Instant::now();
                            state.failure_logged = false;

                            let router_str = lease
                                .router
                                .map(|r| format!("{}.{}.{}.{}", r[0], r[1], r[2], r[3]))
                                .unwrap_or_else(|| "none".to_string());
                            println!(
                                "dhcpd: {name}: {}.{}.{}.{}/{} via {router_str} (lease {} s)",
                                lease.ip[0], lease.ip[1], lease.ip[2], lease.ip[3], lease.mask_len, lease.lease_secs
                            );
                        }
                        Err(err) => {
                            if !state.failure_logged {
                                eprintln!("dhcpd: {name}: {err}");
                                state.failure_logged = true;
                            }
                            state.backoff_deadline = time::Instant::now() + state.backoff;
                            state.backoff = (state.backoff * 2).min(Duration::from_secs(60));
                        }
                    }
                }
            }
        }

        thread::sleep(Duration::from_secs(2));
    }
}

fn main() {
    let mut verbose = false;
    let mut daemon = false;
    let mut iface = "eth0".to_string();

    for arg in env::args().skip(1) {
        match arg.as_str() {
            "-v" => verbose = true,
            "-d" => daemon = true,
            s if !s.starts_with('-') => iface = s.to_string(),
            _ => (),
        }
    }

    if daemon {
        run_daemon(verbose);
    } else {
        if let Err(err) = dhcp(&iface, verbose) {
            eprintln!("dhcpd: {err}");
            process::exit(1);
        }
    }
}

#[cfg(test)]
mod test {
    use super::MacAddr;

    #[test]
    fn from_str_test() {
        let mac = MacAddr {
            bytes: [0x01, 0x23, 0x45, 0x67, 0x89, 0xab],
        };
        let empty_mac = MacAddr::default();

        assert_eq!(mac, MacAddr::from_str("01:23:45:67:89:ab"));
        assert_eq!(mac, MacAddr::from_str("1:23:45:67:89:ab"));
        assert_eq!(mac, MacAddr::from_str("01:23:45:67:89:AB"));
        assert_eq!(mac, MacAddr::from_str("01-23-45-67-89-ab"));
        assert_eq!(empty_mac, MacAddr::from_str(""));
        assert_eq!(empty_mac, MacAddr::from_str("01:23:45:67:89"));
        assert_eq!(empty_mac, MacAddr::from_str("01:23:45:67:89:ab:cd"));
        assert_eq!(empty_mac, MacAddr::from_str("x1:23:45:67:89:ab"));
        assert_eq!(empty_mac, MacAddr::from_str("01:23-45-67-89-ab"));
        assert_eq!(empty_mac, MacAddr::from_str("01-23-45-67-89-ag"));
        assert_eq!(empty_mac, MacAddr::from_str("01.23.45.67.89.ab"));
        assert_eq!(empty_mac, MacAddr::from_str("01234-23-45-67-89-ab"));
        assert_eq!(empty_mac, MacAddr::from_str("01--23-45-67-89-ab"));
        assert_eq!(empty_mac, MacAddr::from_str("12"));
        assert_eq!(empty_mac, MacAddr::from_str("0:0:0:0:0:0"));

        assert_eq!(mac, MacAddr::from_str(&mac.to_string()));
        assert_eq!(empty_mac, MacAddr::from_str(&empty_mac.to_string()));
    }
}
