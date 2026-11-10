//! Data-path self-test: broadcast a DHCPDISCOVER over the Wi-Fi link and
//! wait for an OFFER. Exercises encrypted TX and RX end to end without
//! netstack.

use std::time::{Duration, Instant};

fn csum(data: &[u8]) -> u16 {
    let mut sum: u32 = 0;
    for chunk in data.chunks(2) {
        let word = (u32::from(chunk[0]) << 8) | u32::from(*chunk.get(1).unwrap_or(&0));
        sum += word;
    }
    while sum > 0xffff {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

pub fn discover(mac: [u8; 6], xid: u32) -> Vec<u8> {
    let mut bootp = vec![0u8; 240];
    bootp[0] = 1; // BOOTREQUEST
    bootp[1] = 1; // Ethernet
    bootp[2] = 6;
    bootp[4..8].copy_from_slice(&xid.to_be_bytes());
    bootp[10] = 0x80; // broadcast reply
    bootp[28..34].copy_from_slice(&mac);
    bootp[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]);
    bootp.extend_from_slice(&[53, 1, 1, 55, 3, 1, 3, 6, 255]);
    bootp.resize(300, 0);

    let udp_len = 8 + bootp.len();
    let mut udp = Vec::with_capacity(udp_len);
    udp.extend_from_slice(&68u16.to_be_bytes());
    udp.extend_from_slice(&67u16.to_be_bytes());
    udp.extend_from_slice(&(udp_len as u16).to_be_bytes());
    udp.extend_from_slice(&[0, 0]); // checksum optional for IPv4
    udp.extend_from_slice(&bootp);

    let mut ip = vec![
        0x45, 0, 0, 0, 0, 0, 0, 0, 64, 17, 0, 0, 0, 0, 0, 0, 255, 255, 255, 255,
    ];
    let total = (20 + udp.len()) as u16;
    ip[2..4].copy_from_slice(&total.to_be_bytes());
    let c = csum(&ip);
    ip[10..12].copy_from_slice(&c.to_be_bytes());

    let mut frame = vec![0xff; 6];
    frame.extend_from_slice(&mac);
    frame.extend_from_slice(&[0x08, 0x00]);
    frame.extend_from_slice(&ip);
    frame.extend_from_slice(&udp);
    frame
}

/// Returns a description of the OFFER, if one arrives.
pub fn run(ctx: &crate::mlan::Ctx, mac: [u8; 6]) -> Result<String, String> {
    let xid = (Instant::now().elapsed().as_nanos() as u32) ^ 0x5a17_c0de;
    let frame = discover(mac, xid);
    let mut frames_seen = 0usize;
    for attempt in 0..3 {
        crate::mlan::tx(&frame).map_err(|e| format!("TX failed ({e})"))?;
        println!("mrvl8897d: DHCPDISCOVER sent (attempt {})", attempt + 1);
        crate::mlan::txdiag();
        let until = Instant::now() + Duration::from_secs(4);
        let mut diag_at = Instant::now() + Duration::from_millis(500);
        while Instant::now() < until {
            crate::mlan::poll();
            while let Some(f) = ctx.rx.lock().unwrap().pop_front() {
                frames_seen += 1;
                if f.len() >= 14 {
                    let et = u16::from_be_bytes([f[12], f[13]]);
                    let (proto, sport, dport) = if et == 0x0800 && f.len() >= 14 + 24 {
                        let ihl = usize::from(f[14] & 0x0f) * 4;
                        let p = f[14 + 9];
                        if f.len() >= 14 + ihl + 4 {
                            let u = &f[14 + ihl..];
                            (p, u16::from_be_bytes([u[0], u[1]]), u16::from_be_bytes([u[2], u[3]]))
                        } else {
                            (p, 0, 0)
                        }
                    } else {
                        (0, 0, 0)
                    };
                    println!(
                        "mrvl8897d: rx {} bytes ethertype {:#06x} bcast {} proto {} ports {}->{}",
                        f.len(),
                        et,
                        f[0] == 0xff,
                        proto,
                        sport,
                        dport
                    );
                }
                if f.len() < 14 + 20 + 8 + 240 || f[12] != 0x08 || f[13] != 0x00 {
                    continue;
                }
                let ip = &f[14..];
                let ihl = usize::from(ip[0] & 0x0f) * 4;
                if ip[9] != 17 || ip.len() < ihl + 8 + 240 {
                    continue;
                }
                let udp = &ip[ihl..];
                if u16::from_be_bytes([udp[2], udp[3]]) != 68 {
                    continue;
                }
                let b = &udp[8..];
                if b[0] != 2 || u32::from_be_bytes([b[4], b[5], b[6], b[7]]) != xid {
                    continue;
                }
                let yiaddr = format!("{}.{}.{}.{}", b[16], b[17], b[18], b[19]);
                let server = format!("{}.{}.{}.{}", ip[12], ip[13], ip[14], ip[15]);
                return Ok(format!(
                    "DHCP OFFER of {yiaddr} from {server} ({frames_seen} frames received)"
                ));
            }
            if Instant::now() >= diag_at {
                crate::mlan::txdiag();
                diag_at = until + Duration::from_secs(10);
            }
            std::thread::yield_now();
        }
    }
    Err(format!("no DHCP OFFER ({frames_seen} frames received)"))
}

/// If `f` is a DHCP OFFER for `xid`, describe it.
pub fn parse_offer(f: &[u8], xid: u32) -> Option<String> {
    if f.len() < 14 + 20 + 8 + 240 || f[12] != 0x08 || f[13] != 0x00 {
        return None;
    }
    let ip = &f[14..];
    let ihl = usize::from(ip[0] & 0x0f) * 4;
    if ip[9] != 17 || ip.len() < ihl + 8 + 240 {
        return None;
    }
    let udp = &ip[ihl..];
    if u16::from_be_bytes([udp[2], udp[3]]) != 68 {
        return None;
    }
    let b = &udp[8..];
    if b[0] != 2 || u32::from_be_bytes([b[4], b[5], b[6], b[7]]) != xid {
        return None;
    }
    Some(format!(
        "DHCP OFFER of {}.{}.{}.{} from {}.{}.{}.{}",
        b[16], b[17], b[18], b[19], ip[12], ip[13], ip[14], ip[15]
    ))
}
