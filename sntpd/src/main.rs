//! sntpd: set the system wall clock once from an SNTP server as soon as the network answers.
//!
//! Started by init after the network service. It tries the servers in /etc/sntpd.conf (one host per line, `#`
//! comments; default time.cloudflare.com and pool.ntp.org) every 5 s until one answers (at most 10 minutes), sets the
//! clock through `/scheme/sys/update_time_offset` (the kernel keeps `start = wall - monotonic`), and exits. The time
//! may already have been set from the board's RTC; this corrects it.

use std::net::{ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

const NTP_TO_UNIX: u64 = 2_208_988_800;
const ATTEMPTS: u32 = 120;

fn servers() -> Vec<String> {
    let list: Vec<String> = std::fs::read_to_string("/etc/sntpd.conf")
        .map(|t| {
            t.lines()
                .map(|l| l.split('#').next().unwrap_or("").trim().to_string())
                .filter(|l| !l.is_empty())
                .collect()
        })
        .unwrap_or_default();
    if list.is_empty() {
        vec!["time.cloudflare.com".into(), "pool.ntp.org".into()]
    } else {
        list
    }
}

/// Query one server; returns the server's time (unix nanoseconds, half the round trip added).
fn query(host: &str) -> Result<u128, String> {
    let addr = (host, 123).to_socket_addrs().map_err(|e| format!("resolve {host}: {e}"))?.find(|a| a.is_ipv4()).ok_or(format!("{host}: no IPv4 address"))?;
    let sock = UdpSocket::bind("0.0.0.0:0").map_err(|e| format!("bind: {e}"))?;
    sock.set_read_timeout(Some(Duration::from_secs(3))).map_err(|e| e.to_string())?;
    let mut req = [0u8; 48];
    req[0] = 0x23; // LI 0, version 4, mode 3 (client)
    let t0 = Instant::now();
    sock.send_to(&req, addr).map_err(|e| format!("send to {addr}: {e}"))?;
    let mut buf = [0u8; 128];
    let (n, from) = sock.recv_from(&mut buf).map_err(|e| format!("recv from {addr}: {e}"))?;
    let rtt = t0.elapsed();
    if n < 48 || from.ip() != addr.ip() {
        return Err(format!("short or foreign reply ({n} bytes from {from})"));
    }
    let (li, mode, stratum) = (buf[0] >> 6, buf[0] & 7, buf[1]);
    if li == 3 || mode != 4 || stratum == 0 || stratum > 15 {
        return Err(format!("unusable reply (li {li}, mode {mode}, stratum {stratum})"));
    }
    let secs = u64::from(u32::from_be_bytes(buf[40..44].try_into().unwrap()));
    let frac = u64::from(u32::from_be_bytes(buf[44..48].try_into().unwrap()));
    if secs < NTP_TO_UNIX {
        return Err("transmit timestamp before 1970".into());
    }
    let ns = (u128::from(secs - NTP_TO_UNIX)) * 1_000_000_000 + u128::from(frac) * 1_000_000_000 / (1u128 << 32);
    Ok(ns + rtt.as_nanos() / 2)
}

fn wall_now_ns() -> u128 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0)
}

fn set_wall(ns: u128) -> Result<(), String> {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) } != 0 {
        return Err("clock_gettime(CLOCK_MONOTONIC) failed".into());
    }
    let mono = ts.tv_sec as u128 * 1_000_000_000 + ts.tv_nsec as u128;
    let start = ns.checked_sub(mono).ok_or("monotonic clock is ahead of the server time")?;
    std::fs::write("/scheme/sys/update_time_offset", start.to_ne_bytes()).map_err(|e| format!("update_time_offset: {e}"))
}

fn main() {
    let list = servers();
    for attempt in 1..=ATTEMPTS {
        for host in &list {
            match query(host) {
                Ok(ns) => {
                    let before = wall_now_ns();
                    match set_wall(ns) {
                        Ok(()) => {
                            println!("sntpd: time set from {host}: {} s (was off by {} ms)", ns / 1_000_000_000, (ns as i128 - before as i128) / 1_000_000);
                            return;
                        }
                        Err(e) => {
                            eprintln!("sntpd: {e}");
                            std::process::exit(1);
                        }
                    }
                }
                Err(e) => {
                    if attempt == 1 || attempt % 12 == 0 {
                        eprintln!("sntpd: {host}: {e} (attempt {attempt})");
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_secs(5));
    }
    eprintln!("sntpd: no server answered in {} attempts; time not changed", ATTEMPTS);
    std::process::exit(1);
}
