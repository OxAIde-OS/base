#[macro_use]
extern crate log;
use std::process;

use anyhow::{anyhow, bail, Context, Result};
use event::{EventFlags, EventQueue};
use libredox::flag::{O_NONBLOCK, O_RDWR};
use libredox::Fd;
use redox_scheme::Socket;
use smoltcp::wire::EthernetAddress;

use crate::scheme::Smolnetd;

mod buffer_pool;
mod error;
mod link;
mod logger;
mod port_set;
mod router;
mod scheme;
mod stats;

/// USB network adapters are enumerated by xhcid asynchronously and can show
/// up a few seconds after netstack starts, and Wi-Fi registers its scheme
/// only once it is associated, so keep looking for a while.
const ADAPTER_WAIT: std::time::Duration = std::time::Duration::from_secs(45);
const ADAPTER_POLL: std::time::Duration = std::time::Duration::from_millis(250);
/// When only Wi-Fi is up, give a wired adapter this long to appear first.
const WIRED_GRACE: std::time::Duration = std::time::Duration::from_secs(8);

/// `/etc/net/adapter_wait`: seconds to wait for an adapter, replacing
/// ADAPTER_WAIT (e.g. a board with no network driver doesn't need 45 s).
/// Absent or invalid: the default, silently. Logged at warn level (netstack's
/// console filter) only when it differs from the default.
fn adapter_wait() -> std::time::Duration {
    let configured = std::fs::read_to_string("/etc/net/adapter_wait")
        .ok()
        .and_then(|s| s.trim().parse::<u64>().ok())
        .map(std::time::Duration::from_secs);
    match configured {
        Some(wait) if wait != ADAPTER_WAIT => {
            warn!("adapter wait is {} s (/etc/net/adapter_wait)", wait.as_secs());
            wait
        }
        _ => ADAPTER_WAIT,
    }
}

fn is_wireless(scheme: &str) -> bool {
    scheme.starts_with("network.wlan")
}

/// Prefer a wired adapter; fall back to Wi-Fi (`network.wlan*`) when no
/// wired adapter has shown up within `WIRED_GRACE`.
fn get_network_adapter() -> Result<String> {
    let adapter_wait = adapter_wait();
    let wired_grace = std::cmp::min(WIRED_GRACE, adapter_wait);
    let start = std::time::Instant::now();
    loop {
        let adapters = list_network_adapters().unwrap_or_default();
        if let Some(wired) = adapters.iter().find(|a| !is_wireless(a)) {
            if adapters.len() > 1 {
                warn!("Multiple network adapters found ({adapters:?}); using {wired}");
            }
            return Ok(wired.clone());
        }
        if let Some(wireless) = adapters.first() {
            if start.elapsed() >= wired_grace {
                info!("No wired network adapter; using {wireless}");
                return Ok(wireless.clone());
            }
        }
        if start.elapsed() >= adapter_wait {
            bail!("no network adapter found");
        }
        std::thread::sleep(ADAPTER_POLL);
    }
}

fn list_network_adapters() -> Result<Vec<String>> {
    use std::fs;
    let mut adapters = vec![];
    for entry_res in fs::read_dir("/scheme")? {
        let Ok(entry) = entry_res else {
            continue;
        };
        let Ok(scheme) = entry.file_name().into_string() else {
            continue;
        };
        if scheme.starts_with("network") {
            adapters.push(scheme);
        }
    }
    adapters.sort();
    Ok(adapters)
}

#[allow(dead_code)]
fn find_network_adapter() -> Result<String> {
    use std::fs;

    let mut adapters = vec![];

    for entry_res in fs::read_dir("/scheme")? {
        let Ok(entry) = entry_res else {
            continue;
        };

        let Ok(scheme) = entry.file_name().into_string() else {
            continue;
        };

        if !scheme.starts_with("network") {
            continue;
        }

        adapters.push(scheme);
    }

    if adapters.is_empty() {
        bail!("no network adapter found");
    } else {
        let adapter = adapters.remove(0);
        if !adapters.is_empty() {
            // FIXME allow using multiple network adapters at the same time
            warn!("Multiple network adapters found. Only {adapter} will be used");
        }
        Ok(adapter)
    }
}

fn run(daemon: daemon::Daemon) -> Result<()> {
    let adapter = get_network_adapter()?;
    trace!("opening {adapter}:");
    let network_fd = Fd::open(&format!("/scheme/{adapter}"), O_RDWR | O_NONBLOCK, 0)
        .map_err(|e| anyhow!("failed to open {adapter}: {e}"))?;

    let hardware_addr = std::fs::read(format!("/scheme/{adapter}/mac"))
        .map(|mac_address| EthernetAddress::from_bytes(&mac_address))
        .context("failed to get mac address from network adapter")?;

    trace!("opening ip scheme socket");
    let ip_fd = Socket::nonblock()
        .map_err(|e| anyhow!("failed to open create ip scheme socket: {:?}", e))?;

    trace!("opening udp scheme socket");
    let udp_fd =
        Socket::nonblock().map_err(|e| anyhow!("failed to open udp scheme socket: {:?}", e))?;

    trace!("opening tcp scheme socket");
    let tcp_fd =
        Socket::nonblock().map_err(|e| anyhow!("failed to open tcp scheme socket: {:?}", e))?;

    trace!("opening icmp scheme socket");
    let icmp_fd =
        Socket::nonblock().map_err(|e| anyhow!("failed to open icmp scheme socket: {:?}", e))?;

    trace!("opening netcfg scheme socket");
    let netcfg_fd =
        Socket::nonblock().map_err(|e| anyhow!("failed to open netcfg scheme socket {:?}", e))?;

    let time_path = format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC);
    let time_fd = Fd::open(&time_path, O_RDWR, 0).context("failed to open /scheme/time")?;

    event::user_data! {
        enum EventSource {
            Network,
            Time,
            IpScheme,
            UdpScheme,
            TcpScheme,
            IcmpScheme,
            NetcfgScheme,
        }
    }

    let event_queue = EventQueue::<EventSource>::new()
        .map_err(|e| anyhow!("failed to create event queue: {:?}", e))?;

    daemon.ready();

    event_queue
        .subscribe(network_fd.raw(), EventSource::Network, EventFlags::READ)
        .map_err(|e| anyhow!("failed to listen to network events: {:?}", e))?;

    event_queue
        .subscribe(time_fd.raw(), EventSource::Time, EventFlags::READ)
        .map_err(|e| anyhow!("failed to listen to timer events: {:?}", e))?;

    event_queue
        .subscribe(ip_fd.inner().raw(), EventSource::IpScheme, EventFlags::READ)
        .context("failed to listen to ip scheme events")?;

    event_queue
        .subscribe(
            udp_fd.inner().raw(),
            EventSource::UdpScheme,
            EventFlags::READ,
        )
        .context("failed to listen to udp scheme events")?;

    event_queue
        .subscribe(
            tcp_fd.inner().raw(),
            EventSource::TcpScheme,
            EventFlags::READ,
        )
        .context("failed to listen to tcp scheme events")?;

    event_queue
        .subscribe(
            icmp_fd.inner().raw(),
            EventSource::IcmpScheme,
            EventFlags::READ,
        )
        .context("failed to listen to icmp scheme events")?;

    event_queue
        .subscribe(
            netcfg_fd.inner().raw(),
            EventSource::NetcfgScheme,
            EventFlags::READ,
        )
        .context("failed to listen to netcfg scheme events")?;

    let mut smolnetd = Smolnetd::new(
        network_fd,
        hardware_addr,
        ip_fd,
        udp_fd,
        tcp_fd,
        icmp_fd,
        time_fd,
        netcfg_fd,
    )
    .context("smolnetd: failed to initialize smolnetd")?;

    stats::init();

    libredox::call::setrens(0, 0).context("smolnetd: failed to enter null namespace")?;

    let all = {
        use EventSource::*;
        [Network, Time, IpScheme, UdpScheme, IcmpScheme, NetcfgScheme].map(Ok)
    };

    let mut stats_logger = stats::StatsLogger::new();

    for event_res in all
        .into_iter()
        .chain(event_queue.map(|r| r.map(|e| e.user_data)))
    {
        let source = event_res.map_err(|e| anyhow!("event result is error: {:?}", e))?;
        let (counter, result) = match source {
            EventSource::Network => (&stats::WAKE_NETWORK, smolnetd.on_network_scheme_event()),
            EventSource::Time => (&stats::WAKE_TIME, smolnetd.on_time_event()),
            EventSource::IpScheme => (&stats::WAKE_IP, smolnetd.on_ip_scheme_event()),
            EventSource::UdpScheme => (&stats::WAKE_UDP, smolnetd.on_udp_scheme_event()),
            EventSource::TcpScheme => (&stats::WAKE_TCP, smolnetd.on_tcp_scheme_event()),
            EventSource::IcmpScheme => (&stats::WAKE_ICMP, smolnetd.on_icmp_scheme_event()),
            EventSource::NetcfgScheme => (&stats::WAKE_NETCFG, smolnetd.on_netcfg_scheme_event()),
        };
        stats::inc(counter);
        let _ = result.map_err(|e| error!("Received packet error: {:?}", e));
        stats_logger.maybe_log();
    }
    Ok(())
}

fn main() {
    daemon::Daemon::new(daemon_runner);
}

fn daemon_runner(daemon: daemon::Daemon) -> ! {
    logger::init_logger("smolnetd");

    if let Err(err) = run(daemon) {
        error!("smoltcpd: {}", err);
        process::exit(1);
    }
    process::exit(0);
}
