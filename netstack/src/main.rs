#[macro_use]
extern crate log;
use std::process;
use std::rc::Rc;

use anyhow::{anyhow, Context, Result};
use event::{EventFlags, EventQueue};
use libredox::flag::O_RDWR;
use libredox::Fd;
use redox_scheme::Socket;

use crate::scheme::Smolnetd;

mod error;
mod lat;
mod prof;
mod link;
mod logger;
mod port_set;
mod router;
mod scheme;

event::user_data! {
    pub enum EventSource {
        Network,
        Time,
        IpScheme,
        UdpScheme,
        TcpScheme,
        IcmpScheme,
        NetcfgScheme,
    }
}

fn run(daemon: daemon::Daemon) -> Result<()> {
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

    let event_queue = Rc::new(
        EventQueue::<EventSource>::new()
            .map_err(|e| anyhow!("failed to create event queue: {:?}", e))?,
    );

    daemon.ready();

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
        Rc::clone(&event_queue),
        ip_fd,
        udp_fd,
        tcp_fd,
        icmp_fd,
        time_fd,
        netcfg_fd,
    )
    .context("smolnetd: failed to initialize smolnetd")?;

    // No null namespace: network adapters come and go (USB Ethernet, Wi-Fi
    // registering once associated), and each new one is opened by path.
    smolnetd.scan_adapters();

    let all = {
        use EventSource::*;
        [Network, Time, IpScheme, UdpScheme, IcmpScheme, NetcfgScheme].map(|s| Ok((s, None)))
    };

    // A signal (e.g. SIGCONT after SIGSTOP) interrupts the blocking event read with EINTR. That is not fatal: retry.
    // Returning here would exit netstack and leave every client polling a dead scheme (ENODEV, busy loops).
    let queue = Rc::clone(&event_queue);
    let live = std::iter::from_fn(move || loop {
        match queue.next_event() {
            Err(e) if e.errno() == syscall::EINTR => continue,
            r => return Some(r),
        }
    });
    for event_res in all
        .into_iter()
        .chain(live.map(|r| r.map(|e| (e.user_data, Some(e.fd)))))
    {
        let (ev, fd) = event_res.map_err(|e| anyhow!("event result is error: {:?}", e))?;
        lat::mark("n_ev");
        let _pe = prof::span(prof::S::Event);
        let _pk = prof::span(match ev {
            EventSource::Network => prof::S::EvNet,
            EventSource::Time => prof::S::EvTime,
            EventSource::TcpScheme => prof::S::EvTcp,
            _ => prof::S::EvOther,
        });
        let _ = match ev {
            EventSource::Network => smolnetd.on_network_scheme_event(fd),
            EventSource::Time => smolnetd.on_time_event(),
            EventSource::IpScheme => smolnetd.on_ip_scheme_event(),
            EventSource::UdpScheme => smolnetd.on_udp_scheme_event(),
            EventSource::TcpScheme => smolnetd.on_tcp_scheme_event(),
            EventSource::IcmpScheme => smolnetd.on_icmp_scheme_event(),
            EventSource::NetcfgScheme => smolnetd.on_netcfg_scheme_event(),
        }
        .map_err(|e| error!("Received packet error: {:?}", e));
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
