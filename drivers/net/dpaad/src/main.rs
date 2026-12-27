//! `dpaad`: NXP QorIQ LS1046A DPAA1 / FMan Ethernet driver.
//! Started by `hwd --spawn` on DT nodes compatible with `"fsl,fman"`;
//! serves `network.dpaa` for `netstack` / `dhcpd`.

use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};
use std::{process, thread};

use driver_network::NetworkScheme;
use dt_interface::{DtDevice, Tree};
use event::{user_data, EventQueue};

mod ccsr;
mod device;
mod fman;
mod portal;
mod regs;

use device::DpaaNet;
use fman::{FmanPortIds, FM1_MAC5_DEFAULT};

const LINK_POLL: Duration = Duration::from_secs(1);
const STATS_INTERVAL: Duration = Duration::from_secs(30);
const LINK_WAIT: Duration = Duration::from_secs(6);
const FALLBACK_MAC: [u8; 6] = [0x00, 0x04, 0x9f, 0x06, 0x49, 0x08];

// FRWY-LS1046A fixed CCSR and software portal 0 physical addresses (validated from DTB)
const BMAN_CCSR_PHYS: usize = 0x0189_0000;
const QMAN_CCSR_PHYS: usize = 0x0188_0000;
const FMAN_CCSR_PHYS: usize = 0x01a0_0000;
const QPORTAL0_CE_PHYS: usize = 0x5_0000_0000;
const QPORTAL0_CI_PHYS: usize = 0x5_0400_0000;
const BPORTAL0_CE_PHYS: usize = 0x5_0800_0000;
const BPORTAL0_CI_PHYS: usize = 0x5_0c00_0000;

fn find_qportal0(tree: &Tree) -> Option<(String, Option<(usize, usize)>, Option<String>)> {
    let idx = tree
        .find_path("/soc/qman-portals-bus@500000000/qman-portal@0")
        .or_else(|| {
            (0..tree.nodes.len()).find(|&n| {
                let compat = tree.strings(n, "compatible");
                let is_qp = compat
                    .iter()
                    .any(|c| *c == "fsl,qman-portal" || c.starts_with("fsl,qman-portal-"));
                is_qp && (tree.prop_u32(n, "cell-index") == Some(0) || tree.nodes[n].name == "qman-portal@0")
            })
        })?;
    let regs = tree.regs(idx);
    let phys = if regs.len() >= 2 {
        Some((regs[0].0 as usize, regs[1].0 as usize))
    } else {
        None
    };
    let irq_path = tree.irq_paths(idx).into_iter().next();
    Some((tree.path(idx), phys, irq_path))
}

fn read_dt_mac_and_ids(
    fman_path: &str,
) -> (FmanPortIds, [u8; 6], &'static str, usize, usize, Option<String>) {
    let ids = FM1_MAC5_DEFAULT;
    let Ok(dtb) = dt_interface::read_dtb() else {
        return (
            ids,
            FALLBACK_MAC,
            "fallback",
            QPORTAL0_CE_PHYS,
            QPORTAL0_CI_PHYS,
            None,
        );
    };
    let Ok(tree) = Tree::parse(&dtb) else {
        return (
            ids,
            FALLBACK_MAC,
            "fallback",
            QPORTAL0_CE_PHYS,
            QPORTAL0_CI_PHYS,
            None,
        );
    };
    let (qce, qci, qirq) = match find_qportal0(&tree) {
        Some((qpath, phys, irq)) => {
            let (ce, ci) = phys.unwrap_or((QPORTAL0_CE_PHYS, QPORTAL0_CI_PHYS));
            log::info!("dpaad: qportal0 {qpath} regs=({ce:#x}, {ci:#x}) irq={irq:?}");
            (ce, ci, irq)
        }
        None => (QPORTAL0_CE_PHYS, QPORTAL0_CI_PHYS, None),
    };
    let mac_path = format!("{fman_path}/ethernet@e8000");
    if let Some(node) = tree.find_path(&mac_path) {
        for name in ["mac-address", "local-mac-address", "address"] {
            if let Some(v) = tree.prop(node, name) {
                if v.len() == 6 && v != [0; 6] {
                    let mut mac = [0u8; 6];
                    mac.copy_from_slice(v);
                    return (ids, mac, "devicetree", qce, qci, qirq);
                }
            }
        }
    }
    (ids, FALLBACK_MAC, "fallback", qce, qci, qirq)
}

fn log_stats(d: &DpaaNet) {
    let s = &d.stats;
    let (bmi_rx, bmi_tx) = unsafe { d.fman().port_stats() };
    let link = match d.fman().link() {
        Some(l) if l.up => format!("{} Mb/s {}", l.speed, if l.full { "full" } else { "half" }),
        _ => "down".to_string(),
    };
    log::info!(
        "dpaad stats: rx {} ({}B, bmi={bmi_rx}, err={}, drop={}); tx {} ({}B, bmi={bmi_tx}, nolink={}, nobuf={}, eqfull={}); irqs {} (recovered {}); link {link}",
        s.rx_frames,
        s.rx_bytes,
        s.rx_errors,
        s.rx_drops,
        s.tx_frames,
        s.tx_bytes,
        s.tx_nolink,
        s.tx_no_buf,
        s.tx_eq_full,
        s.irqs,
        s.irq_recovered,
    );
}

fn service_and_clear_irq(d: &mut DpaaNet) {
    d.service();
    unsafe { d.clear_irq() };
    // Re-drain in case a frame landed in DQRR just before clear_irq().
    d.service();
    unsafe { d.clear_irq() };
}

fn service_and_tick(scheme: &mut NetworkScheme<DpaaNet>) {
    scheme.adapter_mut().service();
    scheme.tick().expect("dpaad: scheme tick failed");
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging(
        "net",
        "dpaa",
        "dpaad",
        common::output_level(),
        common::file_level(),
    );

    let dt_path = DtDevice::from_env()
        .map(|d| d.path)
        .unwrap_or_else(|| "/soc/fman@1a00000".to_string());
    let (ids, mac, mac_src, qportal_ce_phys, qportal_ci_phys, qportal_irq_path) =
        read_dt_mac_and_ids(&dt_path);
    log::info!(
        "dpaad: {dt_path} -> fm1-mac5 MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ({mac_src})",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );

    let mut dpaa = match unsafe {
        DpaaNet::new(
            BMAN_CCSR_PHYS,
            BPORTAL0_CE_PHYS,
            BPORTAL0_CI_PHYS,
            QMAN_CCSR_PHYS,
            qportal_ce_phys,
            qportal_ci_phys,
            FMAN_CCSR_PHYS,
            ids,
            mac,
        )
    } {
        Ok(d) => d,
        Err(err) => {
            log::error!("dpaad: init failed: {err}");
            daemon.ready();
            process::exit(1);
        }
    };

    let mut irq = qportal_irq_path.and_then(|path| {
        match std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .open(&path)
        {
            Ok(f) => Some(f),
            Err(err) => {
                log::warn!("dpaad: open {path}: {err}; falling back to polling");
                None
            }
        }
    });

    if irq.is_some() {
        unsafe { dpaa.enable_irq() };
    }
    log::info!(
        "dpaad: {}",
        if irq.is_some() {
            "interrupt driven (QMan portal0 DQRI)"
        } else {
            "polled (2 ms)"
        }
    );

    let start = Instant::now();
    while start.elapsed() < LINK_WAIT {
        dpaa.update_link();
        if dpaa.is_up() {
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }

    let (mut tick_rx, mut tick_tx) = std::io::pipe().expect("dpaad: failed to create tick pipe");
    let period = if irq.is_some() {
        LINK_POLL
    } else {
        Duration::from_millis(2)
    };
    thread::Builder::new()
        .name("dpaad-tick".into())
        .spawn(move || loop {
            thread::sleep(period);
            if tick_tx.write_all(&[0]).is_err() {
                return;
            }
        })
        .expect("dpaad: failed to spawn tick thread");

    let mut scheme = NetworkScheme::new(move || dpaa, daemon, "network.dpaa".to_string());

    user_data! {
        enum Source {
            Irq,
            Tick,
            Scheme,
        }
    }

    let mut event_queue = EventQueue::<Source>::new().expect("dpaad: failed to create event queue");
    if let Some(irq) = &irq {
        event_queue
            .subscribe(
                irq.as_raw_fd() as usize,
                Source::Irq,
                event::EventFlags::READ,
            )
            .expect("dpaad: failed to watch QMan portal irq");
    }
    event_queue
        .subscribe(
            tick_rx.as_raw_fd() as usize,
            Source::Tick,
            event::EventFlags::READ,
        )
        .expect("dpaad: failed to watch tick pipe");
    event_queue
        .subscribe(
            scheme.event_handle().raw(),
            Source::Scheme,
            event::EventFlags::READ,
        )
        .expect("dpaad: failed to watch scheme");

    libredox::call::setrens(0, 0).expect("dpaad: failed to enter null namespace");

    service_and_tick(&mut scheme);
    let mut last_link = Instant::now();
    let mut last_stats = Instant::now();
    let mut drain = [0u8; 64];
    // The tick pipe must be NON-blocking: tick events can be stale (their byte was already drained by an earlier
    // read, and one read takes up to 64 bytes), and a blocking read then parks the main thread until the next tick
    // byte while interrupt events wait behind it (OxAIde-OS/base#59, same fault as cpswd, base#24).
    let _ = syscall::fcntl(tick_rx.as_raw_fd() as usize, syscall::F_SETFL, syscall::O_NONBLOCK);

    loop {
        let event = match event_queue.next() {
            Some(Ok(ev)) => ev,
            Some(Err(e)) if e.errno() == syscall::EINTR => continue,
            Some(Err(e)) => panic!("dpaad: event_queue error: {e}"),
            None => break,
        };
        match event.user_data {
            Source::Irq => {
                let irq = irq.as_mut().expect("irq event without irq");
                let mut count = [0u8; 8];
                let fresh = matches!(irq.read(&mut count), Ok(8));
                let d = scheme.adapter_mut();
                d.stats.irqs += 1;
                service_and_clear_irq(d);
                if fresh {
                    let _ = irq.write(&count);
                }
            }
            Source::Tick => {
                // drain until the pipe is empty (EAGAIN): a stale event finds nothing and does not block
                while matches!(tick_rx.read(&mut drain), Ok(n) if n > 0) {}
                if let Some(irq) = irq.as_mut() {
                    let mut count = [0u8; 8];
                    if matches!(irq.read(&mut count), Ok(8)) {
                        let d = scheme.adapter_mut();
                        d.stats.irq_recovered += 1;
                        service_and_clear_irq(d);
                        let _ = irq.write(&count);
                    }
                }
                if last_link.elapsed() >= LINK_POLL {
                    last_link = Instant::now();
                    scheme.adapter_mut().update_link();
                }
                if last_stats.elapsed() >= STATS_INTERVAL {
                    last_stats = Instant::now();
                    log_stats(scheme.adapter_mut());
                    scheme.adapter_mut().stall_check();
                }
            }
            Source::Scheme => {}
        }
        service_and_tick(&mut scheme);
    }
    unreachable!()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
