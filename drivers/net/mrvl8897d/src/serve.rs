//! Daemon mode: serve the Wi-Fi link as a Redox `network.wlan0` scheme.
//!
//! One thread owns MLAN. It wakes on the card's interrupt (MSI if the
//! function offers it), on scheme requests, and on a 100 ms tick for MLAN's
//! timers, and runs MLAN's interrupt handling and main process each time.

use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;

use driver_network::{NetworkAdapter, NetworkScheme};
use event::{user_data, EventQueue};
use pcid_interface::irq_helpers::pci_allocate_interrupt_vector;
use pcid_interface::PciFunctionHandle;

use crate::mlan::{self, Ctx};

pub struct WlanAdapter {
    ctx: &'static Ctx,
    mac: [u8; 6],
}

impl NetworkAdapter for WlanAdapter {
    fn link_up(&mut self) -> Option<bool> {
        Some(mlan::link_state() != 0)
    }

    fn mac_address(&mut self) -> [u8; 6] {
        self.mac
    }

    fn available_for_read(&mut self) -> usize {
        self.ctx.rx.lock().unwrap().len()
    }

    fn read_packet(&mut self, buf: &mut [u8]) -> syscall::Result<Option<usize>> {
        let Some(frame) = self.ctx.rx.lock().unwrap().pop_front() else {
            return Ok(None);
        };
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Ok(Some(n))
    }

    fn write_packet(&mut self, buf: &[u8]) -> syscall::Result<usize> {
        match mlan::tx(buf) {
            Ok(()) => Ok(buf.len()),
            // Queue full: drop (netstack retransmits), like a busy NIC.
            Err(_) => Ok(buf.len()),
        }
    }
}

fn arm_tick(time: &mut File) {
    let mut now = syscall::TimeSpec::default();
    if time.read(&mut now).is_ok() {
        let mut next = now;
        next.tv_nsec += 100_000_000;
        if next.tv_nsec >= 1_000_000_000 {
            next.tv_nsec -= 1_000_000_000;
            next.tv_sec += 1;
        }
        let _ = time.write(&next);
    }
}

pub fn run(
    daemon: daemon::Daemon,
    handle: &mut PciFunctionHandle,
    ctx: &'static Ctx,
    mac: [u8; 6],
    name: &str,
) -> ! {
    let irq = pci_allocate_interrupt_vector(handle, "mrvl8897d");
    let mut time = File::options()
        .read(true)
        .write(true)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .expect("mrvl8897d: cannot open the time scheme");

    let adapter = WlanAdapter { ctx, mac };
    let mut scheme = NetworkScheme::new(move || adapter, daemon, format!("network.{name}"));

    user_data! {
        enum Source {
            Irq,
            Tick,
            Scheme,
        }
    }
    let queue = EventQueue::<Source>::new().expect("mrvl8897d: event queue");
    queue
        .subscribe(irq.irq_handle().as_raw_fd() as usize, Source::Irq, event::EventFlags::READ)
        .expect("mrvl8897d: watch irq");
    queue
        .subscribe(time.as_raw_fd() as usize, Source::Tick, event::EventFlags::READ)
        .expect("mrvl8897d: watch time");
    queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .expect("mrvl8897d: watch scheme");
    arm_tick(&mut time);
    println!("mrvl8897d: serving network.{name}");

    mlan::poll();
    scheme.tick().expect("mrvl8897d: scheme tick");
    for ev in queue.map(|e| e.expect("mrvl8897d: event")) {
        match ev.user_data {
            Source::Irq => {
                let mut b = [0u8; 8];
                let _ = irq.irq_handle().read(&mut b);
                mlan::poll();
                let _ = irq.irq_handle().write(&b);
                // RX may have been queued: post EVENT_READ (driver-network split, #63).
                scheme.notify_readers().expect("mrvl8897d: notify readers");
            }
            Source::Tick => {
                let mut b = [0u8; core::mem::size_of::<syscall::TimeSpec>()];
                let _ = time.read(&mut b);
                mlan::poll();
                arm_tick(&mut time);
                scheme.notify_readers().expect("mrvl8897d: notify readers");
            }
            Source::Scheme => {
                mlan::poll();
                scheme.tick().expect("mrvl8897d: scheme tick");
            }
        }
    }
    unreachable!()
}

/// Client-side self-test of a running daemon: DHCP DISCOVER through the
/// network scheme, wait for an OFFER.
pub fn scheme_test(name: &str) -> Result<String, String> {
    let path = format!("/scheme/network.{name}");
    let mac = std::fs::read(format!("{path}/mac")).map_err(|e| format!("{path}/mac: {e}"))?;
    let mac: [u8; 6] = mac.get(..6).and_then(|m| m.try_into().ok()).ok_or("bad mac")?;
    let mut net = File::options()
        .read(true)
        .write(true)
        .open(&path)
        .map_err(|e| format!("{path}: {e}"))?;
    let xid = 0x51ec_7e57u32;
    let frame = crate::dhcptest::discover(mac, xid);
    net.write_all(&frame).map_err(|e| format!("write: {e}"))?;
    let start = std::time::Instant::now();
    let mut buf = vec![0u8; 2048];
    let mut seen = 0;
    while start.elapsed() < std::time::Duration::from_secs(10) {
        match net.read(&mut buf) {
            Ok(n) if n > 0 => {
                seen += 1;
                if let Some(msg) = crate::dhcptest::parse_offer(&buf[..n], xid) {
                    return Ok(format!("{msg} via the scheme ({seen} frames)"));
                }
            }
            _ => std::thread::yield_now(),
        }
    }
    Err(format!("no OFFER via the scheme ({seen} frames)"))
}
