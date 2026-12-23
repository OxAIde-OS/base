use std::sync::Arc;
use std::time::Duration;

use common::io::Io;
use crossbeam_channel;
use log::{debug, info, warn};
use syscall::EAGAIN;

use crate::xhci::port::PortFlags;
use crate::xhci::{PortId, Xhci};

/// Wakeup pipe for the enumerator thread. Waiting in
/// `crossbeam_channel::recv` parks the thread, and on Redox parked threads
/// sometimes never woke (see executor.rs): on the SP3 the Type Cover's
/// connect events were queued but never handled. One byte is written per
/// request sent; the enumerator blocks reading it when the queue is empty.
fn wake_pipe() -> &'static (std::io::PipeReader, std::io::PipeWriter) {
    static PIPE: std::sync::OnceLock<(std::io::PipeReader, std::io::PipeWriter)> =
        std::sync::OnceLock::new();
    PIPE.get_or_init(|| std::io::pipe().expect("xhcid: failed to create enumerator pipe"))
}

/// Call after sending a DeviceEnumerationRequest.
pub fn notify_enumerator() {
    use std::io::Write;
    let _ = (&wake_pipe().1).write(&[1]);
}

pub struct DeviceEnumerationRequest {
    pub port_id: PortId,
}

pub struct DeviceEnumerator<const N: usize> {
    hci: Arc<Xhci<N>>,
    request_queue: crossbeam_channel::Receiver<DeviceEnumerationRequest>,
    /// Consecutive port power cycles per root port index (reset on attach).
    power_cycles: std::collections::HashMap<usize, u32>,
    /// Ports whose device failed every attach attempt (after a power
    /// cycle). Their own resets keep raising status changes; ignore those
    /// until the device really disconnects, or the retries never end (SP3
    /// Type Cover: hundreds of attempts in a loop).
    given_up: std::collections::HashSet<usize>,
}

impl<const N: usize> DeviceEnumerator<N> {
    pub fn new(hci: Arc<Xhci<N>>) -> Self {
        let request_queue = hci.device_enumerator_receiver.clone();
        DeviceEnumerator {
            hci,
            request_queue,
            power_cycles: std::collections::HashMap::new(),
            given_up: std::collections::HashSet::new(),
        }
    }

    /// After a device vanished during a port reset, poll its connection for
    /// 20 s and requeue the port if it comes back. On the SP3 the Type
    /// Cover drops off when reset and no status change event was seen for
    /// its return.
    fn watch_for_reconnect(&self, port_id: PortId, index: usize) {
        static WATCHING: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let bit = 1u64 << index.min(63);
        if WATCHING.fetch_or(bit, std::sync::atomic::Ordering::SeqCst) & bit != 0 {
            return;
        }
        let hci = Arc::clone(&self.hci);
        std::thread::spawn(move || {
            let start = std::time::Instant::now();
            while start.elapsed() < Duration::from_secs(20) {
                crate::executor::delay(Duration::from_millis(50));
                let flags = hci.ports.lock().unwrap()[index].flags();
                if flags.contains(PortFlags::CCS) {
                    info!(
                        "Port {}: device back after {:?} ({:?}), requeueing",
                        port_id,
                        start.elapsed(),
                        flags
                    );
                    let _ = hci
                        .device_enumerator_sender
                        .send(DeviceEnumerationRequest { port_id });
                    notify_enumerator();
                    break;
                }
            }
            WATCHING.fetch_and(!bit, std::sync::atomic::Ordering::SeqCst);
        });
    }

    /// USB 2.0 7.1.7.3 / Linux hub_port_debounce: poll every 25 ms until the
    /// connection has been stable (connected, no new connect change) for
    /// 100 ms, giving up after 2 s. Returns the settled port flags.
    fn debounce(&self, port_array_index: usize) -> Option<PortFlags> {
        const STEP: Duration = Duration::from_millis(25);
        const STABLE: Duration = Duration::from_millis(100);
        const TIMEOUT: Duration = Duration::from_millis(2000);
        // The reactor clears CSC as soon as the event arrives, so a second
        // connect can be invisible here. Also treat a change of the speed
        // field as a new connection: the SP3 Type Cover connects low-speed
        // and ~100 ms later reconnects full-speed (Linux sees PORTSC 0xae1
        // then 0x6e1 and restarts its debounce). Resetting before that
        // latched low-speed and the cover never answered.
        let speed_mask = (PortFlags::SPEED_0 | PortFlags::SPEED_1 | PortFlags::SPEED_2 | PortFlags::SPEED_3).bits();
        let mut last_speed: Option<u32> = None;
        let mut stable_for = Duration::ZERO;
        let mut waited = Duration::ZERO;
        loop {
            let flags = {
                let mut ports = self.hci.ports.lock().unwrap();
                let port = &mut ports[port_array_index];
                let flags = port.flags();
                if flags.contains(PortFlags::CSC) {
                    port.clear_csc();
                }
                flags
            };
            let speed = flags.bits() & speed_mask;
            let speed_changed = last_speed.is_some_and(|s| s != speed);
            if speed_changed {
                info!(
                    "Port {}: speed changed during debounce ({} -> {}), PORTSC {:#x}, waiting again",
                    port_array_index + 1,
                    last_speed.unwrap_or(0) >> 10,
                    speed >> 10,
                    flags.bits()
                );
            }
            last_speed = Some(speed);
            if flags.contains(PortFlags::CCS) && !flags.contains(PortFlags::CSC) && !speed_changed {
                stable_for += STEP;
                if stable_for >= STABLE {
                    return Some(flags);
                }
            } else {
                stable_for = Duration::ZERO;
            }
            if waited >= TIMEOUT {
                info!(
                    "Port {}: debounce gave up, last PORTSC {:#x}",
                    port_array_index + 1,
                    flags.bits()
                );
                return None;
            }
            crate::executor::delay(STEP);
            waited += STEP;
        }
    }

    pub fn run(&mut self) {
        loop {
            debug!("Start Device Enumerator Loop");
            let request = loop {
                match self.request_queue.try_recv() {
                    Ok(req) => break req,
                    Err(crossbeam_channel::TryRecvError::Empty) => {
                        use std::io::Read;
                        let mut byte = [0u8; 1];
                        let _ = (&wake_pipe().0).read(&mut byte);
                    }
                    Err(err) => {
                        panic!("Failed to received an enumeration request! error: {}", err)
                    }
                }
            };

            let port_id = request.port_id;
            let port_array_index = port_id.root_hub_port_index();

            debug!("Device Enumerator request for port {}", port_id);

            let (len, flags) = {
                let ports = self.hci.ports.lock().unwrap();

                let len = ports.len();

                if port_array_index >= len {
                    warn!(
                        "Received out of bounds Device Enumeration request for port {}",
                        port_id
                    );
                    continue;
                }

                (len, ports[port_array_index].flags())
            };

            // A new connection (CSC) is a new chance: the SP3 Type Cover
            // first connects low-speed, fails to address, then disconnects
            // and reconnects at full speed. That reconnect can be over
            // before we look, so CCS alone never shows the disconnect.
            if flags.contains(PortFlags::CSC) && self.given_up.remove(&port_array_index) {
                info!("Port {}: new connection, retrying a device we gave up on", port_id);
                self.power_cycles.remove(&port_array_index);
            }

            // USB 2.0 7.1.7.3: let a new connection settle before using it
            // (TATTDB, 100 ms). The Type Cover's magnetic connector bounces;
            // addressing it straight away failed with transaction errors.
            // Debounce every new, not yet enabled connection. Gating this on
            // CSC missed it: the reactor clears CSC when the event arrives,
            // so the enumerator usually saw CSC=0 and reset the port right
            // away (SP3 Type Cover: still low-speed at that point).
            let flags = if flags.contains(PortFlags::CCS)
                && (flags.contains(PortFlags::CSC) || !flags.contains(PortFlags::PED))
            {
                match self.debounce(port_array_index) {
                    Some(flags) => flags,
                    None => {
                        info!("Port {}: connection never became stable, ignoring", port_id);
                        continue;
                    }
                }
            } else {
                flags
            };
            if !flags.contains(PortFlags::CCS) {
                self.given_up.remove(&port_array_index);
                self.power_cycles.remove(&port_array_index);
            } else if self.given_up.contains(&port_array_index) {
                debug!("Port {}: gave up on this device; waiting for a disconnect", port_id);
                continue;
            }
            if flags.contains(PortFlags::CCS) {
                debug!(
                    "Received Device Connect Port Status Change Event with port flags {:?}",
                    flags
                );
                //If the port isn't enabled (i.e. it's a USB2 port), we need to reset it if it isn't resetting already
                //A USB3 port won't generate a Connect Status Change until it's already enabled, so this check
                //will always be skipped for USB3 ports
                // A reset may already be in progress (firmware handoff, or a
                // second status change during one). This used to panic and take
                // down all of USB (seen on the Surface Pro 3, port 10 with PR
                // set). Wait for it to finish instead.
                let mut flags = flags;
                if flags.contains(PortFlags::PR) {
                    for _ in 0..50 {
                        crate::executor::delay(Duration::from_millis(10));
                        flags = self.hci.ports.lock().unwrap()[port_array_index].flags();
                        if !flags.contains(PortFlags::PR) {
                            break;
                        }
                    }
                    debug!("Port {} reset in progress finished: {:?}", port_id, flags);
                }
                if !flags.contains(PortFlags::PED) {
                    let disabled_state = flags.contains(PortFlags::PP)
                        && flags.contains(PortFlags::CCS)
                        && !flags.contains(PortFlags::PED)
                        && !flags.contains(PortFlags::PR);

                    if !disabled_state {
                        warn!(
                            "Port {} isn't in the disabled state, skipping it. Current flags: {:?}",
                            port_id, flags
                        );
                        continue;
                    } else {
                        debug!("Port {} has entered the disabled state.", port_id);
                    }

                    //THIS LOCKS THE PORTS. DO NOT LOCK PORTS BEFORE THIS POINT
                    debug!("Received a device connect on port {}, but it's not enabled. Resetting the port.", port_id);
                    let _ = self.hci.reset_port(port_id);

                    let mut ports = self.hci.ports.lock().unwrap();
                    let port = &mut ports[port_array_index];

                    port.clear_prc();

                    crate::executor::delay(Duration::from_millis(16)); // Some controllers need extra time to make the transition.

                    let flags = port.flags();

                    let enabled_state = flags.contains(PortFlags::PP)
                        && flags.contains(PortFlags::CCS)
                        && flags.contains(PortFlags::PED)
                        && !flags.contains(PortFlags::PR);

                    if !flags.contains(PortFlags::CCS) {
                        // Gone during the reset (bouncing connector, e.g. the
                        // SP3 Type Cover). Its reconnect raises a new status
                        // change; attaching now only creates a phantom device.
                        info!("Port {}: device disconnected during reset", port_id);
                        port.clear_changes();
                        // Release the ports lock: power_cycle_port takes it.
                        drop(ports);
                        self.watch_for_reconnect(port_id, port_array_index);
                        // The SP3 Type Cover dropped off during the reset and
                        // never reconnected; power-cycling the port brings it
                        // back. Limit the attempts so this can't loop.
                        let tries = self.power_cycles.entry(port_array_index).or_insert(0);
                        if *tries < 2 {
                            *tries += 1;
                            self.hci.power_cycle_port(port_id);
                        } else {
                            info!("Port {}: already power-cycled twice, waiting for a reconnect", port_id);
                        }
                        continue;
                    }
                    if !enabled_state {
                        warn!(
                            "Port {} isn't in the enabled state! Current flags: {:?}",
                            port_id, flags
                        );
                    } else {
                        debug!(
                            "Port {} is in the enabled state. Proceeding with enumeration",
                            port_id
                        );
                    }
                }

                info!("Port {}: attaching device (flags {:?})", port_id, flags);
                // Retry with a fresh port reset if addressing fails, as Linux
                // does (hub_port_init); devices that bounce or come up slowly
                // often fail the first SET_ADDRESS with a transaction error.
                let mut attached = false;
                for attempt in 1..=3 {
                    if attempt > 1 {
                        let still_connected = self.hci.ports.lock().unwrap()[port_array_index]
                            .flags()
                            .contains(PortFlags::CCS);
                        if !still_connected {
                            info!("Port {}: device gone, not retrying", port_id);
                            break;
                        }
                        // A device that came up low-speed on a root port and
                        // never answered: the SP3 Type Cover after a hot
                        // attach (full speed at cold boot). Its speed is
                        // latched at the port reset, so give it time to finish
                        // powering up before resetting again (its own
                        // reconnect comes ~7.8 s after the last reset).
                        let low_speed_root = port_id.route_string == 0
                            && self.hci.ports.lock().unwrap()[port_array_index].speed() == 2;
                        let settle = if low_speed_root {
                            Duration::from_millis(if attempt == 2 { 500 } else { 2000 })
                        } else {
                            Duration::ZERO
                        };
                        info!(
                            "Port {}: attach attempt {} after {:?} and a port reset",
                            port_id, attempt, settle
                        );
                        crate::executor::delay(settle);
                        let _ = self.hci.reset_port(port_id);
                        {
                            let mut ports = self.hci.ports.lock().unwrap();
                            let port = &mut ports[port_array_index];
                            port.clear_prc();
                            info!(
                                "Port {}: after reset PORTSC {:#x}, speed {}",
                                port_id,
                                port.read(),
                                port.speed()
                            );
                        }
                        crate::executor::delay(Duration::from_millis(100));
                    }
                    let result = match crate::executor::block_on_timeout(
                        self.hci.attach_device(port_id),
                        Duration::from_secs(10),
                    ) {
                        Some(result) => result,
                        None => {
                            log::error!(
                                "Port {}: device attach timed out after 10 s, skipping this port",
                                port_id
                            );
                            // The dropped attach may hold a slot (and a port
                            // state); release them or slots run out.
                            let slot = self.hci.attaching_slots.lock().unwrap().remove(&port_id);
                            if let Some(slot) = slot {
                                let released = crate::executor::block_on_timeout(
                                    self.hci.release_failed_attach(port_id, slot),
                                    Duration::from_secs(5),
                                );
                                if released.is_none() {
                                    warn!("Port {}: releasing slot {} timed out", port_id, slot);
                                }
                            }
                            break;
                        }
                    };
                    match result {
                        Ok(_) => {
                            info!("Device on port {} was attached", port_id);
                            attached = true;
                            self.power_cycles.remove(&port_array_index);
                            break;
                        }
                        Err(err) if err.errno == EAGAIN => {
                            debug!("Received a device connect notification for an already connected device. Ignoring...");
                            attached = true;
                            break;
                        }
                        Err(err) => {
                            warn!("Port {}: attach attempt {} failed: {}", port_id, attempt, err);
                        }
                    }
                }
                if !attached && self.hci.ports.lock().unwrap()[port_array_index].flags().contains(PortFlags::CCS) {
                    let tries = self.power_cycles.entry(port_array_index).or_insert(0);
                    if *tries < 1 {
                        *tries += 1;
                        warn!("Port {}: every attach attempt failed, power-cycling the port", port_id);
                        self.hci.power_cycle_port(port_id);
                    } else {
                        warn!("Port {}: device still not responding; giving up until it is unplugged", port_id);
                        self.given_up.insert(port_array_index);
                    }
                }
            } else {
                info!(
                    "Device Enumerator received Detach request on port {} which is in state {}",
                    port_id,
                    self.hci.get_pls(port_id)
                );
                let result = match crate::executor::block_on_timeout(
                    self.hci.detach_device(port_id),
                    Duration::from_secs(10),
                ) {
                    Some(result) => result,
                    None => {
                        log::error!(
                            "Port {}: device detach timed out after 10 s, forcing port state cleanup",
                            port_id
                        );
                        // The port and everything behind it (a hub's children), deepest first.
                        let mut doomed: Vec<PortId> = self
                            .hci
                            .active_slots
                            .lock()
                            .unwrap()
                            .keys()
                            .filter(|p| **p != port_id && crate::xhci::device::is_descendant_of(**p, port_id))
                            .copied()
                            .collect();
                        doomed.sort_by_key(|p| std::cmp::Reverse(p.hub_depth()));
                        doomed.push(port_id);
                        for p in doomed {
                            let _ = self.hci.port_states.remove_timeout(&p, Duration::ZERO);
                            let slot = self.hci.active_slots.lock().unwrap().remove(&p);
                            if let Some(slot) = slot {
                                let _ = crate::executor::block_on_timeout(
                                    self.hci.disable_port_slot(slot),
                                    Duration::from_secs(5),
                                );
                            }
                        }
                        Ok(true)
                    }
                };
                match result {
                    Ok(was_connected) => {
                        if was_connected {
                            info!("Device on port {} was detached", port_id);
                        }
                    }
                    Err(err) => {
                        warn!(
                            "processing of device dettach request failed! Error: {}",
                            err
                        );
                    }
                }
            }
        }
    }
}
