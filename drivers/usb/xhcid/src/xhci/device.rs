use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::thread;

use common::io::Io;
use common::timeout::Timeout;
use log::{debug, error, info, warn};
use syscall::error::{Error, Result, EIO};
use syscall::EAGAIN;

use self::enumerator::{DeviceEnumerationRequest, DeviceEnumerator};
use super::context::InputContext;
use super::port::{self, PortFlags};
use super::scheme::EndpIfState;
use super::{EndpNum, EndpointState, PortId, PortState, RingOrStreams, Xhci};

mod configuration;
pub(super) mod descriptors;
pub(super) mod drivers;
pub(super) mod enumerator;
mod slot;

impl<const N: usize> Xhci<N> {
    pub fn poll(&self) {
        debug!("Polling Initial Devices!");

        let len = self.ports.lock().unwrap().len();

        for root_hub_port_num in 1..=(len as u8) {
            let port_id = PortId {
                root_hub_port_num,
                route_string: 0,
            };

            //Get the CCS and CSC flags
            let (ccs, csc, flags) = {
                let mut ports = self.ports.lock().unwrap();
                let port = &mut ports[port_id.root_hub_port_index()];
                let flags = port.flags();
                let ccs = flags.contains(PortFlags::CCS);
                let csc = flags.contains(PortFlags::CSC);

                (ccs, csc, flags)
            };

            debug!("Port {} has flags {:?}", port_id, flags);

            match (ccs, csc) {
                (false, false) => { // Nothing is connected, and there was no port status change
                     //Do nothing
                }
                _ => {
                    //Either something is connected, or nothing is connected and a port status change was asserted.
                    self.device_enumerator_sender
                        .send(DeviceEnumerationRequest { port_id })
                        .expect("Failed to generate the port enumeration request!");

                    enumerator::notify_enumerator();
                }
            }
        }
    }

    pub fn reset_port(&self, port_id: PortId) -> Result<()> {
        debug!("XHCI Port {} reset", port_id);

        //TODO handle the second unwrap
        let mut ports = self.ports.lock().unwrap();
        let port = ports.get_mut(port_id.root_hub_port_index()).unwrap();
        let instant = std::time::Instant::now();

        debug!("Port {} Link State: {}", port_id, port.state());

        {
            port.set_pr();
            debug!(
                "Flags after setting port {} reset: {:?}",
                port_id,
                port.flags()
            );
            let timeout = Timeout::from_secs(1);
            while !port.flags().contains(port::PortFlags::PRC) {
                timeout.run().map_err(|()| {
                    log::error!("timeout on port {} PRC", port_id);
                    Error::new(EIO)
                })?;
            }
        }
        Ok(())
    }

    pub async fn attach_device(&self, port_id: PortId) -> syscall::Result<()> {
        self.attach_device_with_speed(port_id, None).await
    }

    /// `speed_override`: xHCI speed ID from the hub driver for a device behind
    /// a hub (the root port's speed is the hub's, not the device's).
    pub async fn attach_device_with_speed(
        &self,
        port_id: PortId,
        speed_override: Option<u8>,
    ) -> syscall::Result<()> {
        if self.port_states.contains_key(&port_id) {
            debug!("Already contains port {}", port_id);
            return Err(syscall::Error::new(EAGAIN));
        }

        let (data, state, speed, flags) = {
            let port = &self.ports.lock().unwrap()[port_id.root_hub_port_index()];
            (port.read(), port.state(), port.speed(), port.flags())
        };
        let speed = match speed_override {
            Some(child_speed) if port_id.route_string != 0 => child_speed,
            _ => speed,
        };

        info!(
            "XHCI Port {}: {:X}, State {}, Speed {}, Flags {:?}",
            port_id, data, state, speed, flags
        );

        if flags.contains(port::PortFlags::CCS) {
            let slot_ty = match self.supported_protocol(port_id) {
                Some(protocol) => protocol.proto_slot_ty(),
                None => {
                    warn!("Failed to find supported protocol information for port");
                    0
                }
            };

            debug!("Slot type: {}", slot_ty);
            debug!("Enabling slot.");
            let slot = match self.enable_port_slot(slot_ty).await {
                Ok(ok) => ok,
                Err(err) => {
                    error!("Failed to enable slot for port {}: {}", port_id, err);
                    return Err(err);
                }
            };

            debug!("Enabled port {}, which the xHC mapped to {}", port_id, slot);

            self.attaching_slots.lock().unwrap().insert(port_id, slot);
            let result = self
                .attach_enabled_slot(port_id, slot, slot_ty, speed)
                .await;
            self.attaching_slots.lock().unwrap().remove(&port_id);
            if let Err(err) = result {
                // Give the slot back, or every failed attach leaks one.
                self.release_failed_attach(port_id, slot).await;
                return Err(err);
            }
        } else {
            warn!("Attempted to attach a device that didnt have CCS=1");
        }
        Ok(())
    }

    /// Undo a failed or abandoned attach: forget the port state and disable
    /// the slot.
    pub async fn release_failed_attach(&self, port_id: PortId, slot: u8) {
        self.active_slots.lock().unwrap().remove(&port_id);
        let _ = self
            .port_states
            .remove_timeout(&port_id, std::time::Duration::from_secs(2));
        match self.disable_port_slot(slot).await {
            Ok(()) => debug!("Port {}: released slot {}", port_id, slot),
            Err(err) => warn!("Port {}: failed to disable slot {}: {}", port_id, slot, err),
        }
    }

    async fn attach_enabled_slot(
        &self,
        port_id: PortId,
        slot: u8,
        slot_ty: u8,
        speed: u8,
    ) -> syscall::Result<()> {
        {
            //TODO: get correct speed for child devices
            let protocol_speed = self
                .lookup_psiv(port_id, speed)
                .expect("Failed to retrieve speed ID");

            let mut input = unsafe { self.alloc_dma_zeroed::<InputContext<N>>()? };

            debug!("Attempting to address the device");
            let mut ring = match self
                .address_device(&mut input, port_id, slot_ty, slot, protocol_speed, speed)
                .await
            {
                Ok(device_ring) => device_ring,
                Err(err) => {
                    error!("Failed to address device for port {}: `{}`", port_id, err);
                    return Err(err);
                }
            };

            debug!("Addressed device");

            // TODO: Should the descriptors be cached in PortState, or refetched?

            let mut port_state = PortState {
                slot,
                protocol_speed,
                input_context: Arc::new(Mutex::new(input)),
                dev_desc: None,
                cfg_idx: None,
                endpoint_states: std::iter::once((
                    EndpNum::new(0),
                    EndpointState {
                        transfer: RingOrStreams::Ring(ring),
                        driver_if_state: EndpIfState::Init,
                        flush_pending: false,
                    },
                ))
                .collect::<BTreeMap<_, _>>(),
            };
            self.port_states.insert(port_id, port_state);
            self.active_slots.lock().unwrap().insert(port_id, slot);
            debug!("Got port states!");

            // Ensure correct packet size is used
            let dev_desc_8_byte = self.fetch_dev_desc_8_byte(port_id, slot).await?;
            {
                // Never hold a port_states (CHashMap) guard across an await:
                // the IRQ reactor needs port_states to complete the command,
                // so holding it here can deadlock xhcid.
                let input_context =
                    Arc::clone(&self.port_states.get(&port_id).unwrap().input_context);
                let mut input = input_context.lock().unwrap();

                match self
                    .update_max_packet_size(&mut *input, slot, dev_desc_8_byte)
                    .await
                {
                    Ok(()) => {}
                    Err(err) => {
                        error!(
                            "Failed to update max packet size for port {}: `{}`",
                            port_id, err
                        );
                        return Err(err);
                    }
                }
            }

            debug!("Got the 8 byte dev descriptor: {:X?}", dev_desc_8_byte);

            let dev_desc = match self.get_desc(port_id, slot).await {
                Ok(ok) => {
                    debug!("Got the full device descriptor!");
                    ok
                }
                Err(err) => {
                    error!(
                        "Failed to get full device descriptor for port {}: `{}`",
                        port_id, err
                    );
                    return Err(err);
                }
            };
            self.port_states.get_mut(&port_id).unwrap().dev_desc = Some(dev_desc);

            debug!("Got the port states again!");
            {
                let (input_context, dev_desc) = {
                    let port_state = self.port_states.get(&port_id).unwrap();
                    (
                        Arc::clone(&port_state.input_context),
                        port_state.dev_desc.clone().unwrap(),
                    )
                };
                let mut input = input_context.lock().unwrap();
                debug!("Got the input context!");

                self.update_default_control_pipe(&mut *input, slot, &dev_desc)
                    .await?;
            }

            debug!("Updated the default control pipe");

            match self.spawn_drivers(port_id) {
                Ok(()) => (),
                Err(err) => {
                    error!("Failed to spawn driver for port {}: `{}`", port_id, err)
                }
            }
        }

        Ok(())
    }

    /// Detach `port_id` and everything attached behind it (a hub's children), deepest first.
    pub async fn detach_device(&self, port_id: PortId) -> Result<bool> {
        let mut children: Vec<PortId> = self
            .active_slots
            .lock()
            .unwrap()
            .keys()
            .filter(|p| **p != port_id && is_descendant_of(**p, port_id))
            .copied()
            .collect();
        children.sort_by_key(|p| std::cmp::Reverse(p.hub_depth()));
        for child in children {
            match self.detach_one(child).await {
                Ok(true) => info!("Device on port {} (behind {}) was detached", child, port_id),
                Ok(false) => (),
                Err(err) => warn!("detaching port {} behind {} failed: {}", child, port_id, err),
            }
        }
        self.detach_one(port_id).await
    }

    async fn detach_one(&self, port_id: PortId) -> Result<bool> {
        // Interfaces of this device waiting for the root filesystem's driver
        // config are gone with it. Left queued, a re-attached device (e.g.
        // after a warm reset) got its driver twice: two axged on one
        // AX88179, both broken, and the network was dead.
        self.pending_spawns.lock().unwrap().retain(|(p, _)| *p != port_id);
        self.free_dma_pool(port_id);
        // Take the port out of port_states first: the IRQ reactor completes the transfer waiters of a port that is
        // gone (sweep_dead_rings), which is what unblocks a driver stuck inside an xhcid request so that it can exit
        // when it is killed below.
        let drivers = self.drivers.remove(&port_id);
        let tracked_slot = self.active_slots.lock().unwrap().remove(&port_id);
        let slot_to_disable = match self
            .port_states
            .remove_timeout(&port_id, std::time::Duration::from_secs(2))
        {
            crate::chmap::RemoveResult::Removed(state) => Some(state.slot),
            crate::chmap::RemoveResult::Busy => {
                warn!(
                    "port {}: port_states guard still held after 2 s; detached key and disabling slot {:?}",
                    port_id, tracked_slot
                );
                tracked_slot
            }
            crate::chmap::RemoveResult::Missing => tracked_slot,
        };
        if let Some(children) = drivers {
            let mut survivors = Vec::new();
            for mut child in children {
                debug!("killing driver process {} for port {}", child.id(), port_id);
                if let Err(err) = child.kill() {
                    warn!("failed to kill the driver process {} for port {}: {}", child.id(), port_id, err);
                }
                // Give the killed driver a moment to exit and reap it.
                let waited = std::time::Instant::now();
                let mut exited = child.try_wait();
                while matches!(exited, Ok(None)) && waited.elapsed() < std::time::Duration::from_millis(1000) {
                    thread::sleep(std::time::Duration::from_millis(10));
                    exited = child.try_wait();
                }
                match exited {
                    Ok(Some(status)) => {
                        debug!("driver process {} for port {} exited with status {}", child.id(), port_id, status);
                    }
                    Ok(None) => {
                        warn!("driver process {} for port {} still running; waiting for it before the next driver", child.id(), port_id);
                        survivors.push(child);
                    }
                    Err(err) => {
                        warn!("failed to wait for the driver process {} for port {}: {}", child.id(), port_id, err);
                    }
                }
            }
            if !survivors.is_empty() {
                self.zombies.lock().unwrap().entry(port_id).or_default().extend(survivors);
            }
        }
        if let Some(slot) = slot_to_disable {
            debug!("disabling port slot {} for port {}", slot, port_id);
            let result = self.disable_port_slot(slot).await.and(Ok(true));
            debug!(
                "disabled port slot {} for port {} with result: {:?}",
                slot, port_id, result
            );
            result
        } else {
            debug!(
                "Attempted to detach from port {}, which wasn't previously attached.",
                port_id
            );
            Ok(false)
        }
    }

    /// Wait (bounded) for killed drivers of `port_id` that had not exited yet, so a new driver on the same port
    /// does not collide with the old one's scheme name ("File exists").
    pub(super) fn wait_for_zombies(&self, port_id: PortId) {
        let Some(mut list) = self.zombies.lock().unwrap().remove(&port_id) else { return };
        let start = std::time::Instant::now();
        list.retain_mut(|c| loop {
            match c.try_wait() {
                Ok(None) if start.elapsed() < std::time::Duration::from_secs(2) => {
                    thread::sleep(std::time::Duration::from_millis(20));
                }
                Ok(None) => {
                    warn!("port {}: old driver process {} is still alive after 2 s", port_id, c.id());
                    break true;
                }
                _ => break false,
            }
        });
        if !list.is_empty() {
            self.zombies.lock().unwrap().insert(port_id, list);
        }
    }
}

pub fn start_device_enumerator<const N: usize>(hci: &Arc<Xhci<N>>) {
    let hci_clone = Arc::clone(&hci);

    debug!("About to start Device Enumerator");

    *hci.device_enumerator.lock().unwrap() = Some(thread::spawn(move || {
        debug!("Started Device Enumerator");
        DeviceEnumerator::new(hci_clone).run();
    }));
}

/// True when `p` sits below `anc` (same root port, route string extends `anc`'s).
pub(crate) fn is_descendant_of(p: PortId, anc: PortId) -> bool {
    if p.root_hub_port_num != anc.root_hub_port_num {
        return false;
    }
    let depth = u32::from(anc.hub_depth());
    let mask = if depth == 0 { 0 } else { (1u32 << (4 * depth)) - 1 };
    p.route_string & mask == anc.route_string && p.hub_depth() > anc.hub_depth()
}
