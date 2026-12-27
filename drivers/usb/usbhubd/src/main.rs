use std::{env, thread, time};

use xhcid_interface::{
    plain, usb, ConfigureEndpointsReq, DevDesc, DeviceReqData, PortId, PortReqRecipient, PortReqTy,
    XhciClientHandle,
};

fn main() {
    common::init();
    let mut args = env::args().skip(1);

    const USAGE: &str = "usbhubd <scheme> <port> <interface>";

    let scheme = args.next().expect(USAGE);
    let port_id = args
        .next()
        .expect(USAGE)
        .parse::<PortId>()
        .expect("Expected port ID");
    let interface_num = args
        .next()
        .expect(USAGE)
        .parse::<u8>()
        .expect("Expected integer as input of interface");

    log::info!(
        "USB HUB driver spawned with scheme `{}`, port {}, interface {}",
        scheme,
        port_id,
        interface_num
    );

    let name = format!("{}_{}_{}_hub", scheme, port_id, interface_num);
    common::setup_logging(
        "usb",
        "device",
        &name,
        common::output_level(),
        common::file_level(),
    );

    let handle =
        XhciClientHandle::new(scheme.clone(), port_id).expect("Failed to open XhciClientHandle");
    let desc: DevDesc = handle
        .get_standard_descs()
        .expect("Failed to get standard descriptors");

    let (conf_desc, _if_desc) = desc
        .config_descs
        .iter()
        .find_map(|conf_desc| {
            let if_desc = conf_desc.interface_descs.iter().find_map(|if_desc| {
                if if_desc.number == interface_num {
                    Some(if_desc.clone())
                } else {
                    None
                }
            })?;
            Some((conf_desc.clone(), if_desc))
        })
        .expect("Failed to find suitable configuration");

    // Read hub descriptor
    let (ports, usb_3) = if desc.major_version() >= 3 {
        // USB 3.0 hubs
        let mut hub_desc = usb::HubDescriptorV3::default();
        handle
            .device_request(
                PortReqTy::Class,
                PortReqRecipient::Device,
                usb::SetupReq::GetDescriptor as u8,
                u16::from(usb::HubDescriptorV3::DESCRIPTOR_KIND) << 8,
                0,
                DeviceReqData::In(unsafe { plain::as_mut_bytes(&mut hub_desc) }),
            )
            .expect("Failed to read hub descriptor");
        (hub_desc.ports, true)
    } else {
        // USB 2.0 and earlier hubs
        let mut hub_desc = usb::HubDescriptorV2::default();
        handle
            .device_request(
                PortReqTy::Class,
                PortReqRecipient::Device,
                usb::SetupReq::GetDescriptor as u8,
                u16::from(usb::HubDescriptorV2::DESCRIPTOR_KIND) << 8,
                0,
                DeviceReqData::In(unsafe { plain::as_mut_bytes(&mut hub_desc) }),
            )
            .expect("Failed to read hub descriptor");
        (hub_desc.ports, false)
    };

    // Configure as hub device
    handle
        .configure_endpoints(&ConfigureEndpointsReq {
            config_desc: conf_desc.configuration_value,
            interface_desc: None, //TODO: stalls on USB 3 hub: Some(interface_num),
            alternate_setting: None, //TODO: stalls on USB 3 hub: Some(if_desc.alternate_setting),
            hub_ports: Some(ports),
        })
        .expect("Failed to configure endpoints after reading hub descriptor");

    if usb_3 {
        handle
            .device_request(
                PortReqTy::Class,
                PortReqRecipient::Device,
                0x0c, // SET_HUB_DEPTH
                port_id.hub_depth().into(),
                0,
                DeviceReqData::NoData,
            )
            .expect("Failed to set hub depth");
    }

    // Initialize states
    struct PortState {
        port_id: PortId,
        port_sts: usb::HubPortStatus,
        handle: XhciClientHandle,
        attached: bool,
        /// Failed attach attempts since the device was connected.
        attach_failures: u32,
    }

    /// Attempts per connected device before giving up on it.
    const MAX_ATTACH_ATTEMPTS: u32 = 5;

    impl PortState {
        /// True once the port no longer needs the default address: attached,
        /// or given up after MAX_ATTACH_ATTEMPTS.
        pub fn settled(&self) -> bool {
            self.attached || self.attach_failures >= MAX_ATTACH_ATTEMPTS
        }

        pub fn ensure_attached(&mut self, attached: bool) {
            if attached == self.attached {
                return;
            }

            if attached {
                // Tell xhcid the device's speed: it can't read a hub port's
                // speed itself, and the root port's speed is wrong whenever
                // they differ (e.g. a low-speed mouse behind a high-speed hub).
                // xHCI default PSIVs: 1 full, 2 low, 3 high, 4 super speed.
                let speed = match self.port_sts {
                    usb::HubPortStatus::V3(_) => 4,
                    usb::HubPortStatus::V2(sts) => {
                        if sts.contains(usb::HubPortStatusV2::LOW_SPEED) {
                            2
                        } else if sts.contains(usb::HubPortStatusV2::HIGH_SPEED) {
                            3
                        } else {
                            1
                        }
                    }
                };
                if self.attach_failures >= MAX_ATTACH_ATTEMPTS {
                    return;
                }
                // USB 2.0 7.1.7.5: TRSTRCY (10 ms) of reset recovery before
                // the device must accept SET_ADDRESS.
                std::thread::sleep(std::time::Duration::from_millis(20));
                log::info!("attaching {} with speed id {}", self.port_id, speed);
                if let Err(err) = self.handle.attach_with_speed(speed) {
                    self.attach_failures += 1;
                    log::warn!(
                        "attach {} failed ({}/{}): {:?}",
                        self.port_id,
                        self.attach_failures,
                        MAX_ATTACH_ATTEMPTS,
                        err
                    );
                    std::thread::sleep(std::time::Duration::from_millis(100));
                    return;
                }
            } else {
                self.attach_failures = 0;
                if self.attached {
                    if let Err(err) = self.handle.detach() {
                        log::warn!("detach {} failed: {:?}", self.port_id, err);
                    }
                }
            }

            self.attached = attached;
        }
    }

    let mut states = Vec::new();
    for port in 1..=ports {
        let child_port_id = port_id.child(port).expect("Cannot get child port ID");
        states.push(PortState {
            port_id: child_port_id,
            port_sts: if usb_3 {
                usb::HubPortStatus::V3(usb::HubPortStatusV3::default())
            } else {
                usb::HubPortStatus::V2(usb::HubPortStatusV2::default())
            },
            handle: XhciClientHandle::new(scheme.clone(), child_port_id)
                .expect("Failed to open XhciClientHandle"),
            attached: false,
            attach_failures: 0,
        });
    }

    // USB 2.0 9.1.2 / 11.5.1: only one device may be at the default address
    // (0) at a time, so reset-then-address is serialised across ports. With
    // two ports reset together both devices answered SET_ADDRESS and every
    // Address Device failed with a transaction error (Ultra96-V2 USB2744).
    let mut default_address_owner: Option<usize> = None;

    // A failed hub request (e.g. xhcid's ep0 deadline) must not kill the
    // monitor: warn, skip the port this round and try again. If nothing has
    // succeeded for HUB_DEAD_AFTER, or the device is gone, exit (xhcid
    // respawns usbhubd when the hub is attached again).
    const HUB_DEAD_AFTER: time::Duration = time::Duration::from_secs(10);
    let mut last_ok = time::Instant::now();
    // True when the error means the hub is gone.
    let request_failed = |port: u8, what: &str, err: &xhcid_interface::XhciClientHandleError| -> bool {
        log::warn!("{}: port {port}: {what} failed: {err}; skipping the port this round", port_id);
        let gone = matches!(err, xhcid_interface::XhciClientHandleError::IoError(e) if e.raw_os_error() == Some(19));
        if gone {
            log::error!("{}: hub is gone, exiting", port_id);
        }
        gone
    };

    //TODO: use change flags?
    loop {
        let mut round_ok = false;
        for port in 1..=ports {
            let port_idx: usize = port.checked_sub(1).unwrap().into();
            let owner_busy = default_address_owner.is_some_and(|o| o != port_idx);
            let state = states.get_mut(port_idx).unwrap();

            let port_sts = if usb_3 {
                let mut port_sts = usb::HubPortStatusV3::default();
                let res = handle
                    .device_request(
                        PortReqTy::Class,
                        PortReqRecipient::Other,
                        usb::SetupReq::GetStatus as u8,
                        0,
                        u16::from(port),
                        DeviceReqData::In(unsafe { plain::as_mut_bytes(&mut port_sts) }),
                    );
                if let Err(err) = res {
                    if request_failed(port, "GET_STATUS", &err) {
                        return;
                    }
                    continue;
                }
                round_ok = true;
                usb::HubPortStatus::V3(port_sts)
            } else {
                let mut port_sts = usb::HubPortStatusV2::default();
                let res = handle
                    .device_request(
                        PortReqTy::Class,
                        PortReqRecipient::Other,
                        usb::SetupReq::GetStatus as u8,
                        0,
                        u16::from(port),
                        DeviceReqData::In(unsafe { plain::as_mut_bytes(&mut port_sts) }),
                    );
                if let Err(err) = res {
                    if request_failed(port, "GET_STATUS", &err) {
                        return;
                    }
                    continue;
                }
                round_ok = true;
                usb::HubPortStatus::V2(port_sts)
            };
            if state.port_sts != port_sts {
                state.port_sts = port_sts;
                log::info!("port {} status {:X?}", port, port_sts);
            }

            // A connection change since the last poll: acknowledge it (it was never cleared, so it stayed set),
            // and if the device we attached is now connected again, it was unplugged and replugged between two
            // polls (or the link dropped): detach the old one first so its driver and schemes are torn down.
            let connection_changed = match port_sts {
                usb::HubPortStatus::V3(s) => s.contains(usb::HubPortStatusV3::CONNECTION_CHANGED),
                usb::HubPortStatus::V2(s) => s.contains(usb::HubPortStatusV2::CONNECTION_CHANGED),
            };
            if connection_changed {
                let _ = handle.device_request(
                    PortReqTy::Class,
                    PortReqRecipient::Other,
                    usb::SetupReq::ClearFeature as u8,
                    usb::HubPortFeature::CPortConnection as u16,
                    u16::from(port),
                    DeviceReqData::NoData,
                );
                if state.attached && port_sts.is_connected() {
                    log::info!("port {port}: connection changed while attached, detaching the old device");
                    state.ensure_attached(false);
                }
            }

            // Ensure port is powered on
            if !port_sts.is_powered() {
                log::info!("power on port {port}");
                if let Err(err) = handle.device_request(
                    PortReqTy::Class,
                    PortReqRecipient::Other,
                    usb::SetupReq::SetFeature as u8,
                    usb::HubPortFeature::PortPower as u16,
                    u16::from(port),
                    DeviceReqData::NoData,
                ) {
                    if request_failed(port, "SET_FEATURE(PORT_POWER)", &err) {
                        return;
                    }
                    continue;
                }
                state.ensure_attached(false);
                continue;
            }

            // Ignore disconnected port
            if !port_sts.is_connected() {
                state.ensure_attached(false);
                state.attach_failures = 0;
                if default_address_owner == Some(port_idx) {
                    default_address_owner = None;
                }
                continue;
            }

            // Ignore port in reset
            if port_sts.is_resetting() {
                state.ensure_attached(false);
                continue;
            }

            // Ensure port is enabled
            if !port_sts.is_enabled() {
                if owner_busy || state.settled() {
                    // Another device is at the default address, or this one
                    // was given up on: wait.
                    continue;
                }
                default_address_owner = Some(port_idx);
                log::info!("reset port {port}");
                if let Err(err) = handle.device_request(
                    PortReqTy::Class,
                    PortReqRecipient::Other,
                    usb::SetupReq::SetFeature as u8,
                    usb::HubPortFeature::PortReset as u16,
                    u16::from(port),
                    DeviceReqData::NoData,
                ) {
                    // The reset never started: don't hold the default address.
                    default_address_owner = None;
                    if request_failed(port, "SET_FEATURE(PORT_RESET)", &err) {
                        return;
                    }
                    continue;
                }
                state.ensure_attached(false);
                continue;
            }

            if !state.attached && owner_busy {
                // Enabled at the default address while another port owns it:
                // disable this one, it gets reset again in its turn.
                log::info!("port {port}: disable until port {} is addressed", default_address_owner.unwrap() + 1);
                let _ = handle.device_request(
                    PortReqTy::Class,
                    PortReqRecipient::Other,
                    usb::SetupReq::ClearFeature as u8,
                    usb::HubPortFeature::PortEnable as u16,
                    port as u16,
                    DeviceReqData::NoData,
                );
                continue;
            }
            state.ensure_attached(true);
            if state.settled() && default_address_owner == Some(port_idx) {
                default_address_owner = None;
            }
        }

        if round_ok {
            last_ok = time::Instant::now();
        } else if last_ok.elapsed() >= HUB_DEAD_AFTER {
            log::error!("{}: no hub request succeeded for {:?}, exiting", port_id, HUB_DEAD_AFTER);
            std::process::exit(1);
        }

        //TODO: use interrupts or poll faster?
        thread::sleep(time::Duration::new(1, 0));
    }

    //TODO: read interrupt port for changes
}
