use std::path::Path;
use std::slice;
use std::sync::atomic::{AtomicBool, AtomicUsize};
use std::sync::{Arc, Mutex};

use crate::chmap::CHashMap;
use common::io::{Io, Mmio};
use common::timeout::Timeout;
use log::{debug, info, warn};
use pcid_interface::PciFunctionHandle;
use syscall::error::{Error, Result, EIO};
use syscall::PAGE_SIZE;

use self::capability::CapabilityRegs;
use self::context::{DeviceContextList, ScratchpadBufferArray};
use self::doorbell::Doorbell;
use self::extended::{CapabilityId, ExtendedCapabilitiesIter};
use self::operational::{
    OperationalRegs, USB_CMD_HCRST, USB_CMD_INTE, USB_CMD_RS, USB_STS_CNR, USB_STS_HCH,
};
use self::port::Port;
use self::runtime::RuntimeRegs;
use super::device::drivers::{load_drivers_config, ROOTFS_XHCID_CONFIG};
use super::event::EventRing;
use super::ring::Ring;
use super::trb::Trb;
use super::{InterruptMethod, PortId, Xhci};

pub(super) mod capability;
pub(super) mod context;
pub(super) mod doorbell;
pub(super) mod extended;
pub(super) mod operational;
pub(super) mod port;
pub(super) mod runtime;

impl<const N: usize> Xhci<N> {
    /// Take the controller from the firmware (xHCI 1.2 section 4.22.1, USB
    /// Legacy Support capability), as FreeBSD's xhci_pci_take_controller and
    /// Linux's quirk_usb_handoff_xhci do. Must run before the controller is
    /// halted, reset or its ports rerouted.
    ///
    /// Firmware that supports USB keyboards before the OS (the Surface Pro 3
    /// Type Cover works in UEFI) owns the xHC and handles its events in SMM.
    /// Resetting the xHC without this handoff left the firmware's SMI handler
    /// running, and the machine froze right after xhcid started.
    pub fn bios_handoff(address: usize) {
        let cap = unsafe { &*(address as *const CapabilityRegs) };
        let xecp = cap.ext_caps_ptr_in_dwords() as usize;
        if xecp == 0 {
            info!("BIOS handoff: no extended capabilities");
            return;
        }
        let iter = unsafe { ExtendedCapabilitiesIter::new((address as *const u8).add(xecp << 2)) };
        for (ptr, id) in iter {
            if id != CapabilityId::UsbLegacySupport as u8 {
                continue;
            }
            let legsup = unsafe { &mut *ptr.cast::<Mmio<u32>>().as_ptr() };
            let ctlsts = unsafe { &mut *ptr.cast::<Mmio<u32>>().as_ptr().add(1) };
            const BIOS_OWNED: u32 = 1 << 16;
            const OS_OWNED: u32 = 1 << 24;
            let before = legsup.read();
            let ctl_before = ctlsts.read();
            info!(
                "BIOS handoff: USBLEGSUP {:08X} USBLEGCTLSTS {:08X}",
                before, ctl_before
            );
            if before & BIOS_OWNED != 0 {
                legsup.write(before | OS_OWNED);
                let start = std::time::Instant::now();
                while legsup.read() & BIOS_OWNED != 0
                    && start.elapsed() < std::time::Duration::from_secs(5)
                {
                    std::thread::sleep(std::time::Duration::from_millis(1));
                }
                if legsup.read() & BIOS_OWNED != 0 {
                    // Linux does the same: take it anyway.
                    warn!("BIOS handoff: firmware did not release the xHC in 5 s, forcing");
                    legsup.write((legsup.read() & !BIOS_OWNED) | OS_OWNED);
                } else {
                    info!(
                        "BIOS handoff: firmware released the xHC after {:?}",
                        start.elapsed()
                    );
                }
            } else {
                legsup.write(before | OS_OWNED);
            }
            // Disable all SMI sources (enables in bits 0, 4, 13, 14, 15) and
            // clear the RW1C SMI status bits 29-31.
            let ctl = ctlsts.read();
            ctlsts.write((ctl & !0x0000_E011) | 0xE000_0000);
            info!(
                "BIOS handoff: done, USBLEGSUP {:08X} USBLEGCTLSTS {:08X}",
                legsup.read(),
                ctlsts.read()
            );
            return;
        }
        info!("BIOS handoff: no USB Legacy Support capability");
    }

    pub fn new(
        scheme_name: String,
        address: usize,
        interrupt_method: InterruptMethod,
        pcid_handle: Option<PciFunctionHandle>,
    ) -> Result<Self> {
        //Locate the capability registers from the mapped PCI Bar
        let cap = unsafe { &mut *(address as *mut CapabilityRegs) };
        debug!("CAP REGS BASE {:X}", address);

        //let page_size = ...

        //The operational registers appear immediately after the capability registers.
        let op_base = address + cap.len() as usize;
        let op = unsafe { &mut *(op_base as *mut OperationalRegs) };
        debug!("OP REGS BASE {:X}", op_base);

        //Reset the XHCI device
        let (max_slots, max_ports) = {
            {
                debug!("Waiting for xHC becoming ready.");
                let timeout = Timeout::from_secs(1);
                while op.usb_sts.readf(USB_STS_CNR) {
                    timeout.run().map_err(|()| {
                        log::error!("timeout on USB_STS_CNR");
                        Error::new(EIO)
                    })?;
                }
            }

            debug!("Stopping the xHC");
            // Set run/stop to 0
            op.usb_cmd.writef(USB_CMD_RS, false);

            {
                debug!("Waiting for the xHC to stop.");
                let timeout = Timeout::from_secs(1);
                while !op.usb_sts.readf(USB_STS_HCH) {
                    timeout.run().map_err(|()| {
                        log::error!("timeout on USB_STS_HCH");
                        Error::new(EIO)
                    })?;
                }
            }

            {
                debug!("Resetting the xHC.");
                op.usb_cmd.writef(USB_CMD_HCRST, true);
                let timeout = Timeout::from_secs(1);
                while op.usb_cmd.readf(USB_CMD_HCRST) {
                    timeout.run().map_err(|()| {
                        log::error!("timeout on USB_CMD_HCRST");
                        Error::new(EIO)
                    })?;
                }
                if cadence_quirks() {
                    // Only USBSTS may be touched until Controller Not Ready clears
                    // (on the Cadence controller other registers can hang the bus).
                    let timeout = Timeout::from_secs(1);
                    while op.usb_sts.readf(USB_STS_CNR) {
                        timeout.run().map_err(|()| {
                            log::error!("timeout on USB_STS_CNR after HCRST");
                            Error::new(EIO)
                        })?;
                    }
                    log::info!("xhcid: xHC reset done, USBSTS {:#x}", op.usb_sts.read());
                }
            }

            debug!("Reading max slots.");

            let max_slots = cap.max_slots();
            let max_ports = cap.max_ports();

            debug!("xHC max slots: {}, max ports: {}", max_slots, max_ports);
            (max_slots, max_ports)
        };

        //Get the address of the port register table
        let port_base = op_base + 0x400;
        let ports =
            unsafe { slice::from_raw_parts_mut(port_base as *mut Port, max_ports as usize) };
        debug!("PORT BASE {:X}", port_base);

        //Get the address of the dorbell register table
        let db_base = address + cap.db_offset.read() as usize;
        let dbs = unsafe { slice::from_raw_parts_mut(db_base as *mut Doorbell, 256) };
        debug!("DOORBELL REGS BASE {:X}", db_base);

        let run_base = address + cap.rts_offset.read() as usize;
        let run = unsafe { &mut *(run_base as *mut RuntimeRegs) };
        debug!("RUNTIME REGS BASE {:X}", run_base);

        // Create the command ring with 4096 / 16 (TRB size) entries, so that it uses all of the
        // DMA allocation (which is at least a 4k page).
        let entries_per_page = PAGE_SIZE / size_of::<Trb>();
        let cmd = Ring::new::<N>(cap.ac64(), entries_per_page, true)?;

        let (irq_reactor_sender, irq_reactor_receiver) = crossbeam_channel::unbounded();

        let (device_enumerator_sender, device_enumerator_receiver) = crossbeam_channel::unbounded();

        let drivers_config = load_drivers_config();
        let rootfs_config_loaded = Path::new(ROOTFS_XHCID_CONFIG).exists();

        let mut xhci = Self {
            base: address as *const u8,

            cap,
            //page_size,
            op: Mutex::new(op),
            ports: Mutex::new(ports),
            dbs: Arc::new(Mutex::new(dbs)),
            run: Mutex::new(run),

            dev_ctx: DeviceContextList::new(cap.ac64(), max_slots)?,
            scratchpad_buf_arr: None, // initialized in init()

            cmd: Mutex::new(cmd),
            primary_event_ring: Mutex::new(EventRing::new::<N>(cap.ac64())?),
            drivers_config: Mutex::new(drivers_config),
            rootfs_config_loaded: AtomicBool::new(rootfs_config_loaded),
            pending_spawns: Mutex::new(Vec::new()),
            // Pre-sized so inserts never resize (a resize waits for every
            // outstanding guard, stalling all opens behind one slow holder).
            handles: CHashMap::with_capacity(4096),
            next_handle: AtomicUsize::new(0),
            port_states: CHashMap::with_capacity(256),
            drivers: CHashMap::new(),
            zombies: Mutex::new(std::collections::HashMap::new()),
            scheme_name,

            interrupt_method,
            pcid_handle: Mutex::new(pcid_handle),

            irq_reactor: Mutex::new(None),
            irq_reactor_sender,
            irq_reactor_receiver,
            device_enumerator: Mutex::new(None),
            device_enumerator_sender,
            device_enumerator_receiver,
            dma_pool: Mutex::new(std::collections::HashMap::new()),
            xfer_seq: Mutex::new(std::collections::HashMap::new()),
            control_locks: Mutex::new(std::collections::HashMap::new()),
            attaching_slots: Mutex::new(std::collections::HashMap::new()),
            active_slots: Mutex::new(std::collections::HashMap::new()),
        };

        xhci.init(max_slots)?;

        Ok(xhci)
    }

    pub fn init(&mut self, max_slots: u8) -> Result<()> {
        // Set run/stop to 0
        debug!("Stopping xHC.");
        self.op.get_mut().unwrap().usb_cmd.writef(USB_CMD_RS, false);

        // Warm reset. On the Cadence xHCI a second HCRST right after `new()` never completes
        // (HCRST stays set for over a second), so it is skipped there; other controllers keep it.
        {
            if cadence_quirks() {
                let op = self.op.get_mut().unwrap();
                info!(
                    "xhcid: init: USBCMD {:#x} USBSTS {:#x} (no second reset)",
                    op.usb_cmd.read(),
                    op.usb_sts.read()
                );
            } else {
                debug!("Reset xHC");
                let timeout = Timeout::from_secs(1);
                self.op
                    .get_mut()
                    .unwrap()
                    .usb_cmd
                    .writef(USB_CMD_HCRST, true);
                while self.op.get_mut().unwrap().usb_cmd.readf(USB_CMD_HCRST) {
                    timeout.run().map_err(|()| {
                        log::error!("timeout on USB_CMD_HCRST");
                        Error::new(EIO)
                    })?;
                }
            }
        }

        // Set enabled slots
        debug!("Setting enabled slots to {}.", max_slots);
        self.op
            .get_mut()
            .unwrap()
            .config
            .write(u32::from(max_slots));
        debug!(
            "Enabled Slots: {}",
            self.op.get_mut().unwrap().config.read() & 0xFF
        );

        // Set device context address array pointer
        let dcbaap = self.dev_ctx.dcbaap();
        debug!("Writing DCBAAP: {:X}", dcbaap);
        self.op.get_mut().unwrap().dcbaap_low.write(dcbaap as u32);
        self.op
            .get_mut()
            .unwrap()
            .dcbaap_high
            .write((dcbaap as u64 >> 32) as u32);

        // Set command ring control register
        let crcr = self.cmd.get_mut().unwrap().register();
        assert_eq!(crcr & 0xFFFF_FFFF_FFFF_FFC1, crcr, "unaligned CRCR");
        debug!("Writing CRCR: {:X}", crcr);
        self.op.get_mut().unwrap().crcr_low.write(crcr as u32);
        self.op
            .get_mut()
            .unwrap()
            .crcr_high
            .write((crcr as u64 >> 32) as u32);

        // Set event ring segment table registers
        debug!(
            "Interrupter 0: {:p}",
            self.run.get_mut().unwrap().ints.as_ptr()
        );
        {
            let int = &mut self.run.get_mut().unwrap().ints[0];

            let erstz = 1;
            debug!("Writing ERSTZ: {}", erstz);
            int.erstsz.write(erstz);

            let erdp = self.primary_event_ring.get_mut().unwrap().erdp();
            debug!("Writing ERDP: {:X}", erdp);
            int.erdp_low.write(erdp as u32 | (1 << 3));
            int.erdp_high.write((erdp as u64 >> 32) as u32);

            let erstba = self.primary_event_ring.get_mut().unwrap().erstba();
            debug!("Writing ERSTBA: {:X}", erstba);
            int.erstba_low.write(erstba as u32);
            int.erstba_high.write((erstba as u64 >> 32) as u32);

            debug!("Writing IMODC and IMODI: {} and {}", 0, 0);
            int.imod.write(0);

            // In polling mode nothing ever acknowledges an interrupt, so the
            // controller must not raise one. On the Surface Pro 3 the xHCI's
            // INTx shares IRQ 9 with the ACPI SCI; with IE/INTE set, the first
            // port event left that line asserted forever and the interrupt
            // storm froze the whole machine right after xhcid started.
            // Clear IP (RW1C) and leave IE off.
            if matches!(self.interrupt_method, InterruptMethod::Polling) {
                info!("Polling mode: controller interrupts left disabled");
                int.iman.write(1);
            } else {
                debug!("Enabling Primary Interrupter.");
                int.iman.writef(1 << 1 | 1, true);
            }
        }
        let use_irqs = !matches!(self.interrupt_method, InterruptMethod::Polling);
        self.op
            .get_mut()
            .unwrap()
            .usb_cmd
            .writef(USB_CMD_INTE, use_irqs);

        // Setup the scratchpad buffers that are required for the xHC to function.
        self.setup_scratchpads()?;

        // Set run/stop to 1
        debug!("Starting xHC.");
        self.op.get_mut().unwrap().usb_cmd.writef(USB_CMD_RS, true);

        {
            debug!("Waiting for start request to complete.");
            let timeout = Timeout::from_secs(1);
            while self.op.get_mut().unwrap().usb_sts.readf(USB_STS_HCH) {
                timeout.run().map_err(|()| {
                    log::error!("timeout on USB_STS_HCH");
                    Error::new(EIO)
                })?;
            }
        }

        // Ring command doorbell
        debug!("Ringing command doorbell.");
        self.dbs.lock().unwrap()[0].write(0);

        debug!("XHCI initialized.");

        self.op.get_mut().unwrap().set_cie(self.cap.cic());

        self.print_port_capabilities();

        Ok(())
    }

    pub fn setup_scratchpads(&mut self) -> Result<()> {
        let buf_count = self.cap.max_scratchpad_bufs();

        if buf_count == 0 {
            return Ok(());
        }
        let scratchpad_buf_arr = ScratchpadBufferArray::new::<N>(self.cap.ac64(), buf_count)?;
        self.dev_ctx.dcbaa[0] = scratchpad_buf_arr.register() as u64;
        debug!(
            "Setting up {} scratchpads, at {:#0x}",
            buf_count,
            scratchpad_buf_arr.register()
        );
        self.scratchpad_buf_arr = Some(scratchpad_buf_arr);

        Ok(())
    }

    /// Diagnostics: the controller's view of a slot and its control endpoint.
    /// Diagnostics: an endpoint's device-context state and dequeue pointer,
    /// and its root port's PORTSC (link state, speed).
    pub fn dump_endpoint(&self, port_id: PortId, slot: u8, dci: u8) -> String {
        // try_lock: the dump must never block on a lock the stuck code holds.
        let portsc = self
            .ports
            .try_lock()
            .map(|p| p[port_id.root_hub_port_index()].read())
            .unwrap_or(0xDEAD_BEEF);
        let Some(ctx) = self.dev_ctx.contexts.get(slot as usize) else {
            return format!("no device context for slot {}", slot);
        };
        let i = dci as usize - 1;
        let a = ctx.endpoints[i].a.read();
        let b = ctx.endpoints[i].b.read();
        let deq =
            (u64::from(ctx.endpoints[i].trh.read()) << 32) | u64::from(ctx.endpoints[i].trl.read());
        format!(
            "slot {} DCI {}: state {} type {} maxp {} CErr {} dequeue {:#x} DCS {}; PORTSC {:#010x} (PLS {}, speed {})",
            slot,
            dci,
            a & 7,
            (b >> 3) & 7,
            b >> 16,
            (b >> 1) & 3,
            deq & !0xF,
            deq & 1,
            portsc,
            (portsc >> 5) & 0xF,
            (portsc >> 10) & 0xF
        )
    }
    pub fn dump_slot_ep0(&self, slot: u8) -> String {
        let Some(ctx) = self.dev_ctx.contexts.get(slot as usize) else {
            return format!("no device context for slot {}", slot);
        };
        let slot_d = ctx.slot.d.read();
        let state = ctx.endpoints[0].a.read() & 0x7;
        let deq =
            (u64::from(ctx.endpoints[0].trh.read()) << 32) | u64::from(ctx.endpoints[0].trl.read());
        let state_name = match state {
            0 => "disabled",
            1 => "running",
            2 => "halted",
            3 => "stopped",
            4 => "error",
            _ => "reserved",
        };
        format!(
            "slot state {} addr {}, EP0 {} ({}) dequeue {:#x} DCS {}",
            slot_d >> 27,
            slot_d & 0xFF,
            state,
            state_name,
            deq & !0xF,
            deq & 1
        )
    }
    /// Turn a root port's power off and on so a wedged device does a clean
    /// power-on connect (Linux does this when enumeration keeps failing).
    /// Returns false if the controller has no port power control.
    pub fn power_cycle_port(&self, port_id: PortId) -> bool {
        const PPC: u32 = 1 << 3;
        if self.cap.hcc_params1.read() & PPC == 0 {
            warn!(
                "Port {}: no port power control, cannot power-cycle",
                port_id
            );
            return false;
        }
        let index = port_id.root_hub_port_index();
        info!("Port {}: power-cycling the port", port_id);
        self.ports.lock().unwrap()[index].set_power(false);
        crate::executor::delay(std::time::Duration::from_millis(200));
        self.ports.lock().unwrap()[index].set_power(true);
        crate::executor::delay(std::time::Duration::from_millis(100));
        true
    }

    pub fn get_pls(&self, port_id: PortId) -> u8 {
        let mut ports = self.ports.lock().unwrap();
        let port = ports.get_mut(port_id.root_hub_port_index()).unwrap();
        port.state()
    }

    pub fn print_port_capabilities(&self) {
        let len;
        {
            let mut ports = self.ports.lock().unwrap();
            len = ports.len();
        }

        for root_hub_port_num in 1..=(len as u8) {
            let port_id = PortId {
                root_hub_port_num,
                route_string: 0,
            };

            let state = self.get_pls(port_id);
            let mut flags;
            {
                let mut ports = self.ports.lock().unwrap();

                flags = ports[port_id.root_hub_port_index()].flags();
            }

            match self.supported_protocol(port_id) {
                None => {
                    warn!("No detected supported protocol for port {}", port_id);
                }
                Some(protocol) => {
                    debug!(
                        "Port {} is a USB {}.{} port with slot type {} and in current state {}: {:?}",
                        port_id,
                        protocol.rev_major(),
                        protocol.rev_minor(),
                        protocol.proto_slot_ty(),
                        state,
                        flags
                    );
                }
            };
        }
    }
}

static CADENCE_QUIRKS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Enable the Cadence (`cdns,usb3`) bring-up quirks: wait for CNR after the reset and skip the second HCRST.
pub fn set_cadence_quirks(on: bool) {
    CADENCE_QUIRKS.store(on, std::sync::atomic::Ordering::Relaxed);
}

fn cadence_quirks() -> bool {
    CADENCE_QUIRKS.load(std::sync::atomic::Ordering::Relaxed)
}
