//! Intel PCH xHCI port routing quirk.
//!
//! On Intel Panther Point / Lynx Point (7/8-series) chipsets, each physical USB
//! port is shared between the EHCI and xHCI controllers. Firmware commonly
//! leaves the USB 2.0 ports routed to EHCI and USB 3.0 SuperSpeed disabled.
//! Redox has no EHCI driver, so without switching the ports over, low/full/high
//! speed devices are invisible. On the Microsoft Surface Pro 3 (Lynx Point-LP,
//! 8086:9C31) this includes the Type Cover keyboard/touchpad and the N-Trig
//! touch screen.
//!
//! Register layout and approach follow FreeBSD's sys/dev/usb/controller/xhci_pci.c
//! (`xhci_pci_port_route`, BSD-2-Clause, Copyright (c) 2010-2022 Hans Petter
//! Selasky) and Intel's 8 Series / C220 PCH datasheet, section 17.1.

use pcid_interface::PciFunctionHandle;

/// USB2 Port Routing: 1 = routed to xHCI, 0 = routed to EHCI.
const XUSB2PR: u16 = 0xD0;
/// USB2 Port Routing Mask: which XUSB2PR bits the BIOS allows us to change.
const USB2PRM: u16 = 0xD4;
/// USB3 Port SuperSpeed Enable.
const USB3_PSSEN: u16 = 0xD8;
/// USB3 Port Routing Mask: which USB3_PSSEN bits may be changed.
const USB3PRM: u16 = 0xDC;

/// Device IDs of Intel xHCI controllers that share ports with EHCI.
/// Same list FreeBSD enables `xhci_pci_port_route` for.
const SWITCHABLE: &[u16] = &[
    0x1E31, // Panther Point (7 Series)
    0x8C31, // Lynx Point (8 Series)
    0x9C31, // Lynx Point-LP (8 Series ULT) - Surface Pro 3
    0x9CB1, // Wildcat Point-LP (9 Series ULT)
    0x8CB1, // Wildcat Point (9 Series)
];

pub fn needs_port_route(vendor: u16, device: u16) -> bool {
    vendor == 0x8086 && SWITCHABLE.contains(&device)
}

/// Route every switchable port to the xHCI controller and enable SuperSpeed.
pub fn route_all_ports_to_xhci(pcid_handle: &mut PciFunctionHandle) {
    let cfg = pcid_handle.config();
    let id = &cfg.func.full_device_id;
    if !needs_port_route(id.vendor_id, id.device_id) {
        return;
    }

    // SAFETY: These are documented Intel PCH xHCI config registers that exist
    // on every device in SWITCHABLE; we only touch bits the BIOS-provided
    // masks say are writable.
    unsafe {
        let usb3_mask = pcid_handle.read_config(USB3PRM);
        let usb2_mask = pcid_handle.read_config(USB2PRM);
        let old_ss = pcid_handle.read_config(USB3_PSSEN);
        let old_route = pcid_handle.read_config(XUSB2PR);

        pcid_handle.write_config(USB3_PSSEN, old_ss | usb3_mask);
        pcid_handle.write_config(XUSB2PR, old_route | usb2_mask);

        let new_ss = pcid_handle.read_config(USB3_PSSEN);
        let new_route = pcid_handle.read_config(XUSB2PR);
        log::info!(
            "Intel xHCI {:04X}: port routing USB2 {:#010x} -> {:#010x} (mask {:#010x}), \
             USB3 SS {:#010x} -> {:#010x} (mask {:#010x})",
            id.device_id,
            old_route,
            new_route,
            usb2_mask,
            old_ss,
            new_ss,
            usb3_mask
        );
    }
}
