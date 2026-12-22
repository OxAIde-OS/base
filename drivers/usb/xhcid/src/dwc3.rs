//! Synopsys DesignWare USB3 (DWC3) in host mode: put the dual-role core
//! into host mode before the xHCI registers (at the start of the same MMIO
//! window) are used. Zynq UltraScale+ (Ultra96-V2), Rockchip, Allwinner...
//!
//! Sequence and register layout follow FreeBSD's BSD-licensed
//! sys/dev/usb/controller/dwc3/dwc3.c (snps_dwc3_reset,
//! snps_dwc3_configure_host, snps_dwc3_do_quirks with default properties).
//! Clocks, resets and the PHY pin setup are left as the firmware set them
//! (on the ZynqMP the FSBL releases the USB resets and enables the clocks).

use std::ptr;
use std::thread;
use std::time::Duration;

const GSBUSCFG0: usize = 0xC100;
const GSBUSCFG0_INCR_MASK: u32 = 0xFF;
const GSBUSCFG0_INCR_1_4_8_16: u32 = 0x0F;

const GCTL: usize = 0xC110;
const GCTL_CORESOFTRESET: u32 = 1 << 11;
const GCTL_PRTCAPDIR_MASK: u32 = 0x3 << 12;
const GCTL_PRTCAPDIR_HOST: u32 = 0x1 << 12;

const GSNPSID: usize = 0xC120;
const GUCTL: usize = 0xC12C;
const GUCTL_HOST_AUTO_RETRY: u32 = 1 << 14;

const GHWPARAMS0: usize = 0xC140;
const GHWPARAMS0_MODE_MASK: u32 = 0x3;
const GHWPARAMS0_MODE_DUALROLE: u32 = 0x2;

const GUSB2PHYCFG0: usize = 0xC200;
const GUSB2PHYCFG0_PHYSOFTRST: u32 = 1 << 31;
const GUSB2PHYCFG0_U2_FREECLK_EXISTS: u32 = 1 << 30;
const GUSB2PHYCFG0_ENBLSLPM: u32 = 1 << 8;
const GUSB2PHYCFG0_SUSPENDUSB20: u32 = 1 << 6;

const GUSB3PIPECTL0: usize = 0xC2C0;
const GUSB3PIPECTL0_PHYSOFTRST: u32 = 1 << 31;
const GUSB3PIPECTL0_DISRXDETP3: u32 = 1 << 28;
const GUSB3PIPECTL0_SUSPENDUSB3: u32 = 1 << 17;

const GFLADJ: usize = 0xC630;
const GFLADJ_30MHZ_MASK: u32 = 0x3F;
const GFLADJ_30MHZ_SDBND_SEL: u32 = 1 << 7;
const GFLADJ_LS1046A_VALUE: u32 = 0x20;

unsafe fn rd(base: usize, reg: usize) -> u32 {
    unsafe { ptr::read_volatile((base + reg) as *const u32) }
}

unsafe fn wr(base: usize, reg: usize, v: u32) {
    unsafe { ptr::write_volatile((base + reg) as *mut u32, v) }
}

/// Reset the core and its PHY interfaces and select host mode.
///
/// When `fsl_quirks` is true (LS1046A / LS1028A DWC3), also applies the
/// devicetree-specified `GSBUSCFG0` burst mask (1/4/8/16), `GFLADJ` 30 MHz
/// adjustment (0x20), and `GUSB3PIPECTL0.DISRXDETP3`.
///
/// # Safety
/// `base` must map the whole DWC3 register window (xHCI + globals).
pub unsafe fn init_host(base: usize, fsl_quirks: bool) {
    unsafe {
        let id = rd(base, GSNPSID);
        if id & 0xFFFF_0000 != 0x5533_0000 {
            log::warn!("xhcid: dwc3: unexpected GSNPSID {id:#010x}, continuing");
        }
        let dual_role = rd(base, GHWPARAMS0) & GHWPARAMS0_MODE_MASK == GHWPARAMS0_MODE_DUALROLE;
        log::info!(
            "xhcid: dwc3 {:x}.{:03x}, GCTL {:#010x}, USB2 PHY cfg {:#010x}",
            (id & 0xFFFF) >> 12,
            id & 0xFFF,
            rd(base, GCTL),
            rd(base, GUSB2PHYCFG0)
        );

        // Core and PHY soft reset
        let mut gctl = rd(base, GCTL) | GCTL_CORESOFTRESET;
        wr(base, GCTL, gctl);
        let mut phy2 = rd(base, GUSB2PHYCFG0) | GUSB2PHYCFG0_PHYSOFTRST;
        if dual_role {
            phy2 &= !GUSB2PHYCFG0_SUSPENDUSB20;
        }
        wr(base, GUSB2PHYCFG0, phy2);
        let mut phy3 = rd(base, GUSB3PIPECTL0) | GUSB3PIPECTL0_PHYSOFTRST;
        if dual_role {
            phy3 &= !GUSB3PIPECTL0_SUSPENDUSB3;
        }
        wr(base, GUSB3PIPECTL0, phy3);
        thread::sleep(Duration::from_millis(1));
        phy2 &= !GUSB2PHYCFG0_PHYSOFTRST;
        wr(base, GUSB2PHYCFG0, phy2);
        phy3 &= !GUSB3PIPECTL0_PHYSOFTRST;
        wr(base, GUSB3PIPECTL0, phy3);
        gctl &= !GCTL_CORESOFTRESET;
        wr(base, GCTL, gctl);

        // Host mode; host IN auto retry
        let gctl = (rd(base, GCTL) & !GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAPDIR_HOST;
        wr(base, GCTL, gctl);
        wr(base, GUCTL, rd(base, GUCTL) | GUCTL_HOST_AUTO_RETRY);

        // Default PHY quirk settings (no snps,dis_* properties)
        wr(
            base,
            GUSB2PHYCFG0,
            rd(base, GUSB2PHYCFG0)
                | GUSB2PHYCFG0_U2_FREECLK_EXISTS
                | GUSB2PHYCFG0_SUSPENDUSB20
                | GUSB2PHYCFG0_ENBLSLPM,
        );
        let mut phy3 = rd(base, GUSB3PIPECTL0) | GUSB3PIPECTL0_SUSPENDUSB3;
        if fsl_quirks {
            phy3 |= GUSB3PIPECTL0_DISRXDETP3;
        }
        wr(base, GUSB3PIPECTL0, phy3);

        if fsl_quirks {
            let sbus_before = rd(base, GSBUSCFG0);
            let sbus = (sbus_before & !GSBUSCFG0_INCR_MASK) | GSBUSCFG0_INCR_1_4_8_16;
            wr(base, GSBUSCFG0, sbus);

            let fladj_before = rd(base, GFLADJ);
            let fladj =
                (fladj_before & !GFLADJ_30MHZ_MASK) | GFLADJ_LS1046A_VALUE | GFLADJ_30MHZ_SDBND_SEL;
            wr(base, GFLADJ, fladj);

            log::info!(
                "xhcid: dwc3 fsl quirks: GSBUSCFG0 {sbus_before:#010x}->{sbus:#010x}, GFLADJ {fladj_before:#010x}->{fladj:#010x}, GUSB3PIPECTL0 {phy3:#010x}"
            );
        }

        // Let the PHYs settle before the xHCI reset
        thread::sleep(Duration::from_millis(10));
        log::info!("xhcid: dwc3 host mode, GCTL {:#010x}", rd(base, GCTL));
    }
}
