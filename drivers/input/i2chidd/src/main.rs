//! HID over I2C on the Surface Pro 3 (N-trig touch screen and pen,
//! ACPI NTRG0001 at I2C1 0x60). Work in progress.
//!
//! `i2chidd --probe`: power up I2C1 and the touch controller through ACPI,
//! initialise the controller and read the HID and report descriptors.

mod acpi;
mod dw;

use common::{MemoryType, Prot};

/// I2C1 (ACPI INT33C3) MMIO window from its _CRS on the SP3.
const I2C1_BASE: usize = 0xFE10_5000;
/// N-trig touch controller (TCH1): I2C address and HID descriptor
/// register (from its _DSM, function 1).
const TOUCH_ADDR: u16 = 0x60;
const TOUCH_HID_DESC_REG: u16 = 1;

fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

fn main() {
    common::init();
    if std::env::args().nth(1).as_deref() != Some("--probe") {
        eprintln!("usage: i2chidd --probe");
        std::process::exit(2);
    }

    for sym in ["_SB.PCI0.I2C1._PS0", "_SB.PCI0.I2C1.TPWR._STA"] {
        match acpi::eval(sym) {
            Ok(r) => println!("i2chidd: {sym} -> {}", r.trim()),
            Err(e) => println!("i2chidd: {e}"),
        }
    }
    if let Ok(r) = acpi::eval("_SB.PCI0.I2C1.TPWR._STA") {
        if !r.contains('1') {
            println!("i2chidd: touch power on: {:?}", acpi::eval("_SB.PCI0.I2C1.TPWR._ON"));
        }
    }

    let base = match unsafe {
        common::physmap(I2C1_BASE, 4096, Prot { read: true, write: true }, MemoryType::Uncacheable)
    } {
        Ok(p) => p as *mut u8,
        Err(e) => {
            eprintln!("i2chidd: cannot map I2C1 at {I2C1_BASE:#x}: {e}");
            std::process::exit(1);
        }
    };
    let dw = unsafe { dw::Dw::new(base) };
    println!(
        "i2chidd: I2C1 COMP_TYPE {:#010x} COMP_VER {:#010x} PARAM1 {:#010x} CLK {:#x} RESETS {:#x} GENERAL {:#x}",
        dw.read(dw::COMP_TYPE),
        dw.read(dw::COMP_VER),
        dw.read(dw::COMP_PARAM1),
        dw.read(dw::CLK_PARMS),
        dw.read(dw::RESETS_HSW),
        dw.read(dw::GENERAL)
    );
    // Fast mode (400 kHz) counts from the I2C1 FMCN method on the SP3.
    let timing = dw::Timing { hcnt: 0x48, lcnt: 0xA0, hold: 0x09, fast: true };
    if let Err(e) = dw.init(&timing) {
        eprintln!("i2chidd: controller init failed: {e:?}");
        std::process::exit(1);
    }
    println!("i2chidd: controller initialised (400 kHz)");

    let reg = TOUCH_HID_DESC_REG.to_le_bytes();
    let desc = match dw.xfer(TOUCH_ADDR, &reg, 30) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("i2chidd: reading the HID descriptor failed: {e:?}");
            std::process::exit(1);
        }
    };
    println!("i2chidd: HID descriptor {desc:02x?}");
    println!(
        "i2chidd: len {} bcd {:#06x} report desc len {} reg {:#x} input reg {:#x} max input {} output reg {:#x} cmd reg {:#x} data reg {:#x} vendor {:#06x} product {:#06x} version {:#06x}",
        le16(&desc, 0),
        le16(&desc, 2),
        le16(&desc, 4),
        le16(&desc, 6),
        le16(&desc, 8),
        le16(&desc, 10),
        le16(&desc, 12),
        le16(&desc, 16),
        le16(&desc, 18),
        le16(&desc, 20),
        le16(&desc, 22),
        le16(&desc, 24)
    );
    let rlen = le16(&desc, 4) as usize;
    let rreg = le16(&desc, 6).to_le_bytes();
    match dw.xfer(TOUCH_ADDR, &rreg, rlen) {
        Ok(rd) => {
            let _ = std::fs::write("/tmp/ntrg-report-desc.bin", &rd);
            println!(
                "i2chidd: report descriptor {} bytes (saved to /tmp/ntrg-report-desc.bin), starts {:02x?}",
                rd.len(),
                &rd[..rd.len().min(16)]
            );
        }
        Err(e) => eprintln!("i2chidd: reading the report descriptor failed: {e:?}"),
    }
}
