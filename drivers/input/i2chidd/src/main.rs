//! HID over I2C on the Surface Pro 3 (N-trig touch screen and pen,
//! ACPI NTRG0001 at I2C1 0x60). Work in progress.
//!
//! `i2chidd`: power up I2C1 and the touch controller through ACPI, set up
//! the controller, reset the device and feed its input reports to inputd
//! (report handling shared with usbhidd via the hidinput crate).
//! `i2chidd --probe`: only read the descriptors (report descriptor saved
//! to /tmp/ntrg-report-desc.bin).

mod acpi;
mod dw;

use common::{MemoryType, Prot};

/// I2C1 (ACPI INT33C3) MMIO window from its _CRS on the SP3.
const I2C1_BASE: usize = 0xFE10_5000;
/// I2C1's PCI config space in ACPI mode (SIRC.CNTR(3)); PMCSR at +0x84.
const I2C1_CFG: usize = 0xFE10_6000;
const PMCSR: usize = 0x84;
/// N-trig touch controller (TCH1): I2C address and HID descriptor
/// register (from its _DSM, function 1).
const TOUCH_ADDR: u16 = 0x60;
const TOUCH_HID_DESC_REG: u16 = 1;

fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

const OP_RESET: u8 = 0x01;
const OP_SET_POWER: u8 = 0x08;

/// The parts of the HID-over-I2C descriptor we use.
struct HidDesc {
    report_desc_len: u16,
    report_desc_reg: u16,
    max_input_len: u16,
    cmd_reg: u16,
    vendor: u16,
    product: u16,
}

impl HidDesc {
    fn parse(d: &[u8]) -> Option<HidDesc> {
        if d.len() < 30 || le16(d, 0) != 30 || le16(d, 2) != 0x0100 {
            return None;
        }
        Some(HidDesc {
            report_desc_len: le16(d, 4),
            report_desc_reg: le16(d, 6),
            max_input_len: le16(d, 10),
            cmd_reg: le16(d, 16),
            vendor: le16(d, 20),
            product: le16(d, 22),
        })
    }
}

fn command(dw: &dw::Dw, desc: &HidDesc, opcode: u8, arg: u8) -> Result<(), dw::Error> {
    let r = desc.cmd_reg.to_le_bytes();
    dw.xfer(TOUCH_ADDR, &[r[0], r[1], arg, opcode], 0).map(|_| ())
}

/// Power on through ACPI (I2C1 D0, touch power resource) and set up the
/// controller.
fn bring_up() -> dw::Dw {
    // Only on a machine whose firmware describes this touch controller:
    // everything below pokes fixed physical addresses.
    if acpi::eval("_SB.PCI0.I2C1.TPWR._STA").is_err() {
        log::info!("i2chidd: no \\_SB.PCI0.I2C1 touch controller in ACPI, exiting");
        std::process::exit(0);
    }
    if let Err(e) = acpi::eval("_SB.PCI0.I2C1._PS0") {
        log::warn!("i2chidd: {e}");
    }
    // _PS0 only clears the PMCSR power-state bits (D3 -> D0); do it
    // directly in case acpid could not evaluate it.
    match unsafe {
        common::physmap(I2C1_CFG, 4096, Prot { read: true, write: true }, MemoryType::Uncacheable)
    } {
        Ok(p) => {
            let reg = unsafe { (p as *mut u8).add(PMCSR) as *mut u32 };
            let v = unsafe { core::ptr::read_volatile(reg) };
            if v & 3 != 0 {
                unsafe { core::ptr::write_volatile(reg, v & !3) };
                std::thread::sleep(std::time::Duration::from_millis(10));
                log::info!(
                    "i2chidd: I2C1 power D{} -> D{} (PMCSR {:#x})",
                    v & 3,
                    unsafe { core::ptr::read_volatile(reg) } & 3,
                    v
                );
            }
        }
        Err(e) => log::warn!("i2chidd: cannot map I2C1 config space: {e}"),
    }
    match acpi::eval("_SB.PCI0.I2C1.TPWR._STA") {
        Ok(r) if r.contains('1') => {}
        other => {
            log::info!("i2chidd: touch power {other:?}, switching it on");
            if let Err(e) = acpi::eval("_SB.PCI0.I2C1.TPWR._ON") {
                log::warn!("i2chidd: {e}");
            }
        }
    }
    let base = match unsafe {
        common::physmap(I2C1_BASE, 4096, Prot { read: true, write: true }, MemoryType::Uncacheable)
    } {
        Ok(p) => p as *mut u8,
        Err(e) => {
            log::error!("i2chidd: cannot map I2C1 at {I2C1_BASE:#x}: {e}");
            std::process::exit(1);
        }
    };
    let dw = unsafe { dw::Dw::new(base) };
    log::info!(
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
        log::error!("i2chidd: controller init failed: {e:?}");
        std::process::exit(1);
    }
    dw
}

fn read_descriptors(dw: &dw::Dw) -> (HidDesc, Vec<u8>) {
    let raw = match dw.xfer(TOUCH_ADDR, &TOUCH_HID_DESC_REG.to_le_bytes(), 30) {
        Ok(d) => d,
        Err(e) => {
            log::error!("i2chidd: reading the HID descriptor failed: {e:?}");
            std::process::exit(1);
        }
    };
    let Some(desc) = HidDesc::parse(&raw) else {
        log::error!("i2chidd: not a HID-over-I2C descriptor: {raw:02x?}");
        std::process::exit(1);
    };
    log::info!(
        "i2chidd: HID {:04x}:{:04x}, report descriptor {} bytes, max input {} bytes",
        desc.vendor,
        desc.product,
        desc.report_desc_len,
        desc.max_input_len
    );
    let rd = match dw.xfer(
        TOUCH_ADDR,
        &desc.report_desc_reg.to_le_bytes(),
        usize::from(desc.report_desc_len),
    ) {
        Ok(rd) => rd,
        Err(e) => {
            log::error!("i2chidd: reading the report descriptor failed: {e:?}");
            std::process::exit(1);
        }
    };
    (desc, rd)
}

/// Read one input report: the device returns a 2-byte length (including
/// itself) followed by the report. Length 0 means no report (also the reply
/// to RESET).
fn read_input(dw: &dw::Dw, desc: &HidDesc) -> Result<Option<Vec<u8>>, dw::Error> {
    let buf = dw.xfer(TOUCH_ADDR, &[], usize::from(desc.max_input_len))?;
    let len = usize::from(le16(&buf, 0));
    if len <= 2 || len > buf.len() {
        return Ok(None);
    }
    Ok(Some(buf[2..len].to_vec()))
}

fn main() {
    common::init();
    common::setup_logging(
        "input",
        "i2c",
        "i2chidd",
        common::output_level(),
        common::file_level(),
    );
    let probe = match std::env::args().nth(1).as_deref() {
        Some("--probe") => true,
        None => false,
        Some(_) => {
            eprintln!("usage: i2chidd [--probe]");
            std::process::exit(2);
        }
    };

    let dw = bring_up();
    let (desc, report_desc) = read_descriptors(&dw);
    if probe {
        let _ = std::fs::write("/tmp/ntrg-report-desc.bin", &report_desc);
        println!(
            "i2chidd: {:04x}:{:04x} report descriptor {} bytes saved to /tmp/ntrg-report-desc.bin",
            desc.vendor,
            desc.product,
            report_desc.len()
        );
        return;
    }

    if let Err(e) = command(&dw, &desc, OP_SET_POWER, 0) {
        log::warn!("i2chidd: SET_POWER ON failed: {e:?}");
    }
    if let Err(e) = command(&dw, &desc, OP_RESET, 0) {
        log::warn!("i2chidd: RESET failed: {e:?}");
    }
    std::thread::sleep(std::time::Duration::from_millis(100));
    // Consume the reset reply and anything queued before it.
    for _ in 0..8 {
        if !matches!(read_input(&dw, &desc), Ok(Some(_))) {
            break;
        }
    }

    let mut hid = match hidinput::HidInput::new(&report_desc) {
        Ok(h) => h,
        Err(e) => {
            log::error!("i2chidd: {e}");
            std::process::exit(1);
        }
    };
    let mut display = match inputd::ProducerHandle::new() {
        Ok(d) => d,
        Err(e) => {
            log::error!("i2chidd: cannot open inputd: {e}");
            std::process::exit(1);
        }
    };
    log::info!("i2chidd: touch screen ready (polling)");

    // TODO: wait on the touch interrupt (GSI 34, level, active low)
    // instead of polling.
    let mut errors = 0u32;
    loop {
        match read_input(&dw, &desc) {
            Ok(Some(report)) => {
                errors = 0;
                hid.handle_report(&report, &mut display, &mut |_| {});
                continue; // more may be queued
            }
            Ok(None) => {}
            Err(e) => {
                errors += 1;
                if errors <= 5 {
                    log::warn!("i2chidd: input read failed: {e:?}");
                }
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(8));
    }
}
