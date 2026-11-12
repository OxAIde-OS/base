//! `i2chidd --sam SECS`: experiment with the Surface Aggregator Module
//! (ACPI `\_SB.PCI0.I2C0.SAM`, MSHW0030, HID over I2C at I2C0 0x28,
//! descriptor register 1, interrupt GSI 28 level high).
//!
//! Linux binds i2c-hid to it (045E:07C4). Redox never powered I2C0, and the
//! EC raises no events (lid, power button) under Redox. This powers I2C0,
//! brings the SAM up the way i2c-hid does (descriptors, SET_POWER ON, RESET)
//! and logs every input report for SECS seconds.

use common::{MemoryType, Prot};

use crate::{acpi, dw, le16, HidDesc, OP_RESET, OP_SET_POWER, PMCSR};

const I2C0_BASE: usize = 0xFE10_3000;
/// I2C0's PCI config space in ACPI mode (SIRC.CNTR(2)).
const I2C0_CFG: usize = 0xFE10_4000;
const SAM_ADDR: u16 = 0x28;
const SAM_HID_DESC_REG: u16 = 1;

fn map(addr: usize) -> *mut u8 {
    match unsafe { common::physmap(addr, 4096, Prot { read: true, write: true }, MemoryType::Uncacheable) } {
        Ok(p) => p as *mut u8,
        Err(e) => {
            eprintln!("sam: cannot map {addr:#x}: {e}");
            std::process::exit(1);
        }
    }
}

pub fn run(secs: u64) {
    if acpi::eval("_SB.PCI0.I2C0.SAM._STA").is_err() {
        eprintln!("sam: no \\_SB.PCI0.I2C0.SAM in ACPI");
        std::process::exit(1);
    }
    if let Err(e) = acpi::eval("_SB.PCI0.I2C0._PS0") {
        println!("sam: I2C0._PS0: {e}");
    }
    let cfg = map(I2C0_CFG);
    let reg = unsafe { cfg.add(PMCSR) as *mut u32 };
    let v = unsafe { core::ptr::read_volatile(reg) };
    if v & 3 != 0 {
        unsafe { core::ptr::write_volatile(reg, v & !3) };
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    println!(
        "sam: I2C0 PMCSR {:#x} -> {:#x}",
        v,
        unsafe { core::ptr::read_volatile(reg) }
    );

    let dw = unsafe { dw::Dw::new(map(I2C0_BASE)) };
    println!(
        "sam: I2C0 COMP_TYPE {:#010x} COMP_VER {:#010x}",
        dw.read(dw::COMP_TYPE),
        dw.read(dw::COMP_VER)
    );
    // I2C0 FMCN on the SP3 (same counts as I2C1).
    let timing = dw::Timing { hcnt: 0x48, lcnt: 0xA0, hold: 0x09, fast: true };
    if let Err(e) = dw.init(&timing) {
        eprintln!("sam: controller init failed: {e:?}");
        std::process::exit(1);
    }

    let raw = match dw.xfer(SAM_ADDR, &SAM_HID_DESC_REG.to_le_bytes(), 30) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("sam: HID descriptor read failed: {e:?}");
            std::process::exit(1);
        }
    };
    println!("sam: HID descriptor {raw:02x?}");
    let Some(desc) = HidDesc::parse(&raw) else {
        eprintln!("sam: not a HID-over-I2C descriptor");
        std::process::exit(1);
    };
    println!(
        "sam: HID {:04x}:{:04x}, report descriptor {} bytes, max input {}",
        desc.vendor, desc.product, desc.report_desc_len, desc.max_input_len
    );
    match dw.xfer(SAM_ADDR, &desc.report_desc_reg.to_le_bytes(), usize::from(desc.report_desc_len)) {
        Ok(rd) => {
            let _ = std::fs::write("/tmp/sam-report-desc.bin", &rd);
            println!("sam: report descriptor saved to /tmp/sam-report-desc.bin");
        }
        Err(e) => println!("sam: report descriptor read failed: {e:?}"),
    }

    let cmd = |op: u8| {
        let r = desc.cmd_reg.to_le_bytes();
        dw.xfer(SAM_ADDR, &[r[0], r[1], 0, op], 0).map(|_| ())
    };
    println!("sam: SET_POWER ON: {:?}", cmd(OP_SET_POWER));
    println!("sam: RESET: {:?}", cmd(OP_RESET));

    let start = std::time::Instant::now();
    let mut n = 0u32;
    while start.elapsed().as_secs() < secs {
        match dw.xfer(SAM_ADDR, &[], usize::from(desc.max_input_len.max(2))) {
            Ok(b) => {
                let len = usize::from(le16(&b, 0));
                if len > 2 && len <= b.len() {
                    n += 1;
                    if n <= 200 {
                        println!("sam: +{:.2}s report {:02x?}", start.elapsed().as_secs_f32(), &b[2..len]);
                    }
                    continue;
                } else if len == 0 && n == 0 {
                    // Reset reply (length 0) or nothing queued.
                }
            }
            Err(e) => {
                println!("sam: input read failed: {e:?}");
                std::thread::sleep(std::time::Duration::from_millis(200));
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    println!("sam: {n} reports in {secs} s; leaving the SAM powered on");
}
