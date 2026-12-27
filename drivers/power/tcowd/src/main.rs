//! tcowd: Intel PCH TCO watchdog (version 2 TCO: ICH6 .. Lynx Point, the
//! Surface Pro 3's PCH). Arms the hardware timer and reloads it; if Redox
//! freezes, the timer runs out twice and the PCH resets the machine.
//!
//! Programmed from the Intel PCH datasheets' TCO register description, the
//! same sequence Linux's iTCO_wdt uses for version 2:
//! - LPC bridge 0:1f.0: PMBASE (config 0x40), RCBA (config 0xF0).
//! - TCO registers at PMBASE + 0x60, SMI_EN at PMBASE + 0x30 (bit 13
//!   TCO_EN: clear it so a timeout resets instead of raising an SMI).
//! - GCS at RCBA + 0x3410, bit 5 NO_REBOOT: clear it to allow the reset.
//!
//!   tcowd [SECS]        arm with SECS (default 30; reset after 1-2x SECS)
//!   tcowd --status      print the registers without arming
//!
//! /etc/tcowd.disable makes it exit without arming.

use std::time::Duration;

use common::io::{Io, Pio};

const LPC_BUS_DEV_FN: u32 = (0 << 16) | (0x1f << 11) | (0 << 8);

fn pci_read(off: u32) -> u32 {
    Pio::<u32>::new(0xCF8).write(0x8000_0000 | LPC_BUS_DEV_FN | (off & 0xFC));
    Pio::<u32>::new(0xCFC).read()
}

// TCO registers (offsets from TCOBASE).
const TCO_RLD: u16 = 0x00;
const TCO1_STS: u16 = 0x04;
const TCO2_STS: u16 = 0x06;
const TCO1_CNT: u16 = 0x08;
const TCO_TMR: u16 = 0x12;
const TMR_HLT: u16 = 1 << 11;
const TIMEOUT_STS: u16 = 1 << 3;
const SECOND_TO_STS: u16 = 1 << 1;
const BOOT_STS: u16 = 1 << 2;
const NO_REBOOT: u32 = 1 << 5;
const TCO_EN: u32 = 1 << 13;

struct Tco {
    base: u16,
    smi_en: u16,
    gcs: *mut u32,
}

impl Tco {
    fn find() -> Result<Self, String> {
        let id = pci_read(0x00);
        if id & 0xffff != 0x8086 {
            return Err(format!("0:1f.0 is not an Intel LPC bridge ({id:#010x})"));
        }
        let pmbase = (pci_read(0x40) & 0xff80) as u16;
        let rcba = pci_read(0xF0);
        if pmbase == 0 || rcba & 1 == 0 {
            return Err(format!("PMBASE {pmbase:#x} / RCBA {rcba:#x} not set up"));
        }
        let rcba = (rcba & 0xffff_c000) as usize;
        let gcs = unsafe {
            common::physmap(rcba + 0x3000, 0x1000, common::Prot::RW, common::MemoryType::Uncacheable)
        }
        .map_err(|e| format!("mapping RCBA: {e}"))? as *mut u8;
        Ok(Tco {
            base: pmbase + 0x60,
            smi_en: pmbase + 0x30,
            gcs: unsafe { gcs.add(0x410) } as *mut u32,
        })
    }

    fn r16(&self, off: u16) -> u16 {
        Pio::<u16>::new(self.base + off).read()
    }
    fn w16(&self, off: u16, v: u16) {
        Pio::<u16>::new(self.base + off).write(v)
    }
    fn gcs(&self) -> u32 {
        unsafe { core::ptr::read_volatile(self.gcs) }
    }
    fn set_gcs(&self, v: u32) {
        unsafe { core::ptr::write_volatile(self.gcs, v) }
    }

    fn status(&self) -> String {
        format!(
            "TCOBASE {:#x}: TMR {} ticks, TCO1_CNT {:#06x} ({}), TCO1_STS {:#06x}, TCO2_STS {:#06x}; GCS {:#010x} (NO_REBOOT {}); SMI_EN {:#010x} (TCO_EN {})",
            self.base,
            self.r16(TCO_TMR) & 0x3ff,
            self.r16(TCO1_CNT),
            if self.r16(TCO1_CNT) & TMR_HLT != 0 { "halted" } else { "running" },
            self.r16(TCO1_STS),
            self.r16(TCO2_STS),
            self.gcs(),
            self.gcs() & NO_REBOOT != 0,
            Pio::<u32>::new(self.smi_en).read(),
            Pio::<u32>::new(self.smi_en).read() & TCO_EN != 0,
        )
    }

    fn arm(&self, secs: u32) -> Result<(), String> {
        // Allow the reset.
        self.set_gcs(self.gcs() & !NO_REBOOT);
        if self.gcs() & NO_REBOOT != 0 {
            return Err("NO_REBOOT is locked by the firmware".into());
        }
        // Timeout resets instead of raising an SMI to the firmware.
        let mut smi = Pio::<u32>::new(self.smi_en);
        let v = smi.read();
        smi.write(v & !TCO_EN);
        // Halt, program the timer (0.6 s ticks, 4..1023), reload, clear
        // stale status, then let it run.
        self.w16(TCO1_CNT, self.r16(TCO1_CNT) | TMR_HLT);
        let ticks = ((secs * 10) / 6).clamp(4, 0x3ff) as u16;
        self.w16(TCO_TMR, (self.r16(TCO_TMR) & !0x3ff) | ticks);
        self.w16(TCO_RLD, 1);
        self.w16(TCO1_STS, TIMEOUT_STS);
        self.w16(TCO2_STS, SECOND_TO_STS | BOOT_STS);
        self.w16(TCO1_CNT, self.r16(TCO1_CNT) & !TMR_HLT);
        if self.r16(TCO1_CNT) & TMR_HLT != 0 {
            return Err("the timer does not start (TMR_HLT stays set)".into());
        }
        Ok(())
    }

    fn reload(&self) {
        self.w16(TCO_RLD, 1);
    }
}

fn main() {
    common::init();
    common::setup_logging("misc", "power", "tcowd", common::output_level(), common::file_level());
    let args: Vec<String> = std::env::args().collect();
    if let Err(e) = common::acquire_port_io_rights() {
        log::error!("tcowd: no I/O port access: {e}");
        std::process::exit(1);
    }
    if args.get(1).map(String::as_str) == Some("--cmos") {
        // Read-only dump of CMOS 0x40..0x7f (the kernel's lockup/panic record lives at 0x50..0x7f).
        // Index without bit 7 (NMI mask) and only the upper half of bank 0, never the RTC registers.
        for row in 0..4u8 {
            let mut line = format!("{:02x}:", 0x40 + row * 16);
            for i in 0..16u8 {
                Pio::<u8>::new(0x70).write(0x40 + row * 16 + i);
                line.push_str(&format!(" {:02x}", Pio::<u8>::new(0x71).read()));
            }
            println!("{line}");
        }
        return;
    }
    let tco = match Tco::find() {
        Ok(t) => t,
        Err(e) => {
            log::error!("tcowd: {e}");
            std::process::exit(1);
        }
    };
    // On the SP3 the firmware locks TCO_EN, so the first timeout raises an
    // SMI and the firmware resets right away (measured: ~1 x SECS); the
    // second-timeout status bit is then never set. Report it if it is.
    let previous = tco.r16(TCO2_STS);
    if previous & SECOND_TO_STS != 0 {
        log::warn!("tcowd: the previous boot ended in a watchdog reset");
    }
    if args.get(1).map(String::as_str) == Some("--status") {
        println!("{}", tco.status());
        return;
    }
    if std::path::Path::new("/etc/tcowd.disable").exists() {
        log::info!("tcowd: /etc/tcowd.disable present, not arming");
        return;
    }
    let secs: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(30).clamp(5, 600);
    if let Err(e) = tco.arm(secs) {
        log::error!("tcowd: {e}");
        std::process::exit(1);
    }
    log::info!(
        "tcowd: armed, {secs} s ({}); a freeze resets the machine after ~{secs} s (SMI path) or ~{} s",
        tco.status(),
        secs * 2
    );
    loop {
        std::thread::sleep(Duration::from_secs((secs / 3).max(1) as u64));
        tco.reload();
    }
}
