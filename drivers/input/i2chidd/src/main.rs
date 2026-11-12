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
mod sam;

use common::{MemoryType, Prot};

/// I2C1 (ACPI INT33C3) MMIO window from its _CRS on the SP3.
const I2C1_BASE: usize = 0xFE10_5000;
/// I2C1's PCI config space in ACPI mode (SIRC.CNTR(3)); PMCSR at +0x84.
const I2C1_CFG: usize = 0xFE10_6000;
pub(crate) const PMCSR: usize = 0x84;
/// N-trig touch controller (TCH1): I2C address and HID descriptor
/// register (from its _DSM, function 1).
const TOUCH_ADDR: u16 = 0x60;
const TOUCH_HID_DESC_REG: u16 = 1;

pub(crate) fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

pub(crate) const OP_RESET: u8 = 0x01;
pub(crate) const OP_SET_POWER: u8 = 0x08;

/// The parts of the HID-over-I2C descriptor we use.
pub(crate) struct HidDesc {
    pub(crate) report_desc_len: u16,
    pub(crate) report_desc_reg: u16,
    pub(crate) max_input_len: u16,
    pub(crate) cmd_reg: u16,
    pub(crate) vendor: u16,
    pub(crate) product: u16,
}

impl HidDesc {
    pub(crate) fn parse(d: &[u8]) -> Option<HidDesc> {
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
    // A driver that was killed can leave input reports queued; the device then
    // answers the descriptor read with one of those. Drain plain reads and retry.
    let mut attempt = 0;
    let desc = loop {
        attempt += 1;
        let raw = match dw.xfer(TOUCH_ADDR, &TOUCH_HID_DESC_REG.to_le_bytes(), 30) {
            Ok(d) => d,
            Err(e) if attempt < 5 => {
                log::warn!("i2chidd: reading the HID descriptor failed: {e:?}; retrying");
                std::thread::sleep(std::time::Duration::from_millis(50));
                continue;
            }
            Err(e) => {
                log::error!("i2chidd: reading the HID descriptor failed: {e:?}");
                std::process::exit(1);
            }
        };
        if let Some(desc) = HidDesc::parse(&raw) {
            break desc;
        }
        if attempt >= 5 {
            log::error!("i2chidd: not a HID-over-I2C descriptor: {raw:02x?}");
            std::process::exit(1);
        }
        log::warn!("i2chidd: descriptor read returned {:02x?}; draining queued input", &raw[..4]);
        for _ in 0..32 {
            match dw.xfer(TOUCH_ADDR, &[], 64) {
                Ok(b) if le16(&b, 0) > 2 => continue,
                _ => break,
            }
        }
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
        Some("--aml") => {
            let sym = std::env::args().nth(2).unwrap_or_default();
            let args = std::env::args().nth(3).unwrap_or_else(|| "[]".into());
            println!("{sym}: {:?}", acpi::eval_args(&sym, &args));
            return;
        }
        Some("--sam") => {
            let secs = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(30);
            sam::run(secs);
            return;
        }
        None => false,
        Some(_) => {
            eprintln!("usage: i2chidd [--probe | --sam SECS]");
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
    // The touch controller's interrupt: \_SB.PCI0.I2C1.TCH1 _CRS, GSI 34,
    // level, active low. Needs the kernel's /scheme/irq/gsi-N (A1); falls
    // back to polling on an older kernel.
    match std::fs::File::options()
        .read(true)
        .write(true)
        .open("/scheme/irq/gsi-34?level,low")
    {
        Ok(irq) => {
            log::info!("i2chidd: touch screen ready (GSI 34 interrupt)");
            interrupt_loop(&dw, &desc, &mut hid, &mut display, irq);
        }
        Err(e) => {
            log::warn!("i2chidd: cannot open GSI 34 ({e}); polling");
            log::info!("i2chidd: touch screen ready (polling)");
            loop {
                drain(&dw, &desc, &mut hid, &mut display);
                std::thread::sleep(std::time::Duration::from_millis(8));
            }
        }
    }
}

/// Read and deliver every queued input report. Reading the last one makes
/// the device release its interrupt line.
fn drain(
    dw: &dw::Dw,
    desc: &HidDesc,
    hid: &mut hidinput::HidInput,
    display: &mut inputd::ProducerHandle,
) {
    static ERRORS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    for _ in 0..64 {
        match read_input(dw, desc) {
            Ok(Some(report)) => {
                ERRORS.store(0, std::sync::atomic::Ordering::Relaxed);
                hid.handle_report(&report, display, &mut |_| {});
            }
            Ok(None) => return,
            Err(e) => {
                let n = ERRORS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                if n <= 5 {
                    log::warn!("i2chidd: input read failed: {e:?}");
                }
                return;
            }
        }
    }
}

fn interrupt_loop(
    dw: &dw::Dw,
    desc: &HidDesc,
    hid: &mut hidinput::HidInput,
    display: &mut inputd::ProducerHandle,
    mut irq: std::fs::File,
) -> ! {
    use std::io::{Read, Write};
    use std::os::fd::AsRawFd;

    event::user_data! {
        enum Source {
            Irq,
            Timer,
        }
    }
    let queue = event::EventQueue::<Source>::new().expect("i2chidd: cannot create event queue");
    queue
        .subscribe(irq.as_raw_fd() as usize, Source::Irq, event::EventFlags::READ)
        .expect("i2chidd: cannot watch GSI 34");
    // Safety net: drain once a second in case an interrupt is ever missed.
    let mut timer = std::fs::File::options()
        .read(true)
        .write(true)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .ok();
    if let Some(t) = timer.as_mut() {
        queue
            .subscribe(t.as_raw_fd() as usize, Source::Timer, event::EventFlags::READ)
            .expect("i2chidd: cannot watch timer");
        arm_timer(t, 1);
    }
    // GSI 34 may already have fired between opening it and subscribing (the
    // device has a report queued after reset): its event is lost, so service
    // the line once by hand. Every wakeup below acknowledges whatever count is
    // pending, so a missed event costs at most one timer period.
    drain(dw, desc, hid, display);
    let mut irqs = ack_pending(&mut irq);

    let mut timer_hits = 0u64;
    let stats = std::env::var_os("I2CHIDD_STATS").is_some();
    let (mut evs, mut busy, mut last) = (0u64, std::time::Duration::ZERO, std::time::Instant::now());
    for ev in queue {
        evs += 1;
        let t0 = std::time::Instant::now();
        if stats && last.elapsed().as_secs() >= 5 {
            log::info!("i2chidd stats: {evs} events, {irqs} irqs, {timer_hits} timer, {} ms in handlers", busy.as_millis());
            last = std::time::Instant::now();
        }
        match ev.expect("i2chidd: event queue failed").user_data {
            Source::Irq => {}
            Source::Timer => {
                if let Some(t) = timer.as_mut() {
                    let mut buf = [0u8; core::mem::size_of::<syscall::TimeSpec>()];
                    let _ = t.read(&mut buf);
                    arm_timer(t, 1);
                }
                timer_hits += 1;
            }
        }
        // Drain first (the device releases the line once its queue is empty),
        // then acknowledge, which unmasks the level-triggered line.
        drain(dw, desc, hid, display);
        irqs += ack_pending(&mut irq);
        busy += t0.elapsed();
    }
    unreachable!("i2chidd: event queue ended");
}

/// Acknowledge the interrupt count if one is pending; returns how many
/// interrupts that covered (0 if none). Retries if another arrived meanwhile.
fn ack_pending(irq: &mut std::fs::File) -> u64 {
    use std::io::{Read, Write};
    let mut acked = 0;
    for _ in 0..4 {
        let mut count = [0u8; 8];
        if !matches!(irq.read(&mut count), Ok(8)) {
            break;
        }
        acked = 1;
        if matches!(irq.write(&count), Ok(8)) {
            break;
        }
    }
    acked
}

fn arm_timer(t: &mut std::fs::File, secs: i64) {
    use std::io::{Read, Write};
    let mut now = syscall::TimeSpec::default();
    let size = core::mem::size_of::<syscall::TimeSpec>();
    let buf = unsafe { core::slice::from_raw_parts_mut(&mut now as *mut _ as *mut u8, size) };
    if t.read(buf).is_ok() {
        now.tv_sec += secs;
        let out = unsafe { core::slice::from_raw_parts(&now as *const _ as *const u8, size) };
        let _ = t.write(out);
    }
}
