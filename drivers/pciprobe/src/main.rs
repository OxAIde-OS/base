//! Read-only PCI probe for bring-up work.
//!
//! `pciprobe <addr> [--mem] [BAR:OFFSET ...]`
//!
//! * `<addr>`: pcid scheme name, e.g. `0000--01--00.0`.
//! * Prints IDs, BARs and the first 256 bytes of config space.
//! * `BAR:OFFSET` (hex) reads one 32-bit register from that BAR, mapped
//!   uncached. Only reads; nothing is written to the device.
//! * `--mem` sets the Memory Space Enable bit if firmware left it off (the
//!   only write this tool can make; bus mastering is never enabled).

mod edu;

use std::path::Path;

use common::MemoryType;
use pcid_interface::{PciBar, PciFunctionHandle};

fn parse_hex(s: &str) -> Option<u64> {
    u64::from_str_radix(s.trim_start_matches("0x"), 16).ok()
}

/// `pciprobe --ec-burst`: does the EC (ports 0x62/0x66) start raising SCIs
/// after a Burst Enable/Disable pair? Linux's first EC command after a cold
/// boot is BE_EC (0x82), and Linux finds the EC raising GPE 0x38 while
/// Redox, which never sends it, finds it silent (EC byte 0x04 0x19, not 0x71).
fn ec_burst_test() {
    use common::io::{Io, Pio};
    use std::time::{Duration, Instant};
    common::init();
    common::acquire_port_io_rights().expect("pciprobe: no I/O port rights");
    let sc = Pio::<u8>::new(0x66);
    let data = Pio::<u8>::new(0x62);
    // GPE0 block at 0x1880 (FADT): status byte 7, bit 0 = GPE 0x38 (EC SCI).
    let gpe_sts = Pio::<u8>::new(0x1887);
    let wait = |mask: u8, want: u8, what: &str| -> bool {
        let t0 = Instant::now();
        while sc.read() & mask != want {
            if t0.elapsed() > Duration::from_millis(500) {
                println!("  timeout waiting for {what} (EC_SC {:#04x})", sc.read());
                return false;
            }
            std::thread::sleep(Duration::from_micros(50));
        }
        true
    };
    let ibf_clear = || wait(0x02, 0x00, "IBF clear");
    let obf_set = || wait(0x01, 0x01, "OBF set");
    let mut gpe = gpe_sts;
    let mut rd_ec = |addr: u8| -> Option<u8> {
        if !ibf_clear() {
            return None;
        }
        Pio::<u8>::new(0x66).write(0x80);
        if !ibf_clear() {
            return None;
        }
        Pio::<u8>::new(0x62).write(addr);
        if !obf_set() {
            return None;
        }
        Some(data.read())
    };
    let report = |label: &str, rd: &mut dyn FnMut(u8) -> Option<u8>, gpe: &mut Pio<u8>| {
        // Clear the EC's GPE status, do one read, see whether it latched again.
        gpe.write(0x01);
        let before = gpe.read();
        let b04 = rd(0x04);
        let b09 = rd(0x09);
        let after = gpe.read();
        println!(
            "{label}: EC_SC {:#04x}, byte 0x04 {:02x?}, 0x09 {:02x?}; GPE0 byte 7 {:#04x} -> after reads {:#04x} ({})",
            sc.read(),
            b04,
            b09,
            before,
            after,
            if after & 1 != 0 { "EC raised its SCI" } else { "no SCI" }
        );
    };
    report("before burst", &mut rd_ec, &mut gpe);
    // Burst Enable: the EC answers 0x90 in the data port.
    if ibf_clear() {
        Pio::<u8>::new(0x66).write(0x82);
        if obf_set() {
            println!("BE_EC ack {:#04x} (0x90 expected), EC_SC {:#04x}", data.read(), sc.read());
        }
        // Burst Disable.
        if ibf_clear() {
            Pio::<u8>::new(0x66).write(0x83);
            ibf_clear();
            println!("BD_EC sent, EC_SC {:#04x}", sc.read());
        }
    }
    std::thread::sleep(Duration::from_millis(50));
    report("after burst ", &mut rd_ec, &mut gpe);
}

fn main() {
    if std::env::args().nth(1).as_deref() == Some("--ec-burst") {
        ec_burst_test();
        return;
    }
    let mut args = std::env::args().skip(1);
    let first = std::env::args().nth(1);
    if first.as_deref() == Some("--inw") || first.as_deref() == Some("--outb") {
        // pciprobe --inw PORT          read a 16-bit I/O port
        // pciprobe --outb PORT VALUE   write an 8-bit I/O port
        use common::io::{Io, Pio};
        common::init();
        common::acquire_port_io_rights().expect("pciprobe: no I/O port rights");
        let a: Vec<u64> = std::env::args().skip(2).filter_map(|v| parse_hex(&v)).collect();
        match (first.as_deref(), a.as_slice()) {
            (Some("--inw"), [port]) => println!("{:#06x}: {:#06x}", port, Pio::<u16>::new(*port as u16).read()),
            (Some("--outb"), [port, val]) => {
                Pio::<u8>::new(*port as u16).write(*val as u8);
                println!("wrote {:#04x} to port {:#06x}", val, port);
            }
            _ => {
                eprintln!("usage: pciprobe --inw PORT | --outb PORT VALUE (hex)");
                std::process::exit(2);
            }
        }
        return;
    }
    if first.as_deref() == Some("--edu-irq") {
        // pciprobe --edu-irq ADDR: kernel GSI routing test with QEMU's edu device.
        common::init();
        let addr = std::env::args().nth(2).unwrap_or_else(|| "0000--00--06.0".into());
        if let Err(e) = edu::run(&addr) {
            println!("EDU-IRQ FAIL: {e}");
            std::process::exit(1);
        }
        return;
    }
    if first.as_deref() == Some("--phys") {
        // pciprobe --phys ADDR LEN: hex dump of physical memory (read-only,
        // write-back mapping; meant for firmware code/data in reserved RAM).
        common::init();
        let a: Vec<String> = std::env::args().skip(2).collect();
        let (Some(base), Some(len)) = (
            a.first().and_then(|v| parse_hex(v)),
            a.get(1).and_then(|v| parse_hex(v)),
        ) else {
            eprintln!("usage: pciprobe --phys ADDR LEN (hex)");
            std::process::exit(2);
        };
        let page = base & !0xfff;
        let span = ((base + len + 0xfff) & !0xfff) - page;
        let ptr = unsafe {
            common::physmap(
                page as usize,
                span as usize,
                common::Prot { read: true, write: false },
                MemoryType::Writeback,
            )
        }
        .expect("physmap failed") as *const u8;
        let off = (base - page) as usize;
        let bytes = unsafe { core::slice::from_raw_parts(ptr.add(off), len as usize) };
        for (i, chunk) in bytes.chunks(16).enumerate() {
            let hex: Vec<String> = chunk.iter().map(|b| format!("{b:02x}")).collect();
            println!("{:016x}: {}", base + (i * 16) as u64, hex.join(" "));
        }
        return;
    }
    let Some(addr) = args.next() else {
        eprintln!("usage: pciprobe <addr e.g. 0000--01--00.0> [--mem] [BAR:OFFSET ...]");
        std::process::exit(1);
    };
    let rest: Vec<String> = args.collect();
    let enable_mem = rest.iter().any(|a| a == "--mem");

    let path = Path::new("/scheme/pci").join(&addr);
    let mut handle = match PciFunctionHandle::connect_by_path(&path) {
        Ok(h) => h,
        Err(err) => {
            eprintln!("pciprobe: cannot open {}: {}", path.display(), err);
            std::process::exit(1);
        }
    };
    let func = handle.config().func;
    let id = &func.full_device_id;
    println!(
        "{} vendor {:04x} device {:04x} class {:02x}.{:02x}.{:02x} rev {:02x}",
        addr, id.vendor_id, id.device_id, id.class, id.subclass, id.interface, id.revision
    );
    for (i, bar) in func.bars.iter().enumerate() {
        match bar {
            PciBar::None => {}
            PciBar::Memory32 { addr, size } => println!("  BAR{i}: mem32 {addr:08x} size {size:#x}"),
            PciBar::Memory64 { addr, size } => println!("  BAR{i}: mem64 {addr:016x} size {size:#x}"),
            PciBar::Port(p) => println!("  BAR{i}: io {p:04x}"),
        }
    }

    println!("  config space:");
    for row in 0..16u16 {
        let mut line = format!("    {:02x}:", row * 16);
        for col in 0..4u16 {
            let v = unsafe { handle.read_config(row * 16 + col * 4) };
            line.push_str(&format!(" {v:08x}"));
        }
        println!("{line}");
    }

    let cmd = unsafe { handle.read_config(0x04) } & 0xffff;
    println!(
        "  command {:04x}: io={} mem={} busmaster={}",
        cmd,
        cmd & 1,
        (cmd >> 1) & 1,
        (cmd >> 2) & 1
    );
    if enable_mem && cmd & 2 == 0 {
        let reg = unsafe { handle.read_config(0x04) };
        unsafe { handle.write_config(0x04, reg | 2) };
        println!("  enabled memory space decoding");
    }

    for spec in rest.iter().filter(|a| a.contains(':')) {
        let mut parts = spec.splitn(2, ':');
        let (Some(bar), Some(off)) = (
            parts.next().and_then(|b| b.parse::<u8>().ok()),
            parts.next().and_then(parse_hex),
        ) else {
            eprintln!("  bad register spec {spec}");
            continue;
        };
        if bar > 5 || matches!(func.bars[bar as usize], PciBar::None | PciBar::Port(_)) {
            eprintln!("  BAR{bar} is not a memory BAR");
            continue;
        }
        let mapped = unsafe { handle.map_bar(bar, MemoryType::Uncacheable) };
        if off as usize + 4 > mapped.bar_size {
            eprintln!("  BAR{bar}+{off:#x} is outside the BAR");
            continue;
        }
        let v = unsafe {
            core::ptr::read_volatile(mapped.ptr.as_ptr().add(off as usize) as *const u32)
        };
        println!("  BAR{bar}+{off:#06x} = {v:08x}");
    }
}
