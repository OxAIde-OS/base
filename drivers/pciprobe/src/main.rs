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

fn main() {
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
