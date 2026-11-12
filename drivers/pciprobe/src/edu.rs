//! `pciprobe --edu-irq ADDR`: test the kernel's `/scheme/irq/gsi-N` routing with
//! QEMU's `edu` device (`-device edu`), which raises a level-triggered INTx on request.
//!
//! edu registers (BAR0): 0x24 interrupt status, 0x60 raise (OR into status, asserts
//! INTx), 0x64 acknowledge (clear bits, deasserts when status is 0).

use std::fs::File;
use std::io::{Read, Write};
use std::path::Path;
use std::time::{Duration, Instant};

use common::MemoryType;
use pcid_interface::PciFunctionHandle;

struct Edu(*mut u32);
impl Edu {
    fn read(&self, off: usize) -> u32 {
        unsafe { self.0.add(off / 4).read_volatile() }
    }
    fn write(&self, off: usize, v: u32) {
        unsafe { self.0.add(off / 4).write_volatile(v) }
    }
}

fn pending(f: &mut File) -> Option<usize> {
    let mut buf = [0u8; 8];
    match f.read(&mut buf) {
        Ok(8) => Some(usize::from_ne_bytes(buf)),
        _ => None,
    }
}

/// Wait up to `ms` for any of the GSI handles to report an interrupt.
fn wait_any(fds: &mut [(u32, File)], ms: u64) -> Option<(usize, usize)> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(ms) {
        for (i, (_, f)) in fds.iter_mut().enumerate() {
            if let Some(count) = pending(f) {
                return Some((i, count));
            }
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    None
}

pub fn run(addr: &str) -> Result<(), String> {
    let mut handle = PciFunctionHandle::connect_by_path(&Path::new("/scheme/pci").join(addr))
        .map_err(|e| format!("cannot open {addr}: {e}"))?;
    let id = handle.config().func.full_device_id;
    if (id.vendor_id, id.device_id) != (0x1234, 0x11e8) {
        return Err(format!("{addr} is {:04x}:{:04x}, not edu", id.vendor_id, id.device_id));
    }
    // Memory decoding on, INTx not disabled (command bit 10).
    let cmd = unsafe { handle.read_config(0x04) };
    unsafe { handle.write_config(0x04, (cmd | 0x2) & !(1 << 10)) };
    let bar = unsafe { handle.map_bar(0, MemoryType::Uncacheable) };
    let edu = Edu(bar.ptr.as_ptr() as *mut u32);
    println!("edu: id {:#010x}, interrupt pin {}", edu.read(0), unsafe { handle.read_config(0x3c) } >> 8 & 0xff);

    // q35 routes PCI INTx to GSI 16-23 (level, active high in QEMU's tables).
    let mut fds = Vec::new();
    for gsi in 16..24 {
        match File::options().read(true).write(true).open(format!("/scheme/irq/gsi-{gsi}?level,high")) {
            Ok(f) => fds.push((gsi, f)),
            Err(e) => println!("edu: open gsi-{gsi}: {e}"),
        }
    }
    if fds.is_empty() {
        return Err("no GSI could be opened".into());
    }
    if let Some((i, c)) = wait_any(&mut fds, 50) {
        return Err(format!("gsi-{} fired before the device was asked to (count {c})", fds[i].0));
    }

    // 1. Raise: exactly one GSI should report it.
    edu.write(0x60, 1);
    let (i, count) = wait_any(&mut fds, 1000).ok_or("no interrupt within 1 s of raising")?;
    let gsi = fds[i].0;
    println!("edu: interrupt on gsi-{gsi}, count {count}, status {:#x}", edu.read(0x24));

    // 2. Still asserted by the device but masked: the count must not move.
    std::thread::sleep(Duration::from_millis(100));
    let f = &mut fds[i].1;
    let again = pending(f);
    if again != Some(count) {
        return Err(format!("count moved while masked: {count} -> {again:?} (line not masked?)"));
    }
    println!("edu: line held masked while asserted (count stays {count})");

    // 3. Service the device, acknowledge: unmasked, no new interrupt.
    edu.write(0x64, edu.read(0x24));
    f.write_all(&count.to_ne_bytes()).map_err(|e| format!("ack: {e}"))?;
    std::thread::sleep(Duration::from_millis(100));
    if let Some(c) = pending(f) {
        return Err(format!("interrupt after ack with the device quiet (count {c})"));
    }

    // 4. Raise again: the unmasked line must fire once more.
    edu.write(0x60, 2);
    let start = Instant::now();
    let c2 = loop {
        if let Some(c) = pending(f) {
            break c;
        }
        if start.elapsed() > Duration::from_secs(1) {
            return Err("second raise not delivered (line left masked?)".into());
        }
        std::thread::sleep(Duration::from_millis(1));
    };
    edu.write(0x64, edu.read(0x24));
    f.write_all(&c2.to_ne_bytes()).map_err(|e| format!("ack: {e}"))?;
    println!("edu: second interrupt delivered after ack (count {c2})");
    println!("EDU-IRQ PASS gsi-{gsi}");
    Ok(())
}
