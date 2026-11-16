//! ARM PrimeCell PL061 GPIO controller, used for `gpio-keys` buttons.
//!
//! Started by hwd for an `arm,pl061` devicetree node. Finds the `gpio-keys`
//! entries whose `gpios` point at this controller, makes those lines
//! rising-edge interrupts, and on KEY_POWER (116) shuts Redox down. On QEMU
//! virt, `system_powerdown` (monitor) pulses line 3, so the VM powers off
//! cleanly instead of being killed.
//!
//! Register layout from the ARM PrimeCell GPIO (PL061) Technical Reference
//! Manual (DDI 0190).

use std::io::{Read, Write};
use std::process::Command;
use std::ptr;

use dt_interface::{DtDevice, Tree};

const GPIODIR: usize = 0x400;
const GPIOIS: usize = 0x404; // 0 = edge
const GPIOIBE: usize = 0x408; // 0 = single edge
const GPIOIEV: usize = 0x40C; // 1 = rising edge
const GPIOIE: usize = 0x410;
const GPIOMIS: usize = 0x418;
const GPIOIC: usize = 0x41C;

const KEY_POWER: u32 = 116;

struct Pl061(*mut u8);

impl Pl061 {
    fn read(&self, reg: usize) -> u32 {
        unsafe { ptr::read_volatile(self.0.add(reg) as *const u32) }
    }
    fn write(&self, reg: usize, value: u32) {
        unsafe { ptr::write_volatile(self.0.add(reg) as *mut u32, value) }
    }
    fn modify(&self, reg: usize, set: u32, clear: u32) {
        self.write(reg, (self.read(reg) & !clear) | set);
    }
}

struct Key {
    line: u32,
    code: u32,
    label: String,
}

/// gpio-keys children whose `gpios = <&this line flags>` point at `phandle`.
fn keys_for(tree: &Tree, phandle: u32) -> Vec<Key> {
    let mut keys = Vec::new();
    for node in 0..tree.nodes.len() {
        if !tree.strings(node, "compatible").contains(&"gpio-keys") {
            continue;
        }
        for &child in &tree.nodes[node].children {
            let Some(gpios) = tree.prop(child, "gpios") else { continue };
            let cell = |i: usize| -> Option<u32> {
                Some(u32::from_be_bytes(gpios.get(i * 4..i * 4 + 4)?.try_into().ok()?))
            };
            if cell(0) != Some(phandle) {
                continue;
            }
            let (Some(line), Some(code)) = (cell(1), tree.prop_u32(child, "linux,code")) else {
                continue;
            };
            let label = tree.strings(child, "label").first().copied().unwrap_or("").to_string();
            keys.push(Key { line, code, label });
        }
    }
    keys
}

fn power_off() {
    log::info!("pl061d: power key: shutting down");
    match Command::new("shutdown").status() {
        Ok(status) if status.success() => {}
        other => {
            log::warn!("pl061d: shutdown command: {other:?}; asking the kernel directly");
            if let Ok(mut f) = std::fs::OpenOptions::new().write(true).open("/scheme/sys/kstop") {
                let _ = f.write_all(b"shutdown");
            }
        }
    }
}

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging("misc", "gpio", "pl061d", common::output_level(), common::file_level());

    let device = DtDevice::from_env().expect("pl061d: not started by hwd (no HWD_DT_PATH)");
    let dtb = dt_interface::read_dtb().expect("pl061d: no devicetree");
    let tree = Tree::parse(&dtb).expect("pl061d: bad devicetree");
    let node = tree.find_path(&device.path).expect("pl061d: own node not found");
    let phandle = tree.prop_u32(node, "phandle");
    let keys = phandle.map(|p| keys_for(&tree, p)).unwrap_or_default();
    if keys.is_empty() {
        log::info!("pl061d: {}: no gpio-keys on this controller", device.path);
        daemon.ready();
        std::process::exit(0);
    }

    let gpio = Pl061(unsafe { device.map_reg(0) }.expect("pl061d: map registers"));
    let mut irq = device.open_irq(0).expect("pl061d: irq");

    let mut mask = 0u32;
    for key in &keys {
        log::info!("pl061d: line {} = key {} ({})", key.line, key.code, key.label);
        mask |= 1 << key.line;
    }
    gpio.modify(GPIODIR, 0, mask); // inputs
    gpio.modify(GPIOIS, 0, mask); // edge triggered
    gpio.modify(GPIOIBE, 0, mask); // one edge
    gpio.modify(GPIOIEV, mask, 0); // rising
    gpio.write(GPIOIC, mask);
    gpio.modify(GPIOIE, mask, 0);

    // IRQ file reads don't block: sleep on an event queue between them.
    let queue = event::RawEventQueue::new().expect("pl061d: event queue");
    {
        use std::os::fd::AsRawFd;
        queue
            .subscribe(irq.as_raw_fd() as usize, 0, event::EventFlags::READ)
            .expect("pl061d: subscribe irq");
    }

    daemon.ready();

    loop {
        let mut count = [0u8; 8];
        if irq.read(&mut count).unwrap_or(0) == 0 {
            let _ = queue.next_event();
            continue;
        }
        let pending = gpio.read(GPIOMIS) & mask;
        gpio.write(GPIOIC, pending);
        // Unmask the line in the interrupt controller again.
        let _ = irq.write(&count);
        for key in &keys {
            if pending & (1 << key.line) != 0 {
                log::info!("pl061d: key {} ({})", key.code, key.label);
                if key.code == KEY_POWER {
                    power_off();
                }
            }
        }
    }
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
