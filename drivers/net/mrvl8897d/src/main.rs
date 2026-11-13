//! Marvell 88W8897 PCIe Wi-Fi (Surface Pro 3). Work in progress.
//!
//! Milestone 1: download the firmware and see it report ready.
//!
//! `mrvl8897d [--addr 0000--01--00.0] [--fw /usr/lib/firmware/mrvl/pcie8897_uapsta.bin] [--status]`
//!
//! The firmware command layer will come from NXP's BSD-3 MLAN; the PCIe
//! transport here is our own. No GPL sources are used (see
//! docs/SP3-WIFI-GPU.md in the redox fork).

mod dhcptest;
mod fw;
mod mlan;
mod regs;
mod serve;

use std::path::Path;
use std::ptr::NonNull;

use common::MemoryType;
use pcid_interface::{PciBar, PciFunctionHandle};

/// The register BAR (BAR2 on the 8897).
pub struct Bar {
    ptr: NonNull<u8>,
    len: usize,
}

impl Bar {
    pub fn read(&self, off: usize) -> u32 {
        assert!(off + 4 <= self.len);
        unsafe { core::ptr::read_volatile(self.ptr.as_ptr().add(off) as *const u32) }
    }
    pub fn write(&self, off: usize, v: u32) {
        assert!(off + 4 <= self.len);
        unsafe { core::ptr::write_volatile(self.ptr.as_ptr().add(off) as *mut u32, v) }
    }
}

const REG_BAR: u8 = 2;

fn main() {
    common::init();
    let mut addr = String::from("0000--01--00.0");
    let mut fw_path = String::from("/usr/lib/firmware/mrvl/pcie8897_uapsta.bin");
    let mut status_only = false;
    let mut run_mlan = false;
    let mut run_scan = false;
    let mut connect_files: Option<(String, String)> = None;
    let mut dhcp_test = false;
    // MLAN downloads the firmware by default: after src/fw.rs's download
    // the firmware ran commands and RX but never consumed TX descriptors.
    let mut mlan_fw = true;
    let mut serve = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--addr" => addr = args.next().expect("--addr needs a value"),
            "--fw" => fw_path = args.next().expect("--fw needs a value"),
            "--status" => status_only = true,
            "--mlan" => run_mlan = true,
            "--connect" => {
                // --connect SSID_FILE PMK_FILE (PMK: 64 hex digits)
                let ssid = args.next().expect("--connect SSID_FILE PMK_FILE");
                let pmk = args.next().expect("--connect SSID_FILE PMK_FILE");
                if !Path::new(&ssid).exists() || !Path::new(&pmk).exists() {
                    // Started at boot without a configured network.
                    println!("mrvl8897d: no Wi-Fi network configured ({ssid}, {pmk}); exiting");
                    return;
                }
                connect_files = Some((ssid, pmk));
                run_mlan = true;
                run_scan = true;
            }
            "--dhcp-test" => dhcp_test = true,
            // After connecting, serve the link as network.wlan0.
            "--daemon" => serve = true,
            // Test a running daemon through its scheme, then exit.
            "--scheme-test" => {
                match serve::scheme_test("wlan0") {
                    Ok(m) => println!("mrvl8897d: {m}"),
                    Err(m) => {
                        eprintln!("mrvl8897d: {m}");
                        std::process::exit(1);
                    }
                }
                return;
            }
            "--mlan-fw" => mlan_fw = true,
            // Use our own downloader (src/fw.rs); TX does not work after it.
            "--own-fw" => mlan_fw = false,
            "--scan" => {
                run_mlan = true;
                run_scan = true;
            }
            other => {
                eprintln!("mrvl8897d: unknown argument {other}");
                std::process::exit(2);
            }
        }
    }

    let mut handle = match PciFunctionHandle::connect_by_path(&Path::new("/scheme/pci").join(&addr)) {
        Ok(h) => h,
        Err(err) => {
            eprintln!("mrvl8897d: cannot open PCI device {addr}: {err}");
            std::process::exit(1);
        }
    };
    let func = handle.config().func;
    let id = &func.full_device_id;
    if (id.vendor_id, id.device_id) != (0x11ab, 0x2b38) {
        eprintln!(
            "mrvl8897d: {addr} is {:04x}:{:04x}, not a Marvell 88W8897",
            id.vendor_id, id.device_id
        );
        std::process::exit(1);
    }
    if matches!(func.bars[REG_BAR as usize], PciBar::None | PciBar::Port(_)) {
        eprintln!("mrvl8897d: BAR{REG_BAR} is not a memory BAR");
        std::process::exit(1);
    }
    let cmd = unsafe { handle.read_config(0x04) };
    if cmd & 0x6 != 0x6 {
        // Memory decoding and bus mastering (needed for the firmware DMA).
        unsafe { handle.write_config(0x04, cmd | 0x6) };
        println!("mrvl8897d: enabled memory space and bus mastering");
    }
    let mapped = unsafe { handle.map_bar(REG_BAR, MemoryType::Uncacheable) };
    let bar = Bar {
        ptr: mapped.ptr,
        len: mapped.bar_size,
    };

    let fw_status = bar.read(regs::SCRATCH3_FW_STATUS);
    println!(
        "mrvl8897d: {addr}: firmware status {fw_status:#010x}, block request {:#x}, cpu int status {:#x}",
        bar.read(regs::SCRATCH2_BLOCK_REQ),
        bar.read(regs::CPU_INT_STATUS)
    );
    if status_only {
        return;
    }
    let image = match std::fs::read(&fw_path) {
        Ok(img) => img,
        Err(err) => {
            eprintln!("mrvl8897d: cannot read firmware {fw_path}: {err}");
            std::process::exit(1);
        }
    };
    if run_mlan && fw::firmware_running(&bar) {
        // A second driver session on running firmware gets commands and RX
        // but no TX, and neither FUNC_SHUTDOWN nor the CPU reset doorbell
        // restarts the firmware: restarting the driver needs a reboot.
        println!("mrvl8897d: firmware left running by an earlier session; TX will not work until reboot");
    }
    if fw::firmware_running(&bar) {
        println!("mrvl8897d: firmware already running");
    } else if mlan_fw && (run_mlan || status_only) {
        println!("mrvl8897d: leaving the firmware download to MLAN");
    } else {
        println!("mrvl8897d: downloading {} ({} bytes)", fw_path, image.len());
        match fw::download(&bar, &image, &mut |m| println!("mrvl8897d: {m}")) {
            Ok(s) => println!(
                "mrvl8897d: firmware ready: {} bytes in {} blocks ({} CRC retries), {:?}",
                s.bytes, s.blocks, s.retries, s.elapsed
            ),
            Err(err) => {
                eprintln!(
                    "mrvl8897d: firmware download failed: {err:?} (firmware status now {:#010x})",
                    bar.read(regs::SCRATCH3_FW_STATUS)
                );
                std::process::exit(1);
            }
        }
    }
    if !run_mlan {
        return;
    }

    let arena = match mlan::Arena::new() {
        Ok(a) => a,
        Err(err) => {
            eprintln!("mrvl8897d: {err}");
            std::process::exit(1);
        }
    };
    println!("mrvl8897d: DMA arena at {:#x}", arena.phys_base());
    let ctx: &'static mlan::Ctx = Box::leak(Box::new(mlan::Ctx {
        bar,
        arena: std::sync::Mutex::new(arena),
        rx: std::sync::Mutex::new(std::collections::VecDeque::new()),
    }));
    let mut our_mac = [0u8; 6];
    match mlan::init(ctx, &image, std::time::Duration::from_secs(20)) {
        Ok((rel, mac)) => println!(
            "mrvl8897d: MLAN up: firmware release {:#010x}, MAC {}",
            rel,
            {
                our_mac = mac;
                mac.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":")
            }
        ),
        Err(err) => {
            eprintln!("mrvl8897d: {err}");
            std::process::exit(1);
        }
    }
    if run_scan {
        match mlan::scan() {
            Ok(n) => println!("mrvl8897d: scan found {n} networks"),
            Err(err) => {
                eprintln!("mrvl8897d: {err}");
                std::process::exit(1);
            }
        }
    }
    if let Some((ssid_file, pmk_file)) = connect_files {
        let ssid = std::fs::read(&ssid_file).expect("cannot read SSID file");
        let ssid: Vec<u8> = ssid.strip_suffix(b"\n").unwrap_or(&ssid).to_vec();
        let hex = std::fs::read_to_string(&pmk_file).expect("cannot read PMK file");
        let hex = hex.trim();
        let mut pmk = [0u8; 32];
        if hex.len() != 64
            || (0..32).any(|i| {
                u8::from_str_radix(&hex[2 * i..2 * i + 2], 16)
                    .map(|b| pmk[i] = b)
                    .is_err()
            })
        {
            eprintln!("mrvl8897d: PMK file must hold 64 hex digits");
            std::process::exit(1);
        }
        // The AP can be missing from a scan right after boot (seen on the SP3:
        // four attempts, "not in scan list", no network for the whole boot).
        // When serving, keep trying for a while before giving up.
        let rounds = if serve { 6 } else { 1 };
        let mut r = mlan::connect(&ssid, &pmk);
        for round in 2..=rounds {
            match r {
                Err(ref err) => {
                    eprintln!("mrvl8897d: {err}; retrying in 10 s (round {round}/{rounds})");
                    std::thread::sleep(std::time::Duration::from_secs(10));
                    r = mlan::connect(&ssid, &pmk);
                }
                _ => break,
            }
        }
        pmk.fill(0);
        match r {
            Ok(2) => {
                println!("mrvl8897d: connected, WPA2 keys installed");
                if dhcp_test {
                    let r = dhcptest::run(ctx, our_mac);
                    mlan::disconnect();
                    mlan::shutdown();
                    match r {
                        Ok(msg) => println!("mrvl8897d: {msg}"),
                        Err(msg) => {
                            eprintln!("mrvl8897d: data path test failed: {msg}");
                            std::process::exit(1);
                        }
                    }
                } else if serve {
                    // Detach from the shell, then serve until killed.
                    daemon::Daemon::new_unsupervised(move |d| {
                        serve::run(d, &mut handle, ctx, our_mac, "wlan0")
                    });
                } else {
                    mlan::disconnect();
                }
            }
            Ok(n) => println!("mrvl8897d: associated but keys not confirmed (state {n})"),
            Err(err) => {
                eprintln!("mrvl8897d: {err}");
                std::process::exit(1);
            }
        }
    }
}
