//! xusbprobe: command-line front end of the Tegra194 XUSB bring-up code (see lib.rs).
use dt_interface::Tree;
use xusbprobe::*;

fn main() {
    common::init();
    let mode = std::env::args().nth(1).unwrap_or_else(|| "info".into());
    let run = || -> Result<(), String> {
        let dtb = dt_interface::read_dtb().map_err(|e| format!("devicetree: {e}"))?;
        let tree = Tree::parse(&dtb).map_err(|e| format!("devicetree: {e}"))?;
        let f = facts(&tree)?;
        info(&tree, &f)?;
        if mode == "info" {
            return Ok(());
        }
        if mode == "off" {
            return off(&f);
        }
        power(&f)?;
        println!("note: pg/14 and pg/16 stay ON (and the padctl reset deasserted) until `xusbprobe off` or a reset");
        let m = unsafe { map(f.padctl_reg, f.padctl_size)? };
        dump_padctl(&m);
        if mode == "fpci" || mode == "fw" {
            if mode == "fw" {
                let c = read_calib(&f)?;
                pads(&m, &f, &tree, &c)?;
            }
            clocks_on(&f)?;
            let fp = fpci_config(&f)?;
            let _ = xhci_regs(&f)?;
            if mode == "fw" {
                let path = std::env::args().nth(2).unwrap_or_else(|| "/usr/lib/firmware/nvidia/tegra194/xusb.bin".into());
                falcon_load(&f, &fp, &path)?;
            }
        }
        if mode == "pads" {
            let c = read_calib(&f)?;
            pads(&m, &f, &tree, &c)?;
            println!("after stage 2:");
            dump_padctl(&m);
        }
        Ok(())
    };
    match run() {
        Ok(()) => println!("xusbprobe {mode}: done"),
        Err(e) => {
            eprintln!("xusbprobe {mode}: FAILED: {e}");
            std::process::exit(1);
        }
    }
}
