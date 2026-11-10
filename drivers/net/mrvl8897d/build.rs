//! Compile NXP's MLAN (BSD-3, see mlan/PROVENANCE.md) for the 88W8897 over
//! PCIe, station mode only.

fn main() {
    println!("cargo:rerun-if-changed=shim/redox_moal.c");
    let skip = [
        "mlan_sdio.c",   // SDIO bus, not used
        "mlan_usb.c",    // USB bus, not used
        "mlan_module.c", // Linux module glue
        "mlan_uap_cmdevent.c",
        "mlan_uap_ioctl.c",
        "mlan_uap_txrx.c",
    ];
    let mut build = cc::Build::new();
    for entry in std::fs::read_dir("mlan").unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_str().unwrap().to_owned();
        if name.ends_with(".c") && !skip.contains(&name.as_str()) {
            println!("cargo:rerun-if-changed={}", path.display());
            build.file(&path);
        }
    }
    build
        .file("shim/redox_moal.c")
        .include("mlan")
        .define("DEBUG_LEVEL1", None)
        .define("PCIE", None)
        .define("PCIE8897", None)
        .define("STA_SUPPORT", None)
        .define("MLAN_64BIT", None)
        .warnings(false)
        .flag_if_supported("-fno-strict-aliasing")
        .compile("mlan");
}
