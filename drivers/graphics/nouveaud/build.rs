// Links drivers/graphics/lkpi/out/nvdaemon/libnouveau-lkpi.a (nvkm, the Tegra shim, the nouveau DRM layer) and out/liblkpi.a
// (LinuxKPI + the Redox backend), built by drivers/graphics/lkpi/build.sh and build-nvdaemon.sh with the cross GCC.
// Set LKPI_OUT to use another lkpi out directory.
use std::path::PathBuf;

fn main() {
    let out = match std::env::var("LKPI_OUT") {
        Ok(d) => PathBuf::from(d),
        Err(_) => PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap()).join("../lkpi/out"),
    };
    for (dir, lib, file) in [(out.join("nvdaemon"), "nouveau-lkpi", "libnouveau-lkpi.a"), (out.clone(), "lkpi", "liblkpi.a")] {
        let path = dir.join(file);
        if !path.exists() {
            panic!("{} is missing: run drivers/graphics/lkpi/build.sh and build-nvdaemon.sh first", path.display());
        }
        println!("cargo:rustc-link-search=native={}", dir.display());
        println!("cargo:rustc-link-lib=static={lib}");
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-env-changed=LKPI_OUT");
}
