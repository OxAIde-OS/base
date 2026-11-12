// Links drivers/graphics/lkpi/out/liblkpi.a (LinuxKPI, drm, i915 and the
// Redox backend), built by drivers/graphics/lkpi/build.sh with the cross
// GCC. Set LKPI_OUT to use another build directory.
use std::path::PathBuf;

fn main() {
    let dir = match std::env::var("LKPI_OUT") {
        Ok(d) => PathBuf::from(d),
        Err(_) => PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap()).join("../lkpi/out"),
    };
    let lib = dir.join("liblkpi.a");
    if !lib.exists() {
        panic!(
            "{} is missing: run drivers/graphics/lkpi/fetch-vendor.sh and build.sh first",
            lib.display()
        );
    }
    println!("cargo:rustc-link-search=native={}", dir.display());
    println!("cargo:rustc-link-lib=static=lkpi");
    println!("cargo:rerun-if-changed={}", lib.display());
    println!("cargo:rerun-if-env-changed=LKPI_OUT");
}
