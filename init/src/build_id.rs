//! Boot summary of the build IDs (OxAIde-OS/base#44): which image, kernel, initfs, rootfs and bootloader are
//! running, which boot slot, how many local overrides, and a loud MISMATCH when the parts do not belong together.
//!
//! Sources: kernel /scheme/sys/build_id, initfs /scheme/initfs/etc/build-id (stamped by the initfs's own build),
//! rootfs /etc/build-id + /etc/build-info (written by the image build), bootloader BOOT_BL_ID and slot
//! BOOT_TRY_DIAG from /scheme/sys/env, drift /etc/build-info.local. Written to /etc/build-id.boot too.

use std::fs;

fn read(path: &str) -> Option<String> {
    fs::read_to_string(path)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
}

/// Value of `key` in a "key value" line file (/etc/build-info) or "KEY=value" env text.
fn field(text: &str, key: &str, sep: char) -> Option<String> {
    text.lines().find_map(|l| {
        let (k, v) = l.split_once(sep)?;
        (k.trim() == key).then(|| v.trim().to_owned()).filter(|v| !v.is_empty())
    })
}

pub fn report() {
    let kernel = read("/scheme/sys/build_id");
    let initfs = read("/scheme/initfs/etc/build-id");
    let rootfs = read("/etc/build-id");
    let info = fs::read_to_string("/etc/build-info").unwrap_or_default();
    let env = fs::read_to_string("/scheme/sys/env").unwrap_or_default();
    let boot_bl = field(&env, "BOOT_BL_ID", '=');
    let try_diag = field(&env, "BOOT_TRY_DIAG", '=');
    let overrides = fs::read_to_string("/etc/build-info.local")
        .map(|s| {
            s.lines()
                .filter(|l| !l.trim().is_empty() && !l.starts_with('#'))
                .count()
        })
        .unwrap_or(0);

    let slot_try = try_diag.as_deref().is_some_and(|d| d.contains("active=1"));
    let slot = match (&try_diag, slot_try) {
        (Some(d), true) => format!("try ({d})"),
        (Some(d), false) => format!("default ({d})"),
        (None, _) => "default".to_owned(),
    };

    // What the image build recorded about the parts it was assembled from.
    let rec_kernel = field(&info, "kernel-id", ' ');
    let rec_initfs = field(&info, "initfs-id", ' ');
    let mut rec_bl = field(&info, "bootloader-id", ' ');
    // The bootloader recipe builds several files (bootloader.efi, bootloader-live.efi and on x86 also the two BIOS
    // ones), each with its own build id: a live-ISO or BIOS boot runs one of the others.
    for key in ["bootloader-live-id", "bootloader-bios-id", "bootloader-live-bios-id"] {
        if boot_bl.is_some() && boot_bl == field(&info, key, ' ') {
            rec_bl = boot_bl.clone();
        }
    }
    let rec_image = field(&info, "image", ' ');

    let mut diffs: Vec<String> = Vec::new();
    let mut check = |what: &str, running: &Option<String>, recorded: &Option<String>| {
        if let (Some(r), Some(e)) = (running, recorded) {
            if r != e {
                diffs.push(format!("{what} running {r} but the rootfs was built with {e}"));
            }
        } else if recorded.is_some() && running.is_none() {
            diffs.push(format!("{what} id not found"));
        }
    };
    check("kernel", &kernel, &rec_kernel);
    check("initfs", &initfs, &rec_initfs);
    check("bootloader", &boot_bl, &rec_bl);
    if rootfs.is_none() {
        diffs.push("rootfs /etc/build-id missing".to_owned());
    } else if rec_image.is_some() && rec_image != rootfs {
        diffs.push("rootfs /etc/build-id differs from /etc/build-info".to_owned());
    }

    let q = |o: &Option<String>| o.clone().unwrap_or_else(|| "?".to_owned());
    let mut line = format!(
        "build: image {} kernel {} initfs {} rootfs {} bootloader {} slot {}",
        q(&rec_image),
        q(&kernel),
        q(&initfs),
        q(&rootfs),
        q(&boot_bl),
        slot
    );
    if overrides > 0 {
        line.push_str(&format!(" +{overrides} local overrides"));
    }
    // A try-slot boot runs a kernel/initfs that differ from the image on purpose: list, do not shout.
    if !diffs.is_empty() {
        if slot_try {
            line.push_str(&format!(" (try slot differs: {})", diffs.join("; ")));
        } else {
            line.push_str(&format!(" *** MISMATCH *** {}", diffs.join("; ")));
        }
    }
    eprintln!("{line}");
    if diffs.is_empty() || slot_try {
        // nothing to warn about
    } else {
        eprintln!("init: *** BUILD MISMATCH: this boot mixes parts of different builds, results are not valid ***");
    }
    let _ = fs::write("/etc/build-id.boot", format!("{line}\n"));
}
