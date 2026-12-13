//! Try-boot for libc.so (slettela/redox#20). libc.so is the dynamic loader of every program on the root
//! filesystem, so a bad one makes the system unreachable (even sshd). This runs in the static initfs right after
//! the root filesystem is mounted and before any root-fs program starts:
//!
//!   libc.so.trying present  -> the last try boot was never marked good: restore libc.so.prev as libc.so
//!                              (the bad one is kept as libc.so.bad).
//!   libc.so.try present     -> swap it in for this boot: libc.so -> libc.so.prev, libc.so.try -> libc.so, and
//!                              leave libc.so.trying. A late root-fs service (sp3-libc-good) deletes
//!                              libc.so.trying once the system proved usable; that keeps the new libc.
//!   libc.so missing         -> a swap was interrupted: put libc.so.prev (else libc.so.try) back.
//!
//! Only renames inside one directory (atomic, no copying of the 4 MB file on the SD).

use std::{
    fs,
    io::{Read, Write},
    path::{Path, PathBuf},
};

fn log(root: &Path, msg: &str) {
    eprintln!("libc-try: {msg}");
    if let Ok(mut f) = fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(root.join("var/log/boot-promote.log"))
    {
        let _ = writeln!(f, "libc-try: {msg}");
    }
}

fn is_elf(p: &Path) -> bool {
    let mut magic = [0u8; 4];
    fs::File::open(p)
        .and_then(|mut f| f.read_exact(&mut magic))
        .map(|_| &magic == b"\x7fELF")
        .unwrap_or(false)
        && fs::metadata(p).map(|m| m.len() > 100_000).unwrap_or(false)
}

fn main() {
    let root = PathBuf::from(std::env::var("LIBC_TRY_ROOT").unwrap_or_else(|_| "/scheme/file".into()));
    let lib = root.join("usr/lib");
    let (cur, try_, prev, trying, bad) = (
        lib.join("libc.so"),
        lib.join("libc.so.try"),
        lib.join("libc.so.prev"),
        lib.join("libc.so.trying"),
        lib.join("libc.so.bad"),
    );
    let ren = |a: &Path, b: &Path| -> bool {
        match fs::rename(a, b) {
            Ok(()) => true,
            Err(e) => {
                log(&root, &format!("rename {} -> {} failed: {e}", a.display(), b.display()));
                false
            }
        }
    };

    // An interrupted swap left no libc.so.
    if !cur.exists() {
        if prev.exists() {
            log(&root, "libc.so missing: restoring libc.so.prev");
            ren(&prev, &cur);
            let _ = fs::remove_file(&trying);
        } else if try_.exists() {
            log(&root, "libc.so missing: using libc.so.try");
            ren(&try_, &cur);
        } else {
            log(&root, "libc.so missing and nothing to restore from");
        }
        return;
    }

    if trying.exists() {
        // The try boot never got its good mark.
        if prev.exists() {
            log(&root, "previous try boot was not marked good: rolling back to libc.so.prev");
            let _ = fs::remove_file(&bad);
            if ren(&cur, &bad) && !ren(&prev, &cur) {
                // keep a loader at all costs
                ren(&bad, &cur);
            }
        } else {
            log(&root, "stale libc.so.trying without libc.so.prev: leaving libc.so alone");
        }
        let _ = fs::remove_file(&trying);
        return;
    }

    if try_.exists() {
        if !is_elf(&try_) {
            log(&root, "libc.so.try is not a plausible ELF: ignored (renamed libc.so.try.invalid)");
            ren(&try_, &lib.join("libc.so.try.invalid"));
            return;
        }
        let _ = fs::remove_file(&prev);
        if !ren(&cur, &prev) {
            return;
        }
        if !ren(&try_, &cur) {
            ren(&prev, &cur);
            return;
        }
        let _ = fs::write(&trying, b"try boot, not yet marked good\n");
        log(&root, "booting libc.so.try (old libc kept as libc.so.prev; marked good by sp3-libc-good)");
    }
}
