//! randseed: keep a random seed file across boots.
//!
//! `randseed load`   mix /var/lib/random-seed into the generator (/scheme/rand write; the generator
//!                   hashes it with its own output, so a stale or known file can never lower the
//!                   quality), then replace the file with fresh output so a seed is never used twice.
//! `randseed save`   replace the file with 64 fresh bytes from the generator (atomic: temp + rename).
//! `randseed daemon` load, then save every 10 minutes (for a service started once the root is writable).
//!
//! The seed file is mixed in but never counted as entropy: only a fresh randd seeding does that.

use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::time::Duration;

const SEED_FILE: &str = "/var/lib/random-seed";
const SEED_TMP: &str = "/var/lib/random-seed.tmp";
const SEED_LEN: usize = 64;

fn save() -> std::io::Result<()> {
    let mut buf = [0u8; SEED_LEN];
    File::open("/scheme/rand")?.read_exact(&mut buf)?;
    fs::create_dir_all("/var/lib")?;
    let mut f = OpenOptions::new().write(true).create(true).truncate(true).mode(0o600).open(SEED_TMP)?;
    f.write_all(&buf)?;
    f.sync_all()?;
    drop(f);
    fs::rename(SEED_TMP, SEED_FILE)
}

fn load() {
    match fs::read(SEED_FILE) {
        Ok(seed) if !seed.is_empty() => {
            let n = seed.len().min(512);
            match OpenOptions::new().write(true).open("/scheme/rand").and_then(|mut r| r.write_all(&seed[..n])) {
                Ok(()) => println!("randseed: mixed {n} bytes of the saved seed"),
                Err(e) => eprintln!("randseed: cannot write /scheme/rand: {e}"),
            }
        }
        Ok(_) => eprintln!("randseed: {SEED_FILE} is empty"),
        Err(e) => eprintln!("randseed: no saved seed ({e}); creating one"),
    }
    if let Err(e) = save() {
        eprintln!("randseed: cannot save the seed: {e}");
    }
}

fn main() {
    match std::env::args().nth(1).as_deref() {
        Some("load") => load(),
        Some("save") => {
            if let Err(e) = save() {
                eprintln!("randseed: save failed: {e}");
                std::process::exit(1);
            }
        }
        Some("daemon") => {
            load();
            loop {
                std::thread::sleep(Duration::from_secs(600));
                if let Err(e) = save() {
                    eprintln!("randseed: save failed: {e}");
                }
            }
        }
        _ => {
            eprintln!("usage: randseed load|save|daemon");
            std::process::exit(2);
        }
    }
}
