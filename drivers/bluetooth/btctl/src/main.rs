//! btctl: send one command to the Bluetooth daemon and print the answer.
//!
//!   btctl status | list | scan [SECS] | le-scan [SECS]
//!   btctl pair ADDR | connect ADDR | le-connect ADDR [random]
//!   btctl disconnect ADDR | forget ADDR | discoverable on|off
//!   btctl a2dp ADDR   (stream /scheme/bluetooth/audio to an A2DP sink)

use std::fs::OpenOptions;
use std::io::{Read, Write};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args[0] == "-h" || args[0] == "--help" {
        eprintln!("usage: btctl status | list | scan [SECS] | le-scan [SECS] | pair ADDR | connect ADDR");
        eprintln!("             le-connect ADDR [random] | disconnect ADDR | forget ADDR | discoverable on|off | a2dp ADDR");
        std::process::exit(2);
    }
    let path = format!("/scheme/{}/ctl", std::env::var("BTCTL_SCHEME").unwrap_or_else(|_| "bluetooth".into()));
    let mut f = match OpenOptions::new().read(true).write(true).open(&path) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("btctl: {path}: {e} (is btusbd running?)");
            std::process::exit(1);
        }
    };
    if let Err(e) = f.write_all(args.join(" ").as_bytes()) {
        eprintln!("btctl: {e}");
        std::process::exit(1);
    }
    let mut out = String::new();
    let _ = f.read_to_string(&mut out);
    print!("{out}");
    if out.starts_with("error") {
        std::process::exit(1);
    }
}
