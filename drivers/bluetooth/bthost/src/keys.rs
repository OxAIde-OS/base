//! Stored BR/EDR link keys: /etc/bluetooth/link_keys, mode 600.
//!
//! One line per bonded device: `ADDR KEY TYPE NAME`. Keys are secrets like
//! the Wi-Fi PMK: never logged or printed.

use std::collections::BTreeMap;
use std::fs;
use std::io::Write;

use crate::hci::BdAddr;

pub const DIR: &str = "/etc/bluetooth";
pub const LINK_KEYS: &str = "/etc/bluetooth/link_keys";

#[derive(Clone)]
pub struct LinkKey {
    pub key: [u8; 16],
    pub kind: u8,
    pub name: String,
}

pub struct KeyStore {
    path: String,
    keys: BTreeMap<BdAddr, LinkKey>,
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn unhex(s: &str) -> Option<Vec<u8>> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok()).collect()
}

impl KeyStore {
    pub fn load(path: &str) -> Self {
        let mut keys = BTreeMap::new();
        if let Ok(text) = fs::read_to_string(path) {
            for line in text.lines() {
                let mut it = line.splitn(4, ' ');
                let (Some(a), Some(k), Some(t)) = (it.next(), it.next(), it.next()) else { continue };
                let (Some(addr), Some(key)) = (BdAddr::parse(a), unhex(k)) else { continue };
                let Ok(key) = <[u8; 16]>::try_from(key.as_slice()) else { continue };
                let kind = t.parse().unwrap_or(0);
                keys.insert(addr, LinkKey { key, kind, name: it.next().unwrap_or("").to_string() });
            }
        }
        KeyStore { path: path.to_string(), keys }
    }

    pub fn get(&self, addr: &BdAddr) -> Option<&LinkKey> {
        self.keys.get(addr)
    }

    pub fn bonded(&self) -> impl Iterator<Item = (&BdAddr, &LinkKey)> {
        self.keys.iter()
    }

    pub fn insert(&mut self, addr: BdAddr, key: LinkKey) {
        self.keys.insert(addr, key);
        self.save();
    }

    pub fn set_name(&mut self, addr: &BdAddr, name: &str) {
        if let Some(k) = self.keys.get_mut(addr) {
            if k.name != name {
                k.name = name.replace('\n', " ");
                self.save();
            }
        }
    }

    pub fn remove(&mut self, addr: &BdAddr) -> bool {
        let had = self.keys.remove(addr).is_some();
        if had {
            self.save();
        }
        had
    }

    fn save(&self) {
        let mut out = String::new();
        for (a, k) in &self.keys {
            out.push_str(&format!("{} {} {} {}\n", a.full(), hex(&k.key), k.kind, k.name));
        }
        let _ = fs::create_dir_all(DIR);
        let tmp = format!("{}.new", self.path);
        let r = (|| -> std::io::Result<()> {
            let mut f = fs::OpenOptions::new().write(true).create(true).truncate(true).open(&tmp)?;
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                f.set_permissions(fs::Permissions::from_mode(0o600))?;
            }
            f.write_all(out.as_bytes())?;
            f.sync_all()?;
            fs::rename(&tmp, &self.path)
        })();
        if let Err(e) = r {
            log::error!("bthost: saving link keys: {e}");
        }
    }
}
