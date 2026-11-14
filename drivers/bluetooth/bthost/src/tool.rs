//! One-shot test commands on the classic host (btusbd --classic ...).
//!
//! Inquiry prints counts and RSSI only, plus devices the user named or
//! bonded: neighbours' addresses and names are never printed.

use std::sync::Arc;

use embassy_futures::select::{select, Either};
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;

use crate::classic::{sdp, Host};
use crate::hci::BdAddr;
use crate::keys::{KeyStore, LINK_KEYS};
use crate::mux::Mux;

pub fn classic(mux: Arc<Mux>, args: &[String]) -> Result<(), String> {
    let mut pool = LocalPool::new();
    let (host, dispatcher) = Host::new(mux, KeyStore::load(LINK_KEYS));
    pool.spawner().spawn_local(dispatcher).map_err(|e| e.to_string())?;
    let cmd = args.first().map(String::as_str).unwrap_or("");
    let addr = || args.get(1).and_then(|a| BdAddr::parse(a)).ok_or_else(|| format!("{cmd}: give an address"));
    let work = async {
        match cmd {
            "inquiry" => {
                let secs = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(10);
                let want = args.get(2).and_then(|a| BdAddr::parse(a));
                let found = host.inquiry(secs).await.map_err(|e| e.to_string())?;
                let best = found.iter().filter_map(|f| f.rssi).max();
                println!(
                    "bthost: inquiry ({secs} s): {} device(s){}",
                    found.len(),
                    best.map(|r| format!(", strongest {r} dBm")).unwrap_or_default()
                );
                for f in &found {
                    let bonded = host.keys.borrow().get(&f.addr).is_some();
                    if Some(f.addr) == want || bonded {
                        println!(
                            "  {} class {:06x} rssi {:?} name {:?}{}",
                            f.addr.full(),
                            f.class,
                            f.rssi,
                            f.name,
                            if bonded { " (bonded)" } else { "" }
                        );
                    }
                }
                Ok(())
            }
            "sdp" => {
                let a = addr()?;
                let h = host.connect(a).await.map_err(|e| e.to_string())?;
                println!("bthost: connected, handle {h:#05x}");
                let uuid = args.get(2).and_then(|u| u16::from_str_radix(u.trim_start_matches("0x"), 16).ok());
                let r = sdp::search(&host, h, uuid.unwrap_or(sdp::UUID_PUBLIC_BROWSE_GROUP)).await;
                let _ = host.disconnect(h).await;
                let records = r.map_err(|e| e.to_string())?;
                println!("bthost: {} service record(s)", records.len());
                for rec in &records {
                    let classes: Vec<String> = rec
                        .classes()
                        .iter()
                        .map(|c| match sdp::class_name(*c) {
                            "" => format!("{c:#06x}"),
                            n => n.to_string(),
                        })
                        .collect();
                    let (psm, chan) = rec.psm_and_channel();
                    println!(
                        "  {:<40} {}{}{}",
                        classes.join(", "),
                        rec.name().map(|n| format!("{n:?} ")).unwrap_or_default(),
                        psm.map(|p| format!("PSM {p:#06x} ")).unwrap_or_default(),
                        chan.map(|c| format!("RFCOMM {c}")).unwrap_or_default()
                    );
                }
                Ok(())
            }
            "pair" => {
                let a = addr()?;
                let h = host.connect(a).await.map_err(|e| e.to_string())?;
                println!("bthost: connected, handle {h:#05x}; authenticating");
                let r = host.secure(h).await;
                let bonded = host.keys.borrow().get(&a).is_some();
                let _ = host.disconnect(h).await;
                r.map_err(|e| e.to_string())?;
                println!("bthost: link authenticated and encrypted; {}", if bonded { "bonded (key stored)" } else { "no key stored" });
                Ok(())
            }
            "loopback" => {
                let r = host.loopback_test().await.map_err(|e| e.to_string())?;
                println!("bthost: ACL loopback: {r}");
                Ok(())
            }
            "forget" => {
                let a = addr()?;
                println!("bthost: {}", if host.forget(&a) { "key removed" } else { "no key for that device" });
                Ok(())
            }
            "listen" => {
                // Connectable for N seconds: lets a bonded device reconnect.
                let secs = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(30);
                host.set_scan(true, false).await.map_err(|e| e.to_string())?;
                embassy_time::Timer::after(embassy_time::Duration::from_secs(secs)).await;
                host.set_scan(false, false).await.map_err(|e| e.to_string())?;
                Ok(())
            }
            _ => Err("usage: inquiry [SECS [ADDR]] | sdp ADDR [UUID16] | pair ADDR | forget ADDR | listen [SECS]".to_string()),
        }
    };
    let idle = futures::future::pending::<()>();
    let r = pool.run_until(async {
        match select(work, idle).await {
            Either::First(r) => r,
            Either::Second(_) => Ok(()),
        }
    });
    r
}
