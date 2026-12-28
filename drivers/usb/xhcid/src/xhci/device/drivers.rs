use std::collections::BTreeMap;
use std::convert::TryFrom;
use std::fs;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Mutex;

use log::{debug, error, info, trace};
use serde::Deserialize;
use syscall::error::{Error, Result, EBADF, EBADMSG, ENOENT};

use crate::xhci::{PortId, Xhci};

#[derive(Clone, Deserialize)]
pub(in crate::xhci) struct DriverConfig {
    name: String,
    class: u8,
    subclass: i16, // The subclass may be meaningless for some drivers, hence negative values (and values above 255) mean "undefined".
    protocol: Option<u8>,
    ids: Option<BTreeMap<String, Vec<u16>>>,
    command: Vec<String>,
}
impl DriverConfig {
    fn subclass(&self) -> Option<u8> {
        u8::try_from(self.subclass).ok()
    }
}
#[derive(Clone, Deserialize)]
pub(in crate::xhci) struct DriversConfig {
    pub(in crate::xhci) drivers: Vec<DriverConfig>,
}

pub(in crate::xhci) const ROOTFS_XHCID_CONFIG: &str = "/usr/lib/xhcid.d";

/// Root filesystem configs first, then the initfs ones (storage and hub
/// drivers only, with absolute initfs paths).
pub(in crate::xhci) fn load_drivers_config() -> DriversConfig {
    let mut drivers_config = DriversConfig { drivers: vec![] };
    let files = config::config("xhcid")
        .unwrap_or_default()
        .into_iter()
        .chain(config::config_for_initfs("xhcid").unwrap_or_default());
    for file in files {
        let config = match fs::read(&file) {
            Ok(config) => config,
            Err(err) => {
                println!("xhcid: Failed to read config {}: {err}", file.display());
                continue;
            }
        };
        match toml::from_slice::<DriversConfig>(&config) {
            Ok(config) => drivers_config.drivers.extend(config.drivers),
            Err(err) => println!("xhcid: Failed to parse config {}: {err}", file.display()),
        }
    }
    drivers_config
}

impl<const N: usize> Xhci<N> {
    pub(super) fn spawn_drivers(&self, port: PortId) -> Result<()> {
        self.spawn_drivers_for(port, None)
    }

    /// Retry interfaces whose drivers could not be spawned from the initfs.
    /// Returns false once nothing is left to do.
    pub fn retry_pending_spawns(&self) -> bool {
        if !self.rootfs_config_loaded.load(Ordering::SeqCst)
            && Path::new(ROOTFS_XHCID_CONFIG).exists()
        {
            *self.drivers_config.lock().unwrap() = load_drivers_config();
            // Set the flag under the pending lock: `defer_spawn` checks it
            // under the same lock, so an interface is either queued before
            // this drain or spawned with the new config, never lost between.
            let _pending = self.pending_spawns.lock().unwrap();
            self.rootfs_config_loaded.store(true, Ordering::SeqCst);
            info!("root filesystem drivers available, retrying pending USB drivers");
        }
        let rootfs = self.rootfs_config_loaded.load(Ordering::SeqCst);
        if rootfs {
            let pending = std::mem::take(&mut *self.pending_spawns.lock().unwrap());
            for (port, ifnum) in pending {
                if self.port_states.get(&port).is_none() {
                    continue; // detached meanwhile
                }
                if let Err(err) = self.spawn_drivers_for(port, Some(ifnum)) {
                    error!(
                        "Failed to spawn driver for port {} iface {}: `{}`",
                        port, ifnum, err
                    );
                }
            }
        }
        !rootfs
    }

    /// Queue an interface until the root filesystem's driver config is
    /// loaded. False when it was loaded meanwhile: spawn it now instead.
    fn defer_spawn(&self, port: PortId, ifnum: u8) -> bool {
        let mut pending = self.pending_spawns.lock().unwrap();
        if self.rootfs_config_loaded.load(Ordering::SeqCst) {
            return false;
        }
        pending.push((port, ifnum));
        true
    }

    fn spawn_drivers_for(&self, port: PortId, only_if: Option<u8>) -> Result<()> {
        // TODO: There should probably be a way to select alternate interfaces, and not just the
        // first one.
        // TODO: Now that there are some good error crates, I don't think errno.h error codes are
        // suitable here.

        // Copy the descriptor out: holding a port_states guard while spawning
        // blocked the new driver's first request (Configure Endpoint on the
        // same port) until the spawn finished.
        let dev_desc = self
            .port_states
            .get(&port)
            .ok_or(Error::new(EBADF))?
            .dev_desc
            .clone()
            .ok_or_else(|| {
                log::warn!("Missing device descriptor");
                Error::new(EBADF)
            })?;
        let dev_desc = &dev_desc;
        trace!("Spawning driver on port: {}", port);
        let config_desc = dev_desc.config_descs.first().ok_or_else(|| {
            log::warn!("Missing config descriptor");
            Error::new(EBADF)
        })?;

        trace!("Got config and device descriptors on port {}", port);

        for ifdesc in config_desc.interface_descs.iter() {
            //TODO: support alternate settings
            // This is difficult because the device driver must know which alternate
            // to use, but if alternates can have different classes, then a different
            // device driver may be required for each alternate. For now, we will use
            // only the default alternate setting (0)
            if only_if.is_some_and(|n| n != ifdesc.number) {
                continue;
            }
            if ifdesc.alternate_setting != 0 {
                debug!(
                    "ignoring port {} iface {} alternate {} class {}.{} proto {}",
                    port,
                    ifdesc.number,
                    ifdesc.alternate_setting,
                    ifdesc.class,
                    ifdesc.sub_class,
                    ifdesc.protocol
                );
                continue;
            }

            info!(
                "port {} iface {} device {:04x}:{:04x} class {}.{} proto {}: looking for a subdriver",
                port,
                ifdesc.number,
                dev_desc.vendor,
                dev_desc.product,
                ifdesc.class,
                ifdesc.sub_class,
                ifdesc.protocol
            );
            let rootfs = self.rootfs_config_loaded.load(Ordering::SeqCst);
            let drivers_config = self.drivers_config.lock().unwrap().clone();
            if let Some(driver) = drivers_config.drivers.iter().find(|driver| {
                if let Some(ref ids) = driver.ids {
                    let mut device_found = false;
                    for (vendor, devices) in ids {
                        let vendor_without_prefix = vendor.trim_start_matches("0x");
                        let vendor = i64::from_str_radix(vendor_without_prefix, 16).unwrap() as u16;

                        if vendor != dev_desc.vendor {
                            continue;
                        }

                        for device in devices {
                            if *device == dev_desc.product {
                                device_found = true;
                                break;
                            }
                        }
                    }
                    if !device_found {
                        return false;
                    }
                }
                driver.class == ifdesc.class
                    && driver
                        .subclass()
                        .map(|subclass| subclass == ifdesc.sub_class)
                        .unwrap_or(true)
                    && driver
                        .protocol
                        .map(|protocol| protocol == ifdesc.protocol)
                        .unwrap_or(true)
            }) {
                info!(
                    "Loading subdriver \"{}\" for port {} iface {} alternate {} class {}.{} proto {}",
                    driver.name,
                    port,
                    ifdesc.number,
                    ifdesc.alternate_setting,
                    ifdesc.class,
                    ifdesc.sub_class,
                    ifdesc.protocol,
                );
                let (command, args) = driver.command.split_first().ok_or(Error::new(EBADMSG))?;

                let command = if command.starts_with('/') {
                    command.to_owned()
                } else {
                    "/usr/lib/drivers/".to_owned() + command
                };
                // One spawn at a time. Drivers are spawned from the enumerator
                // and from scheme worker threads (hub children); concurrent
                // fork/exec from several threads hung xhcid: once a forked
                // child never reached exec (QEMU), once the spawning thread
                // never returned although the child had started (SP3, SD
                // reader + stick + NIC spawned within 100 ms). Every later
                // attach then stalled behind it.
                static SPAWN_LOCK: Mutex<()> = Mutex::new(());
                crate::req_track::set_stage("spawn: waiting for SPAWN_LOCK");
                let spawn_guard = SPAWN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
                crate::req_track::set_stage("spawn: in Command::spawn");
                let spawn_args: Vec<String> = args
                    .iter()
                    .map(|arg| {
                        arg.replace("$SCHEME", &self.scheme_name)
                            .replace("$PORT", &format!("{}", port))
                            .replace("$IF_NUM", &format!("{}", ifdesc.number))
                            .replace("$IF_PROTO", &format!("{}", ifdesc.protocol))
                    })
                    .collect();
                // stdin is /scheme/null, not Stdio::null(): that opens
                // /dev/null, which only exists once the root filesystem is
                // mounted; from the initfs the spawn failed with ENODEV.
                // (spawner::spawn does this; it forks in a helper process if
                // /etc/xhcid-spawner exists.)
                let process = crate::spawner::spawn(&command, &spawn_args);
                drop(spawn_guard);
                crate::req_track::set_stage("spawn: returned");
                let process = match process {
                    Ok(p) => p,
                    Err(err) if !rootfs => {
                        info!("port {} iface {}: {} not available yet ({}), retrying after the root switch", port, ifdesc.number, command, err);
                        if !self.defer_spawn(port, ifdesc.number) {
                            self.spawn_drivers_for(port, Some(ifdesc.number))?;
                        }
                        continue;
                    }
                    Err(_) => return Err(Error::new(ENOENT)),
                };
                self.drivers.alter(port, |children_opt| {
                    let mut children = children_opt.unwrap_or_else(|| Vec::new());
                    children.push(process);
                    Some(children)
                });
            } else if !rootfs {
                if !self.defer_spawn(port, ifdesc.number) {
                    self.spawn_drivers_for(port, Some(ifdesc.number))?;
                }
            } else {
                debug!(
                    "No driver for port {} iface {} alternate {} class {}.{} proto {}",
                    port,
                    ifdesc.number,
                    ifdesc.alternate_setting,
                    ifdesc.class,
                    ifdesc.sub_class,
                    ifdesc.protocol,
                );
            }
        }

        Ok(())
    }
}
