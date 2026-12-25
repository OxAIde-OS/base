use std::error::Error;
use std::fs;
use std::process::Command;

use dt_interface::{DtDevice, Tree};
use serde::Deserialize;

use super::Backend;

/// One `[[drivers]]` entry of an hwd.d/*.toml file:
///
/// ```toml
/// [[drivers]]
/// name = "PL061 GPIO"
/// compatible = ["arm,pl061"]
/// command = ["pl061d"]          # relative: /usr/lib/drivers/ (rootfs) or
///                               # /scheme/initfs/lib/drivers/ (initfs)
/// ```
#[derive(Debug, Deserialize)]
pub struct DriverEntry {
    #[serde(default)]
    pub name: String,
    pub compatible: Vec<String>,
    pub command: Vec<String>,
    /// Drivers are started in ascending `order` (default 0); equal orders keep
    /// devicetree order. A driver that other drivers depend on (bpmpd for
    /// clocks and resets) sets a negative value: hwd waits for each driver to
    /// signal readiness, so a dependent driver started first would block it.
    #[serde(default)]
    pub order: i32,
}

#[derive(Debug, Default, Deserialize)]
struct Config {
    #[serde(default)]
    drivers: Vec<DriverEntry>,
}

#[derive(Clone, Copy)]
enum Phase {
    All,
    /// order < 0: before pcid (which may depend on them)
    Early,
    /// order >= 0
    Late,
}

pub struct DeviceTreeBackend {
    dtb: Vec<u8>,
}

impl DeviceTreeBackend {
    /// Spawn drivers for the enabled devicetree nodes matched by the hwd.d
    /// files of the initfs (`initfs = true`, at boot) or of the root
    /// filesystem (`hwd --spawn`, from init.d). The two sets are disjoint:
    /// each pass only reads its own directories.
    pub fn spawn_drivers(dtb: &[u8], initfs: bool) -> Result<(), Box<dyn Error>> {
        Self::spawn_phase(dtb, initfs, Phase::All)
    }

    fn spawn_phase(dtb: &[u8], initfs: bool, phase: Phase) -> Result<(), Box<dyn Error>> {
        let paths = if initfs {
            config::config_for_initfs("hwd")?
        } else {
            config::config("hwd")?
        };
        let mut drivers = Vec::new();
        for path in paths {
            let text = fs::read_to_string(&path)?;
            match toml::from_str::<Config>(&text) {
                Ok(config) => drivers.extend(config.drivers),
                Err(err) => log::error!("{}: {}", path.display(), err),
            }
        }
        if drivers.is_empty() {
            return Ok(());
        }
        let driver_dir = if initfs { "/scheme/initfs/lib/drivers/" } else { "/usr/lib/drivers/" };

        let tree = Tree::parse(dtb)?;
        let mut matches = Vec::new();
        for node in 0..tree.nodes.len() {
            if !tree.is_enabled(node) {
                continue;
            }
            let compatible = tree.strings(node, "compatible");
            // The node's compatible list is ordered most specific first.
            let Some(driver) = compatible.iter().find_map(|c| {
                drivers.iter().find(|d| d.compatible.iter().any(|dc| dc == c))
            }) else {
                continue;
            };
            let early = driver.order < 0;
            match phase {
                Phase::Early if !early => continue,
                Phase::Late if early => continue,
                _ => {}
            }
            matches.push((node, driver));
        }
        matches.sort_by_key(|(_, driver)| driver.order);
        for (node, driver) in matches {
            let compatible = tree.strings(node, "compatible");
            let Some(program) = driver.command.first() else {
                log::error!("hwd: driver {:?} has no command", driver.name);
                continue;
            };
            let program = if program.starts_with('/') {
                program.clone()
            } else {
                format!("{driver_dir}{program}")
            };
            let device = DtDevice::from_tree(&tree, node);
            log::info!(
                "hwd: {} ({}) -> {} regs {:x?} irqs {:?}",
                device.path,
                compatible.first().copied().unwrap_or(""),
                program,
                device.regs,
                device.irqs
            );
            let mut command = Command::new(program);
            command.args(&driver.command[1..]);
            device.set_env(&mut command);
            #[allow(deprecated, reason = "we can't yet move this to init")]
            daemon::Daemon::spawn(command);
        }
        Ok(())
    }
}

impl Backend for DeviceTreeBackend {
    fn new() -> Result<Self, Box<dyn Error>> {
        let dtb = dt_interface::read_dtb()?;
        Tree::parse(&dtb).map_err(|err| format!("failed to parse dtb: {}", err))?;
        Ok(Self { dtb })
    }

    fn early(&mut self) -> Result<(), Box<dyn Error>> {
        Self::spawn_phase(&self.dtb, true, Phase::Early)
    }

    fn probe(&mut self) -> Result<(), Box<dyn Error>> {
        let tree = Tree::parse(&self.dtb)?;
        log::debug!("devicetree: {} nodes", tree.nodes.len());
        Self::spawn_phase(&self.dtb, true, Phase::Late)
    }
}
