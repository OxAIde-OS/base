//! Power-on pulse configuration for ZynqMP boards (e.g. Wi-Fi enable on Ultra96).

use std::fs;
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct PulseConfig {
    pub line: u32,
    #[serde(default = "default_low_ms")]
    pub low_ms: u64,
}

fn default_low_ms() -> u64 {
    100
}

#[derive(Debug, Default, Clone, Deserialize)]
pub struct BoardConfig {
    #[serde(default)]
    pub pulses: Vec<PulseConfig>,
}

/// Load power-on pulses from driver configuration (TOML) or CLI arguments.
///
/// Falls back to pulsing MIO7 low for 100 ms (default for Avnet Ultra96-V2).
pub fn load_pulses() -> Vec<PulseConfig> {
    // 1. Check CLI arguments for explicit `--pulse <line>[:<low_ms>]`
    let mut args = std::env::args().skip(1);
    let mut cli_pulses = Vec::new();
    while let Some(arg) = args.next() {
        if arg == "--pulse" {
            if let Some(val) = args.next() {
                if let Some((l_str, ms_str)) = val.split_once(':') {
                    if let (Ok(line), Ok(low_ms)) = (l_str.parse::<u32>(), ms_str.parse::<u64>()) {
                        cli_pulses.push(PulseConfig { line, low_ms });
                    }
                } else if let Ok(line) = val.parse::<u32>() {
                    cli_pulses.push(PulseConfig { line, low_ms: 100 });
                }
            }
        }
    }
    if !cli_pulses.is_empty() {
        log::info!("zynqmp-gpiod: loaded {} pulses from command line", cli_pulses.len());
        return cli_pulses;
    }

    // 2. Check for TOML config in initfs and system directories
    let paths = config::config_for_initfs("zynqmp-gpio")
        .unwrap_or_default()
        .into_iter()
        .chain(config::config("zynqmp-gpio").unwrap_or_default());

    for path in paths {
        if let Ok(text) = fs::read_to_string(&path) {
            match toml::from_str::<BoardConfig>(&text) {
                Ok(cfg) if !cfg.pulses.is_empty() => {
                    log::info!(
                        "zynqmp-gpiod: loaded {} pulses from {}",
                        cfg.pulses.len(),
                        path.display()
                    );
                    return cfg.pulses;
                }
                Ok(_) => {}
                Err(err) => log::warn!("zynqmp-gpiod: parse {}: {}", path.display(), err),
            }
        }
    }

    // 3. Default for Ultra96-V2: MIO7 active-low reset pulse (100 ms)
    log::info!("zynqmp-gpiod: using default Ultra96 power-on pulse: MIO7 (100 ms)");
    vec![PulseConfig { line: 7, low_ms: 100 }]
}
