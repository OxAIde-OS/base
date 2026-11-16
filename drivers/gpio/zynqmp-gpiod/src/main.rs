//! Xilinx ZynqMP GPIO driver daemon.
//!
//! Controls PS MIO and EMIO GPIO pins on Zynq UltraScale+ platforms,
//! executes power-on board setup (such as Ultra96 Wi-Fi MIO7 reset),
//! and serves the `gpio.zynqmp` scheme.

mod config;
mod regs;
mod scheme;

use dt_interface::DtDevice;
use redox_scheme::Socket;
use redox_scheme::scheme::{register_scheme_inner, SchemeSync};
use regs::ZynqmpGpio;
use scheme::GpioScheme;
use scheme_utils::Blocking;

fn daemon(daemon: daemon::Daemon) -> ! {
    common::setup_logging(
        "misc",
        "gpio",
        "zynqmp-gpiod",
        common::output_level(),
        common::file_level(),
    );

    let device = DtDevice::from_env().expect("zynqmp-gpiod: not started by hwd (no HWD_DT_PATH)");
    let base = unsafe { device.map_reg(0) }.expect("zynqmp-gpiod: failed to map registers");
    let gpio = unsafe { ZynqmpGpio::new(base) };

    log::info!("zynqmp-gpiod: initialized for {}", device.path);

    // Board setup: execute configured power-on pulses BEFORE calling daemon.ready().
    // This guarantees that any dependent peripherals (such as the WILC SDIO Wi-Fi
    // module on mmc@ff170000, reset line MIO7) are out of reset before subsequent
    // drivers (e.g. sdhcid) probe them.
    let pulses = config::load_pulses();
    for pulse in pulses {
        log::info!(
            "zynqmp-gpiod: power-on pulse: driving line {} low for {} ms",
            pulse.line,
            pulse.low_ms
        );
        if let Err(err) = gpio.pulse_low(pulse.line, pulse.low_ms) {
            log::error!("zynqmp-gpiod: failed to pulse line {}: {}", pulse.line, err);
        }
    }

    // Blocking socket: process_requests_blocking panics on a non-blocking one.
    let socket = Socket::create().expect("zynqmp-gpiod: failed to create scheme socket");
    let mut scheme = GpioScheme::new(gpio);
    let cap_id = scheme.scheme_root().expect("zynqmp-gpiod: scheme root");
    register_scheme_inner(&socket, "gpio.zynqmp", cap_id)
        .expect("zynqmp-gpiod: failed to register gpio.zynqmp scheme");

    daemon.ready();
    log::info!("zynqmp-gpiod: ready, serving gpio.zynqmp");

    let handler = Blocking::new(Box::new(socket), 16);
    handler
        .process_requests_blocking(scheme)
        .expect("zynqmp-gpiod: scheme processing loop failed");
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}
