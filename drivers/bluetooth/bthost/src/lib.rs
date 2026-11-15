//! Bluetooth host stack for Redox.
//!
//! - `mux`: shares one HCI controller between the classic and LE hosts.
//! - `classic`: our own BR/EDR host (written from the Bluetooth Core
//!   specification): connections, Secure Simple Pairing, link keys, L2CAP,
//!   SDP.
//! - `le`: TrouBLE (Embassy's LE host, MIT/Apache-2.0) on the mux.
//! - `time`: an embassy-time driver for std, which TrouBLE needs.
//!
//! Transport independent: btusbd provides the USB transport.

pub mod classic;
pub mod hci;
pub mod keys;
pub mod le;
pub mod mux;
pub mod sbc;
mod time;
pub mod tool;

pub use mux::{HciTransport, Mux};
