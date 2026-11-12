//! Evaluate AML methods through acpid (/scheme/acpi/symbols, root only).

use syscall::CallFlags;

/// Evaluate `symbol` (e.g. "_SB.PCI0.I2C1._PS0") with no arguments and
/// return acpid's RON-encoded result.
pub fn eval(symbol: &str) -> Result<String, String> {
    eval_args(symbol, "[]")
}

/// Evaluate with RON-encoded arguments, e.g. `[Integer(1)]`.
pub fn eval_args(symbol: &str, args: &str) -> Result<String, String> {
    let fd = libredox::Fd::open(
        &format!("/scheme/acpi/symbols/{symbol}"),
        libredox::flag::O_RDWR,
        0,
    )
    .map_err(|e| format!("{symbol}: {e}"))?;
    let mut buf = [b' '; 512];
    if args.len() > buf.len() {
        return Err(format!("{symbol}: arguments too long"));
    }
    buf[..args.len()].copy_from_slice(args.as_bytes());
    let n = fd
        .call_rw(&mut buf, CallFlags::empty(), &[])
        .map_err(|e| format!("{symbol}: eval failed: {e}"))?;
    Ok(String::from_utf8_lossy(&buf[..n]).into_owned())
}
