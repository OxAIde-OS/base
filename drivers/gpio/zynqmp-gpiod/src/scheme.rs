//! Scheme implementation for `gpio.zynqmp`.
//!
//! Provides a simple, documented filesystem interface to the ZynqMP GPIO controller:
//!
//! ### Control file (`/scheme/gpio.zynqmp` or `/scheme/gpio.zynqmp/control`)
//! Other daemons can write newline- or space-separated commands:
//! - `out <line> <0|1>`: configure line as output, set level to 0 or 1.
//! - `in <line>`: configure line as input.
//! - `pulse <line> <low_ms>`: drive line low for `low_ms` ms, then restore high.
//! - `set <line> <0|1>`: drive line to 0 or 1 without re-specifying direction.
//! - `read <line>`: query current pin state; subsequent `read()` on the handle
//!   returns `"0\n"` or `"1\n"`.
//!
//! ### Direct pin files (`/scheme/gpio.zynqmp/<line>`)
//! Lines can also be opened directly by number (`0`..`173`), `mio<N>`, or `emio<N>`:
//! - `read()` returns `"0\n"` or `"1\n"` (live state from `DATA_RO`).
//! - `write("0")` / `write("1")` sets pin output level.
//! - `write("out 0")` / `write("out 1")` sets direction to output and initial level.
//! - `write("in")` sets direction to input.
//! - `write("pulse <low_ms>")` executes a low pulse of `<low_ms>` milliseconds.

use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use scheme_utils::HandleMap;
use syscall::data::Stat;
use syscall::dirent::{DirEntry, DirentBuf, DirentKind};
use syscall::error::{Error, Result, EACCES, EBADF, EINVAL, EIO, ENOENT, ENOTDIR};
use syscall::flag::{MODE_CHR, MODE_DIR};
use syscall::schemev2::NewFdFlags;

use crate::regs::{line_to_pin, ZynqmpGpio, MAX_PINS};

pub struct GpioScheme {
    gpio: ZynqmpGpio,
    handles: HandleMap<HandleWrapper>,
}

enum HandleKind {
    SchemeRoot,
    Control {
        read_buf: Vec<u8>,
        read_pos: usize,
    },
    Pin {
        line: u32,
        read_buf: Vec<u8>,
        read_pos: usize,
    },
}

struct HandleWrapper {
    kind: HandleKind,
}

impl HandleWrapper {
    fn is_scheme_root(&self) -> bool {
        matches!(self.kind, HandleKind::SchemeRoot)
    }
}

pub fn parse_line_name(s: &str) -> Option<u32> {
    let s = s.trim().to_ascii_lowercase();
    if let Some(rest) = s.strip_prefix("mio") {
        rest.parse::<u32>().ok()
    } else if let Some(rest) = s.strip_prefix("emio") {
        let n = rest.parse::<u32>().ok()?;
        Some(78 + n)
    } else {
        s.parse::<u32>().ok()
    }
}

impl GpioScheme {
    pub fn new(gpio: ZynqmpGpio) -> Self {
        Self {
            gpio,
            handles: HandleMap::new(),
        }
    }
}

impl SchemeSync for GpioScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.insert(HandleWrapper {
            kind: HandleKind::SchemeRoot,
        }))
    }

    fn openat(
        &mut self,
        dirfd: usize,
        path: &str,
        _flags: usize,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<OpenResult> {
        let handle = self.handles.get(dirfd)?;
        if !handle.is_scheme_root() {
            return Err(Error::new(EACCES));
        }

        let path = path.trim_matches('/');
        let kind = if path.is_empty() || path == "control" {
            HandleKind::Control {
                read_buf: Vec::new(),
                read_pos: 0,
            }
        } else {
            let line = parse_line_name(path).ok_or(Error::new(ENOENT))?;
            if line_to_pin(line).is_none() {
                return Err(Error::new(ENOENT));
            }
            HandleKind::Pin {
                line,
                read_buf: Vec::new(),
                read_pos: 0,
            }
        };

        let id = self.handles.insert(HandleWrapper { kind });
        Ok(OpenResult::ThisScheme {
            number: id,
            flags: NewFdFlags::empty(),
        })
    }

    fn fstat(&mut self, id: usize, stat: &mut Stat, _ctx: &CallerCtx) -> Result<()> {
        let handle = self.handles.get(id)?;
        match handle.kind {
            HandleKind::SchemeRoot => {
                stat.st_mode = MODE_DIR | 0o755;
                stat.st_size = 0;
            }
            HandleKind::Control { .. } | HandleKind::Pin { .. } => {
                stat.st_mode = MODE_CHR | 0o666;
                stat.st_size = 0;
            }
        }
        Ok(())
    }

    fn read(
        &mut self,
        id: usize,
        buf: &mut [u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let handle = self.handles.get_mut(id)?;
        match handle.kind {
            HandleKind::Control {
                ref mut read_buf,
                ref mut read_pos,
            } => {
                if *read_pos >= read_buf.len() {
                    return Ok(0);
                }
                let count = core::cmp::min(buf.len(), read_buf.len() - *read_pos);
                buf[..count].copy_from_slice(&read_buf[*read_pos..*read_pos + count]);
                *read_pos += count;
                Ok(count)
            }
            HandleKind::Pin {
                line,
                ref mut read_buf,
                ref mut read_pos,
            } => {
                // One value per open: sample the pin on the first read, then
                // EOF (refilling when drained made `cat` print forever).
                if read_buf.is_empty() {
                    let val = self.gpio.read_pin(line).map_err(|_| Error::new(EIO))?;
                    *read_buf = format!("{}\n", if val { 1 } else { 0 }).into_bytes();
                    *read_pos = 0;
                }
                if *read_pos >= read_buf.len() {
                    return Ok(0);
                }
                let count = core::cmp::min(buf.len(), read_buf.len() - *read_pos);
                buf[..count].copy_from_slice(&read_buf[*read_pos..*read_pos + count]);
                *read_pos += count;
                Ok(count)
            }
            HandleKind::SchemeRoot => Err(Error::new(EBADF)),
        }
    }

    fn write(
        &mut self,
        id: usize,
        buf: &[u8],
        _offset: u64,
        _fcntl_flags: u32,
        _ctx: &CallerCtx,
    ) -> Result<usize> {
        let text = core::str::from_utf8(buf).map_err(|_| Error::new(EINVAL))?.trim();
        let handle = self.handles.get_mut(id)?;

        match handle.kind {
            HandleKind::Control {
                ref mut read_buf,
                ref mut read_pos,
            } => {
                let parts: Vec<&str> = text.split_whitespace().collect();
                match parts.as_slice() {
                    ["out", line_str, val_str] => {
                        let line = parse_line_name(line_str).ok_or(Error::new(EINVAL))?;
                        let val = match *val_str {
                            "0" | "low" => false,
                            "1" | "high" => true,
                            _ => return Err(Error::new(EINVAL)),
                        };
                        self.gpio
                            .set_direction_output(line)
                            .map_err(|_| Error::new(EIO))?;
                        self.gpio.write_pin(line, val).map_err(|_| Error::new(EIO))?;
                    }
                    ["in", line_str] => {
                        let line = parse_line_name(line_str).ok_or(Error::new(EINVAL))?;
                        self.gpio
                            .set_direction_input(line)
                            .map_err(|_| Error::new(EIO))?;
                    }
                    ["pulse", line_str, ms_str] => {
                        let line = parse_line_name(line_str).ok_or(Error::new(EINVAL))?;
                        let ms = ms_str.parse::<u64>().map_err(|_| Error::new(EINVAL))?;
                        self.gpio.pulse_low(line, ms).map_err(|_| Error::new(EIO))?;
                    }
                    ["set", line_str, val_str] => {
                        let line = parse_line_name(line_str).ok_or(Error::new(EINVAL))?;
                        let val = match *val_str {
                            "0" | "low" => false,
                            "1" | "high" => true,
                            _ => return Err(Error::new(EINVAL)),
                        };
                        self.gpio.write_pin(line, val).map_err(|_| Error::new(EIO))?;
                    }
                    ["read", line_str] => {
                        let line = parse_line_name(line_str).ok_or(Error::new(EINVAL))?;
                        let val = self.gpio.read_pin(line).map_err(|_| Error::new(EIO))?;
                        *read_buf = format!("{}\n", if val { 1 } else { 0 }).into_bytes();
                        *read_pos = 0;
                    }
                    _ => return Err(Error::new(EINVAL)),
                }
            }
            HandleKind::Pin { line, .. } => {
                let parts: Vec<&str> = text.split_whitespace().collect();
                match parts.as_slice() {
                    ["0"] | ["low"] => {
                        self.gpio.write_pin(line, false).map_err(|_| Error::new(EIO))?;
                    }
                    ["1"] | ["high"] => {
                        self.gpio.write_pin(line, true).map_err(|_| Error::new(EIO))?;
                    }
                    ["out", val_str] => {
                        let val = match *val_str {
                            "0" | "low" => false,
                            "1" | "high" => true,
                            _ => return Err(Error::new(EINVAL)),
                        };
                        self.gpio
                            .set_direction_output(line)
                            .map_err(|_| Error::new(EIO))?;
                        self.gpio.write_pin(line, val).map_err(|_| Error::new(EIO))?;
                    }
                    ["in"] => {
                        self.gpio
                            .set_direction_input(line)
                            .map_err(|_| Error::new(EIO))?;
                    }
                    ["pulse", ms_str] => {
                        let ms = ms_str.parse::<u64>().map_err(|_| Error::new(EINVAL))?;
                        self.gpio.pulse_low(line, ms).map_err(|_| Error::new(EIO))?;
                    }
                    _ => return Err(Error::new(EINVAL)),
                }
            }
            HandleKind::SchemeRoot => return Err(Error::new(EBADF)),
        }
        Ok(buf.len())
    }

    fn getdents<'buf>(
        &mut self,
        id: usize,
        mut buf: DirentBuf<&'buf mut [u8]>,
        opaque_offset: u64,
    ) -> Result<DirentBuf<&'buf mut [u8]>> {
        let handle = self.handles.get(id)?;
        if !handle.is_scheme_root() {
            return Err(Error::new(ENOTDIR));
        }

        let offset = usize::try_from(opaque_offset).map_err(|_| Error::new(EINVAL))?;

        if offset == 0 {
            buf.entry(DirEntry {
                inode: 1,
                name: "control",
                kind: DirentKind::CharDev,
                next_opaque_id: 1,
            })?;
        }

        let start_pin = if offset == 0 { 0 } else { offset - 1 };
        for line in start_pin..MAX_PINS as usize {
            let name = line.to_string();
            buf.entry(DirEntry {
                inode: line as u64 + 2,
                name: &name,
                kind: DirentKind::CharDev,
                next_opaque_id: line as u64 + 2,
            })?;
        }
        Ok(buf)
    }

    fn on_close(&mut self, id: usize) {
        self.handles.remove(id);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_line_name() {
        assert_eq!(parse_line_name("7"), Some(7));
        assert_eq!(parse_line_name("mio7"), Some(7));
        assert_eq!(parse_line_name("MIO7"), Some(7));
        assert_eq!(parse_line_name("mio0"), Some(0));
        assert_eq!(parse_line_name("mio25"), Some(25));
        assert_eq!(parse_line_name("emio0"), Some(78));
        assert_eq!(parse_line_name("emio31"), Some(109));
        assert_eq!(parse_line_name("emio32"), Some(110));
        assert_eq!(parse_line_name("emio95"), Some(173));
        assert_eq!(parse_line_name("invalid"), None);
    }
}
