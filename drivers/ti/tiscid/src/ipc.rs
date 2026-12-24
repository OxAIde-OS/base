//! TI-SCI transport over a K3 Secure Proxy, and the request layouts.
//!
//! Message and field layouts follow TI's `ti_sci.h` (BSD-3-Clause). The Secure
//! Proxy register facts (thread stride, data registers, status count, "last
//! register triggers send / pops receive") are register facts only; no code is
//! taken from the GPL Linux or U-Boot drivers. All accesses are 32-bit
//! volatile: the Secure Proxy regions are Device memory.

use std::ptr;
use std::thread;
use std::time::{Duration, Instant};

pub const MSG_VERSION: u16 = 0x0002;
pub const MSG_SET_CLOCK_STATE: u16 = 0x0100;
pub const MSG_GET_CLOCK_STATE: u16 = 0x0101;
pub const MSG_SET_CLOCK_PARENT: u16 = 0x0102;
pub const MSG_GET_CLOCK_PARENT: u16 = 0x0103;
pub const MSG_SET_CLOCK_FREQ: u16 = 0x010c;
pub const MSG_GET_CLOCK_FREQ: u16 = 0x010e;
pub const MSG_GET_RESOURCE_RANGE: u16 = 0x1500;
pub const MSG_SET_DEVICE_STATE: u16 = 0x0200;
pub const MSG_GET_DEVICE_STATE: u16 = 0x0201;

const FLAG_ACK_ON_PROCESSED: u32 = 1 << 1;
const FLAG_RESP_ACK: u32 = 1 << 1;
pub const FLAG_DEVICE_EXCLUSIVE: u32 = 1 << 10;

pub const DEV_ON: u8 = 2;
pub const DEV_RETENTION: u8 = 1;
pub const DEV_AUTO_OFF: u8 = 0;

pub const CLK_UNREQ: u8 = 0;
pub const CLK_AUTO: u8 = 1;
pub const CLK_REQ: u8 = 2;

/// Secure Proxy: one 4 KiB page per thread in each of the three regions.
const THREAD_STRIDE: usize = 0x1000;
const DATA_WORDS: usize = 15; // registers at +0x4 .. +0x3c
const COUNT_MASK: u32 = 0xff;

const TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Debug)]
pub enum Error {
    NoCredit,
    Timeout,
    /// The firmware NACKed the request.
    Nack,
    Mismatch,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NoCredit => write!(f, "Secure Proxy TX thread has no credit"),
            Error::Timeout => write!(f, "timeout waiting for the System Firmware"),
            Error::Nack => write!(f, "System Firmware NACK"),
            Error::Mismatch => write!(f, "reply does not match the request"),
        }
    }
}

pub struct Sci {
    host: u8,
    seq: u8,
    /// TX thread: status page (rt region) and data page (target_data region).
    tx_status: *mut u8,
    tx_data: *mut u8,
    rx_status: *mut u8,
    rx_data: *mut u8,
}

unsafe impl Send for Sci {}

fn rd(base: *mut u8, off: usize) -> u32 {
    unsafe { ptr::read_volatile(base.add(off) as *const u32) }
}
fn wr(base: *mut u8, off: usize, v: u32) {
    unsafe { ptr::write_volatile(base.add(off) as *mut u32, v) }
}

pub fn thread_offset(thread: u32) -> usize {
    THREAD_STRIDE * thread as usize
}

impl Sci {
    /// # Safety
    /// The pointers must map the status page (`rt`) and data page
    /// (`target_data`) of the TX and RX threads, as Device memory.
    pub unsafe fn new(host: u8, tx_status: *mut u8, tx_data: *mut u8, rx_status: *mut u8, rx_data: *mut u8) -> Self {
        Sci { host, seq: 0, tx_status, tx_data, rx_status, rx_data }
    }

    /// The host id this client talks as (`ti,host-id`).
    pub fn host(&self) -> u8 {
        self.host
    }

    pub fn tx_credit(&self) -> u32 {
        rd(self.tx_status, 0) & COUNT_MASK
    }
    pub fn rx_pending(&self) -> u32 {
        rd(self.rx_status, 0) & COUNT_MASK
    }

    /// Send `body` (the bytes after the 8-byte header) and wait for the reply.
    /// Returns the whole reply as 15 little-endian words.
    pub fn transfer(&mut self, msg: u16, extra_flags: u32, body: &[u8]) -> Result<[u32; DATA_WORDS], Error> {
        assert!(body.len() <= 60 - 8);
        // Drop any stale reply.
        while self.rx_pending() != 0 {
            for i in 0..DATA_WORDS {
                rd(self.rx_data, 4 + 4 * i);
            }
        }
        if self.tx_credit() == 0 {
            return Err(Error::NoCredit);
        }
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        let mut buf = [0u8; 60];
        buf[0..2].copy_from_slice(&msg.to_le_bytes());
        buf[2] = self.host;
        buf[3] = seq;
        buf[4..8].copy_from_slice(&(FLAG_ACK_ON_PROCESSED | extra_flags).to_le_bytes());
        buf[8..8 + body.len()].copy_from_slice(body);
        // The write of the last data register hands the message over.
        for i in 0..DATA_WORDS {
            let w = u32::from_le_bytes(buf[4 * i..4 * i + 4].try_into().unwrap());
            wr(self.tx_data, 4 + 4 * i, w);
        }
        let start = Instant::now();
        while self.rx_pending() == 0 {
            if start.elapsed() > TIMEOUT {
                return Err(Error::Timeout);
            }
            thread::sleep(Duration::from_micros(50));
        }
        // The read of the last data register pops the message.
        let mut reply = [0u32; DATA_WORDS];
        for (i, w) in reply.iter_mut().enumerate() {
            *w = rd(self.rx_data, 4 + 4 * i);
        }
        let rtype = reply[0] as u16;
        let rseq = (reply[0] >> 24) as u8;
        if rtype != msg || rseq != seq {
            return Err(Error::Mismatch);
        }
        if reply[1] & FLAG_RESP_ACK == 0 {
            return Err(Error::Nack);
        }
        Ok(reply)
    }

    /// (abi_major, abi_minor, firmware revision, description)
    pub fn version(&mut self) -> Result<(u8, u8, u16, String), Error> {
        let r = self.transfer(MSG_VERSION, 0, &[])?;
        let mut desc = Vec::new();
        for w in &r[2..10] {
            desc.extend_from_slice(&w.to_le_bytes());
        }
        let end = desc.iter().position(|&b| b == 0).unwrap_or(desc.len());
        let desc = String::from_utf8_lossy(&desc[..end]).into_owned();
        let w = r[10];
        Ok((((w >> 16) & 0xff) as u8, (w >> 24) as u8, (w & 0xffff) as u16, desc))
    }

    pub fn set_device(&mut self, id: u32, state: u8) -> Result<(), Error> {
        let mut b = [0u8; 9];
        b[0..4].copy_from_slice(&id.to_le_bytes());
        b[8] = state;
        let flags = if state == DEV_ON { FLAG_DEVICE_EXCLUSIVE } else { 0 };
        self.transfer(MSG_SET_DEVICE_STATE, flags, &b).map(|_| ())
    }

    /// (programmed state, current hardware state, context loss count, resets)
    pub fn get_device(&mut self, id: u32) -> Result<(u8, u8, u32, u32), Error> {
        let r = self.transfer(MSG_GET_DEVICE_STATE, 0, &id.to_le_bytes())?;
        let w = r[4];
        Ok(((w & 0xff) as u8, ((w >> 8) & 0xff) as u8, r[2], r[3]))
    }

    fn clk_ids(clk: u32) -> (u8, u32) {
        if clk >= 255 { (255, clk) } else { (clk as u8, 0) }
    }

    pub fn set_clock_state(&mut self, dev: u32, clk: u32, state: u8) -> Result<(), Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let mut b = [0u8; 10];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4] = c8;
        b[5] = state;
        b[6..10].copy_from_slice(&c32.to_le_bytes());
        self.transfer(MSG_SET_CLOCK_STATE, 0, &b).map(|_| ())
    }

    /// (programmed, current)
    pub fn get_clock_state(&mut self, dev: u32, clk: u32) -> Result<(u8, u8), Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let mut b = [0u8; 9];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4] = c8;
        b[5..9].copy_from_slice(&c32.to_le_bytes());
        let r = self.transfer(MSG_GET_CLOCK_STATE, 0, &b)?;
        Ok(((r[2] & 0xff) as u8, ((r[2] >> 8) & 0xff) as u8))
    }

    pub fn set_clock_parent(&mut self, dev: u32, clk: u32, parent: u32) -> Result<(), Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let (p8, p32) = Self::clk_ids(parent);
        let mut b = [0u8; 14];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4] = c8;
        b[5] = p8;
        b[6..10].copy_from_slice(&c32.to_le_bytes());
        b[10..14].copy_from_slice(&p32.to_le_bytes());
        self.transfer(MSG_SET_CLOCK_PARENT, 0, &b).map(|_| ())
    }

    pub fn get_clock_parent(&mut self, dev: u32, clk: u32) -> Result<u32, Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let mut b = [0u8; 9];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4] = c8;
        b[5..9].copy_from_slice(&c32.to_le_bytes());
        let r = self.transfer(MSG_GET_CLOCK_PARENT, 0, &b)?;
        let p8 = r[2] & 0xff;
        let p32 = (r[2] >> 8) | (r[3] << 24);
        Ok(if p8 == 255 { p32 } else { p8 })
    }

    pub fn set_clock_freq(&mut self, dev: u32, clk: u32, hz: u64) -> Result<(), Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let mut b = [0u8; 33];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4..12].copy_from_slice(&0u64.to_le_bytes());
        b[12..20].copy_from_slice(&hz.to_le_bytes());
        b[20..28].copy_from_slice(&u64::MAX.to_le_bytes());
        b[28] = c8;
        b[29..33].copy_from_slice(&c32.to_le_bytes());
        self.transfer(MSG_SET_CLOCK_FREQ, 0, &b).map(|_| ())
    }

    pub fn get_clock_freq(&mut self, dev: u32, clk: u32) -> Result<u64, Error> {
        let (c8, c32) = Self::clk_ids(clk);
        let mut b = [0u8; 9];
        b[0..4].copy_from_slice(&dev.to_le_bytes());
        b[4] = c8;
        b[5..9].copy_from_slice(&c32.to_le_bytes());
        let r = self.transfer(MSG_GET_CLOCK_FREQ, 0, &b)?;
        Ok(u64::from(r[2]) | (u64::from(r[3]) << 32))
    }

    /// Resource Manager: the range of `subtype` resources of the device `dev` assigned to this host
    /// (`ti_sci_msg_req_get_resource_range`: type u16 = device id (10 bits), subtype u8 (6 bits),
    /// secondary host u8 = 0xff "invalid", i.e. our own host). Returns (start, count).
    pub fn resource_range(&mut self, dev: u32, subtype: u32) -> Result<(u16, u16), Error> {
        let mut b = [0u8; 4];
        b[0..2].copy_from_slice(&((dev & 0x3ff) as u16).to_le_bytes());
        b[2] = (subtype & 0x3f) as u8;
        b[3] = 0xff;
        let r = self.transfer(MSG_GET_RESOURCE_RANGE, 0, &b)?;
        Ok(((r[2] & 0xffff) as u16, (r[2] >> 16) as u16))
    }
}
