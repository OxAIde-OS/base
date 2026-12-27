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
pub const MSG_RM_RING_CFG: u16 = 0x1110;
pub const MSG_RM_IRQ_SET: u16 = 0x1000;
pub const MSG_RM_IRQ_RELEASE: u16 = 0x1001;
/// RM_RING_GET_CFG: the request/response structs are in TI's ti_sci.h, the id is not defined there (0x1111
/// in the public TISCI documentation, as far as I remember: unverified); a wrong id only gives a NACK.
pub const MSG_RM_RING_GET_CFG: u16 = 0x1111;
pub const MSG_FWL_GET: u16 = 0x9001;
pub const MSG_RM_PSIL_PAIR: u16 = 0x1280;
pub const MSG_RM_PSIL_UNPAIR: u16 = 0x1281;
pub const MSG_RM_UDMAP_TX_CH_CFG: u16 = 0x1205;
pub const MSG_RM_UDMAP_RX_CH_CFG: u16 = 0x1215;
pub const MSG_RM_UDMAP_FLOW_CFG: u16 = 0x1230;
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
            log::warn!("tiscid: msg {msg:#x} NACK: request body {body:02x?}, response header {:#010x} flags {:#x}", reply[0], reply[1]);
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

    /// RM_RING_CFG: ring base address, element count, mode and encoded element size
    /// (`log2(bytes) - 2`). All five valid bits are set (bit 0 addr_lo .. bit 4 size), as TI's
    /// ring free (all zero) does. Body offsets after the 8-byte header: valid u32 @0, nav_id u16 @4,
    /// index u16 @6, addr_lo u32 @8, addr_hi u32 @12, count u32 @16, mode u8 @20, size u8 @21, order_id u8 @22.
    pub fn ring_cfg(&mut self, nav: u32, index: u32, addr: u64, count: u32, mode: u8, size: u8) -> Result<(), Error> {
        let mut b = [0u8; 23];
        b[0..4].copy_from_slice(&0x1fu32.to_le_bytes());
        b[4..6].copy_from_slice(&(nav as u16).to_le_bytes());
        b[6..8].copy_from_slice(&(index as u16).to_le_bytes());
        b[8..12].copy_from_slice(&(addr as u32).to_le_bytes());
        b[12..16].copy_from_slice(&((addr >> 32) as u32).to_le_bytes());
        b[16..20].copy_from_slice(&count.to_le_bytes());
        b[20] = mode;
        b[21] = size;
        self.transfer(MSG_RM_RING_CFG, 0, &b).map(|_| ())
    }

    /// RM_IRQ_SET / RM_IRQ_RELEASE (`ti_sci_msg_rm_irq_set_req`; fields as in TI's tisci_rm_irq.h): valid u32 @0 (bit 0 dst_id,
    /// 1 dst_host_irq, 2 ia_id, 3 vint, 4 global_event, 5 vint_status_bit_index, 6 secondary_host), src_id u16 @4,
    /// src_index u16 @6, dst_id u16 @8, dst_host_irq u16 @10, ia_id u16 @12, vint u16 @14, global_event u16 @16,
    /// vint_status_bit_index u8 @18, secondary_host u8 @19 (0xff: unused).
    pub fn irq(&mut self, set: bool, valid: u32, f: [u16; 7], bit: u8) -> Result<(), Error> {
        let mut b = [0u8; 20];
        b[0..4].copy_from_slice(&valid.to_le_bytes());
        for (i, v) in f.iter().enumerate() {
            b[4 + 2 * i..6 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        b[18] = bit;
        b[19] = 0xff;
        self.transfer(if set { MSG_RM_IRQ_SET } else { MSG_RM_IRQ_RELEASE }, 0, &b).map(|_| ())
    }

    /// RM_PSIL_PAIR / RM_PSIL_UNPAIR: body nav_id u32 @0, src_thread u32 @4, dst_thread u32 @8.
    pub fn psil(&mut self, nav: u32, src: u32, dst: u32, pair: bool) -> Result<(), Error> {
        let mut b = [0u8; 12];
        b[0..4].copy_from_slice(&nav.to_le_bytes());
        b[4..8].copy_from_slice(&src.to_le_bytes());
        b[8..12].copy_from_slice(&dst.to_le_bytes());
        self.transfer(if pair { MSG_RM_PSIL_PAIR } else { MSG_RM_PSIL_UNPAIR }, 0, &b).map(|_| ())
    }

    /// RM_UDMAP_TX_CH_CFG with the channel type (bit 2), fetch size in words (bit 3) and completion
    /// queue (bit 4) valid. Body: valid u32 @0, nav u16 @4, index u16 @6, chan_type u8 @12,
    /// fetch_size u16 @14, txcq_qnum u16 @17 (the other fields stay zero/invalid).
    pub fn udmap_tx_cfg(&mut self, nav: u32, index: u32, chan_type: u8, fetch_words: u16, cq: u16) -> Result<(), Error> {
        let mut b = [0u8; 28];
        b[0..4].copy_from_slice(&((1u32 << 2) | (1 << 3) | (1 << 4)).to_le_bytes());
        b[4..6].copy_from_slice(&(nav as u16).to_le_bytes());
        b[6..8].copy_from_slice(&(index as u16).to_le_bytes());
        b[12] = chan_type;
        b[14..16].copy_from_slice(&fetch_words.to_le_bytes());
        b[17..19].copy_from_slice(&cq.to_le_bytes());
        self.transfer(MSG_RM_UDMAP_TX_CH_CFG, 0, &b).map(|_| ())
    }

    /// RM_UDMAP_RX_CH_CFG with fetch size (bit 3), completion queue (bit 4), channel type (bit 2) and,
    /// if `flow` is given, flowid_start/flowid_cnt = 1 (bits 9, 10) valid. Body: valid @0, nav u16 @4,
    /// index u16 @6, rx_fetch_size u16 @8, rxcq_qnum u16 @10, flowid_start u16 @16, flowid_cnt u16 @18,
    /// rx_chan_type u8 @22.
    pub fn udmap_rx_cfg(&mut self, nav: u32, index: u32, chan_type: u8, fetch_words: u16, cq: u16, flow: Option<u16>) -> Result<(), Error> {
        let mut b = [0u8; 25];
        let mut valid = (1u32 << 2) | (1 << 3) | (1 << 4);
        if let Some(f) = flow {
            valid |= (1 << 9) | (1 << 10);
            b[16..18].copy_from_slice(&f.to_le_bytes());
            b[18..20].copy_from_slice(&1u16.to_le_bytes());
        }
        b[0..4].copy_from_slice(&valid.to_le_bytes());
        b[4..6].copy_from_slice(&(nav as u16).to_le_bytes());
        b[6..8].copy_from_slice(&(index as u16).to_le_bytes());
        b[8..10].copy_from_slice(&fetch_words.to_le_bytes());
        b[10..12].copy_from_slice(&cq.to_le_bytes());
        b[22] = chan_type;
        self.transfer(MSG_RM_UDMAP_RX_CH_CFG, 0, &b).map(|_| ())
    }

    /// RM_UDMAP_FLOW_CFG: host descriptors (type 0), destination (completion) queue and the four free
    /// descriptor queues all set to `fdq`, tag selectors as TI uses for packet mode (src hi 2, src lo 4,
    /// dest hi 5, dest lo 4). Valid bits 0-3, 5, 10-18. Body: valid @0, nav u16 @4, flow u16 @6,
    /// einfo @8, psinfo @9, err @10, desc_type @11, sop_offset u16 @12, dest_qnum u16 @14,
    /// src_tag_hi_sel @20, src_tag_lo_sel @21, dest_tag_hi_sel @22, dest_tag_lo_sel @23,
    /// fdq0 @24, fdq1 @26, fdq2 @28, fdq3 @30 (u16 each), ps_location @32.
    pub fn udmap_flow_cfg(&mut self, nav: u32, flow: u32, einfo: bool, psinfo: bool, dest: u16, fdq: u16) -> Result<(), Error> {
        let mut b = [0u8; 33];
        // bits 0-3 (einfo, psinfo, error handling, desc type), 5 (dest qnum), 10-18 (tag selectors, fdq0-3, ps location)
        let valid: u32 = 0xf | (1 << 5) | (0x1ff << 10);
        b[0..4].copy_from_slice(&valid.to_le_bytes());
        b[4..6].copy_from_slice(&(nav as u16).to_le_bytes());
        b[6..8].copy_from_slice(&(flow as u16).to_le_bytes());
        b[8] = einfo as u8;
        b[9] = psinfo as u8;
        b[14..16].copy_from_slice(&dest.to_le_bytes());
        b[20] = 2;
        b[21] = 4;
        b[22] = 5;
        b[23] = 4;
        for i in 0..4 {
            b[24 + 2 * i..26 + 2 * i].copy_from_slice(&fdq.to_le_bytes());
        }
        self.transfer(MSG_RM_UDMAP_FLOW_CFG, 0, &b).map(|_| ())
    }

    /// RM_RING_GET_CFG: (addr, count, mode, size, order_id). Request body: nav_id u16 @0, index u16 @2.
    /// Response body: addr_lo u32 @0, addr_hi u32 @4, count u32 @8, mode u8 @12, size u8 @13, order_id u8 @14.
    pub fn ring_get_cfg(&mut self, nav: u32, index: u32) -> Result<(u64, u32, u8, u8, u8), Error> {
        let mut b = [0u8; 4];
        b[0..2].copy_from_slice(&(nav as u16).to_le_bytes());
        b[2..4].copy_from_slice(&(index as u16).to_le_bytes());
        let r = self.transfer(MSG_RM_RING_GET_CFG, 0, &b)?;
        let b4 = r[5].to_le_bytes();
        Ok((u64::from(r[2]) | (u64::from(r[3]) << 32), r[4], b4[0], b4[1], b4[2]))
    }

    /// FWL_GET (0x9001, read-only): `(control, permissions[3], start, end)` of firewall `fwl_id`, region (or
    /// channel) `region`. Request body: fwl_id u16 @0, region u16 @2, n_permission_regs u32 @4 (3). Response
    /// body: fwl_id u16 @0, region u16 @2, n_permission_regs u32 @4, control u32 @8, permissions[3] @12,
    /// start u64 @24, end u64 @32.
    pub fn fwl_get(&mut self, fwl_id: u32, region: u32) -> Result<(u32, [u32; 3], u64, u64), Error> {
        let mut b = [0u8; 8];
        b[0..2].copy_from_slice(&(fwl_id as u16).to_le_bytes());
        b[2..4].copy_from_slice(&(region as u16).to_le_bytes());
        b[4..8].copy_from_slice(&3u32.to_le_bytes());
        let r = self.transfer(MSG_FWL_GET, 0, &b)?;
        Ok((
            r[4],
            [r[5], r[6], r[7]],
            u64::from(r[8]) | (u64::from(r[9]) << 32),
            u64::from(r[10]) | (u64::from(r[11]) << 32),
        ))
    }
}
