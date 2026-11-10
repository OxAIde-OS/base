//! Firmware download for the 88W8897 over PCIe.
//!
//! The card's boot code pulls the image block by block: it posts the size it
//! wants in scratch 2, the host DMAs that many bytes (padded to 256) and
//! rings the doorbell, and the card clears the doorbell once it has the
//! block. When the card stops asking, the host signals completion and waits
//! for the firmware-ready value in scratch 3.

use std::sync::atomic::{fence, Ordering};
use std::time::{Duration, Instant};

use common::dma::Dma;

use crate::regs::*;
use crate::Bar;

const BLOCK_ALIGN: usize = 256;
const MAX_REQUEST: u32 = 2312;
const DMA_BUF_LEN: usize = 2560;
const MAX_CRC_RETRIES: u32 = 2;

#[derive(Debug)]
pub enum FwError {
    Register(usize),
    AlreadyLoading(u32),
    NoRequest,
    BadRequest(u32),
    RetryWithoutBlock,
    TooManyRetries,
    DoorbellStuck,
    DmaAbove4G(usize),
    Dma(String),
    NotReady(u32),
}

pub struct Stats {
    pub bytes: usize,
    pub blocks: u32,
    pub retries: u32,
    pub elapsed: Duration,
}

/// Busy-wait with yields: timed kernel waits can fail to wake on Redox
/// (see xhcid's executor).
fn delay(d: Duration) {
    let until = Instant::now() + d;
    while Instant::now() < until {
        std::thread::yield_now();
    }
}

fn read(bar: &Bar, off: usize) -> Result<u32, FwError> {
    let v = bar.read(off);
    if v == 0xffff_ffff {
        Err(FwError::Register(off))
    } else {
        Ok(v)
    }
}

/// Wait up to ~2 ms for the card to ask for a block. 0 = no request.
fn wait_request(bar: &Bar) -> Result<u32, FwError> {
    for _ in 0..100 {
        let req = read(bar, SCRATCH2_BLOCK_REQ)?;
        if req != 0 {
            return Ok(req);
        }
        delay(Duration::from_micros(20));
    }
    Ok(0)
}

fn wait_doorbell_clear(bar: &Bar) -> Result<(), FwError> {
    for _ in 0..100 {
        if read(bar, CPU_INT_STATUS)? & CPU_INT_DOORBELL == 0 {
            return Ok(());
        }
        delay(Duration::from_micros(20));
    }
    Err(FwError::DoorbellStuck)
}

fn wait_ready(bar: &Bar, timeout: Duration) -> Result<(), FwError> {
    let until = Instant::now() + timeout;
    loop {
        let status = read(bar, SCRATCH3_FW_STATUS)?;
        if status == FW_READY {
            return Ok(());
        }
        if Instant::now() >= until {
            return Err(FwError::NotReady(status));
        }
        delay(Duration::from_millis(10));
    }
}

pub fn firmware_running(bar: &Bar) -> bool {
    bar.read(SCRATCH3_FW_STATUS) == FW_READY
}

pub fn download(bar: &Bar, image: &[u8], log: &mut dyn FnMut(String)) -> Result<Stats, FwError> {
    let start = Instant::now();
    let status = read(bar, SCRATCH3_FW_STATUS)?;
    if status != 0 {
        // Something else (the combo chip's other interface, or an earlier
        // run) is loading or has loaded the firmware.
        return Err(FwError::AlreadyLoading(status));
    }

    let mut buf = Dma::<[u8]>::zeroed_slice(DMA_BUF_LEN)
        .map_err(|e| FwError::Dma(format!("{e}")))
        .map(|d| unsafe { d.assume_init() })?;
    let phys = buf.physical();
    if phys + DMA_BUF_LEN > 0x1_0000_0000 {
        // The 8897 does 32-bit DMA only.
        return Err(FwError::DmaAbove4G(phys));
    }
    log(format!("DMA buffer at {phys:#x}"));

    bar.write(HOST_INT_MASK, 0);
    // "Driver ready" before the download, as MLAN's wlan_pcie_init does
    // (REG_DRV_READY = scratch 12). Written only afterwards, the firmware
    // came up with commands and RX working but never consumed TX
    // descriptors.
    bar.write(SCRATCH12, FW_READY);

    let mut sent = 0usize;
    let mut blocks = 0u32;
    let mut retries = 0u32;
    let mut last_len = 0usize;
    let mut crc_retries = 0u32;

    while sent < image.len() {
        let req = wait_request(bar)?;
        if req == 0 {
            if sent == 0 {
                return Err(FwError::NoRequest);
            }
            // The boot code may stop before the end of a combo image.
            log(format!("card stopped requesting at {sent} of {} bytes", image.len()));
            break;
        }
        let dma_len = if req & 1 != 0 {
            if last_len == 0 {
                return Err(FwError::RetryWithoutBlock);
            }
            crc_retries += 1;
            if crc_retries > MAX_CRC_RETRIES {
                return Err(FwError::TooManyRetries);
            }
            retries += 1;
            last_len
        } else {
            if req > MAX_REQUEST {
                return Err(FwError::BadRequest(req));
            }
            let n = (image.len() - sent).min(req as usize);
            let dma_len = n.next_multiple_of(BLOCK_ALIGN);
            if dma_len > DMA_BUF_LEN {
                return Err(FwError::BadRequest(req));
            }
            buf[..dma_len].fill(0);
            buf[..n].copy_from_slice(&image[sent..sent + n]);
            sent += n;
            last_len = dma_len;
            crc_retries = 0;
            dma_len
        };

        fence(Ordering::SeqCst);
        bar.write(DMA_ADDR_LO, phys as u32);
        bar.write(DMA_ADDR_HI, (phys as u64 >> 32) as u32);
        bar.write(SCRATCH2_BLOCK_REQ, dma_len as u32);
        bar.write(CPU_INT_EVENT, CPU_INT_DOORBELL);
        wait_doorbell_clear(bar)?;
        blocks += 1;
        if blocks == 1 || blocks % 100 == 0 {
            log(format!("block {blocks}: request {req:#x}, sent {sent} bytes"));
        }
    }

    bar.write(HOST_INT_STATUS_MASK, HOST_INT_ALL);
    wait_ready(bar, Duration::from_secs(30))?;

    Ok(Stats {
        bytes: sent,
        blocks,
        retries,
        elapsed: start.elapsed(),
    })
}

