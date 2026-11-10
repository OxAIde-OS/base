//! 88W8897 PCIe register offsets in BAR2 (the register window).
//!
//! Sources (non-GPL): measurements on the SP3 with `pciprobe`, and the
//! register facts in samjay22/MarvellW8897 (MIT). Verify each on hardware.

/// Host → card DMA address for a firmware block (low/high 32 bits).
pub const DMA_ADDR_LO: usize = 0x0c10;
pub const DMA_ADDR_HI: usize = 0x0c14;
/// CPU interrupt event: the host writes `CPU_INT_DOORBELL` here to tell the
/// card a block is ready.
pub const CPU_INT_EVENT: usize = 0x0c18;
/// CPU interrupt status: `CPU_INT_DOORBELL` stays set until the card has
/// taken the block.
pub const CPU_INT_STATUS: usize = 0x0c1c;
pub const CPU_INT_DOORBELL: u32 = 1 << 1;
/// CPU_INTR_RESET (bit 3) exists but did not restart firmware 15.68.
/// Host interrupt mask / status-mask registers.
pub const HOST_INT_MASK: usize = 0x0c34;
pub const HOST_INT_STATUS_MASK: usize = 0x0c3c;
pub const HOST_INT_ALL: u32 = 0x0f;
/// Scratch 2: the boot code writes the length of the next block it wants
/// (bit 0 set: resend the previous block after a CRC error); the host
/// writes the DMA length of the block it sends.
pub const SCRATCH2_BLOCK_REQ: usize = 0x0c40;
/// Scratch 3: firmware status, `FW_READY` once the firmware runs.
pub const SCRATCH3_FW_STATUS: usize = 0x0c44;
/// Scratch 12: written with `FW_READY` by the host after the download.
pub const SCRATCH12: usize = 0x0cf0;
pub const FW_READY: u32 = 0xfedc_ba00;
