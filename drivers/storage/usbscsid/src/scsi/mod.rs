use std::convert::TryFrom;

pub mod cmds;
pub mod opcodes;

use thiserror::Error;
use xhcid_interface::DeviceReqData;

use self::cmds::StandardInquiryData;
use crate::protocol::{Protocol, ProtocolError, SendCommandStatus, SendCommandStatusKind};

pub struct Scsi {
    command_buffer: [u8; 16],
    inquiry_buffer: [u8; 259],
    data_buffer: Vec<u8>,
    pub block_size: u32,
    pub block_count: u64,
}

const INQUIRY_CMD_LEN: u8 = 6;
const REPORT_SUPP_OPCODES_CMD_LEN: u8 = 12;
const REQUEST_SENSE_CMD_LEN: u8 = 6;
const MIN_INQUIRY_ALLOC_LEN: u16 = 5;
/// READ/WRITE attempts before the transport is reset (then two more attempts follow).
const RW_RETRIES: u32 = 3;
const MIN_REPORT_SUPP_OPCODES_ALLOC_LEN: u32 = 4;

type Result<T, E = ScsiError> = std::result::Result<T, E>;

#[derive(Debug, Error)]
pub enum ScsiError {
    // TODO: Add some kind of context here, since it's very useful indeed to be able to see which
    // command returned the protocol error.
    #[error("protocol error when sending command: {0}")]
    ProtocolError(#[from] ProtocolError),

    #[error("the device reported a failed {0} command (CSW status: failed)")]
    CommandFailed(&'static str),

    #[error("overflow")]
    Overflow(&'static str),

    #[error("the device returned an unusable reply to {0} (all zeros or too short)")]
    BadReply(&'static str),
}

impl Scsi {
    pub fn new(protocol: &mut dyn Protocol) -> Result<Self> {
        assert_eq!(size_of::<StandardInquiryData>(), 96);

        let mut this = Self {
            command_buffer: [0u8; 16],
            // separate buffer since the inquiry data is most likely going to be used in the
            // future.
            inquiry_buffer: [0u8; 259], // additional_len = 255 max
            data_buffer: Vec::new(),
            block_size: 0,
            block_count: 0,
        };

        // Get the max length that the device supports, of the Standard Inquiry Data.
        // A device that has just been enumerated can answer with an all-zero
        // reply (seen on a flash stick); retry a few times instead of going
        // on to panic on the garbage later.
        let mut attempt = 0;
        let max_inquiry_len = loop {
            let len = this.get_inquiry_alloc_len(protocol)?;
            let data = this.res_standard_inquiry_data();
            if len > 4 || data.version() != 0 {
                break len;
            }
            attempt += 1;
            if attempt >= 5 {
                return Err(ScsiError::BadReply("INQUIRY"));
            }
            eprintln!("usbscsid: all-zero INQUIRY reply, retrying ({}/5)", attempt);
            std::thread::sleep(std::time::Duration::from_millis(200));
        };
        // Get the Standard Inquiry Data.
        this.get_standard_inquiry_data(protocol, max_inquiry_len)?;

        let version = this.res_standard_inquiry_data().version();
        println!("Inquiry version: {}", version);

        this.wait_ready(protocol)?;

        // MODE SENSE only adds the block descriptor and mode pages (write
        // protect, cache); READ CAPACITY gives the same size. So a bad MODE
        // SENSE reply (all zeros or too short, seen right after enumeration)
        // is retried 3 times and then ignored, not fatal.
        let mut blkdesc = None;
        for attempt in 1..=3 {
            match this.get_mode_sense10(protocol) {
                Ok((_, blkdescs, mode_page_iter)) => {
                    for page in mode_page_iter {
                        println!("PAGE: {:?}", page);
                    }
                    // TODO: Can there be multiple disks at all?
                    if let Some(only_blkdesc) = blkdescs.get(0) {
                        println!("Found block desc: {:?}", only_blkdesc);
                        blkdesc = Some((only_blkdesc.block_size(), only_blkdesc.block_count()));
                    }
                    break;
                }
                Err(ScsiError::BadReply(what)) => {
                    eprintln!("usbscsid: unusable {what} reply ({attempt}/3)");
                    if attempt < 3 {
                        std::thread::sleep(std::time::Duration::from_millis(200));
                    } else {
                        eprintln!("usbscsid: giving up on MODE SENSE, using READ CAPACITY only");
                    }
                }
                Err(e) => return Err(e),
            }
        }
        let (block_size, block_count) = match blkdesc {
            Some(v) => v,
            None => {
                println!("read_capacity10");
                let r = this.read_capacity(protocol)?;
                println!("read_capacity10 result: {:?}", r);
                (r.logical_block_len(), r.block_count().into())
            }
        };

        this.block_size = block_size;
        this.block_count = block_count;

        Ok(this)
    }
    /// Poll TEST UNIT READY until the medium is ready, the way Linux polls
    /// removable media: card readers (the SP3's Realtek 0bda:0307) refresh
    /// card detection on TEST UNIT READY, not on other commands. Waits
    /// indefinitely in an empty reader; handles UNIT ATTENTION (card
    /// changed) and "becoming ready".
    pub fn wait_ready(&mut self, protocol: &mut dyn Protocol) -> Result<()> {
        let max_lun = protocol.max_lun();
        let mut said_empty = false;
        let mut tries = 0u32;
        loop {
            let mut all_empty = true;
            for lun in 0..=max_lun {
                protocol.set_lun(lun);
                self.command_buffer = [0u8; 16]; // TEST UNIT READY: opcode 0, 6 bytes
                let status =
                    protocol.send_command(&self.command_buffer[..6], DeviceReqData::NoData)?;
                if !matches!(
                    status,
                    SendCommandStatus {
                        kind: SendCommandStatusKind::Failed,
                        ..
                    }
                ) {
                    if said_empty || max_lun > 0 {
                        eprintln!("usbscsid: LUN {lun} ready");
                    }
                    return Ok(());
                }
                self.get_ff_sense(protocol, 252)?;
                let sense = *self.res_ff_sense_data();
                let (key, asc, ascq) = (sense.b & 0x0F, sense.add_sense_code, sense.add_sense_code_qual);
                if !said_empty {
                    eprintln!("usbscsid: LUN {lun}: sense key {key:#x} asc {asc:#x} ascq {ascq:#x}");
                }
                match (key, asc) {
                    (2, 0x3A) => {}
                    (6, _) => {
                        all_empty = false;
                        // Retry this LUN right away after UNIT ATTENTION.
                        self.command_buffer = [0u8; 16];
                        let retry = protocol
                            .send_command(&self.command_buffer[..6], DeviceReqData::NoData)?;
                        if !matches!(
                            retry,
                            SendCommandStatus {
                                kind: SendCommandStatusKind::Failed,
                                ..
                            }
                        ) {
                            eprintln!("usbscsid: LUN {lun} ready after unit attention");
                            return Ok(());
                        }
                    }
                    (2, _) if tries < 40 => {
                        all_empty = false;
                    }
                    _ => {
                        eprintln!(
                            "usbscsid: LUN {lun} TEST UNIT READY: sense key {key:#x} asc {asc:#x}, continuing"
                        );
                        return Ok(());
                    }
                }
            }
            tries += 1;
            if all_empty {
                if !said_empty {
                    eprintln!(
                        "usbscsid: no medium present on LUN 0..={max_lun}, waiting for a card"
                    );
                    said_empty = true;
                }
                std::thread::sleep(std::time::Duration::from_secs(2));
            } else {
                std::thread::sleep(std::time::Duration::from_millis(250));
            }
        }
    }
    pub fn get_inquiry_alloc_len(&mut self, protocol: &mut dyn Protocol) -> Result<u16> {
        self.get_standard_inquiry_data(protocol, MIN_INQUIRY_ALLOC_LEN)?;
        let standard_inquiry_data = self.res_standard_inquiry_data();
        Ok(4 + u16::from(standard_inquiry_data.additional_len))
    }
    pub fn get_standard_inquiry_data(
        &mut self,
        protocol: &mut dyn Protocol,
        max_inquiry_len: u16,
    ) -> Result<()> {
        let inquiry = self.cmd_inquiry();
        *inquiry = cmds::Inquiry::new(false, 0, max_inquiry_len, 0);

        protocol.send_command(
            &self.command_buffer[..INQUIRY_CMD_LEN as usize],
            DeviceReqData::In(&mut self.inquiry_buffer[..max_inquiry_len as usize]),
        )?;
        Ok(())
    }
    pub fn get_ff_sense(&mut self, protocol: &mut dyn Protocol, alloc_len: u8) -> Result<()> {
        let request_sense = self.cmd_request_sense();
        *request_sense = cmds::RequestSense::new(false, alloc_len, 0);
        self.data_buffer.resize(alloc_len.into(), 0);
        protocol.send_command(
            &self.command_buffer[..REQUEST_SENSE_CMD_LEN as usize],
            DeviceReqData::In(&mut self.data_buffer[..alloc_len as usize]),
        )?;
        Ok(())
    }
    pub fn read_capacity(
        &mut self,
        protocol: &mut dyn Protocol,
    ) -> Result<&cmds::ReadCapacity10ParamData> {
        // The spec explicitly states that the allocation length is 8 bytes.
        let read_capacity10 = self.cmd_read_capacity10();
        *read_capacity10 = cmds::ReadCapacity10::new(0);
        self.data_buffer.resize(10usize, 0u8);
        protocol.send_command(
            &self.command_buffer[..10],
            DeviceReqData::In(&mut self.data_buffer[..8]),
        )?;
        Ok(self.res_read_capacity10())
    }
    pub fn get_mode_sense10(
        &mut self,
        protocol: &mut dyn Protocol,
    ) -> Result<(
        &cmds::ModeParamHeader10,
        BlkDescSlice<'_>,
        impl Iterator<Item = cmds::AnyModePage<'_>>,
    )> {
        let initial_alloc_len = size_of::<cmds::ModeParamHeader10>() as u16; // covers both mode_data_len and blk_desc_len.
        // The first command after a reset commonly fails with UNIT ATTENTION
        // (sense key 6, "power on or reset occurred"); retry it, as SCSI
        // hosts are expected to, instead of panicking.
        let mut attempt = 0;
        loop {
            let mode_sense10 = self.cmd_mode_sense10();
            *mode_sense10 = cmds::ModeSense10::get_block_desc(initial_alloc_len, 0);
            self.data_buffer
                .resize(size_of::<cmds::ModeParamHeader10>(), 0);
            if let SendCommandStatus {
                kind: SendCommandStatusKind::Failed,
                ..
            } = protocol.send_command(
                &self.command_buffer[..10],
                DeviceReqData::In(&mut self.data_buffer[..initial_alloc_len as usize]),
            )? {
                self.get_ff_sense(protocol, 252)?;
                let sense = *self.res_ff_sense_data();
                attempt += 1;
                if sense.b & 0x0F == 6 && attempt < 3 {
                    eprintln!("usbscsid: unit attention (asc {:#x}), retrying MODE SENSE", sense.add_sense_code);
                    continue;
                }
                if sense.b & 0x0F == 2 && sense.add_sense_code == 0x3A {
                    // NOT READY, MEDIUM NOT PRESENT: an empty card reader
                    // (the SP3's SD slot). Wait for a card instead of
                    // exiting, so one inserted after boot is picked up.
                    if attempt == 1 {
                        eprintln!("usbscsid: no medium present (empty card reader?), waiting for a card");
                    }
                    std::thread::sleep(std::time::Duration::from_secs(2));
                    attempt = 1;
                    continue;
                }
                if sense.b & 0x0F == 2 && attempt < 10 {
                    // NOT READY for another reason (becoming ready).
                    eprintln!("usbscsid: not ready (asc {:#x}/{:#x}), retrying", sense.add_sense_code, sense.add_sense_code_qual);
                    std::thread::sleep(std::time::Duration::from_millis(500));
                    continue;
                }
                panic!("{:?}", sense);
            }
            break;
        }

        let optimal_alloc_len = self.res_mode_param_header10().mode_data_len() + 2; // the length of the mode data field itself
        if (optimal_alloc_len as usize) < size_of::<cmds::ModeParamHeader10>() {
            // An all-zero (or otherwise too short) reply: not a valid header.
            return Err(ScsiError::BadReply("MODE SENSE(10)"));
        }

        let mode_sense10 = self.cmd_mode_sense10();
        *mode_sense10 = cmds::ModeSense10::get_block_desc(optimal_alloc_len, 0);
        self.data_buffer.resize(optimal_alloc_len as usize, 0);
        protocol.send_command(
            &self.command_buffer[..10],
            DeviceReqData::In(&mut self.data_buffer[..optimal_alloc_len as usize]),
        )?;
        Ok((
            self.res_mode_param_header10(),
            self.res_blkdesc_mode10(),
            self.res_mode_pages10(),
        ))
    }

    pub fn cmd_inquiry(&mut self) -> &mut cmds::Inquiry {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_mode_sense6(&mut self) -> &mut cmds::ModeSense6 {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_mode_sense10(&mut self) -> &mut cmds::ModeSense10 {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_request_sense(&mut self) -> &mut cmds::RequestSense {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_read_capacity10(&mut self) -> &mut cmds::ReadCapacity10 {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_read16(&mut self) -> &mut cmds::Read16 {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn cmd_write16(&mut self) -> &mut cmds::Write16 {
        plain::from_mut_bytes(&mut self.command_buffer).unwrap()
    }
    pub fn res_standard_inquiry_data(&self) -> &StandardInquiryData {
        plain::from_bytes(&self.inquiry_buffer).unwrap()
    }
    pub fn res_ff_sense_data(&self) -> &cmds::FixedFormatSenseData {
        plain::from_bytes(&self.data_buffer).unwrap()
    }
    pub fn res_mode_param_header6(&self) -> &cmds::ModeParamHeader6 {
        plain::from_bytes(&self.data_buffer).unwrap()
    }
    pub fn res_mode_param_header10(&self) -> &cmds::ModeParamHeader10 {
        plain::from_bytes(&self.data_buffer).unwrap()
    }
    pub fn res_blkdesc_mode6(&self) -> &[cmds::ShortLbaModeParamBlkDesc] {
        let header = self.res_mode_param_header6();
        let descs_start = size_of::<cmds::ModeParamHeader6>();
        plain::slice_from_bytes(
            &self.data_buffer[descs_start..descs_start + usize::from(header.block_desc_len)],
        )
        .unwrap()
    }
    pub fn res_blkdesc_mode10(&self) -> BlkDescSlice<'_> {
        let header = self.res_mode_param_header10();
        let descs_start = size_of::<cmds::ModeParamHeader10>();
        if header.longlba() {
            BlkDescSlice::Long(
                plain::slice_from_bytes(
                    &self.data_buffer
                        [descs_start..descs_start + usize::from(header.block_desc_len())],
                )
                .unwrap(),
            )
        } else if self.res_standard_inquiry_data().periph_dev_ty()
            != cmds::PeriphDeviceType::DirectAccess as u8
            && self.res_standard_inquiry_data().version() == cmds::InquiryVersion::Spc3 as u8
        {
            BlkDescSlice::General(
                plain::slice_from_bytes(
                    &self.data_buffer
                        [descs_start..descs_start + usize::from(header.block_desc_len())],
                )
                .unwrap(),
            )
        } else {
            BlkDescSlice::Short(
                plain::slice_from_bytes(
                    &self.data_buffer
                        [descs_start..descs_start + usize::from(header.block_desc_len())],
                )
                .unwrap(),
            )
        }
    }

    pub fn res_mode_pages10(&self) -> impl Iterator<Item = cmds::AnyModePage<'_>> {
        let header = self.res_mode_param_header10();
        let descs_start = size_of::<cmds::ModeParamHeader10>();
        let buffer = &self.data_buffer[descs_start + header.block_desc_len() as usize..];
        cmds::mode_page_iter(buffer)
    }
    pub fn res_read_capacity10(&self) -> &cmds::ReadCapacity10ParamData {
        plain::from_bytes(&self.data_buffer).unwrap()
    }
    pub fn get_disk_size(&self) -> u64 {
        self.block_count * u64::from(self.block_size)
    }
    /// Log the sense data of the command that just failed (a failed CSW only says "failed").
    fn log_sense(&mut self, protocol: &mut dyn Protocol, what: &str, lba: u64, attempt: u32) {
        match self.get_ff_sense(protocol, 252) {
            Ok(()) => {
                let s = *self.res_ff_sense_data();
                eprintln!(
                    "usbscsid: {what} lba {lba} failed (attempt {attempt}): sense key {:#x} asc {:#x} ascq {:#x}",
                    s.b & 0x0F,
                    s.add_sense_code,
                    s.add_sense_code_qual
                );
            }
            Err(e) => eprintln!("usbscsid: {what} lba {lba} failed (attempt {attempt}); REQUEST SENSE failed too: {e}"),
        }
    }
    /// READ/WRITE CDB for `blocks` at `lba` (READ/WRITE(10) when it fits, else (16)). Returns the CDB length.
    fn rw_cdb(&mut self, write: bool, lba: u64, blocks: u32) -> usize {
        if let Some(n) = self.cdb10(if write { 0x2a } else { 0x28 }, lba, blocks) {
            n
        } else if write {
            let w = self.cmd_write16();
            *w = cmds::Write16::new(lba, blocks, 0);
            16
        } else {
            let r = self.cmd_read16();
            *r = cmds::Read16::new(lba, blocks, 0);
            16
        }
    }
    /// Run a READ/WRITE, recovering from failures: after a failed CSW or a transport error log REQUEST SENSE and
    /// retry; after RW_RETRIES failures do the transport's reset recovery (BOT Mass Storage Reset + clear halts) and
    /// retry twice more; only then return the error (EIO). (#49: one failed WRITE CSW left the SP3's card reader
    /// failing every write until a power cycle.)
    fn rw_recovering(
        &mut self,
        protocol: &mut dyn Protocol,
        write: bool,
        lba: u64,
        blocks: u32,
        bytes: usize,
        out: Option<&[u8]>,
    ) -> Result<u32> {
        let what = if write { "WRITE" } else { "READ" };
        let mut last = ScsiError::CommandFailed(if write { "WRITE" } else { "READ" });
        let mut recovered = false;
        let mut attempt = 0u32;
        loop {
            attempt += 1;
            let cdb_len = self.rw_cdb(write, lba, blocks);
            self.data_buffer.resize(bytes, 0u8);
            let result = if let Some(buf) = out {
                protocol.send_command(&self.command_buffer[..cdb_len], DeviceReqData::Out(buf))
            } else {
                protocol.send_command(&self.command_buffer[..cdb_len], DeviceReqData::In(&mut self.data_buffer[..bytes]))
            };
            match result {
                Ok(status) if status.kind != SendCommandStatusKind::Failed => {
                    if attempt > 1 {
                        eprintln!("usbscsid: {what} lba {lba} succeeded after {attempt} attempts");
                    }
                    return Ok(status.bytes_transferred(bytes as u32));
                }
                Ok(_) => {
                    self.log_sense(protocol, what, lba, attempt);
                    last = ScsiError::CommandFailed(if write { "WRITE" } else { "READ" });
                }
                Err(e) => {
                    eprintln!("usbscsid: {what} lba {lba} transport error (attempt {attempt}): {e}");
                    last = ScsiError::ProtocolError(e);
                }
            }
            if attempt >= RW_RETRIES && !recovered {
                eprintln!("usbscsid: {what} keeps failing, resetting the transport (reset recovery)");
                if let Err(e) = protocol.recover() {
                    eprintln!("usbscsid: reset recovery failed: {e}");
                }
                recovered = true;
                std::thread::sleep(std::time::Duration::from_millis(200));
                continue;
            }
            if attempt >= RW_RETRIES + 2 {
                eprintln!("usbscsid: {what} lba {lba} failed after {attempt} attempts, giving up (EIO)");
                return Err(last);
            }
            std::thread::sleep(std::time::Duration::from_millis(50 * u64::from(attempt)));
        }
    }
    pub fn read(
        &mut self,
        protocol: &mut dyn Protocol,
        lba: u64,
        buffer: &mut [u8],
    ) -> Result<u32> {
        let blocks_to_read = buffer.len() as u64 / u64::from(self.block_size);
        let bytes_to_read = blocks_to_read as usize * self.block_size as usize;
        let transfer_len = u32::try_from(blocks_to_read).or(Err(ScsiError::Overflow(
            "number of blocks to read couldn't fit inside a u32",
        )))?;
        let n = self.rw_recovering(protocol, false, lba, transfer_len, bytes_to_read, None)?;
        buffer[..bytes_to_read].copy_from_slice(&self.data_buffer[..bytes_to_read]);
        Ok(n)
    }
    /// READ(10)/WRITE(10) when the LBA fits 32 bits and the length 16 bits,
    /// as Linux does below 2 TiB: many USB card readers (the SP3's Realtek
    /// 0bda:0307) stall READ(16). Returns the CDB length.
    fn cdb10(&mut self, opcode: u8, lba: u64, blocks: u32) -> Option<usize> {
        let lba = u32::try_from(lba).ok()?;
        let blocks = u16::try_from(blocks).ok()?;
        self.command_buffer = [0u8; 16];
        self.command_buffer[0] = opcode;
        self.command_buffer[2..6].copy_from_slice(&lba.to_be_bytes());
        self.command_buffer[7..9].copy_from_slice(&blocks.to_be_bytes());
        Some(10)
    }
    pub fn write(&mut self, protocol: &mut dyn Protocol, lba: u64, buffer: &[u8]) -> Result<u32> {
        let blocks_to_write = buffer.len() as u64 / u64::from(self.block_size);
        let bytes_to_write = blocks_to_write as usize * self.block_size as usize;
        let transfer_len = u32::try_from(blocks_to_write).or(Err(ScsiError::Overflow(
            "number of blocks to write couldn't fit inside a u32",
        )))?;
        self.rw_recovering(protocol, true, lba, transfer_len, bytes_to_write, Some(&buffer[..bytes_to_write]))
    }
}
#[derive(Debug)]
pub enum BlkDescSlice<'a> {
    Short(&'a [cmds::ShortLbaModeParamBlkDesc]),
    General(&'a [cmds::GeneralModeParamBlkDesc]),
    Long(&'a [cmds::LongLbaModeParamBlkDesc]),
}

#[derive(Debug)]
pub enum BlkDesc<'a> {
    Short(&'a cmds::ShortLbaModeParamBlkDesc),
    General(&'a cmds::GeneralModeParamBlkDesc),
    Long(&'a cmds::LongLbaModeParamBlkDesc),
}
impl<'a> BlkDesc<'a> {
    fn block_size(&self) -> u32 {
        match self {
            Self::Short(s) => s.logical_block_len(),
            Self::General(g) => g.logical_block_len(),
            Self::Long(l) => l.logical_block_len(),
        }
    }
    fn block_count(&self) -> u64 {
        match self {
            Self::Short(s) => s.block_count().into(),
            Self::General(g) => g.block_count().into(),
            Self::Long(l) => l.block_count(),
        }
    }
}

impl<'a> BlkDescSlice<'a> {
    fn get(&self, idx: usize) -> Option<BlkDesc<'a>> {
        match self {
            Self::Short(s) => s.get(idx).map(BlkDesc::Short),
            Self::Long(l) => l.get(idx).map(BlkDesc::Long),
            Self::General(g) => g.get(idx).map(BlkDesc::General),
        }
    }
}
