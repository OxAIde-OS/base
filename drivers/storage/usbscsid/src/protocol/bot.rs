use std::num::NonZeroU32;
use std::slice;

use xhcid_interface::{
    ConfDesc, DeviceReqData, EndpBinaryDirection, EndpDirection, EndpointStatus, IfDesc, Invalid,
    PortReqRecipient, PortReqTy, PortTransferStatus, PortTransferStatusKind, XhciClientHandle,
    XhciClientHandleError, XhciEndpHandle,
};

use super::{Protocol, ProtocolError, SendCommandStatus, SendCommandStatusKind};

pub const CBW_SIGNATURE: u32 = 0x43425355;

/// 0 means host to dev, 1 means dev to host
pub const CBW_FLAGS_DIRECTION_BIT: u8 = 1 << CBW_FLAGS_DIRECTION_SHIFT;
pub const CBW_FLAGS_DIRECTION_SHIFT: u8 = 7;

#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CommandBlockWrapper {
    pub signature: u32,
    pub tag: u32,
    pub data_transfer_len: u32,
    pub flags: u8, // upper nibble reserved
    pub lun: u8,   // bits 7:5 reserved
    pub cb_len: u8,
    pub command_block: [u8; 16],
}
impl CommandBlockWrapper {
    pub fn new(
        tag: u32,
        data_transfer_len: u32,
        direction: EndpBinaryDirection,
        lun: u8,
        cb: &[u8],
    ) -> Result<Self, ProtocolError> {
        let mut command_block = [0u8; 16];
        if cb.len() > 16 {
            return Err(ProtocolError::TooLargeCommandBlock(cb.len()));
        }

        command_block[..cb.len()].copy_from_slice(cb);
        Ok(Self {
            signature: CBW_SIGNATURE,
            tag,
            data_transfer_len,
            flags: match direction {
                EndpBinaryDirection::Out => 0,
                EndpBinaryDirection::In => 1,
            } << CBW_FLAGS_DIRECTION_SHIFT,
            lun,
            cb_len: cb.len() as u8,
            command_block,
        })
    }
}
unsafe impl plain::Plain for CommandBlockWrapper {}

pub const CSW_SIGNATURE: u32 = 0x53425355;

#[repr(u8)]
pub enum CswStatus {
    Passed = 0,
    Failed = 1,
    PhaseError = 2,
    // the rest are reserved
}

#[repr(C, packed)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CommandStatusWrapper {
    pub signature: u32,
    pub tag: u32,
    pub data_residue: u32,
    pub status: u8,
}
unsafe impl plain::Plain for CommandStatusWrapper {}

impl CommandStatusWrapper {
    pub fn is_valid(&self) -> bool {
        self.signature == CSW_SIGNATURE
    }
}

pub struct BulkOnlyTransport<'a> {
    handle: &'a XhciClientHandle,
    bulk_in: XhciEndpHandle,
    bulk_out: XhciEndpHandle,
    bulk_in_num: u8,
    bulk_out_num: u8,
    /// USB endpoint addresses (CLEAR_FEATURE takes these, not xhcid's
    /// endpoint indices).
    bulk_in_addr: u8,
    bulk_out_addr: u8,
    max_lun: u8,
    current_tag: u32,
    interface_num: u8,
}

pub const FEATURE_ENDPOINT_HALT: u16 = 0;

impl<'a> BulkOnlyTransport<'a> {
    pub fn init(
        handle: &'a XhciClientHandle,
        config_desc: &ConfDesc,
        if_desc: &IfDesc,
    ) -> Result<Self, ProtocolError> {
        let endpoints = &if_desc.endpoints;

        let bulk_in_num = (endpoints
            .iter()
            .position(|endpoint| endpoint.direction() == EndpDirection::In)
            .unwrap()
            + 1) as u8;
        let bulk_out_num = (endpoints
            .iter()
            .position(|endpoint| endpoint.direction() == EndpDirection::Out)
            .unwrap()
            + 1) as u8;

        let max_lun = match get_max_lun(handle, if_desc.number.into()) {
            Ok(lun) if lun <= 15 => lun,
            Ok(lun) => {
                eprintln!("usbscsid: invalid GET_MAX_LUN value {lun}, defaulting to 0");
                0
            }
            Err(err) => {
                // USB BOT 3.2 allows single-LUN devices to STALL GET_MAX_LUN.
                eprintln!("usbscsid: GET_MAX_LUN failed ({err}), defaulting to 0");
                0
            }
        };
        println!("BOT_MAX_LUN {}", max_lun);

        let mut this = Self {
            bulk_in: handle.open_endpoint(bulk_in_num)?,
            bulk_out: handle.open_endpoint(bulk_out_num)?,
            bulk_in_num,
            bulk_out_num,
            bulk_in_addr: endpoints[bulk_in_num as usize - 1].address,
            bulk_out_addr: endpoints[bulk_out_num as usize - 1].address,
            handle,
            max_lun,
            current_tag: 0,
            interface_num: if_desc.number,
        };
        Ok(this)
    }
    fn reset_recovery(&mut self) -> Result<(), ProtocolError> {
        self.reset_recovery_force()
    }
    /// Reset recovery that clears both halts unconditionally (xhcid may not
    /// report a halt the device still has).
    fn reset_recovery_force(&mut self) -> Result<(), ProtocolError> {
        bulk_only_mass_storage_reset(self.handle, self.interface_num.into())?;
        self.clear_halt(true);
        self.clear_halt(false);
        Ok(())
    }
    /// Clear a bulk endpoint halt exactly once, whatever the host driver reports: an endpoint Reset already sends
    /// CLEAR_FEATURE(ENDPOINT_HALT) itself, and only when the host controller saw a halt does it succeed. If it
    /// fails (no halt seen by the host, or the control request failed) send CLEAR_FEATURE explicitly instead.
    /// Errors are logged, never propagated: the caller goes on to the CSW (BOT 6.7.2) and falls back to reset
    /// recovery if that fails too.
    fn clear_halt(&mut self, inbound: bool) {
        let (ep, addr) = if inbound {
            (&mut self.bulk_in, self.bulk_in_addr)
        } else {
            (&mut self.bulk_out, self.bulk_out_addr)
        };
        if ep.reset(false).is_ok() {
            return;
        }
        if let Err(err) = self.handle.clear_feature(
            PortReqRecipient::Endpoint,
            u16::from(addr),
            FEATURE_ENDPOINT_HALT,
        ) {
            eprintln!("usbscsid: CLEAR_FEATURE(HALT) for endpoint {addr:#x} failed: {err}");
        }
    }
    /// Read the CSW. A stalled or failed read gets one clear-halt and one retry; after that the bulk-only reset
    /// recovery runs and the command fails cleanly, so the next command starts with a fresh CBW.
    fn read_csw(&mut self, csw_buffer: &mut [u8; 13]) -> Result<(), ProtocolError> {
        for attempt in 0..2 {
            match self.bulk_in.transfer_read(&mut csw_buffer[..]) {
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::Stalled,
                    ..
                }) => {
                    println!("bulk in endpoint stalled when reading CSW");
                }
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::ShortPacket,
                    bytes_transferred,
                }) if bytes_transferred != 13 => {
                    eprintln!("usbscsid: short CSW ({bytes_transferred} != 13), recovering");
                    break;
                }
                Ok(_) => return Ok(()),
                Err(err) => {
                    eprintln!("usbscsid: CSW read failed ({err})");
                }
            }
            if attempt == 0 {
                self.clear_halt(true);
            }
        }
        eprintln!("usbscsid: no CSW, bulk-only reset recovery");
        self.reset_recovery_force()?;
        Err(ProtocolError::RecoveryFailed)
    }
}

impl<'a> Protocol for BulkOnlyTransport<'a> {
    fn recover(&mut self) -> Result<(), ProtocolError> {
        self.reset_recovery_force().map_err(ProtocolError::from)
    }
    fn send_command(
        &mut self,
        cb: &[u8],
        data: DeviceReqData,
    ) -> Result<SendCommandStatus, ProtocolError> {
        self.current_tag += 1;
        let tag = self.current_tag;

        if verbose() {
            eprintln!("usbscsid: cmd {:02x?} data {} bytes", cb, data.len());
        }
        let mut cbw_bytes = [0u8; 31];
        let cbw = plain::from_mut_bytes::<CommandBlockWrapper>(&mut cbw_bytes).unwrap();
        *cbw = CommandBlockWrapper::new(tag, data.len() as u32, data.direction().into(), 0, cb)?;
        let cbw = *cbw;

        match self.bulk_out.transfer_write(&cbw_bytes)? {
            PortTransferStatus {
                kind: PortTransferStatusKind::Stalled,
                ..
            } => {
                eprintln!("usbscsid: CBW stalled, reset recovery");
                self.reset_recovery()?;
                return Err(ProtocolError::RecoveryFailed);
            }
            PortTransferStatus {
                bytes_transferred, ..
            } if bytes_transferred != 31 => {
                panic!(
                    "received short packet when sending CBW ({} != 31)",
                    bytes_transferred
                );
            }
            _ => (),
        }

        // A data phase that failed at the xHCI level: the transfer did NOT complete, whatever the
        // CSW says. Reporting it as success silently corrupts writes (#6).
        let mut data_failed = false;
        let early_residue: Option<NonZeroU32> = match data {
            DeviceReqData::In(buffer) => match self.bulk_in.transfer_read(buffer) {
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::Success,
                    ..
                }) => None,
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::ShortPacket,
                    bytes_transferred,
                }) => NonZeroU32::new(bytes_transferred),
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::Stalled,
                    bytes_transferred,
                }) => {
                    // The device rejected the command or has less data than asked: clear the halt once, then the
                    // CSW carries the result (BOT 6.7.2).
                    self.clear_halt(true);
                    NonZeroU32::new(bytes_transferred)
                }
                Ok(_) => {
                    return Err(ProtocolError::XhciError(
                        XhciClientHandleError::InvalidResponse(Invalid("unknown transfer status")),
                    ));
                }
                Err(err) => {
                    eprintln!("usbscsid: data-in failed ({err}), clearing halt");
                    data_failed = true;
                    self.clear_halt(true);
                    None
                }
            },
            DeviceReqData::Out(buffer) => match self.bulk_out.transfer_write(buffer) {
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::Success,
                    ..
                }) => None,
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::ShortPacket,
                    bytes_transferred,
                }) => NonZeroU32::new(bytes_transferred),
                Ok(PortTransferStatus {
                    kind: PortTransferStatusKind::Stalled,
                    bytes_transferred,
                }) => {
                    self.clear_halt(false);
                    NonZeroU32::new(bytes_transferred)
                }
                Ok(_) => {
                    return Err(ProtocolError::XhciError(
                        XhciClientHandleError::InvalidResponse(Invalid("unknown transfer status")),
                    ));
                }
                Err(err) => {
                    eprintln!("usbscsid: data-out failed ({err}), clearing halt");
                    data_failed = true;
                    self.clear_halt(false);
                    None
                }
            },
            DeviceReqData::NoData => None,
        };

        let mut csw_buffer = [0u8; 13];
        if let Err(err) = self.read_csw(&mut csw_buffer) {
            if data_failed {
                self.reset_recovery_force().ok();
            }
            return Err(err);
        }
        if data_failed {
            // The halt was cleared and the CSW consumed so the device is in sync again; the
            // command itself failed and must be reported as an error to the SCSI/block layer.
            eprintln!("usbscsid: command {:02x?} failed: data phase error (CSW status {})", cb, csw_buffer[12]);
            return Err(ProtocolError::ProtocolError("data phase failed"));
        }
        let csw = plain::from_bytes::<CommandStatusWrapper>(&csw_buffer).unwrap();

        let residue = early_residue.or(NonZeroU32::new(csw.data_residue));

        if csw.status == CswStatus::Failed as u8 {
            if verbose() {
                println!("CSW indicated failure (CSW {:?}, CBW {:?})", csw, cbw);
            }
        }

        if !csw.is_valid() || csw.tag != cbw.tag {
            println!("Invald CSW {:?} (for CBW {:?})", csw, cbw);
            self.reset_recovery()?;
            if self.bulk_in.status()? == EndpointStatus::Halted
                || self.bulk_out.status()? == EndpointStatus::Halted
            {
                return Err(ProtocolError::ProtocolError(
                    "Reset Recovery didn't reset endpoints",
                ));
            }
            return Err(ProtocolError::ProtocolError(
                "CSW invalid, but a recover was successful",
            ));
        }

        /*if self.bulk_in.status()? == EndpointStatus::Halted
            || self.bulk_out.status()? == EndpointStatus::Halted
        {
            println!("Trying to recover from stall");
            dbg!(self.bulk_in.status()?, self.bulk_out.status()?);
        }*/

        Ok(SendCommandStatus {
            kind: if csw.status == CswStatus::Passed as u8 {
                SendCommandStatusKind::Success
            } else if csw.status == CswStatus::Failed as u8 {
                SendCommandStatusKind::Failed
            } else {
                return Err(ProtocolError::ProtocolError(
                    "bulk-only transport phase error, or other",
                ));
            },
            residue,
        })
    }
}

pub fn bulk_only_mass_storage_reset(
    handle: &XhciClientHandle,
    if_num: u16,
) -> Result<(), XhciClientHandleError> {
    handle.device_request(
        PortReqTy::Class,
        PortReqRecipient::Interface,
        0xFF,
        0,
        if_num,
        DeviceReqData::NoData,
    )
}
pub fn get_max_lun(handle: &XhciClientHandle, if_num: u16) -> Result<u8, XhciClientHandleError> {
    let mut lun = 0u8;
    let buffer = slice::from_mut(&mut lun);
    handle.device_request(
        PortReqTy::Class,
        PortReqRecipient::Interface,
        0xFE,
        0,
        if_num,
        DeviceReqData::In(buffer),
    )?;
    Ok(lun)
}

/// Short packets and failed CSWs are normal SCSI flow (the caller reads the
/// sense data); print them only with USBSCSID_DEBUG set. An empty card
/// reader is polled every 2 s, which used to log two lines each time.
fn verbose() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("USBSCSID_DEBUG").is_some())
}
