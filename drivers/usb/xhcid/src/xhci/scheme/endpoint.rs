use std::io::{self, Seek};

use common::io::Io;
use syscall::{
    Error, Result, EBADF, EBADFD, EBADMSG, EINVAL, EIO, EISDIR, ENOENT, EOPNOTSUPP, EPIPE, EPROTO,
    O_DIRECTORY, O_STAT,
};

use super::{handle_event_trb, usb, EndpNum, Handle, PortId, Xhci};
use crate::driver_interface::{
    EndpDirection, EndpointStatus, PortReqDirection, PortState, PortTransferStatus,
    PortTransferStatusKind, XhciEndpCtlDirection, XhciEndpCtlReq, XhciEndpCtlRes,
};
use crate::xhci::context::{
    self, StreamContextType, SLOT_CONTEXT_STATE_MASK, SLOT_CONTEXT_STATE_SHIFT,
};
use crate::xhci::trb::TrbCompletionCode;
use crate::xhci::RingOrStreams;

#[derive(Clone, Copy, Debug)]
pub enum EndpIfState {
    Init,
    WaitingForDataPipe {
        direction: XhciEndpCtlDirection,
        bytes_transferred: u32,
        bytes_to_transfer: u32,
    },
    WaitingForStatus,
    WaitingForTransferResult(PortTransferStatus),
}

/// Subdirs of an endpoint
#[derive(Debug)]
pub enum EndpointHandleTy {
    /// portX/endpoints/Y/data. Allows clients to read and write data associated with ctl requests.
    Data,

    /// portX/endpoints/Y/status
    Ctl,

    /// portX/endpoints/Y/xfer: stateless; every read/write is one transfer
    /// (see `XhciClientHandle::open_endpoint_xfer`). Any number may be open
    /// per endpoint and used concurrently.
    Xfer,

    /// portX/endpoints/Y/
    Root(Vec<u8>), // content
}

#[derive(Clone, Copy, Debug)]
pub enum PortTransferState {
    /// Ready to read or write to do another transfer
    Ready,

    /// Transfer has completed, and the status has to be read.
    WaitingForStatusReq(PortTransferStatus),
}

impl<const N: usize> Xhci<N> {
    async fn reset_endpoint(&self, port_num: PortId, endp_num: EndpNum, tsp: bool) -> Result<()> {
        // Copy what we need and drop the port_states guard before awaiting.
        let (slot, endp_xhci_dci) = {
            let port_state = self.port_states.get(&port_num).ok_or(Error::new(EBADFD))?;
            let endp_desc = port_state
                .get_endp_desc(endp_num)
                .ok_or(Error::new(EBADFD))?;
            (port_state.slot, endp_desc.xhci_dci())
        };

        let (event_trb, command_trb) = self
            .execute_command(|trb, cycle| {
                trb.reset_endpoint(slot, endp_xhci_dci, tsp, cycle);
            })
            .await;
        //self.event_handler_finished();

        handle_event_trb("RESET_ENDPOINT", &event_trb, &command_trb)
    }

    /// implements open() for /port<n>/endpoints/<n>
    ///
    /// # Arguments
    /// - 'port_num: [PortId]' - The port number specified in the scheme path
    /// - 'endpoint_num: [EndpNum]' - The endpoint number to access
    /// - 'flags: [usize]'    - The flags parameter passed to open()
    ///
    /// # Returns
    /// This function returns a [Result] containing either:
    ///
    /// - [Handle::Port]     - The handle was opened successfully
    /// - [EISDIR]          - open() was called on this scheme endpoint, but no directory-specific flags were passed to open
    /// - [ENOENT]           - The scheme is valid, but there is no port associated with the given port_num
    fn open_handle_endpoint_root(
        &self,
        port_num: PortId,
        endpoint_num: EndpNum,
        flags: usize,
    ) -> Result<Handle> {
        if flags & O_DIRECTORY == 0 && flags & O_STAT == 0 {
            return Err(Error::new(EISDIR));
        }

        let port_state = self
            .port_states
            .get_mut(&port_num)
            .ok_or(Error::new(ENOENT))?;

        /*if self.dev_ctx.contexts[port_state.slot as usize].endpoints.get(endpoint_num as usize).ok_or(Error::new(ENOENT))?.a.read() & 0b111 != 1 {
            return Err(Error::new(ENXIO)); // TODO: Find a proper error code for "endpoint not initialized".
        }*/

        if !port_state.endpoint_states.contains_key(&endpoint_num) {
            return Err(Error::new(ENOENT));
        }
        let contents = "ctl\ndata\n".as_bytes().to_owned();

        Ok(Handle::Endpoint(
            port_num,
            endpoint_num,
            EndpointHandleTy::Root(contents),
        ))
    }

    /// implements open() for /port<n>/endpoints/<n>/data and /port<n>/endpoints/<n>/ctl
    ///
    /// # Arguments
    /// - 'port_num: [PortId]' - The port number specified in the scheme path
    /// - 'endpoint_num: [EndpNum]' - The endpoint number to access
    /// - 'handle_type: [String]' - The type of the handle
    /// - 'flags: [usize]'    - The flags parameter passed to open()
    ///
    /// # Returns
    /// This function returns a [Result] containing either:
    ///
    /// - [Handle::Port]     - The handle was opened successfully
    /// - [EISDIR]          - open() was called on this scheme endpoint, but no directory-specific flags were passed to open
    /// - [ENOENT]           - The scheme is valid, but there is no port associated with the given port_num, or no endpoint with the given endpoint_num
    pub(super) fn open_handle_single_endpoint(
        &self,
        port_num: PortId,
        endpoint_num: EndpNum,
        handle_type: String,
        flags: usize,
    ) -> Result<Handle> {
        match handle_type.as_str() {
            "root" => self.open_handle_endpoint_root(port_num, endpoint_num, flags),
            "ctl" | "data" | "xfer" => {
                if flags & O_DIRECTORY != 0 && flags & O_STAT == 0 {
                    return Err(Error::new(EISDIR));
                }

                let mut port_state = self
                    .port_states
                    .get_mut(&port_num)
                    .ok_or(Error::new(ENOENT))?;

                let Some(ep_state) = port_state.endpoint_states.get_mut(&endpoint_num) else {
                    return Err(Error::new(ENOENT));
                };
                // The transfer state machine is per endpoint, not per handle:
                // a client that died mid-transfer (killed while blocked in an
                // interrupt or bulk read) leaves it half-way, and every later
                // ctl request would fail with EBADF. A fresh ctl open starts
                // over.
                if handle_type == "ctl" && !matches!(ep_state.driver_if_state, EndpIfState::Init) {
                    log::warn!(
                        "port {port_num} endpoint {endpoint_num:?}: reopened mid-transfer ({:?}), resetting",
                        ep_state.driver_if_state
                    );
                    ep_state.driver_if_state = EndpIfState::Init;
                    ep_state.flush_pending = true;
                }
                drop(port_state);

                let st = match handle_type.as_str() {
                    "ctl" => EndpointHandleTy::Ctl,
                    "data" => EndpointHandleTy::Data,
                    "xfer" => EndpointHandleTy::Xfer,
                    _ => return Err(Error::new(ENOENT)),
                };
                Ok(Handle::Endpoint(port_num, endpoint_num, st))
            }
            _ => panic!(
                "Scheme parser returned an invalid string '{}' for the endpoint handle type",
                handle_type
            ),
        }
    }

    pub fn get_endp_status(&self, port_num: PortId, endp_num: EndpNum) -> Result<EndpointStatus> {
        let port_state = self.port_states.get(&port_num).ok_or(Error::new(EBADFD))?;

        let slot = port_state.slot;

        let endp_xhci_dci = if endp_num.get() != 0 {
            //TODO: simplify this
            let endp_desc = port_state
                .dev_desc
                .as_ref()
                .unwrap()
                .config_descs
                .get(0)
                .ok_or(Error::new(EIO))?
                .interface_descs
                .get(0)
                .ok_or(Error::new(EIO))?
                .endpoints
                .get(endp_num.index().unwrap())
                .ok_or(Error::new(EBADFD))?;
            endp_desc.xhci_dci()
        } else {
            1
        };

        let raw = self
            .dev_ctx
            .contexts
            .get(slot as usize)
            .ok_or(Error::new(EBADFD))?
            .endpoints[endp_xhci_dci as usize - 1]
            .a
            .read()
            & context::ENDPOINT_CONTEXT_STATUS_MASK;

        Ok(match raw {
            0 => EndpointStatus::Disabled,
            1 => EndpointStatus::Enabled,
            2 => EndpointStatus::Halted,
            3 => EndpointStatus::Stopped,
            4 => EndpointStatus::Error,
            _ => return Err(Error::new(EIO)),
        })
    }
    pub async fn on_req_reset_device(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        clear_feature: bool,
    ) -> Result<()> {
        if self.get_endp_status(port_num, endp_num)? != EndpointStatus::Halted {
            return Err(Error::new(EPROTO));
        }
        // Change the endpoint state from anything, but most likely HALTED (otherwise resetting
        // would be quite meaningless), to stopped.
        log::info!("port {port_num} endpoint {endp_num:?}: reset request: Reset Endpoint");
        self.reset_endpoint(port_num, endp_num, false).await?;
        log::info!("port {port_num} endpoint {endp_num:?}: reset request: Set TR Dequeue");
        self.restart_endpoint(port_num, endp_num).await?;
        log::info!("port {port_num} endpoint {endp_num:?}: reset request: endpoint restarted (clear_feature {clear_feature})");

        if clear_feature {
            let endp_addr = {
                let port_state = self.port_states.get(&port_num).ok_or(Error::new(EBADFD))?;
                if endp_num.get() == 0 {
                    0u8
                } else {
                    port_state
                        .get_endp_desc(endp_num)
                        .ok_or(Error::new(EBADFD))?
                        .address
                }
            };
            self.device_req_no_data(
                port_num,
                usb::Setup {
                    kind: 0b0000_0010, // endpoint recipient
                    request: 0x01,     // CLEAR_FEATURE
                    value: 0x00,       // ENDPOINT_HALT
                    index: u16::from(endp_addr),
                    length: 0,
                },
            )
            .await?;
        }
        Ok(())
    }
    pub async fn restart_endpoint(&self, port_num: PortId, endp_num: EndpNum) -> Result<()> {
        // Move the TR dequeue pointer past the failed TD before ringing the
        // doorbell (xHCI 4.6.8/4.6.10). Ringing first re-executed the stalled
        // TRB, producing an orphaned error event. Release the port_states
        // guard before awaiting set_tr_deque_ptr, which re-locks port_states.
        let deque_ptr_and_cycle = {
            let mut port_state = self
                .port_states
                .get_mut(&port_num)
                .ok_or(Error::new(EBADFD))?;
            let endpoint_state = port_state
                .endpoint_states
                .get_mut(&endp_num)
                .ok_or(Error::new(EBADFD))?;
            let ring = match &mut endpoint_state.transfer {
                RingOrStreams::Ring(ref mut ring) => ring,
                RingOrStreams::Streams(ref mut arr) => {
                    arr.rings.get_mut(&1).ok_or(Error::new(EBADFD))?
                }
            };
            ring.register()
        };

        self.set_tr_deque_ptr(port_num, endp_num, deque_ptr_and_cycle)
            .await?;

        Ok(())
    }
    pub fn endp_direction(&self, port_num: PortId, endp_num: EndpNum) -> Result<EndpDirection> {
        if endp_num.get() == 0 {
            return Ok(EndpDirection::Bidirectional);
        } else {
            Ok(self
                .port_states
                .get(&port_num)
                .ok_or(Error::new(EIO))?
                .dev_desc
                .as_ref()
                .unwrap()
                .config_descs
                .first()
                .ok_or(Error::new(EIO))?
                .interface_descs
                .first()
                .ok_or(Error::new(EIO))?
                .endpoints
                .get(endp_num.index().unwrap())
                .ok_or(Error::new(EIO))?
                .direction())
        }
    }
    /// Drop every TRB still queued on an endpoint (left by a client that
    /// died mid-transfer): Stop Endpoint, then move the dequeue pointer to
    /// the ring's enqueue position.
    async fn flush_endpoint(&self, port_num: PortId, endp_num: EndpNum) -> Result<()> {
        let (slot, dci) = {
            let port_state = self.port_states.get(&port_num).ok_or(Error::new(EBADFD))?;
            let endp_desc = port_state
                .get_endp_desc(endp_num)
                .ok_or(Error::new(EBADFD))?;
            (port_state.slot, endp_desc.xhci_dci())
        };
        log::info!(
            "port {port_num} endpoint {endp_num:?} before flush: {}",
            self.dump_endpoint(port_num, slot, dci)
        );
        // Set TR Dequeue Pointer is only valid in the Stopped (or Error) state, and which command gets there
        // depends on where the endpoint is now (xHCI 4.6.9, 4.6.8): Stop Endpoint only works on a Running
        // endpoint, a Halted one (e.g. after a bulk STALL) needs Reset Endpoint. Sending Stop to a Halted
        // endpoint fails with Context State Error and the Set TR Dequeue then fails too, which left the next
        // request stuck forever.
        match self.get_endp_status(port_num, endp_num) {
            Ok(EndpointStatus::Halted) | Ok(EndpointStatus::Error) => {
                if let Err(err) = self.reset_endpoint(port_num, endp_num, false).await {
                    log::warn!("port {port_num} endpoint {endp_num:?}: reset of halted endpoint failed: {err}");
                }
            }
            Ok(EndpointStatus::Stopped) | Ok(EndpointStatus::Disabled) => {}
            Ok(EndpointStatus::Enabled) | Err(_) => {
                let (event_trb, command_trb) = self
                    .execute_command(|trb, cycle| trb.stop_endpoint(slot, dci, false, cycle))
                    .await;
                if let Err(err) = handle_event_trb("STOP_ENDPOINT", &event_trb, &command_trb) {
                    // Context state error: it was already stopped (or halted meanwhile).
                    log::debug!("stop endpoint: {err}");
                    if matches!(self.get_endp_status(port_num, endp_num), Ok(EndpointStatus::Halted) | Ok(EndpointStatus::Error)) {
                        self.reset_endpoint(port_num, endp_num, false).await.ok();
                    }
                }
            }
        }
        let deque = {
            let mut port_state = self
                .port_states
                .get_mut(&port_num)
                .ok_or(Error::new(EBADFD))?;
            let ep = port_state
                .endpoint_states
                .get_mut(&endp_num)
                .ok_or(Error::new(EBADFD))?;
            match &mut ep.transfer {
                RingOrStreams::Ring(ring) => ring.register(),
                RingOrStreams::Streams(_) => return Err(Error::new(EOPNOTSUPP)),
            }
        };
        self.set_tr_deque_ptr(port_num, endp_num, deque).await?;
        log::info!("port {port_num} endpoint {endp_num:?}: stale transfers dropped");
        Ok(())
    }
    pub async fn set_tr_deque_ptr(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        deque_ptr_and_cycle: u64,
    ) -> Result<()> {
        // Copy what we need and drop the port_states guard before awaiting.
        let (slot, endp_xhci_dci, has_streams) = {
            let port_state = self.port_states.get(&port_num).ok_or(Error::new(EBADFD))?;
            let endp_desc = port_state
                .get_endp_desc(endp_num)
                .ok_or(Error::new(EBADFD))?;
            let has_streams = matches!(
                port_state
                    .endpoint_states
                    .get(&endp_num)
                    .map(|e| &e.transfer),
                Some(RingOrStreams::Streams(_))
            );
            (port_state.slot, endp_desc.xhci_dci(), has_streams)
        };
        // Without streams, SCT and Stream ID must be 0 (xHCI 6.4.3.9);
        // SCT=1 here made the command fail with a TRB Error.
        let (sct, stream_id) = if has_streams {
            (StreamContextType::PrimaryRing, 1)
        } else {
            (StreamContextType::SecondaryRing, 0)
        };

        let (event_trb, command_trb) = self
            .execute_command(|trb, cycle| {
                trb.set_tr_deque_ptr(
                    deque_ptr_and_cycle,
                    cycle,
                    sct,
                    stream_id,
                    endp_xhci_dci,
                    slot,
                )
            })
            .await;
        //self.event_handler_finished();

        handle_event_trb("SET_TR_DEQUEUE_PTR", &event_trb, &command_trb)
    }
    pub async fn on_write_endp_ctl(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &[u8],
    ) -> Result<usize> {
        let flush = {
            let mut port_state = self
                .port_states
                .get_mut(&port_num)
                .ok_or(Error::new(EBADF))?;
            let ep = port_state
                .endpoint_states
                .get_mut(&endp_num)
                .ok_or(Error::new(EBADF))?;
            std::mem::take(&mut ep.flush_pending)
        };
        if flush {
            if let Err(err) = self.flush_endpoint(port_num, endp_num).await {
                log::warn!(
                    "port {port_num} endpoint {endp_num:?}: flushing stale transfers failed: {err}"
                );
            }
        }
        let mut port_state = self
            .port_states
            .get_mut(&port_num)
            .ok_or(Error::new(EBADF))?;

        let ep_if_state = &mut port_state
            .endpoint_states
            .get_mut(&endp_num)
            .ok_or(Error::new(EBADF))?
            .driver_if_state;

        crate::stats::inc(&crate::stats::JSON_DE);
        let req = serde_json::from_slice::<XhciEndpCtlReq>(buf).or(Err(Error::new(EBADMSG)))?;
        match &req {
            XhciEndpCtlReq::Transfer { direction, .. } => crate::stats::inc(match direction {
                XhciEndpCtlDirection::In => &crate::stats::REQ_XFER_IN,
                XhciEndpCtlDirection::Out => &crate::stats::REQ_XFER_OUT,
                XhciEndpCtlDirection::NoData => &crate::stats::REQ_XFER_NODATA,
            }),
            _ => crate::stats::inc(&crate::stats::REQ_CTL_OTHER),
        }
        match req {
            XhciEndpCtlReq::Status => match ep_if_state {
                state @ EndpIfState::Init => *state = EndpIfState::WaitingForStatus,
                other => {
                    return Err(Error::new(EBADF));
                }
            },
            XhciEndpCtlReq::Reset { no_clear_feature } => match ep_if_state {
                EndpIfState::Init => {
                    // Release the port_states write guard before get_endp_status / reset_endpoint /
                    // restart_endpoint lock the same entry (self-deadlock otherwise, base#12 pattern).
                    drop(port_state);
                    self.on_req_reset_device(port_num, endp_num, !no_clear_feature)
                        .await?
                }
                other => {
                    return Err(Error::new(EBADF));
                }
            },
            XhciEndpCtlReq::Transfer { direction, count } => match ep_if_state {
                state @ EndpIfState::Init => {
                    if direction == XhciEndpCtlDirection::NoData {
                        // Drop the port_states guard before transfer() locks it again.
                        drop(port_state);
                        // Yield the result directly because no bytes have to be sent or received
                        // beforehand.
                        let (completion_code, bytes_transferred, _, _) = self
                            .transfer(port_num, endp_num, None, 0, PortReqDirection::DeviceToHost)
                            .await?;
                        if bytes_transferred > 0 {
                            return Err(Error::new(EIO));
                        }
                        let result = Self::transfer_result(completion_code, 0);

                        let mut port_state = self
                            .port_states
                            .get_mut(&port_num)
                            .ok_or(Error::new(EBADF))?;
                        let new_state = &mut port_state
                            .endpoint_states
                            .get_mut(&endp_num)
                            .ok_or(Error::new(EBADF))?
                            .driver_if_state;
                        *new_state = EndpIfState::WaitingForTransferResult(result)
                    } else {
                        *state = EndpIfState::WaitingForDataPipe {
                            direction,
                            bytes_to_transfer: count,
                            bytes_transferred: 0,
                        };
                    }
                }
                other => {
                    return Err(Error::new(EBADF));
                }
            },
            other => {
                return Err(Error::new(EBADF));
            }
        }
        Ok(buf.len())
    }
    fn transfer_result(completion_code: u8, bytes_transferred: u32) -> PortTransferStatus {
        let kind = if completion_code == TrbCompletionCode::Success as u8 {
            PortTransferStatusKind::Success
        } else if completion_code == TrbCompletionCode::ShortPacket as u8 {
            PortTransferStatusKind::ShortPacket
        } else if completion_code == TrbCompletionCode::Stall as u8 {
            PortTransferStatusKind::Stalled
        } else {
            PortTransferStatusKind::Unknown
        };
        PortTransferStatus {
            kind,
            bytes_transferred,
        }
    }
    /// Maps a completed transfer to a result for the stateless xfer handle.
    fn xfer_status(completion_code: u8) -> Result<()> {
        if completion_code == TrbCompletionCode::Success as u8
            || completion_code == TrbCompletionCode::ShortPacket as u8
        {
            Ok(())
        } else if completion_code == TrbCompletionCode::Stall as u8 {
            Err(Error::new(EPIPE))
        } else {
            Err(Error::new(EIO))
        }
    }
    /// Read on an xfer handle: `buf` = 8 bytes sequence + data space. Returns
    /// 8 + bytes transferred.
    pub async fn on_xfer_read(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &mut [u8],
    ) -> Result<usize> {
        if buf.len() <= 8 {
            return Err(Error::new(EINVAL));
        }
        let (head, data) = buf.split_at_mut(8);
        let (completion_code, bytes, seq) =
            self.transfer_read_seq(port_num, endp_num, data).await?;
        head.copy_from_slice(&seq.to_le_bytes());
        Self::xfer_status(completion_code)?;
        Ok(8 + bytes as usize)
    }
    pub async fn on_xfer_write(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &[u8],
    ) -> Result<usize> {
        let (completion_code, bytes) = self.transfer_write(port_num, endp_num, buf).await?;
        Self::xfer_status(completion_code)?;
        Ok(bytes as usize)
    }
    /// Back to `Init` after a failed data phase (see the callers).
    fn reset_endp_if_state(&self, port_num: PortId, endp_num: EndpNum) {
        // Read the endpoint state BEFORE taking the port_states write guard (get_endp_status locks it too).
        // A STALLed (Halted) endpoint is recovered by the client's Reset request (Reset Endpoint, Set TR
        // Dequeue, CLEAR_FEATURE), which is the flow validated on the reader behind a hub: flushing first
        // changed the endpoint state under that request (it then sees a non-Halted endpoint) and the
        // next request hung. Only a failure that leaves the endpoint un-halted may leave stale TDs.
        let halted = matches!(
            self.get_endp_status(port_num, endp_num),
            Ok(EndpointStatus::Halted)
        );
        if let Some(mut port_state) = self.port_states.get_mut(&port_num) {
            if let Some(ep) = port_state.endpoint_states.get_mut(&endp_num) {
                log::warn!(
                    "port {port_num} endpoint {endp_num:?}: data phase failed in {:?}, resetting the transfer state",
                    ep.driver_if_state
                );
                ep.driver_if_state = EndpIfState::Init;
                ep.flush_pending = !halted;
            }
        }
    }

    pub async fn on_write_endp_data(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &[u8],
    ) -> Result<usize> {
        let mut port_state = self
            .port_states
            .get_mut(&port_num)
            .ok_or(Error::new(EBADFD))?;
        let mut endpoint_state = port_state
            .endpoint_states
            .get_mut(&endp_num)
            .ok_or(Error::new(EBADFD))?;

        let ep_if_state = &mut endpoint_state.driver_if_state;

        match ep_if_state {
            &mut EndpIfState::WaitingForDataPipe {
                direction: XhciEndpCtlDirection::Out,
                bytes_to_transfer: total_bytes_to_transfer,
                bytes_transferred,
            } => {
                if buf.len() > total_bytes_to_transfer as usize - bytes_transferred as usize {
                    return Err(Error::new(EINVAL));
                }
                drop(port_state);
                let (completion_code, some_bytes_transferred) =
                    match self.transfer_write(port_num, endp_num, buf).await {
                        Ok(v) => v,
                        Err(err) => {
                            // A failed data phase must not leave the endpoint's transfer state
                            // machine half-way (WaitingForDataPipe): every later ctl request
                            // would fail with EBADF and the device (the SD root) would be dead
                            // for good. Start over; the client sees the error.
                            self.reset_endp_if_state(port_num, endp_num);
                            return Err(err);
                        }
                    };
                let result = Self::transfer_result(completion_code, some_bytes_transferred);

                // To avoid having to read from the Ctl interface file, the client should stop
                // invoking further data transfer calls if any single transfer returns fewer bytes
                // than requested.

                let mut port_state = self
                    .port_states
                    .get_mut(&port_num)
                    .ok_or(Error::new(EBADFD))?;
                let mut endpoint_state = port_state
                    .endpoint_states
                    .get_mut(&endp_num)
                    .ok_or(Error::new(EBADFD))?;
                let ep_if_state = &mut endpoint_state.driver_if_state;

                if let &mut EndpIfState::WaitingForDataPipe {
                    direction: XhciEndpCtlDirection::Out,
                    bytes_to_transfer,
                    ref mut bytes_transferred,
                } = ep_if_state
                {
                    if *bytes_transferred + some_bytes_transferred == bytes_to_transfer
                        || completion_code != TrbCompletionCode::Success as u8
                    {
                        *ep_if_state = EndpIfState::WaitingForTransferResult(result);
                    } else {
                        *bytes_transferred += some_bytes_transferred;
                    }
                } else {
                    unreachable!()
                }
                Ok(some_bytes_transferred as usize)
            }
            _ => return Err(Error::new(EBADF)),
        }
    }
    pub(super) fn read_port_state(&self, port_num: PortId, buf: &mut [u8], offset: usize) -> Result<usize> {
        let ps = self.port_states.get(&port_num).ok_or(Error::new(EBADF))?;
        let ctx = self
            .dev_ctx
            .contexts
            .get(ps.slot as usize)
            .ok_or(Error::new(EBADF))?;
        let state =
            ((ctx.slot.d.read() & SLOT_CONTEXT_STATE_MASK) >> SLOT_CONTEXT_STATE_SHIFT) as u8;

        let string = match state {
            0 => Some(PortState::EnabledOrDisabled),
            1 => Some(PortState::Default),
            2 => Some(PortState::Addressed),
            3 => Some(PortState::Configured),
            _ => None,
        }
        .as_ref()
        .map(PortState::as_str)
        .unwrap_or("unknown")
        .as_bytes();

        Ok(Xhci::<N>::write_dyn_string(string, buf, offset))
    }

    pub fn on_read_endp_ctl(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &mut [u8],
    ) -> Result<usize> {
        let res: XhciEndpCtlRes = {
            let mut port_state = self
                .port_states
                .get_mut(&port_num)
                .ok_or(Error::new(EBADF))?;

            let ep_if_state = &mut port_state
                .endpoint_states
                .get_mut(&endp_num)
                .ok_or(Error::new(EBADF))?
                .driver_if_state;

            match ep_if_state {
                &mut EndpIfState::Init => XhciEndpCtlRes::Idle,

                state @ &mut EndpIfState::WaitingForStatus => {
                    *state = EndpIfState::Init;
                    // Release port_states write guard before get_endp_status reads it.
                    drop(port_state);
                    XhciEndpCtlRes::Status(self.get_endp_status(port_num, endp_num)?)
                }
                &mut EndpIfState::WaitingForDataPipe { .. } => XhciEndpCtlRes::Pending,
                &mut EndpIfState::WaitingForTransferResult(status) => {
                    *ep_if_state = EndpIfState::Init;
                    XhciEndpCtlRes::TransferResult(status)
                }
            }
        };

        let mut cursor = io::Cursor::new(buf);
        crate::stats::inc(&crate::stats::JSON_SER);
        serde_json::to_writer(&mut cursor, &res).or(Err(Error::new(EIO)))?;
        Ok(cursor.seek(io::SeekFrom::Current(0)).unwrap() as usize)
    }
    pub async fn on_read_endp_data(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &mut [u8],
    ) -> Result<usize> {
        let mut port_state = self
            .port_states
            .get_mut(&port_num)
            .ok_or(Error::new(EBADF))?;

        let mut ep_if_state = &mut port_state
            .endpoint_states
            .get_mut(&endp_num)
            .ok_or(Error::new(EBADF))?
            .driver_if_state;

        match ep_if_state {
            &mut EndpIfState::WaitingForDataPipe {
                direction: XhciEndpCtlDirection::In,
                bytes_transferred,
                bytes_to_transfer: total_bytes_to_transfer,
            } => {
                if buf.len() > total_bytes_to_transfer as usize - bytes_transferred as usize {
                    return Err(Error::new(EINVAL));
                }

                drop(port_state);
                let (completion_code, some_bytes_transferred) =
                    match self.transfer_read(port_num, endp_num, buf).await {
                        Ok(v) => v,
                        Err(err) => {
                            // A failed data phase must not leave the endpoint's transfer state
                            // machine half-way (WaitingForDataPipe): every later ctl request
                            // would fail with EBADF and the device (the SD root) would be dead
                            // for good. Start over; the client sees the error.
                            self.reset_endp_if_state(port_num, endp_num);
                            return Err(err);
                        }
                    };

                // Just as with on_write_endp_data, a client issuing multiple reads must always
                // stop reading if one read returns fewer bytes than expected.

                let result = Self::transfer_result(completion_code, some_bytes_transferred);

                let mut port_state = self
                    .port_states
                    .get_mut(&port_num)
                    .ok_or(Error::new(EBADF))?;

                let mut ep_state = port_state
                    .endpoint_states
                    .get_mut(&endp_num)
                    .ok_or(Error::new(EBADF))?;

                let ep_if_state = &mut ep_state.driver_if_state;

                if let &mut EndpIfState::WaitingForDataPipe {
                    direction: XhciEndpCtlDirection::In,
                    bytes_to_transfer,
                    ref mut bytes_transferred,
                } = ep_if_state
                {
                    if *bytes_transferred + some_bytes_transferred == bytes_to_transfer
                        || completion_code != TrbCompletionCode::Success as u8
                    {
                        *ep_if_state = EndpIfState::WaitingForTransferResult(result);
                    } else {
                        *bytes_transferred += some_bytes_transferred;
                    }
                } else {
                    unreachable!()
                }
                Ok(some_bytes_transferred as usize)
            }
            _ => return Err(Error::new(EBADF)),
        }
    }
}
