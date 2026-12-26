use std::convert::TryFrom;
use std::ops::{Add, Deref, Div, Rem};
use std::{cmp, fmt};

use common::dma::Dma;
use common::io::Io;
use log::{debug, error, trace, warn};
use syscall::{Error, Result, EBADF, EBADFD, EINVAL, EIO, ENOSYS, ETIMEDOUT};

use self::irq_reactor::{EventDoorbell, RingId};
use self::trb::{TransferKind, Trb, TrbCompletionCode, TrbType};
use super::context::StreamContextType;
use super::{usb, EndpNum, EndpointState, PortId, Xhci};
use crate::driver_interface::{EndpDesc, EndpDirection, PortReqDirection};
use crate::xhci::scheme::ENDPOINT_RING_TRBS;

pub(super) mod event;
pub mod irq_reactor;
pub(super) mod ring;
pub(super) mod trb;

pub enum ControlFlow {
    Continue,
    Break,
}

#[derive(Clone, Copy)]
pub(super) struct DmaSliceDbg<'a, T>(pub(super) &'a Dma<[T]>);

impl<'a, T> fmt::Debug for DmaSliceDbg<'a, T> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let DmaSliceDbg(dma) = self;

        f.debug_struct("Dma")
            .field("phys_ptr", &(dma.physical() as *const u8))
            .field("virt_ptr", &(dma.deref().as_ptr() as *const u8))
            .field("length", &(dma.len() * size_of::<T>()))
            .finish()
    }
}

/// How long a control transfer may take before it is aborted.
const CONTROL_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);

impl<const N: usize> Xhci<N> {
    /// Set Command Abort (CRCR.CA) if the command ring is running (xHCI
    /// 4.6.1.2). The running command completes with Command Aborted and the
    /// ring stops with a Command Ring Stopped event.
    fn abort_command_ring(&self) {
        let mut op = self.op.lock().unwrap();
        const CRCR_CA: u32 = 1 << 2;
        const CRCR_CRR: u32 = 1 << 3;
        if op.crcr_low.read() & CRCR_CRR != 0 {
            // While the ring runs, writes ignore everything but CS and CA.
            op.crcr_low.write(CRCR_CA);
        } else {
            warn!("command ring not running; nothing to abort");
        }
    }

    /// Pushes a command TRB to the command ring, rings the doorbell, and then awaits its Command
    /// Completion Event.
    ///
    /// # Locking
    /// This function will lock `Xhci::cmd` and `Xhci::dbs`.
    pub async fn execute_command<F: FnOnce(&mut Trb, bool)>(&self, f: F) -> (Trb, Trb) {
        //TODO: find out why this bit is set earlier!
        if self.interrupt_is_pending(0) {
            debug!("The EHB bit is already set!");
            //self.force_clear_interrupt(0);
        }

        let next_event = {
            let mut command_ring = self.cmd.lock().unwrap();
            let (cmd_index, cycle) = (command_ring.next_index(), command_ring.cycle);

            debug!("Sending command with cycle bit {}", u8::from(cycle));

            {
                let command_trb = &mut command_ring.trbs[cmd_index];
                f(command_trb, cycle);
            }

            // get the future here before awaiting, to destroy the lock before deadlock
            let command_trb = &command_ring.trbs[cmd_index];
            self.next_command_completion_event_trb(
                &*command_ring,
                command_trb,
                EventDoorbell::new(self, 0, 0),
            )
        };

        // A command the controller never completes would block every later
        // command (seen on the SP3: Address Device behind a SuperSpeed hub,
        // then every Enable Slot). Like Linux, abort it after 5 s.
        let trbs = match with_deadline(next_event, std::time::Duration::from_secs(5)).await {
            Ok(trbs) => trbs,
            Err(next_event) => {
                warn!("xHC command did not complete in 5 s, aborting it");
                self.abort_command_ring();
                let trbs = next_event.await;
                // The ring stops after an abort; restart it for queued commands.
                self.dbs.lock().unwrap()[0].write(0);
                warn!(
                    "aborted command finished with completion code {}",
                    trbs.event_trb.completion_code()
                );
                trbs
            }
        };
        let event_trb = trbs.event_trb;
        crate::req_track::set_stage("command: completed");
        let command_trb = trbs.src_trb.expect("Command completion event TRBs shall always have a valid pointer to a valid source command TRB");

        assert_eq!(
            event_trb.trb_type(),
            TrbType::CommandCompletion as u8,
            "The IRQ reactor (or the xHC) gave an invalid event TRB"
        );

        (event_trb, command_trb)
    }
    pub async fn execute_control_transfer<D>(
        &self,
        port_num: PortId,
        setup: usb::Setup,
        tk: TransferKind,
        name: &str,
        mut d: D,
    ) -> Result<Trb>
    where
        D: FnMut(&mut Trb, bool) -> ControlFlow,
    {
        // Serialize control transfers per device (see Xhci::control_locks).
        // Held across the awaits below; block_on runs each request on its
        // own worker thread, so this only blocks other requests to the same
        // device.
        let control_lock = std::sync::Arc::clone(
            self.control_locks
                .lock()
                .unwrap()
                .entry(port_num)
                .or_insert_with(|| std::sync::Arc::new(std::sync::Mutex::new(()))),
        );
        crate::req_track::set_stage("control: waiting for per-device lock");
        let _control_guard = control_lock.lock().unwrap_or_else(|e| e.into_inner());
        crate::req_track::set_stage("control: building TRBs");

        let future = {
            let mut port_state = self.port_state_mut(port_num)?;
            let slot = port_state.slot;

            let mut endpoint_state = port_state
                .endpoint_states
                .get_mut(&EndpNum::new(0))
                .ok_or(Error::new(EIO))?;

            let ring = endpoint_state.ring().ok_or(Error::new(EIO))?;

            let first_index = ring.next_index();
            let (cmd, first_cycle) = (&mut ring.trbs[first_index], ring.cycle);
            // The first TRB is handed to the controller last (publish_cycle below).
            cmd.setup(setup, tk, !first_cycle);

            if tk != TransferKind::NoData {
                loop {
                    let (trb, cycle) = ring.next();
                    match d(trb, cycle) {
                        ControlFlow::Break => break,
                        ControlFlow::Continue => continue,
                    }
                }
            }

            let last_index = ring.next_index();
            let (cmd, cycle) = (&mut ring.trbs[last_index], ring.cycle);

            let interrupter = 0;
            // When the data stage is in, the status stage must be out
            let input = tk != TransferKind::In;
            let ioc = true;
            let ch = false;
            let ent = false;
            cmd.status(interrupter, input, ioc, ch, ent, cycle);
            ring.trbs[first_index].publish_cycle(first_cycle);

            {
                let base = ring.trbs.physical() as u64;
                crate::req_track::set_ctl_info(
                    slot,
                    base + first_index as u64 * 16,
                    base + last_index as u64 * 16,
                );
            }
            self.next_transfer_event_trb(
                RingId::default_control_pipe(port_num),
                ring,
                &ring.trbs[first_index],
                &ring.trbs[last_index],
                EventDoorbell::new(self, usize::from(slot), Self::def_control_endp_doorbell()),
            )
        };

        crate::req_track::set_stage("control: submitted, waiting for completion event");
        // A device that NAKs the data or status stage forever must not block this client and the port's control
        // lock for good (seen with a card reader that NAKed a redundant CLEAR_FEATURE): like Linux
        // (USB_CTRL_SET_TIMEOUT), give up after 5 s, stop the endpoint, drop the TD and report a timeout.
        let trbs = match with_deadline(future, CONTROL_TIMEOUT).await {
            Ok(trbs) => trbs,
            Err(future) => {
                warn!(
                    "{} {}: control transfer did not complete in {} s, aborting it",
                    name,
                    port_num,
                    CONTROL_TIMEOUT.as_secs()
                );
                crate::req_track::set_stage("control: timed out, aborting ep0");
                if let Err(err) = self.abort_ep0(port_num).await {
                    log::error!("port {}: aborting the control endpoint failed: {}", port_num, err);
                }
                // The Stop Endpoint normally completes the pending TD with a Stopped event; wait briefly for that
                // so the waiter is gone. If it never comes, the stale waiter is dropped (a later event for those
                // TRBs finds no owner and is discarded by the reactor).
                let _ = with_deadline(future, std::time::Duration::from_secs(1)).await;
                return Err(Error::new(ETIMEDOUT));
            }
        };
        crate::req_track::set_stage("control: completed");
        let event_trb = trbs.event_trb;
        let status_trb = trbs.src_trb.ok_or(Error::new(EIO))?;

        if event_trb.completion_code() == TrbCompletionCode::Stall as u8 {
            // A STALLed control request (e.g. SET_IDLE, which many HID
            // devices reject) halts the default control endpoint. Until it is
            // reset, every later control request on the device hangs: the
            // SP3 Type Cover and a USB keyboard stopped right after "failed
            // to set idle". Recover, then report the request as failed.
            log::warn!(
                "{} {}: STALL, resetting default control endpoint",
                name,
                port_num
            );
            if let Err(err) = self.recover_halted_ep0(port_num).await {
                log::error!(
                    "port {}: control endpoint recovery failed: {}",
                    port_num,
                    err
                );
            }
            return Err(Error::new(EIO));
        }
        handle_transfer_event_trb("CONTROL_TRANSFER", &event_trb, &status_trb)?;

        //self.event_handler_finished();

        Ok(event_trb)
    }

    /// Stop the default control endpoint (DCI 1) after a timed-out request and move its dequeue pointer past the
    /// abandoned TD (xHCI 1.2 sections 4.6.9 and 4.6.10), so the next request starts on a clean ring.
    async fn abort_ep0(&self, port_num: PortId) -> Result<()> {
        const EP0_DCI: u8 = 1;
        let slot = self
            .port_states
            .get(&port_num)
            .ok_or(Error::new(EBADFD))?
            .slot;
        // Stop Endpoint is only valid on a Running endpoint (xHCI 4.6.9); a Halted one (context state 2) answers
        // with a Context State Error and Set TR Dequeue Pointer then fails too. A Halted endpoint needs Reset
        // Endpoint first (4.6.8), which leaves it Stopped.
        let halted = matches!(
            self.get_endp_status(port_num, EndpNum::new(0)),
            Ok(crate::driver_interface::EndpointStatus::Halted)
        );
        let (event_trb, command_trb) = if halted {
            self.execute_command(|trb, cycle| trb.reset_endpoint(slot, EP0_DCI, false, cycle))
                .await
        } else {
            self.execute_command(|trb, cycle| trb.stop_endpoint(slot, EP0_DCI, false, cycle))
                .await
        };
        if let Err(err) = handle_event_trb(if halted { "RESET_ENDPOINT" } else { "STOP_ENDPOINT" }, &event_trb, &command_trb) {
            // Context state error: the endpoint was in another state than assumed (e.g. it stopped meanwhile).
            debug!("stopping the control endpoint: {err}");
        }
        let deque_ptr_and_cycle = {
            let mut port_state = self.port_state_mut(port_num)?;
            let endpoint_state = port_state
                .endpoint_states
                .get_mut(&EndpNum::new(0))
                .ok_or(Error::new(EIO))?;
            endpoint_state.ring().ok_or(Error::new(EIO))?.register()
        };
        let (event_trb, command_trb) = self
            .execute_command(|trb, cycle| {
                trb.set_tr_deque_ptr(deque_ptr_and_cycle, cycle, StreamContextType::SecondaryRing, 0, EP0_DCI, slot)
            })
            .await;
        handle_event_trb("SET_TR_DEQUEUE_PTR", &event_trb, &command_trb)?;
        log::info!("port {}: control endpoint aborted and recovered", port_num);
        Ok(())
    }

    /// Reset a halted default control endpoint (DCI 1) and move its dequeue
    /// pointer past the failed TD (xHCI 1.2 section 4.6.8).
    async fn recover_halted_ep0(&self, port_num: PortId) -> Result<()> {
        const EP0_DCI: u8 = 1;
        let slot = self
            .port_states
            .get(&port_num)
            .ok_or(Error::new(EBADFD))?
            .slot;

        let (event_trb, command_trb) = self
            .execute_command(|trb, cycle| {
                trb.reset_endpoint(slot, EP0_DCI, false, cycle);
            })
            .await;
        handle_event_trb("RESET_ENDPOINT", &event_trb, &command_trb)?;

        let deque_ptr_and_cycle = {
            let mut port_state = self.port_state_mut(port_num)?;
            let endpoint_state = port_state
                .endpoint_states
                .get_mut(&EndpNum::new(0))
                .ok_or(Error::new(EIO))?;
            endpoint_state.ring().ok_or(Error::new(EIO))?.register()
        };

        let (event_trb, command_trb) = self
            .execute_command(|trb, cycle| {
                trb.set_tr_deque_ptr(
                    deque_ptr_and_cycle,
                    cycle,
                    // No streams on EP0: SCT must be 0 (xHCI 6.4.3.9).
                    StreamContextType::SecondaryRing,
                    0,
                    EP0_DCI,
                    slot,
                )
            })
            .await;
        handle_event_trb("SET_TR_DEQUEUE_PTR", &event_trb, &command_trb)?;
        log::info!("port {}: default control endpoint recovered", port_num);
        Ok(())
    }
    /// NOTE: There has to be AT LEAST one successful invocation of `d`, that actually updates the
    /// TRB (it could be a NO-OP in the worst case).
    /// The function is also required to set the Interrupt on Completion flag, or this function
    /// will never complete.
    pub async fn execute_transfer<D>(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        stream_id: u16,
        name: &str,
        mut d: D,
    ) -> Result<Trb>
    where
        D: FnMut(&mut Trb, bool) -> ControlFlow,
    {
        let mut port_state = self.port_state_mut(port_num)?;

        let slot = port_state.slot;

        let (doorbell_data_stream, doorbell_data_no_stream) = {
            let endp_desc = port_state
                .get_endp_desc(endp_num)
                .ok_or(Error::new(EBADFD))?;

            //TODO: clean this up
            (
                Self::endp_doorbell(endp_num, endp_desc, stream_id),
                Self::endp_doorbell(endp_num, endp_desc, 0),
            )
        };

        let endp_state = port_state
            .endpoint_states
            .get_mut(&endp_num)
            .ok_or(Error::new(EBADF))?;

        let (has_streams, ring) = match endp_state {
            EndpointState {
                transfer: super::RingOrStreams::Ring(ref mut ring),
                ..
            } => (false, ring),
            EndpointState {
                transfer: super::RingOrStreams::Streams(stream_ctx_array),
                ..
            } => (
                true,
                stream_ctx_array
                    .rings
                    .get_mut(&1)
                    .ok_or(Error::new(EBADF))?,
            ),
        };

        // Index of the first TRB of this TD. A TD of several TRBs (a buffer crossing a 64 KiB
        // boundary) ends early with a Short Packet event on an EARLIER TRB (ISP is set on all of
        // them); the waiter must match the whole TD, not just the last TRB, or such a read hangs
        // forever (SP3 #16: axged bulk-in stalled, endpoint never completed).
        let mut first_index: Option<usize> = None;
        let mut first_cycle = false;
        let future = loop {
            let last_index = ring.next_index();
            let is_first = first_index.is_none();
            first_index.get_or_insert(last_index);
            let (trb, cycle) = (&mut ring.trbs[last_index], ring.cycle);
            if is_first {
                first_cycle = cycle;
            }

            // The first TRB of the TD is written with the not-yet-owned cycle bit and handed over last.
            match d(trb, if is_first { !cycle } else { cycle }) {
                ControlFlow::Break => {
                    if let Some(fi) = first_index {
                        ring.trbs[fi].publish_cycle(first_cycle);
                    }
                    break self.next_transfer_event_trb(
                        RingId {
                            port: port_num,
                            endpoint_num: endp_num,
                            stream_id,
                        },
                        ring,
                        &ring.trbs[first_index.unwrap_or(last_index)],
                        &ring.trbs[last_index],
                        EventDoorbell::new(
                            self,
                            usize::from(slot),
                            if has_streams {
                                doorbell_data_stream
                            } else {
                                doorbell_data_no_stream
                            },
                        ),
                    );
                }
                ControlFlow::Continue => continue,
            }
        };

        drop(port_state);

        let trbs = future.await;
        let event_trb = trbs.event_trb;
        let transfer_trb = trbs.src_trb.ok_or(Error::new(EIO))?;

        handle_transfer_event_trb("EXECUTE_TRANSFER", &event_trb, &transfer_trb)?;

        // FIXME: EDTLA if event data was set
        if event_trb.completion_code() != TrbCompletionCode::ShortPacket as u8
            && event_trb.transfer_length() != 0
        {
            error!("Event trb didn't yield a short packet, but some bytes were not transferred");
            return Err(Error::new(EIO));
        }

        // TODO: Handle event data
        trace!("EVENT DATA: {:?}", event_trb.event_data());

        Ok(event_trb)
    }
    pub(super) async fn device_req_no_data(&self, port: PortId, req: usb::Setup) -> Result<()> {
        trace!("DEVICE_REQ_NO_DATA port {}, req: {:?}", port, req);

        self.execute_control_transfer(
            port,
            req,
            TransferKind::NoData,
            "DEVICE_REQ_NO_DATA",
            |_, _| ControlFlow::Break,
        )
        .await?;
        Ok(())
    }

    fn port_state_mut(
        &self,
        port: PortId,
    ) -> Result<crate::chmap::WriteGuard<'_, PortId, super::PortState<N>>> {
        self.port_states.get_mut(&port).ok_or(Error::new(EBADF))
    }

    /// Drop the cached transfer buffers of a port (detach / reconfigure).
    pub(crate) fn free_dma_pool(&self, port: PortId) {
        self.dma_pool.lock().unwrap().retain(|(p, _), _| *p != port);
        self.xfer_seq.lock().unwrap().retain(|(p, _), _| *p != port);
    }

    /// A buffer of at least `len` bytes for this endpoint. Taken out of the
    /// pool (so it is exclusively ours), or newly allocated and zeroed. A
    /// reused buffer is NOT zeroed: reads overwrite it and only the bytes
    /// the device wrote are copied out; writes use only their own length.
    fn take_dma(&self, port: PortId, endp: EndpNum, len: usize) -> Result<Dma<[u8]>> {
        if let Some(bufs) = self.dma_pool.lock().unwrap().get_mut(&(port, endp)) {
            if let Some(i) = bufs.iter().position(|b| b.len() >= len) {
                return Ok(bufs.swap_remove(i));
            }
            // All too small: drop them and grow.
            bufs.clear();
        }
        unsafe { self.alloc_dma_zeroed_unsized(len) }
    }

    /// Return a buffer after its transfer completed normally. If another
    /// request put one back meanwhile, keep the larger.
    fn put_dma(&self, port: PortId, endp: EndpNum, buf: Dma<[u8]>) {
        // One buffer per transfer that can be in flight (xfer handles allow
        // several); keep a few, drop the rest.
        let mut pool = self.dma_pool.lock().unwrap();
        let bufs = pool.entry((port, endp)).or_default();
        if bufs.len() < 4 {
            bufs.push(buf);
        }
    }

    pub(super) async fn transfer_read(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &mut [u8],
    ) -> Result<(u8, u32)> {
        let (cc, bytes, _seq) = self.transfer_read_seq(port_num, endp_num, buf).await?;
        Ok((cc, bytes))
    }
    pub(super) async fn transfer_read_seq(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        buf: &mut [u8],
    ) -> Result<(u8, u32, u64)> {
        if buf.is_empty() {
            return Err(Error::new(EINVAL));
        }
        let len = buf.len();
        let dma_buffer = self.take_dma(port_num, endp_num, len)?;

        let (completion_code, bytes_transferred, dma_buffer, seq) = self
            .transfer(
                port_num,
                endp_num,
                Some(dma_buffer),
                len,
                PortReqDirection::DeviceToHost,
            )
            .await?;

        // Only what the device wrote (uncached memory is slow to read).
        let dma_buffer = dma_buffer.unwrap();
        let n = cmp::min(bytes_transferred as usize, len);
        buf[..n].copy_from_slice(&dma_buffer[..n]);
        self.put_dma(port_num, endp_num, dma_buffer);
        Ok((completion_code, bytes_transferred, seq))
    }
    pub(super) async fn transfer_write(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        sbuf: &[u8],
    ) -> Result<(u8, u32)> {
        if sbuf.is_empty() {
            return Err(Error::new(EINVAL));
        }
        let mut dma_buffer = self.take_dma(port_num, endp_num, sbuf.len())?;
        dma_buffer[..sbuf.len()].copy_from_slice(sbuf);

        trace!(
            "TRANSFER_WRITE port {} ep {}, buffer at {:p}, size {}, dma buffer {:?}",
            port_num,
            endp_num.get(),
            sbuf.as_ptr(),
            sbuf.len(),
            DmaSliceDbg(&dma_buffer)
        );

        let (completion_code, bytes_transferred, dma_buffer, _seq) = self
            .transfer(
                port_num,
                endp_num,
                Some(dma_buffer),
                sbuf.len(),
                PortReqDirection::HostToDevice,
            )
            .await?;
        if let Some(dma_buffer) = dma_buffer {
            self.put_dma(port_num, endp_num, dma_buffer);
        }
        Ok((completion_code, bytes_transferred))
    }
    pub const fn def_control_endp_doorbell() -> u32 {
        1
    }
    pub(super) fn endp_doorbell(endp_num: EndpNum, desc: &EndpDesc, stream_id: u16) -> u32 {
        let db_target = desc.xhci_dci();
        let db_task_id: u16 = stream_id;

        (u32::from(db_task_id) << 16) | u32::from(db_target)
    }
    // TODO: Rename DeviceReqData to something more general.
    pub(super) async fn transfer(
        &self,
        port_num: PortId,
        endp_num: EndpNum,
        dma_buf: Option<Dma<[u8]>>,
        // Bytes to transfer; the buffer may be larger (reused).
        len: usize,
        direction: PortReqDirection,
    ) -> Result<(u8, u32, Option<Dma<[u8]>>, u64)> {
        let mut port_state = self
            .port_states
            .get_mut(&port_num)
            .ok_or(Error::new(EBADFD))?;

        let endp_desc: &EndpDesc = port_state
            .get_endp_desc(endp_num)
            .ok_or(Error::new(EBADFD))?;

        let direction = endp_desc.direction();

        if endp_desc.is_isoch() {
            return Err(Error::new(ENOSYS));
        }

        if EndpDirection::from(direction) != endp_desc.direction() {
            return Err(Error::new(EBADF));
        }

        let max_packet_size = endp_desc.max_packet_size;
        let max_transfer_size = 65536u32;

        let (buffer, idt, estimated_td_size) = {
            let (buffer, idt) = if dma_buf.as_ref().map(|_| len).unwrap_or(0) <= 8
                && max_packet_size >= 8
                && direction != EndpDirection::In
            {
                dma_buf
                    .as_ref()
                    .map(|sbuf| {
                        let mut bytes = [0u8; 8];
                        bytes[..len].copy_from_slice(&sbuf[..len]);
                        (u64::from_le_bytes(bytes), true)
                    })
                    .unwrap_or((0, false))
            } else {
                (
                    dma_buf.as_ref().map(|dma| dma.physical()).unwrap_or(0) as u64,
                    false,
                )
            };
            let estimated_td_size = cmp::min(
                u8::try_from(div_round_up(len, max_transfer_size as usize) * size_of::<Trb>())
                    .ok()
                    .unwrap_or(0x1F),
                0x1F,
            ); // one trb per td
            (buffer, idt, estimated_td_size)
        };

        let stream_id = 1u16;

        let mut bytes_left = len;
        // Queue order on this endpoint's ring: assigned while the ring is
        // locked (inside execute_transfer), when the last TRB is written.
        let mut seq = 0u64;
        let mut trb_addr: u64 = buffer;
        // Leave room for the link TRB and one transfer still in flight
        // (+1: splitting at 64 KiB boundaries can add a TRB).
        if div_round_up(bytes_left, max_transfer_size as usize) + 1 > ENDPOINT_RING_TRBS / 2 {
            return Err(Error::new(EINVAL));
        }

        drop(port_state);

        crate::stats::set_next_dir(if direction == EndpDirection::In {
            crate::stats::DIR_IN
        } else {
            crate::stats::DIR_OUT
        });
        let event = self
            .execute_transfer(
                port_num,
                endp_num,
                stream_id,
                "CUSTOM_TRANSFER",
                |trb, cycle| {
                    // Each TRB covers the next piece of the buffer and may
                    // not cross a 64 KiB boundary (xHCI 4.11.7.1). Every TRB
                    // used to point at the start of the buffer, so transfers
                    // over 64 KiB read into / wrote from its first 64 KiB.
                    let len = if idt {
                        bytes_left as u32
                    } else {
                        let to_boundary = 0x1_0000 - (trb_addr & 0xFFFF) as usize;
                        cmp::min(
                            bytes_left,
                            cmp::min(max_transfer_size as usize, to_boundary),
                        ) as u32
                    };

                    // set the interrupt on completion (IOC) flag for the last trb.
                    let ioc = bytes_left <= len as usize;
                    let chain = !ioc;

                    // TD Size: packets still to come after this TRB, 0 on the
                    // last TRB of the TD (xHCI 4.11.2.4). It used to be 16
                    // for every TRB.
                    let remaining = bytes_left - len as usize;
                    let estimated_td_size = cmp::min(
                        div_round_up(remaining, usize::from(max_packet_size).max(1)),
                        0x1F,
                    ) as u8;

                    let interrupter = 0;
                    let ent = false;
                    let isp = true;
                    let bei = false;
                    trb.normal(
                        trb_addr,
                        len,
                        cycle,
                        estimated_td_size,
                        interrupter,
                        ent,
                        isp,
                        chain,
                        ioc,
                        idt,
                        bei,
                    );

                    bytes_left -= len as usize;
                    if !idt {
                        trb_addr += u64::from(len);
                    }

                    if bytes_left != 0 {
                        ControlFlow::Continue
                    } else {
                        // Per endpoint, so a client sees consecutive numbers
                        // for its endpoint (the ring lock is held here).
                        let mut seqs = self.xfer_seq.lock().unwrap();
                        let counter = seqs.entry((port_num, endp_num)).or_insert(0);
                        *counter += 1;
                        seq = *counter;
                        ControlFlow::Break
                    }
                },
            )
            .await?;
        //self.event_handler_finished();

        let bytes_transferred = dma_buf
            .as_ref()
            .map(|_| (len as u32).saturating_sub(event.transfer_length()))
            .unwrap_or(0);

        Ok((event.completion_code(), bytes_transferred, dma_buf, seq))
    }
    /// Notifies the xHC that the current event handler has finished, so that new interrupts can be
    /// sent. This is required after each invocation of `Self::execute_command`.
    ///
    /// # Locking
    /// This function locks `Xhci::run`.
    pub fn event_handler_finished(&self) {
        trace!("Event handler finished");
        // write 1 to EHB to clear it
        self.run.lock().unwrap().ints[0]
            .erdp_low
            .writef(1 << 3, true);
    }
}

pub fn handle_event_trb(name: &str, event_trb: &Trb, command_trb: &Trb) -> Result<()> {
    if event_trb.completion_code() == TrbCompletionCode::Success as u8 {
        Ok(())
    } else {
        error!(
            "{} command (TRB {:?}) failed with event trb {:?}",
            name, command_trb, event_trb
        );
        Err(Error::new(EIO))
    }
}
pub fn handle_transfer_event_trb(name: &str, event_trb: &Trb, transfer_trb: &Trb) -> Result<()> {
    if event_trb.completion_code() == TrbCompletionCode::Success as u8
        || event_trb.completion_code() == TrbCompletionCode::ShortPacket as u8
    {
        Ok(())
    } else {
        error!(
            "{} transfer {:?} failed with event {:?}",
            name, transfer_trb, event_trb
        );
        Err(Error::new(EIO))
    }
}

pub fn div_round_up<T>(a: T, b: T) -> T
where
    T: Add<Output = T> + Div<Output = T> + Rem<Output = T> + PartialEq + From<u8> + Copy,
{
    if a % b != T::from(0u8) {
        a / b + T::from(1u8)
    } else {
        a / b
    }
}

/// Await `fut` for at most `timeout`; on expiry, give the future back so the
/// caller can keep waiting after recovery. The executor only re-polls when
/// woken, so a helper thread wakes it at the deadline.
async fn with_deadline<F: std::future::Future>(
    fut: F,
    timeout: std::time::Duration,
) -> std::result::Result<F::Output, std::pin::Pin<Box<F>>> {
    struct Deadline<F: std::future::Future> {
        fut: Option<std::pin::Pin<Box<F>>>,
        deadline: std::time::Instant,
        timer_started: bool,
    }
    impl<F: std::future::Future> std::future::Future for Deadline<F> {
        type Output = std::result::Result<F::Output, std::pin::Pin<Box<F>>>;
        fn poll(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<Self::Output> {
            let this = &mut *self;
            if let std::task::Poll::Ready(out) = this.fut.as_mut().unwrap().as_mut().poll(cx) {
                return std::task::Poll::Ready(Ok(out));
            }
            if std::time::Instant::now() >= this.deadline {
                return std::task::Poll::Ready(Err(this.fut.take().unwrap()));
            }
            if !this.timer_started {
                this.timer_started = true;
                register_deadline_wake(this.deadline, cx.waker().clone());
            }
            std::task::Poll::Pending
        }
    }
    Deadline {
        fut: Some(Box::pin(fut)),
        deadline: std::time::Instant::now() + timeout,
        timer_started: false,
    }
    .await
}

/// One shared timer thread for `with_deadline`, started on first use.
/// (A thread per command, created while xhcid forks driver processes,
/// coincided with usbhidd crashing at startup.)
fn register_deadline_wake(deadline: std::time::Instant, waker: std::task::Waker) {
    use std::sync::{Mutex, OnceLock};
    static PENDING: OnceLock<Mutex<Vec<(std::time::Instant, std::task::Waker)>>> = OnceLock::new();
    let mut started = false;
    let pending = PENDING.get_or_init(|| {
        started = true;
        Mutex::new(Vec::new())
    });
    pending.lock().unwrap().push((deadline, waker));
    if started {
        std::thread::Builder::new()
            .name("xhcid-deadlines".into())
            .spawn(move || loop {
                std::thread::sleep(std::time::Duration::from_millis(100));
                let now = std::time::Instant::now();
                let due: Vec<_> = {
                    let mut list = pending.lock().unwrap();
                    let (due, rest): (Vec<_>, Vec<_>) =
                        list.drain(..).partition(|(d, _)| *d <= now);
                    *list = rest;
                    due
                };
                for (_, waker) in due {
                    waker.wake();
                }
            })
            .expect("xhcid: failed to start deadline thread");
    }
}
