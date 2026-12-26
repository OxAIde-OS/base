use std::future::Future;
use std::io::prelude::*;
use std::os::unix::io::AsRawFd;
use std::pin::Pin;
use std::sync::{Arc, Mutex};
use std::task;

use common::io::Io as _;
use crossbeam_channel::{Receiver, Sender};
use event::RawEventQueue;
use log::{debug, error, info, trace, warn};
use pcid_interface::irq_helpers::InterruptVector;

use super::event::EventRing;
use super::ring::Ring;
use super::trb::{Trb, TrbCompletionCode, TrbType};
use crate::xhci::device::enumerator::DeviceEnumerationRequest;
use crate::xhci::doorbell::Doorbell;
use crate::xhci::{EndpNum, PortId, Xhci};

/// Short-term states (as in, they are removed when the waker is consumed, but probably pushed back
/// by the future unless it completed).
#[derive(Debug)]
pub struct State {
    waker: task::Waker,
    kind: StateKind,
    message: Arc<Mutex<Option<NextEventTrb>>>,
    is_isoch_or_vf: bool,
    timing: Arc<crate::stats::Timing>,
}

impl State {
    fn finish(self, message: Option<NextEventTrb>) {
        *self.message.lock().unwrap() = message;
        self.timing
            .woken
            .store(crate::stats::now_ns(), std::sync::atomic::Ordering::Relaxed);
        trace!("Waking up future with waker: {:?}", self.waker);
        self.waker.wake();
    }
}

#[derive(Debug)]
pub struct NextEventTrb {
    pub event_trb: Trb,
    pub src_trb: Option<Trb>,
}

// TODO: Perhaps all of the transfer rings used by the xHC should be stored linearly, and then
// indexed using this struct instead.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct RingId {
    pub port: PortId,
    pub endpoint_num: EndpNum,
    pub stream_id: u16,
}
impl RingId {
    pub const fn default_control_pipe(port: PortId) -> Self {
        Self {
            port,
            endpoint_num: EndpNum::new(0),
            stream_id: 0,
        }
    }
}

/// The state specific to a TRB-type. Since some of the event TDs may asynchronously appear, for
/// example the Command Completion Event and the Transfer Event TDs, they have to be
/// distinguishable. Luckily, the xHC also gives us the actual (physical) pointer to the source
/// TRB, from the command ring, unless the event TD has one the completion codes Ring Underrun,
/// Ring Overrun, or VF Event Ring Full Error. When these errors are encountered, it simply
/// indicates that the commands causing the errors continue to be pending, and thus no information
/// is lost.
#[derive(Clone, Copy, Debug)]
pub enum StateKind {
    CommandCompletion {
        phys_ptr: u64,
    },
    Transfer {
        first_phys_ptr: u64,
        last_phys_ptr: u64,
        ring_id: RingId,
    },
    Other(TrbType),
}

impl StateKind {
    pub fn trb_type(&self) -> TrbType {
        match self {
            &Self::CommandCompletion { .. } => TrbType::CommandCompletion,
            &Self::Transfer { .. } => TrbType::Transfer,
            &Self::Other(ty) => ty,
        }
    }
}

pub struct IrqReactor<const N: usize> {
    hci: Arc<Xhci<N>>,
    irq_file: Option<InterruptVector>,
    irq_receiver: Receiver<NewPendingTrb>,
    device_enumerator_sender: Sender<DeviceEnumerationRequest>,
    states: Vec<State>,
    /// Transfer events that matched no waiting state yet. The controller can
    /// execute a TRB as soon as it is written to a running ring, before the
    /// waiter has been registered (seen with QEMU usb-host passthrough). Keep
    /// such completions so the waiter can pick them up when it arrives,
    /// instead of dropping them and leaving the transfer hung forever.
    early_events: std::collections::VecDeque<(Trb, std::time::Instant)>,
    /// Diagnostics: the last transfer events seen and what became of them.
    recent: [Option<EventRec>; RECENT_EVENTS],
    recent_next: usize,
    dump_seen: u64,
    /// Doorbell watchdog (Cadence only, see `doorbell_watchdog`): when each endpoint was last re-rung, and the
    /// time of the last scan.
    wd_last: std::collections::HashMap<(u8, u8), std::time::Instant>,
    wd_scan: std::time::Instant,
    // TODO: Since the IRQ reactor is the only part of this driver that gets event TRBs, perhaps
    // the event ring should be owned here?
}

pub type NewPendingTrb = State;

const RECENT_EVENTS: usize = 16;

/// One transfer event for the diagnostic dump.
#[derive(Clone, Copy)]
struct EventRec {
    ms: u64,
    slot: u8,
    ep: u8,
    ptr: Option<u64>,
    code: u8,
    fate: &'static str,
}

enum EventProcessResult {
    NoEvent,
    EventRingFull,
    RegularEvent,
}

impl<const N: usize> IrqReactor<N> {
    pub fn new(hci: Arc<Xhci<N>>, irq_file: Option<InterruptVector>) -> Self {
        let device_enumerator_sender = hci.device_enumerator_sender.clone();
        let irq_receiver = hci.irq_reactor_receiver.clone();

        Self {
            hci,
            irq_file,
            irq_receiver,
            device_enumerator_sender,
            states: Vec::new(),
            early_events: std::collections::VecDeque::new(),
            recent: [None; RECENT_EVENTS],
            recent_next: 0,
            dump_seen: 0,
            wd_last: std::collections::HashMap::new(),
            wd_scan: std::time::Instant::now(),
        }
    }
    // TODO: Configure the amount of time wait when no more work can be done (for IRQ-less polling).
    fn pause(&self) {
        // No thread::sleep: on Redox a timed wait occasionally never wakes
        // (see executor.rs), and a reactor stuck in one stops every USB
        // device at once. On the SP3 all of USB (network, mouse, keyboard)
        // froze during sustained network traffic. Yield instead; this keeps
        // a core busy while USB is idle until interrupts or the kernel bug
        // are fixed.
        std::thread::yield_now();
    }
    fn run_polling(mut self) -> ! {
        debug!("Running IRQ reactor in polling mode.");
        let hci_clone = Arc::clone(&self.hci);

        let mut event_trb_index = {
            hci_clone
                .primary_event_ring
                .lock()
                .unwrap()
                .ring
                .next_index()
        };

        'trb_loop: loop {
            self.pause();
            self.dump_if_requested(event_trb_index);
            self.doorbell_watchdog(event_trb_index);

            // Pick up newly registered waiters even when no new event arrives,
            // so one whose completion was already buffered isn't left waiting.
            self.handle_requests();
            self.sweep_dead_rings();

            let mut event_ring = hci_clone.primary_event_ring.lock().unwrap();

            loop {
                match self.process_one_event(&mut event_ring, &mut event_trb_index) {
                    EventProcessResult::NoEvent | EventProcessResult::EventRingFull => {
                        continue 'trb_loop
                    }
                    EventProcessResult::RegularEvent => {}
                }
            }
        }
    }

    fn mask_interrupts(&mut self) {
        let mut run = self.hci.run.lock().unwrap();

        debug!("Masking interrupts!");

        if !run.ints[0].iman.readf(1 << 1) {
            warn!("Attempted to mask interrupts when they were already disabled!")
        }

        run.ints[0].iman.writef(1 << 1, false);
    }

    fn unmask_interrupts(&mut self) {
        let mut run = self.hci.run.lock().unwrap();

        debug!("unmasking interrupts!");
        if run.ints[0].iman.readf(1 << 1) {
            warn!("Attempted to unmask interrupts when they were already enabled!")
        }

        run.ints[0].iman.writef(1 << 1, true);
    }

    fn run_with_irq_file(mut self) -> ! {
        info!("IRQ reactor: interrupt driven ({})", if self.hci.uses_msi() { "MSI" } else { "INTx" });

        let hci_clone = Arc::clone(&self.hci);
        let event_queue =
            RawEventQueue::new().expect("xhcid irq_reactor: failed to create IRQ event queue");
        let irq_fd = self.irq_file.as_ref().unwrap().irq_handle().as_raw_fd();
        event_queue
            .subscribe(irq_fd as usize, 0, event::EventFlags::READ)
            .unwrap();
        // Waiters register through a channel, not an fd. One whose completion
        // event was already consumed (kept in `early_events`) would otherwise
        // wait for the next unrelated interrupt; a short timer picks it up.
        // It also covers a lost interrupt.
        let mut timer = std::fs::File::options()
            .read(true)
            .write(true)
            .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
            .expect("xhcid irq_reactor: cannot open timer");
        let timer_fd = timer.as_raw_fd() as usize;
        event_queue
            .subscribe(timer_fd, 1, event::EventFlags::READ)
            .unwrap();
        arm_timer(&mut timer, 5);

        let mut event_trb_index = {
            hci_clone
                .primary_event_ring
                .lock()
                .unwrap()
                .ring
                .next_index()
        };

        let (mut wakeups, mut irqs, mut last_report) = (0u64, 0u64, std::time::Instant::now());
        loop {
            let event = event_queue.next_event().unwrap();
            let loop_t0 = crate::stats::now_ns();
            self.dump_if_requested(event_trb_index);
            self.doorbell_watchdog(event_trb_index);
            if event.fd == timer_fd {
                crate::stats::inc(&crate::stats::WAKE_TIMER);
                let mut buf = [0u8; core::mem::size_of::<syscall::TimeSpec>()];
                let _ = timer.read(&mut buf);
                let busy = !self.states.is_empty() || !self.early_events.is_empty();
                arm_timer(&mut timer, if busy { 5 } else { 100 });
            }

            if event.fd != timer_fd {
                crate::stats::inc(&crate::stats::WAKE_IRQ);
            }

            // Non-blocking: 8 bytes when an interrupt is pending, else 0.
            let mut count = [0u8; 8];
            let pending = matches!(
                self.irq_file.as_mut().unwrap().irq_handle().read(&mut count),
                Ok(8)
            );

            // Clear the interrupt status *before* draining the event ring
            // (xHCI 4.17.5; Linux and FreeBSD do the same): an event the
            // controller writes after the drain then raises IP again and a new
            // interrupt. Clearing after the drain dropped the interrupt of any
            // event that arrived in between, and its completion waited for the
            // fallback timer (up to 100 ms; Ultra96-V2 USB Ethernet ran at
            // ~20 transfers/s).
            //
            // USBSTS.EINT (bit 3, RW1C) is set with every interrupt. Plain
            // write: a read-modify-write would also clear the other RW1C bits.
            self.hci.op.lock().unwrap().usb_sts.write(1 << 3);
            // IP is RW1C. The spec says MSI clears it by itself, but on the
            // SP3's Lynx Point xHCI it stayed set after the first MSI and no
            // further interrupt came. Clearing it is harmless either way.
            {
                let mut run = self.hci.run.lock().unwrap();
                if run.ints[0].iman.readf(1) {
                    run.ints[0].iman.writef(1, true);
                }
            }

            self.handle_requests();
            self.sweep_dead_rings();
            {
                let mut event_ring = hci_clone.primary_event_ring.lock().unwrap();
                loop {
                    let ev_t0 = crate::stats::now_ns();
                    match self.process_one_event(&mut event_ring, &mut event_trb_index) {
                        EventProcessResult::NoEvent => break,
                        EventProcessResult::EventRingFull => break,
                        EventProcessResult::RegularEvent => {
                            let dt = crate::stats::now_ns() - ev_t0;
                            crate::stats::add(&crate::stats::EV_NS_SUM, dt);
                            crate::stats::inc(&crate::stats::EV_N);
                            crate::stats::max(&crate::stats::EV_NS_MAX, dt);
                        }
                    }
                }
            }

            // EHB is set when the controller raises an interrupt and blocks
            // further ones until software clears it (RW1C, ERDP bit 3). Write
            // the whole 64-bit ERDP, low then high, with EHB set: like Linux.
            // `event_handler_finished` writes only the low dword, which the
            // SP3's Lynx Point xHCI ignores (64-bit registers latch on the
            // high write), so EHB stayed set and only one MSI ever came.
            {
                // The next unprocessed TRB. `EventRing::erdp()` is the ring's
                // cursor, one ahead of it once `next_index` has run; writing
                // that made dequeue = enqueue + 1, which the controller reads
                // as a full ring (EventRingFull on every interrupt).
                let event_ring = hci_clone.primary_event_ring.lock().unwrap();
                let ptr = event_ring.ring.trbs.physical() as u64
                    + (event_trb_index * core::mem::size_of::<Trb>()) as u64;
                let mut run = self.hci.run.lock().unwrap();
                run.ints[0].erdp_low.write(ptr as u32 | (1 << 3));
                run.ints[0].erdp_high.write((ptr >> 32) as u32);
            }


            wakeups += 1;
            if pending {
                irqs += 1;
            }
            self.note_gauges(loop_t0);
            if last_report.elapsed() >= std::time::Duration::from_secs(30) {
                info!("IRQ reactor: {wakeups} wakeups, {irqs} interrupts in 30 s");
                self.log_state_kinds();
                crate::stats::report();
                wakeups = 0;
                irqs = 0;
                last_report = std::time::Instant::now();
            }

            if pending {
                let _ = self.irq_file.as_mut().unwrap().irq_handle().write(&count);
            }
        }
    }

    /// Per-wake-up gauges for the stats line (old-tracker#27).
    fn note_gauges(&self, loop_t0: u64) {
        use crate::stats::*;
        let (sl, el) = (self.states.len() as u64, self.early_events.len() as u64);
        STATES_LEN.store(sl, std::sync::atomic::Ordering::Relaxed);
        EARLY_LEN.store(el, std::sync::atomic::Ordering::Relaxed);
        max(&STATES_MAX, sl);
        max(&EARLY_MAX, el);
        let dt = now_ns() - loop_t0;
        add(&LOOP_NS_SUM, dt);
        inc(&LOOP_N);
        max(&LOOP_NS_MAX, dt);
    }

    /// Once per stats interval: states by kind and the age of the oldest waiter (doorbell rung -> now).
    fn log_state_kinds(&self) {
        let (mut cmd, mut xfer, mut other) = (0usize, 0usize, 0usize);
        let mut oldest = 0u64;
        let now = crate::stats::now_ns();
        let mut rings: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
        for s in &self.states {
            match s.kind {
                StateKind::CommandCompletion { .. } => cmd += 1,
                StateKind::Transfer { ring_id, .. } => {
                    xfer += 1;
                    *rings
                        .entry(format!("p{:?}e{:?}s{}", ring_id.port, ring_id.endpoint_num, ring_id.stream_id))
                        .or_insert(0) += 1;
                }
                StateKind::Other(_) => other += 1,
            }
            let rung = s.timing.rung.load(std::sync::atomic::Ordering::Relaxed);
            if rung != 0 && now > rung {
                oldest = oldest.max((now - rung) / 1_000_000);
            }
        }
        crate::stats::OLDEST_WAITER_MS.store(oldest, std::sync::atomic::Ordering::Relaxed);
        info!(
            "IRQ reactor gauges: states {} (command {cmd}, transfer {xfer}, other {other}), early events {}, oldest waiter {oldest} ms; transfer states per ring: {:?}",
            self.states.len(),
            self.early_events.len(),
            rings
        );
    }

    fn process_one_event(
        &mut self,
        event_ring: &mut EventRing,
        event_trb_index: &mut usize,
    ) -> EventProcessResult {
        let event_trb = &mut event_ring.ring.trbs[*event_trb_index];

        if event_trb.completion_code() == TrbCompletionCode::Invalid as u8 {
            //hci_clone.event_handler_finished();
            return EventProcessResult::NoEvent;
        }
        // The event is valid: read its other fields only after that.
        crate::xhci::barrier::dma_rmb();

        trace!(
            "Found event TRB at index {} with type {} and cycle bit {}: {:?}",
            event_trb_index,
            event_trb.trb_type(),
            u8::from(event_trb.cycle()),
            event_trb
        );

        if self.check_event_ring_full(event_trb.clone()) {
            info!("Had to resize event TRB, retrying...");
            //hci_clone.event_handler_finished();
            return EventProcessResult::EventRingFull;
        }

        trace!("Handling requests");
        self.handle_requests();
        trace!("Requests handled");

        match event_trb.trb_type() {
            _ if event_trb.trb_type() == TrbType::PortStatusChange as u8 => {
                trace!("Received a port status change!");
                self.handle_port_status_change(event_trb.clone())
            } //TODO Handle the other unprompted events
            _ if event_trb.trb_type() == TrbType::CommandCompletion as u8
                && event_trb.completion_code() == TrbCompletionCode::CommandRingStopped as u8 =>
            {
                // Posted after a Command Abort. Its TRB pointer is the next
                // queued command, so matching it would fail that command.
                info!("command ring stopped (after abort)");
            }
            _ => {
                trace!("Received a non-status trb");
                self.acknowledge(event_trb.clone());
            }
        }

        crate::stats::inc(&crate::stats::EVENTS);
        event_trb.reserved(false);

        self.update_erdp(&*event_ring);
        self.hci.event_handler_finished();

        *event_trb_index = event_ring.ring.next_index();

        EventProcessResult::RegularEvent
    }

    /// Handles device attach/detach events as indicated by a PortStatusChange
    fn handle_port_status_change(&mut self, trb: Trb) {
        if let Some(root_hub_port_num) = trb.port_status_change_port_id() {
            let port_id = PortId {
                root_hub_port_num,
                route_string: 0,
            };
            info!("Port status change event on port {}", port_id);
            self.device_enumerator_sender
                .send(DeviceEnumerationRequest { port_id })
                .unwrap_or_else(|_| {
                    panic!(
                        "Failed to transmit device numeration request on port {}",
                        port_id
                    )
                });

            crate::xhci::device::enumerator::notify_enumerator();
            {
                let mut ports = self.hci.ports.lock().unwrap();
                let root_port_index = port_id.root_hub_port_index();
                if root_port_index >= ports.len() {
                    warn!(
                        "Received out of bounds transmit device numeration request on root index {} at port {} [port len was: {}]",
                        root_port_index, port_id, ports.len()
                    );
                    return;
                }

                let port = &mut ports[root_port_index];
                info!("Port {}: PORTSC {:#x} at status change", port_id, port.read());
                port.clear_changes();
                // A USB3 link that failed (seen with an AX88179 Ethernet
                // dongle ~3 s into boot on the Surface Pro 3) parks the port
                // in SS.Inactive (PLS 6) with no device connected; only a
                // warm reset brings it back, then the device reconnects and
                // is enumerated again (as Linux's hub driver does). A few
                // tries per port, so a broken device can't loop forever.
                const PLS_SS_INACTIVE: u8 = 6;
                static WARM_RESETS: [std::sync::atomic::AtomicU8; 32] =
                    [const { std::sync::atomic::AtomicU8::new(0) }; 32];
                if port.state() == PLS_SS_INACTIVE {
                    let tries = &WARM_RESETS[root_port_index % 32];
                    if tries.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 5 {
                        warn!("Port {}: link in SS.Inactive, warm reset", port_id);
                        port.set_wpr();
                    } else {
                        warn!("Port {}: link in SS.Inactive, giving up after 5 warm resets", port_id);
                    }
                }
            }
        } else {
            warn!(
                "Received a TRB of type {}, which was unexpected",
                trb.trb_type()
            )
        }
    }

    fn update_erdp(&self, event_ring: &EventRing) {
        let dequeue_pointer_and_dcs = event_ring.erdp();
        let dequeue_pointer = dequeue_pointer_and_dcs & 0xFFFF_FFFF_FFFF_FFFE;
        assert_eq!(
            dequeue_pointer & 0xFFFF_FFFF_FFFF_FFF0,
            dequeue_pointer,
            "unaligned ERDP received from primary event ring"
        );

        trace!("Updated ERDP to {:#0x}", dequeue_pointer);

        self.hci.run.lock().unwrap().ints[0]
            .erdp_low
            .write(dequeue_pointer as u32);
        self.hci.run.lock().unwrap().ints[0]
            .erdp_high
            .write((dequeue_pointer >> 32) as u32);
    }
    fn sweep_dead_rings(&mut self) {
        let mut index = 0;
        while index < self.states.len() {
            let dead = match self.states[index].kind {
                StateKind::Transfer { ring_id, .. } => {
                    // Use contains_key (table lock only) so the reactor never
                    // blocks behind a worker thread holding a port_states guard.
                    !self.hci.port_states.contains_key(&ring_id.port)
                }
                _ => false,
            };
            if dead {
                let state = self.states.remove(index);
                log::debug!("Completing transfer waiter for detached port: {:?}", state.kind);
                state.finish(Some(NextEventTrb {
                    event_trb: Trb {
                        data_low: common::io::Mmio::new(0),
                        data_high: common::io::Mmio::new(0),
                        status: common::io::Mmio::new(0),
                        control: common::io::Mmio::new(0),
                    },
                    src_trb: None,
                }));
            } else {
                index += 1;
            }
        }
    }

    fn handle_requests(&mut self) {
        let new: Vec<State> = self
            .irq_receiver
            .try_iter()
            .inspect(|req| trace!("Received request: {:X?}", req))
            .collect();
        // Early completions are claimed within milliseconds; anything older
        // belongs to no one and must not match a later transfer that reuses
        // the same ring slot after the ring wraps.
        let now = std::time::Instant::now();
        let mut dropped: Vec<Trb> = Vec::new();
        self.early_events.retain(|(trb, at)| {
            let keep = now.duration_since(*at) < std::time::Duration::from_secs(2);
            if !keep {
                dropped.push(trb.clone());
            }
            keep
        });
        for trb in dropped {
            crate::stats::inc(&crate::stats::EARLY_DROPPED);
            warn!(
                "xhcid: dropped an unclaimed transfer event after 2 s: slot {} ep {} ptr {:x?} cc {}",
                trb.event_slot(), trb.endpoint_id(), trb.transfer_event_trb_pointer(), trb.completion_code()
            );
            self.note_event(&trb, "dropped (2 s retention)");
        }
        for state in new {
            // A ring slot can only be in flight for one transfer at a time. An
            // older pending state on the same ring whose TRB range overlaps the
            // new one is stale (its completion was consumed elsewhere, or its
            // request was abandoned). Left in place it would capture the new
            // transfer's completion once the ring wraps, hanging that transfer.
            if let StateKind::Transfer {
                ring_id,
                first_phys_ptr,
                last_phys_ptr,
            } = state.kind
            {
                let before = self.states.len();
                self.states.retain(|old| match old.kind {
                    StateKind::Transfer {
                        ring_id: old_ring,
                        first_phys_ptr: old_first,
                        last_phys_ptr: old_last,
                    } if old_ring == ring_id => {
                        let contains = |f: u64, l: u64, p: u64| {
                            if f <= l {
                                p >= f && p <= l
                            } else {
                                p >= f || p <= l
                            }
                        };
                        !(contains(first_phys_ptr, last_phys_ptr, old_first)
                            || contains(first_phys_ptr, last_phys_ptr, old_last)
                            || contains(old_first, old_last, first_phys_ptr))
                    }
                    _ => true,
                });
                let removed = before - self.states.len();
                if removed > 0 {
                    warn!(
                        "xhcid: dropped {} stale transfer state(s) on {:?}",
                        removed, ring_id
                    );
                }
            }
            if let StateKind::Transfer {
                ring_id,
                first_phys_ptr,
                last_phys_ptr,
            } = state.kind
            {
                let in_range = |p: u64| {
                    if first_phys_ptr <= last_phys_ptr {
                        p >= first_phys_ptr && p <= last_phys_ptr
                    } else {
                        p >= first_phys_ptr || p <= last_phys_ptr
                    }
                };
                let early = self.early_events.iter().position(|(e, _)| {
                    e.transfer_event_trb_pointer().is_some_and(|p| {
                        in_range(p) && self.hci.get_transfer_trb(p, ring_id).is_some()
                    })
                });
                if let Some(i) = early {
                    let (event_trb, _) = self.early_events.remove(i).unwrap();
                    self.note_event(&event_trb, "claimed from early_events");
                    let phys_ptr = event_trb.transfer_event_trb_pointer().unwrap();
                    let src_trb = self.hci.get_transfer_trb(phys_ptr, ring_id);
                    crate::stats::inc(&crate::stats::XFER_EARLY_CLAIMED);
                    info!("xhcid: matched an early completion on {:?}", ring_id);
                    state.finish(Some(NextEventTrb {
                        src_trb,
                        event_trb,
                    }));
                    continue;
                }
            }
            self.states.push(state);
        }
    }
    /// Diagnostics: remember a transfer event and what became of it.
    fn note_event(&mut self, trb: &Trb, fate: &'static str) {
        self.recent[self.recent_next] = Some(EventRec {
            ms: crate::stats::now_ns() / 1_000_000,
            slot: trb.event_slot(),
            ep: trb.endpoint_id(),
            ptr: trb.transfer_event_trb_pointer(),
            code: trb.completion_code(),
            fate,
        });
        self.recent_next = (self.recent_next + 1) % RECENT_EVENTS;
    }

    /// Diagnostics: if the request watchdog found a stuck request, log the
    /// controller, event ring, waiter and endpoint state at warn level.
    /// Only reads (try_lock for the contended ones); one atomic load when idle.
    fn dump_if_requested(&mut self, event_trb_index: usize) {
        let Some(reasons) = crate::req_track::take_dump_requests(&mut self.dump_seen) else {
            return;
        };
        warn!("xhcid DUMP: {} stuck request(s): {:?}", reasons.len(), reasons);
        let now_ms = crate::stats::now_ns() / 1_000_000;
        {
            let usbsts = self.hci.op.lock().unwrap().usb_sts.read();
            let (iman, erdp) = {
                let run = self.hci.run.lock().unwrap();
                (
                    run.ints[0].iman.read(),
                    (u64::from(run.ints[0].erdp_high.read()) << 32)
                        | u64::from(run.ints[0].erdp_low.read()),
                )
            };
            warn!(
                "  USBSTS {:#x} IMAN {:#x} ERDP {:#x}; reactor: {} waiters, {} early events",
                usbsts, iman, erdp, self.states.len(), self.early_events.len()
            );
        }
        {
            let ring = self.hci.primary_event_ring.lock().unwrap();
            let len = ring.ring.trbs.len();
            let prev = (event_trb_index + len - 1) % len;
            for (name, i) in [("next", event_trb_index), ("prev", prev)] {
                let t = &ring.ring.trbs[i];
                warn!(
                    "  event ring {} index {}/{}: {:08x} {:08x} {:08x} {:08x} type {} cc {} cycle {}{}",
                    name, i, len,
                    t.data_low.read(), t.data_high.read(), t.status.read(), t.control.read(),
                    t.trb_type(), t.completion_code(), t.cycle() as u8,
                    if name == "next" && t.completion_code() != TrbCompletionCode::Invalid as u8 {
                        " PENDING (unprocessed event)"
                    } else {
                        ""
                    }
                );
            }
        }
        for (i, state) in self.states.iter().enumerate() {
            match state.kind {
                StateKind::Transfer { first_phys_ptr, last_phys_ptr, ring_id } => {
                    warn!(
                        "  waiter {}: transfer TD {:#x}..{:#x} on {:?}",
                        i, first_phys_ptr, last_phys_ptr, ring_id
                    );
                    self.dump_transfer_ring(ring_id);
                }
                StateKind::CommandCompletion { phys_ptr } => {
                    warn!("  waiter {}: command completion for TRB {:#x}", i, phys_ptr)
                }
                StateKind::Other(t) => warn!("  waiter {}: misc event {:?}", i, t),
            }
        }
        for (trb, at) in &self.early_events {
            warn!(
                "  early event: slot {} ep {} ptr {:x?} cc {} age {:?}",
                trb.event_slot(), trb.endpoint_id(), trb.transfer_event_trb_pointer(),
                trb.completion_code(), at.elapsed()
            );
        }
        for k in 0..RECENT_EVENTS {
            let idx = (self.recent_next + k) % RECENT_EVENTS;
            if let Some(r) = self.recent[idx] {
                warn!(
                    "  recent transfer event {:>6} ms ago: slot {} ep {} ptr {:x?} cc {} -> {}",
                    now_ms.saturating_sub(r.ms), r.slot, r.ep, r.ptr, r.code, r.fate
                );
            }
        }
    }

    /// Diagnostics for one waiter's endpoint: context state, TR dequeue
    /// pointer, our enqueue index and the TRBs around the dequeue pointer.
    fn dump_transfer_ring(&self, ring_id: RingId) {
        let Some((slot, dci)) = self.hci.port_states.get(&ring_id.port).and_then(|ps| {
            let dci = ps.get_endp_desc(ring_id.endpoint_num)?.xhci_dci();
            Some((ps.slot, dci))
        }) else {
            warn!("    no port/endpoint state for {:?}", ring_id);
            return;
        };
        warn!("    {}", self.hci.dump_endpoint(ring_id.port, slot, dci));
        let deq = match self.hci.dev_ctx.contexts.get(slot as usize) {
            Some(ctx) => {
                // The device context is a packed struct: no references into
                // it. Copy the endpoint context out (it's DMA memory, read
                // once for diagnostics).
                let e = unsafe {
                    core::ptr::read_unaligned(
                        core::ptr::addr_of!(ctx.endpoints)
                            .cast::<crate::xhci::context::EndpointContext<N>>()
                            .add(dci as usize - 1),
                    )
                };
                ((u64::from(e.trh.read()) << 32) | u64::from(e.trl.read())) & !0xF
            }
            None => return,
        };
        let ac64 = self.hci.cap.ac64();
        self.hci.with_ring(ring_id, |ring| {
            warn!(
                "    ring: enqueue index {} cycle {} ({} TRBs)",
                ring.i, ring.cycle as u8, ring.trbs.len()
            );
            if let Some(idx) = ring.phys_addr_to_index(ac64, deq).filter(|&i| i < ring.trbs.len()) {
                for k in 0..5 {
                    let i = (idx + ring.trbs.len() + k - 1) % ring.trbs.len();
                    let t = &ring.trbs[i];
                    warn!(
                        "    ring[{}]{}: {:08x} {:08x} {:08x} {:08x} type {} cycle {}",
                        i,
                        if i == idx { " <- dequeue" } else { "" },
                        t.data_low.read(), t.data_high.read(), t.status.read(), t.control.read(),
                        t.trb_type(), t.cycle() as u8
                    );
                }
            } else {
                warn!("    dequeue pointer {:#x} is not in the ring", deq);
            }
        });
    }

    /// Doorbell watchdog (Cadence controller only, see `set_doorbell_watchdog`): a bulk OUT or control TD, or a
    /// command, that has been pending for more than 1 s gets its doorbell rung again (at most once a second per endpoint). A
    /// doorbell on a Running endpoint with nothing new is a no-op per the xHCI spec; if the controller had lost or
    /// ignored the first one, the TD is picked up now (seen on the AI-64: a second doorbell freed a stuck 4096 B bulk
    /// OUT write 15 us later; command doorbells have been freed the same way). Each re-ring is counted and logged
    /// (slot, doorbell, age, whether an event followed within 1 ms). Bulk IN, interrupt and isochronous endpoints
    /// are left alone. A command the controller really has in progress and never finishes is not helped by this;
    /// that is what the 5 s abort in `execute_command` is for.
    fn doorbell_watchdog(&mut self, event_trb_index: usize) {
        use std::sync::atomic::Ordering::Relaxed;
        if !DOORBELL_WATCHDOG.load(Relaxed) || self.wd_scan.elapsed() < std::time::Duration::from_millis(100) {
            return;
        }
        self.wd_scan = std::time::Instant::now();
        let now = crate::stats::now_ns();
        let mut todo: Vec<(u8, u8, u64)> = Vec::new();
        for state in self.states.iter() {
            if !matches!(state.kind, StateKind::Transfer { .. } | StateKind::CommandCompletion { .. }) {
                continue;
            }
            let db = state.timing.db.load(Relaxed);
            let rung = state.timing.rung.load(Relaxed);
            if rung == 0 || now.saturating_sub(rung) < 1_000_000_000 {
                continue;
            }
            // The command ring is doorbell 0 (slot 0, value 0). A transfer waiter that carries stream bits or an
            // unknown doorbell is left alone.
            let is_cmd = matches!(state.kind, StateKind::CommandCompletion { .. });
            if db >> 63 == 0 || (!is_cmd && (db & 0xFFFF_FFFF == 0 || db & 0xFFFF_FFFF > 31)) {
                continue;
            }
            todo.push((((db >> 32) & 0xFF) as u8, (db & 0xFF) as u8, now - rung));
        }
        for (slot, dci, age_ns) in todo {
            if self.wd_last.get(&(slot, dci)).map_or(false, |t| t.elapsed() < std::time::Duration::from_secs(1)) {
                continue;
            }
            let is_cmd = slot == 0 && dci == 0;
            // Endpoint type from the device context: 2 bulk OUT, 4 control (the command ring is 8). Bulk IN,
            // interrupt and isochronous endpoints are left alone: a pending TD there is normal (NIC, hub, HID).
            let ep_type = if is_cmd {
                8
            } else {
                match self.hci.dev_ctx.contexts.get(slot as usize) {
                    Some(ctx) => (ctx.endpoints[dci as usize - 1].b.read() >> 3) & 7,
                    None => continue,
                }
            };
            if !matches!(ep_type, 2 | 4 | 8) {
                continue;
            }
            self.wd_last.insert((slot, dci), std::time::Instant::now());
            let peek = || {
                let ring = self.hci.primary_event_ring.lock().unwrap();
                let t = &ring.ring.trbs[event_trb_index];
                (t.completion_code() != TrbCompletionCode::Invalid as u8)
                    .then(|| (t.event_slot(), t.endpoint_id(), t.trb_type()))
            };
            if peek().is_some() {
                continue; // an event is waiting: the reactor handles it first
            }
            self.hci.dbs.lock().unwrap()[usize::from(slot)].write(if is_cmd { 0 } else { u32::from(dci) });
            let t0 = std::time::Instant::now();
            let mut followed = None;
            while t0.elapsed() < std::time::Duration::from_millis(1) {
                if let Some(e) = peek() {
                    followed = Some((t0.elapsed(), e));
                    break;
                }
                std::hint::spin_loop();
            }
            let n = WD_RERINGS.fetch_add(1, Relaxed) + 1;
            let own = followed.map_or(false, |(_, (es, ee, ty))| {
                if is_cmd { ty == TrbType::CommandCompletion as u8 } else { es == slot && ee == dci }
            });
            if own {
                WD_FOLLOWED.fetch_add(1, Relaxed);
            }
            warn!(
                "xhci watchdog: re-rang slot {slot} doorbell {dci} ({}) after {} ms pending; {} (re-rings so far {n}, followed by an event {})",
                if is_cmd { "command ring".to_string() } else { format!("endpoint type {ep_type}") },
                age_ns / 1_000_000,
                match followed {
                    Some((d, (es, ee, _))) => format!(
                        "an event followed after {d:?}: slot {es} ep {ee} ({})",
                        if own { "this endpoint/command" } else { "another endpoint" }
                    ),
                    None => "no event within 1 ms".to_string(),
                },
                WD_FOLLOWED.load(Relaxed)
            );
        }
    }

    fn acknowledge(&mut self, trb: Trb) {
        //TODO: handle TRBs without an attached state
        if trb.trb_type() == TrbType::Transfer as u8 {
            crate::stats::inc(&crate::stats::XFER_EVENTS);
        }

        trace!("ACK TRB {:X?}", trb);

        {
            let n0 = self.states.len() as u64;
            crate::stats::add(&crate::stats::SCAN_SUM, n0);
            crate::stats::inc(&crate::stats::SCAN_N);
            crate::stats::max(&crate::stats::SCAN_MAX, n0);
        }
        let mut index = 0;
        while index < self.states.len() {
            trace!("ACK STATE {}: {:X?}", index, self.states[index].kind);

            match self.states[index].kind {
                StateKind::CommandCompletion { phys_ptr }
                    if trb.trb_type() == TrbType::CommandCompletion as u8 =>
                {
                    if trb.completion_trb_pointer() == Some(phys_ptr) {
                        trace!("Found matching command completion future");
                        let state = self.states.remove(index);

                        // Before waking, it's crucial that the command TRB that generated this event
                        // is fetched before removing this event TRB from the queue.
                        let command_trb = match self
                            .hci
                            .cmd
                            .lock()
                            .unwrap()
                            .phys_addr_to_entry_mut(self.hci.cap.ac64(), phys_ptr)
                        {
                            Some(command_trb) => {
                                let t = command_trb.clone();
                                // Keep the TRB's cycle bit. Writing cycle 0
                                // made every completed entry look like a new
                                // command once the ring wrapped (its cycle
                                // state toggles to 0): the xHC then ran the
                                // whole ring as reserved TRBs (TRB errors).
                                command_trb.reserved(t.cycle());
                                t
                            }
                            None => {
                                warn!("The xHC supplied a pointer to a command TRB that was outside the known command ring bounds. Ignoring event TRB {:?}.", trb);
                                continue;
                            }
                        };

                        // TODO: Validate the command TRB.
                        state.finish(Some(NextEventTrb {
                            src_trb: Some(command_trb.clone()),
                            event_trb: trb.clone(),
                        }));

                        return;
                    } else if trb.completion_trb_pointer().is_none() {
                        warn!("Command TRB somehow resulted in an error that only can be caused by transfer TRBs. Ignoring event TRB: {:?}.", trb);
                    }
                }

                StateKind::Transfer {
                    first_phys_ptr,
                    last_phys_ptr,
                    ring_id,
                } => {
                    // Check if the TRB matches the transfer
                    if trb.trb_type() == TrbType::Transfer as u8 {
                        match trb.transfer_event_trb_pointer() {
                            Some(phys_ptr) => {
                                let in_range = if first_phys_ptr <= last_phys_ptr {
                                    phys_ptr >= first_phys_ptr && phys_ptr <= last_phys_ptr
                                } else {
                                    // Handle ring buffer wrap
                                    phys_ptr >= first_phys_ptr || phys_ptr <= last_phys_ptr
                                };
                                // The event must also come from this state's own ring. For a
                                // wrapped range the test above accepts any address >= first,
                                // which used to let a transfer steal another endpoint's (or
                                // device's) completion, leaving both transfers hung.
                                let matches = in_range
                                    && self.hci.get_transfer_trb(phys_ptr, ring_id).is_some();
                                if matches {
                                    let src_trb = self.hci.get_transfer_trb(phys_ptr, ring_id);
                                    // Give the source transfer TRB together with the event TRB, to the future.
                                    self.note_event(&trb, "matched waiter");
                                    let state = self.states.remove(index);
                                    crate::stats::inc(&crate::stats::XFER_MATCHED_WAITING);
                                    state.finish(Some(NextEventTrb {
                                        src_trb: src_trb,
                                        event_trb: trb.clone(),
                                    }));
                                    return;
                                }
                            }
                            None => {
                                // Ring Overrun, Ring Underrun, or Virtual Function Event Ring Full.
                                //
                                // These errors are caused when either an isoch transfer that shall write data, doesn't
                                // have any data since the ring is empty, or if an isoch receive is impossible due to a
                                // full ring. The Virtual Function Event Ring Full is only for Virtual Machine
                                // Managers, and since this isn't implemented yet, they are irrelevant.
                                //
                                // The best solution here is to differentiate between isoch transfers (and
                                // virtual function event rings when virtualization gets implemented), with
                                // regular commands and transfers, and send the error TRB to all of them, or
                                // possibly an error code wrapped in a Result.
                                self.note_event(&trb, "no TRB pointer (isoch/overrun)");
                                self.acknowledge_failed_transfer_trbs(trb);
                                return;
                            }
                        }
                    }

                    // Also check if the transfer is on a dead ring
                    if self.hci.with_ring(ring_id, |_ring| ()).is_none() {
                        log::debug!("State {} is a dead transfer", index);
                        let state = self.states.remove(index);
                        state.finish(Some(NextEventTrb {
                            src_trb: None,
                            //TODO: don't send this TRB as it may not be related
                            event_trb: trb.clone(),
                        }));
                        continue;
                    }
                }

                StateKind::Other(trb_type) if trb_type as u8 == trb.trb_type() => {
                    let state = self.states.remove(index);
                    state.finish(None);
                    return;
                }

                _ => (),
            }

            index += 1;
        }
        if trb.trb_type() == TrbType::Transfer as u8 && trb.transfer_event_trb_pointer().is_some() {
            // Probably completed before its waiter registered; keep it.
            debug!("buffering early transfer completion: {:X?}", trb);
            if self.early_events.len() >= 256 {
                let dropped = self.early_events.pop_front();
                warn!("Lost event TRB (early-event buffer full): {:X?}", dropped);
            }
            crate::stats::inc(&crate::stats::XFER_EARLY_BUFFERED);
            crate::stats::inc(&crate::stats::UNMATCHED_TRANSFER_EVENTS);
            warn!(
                "xhcid: transfer event matched no waiter (kept as early event): slot {} ep {} ptr {:x?} cc {}; {} waiters",
                trb.event_slot(), trb.endpoint_id(), trb.transfer_event_trb_pointer(),
                trb.completion_code(), self.states.len()
            );
            self.note_event(&trb, "no waiter: buffered early");
            self.early_events.push_back((trb, std::time::Instant::now()));
            return;
        }
        warn!(
            "Lost event TRB type {}, completion code: {}: {:X?}",
            trb.trb_type(),
            trb.completion_code(),
            trb
        );
    }
    fn acknowledge_failed_transfer_trbs(&mut self, trb: Trb) {
        let mut index = 0;

        loop {
            if !self.states[index].is_isoch_or_vf {
                index += 1;
                if index >= self.states.len() {
                    break;
                }
                continue;
            }
            let state = self.states.remove(index);
            state.finish(Some(NextEventTrb {
                event_trb: trb.clone(),
                src_trb: None,
            }));
        }
    }
    /// Checks if an event TRB is a Host Controller Event, with the completion code Event Ring
    /// Full. If so, it grows the event ring. The return value is whether the event ring was full,
    /// and then grown.
    fn check_event_ring_full(&mut self, event_trb: Trb) -> bool {
        let had_event_ring_full_error = event_trb.trb_type() == TrbType::HostController as u8
            && event_trb.completion_code() == TrbCompletionCode::EventRingFull as u8;

        if had_event_ring_full_error {
            self.grow_event_ring();
        }
        had_event_ring_full_error
    }
    /// Grows the event ring
    fn grow_event_ring(&mut self) {
        // TODO
        error!("TODO: grow event ring");
    }

    pub fn run(self) -> ! {
        if self.irq_file.is_some() {
            self.run_with_irq_file();
        } else {
            self.run_polling();
        }
    }
}

fn arm_timer(t: &mut std::fs::File, ms: i64) {
    let mut now = syscall::TimeSpec::default();
    let size = core::mem::size_of::<syscall::TimeSpec>();
    let buf = unsafe { core::slice::from_raw_parts_mut(&mut now as *mut _ as *mut u8, size) };
    if t.read(buf).is_ok() {
        now.tv_nsec += (ms * 1_000_000) as i32;
        while now.tv_nsec >= 1_000_000_000 {
            now.tv_nsec -= 1_000_000_000;
            now.tv_sec += 1;
        }
        let out = unsafe { core::slice::from_raw_parts(&now as *const _ as *const u8, size) };
        let _ = t.write(out);
    }
}

/// Doorbell watchdog (see `IrqReactor::doorbell_watchdog`): enabled for the Cadence controller.
static DOORBELL_WATCHDOG: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static WD_RERINGS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static WD_FOLLOWED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

pub fn set_doorbell_watchdog(on: bool) {
    DOORBELL_WATCHDOG.store(on, std::sync::atomic::Ordering::Relaxed);
}

struct FutureState {
    message: Arc<Mutex<Option<NextEventTrb>>>,
    is_isoch_or_vf: bool,
    state_kind: StateKind,
    timing: Arc<crate::stats::Timing>,
}

pub struct EventDoorbell {
    dbs: Arc<Mutex<&'static mut [Doorbell]>>,
    index: usize,
    data: u32,
}

impl EventDoorbell {
    pub fn new<const N: usize>(hci: &Xhci<N>, index: usize, data: u32) -> Self {
        Self {
            //TODO: simplify this logic, maybe just use a raw pointer?
            dbs: hci.dbs.clone(),
            index,
            data,
        }
    }

    /// (1 << 63) | slot << 32 | doorbell value: what the watchdog needs to ring the same doorbell again.
    pub fn packed(&self) -> u64 {
        (1 << 63) | ((self.index as u64) << 32) | u64::from(self.data)
    }

    pub fn ring(self) {
        trace!("Ring doorbell {} with data {}", self.index, self.data);
        self.dbs.lock().unwrap()[self.index].write(self.data);
        trace!("Doorbell was rung.");
    }
}

enum EventTrbFuture {
    Pending {
        state: FutureState,
        sender: Sender<State>,
        doorbell_opt: Option<EventDoorbell>,
        /// Registered with the reactor already. Re-polling must not register
        /// again, or duplicate states pile up in the reactor (one per poll).
        registered: bool,
    },
    Finished,
}

impl Future for EventTrbFuture {
    type Output = NextEventTrb;

    fn poll(self: Pin<&mut Self>, context: &mut task::Context) -> task::Poll<Self::Output> {
        let this = self.get_mut();
        trace!("Start poll!");
        let message = match this {
            &mut Self::Pending {
                ref state,
                ref sender,
                ref mut doorbell_opt,
                ref mut registered,
            } => match state.message.lock().unwrap().take() {
                Some(message) => message,

                // Already registered: the reactor will store the message and
                // wake us; nothing to do until then.
                None if *registered => return task::Poll::Pending,

                None => {
                    *registered = true;
                    // Register state with IRQ reactor
                    trace!("Send state {:X?}", state.state_kind);
                    sender
                        .send(State {
                            message: Arc::clone(&state.message),
                            is_isoch_or_vf: state.is_isoch_or_vf,
                            kind: state.state_kind,
                            timing: Arc::clone(&state.timing),
                            waker: context.waker().clone(),
                        })
                        .expect("IRQ reactor thread unexpectedly stopped");

                    // Doorbell must be rung after sending state
                    crate::req_track::set_stage("future: state sent, ringing doorbell");
                    if let Some(doorbell) = doorbell_opt.take() {
                        state
                            .timing
                            .rung
                            .store(crate::stats::now_ns(), std::sync::atomic::Ordering::Relaxed);
                        state.timing.db.store(doorbell.packed(), std::sync::atomic::Ordering::Relaxed);
                        doorbell.ring();
                    }
                    crate::req_track::set_stage("future: doorbell rung, pending");
                    return task::Poll::Pending;
                }
            },
            &mut Self::Finished => panic!("Polling finished EventTrbFuture again."),
        };
        trace!("finished!");
        if let Self::Pending { state, .. } = &*this {
            if matches!(state.state_kind, StateKind::Transfer { .. }) {
                crate::stats::record_timing(&state.timing);
            }
        }
        *this = Self::Finished;
        task::Poll::Ready(message)
    }
}

impl<const N: usize> Xhci<N> {
    pub fn get_transfer_trb(&self, paddr: u64, id: RingId) -> Option<Trb> {
        self.with_ring(id, |ring| ring.phys_addr_to_entry(self.cap.ac64(), paddr))
            .flatten()
    }
    pub fn with_ring<T, F: FnOnce(&Ring) -> T>(&self, id: RingId, function: F) -> Option<T> {
        use crate::xhci::RingOrStreams;

        let slot_state = self.port_states.get(&id.port)?;
        let endpoint_state = slot_state.endpoint_states.get(&id.endpoint_num)?;

        let ring_ref = match endpoint_state.transfer {
            RingOrStreams::Ring(ref ring) => ring,
            RingOrStreams::Streams(ref ctx_arr) => ctx_arr.rings.get(&id.stream_id)?,
        };

        Some(function(ring_ref))
    }
    pub fn with_ring_mut<T, F: FnOnce(&mut Ring) -> T>(
        &self,
        id: RingId,
        function: F,
    ) -> Option<T> {
        use crate::xhci::RingOrStreams;

        let mut slot_state = self.port_states.get_mut(&id.port)?;
        let mut endpoint_state = slot_state.endpoint_states.get_mut(&id.endpoint_num)?;

        let ring_ref = match endpoint_state.transfer {
            RingOrStreams::Ring(ref mut ring) => ring,
            RingOrStreams::Streams(ref mut ctx_arr) => ctx_arr.rings.get_mut(&id.stream_id)?,
        };

        Some(function(ring_ref))
    }
    pub fn next_transfer_event_trb(
        &self,
        ring_id: RingId,
        ring: &Ring,
        first_trb: &Trb,
        last_trb: &Trb,
        doorbell: EventDoorbell,
    ) -> impl Future<Output = NextEventTrb> + Send + Sync + 'static {
        if !last_trb.is_transfer_trb() {
            panic!("Invalid TRB type given to next_transfer_event_trb(): {} (TRB {:?}. Expected transfer TRB.", last_trb.trb_type(), last_trb)
        }

        let is_isoch_or_vf = last_trb.trb_type() == TrbType::Isoch as u8;
        let first_phys_ptr = ring.trb_phys_ptr(self.cap.ac64(), first_trb);
        let last_phys_ptr = ring.trb_phys_ptr(self.cap.ac64(), last_trb);
        EventTrbFuture::Pending {
            state: FutureState {
                is_isoch_or_vf,
                state_kind: StateKind::Transfer {
                    ring_id,
                    first_phys_ptr,
                    last_phys_ptr,
                },
                message: Arc::new(Mutex::new(None)),
                timing: Arc::new(crate::stats::Timing::new(crate::stats::take_next_dir())),
            },
            sender: self.irq_reactor_sender.clone(),
            doorbell_opt: Some(doorbell),
            registered: false,
        }
    }
    pub fn next_command_completion_event_trb(
        &self,
        command_ring: &Ring,
        trb: &Trb,
        doorbell: EventDoorbell,
    ) -> impl Future<Output = NextEventTrb> + Send + Sync + 'static {
        trace!(
            "Sending command at phys_ptr {:X}",
            command_ring.trb_phys_ptr(self.cap.ac64(), trb)
        );
        if !trb.is_command_trb() {
            panic!("Invalid TRB type given to next_command_completion_event_trb(): {} (TRB {:?}. Expected command TRB.", trb.trb_type(), trb)
        }
        EventTrbFuture::Pending {
            state: FutureState {
                // This is only possible for transfers if they are isochronous, or for Force Event TRBs (virtualization).
                is_isoch_or_vf: false,
                state_kind: StateKind::CommandCompletion {
                    phys_ptr: command_ring.trb_phys_ptr(self.cap.ac64(), trb),
                },
                message: Arc::new(Mutex::new(None)),
                timing: Arc::default(),
            },
            sender: self.irq_reactor_sender.clone(),
            doorbell_opt: Some(doorbell),
            registered: false,
        }
    }
    pub fn next_misc_event_trb(
        &self,
        trb_type: TrbType,
    ) -> impl Future<Output = NextEventTrb> + Send + Sync + 'static {
        let valid_trb_types = [
            TrbType::PortStatusChange as u8,
            TrbType::BandwidthRequest as u8,
            TrbType::Doorbell as u8,
            TrbType::HostController as u8,
            TrbType::DeviceNotification as u8,
            TrbType::MfindexWrap as u8,
        ];
        if !valid_trb_types.contains(&(trb_type as u8)) {
            panic!("Invalid TRB type given to next_misc_event_trb(): {:?}. Only event TRB types that are neither transfer events or command completion events can be used.", trb_type)
        }
        EventTrbFuture::Pending {
            state: FutureState {
                is_isoch_or_vf: false,
                state_kind: StateKind::Other(trb_type),
                message: Arc::new(Mutex::new(None)),
                timing: Arc::default(),
            },
            sender: self.irq_reactor_sender.clone(),
            doorbell_opt: None,
            registered: false,
        }
    }
}
