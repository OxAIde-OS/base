//! Minimal `block_on` that does not rely on thread parking.
//!
//! xhcid's IRQ reactor completes a transfer by storing the result and calling
//! `Waker::wake()`. With `futures::executor::block_on` (and with a
//! `thread::park_timeout` based executor) the waiting request thread
//! occasionally never ran again, even after the reactor had stored the result
//! and woken it, and even past the park timeout. That hung every USB driver
//! waiting on xhcid. Tested in QEMU (qemu-xhci + usb-storage + usb-kbd +
//! usb-tablet), 2026-11-06: roughly 1 in 3 boots hung with parking, 16/16
//! boots were fine with this sleep-and-poll loop. This points at thread
//! parking (futex wait/wake) on Redox losing wakeups and timeouts; the root
//! cause still needs fixing there.
//!
//! The loop checks a notification flag set by the waker and naps with
//! `thread::sleep` between checks, backing off from 1 ms to 5 ms so threads
//! waiting a long time (idle keyboard, idle NIC) don't spin.

use std::future::Future;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::thread;
use std::time::Duration;

struct Notify {
    notified: AtomicBool,
}

impl Wake for Notify {
    fn wake(self: Arc<Self>) {
        self.notified.store(true, Ordering::Release);
    }
    fn wake_by_ref(self: &Arc<Self>) {
        self.notified.store(true, Ordering::Release);
    }
}

fn nap(naps: u32) {
    let ms = match naps {
        0..=9 => 1,
        10..=49 => 2,
        _ => 5,
    };
    thread::sleep(Duration::from_millis(ms));
}

pub fn block_on<F: Future>(future: F) -> F::Output {
    let notify = Arc::new(Notify {
        notified: AtomicBool::new(false),
    });
    let waker = Waker::from(Arc::clone(&notify));
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);

    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
        let mut naps = 0;
        while !notify.notified.swap(false, Ordering::Acquire) {
            nap(naps);
            naps = naps.saturating_add(1);
        }
    }
}

/// Like `block_on`, but gives up after `timeout` and returns `None`. Used for
/// device attach so one port whose commands never complete can't stall all
/// USB enumeration (the future is dropped; its reactor state goes stale).
pub fn block_on_timeout<F: Future>(future: F, timeout: Duration) -> Option<F::Output> {
    let notify = Arc::new(Notify {
        notified: AtomicBool::new(false),
    });
    let waker = Waker::from(Arc::clone(&notify));
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);
    let deadline = std::time::Instant::now() + timeout;

    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return Some(output);
        }
        let mut naps = 0;
        while !notify.notified.swap(false, Ordering::Acquire) {
            if std::time::Instant::now() >= deadline {
                return None;
            }
            nap(naps);
            naps = naps.saturating_add(1);
        }
    }
}

