//! Minimal `block_on` that waits on a pipe instead of a timer or futex.
//!
//! xhcid's IRQ reactor completes a transfer by storing the result and calling
//! `Waker::wake()`. Two earlier executors lost wakeups on Redox:
//!
//! * `futures::executor::block_on` / `thread::park_timeout`: the request thread
//!   occasionally never ran again, even past the park timeout (2026-11-06).
//! * Polling a flag with short `thread::sleep` naps: a worker's 1 ms
//!   `thread::sleep` occasionally never returned (2026-11-08, reproduced in
//!   QEMU with a USB stick behind a hub: 100% of boots; the kernel showed the
//!   thread soft-blocked with a wake-up time that never fired). That hung USB
//!   on the Surface Pro 3.
//!
//! Both are kernel waits with a timeout; the root cause (a lost timer wakeup
//! in the scheduler) is still open. Blocking reads on a pipe proved reliable
//! (~90,000 wakeups in a stress test, none lost), so each thread waits on its
//! own pipe and the waker writes one byte to it.

use std::cell::RefCell;
use std::future::Future;
use std::io::{PipeReader, PipeWriter, Read, Write};
use std::pin::pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::thread;
use std::time::{Duration, Instant};

thread_local! {
    /// This thread's wakeup pipe, created on first use.
    static WAKE_PIPE: RefCell<Option<(PipeReader, Arc<PipeWriter>)>> = const { RefCell::new(None) };
}

fn thread_pipe_writer() -> Arc<PipeWriter> {
    WAKE_PIPE.with(|p| {
        let mut p = p.borrow_mut();
        if p.is_none() {
            let (r, w) = std::io::pipe().expect("xhcid: failed to create wakeup pipe");
            *p = Some((r, Arc::new(w)));
        }
        Arc::clone(&p.as_ref().unwrap().1)
    })
}

fn wait_for_byte() {
    WAKE_PIPE.with(|p| {
        let mut p = p.borrow_mut();
        let (r, _) = p.as_mut().expect("wakeup pipe not created");
        let mut byte = [0u8; 1];
        // A spurious return just leads to another poll.
        let _ = r.read(&mut byte);
    })
}

struct Notify {
    /// Set when a wakeup byte is in the pipe and not yet consumed; keeps at
    /// most one byte outstanding per wait, so the pipe can't fill up.
    notified: AtomicBool,
    pipe: Arc<PipeWriter>,
}

impl Wake for Notify {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }
    fn wake_by_ref(self: &Arc<Self>) {
        if !self.notified.swap(true, Ordering::AcqRel) {
            let _ = (&*self.pipe).write(&[1]);
        }
    }
}

pub fn block_on<F: Future>(future: F) -> F::Output {
    let notify = Arc::new(Notify {
        notified: AtomicBool::new(false),
        pipe: thread_pipe_writer(),
    });
    let waker = Waker::from(Arc::clone(&notify));
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);

    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
        // Block until woken. Clear the flag after consuming the byte and
        // before polling again: a wake that raced with the poll above has
        // already written its byte, and a later one writes a new byte.
        wait_for_byte();
        notify.notified.store(false, Ordering::Release);
    }
}

/// Like `block_on`, but gives up after `timeout` and returns `None`. Used for
/// device attach so one port whose commands never complete can't stall all
/// USB enumeration (the future is dropped; its reactor state goes stale).
/// Polls with `yield_now` (no timed kernel waits, see the module comment);
/// attaches take milliseconds, so the spinning is short-lived.
pub fn block_on_timeout<F: Future>(future: F, timeout: Duration) -> Option<F::Output> {
    struct Flag(AtomicBool);
    impl Wake for Flag {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::Release);
        }
        fn wake_by_ref(self: &Arc<Self>) {
            self.0.store(true, Ordering::Release);
        }
    }
    let flag = Arc::new(Flag(AtomicBool::new(true)));
    let waker = Waker::from(Arc::clone(&flag));
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);
    let deadline = Instant::now() + timeout;

    loop {
        if flag.0.swap(false, Ordering::Acquire) {
            if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
                return Some(output);
            }
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::yield_now();
    }
}

/// Busy-wait (yielding) for `d`. Used instead of `thread::sleep` for USB
/// timing delays, since timed kernel waits can fail to wake (module comment).
pub fn delay(d: Duration) {
    let until = Instant::now() + d;
    while Instant::now() < until {
        thread::yield_now();
    }
}
