//! embassy-time driver for std (embassy-time 0.5 has no std driver of its
//! own): a monotonic clock in microseconds and one thread that wakes timers.

use std::sync::{Condvar, Mutex, OnceLock};
use std::task::Waker;
use std::time::{Duration, Instant};

use embassy_time_queue_utils::Queue;

struct StdDriver {
    queue: Mutex<Option<Queue>>,
    cv: Condvar,
}

static START: OnceLock<Instant> = OnceLock::new();

fn now_us() -> u64 {
    START.get_or_init(Instant::now).elapsed().as_micros() as u64
}

impl embassy_time_driver::Driver for StdDriver {
    fn now(&self) -> u64 {
        now_us()
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        let mut q = self.queue.lock().unwrap();
        if q.is_none() {
            *q = Some(Queue::new());
            std::thread::Builder::new()
                .name("bt-timer".into())
                .spawn(timer_thread)
                .expect("timer thread");
        }
        if q.as_mut().unwrap().schedule_wake(at, waker) {
            self.cv.notify_one();
        }
    }
}

embassy_time_driver::time_driver_impl!(static DRIVER: StdDriver = StdDriver {
    queue: Mutex::new(None),
    cv: Condvar::new(),
});

fn timer_thread() {
    let mut q = DRIVER.queue.lock().unwrap();
    loop {
        let next = q.as_mut().unwrap().next_expiration(now_us());
        q = if next == u64::MAX {
            DRIVER.cv.wait(q).unwrap()
        } else {
            let wait = next.saturating_sub(now_us());
            DRIVER.cv.wait_timeout(q, Duration::from_micros(wait)).unwrap().0
        };
    }
}
