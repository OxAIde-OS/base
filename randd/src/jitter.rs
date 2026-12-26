//! CPU timing-jitter entropy source, for platforms without a hardware RNG (no RNDR, no firmware
//! TRNG). Written from the published design of timing-jitter generators (a fixed amount of memory
//! work is timed with the free-running counter, the variation of the elapsed time is the noise),
//! and the health tests of NIST SP 800-90B 4.4 (repetition count and adaptive proportion).
//!
//! The raw samples are never trusted as full entropy: the entropy per sample is *measured* at start
//! (most-common-value estimate, SP 800-90B 6.3.1, 99 % upper bound) and only half of it is credited.
//! The seed is the SHA-256 of enough samples to credit 512 bits for a 256 bit output. If the timer is
//! too coarse or too regular, or a health test trips, there is no seed (and no credit).

use sha2::{Digest, Sha256};
use std::hint::black_box;

const WORDS: usize = 8192; // 64 KiB of memory to chase through
const WARMUP: usize = 4096; // samples used for the entropy estimate
const MAX_SAMPLES: usize = 400_000;
const CREDIT_BITS: f64 = 512.0; // credited bits gathered for a 256 bit seed
const MIN_H: f64 = 0.05; // bits per sample below which the source is refused

/// Nanoseconds from the kernel clock (a system call). The counter registers are not readable from
/// userspace on this kernel (a read of cntvct_el0 at EL0 is an exception), and the system call is a
/// fine noise source too: its latency varies with the cache, the interconnect and interrupts.
#[inline(always)]
fn now() -> u64 {
    use std::sync::OnceLock;
    use std::time::Instant;
    static BASE: OnceLock<Instant> = OnceLock::new();
    BASE.get_or_init(Instant::now).elapsed().as_nanos() as u64
}

struct Source {
    mem: Vec<u64>,
    state: u64,
    last: u64,
}

impl Source {
    fn new() -> Self {
        let mut mem = vec![0u64; WORDS];
        for (i, w) in mem.iter_mut().enumerate() {
            *w = (i as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        }
        Source { mem, state: now() | 1, last: 0 }
    }

    /// One sample: the elapsed counter ticks of a data-dependent walk through the buffer.
    fn sample(&mut self) -> u64 {
        let t0 = now();
        let mut s = self.state;
        for _ in 0..48 {
            let i = (s as usize >> 7) % WORDS;
            let v = unsafe { std::ptr::read_volatile(&self.mem[i]) };
            s = (s ^ v).rotate_left(13).wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(1);
            unsafe { std::ptr::write_volatile(&mut self.mem[i], v ^ s) };
        }
        self.state = black_box(s);
        let t1 = now();
        let d = t1.wrapping_sub(t0);
        // The change of the elapsed time between two samples removes any fixed offset.
        let out = d.wrapping_sub(self.last);
        self.last = d;
        out
    }
}

/// SP 800-90B 6.3.1: min-entropy per sample from the most common value, 99 % upper bound.
fn mcv_entropy(samples: &[u64]) -> f64 {
    // No HashMap: its RandomState asks /scheme/rand for random keys, and this code runs inside
    // the daemon that serves it.
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    let (mut best, mut run) = (0usize, 0usize);
    for i in 0..sorted.len() {
        run = if i > 0 && sorted[i] == sorted[i - 1] { run + 1 } else { 1 };
        best = best.max(run);
    }
    let n = samples.len() as f64;
    let pmax = best as f64 / n;
    let pu = (pmax + 2.576 * (pmax * (1.0 - pmax) / (n - 1.0)).sqrt()).min(1.0);
    -pu.log2()
}

fn distinct(samples: &[u64]) -> usize {
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    sorted.dedup();
    sorted.len()
}

struct Health {
    rct_cut: u32,
    apt_cut: u32,
    run_val: u64,
    run_len: u32,
    win_ref: u64,
    win_pos: u32,
    win_cnt: u32,
}

impl Health {
    /// Cutoffs for a false positive rate of 2^-20 given H bits per sample (SP 800-90B 4.4.1, 4.4.2;
    /// the binomial quantile of the adaptive proportion test by its normal approximation).
    fn new(h: f64) -> Self {
        let rct_cut = 1 + (20.0 / h).ceil() as u32;
        let p = 2f64.powf(-h);
        let n = 512.0;
        let apt_cut = ((n * p + 4.75 * (n * p * (1.0 - p)).sqrt()).ceil() as u32 + 1).min(512);
        Health { rct_cut, apt_cut, run_val: 0, run_len: 0, win_ref: 0, win_pos: 0, win_cnt: 0 }
    }

    /// False if a test fails on this sample.
    fn feed(&mut self, s: u64) -> bool {
        if self.run_len > 0 && s == self.run_val {
            self.run_len += 1;
            if self.run_len >= self.rct_cut {
                return false;
            }
        } else {
            self.run_val = s;
            self.run_len = 1;
        }
        if self.win_pos == 0 {
            self.win_ref = s;
            self.win_cnt = 1;
            self.win_pos = 1;
        } else {
            if s == self.win_ref {
                self.win_cnt += 1;
                if self.win_cnt >= self.apt_cut {
                    return false;
                }
            }
            self.win_pos += 1;
            if self.win_pos == 512 {
                self.win_pos = 0;
            }
        }
        true
    }
}

pub struct Seed {
    pub bytes: [u8; 32],
    pub credited_bits: f64,
}

/// Gather a seed. Err describes why the source can't be used.
pub fn seed() -> Result<Seed, String> {
    now(); // fixes the time base
    let mut src = Source::new();
    // Let caches, predictors and the clock settle before measuring.
    for _ in 0..2048 {
        src.sample();
    }
    let first: Vec<u64> = (0..WARMUP).map(|_| src.sample()).collect();
    let distinct = distinct(&first);
    let h = mcv_entropy(&first);
    println!("randd: jitter source: {WARMUP} samples, {distinct} distinct values, min-entropy estimate {h:.3} bit/sample");
    if h < MIN_H {
        return Err(format!("estimated entropy {h:.3} bit/sample is below {MIN_H}"));
    }
    // At most one bit per sample is believed (the estimate runs on the differenced stream), and half of that credited.
    let credit = 0.5 * h.min(1.0);
    let need = ((CREDIT_BITS / credit).ceil() as usize).clamp(WARMUP, MAX_SAMPLES);
    let mut health = Health::new(h);
    let mut hash = Sha256::new();
    let mut n = 0usize;
    for (i, s) in first.iter().copied().chain(std::iter::from_fn(|| Some(src.sample()))).enumerate() {
        if i >= need {
            break;
        }
        if !health.feed(s) {
            return Err(format!("health test failed at sample {i} (rct cutoff {}, apt cutoff {})", health.rct_cut, health.apt_cut));
        }
        hash.input(&s.to_le_bytes());
        n += 1;
    }
    hash.input(&now().to_le_bytes());
    let mut bytes = [0u8; 32];
    bytes.copy_from_slice(hash.result().as_slice());
    let credited = (n as f64 * credit).min(256.0);
    println!("randd: jitter source: {n} samples hashed, health tests passed (rct {}, apt {}), crediting {credited:.0} bits", health.rct_cut, health.apt_cut);
    Ok(Seed { bytes, credited_bits: credited })
}
