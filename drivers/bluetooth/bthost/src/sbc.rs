//! SBC encoder (A2DP v1.3 appendix B): 44.1/48 kHz stereo or joint stereo,
//! 16 blocks, 8 subbands, loudness or SNR allocation. Floating point; an
//! SP3 has cycles to spare for one 44.1 kHz stream.

/// Analysis window C[0..80] for 8 subbands (A2DP spec table 12.23, which
/// the Apache-2.0 Android/Zephyr libsbc carries as Q31 integers).
const PROTO_8_80: [f32; 80] = [
    0.00000000e+00, 1.56575348e-04, 3.43256164e-04, 5.54619823e-04,
    8.23919196e-04, 1.13992486e-03, 1.47640146e-03, 1.78371696e-03,
    2.01182533e-03, 2.10371986e-03, 1.99454511e-03, 1.61656272e-03,
    9.02154483e-04, -1.78805087e-04, -1.64973084e-03, -3.49717448e-03,
    5.65949455e-03, 8.02941155e-03, 1.04584442e-02, 1.27472333e-02,
    1.46525260e-02, 1.59045602e-02, 1.62208467e-02, 1.53184105e-02,
    1.29371802e-02, 8.85757525e-03, 2.92408420e-03, -4.91577992e-03,
    -1.46404072e-02, -2.61098752e-02, -3.90751380e-02, -5.31873028e-02,
    6.79989429e-02, 8.29847576e-02, 9.75753916e-02, 1.11196689e-01,
    1.23264548e-01, 1.33264415e-01, 1.40753505e-01, 1.45389847e-01,
    1.46955068e-01, 1.45389847e-01, 1.40753505e-01, 1.33264415e-01,
    1.23264548e-01, 1.11196689e-01, 9.75753916e-02, 8.29847576e-02,
    -6.79989429e-02, -5.31873028e-02, -3.90751380e-02, -2.61098752e-02,
    -1.46404072e-02, -4.91577992e-03, 2.92408420e-03, 8.85757525e-03,
    1.29371802e-02, 1.53184105e-02, 1.62208467e-02, 1.59045602e-02,
    1.46525260e-02, 1.27472333e-02, 1.04584442e-02, 8.02941155e-03,
    -5.65949455e-03, -3.49717448e-03, -1.64973084e-03, -1.78805087e-04,
    9.02154483e-04, 1.61656272e-03, 1.99454511e-03, 2.10371986e-03,
    2.01182533e-03, 1.78371696e-03, 1.47640146e-03, 1.13992486e-03,
    8.23919196e-04, 5.54619823e-04, 3.43256164e-04, 1.56575348e-04
];

/// Loudness offsets for 8 subbands, by sampling frequency (16, 32, 44.1, 48 kHz).
const OFFSET8: [[i32; 8]; 4] = [
    [-2, 0, 0, 0, 0, 0, 0, 1],
    [-3, 0, 0, 0, 0, 0, 1, 2],
    [-4, 0, 0, 0, 0, 0, 1, 2],
    [-4, 0, 0, 0, 0, 0, 1, 2],
];

pub const SUBBANDS: usize = 8;
pub const BLOCKS: usize = 16;
/// PCM frames one SBC frame carries.
pub const FRAME_SAMPLES: usize = SUBBANDS * BLOCKS;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Stereo,
    JointStereo,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Allocation {
    Loudness,
    Snr,
}

#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// 0 = 16 kHz, 1 = 32 kHz, 2 = 44.1 kHz, 3 = 48 kHz.
    pub freq: u8,
    pub mode: Mode,
    pub alloc: Allocation,
    pub bitpool: u8,
}

impl Config {
    pub fn frame_len(&self) -> usize {
        let join = if self.mode == Mode::JointStereo { SUBBANDS } else { 0 };
        4 + (4 * SUBBANDS * 2) / 8 + (join + BLOCKS * self.bitpool as usize).div_ceil(8)
    }

    pub fn bitrate(&self) -> u32 {
        let hz = [16000, 32000, 44100, 48000][self.freq as usize];
        (8 * self.frame_len() as u32 * hz) / FRAME_SAMPLES as u32
    }
}

pub struct Encoder {
    pub cfg: Config,
    /// Per channel the 80 most recent input samples, X[0] newest.
    x: [[f32; 80]; 2],
    m: [[f32; 16]; SUBBANDS],
}

struct BitWriter {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl BitWriter {
    fn put(&mut self, v: u32, bits: u32) {
        for i in (0..bits).rev() {
            self.acc = (self.acc << 1) | ((v >> i) & 1);
            self.n += 1;
            if self.n == 8 {
                self.out.push(self.acc as u8);
                self.acc = 0;
                self.n = 0;
            }
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.n > 0 {
            self.out.push((self.acc << (8 - self.n)) as u8);
        }
        self.out
    }
}

/// CRC-8 (x^8 + x^4 + x^3 + x^2 + 1, initial 0x0F) over `bits` bits of `data`.
fn crc8(data: &[u8], bits: usize) -> u8 {
    let mut crc: u8 = 0x0f;
    for i in 0..bits {
        let bit = (data[i / 8] >> (7 - i % 8)) & 1;
        let top = (crc >> 7) & 1;
        crc <<= 1;
        if top ^ bit != 0 {
            crc ^= 0x1d;
        }
    }
    crc
}

impl Encoder {
    pub fn new(cfg: Config) -> Self {
        let mut m = [[0f32; 16]; SUBBANDS];
        for (k, row) in m.iter_mut().enumerate() {
            for (i, v) in row.iter_mut().enumerate() {
                *v = (((k as f32 + 0.5) * (i as f32 - 4.0) * std::f32::consts::PI) / 8.0).cos();
            }
        }
        Encoder { cfg, x: [[0.0; 80]; 2], m }
    }

    /// Analysis filter for one block of 8 samples of one channel.
    fn analyze(&mut self, ch: usize, input: &[f32; SUBBANDS], out: &mut [f32; SUBBANDS]) {
        let x = &mut self.x[ch];
        x.copy_within(0..72, 8);
        for i in 0..SUBBANDS {
            x[i] = input[SUBBANDS - 1 - i];
        }
        let mut y = [0f32; 16];
        for (i, yi) in y.iter_mut().enumerate() {
            let mut s = 0.0;
            for j in 0..5 {
                s += PROTO_8_80[i + 16 * j] * x[i + 16 * j];
            }
            *yi = s;
        }
        for k in 0..SUBBANDS {
            let mut s = 0.0;
            for i in 0..16 {
                s += self.m[k][i] * y[i];
            }
            out[k] = s;
        }
    }

    /// Encode 128 interleaved stereo frames (256 i16) into one SBC frame.
    pub fn encode(&mut self, pcm: &[i16]) -> Vec<u8> {
        assert_eq!(pcm.len(), FRAME_SAMPLES * 2);
        let cfg = self.cfg;
        // sb[block][ch][subband]
        let mut sb = [[[0f32; SUBBANDS]; 2]; BLOCKS];
        for blk in 0..BLOCKS {
            for ch in 0..2 {
                let mut input = [0f32; SUBBANDS];
                for (i, v) in input.iter_mut().enumerate() {
                    *v = pcm[(blk * SUBBANDS + i) * 2 + ch] as f32;
                }
                let mut out = [0f32; SUBBANDS];
                self.analyze(ch, &input, &mut out);
                sb[blk][ch] = out;
            }
        }

        let scf_of = |m: f32| -> u32 {
            let mut s = 0u32;
            while s < 15 && m >= (2u32 << s) as f32 {
                s += 1;
            }
            s
        };
        let max_abs = |sb: &[[[f32; SUBBANDS]; 2]; BLOCKS], ch: usize, k: usize| {
            sb.iter().map(|b| b[ch][k].abs()).fold(0.0f32, f32::max)
        };

        // Joint stereo: per subband (not the last), code (L+R)/2 and (L-R)/2
        // when that needs fewer scale factor bits.
        let mut join = [false; SUBBANDS];
        if cfg.mode == Mode::JointStereo {
            for k in 0..SUBBANDS - 1 {
                let (mut ms, mut ss) = (0f32, 0f32);
                for b in sb.iter() {
                    ms = ms.max(((b[0][k] + b[1][k]) / 2.0).abs());
                    ss = ss.max(((b[0][k] - b[1][k]) / 2.0).abs());
                }
                let lr = scf_of(max_abs(&sb, 0, k)) + scf_of(max_abs(&sb, 1, k));
                if scf_of(ms) + scf_of(ss) < lr {
                    join[k] = true;
                    for b in sb.iter_mut() {
                        let (l, r) = (b[0][k], b[1][k]);
                        b[0][k] = (l + r) / 2.0;
                        b[1][k] = (l - r) / 2.0;
                    }
                }
            }
        }

        let mut scf = [[0u32; SUBBANDS]; 2];
        for ch in 0..2 {
            for k in 0..SUBBANDS {
                scf[ch][k] = scf_of(max_abs(&sb, ch, k));
            }
        }
        let bits = self.allocate(&scf);

        let mut w = BitWriter { out: Vec::with_capacity(cfg.frame_len()), acc: 0, n: 0 };
        let mode_bits = match cfg.mode {
            Mode::Stereo => 2,
            Mode::JointStereo => 3,
        };
        let alloc_bit = match cfg.alloc {
            Allocation::Loudness => 0,
            Allocation::Snr => 1,
        };
        w.put(0x9c, 8);
        w.put(((cfg.freq as u32) << 6) | (3 << 4) | (mode_bits << 2) | (alloc_bit << 1) | 1, 8);
        w.put(cfg.bitpool as u32, 8);
        w.put(0, 8); // CRC, filled in below
        if cfg.mode == Mode::JointStereo {
            for k in 0..SUBBANDS {
                w.put(join[k] as u32, 1);
            }
        }
        for ch in 0..2 {
            for k in 0..SUBBANDS {
                w.put(scf[ch][k], 4);
            }
        }
        let crc_bits = 16 + if cfg.mode == Mode::JointStereo { SUBBANDS } else { 0 } + 2 * SUBBANDS * 4;
        for b in sb.iter() {
            for ch in 0..2 {
                for k in 0..SUBBANDS {
                    let nb = bits[ch][k];
                    if nb == 0 {
                        continue;
                    }
                    let levels = ((1u32 << nb) - 1) as f32;
                    let sf = (2u32 << scf[ch][k]) as f32;
                    let q = (((b[ch][k] / sf) + 1.0) * levels / 2.0).floor();
                    let q = q.clamp(0.0, levels) as u32;
                    w.put(q, nb);
                }
            }
        }
        let mut out = w.finish();
        // CRC over the header after the sync word (2 bytes), the join bits
        // and the scale factors.
        let mut crc_in = vec![out[1], out[2]];
        crc_in.extend_from_slice(&out[4..]);
        out[3] = crc8(&crc_in, crc_bits);
        debug_assert_eq!(out.len(), cfg.frame_len());
        out
    }

    /// Bit allocation for stereo/joint stereo: one bitpool over both channels.
    fn allocate(&self, scf: &[[u32; SUBBANDS]; 2]) -> [[u32; SUBBANDS]; 2] {
        let cfg = self.cfg;
        let bitpool = cfg.bitpool as i32;
        let mut need = [[0i32; SUBBANDS]; 2];
        let mut max_need = 0;
        for ch in 0..2 {
            for k in 0..SUBBANDS {
                let s = scf[ch][k] as i32;
                need[ch][k] = match cfg.alloc {
                    Allocation::Snr => s,
                    Allocation::Loudness => {
                        if s == 0 {
                            -5
                        } else {
                            let l = s - OFFSET8[cfg.freq as usize][k];
                            if l > 0 { l / 2 } else { l }
                        }
                    }
                };
                max_need = max_need.max(need[ch][k]);
            }
        }

        let mut bitcount = 0;
        let mut slicecount = 0;
        let mut bitslice = max_need + 1;
        loop {
            bitslice -= 1;
            bitcount += slicecount;
            slicecount = 0;
            for row in need.iter() {
                for &n in row.iter() {
                    if n > bitslice + 1 && n < bitslice + 16 {
                        slicecount += 1;
                    } else if n == bitslice + 1 {
                        slicecount += 2;
                    }
                }
            }
            if bitcount + slicecount >= bitpool {
                break;
            }
        }
        if bitcount + slicecount == bitpool {
            bitcount += slicecount;
            bitslice -= 1;
        }

        let mut bits = [[0i32; SUBBANDS]; 2];
        for ch in 0..2 {
            for k in 0..SUBBANDS {
                bits[ch][k] = if need[ch][k] < bitslice + 2 { 0 } else { (need[ch][k] - bitslice).min(16) };
            }
        }

        let (mut ch, mut k) = (0, 0);
        while bitcount < bitpool && k < SUBBANDS {
            if bits[ch][k] >= 2 && bits[ch][k] < 16 {
                bits[ch][k] += 1;
                bitcount += 1;
            } else if need[ch][k] == bitslice + 1 && bitpool > bitcount + 1 {
                bits[ch][k] = 2;
                bitcount += 2;
            }
            if ch == 1 {
                ch = 0;
                k += 1;
            } else {
                ch = 1;
            }
        }
        let (mut ch, mut k) = (0, 0);
        while bitcount < bitpool && k < SUBBANDS {
            if bits[ch][k] < 16 {
                bits[ch][k] += 1;
                bitcount += 1;
            }
            if ch == 1 {
                ch = 0;
                k += 1;
            } else {
                ch = 1;
            }
        }

        let mut out = [[0u32; SUBBANDS]; 2];
        for ch in 0..2 {
            for k in 0..SUBBANDS {
                out[ch][k] = bits[ch][k] as u32;
            }
        }
        out
    }
}
