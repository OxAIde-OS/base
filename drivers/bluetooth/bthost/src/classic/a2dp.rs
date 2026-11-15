//! A2DP source (Advanced Audio Distribution Profile 1.3) over AVDTP 1.3:
//! SBC to a sink (headphones, speaker, or a PC). We initiate: discover the
//! sink's SBC endpoint, configure it, open the media channel, start, and
//! stream RTP packets of SBC frames paced by the clock.
//!
//! Signalling from the sink is answered throughout (it may ask for our
//! endpoint, report its delay, suspend or close the stream).

use std::rc::Rc;

use embassy_futures::select::{select, Either};
use embassy_time::{with_timeout, Duration, Instant, Timer};

use super::l2cap::{Channel, PSM_AVDTP};
use super::{Error, Host, Result};
use crate::sbc;

mod sig {
    pub const DISCOVER: u8 = 0x01;
    pub const GET_CAPABILITIES: u8 = 0x02;
    pub const SET_CONFIGURATION: u8 = 0x03;
    pub const OPEN: u8 = 0x06;
    pub const START: u8 = 0x07;
    pub const CLOSE: u8 = 0x08;
    pub const SUSPEND: u8 = 0x09;
    pub const ABORT: u8 = 0x0a;
    pub const GET_ALL_CAPABILITIES: u8 = 0x0c;
    pub const DELAYREPORT: u8 = 0x0d;
}

const MSG_COMMAND: u8 = 0;
const MSG_GENERAL_REJECT: u8 = 1;
const MSG_ACCEPT: u8 = 2;
const MSG_REJECT: u8 = 3;

const CAT_MEDIA_TRANSPORT: u8 = 0x01;
const CAT_MEDIA_CODEC: u8 = 0x07;
const CODEC_SBC: u8 = 0x00;
/// Our one stream end point: an SBC audio source.
const OUR_SEID: u8 = 1;
/// Bitpool for "high quality" stereo (A2DP spec table 4.7): 53 at 44.1 kHz.
const MAX_BITPOOL: u8 = 53;

/// What the stream loop is told by the sink.
#[derive(Debug, PartialEq, Eq)]
pub enum Ended {
    /// We suspended it (no audio for a while).
    Suspended,
    /// The sink suspended it (its pause button): stay suspended until the
    /// user resumes.
    SinkSuspended,
    /// The sink restarted the stream itself (only from `service`).
    Resumed,
    Closed,
}

pub struct Stream {
    host: Rc<Host>,
    pub handle: u16,
    sig: Channel,
    media: Channel,
    acp_seid: u8,
    label: u8,
    pub cfg: sbc::Config,
    enc: sbc::Encoder,
    seq: u16,
    timestamp: u32,
}

fn our_capabilities() -> Vec<u8> {
    vec![
        CAT_MEDIA_TRANSPORT, 0,
        CAT_MEDIA_CODEC, 6, 0x00, CODEC_SBC,
        0x20 | 0x10 | 0x02 | 0x01, // 44.1 / 48 kHz, stereo, joint stereo
        0x10 | 0x04 | 0x03,        // 16 blocks, 8 subbands, SNR + loudness
        2, MAX_BITPOOL,
    ]
}

/// Answer a command the peer sent us. Returns what it did to the stream.
async fn answer(ch: &Channel, m: &[u8]) -> Option<Ended> {
    if m.len() < 2 {
        return None;
    }
    let label = m[0] >> 4;
    let id = m[1] & 0x3f;
    let accept = |payload: &[u8]| {
        let mut r = vec![(label << 4) | MSG_ACCEPT, id];
        r.extend_from_slice(payload);
        r
    };
    let (reply, ended) = match id {
        sig::DISCOVER => (accept(&[OUR_SEID << 2 | 0x02, 0x00]), None), // in use, audio source
        sig::GET_CAPABILITIES | sig::GET_ALL_CAPABILITIES => (accept(&our_capabilities()), None),
        sig::DELAYREPORT => {
            if m.len() >= 5 {
                log::info!("bthost: A2DP sink reports {} ms delay", u16::from_be_bytes([m[3], m[4]]) / 10);
            }
            (accept(&[]), None)
        }
        sig::START => (accept(&[]), None),
        sig::SUSPEND => (accept(&[]), Some(Ended::SinkSuspended)),
        sig::CLOSE | sig::ABORT => (accept(&[]), Some(Ended::Closed)),
        _ => (vec![(label << 4) | MSG_GENERAL_REJECT, id], None),
    };
    log::info!("bthost: AVDTP command {id:#04x} from the sink answered");
    let _ = ch.send(&reply).await;
    ended
}

/// Send a command on the signalling channel and wait for its response,
/// answering the peer's own commands meanwhile.
async fn command(ch: &mut Channel, label: &mut u8, id: u8, payload: &[u8]) -> Result<Vec<u8>> {
    *label = (*label + 1) & 0x0f;
    let mut m = vec![(*label << 4) | MSG_COMMAND, id];
    m.extend_from_slice(payload);
    ch.send(&m).await?;
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        let r = match with_timeout(left, ch.recv()).await {
            Ok(Some(r)) => r,
            Ok(None) => return Err(Error::L2cap("AVDTP signalling closed".into())),
            Err(_) => return Err(Error::Timeout("AVDTP response")),
        };
        if r.len() < 2 {
            continue;
        }
        let mtype = r[0] & 0x03;
        if mtype == MSG_COMMAND {
            if answer(ch, &r).await == Some(Ended::Closed) {
                return Err(Error::L2cap("sink aborted".into()));
            }
            continue;
        }
        if r[0] >> 4 != *label || r[1] & 0x3f != id {
            continue;
        }
        return match mtype {
            MSG_ACCEPT => Ok(r[2..].to_vec()),
            MSG_REJECT => Err(Error::L2cap(format!("AVDTP signal {id:#04x} rejected: {:02x?}", &r[2..]))),
            _ => Err(Error::L2cap(format!("AVDTP signal {id:#04x}: general reject"))),
        };
    }
}

/// Pick the SBC parameters from the sink's capability bytes.
fn choose(caps: &[u8; 4]) -> Result<(sbc::Config, [u8; 4])> {
    let (freq, fbit) = if caps[0] & 0x20 != 0 {
        (2, 0x20)
    } else if caps[0] & 0x10 != 0 {
        (3, 0x10)
    } else {
        return Err(Error::L2cap("sink takes neither 44.1 nor 48 kHz SBC".into()));
    };
    let (mode, mbit) = if caps[0] & 0x01 != 0 {
        (sbc::Mode::JointStereo, 0x01)
    } else if caps[0] & 0x02 != 0 {
        (sbc::Mode::Stereo, 0x02)
    } else {
        return Err(Error::L2cap("sink takes no stereo SBC".into()));
    };
    if caps[1] & 0x10 == 0 || caps[1] & 0x04 == 0 {
        return Err(Error::L2cap("sink lacks 16 blocks / 8 subbands".into()));
    }
    let (alloc, abit) = if caps[1] & 0x01 != 0 { (sbc::Allocation::Loudness, 0x01) } else { (sbc::Allocation::Snr, 0x02) };
    let bitpool = MAX_BITPOOL.min(caps[3]).max(caps[2]);
    let cfg = sbc::Config { freq, mode, alloc, bitpool };
    Ok((cfg, [fbit | mbit, 0x10 | 0x04 | abit, caps[2], bitpool]))
}

/// The SBC configuration a sink chose for our endpoint (SET_CONFIGURATION
/// capabilities); Err is the AVDTP error code.
fn parse_config(caps: &[u8]) -> std::result::Result<sbc::Config, u8> {
    let mut i = 0;
    while i + 2 <= caps.len() {
        let (cat, len) = (caps[i], caps[i + 1] as usize);
        let d = caps.get(i + 2..i + 2 + len).ok_or(0x29u8)?;
        if cat == CAT_MEDIA_CODEC {
            if len < 6 || d[1] != CODEC_SBC {
                return Err(0x29); // unsupported configuration
            }
            let freq = match d[2] & 0xf0 {
                0x20 => 2,
                0x10 => 3,
                _ => return Err(0x29),
            };
            let mode = match d[2] & 0x0f {
                0x01 => sbc::Mode::JointStereo,
                0x02 => sbc::Mode::Stereo,
                _ => return Err(0x29),
            };
            if d[3] & 0xf0 != 0x10 || d[3] & 0x0c != 0x04 {
                return Err(0x29); // we encode 16 blocks, 8 subbands only
            }
            let alloc = if d[3] & 0x03 == 0x02 { sbc::Allocation::Snr } else { sbc::Allocation::Loudness };
            let bitpool = MAX_BITPOOL.min(d[5]).max(d[4]);
            return Ok(sbc::Config { freq, mode, alloc, bitpool });
        }
        i += 2 + len;
    }
    Err(0x29)
}

impl Stream {
    /// Set up and start an SBC stream on an (encrypted) ACL link.
    pub async fn connect(host: &Rc<Host>, handle: u16) -> Result<Stream> {
        let mut sig_ch = host.l2cap_connect(handle, PSM_AVDTP).await?;
        let mut label = 0u8;
        let seps = command(&mut sig_ch, &mut label, sig::DISCOVER, &[]).await?;
        let mut chosen = None;
        for sep in seps.chunks_exact(2) {
            let (seid, in_use, media, tsep) = (sep[0] >> 2, sep[0] & 0x02 != 0, sep[1] >> 4, (sep[1] >> 3) & 1);
            log::info!("bthost: AVDTP endpoint {seid}: media {media} {} {}", if tsep == 1 { "sink" } else { "source" }, if in_use { "(in use)" } else { "" });
            if media != 0 || tsep != 1 || in_use {
                continue;
            }
            let caps = command(&mut sig_ch, &mut label, sig::GET_CAPABILITIES, &[seid << 2]).await?;
            let mut i = 0;
            while i + 2 <= caps.len() {
                let (cat, len) = (caps[i], caps[i + 1] as usize);
                let data = caps.get(i + 2..i + 2 + len).unwrap_or(&[]);
                if cat == CAT_MEDIA_CODEC && len >= 6 && data[0] >> 4 == 0 && data[1] == CODEC_SBC {
                    chosen = Some((seid, [data[2], data[3], data[4], data[5]]));
                }
                i += 2 + len;
            }
            if chosen.is_some() {
                break;
            }
        }
        let Some((acp_seid, caps)) = chosen else {
            sig_ch.close().await;
            return Err(Error::L2cap("no free SBC audio sink endpoint".into()));
        };
        let (cfg, sbc_cfg) = choose(&caps)?;
        log::info!("bthost: A2DP: sink endpoint {acp_seid}, SBC caps {caps:02x?}, using {cfg:?} ({} kbit/s)", cfg.bitrate() / 1000);
        let mut setcfg = vec![acp_seid << 2, OUR_SEID << 2, CAT_MEDIA_TRANSPORT, 0, CAT_MEDIA_CODEC, 6, 0x00, CODEC_SBC];
        setcfg.extend_from_slice(&sbc_cfg);
        command(&mut sig_ch, &mut label, sig::SET_CONFIGURATION, &setcfg).await?;
        command(&mut sig_ch, &mut label, sig::OPEN, &[acp_seid << 2]).await?;
        let media = host.l2cap_connect(handle, PSM_AVDTP).await?;
        log::info!("bthost: A2DP media channel open, MTU {}", media.remote_mtu);
        let mut s = Stream {
            host: host.clone(),
            handle,
            sig: sig_ch,
            media,
            acp_seid,
            label,
            cfg,
            enc: sbc::Encoder::new(cfg),
            seq: 0,
            timestamp: 0,
        };
        s.start().await?;
        Ok(s)
    }

    /// The sink opened the signalling channel to us (headphones reconnecting
    /// on power-up): act as the AVDTP acceptor until it has configured and
    /// opened our endpoint and the media channel (delivered by `media`, the
    /// next AVDTP channel on this link) is up; then start the stream.
    pub async fn accept(
        host: &Rc<Host>,
        mut sig_ch: Channel,
        media: futures::channel::oneshot::Receiver<Channel>,
    ) -> Result<Stream> {
        let handle = sig_ch.handle;
        let mut cfg: Option<(sbc::Config, u8)> = None;
        let mut started = false;
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let m = match with_timeout(left, sig_ch.recv()).await {
                Ok(Some(m)) => m,
                Ok(None) => return Err(Error::L2cap("AVDTP signalling closed".into())),
                Err(_) => return Err(Error::Timeout("the sink configuring our endpoint")),
            };
            if m.len() < 2 || m[0] & 0x03 != MSG_COMMAND {
                continue;
            }
            let (label, id) = (m[0] >> 4, m[1] & 0x3f);
            let reply = |mtype: u8, payload: &[u8]| {
                let mut r = vec![(label << 4) | mtype, id];
                r.extend_from_slice(payload);
                r
            };
            let mut open = false;
            let r = match id {
                sig::DISCOVER => reply(MSG_ACCEPT, &[OUR_SEID << 2, 0x00]),
                sig::GET_CAPABILITIES | sig::GET_ALL_CAPABILITIES => reply(MSG_ACCEPT, &our_capabilities()),
                sig::SET_CONFIGURATION if m.len() >= 4 => match parse_config(&m[4..]) {
                    Ok(c) => {
                        log::info!("bthost: A2DP: sink configured {c:?} ({} kbit/s)", c.bitrate() / 1000);
                        cfg = Some((c, m[3] >> 2));
                        reply(MSG_ACCEPT, &[])
                    }
                    Err(code) => reply(MSG_REJECT, &[CAT_MEDIA_CODEC, code]),
                },
                sig::OPEN if cfg.is_some() => {
                    open = true;
                    reply(MSG_ACCEPT, &[])
                }
                sig::START => {
                    started = true;
                    reply(MSG_ACCEPT, &[])
                }
                sig::DELAYREPORT => reply(MSG_ACCEPT, &[]),
                sig::CLOSE | sig::ABORT => {
                    let _ = sig_ch.send(&reply(MSG_ACCEPT, &[])).await;
                    return Err(Error::L2cap("sink aborted the setup".into()));
                }
                _ => reply(MSG_GENERAL_REJECT, &[]),
            };
            sig_ch.send(&r).await?;
            if open {
                break;
            }
        }
        let media = match with_timeout(Duration::from_secs(5), media).await {
            Ok(Ok(c)) => c,
            _ => return Err(Error::Timeout("the A2DP media channel")),
        };
        let (cfg, peer_seid) = cfg.unwrap();
        log::info!("bthost: A2DP media channel open (sink initiated), MTU {}", media.remote_mtu);
        let mut s = Stream {
            host: host.clone(),
            handle,
            sig: sig_ch,
            media,
            acp_seid: peer_seid,
            label: 0,
            cfg,
            enc: sbc::Encoder::new(cfg),
            seq: 0,
            timestamp: 0,
        };
        if !started {
            s.start().await?;
        }
        Ok(s)
    }

    pub async fn start(&mut self) -> Result<()> {
        command(&mut self.sig, &mut self.label, sig::START, &[self.acp_seid << 2]).await.map(|_| ())
    }

    pub async fn suspend(&mut self) -> Result<()> {
        command(&mut self.sig, &mut self.label, sig::SUSPEND, &[self.acp_seid << 2]).await.map(|_| ())
    }

    pub fn sample_rate(&self) -> u32 {
        [16000, 32000, 44100, 48000][self.cfg.freq as usize]
    }

    pub fn frames_per_packet(&self) -> usize {
        ((self.media.remote_mtu as usize).saturating_sub(13) / self.cfg.frame_len()).clamp(1, 15)
    }

    /// One RTP packet from `pcm` (interleaved stereo, a whole number of
    /// SBC frames of 128 samples each).
    async fn send_packet(&mut self, pcm: &[i16]) -> Result<()> {
        let frames = pcm.len() / (sbc::FRAME_SAMPLES * 2);
        let mut p = Vec::with_capacity(13 + frames * self.cfg.frame_len());
        p.extend_from_slice(&[0x80, 0x60]);
        p.extend_from_slice(&self.seq.to_be_bytes());
        p.extend_from_slice(&self.timestamp.to_be_bytes());
        p.extend_from_slice(&1u32.to_be_bytes()); // SSRC
        p.push(frames as u8);
        for f in pcm.chunks_exact(sbc::FRAME_SAMPLES * 2) {
            p.extend_from_slice(&self.enc.encode(f));
        }
        self.seq = self.seq.wrapping_add(1);
        self.timestamp = self.timestamp.wrapping_add((frames * sbc::FRAME_SAMPLES) as u32);
        self.media.send(&p).await
    }

    /// Stream until the sink suspends or closes, or the link drops.
    /// `fill` provides interleaved stereo samples at the stream's rate and
    /// returns false when it had none (silence is sent then, so the sink's
    /// clock keeps running); `idle` returns true when the stream should be
    /// suspended (nothing played for a while).
    pub async fn run(&mut self, fill: &mut dyn FnMut(&mut [i16]) -> bool, idle: &mut dyn FnMut() -> bool) -> Result<Ended> {
        let per = self.frames_per_packet();
        let rate = self.sample_rate() as u64;
        let packet_us = (per * sbc::FRAME_SAMPLES) as u64 * 1_000_000 / rate;
        // Keep about 4 packets (~45 ms) queued ahead of real time.
        let lead = 4 * per as u64;
        let start = Instant::now();
        let mut sent: u64 = 0; // SBC frames
        let mut pcm = vec![0i16; per * sbc::FRAME_SAMPLES * 2];
        log::info!("bthost: A2DP streaming, {per} frames ({} µs) per packet", packet_us);
        loop {
            let elapsed = Instant::now().duration_since(start).as_micros();
            let due = elapsed * rate / 1_000_000 / sbc::FRAME_SAMPLES as u64 + lead;
            if due > sent + 8 * lead {
                // Fell far behind (a stall): don't burst, restart the clock.
                log::warn!("bthost: A2DP: {} frames behind, skipping", due - sent);
                sent = due - lead;
            }
            while sent + per as u64 <= due {
                if !fill(&mut pcm) {
                    pcm.fill(0);
                }
                self.send_packet(&pcm.clone()).await?;
                sent += per as u64;
            }
            if idle() {
                self.suspend().await?;
                return Ok(Ended::Suspended);
            }
            match select(Timer::after(Duration::from_micros(packet_us / 2)), self.sig.recv()).await {
                Either::First(()) => {}
                Either::Second(None) => return Ok(Ended::Closed),
                Either::Second(Some(m)) => {
                    if m.len() >= 2 && m[0] & 0x03 == MSG_COMMAND {
                        if let Some(e) = answer(&self.sig, &m).await {
                            return Ok(e);
                        }
                    }
                }
            }
        }
    }

    /// While suspended: answer the sink's signalling for up to `dur`.
    /// Some(Closed) when the sink closed the stream or the link dropped;
    /// Some(Resumed) when the sink started the stream itself (accepted: the
    /// caller streams again without sending START).
    pub async fn service(&mut self, dur: Duration) -> Option<Ended> {
        match select(Timer::after(dur), self.sig.recv()).await {
            Either::First(()) => None,
            Either::Second(None) => Some(Ended::Closed),
            Either::Second(Some(m)) if m.len() >= 2 && m[0] & 0x03 == MSG_COMMAND => {
                log::info!("bthost: AVDTP in while suspended {:02x?}", &m[..m.len().min(8)]);
                let started = m[1] & 0x3f == sig::START;
                match answer(&self.sig, &m).await {
                    Some(Ended::Closed) => Some(Ended::Closed),
                    _ if started => Some(Ended::Resumed),
                    _ => None,
                }
            }
            Either::Second(Some(m)) => {
                log::info!("bthost: AVDTP in while suspended {:02x?}", &m[..m.len().min(8)]);
                None
            }
        }
    }

    /// Close the stream and both channels.
    pub async fn close(mut self) {
        let _ = with_timeout(
            Duration::from_secs(3),
            command(&mut self.sig, &mut self.label, sig::CLOSE, &[self.acp_seid << 2]),
        )
        .await;
        self.media.close().await;
        self.sig.close().await;
        let _ = &self.host;
    }
}
