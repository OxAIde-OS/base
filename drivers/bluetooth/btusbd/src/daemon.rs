//! btusbd as a daemon: the whole host stack on one thread, controlled
//! through /scheme/bluetooth/ctl (write a command, read the answer; the
//! `btctl` tool does both).
//!
//! The host thread polls one set of futures: the TrouBLE runner, the
//! classic dispatcher, each control command, and each HID session. A long
//! command (pairing) therefore never stalls a connected gamepad.
//!
//! Commands:
//!   status                      controller, links, bonded devices
//!   scan [SECS]                 classic inquiry: address, class, name
//!   le-scan [SECS]              LE scan: address, type, name
//!   scan-count / le-scan-count  counts and best RSSI only (for logs)
//!   pair ADDR                   classic: connect, pair, and if it is a HID
//!                               device, start the HID session
//!   connect ADDR                classic HID reconnect of a bonded device
//!   le-connect ADDR [random]    LE HID (HID over GATT)
//!   disconnect ADDR | forget ADDR | list | discoverable on|off
//!   a2dp ADDR                   stream audio to a (paired) A2DP sink: what
//!                               is written to /scheme/bluetooth/audio
//!                               (16-bit stereo 44.1 kHz) plays there

use std::collections::HashMap;
use std::fs;
use std::rc::Rc;
use std::sync::mpsc as std_mpsc;
use std::sync::Arc;

use bthost::classic::{hid, l2cap, Channel, Host};
use bthost::hci::BdAddr;
use bthost::keys::{KeyStore, DIR, LINK_KEYS};
use bthost::le::{self, HidEvent, LeStack, ScanCollector};
use bthost::Mux;
use futures::channel::mpsc;
use futures::future::LocalBoxFuture;
use futures::stream::FuturesUnordered;
use futures::StreamExt;

/// PCM written to /scheme/bluetooth/audio, drained by the A2DP stream.
#[derive(Default)]
pub struct AudioQueue {
    pub samples: std::collections::VecDeque<i16>,
    /// An A2DP stream exists (writes are refused otherwise).
    pub sink: Option<String>,
    pub last_write: Option<std::time::Instant>,
}

pub type Audio = Arc<(std::sync::Mutex<AudioQueue>, std::sync::Condvar)>;

/// Writers block while this much is queued (about 190 ms at 44.1 kHz).
pub const AUDIO_QUEUE_FRAMES: usize = 8192;

/// The audio daemon's mix while a stream runs: btusbd opens
/// /scheme/audio/sink (audiod then sends its output here instead of the
/// speakers) and queues what it reads for the A2DP stream. Closing it
/// (stream ended) routes audio back to the speakers.
pub fn audio_pump(audio: Audio) -> ! {
    use std::io::Read;
    const LIMIT_FRAMES: usize = 4096; // ~93 ms
    const CHUNK: usize = 512 * 4;
    let mut sink: Option<fs::File> = None;
    let mut buf = vec![0u8; CHUNK];
    loop {
        let (active, queued) = {
            let q = audio.0.lock().unwrap();
            (q.sink.is_some(), q.samples.len() / 2)
        };
        if !active {
            if sink.take().is_some() {
                log::info!("btusbd: audio back to the speakers");
            }
            std::thread::sleep(std::time::Duration::from_millis(200));
            continue;
        }
        if sink.is_none() {
            match fs::File::open("/scheme/audio/sink") {
                Ok(f) => {
                    log::info!("btusbd: audio routed to Bluetooth");
                    sink = Some(f);
                }
                Err(e) => {
                    log::debug!("btusbd: /scheme/audio/sink: {e}");
                    std::thread::sleep(std::time::Duration::from_secs(1));
                    continue;
                }
            }
        }
        if queued + 512 > LIMIT_FRAMES {
            std::thread::sleep(std::time::Duration::from_millis(5));
            continue;
        }
        let f = sink.as_mut().unwrap();
        match f.read(&mut buf) {
            Ok(n) if n >= 4 => {
                if buf[..n].iter().all(|&b| b == 0) {
                    // Silence: don't queue it (lets the stream suspend), but
                    // keep pulling at about the real-time rate.
                    std::thread::sleep(std::time::Duration::from_millis(11));
                    continue;
                }
                let mut q = audio.0.lock().unwrap();
                if q.sink.is_some() {
                    for c in buf[..n - n % 4].chunks_exact(2) {
                        q.samples.push_back(i16::from_le_bytes([c[0], c[1]]));
                    }
                    q.last_write = Some(std::time::Instant::now());
                }
            }
            Ok(_) => std::thread::sleep(std::time::Duration::from_millis(5)),
            Err(e) => {
                log::warn!("btusbd: reading /scheme/audio/sink: {e}");
                sink = None;
                std::thread::sleep(std::time::Duration::from_secs(1));
            }
        }
    }
}

pub struct Request {
    pub cmd: String,
    pub reply: std_mpsc::Sender<String>,
}

const HID_DIR: &str = "/etc/bluetooth/hid";

fn desc_path(addr: &BdAddr) -> String {
    format!("{HID_DIR}/{}", addr.full().replace(':', ""))
}

fn load_desc(addr: &BdAddr) -> Option<Vec<u8>> {
    fs::read(desc_path(addr)).ok().filter(|d| !d.is_empty())
}

fn save_desc(addr: &BdAddr, d: &[u8]) {
    let _ = fs::create_dir_all(HID_DIR);
    if let Err(e) = fs::write(desc_path(addr), d) {
        log::warn!("btusbd: saving HID descriptor: {e}");
    }
}

struct Ctx<'a, 'b> {
    host: Rc<Host>,
    audio: Audio,
    stack: &'a LeStack<'b>,
    scan: &'a ScanCollector,
}

/// Run the host stack; never returns unless the controller goes away.
pub fn run(mux: Arc<Mux>, requests: mpsc::UnboundedReceiver<Request>, audio: Audio) {
    let _ = fs::create_dir_all(DIR);
    let (host, dispatcher) = Host::new(mux.clone(), KeyStore::load(LINK_KEYS));
    let controller = bthost::le::new_controller(mux);
    let mut resources: bthost::le::Resources = bthost::le::Resources::new();
    let stack = bthost::le::build_stack(controller, &mut resources);
    let mut runner = stack.runner();
    let collector = ScanCollector::default();
    let ctx = Ctx { host: host.clone(), audio, stack: &stack, scan: &collector };

    futures::executor::block_on(async {
        let main = async {
            if let Err(e) = host.set_scan(true, false).await {
                log::warn!("btusbd: page scan: {e}");
            }
            let mut incoming_ctrl = host.listen(l2cap::PSM_HID_CONTROL).fuse();
            let mut incoming_intr = host.listen(l2cap::PSM_HID_INTERRUPT).fuse();
            let mut requests = requests.fuse();
            let mut tasks: FuturesUnordered<LocalBoxFuture<'_, ()>> = FuturesUnordered::new();
            let mut pending_ctrl: HashMap<u16, Channel> = HashMap::new();
            log::info!("btusbd: Bluetooth host ready");
            loop {
                futures::select! {
                    req = requests.select_next_some() => tasks.push(Box::pin(command(&ctx, req))),
                    ch = incoming_ctrl.select_next_some() => {
                        pending_ctrl.insert(ch.handle, ch);
                    }
                    intr = incoming_intr.select_next_some() => {
                        match pending_ctrl.remove(&intr.handle) {
                            Some(ctrl) => tasks.push(Box::pin(incoming_hid(&ctx, ctrl, intr))),
                            None => log::warn!("btusbd: HID interrupt channel without control channel"),
                        }
                    }
                    () = tasks.select_next_some() => {}
                    complete => break,
                }
            }
        };
        futures::future::select(Box::pin(dispatcher), futures::future::select(Box::pin(runner.run_with_handler(&collector)), Box::pin(main))).await;
    });
    log::error!("btusbd: host stack stopped");
}

async fn command(ctx: &Ctx<'_, '_>, req: Request) {
    let words: Vec<&str> = req.cmd.split_whitespace().collect();
    let reply = req.reply;
    let addr = || words.get(1).and_then(|a| BdAddr::parse(a)).ok_or_else(|| "give an address (AA:BB:CC:DD:EE:FF)".to_string());
    let secs = |d: u64| words.get(1).and_then(|s| s.parse().ok()).unwrap_or(d).clamp(1, 60);
    let host = &ctx.host;
    let result: Result<String, String> = match words.first().copied().unwrap_or("") {
        "status" => {
            let links = host.connections();
            let bonded = host.keys.borrow().bonded().count();
            Ok(format!("links: {}\nbonded (classic): {bonded}\n", links.len())
                + &links.iter().map(|(h, a, e)| format!("  {} handle {h:#05x}{}\n", a.full(), if *e { " encrypted" } else { "" })).collect::<String>())
        }
        "list" => Ok(host
            .keys
            .borrow()
            .bonded()
            .map(|(a, k)| format!("{} {}{}\n", a.full(), k.name, if load_desc(a).is_some() { " [HID]" } else { "" }))
            .collect()),
        "scan" | "scan-count" => match host.inquiry(secs(10)).await {
            Err(e) => Err(e.to_string()),
            Ok(found) if words[0] == "scan-count" => Ok(format!(
                "{} device(s), strongest {:?} dBm\n",
                found.len(),
                found.iter().filter_map(|f| f.rssi).max()
            )),
            Ok(found) => {
                let mut out = String::new();
                for f in found {
                    let name = match f.name.clone() {
                        Some(n) => n,
                        None => host.remote_name(f.addr, f.page_scan_mode, f.clock_offset).await.unwrap_or_default(),
                    };
                    out += &format!("{} class {:06x} rssi {:?} {name:?}\n", f.addr.full(), f.class, f.rssi);
                }
                Ok(out)
            }
        },
        "le-scan" | "le-scan-count" => match le::scan_with(ctx.stack, ctx.scan, secs(8)).await {
            Err(e) => Err(e),
            Ok(found) if words[0] == "le-scan-count" => Ok(format!(
                "{} advertiser(s), strongest {:?} dBm\n",
                found.len(),
                found.iter().map(|f| f.rssi).max()
            )),
            Ok(found) => Ok(found
                .iter()
                .map(|f| format!("{} {} rssi {} {:?}\n", f.addr.full(), if f.random { "random" } else { "public" }, f.rssi, f.name.as_deref().unwrap_or("")))
                .collect()),
        },
        "discoverable" => {
            let on = words.get(1) == Some(&"on");
            host.set_scan(true, on).await.map(|_| format!("discoverable {}\n", if on { "on" } else { "off" })).map_err(|e| e.to_string())
        }
        "forget" => addr().map(|a| {
            let _ = fs::remove_file(desc_path(&a));
            if host.forget(&a) { "forgotten\n".into() } else { "no key for that device\n".into() }
        }),
        "disconnect" => match addr() {
            Err(e) => Err(e),
            Ok(a) => match host.handle_of(&a) {
                Some(h) => host.disconnect(h).await.map(|_| "disconnected\n".into()).map_err(|e| e.to_string()),
                None => Err("not connected".into()),
            },
        },
        "pair" | "connect" => match addr() {
            Err(e) => Err(e),
            Ok(a) => {
                // Replies itself, then keeps running the HID session.
                classic_hid(ctx, a, words[0] == "pair", reply).await;
                return;
            }
        },
        "a2dp" => match addr() {
            Err(e) => Err(e),
            Ok(a) => {
                a2dp(ctx, a, reply).await;
                return;
            }
        },
        "le-connect" => match addr() {
            Err(e) => Err(e),
            Ok(a) => {
                le_hid(ctx, a, words.get(2) == Some(&"random"), reply).await;
                return;
            }
        },
        "" => Err("empty command".into()),
        other => Err(format!("unknown command {other:?}")),
    };
    let _ = reply.send(match result {
        Ok(s) => s,
        Err(e) => format!("error: {e}\n"),
    });
}

/// Outgoing classic connection: pair if asked, find the HID descriptor,
/// open the HID channels and run the session.
async fn classic_hid(ctx: &Ctx<'_, '_>, addr: BdAddr, pair: bool, reply: std_mpsc::Sender<String>) {
    let host = &ctx.host;
    let setup = async {
        if !pair && host.keys.borrow().get(&addr).is_none() {
            return Err("not bonded; use pair".to_string());
        }
        let h = host.connect(addr).await.map_err(|e| e.to_string())?;
        if let Err(e) = host.secure(h).await {
            let _ = host.disconnect(h).await;
            return Err(e.to_string());
        }
        let desc = match load_desc(&addr) {
            Some(d) => d,
            None => match hid::descriptor(host, h).await {
                Ok(d) => {
                    save_desc(&addr, &d);
                    d
                }
                Err(e) => {
                    let _ = host.disconnect(h).await;
                    return Err(format!("paired; not a HID device ({e})"));
                }
            },
        };
        let (ctrl, intr) = hid::connect(host, h).await.map_err(|e| e.to_string())?;
        Ok(Some((desc, ctrl, intr)))
    };
    match setup.await {
        Err(e) if e.starts_with("paired;") => {
            let _ = reply.send(format!("{e}\n"));
        }
        Err(e) => {
            let _ = reply.send(format!("error: {e}\n"));
        }
        Ok(None) => {
            let _ = reply.send("paired\n".into());
        }
        Ok(Some((desc, ctrl, intr))) => {
            let _ = reply.send(format!("connected: HID, report descriptor {} bytes\n", desc.len()));
            hid_session(addr, &desc, ctrl, intr).await;
        }
    }
}

/// A bonded HID device reconnected to us (it opened both channels).
async fn incoming_hid(ctx: &Ctx<'_, '_>, ctrl: Channel, intr: Channel) {
    let Some(addr) = ctx.host.addr_of(intr.handle) else { return };
    match load_desc(&addr) {
        Some(desc) => {
            log::info!("btusbd: HID device {addr} reconnected");
            hid_session(addr, &desc, ctrl, intr).await;
        }
        None => {
            log::warn!("btusbd: {addr} opened HID channels but has no stored descriptor");
            intr.close().await;
            ctrl.close().await;
        }
    }
}

async fn hid_session(addr: BdAddr, desc: &[u8], ctrl: Channel, mut intr: Channel) {
    let mut input = match hidinput::HidInput::new(desc) {
        Ok(i) => i,
        Err(e) => {
            log::error!("btusbd: {addr}: {e}");
            return;
        }
    };
    let mut display = match inputd::ProducerHandle::new() {
        Ok(d) => d,
        Err(e) => {
            log::error!("btusbd: inputd: {e}");
            return;
        }
    };
    log::info!("btusbd: HID session with {addr} running");
    let mut reports = 0u64;
    while let Some(m) = intr.recv().await {
        if m.first() == Some(&hid::DATA_INPUT) && m.len() > 1 {
            reports += 1;
            input.handle_report(&m[1..], &mut display, &mut |_| {});
        }
    }
    log::info!("btusbd: HID session with {addr} ended after {reports} reports");
    drop(ctrl);
}

/// Connect to an A2DP sink and stream /scheme/bluetooth/audio to it until
/// the link or the stream closes. The stream is suspended after 3 s
/// without audio and restarted when audio comes.
async fn a2dp(ctx: &Ctx<'_, '_>, addr: BdAddr, reply: std_mpsc::Sender<String>) {
    use bthost::classic::a2dp::{Ended, Stream};
    use std::time::Instant as StdInstant;
    let host = &ctx.host;
    if ctx.audio.0.lock().unwrap().sink.is_some() {
        let _ = reply.send("error: already streaming to a sink\n".into());
        return;
    }
    let setup = async {
        let h = host.connect(addr).await.map_err(|e| e.to_string())?;
        if let Err(e) = host.secure(h).await {
            let _ = host.disconnect(h).await;
            return Err(e.to_string());
        }
        Stream::connect(host, h).await.map_err(|e| e.to_string())
    };
    let mut stream = match setup.await {
        Ok(s) => s,
        Err(e) => {
            let _ = reply.send(format!("error: {e}\n"));
            return;
        }
    };
    if stream.sample_rate() != 44100 {
        log::warn!("btusbd: A2DP sink runs at {} Hz; audio is 44.1 kHz and will play at the wrong speed", stream.sample_rate());
    }
    let _ = reply.send(format!(
        "streaming: SBC {} Hz {:?} bitpool {} ({} kbit/s)\n",
        stream.sample_rate(),
        stream.cfg.mode,
        stream.cfg.bitpool,
        stream.cfg.bitrate() / 1000
    ));
    let audio = ctx.audio.clone();
    {
        let mut q = audio.0.lock().unwrap();
        q.sink = Some(addr.full());
        q.samples.clear();
        q.last_write = Some(StdInstant::now());
    }
    let mut fill = |pcm: &mut [i16]| {
        let (lock, cv) = &*audio;
        let mut q = lock.lock().unwrap();
        if q.samples.is_empty() {
            return false;
        }
        let n = pcm.len().min(q.samples.len());
        for (d, s) in pcm.iter_mut().zip(q.samples.drain(..n)) {
            *d = s;
        }
        pcm[n..].fill(0);
        cv.notify_all();
        true
    };
    let idle_for = |a: &Audio| {
        let q = a.0.lock().unwrap();
        q.samples.is_empty() && q.last_write.map_or(true, |t| t.elapsed() > std::time::Duration::from_secs(3))
    };
    let mut idle = || idle_for(&audio);
    loop {
        match stream.run(&mut fill, &mut idle).await {
            Ok(Ended::Suspended) => {
                log::info!("btusbd: A2DP {addr}: suspended (no audio)");
                loop {
                    if let Some(Ended::Closed) = stream.service(embassy_time::Duration::from_millis(50)).await {
                        break;
                    }
                    if !audio.0.lock().unwrap().samples.is_empty() {
                        break;
                    }
                }
                if audio.0.lock().unwrap().samples.is_empty() {
                    break; // closed while suspended
                }
                if let Err(e) = stream.start().await {
                    log::warn!("btusbd: A2DP {addr}: restart: {e}");
                    break;
                }
                log::info!("btusbd: A2DP {addr}: streaming again");
            }
            Ok(Ended::Closed) => {
                log::info!("btusbd: A2DP {addr}: sink closed the stream");
                break;
            }
            Err(e) => {
                log::warn!("btusbd: A2DP {addr}: {e}");
                break;
            }
        }
    }
    {
        let mut q = audio.0.lock().unwrap();
        q.sink = None;
        q.samples.clear();
        audio.1.notify_all();
    }
    let h = stream.handle;
    stream.close().await;
    let _ = host.disconnect(h).await;
    log::info!("btusbd: A2DP {addr}: done");
}

async fn le_hid(ctx: &Ctx<'_, '_>, addr: BdAddr, random: bool, reply: std_mpsc::Sender<String>) {
    let mut reply = Some(reply);
    let mut failures = 0u32;
    // HID devices drop the link (this Nano once after pairing, others when
    // idle) and expect the host to reconnect: keep the session alive until
    // connecting fails a few times in a row.
    loop {
        let mut input: Option<hidinput::HidInput> = None;
        let mut report_id = None;
        let mut display = inputd::ProducerHandle::new().ok();
        let mut connected = false;
        let r = le::hid_session(ctx.stack, addr, random, 0, &mut |e| match e {
            HidEvent::ReportMap(m) => {
                connected = true;
                report_id = crate::first_report_id(m);
                match hidinput::HidInput::new(m) {
                    Ok(h) => input = Some(h),
                    Err(e) => log::error!("btusbd: {addr}: {e}"),
                }
                if let Some(r) = reply.take() {
                    let _ = r.send(format!("connected: LE HID, report map {} bytes\n", m.len()));
                }
            }
            HidEvent::Input(r) => {
                let mut buf = Vec::with_capacity(r.len() + 1);
                buf.extend(report_id);
                buf.extend_from_slice(r);
                if let (Some(h), Some(d)) = (input.as_mut(), display.as_mut()) {
                    h.handle_report(&buf, d, &mut |_| {});
                }
            }
        })
        .await;
        if let Some(rp) = reply.take() {
            let _ = rp.send(match &r {
                Ok(()) => "disconnected\n".into(),
                Err(e) => format!("error: {e}\n"),
            });
        }
        match r {
            Ok(()) => log::info!("btusbd: LE HID {addr}: session ended"),
            Err(e) => log::info!("btusbd: LE HID {addr}: {e}"),
        }
        failures = if connected { 0 } else { failures + 1 };
        if failures >= 3 {
            log::info!("btusbd: LE HID {addr}: giving up after {failures} failed reconnects");
            return;
        }
        embassy_time::Timer::after(embassy_time::Duration::from_secs(2)).await;
        log::info!("btusbd: LE HID {addr}: reconnecting");
    }
}

// ------------------------------------------------------------------ scheme

pub mod scheme {
    use super::Request;
    use futures::channel::mpsc::UnboundedSender;
    use redox_scheme::scheme::SchemeSync;
    use redox_scheme::{CallerCtx, OpenResult};
    use scheme_utils::{FpathWriter, HandleMap};
    use std::sync::mpsc;
    use syscall::error::*;
    use syscall::schemev2::NewFdFlags;
    use syscall::MODE_CHR;

    pub struct BtScheme {
        pub tx: UnboundedSender<Request>,
        pub audio: super::Audio,
        pub audio_handles: std::collections::HashSet<usize>,
        /// Per open file: the last answer and how much of it was read.
        pub handles: HandleMap<(Vec<u8>, usize)>,
    }

    const ROOT: usize = usize::MAX;

    impl BtScheme {
        /// 16-bit stereo PCM for the A2DP stream: queued, blocking while
        /// the queue is full so the writer is paced by the sink.
        fn write_audio(&mut self, buf: &[u8]) -> Result<usize> {
            let (lock, cv) = &*self.audio;
            let mut q = lock.lock().unwrap();
            if q.sink.is_none() {
                return Err(Error::new(ENODEV));
            }
            let frames = buf.len() / 4;
            while q.samples.len() / 2 + frames > super::AUDIO_QUEUE_FRAMES && q.samples.len() > 0 {
                let (g, _) = cv.wait_timeout(q, std::time::Duration::from_millis(100)).unwrap();
                q = g;
                if q.sink.is_none() {
                    return Err(Error::new(ENODEV));
                }
            }
            for c in buf[..frames * 4].chunks_exact(2) {
                q.samples.push_back(i16::from_le_bytes([c[0], c[1]]));
            }
            q.last_write = Some(std::time::Instant::now());
            Ok(frames * 4)
        }
    }

    impl SchemeSync for BtScheme {
        fn scheme_root(&mut self) -> Result<usize> {
            Ok(ROOT)
        }

        fn openat(&mut self, dirfd: usize, path: &str, _flags: usize, _fcntl: u32, _ctx: &CallerCtx) -> Result<OpenResult> {
            if dirfd != ROOT {
                return Err(Error::new(EACCES));
            }
            let p = path.trim_matches('/');
            if !matches!(p, "ctl" | "" | "audio") {
                return Err(Error::new(ENOENT));
            }
            let id = self.handles.insert((Vec::new(), 0));
            if p == "audio" {
                self.audio_handles.insert(id);
            }
            Ok(OpenResult::ThisScheme { number: id, flags: NewFdFlags::empty() })
        }

        fn write(&mut self, id: usize, buf: &[u8], _off: u64, _flags: u32, _ctx: &CallerCtx) -> Result<usize> {
            self.handles.get(id)?;
            if self.audio_handles.contains(&id) {
                return self.write_audio(buf);
            }
            let cmd = String::from_utf8_lossy(buf).trim().to_string();
            let (reply, rx) = mpsc::channel();
            self.tx.unbounded_send(Request { cmd, reply }).map_err(|_| Error::new(EIO))?;
            let answer = rx.recv_timeout(std::time::Duration::from_secs(120)).unwrap_or_else(|_| "error: no answer\n".into());
            log::debug!("btusbd: ctl {:?} -> {} bytes", String::from_utf8_lossy(buf).trim(), answer.len());
            *self.handles.get_mut(id)? = (answer.into_bytes(), 0);
            Ok(buf.len())
        }

        fn read(&mut self, id: usize, buf: &mut [u8], off: u64, _flags: u32, _ctx: &CallerCtx) -> Result<usize> {
            let (data, pos) = self.handles.get_mut(id)?;
            // Character devices get offset u64::MAX (no position): keep our own.
            let start = if off == u64::MAX { *pos } else { (off as usize).min(data.len()) };
            let start = start.min(data.len());
            let n = buf.len().min(data.len() - start);
            buf[..n].copy_from_slice(&data[start..start + n]);
            *pos = start + n;
            Ok(n)
        }

        fn fsize(&mut self, id: usize, _ctx: &CallerCtx) -> Result<u64> {
            Ok(self.handles.get(id)?.0.len() as u64)
        }

        fn fpath(&mut self, _id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
            FpathWriter::with(buf, "bluetooth", |w| {
                w.push_str("ctl");
                Ok(())
            })
        }

        fn fstat(&mut self, id: usize, stat: &mut syscall::Stat, _ctx: &CallerCtx) -> Result<()> {
            stat.st_mode = 0o600 | MODE_CHR;
            stat.st_size = self.handles.get(id).map(|d| d.0.len() as u64).unwrap_or(0);
            Ok(())
        }

        fn on_close(&mut self, id: usize) {
            self.audio_handles.remove(&id);
            self.handles.remove(id);
        }
    }
}

pub fn serve(tx: mpsc::UnboundedSender<Request>, audio: Audio) -> ! {
    use redox_scheme::scheme::register_sync_scheme;
    use redox_scheme::Socket;
    use scheme_utils::Blocking;
    let socket = Socket::create().expect("btusbd: scheme socket");
    let mut scheme = scheme::BtScheme { tx, audio, audio_handles: Default::default(), handles: scheme_utils::HandleMap::new() };
    // BTUSBD_SCHEME: another name, for a test instance (a killed daemon's
    // scheme name stays taken until reboot).
    let name = std::env::var("BTUSBD_SCHEME").unwrap_or_else(|_| "bluetooth".into());
    register_sync_scheme(&socket, &name, &mut scheme).expect("btusbd: registering the bluetooth scheme");
    let mut handler = Blocking::new(&socket, 16);
    // Not process_requests_blocking(): an interrupted socket read (EINTR)
    // comes back as Break there and it panics, which killed the daemon.
    loop {
        match handler.process_requests_nonblocking(&mut scheme) {
            Ok(_) => {}
            Err(e) => {
                log::error!("btusbd: scheme loop: {e}");
                std::thread::sleep(std::time::Duration::from_millis(100));
            }
        }
    }
}
