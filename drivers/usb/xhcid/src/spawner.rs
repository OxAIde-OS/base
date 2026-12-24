//! Optional single-threaded helper process that spawns driver processes.
//!
//! Why: relibc's fork() copies the address space while xhcid's other threads
//! (scheme workers, IRQ reactor, enumerator, ...) may hold process-global locks
//! (the allocator, the redox-rt file table, ...). Their owners do not exist in
//! the child, so the child blocks forever on its first malloc / fd operation
//! before it reaches exec, and the parent waits for the exec forever
//! (`Command::spawn`), holding SPAWN_LOCK: USB behind the hub is dead until
//! reboot. A helper started while xhcid is still single-threaded, and which
//! itself never has a second thread, can always fork safely.
//!
//! Enabled by a flag file (`/etc/xhcid-spawner` for xhcid, `/etc/dwc2d-spawner`
//! for dwc2d; read once). Shared by both daemons. The helper is the same binary
//! run as `<daemon> --spawner`, talking over stdin/stdout. If it can't be
//! started or dies, spawning falls back to the in-process `Command::spawn`.

use std::convert::TryInto;
use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::{Mutex, OnceLock};

/// A driver process started for a device: either a direct child of xhcid or a
/// child of the helper (identified by pid; the helper keeps its `Child`).
pub enum DriverProc {
    Local(Child),
    Helper(u32),
}

impl DriverProc {
    pub fn id(&self) -> u32 {
        match self {
            DriverProc::Local(c) => c.id(),
            DriverProc::Helper(pid) => *pid,
        }
    }
    pub fn kill(&mut self) -> io::Result<()> {
        match self {
            DriverProc::Local(c) => c.kill(),
            // The helper kills and polls in one request, see `try_wait`.
            DriverProc::Helper(pid) => request(&[b'K'], Some(*pid)).map(|_| ()),
        }
    }
    /// Exit status text if the process has exited.
    pub fn try_wait(&mut self) -> io::Result<Option<String>> {
        match self {
            DriverProc::Local(c) => Ok(c.try_wait()?.map(|s| s.to_string())),
            DriverProc::Helper(pid) => {
                let reply = request(&[b'W'], Some(*pid))?;
                Ok(if reply.is_empty() { None } else { Some(String::from_utf8_lossy(&reply).into_owned()) })
            }
        }
    }
}

struct Helper {
    _child: Child,
    stdin: ChildStdin,
    stdout: ChildStdout,
}

static HELPER: OnceLock<Mutex<Option<Helper>>> = OnceLock::new();

/// Start the helper if `flag_file` exists. Call while the daemon has only one thread.
pub fn init(flag_file: &str) {
    // The Cadence USB3 controller (TI J721E) is started from the initfs, where there is no /etc flag
    // file, and its USB disk can be the root: forking the multi-threaded xhcid directly can deadlock
    // (see above), so the helper is always used there.
    let cdns = std::env::var("HWD_DT_COMPATIBLE").is_ok_and(|c| c.contains("cdns,usb3"));
    let enabled = cdns || std::path::Path::new(flag_file).exists();
    if !enabled {
        log::info!("driver spawning: in process (no {flag_file})");
        return;
    }
    let started = std::env::current_exe().and_then(|exe| {
        Command::new(exe)
            .arg("--spawner")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
    });
    match started {
        Ok(mut child) => {
            let (stdin, stdout) = (child.stdin.take().unwrap(), child.stdout.take().unwrap());
            log::info!("driver spawning: via helper process {}", child.id());
            let _ = HELPER.set(Mutex::new(Some(Helper { _child: child, stdin, stdout })));
        }
        Err(err) => log::warn!("driver spawning: helper failed to start ({err}), in process"),
    }
}

fn write_msg(w: &mut impl Write, payload: &[u8]) -> io::Result<()> {
    w.write_all(&(payload.len() as u32).to_le_bytes())?;
    w.write_all(payload)?;
    w.flush()
}

fn read_msg(r: &mut impl Read) -> io::Result<Vec<u8>> {
    let mut len = [0u8; 4];
    r.read_exact(&mut len)?;
    let mut buf = vec![0u8; u32::from_le_bytes(len) as usize];
    r.read_exact(&mut buf)?;
    Ok(buf)
}

/// One request/reply with the helper. `op` is the opcode byte slice, `pid`
/// an optional pid argument. Returns the reply payload after the status byte.
fn request(op: &[u8], pid: Option<u32>) -> io::Result<Vec<u8>> {
    let mut msg = op.to_vec();
    if let Some(pid) = pid {
        msg.extend_from_slice(&pid.to_le_bytes());
    }
    round_trip(&msg)
}

fn round_trip(msg: &[u8]) -> io::Result<Vec<u8>> {
    let helper = HELPER
        .get()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "no spawner helper"))?;
    let mut guard = helper.lock().unwrap_or_else(|e| e.into_inner());
    let h = guard
        .as_mut()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "spawner helper is gone"))?;
    let result = write_msg(&mut h.stdin, msg).and_then(|()| read_msg(&mut h.stdout));
    match result {
        Ok(reply) if reply.first() == Some(&b'O') => Ok(reply[1..].to_vec()),
        Ok(reply) => Err(io::Error::new(
            io::ErrorKind::Other,
            String::from_utf8_lossy(reply.get(1..).unwrap_or(&[])).into_owned(),
        )),
        Err(err) => {
            log::warn!("spawner helper channel failed ({err}); falling back to in-process spawning");
            *guard = None;
            Err(err)
        }
    }
}

/// Spawn `command args...` with stdin from /scheme/null. Uses the helper when
/// it is running, otherwise (or if the helper fails) forks in process.
pub fn spawn(command: &str, args: &[String]) -> io::Result<DriverProc> {
    if HELPER.get().is_some_and(|h| h.lock().map(|g| g.is_some()).unwrap_or(false)) {
        let mut msg = vec![b'S'];
        for s in std::iter::once(command).chain(args.iter().map(|a| a.as_str())) {
            msg.extend_from_slice(&(s.len() as u32).to_le_bytes());
            msg.extend_from_slice(s.as_bytes());
        }
        match round_trip(&msg) {
            Ok(reply) if reply.len() == 4 => {
                return Ok(DriverProc::Helper(u32::from_le_bytes(reply[..4].try_into().unwrap())))
            }
            // The helper ran Command::spawn and it failed (e.g. ENOENT).
            Err(err) if HELPER.get().is_some_and(|h| h.lock().map(|g| g.is_some()).unwrap_or(false)) => {
                return Err(err)
            }
            _ => {} // helper is gone: fall through
        }
    }
    let stdin = std::fs::File::open("/scheme/null")
        .map(Stdio::from)
        .unwrap_or_else(|_| Stdio::inherit());
    Command::new(command).args(args).stdin(stdin).spawn().map(DriverProc::Local)
}

/// The helper: `<daemon> --spawner`. Single threaded, serves requests until stdin closes.
pub fn run_helper() -> ! {
    let mut children: HashMap<u32, Child> = HashMap::new();
    let mut stdin = io::stdin().lock();
    let mut stdout = io::stdout().lock();
    loop {
        let Ok(msg) = read_msg(&mut stdin) else {
            std::process::exit(0); // xhcid is gone
        };
        let reply: Vec<u8> = match msg.first() {
            Some(b'S') => match helper_spawn(&msg[1..]) {
                Ok(child) => {
                    let pid = child.id();
                    children.insert(pid, child);
                    let mut r = vec![b'O'];
                    r.extend_from_slice(&pid.to_le_bytes());
                    r
                }
                Err(err) => [b"E".as_slice(), err.to_string().as_bytes()].concat(),
            },
            Some(b'K') | Some(b'W') if msg.len() == 5 => {
                let pid = u32::from_le_bytes(msg[1..5].try_into().unwrap());
                match children.get_mut(&pid) {
                    None => b"Eunknown pid".to_vec(),
                    Some(child) => {
                        let killed = if msg[0] == b'K' { child.kill() } else { Ok(()) };
                        match killed.and_then(|()| child.try_wait()) {
                            Ok(status) => {
                                let text = status.map(|s| s.to_string()).unwrap_or_default();
                                if !text.is_empty() {
                                    children.remove(&pid);
                                }
                                [b"O".as_slice(), text.as_bytes()].concat()
                            }
                            Err(err) => [b"E".as_slice(), err.to_string().as_bytes()].concat(),
                        }
                    }
                }
            }
            _ => b"Ebad request".to_vec(),
        };
        if write_msg(&mut stdout, &reply).is_err() {
            std::process::exit(0);
        }
    }
}

fn helper_spawn(mut body: &[u8]) -> io::Result<Child> {
    let mut strings: Vec<String> = Vec::new();
    while body.len() >= 4 {
        let len = u32::from_le_bytes(body[..4].try_into().unwrap()) as usize;
        let s = body
            .get(4..4 + len)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "short spawn request"))?;
        strings.push(String::from_utf8_lossy(s).into_owned());
        body = &body[4 + len..];
    }
    let (command, args) = strings
        .split_first()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "empty spawn request"))?;
    let stdin = std::fs::File::open("/scheme/null")
        .map(Stdio::from)
        .unwrap_or_else(|_| Stdio::inherit());
    // stdout is the reply channel: children must not inherit it; give them
    // the daemon's stderr instead.
    let out = io::stderr()
        .as_fd()
        .try_clone_to_owned()
        .map(Stdio::from)
        .unwrap_or_else(|_| Stdio::null());
    Command::new(command).args(args).stdin(stdin).stdout(out).spawn()
}

use std::os::fd::AsFd;
