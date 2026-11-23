//! Non-blocking logging: `log` calls format their message and push it into a bounded channel; a
//! background thread hands it to the real redox-log logger (stderr + the logging scheme), so a log
//! call can never stall the bus/poll thread on the serial console. If the channel is full the message
//! is dropped (counted, reported once the channel drains).

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{sync_channel, SyncSender, TrySendError};
use std::time::Duration;

use log::{Level, LevelFilter, Log, Metadata, Record};
use redox_log::{OutputBuilder, RedoxLogger};

struct Msg {
    level: Level,
    target: String,
    module: Option<String>,
    file: Option<String>,
    line: Option<u32>,
    text: String,
}

struct AsyncLogger {
    tx: SyncSender<Msg>,
    inner: &'static RedoxLogger,
    dropped: AtomicU64,
}

impl Log for AsyncLogger {
    // NOTE: RedoxLogger::enabled() only returns true for the exact level of its outputs (Info here), so
    // gating on it silently dropped every Warn/Error record; the per-output filters inside inner.log()
    // are what decide, so this front end passes everything up to Info through.
    fn enabled(&self, m: &Metadata) -> bool {
        m.level() <= LevelFilter::Info
    }

    fn log(&self, r: &Record) {
        if r.level() > LevelFilter::Info {
            return;
        }
        let msg = Msg {
            level: r.level(),
            target: r.target().to_string(),
            module: r.module_path().map(|s| s.to_string()),
            file: r.file().map(|s| s.to_string()),
            line: r.line(),
            text: format!("{}", r.args()),
        };
        if let Err(TrySendError::Full(_)) = self.tx.try_send(msg) {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn flush(&self) {
        self.inner.flush();
    }
}

/// Same outputs as common::setup_logging (stderr, <name>.log and <name>.ansi.log in the logging
/// scheme at Info), but behind an asynchronous front end.
pub fn setup(category: &str, subcategory: &str, logfile_base: &str) {
    RedoxLogger::init_timezone();
    let level = LevelFilter::Info;
    let mut logger = RedoxLogger::new().with_output(
        OutputBuilder::stderr()
            .with_filter(level)
            .with_ansi_escape_codes()
            .flush_on_newline(true)
            .build(),
    );
    #[cfg(target_os = "redox")]
    {
        match OutputBuilder::in_redox_logging_scheme(category, subcategory, format!("{logfile_base}.log")) {
            Ok(b) => logger = logger.with_output(b.with_filter(level).flush_on_newline(true).build()),
            Err(e) => eprintln!("Failed to create {logfile_base}.log: {e}"),
        }
        match OutputBuilder::in_redox_logging_scheme(category, subcategory, format!("{logfile_base}.ansi.log")) {
            Ok(b) => {
                logger = logger.with_output(b.with_filter(level).with_ansi_escape_codes().flush_on_newline(true).build())
            }
            Err(e) => eprintln!("Failed to create {logfile_base}.ansi.log: {e}"),
        }
    }
    #[cfg(not(target_os = "redox"))]
    let _ = (category, subcategory, logfile_base);

    let inner: &'static RedoxLogger = Box::leak(Box::new(logger));
    let (tx, rx) = sync_channel::<Msg>(8192);
    let al: &'static AsyncLogger = Box::leak(Box::new(AsyncLogger { tx, inner, dropped: AtomicU64::new(0) }));
    if log::set_logger(al).is_err() {
        eprintln!("wilcd: logger already set");
        return;
    }
    log::set_max_level(level);

    let _ = std::thread::Builder::new().name("wilcd-log".into()).spawn(move || {
        let mut reported = 0u64;
        loop {
            match rx.recv_timeout(Duration::from_millis(500)) {
                Ok(m) => {
                    inner.log(
                        &Record::builder()
                            .args(format_args!("{}", m.text))
                            .level(m.level)
                            .target(&m.target)
                            .module_path(m.module.as_deref())
                            .file(m.file.as_deref())
                            .line(m.line)
                            .build(),
                    );
                }
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => return,
            }
            let d = al.dropped.load(Ordering::Relaxed);
            if d != reported {
                reported = d;
                inner.log(
                    &Record::builder()
                        .args(format_args!("wilcd: log channel overflowed: {d} message(s) dropped so far"))
                        .level(Level::Warn)
                        .target("wilcd")
                        .build(),
                );
            }
        }
    });
}
