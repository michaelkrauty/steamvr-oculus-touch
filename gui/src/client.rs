// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

use serde_json::Value;
use std::{
    io::Read,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, Sender},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

/// Why a status probe failed: `down` only when the daemon is known not to run.
#[derive(Clone, Debug, PartialEq)]
pub struct StatusError {
    pub down: bool,
    pub message: String,
}

impl From<String> for StatusError {
    fn from(message: String) -> Self {
        Self {
            down: false,
            message,
        }
    }
}

impl From<&str> for StatusError {
    fn from(message: &str) -> Self {
        message.to_owned().into()
    }
}

pub type StatusResult = Result<Value, StatusError>;

/// Holds only the newest value, so a window that stops reading never queues samples.
pub struct Latest<T>(Mutex<Option<T>>);

impl<T> Default for Latest<T> {
    fn default() -> Self {
        Self(Mutex::new(None))
    }
}

impl<T> Latest<T> {
    pub fn put(&self, value: T) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(value);
    }

    pub fn take(&self) -> Option<T> {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).take()
    }
}

pub type Doctor = (crate::config_stats::ConfigStats, Result<Value, String>);

pub struct Client {
    pub status: Arc<Latest<(StatusResult, Instant)>>,
    pub doctor: Arc<Latest<Doctor>>,
    shown: Arc<AtomicBool>,
    refresh: Sender<()>,
    poll: Sender<()>,
}

/// Waits for the next sample: `interval` while shown, else until woken.
/// Returns false once the client is gone.
fn wait(wake: &Receiver<()>, shown: &AtomicBool, interval: Duration) -> bool {
    let woken = if shown.load(Ordering::Relaxed) {
        match wake.recv_timeout(interval) {
            Err(mpsc::RecvTimeoutError::Timeout) => return true,
            other => other.is_ok(),
        }
    } else {
        wake.recv().is_ok()
    };
    while wake.try_recv().is_ok() {}
    woken
}

/// The second status sample follows the first quickly so that rates appear at once.
const FIRST_INTERVAL: Duration = Duration::from_millis(400);
#[cfg(target_os = "linux")]
pub const STATUS_INTERVAL: Duration = Duration::from_millis(1500);
// Windows starts a process per probe.
#[cfg(not(target_os = "linux"))]
pub const STATUS_INTERVAL: Duration = Duration::from_secs(2);

impl Client {
    pub fn start(ctx: eframe::egui::Context) -> Self {
        let (refresh, requests) = mpsc::channel();
        let (poll, polls) = mpsc::channel();
        let shown = Arc::new(AtomicBool::new(true));
        let client = Self {
            status: Arc::default(),
            doctor: Arc::default(),
            shown: shown.clone(),
            refresh,
            poll,
        };
        // Separate workers keep a slow doctor from delaying the live status board.
        let (slot, awake, repaint) = (client.status.clone(), shown.clone(), ctx.clone());
        thread::spawn(move || {
            let mut interval = FIRST_INTERVAL;
            loop {
                slot.put((status(), Instant::now()));
                repaint.request_repaint();
                if !wait(&polls, &awake, interval) {
                    break;
                }
                interval = STATUS_INTERVAL;
            }
        });
        let slot = client.doctor.clone();
        thread::spawn(move || loop {
            let config = crate::config_stats::ConfigStats::load();
            slot.put((config, invoke("doctor")));
            ctx.request_repaint();
            if !wait(&requests, &shown, Duration::from_secs(30)) {
                break;
            }
        });
        client
    }

    /// Pauses polling while the window is hidden and samples at once when it is shown again.
    pub fn set_shown(&self, shown: bool) {
        if self.shown.swap(shown, Ordering::Relaxed) != shown && shown {
            self.poll();
            self.refresh();
        }
    }

    /// Rerun the checks and reread the configuration now.
    pub fn refresh(&self) {
        let _ = self.refresh.send(());
    }

    /// Take the next status sample now.
    pub fn poll(&self) {
        let _ = self.poll.send(());
    }
}

/// One status sample: straight from the control socket on Linux, else through the CLI.
pub fn status() -> StatusResult {
    #[cfg(target_os = "linux")]
    if let Some(dir) = std::env::var_os("XDG_RUNTIME_DIR") {
        match socket_status(&Path::new(&dir).join("cv1touch/control.sock")) {
            Ok(value) => return Ok(value),
            Err(error) if error.down => return Err(error),
            // Fall back to the CLI, which explains other failures in full.
            Err(_) => {}
        }
    }
    match invoke_at(&executable(), "status", Duration::from_secs(10)) {
        Ok(value) => Ok(value),
        Err(message) => Err(supervised(
            StatusError {
                down: message.starts_with("cv1touch: cv1touchd isn't running"),
                message,
            },
            supervisor_waiting,
        )),
    }
}

/// A daemon that is down while its supervisor still runs, waiting to start it again, is not
/// stopped: Stop and Restart must reach the supervisor, and Start would do nothing.
fn supervised(error: StatusError, supervisor_waiting: impl FnOnce() -> bool) -> StatusError {
    if error.down && supervisor_waiting() {
        StatusError {
            down: false,
            message: SUPERVISOR_WAITING.into(),
        }
    } else {
        error
    }
}

/// The named mutex a Windows supervisor holds for its lifetime (src/bin/cv1touchd.rs).
#[cfg(windows)]
const SUPERVISOR_MUTEX: &str = "Local\\cv1touch-supervisor";

/// The message of a down daemon whose supervisor will start it again.
pub const SUPERVISOR_WAITING: &str = "cv1touchd is down; its supervisor will start it again";

/// Whether a Windows supervisor runs. Opening its mutex never takes it, so this cannot get in a
/// starting supervisor's way.
#[cfg(windows)]
fn supervisor_waiting() -> bool {
    use windows_sys::Win32::{Foundation::CloseHandle, System::Threading::OpenMutexW};
    const SYNCHRONIZE: u32 = 0x0010_0000;
    let name: Vec<u16> = SUPERVISOR_MUTEX.encode_utf16().chain([0]).collect();
    // SAFETY: a NUL-terminated name; a handle opened here is closed at once.
    unsafe {
        let handle = OpenMutexW(SYNCHRONIZE, 0, name.as_ptr());
        if handle.is_null() {
            return false;
        }
        CloseHandle(handle);
    }
    true
}

#[cfg(not(windows))]
fn supervisor_waiting() -> bool {
    false
}

#[cfg(target_os = "linux")]
fn socket_status(path: &Path) -> StatusResult {
    use std::io::{BufRead, BufReader, ErrorKind, Write};
    let mut stream = std::os::unix::net::UnixStream::connect(path).map_err(|e| StatusError {
        down: matches!(e.kind(), ErrorKind::NotFound | ErrorKind::ConnectionRefused),
        message: if matches!(e.kind(), ErrorKind::NotFound | ErrorKind::ConnectionRefused) {
            "cv1touchd isn't running".to_owned()
        } else {
            format!("Could not reach cv1touchd: {e}")
        },
    })?;
    let timeout = Some(Duration::from_secs(2));
    let mut reply = String::new();
    stream
        .set_read_timeout(timeout)
        .and_then(|()| stream.set_write_timeout(timeout))
        .and_then(|()| stream.write_all(b"status\n"))
        .and_then(|()| BufReader::new(stream).read_line(&mut reply))
        .map_err(|e| format!("Could not read cv1touchd status: {e}"))?;
    reply
        .trim_end()
        .strip_prefix("ok ")
        .and_then(|json| serde_json::from_str(json).ok())
        .filter(valid_status)
        .ok_or_else(|| "cv1touchd returned invalid status".into())
}

fn valid_status(value: &Value) -> bool {
    value["generation"].as_u64().is_some()
        && value["engine_ready"].is_boolean()
        && value["hands"].is_array()
        && value["sensors"].is_array()
}

pub(crate) fn executable() -> PathBuf {
    let name = if cfg!(windows) {
        "cv1touch.exe"
    } else {
        "cv1touch"
    };
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|p| p.join(name)))
        .filter(|p| p.is_file())
        .unwrap_or_else(|| name.into())
}

pub(crate) fn invoke(subcommand: &str) -> Result<Value, String> {
    invoke_at(&executable(), subcommand, Duration::from_secs(10))
}

/// What a finished CLI run printed, and its exit code (None when a signal ended it).
pub struct Output {
    pub code: Option<i32>,
    pub stdout: Vec<u8>,
    pub stderr: String,
}

/// Runs the CLI with `args` and no terminal, killing it after `timeout`.
pub(crate) fn run(args: &[&str], timeout: Duration) -> Result<Output, String> {
    run_at(&executable(), args, timeout)
}

pub(crate) fn run_at(path: &Path, args: &[&str], timeout: Duration) -> Result<Output, String> {
    let name = args.first().copied().unwrap_or_default();
    let mut command = Command::new(path);
    command
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x08000000);
    }
    let mut child = command
        .spawn()
        .map_err(|e| format!("Could not run cv1touch {name}: {e}"))?;
    // Drain both pipes concurrently so a verbose child cannot block before exit.
    let (tx, rx) = mpsc::channel();
    for (which, mut pipe) in [
        (
            0,
            Box::new(child.stdout.take().unwrap()) as Box<dyn Read + Send>,
        ),
        (
            1,
            Box::new(child.stderr.take().unwrap()) as Box<dyn Read + Send>,
        ),
    ] {
        let tx = tx.clone();
        thread::spawn(move || {
            let mut data = Vec::new();
            let result = pipe.read_to_end(&mut data).map(|_| data);
            let _ = tx.send((which, result));
        });
    }
    drop(tx);
    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(10)),
            Ok(None) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("cv1touch {name} timed out"));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("Could not wait for cv1touch {name}: {e}"));
            }
        }
    };
    let mut streams = [Vec::new(), Vec::new()];
    for _ in 0..2 {
        let (which, result) = rx
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .map_err(|_| format!("cv1touch {name} timed out reading output"))?;
        streams[which] = result.map_err(|e| format!("Could not read cv1touch {name}: {e}"))?;
    }
    let [stdout, stderr] = streams;
    Ok(Output {
        code: status.code(),
        stdout,
        stderr: String::from_utf8_lossy(&stderr).trim().to_owned(),
    })
}

fn invoke_at(path: &Path, subcommand: &str, timeout: Duration) -> Result<Value, String> {
    let out = run_at(path, &[subcommand, "--json"], timeout)?;
    // doctor exits 1 when a check fails, but still returns a useful JSON report.
    let value: Value = serde_json::from_slice(&out.stdout).map_err(|_| {
        if out.stderr.is_empty() {
            format!("cv1touch {subcommand} returned invalid data")
        } else {
            out.stderr.clone()
        }
    })?;
    let valid = match subcommand {
        "doctor" => {
            value["checks"].as_array().is_some_and(|checks| {
                !checks.is_empty()
                    && checks
                        .iter()
                        .all(|check| check["ok"].is_boolean() && check["detail"].is_string())
            }) && matches!(out.code, Some(0 | 1))
        }
        "status" => out.code == Some(0) && valid_status(&value),
        _ => false,
    };
    if !valid {
        return Err(format!("cv1touch {subcommand} returned invalid data"));
    }
    Ok(value)
}

#[cfg(test)]
mod supervisor_tests {
    use super::*;

    #[test]
    fn a_down_daemon_with_a_waiting_supervisor_is_not_stopped() {
        let down = || StatusError {
            down: true,
            message: "cv1touch: cv1touchd isn't running".into(),
        };
        assert!(supervised(down(), || true).message.contains("supervisor"));
        assert!(!supervised(down(), || true).down);
        assert_eq!(supervised(down(), || false), down());
        let other: StatusError = "timed out".into();
        assert_eq!(supervised(other.clone(), || panic!("not consulted")), other);
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    #[test]
    fn subprocess_deadline_schema_and_recovery() {
        let dir = std::env::temp_dir().join(format!("cv1touch-client-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let script = dir.join("fake");
        let write = |body: &str| {
            std::fs::write(&script, format!("#!/bin/sh\n{body}\n")).unwrap();
            std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o700)).unwrap();
        };
        write("exec sleep 5");
        assert!(invoke_at(&script, "status", Duration::from_millis(100))
            .unwrap_err()
            .contains("timed out"));
        write("echo '{'");
        assert!(invoke_at(&script, "status", Duration::from_secs(1)).is_err());
        write("echo '{}'");
        assert!(invoke_at(&script, "status", Duration::from_secs(1)).is_err());
        write("echo '{\"generation\":1,\"engine_ready\":true,\"hands\":[],\"sensors\":[]}'");
        assert!(invoke_at(&script, "status", Duration::from_secs(1)).is_ok());
        write("echo '{\"checks\":[{\"ok\":false,\"detail\":\"failed\"}]}'; exit 1");
        assert!(invoke_at(&script, "doctor", Duration::from_secs(1)).is_ok());
        write("echo '{\"checks\":[]}'");
        assert!(invoke_at(&script, "doctor", Duration::from_secs(1)).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn socket_status_reads_one_reply_and_reports_a_stopped_daemon() {
        use std::io::{BufRead, BufReader, Write};
        use std::os::unix::net::UnixListener;
        let dir = std::env::temp_dir().join(format!("cv1touch-ipc-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("control.sock");
        assert!(socket_status(&path).unwrap_err().down);
        let serve = |reply: &'static str| {
            let _ = std::fs::remove_file(&path);
            let listener = UnixListener::bind(&path).unwrap();
            thread::spawn(move || {
                let (stream, _) = listener.accept().unwrap();
                let mut line = String::new();
                BufReader::new(&stream).read_line(&mut line).unwrap();
                assert_eq!(line, "status\n");
                (&stream).write_all(reply.as_bytes()).unwrap();
            })
        };
        let server =
            serve("ok {\"generation\":3,\"engine_ready\":true,\"hands\":[],\"sensors\":[]}\n");
        assert_eq!(socket_status(&path).unwrap()["generation"], 3);
        server.join().unwrap();
        let server = serve("err busy\n");
        let error = socket_status(&path).unwrap_err();
        assert!(!error.down, "{error:?}");
        server.join().unwrap();
        // The socket file outlives its listener: connecting is refused. Wait for any concurrent
        // test's forked child to exec and close its inherited CLOEXEC copy of the listener fd.
        let _ = std::fs::remove_file(&path);
        drop(UnixListener::bind(&path).unwrap());
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            match std::os::unix::net::UnixStream::connect(&path) {
                Ok(_) => thread::sleep(Duration::from_millis(1)),
                Err(_) => break,
            }
        }
        let error = socket_status(&path).unwrap_err();
        assert!(error.down, "{error:?}");
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[cfg(test)]
mod delivery_tests {
    use super::*;

    #[test]
    fn latest_keeps_only_the_newest_value() {
        let slot = Latest::default();
        assert_eq!(slot.take(), None);
        for i in 0..1000 {
            slot.put(i);
        }
        assert_eq!(slot.take(), Some(999));
        assert_eq!(slot.take(), None);
    }

    #[test]
    fn hidden_polling_waits_until_woken() {
        let (wake, rx) = mpsc::channel();
        let shown = Arc::new(AtomicBool::new(false));
        let (done_tx, done) = mpsc::channel();
        let flag = shown.clone();
        thread::spawn(move || {
            let _ = done_tx.send(wait(&rx, &flag, Duration::from_millis(1)));
        });
        assert!(done.recv_timeout(Duration::from_millis(200)).is_err());
        wake.send(()).unwrap();
        assert_eq!(done.recv_timeout(Duration::from_secs(5)), Ok(true));

        let (_wake, rx) = mpsc::channel::<()>();
        shown.store(true, Ordering::Relaxed);
        assert!(wait(&rx, &shown, Duration::from_millis(1)));
        drop(wake);
    }
}
