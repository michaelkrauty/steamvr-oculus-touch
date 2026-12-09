// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! `cv1touch report`: one zip file with what it takes to see what went wrong on someone else's
//! computer. A summary (versions of cv1touch, its daemon and its SteamVR driver, system,
//! `doctor`'s checks, the Oculus USB devices and the drivers they run with, which programs run,
//! the daemon's status, setup's state), the daemon's logs and last week of its journal, SteamVR's
//! logs (their ends), the newest setup stage logs and pairing record, cv1touch's settings,
//! calibration, station layouts and render offsets with its record of headset alignments, the
//! driver's manifest, and the radio's traffic around the controllers' last dropouts
//! (`cv1touch::flight`). Nothing else: no other recordings, nothing outside cv1touch's and
//! SteamVR's files. Home paths, the login name, device serial numbers, the hostname field of
//! journal lines and network addresses are redacted automatically from text entries.

use super::*;
use cv1touch::calendar::Utc;
use cv1touch::supervise;
use cv1touch::zip::ZipWriter;
use std::io::{Read, Seek, SeekFrom};

/// The most of one log a report keeps: its end, where the problem usually is.
const LOG_TAIL: u64 = 4 << 20;
/// How many of the newest dropout recordings a report sends.
const DROPOUTS: usize = 3;
/// How many of the newest setup stage logs a report sends.
const SETUP_LOGS: usize = 5;

/// The files directly in `dir` whose names `keep` accepts, newest first.
fn newest(dir: &Path, keep: impl Fn(&str) -> bool) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut found: Vec<(SystemTime, PathBuf)> = entries
        .filter_map(|e| e.ok())
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter(|e| keep(&e.file_name().to_string_lossy()))
        .map(|e| (modified(&e.path()), e.path()))
        .collect();
    found.sort_by(|a, b| b.cmp(a));
    found.into_iter().map(|(_, p)| p).collect()
}

fn is_setup_log(name: &str) -> bool {
    super::guided_setup::setup_file(name).is_some_and(|(_, _, log)| log)
}

/// A record `cv1touch pair` saved: `<unix seconds>-<check|before|after>.json`.
fn is_pairing_record(name: &str) -> bool {
    name.strip_suffix(".json")
        .and_then(|n| n.split_once('-'))
        .is_some_and(|(s, label)| {
            !s.is_empty()
                && s.bytes().all(|b| b.is_ascii_digit())
                && matches!(label, "check" | "before" | "after")
        })
}

/// A pairing record without the radio addresses that identify the hardware: the headset's
/// and each controller's. `None` if it is not JSON.
fn pairing_without_addresses(data: &[u8]) -> Option<Vec<u8>> {
    let mut record: serde_json::Value = serde_json::from_slice(data).ok()?;
    let object = record.as_object_mut()?;
    object.remove("headset");
    if let Some(devices) = object.get_mut("devices").and_then(|d| d.as_array_mut()) {
        for info in devices.iter_mut().filter_map(|d| d.get_mut("info")) {
            if let Some(info) = info.as_object_mut() {
                info.remove("address");
            }
        }
    }
    serde_json::to_vec_pretty(&record).ok()
}

/// At most the last `max` bytes of `data`, from the start of a line, with a note saying how much
/// was left out; `before` bytes came before `data` (left out already).
fn line_tail(data: &[u8], max: usize, before: u64) -> Vec<u8> {
    if before == 0 && data.len() <= max {
        return data.to_vec();
    }
    let cut = data.len().saturating_sub(max);
    // a cut right after a line's end is a line's start; with no line start after it (one line
    // longer than `max`), the end of that line is kept
    let start = if cut > 0 && data[cut - 1] == b'\n' {
        cut
    } else {
        data[cut..]
            .iter()
            .position(|&b| b == b'\n')
            .map(|i| cut + i + 1)
            .filter(|&start| start < data.len())
            .unwrap_or(cut)
    };
    let mut kept =
        format!("[the first {} bytes are left out]\n", before + start as u64).into_bytes();
    kept.extend_from_slice(&data[start..]);
    kept
}

/// The end of the regular file at `path`, at most `max` bytes, from the start of a line (see
/// `line_tail`). Anything else (a FIFO, a device) is refused rather than waited on, and a file
/// still growing is read as long as it was.
fn tail(path: &Path, max: u64) -> io::Result<Vec<u8>> {
    let mut file = platform::fs::open_read_nonblocking(path)?;
    let meta = file.metadata()?;
    if !meta.is_file() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "not a regular file",
        ));
    }
    let len = meta.len();
    // one byte more than kept, to see whether the cut falls at a line's start
    let from = len.saturating_sub(max + 1);
    file.seek(SeekFrom::Start(from))?;
    let mut end = Vec::new();
    file.take(len - from).read_to_end(&mut end)?;
    Ok(line_tail(&end, max as usize, from))
}

fn modified(path: &Path) -> SystemTime {
    std::fs::metadata(path)
        .and_then(|m| m.modified())
        .unwrap_or_else(|_| SystemTime::now())
}

/// A report being put together: its files, and what could not be collected.
struct Report {
    files: Vec<(String, Vec<u8>, SystemTime)>,
    missing: Vec<String>,
    /// What cv1touch's directories hold.
    listed: Vec<String>,
}

impl Report {
    /// The end of the file at `from` as `name`; a missing file is noted only if `expected`.
    fn log(&mut self, name: &str, from: &Path, expected: bool) {
        match tail(from, LOG_TAIL) {
            Ok(data) => self.files.push((name.into(), data, modified(from))),
            Err(e) if e.kind() == io::ErrorKind::NotFound && !expected => {}
            Err(e) => self
                .missing
                .push(format!("{name}: {} ({e})", from.display())),
        }
    }

    /// A recording sent whole (a dropout's is under 3 MB); a larger one is left out, and said so.
    fn recording(&mut self, name: &str, from: &Path) {
        match std::fs::metadata(from) {
            Ok(m) if m.len() <= LOG_TAIL => self.log(name, from, false),
            Ok(m) => self
                .missing
                .push(format!("{name}: {} bytes, too large to send", m.len())),
            Err(_) => {}
        }
    }

    /// The names and sizes of the files directly in `dir`, for the summary: recordings and
    /// backups are not sent, but whether they are there can matter.
    fn listing(&mut self, dir: &Path) {
        let Ok(entries) = std::fs::read_dir(dir) else {
            return;
        };
        let mut lines: Vec<String> = entries
            .filter_map(|e| e.ok())
            .filter_map(|e| {
                let name = e.file_name().to_string_lossy().into_owned();
                let meta = e.metadata().ok()?;
                Some(if meta.is_dir() {
                    format!("  {name}/")
                } else if meta.is_symlink() {
                    let to = std::fs::read_link(e.path()).unwrap_or_default();
                    format!("  {name} -> {}", to.display())
                } else {
                    format!("  {name}  {} bytes", meta.len())
                })
            })
            .collect();
        lines.sort();
        self.listed.push(format!("{}:", dir.display()));
        self.listed.extend(lines);
    }
}

/// One line per device or interface.
fn usb_lines(nodes: &[cv1touch::platform::usb::Node]) -> Vec<String> {
    nodes
        .iter()
        .map(|n| {
            let driver = n.driver.as_deref().unwrap_or("none");
            let problem = n
                .problem
                .map_or(String::new(), |p| format!(", Windows problem code {p}"));
            let name = if n.name.is_empty() { "-" } else { &n.name };
            format!(
                "  {:04x}:{:04x}  {name}  (driver: {driver}{problem})  {}",
                OCULUS, n.product, n.id
            )
        })
        .collect()
}

fn pretty(value: &serde_json::Value) -> String {
    serde_json::to_string_pretty(value).unwrap_or_default()
}

/// The summary, report.txt.
fn summary(created: SystemTime, report: &mut Report) -> String {
    let mut text = vec![
        format!("cv1touch report, {}", Utc::of(created).iso()),
        format!(
            "cv1touch {} (shm ABI {})",
            env!("CARGO_PKG_VERSION"),
            cv1touch::ffi::CV1T_SHM_VERSION
        ),
        format!("System: {}", platform::system::description()),
        format!("Daemon: {}", daemon_version()),
        format!("SteamVR driver: {}", driver_library_metadata()),
        String::new(),
        "Checks (cv1touch doctor)".into(),
    ];
    let (checks, daemon) = doctor_checks();
    for (name, ok, detail) in &checks {
        let (label, detail) = doctor_label(*ok, detail);
        text.push(format!("  {label} {name}: {detail}"));
    }
    text.push(String::new());
    text.push(format!("Oculus USB devices (vendor {OCULUS:04x})"));
    match platform::usb::devices(OCULUS) {
        Ok(nodes) if nodes.is_empty() => text.push("  none plugged in".into()),
        Ok(nodes) => text.extend(usb_lines(&nodes)),
        Err(e) => text.push(format!("  cannot list them: {e}")),
    }
    text.push(String::new());
    text.push("Programs".into());
    text.push(match platform::process::running("vrserver") {
        Ok(true) => "  SteamVR (vrserver): running".into(),
        Ok(false) => "  SteamVR (vrserver): not running".into(),
        Err(e) => format!("  SteamVR (vrserver): cannot tell ({e})"),
    });
    #[cfg(windows)]
    for name in META_PROGRAMS {
        text.push(match platform::process::running(name) {
            Ok(running) => format!(
                "  Meta's Oculus software ({name}): {}",
                if running { "running" } else { "not running" }
            ),
            Err(e) => format!("  Meta's Oculus software ({name}): cannot tell ({e})"),
        });
    }
    text.push(match &daemon {
        Some(_) => format!(
            "  cv1touchd: answering at {}",
            control::socket_path().display()
        ),
        None => format!(
            "  cv1touchd: not answering at {}",
            control::socket_path().display()
        ),
    });
    text.push(String::new());
    text.push("Daemon status (cv1touch status --json)".into());
    text.push(
        daemon
            .as_ref()
            .map_or("  none: the daemon is not answering".into(), pretty),
    );
    text.push(String::new());
    text.push("Setup (cv1touch setup --check --json)".into());
    text.push(match guided_setup::check_json() {
        Ok(value) => pretty(&value),
        Err(e) => format!("  {e}"),
    });
    text.push(String::new());
    text.push(
        "Files in cv1touch's directories (only its settings and calibration are sent)".into(),
    );
    if report.listed.is_empty() {
        text.push("  none: the directories do not exist yet".into());
    }
    text.append(&mut report.listed);
    if !report.missing.is_empty() {
        text.push(String::new());
        text.push("Could not be collected".into());
        text.extend(report.missing.drain(..).map(|m| format!("  {m}")));
    }
    text.join("\n") + "\n"
}

/// What the installed daemon says its version is (`cv1touchd --version`), from beside this
/// program, where both are installed.
fn daemon_version() -> String {
    let name = if cfg!(windows) {
        "cv1touchd.exe"
    } else {
        "cv1touchd"
    };
    let Some(path) = std::env::current_exe()
        .ok()
        .and_then(|exe| Some(exe.parent()?.join(name)))
    else {
        return "cannot find it".into();
    };
    let mut command = Command::new(&path);
    platform::process::without_window(&mut command);
    match command
        .arg("--version")
        .stdin(process::Stdio::null())
        .stderr(process::Stdio::null())
        .output()
    {
        Ok(out) if out.status.success() => {
            let text = String::from_utf8_lossy(&out.stdout).trim().to_string();
            format!("{text} ({})", file_metadata(&path))
        }
        Ok(out) => format!("{} --version: {}", path.display(), out.status),
        Err(e) => format!("{}: {e}", path.display()),
    }
}

/// The installed driver library's size and modification time.
fn driver_library_metadata() -> String {
    let lib = if cfg!(windows) {
        "bin/win64/driver_cv1touch.dll"
    } else {
        "bin/linux64/driver_cv1touch.so"
    };
    let path = steamvr::driver_dir().join(lib);
    format!("{} ({})", path.display(), file_metadata(&path))
}

fn file_metadata(path: &Path) -> String {
    match std::fs::metadata(path) {
        Ok(m) => format!(
            "{} bytes, modified {}",
            m.len(),
            m.modified().map_or("unknown".into(), |t| Utc::of(t).iso())
        ),
        Err(e) => e.to_string(),
    }
}

/// Drain the whole stream, retaining only the suffix and one byte of line-boundary context.
/// Memory is bounded by `max`, even for a single unterminated line; I/O is not bounded.
#[cfg(unix)]
fn stream_tail(mut reader: impl Read, max: usize) -> io::Result<Vec<u8>> {
    let mut ring = vec![0; max + 1];
    let mut next = 0;
    let mut total = 0u64;
    loop {
        match reader.read(&mut ring[next..]) {
            Ok(0) => break,
            Ok(n) => {
                total += n as u64;
                next = (next + n) % ring.len();
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    let len = total.min(ring.len() as u64) as usize;
    if total >= ring.len() as u64 {
        ring.rotate_left(next);
    }
    Ok(line_tail(&ring[..len], max, total - len as u64))
}

#[cfg(unix)]
fn journal_output(command: &mut Command) -> io::Result<(process::ExitStatus, Vec<u8>)> {
    let mut child = command
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()?;
    let data = stream_tail(
        child.stdout.take().expect("piped stdout"),
        LOG_TAIL as usize,
    );
    // A failed read must not leave a producer blocked on its pipe, or an unreaped child.
    if data.is_err() {
        let _ = child.kill();
    }
    let status = child.wait();
    if status.is_err() {
        let _ = child.kill();
        let _ = child.wait();
    }
    Ok((status?, data?))
}

/// The daemon's journal for the last week (Linux, where systemd runs it): a problem from an
/// earlier boot is often what the report is about.
#[cfg(unix)]
fn journal(report: &mut Report) {
    let output = journal_output(Command::new("journalctl").args([
        "--user",
        // Not `-u cv1touchd`: journald files many of the daemon's lines under another scope.
        "_COMM=cv1touchd",
        "--since",
        "7 days ago",
        "--no-pager",
        "-o",
        "short-iso-precise",
    ]));
    match output {
        Ok((status, data)) if status.success() => {
            report
                .files
                .push(("logs/journal.txt".into(), data, SystemTime::now()));
        }
        Ok((status, _)) => report
            .missing
            .push(format!("the daemon's journal: journalctl {status}")),
        Err(e) => report
            .missing
            .push(format!("the daemon's journal: journalctl: {e}")),
    }
}

#[cfg(windows)]
fn journal(_report: &mut Report) {}

/// The settings and calibration cv1touch keeps, which are small, by the folder they go in; not
/// its recordings.
fn kept() -> [(&'static str, PathBuf); 11] {
    [
        ("config", file::default_path()),
        ("config", align::registration_path()),
        ("config", align::render_path()),
        ("config", cv1touch::input_calibration::default_path()),
        ("config", cv1touch::settings::default_path()),
        ("config", cv1touch::track::landmarks::default_path()),
        ("state", cv1touch::track::biases::default_path()),
        ("state", guided_setup::journal_path()),
        // how far each headset alignment moved the controllers: whether the headset's space
        // stays put from one session to the next
        ("state", align::history_path()),
        ("state", align::layouts_path()),
        ("state", align::auto_render_path()),
    ]
}

/// Everything but the summary.
fn collect() -> Report {
    let mut report = Report {
        files: Vec::new(),
        missing: Vec::new(),
        listed: Vec::new(),
    };
    // the supervisor's logs: on Windows, where it runs the daemon, the current one is expected
    let logs = supervise::log_dir();
    report.log(
        "logs/cv1touchd.log",
        &logs.join("cv1touchd.log"),
        cfg!(windows),
    );
    for age in 1..=4 {
        let name = format!("cv1touchd.{age}.log");
        report.log(&format!("logs/{name}"), &logs.join(&name), false);
    }
    for name in [
        "installer.log",
        "uninstaller.log",
        "finish-setup.log",
        "finish-setup.previous.log",
    ] {
        report.log(&format!("logs/{name}"), &logs.join(name), false);
    }
    journal(&mut report);
    let steamvr = steamvr::log_dir();
    report.log("steamvr/vrserver.txt", &steamvr.join("vrserver.txt"), false);
    report.log(
        "steamvr/vrserver.previous.txt",
        &steamvr.join("vrserver.previous.txt"),
        false,
    );
    for (prefix, path) in kept() {
        let name = format!("{prefix}/{}", path.file_name().unwrap().to_string_lossy());
        report.log(&name, &path, false);
    }
    let dirs = platform::dirs::get();
    // what the radio did around the controllers' last dropouts: radio reports and haptic
    // commands, no camera images
    for path in cv1touch::flight::recordings(&dirs.state)
        .into_iter()
        .take(DROPOUTS)
    {
        let name = format!("state/{}", path.file_name().unwrap().to_string_lossy());
        report.recording(&name, &path);
    }
    for path in newest(&dirs.state, is_setup_log)
        .into_iter()
        .take(SETUP_LOGS)
    {
        let name = format!("state/{}", path.file_name().unwrap().to_string_lossy());
        report.log(&name, &path, false);
    }
    if let Some(path) = newest(&dirs.state.join("pairing"), is_pairing_record)
        .into_iter()
        .next()
    {
        let name = format!(
            "state/pairing/{}",
            path.file_name().unwrap().to_string_lossy()
        );
        report.log(&name, &path, false);
        if let Some((n, data, _)) = report.files.last_mut().filter(|(n, ..)| *n == name) {
            match pairing_without_addresses(data) {
                Some(clean) => *data = clean,
                None => {
                    report.missing.push(format!("{n}: not a pairing record"));
                    report.files.pop();
                }
            }
        }
    }
    let driver = steamvr::driver_dir();
    report.log(
        "driver/driver.vrdrivermanifest",
        &driver.join("driver.vrdrivermanifest"),
        false,
    );
    report.log(
        "driver/cv1touch-owned.json",
        &driver.join(".cv1touch-owned.json"),
        false,
    );
    report.listing(&dirs.config);
    report.listing(&dirs.state);
    // an interrupted log rotation leaves its logs in a staging folder and can leave a file in
    // the way of putting them back: the names and sizes say which
    report.listing(&logs);
    report.listing(&supervise::staging_dir());
    report
}

/// Writes a new file at `path` with `write` into what `create` makes there: if writing fails,
/// the half-written file is removed; a file `create` refuses (one already there) is never
/// touched.
fn save<W>(
    path: &Path,
    create: impl FnOnce(&Path) -> io::Result<W>,
    write: impl FnOnce(W) -> io::Result<()>,
) -> io::Result<()> {
    let out = create(path)?;
    let written = write(out);
    if written.is_err() {
        let _ = std::fs::remove_file(path);
    }
    written
}

/// Binary flight recordings (`*.rec`) contain only radio HID packets and haptics commands, no text.
fn is_binary_entry(name: &str) -> bool {
    name.ends_with(".rec")
}

/// Local home directory candidates used for exact path redaction.
fn local_home_dirs() -> Vec<String> {
    let mut homes = Vec::new();
    for var in ["HOME", "USERPROFILE"] {
        if let Ok(value) = std::env::var(var) {
            push_home_dir(&mut homes, &value);
        }
    }
    // Only derive a home directory from `desktop()` when it actually points to a `Desktop` child
    // (on Linux without a Desktop directory, `platform::dirs::desktop()` returns `$HOME` itself,
    // whose parent would be `/home`).
    if let Some(desktop) = platform::dirs::desktop() {
        if desktop
            .file_name()
            .is_some_and(|name| name.eq_ignore_ascii_case("desktop"))
        {
            if let Some(parent) = desktop.parent() {
                if parent.parent().is_some() {
                    push_home_dir(&mut homes, &parent.to_string_lossy());
                }
            }
        }
    }
    homes
}

fn is_user_container_dir(trimmed: &str) -> bool {
    if trimmed.eq_ignore_ascii_case("/home") || trimmed.eq_ignore_ascii_case("/users") {
        return true;
    }
    let b = trimmed.as_bytes();
    b.len() == 8
        && b[0].is_ascii_alphabetic()
        && b[1] == b':'
        && matches!(b[2], b'\\' | b'/')
        && b[3..8].eq_ignore_ascii_case(b"users")
}

fn push_home_dir(out: &mut Vec<String>, raw: &str) {
    let trimmed = raw.trim().trim_end_matches(['/', '\\']);
    // Ignore filesystem roots ("/", "C:") and top-level user containers ("/home", "/Users", "C:\Users").
    if trimmed.len() < 2
        || (trimmed.len() == 2
            && trimmed.as_bytes()[0].is_ascii_alphabetic()
            && trimmed.as_bytes()[1] == b':')
        || is_user_container_dir(trimmed)
    {
        return;
    }
    if !out.iter().any(|existing| existing == trimmed) {
        out.push(trimmed.to_string());
    }
}

struct HomePattern {
    needle: String,
    case_insensitive: bool,
}

/// Redacts personal paths, hardware serials (with consistent per-report aliases), journal
/// hostnames, and network addresses from all text entries of a diagnostic report.
struct Redactor {
    home_patterns: Vec<HomePattern>,
    /// `(uppercase_serial, alias)`, sorted longest-serial-first.
    serials: Vec<(String, String)>,
    /// Login names redacted wherever they stand as a whole word.
    users: Vec<String>,
    /// Controller fingerprints seen so far, shared by every entry so one controller keeps one
    /// alias across the whole report.
    controllers: std::cell::RefCell<Vec<String>>,
}

/// JSON keys whose values are schema labels (`left`, `right`, ...), never personal text, so a
/// login name that happens to match a label does not rewrite it.
const LABEL_KEYS: [&str; 6] = ["hand", "side", "device", "kind", "role", "mode"];

impl Redactor {
    fn discover(home_dirs: &[String], texts: &[&str]) -> Self {
        let mut home_patterns: Vec<HomePattern> = Vec::new();
        for dir in home_dirs {
            let trimmed = dir.trim().trim_end_matches(['/', '\\']);
            if trimmed.len() < 2 {
                continue;
            }
            let win_style = trimmed.as_bytes().get(1) == Some(&b':') || trimmed.contains('\\');
            let mut variants = vec![trimmed.to_string()];
            if trimmed.contains('\\') {
                variants.push(trimmed.replace('\\', "/"));
                variants.push(trimmed.replace('\\', "\\\\"));
            }
            for v in variants {
                if !home_patterns
                    .iter()
                    .any(|p| p.needle == v && p.case_insensitive == win_style)
                {
                    home_patterns.push(HomePattern {
                        needle: v,
                        case_insensitive: win_style,
                    });
                }
            }
        }
        home_patterns.sort_by(|a, b| {
            b.needle
                .len()
                .cmp(&a.needle.len())
                .then_with(|| a.needle.cmp(&b.needle))
        });

        let mut found = std::collections::BTreeSet::new();
        for text in texts {
            collect_serials(text, &mut found);
        }
        let mut sensor_n = 0usize;
        let mut hmd_n = 0usize;
        let mut lhb_n = 0usize;
        let mut lhr_n = 0usize;
        let mut device_n = 0usize;
        let mut serials: Vec<(String, String)> = Vec::new();
        for upper in found {
            let alias = if upper.starts_with("WMTD") {
                sensor_n += 1;
                format!("SENSOR-{sensor_n}")
            } else if upper.starts_with("WMHD") {
                hmd_n += 1;
                format!("HMD-{hmd_n}")
            } else if upper.starts_with("LHB-") {
                lhb_n += 1;
                format!("LHB-{lhb_n}")
            } else if upper.starts_with("LHR-") {
                lhr_n += 1;
                format!("LHR-{lhr_n}")
            } else {
                device_n += 1;
                format!("DEVICE-{device_n}")
            };
            if let Some(bare_hex) = upper.strip_prefix("LHB-") {
                if bare_hex.len() >= 6 && bare_hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                    serials.push((bare_hex.to_string(), alias.clone()));
                }
            }
            serials.push((upper, alias));
        }
        serials.sort_by(|a, b| b.0.len().cmp(&a.0.len()).then_with(|| a.0.cmp(&b.0)));

        Self {
            home_patterns,
            serials,
            users: Vec::new(),
            controllers: Default::default(),
        }
    }

    fn redact_str(&self, input: &str, is_journal: bool) -> String {
        self.redact_str_users(input, is_journal, true)
    }

    fn redact_str_users(&self, input: &str, is_journal: bool, users: bool) -> String {
        let mut s = if is_journal {
            redact_journal_hostnames(input)
        } else {
            input.to_string()
        };
        for pat in &self.home_patterns {
            s = replace_home_path(&s, &pat.needle, pat.case_insensitive);
        }
        s = redact_generic_user_paths(&s);
        for user in self.users.iter().filter(|_| users) {
            s = replace_user(&s, user);
        }
        for (serial_upper, alias) in &self.serials {
            s = replace_serial(&s, serial_upper, alias);
        }
        s = redact_radio_addresses(&s);
        s = redact_network_addresses(&s);
        s
    }

    fn redact_bytes(&self, bytes: &[u8], is_journal: bool) -> Vec<u8> {
        if let Ok(text) = std::str::from_utf8(bytes) {
            return self.redact_str(text, is_journal).into_bytes();
        }
        let mut out = Vec::with_capacity(bytes.len());
        for chunk in bytes.utf8_chunks() {
            if !chunk.valid().is_empty() {
                out.extend_from_slice(self.redact_str(chunk.valid(), is_journal).as_bytes());
            }
            out.extend_from_slice(chunk.invalid());
        }
        out
    }

    /// A JSON file with only its string values redacted, so keys, literals and layout stay as
    /// they were; `None` if it does not parse, since text redaction cannot find the
    /// controller identities it may hold.
    fn redact_json(&self, bytes: &[u8]) -> Option<Vec<u8>> {
        let text = std::str::from_utf8(bytes).ok()?;
        serde_json::from_str::<serde_json::Value>(text).ok()?;
        let mut out = String::with_capacity(text.len());
        let mut rest = text;
        let mut key = String::new();
        let mut controllers = self.controllers.borrow_mut();
        while let Some(open) = rest.find('"') {
            out.push_str(&rest[..=open]);
            let body = &rest[open + 1..];
            let mut close = 0;
            let mut escaped = false;
            for (i, b) in body.bytes().enumerate() {
                match b {
                    _ if escaped => escaped = false,
                    b'\\' => escaped = true,
                    b'"' => {
                        close = i;
                        break;
                    }
                    _ => {}
                }
            }
            let (value, after) = body.split_at(close);
            let is_key = after[1..].trim_start().starts_with(':');
            let literal = &rest[open..open + close + 2];
            let decoded = serde_json::from_str::<String>(literal).unwrap_or_default();
            let replaced = if is_key {
                key = decoded;
                None
            } else if key == "identity" || key == "partner" {
                // Controller fingerprints are stable across sessions; an alias per report keeps
                // mirrored pairs linkable without publishing them.
                let n = match controllers.iter().position(|c| *c == decoded) {
                    Some(n) => n,
                    None => {
                        controllers.push(decoded);
                        controllers.len() - 1
                    }
                };
                Some(format!("CONTROLLER-{}", n + 1))
            } else {
                let users = !LABEL_KEYS.contains(&key.as_str());
                Some(self.redact_str_users(&decoded, false, users)).filter(|r| *r != decoded)
            };
            match replaced {
                Some(r) => {
                    out.pop();
                    out.push_str(&serde_json::to_string(&r).unwrap());
                }
                None => {
                    out.push_str(value);
                    out.push('"');
                }
            }
            rest = &after[1..];
        }
        out.push_str(rest);
        Some(out.into_bytes())
    }
}

fn redact_report(
    summary: &mut String,
    files: &mut Vec<(String, Vec<u8>, SystemTime)>,
    homes: &[String],
    users: &[String],
) {
    let mut owned_texts: Vec<String> = Vec::new();
    for (name, data, _) in files.iter() {
        if is_binary_entry(name) {
            continue;
        }
        if let Ok(text) = std::str::from_utf8(data) {
            owned_texts.push(text.to_string());
        } else {
            owned_texts.push(String::from_utf8_lossy(data).into_owned());
        }
    }
    let mut refs: Vec<&str> = Vec::with_capacity(owned_texts.len() + 1);
    refs.push(summary.as_str());
    for t in &owned_texts {
        refs.push(t.as_str());
    }
    let mut redactor = Redactor::discover(homes, &refs);
    redactor.users = users.to_vec();
    *summary = redactor.redact_str(summary, false);
    files.retain_mut(|(name, data, _)| {
        if is_binary_entry(name) {
            return true;
        }
        if name.ends_with(".json") {
            let Some(redacted) = redactor.redact_json(data) else {
                let name = redactor.redact_str(name, false);
                summary.push_str(&format!(
                    "\nOmitted {name}: not valid JSON, so its identities could not be redacted.\n"
                ));
                return false;
            };
            *data = redacted;
        } else {
            *data = redactor.redact_bytes(data, name == "logs/journal.txt");
        }
        true
    });
}

/// The login name, from the environment and from standard user home directories
/// (`/home/<name>`, `/Users/<name>`, `C:\Users\<name>`).
fn local_user_names(homes: &[String]) -> Vec<String> {
    let mut users: Vec<String> = Vec::new();
    let from_env = ["USER", "LOGNAME", "USERNAME"]
        .into_iter()
        .filter_map(|var| std::env::var(var).ok());
    let from_homes = homes.iter().filter_map(|h| {
        let trimmed = h.trim().trim_end_matches(['/', '\\']);
        let sep = trimmed.rfind(['/', '\\'])?;
        is_user_container_dir(&trimmed[..sep]).then(|| trimmed[sep + 1..].to_string())
    });
    for name in from_env.chain(from_homes) {
        let name = name.trim();
        if !name.is_empty() && !users.iter().any(|u| u.eq_ignore_ascii_case(name)) {
            users.push(name.to_string());
        }
    }
    users.sort_by_key(|u| std::cmp::Reverse(u.len()));
    users
}

/// Login names that are also ordinary words or too short to be told from parts of other text.
/// These are redacted only as a whole path segment (`/run/media/<name>/`), never in prose, so a
/// user named `steam` or `vr` does not turn every mention of SteamVR's words into `<USER>`.
fn is_ambiguous_user(name: &str) -> bool {
    const COMMON: [&str; 27] = [
        "true",
        "false",
        "null",
        "admin",
        "administrator",
        "user",
        "users",
        "root",
        "home",
        "test",
        "guest",
        "owner",
        "default",
        "public",
        "media",
        "system",
        "steam",
        "steamvr",
        "oculus",
        "cv1touch",
        "driver",
        "server",
        "local",
        "info",
        "error",
        "linux",
        "windows",
    ];
    name.chars().count() < 4 || COMMON.iter().any(|w| w.eq_ignore_ascii_case(name))
}

/// Replaces `user` (ASCII case-insensitively) with `<USER>` where it is a whole word: not
/// joined to letters or digits on either side. An ambiguous name ([`is_ambiguous_user`]) is
/// replaced only as a whole path segment.
fn replace_user(input: &str, user: &str) -> String {
    if user.is_empty() {
        return input.to_string();
    }
    let word = |b: u8| b.is_ascii_alphanumeric() || b >= 0x80;
    let path_only = is_ambiguous_user(user);
    let bytes = input.as_bytes();
    let n = user.len();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        if i + n <= bytes.len() && bytes[i..i + n].eq_ignore_ascii_case(user.as_bytes()) {
            let prev = i.checked_sub(1).map(|p| bytes[p]);
            let next = bytes.get(i + n).copied();
            let ok = if path_only {
                matches!(prev, Some(b'/' | b'\\'))
                    && next.is_none_or(|b| matches!(b, b'/' | b'\\') || !is_path_name_byte(b))
                    && !is_user_container_segment(bytes, i, n)
            } else {
                !prev.is_some_and(word) && !next.is_some_and(word)
            };
            if ok {
                out.push_str("<USER>");
                i += n;
                continue;
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Standard top-level user container segments (`/home/...`, `/Users/...`, `C:\Users\...`)
/// must stay intact even when the login name happens to be `home` or `users`.
fn is_user_container_segment(bytes: &[u8], i: usize, n: usize) -> bool {
    if !matches!(bytes.get(i + n), Some(b'/' | b'\\')) {
        return false;
    }
    let seg = &bytes[i..i + n];
    if seg.eq_ignore_ascii_case(b"home") {
        return i >= 1 && bytes[i - 1] == b'/' && (i == 1 || !is_path_name_byte(bytes[i - 2]));
    }
    if seg.eq_ignore_ascii_case(b"users") {
        let unix = i >= 1 && bytes[i - 1] == b'/' && (i == 1 || !is_path_name_byte(bytes[i - 2]));
        let win = i >= 3
            && bytes[i - 3].is_ascii_alphabetic()
            && bytes[i - 2] == b':'
            && matches!(bytes[i - 1], b'/' | b'\\')
            && (i == 3 || !bytes[i - 4].is_ascii_alphanumeric());
        return unix || win;
    }
    false
}

fn is_path_name_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.')
}

fn replace_home_path(input: &str, needle: &str, case_insensitive: bool) -> String {
    if needle.is_empty() || input.len() < needle.len() {
        return input.to_string();
    }
    let bytes = input.as_bytes();
    let nbytes = needle.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        if i + nbytes.len() <= bytes.len() {
            let slice = &bytes[i..i + nbytes.len()];
            let matched = if case_insensitive {
                slice.eq_ignore_ascii_case(nbytes)
            } else {
                slice == nbytes
            };
            let end = i + nbytes.len();
            let sep = if needle.contains('\\') { b'\\' } else { b'/' };
            let next_ok = match bytes.get(end) {
                None => true,
                Some(&b' ') | Some(&b'\'') => !is_dir_continuation(bytes, end, sep),
                Some(&b) => !is_path_name_byte(b),
            };
            if matched && next_ok {
                out.push_str("<HOME>");
                i += nbytes.len();
                continue;
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn is_user_seg_byte(b: u8) -> bool {
    !matches!(
        b,
        b'/' | b'\\'
            | b'"'
            | b'\''
            | b'\r'
            | b'\n'
            | b'\t'
            | b' '
            | b':'
            | b','
            | b')'
            | b']'
            | b'}'
            | b'('
            | b'['
            | b'{'
            | b';'
            | b'='
            | b'>'
            | b'<'
    )
}

/// Finds the end of a user-directory name starting at `seg_start`.
/// When a matching path separator (`sep`) follows within a reasonable directory-name span (e.g.
/// `C:\Users\Alice Smith\AppData` or `/Users/Alice Smith/Library`), spaces inside the directory
/// name are included; otherwise scanning stops at the first whitespace or delimiter.
/// True when `bytes[pos..]` continues the same directory component across spaces or apostrophes
/// (e.g. `" Smith\AppData"` or `"'Brien\AppData"`), ending at `sep` without a trailing space.
fn is_dir_continuation(bytes: &[u8], pos: usize, sep: u8) -> bool {
    let mut j = pos;
    let mut spaces = 0usize;
    let limit = (pos + 64).min(bytes.len());
    while j < limit {
        let b = bytes[j];
        if b == sep {
            return j > pos + 1 && bytes[j - 1] != b' ' && bytes[j - 1] != b'\'';
        }
        if b == b' ' {
            spaces += 1;
            if spaces > 3 {
                return false;
            }
            j += 1;
            continue;
        }
        if b == b'\'' {
            // An apostrophe inside a directory name is followed by another name byte, not a delimiter.
            if bytes.get(j + 1).is_some_and(|&n| is_user_seg_byte(n)) {
                j += 1;
                continue;
            }
            return false;
        }
        if !is_user_seg_byte(b) {
            return false;
        }
        j += 1;
    }
    false
}

fn scan_user_segment(bytes: &[u8], seg_start: usize, sep: u8) -> usize {
    let mut simple_end = seg_start;
    while simple_end < bytes.len() && is_user_seg_byte(bytes[simple_end]) {
        simple_end += 1;
    }
    if !matches!(bytes.get(simple_end), Some(&b' ') | Some(&b'\'')) {
        return simple_end;
    }
    let mut j = simple_end;
    let mut spaces = 0usize;
    let limit = (seg_start + 64).min(bytes.len());
    while j < limit {
        let b = bytes[j];
        if b == sep {
            if j > seg_start && bytes[j - 1] != b' ' && bytes[j - 1] != b'\'' {
                return j;
            }
            return simple_end;
        }
        if b == b' ' {
            spaces += 1;
            if spaces > 3 {
                return simple_end;
            }
            j += 1;
            continue;
        }
        if b == b'\'' {
            if bytes.get(j + 1).is_some_and(|&n| is_user_seg_byte(n)) {
                j += 1;
                continue;
            }
            return simple_end;
        }
        if !is_user_seg_byte(b) {
            return simple_end;
        }
        j += 1;
    }
    simple_end
}

fn is_builtin_user_dir(seg: &str) -> bool {
    let lower = seg.to_ascii_lowercase();
    matches!(
        lower.as_str(),
        "public" | "default" | "default user" | "all users" | "shared" | "<user>" | "<home>"
    )
}

/// Redacts generic Unix (`/home/<user>`, `/Users/<user>`) and Windows (`C:\Users\<user>`,
/// `C:\\Users\\<user>`, `C:/Users/<user>`) user folder prefixes.
fn redact_generic_user_paths(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        let prev_ok = i == 0 || !is_path_name_byte(bytes[i - 1]);
        if prev_ok {
            let mut matched_unix = false;
            for prefix in ["/home/", "/Users/"] {
                if input[i..].starts_with(prefix) {
                    let seg_start = i + prefix.len();
                    let seg_end = scan_user_segment(bytes, seg_start, b'/');
                    let seg = &input[seg_start..seg_end];
                    if !seg.is_empty() && !is_builtin_user_dir(seg) {
                        out.push_str(prefix);
                        out.push_str("<USER>");
                        i = seg_end;
                        matched_unix = true;
                        break;
                    }
                }
            }
            if matched_unix {
                continue;
            }
            if i < bytes.len() && bytes[i].is_ascii_alphabetic() && bytes.get(i + 1) == Some(&b':')
            {
                let rest = &input[i + 2..];
                let matched_sep = if rest.len() >= 9
                    && rest.as_bytes()[0..2] == *b"\\\\"
                    && rest.as_bytes()[2..7].eq_ignore_ascii_case(b"users")
                    && rest.as_bytes()[7..9] == *b"\\\\"
                {
                    Some(9)
                } else if rest.len() >= 7
                    && rest.as_bytes()[1..6].eq_ignore_ascii_case(b"users")
                    && ((rest.as_bytes()[0] == b'\\' && rest.as_bytes()[6] == b'\\')
                        || (rest.as_bytes()[0] == b'/' && rest.as_bytes()[6] == b'/'))
                {
                    Some(7)
                } else {
                    None
                };
                if let Some(prefix_len) = matched_sep {
                    let full_prefix = &input[i..i + 2 + prefix_len];
                    let sep = if rest.as_bytes()[0] == b'/' {
                        b'/'
                    } else {
                        b'\\'
                    };
                    let seg_start = i + 2 + prefix_len;
                    let seg_end = scan_user_segment(bytes, seg_start, sep);
                    let seg = &input[seg_start..seg_end];
                    if !seg.is_empty() && !is_builtin_user_dir(seg) {
                        out.push_str(full_prefix);
                        out.push_str("<USER>");
                        i = seg_end;
                        continue;
                    }
                }
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Redacts the machine hostname field on `journalctl -o short-iso-precise` lines:
/// `YYYY-MM-DDTHH:MM:SS... <hostname> <rest>`.
fn redact_journal_hostnames(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for segment in input.split_inclusive('\n') {
        let (line, eol) = match segment.strip_suffix('\n') {
            Some(l) => (l, "\n"),
            None => (segment, ""),
        };
        if is_iso_timestamp_prefix(line) {
            if let Some(sp1) = line.find(' ') {
                let after_ts = &line[sp1 + 1..];
                if let Some(sp2) = after_ts.find(' ') {
                    if sp2 > 0 && !after_ts[sp2 + 1..].is_empty() {
                        out.push_str(&line[..sp1 + 1]);
                        out.push_str("<HOST>");
                        out.push_str(&after_ts[sp2..]);
                        out.push_str(eol);
                        continue;
                    }
                }
            }
        }
        out.push_str(segment);
    }
    out
}

fn is_iso_timestamp_prefix(line: &str) -> bool {
    let b = line.as_bytes();
    b.len() >= 19
        && b[0..4].iter().all(u8::is_ascii_digit)
        && b[4] == b'-'
        && b[5..7].iter().all(u8::is_ascii_digit)
        && b[7] == b'-'
        && b[8..10].iter().all(u8::is_ascii_digit)
        && b[10] == b'T'
        && b[11..13].iter().all(u8::is_ascii_digit)
        && b[13] == b':'
        && b[14..16].iter().all(u8::is_ascii_digit)
        && b[16] == b':'
        && b[17..19].iter().all(u8::is_ascii_digit)
}

fn is_known_fixed_id(token: &str) -> bool {
    let upper = token.to_ascii_uppercase();
    upper.starts_with("CV1T-")
        || upper.starts_with("SENSOR-")
        || upper.starts_with("HMD-")
        || upper.starts_with("DEVICE-")
        || (upper.starts_with("LHB-")
            && upper[4..].bytes().all(|b| b.is_ascii_digit())
            && upper.len() <= 7)
        || (upper.starts_with("LHR-")
            && upper[4..].bytes().all(|b| b.is_ascii_digit())
            && upper.len() <= 7)
}

fn is_oculus_serial(tok: &str) -> bool {
    let b = tok.as_bytes();
    b.len() >= 12
        && b.len() <= 20
        && b[0] == b'W'
        && b[1] == b'M'
        && b[2].is_ascii_uppercase()
        && b[3].is_ascii_uppercase()
        && b[4..]
            .iter()
            .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
        && b[4..].iter().filter(|c| c.is_ascii_digit()).count() >= 2
}

fn is_lighthouse_serial(tok: &str) -> bool {
    let b = tok.as_bytes();
    b.len() >= 10
        && b.len() <= 20
        && (b[..4].eq_ignore_ascii_case(b"LHB-") || b[..4].eq_ignore_ascii_case(b"LHR-"))
        && b[4..].iter().all(u8::is_ascii_hexdigit)
}

fn maybe_record_serial(
    tok: &str,
    require_digit: bool,
    out: &mut std::collections::BTreeSet<String>,
) {
    if tok.len() < 6
        || tok.len() > 64
        || is_known_fixed_id(tok)
        || (require_digit && !tok.bytes().any(|b| b.is_ascii_digit()))
        || !tok
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
    {
        return;
    }
    out.insert(tok.to_ascii_uppercase());
}

fn collect_serials(text: &str, out: &mut std::collections::BTreeSet<String>) {
    // 1. Recognised hardware serial formats anywhere on token boundaries.
    for tok in text.split(|c: char| !(c.is_ascii_alphanumeric() || c == '-' || c == '_')) {
        if is_oculus_serial(tok) || is_lighthouse_serial(tok) {
            maybe_record_serial(tok, false, out);
        }
    }
    // 2. Structured JSON string fields ("serial", "reference", "tracking_base").
    let bytes = text.as_bytes();
    for key in ["\"serial\"", "\"reference\"", "\"tracking_base\""] {
        let mut search = 0;
        while let Some(pos) = text[search..].find(key) {
            let mut j = search + pos + key.len();
            while bytes.get(j).is_some_and(|b| b.is_ascii_whitespace()) {
                j += 1;
            }
            if bytes.get(j) == Some(&b':') {
                j += 1;
                while bytes.get(j).is_some_and(|b| b.is_ascii_whitespace()) {
                    j += 1;
                }
                if bytes.get(j) == Some(&b'"') {
                    let start = j + 1;
                    let mut end = start;
                    while bytes
                        .get(end)
                        .is_some_and(|&b| b != b'"' && b != b'\\' && b != b'\n')
                    {
                        end += 1;
                    }
                    if bytes.get(end) == Some(&b'"') {
                        maybe_record_serial(
                            &text[start..end],
                            !is_lighthouse_serial(&text[start..end]),
                            out,
                        );
                    }
                }
            }
            search = search + pos + key.len();
        }
    }
    // 3. Log phrases like "serial number '80CF...'" or "SerialNumber: ...".
    let lower = text.to_ascii_lowercase();
    let lbytes = lower.as_bytes();
    for marker in [
        "serial number ",
        "serial_number=",
        "serialnumber:",
        "serialnumber=",
        "serial=",
    ] {
        let mut search = 0;
        while let Some(pos) = lower[search..].find(marker) {
            let mut j = search + pos + marker.len();
            while lbytes
                .get(j)
                .is_some_and(|&b| b == b' ' || b == b'\t' || b == b':' || b == b'=')
            {
                j += 1;
            }
            if lbytes.get(j).is_some_and(|&b| b == b'\'' || b == b'"') {
                j += 1;
            }
            let start = j;
            while bytes
                .get(j)
                .is_some_and(|b| b.is_ascii_alphanumeric() || *b == b'-' || *b == b'_')
            {
                j += 1;
            }
            if j > start {
                maybe_record_serial(&text[start..j], !is_lighthouse_serial(&text[start..j]), out);
            }
            search = search + pos + marker.len();
        }
    }
    // 4. SteamVR Lighthouse bare-hex base station IDs (e.g. "BOOTSTRAPPED base 2B1973A2",
    //    "preferred base 2B1973A2").
    let mut search = 0;
    while let Some(pos) = lower[search..].find("base ") {
        let abs = search + pos;
        let prev_ok = abs == 0 || !lbytes[abs - 1].is_ascii_alphanumeric();
        let hex_start = abs + "base ".len();
        let hex_end = hex_start + 8;
        if prev_ok
            && hex_end <= bytes.len()
            && bytes[hex_start..hex_end].iter().all(u8::is_ascii_hexdigit)
            && bytes
                .get(hex_end)
                .is_none_or(|b| !b.is_ascii_alphanumeric() && *b != b'-' && *b != b'_')
        {
            let full = format!("LHB-{}", text[hex_start..hex_end].to_ascii_uppercase());
            maybe_record_serial(&full, false, out);
        }
        search = hex_start;
    }
}

fn replace_serial(input: &str, serial_upper: &str, alias: &str) -> String {
    let n = serial_upper.len();
    if n == 0 || input.len() < n {
        return input.to_string();
    }
    let bytes = input.as_bytes();
    let needle = serial_upper.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        if i + n <= bytes.len() && bytes[i..i + n].eq_ignore_ascii_case(needle) {
            let prev_ok = i == 0 || !bytes[i - 1].is_ascii_alphanumeric();
            let next_ok = bytes.get(i + n).is_none_or(|b| !b.is_ascii_alphanumeric());
            if prev_ok && next_ok {
                out.push_str(alias);
                i += n;
                continue;
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn preceded_by_version_word(text: &str, pos: usize) -> bool {
    let bytes = text.as_bytes();
    let mut end = pos;
    while end > 0 && matches!(bytes[end - 1], b' ' | b'\t' | b'=' | b':') {
        end -= 1;
    }
    let mut start = end;
    while start > 0 && bytes[start - 1].is_ascii_alphanumeric() {
        start -= 1;
    }
    let word = &bytes[start..end];
    [
        b"version".as_slice(),
        b"ver",
        b"build",
        b"driver",
        b"openvr",
        b"steamvr",
        b"sdk",
    ]
    .iter()
    .any(|w| word.eq_ignore_ascii_case(w))
}

fn parse_ipv4_at(bytes: &[u8], start: usize) -> Option<(usize, [u8; 4])> {
    if start > 0
        && (bytes[start - 1].is_ascii_alphanumeric()
            || matches!(bytes[start - 1], b'.' | b'_' | b'-'))
    {
        return None;
    }
    let mut octets = [0u8; 4];
    let mut i = start;
    for (idx, octet) in octets.iter_mut().enumerate() {
        let dstart = i;
        while i < bytes.len() && bytes[i].is_ascii_digit() && i - dstart < 4 {
            i += 1;
        }
        let len = i - dstart;
        if len == 0 || len > 3 || (len > 1 && bytes[dstart] == b'0') {
            return None;
        }
        let val: u16 = std::str::from_utf8(&bytes[dstart..i]).ok()?.parse().ok()?;
        if val > 255 {
            return None;
        }
        *octet = val as u8;
        if idx < 3 {
            if bytes.get(i) != Some(&b'.') {
                return None;
            }
            i += 1;
        }
    }
    if bytes.get(i).is_some_and(|b| {
        b.is_ascii_alphanumeric()
            || *b == b'_'
            || (*b == b'.' && bytes.get(i + 1).is_some_and(u8::is_ascii_digit))
    }) {
        return None;
    }
    Some((i, octets))
}

fn parse_mac_at(bytes: &[u8], start: usize) -> Option<usize> {
    if start + 17 > bytes.len() {
        return None;
    }
    if start > 0 && (bytes[start - 1].is_ascii_hexdigit() || bytes[start - 1] == b':') {
        return None;
    }
    for g in 0..6 {
        let off = start + g * 3;
        if !bytes[off].is_ascii_hexdigit() || !bytes[off + 1].is_ascii_hexdigit() {
            return None;
        }
        if g < 5 && bytes[off + 2] != b':' {
            return None;
        }
    }
    let end = start + 17;
    if bytes
        .get(end)
        .is_some_and(|b| b.is_ascii_hexdigit() || *b == b':')
    {
        return None;
    }
    let span = &bytes[start..end];
    if span.eq_ignore_ascii_case(b"00:00:00:00:00:00")
        || span.eq_ignore_ascii_case(b"ff:ff:ff:ff:ff:ff")
    {
        return None;
    }
    Some(end)
}

fn parse_ipv6_at(bytes: &[u8], start: usize) -> Option<usize> {
    if start > 0 && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_') {
        return None;
    }
    let mut end = start;
    let mut colons = 0usize;
    while end < bytes.len() && (bytes[end].is_ascii_hexdigit() || matches!(bytes[end], b':' | b'.'))
    {
        if bytes[end] == b':' {
            colons += 1;
        }
        end += 1;
    }
    if colons < 2 {
        return None;
    }
    // Trim trailing sentence punctuation ('.') and a trailing single colon (e.g. "fe80::1: ok").
    while end > start {
        if bytes[end - 1] == b'.' {
            end -= 1;
        } else if end > start + 1 && bytes[end - 1] == b':' && bytes[end - 2] != b':' {
            end -= 1;
            colons -= 1;
        } else {
            break;
        }
    }
    if colons < 2 {
        return None;
    }
    let addr_end = end;
    let mut total_end = addr_end;
    if bytes.get(total_end) == Some(&b'%') {
        let mut z = total_end + 1;
        while bytes
            .get(z)
            .is_some_and(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'-' | b'.'))
        {
            z += 1;
        }
        while z > total_end + 1 && bytes[z - 1] == b'.' {
            z -= 1;
        }
        if z > total_end + 1 {
            total_end = z;
        }
    }
    if bytes
        .get(total_end)
        .is_some_and(|b| b.is_ascii_alphanumeric() || *b == b'_')
    {
        return None;
    }
    let addr_str = std::str::from_utf8(&bytes[start..addr_end]).ok()?;
    let addr: std::net::Ipv6Addr = addr_str.parse().ok()?;
    if addr.is_loopback() || addr.is_unspecified() {
        return None;
    }
    let in_brackets = start > 0 && bytes[start - 1] == b'[' && bytes.get(total_end) == Some(&b']');
    // Guard against two-colon hex-only C++ scopes like `dead::beef`.
    if colons < 3 && !in_brackets && !addr_str.bytes().any(|b| b.is_ascii_digit()) {
        return None;
    }
    Some(total_end)
}

/// Redacts headset radio addresses logged as `Radio address 0x<hex>` (case-insensitive).
fn redact_radio_addresses(input: &str) -> String {
    const PREFIX: &[u8] = b"radio address ";
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        if i + PREFIX.len() + 10 <= bytes.len()
            && bytes[i..i + PREFIX.len()].eq_ignore_ascii_case(PREFIX)
            && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric())
        {
            let hex_prefix = i + PREFIX.len();
            if bytes[hex_prefix] == b'0' && matches!(bytes[hex_prefix + 1], b'x' | b'X') {
                let start = hex_prefix + 2;
                let mut end = start;
                while end < bytes.len() && bytes[end].is_ascii_hexdigit() {
                    end += 1;
                }
                let digits = end - start;
                if (8..=16).contains(&digits)
                    && (end == bytes.len() || !bytes[end].is_ascii_alphanumeric())
                {
                    out.push_str(&input[i..hex_prefix]);
                    out.push_str("<RADIO-ADDRESS>");
                    i = end;
                    continue;
                }
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_network_addresses(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0;
    while i < bytes.len() {
        if let Some(end) = parse_mac_at(bytes, i) {
            out.push_str("<MAC>");
            i = end;
            continue;
        }
        if let Some(end) = parse_ipv6_at(bytes, i) {
            out.push_str("<IP>");
            i = end;
            continue;
        }
        if bytes[i].is_ascii_digit() {
            if let Some((end, octets)) = parse_ipv4_at(bytes, i) {
                if octets[0] != 0 && octets[0] != 127 && !preceded_by_version_word(input, i) {
                    out.push_str("<IP>");
                    i = end;
                    continue;
                }
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// The report as a zip file at `path`, which must not exist yet: created readable by this user
/// only (on Windows, as the folder's files are), as the files it copies are.
fn write(path: &Path, created: SystemTime, report: &mut Report) -> io::Result<()> {
    // one file under a name the archive cannot hold must not lose the whole report
    let (files, bad): (Vec<_>, Vec<_>) = std::mem::take(&mut report.files)
        .into_iter()
        .partition(|(name, ..)| cv1touch::zip::plain_name(name));
    report.files = files;
    for (name, ..) in bad {
        report
            .missing
            .push(format!("{name:?}: not a name a zip can hold"));
    }
    let mut summary = summary(created, report);
    let homes = local_home_dirs();
    let users = local_user_names(&homes);
    redact_report(&mut summary, &mut report.files, &homes, &users);
    save(path, platform::fs::create_private, |file| {
        let mut zip = ZipWriter::new(io::BufWriter::new(file));
        zip.add("report.txt", summary.as_bytes(), created)?;
        for (name, data, at) in &report.files {
            zip.add(name, data, *at)?;
        }
        zip.finish()?.into_inner()?.sync_all()
    })
}

/// Meta's PC software for Oculus headsets: its service and the runtime it starts. Someone with
/// another headset may run it next to cv1touch, so a report says whether they run (Windows only).
#[cfg(any(windows, test))]
const META_PROGRAMS: [&str; 2] = ["OVRServiceLauncher", "OVRServer_x64"];

/// Where a report goes unless asked: where people look for a file they were asked to send (the
/// desktop, or on Linux the home directory when there is none). Named for when it was made, in
/// UTC.
fn default_path(created: SystemTime) -> PathBuf {
    platform::dirs::desktop()
        .filter(|d| d.is_dir())
        .unwrap_or_default()
        .join(default_name(created))
}

fn default_name(created: SystemTime) -> String {
    let t = Utc::of(created);
    format!(
        "cv1touch-report-{:04}-{:02}-{:02}-{:02}{:02}{:02}-UTC.zip",
        t.year, t.month, t.day, t.hour, t.minute, t.second
    )
}

/// What the report holds, for the person sending it.
const CONTENTS: &str = concat!(
    "It holds:\n",
    "- cv1touch's logs (including the last 7 days of the daemon's journal and the newest setup ",
    "and pairing logs), settings and calibration, and its saved headset alignments and station ",
    "layouts (the calibration says where your sensors stand in your room);\n",
    "- SteamVR's log (which also names your other VR devices and the VR applications that ran);\n",
    "- the Oculus devices plugged in, the installed cv1touch versions, and your system's version;\n",
    "- what the controllers' radio sent around their last dropouts (no sensor images).\n",
    "Home paths, your login name, device serial numbers, network addresses, and the hostname on ",
    "journal lines are redacted automatically. Other text, such as names you gave your devices or ",
    "computer elsewhere, is not.\n",
    "Nothing else: no other tracking logs, and no other files."
);

/// `report`'s flags, in any order: `--out PATH`, `--json`, `--no-open`; None for anything else.
pub(super) fn flags(args: &[&str]) -> Option<(Option<PathBuf>, bool, bool)> {
    let (mut out, mut json, mut open) = (None, false, true);
    let mut args = args.iter();
    while let Some(&arg) = args.next() {
        match arg {
            "--out" if out.is_none() => out = Some(PathBuf::from(args.next()?)),
            "--json" if !json => json = true,
            "--no-open" if open => open = false,
            _ => return None,
        }
    }
    Some((out, json, open))
}

/// `json`: one JSON object on stdout instead of the prose (`report --json`); `open`: show the
/// saved file (not with `--no-open`).
pub(super) fn run(out: Option<PathBuf>, json: bool, open: bool) -> i32 {
    let created = SystemTime::now();
    let named = out.is_some();
    let path = out.unwrap_or_else(|| default_path(created));
    if !json {
        println!("Collecting cv1touch's logs and settings into one file...");
    }
    finish(
        &path,
        named,
        json,
        |path| write(path, created, &mut collect()),
        |shown| open && platform::process::show_file(shown),
        &mut io::stdout(),
        &mut io::stderr(),
    )
}

/// Saves the report at `path` with `save` and says how that went, on `out` and `err` or, with
/// `json`, as one object on `out`; `show` shows the saved file. The exit code.
fn finish(
    path: &Path,
    named: bool,
    json: bool,
    save: impl FnOnce(&Path) -> io::Result<()>,
    show: impl FnOnce(&Path) -> bool,
    out: &mut impl Write,
    err: &mut impl Write,
) -> i32 {
    let shown = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    if let Err(e) = save(path) {
        let error = if e.kind() == io::ErrorKind::AlreadyExists {
            if json && !named {
                format!(
                    "There is already a file at {}, so the report was not saved. Try Save report \
                     again in a second.",
                    shown.display()
                )
            } else {
                let instead = if named {
                    "Name another file"
                } else {
                    "Run it again in a second, or name another file"
                };
                format!(
                    "There is already a file at {}, so the report was not saved. {instead}: \
                     cv1touch report --out PATH",
                    shown.display()
                )
            }
        } else if json && !named {
            format!(
                "The report could not be saved at {} ({e}). Check folder permissions and free \
                 disk space, then try again.",
                shown.display()
            )
        } else {
            format!(
                "The report could not be saved at {} ({e}). Name another place: cv1touch \
                 report --out PATH",
                shown.display()
            )
        };
        if json {
            let _ = writeln!(
                out,
                "{}",
                serde_json::json!({"ok": false, "path": shown.display().to_string(), "error": error})
            );
        } else {
            let _ = writeln!(err, "{error}");
        }
        return 1;
    }
    if json {
        let bytes = std::fs::metadata(&shown).map_or(0, |m| m.len());
        let opened = show(&shown);
        let _ = writeln!(
            out,
            "{}",
            serde_json::json!({"ok": true, "path": shown.display().to_string(), "bytes": bytes, "opened": opened, "notice": CONTENTS})
        );
        return 0;
    }
    let _ = writeln!(out, "Saved the report: {}", shown.display());
    if show(&shown) {
        let _ = writeln!(out, "A window shows it now.");
    }
    let _ = writeln!(out, "Send that file to whoever is helping you. {CONTENTS}");
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `report --json` prints one JSON object and nothing else, saying where the report is, how
    /// big, and whether it was shown; `--no-open` shows nothing. A failed save is an object too.
    #[test]
    fn json_output_is_one_object_and_no_open_shows_nothing() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("report.zip");
        let save = |p: &Path| {
            let mut file = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(p)?;
            file.write_all(b"PK fake zip")
        };
        let (mut out, mut err) = (Vec::new(), Vec::new());
        let code = finish(&path, true, true, save, |_| false, &mut out, &mut err);
        assert_eq!(code, 0);
        assert!(err.is_empty());
        let text = String::from_utf8(out).unwrap();
        assert_eq!(text.lines().count(), 1, "{text}");
        let value: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(value["ok"], true);
        assert_eq!(value["path"], path.to_str().unwrap());
        assert_eq!(value["bytes"], 11);
        assert_eq!(value["opened"], false);
        assert_eq!(value["notice"], CONTENTS);
        assert_eq!(std::fs::read(&path).unwrap(), b"PK fake zip");
        // a file already there is left alone, and the error is an object on stdout
        let (mut out, mut err) = (Vec::new(), Vec::new());
        let shown = |_: &Path| -> bool { panic!("nothing saved, nothing shown") };
        let code = finish(&path, true, true, save, shown, &mut out, &mut err);
        assert_eq!(code, 1);
        assert!(err.is_empty());
        let value: serde_json::Value = serde_json::from_slice(&out).unwrap();
        assert_eq!(value["ok"], false);
        assert_eq!(value["path"], path.to_str().unwrap());
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .starts_with("There is already a file at "),
            "{value}"
        );
        assert_eq!(std::fs::read(&path).unwrap(), b"PK fake zip");
        // unnamed JSON mode (GUI Save report) gives GUI-friendly advice without CLI --out
        let (mut out, mut err) = (Vec::new(), Vec::new());
        let code = finish(&path, false, true, save, shown, &mut out, &mut err);
        assert_eq!(code, 1);
        assert!(err.is_empty());
        let value: serde_json::Value = serde_json::from_slice(&out).unwrap();
        let msg = value["error"].as_str().unwrap();
        assert!(msg.starts_with("There is already a file at "), "{msg}");
        assert!(!msg.contains("--out"), "{msg}");
        assert!(msg.contains("Save report"), "{msg}");
    }

    #[test]
    fn flags_come_in_any_order_once_each() {
        assert_eq!(flags(&[]), Some((None, false, true)));
        assert_eq!(
            flags(&["--no-open", "--out", "r.zip", "--json"]),
            Some((Some(PathBuf::from("r.zip")), true, false))
        );
        for bad in [&["--out"][..], &["--json", "--json"], &["--open"], &["x"]] {
            assert_eq!(flags(bad), None, "{bad:?}");
        }
    }

    /// Without `--json` the words are as they were, and the file is shown.
    #[test]
    fn prose_output_is_unchanged() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("report.zip");
        let (mut out, mut err) = (Vec::new(), Vec::new());
        let code = finish(
            &path,
            true,
            false,
            |p| std::fs::write(p, b"x"),
            |_| true,
            &mut out,
            &mut err,
        );
        assert_eq!(code, 0);
        assert_eq!(
            String::from_utf8(out).unwrap(),
            format!(
                "Saved the report: {}\nA window shows it now.\nSend that file to whoever is \
                 helping you. {CONTENTS}\n",
                path.display()
            )
        );
        assert!(err.is_empty());
    }

    #[test]
    fn a_long_log_keeps_its_end_from_a_line_start() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("log");
        std::fs::write(&path, "first line\nsecond line\nthird line\n").unwrap();
        assert_eq!(
            tail(&path, 1000).unwrap(),
            b"first line\nsecond line\nthird line\n"
        );
        // 15 bytes from the end fall inside "second line"
        assert_eq!(
            String::from_utf8(tail(&path, 15).unwrap()).unwrap(),
            "[the first 23 bytes are left out]\nthird line\n"
        );
        // 11 bytes from the end are exactly the last line
        assert_eq!(
            String::from_utf8(tail(&path, 11).unwrap()).unwrap(),
            "[the first 23 bytes are left out]\nthird line\n"
        );
    }

    /// A FIFO (or a link to a device) would never end: it is refused, not read.
    #[cfg(unix)]
    #[test]
    fn only_regular_files_are_read() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let fifo = dir.join("settings.json");
        let name = std::ffi::CString::new(fifo.to_str().unwrap()).unwrap();
        // SAFETY: a NUL-terminated path.
        assert_eq!(unsafe { libc::mkfifo(name.as_ptr(), 0o600) }, 0);
        assert!(tail(&fifo, 1000).is_err());
        std::os::unix::fs::symlink("/dev/zero", dir.join("zero")).unwrap();
        assert!(tail(&dir.join("zero"), 1000).is_err());
    }

    /// Meta's program names pass the process check's name rule, or a Windows report would say
    /// "cannot tell" about them.
    #[test]
    fn meta_program_names_can_be_looked_up() {
        for name in META_PROGRAMS {
            assert!(platform::process::running(name).is_ok(), "{name}");
        }
    }

    /// A line longer than what is kept keeps its end, not nothing.
    #[test]
    fn a_long_line_keeps_its_end() {
        let data = b"short\na very long line without an end";
        assert_eq!(
            line_tail(data, 10, 0),
            b"[the first 27 bytes are left out]\nout an end"
        );
    }

    /// Writing that fails partway removes the file it was writing; a file already there stays.
    #[test]
    fn a_failed_save_leaves_no_half_file_and_never_touches_another() {
        struct Failing;
        impl Write for Failing {
            fn write(&mut self, _: &[u8]) -> io::Result<usize> {
                Err(io::Error::other("disk full"))
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("report.zip");
        // left by an earlier run that stopped half-way
        let _ = std::fs::remove_file(&path);
        let created = |p: &Path| platform::fs::create_private(p).map(|_| Failing);
        let failed = save(&path, created, |mut out| out.write_all(b"zip"));
        assert!(failed.is_err() && !path.exists());
        std::fs::write(&path, b"someone else's").unwrap();
        assert!(save(&path, created, |mut out| out.write_all(b"zip")).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"someone else's");
    }

    #[test]
    fn a_journal_is_cut_at_a_line_start() {
        let journal = b"one\ntwo\nthree\n";
        assert_eq!(line_tail(journal, 100, 0), journal);
        assert_eq!(
            line_tail(journal, 8, 0),
            b"[the first 8 bytes are left out]\nthree\n"
        );
    }

    #[cfg(unix)]
    #[test]
    fn streamed_tails_match_full_buffer_tails() {
        struct Chunks<'a>(&'a [u8]);
        impl Read for Chunks<'_> {
            fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
                let n = out.len().min(7);
                self.0.read(&mut out[..n])
            }
        }
        for max in 0..64 {
            for len in 0..256 {
                for period in [0, 1, 7, 29, 100] {
                    let data: Vec<u8> = (0..len)
                        .map(|i| {
                            if period != 0 && i % period == 0 {
                                b'\n'
                            } else {
                                b'x'
                            }
                        })
                        .collect();
                    assert_eq!(
                        stream_tail(Chunks(&data), max).unwrap(),
                        line_tail(&data, max, 0)
                    );
                }
            }
        }
        for data in [
            b"abcd\nefgh\n".as_slice(),
            b"abcdefghijkl",
            b"abcdefghijkl\n",
        ] {
            assert_eq!(stream_tail(data, 5).unwrap(), line_tail(data, 5, 0));
        }
    }

    #[cfg(unix)]
    #[test]
    fn streaming_work_and_read_storage_are_bounded() {
        struct Generated {
            left: usize,
            calls: usize,
        }
        impl Read for Generated {
            fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
                assert!(out.len() <= LOG_TAIL as usize + 1);
                self.calls += 1;
                if self.calls == 1 {
                    return Err(io::ErrorKind::Interrupted.into());
                }
                let n = out.len().min(self.left);
                out[..n].fill(b'x');
                self.left -= n;
                Ok(n)
            }
        }
        let size = 256 << 20;
        let mut reader = Generated {
            left: size,
            calls: 0,
        };
        let kept = stream_tail(&mut reader, LOG_TAIL as usize).unwrap();
        let prefix = format!(
            "[the first {} bytes are left out]\n",
            size - LOG_TAIL as usize
        );
        assert!(kept.starts_with(prefix.as_bytes()));
        assert_eq!(kept.len(), prefix.len() + LOG_TAIL as usize);
        assert!(kept[prefix.len()..].iter().all(|&b| b == b'x'));
        assert_eq!(reader.left, 0);
        assert!(reader.calls <= size / LOG_TAIL as usize + 4);

        struct Broken;
        impl Read for Broken {
            fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
                Err(io::Error::other("fixture read failure"))
            }
        }
        assert_eq!(
            stream_tail(Broken, 8).unwrap_err().to_string(),
            "fixture read failure"
        );
    }

    #[cfg(unix)]
    #[test]
    fn journal_children_are_drained_and_waited_for_even_on_failure() {
        for code in [0, 7] {
            let mut command = Command::new("/bin/sh");
            // More than pipe capacity on both streams; stderr must remain discarded.
            command.args([
                "-c",
                &format!(
                    "i=0; while [ \"$i\" -lt 4096 ]; do printf 'journal line\\n'; \
                 printf 'discarded error\\n' >&2; i=$((i+1)); done; exit {code}"
                ),
            ]);
            let (status, data) = journal_output(&mut command).unwrap();
            assert_eq!(status.code(), Some(code));
            assert_eq!(data, b"journal line\n".repeat(4096));
        }
        assert!(journal_output(&mut Command::new("/no/such/journalctl")).is_err());
    }

    #[test]
    fn devices_are_listed_one_per_line() {
        let node = cv1touch::platform::usb::Node {
            id: "1-2:1.0".into(),
            product: 0x0211,
            name: "interface 00 (video)".into(),
            driver: None,
            problem: Some(28),
            parent: Some("1-2".into()),
        };
        assert_eq!(
            usb_lines(&[node]),
            ["  2833:0211  interface 00 (video)  (driver: none, Windows problem code 28)  1-2:1.0"]
        );
    }

    #[test]
    fn the_alignment_history_is_in_the_report() {
        assert!(kept()
            .iter()
            .any(|(prefix, p)| *prefix == "state" && p.ends_with("alignment-history.jsonl")));
    }

    #[test]
    fn the_default_name_says_when() {
        let at = std::time::UNIX_EPOCH + Duration::from_secs(1_791_997_503);
        let name = default_name(at);
        assert_eq!(name, "cv1touch-report-2026-10-14-170503-UTC.zip");
    }

    #[test]
    fn redact_report_scrubs_paths_serials_hostnames_and_network_addresses() {
        let homes = vec!["/home/alice".to_string(), r"C:\Users\Alice".to_string()];
        let mut summary = concat!(
            "cv1touch 0.8.1 (shm ABI 3)\n",
            "System: Windows 10.0.22631.4317\n",
            "  ok calibration: /home/alice/.config/cv1touch/calibration.json\n",
            "  ok sensor_streams: WMTD000A000002 is active; WMTD000A000001 is active\n",
            "  2833:0211  Rift Sensor  (driver: WINUSB)  USB\\VID_2833&PID_0211\\WMTD000A000002\n",
            "  2833:0211  interface 00  (driver: usbfs)  1-5.2.3.1:1.0\n",
            "  other path: /home/alice_other/keep and /home/bob/data and C:\\Users\\Public\\docs\n",
            "  win path: C:\\Users\\Alice\\AppData\\Local\\cv1touch and C:\\\\Users\\\\Bob\\\\file\n",
            "  mac path: /Users/carol/Library\n",
        )
        .to_string();
        let now = SystemTime::UNIX_EPOCH;
        let mut files = vec![
            (
                "config/calibration.json".to_string(),
                br#"{"sensors":[{"serial":"WMTD000A000001"},{"serial":"WMTD000A000002"}]}"#
                    .to_vec(),
                now,
            ),
            (
                "config/registration.json".to_string(),
                br#"{"reference":"LHR-A1B2C3D4","tracking_base":"LHB-11223344","stations":[{"serial":"LHB-11223344"}]}"#
                    .to_vec(),
                now,
            ),
            (
                "logs/journal.txt".to_string(),
                b"2026-12-04T16:00:00.123456-0700 workbox cv1touchd[42]: sensor WMTD000A000002 ready\nfixture: untouched line\n"
                    .to_vec(),
                now,
            ),
            (
                "steamvr/vrserver.txt".to_string(),
                concat!(
                    "Fri Dec 04 2026 15:45:08.379695 [Info] - SVLDataLinkTransferUDP::Init 192.168.1.42 dev eno1\n",
                    "local 127.0.0.1 and 0.0.0.0 and ::1 and version 2.8.1.0 and dead::beef\n",
                    "ipv6 fe80::1a2b:3c4d%eno1 and [2001:db8::5] and mac aa:bb:cc:dd:ee:ff\n",
                    "serial number 'CV1T-LEFT' and serial number 'CV1T-RIGHT' and serial number '80CF1234ABCD99'\n",
                    "base 'LHB-11223344' hmd 'LHR-a1b2c3d4' oculus WMHD9988776655\n",
                )
                .as_bytes()
                .to_vec(),
                now,
            ),
            (
                "state/dropout-1003-right.rec".to_string(),
                b"CV1TREC\0/home/alice WMTD000A000002 192.168.1.42".to_vec(),
                now,
            ),
        ];

        redact_report(&mut summary, &mut files, &homes, &[]);

        assert!(
            summary.contains("<HOME>/.config/cv1touch/calibration.json"),
            "{summary}"
        );
        assert!(summary.contains("/home/<USER>/keep"), "{summary}");
        assert!(summary.contains("/home/<USER>/data"), "{summary}");
        assert!(summary.contains(r"C:\Users\Public\docs"), "{summary}");
        assert!(
            summary.contains(r"<HOME>\AppData\Local\cv1touch"),
            "{summary}"
        );
        assert!(summary.contains(r"C:\\Users\\<USER>\\file"), "{summary}");
        assert!(summary.contains("/Users/<USER>/Library"), "{summary}");
        assert!(
            !summary.contains("alice") && !summary.contains("Alice") && !summary.contains("bob")
        );
        assert!(summary.contains("cv1touch 0.8.1"), "{summary}");
        assert!(summary.contains("Windows 10.0.22631.4317"), "{summary}");
        assert!(summary.contains("1-5.2.3.1:1.0"), "{summary}");
        assert!(
            summary.contains("SENSOR-2 is active; SENSOR-1 is active"),
            "{summary}"
        );
        assert!(
            summary.contains(r"USB\VID_2833&PID_0211\SENSOR-2"),
            "{summary}"
        );
        let cal = std::str::from_utf8(&files[0].1).unwrap();
        assert_eq!(
            cal,
            r#"{"sensors":[{"serial":"SENSOR-1"},{"serial":"SENSOR-2"}]}"#
        );
        let reg = std::str::from_utf8(&files[1].1).unwrap();
        assert_eq!(
            reg,
            r#"{"reference":"LHR-1","tracking_base":"LHB-1","stations":[{"serial":"LHB-1"}]}"#
        );
        let journal = std::str::from_utf8(&files[2].1).unwrap();
        assert_eq!(
            journal,
            "2026-12-04T16:00:00.123456-0700 <HOST> cv1touchd[42]: sensor SENSOR-2 ready\nfixture: untouched line\n"
        );
        let vr = std::str::from_utf8(&files[3].1).unwrap();
        assert!(
            vr.contains("SVLDataLinkTransferUDP::Init <IP> dev eno1"),
            "{vr}"
        );
        assert!(
            vr.contains("local 127.0.0.1 and 0.0.0.0 and ::1 and version 2.8.1.0 and dead::beef"),
            "{vr}"
        );
        assert!(vr.contains("ipv6 <IP> and [<IP>] and mac <MAC>"), "{vr}");
        assert!(vr.contains("serial number 'CV1T-LEFT' and serial number 'CV1T-RIGHT' and serial number 'DEVICE-1'"), "{vr}");
        assert!(vr.contains("base 'LHB-1' hmd 'LHR-1' oculus HMD-1"), "{vr}");
        for secret in [
            "WMTD000A000002",
            "WMTD000A000001",
            "WMHD9988776655",
            "LHB-11223344",
            "LHR-A1B2C3D4",
            "80CF1234ABCD99",
            "192.168.1.42",
            "fe80::1a2b:3c4d",
            "2001:db8::5",
            "aa:bb:cc:dd:ee:ff",
            "workbox",
        ] {
            assert!(
                !summary.contains(secret)
                    && !cal.contains(secret)
                    && !reg.contains(secret)
                    && !journal.contains(secret)
                    && !vr.contains(secret),
                "leaked {secret}"
            );
        }
        assert_eq!(
            files[4].1,
            b"CV1TREC\0/home/alice WMTD000A000002 192.168.1.42"
        );
    }

    #[test]
    fn push_home_dir_ignores_roots_and_user_containers() {
        let mut homes = Vec::new();
        for ignored in [
            "/",
            "C:\\",
            "/home",
            "/home/",
            "/Users",
            r"C:\Users",
            "C:/Users",
        ] {
            push_home_dir(&mut homes, ignored);
        }
        assert!(homes.is_empty(), "{homes:?}");
        push_home_dir(&mut homes, "/home/alice/");
        assert_eq!(homes, ["/home/alice"]);
    }

    #[test]
    fn network_redaction_scales_linearly_with_many_addresses() {
        // 5000 IP-bearing lines should complete in a tiny fraction of a second without quadratic scans.
        let line = "SVLDataLinkTransferUDP::Init 192.168.1.42 dev eno1 version 2.8.1.0\n";
        let big = line.repeat(5000);
        let start = std::time::Instant::now();
        let redacted = redact_network_addresses(&big);
        assert!(
            start.elapsed() < Duration::from_secs(2),
            "took {:?}",
            start.elapsed()
        );
        assert!(!redacted.contains("192.168.1.42"));
        assert!(redacted.contains("version 2.8.1.0"));
    }

    #[test]
    fn redacts_usernames_with_spaces_and_sentence_ending_ipv4() {
        let input = concat!(
            r"C:\Users\Alice Smith\AppData\Local\Steam and ",
            r"C:\\Users\\Bob Jones\\file and ",
            "/Users/Carol Lee/Library and ",
            r"C:\Users\Default User\AppData and ",
            "path /home/dan and /home/eve/cfg\n",
            "Connected to 192.168.1.42. Not 1.2.3.4.5.\n",
        );
        let homes: Vec<String> = Vec::new();
        let redactor = Redactor::discover(&homes, &[input]);
        let out = redactor.redact_str(input, false);
        assert!(
            out.contains(r"C:\Users\<USER>\AppData\Local\Steam"),
            "{out}"
        );
        assert!(out.contains(r"C:\\Users\\<USER>\\file"), "{out}");
        assert!(out.contains("/Users/<USER>/Library"), "{out}");
        assert!(out.contains(r"C:\Users\Default User\AppData"), "{out}");
        assert!(
            out.contains("path /home/<USER> and /home/<USER>/cfg"),
            "{out}"
        );
        assert!(out.contains("Connected to <IP>. Not 1.2.3.4.5."), "{out}");
        for leaked in [
            "Alice",
            "Smith",
            "Bob",
            "Jones",
            "Carol",
            "Lee",
            "dan",
            "eve",
            "192.168.1.42",
        ] {
            assert!(!out.contains(leaked), "leaked {leaked} in {out}");
        }
    }

    #[test]
    fn handles_home_prefix_with_spaced_sibling_ipv6_periods_and_bare_lighthouse_bases() {
        let homes = vec![r"C:\Users\Alice".to_string()];
        let input = concat!(
            r"own C:\Users\Alice\AppData and other C:\Users\Alice Smith\AppData and prose C:\Users\Alice ok",
            "\n",
            "Connected to 2001:db8::5. Mapped ::ffff:192.168.1.42. Link fe80::1a2b:3c4d%eno1.\n",
            "lighthouse: LHR-D6E2112A H: ----- BOOTSTRAPPED base 2B1973A2 (best)\n",
            "lighthouse: LHR-D6E2112A H: Saw 4 bases and none are the preferred base 2B1973A2\n",
            "station LHB-2B1973A2 and other base FB22E36C\n",
        );
        let redactor = Redactor::discover(&homes, &[input]);
        let out = redactor.redact_str(input, false);
        assert!(out.contains(r"own <HOME>\AppData"), "{out}");
        assert!(out.contains(r"other C:\Users\<USER>\AppData"), "{out}");
        assert!(out.contains("prose <HOME> ok"), "{out}");
        assert!(
            out.contains("Connected to <IP>. Mapped <IP>. Link <IP>."),
            "{out}"
        );
        assert!(out.contains("BOOTSTRAPPED base LHB-1 (best)"), "{out}");
        assert!(out.contains("preferred base LHB-1"), "{out}");
        assert!(out.contains("station LHB-1 and other base LHB-2"), "{out}");
        let apos = concat!(
            r"a C:\Users\O'Brien\AppData\Local and b C:\Users\Pat O'Brien\AppData\Local and ",
            r"'C:\Users\bob' and 'C:\Users\O'Brien\AppData'"
        );
        let apos_out = redactor.redact_str(apos, false);
        assert!(
            apos_out
                == r"a C:\Users\<USER>\AppData\Local and b C:\Users\<USER>\AppData\Local and 'C:\Users\<USER>' and 'C:\Users\<USER>\AppData'",
            "{apos_out}"
        );
        for leaked in [
            "Alice",
            "Smith",
            "2001:db8::5",
            "192.168.1.42",
            "fe80::1a2b:3c4d",
            "2B1973A2",
            "FB22E36C",
            "D6E2112A",
        ] {
            assert!(!out.contains(leaked), "leaked {leaked} in {out}");
        }
    }

    #[test]
    fn the_login_name_is_redacted_as_a_whole_word_everywhere() {
        let input = "/run/media/Alice/usb app key system.generated.alice.exe alicex malice alice_1";
        assert_eq!(
            replace_user(input, "alice"),
            "/run/media/<USER>/usb app key system.generated.<USER>.exe alicex malice <USER>_1"
        );
    }

    #[test]
    fn a_short_or_common_login_name_is_redacted_only_as_a_path_segment() {
        assert!(
            is_ambiguous_user("vr") && is_ambiguous_user("Steam") && !is_ambiguous_user("alice")
        );
        assert_eq!(
            replace_user("steam started SteamVR from /run/media/steam/games", "steam"),
            "steam started SteamVR from /run/media/<USER>/games"
        );
        assert_eq!(
            replace_user("vr is up at /home/vr", "vr"),
            "vr is up at /home/<USER>"
        );
    }

    #[test]
    fn login_names_come_from_home_directories_too() {
        let users = local_user_names(&[
            "/home/somebody".into(),
            r"C:\Users\Other".into(),
            "/tmp/sandbox/home".into(),
        ]);
        assert!(users.iter().any(|u| u == "somebody"));
        assert!(users.iter().any(|u| u == "Other"));
        assert!(!users.iter().any(|u| u.eq_ignore_ascii_case("home")));
        assert_eq!(
            replace_user("at /home/<USER>/work and /run/media/home/usb", "home"),
            "at /home/<USER>/work and /run/media/<USER>/usb"
        );
        assert_eq!(
            replace_user(
                r"at /Users/<USER>/doc and C:\Users\<USER>\doc and /run/media/users/usb",
                "users"
            ),
            r"at /Users/<USER>/doc and C:\Users\<USER>\doc and /run/media/<USER>/usb"
        );
    }

    #[test]
    fn radio_addresses_in_logs_are_redacted() {
        let mut summary = String::from("ok");
        let mut files = vec![(
            "logs/journal.txt".to_string(),
            b"Dec 08 16:46:52 box cv1touchd[1]: Opened Rift Sensor 0 w/ Serial WMTD300A000001. Connecting to Radio address 0x0123456789\n".to_vec(),
            SystemTime::UNIX_EPOCH,
        )];
        redact_report(&mut summary, &mut files, &[], &[]);
        let text = String::from_utf8(files[0].1.clone()).unwrap();
        assert!(!text.contains("0123456789"), "{text}");
        assert!(!text.contains("WMTD300A000001"), "{text}");
        assert!(
            text.contains("Connecting to Radio address <RADIO-ADDRESS>"),
            "{text}"
        );
        assert!(text.contains("Serial SENSOR-1."), "{text}");
    }
    #[test]
    fn the_newest_setup_logs_are_picked() {
        let tmp = tempfile::tempdir().unwrap();
        let t0 = SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1_000_000);
        for (i, name) in [
            "setup-Camera-1.log",
            "setup-Camera-2.log",
            "setup-Camera-3.rec",
            "x.log",
        ]
        .into_iter()
        .enumerate()
        {
            let path = tmp.path().join(name);
            std::fs::write(&path, b"x").unwrap();
            std::fs::File::options()
                .write(true)
                .open(&path)
                .unwrap()
                .set_modified(t0 + std::time::Duration::from_secs(i as u64))
                .unwrap();
        }
        let names: Vec<String> = newest(tmp.path(), is_setup_log)
            .iter()
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names, ["setup-Camera-2.log", "setup-Camera-1.log"]);
    }

    #[test]
    fn station_layouts_and_auto_render_offsets_are_kept() {
        let names: Vec<String> = kept()
            .iter()
            .map(|(_, p)| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert!(names.iter().any(|n| n == "station-layouts.json"));
        assert!(names.iter().any(|n| n == "auto-render-offsets.json"));
    }
    #[test]
    fn json_entries_redact_only_string_values() {
        let mut r = Redactor::discover(&[], &[]);
        r.users = vec!["false".into(), "alice".into()];
        let out = r
            .redact_json(br#"{"alice": false, "who": "alice ran it", "n": null}"#)
            .unwrap();
        assert_eq!(
            std::str::from_utf8(&out).unwrap(),
            r#"{"alice": false, "who": "<USER> ran it", "n": null}"#
        );
        assert!(r.redact_json(b"not json alice").is_none());
    }

    #[test]
    fn json_entries_redact_escaped_strings_and_alias_controllers() {
        let mut r = Redactor::discover(&[], &[]);
        r.users = vec!["Élodie".into()];
        let out = r
            .redact_json(br#"{"who": "\u00c9lodie ran it", "k": "a\u00e9"}"#)
            .unwrap();
        assert_eq!(
            String::from_utf8(out).unwrap(),
            r#"{"who": "<USER> ran it", "k": "a\u00e9"}"#
        );
        let out = r.redact_json(
            br#"[{"identity": "LHR-AAAA", "partner": "LHR-BBBB"}, {"identity": "LHR-BBBB", "partner": "LHR-AAAA"}]"#,
        ).unwrap();
        assert_eq!(
            String::from_utf8(out).unwrap(),
            r#"[{"identity": "CONTROLLER-1", "partner": "CONTROLLER-2"}, {"identity": "CONTROLLER-2", "partner": "CONTROLLER-1"}]"#
        );
        assert!(is_ambiguous_user("false") && is_ambiguous_user("true"));
    }

    #[test]
    fn report_aliases_span_entries_skip_labels_and_drop_bad_json() {
        let at = SystemTime::UNIX_EPOCH;
        let mut files = vec![
            (
                "a.json".into(),
                br#"{"identity": "X1", "hand": "left"}"#.to_vec(),
                at,
            ),
            (
                "b.json".into(),
                br#"[{"identity": "X2"}, {"partner": "X1", "who": "left"}]"#.to_vec(),
                at,
            ),
            (
                "auto-render-offsets.json".into(),
                br#"{"identity": "X3""#.to_vec(),
                at,
            ),
        ];
        let mut summary = String::new();
        redact_report(&mut summary, &mut files, &[], &["left".into()]);
        assert_eq!(files.len(), 2);
        assert_eq!(
            String::from_utf8(files[0].1.clone()).unwrap(),
            r#"{"identity": "CONTROLLER-1", "hand": "left"}"#
        );
        assert_eq!(
            String::from_utf8(files[1].1.clone()).unwrap(),
            r#"[{"identity": "CONTROLLER-2"}, {"partner": "CONTROLLER-1", "who": "<USER>"}]"#
        );
        assert!(
            summary.contains("Omitted auto-render-offsets.json"),
            "{summary}"
        );
        assert!(!summary.contains("X3"));
    }

    #[test]
    fn pairing_records_lose_their_radio_addresses() {
        let rec = br#"{"format":"f","created_unix_s":1,"headset":"aa bb cc","boot_mode":"normal",
            "devices":[{"device":"Left","info":{"device":"Left","address":305419896,"serial":"s",
            "firmware":"1"},"error":null},{"device":"Right","info":null,"error":"asleep"}]}"#;
        let out = String::from_utf8(pairing_without_addresses(rec).unwrap()).unwrap();
        assert!(
            !out.contains("aa bb cc") && !out.contains("305419896"),
            "{out}"
        );
        assert!(out.contains("firmware") && out.contains("asleep"), "{out}");
        assert!(pairing_without_addresses(b"nope").is_none());
    }

    #[test]
    fn only_names_setup_and_pairing_write_are_collected() {
        assert!(is_setup_log("setup-Gravity-12.log"));
        for bad in [
            "setup-a:b.log",
            "setup-Gravity-12.rec",
            "setup-Nope-1.log",
            "setup-.log",
        ] {
            assert!(!is_setup_log(bad), "{bad}");
        }
        assert!(is_pairing_record("1700000000-before.json"));
        for bad in [
            "x-before.json",
            "1-other.json",
            "1:2-check.json",
            "notes.json",
        ] {
            assert!(!is_pairing_record(bad), "{bad}");
        }
    }

    #[test]
    fn an_unzippable_name_is_left_out_not_the_report() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("r.zip");
        let mut report = Report {
            files: vec![
                ("state/a:b.log".into(), b"x".to_vec(), SystemTime::now()),
                ("state/ok.log".into(), b"y".to_vec(), SystemTime::now()),
            ],
            missing: Vec::new(),
            listed: Vec::new(),
        };
        write(&path, SystemTime::now(), &mut report).unwrap();
        assert_eq!(report.files.len(), 1);
        let zip = std::fs::read(&path).unwrap();
        let has = |n: &[u8]| zip.windows(n.len()).any(|w| w == n);
        assert!(has(b"state/ok.log") && !has(b"state/a:b.log"));
    }
}
