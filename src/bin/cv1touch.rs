// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! cv1touch: CLI for cv1touchd. Subcommands: status, haptic, record, rec-summary, pace, calibration,
//! calibrate, consistency.

#[cfg(test)]
#[path = "../../tests/support/socket_dir.rs"]
mod socket_dir;

use std::collections::{BTreeMap, HashMap};
use std::io::{self, IsTerminal, Write};
use std::path::{Path, PathBuf};
use std::process::{self, Command};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cv1touch::calib::{self, capture, consistency, file, solve};
use cv1touch::control;
use cv1touch::platform::{
    self,
    console::{self, Line},
};
use cv1touch::recorder::{self, Reader};
use cv1touch::shm::{self, ShmReader, HAND_LEFT, HAND_RIGHT};
use cv1touch::status;
use cv1touch::summary::{self, Window};
use cv1touch::{align, eval, register, rendermodel, steamvr, track, vr};

#[path = "cv1touch/events.rs"]
mod events;
#[path = "cv1touch/finish_setup.rs"]
mod finish_setup;
#[path = "cv1touch/setup.rs"]
mod guided_setup;
#[path = "cv1touch/pair.rs"]
mod pair;
#[path = "cv1touch/report.rs"]
mod report;
#[path = "cv1touch/sensor_streams.rs"]
mod sensor_streams;
#[path = "cv1touch/sensors.rs"]
mod sensors;
#[path = "cv1touch/truth_capture.rs"]
mod truth_capture;
use truth_capture::Sampler as TruthSampler;

fn human_color_enabled(no_color: bool, term_dumb: bool, terminal: bool, forced: bool) -> bool {
    !no_color && !term_dumb && (terminal || forced)
}

fn human_text(message: &str) -> String {
    let color = human_color_enabled(
        std::env::var_os("NO_COLOR").is_some(),
        std::env::var("TERM").is_ok_and(|value| value == "dumb"),
        io::stdout().is_terminal(),
        std::env::var("CLICOLOR_FORCE").is_ok_and(|value| value == "1"),
    );
    if color {
        format!("\x1b[1m{message}\x1b[0m")
    } else {
        message.to_owned()
    }
}

fn human_action(message: &str) {
    if events::on() {
        events::status(message.trim());
    } else {
        println!("{}", human_text(message));
    }
}

fn backup_note(backup: &Option<PathBuf>) -> String {
    backup
        .as_ref()
        .map_or(String::new(), |b| format!(" (previous: {})", b.display()))
}

/// Every command by its first word, with its usage. `cv1touch help expert`
/// lists them all and `cv1touch COMMAND --help` shows one command's lines.
const COMMANDS: &[(&str, &str)] = &[
    ("setup", "setup [--events] [--no-slip-check] [--redo sensors|floor|model|buttons|headset] | setup --check [--json]"),
    ("doctor", "doctor [--json]"),
    ("status", "status [--shm NAME] | status --json"),
    ("input-test", "input-test"),
    ("tilt", "tilt [DEGREES]"),
    ("sleep", "sleep [controllers SECONDS|never | sensors fast|deep|off | deep MINUTES|never]   (when idle controllers and sensors sleep)"),
    ("pin-base-station", "pin-base-station [on|off]   (SteamVR starts tracking the headset from a base station headset alignment measured; on by default)"),
    ("radio", "radio [auto|headset|dongle]   (the controllers' radio: a Rift CV1 headset or a FreeTouch dongle; auto by default, CV1TOUCH_RADIO overrides it)"),
    ("report", "report [--out PATH] [--json] [--no-open]   (one file with the logs and settings, for someone helping you)"),
    ("stop", "stop   (stops the daemon, and its supervisor, and waits until they have ended)"),
    ("pair", "pair [--check [--json] | --listen | --normal | --events] [--radio headset|dongle]   (pair Touch controllers to the CV1 headset or a FreeTouch dongle)"),
    ("sensors", "sensors | sensors install | sensors remove   (whether each sensor can be opened; install and remove: Windows, the sensors' USB driver)"),
    ("finish-setup", "finish-setup [--json]   (Windows: the sensors' driver and the SteamVR registration, as the installer does them)"),
    ("calibration", "calibration capture|provisional|load PATH"),
    ("alignment", "alignment reload"),
    ("haptic", "haptic left|right DURATION_S FREQUENCY_HZ AMPLITUDE"),
    ("test-inject", "test-inject [on|off]   (input injection for automated tests: off by default, on for 10 min)"),
    ("inject", "inject left|right x|y|a|b|system|stick|trigger|grip[,...] MS   (at most 2000 ms; needs test-inject on)"),
    ("record", "record start PATH [--frames] | record stop"),
    ("rec-summary", "rec-summary PATH [--window NAME:START_NS:END_NS]..."),
    ("pace", "pace NAME:SECONDS..."),
    ("calibrate", "calibrate [--out PATH]"),
    ("calibrate", "calibrate inputs [--hand left|right] [--out PATH] | calibrate inputs --reset [--out PATH]"),
    ("inputs", "inputs --json | inputs reload"),
    ("calibrate", "calibrate solve REC [--out PATH] [--force]"),
    ("consistency", "consistency REC [--calibration PATH]"),
    ("calibrate", "calibrate refine REC [--calibration PATH] [--write]"),
    ("calibrate", "calibrate gravity REC [--calibration PATH] [--write]"),
    ("calibrate", "calibrate place SERIAL REC [--calibration PATH] [--write]"),
    ("calibrate", "calibrate rig BASE [--write | --out-dir DIR]"),
    ("universe", "universe"),
    ("universe-watch", "universe-watch [on|off]"),
    ("fit-render", "fit-render [REC]"),
    ("steamvr", "steamvr install [--legacy-assets SO MANIFEST] | steamvr check [--legacy-assets SO MANIFEST] [--install-script] | steamvr check-stopped | steamvr uninstall"),
    ("vr-devices", "vr-devices"),
    ("monado-offset", "monado-offset   (Linux: give Monado the headset alignment made through OpenXR)"),
    ("vr-pulse", "vr-pulse INDEX [MS]"),
    ("register", "register --headset"),
    ("register", "register [--force|--check] | register --solve FILE [--force]"),
    ("register", "register --jig | register --holds BASE [--reference SERIAL|hmd] [--write]"),
    ("register", "register --follow BASE --reference SERIAL|hmd [--tracking-base LHB-SERIAL] [--write] | register --stations REC [--write | --out PATH]"),
    ("eval-capture", "eval-capture [--free [SECONDS [--frames]]]"),
    ("eval", "eval BASE"),
    ("eval-rig", "eval-rig BASE [--replay]"),
    ("eval-holds", "eval-holds BASE"),
    ("track", "track BASE [--calibration PATH] [--registration PATH] [--offset-ms MS] [--set KEY=VALUE]..."),
    ("landmarks", "landmarks learn REC [--write] | landmarks check REC"),
    ("help", "help [expert | COMMAND]"),
];

fn user_help() -> String {
    let sensors = if cfg!(windows) {
        "  cv1touch sensors       show the sensors' USB driver, or install it\n"
    } else {
        "  cv1touch sensors       show whether each sensor can be opened\n"
    };
    format!(
        "cv1touch: Oculus Rift CV1 Touch controllers in SteamVR.\n\n\
         \x20 cv1touch setup         set everything up, step by step; run this first\n\
         \x20 cv1touch pair          pair Touch controllers to the CV1 headset or a FreeTouch dongle\n\
         \x20 cv1touch doctor        check the installation and say what to fix\n\
         \x20 cv1touch status        show the sensors and controllers, updated live\n\
         \x20 cv1touch input-test    check the buttons, triggers and sticks while SteamVR runs\n\
         \x20 cv1touch tilt [DEGREES]  show or set controller tilt for games that hold things at the wrong angle\n\
         \x20 cv1touch sleep         show or set when idle controllers and sensors sleep\n\
         \x20 cv1touch radio         show or set the controllers' radio: headset, dongle or auto\n\
         \x20 cv1touch report        save the logs and settings in one file, for someone helping you\n\
         \x20 cv1touch stop          stop the cv1touch background daemon\n\
         {sensors}\n\
         To see how to use one of them: cv1touch COMMAND --help\n\
         To list every command, including those for experts: cv1touch help expert\n"
    )
}

/// The usage lines of the commands `pick` accepts, or None when it accepts none.
fn usage_lines(pick: impl Fn(&str) -> bool) -> Option<String> {
    let mut text = String::new();
    for (_, usage) in COMMANDS.iter().filter(|(name, _)| pick(name)) {
        text.push_str("  cv1touch ");
        text.push_str(usage);
        text.push('\n');
    }
    (!text.is_empty()).then(|| format!("usage:\n{text}"))
}

fn command_help(command: &str) -> Option<String> {
    usage_lines(|name| name == command)
}

fn unknown_command(command: &str) -> String {
    format!("cv1touch: there is no command \"{command}\". See cv1touch --help.\n")
}

/// The answer to a request for help or to an unknown command, as the exit code
/// and the text: on stdout with code 0, on stderr otherwise. None runs the command.
fn help(args: &[&str]) -> Option<(i32, String)> {
    let asked = args.iter().any(|a| matches!(*a, "--help" | "-h"));
    match args {
        [] => Some((2, user_help())),
        ["--help" | "-h" | "help"] => Some((0, user_help())),
        ["help", "expert"] => usage_lines(|_| true).map(|text| (0, text)),
        ["--version" | "-V"] => None,
        ["help", command] | [command, ..] => match command_help(command) {
            Some(text) if asked || args[0] == "help" => Some((0, text)),
            Some(_) => None,
            None => Some((2, unknown_command(command))),
        },
    }
}

/// The command line does not match its command's usage: show that usage.
fn usage() -> ! {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let text = args
        .first()
        .and_then(|c| command_help(c))
        .unwrap_or_else(user_help);
    eprint!("{text}");
    process::exit(2);
}

fn send_path(line: Result<String, String>) -> i32 {
    match line {
        Ok(line) => send(&line),
        Err(error) => {
            eprintln!("cv1touch: {error}");
            1
        }
    }
}

#[derive(Clone, Copy)]
enum DaemonPurpose {
    Command,
    Check,
}

const DAEMON_NOT_RUNNING: &str = "cv1touchd isn't running";

/// How to start the daemon.
#[cfg(unix)]
const START_DAEMON: &str =
    "Choose Start daemon in cv1touch (or run systemctl --user start cv1touchd).";
#[cfg(windows)]
const START_DAEMON: &str = "Open cv1touch from the Start menu and choose Start daemon.";

/// Said when a command needs the sensor calibration loaded: the daemon runs without it until
/// setup has made one, and sets it aside while a calibration capture runs.
const NOT_CALIBRATED: &str = "cv1touch: the sensors aren't calibrated yet, or a calibration is being captured: run cv1touch setup, or wait until the capture has finished";

fn daemon_log_hint() -> String {
    #[cfg(unix)]
    {
        "Check the daemon log: journalctl --user _COMM=cv1touchd.".into()
    }
    #[cfg(windows)]
    {
        format!(
            "Check the daemon log at {}.",
            cv1touch::supervise::log_file().display()
        )
    }
}

/// Explain CLI control failures using the request's endpoint and budget. Library errors stay
/// neutral because callers may use other paths or start the daemon in other ways.
fn daemon_error(
    error: io::Error,
    socket: &Path,
    timeout: Duration,
    purpose: DaemonPurpose,
) -> io::Error {
    if let Some(long) = error
        .get_ref()
        .and_then(|e| e.downcast_ref::<platform::ipc::PathTooLong>())
    {
        let message = format!(
            "the path of its control socket is too long ({} bytes; Linux allows at most {} bytes). \
             Use a shorter XDG_RUNTIME_DIR for cv1touch, cv1touchd and SteamVR. The path is {}",
            long.bytes,
            long.limit,
            long.path.display()
        );
        return io::Error::new(error.kind(), message);
    }
    let message = match error.kind() {
        io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused => {
            if matches!(purpose, DaemonPurpose::Check) {
                return io::Error::new(error.kind(), DAEMON_NOT_RUNNING);
            }
            format!("{DAEMON_NOT_RUNNING}. {START_DAEMON}")
        }
        io::ErrorKind::PermissionDenied => format!(
            "cannot access cv1touchd's control socket at {}: it belongs to another user or has the wrong permissions ({error})",
            socket.display()
        ),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock => {
            let log = daemon_log_hint();
            format!("cv1touchd didn't answer within {} s. {log} ({error})", timeout.as_secs_f64())
        }
        _ => return error,
    };
    io::Error::new(error.kind(), message)
}

/// A request from any CLI command, with actionable transport errors.
fn daemon_request(line: &str, timeout: Duration) -> io::Result<String> {
    daemon_request_for(line, timeout, DaemonPurpose::Command)
}

fn daemon_request_for(line: &str, timeout: Duration, purpose: DaemonPurpose) -> io::Result<String> {
    let socket = control::socket_path();
    control::request(&socket, line, timeout)
        .map_err(|error| daemon_error(error, &socket, timeout, purpose))
}

fn socket_path_problem(socket: &Path) -> Option<String> {
    let long = platform::ipc::path_too_long(socket)?;
    Some(
        daemon_error(
            io::Error::new(io::ErrorKind::InvalidInput, long),
            socket,
            Duration::ZERO,
            DaemonPurpose::Command,
        )
        .to_string(),
    )
}

/// What is printed when the daemon cannot be reached at `socket`. A stopped daemon is said
/// with how to start it alone: the path and the OS error help only with the other causes.
fn cannot_reach(socket: &Path, error: &io::Error) -> String {
    if error.to_string().starts_with(DAEMON_NOT_RUNNING) {
        return format!("cv1touch: {error}");
    }
    format!(
        "cv1touch: cannot reach cv1touchd at {}: {error}",
        socket.display()
    )
}

const RECORD_STOP_TIMEOUT: Duration = Duration::from_secs(35);

fn send(line: &str) -> i32 {
    send_as(line, |reply| reply)
}

/// `send`, printing the reply as `shown` words it.
fn send_as(line: &str, shown: impl FnOnce(String) -> String) -> i32 {
    let timeout = if matches!(
        control::parse(line),
        Ok(control::Command::RecordStop | control::Command::RecordStopIf(_))
    ) {
        RECORD_STOP_TIMEOUT
    } else {
        Duration::from_secs(5)
    };
    match daemon_request(line, timeout) {
        Ok(reply) => {
            let reply = shown(reply);
            println!("{reply}");
            if reply.starts_with("err") {
                1
            } else {
                0
            }
        }
        Err(e) => {
            eprintln!("{}", cannot_reach(&control::socket_path(), &e));
            1
        }
    }
}

/// `cv1touch sleep`: the daemon's reply, with the controllers' sleep worded for a FreeTouch
/// dongle when one is the radio and the daemon is too old to say so itself.
fn show_sleep() -> i32 {
    let dongle = daemon_status(Duration::from_secs(5), DaemonPurpose::Check)
        .ok()
        .flatten()
        .is_some_and(|s| s["radio"]["kind"] == "freetouch");
    send_as("sleep", |reply| {
        if dongle {
            dongle_sleep_reply(&reply)
        } else {
            reply
        }
    })
}

/// An older daemon's `sleep` reply with its "controllers sleep after N s without moving" worded
/// as a FreeTouch dongle lets them sleep; any other reply as it is.
fn dongle_sleep_reply(reply: &str) -> String {
    const OLD: &str = "controllers sleep after ";
    let Some(at) = reply.find(OLD) else {
        return reply.to_owned();
    };
    let rest = &reply[at + OLD.len()..];
    match rest
        .split_once(" s without moving")
        .and_then(|(n, tail)| Some((n.parse::<u32>().ok().filter(|&n| n > 0)?, tail)))
    {
        Some((n, tail)) => format!(
            "{}{}{tail}",
            &reply[..at],
            status::dongle_controller_sleep(n)
        ),
        None => reply.to_owned(),
    }
}

/// `cv1touch pin-base-station [on|off]`: shown or set through the daemon, which applies and
/// saves it at once, or, while the daemon isn't running, in the settings file it reads when it
/// starts. Either way SteamVR follows from its next start.
fn pin_base_station(set: Option<bool>) -> i32 {
    let request = |line: &str| daemon_request(line, Duration::from_secs(5));
    match pin_base_station_with(set, &cv1touch::settings::default_path(), request) {
        Ok(text) => {
            println!("{text}");
            0
        }
        Err(error) => {
            eprintln!("cv1touch: {error}");
            1
        }
    }
}

fn pin_base_station_with(
    set: Option<bool>,
    path: &Path,
    request: impl FnOnce(&str) -> io::Result<String>,
) -> Result<String, String> {
    let line = match set {
        None => "pin-base-station".to_string(),
        Some(on) => format!("pin-base-station {}", if on { "on" } else { "off" }),
    };
    let (on, note) = match request(&line) {
        Ok(reply) => match reply.strip_prefix("ok ") {
            Some(rest) if rest.starts_with("on") || rest.starts_with("off") => {
                let on = rest.starts_with("on");
                (on, rest[if on { 2 } else { 3 }..].to_string())
            }
            _ => return Err(format!("cv1touchd: {reply}")),
        },
        Err(error)
            if matches!(
                error.kind(),
                io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
            ) =>
        {
            let mut settings = cv1touch::settings::load(path)?;
            if let Some(on) = set {
                settings.pin_base_station = on;
                cv1touch::settings::save(path, &settings)?;
            }
            (settings.pin_base_station, String::new())
        }
        Err(error) => return Err(error.to_string()),
    };
    Ok(if on {
        format!("Base-station pinning: on (SteamVR starts tracking the headset from a base station headset alignment measured){note}")
    } else {
        format!("Base-station pinning: off (SteamVR picks the base station itself){note}")
    })
}

/// `cv1touch stop`'s exit code when the daemon, or its supervisor, still runs 10 s after it was
/// asked to stop, or ran but never answered; 1 means it could not be reached at all, or refused.
const STILL_RUNNING: i32 = 2;

/// `cv1touch radio [auto|headset|dongle]`: the radio the controllers are reached through. Set
/// through the daemon, which saves it and reopens on the radio it chooses, or, while the daemon
/// isn't running, in the settings file it reads when it starts. Shown with the radio in use and
/// any `CV1TOUCH_RADIO` override, from the daemon's status or else the settings file.
fn radio(set: Option<&str>) -> i32 {
    use cv1touch::settings::{self, RadioMode};
    let set = match set.map(RadioMode::parse) {
        Some(None) => usage(),
        set => set.flatten(),
    };
    let request = |line: &str| daemon_request(line, Duration::from_secs(5));
    match radio_with(
        set,
        &settings::default_path(),
        settings::radio_mode_override(),
        request,
        cv1touch::dongle::radios_on_usb,
    ) {
        Ok(text) => {
            println!("{text}");
            0
        }
        Err(error) => {
            eprintln!("cv1touch: {error}");
            1
        }
    }
}

/// `radio` with the settings file at `path`, this environment's `CV1TOUCH_RADIO` (`local`, which
/// only a daemon started from it takes), the daemon reached through `request`, and the radios on
/// USB as `usb` lists them when the daemon does not say.
fn radio_with(
    set: Option<cv1touch::settings::RadioMode>,
    path: &Path,
    local: Option<cv1touch::settings::RadioMode>,
    mut request: impl FnMut(&str) -> io::Result<String>,
    usb: impl FnOnce() -> (bool, bool),
) -> Result<String, String> {
    use cv1touch::settings::{self, RadioMode};
    let down = |e: &io::Error| {
        matches!(
            e.kind(),
            io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
        )
    };
    let mut note = String::new();
    if let Some(mode) = set {
        match request(&control::Command::radio_line(mode)) {
            Ok(reply) => match reply.strip_prefix("ok ") {
                Some(rest) if rest.starts_with(mode.name()) => {
                    note = rest[mode.name().len()..].to_string();
                }
                _ => return Err(format!("cv1touchd: {reply}")),
            },
            Err(e) if down(&e) => {
                let mut s = settings::load(path)?;
                s.radio_mode = mode;
                settings::save(path, &s)?;
                note = " (cv1touchd uses it when it starts)".into();
            }
            Err(e) => return Err(e.to_string()),
        }
    }
    let (mode, forced, in_use, detected) = match request("status") {
        Ok(reply) => {
            let status: serde_json::Value = reply
                .strip_prefix("ok ")
                .and_then(|json| serde_json::from_str(json).ok())
                .ok_or_else(|| format!("cv1touchd: {reply}"))?;
            let radio = &status["radio"];
            let mode = radio["mode"]
                .as_str()
                .and_then(RadioMode::parse)
                .ok_or("cv1touchd is too old to choose the controllers' radio: update it")?;
            let forced = radio["mode_override"].as_str().and_then(RadioMode::parse);
            let in_use = match radio["kind"].as_str() {
                Some("headset") => "the Rift CV1 headset".to_string(),
                Some("freetouch") => format!(
                    "the FreeTouch dongle (firmware {})",
                    radio["firmware"].as_str().unwrap_or("unknown")
                ),
                _ => status::rift_problem(&status)
                    .map_or_else(|| "none yet".to_string(), |p| format!("none: {p}")),
            };
            (mode, forced, in_use, status::radios_detected(&status))
        }
        Err(e) if down(&e) => (
            settings::load(path)?.radio_mode,
            local,
            "none (cv1touchd is not running)".to_string(),
            None,
        ),
        Err(e) => return Err(e.to_string()),
    };
    let forced = forced.map_or_else(String::new, |f| {
        format!(", overridden by {}={}", settings::RADIO_ENV, f.name())
    });
    let connected = radio_names(detected.unwrap_or_else(usb));
    Ok(format!(
        "Radio: {}{forced}{note}\nIn use: {in_use}\nConnected: {}",
        mode.name(),
        if connected.is_empty() {
            "none".to_string()
        } else {
            connected.join(", ")
        }
    ))
}

/// The radios on USB, as (headset, FreeTouch dongle), by the names `radio.detected` uses.
fn radio_names((headset, dongle): (bool, bool)) -> Vec<&'static str> {
    [(headset, "headset"), (dongle, "dongle")]
        .into_iter()
        .filter_map(|(on, name)| on.then_some(name))
        .collect()
}

/// `cv1touch stop`: asks the daemon to stop, then waits until it, and a supervisor running it,
/// have ended (10 s at most), so that what comes next, an uninstaller say, finds their files
/// free. Each holds a lock in the runtime directory while it runs: this user's daemon, not
/// another's. A daemon that does not answer yet, because it is starting or its supervisor is
/// about to start it again, is asked again while either lock is held; a supervisor with no
/// daemon running is asked through its stop file, as it may wait longer than this to start one.
fn stop() -> i32 {
    const PATIENCE: Duration = Duration::from_secs(10);
    const STEP: Duration = Duration::from_millis(200);
    let runtime = control::runtime_dir();
    let locks = [runtime.join("daemon.lock"), runtime.join("supervisor.lock")];
    let running = || locks.iter().any(|lock| locked(lock));
    let start = Instant::now();
    let mut asked = answered(ask_to_stop());
    let mut delivered = unanswered(&asked);
    let mut wrote = false;
    while asked.is_err() && running() && start.elapsed() < PATIENCE {
        // written again each step, not once: a supervisor that has just taken its lock deletes
        // the file as left over from an earlier one, and a daemon it starts is asked directly
        if !locked(&locks[0]) && locked(&locks[1]) && request_stop_file(&runtime) {
            wrote = true;
        }
        std::thread::sleep(STEP);
        asked = answered(ask_to_stop());
        delivered |= unanswered(&asked);
    }
    // a supervisor in backoff, its daemon refused the lock a standalone one holds, is not
    // stopped by that daemon's answer
    if locked(&locks[1]) && request_stop_file(&runtime) {
        wrote = true;
    }
    if stop_taken(&asked, delivered, wrote, running()) {
        asked = Ok("ok stopping".to_string());
    }
    match asked {
        Err(error) => {
            let (code, message) = stop_failure(&control::socket_path(), error, running());
            eprintln!("{message}");
            code
        }
        Ok(reply) if reply.starts_with("err") => {
            println!("{reply}");
            1
        }
        Ok(_) => {
            let left = PATIENCE.saturating_sub(start.elapsed());
            if ended(running, left, STEP) {
                println!("stopped");
                0
            } else {
                eprintln!("cv1touch: cv1touchd is still running 10 s after being asked to stop");
                STILL_RUNNING
            }
        }
    }
}

/// Asks a waiting supervisor to stop through its stop file in `runtime`. The file is only ever
/// created, never opened if present, so a link put in its place is not followed or truncated.
fn request_stop_file(runtime: &std::path::Path) -> bool {
    match platform::fs::create_private(&runtime.join(cv1touch::supervise::STOP_FILE)) {
        Ok(_) => true,
        Err(e) => e.kind() == std::io::ErrorKind::AlreadyExists,
    }
}

fn stop_failure(socket: &Path, error: io::Error, running: bool) -> (i32, String) {
    let absent = matches!(
        error.kind(),
        io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
    );
    if running {
        let message = if absent {
            format!(
                "cv1touch: cv1touchd is running but isn't answering its control socket at {}. {}",
                socket.display(),
                daemon_log_hint()
            )
        } else {
            format!(
                "cv1touch: cv1touchd is running but isn't answering its control socket: {error}"
            )
        };
        (STILL_RUNNING, message)
    } else if absent {
        (1, format!("cv1touch: {DAEMON_NOT_RUNNING}"))
    } else {
        (1, cannot_reach(socket, &error))
    }
}

fn ask_to_stop() -> io::Result<String> {
    daemon_request_for("stop", Duration::from_secs(5), DaemonPurpose::Check)
}

fn unanswered(asked: &io::Result<String>) -> bool {
    matches!(asked, Err(e) if e.kind() == io::ErrorKind::UnexpectedEof)
}

/// Whether a stop request with no answer still counts as taken: it went through the stop file,
/// or some daemon read it and ended without answering (`delivered`, on any attempt, as later
/// ones may find no socket while it shuts down) and nothing is left running.
fn stop_taken(asked: &io::Result<String>, delivered: bool, wrote: bool, running: bool) -> bool {
    asked.is_err() && (wrote || (delivered && !running))
}

/// An empty reply, from a daemon that ended after reading the request, as no answer: its
/// supervisor may restart it unless asked through the stop file.
fn answered(reply: io::Result<String>) -> io::Result<String> {
    match reply {
        Ok(reply) if reply.trim().is_empty() => Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "the daemon ended without answering",
        )),
        reply => reply,
    }
}

/// Whether another process holds the lock file `path`.
fn locked(path: &Path) -> bool {
    matches!(control::lock_single_instance(path), Err(e) if e.kind() == io::ErrorKind::WouldBlock)
}

/// Whether `running` turns false within `timeout`, looked at every `step`.
fn ended(mut running: impl FnMut() -> bool, timeout: Duration, step: Duration) -> bool {
    let start = Instant::now();
    loop {
        if !running() {
            return true;
        }
        if start.elapsed() >= timeout {
            return false;
        }
        std::thread::sleep(step);
    }
}

fn json_status() -> i32 {
    match daemon_request("status", Duration::from_secs(5)) {
        Ok(reply) => match reply
            .strip_prefix("ok ")
            .and_then(|s| serde_json::from_str::<serde_json::Value>(s).ok())
        {
            Some(v) => {
                println!("{}", serde_json::to_string_pretty(&v).unwrap());
                0
            }
            None => {
                eprintln!("cv1touch: invalid status response: {reply}");
                1
            }
        },
        Err(e) => {
            eprintln!("{}", cannot_reach(&control::socket_path(), &e));
            1
        }
    }
}

/// A check `doctor` makes: its name, whether it passed, and what it looked at or found.
type DoctorCheck = (&'static str, bool, String);

/// The Oculus USB vendor: the headset and its sensors.
const OCULUS: u16 = 0x2833;

/// The Rift CV1 headset's USB product ID.
const RIFT_CV1: u16 = 0x0031;

/// `doctor`'s first check: whether the Rift CV1 headset is on USB. When USB cannot be listed
/// that is only a warning; the daemon's own open of the headset is checked after. With the radio
/// on `auto`, a FreeTouch dongle would do instead, so the failure says no radio is connected.
fn rift_usb_check(devices: io::Result<Vec<platform::usb::Node>>, auto: bool) -> DoctorCheck {
    match devices {
        Ok(nodes) if nodes.iter().any(|n| n.product == RIFT_CV1) => (
            "headset_usb",
            true,
            "the Rift CV1 headset is connected".into(),
        ),
        Ok(_) if auto => ("headset_usb", false, status::NO_RADIO.into()),
        Ok(_) => ("headset_usb", false, status::RIFT_UNPLUGGED.into()),
        Err(e) => (
            "headset_usb",
            true,
            format!("warning: couldn't list USB devices to look for the Rift CV1 headset ({e})"),
        ),
    }
}

fn capitalize(text: &str) -> String {
    let mut chars = text.chars();
    chars
        .next()
        .map_or_else(String::new, |c| c.to_uppercase().chain(chars).collect())
}

/// The newest `<name>.bak-*` copy beside `path` that loads as a calibration.
fn newest_valid_backup(path: &Path) -> Option<PathBuf> {
    let prefix = format!("{}.bak-", path.file_name()?.to_string_lossy());
    let mut backups: Vec<(SystemTime, PathBuf)> = std::fs::read_dir(path.parent()?)
        .ok()?
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with(&prefix))
        .filter_map(|e| Some((e.metadata().ok()?.modified().ok()?, e.path())))
        .collect();
    backups.sort();
    backups
        .into_iter()
        .rev()
        .map(|(_, p)| p)
        .find(|p| file::load(p).is_ok())
}

/// Why the headset can't be used now, for setup: it is not on USB, or the daemon's last open of
/// it failed. Without a headset as the radio, only the daemon's reason it has no radio.
fn rift_unusable(status: Option<&serde_json::Value>) -> Option<String> {
    if headset_not_needed(status, local_radio_mode, cv1touch::dongle::radios_on_usb) {
        return status.and_then(status::rift_problem);
    }
    let auto = radio_mode(status, local_radio_mode) == Some(cv1touch::settings::RadioMode::Auto);
    headset_check(status, auto, || platform::usb::devices(OCULUS))
        .filter(|(_, ok, _)| !ok)
        .map(|(_, _, detail)| detail)
        .or_else(|| status.and_then(status::rift_problem))
}

/// The radio mode a daemon started from here would use: `CV1TOUCH_RADIO`, else the settings
/// file's.
fn local_radio_mode() -> cv1touch::settings::RadioMode {
    use cv1touch::settings;
    settings::radio_mode_override().unwrap_or_else(|| {
        settings::load(&settings::default_path())
            .map(|s| s.radio_mode)
            .unwrap_or_default()
    })
}

/// The radio mode as the daemon's status says (its `CV1TOUCH_RADIO` first), or without a daemon,
/// as `local` does. None from a daemon too old to say.
fn radio_mode(
    status: Option<&serde_json::Value>,
    local: impl FnOnce() -> cv1touch::settings::RadioMode,
) -> Option<cv1touch::settings::RadioMode> {
    match status.map(|s| &s["radio"]) {
        Some(radio) => radio["mode_override"]
            .as_str()
            .or_else(|| radio["mode"].as_str())
            .and_then(cv1touch::settings::RadioMode::parse),
        None => Some(local()),
    }
}

/// Whether the Rift CV1 headset need not be on USB: a FreeTouch dongle is the controllers'
/// radio, the radio is set to one, or it is on auto with only a dongle on USB, as the daemon's
/// status says (`usb` lists USB when it does not), or without a daemon, as `local` and `usb` do.
/// A daemon too old to say needs the headset.
fn headset_not_needed(
    status: Option<&serde_json::Value>,
    local: impl FnOnce() -> cv1touch::settings::RadioMode,
    usb: impl FnOnce() -> (bool, bool),
) -> bool {
    use cv1touch::settings::RadioMode;
    if status.is_some_and(|s| s["radio"]["kind"] == "freetouch") {
        return true;
    }
    match radio_mode(status, local) {
        Some(RadioMode::Dongle) => true,
        Some(RadioMode::Auto) => {
            status.and_then(status::radios_detected).unwrap_or_else(usb) == (false, true)
        }
        _ => false,
    }
}

/// The headset check for doctor and setup: passed while the daemon has the headset open, else
/// whether USB lists it (`probe`), worded for the radio on `auto` or not. None for a daemon too
/// old to say whether it has it open.
fn headset_check(
    status: Option<&serde_json::Value>,
    auto: bool,
    probe: impl FnOnce() -> io::Result<Vec<platform::usb::Node>>,
) -> Option<DoctorCheck> {
    match status.map(|s| &s["rift"]["open"]) {
        Some(serde_json::Value::Bool(true)) => Some((
            "headset_usb",
            true,
            "the Rift CV1 headset is connected".into(),
        )),
        Some(serde_json::Value::Bool(false)) | None => Some(rift_usb_check(probe(), auto)),
        Some(_) => None,
    }
}

/// What `doctor` checks, and the daemon's status if it answered. One cause gives one line:
/// without SteamVR its files are not looked for, and with the daemon down its sensors are not
/// judged. What setup has not made yet is one "todo" line, not a failure.
fn doctor_checks() -> (Vec<DoctorCheck>, Option<serde_json::Value>) {
    let runtime = steamvr::runtime_root();
    let calibration = file::load(&file::default_path());
    let openxr = openxr_probe();
    let without_steamvr = matches!(openxr, Some(Ok(None)));
    let mut checks = steamvr_checks(&runtime, without_steamvr);
    checks.extend(openxr_check(
        openxr.as_ref(),
        steamvr::steamvr_present(&runtime),
    ));
    checks.push(match steamvr::driver_assets() {
        Ok(_) => (
            "driver_assets",
            true,
            "cv1touch's SteamVR driver files are complete".into(),
        ),
        Err(e) => (
            "driver_assets",
            false,
            format!("cv1touch's SteamVR driver is incomplete ({e}): install cv1touch again"),
        ),
    });
    checks.extend(setup_file_checks([
        (
            "calibration",
            "sensor calibration",
            file::default_path(),
            calibration.as_ref().map(|_| ()).map_err(Clone::clone),
        ),
        (
            "registration",
            "headset alignment",
            align::registration_path(),
            align::load_registration(&align::registration_path()).map(|_| ()),
        ),
        (
            "render_offsets",
            "controller model alignment",
            align::render_path(),
            align::load_render(&align::render_path()).map(|_| ()),
        ),
    ]));
    if calibration.is_err() {
        if let Some(backup) = newest_valid_backup(&file::default_path()) {
            let restore = format!(
                "its newest backup that loads is {}: copy it to {}, then restart cv1touchd to use it",
                backup.display(),
                file::default_path().display()
            );
            match checks.iter_mut().find(|c| c.0 == "calibration") {
                Some(c) => c.2.push_str(&format!(". {}", capitalize(&restore))),
                None => checks.push((
                    "calibration",
                    false,
                    format!("the sensor calibration is missing, but {restore}"),
                )),
            }
        }
    }
    #[cfg(windows)]
    checks.push(sensors::doctor_check());
    let ((stream_ok, stream_detail), explained, daemon) =
        sensor_streams::doctor(calibration.as_ref().ok());
    let socket = control::socket_path();
    let detail = match &daemon {
        Ok(_) => socket.display().to_string(),
        Err(e) if e.to_string() == DAEMON_NOT_RUNNING => {
            format!("{DAEMON_NOT_RUNNING}. {START_DAEMON}")
        }
        Err(e) => e.to_string(),
    };
    let daemon = daemon.ok().flatten();
    if !headset_not_needed(
        daemon.as_ref(),
        local_radio_mode,
        cv1touch::dongle::radios_on_usb,
    ) {
        let auto = radio_mode(daemon.as_ref(), local_radio_mode)
            == Some(cv1touch::settings::RadioMode::Auto);
        if let Some(check) = headset_check(daemon.as_ref(), auto, || platform::usb::devices(OCULUS))
        {
            checks.insert(0, check);
        }
    }
    checks.push(("daemon", daemon.is_some(), detail));
    if daemon.is_some() || !stream_ok {
        checks.push(("sensor_streams", stream_ok, stream_detail));
    }
    if let Some(d) = &daemon {
        checks.extend(daemon_checks(d, &explained));
        // an unplugged headset is said once, by the USB check
        if checks.iter().any(|c| c.0 == "headset_usb" && !c.1) {
            checks.retain(|c| c.0 != "headset");
        }
        if let (Some(e), true) = (status::calibration_error(d), calibration.is_ok()) {
            checks.push((
                "calibration_loaded",
                false,
                format!(
                    "cv1touchd couldn't load the sensor calibration when it started ({e}) and runs with provisional placement: {}",
                    sensor_streams::RESTART.trim_start_matches("then ")
                ),
            ));
        }
    }
    (checks, daemon)
}

/// The checks `doctor` makes from the daemon's status: the sensors' poses, their hot-plug
/// state (less the sensors the video check `explained`), and warnings while SteamVR's headset is
/// another than the registration's, tracks the headset from a base station no registration
/// measured, or waits for the one its settings name.
fn daemon_checks(
    status: &serde_json::Value,
    explained: &std::collections::BTreeSet<String>,
) -> Vec<DoctorCheck> {
    let (ok, detail) = sensor_poses_check(status);
    let mut checks = vec![("sensor_poses", ok, detail)];
    if let Some(problem) = status::rift_problem(status) {
        checks.insert(0, ("headset", false, problem));
    }
    if let Some((ok, note)) = status::sensor_hotplug_check(status, explained) {
        checks.push(("sensor_hotplug", ok, note));
    }
    if let Some((ok, note)) = status::sensor_stream_health_check(status, explained) {
        checks.push(("sensor_stream_health", ok, note));
    }
    match (
        status["radio"]["kind"].as_str(),
        status::dongle_check_note(status),
    ) {
        (_, Some(note)) => checks.push(("radio", true, note)),
        (Some("headset"), None) => checks.push((
            "radio",
            true,
            "the Rift headset is the controllers' radio".into(),
        )),
        _ => {}
    }
    if let Some(note) = status::dongle_slot_collision_note(status) {
        checks.push(("radio_slots", true, format!("warning: {note}")));
    }
    if let Some(note) = status::other_headset_note(status) {
        checks.push(("headset", true, format!("warning: {note}")));
    }
    if let Some(note) = status::unmeasured_base_note(status) {
        checks.push(("headset_alignment", true, format!("warning: {note}")));
    }
    if let Some(note) = status::base_pin_note(status) {
        checks.push(("base_station_pin", true, format!("warning: {note}")));
    }
    if let Some(note) = status::pair_unsure_note(status) {
        checks.push(("sensor_pair", true, format!("warning: {note}")));
    }
    if let Some(note) = status::moved_station_note(status) {
        checks.push(("base_stations", true, format!("warning: {note}")));
    }
    checks
}

/// A replayed sensor's agreement with the others, with the observed counts the pose watch
/// judges by (unlabelled blobs alone can only ask for an inspection).
fn agreement_line(serial: &str, a: &track::tracker::CameraAgreement) -> String {
    format!(
        "sensor {serial}: agrees with the others to {:.2} px median, offset {:.2} px ({} cross-checks); missed {} of {} frames with observed LEDs ({} of {} checks including unlabeled blobs)",
        a.median_px,
        a.bias_px.norm(),
        a.samples,
        a.observed_misses,
        a.observed_checks,
        a.misses,
        a.checks
    )
}

/// Whether the sensors stand where the calibration says (the daemon's pose watch, `status`):
/// one that moved is being placed again from the others, one that could not be is left out
/// until `setup`, one let go is used as calibrated again for the reason given, and with fewer
/// than two sensors agreeing nothing can be told.
fn sensor_poses_check(status: &serde_json::Value) -> (bool, String) {
    use track::repose::{GaveUpOn, LetGo};
    let sensors = status["sensors"].as_array().cloned().unwrap_or_default();
    let mut moved = Vec::new();
    let mut given_up = Vec::new();
    let mut placed = Vec::new();
    let mut released = Vec::new();
    for s in &sensors {
        let serial = s["serial"].as_str().unwrap_or("?");
        let pose = &s["pose"];
        match pose["state"].as_str() {
            Some("moved") if pose["unplaced"].as_bool() == Some(true) => given_up.push(format!(
                "sensor {serial} moved, and 3 minutes of controller motion in its view brought no new position for it, so it stays out of tracking: {}move the controllers around in front of it. If that does not place it, {}",
                pose["retry_ns"].as_u64().map_or(String::new(), |retry| format!(
                    "it tries again in {} s; then ",
                    retry.saturating_sub(shm::now_ns()).div_ceil(1_000_000_000)
                )),
                track::repose::REDO_SENSORS
            )),
            Some("moved") => match pose["retry_ns"].as_u64() {
                Some(retry) => given_up.push(format!(
                    "sensor {serial} moved and stays out of tracking: no controller moved in its view for a while, so it tries again to place itself in {} s. Then move the controllers where it sees them",
                    retry.saturating_sub(shm::now_ns()).div_ceil(1_000_000_000)
                )),
                None => moved.push(serial),
            },
            Some("given_up") => {
                let cause =
                    serde_json::from_value(pose["cause"].clone()).unwrap_or(GaveUpOn::NoPose);
                given_up.push(format!(
                    "sensor {serial} {}",
                    cause.advice(track::repose::REDO_SENSORS)
                ));
            }
            Some("placed") => placed.push(serial),
            Some("released") => {
                let wait = pose["next_check_ns"]
                    .as_u64()
                    .and_then(|next| next.checked_sub(shm::now_ns()));
                released.push((
                    serial,
                    serde_json::from_value::<LetGo>(pose["cause"].clone())
                        .ok()
                        .map(|cause| cause.advice(wait)),
                ))
            }
            _ => {}
        }
    }
    if status["sensors_unsure"].as_bool() == Some(true) {
        return (false, track::repose::unsure_advice());
    }
    if !given_up.is_empty() {
        return (false, given_up.join("; "));
    }
    if !moved.is_empty() {
        return (
            false,
            format!(
                "{} moved and is being placed again: move the controllers where it sees them",
                moved.join(", ")
            ),
        );
    }
    // a sensor that may be off comes first, then the rest
    let (warned, released): (Vec<_>, Vec<_>) = released
        .into_iter()
        .partition(|(_, advice)| advice.as_ref().is_some_and(|a| a.1));
    let mut parts: Vec<String> = warned
        .iter()
        .map(|(serial, advice)| format!("sensor {serial} {}", advice.as_ref().unwrap().0))
        .collect();
    let others = if warned.is_empty() { "" } else { "other " };
    let ok_count = sensors.len() - warned.len();
    let (noun, verb) = if ok_count == 1 {
        ("sensor", "stands")
    } else {
        ("sensors", "stand")
    };
    parts.push(format!("{ok_count} {others}{noun} {verb} where calibrated"));
    if !placed.is_empty() {
        parts.push(format!(
            "{} placed again since the daemon started",
            placed.join(", ")
        ));
    }
    for (serial, advice) in released {
        let advice = advice.map_or_else(
            || "looked as if it had moved and is used as calibrated again".to_string(),
            |a| a.0,
        );
        parts.push(format!("sensor {serial} {advice}"));
    }
    let detail = parts.join("; ");
    if warned.is_empty() {
        return (true, detail);
    }
    (true, format!("warning: {detail}"))
}

/// SteamVR's files cv1touch uses. Without SteamVR at `runtime` that one line says it all, and
/// it is no fault when the active OpenXR runtime gives the headset instead (`openxr`).
fn steamvr_checks(runtime: &Path, openxr: bool) -> Vec<DoctorCheck> {
    let present = steamvr::steamvr_present(runtime);
    let mut checks = vec![if present {
        ("steamvr_runtime", true, runtime.display().to_string())
    } else if openxr {
        (
            "steamvr_runtime",
            true,
            "not installed, and not needed: headset alignment goes through the OpenXR runtime"
                .into(),
        )
    } else {
        (
            "steamvr_runtime",
            false,
            steamvr::steamvr_not_found(runtime, steamvr::REINSTALL),
        )
    }];
    if present {
        let verify = "have Steam verify SteamVR's files (its Properties, Installed Files)";
        let library = vr::runtime_library();
        checks.push(if library.is_file() {
            (
                "openvr_library",
                true,
                "SteamVR native OpenVR client library".into(),
            )
        } else {
            (
                "openvr_library",
                false,
                format!(
                    "SteamVR's OpenVR library is missing ({}): {verify}",
                    library.display()
                ),
            )
        });
        checks.push(
            match steamvr::check_input_profile(&steamvr::driver_dir(), runtime) {
                Ok(profile) => (
                    "input_profile",
                    true,
                    format!(
                        "{}, made from SteamVR's Oculus Touch profile",
                        profile.display()
                    ),
                ),
                Err(e) => ("input_profile", false, e),
            },
        );
        let models = [true, false].map(rendermodel::steamvr_body_obj);
        checks.push(if models.iter().all(|m| m.is_file()) {
            ("render_models", true, "SteamVR CV1 models".into())
        } else {
            (
                "render_models",
                false,
                format!(
                    "SteamVR's Rift CV1 controller models are missing ({}): {verify}",
                    models[0].parent().unwrap_or(runtime).display()
                ),
            )
        });
    }
    checks
}

/// The extension the active OpenXR runtime lacks to give the headset without SteamVR, None
/// when it has them (Linux); why it cannot be asked. None where there is no OpenXR path.
fn openxr_probe() -> Option<Result<Option<&'static str>, String>> {
    #[cfg(target_os = "linux")]
    {
        Some(cv1touch::openxr::probe().map(|p| {
            if !p.headless {
                Some("XR_MND_headless")
            } else if !p.timespec {
                Some("XR_KHR_convert_timespec_time")
            } else {
                None
            }
        }))
    }
    #[cfg(not(target_os = "linux"))]
    {
        None
    }
}

/// `doctor`'s line on the OpenXR runtime (`openxr_probe`): said when it can be used without
/// SteamVR, and when it cannot while SteamVR is not installed.
fn openxr_check(
    probe: Option<&Result<Option<&'static str>, String>>,
    steamvr_present: bool,
) -> Option<DoctorCheck> {
    match probe? {
        Ok(None) => Some((
            "openxr_runtime",
            true,
            "the active OpenXR runtime runs headless (XR_MND_headless): headset alignment uses it while SteamVR isn't running, and cv1touch monado-offset gives Monado the result".into(),
        )),
        _ if steamvr_present => None,
        Ok(Some(missing)) => Some((
            "openxr_runtime",
            false,
            format!("the active OpenXR runtime lacks {missing}: make Monado the active OpenXR runtime to use the controllers without SteamVR"),
        )),
        Err(e) => Some((
            "openxr_runtime",
            false,
            format!("{e}: to use the controllers without SteamVR, install Monado and make it the active OpenXR runtime"),
        )),
    }
}

/// The files setup makes: (check name, what it is, its path, whether it loaded). Those never
/// made are one "todo" line, as setup has not been run; one that is there but unusable fails.
fn setup_file_checks(
    files: [(&'static str, &'static str, PathBuf, Result<(), String>); 3],
) -> Vec<DoctorCheck> {
    let mut checks = Vec::new();
    let mut missing = Vec::new();
    for (name, what, path, loaded) in files {
        match loaded {
            Ok(()) => checks.push((name, true, path.display().to_string())),
            // only a file known to be absent was never made: a folder that cannot be searched
            // is a failure of its own
            Err(_) if matches!(path.try_exists(), Ok(false)) => missing.push(what),
            Err(e) => checks.push((
                name,
                false,
                format!(
                    "the {what} can't be used ({e}): open Set up… (or run cv1touch setup) to make it again"
                ),
            )),
        }
    }
    if !missing.is_empty() {
        checks.push((
            "setup",
            true,
            format!(
                "todo: not set up yet (no {}): open Set up… (or run cv1touch setup)",
                missing.join(", no ")
            ),
        ));
    }
    checks
}

/// The label a check prints under: FAIL, warning, todo or ok, and its detail without the
/// label's prefix.
fn doctor_label(ok: bool, detail: &str) -> (&'static str, &str) {
    if !ok {
        return ("FAIL", detail);
    }
    for label in ["warning", "todo"] {
        if let Some(rest) = detail
            .strip_prefix(label)
            .and_then(|d| d.strip_prefix(": "))
        {
            return (label, rest);
        }
    }
    ("ok", detail)
}

fn doctor(json: bool) -> i32 {
    let (checks, daemon) = doctor_checks();
    let failed = checks.iter().any(|(_, ok, _)| !ok);
    if json {
        println!("{}", serde_json::to_string_pretty(&serde_json::json!({ "checks": checks.iter().map(|(name, ok, detail)| serde_json::json!({"name": name, "ok": ok, "detail": detail})).collect::<Vec<_>>(), "daemon": daemon })).unwrap());
    } else {
        for line in doctor_lines(&checks) {
            println!("{line}");
        }
    }
    i32::from(failed)
}

/// `doctor`'s text: a line per check, then where to look further when one failed.
fn doctor_lines(checks: &[DoctorCheck]) -> Vec<String> {
    let mut lines: Vec<String> = checks
        .iter()
        .map(|(name, ok, detail)| {
            let (label, detail) = doctor_label(*ok, detail);
            format!("{label} {name}: {detail}")
        })
        .collect();
    if checks.iter().any(|(_, ok, _)| !ok) {
        lines.push(format!("A fix above didn't help? {}", daemon_log_hint()));
        lines.push(
            "To send someone everything they need to see what went wrong: cv1touch report".into(),
        );
    }
    lines
}

/// The daemon's full status for the board, or what to say instead. `alive`: its shared memory
/// shows a fresh heartbeat, so a missing socket means this command looks in the wrong place.
fn board_status(
    generation: u64,
    alive: bool,
    request: impl FnOnce(&str, Duration) -> io::Result<String>,
) -> (Option<serde_json::Value>, Option<String>) {
    let reply = match request("status", Duration::from_millis(200)) {
        Ok(reply) => reply,
        Err(error) => {
            let absent = matches!(
                error.kind(),
                io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
            );
            let error = if alive && absent {
                format!(
                    "cv1touchd is running, but cv1touch can't reach its control socket at {}: run cv1touch as the same user, in the same login session, as cv1touchd",
                    control::socket_path().display()
                )
            } else {
                error.to_string()
            };
            return (None, Some(error));
        }
    };
    let complete = reply
        .strip_prefix("ok ")
        .and_then(|reply| serde_json::from_str::<serde_json::Value>(reply).ok())
        .filter(|v| v["generation"].as_u64() == Some(generation));
    (complete, None)
}

/// The sensors the board shows and its note about them. Without the daemon's status they are
/// the shared memory's prefix, which holds at most eight: only a full one may leave some out.
fn board_sensors(
    complete: Option<&serde_json::Value>,
    unavailable: Option<&str>,
    prefix: impl FnOnce() -> Vec<shm::SensorStatus>,
) -> (Vec<shm::SensorStatus>, String) {
    match complete.map(status::sensors_from_status) {
        Some(Ok(sensors)) => {
            let note = if complete.unwrap()["sensor_total"].as_u64().is_none() {
                "This cv1touchd is older than cv1touch and shows only the first eight sensors."
            } else {
                ""
            };
            (sensors, note.into())
        }
        _ => {
            let sensors = prefix();
            let mut note = unavailable
                .unwrap_or("cv1touchd's status couldn't be read")
                .to_string();
            note.push('.');
            if sensors.len() >= shm::MAX_SENSORS {
                note.push_str(" Only the first eight sensors are shown.");
            }
            (sensors, note)
        }
    }
}

fn push_line(frame: &mut String, line: &str) {
    frame.push('\n');
    frame.push_str(line);
}

/// One board frame drawn over the previous one in place: clearing the screen instead would
/// push a copy of every frame, and of any error on it, into the terminal's scrollback. A line
/// that ends on the terminal's last column leaves the cursor there, so erasing after it would
/// take its last character: the rest of its row is already written.
fn board_frame(text: &str, width: Option<usize>) -> String {
    let mut out = String::from("\x1b[H");
    for line in text.lines() {
        out.push_str(line);
        let len = line.chars().count();
        if !width.is_some_and(|w| len > 0 && len % w == 0) {
            out.push_str("\x1b[K");
        }
        out.push('\n');
    }
    out.push_str("\x1b[J");
    out
}

fn redraw(text: &str) {
    let mut stdout = io::stdout().lock();
    let _ = stdout.write_all(board_frame(text, console::width()).as_bytes());
    let _ = stdout.flush();
}

/// Why the daemon's shared memory can't be opened, with how to start a stopped daemon.
fn shm_open_error(error: &shm::ShmError) -> String {
    match error {
        shm::ShmError::NotRunning => format!("{error}. {START_DAEMON}"),
        _ => error.to_string(),
    }
}

/// What the board shows while the daemon's shared memory can't be opened; it keeps trying.
fn board_waiting(error: &shm::ShmError) -> String {
    match error {
        shm::ShmError::NotRunning => shm_open_error(error),
        _ => format!("waiting for cv1touchd: {error}"),
    }
}

fn status_board(shm_name: &str) -> i32 {
    if let Some(problem) = socket_path_problem(&control::socket_path()) {
        eprintln!("cv1touch: cannot reach cv1touchd: {problem}");
        return 1;
    }
    let mut reader: Option<ShmReader> = None;
    let mut video_rates = status::VideoRateHistory::default();
    let mut stream_sample: Option<(u64, serde_json::Value)> = None;
    let mut stream_note = "sensor_streams: skipped: waiting for video samples".to_string();
    // the sensors whose hot-plug reason stream_note already gives
    let mut stream_explained = std::collections::BTreeSet::new();
    loop {
        let now = shm::now_ns();
        if reader.as_ref().is_none_or(|r| r.stale(now, 500_000_000)) {
            reader = match ShmReader::open(shm_name) {
                Ok(r) => Some(r),
                Err(e) => {
                    redraw(&board_waiting(&e));
                    thread::sleep(Duration::from_millis(500));
                    continue;
                }
            };
        }
        let r = reader.as_ref().unwrap();
        let alive = !r.stale(now, 500_000_000);
        let (complete, unavailable) = board_status(r.generation(), alive, daemon_request);
        if let Some(current) = &complete {
            match &stream_sample {
                Some((then, previous))
                    if now.saturating_sub(*then)
                        >= sensor_streams::SAMPLE_INTERVAL.as_nanos() as u64 =>
                {
                    (stream_note, stream_explained) =
                        sensor_streams::board_note(Some(previous), Some(current));
                    stream_sample = Some((now, current.clone()));
                }
                None => stream_sample = Some((now, current.clone())),
                _ => {}
            }
        } else {
            stream_sample = None;
            stream_note.clear();
            stream_explained.clear();
        }
        let (sensors, sensor_note) =
            board_sensors(complete.as_ref(), unavailable.as_deref(), || {
                r.sensors().unwrap_or_default()
            });
        let rates = video_rates.update(now, r.generation(), &sensors, complete.as_ref());
        let hands = [
            r.hand(HAND_LEFT).unwrap_or_default(),
            r.hand(HAND_RIGHT).unwrap_or_default(),
        ];
        let age = now.saturating_sub(r.heartbeat_ns()) as f64 / 1e9;
        let mut frame = status::render(&hands, &sensors, &rates, age);
        if let Some(note) = complete
            .as_ref()
            .and_then(|v| status::radio_loss_note(v, &hands))
        {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete
            .as_ref()
            .and_then(status::dongle_slot_collision_note)
        {
            push_line(&mut frame, &format!("warning: {note}"));
        }
        if !sensor_note.is_empty() {
            push_line(&mut frame, &sensor_note);
        }
        if let Some(note) = complete.as_ref().and_then(status::video_suspended_note) {
            push_line(&mut frame, &note);
        }
        if !stream_note.is_empty() {
            push_line(&mut frame, &stream_note);
        }
        if let Some(message) = complete
            .as_ref()
            .and_then(|v| v["recording_status"]["message"].as_str())
        {
            if !message.is_empty() {
                push_line(&mut frame, message);
            }
        }
        if let Some(note) = complete
            .as_ref()
            .and_then(|v| status::sensor_hotplug_note(v, &stream_explained))
        {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete
            .as_ref()
            .and_then(|v| status::sensor_stream_health_note(v, &stream_explained))
        {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete.as_ref().and_then(status::scheduling_note) {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete.as_ref().and_then(status::dongle_note) {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete.as_ref().and_then(status::other_headset_note) {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete.as_ref().and_then(status::unmeasured_base_note) {
            push_line(&mut frame, &note);
        }
        if let Some(note) = complete.as_ref().and_then(status::base_pin_note) {
            push_line(&mut frame, &note);
        }
        redraw(&frame);
        thread::sleep(Duration::from_millis(200));
    }
}

fn rec_summary(path: &Path, windows: &[Window]) -> i32 {
    let mut reader = match Reader::open(path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let mut by_type: BTreeMap<u16, u64> = BTreeMap::new();
    let mut frames: BTreeMap<String, (u64, u64, u64, u64)> = BTreeMap::new(); // count, first, last, device poses
    let mut states = Vec::new();
    for rec in reader.by_ref() {
        *by_type.entry(rec.rtype).or_default() += 1;
        match rec.rtype {
            recorder::CONTROLLER_STATE => {
                if let Some((hand, s)) = recorder::decode_state(&rec.payload) {
                    states.push((rec.host_ns, hand, s));
                }
            }
            recorder::FRAME_OBS => {
                if let Some((info, _)) = recorder::decode_frame_obs(&rec.payload) {
                    let serial = cv1touch::engine::cstr_field(&info.serial);
                    let poses = info.devices[..(info.n_devices as usize).min(3)]
                        .iter()
                        .filter(|d| d.pose_valid != 0)
                        .count() as u64;
                    let e = frames
                        .entry(serial)
                        .or_insert((0, rec.host_ns, rec.host_ns, 0));
                    e.0 += 1;
                    e.2 = rec.host_ns;
                    e.3 += poses;
                }
            }
            _ => {}
        }
    }
    if let Some(error) = reader.error() {
        eprintln!("cv1touch: {error}");
        return 1;
    }
    println!("records by type (1 state, 2 raw report, 4 frame obs, 5 sensor info, 6 LED model, 7 raw frame, 8 haptic, 9 inspection identity, 10 engine session, 11 identities retired): {by_type:?}");
    if reader.flight_skipped_records == recorder::UNKNOWN_FLIGHT_SKIPS {
        println!("flight recorder: some reports or commands may be missing from the saved window");
    } else if reader.flight_skipped_records != 0 {
        println!(
            "flight recorder: {} reports or commands skipped in the saved window",
            reader.flight_skipped_records
        );
    }
    for (serial, (n, first, last, poses)) in &frames {
        let span = (*last - *first) as f64 / 1e9;
        println!(
            "sensor {serial}: {n} frames over {span:.1} s = {:.1} frames/s, {poses} device poses",
            *n as f64 / span.max(1e-9)
        );
    }
    let mut all = windows.to_vec();
    if all.is_empty() {
        all.push(Window {
            name: "all".into(),
            start_ns: 0,
            end_ns: u64::MAX,
        });
    }
    for w in &all {
        for (hand, name) in [(HAND_LEFT, "left"), (HAND_RIGHT, "right")] {
            let s = summary::window_stats(&states, hand, w);
            let ms = |v: Option<u64>| {
                v.map_or("n/a".to_string(), |ns| format!("{:.3} ms", ns as f64 / 1e6))
            };
            println!(
                "{:>10} {name:>5}: n={} connected={:.2} position={:.2} receive->publish p50={} p99={}",
                w.name, s.n, s.connected, s.position, ms(s.latency_p50_ns), ms(s.latency_p99_ns)
            );
        }
    }
    for (hand, name) in [(HAND_LEFT, "left"), (HAND_RIGHT, "right")] {
        for (t, delay) in summary::disconnect_delays(&states, hand) {
            println!(
                "{name}: silent from {t} ns (a radio gap or standby), {:.1} ms after its last radio report",
                delay as f64 / 1e6
            );
        }
    }
    0
}

/// Plays `count` short 880 Hz beeps.
fn beeps(count: usize) {
    const RATE: u32 = 48_000;
    let mut samples: Vec<i16> = Vec::new();
    for _ in 0..count {
        for i in 0..(RATE as usize * 12 / 100) {
            let v = (2.0 * std::f64::consts::PI * 880.0 * i as f64 / RATE as f64).sin() * 0.35;
            samples.push((v * i16::MAX as f64) as i16);
        }
        samples.extend(std::iter::repeat_n(0, RATE as usize / 10));
    }
    let data_len = (samples.len() * 2) as u32;
    let mut wav = Vec::with_capacity(44 + data_len as usize);
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&(36 + data_len).to_le_bytes());
    wav.extend_from_slice(b"WAVEfmt ");
    wav.extend_from_slice(&16u32.to_le_bytes());
    wav.extend_from_slice(&1u16.to_le_bytes()); // PCM
    wav.extend_from_slice(&1u16.to_le_bytes()); // mono
    wav.extend_from_slice(&RATE.to_le_bytes());
    wav.extend_from_slice(&(RATE * 2).to_le_bytes());
    wav.extend_from_slice(&2u16.to_le_bytes());
    wav.extend_from_slice(&16u16.to_le_bytes());
    wav.extend_from_slice(b"data");
    wav.extend_from_slice(&data_len.to_le_bytes());
    for s in samples {
        wav.extend_from_slice(&s.to_le_bytes());
    }
    platform::sound::play_wav(&wav);
}

/// From now on an interrupt (Ctrl+C, closing the terminal) sets a flag instead of ending the
/// process, so `calibrate` can stop the recording and restore the daemon's mode however it is left.
fn catch_interrupts() {
    console::catch_interrupts();
}

/// Also when `setup --events` was told to stop, or its input ended.
fn interrupted() -> bool {
    console::interrupted() || events::stopped()
}

/// The next line typed, or with `setup --events` the next command, waiting up to `timeout`.
fn next_line(timeout: Duration) -> Line {
    if events::on() {
        events::next_line(timeout)
    } else {
        console::next_line(timeout)
    }
}

/// Whether `line` read during headset capture ends logging early and keeps the data. At a
/// terminal, any line or closed input ends it; with `setup --events`, only `finish` does
/// (`quit`, `abort` and EOF set `events::stopped()` inside `next_line`), while any other command
/// or blank line is rejected and capture continues.
fn capture_line_stops(line: Line) -> bool {
    match line {
        Line::NotYet => false,
        Line::Closed => !events::on(),
        Line::Typed(_) if !events::on() => true,
        Line::Typed(line) => match events::parse(&line) {
            Ok(events::Command::Finish) => true,
            Ok(_) => {
                events::rejected(&line, "expected finish or quit");
                false
            }
            Err(error) => {
                events::rejected(&line, &error);
                false
            }
        },
    }
}

/// Runs `f`, a command that writes the configuration when `write`, holding the lock setup and the
/// daemon's own calibration writes take, so that none of them reads a file another is replacing.
fn with_config_lock(write: bool, f: impl FnOnce() -> i32) -> i32 {
    if !write {
        return f();
    }
    match config_lock(&state_dir()) {
        Ok(_lock) => f(),
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn config_lock(state: &Path) -> Result<cv1touch::platform::ipc::Lock, String> {
    std::fs::create_dir_all(state).map_err(|e| format!("{}: {e}", state.display()))?;
    control::lock_single_instance(&state.join("setup.lock")).map_err(|e| {
        if e.kind() == io::ErrorKind::WouldBlock {
            "cv1touch setup or another configuration write is running; try again when it finishes"
                .to_string()
        } else {
            format!("{}: {e}", state.join("setup.lock").display())
        }
    })
}

fn commit_fit(interrupted: bool, save: impl FnOnce() -> Result<(), String>) -> Result<(), String> {
    if interrupted {
        return Err("interrupted; fitted configuration was not installed".into());
    }
    save()
}

/// Waits for Enter (or end of input). False when interrupted.
fn wait_enter() -> bool {
    loop {
        if interrupted() {
            return false;
        }
        if console::next_line(Duration::from_millis(200)) != Line::NotYet {
            return !interrupted();
        }
    }
}

/// Enter-paced phases: one beep starts a phase, two end it, three end the whole run.
/// Prints `--window NAME:START_NS:END_NS` arguments for rec-summary.
/// Exit code 130: interrupted.
fn pace(phases: &[String]) -> i32 {
    match pace_windows(phases) {
        Ok(windows) => {
            let flags: Vec<String> = windows
                .iter()
                .map(|(name, start, end)| format!("--window {name}:{start}:{end}"))
                .collect();
            println!("Finished.\n{}", flags.join(" "));
            0
        }
        Err(code) => code,
    }
}

/// Runs the beep-paced phases; the (name, start_ns, end_ns) of each, or the exit code when interrupted.
fn pace_windows(phases: &[String]) -> Result<Vec<(String, u64, u64)>, i32> {
    let mut parsed = Vec::new();
    for p in phases {
        let Some((name, secs)) = p.split_once(':') else {
            usage()
        };
        let Ok(secs) = secs.parse::<f64>() else {
            usage()
        };
        parsed.push((name.to_string(), secs));
    }
    let mut windows = Vec::new();
    for (i, (name, secs)) in parsed.iter().enumerate() {
        print!(
            "{}",
            human_text(&format!(
                "Phase {}/{}: {name} ({secs} s). Press Enter to start...",
                i + 1,
                parsed.len()
            ))
        );
        let _ = io::stdout().flush();
        if !wait_enter() {
            println!();
            return Err(130);
        }
        beeps(1);
        let start = shm::now_ns();
        let end_target = start + (*secs * 1e9) as u64;
        while shm::now_ns() < end_target {
            if interrupted() {
                println!();
                return Err(130);
            }
            print!(
                "\r  logging... {:5.1} s left ",
                (end_target - shm::now_ns()) as f64 / 1e9
            );
            let _ = io::stdout().flush();
            thread::sleep(Duration::from_millis(100));
        }
        let end = shm::now_ns();
        println!("\r  {name} done.                         ");
        beeps(2);
        windows.push((name.clone(), start, end));
    }
    beeps(3);
    Ok(windows)
}

/// The samples taken inside a paced phase: not while the user read the briefing or after the beeps.
fn phase_samples(
    samples: Vec<register::Sample>,
    start_ns: u64,
    end_ns: u64,
) -> Vec<register::Sample> {
    samples
        .into_iter()
        .filter(|s| s.t_ns >= start_ns && s.t_ns <= end_ns)
        .collect()
}

const CALIBRATION_BRIEFING: &str = "\
Calibration capture: 60 s of motion, paced by beeps (press Enter to start).
  Pick up both controllers and wave them slowly through the whole play space, high and low,
  turning your wrists through every orientation as you go. Make sure every sensor sees them, and
  spend time where two sensors see them at once. Keep them moving: no need to hold still.
Wake the controllers (press any button) right before starting.";

fn unix_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

fn absolute(p: &Path) -> PathBuf {
    std::path::absolute(p).unwrap_or_else(|_| p.to_path_buf())
}

/// cv1touch's state directory (platform::dirs): calibration recordings.
fn state_dir() -> PathBuf {
    cv1touch::platform::dirs::get().state
}

fn status_json() -> io::Result<Option<serde_json::Value>> {
    daemon_status(Duration::from_secs(5), DaemonPurpose::Command)
}

fn daemon_status(
    timeout: Duration,
    purpose: DaemonPurpose,
) -> io::Result<Option<serde_json::Value>> {
    let reply = daemon_request_for("status", timeout, purpose)?;
    Ok(reply
        .strip_prefix("ok ")
        .and_then(|json| serde_json::from_str(json).ok()))
}

/// Waits until cv1touchd reports `mode` with every sensor's frame counter advancing.
fn wait_for_mode(mode: &str, timeout: Duration) -> Result<usize, String> {
    let start = Instant::now();
    let mut last: HashMap<String, u64> = HashMap::new();
    while start.elapsed() < timeout {
        if interrupted() {
            return Err("interrupted".into());
        }
        thread::sleep(Duration::from_secs(1));
        let status = match status_json() {
            Err(error) if error.kind() == io::ErrorKind::InvalidInput => {
                return Err(error.to_string())
            }
            result => result.ok().flatten(),
        };
        let Some(v) = status else { continue };
        if v["mode"] != mode {
            continue;
        }
        let frames = status::frame_counters(&v);
        let advancing = !frames.is_empty()
            && frames
                .iter()
                .all(|(k, f)| last.get(k).is_some_and(|p| status::frames_advanced(*p, *f)));
        last = frames;
        if advancing {
            return Ok(last.len());
        }
    }
    Err(format!(
        "cv1touchd did not reach {mode} mode with all sensors active within {} s",
        timeout.as_secs()
    ))
}

fn calibrate_solve(rec: &Path, out: &Path, force: bool) -> i32 {
    calibrate_solve_saved(rec, out, force).map_or_else(|code| code, |_| 0)
}

/// Return the accepted saved output hash for guided completion; preserve expert
/// diagnostics and exit codes through the ordinary wrapper.
fn calibrate_solve_saved(rec: &Path, out: &Path, force: bool) -> Result<String, i32> {
    let cap = match capture::load(rec) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return Err(1);
        }
    };
    let sol = match solve::solve_capture(&cap, &solve::SolveOptions::default()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("cv1touch: calibration failed: {e}");
            return Err(1);
        }
    };
    print!("{}", solve::format_report(&sol));
    if let Ok(previous) = file::load(out) {
        let serials: Vec<String> = sol.sensors.iter().map(|s| s.serial.clone()).collect();
        let missing = file::missing_from(&previous, &serials);
        if !missing.is_empty() && !force {
            let (noun, verb, pron) = if missing.len() == 1 {
                ("sensor", "is", "it")
            } else {
                ("sensors", "are", "them")
            };
            eprintln!(
                "cv1touch: not installing: {noun} {} {verb} in the current calibration but not in this capture (not open?). \
                 Re-run with every sensor active, or add --force to drop {pron}",
                missing.join(", ")
            );
            return Err(1);
        }
    }
    if let Err(e) = solve::check(&sol, &solve::Acceptance::default()) {
        if !force {
            eprintln!(
                "cv1touch: not installing: {e} (re-run, or calibrate solve {} --force)",
                rec.display()
            );
            return Err(1);
        }
        eprintln!("cv1touch: warning: {e}");
    }
    if interrupted() {
        eprintln!("cv1touch: interrupted: not installing");
        return Err(130);
    }
    let f = file::CalibrationFile::from_solution(
        &sol,
        &absolute(rec).display().to_string(),
        unix_now(),
    );
    match file::save_with_fingerprint(out, &f) {
        Ok((backup, fingerprint)) => {
            if let Some(b) = backup {
                println!("previous calibration kept as {}", b.display());
            }
            println!("installed {}", out.display());
            if absolute(out) == absolute(&file::default_path()) {
                let min_segs = cv1touch::calib::motion::MotionParams::default().min_segments;
                let max_ba = cv1touch::track::tracker::Params::default().max_accel_bias_cold;
                let verified: Vec<(String, nalgebra::Vector3<f64>)> = sol
                    .gravity
                    .devices
                    .iter()
                    .filter(|d| {
                        d.segments >= min_segs
                            && d.accel_bias.iter().all(|v| v.is_finite())
                            && d.accel_bias.norm() <= max_ba
                    })
                    .filter_map(|d| {
                        let hand = cv1touch::track::pipeline::device_hand(d.device)?;
                        let leds = cap.leds.get(&d.device)?;
                        Some((cv1touch::track::biases::key(hand, leds), d.accel_bias))
                    })
                    .collect();
                if let Err(e) = cv1touch::track::biases::save_verified_accel(
                    &cv1touch::track::biases::default_path(),
                    &verified,
                    f.created_unix_s,
                ) {
                    eprintln!("cv1touch: warning: verified IMU biases not saved: {e}");
                }
            }
            Ok(fingerprint)
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            Err(1)
        }
    }
}

/// Back to tracking: the calibration at `out` if there is one, else provisional placement.
fn restore_mode(out: &Path) -> i32 {
    if file::load(out).is_ok() {
        if send_path(control::calibration_load_line(&absolute(out))) == 0 {
            return 0;
        }
        eprintln!("cv1touch: calibration reload failed; attempting provisional tracking recovery");
        send("calibration provisional");
        1
    } else {
        send("calibration provisional")
    }
}

fn calibrate(out: &Path) -> i32 {
    if let Err(error) = recording_preflight() {
        eprintln!("cv1touch: {error}");
        return 1;
    }
    let _lock = match config_lock(&state_dir()) {
        Ok(lock) => lock,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    catch_interrupts();
    println!("{CALIBRATION_BRIEFING}\n");
    if send("calibration capture") != 0 {
        return 1;
    }
    match wait_for_mode("capture", Duration::from_secs(30)) {
        Ok(n) => println!("{n} sensors active in capture mode."),
        Err(e) => {
            eprintln!("cv1touch: {e}");
            restore_mode(out);
            return 1;
        }
    }
    let dir = state_dir();
    if let Err(e) = std::fs::create_dir_all(&dir) {
        eprintln!("cv1touch: {}: {e}", dir.display());
        restore_mode(out);
        return 1;
    }
    let rec = dir.join(format!("calib-{}.rec", unix_now()));
    let mut guard = match start_recording(&rec, false) {
        Ok(guard) => guard,
        Err(error) => {
            eprintln!("cv1touch: {error}");
            restore_mode(out);
            return 1;
        }
    };
    let paced = pace(&["wave:60".to_string()]);
    if let Err(error) = guard.finish() {
        eprintln!("cv1touch: {error}");
        restore_mode(out);
        return 1;
    }
    if paced != 0 {
        eprintln!(
            "cv1touch: calibration interrupted (log kept at {})",
            rec.display()
        );
        restore_mode(out);
        return paced;
    }
    println!("Solving {} ...", rec.display());
    let code = calibrate_solve(&rec, out, false);
    restore_mode(out);
    code
}

/// Fits each controller's LED model (from a recording) onto the SteamVR CV1 render model.
fn fit_render(rec: Option<&Path>) -> i32 {
    let rec = match rec.map(Path::to_path_buf).or_else(newest_recording) {
        Some(r) => r,
        None => {
            eprintln!(
                "cv1touch: no tracking log given and none in {}",
                state_dir().display()
            );
            return 1;
        }
    };
    let cap = match capture::load(&rec) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let mut meshes = Vec::new();
    for left in [true, false] {
        let obj = rendermodel::steamvr_body_obj(left);
        match std::fs::read_to_string(&obj)
            .map_err(|e| format!("{}: {e}", obj.display()))
            .and_then(|t| rendermodel::parse_obj(&t))
        {
            Ok(m) => meshes.push(m),
            Err(e) => {
                eprintln!("cv1touch: {e}");
                return 1;
            }
        }
    }
    let (ll, lr) = (
        cap.leds.get(&calib::DEVICE_LEFT),
        cap.leds.get(&calib::DEVICE_RIGHT),
    );
    let fits: Vec<(&str, usize, rendermodel::Fit, Option<rendermodel::Fit>)> = match (ll, lr) {
        // both hands: fitted together, mirror-consistent (see `rendermodel::fit_mirrored`)
        (Some(l), Some(r)) => {
            let (fl, fr) = rendermodel::fit_mirrored(l, r, &meshes[0], &meshes[1]);
            vec![
                ("left", l.len(), fl, Some(rendermodel::fit(l, &meshes[0]))),
                ("right", r.len(), fr, Some(rendermodel::fit(r, &meshes[1]))),
            ]
        }
        _ => [(ll, "left", 0usize), (lr, "right", 1)]
            .into_iter()
            .filter_map(|(leds, hand, k)| {
                leds.map(|l| (hand, l.len(), rendermodel::fit(l, &meshes[k]), None))
            })
            .collect(),
    };
    let mut hands = Vec::new();
    for (hand, n, f, alone) in fits {
        let moved = alone.map_or(String::new(), |a| {
            let d = a.render_from_model.inverse() * f.render_from_model;
            format!(" (fitted alone over {} LEDs: {:.2} mm rms; this placement differs from that by {:.1} mm, {:.2} deg)", a.used, a.rms_m * 1e3, d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees())
        });
        let mut left_out = Vec::new();
        if n - f.used - f.gaps > 0 {
            left_out.push(format!(
                "{} under no window the mesh models (faces that do not face them)",
                n - f.used - f.gaps
            ));
        }
        if f.gaps > 0 {
            left_out.push(format!("{} through no face (a gap in the mesh)", f.gaps));
        }
        let left_out = if left_out.is_empty() {
            String::new()
        } else {
            format!(" ({} left out: {})", n - f.used, left_out.join(", "))
        };
        println!(
            "{hand}: {} of {n} LEDs under windows the mesh models, {:.1} mm under them; off that depth rms {:.2} mm, max {:.2} mm{moved}{left_out}",
            f.used,
            f.depth_m * 1e3,
            f.rms_m * 1e3,
            f.max_m * 1e3
        );
        if f.used < 6 {
            eprintln!("cv1touch: too few of the {hand} LEDs sit under windows the mesh models to place it; nothing installed");
            return 1;
        }
        hands.push(align::RenderOffset {
            hand: hand.into(),
            identity: None,
            model_from_render: align::PoseEntry::from_iso(&f.render_from_model.inverse()),
            rms_mm: f.rms_m * 1e3,
            leds: f.used,
            partner: None,
        });
    }
    for (leds, hand) in [(ll, "left"), (lr, "right")] {
        if leds.is_none() {
            eprintln!(
                "cv1touch: {} has no LED model for the {hand} controller",
                rec.display()
            );
        }
    }
    if hands.is_empty() {
        return 1;
    }
    let factory_dir = track::factory::openhmd_config_dir();
    let rec_ids: [Option<String>; 2] = [
        ll.and_then(|leds| track::factory::identity(&factory_dir, leds)),
        lr.and_then(|leds| track::factory::identity(&factory_dir, leds)),
    ];
    let mut file =
        align::load_render(&align::render_path()).unwrap_or_else(|_| align::RenderOffsets {
            format: align::RENDER_FORMAT.into(),
            version: align::VERSION,
            created_unix_s: unix_now(),
            source: absolute(&rec).display().to_string(),
            hands: Vec::new(),
        });
    file.created_unix_s = unix_now();
    file.source = absolute(&rec).display().to_string();
    for mut entry in hands {
        let idx = if entry.hand == "left" { 0 } else { 1 };
        entry.identity = rec_ids[idx].clone();
        file.upsert(entry);
    }
    match commit_fit(interrupted(), || {
        align::save(&align::render_path(), &file).map(|_| ())
    }) {
        Ok(()) => println!("installed {}", align::render_path().display()),
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    }
    send("alignment reload")
}

fn newest_recording() -> Option<PathBuf> {
    std::fs::read_dir(state_dir())
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "rec"))
        .max_by_key(|p| p.metadata().and_then(|m| m.modified()).ok())
}

/// `monado-offset`: gives Monado the headset alignment made through OpenXR.
fn monado_offset() -> i32 {
    match monado_follow() {
        Ok(Some(line)) => {
            println!("{line}");
            0
        }
        Ok(None) => {
            eprintln!("cv1touch: {MONADO_STEAMVR_ALIGNMENT}");
            1
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

const MONADO_STEAMVR_ALIGNMENT: &str = "the headset alignment was made through SteamVR, which places the controllers itself; to use them with Monado, run cv1touch setup while Monado runs and SteamVR does not";

/// Gives Monado the saved headset alignment when it was made through OpenXR; the line saying
/// so, or None for an alignment made through SteamVR.
fn monado_follow() -> Result<Option<String>, String> {
    let reg = align::load_registration(&align::registration_path())?;
    if !reg.through_openxr() {
        return Ok(None);
    }
    #[cfg(target_os = "linux")]
    {
        cv1touch::monado::apply(&reg.lighthouse_from_world.iso())?;
        Ok(Some(format!(
            "Monado's {} tracking origin now follows the headset alignment",
            cv1touch::monado::ORIGIN
        )))
    }
    #[cfg(not(target_os = "linux"))]
    {
        Err("Monado runs on Linux only".into())
    }
}

fn vr_devices() -> i32 {
    if vr::runtime() == Ok(vr::Runtime::OpenXr) {
        return openxr_devices();
    }
    let c = match vr::Client::connect() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let poses = c.raw_poses();
    for d in c.devices() {
        let p = poses[d.index as usize].map_or("no pose".to_string(), |t| {
            format!(
                "({:+.3}, {:+.3}, {:+.3})",
                t.translation.vector.x, t.translation.vector.y, t.translation.vector.z
            )
        });
        let universe = c
            .uint64_property(d.index, vr::PROP_CURRENT_UNIVERSE_ID)
            .unwrap_or(0);
        let battery = c
            .battery(d.index)
            .map_or(String::new(), |b| format!(" battery {:.0}%", b * 100.0));
        println!(
            "{:2} class {} {:10} {:14} {:28} {:24} universe {universe} raw {p}{battery}",
            d.index, d.class, d.tracking_system, d.controller_type, d.serial, d.model
        );
    }
    0
}

/// `vr-devices` through OpenXR: the runtime and its headset.
fn openxr_devices() -> i32 {
    let c = match vr::connect_runtime(vr::Runtime::OpenXr) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    println!("OpenXR runtime: {}", c.name());
    let poses = c.raw_poses();
    for d in c.devices() {
        let p =
            poses
                .get(d.index as usize)
                .copied()
                .flatten()
                .map_or("not tracked".to_string(), |t| {
                    let v = t.translation.vector;
                    format!("({:+.3}, {:+.3}, {:+.3})", v.x, v.y, v.z)
                });
        println!(
            "{:2} headset {:28} universe {} stage {p}",
            d.index,
            d.serial,
            c.universe(&d).unwrap_or(0)
        );
    }
    0
}

const REGISTER_BRIEFING: &str = "\
Quick Lighthouse registration: about 60 s, paced by beeps (press Enter to start).
  Hold one Touch controller pressed firmly against the left Index controller, in one hand or
  both, so they move as one. Move the pair slowly through the play space, and keep turning it:
  roll, pitch and yaw your wrist through as many orientations as you can. Keep both controllers
  where the sensors and the base stations can see them. Slow and steady beats fast.";

/// cv1touchd's shared memory, by the name its status gives (older daemons: the default).
fn touch_reader() -> Result<ShmReader, String> {
    let status = status_json()
        .map_err(|e| e.to_string())?
        .ok_or("cannot read cv1touchd status")?;
    let name = status["shm"].as_str().unwrap_or(shm::DEFAULT_NAME);
    let reader = ShmReader::open(name).map_err(|e| format!("cannot read controller poses: {e}"))?;
    if status["generation"].as_u64() != Some(reader.generation()) {
        return Err("cv1touchd restarted; no logging started".into());
    }
    Ok(reader)
}

/// A Touch pose worth pairing: awake, with an optical fix in the last 100 ms, carried to `now`.
fn touch_sample(st: &shm::ControllerState, now: u64) -> Option<nalgebra::Isometry3<f64>> {
    let want = cv1touch::ffi::CV1T_FLAG_CONNECTED | cv1touch::ffi::CV1T_FLAG_POSITION;
    (st.flags & want == want && now.saturating_sub(st.last_position_fix_host_ns) <= 100_000_000)
        .then(|| register::extrapolate(st, now))
}

fn register_cmd(check_only: bool, force: bool) -> i32 {
    catch_interrupts();
    let status = match status_json() {
        Ok(status) => status,
        Err(error) => {
            eprintln!("{}", cannot_reach(&control::socket_path(), &error));
            return 1;
        }
    };
    if status
        .and_then(|v| v["mode"].as_str().map(str::to_string))
        .as_deref()
        != Some("calibrated")
    {
        eprintln!("{NOT_CALIBRATED}");
        return 1;
    }
    let saved = if check_only {
        match align::load_registration(&align::registration_path()) {
            Ok(r) => Some(r),
            Err(e) => {
                eprintln!("cv1touch: {e}");
                return 1;
            }
        }
    } else {
        None
    };
    let client = match vr::Client::connect() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let devices = client.devices();
    let Some(reference) = vr::find_reference(&devices).cloned() else {
        eprintln!(
            "cv1touch: no Lighthouse-tracked Index controller: turn on the left Index controller"
        );
        return 1;
    };
    let universe = client
        .uint64_property(reference.index, vr::PROP_CURRENT_UNIVERSE_ID)
        .unwrap_or(0);
    let reader = match shm::ShmReader::open(shm::DEFAULT_NAME) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    println!(
        "reference: Index controller {} (device {}, universe {universe})\n",
        reference.serial, reference.index
    );
    println!("{REGISTER_BRIEFING}\n");
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let sampler = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            let mut out: Vec<register::Sample> = Vec::new();
            while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                let now = shm::now_ns();
                if let Some(Some(lh)) = client.raw_poses().get(reference.index as usize).copied() {
                    let touch =
                        [0, 1].map(|h| reader.hand(h).and_then(|st| touch_sample(&st, now)));
                    out.push(register::Sample {
                        t_ns: now,
                        reference: lh,
                        touch,
                    });
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            out
        })
    };
    let paced = pace_windows(&[if check_only { "check:20" } else { "move:60" }.to_string()]);
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let samples = sampler.join().unwrap_or_default();
    let (start, end) = match paced {
        Ok(w) => (w[0].1, w[0].2),
        Err(code) => return code,
    };
    let samples = phase_samples(samples, start, end);
    let session = state_dir().join(format!("register-{}.json", unix_now()));
    match register::save_session(&session, &reference.serial, universe, &samples) {
        Ok(()) => println!(
            "samples kept in {} (cv1touch register --solve FILE re-solves them)",
            session.display()
        ),
        Err(e) => eprintln!("cv1touch: {e}"),
    }
    register_solve(&samples, &reference.serial, universe, saved.as_ref(), force)
}

fn register_solve_file(path: &Path, force: bool) -> i32 {
    match register::load_session(path) {
        Ok((reference, universe, samples)) => {
            register_solve(&samples, &reference, universe, None, force)
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Picks the held Touch, lines its stream up with the reference's, then checks against `saved` or
/// solves and installs.
fn register_solve(
    samples: &[register::Sample],
    reference: &str,
    universe: u64,
    saved: Option<&align::Registration>,
    force: bool,
) -> i32 {
    let Some((hand, corr)) = register::pick_touch(samples) else {
        eprintln!("cv1touch: neither Touch moved with the Index controller (were they held together and tracked?)");
        return 1;
    };
    let name = ["left", "right"][hand];
    let mut steps: Vec<u64> = samples
        .windows(2)
        .map(|w| w[1].t_ns.saturating_sub(w[0].t_ns))
        .collect();
    steps.sort_unstable();
    let step_ms = steps.get(steps.len() / 2).copied().unwrap_or(0) as f64 * 1e-6;
    let (shift, lag_corr) = register::estimate_lag(samples, hand, 20);
    let pairs = register::shifted_pairs(samples, hand, shift);
    println!(
        "{} samples; the {name} Touch moved with the reference (correlation {corr:.2}); its stream lags the reference by {:.0} ms (correlation {lag_corr:.2}); {} paired",
        samples.len(),
        shift as f64 * step_ms,
        pairs.len()
    );
    if let Some(saved) = saved {
        let (_, pos, rot) = register::check(&pairs, &saved.lighthouse_from_world.iso());
        println!("registration check: held-offset spread {:.1} mm, {:.2} deg (the hold's slip plus registration error)", pos * 1e3, rot);
        return 0;
    }
    let sol = match register::solve(&pairs, &register::Options::default()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("cv1touch: registration failed: {e}");
            return 1;
        }
    };
    println!(
        "{} pairs, {} inliers; residual {:.1} mm, {:.2} deg rms; axis ratio {:.2}",
        sol.pairs,
        sol.inliers,
        sol.pos_rms_m * 1e3,
        sol.rot_rms_deg,
        sol.axis_ratio
    );
    let y = sol.reference_from_touch.translation.vector;
    println!(
        "held offset: Touch origin at ({:+.1}, {:+.1}, {:+.1}) mm in the Index frame",
        y.x * 1e3,
        y.y * 1e3,
        y.z * 1e3
    );
    if (sol.pos_rms_m > 0.010 || sol.inliers * 10 < sol.pairs * 8) && !force {
        eprintln!("cv1touch: not installing: residual over 10 mm rms or under 80% inliers (hold firmer and move slower, or --force)");
        return 1;
    }
    let file = align::Registration {
        format: align::REGISTRATION_FORMAT.into(),
        version: align::VERSION,
        created_unix_s: unix_now(),
        lighthouse_from_world: align::PoseEntry::from_iso(&sol.lighthouse_from_world),
        universe_id: universe,
        touch: name.into(),
        reference: reference.to_string(),
        // an Index controller (`vr::find_reference`)
        reference_system: "lighthouse".into(),
        pairs: sol.pairs,
        pos_rms_mm: sol.pos_rms_m * 1e3,
        rot_rms_deg: sol.rot_rms_deg,
        stations: vr::Client::connect()
            .map(|c| c.stations())
            .unwrap_or_default()
            .iter()
            .map(|(serial, p)| align::StationPose {
                serial: serial.clone(),
                pose: align::PoseEntry::from_iso(p),
            })
            .collect(),
        play_area: mean_position(pairs.iter().map(|p| &p.0)),
        tracking_base: None,
        measured: Vec::new(),
    };
    match align::save(&align::registration_path(), &file) {
        Ok(backup) => {
            if let Some(b) = backup {
                println!("previous registration kept as {}", b.display());
            }
            println!("installed {}", align::registration_path().display());
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    }
    send("alignment reload")
}

fn vr_pulse(index: &str, ms: &str) -> i32 {
    let (Ok(index), Ok(ms)) = (index.parse::<u32>(), ms.parse::<u32>()) else {
        usage()
    };
    match vr::Client::connect() {
        Ok(c) => {
            // legacy pulses are at most ~4 ms each: repeat them for the requested length
            let until = Instant::now() + Duration::from_millis(ms as u64);
            while Instant::now() < until {
                c.haptic_pulse(index, 3999);
                thread::sleep(Duration::from_millis(5));
            }
            0
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn vrserver_running() -> Result<bool, String> {
    platform::process::running("vrserver")
        .map_err(|e| format!("cannot check SteamVR processes: {e}"))
}

/// A read-only installer preflight, also used before changing driver registration.
fn steamvr_stopped() -> i32 {
    match vrserver_running() {
        Ok(false) => 0,
        Ok(true) => {
            eprintln!("cv1touch: quit SteamVR first, then try again. No drivers were changed.");
            1
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Whether the registered driver package is cv1touch's own, unchanged.
fn steamvr_owned(legacy: Option<(&Path, &Path)>) -> Result<(), String> {
    let assets = steamvr::driver_assets().ok();
    let legacy = legacy.or_else(|| {
        assets
            .as_ref()
            .map(|(so, manifest)| (so.as_path(), manifest.as_path()))
    });
    steamvr::check_driver(&steamvr::driver_dir(), legacy)
}

fn derive_for_check(install_script: bool) -> Result<steamvr::DriverResources, String> {
    #[cfg(not(windows))]
    if install_script {
        return steamvr::derive_resources_for_install_script(&steamvr::runtime_root());
    }
    #[cfg(windows)]
    let _ = install_script;
    steamvr::derive_resources(&steamvr::runtime_root())
}

/// What `steamvr install` needs before it changes anything: a package it may replace, and
/// SteamVR's Oculus Touch profile to make the driver's own from. `install_script` is
/// `scripts/install.py`'s preflight, which has not installed cv1touch yet.
fn steamvr_check(legacy: Option<(&Path, &Path)>, install_script: bool) -> i32 {
    match steamvr_owned(legacy).and_then(|()| derive_for_check(install_script).map(drop)) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn steamvr_install(legacy: Option<(&Path, &Path)>) -> i32 {
    match vrserver_running() {
        Ok(false) => {}
        Ok(true) => {
            eprintln!(
                "cv1touch: quit SteamVR first (it rewrites steamvr.vrsettings when it exits)"
            );
            return 1;
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    }
    if let Err(e) = steamvr::validate_settings(&steamvr::vrsettings_path()) {
        eprintln!("cv1touch: {e}");
        return 1;
    }
    let runtime = steamvr::runtime_root();
    if !steamvr::steamvr_present(&runtime) {
        eprintln!(
            "cv1touch: {}",
            steamvr::steamvr_not_found(&runtime, steamvr::REINSTALL)
        );
        return 1;
    }
    let (so, manifest) = match steamvr::driver_assets() {
        Ok(paths) => paths,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let resources = match steamvr::derive_resources(&runtime) {
        Ok(resources) => resources,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let dir = steamvr::driver_dir();
    let was_registered = match steamvr::driver_registered(&dir) {
        Ok(value) => value,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    if let Err(e) = steamvr::assemble_with_legacy(
        &so,
        &manifest,
        &resources,
        &dir,
        legacy.or(Some((&so, &manifest))),
    ) {
        eprintln!("cv1touch: {e}");
        return 1;
    }
    println!("driver files in {}", dir.display());
    match Command::new(steamvr::vrpathreg())
        .arg("adddriver")
        .arg(&dir)
        .status()
    {
        Ok(s) if s.success() => println!("registered with vrpathreg"),
        Ok(s) => {
            eprintln!("cv1touch: vrpathreg adddriver failed: {s}");
            return 1;
        }
        Err(e) => {
            eprintln!("cv1touch: {}: {e}", steamvr::vrpathreg().display());
            return 1;
        }
    }
    match steamvr::enable_multiple_drivers(&steamvr::vrsettings_path()) {
        Ok(Some(b)) => println!(
            "activateMultipleDrivers enabled (previous settings kept as {})",
            b.display()
        ),
        Ok(None) => println!("activateMultipleDrivers already enabled"),
        Err(e) => {
            eprintln!("cv1touch: {e}");
            if !was_registered {
                match Command::new(steamvr::vrpathreg()).arg("removedriver").arg(&dir).status() {
                    Ok(s) if s.success() => { eprintln!("cv1touch: rolled back new driver registration"); },
                    result => eprintln!("cv1touch: registration rollback failed ({result:?}); run cv1touch steamvr uninstall after repairing SteamVR"),
                }
            }
            return 1;
        }
    }
    println!("start SteamVR: the CV1 Touch controllers appear as soon as cv1touchd runs");
    0
}

fn steamvr_uninstall() -> i32 {
    // its settings, which hold cv1touch's base-station pin, are rewritten when it quits
    if steamvr_stopped() != 0 {
        return 1;
    }
    if let Err(e) = steamvr_owned(None) {
        eprintln!("cv1touch: {e}");
        return 1;
    }
    match Command::new(steamvr::vrpathreg())
        .arg("removedriver")
        .arg(steamvr::driver_dir())
        .status()
    {
        Ok(s) if s.success() => {
            if let Err(e) = steamvr::remove_owned_driver(&steamvr::driver_dir()) {
                eprintln!("cv1touch: unregistered, but {e}");
                return 1;
            }
            println!(
                "unregistered and removed {} (activateMultipleDrivers left as is)",
                steamvr::driver_dir().display()
            );
            match steamvr::remove_own_pin(&steamvr::vrsettings_path()) {
                Ok(true) => println!("removed cv1touch's base-station pin: SteamVR chooses the base station it starts from again"),
                Ok(false) => {}
                Err(e) => {
                    eprintln!("cv1touch: unregistered, but cv1touch's base-station pin is still in SteamVR's settings: {e}");
                    return 1;
                }
            }
            0
        }
        Ok(s) => {
            eprintln!("cv1touch: vrpathreg removedriver failed: {s}");
            1
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

const EVAL_BRIEFING: &str = "\
Accuracy and latency capture: 80 s against Lighthouse truth, paced by beeps (press Enter to start each phase).
  Keep the Touch fixed to the left Index controller (the jig) the whole time.
  still (10 s): set the pair down where the sensors and base stations see it; hands off.
  move  (60 s): move the pair through the play space like you would in a game: reach, swing,
                turn your wrist, fast and slow, high and low.
  still (10 s): set it down again, hands off.";

fn paced_truth_file(
    reference: String,
    universe_id: u64,
    windows: Vec<(String, u64, u64)>,
    sampled: TruthSampler,
    tracking_bases: BTreeMap<String, String>,
) -> eval::TruthFile {
    let tracking_systems = sampled.systems.clone();
    let (samples, others) = sampled.into_paced_tracks(&reference);
    eval::TruthFile {
        format: eval::TRUTH_FORMAT.into(),
        version: 1,
        reference,
        universe_id,
        windows,
        samples,
        others,
        tracking_bases,
        tracking_systems,
    }
}

fn truth_stations(tf: &eval::TruthFile) -> align::Stations {
    tf.others
        .iter()
        .filter(|o| o.kind == "base")
        .filter_map(|o| {
            let samples = eval::truth_samples(&o.samples);
            Some((o.serial.clone(), samples.get(samples.len() / 2)?.pose))
        })
        .collect()
}

fn eval_capture() -> i32 {
    let status = match recording_preflight() {
        Ok(status) => Some(status),
        Err(error) => {
            eprintln!("cv1touch: {error}");
            return 1;
        }
    };
    catch_interrupts();
    if status.as_ref().and_then(|v| v["mode"].as_str()) != Some("calibrated") {
        eprintln!("{NOT_CALIBRATED}");
        return 1;
    }
    let client = match vr::Client::connect() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let devices = client.devices();
    let Some(reference) = vr::find_reference(&devices).cloned() else {
        eprintln!(
            "cv1touch: no Lighthouse-tracked Index controller: turn on the left Index controller"
        );
        return 1;
    };
    let universe = client
        .uint64_property(reference.index, vr::PROP_CURRENT_UNIVERSE_ID)
        .unwrap_or(0);
    let base = state_dir().join(format!("eval-{}", unix_now()));
    let rec = base.with_extension("rec");
    if let Err(e) = std::fs::create_dir_all(state_dir()) {
        eprintln!("cv1touch: {e}");
        return 1;
    }
    println!(
        "reference: Index controller {} (device {})\n\n{EVAL_BRIEFING}\n",
        reference.serial, reference.index
    );
    let mut guard = match start_recording(&rec, false) {
        Ok(guard) => guard,
        Err(error) => {
            eprintln!("cv1touch: {error}");
            return 1;
        }
    };
    let bases = cv1touch::steamvr_log::Span::begin(&cv1touch::steamvr_log::server_log());
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let sampler = {
        let stop = stop.clone();
        let serial = reference.serial.clone();
        std::thread::spawn(move || {
            let mut sampled = TruthSampler::new(devices);
            sampled
                .tracks
                .insert(serial.clone(), Vec::with_capacity(60_000));
            while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                sampled.poll(&client);
                std::thread::sleep(Duration::from_millis(2));
            }
            sampled.finish(|i| client.device(i))
        })
    };
    let paced = pace_windows(&[
        "still:10".to_string(),
        "move:60".to_string(),
        "still:10".to_string(),
    ]);
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let sampled = sampler.join().unwrap_or_default();
    let tracking_bases = bases.finish();
    if let Err(error) = guard.finish() {
        eprintln!("cv1touch: {error}");
        return 1;
    }
    let windows = match paced {
        Ok(w) => w,
        Err(code) => {
            eprintln!("cv1touch: interrupted (log kept at {})", rec.display());
            return code;
        }
    };
    let file = paced_truth_file(
        reference.serial.clone(),
        universe,
        windows,
        sampled,
        tracking_bases,
    );
    let truth_path = base.with_extension("truth.json");
    if let Err(e) = std::fs::write(
        &truth_path,
        serde_json::to_string(&file).unwrap_or_default(),
    ) {
        eprintln!("cv1touch: {}: {e}", truth_path.display());
        return 1;
    }
    println!(
        "recording {}\ntruth {} ({} samples)\n",
        rec.display(),
        truth_path.display(),
        file.samples.len()
    );
    eval_cmd(&base)
}

#[derive(Clone, serde::Deserialize, serde::Serialize)]
struct RawInput {
    #[serde(default)]
    buttons: Option<u32>,
    identity: String,
    connected: bool,
    received_host_ns: u64,
    trigger: f32,
    grip: f32,
    stick: [f32; 2],
}

#[derive(serde::Deserialize)]
struct RawInputs {
    hands: [RawInput; 2],
}

fn parse_raw_inputs(reply: &str) -> Result<RawInputs, String> {
    let json = reply
        .strip_prefix("ok ")
        .ok_or_else(|| format!("cannot read raw inputs: {reply}"))?;
    let inputs: RawInputs = serde_json::from_str(json)
        .map_err(|e| format!("invalid raw input reply (axes must be finite numbers): {e}"))?;
    if inputs.hands.iter().any(|hand| {
        [hand.trigger, hand.grip, hand.stick[0], hand.stick[1]]
            .iter()
            .any(|v| !v.is_finite())
    }) {
        return Err("raw inputs contain nonfinite axes".into());
    }
    Ok(inputs)
}

fn raw_inputs() -> Result<RawInputs, String> {
    daemon_request("inputs", Duration::from_secs(1))
        .map_err(|e| format!("cannot read raw inputs from cv1touchd: {e}"))
        .and_then(|reply| parse_raw_inputs(&reply))
}

fn raw_inputs_json() -> i32 {
    let result = (|| -> Result<String, String> {
        let reply = daemon_request("inputs", Duration::from_secs(5)).map_err(|e| e.to_string())?;
        parse_raw_inputs(&reply)?;
        let value: serde_json::Value =
            serde_json::from_str(reply.strip_prefix("ok ").ok_or("invalid raw input reply")?)
                .map_err(|e| e.to_string())?;
        serde_json::to_string_pretty(&value).map_err(|e| e.to_string())
    })();
    match result {
        Ok(json) => {
            println!("{json}");
            0
        }
        Err(error) => {
            eprintln!("cv1touch: {error}");
            1
        }
    }
}

fn input_identities_match(inputs: &RawInputs, identities: &[String; 2]) -> Result<(), String> {
    for (hand, expected) in inputs.hands.iter().zip(identities) {
        if hand.identity.len() != 32
            || !hand
                .identity
                .bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
        {
            return Err(
                "controller identity is unavailable; wake both controllers and retry".into(),
            );
        }
        if &hand.identity != expected {
            return Err(
                "a physical controller changed during calibration; no calibration was saved".into(),
            );
        }
    }
    Ok(())
}

fn input_identity_matches(inputs: &RawInputs, hand: usize, expected: &str) -> Result<(), String> {
    let sample = &inputs.hands[hand];
    if sample.identity.len() != 32
        || !sample
            .identity
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    {
        return Err(format!(
            "{} controller identity is unavailable; wake it and retry",
            ["left", "right"][hand]
        ));
    }
    if sample.identity != expected {
        return Err(
            "a physical controller changed during calibration; no calibration was saved".into(),
        );
    }
    Ok(())
}

#[derive(Default)]
struct InputPhase {
    last_ns: u64,
    samples: Vec<RawInput>,
}

impl InputPhase {
    fn observe_sample(
        &mut self,
        sample: &RawInput,
        hand: usize,
        now_ns: u64,
    ) -> Result<bool, String> {
        if !sample.connected {
            return Err(format!(
                "{} controller disconnected; wake it and retry",
                ["left", "right"][hand]
            ));
        }
        if sample.received_host_ns == 0
            || now_ns
                .checked_sub(sample.received_host_ns)
                .is_none_or(|age| age > 500_000_000)
        {
            return Err(format!(
                "{} input sample is stale or has an invalid timestamp",
                ["left", "right"][hand]
            ));
        }
        if sample.received_host_ns < self.last_ns {
            return Err("input timestamps moved backward; retry calibration".into());
        }
        if sample.received_host_ns == self.last_ns {
            return Ok(false);
        }
        if [
            sample.trigger,
            sample.grip,
            sample.stick[0],
            sample.stick[1],
        ]
        .iter()
        .any(|v| !v.is_finite() || v.abs() > 4.0)
        {
            return Err("controller sent an out-of-range input reading; retry calibration".into());
        }
        self.last_ns = sample.received_host_ns;
        self.samples.push(sample.clone());
        Ok(true)
    }

    fn observe(
        &mut self,
        inputs: &RawInputs,
        identities: &[String; 2],
        hand: usize,
        now_ns: u64,
    ) -> Result<bool, String> {
        input_identities_match(inputs, identities)?;
        self.observe_sample(&inputs.hands[hand], hand, now_ns)
    }

    fn observe_single(
        &mut self,
        inputs: &RawInputs,
        hand: usize,
        identity: &str,
        now_ns: u64,
    ) -> Result<bool, String> {
        input_identity_matches(inputs, hand, identity)?;
        self.observe_sample(&inputs.hands[hand], hand, now_ns)
    }

    fn finish(self, minimum: usize) -> Result<Vec<RawInput>, String> {
        if self.samples.len() < minimum {
            return Err(format!("only {} fresh input samples; need at least {minimum}. Wake the controller and retry", self.samples.len()));
        }
        Ok(self.samples)
    }
}

struct PairedInputPhase {
    hands: [InputPhase; 2],
}

impl PairedInputPhase {
    fn new(last_ns: [u64; 2]) -> Self {
        Self {
            hands: last_ns.map(|last_ns| InputPhase {
                last_ns,
                ..Default::default()
            }),
        }
    }

    fn observe(
        &mut self,
        inputs: &RawInputs,
        identities: &[String; 2],
        now_ns: u64,
    ) -> Result<(), String> {
        for (hand, phase) in self.hands.iter_mut().enumerate() {
            phase.observe(inputs, identities, hand, now_ns)?;
        }
        Ok(())
    }

    fn last_ns(&self) -> [u64; 2] {
        std::array::from_fn(|hand| self.hands[hand].last_ns)
    }

    fn finish(self, minimum: usize) -> Result<[Vec<RawInput>; 2], String> {
        let [left, right] = self.hands;
        Ok([
            left.finish(minimum).map_err(|e| format!("left: {e}"))?,
            right.finish(minimum).map_err(|e| format!("right: {e}"))?,
        ])
    }
}

fn input_quantile(
    samples: &[RawInput],
    axis: impl Fn(&RawInput) -> f32,
    q: f32,
) -> Result<f32, String> {
    let mut values: Vec<f32> = samples.iter().map(axis).collect();
    if values.is_empty() || values.iter().any(|v| !v.is_finite() || v.abs() > 4.0) {
        return Err("missing or invalid input samples".into());
    }
    values.sort_by(f32::total_cmp);
    let at = q * (values.len() - 1) as f32;
    let lo = at.floor() as usize;
    let hi = at.ceil() as usize;
    Ok(values[lo] + (values[hi] - values[lo]) * (at - lo as f32))
}

fn measured_inputs(
    identity: &str,
    phases: &[Vec<RawInput>; 4],
) -> Result<cv1touch::input_calibration::HandCalibration, String> {
    use cv1touch::input_calibration::{Endpoint, HandCalibration, StickAxis};
    Ok(HandCalibration {
        identity: identity.into(),
        trigger: Endpoint {
            released: input_quantile(&phases[0], |s| s.trigger, 0.5)?,
            pressed: input_quantile(&phases[1], |s| s.trigger, 0.5)?,
        },
        grip: Endpoint {
            released: input_quantile(&phases[0], |s| s.grip, 0.5)?,
            pressed: input_quantile(&phases[2], |s| s.grip, 0.5)?,
        },
        stick: [
            StickAxis {
                min: input_quantile(&phases[3], |s| s.stick[0], 0.02)?,
                center: input_quantile(&phases[0], |s| s.stick[0], 0.5)?,
                max: input_quantile(&phases[3], |s| s.stick[0], 0.98)?,
            },
            StickAxis {
                min: input_quantile(&phases[3], |s| s.stick[1], 0.02)?,
                center: input_quantile(&phases[0], |s| s.stick[1], 0.5)?,
                max: input_quantile(&phases[3], |s| s.stick[1], 0.98)?,
            },
        ],
    })
}

/// Drops whatever was typed before a prompt, so an Enter pressed during a capture cannot answer
/// the next question or start the next step.
fn discard_typed_ahead() {
    if events::on() {
        events::discard();
    } else {
        console::discard_typed_ahead();
    }
}

/// A line typed at a start prompt: Some(true) Enter starts, Some(false) quit, None ask again.
/// With `setup --events`, `go` starts (a stop never reaches here).
fn start_line(line: &str) -> Option<bool> {
    if events::on() {
        return (events::parse(line) == Ok(events::Command::Go)).then_some(true);
    }
    match line.trim().to_ascii_lowercase().as_str() {
        "" => Some(true),
        "q" | "quit" | "exit" => Some(false),
        _ => None,
    }
}

/// The setup guide's introduction to input calibration.
const INPUTS_GUIDE: &str = "This measures how far each trigger, grip and thumbstick moves, so in SteamVR a full pull reads\nas a full pull.\nEach step starts measuring (one beep) as soon as both hands are in position (Enter also starts\nit) and ends at the double beep.";

/// The four input calibration steps, in order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CalStep {
    Rest,
    Triggers,
    Grips,
    Sticks,
}

impl CalStep {
    const ALL: [CalStep; 4] = [
        CalStep::Rest,
        CalStep::Triggers,
        CalStep::Grips,
        CalStep::Sticks,
    ];

    /// Its name in `setup --events`.
    fn id(self) -> &'static str {
        match self {
            CalStep::Rest => "rest",
            CalStep::Triggers => "triggers",
            CalStep::Grips => "grips",
            CalStep::Sticks => "sticks",
        }
    }

    /// Seconds recorded and the fewest fresh samples each hand must give.
    fn length(self) -> (u64, usize) {
        match self {
            CalStep::Sticks => (10, 150),
            _ => (2, 30),
        }
    }

    /// Whether one awake hand is in this step's position, on raw factory values. Loose on
    /// purpose: it only decides when to start recording; the recording sets the endpoints.
    fn in_position(self, h: &RawInput) -> bool {
        let stick = (h.stick[0] * h.stick[0] + h.stick[1] * h.stick[1]).sqrt();
        h.connected
            && match self {
                CalStep::Rest => h.trigger < 0.15 && h.grip < 0.15 && stick < 0.25,
                CalStep::Triggers => h.trigger > 0.75 && h.grip < 0.5,
                CalStep::Grips => h.grip > 0.75 && h.trigger < 0.5,
                CalStep::Sticks => stick > 0.6 && h.trigger < 0.5 && h.grip < 0.5,
            }
    }

    /// The standalone command's prompt (Enter starts the recording).
    fn prompt(self) -> &'static str {
        match self {
            CalStep::Rest => "Input calibration 1/4: neutral controls.\nRelease both triggers and grips; let both thumbsticks center.\nPress Enter, then leave all controls untouched until 'Done' appears (2 seconds).",
            CalStep::Triggers => "Input calibration 2/4: triggers.\nKeep both grips released and both thumbsticks centered.\nPress Enter first. Immediately pull both triggers fully and keep them held until 'Done' appears (2 seconds).",
            CalStep::Grips => "Input calibration 3/4: grips.\nKeep both triggers released and both thumbsticks centered.\nPress Enter first. Immediately squeeze both grips fully and keep them held until 'Done' appears (2 seconds).",
            CalStep::Sticks => "Input calibration 4/4: thumbsticks.\nRelease both triggers and grips.\nPress Enter first. Immediately move BOTH thumbsticks in full circles along their outer edges until 'Done' appears (10 seconds).\nCover forward, back, left and right; keep the sticks against their outer edges.",
        }
    }

    /// What the guide asks for (numbered by the caller).
    fn guided(self) -> &'static str {
        match self {
            CalStep::Rest => "Let go of both triggers, grips and sticks, until the double beep.",
            CalStep::Triggers => {
                "Pull both triggers all the way and hold them there until the double beep."
            }
            CalStep::Grips => {
                "Let go of the triggers and squeeze both grips fully until the double beep."
            }
            CalStep::Sticks => "Let go of the grips and circle both sticks around their outer edges until the double beep.",
        }
    }
}

/// Both hands held in a step's position for `HOLD_NS` without a break.
#[derive(Default)]
struct InPosition {
    since: Option<u64>,
}

impl InPosition {
    const HOLD_NS: u64 = 300_000_000;

    fn update(&mut self, step: CalStep, raw: &RawInputs, now_ns: u64) -> bool {
        if !raw.hands.iter().all(|h| step.in_position(h)) {
            self.since = None;
            return false;
        }
        let since = *self.since.get_or_insert(now_ns);
        now_ns.saturating_sub(since) >= Self::HOLD_NS
    }
}

/// Concise prompt for `setup --events` during guided input calibration (so `step.guided()` is not
/// duplicated between `status` and `prompt`).
const INPUT_GATE_EVENTS_PROMPT: &str = "Put both hands in position, or click Measure now.";

/// Prints `INPUTS_GUIDE` for terminal guided setup without repeating `stage_start.instructions` in
/// `setup --events`.
fn emit_inputs_guide() {
    if !events::on() {
        human_action(INPUTS_GUIDE);
    }
}

/// Waits until both hands hold `step`'s position (or Enter, offered after a while for controls
/// that never reach the expected travel).
fn input_gate(step: CalStep) -> Result<(), String> {
    discard_typed_ahead();
    events::prompt(step.id(), INPUT_GATE_EVENTS_PROMPT, &["go", "quit"], false);
    let start = Instant::now();
    let mut gate = InPosition::default();
    let mut hinted = false;
    let mut ticker = events::Ticker::new(EVENT_PERIOD);
    loop {
        if interrupted() {
            return Err("input calibration canceled; no calibration saved".into());
        }
        match next_line(Duration::from_millis(30)) {
            Line::Closed => {
                return Err("input calibration needs an interactive terminal; input closed".into())
            }
            Line::Typed(line) => match start_line(&line) {
                Some(true) => return Ok(()),
                Some(false) => return Err("input calibration stopped; no calibration saved".into()),
                None => println!("      (Enter measures now, q quits)"),
            },
            Line::NotYet => {}
        }
        let raw = raw_inputs()?;
        let ready = gate.update(step, &raw, shm::now_ns());
        if events::on() && (ready || ticker.due()) {
            let mut metrics = input_metrics(&raw);
            metrics["in_position"] = ready.into();
            events::progress("inputs", None, None, step.id(), metrics);
        }
        if ready {
            return Ok(());
        }
        if !hinted && start.elapsed() > Duration::from_secs(8) {
            hinted = true;
            println!("      (not detected yet: press Enter to measure anyway)");
        }
    }
}

/// How often `setup --events` reports a step that changes continuously.
const EVENT_PERIOD: Duration = Duration::from_millis(250);

/// Both hands' raw controls, for `setup --events` to show.
fn input_metrics(raw: &RawInputs) -> serde_json::Value {
    let hand = |h: &RawInput| {
        serde_json::json!({"connected": h.connected, "trigger": h.trigger, "grip": h.grip,
            "stick": h.stick})
    };
    serde_json::json!({"left": hand(&raw.hands[HAND_LEFT]), "right": hand(&raw.hands[HAND_RIGHT])})
}

/// `pulses` short buzzes from both controllers and as many beeps from the speakers: one starts a timed step, two
/// end it. Best effort: a missed cue does not stop anything.
fn cue(pulses: usize) {
    for pulse in 0..pulses {
        for hand in ["left", "right"] {
            let _ = daemon_request(
                &format!("haptic {hand} 0.12 160 0.6"),
                Duration::from_millis(300),
            );
        }
        if pulse + 1 < pulses {
            thread::sleep(Duration::from_millis(180));
        }
    }
    beeps(pulses);
}

fn input_enter(prompt: &str) -> Result<(), String> {
    human_action(&format!("{prompt}\nPress Enter when ready."));
    io::stdout().flush().map_err(|e| e.to_string())?;
    loop {
        if interrupted() {
            return Err("input calibration canceled; no calibration saved".into());
        }
        match next_line(Duration::from_millis(100)) {
            Line::Closed => {
                return Err(
                    "input calibration requires Enter confirmation; standard input is closed"
                        .into(),
                )
            }
            Line::Typed(_) => return Ok(()),
            Line::NotYet => {}
        }
    }
}

fn collect_inputs(
    step: CalStep,
    identities: &[String; 2],
    last_ns: &mut [u64; 2],
    quiet: bool,
) -> Result<[Vec<RawInput>; 2], String> {
    let (seconds, minimum) = step.length();
    if !quiet {
        println!("Sampling both hands for {seconds} seconds...");
    }
    let start = Instant::now();
    let deadline = start + Duration::from_secs(seconds);
    let mut phase = PairedInputPhase::new(*last_ns);
    let mut ticker = events::Ticker::new(EVENT_PERIOD);
    while Instant::now() < deadline {
        if interrupted() {
            return Err("input calibration canceled; no calibration saved".into());
        }
        let tick = Instant::now();
        let raw = raw_inputs()?;
        phase.observe(&raw, identities, shm::now_ns())?;
        if events::on() && ticker.due() {
            let elapsed = start.elapsed().as_secs_f64();
            let total = Some(seconds as f64);
            events::progress(
                "inputs",
                Some(elapsed),
                total,
                step.id(),
                input_metrics(&raw),
            );
        }
        thread::sleep(Duration::from_millis(50).saturating_sub(tick.elapsed()));
    }
    *last_ns = phase.last_ns();
    let samples = phase.finish(minimum)?;
    if !quiet {
        println!(
            "Done: left {} / right {} fresh samples.",
            samples[0].len(),
            samples[1].len()
        );
    }
    Ok(samples)
}

fn private_input_bytes(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    let staged = parent.join(format!(
        ".input-calibration-{}-{}",
        process::id(),
        shm::now_ns()
    ));
    let mut created = false;
    let result = (|| {
        let mut file = platform::fs::create_private(&staged).map_err(|e| e.to_string())?;
        created = true;
        file.write_all(bytes)
            .and_then(|_| file.sync_all())
            .map_err(|e| e.to_string())?;
        platform::fs::rename_replacing(&staged, path).map_err(|e| e.to_string())?;
        platform::fs::sync_dir(parent).map_err(|e| e.to_string())
    })();
    if created {
        let _ = std::fs::remove_file(staged);
    }
    result
}

fn remove_input_file(path: &Path) -> Result<(), String> {
    match std::fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(format!("{}: {e}", path.display())),
    }
}

fn previous_input_bytes(path: &Path) -> Result<Option<Vec<u8>>, String> {
    use std::io::Read;
    let file = match platform::fs::open_read_nofollow(path) {
        Ok(file) => file,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let metadata = file.metadata().map_err(|e| e.to_string())?;
    const MAX_BACKUP: u64 = 1_048_576;
    if !metadata.is_file() || metadata.len() > MAX_BACKUP {
        return Err(format!(
            "refusing nonregular or oversized input calibration: {}",
            path.display()
        ));
    }
    let mut bytes = Vec::new();
    file.take(MAX_BACKUP + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > MAX_BACKUP {
        return Err("input calibration grew beyond the backup limit".into());
    }
    Ok(Some(bytes))
}

fn write_input_calibration(
    path: &Path,
    candidate: Option<&cv1touch::input_calibration::CalibrationFile>,
    reload: Option<&mut dyn FnMut() -> Result<(), String>>,
) -> Result<(), String> {
    write_input_calibration_with(path, candidate, reload, cv1touch::input_calibration::save)
}

fn write_input_calibration_with(
    path: &Path,
    candidate: Option<&cv1touch::input_calibration::CalibrationFile>,
    mut reload: Option<&mut dyn FnMut() -> Result<(), String>>,
    save: impl FnOnce(&Path, &cv1touch::input_calibration::CalibrationFile) -> Result<(), String>,
) -> Result<(), String> {
    if let Some(file) = candidate {
        file.validate()?;
    }
    let previous = previous_input_bytes(path)?;
    let mut backup = None;
    if let Some(bytes) = &previous {
        let mut name = path
            .file_name()
            .ok_or("input calibration path needs a filename")?
            .to_os_string();
        name.push(format!(".bak-{}-{}", unix_now(), shm::now_ns()));
        let b = path.with_file_name(name);
        private_input_bytes(&b, bytes)?;
        println!("Backup: {}", b.display());
        backup = Some(b);
    }
    let saved = if let Some(file) = candidate {
        save(path, file)
    } else {
        remove_input_file(path)
    };
    let outcome = saved.and_then(|_| match &mut reload {
        Some(reload) => reload(),
        None => Ok(()),
    });
    if let Err(error) = outcome {
        let restored = if let Some(bytes) = &previous {
            private_input_bytes(path, bytes)
        } else {
            remove_input_file(path)
        };
        restored.map_err(|rollback| {
            format!("input calibration update failed: {error}; file rollback failed: {rollback}")
        })?;
        // the file is as it was, so this attempt's backup would only displace older ones
        if let Some(b) = &backup {
            let _ = std::fs::remove_file(b);
        }
        let recovery = reload
            .as_mut()
            .and_then(|reload| reload().err())
            .map(|e| format!("; restored file could not reload: {e}"))
            .unwrap_or_default();
        return Err(format!(
            "input calibration update failed: {error}; previous input file restored{recovery}"
        ));
    }
    cv1touch::config_file::thin_backups(path, backup.as_deref());
    Ok(())
}

fn reload_inputs() -> Result<(), String> {
    let reply =
        daemon_request("inputs reload", Duration::from_secs(5)).map_err(|e| e.to_string())?;
    if reply == "ok" || reply.starts_with("ok ") {
        Ok(())
    } else {
        Err(reply)
    }
}

fn collect_inputs_single(
    step: CalStep,
    hand: usize,
    identity: &str,
    last_ns: &mut [u64; 2],
    quiet: bool,
) -> Result<Vec<RawInput>, String> {
    let name = ["left", "right"][hand];
    let (seconds, minimum) = step.length();
    if !quiet {
        println!("Sampling {name} hand for {seconds} seconds...");
    }
    let start = Instant::now();
    let deadline = start + Duration::from_secs(seconds);
    let mut phase = InputPhase {
        last_ns: last_ns[hand],
        samples: Vec::new(),
    };
    let mut ticker = events::Ticker::new(EVENT_PERIOD);
    while Instant::now() < deadline {
        if interrupted() {
            return Err("input calibration canceled; no calibration saved".into());
        }
        let tick = Instant::now();
        let raw = raw_inputs()?;
        phase.observe_single(&raw, hand, identity, shm::now_ns())?;
        if events::on() && ticker.due() {
            let elapsed = start.elapsed().as_secs_f64();
            let total = Some(seconds as f64);
            events::progress(
                "inputs",
                Some(elapsed),
                total,
                step.id(),
                input_metrics(&raw),
            );
        }
        thread::sleep(Duration::from_millis(50).saturating_sub(tick.elapsed()));
    }
    last_ns[hand] = phase.last_ns;
    if phase.samples.len() < minimum {
        return Err(format!(
            "{name} controller produced only {} fresh samples (need at least {minimum}); wake it and retry",
            phase.samples.len()
        ));
    }
    if !quiet {
        println!("Done: {name} {} fresh samples.", phase.samples.len());
    }
    Ok(phase.samples)
}

fn calibrate_inputs_for_hand(
    out: Option<&Path>,
    reset: bool,
    hand: Option<usize>,
    guided: bool,
) -> i32 {
    match calibrate_inputs_result_for_hand(out, reset, hand, guided) {
        Ok(()) => 0,
        Err(error) => {
            eprintln!("cv1touch: {error}");
            if interrupted() {
                130
            } else {
                1
            }
        }
    }
}

/// `calibrate_inputs_with`, the error as the guide shows it.
fn calibrate_inputs_result(out: Option<&Path>, reset: bool, guided: bool) -> Result<(), String> {
    calibrate_inputs_result_for_hand(out, reset, None, guided)
}

fn calibrate_inputs_result_for_hand(
    out: Option<&Path>,
    reset: bool,
    single_hand: Option<usize>,
    guided: bool,
) -> Result<(), String> {
    catch_interrupts();
    let path = out
        .map(Path::to_path_buf)
        .unwrap_or_else(cv1touch::input_calibration::default_path);
    (|| -> Result<(), String> {
        if reset {
            write_input_calibration(&path, None, Some(&mut reload_inputs))?;
            println!("Input calibration reset; factory input mapping reloaded.");
            return Ok(());
        }
        let existing = cv1touch::input_calibration::load(&path).ok().flatten();
        if single_hand.is_some() && existing.is_none() {
            return Err("calibrating a single hand requires an existing input calibration; run 'cv1touch calibrate inputs' with both hands first".into());
        }
        if guided {
            emit_inputs_guide();
        } else if let Some(h) = single_hand {
            let name = ["left", "right"][h];
            input_enter(&format!("Input calibration uses raw factory inputs. Wake the {name} controller.\nIt changes triggers, grips and sticks only; tracking and SteamVR can keep running."))?;
        } else {
            input_enter("Input calibration uses raw factory inputs. Wake both controllers.\nIt changes triggers, grips and sticks only; tracking and SteamVR can keep running.")?;
        }
        let first = raw_inputs()?;
        let identities = std::array::from_fn(|hand| first.hands[hand].identity.clone());
        let hands_to_cal: Vec<usize> = match single_hand {
            Some(h) => vec![h],
            None => vec![0, 1],
        };
        if let Some(h) = single_hand {
            InputPhase::default().observe_single(&first, h, &identities[h], shm::now_ns())?;
        } else {
            for hand in 0..2 {
                InputPhase::default().observe(&first, &identities, hand, shm::now_ns())?;
            }
        }
        let mut last_ns = std::array::from_fn(|hand| first.hands[hand].received_host_ns);
        let mut phases: [[Vec<RawInput>; 4]; 2] =
            std::array::from_fn(|_| std::array::from_fn(|_| Vec::new()));
        for (phase, step) in CalStep::ALL.into_iter().enumerate() {
            if guided {
                human_action(&format!("  {}/4 {}", phase + 1, step.guided()));
                input_gate(step)?;
                cue(1);
            } else {
                input_enter(step.prompt())?;
            }
            if let Some(h) = single_hand {
                phases[h][phase] =
                    collect_inputs_single(step, h, &identities[h], &mut last_ns, guided)?;
            } else {
                let samples = collect_inputs(step, &identities, &mut last_ns, guided)?;
                for (hand, samples) in samples.into_iter().enumerate() {
                    phases[hand][phase] = samples;
                }
            }
            if guided {
                cue(2);
            }
        }
        let mut measured: Vec<(usize, cv1touch::input_calibration::HandCalibration)> = Vec::new();
        for &hand in &hands_to_cal {
            let identity = &identities[hand];
            let name = ["left", "right"][hand];
            let calibration = measured_inputs(identity, &phases[hand])?;
            calibration.validate().map_err(|e| format!("{name} input measurements rejected: {e}; retry with released controls and full travel"))?;
            if !guided {
                println!("{name}: trigger {:.3}..{:.3}, grip {:.3}..{:.3}; stick X {:.3}/{:.3}/{:.3}, Y {:.3}/{:.3}/{:.3}", calibration.trigger.released, calibration.trigger.pressed, calibration.grip.released, calibration.grip.pressed, calibration.stick[0].min, calibration.stick[0].center, calibration.stick[0].max, calibration.stick[1].min, calibration.stick[1].center, calibration.stick[1].max);
            }
            measured.push((hand, calibration));
        }
        let candidate = if let Some(mut file) = existing {
            for (hand, cal) in measured {
                file.upsert(hand, cal)?;
            }
            file
        } else {
            let pair: [cv1touch::input_calibration::HandCalibration; 2] = measured
                .into_iter()
                .map(|(_, c)| c)
                .collect::<Vec<_>>()
                .try_into()
                .map_err(|_| "both hands must be calibrated")?;
            cv1touch::input_calibration::CalibrationFile::new(pair)?
        };
        if !guided {
            if let Some(h) = single_hand {
                let name = ["left", "right"][h];
                input_enter(&format!("Measurements accepted. Wake the {name} controller again if needed; press Enter to verify its identity and save."))?;
            } else {
                input_enter("Measurements accepted. Wake both controllers again if needed; press Enter to verify their identities and save.")?;
            }
        }
        let final_inputs = raw_inputs()?;
        if let Some(h) = single_hand {
            InputPhase::default().observe_single(
                &final_inputs,
                h,
                &identities[h],
                shm::now_ns(),
            )?;
        } else {
            for hand in 0..2 {
                InputPhase::default().observe(&final_inputs, &identities, hand, shm::now_ns())?;
            }
        }
        if interrupted() {
            return Err("input calibration canceled; no calibration saved".into());
        }
        if out.is_some() {
            write_input_calibration(&path, Some(&candidate), None)?;
            println!(
                "Saved {}. The daemon was not reloaded (--out).",
                path.display()
            );
        } else {
            write_input_calibration(&path, Some(&candidate), Some(&mut reload_inputs))?;
            if !guided {
                println!(
                    "Saved {} and reloaded inputs. Run cv1touch input-test to verify full travel.",
                    path.display()
                );
            }
        }
        Ok(())
    })()
}

/// The Oculus Touch profile's legacy input mapping (axis 0 joystick, 1 trigger, 2 grip;
/// button bits 7 A/X, 1 B/Y, 32 joystick, 33 trigger). Unsupported inputs need a manual check.
#[derive(Clone, Copy)]
enum LegacyInput {
    Axis {
        axis: usize,
        component: usize,
        threshold: f32,
    },
    Press(u64),
    Touch {
        mask: u64,
        released: u64,
        trigger_released: bool,
    },
}

struct InputStep {
    prompt: String,
    done: Box<dyn Fn(&shm::ControllerState) -> bool>,
    steam: Option<LegacyInput>,
}

#[derive(Default)]
struct InputProgress {
    daemon_seen: bool,
    steam_seen: bool,
    daemon_trigger: Option<(f32, f32)>,
    steam_trigger: Option<(f32, f32)>,
    daemon_grip: Option<(f32, f32)>,
    steam_grip: Option<(f32, f32)>,
}

impl InputProgress {
    fn observe(
        &mut self,
        step: &InputStep,
        daemon: Option<&shm::ControllerState>,
        steam: Option<&vr::ControllerState>,
    ) -> bool {
        let range = |range: &mut Option<(f32, f32)>, value: f32| {
            if value.is_finite() {
                *range = Some(range.map_or((value, value), |(min, max)| {
                    (min.min(value), max.max(value))
                }));
            }
        };
        if let Some(state) = daemon {
            range(&mut self.daemon_trigger, state.trigger);
            range(&mut self.daemon_grip, state.grip);
        }
        if let Some(state) = steam {
            range(&mut self.steam_trigger, state.2[1].0);
            range(&mut self.steam_grip, state.2[2].0);
        }
        let daemon_now = daemon.is_some_and(|state| (step.done)(state));
        self.daemon_seen |= daemon_now;
        let steam_now = step.steam.is_some_and(|expected| {
            steam.is_some_and(|state| match expected {
                LegacyInput::Axis {
                    axis,
                    component,
                    threshold,
                } => {
                    let value = if component == 0 {
                        state.2[axis].0
                    } else {
                        state.2[axis].1
                    };
                    value.is_finite()
                        && if threshold > 0.0 {
                            value > threshold
                        } else {
                            value < threshold
                        }
                }
                LegacyInput::Press(mask) => state.0 & mask != 0,
                LegacyInput::Touch {
                    mask,
                    released,
                    trigger_released,
                } => {
                    state.1 & mask != 0
                        && state.0 & released == 0
                        && (!trigger_released || state.2[1].0 < 0.2)
                }
            })
        });
        self.steam_seen |= daemon_now && steam_now;
        input_delivery_ok(daemon_now, step.steam.is_none() || steam_now)
    }

    fn analog_report(&self, axis: usize) -> String {
        let range = |r: Option<(f32, f32)>| {
            r.map_or_else(
                || "unavailable".into(),
                |(min, max)| format!("{min:.3}..{max:.3}"),
            )
        };
        let (name, daemon, steam) = if axis == 1 {
            ("trigger", self.daemon_trigger, self.steam_trigger)
        } else {
            ("grip", self.daemon_grip, self.steam_grip)
        };
        format!(
            "{name} range: daemon {}, SteamVR {}; full travel requires > 0.9",
            range(daemon),
            range(steam)
        )
    }
}

fn input_steps(hand: usize) -> Vec<InputStep> {
    use cv1touch::hand as h;
    let right = hand == HAND_RIGHT;
    let (a, b, ta, tb) = if right {
        ("A", "B", h::TOUCH_A, h::TOUCH_B)
    } else {
        ("X", "Y", h::TOUCH_X, h::TOUCH_Y)
    };
    let (ba, bb) = if right {
        (h::BTN_A, h::BTN_B)
    } else {
        (h::BTN_X, h::BTN_Y)
    };
    let step =
        |prompt: String, done: Box<dyn Fn(&shm::ControllerState) -> bool>, steam| InputStep {
            prompt,
            done,
            steam,
        };
    let axis = |axis, component, threshold| {
        Some(LegacyInput::Axis {
            axis,
            component,
            threshold,
        })
    };
    let press = |bit| Some(LegacyInput::Press(1_u64 << bit));
    let touch = |bit, released, trigger_released| {
        Some(LegacyInput::Touch {
            mask: 1_u64 << bit,
            released,
            trigger_released,
        })
    };
    let mut v = vec![
        step(
            "pull the trigger all the way".into(),
            Box::new(|s| s.trigger > 0.9),
            axis(1, 0, 0.9),
        ),
        step(
            "squeeze the grip all the way".into(),
            Box::new(|s| s.grip > 0.9),
            axis(2, 0, 0.9),
        ),
        step(
            "push the stick forward".into(),
            Box::new(|s| s.stick[1] > 0.8),
            axis(0, 1, 0.8),
        ),
        step(
            "pull the stick back".into(),
            Box::new(|s| s.stick[1] < -0.8),
            axis(0, 1, -0.8),
        ),
        step(
            "push the stick left".into(),
            Box::new(|s| s.stick[0] < -0.8),
            axis(0, 0, -0.8),
        ),
        step(
            "push the stick right".into(),
            Box::new(|s| s.stick[0] > 0.8),
            axis(0, 0, 0.8),
        ),
        step(
            "click the stick down".into(),
            Box::new(|s| s.buttons & h::BTN_STICK != 0),
            press(32),
        ),
        step(
            format!("press {a}"),
            Box::new(move |s| s.buttons & ba != 0),
            press(7),
        ),
        step(
            format!("press {b}"),
            Box::new(move |s| s.buttons & bb != 0),
            press(1),
        ),
        step(
            format!("rest a finger on {a} without pressing"),
            Box::new(move |s| s.touches & ta != 0 && s.buttons & ba == 0),
            touch(7, 1 << 7, false),
        ),
        step(
            format!("rest a finger on {b} without pressing"),
            Box::new(move |s| s.touches & tb != 0 && s.buttons & bb == 0),
            touch(1, 1 << 1, false),
        ),
        step(
            "rest a finger on the trigger without pulling".into(),
            Box::new(|s| s.touches & h::TOUCH_TRIGGER != 0 && s.trigger < 0.2),
            touch(33, 1 << 33, true),
        ),
        step(
            "rest the thumb on the stick without moving it".into(),
            Box::new(|s| s.touches & h::TOUCH_STICK != 0),
            touch(32, 0, false),
        ),
        step(
            "rest the thumb on the thumb rest".into(),
            Box::new(|s| s.touches & h::TOUCH_THUMBREST != 0),
            None,
        ),
    ];
    v.push(step(
        if right {
            "press the Oculus button (the small one with the Oculus logo)"
        } else {
            "press the menu button (the one below Y)"
        }
        .into(),
        Box::new(|s| s.buttons & h::BTN_SYSTEM != 0),
        None,
    ));
    v
}

/// Walks through every input of both Touches and checks each in the daemon's published state and
/// in SteamVR's exact supported legacy input. Menu/Oculus button/thumb-rest need a manual
/// check, then a haptic pulse per hand.
fn input_test() -> i32 {
    catch_interrupts();
    let reader = match ShmReader::open(shm::DEFAULT_NAME) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("cv1touch: {}", shm_open_error(&e));
            return 1;
        }
    };
    let client = vr::Client::connect().ok();
    let devices = client.as_ref().map(|c| c.devices()).unwrap_or_default();
    let index_of = |serial: &str| devices.iter().find(|d| d.serial == serial).map(|d| d.index);
    if client.is_none() || index_of("CV1T-LEFT").is_none() || index_of("CV1T-RIGHT").is_none() {
        eprintln!("cv1touch: input-test requires SteamVR with both cv1touch controllers; start SteamVR and check cv1touch doctor");
        return 1;
    }
    let mut results: Vec<(String, bool, String)> = Vec::new();
    let (mut daemon_seen, mut daemon_total, mut steam_seen, mut steam_total) = (0, 0, 0, 0);
    let mut manual = Vec::new();
    println!("Keep SteamVR input focus available; unsupported menu/Oculus button/thumb-rest delivery needs a manual check.");
    for hand in [HAND_LEFT, HAND_RIGHT] {
        let name = ["left", "right"][hand];
        let vr_index = index_of(if hand == HAND_LEFT {
            "CV1T-LEFT"
        } else {
            "CV1T-RIGHT"
        });
        println!("\n== {name} Touch (Enter skips a step)");
        for st in input_steps(hand) {
            print!("  {name}: {} ... ", st.prompt);
            let _ = io::stdout().flush();
            let mut progress = InputProgress::default();
            let deadline = Instant::now() + Duration::from_secs(20);
            let mut ok = false;
            let mut seen = String::from("-");
            while Instant::now() < deadline && !interrupted() {
                let daemon = reader.hand(hand);
                let steam = vr_index.and_then(|i| client.as_ref()?.controller_state(i));
                if progress.observe(&st, daemon.as_ref(), steam.as_ref()) {
                    ok = true;
                    seen = if st.steam.is_some() {
                        "required input observed".into()
                    } else {
                        manual_steamvr_note(&st.prompt)
                    };
                    break;
                }
                if console::next_line(Duration::from_millis(10)) != Line::NotYet {
                    break;
                }
            }
            daemon_total += 1;
            daemon_seen += usize::from(progress.daemon_seen);
            if st.steam.is_some() {
                steam_total += 1;
                steam_seen += usize::from(progress.steam_seen);
                if !ok {
                    seen = "required input not observed; check SteamVR input focus".into();
                }
            } else {
                seen = manual_steamvr_note(&st.prompt);
                manual.push(format!("{name}: {}", st.prompt));
            }
            if !ok {
                if let Some(LegacyInput::Axis {
                    axis: axis @ (1 | 2),
                    ..
                }) = st.steam
                {
                    seen.push_str(&format!("; {}", progress.analog_report(axis)));
                }
            }
            println!(
                "{}  [daemon: {}; SteamVR: {seen}]",
                if ok { "ok" } else { "NOT SEEN" },
                if progress.daemon_seen {
                    "seen"
                } else {
                    "not seen"
                }
            );
            results.push((format!("{name}: {}", st.prompt), ok, seen));
            // wait for the release before the next step
            let release = Instant::now() + Duration::from_secs(5);
            while ok && Instant::now() < release && reader.hand(hand).is_some_and(|s| (st.done)(&s))
            {
                std::thread::sleep(Duration::from_millis(10));
            }
            if interrupted() {
                return 130;
            }
        }
        if let (Some(c), Some(i)) = (client.as_ref(), vr_index) {
            print!("  {name}: haptic pulse sent through SteamVR: did it buzz? [y/n] ");
            let _ = io::stdout().flush();
            for _ in 0..5 {
                c.haptic_pulse(i, 3999);
                std::thread::sleep(Duration::from_millis(10));
            }
            let line = console::wait_line();
            if interrupted() {
                return 130;
            }
            let line = line.unwrap_or_default();
            results.push((
                format!("{name}: haptic"),
                line.trim().eq_ignore_ascii_case("y"),
                "-".into(),
            ));
        }
    }
    let failed: Vec<&(String, bool, String)> = results.iter().filter(|r| !r.1).collect();
    println!("\nDaemon inputs: {daemon_seen} of {daemon_total} seen; supported SteamVR inputs: {steam_seen} of {steam_total} seen");
    let haptics: Vec<_> = results
        .iter()
        .filter(|r| r.0.ends_with(": haptic"))
        .collect();
    println!(
        "Haptics: {} of {} confirmed",
        haptics.iter().filter(|r| r.1).count(),
        haptics.len()
    );
    println!(
        "Manual SteamVR checks (legacy interface cannot verify): {}",
        manual.join("; ")
    );
    for f in &failed {
        println!("  NOT SEEN: {}", f.0);
    }
    if failed.is_empty() {
        0
    } else {
        1
    }
}

/// What input-test says for a button Valve's legacy interface cannot see. The right Oculus
/// button has nothing bound to it, so pressing it in a game shows nothing until it is bound. A
/// game that uses OpenXR has its binding page only while it runs.
fn manual_steamvr_note(prompt: &str) -> String {
    if prompt.contains("Oculus button") {
        format!(
            "unverified by legacy interface; bind it first in SteamVR with the game running (Settings, Controllers, Manage Controller Bindings, the game, right hand, the button named {}), then check it in that game",
            steamvr::HOME_NAME
        )
    } else {
        "unverified by legacy interface; check manually in SteamVR".into()
    }
}

fn input_delivery_ok(daemon_seen: bool, steamvr_seen: bool) -> bool {
    daemon_seen && steamvr_seen
}

/// Free-run capture: records the daemon and every Lighthouse-tracked device (controllers, also
/// ones switched on mid-capture, the headset, the base stations) until Enter, an interrupt or
/// `max_s` seconds.
fn eval_capture_free(max_s: u64) -> i32 {
    match capture_free(max_s, "Switch the controllers on, then move the jig through the play space: reach, swing, turn, fast and slow.") {
        Ok(_) => 0,
        Err(code) => code,
    }
}

/// The re-registration of a Lighthouse session: a free capture of the jig held still in many
/// orientations, the registration refitted from its holds, installed and loaded.
fn register_jig() -> i32 {
    let base = match capture_free(
        300,
        "With the Touches fixed to the Index controller (the jig): hold the jig completely still in 12 or more\n\
         clearly different orientations, about 3 s each (point it at each base station and Rift sensor, roll it,\n\
         tilt it, upside down, near and far), moving gently between holds. Press Enter when done.",
    ) {
        Ok(b) => b,
        Err(code) => return code,
    };
    let code = register_holds(&base, true, None);
    if code != 0 {
        return code;
    }
    send("alignment reload")
}

/// Records the daemon and every Lighthouse device until Enter, Ctrl+C or `max_s`; the capture's
/// base path, or the exit code.
fn capture_free(max_s: u64, instructions: &str) -> Result<PathBuf, i32> {
    capture_free_with(max_s, instructions, false)
}

/// As `capture_free`; with `frames` the recording keeps the sensors' pixels too.
fn capture_free_with(max_s: u64, instructions: &str, frames: bool) -> Result<PathBuf, i32> {
    capture_free_named(max_s, instructions, frames, None)
}

fn guided_record_start_with(
    cancelled: impl FnOnce() -> bool,
    request: impl FnOnce() -> Result<String, String>,
    reconcile: impl FnOnce() -> Result<(), String>,
) -> Result<(), String> {
    if cancelled() {
        return Err("capture was canceled before logging started".into());
    }
    let response = request();
    if response.as_ref().is_ok_and(|reply| reply.trim() == "ok") {
        return Ok(());
    }
    if let Ok(reply) = &response {
        if reply.starts_with("err ") {
            return Err(reply.clone()); // An explicit rejection did not start our recorder.
        }
    }
    let error = response
        .err()
        .unwrap_or_else(|| "unexpected reply from cv1touchd when starting the tracking log".into());
    reconcile().map_err(|cleanup| {
        format!("{error}; failed to stop the tracking log cleanly: {cleanup}")
    })?;
    Err(format!(
        "{error}; the tracking log was stopped safely if it started"
    ))
}

/// Cleans up this capture only, including when stop is still pending or its reply was lost.
struct ScopedRecordingGuard {
    command: String,
    armed: bool,
}
impl ScopedRecordingGuard {
    fn finish(&mut self) -> Result<(), String> {
        self.finish_with(|command, within| {
            daemon_request(command, within).map_err(|e| e.to_string())
        })
    }

    fn finish_with(
        &mut self,
        request: impl FnOnce(&str, Duration) -> Result<String, String>,
    ) -> Result<(), String> {
        let reply = request(&self.command, RECORD_STOP_TIMEOUT)?;
        if !reply.starts_with("ok stopped ") {
            return Err(if reply.trim() == "ok not-matching" {
                "another client already stopped this tracking log; capture was discarded".into()
            } else {
                format!("logging did not complete: {reply}")
            });
        }
        self.armed = false;
        Ok(())
    }
}

impl Drop for ScopedRecordingGuard {
    fn drop(&mut self) {
        if self.armed {
            let _ = daemon_request(&self.command, Duration::from_millis(750));
        }
    }
}

fn scoped_cleanup_reply(reply: &str) -> bool {
    reply.trim() == "ok not-matching" || reply.starts_with("ok stopped ")
}

/// Refuses a running daemon that predates confirmed recordings; it needs a restart onto the
/// installed version before any capture.
fn recording_capability(status: &serde_json::Value, windows: bool) -> Result<(), String> {
    if status["recording_scoped_stop"] == true && status["recording_durable_stop"] == true {
        return Ok(());
    }
    let restart = if windows {
        "open cv1touch from the Start menu and choose Restart daemon"
    } else {
        "systemctl --user restart cv1touchd"
    };
    Err(format!("the cv1touch daemon is older than this cv1touch and can't confirm tracking logs; restart it: {restart}"))
}

fn recording_daemon_status(
    status: Option<serde_json::Value>,
    windows: bool,
) -> Result<serde_json::Value, String> {
    let status = status
        .ok_or_else(|| "cannot reach the cv1touch daemon; start it before logging".to_string())?;
    recording_capability(&status, windows)?;
    if status["recording"] != false || status["recording_status"]["pending"] == true {
        return Err(
            "another tracking log is in progress; run cv1touch record stop before starting a capture"
                .into(),
        );
    }
    Ok(status)
}

fn recording_preflight() -> Result<serde_json::Value, String> {
    recording_daemon_status(
        status_json().map_err(|error| error.to_string())?,
        cfg!(windows),
    )
}

fn start_recording(rec: &Path, frames: bool) -> Result<ScopedRecordingGuard, String> {
    start_recording_with(rec, frames, |line, within| {
        daemon_request(line, within).map_err(|error| error.to_string())
    })
}

fn start_recording_with(
    rec: &Path,
    frames: bool,
    request: impl FnMut(&str, Duration) -> Result<String, String>,
) -> Result<ScopedRecordingGuard, String> {
    let request = std::cell::RefCell::new(request);
    let reply = request.borrow_mut()("status", Duration::from_millis(750))?;
    let capability = reply
        .strip_prefix("ok ")
        .and_then(|json| serde_json::from_str(json).ok());
    // Repeat the entry-point preflight in case the daemon changed during preparation.
    recording_daemon_status(capability, cfg!(windows))?;
    let command = control::record_stop_if_line(rec)?;
    let start_command = control::record_start_line(rec, frames)?;
    let mut scoped = ScopedRecordingGuard {
        command,
        armed: true,
    };
    let command = start_command;
    let rejected = std::cell::Cell::new(false);
    let cleaned = std::cell::Cell::new(false);
    let result = guided_record_start_with(
        || {
            let cancelled = interrupted();
            if cancelled {
                rejected.set(true);
            }
            cancelled
        },
        || {
            let reply = request.borrow_mut()(&command, Duration::from_millis(750));
            rejected.set(reply.as_ref().is_ok_and(|reply| reply.starts_with("err ")));
            reply
        },
        || {
            let reply = request.borrow_mut()(&scoped.command, Duration::from_millis(750))?;
            if !scoped_cleanup_reply(&reply) {
                return Err(reply);
            }
            cleaned.set(true);
            Ok(())
        },
    );
    if let Err(error) = result {
        // Explicit rejections must never stop a pre-existing recording. Other failures
        // already attempted path-scoped cleanup; Drop retries only our path if necessary.
        if rejected.get() || cleaned.get() {
            scoped.armed = false;
        }
        return Err(error);
    }
    Ok(scoped)
}

/// The headset's orientation (SteamVR or OpenXR) and each Touch's (cv1touchd) at one instant.
struct PoseFrame {
    t_ns: u64,
    hmd: nalgebra::UnitQuaternion<f64>,
    touch: [Option<nalgebra::UnitQuaternion<f64>>; 2],
}

/// A guided capture's hooks. An error from one ends the capture with Err(1); the hook reports
/// it in its own words.
trait CaptureFeedback {
    fn before_start(&mut self) -> Result<(), String> {
        Ok(())
    }
    /// Every pose frame, in order, before the `poll` that follows it.
    fn pose(&mut self, _frame: &PoseFrame) {}
    fn started(&mut self) -> Result<(), String>;
    fn poll(&mut self) -> Result<bool, String>;
    fn stopped(&mut self) -> Result<(), String>;
    /// The capture ran out of time before `poll` ended it; an error makes that a failure.
    fn timed_out(&mut self) -> Result<(), String> {
        Ok(())
    }
    /// How far the capture has got, for `setup --events` to show.
    fn metrics(&self) -> serde_json::Value {
        serde_json::Value::Null
    }
}

fn capture_free_named(
    max_s: u64,
    instructions: &str,
    frames: bool,
    base: Option<&Path>,
) -> Result<PathBuf, i32> {
    capture_free_named_with_feedback(max_s, instructions, frames, base, None)
}

fn capture_free_named_with_feedback(
    max_s: u64,
    instructions: &str,
    frames: bool,
    base: Option<&Path>,
    mut feedback: Option<&mut dyn CaptureFeedback>,
) -> Result<PathBuf, i32> {
    catch_interrupts();
    let status = Some(recording_preflight().map_err(|error| {
        eprintln!("cv1touch: {error}");
        1
    })?);
    if status.as_ref().and_then(|v| v["mode"].as_str()) != Some("calibrated") {
        eprintln!("{NOT_CALIBRATED}");
        return Err(1);
    }
    let client = match vr::connect_tracker() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return Err(1);
        }
    };
    let devices = client.devices();
    let universe = capture_universe(&devices, |d| client.universe(d));
    let base = base
        .map(Path::to_path_buf)
        .unwrap_or_else(|| state_dir().join(format!("eval-{}", unix_now())));
    let rec = base.with_extension("rec");
    if let Err(e) = std::fs::create_dir_all(state_dir()) {
        eprintln!("cv1touch: {e}");
        return Err(1);
    }
    // the Touches as cv1touchd tracks them, for the feedback: SteamVR's copy may be paused
    let (reader, frames_out, frames_in) = if feedback.is_some() {
        let reader = touch_reader().map_err(|error| {
            eprintln!("cv1touch: {error}; no logging started");
            1
        })?;
        let (tx, rx) = std::sync::mpsc::channel::<PoseFrame>();
        (Some(reader), Some(tx), Some(rx))
    } else {
        (None, None, None)
    };
    if let Some(hook) = feedback.as_mut() {
        if hook.before_start().is_err() {
            return Err(1);
        }
        if interrupted() {
            return Err(130);
        }
    }
    let mut guard = start_recording(&rec, frames).map_err(|error| {
        eprintln!("cv1touch: {error}");
        1
    })?;
    let bases = cv1touch::steamvr_log::Span::begin(&cv1touch::steamvr_log::server_log());
    let start = shm::now_ns();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let sampler = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            let mut sampled = TruthSampler::new(devices);
            while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                let frame = sampled.poll(client.as_ref());
                let now = frame.t_ns;
                let raw = frame.poses;
                if let (Some(out), Some(reader), Some(Some(hmd))) = (
                    &frames_out,
                    &reader,
                    sampled.hmd_index.and_then(|i| raw.get(i)),
                ) {
                    let touch = [HAND_LEFT, HAND_RIGHT].map(|hand| {
                        reader
                            .hand(hand)
                            .filter(|st| cv1touch::hand::reporting(st.flags))
                            .map(|st| register::extrapolate(&st, now).rotation)
                    });
                    let _ = out.send(PoseFrame {
                        t_ns: now,
                        hmd: hmd.rotation,
                        touch,
                    });
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            let sampled = sampled.finish(|i| client.device(i));
            let end_universe = if universe != 0 {
                universe
            } else {
                let latest = client.devices();
                capture_universe(&latest, |d| client.universe(d))
            };
            (sampled.tracks, sampled.kinds, sampled.systems, end_universe)
        })
    };
    // the guided flow (with feedback) shows its own short instructions and keeps paths out of view
    let chatty = feedback.is_none();
    // an Enter typed before the recording started must not end it
    discard_typed_ahead();
    if chatty {
        println!(
            "logging {} (stops on Enter or Ctrl+C, keeping the data, or after {max_s} s)",
            rec.display()
        );
    }
    human_action(instructions);
    let mut feedback_error = feedback.as_mut().and_then(|hook| hook.started().err());
    let deadline = start + max_s * 1_000_000_000;
    let mut last_print = 0u64;
    let mut ticker = events::Ticker::new(EVENT_PERIOD);
    loop {
        if interrupted() || feedback_error.is_some() {
            break;
        }
        if let Some(hook) = feedback.as_mut() {
            for frame in frames_in.iter().flat_map(|rx| rx.try_iter()) {
                hook.pose(&frame);
            }
            match hook.poll() {
                Ok(true) => break,
                Ok(false) => {}
                Err(error) => {
                    feedback_error = Some(error);
                    break;
                }
            }
        }
        let wait = Duration::from_millis(if feedback.is_some() { 20 } else { 200 });
        let stop_early = capture_line_stops(next_line(wait));
        if stop_early || interrupted() {
            break;
        }
        let now = shm::now_ns();
        if now >= deadline {
            if let Some(hook) = feedback.as_mut() {
                feedback_error = hook.timed_out().err();
            }
            break;
        }
        if events::on() {
            if ticker.due() {
                let metrics = feedback
                    .as_ref()
                    .map_or(serde_json::Value::Null, |f| f.metrics());
                let elapsed = (now - start) as f64 * 1e-9;
                events::progress("capture", Some(elapsed), Some(max_s as f64), "", metrics);
            }
        } else if now - last_print >= 1_000_000_000 {
            last_print = now;
            let _ = write!(io::stdout(), "\r  {:5.1} s   ", (now - start) as f64 * 1e-9);
            let _ = io::stdout().flush();
        }
    }
    let end = shm::now_ns();
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    let (tracks, kinds, tracking_systems, end_universe) = sampler.join().unwrap_or_default();
    let universe = if universe != 0 {
        universe
    } else {
        end_universe
    };
    let tracking_bases = bases.finish();
    // Ctrl+C reaches the whole pipeline, `tee` included: stop the recording and keep the data
    // before printing anything, and print without panicking on a closed pipe
    let stopped = daemon_request(&guard.command, RECORD_STOP_TIMEOUT);
    let stopped_ok = stopped
        .as_ref()
        .is_ok_and(|reply| reply.starts_with("ok stopped "));
    if stopped_ok {
        guard.armed = false;
        if let Some(hook) = feedback.as_mut() {
            if let Err(error) = hook.stopped() {
                feedback_error.get_or_insert(error);
            }
        }
    }
    let kind = |serial: &str| kinds.get(serial).cloned().unwrap_or_default();
    let mut out = io::stdout();
    match &stopped {
        Ok(reply) if chatty => {
            let _ = writeln!(out, "\n{reply}");
        }
        Ok(reply) => {
            let _ = writeln!(out);
            if !stopped_ok {
                let _ = writeln!(io::stderr(), "cv1touch: {reply}");
            }
        }
        Err(e) => {
            let _ = writeln!(io::stderr(), "\ncv1touch: record stop failed: {e}");
        }
    }
    let Some(((reference, samples), rest)) = reference_first(tracks.into_iter().collect(), kind)
    else {
        let _ = writeln!(
            io::stderr(),
            "cv1touch: no reference controller or headset was tracked (log kept at {})",
            rec.display()
        );
        return Err(1);
    };
    if chatty {
        let _ = writeln!(
            out,
            "  {reference} ({}, the reference): {} poses",
            kind(&reference),
            samples.len()
        );
        for (serial, rows) in &rest {
            let _ = writeln!(out, "  {serial} ({}): {} poses", kind(serial), rows.len());
        }
    }
    let others = rest
        .iter()
        .map(|(serial, samples)| eval::RefTrack {
            serial: serial.clone(),
            samples: samples.clone(),
            kind: kind(serial),
        })
        .collect();
    let file = eval::TruthFile {
        format: eval::TRUTH_FORMAT.into(),
        version: 1,
        reference,
        universe_id: universe,
        windows: vec![("free".into(), start, end)],
        samples,
        others,
        tracking_bases,
        tracking_systems,
    };
    let truth_path = base.with_extension("truth.json");
    if let Err(e) = std::fs::write(
        &truth_path,
        serde_json::to_string(&file).unwrap_or_default(),
    ) {
        let _ = writeln!(io::stderr(), "cv1touch: {}: {e}", truth_path.display());
        return Err(1);
    }
    if chatty {
        let _ = writeln!(
            out,
            "recording {}\ntruth {}",
            rec.display(),
            truth_path.display()
        );
    }
    if feedback_error.is_some() {
        return Err(1);
    }
    if !stopped_ok {
        return Err(1);
    }
    Ok(base)
}

type PoseTrack = (String, Vec<[f64; 8]>);

/// The universe a capture is in: the headset's, which SteamVR goes by when several tracking
/// systems are present and the driver gives the Touches; otherwise another non-cv1touch device in
/// the headset's tracking system (or any non-cv1touch device when no headset is present).
fn capture_universe(devices: &[vr::Device], universe: impl Fn(&vr::Device) -> Option<u64>) -> u64 {
    if let Some(u) = devices
        .iter()
        .filter(|d| d.class == vr::CLASS_HMD)
        .find_map(|d| universe(d).filter(|&u| u != 0))
    {
        return u;
    }
    let hmd_system = devices
        .iter()
        .find(|d| d.class == vr::CLASS_HMD && !d.tracking_system.is_empty())
        .map(|d| d.tracking_system.as_str());
    devices
        .iter()
        .filter(|d| !d.serial.starts_with("CV1T-"))
        .filter(|d| hmd_system.is_none_or(|sys| d.tracking_system == sys))
        .find_map(|d| universe(d).filter(|&u| u != 0))
        .unwrap_or(0)
}

/// A capture's reference and the other tracks: a Lighthouse controller when one was tracked (the
/// one with the most poses), else the headset; never our own Touches, which SteamVR shows too.
/// The others in order of poses. None with neither.
fn reference_first(
    mut tracks: Vec<PoseTrack>,
    kind: impl Fn(&str) -> String,
) -> Option<(PoseTrack, Vec<PoseTrack>)> {
    tracks.sort_by_key(|t| std::cmp::Reverse(t.1.len()));
    let i = tracks
        .iter()
        .position(|t| kind(&t.0) == "controller")
        .or_else(|| tracks.iter().position(|t| kind(&t.0) == "hmd"))?;
    let reference = tracks.remove(i);
    Some((reference, tracks))
}

/// One device of a rig capture: its poses in the world frame.
struct RigDevice {
    name: String,
    /// The raw Lighthouse poses, for Index controllers (to fit a registration against a Touch).
    lighthouse: Option<Vec<eval::TruthSample>>,
    poses: Vec<eval::Published>,
}

/// `b` against `a` held rigidly to it: lag (b behind a), errors with slips segmented out.
fn rig_pair(a: &RigDevice, b: &RigDevice) {
    let truth: Vec<eval::TruthSample> = a
        .poses
        .iter()
        .map(|p| eval::TruthSample {
            t_ns: p.t_ns,
            pose: p.pose,
        })
        .collect();
    let (first, last) = (
        truth.first().map_or(0, |t| t.t_ns),
        truth.last().map_or(0, |t| t.t_ns),
    );
    let pubs: Vec<eval::Published> = b
        .poses
        .iter()
        .filter(|p| p.t_ns > first && p.t_ns < last)
        .copied()
        .collect();
    if pubs.len() < 1000 {
        println!(
            "  {} vs {}: overlap too short ({} poses)",
            b.name,
            a.name,
            pubs.len()
        );
        return;
    }
    let corr = eval::pick_hand([&[], &pubs], &truth).map_or(f64::NAN, |x| x.1);
    let params = eval::SegmentParams::default();
    let id = nalgebra::Isometry3::identity();
    let tr0 = eval::Truth {
        samples: &truth,
        world_from_lh: id,
        segments: eval::offset_segments(&pubs, &truth, &id, 0, &params),
    };
    let (lag, _) = eval::lag_ms(&pubs, &tr0, (-50, 50));
    if !lag.is_finite() {
        println!(
            "  {} vs {}: lag: unavailable (no comparable poses)",
            b.name, a.name
        );
        return;
    }
    let lag_ns = (lag * 1e6) as i64;
    let segs = eval::offset_segments(&pubs, &truth, &id, lag_ns, &params);
    let covered: u64 = segs.iter().map(|s| s.end_ns - s.start_ns).sum();
    let nseg = segs.len();
    let tr = eval::Truth {
        samples: &truth,
        world_from_lh: id,
        segments: segs,
    };
    let (e0, el) = (
        eval::errors(&pubs, &tr, 0),
        eval::errors(&pubs, &tr, lag_ns),
    );
    println!(
        "  {:>20} vs {:<20} corr {:.3} | lag {:+5.1} ms | as is: {:4.1}/{:4.1}/{:5.1} mm {:.2}/{:.2} deg | lag removed: {:4.1}/{:4.1}/{:5.1} mm {:.2} deg | {} poses, {} segment(s) over {:.0} s",
        b.name,
        a.name,
        corr,
        lag,
        e0.pos_median_mm,
        e0.pos_p90_mm,
        e0.pos_p99_mm,
        e0.rot_median_deg,
        e0.rot_p90_deg,
        el.pos_median_mm,
        el.pos_p90_mm,
        el.pos_p99_mm,
        el.rot_median_deg,
        e0.n,
        nseg,
        covered as f64 * 1e-9
    );
}

/// The pose of a series averaged over [a, b]: median translation, chordal-mean rotation.
fn mean_pose(poses: &[eval::Published], a: u64, b: u64) -> Option<nalgebra::Isometry3<f64>> {
    let set: Vec<&eval::Published> = poses
        .iter()
        .filter(|p| p.t_ns >= a && p.t_ns <= b)
        .collect();
    if set.len() < 20 {
        return None;
    }
    let med = |k: usize| {
        let mut v: Vec<f64> = set.iter().map(|p| p.pose.translation.vector[k]).collect();
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    let r = calib::motion::chordal_mean(&set.iter().map(|p| p.pose.rotation).collect::<Vec<_>>());
    Some(nalgebra::Isometry3::from_parts(
        nalgebra::Translation3::new(med(0), med(1), med(2)),
        r,
    ))
}

/// Holds: spans of at least `min_ns` in which `poses` moves less than 2 mm and 0.3 degrees from
/// the span's start; each is trimmed by a quarter second at both ends.
fn find_holds(poses: &[eval::Published], min_ns: u64) -> Vec<(u64, u64)> {
    let mut holds = Vec::new();
    let mut i = 0;
    while i < poses.len() {
        let start = poses[i];
        let mut j = i;
        while j + 1 < poses.len()
            && (poses[j + 1].pose.translation.vector - start.pose.translation.vector).norm() < 0.002
            && poses[j + 1].pose.rotation.angle_to(&start.pose.rotation) < 0.3f64.to_radians()
        {
            j += 1;
        }
        if poses[j].t_ns - start.t_ns >= min_ns {
            holds.push((start.t_ns + 250_000_000, poses[j].t_ns - 250_000_000));
            i = j + 1;
        } else {
            i += 1;
        }
    }
    holds
}

/// Static holds of a rig (`eval-capture --free`, the jig held still in many orientations): each
/// pair's relative pose per hold against one rigid offset fitted to all holds, and each device's
/// share of the scatter (three-cornered hat: pairwise variances add).
fn eval_holds(base: &Path) -> i32 {
    let run = || -> Result<(), String> {
        let x = align::load_registration(&align::registration_path())?
            .lighthouse_from_world
            .iso();
        println!("== with the installed registration");
        let fits = holds_report(base, &x, true)?;
        for (name, fit) in &fits {
            let d = fit.inverse() * x;
            println!("registration refit on the holds from {name}: differs from the installed one by {:.1} mm, {:.2} deg", d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees());
        }
        if let [(_, a), (_, b)] = fits.as_slice() {
            let d = a.inverse() * b;
            println!(
                "the two refits differ by {:.1} mm, {:.2} deg",
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees()
            );
            let mid = nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::from((a.translation.vector + b.translation.vector) * 0.5),
                a.rotation.slerp(&b.rotation, 0.5),
            );
            println!("== with the mean of the two refits");
            holds_report(base, &mid, false)?;
        }
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// The holds analysis under registration `x`; returns, per Touch, the registration fitted to the
/// hold means of the first Index and that Touch.
fn holds_report(
    base: &Path,
    x: &nalgebra::Isometry3<f64>,
    list: bool,
) -> Result<Vec<(String, nalgebra::Isometry3<f64>)>, String> {
    {
        let x = *x;
        let truth_path = base.with_extension("truth.json");
        let tf: eval::TruthFile = serde_json::from_str(
            &std::fs::read_to_string(&truth_path)
                .map_err(|e| format!("{}: {e}", truth_path.display()))?,
        )
        .map_err(|e| e.to_string())?;
        let mut devices: Vec<RigDevice> = Vec::new();
        for (serial, rows) in std::iter::once((tf.reference.clone(), tf.samples.clone())).chain(
            tf.others
                .iter()
                .filter(|o| o.kind != "base" && o.kind != "touch")
                .map(|o| (o.serial.clone(), o.samples.clone())),
        ) {
            let ts = eval::truth_samples(&rows);
            let poses = ts
                .iter()
                .map(|s| eval::Published {
                    t_ns: s.t_ns,
                    pose: x.inverse() * s.pose,
                    vel: nalgebra::Vector3::zeros(),
                    ang_vel_world: nalgebra::Vector3::zeros(),
                })
                .collect();
            let kind = if tf
                .others
                .iter()
                .any(|o| o.serial == serial && o.kind == "hmd")
            {
                "HMD"
            } else {
                "Index"
            };
            devices.push(RigDevice {
                name: format!("{kind} {serial}"),
                lighthouse: Some(ts),
                poses,
            });
        }
        for (h, poses) in engine_published(&base.with_extension("rec"))?
            .into_iter()
            .enumerate()
        {
            if poses.len() > 1000 {
                devices.push(RigDevice {
                    name: format!("Touch {}", ["left", "right"][h]),
                    lighthouse: None,
                    poses,
                });
            }
        }
        let holds = find_holds(&devices[0].poses, 1_500_000_000);
        let t0 = devices[0].poses.first().map_or(0, |p| p.t_ns);
        println!(
            "{} holds of the jig (from {})",
            holds.len(),
            devices[0].name
        );
        // per hold, each device's mean pose
        let means: Vec<Vec<Option<nalgebra::Isometry3<f64>>>> = holds
            .iter()
            .map(|&(a, b)| devices.iter().map(|d| mean_pose(&d.poses, a, b)).collect())
            .collect();
        if list {
            for (k, &(a, b)) in holds.iter().enumerate() {
                let have: Vec<&str> = devices
                    .iter()
                    .zip(&means[k])
                    .filter(|(_, m)| m.is_some())
                    .map(|(d, _)| d.name.as_str())
                    .collect();
                println!(
                    "  hold {k:2}: {:6.1}-{:6.1} s, {}",
                    (a - t0) as f64 * 1e-9,
                    (b - t0) as f64 * 1e-9,
                    have.join(", ")
                );
            }
        }
        // registrations fitted to the holds: the first Index against each Touch
        let mut fits = Vec::new();
        if let Some(lh) = devices[0].lighthouse.as_ref() {
            for (j, d) in devices
                .iter()
                .enumerate()
                .filter(|(_, d)| d.lighthouse.is_none())
            {
                let pairs: Vec<_> = holds
                    .iter()
                    .zip(&means)
                    .filter_map(|(&(a, b), m)| {
                        let raw: Vec<eval::Published> = lh
                            .iter()
                            .map(|s| eval::Published {
                                t_ns: s.t_ns,
                                pose: s.pose,
                                vel: nalgebra::Vector3::zeros(),
                                ang_vel_world: nalgebra::Vector3::zeros(),
                            })
                            .collect();
                        Some((mean_pose(&raw, a, b)?, m[j]?))
                    })
                    .collect();
                if let Ok(sol) = register::solve(
                    &pairs,
                    &register::Options {
                        min_pairs: 12,
                        ..register::Options::default()
                    },
                ) {
                    fits.push((d.name.clone(), sol.lighthouse_from_world));
                }
            }
        }
        let n = devices.len();
        // pairwise scatter about the fitted offset
        let mut var_t = vec![vec![f64::NAN; n]; n];
        let mut var_r = vec![vec![f64::NAN; n]; n];
        println!("pair scatter over holds about one fitted offset (rms, max):");
        for i in 0..n {
            for j in i + 1..n {
                let ys: Vec<nalgebra::Isometry3<f64>> = means
                    .iter()
                    .filter_map(|m| Some(m[i]?.inverse() * m[j]?))
                    .collect();
                if ys.len() < 4 {
                    continue;
                }
                let r =
                    calib::motion::chordal_mean(&ys.iter().map(|y| y.rotation).collect::<Vec<_>>());
                let tmean = ys
                    .iter()
                    .map(|y| y.translation.vector)
                    .sum::<nalgebra::Vector3<f64>>()
                    / ys.len() as f64;
                let dt: Vec<f64> = ys
                    .iter()
                    .map(|y| (y.translation.vector - tmean).norm() * 1e3)
                    .collect();
                let dr: Vec<f64> = ys
                    .iter()
                    .map(|y| y.rotation.angle_to(&r).to_degrees())
                    .collect();
                let rms =
                    |v: &[f64]| (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
                var_t[i][j] = rms(&dt).powi(2);
                var_r[i][j] = rms(&dr).powi(2);
                println!(
                    "  {:>20} - {:<20} {:2} holds: {:5.2} mm rms (max {:5.2}), {:5.3} deg rms (max {:5.3})",
                    devices[i].name,
                    devices[j].name,
                    ys.len(),
                    rms(&dt),
                    dt.iter().copied().fold(0.0, f64::max),
                    rms(&dr),
                    dr.iter().copied().fold(0.0, f64::max)
                );
            }
        }
        // three-cornered hat: v_ij = s_i + s_j, least squares over the pairs
        for (label, var, unit) in [("position", &var_t, "mm"), ("rotation", &var_r, "deg")] {
            let pairs: Vec<(usize, usize, f64)> = (0..n)
                .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
                .filter(|&(i, j)| var[i][j].is_finite())
                .map(|(i, j)| (i, j, var[i][j]))
                .collect();
            if pairs.len() < n {
                continue;
            }
            let mut a = nalgebra::DMatrix::<f64>::zeros(pairs.len(), n);
            let mut b = nalgebra::DVector::<f64>::zeros(pairs.len());
            for (k, &(i, j, v)) in pairs.iter().enumerate() {
                a[(k, i)] = 1.0;
                a[(k, j)] = 1.0;
                b[k] = v;
            }
            let Some(sol) = (a.transpose() * &a)
                .try_inverse()
                .map(|m| m * a.transpose() * b)
            else {
                continue;
            };
            let parts: Vec<String> = (0..n)
                .map(|i| format!("{} {:.2}", devices[i].name, sol[i].max(0.0).sqrt()))
                .collect();
            println!(
                "each device's own {label} scatter ({unit} rms): {}",
                parts.join(", ")
            );
            // with both systems twice over, errors one system shares across its devices (and the
            // registration's) cancel within same-system pairs: one more unknown for cross pairs
            let lighthouse = |i: usize| devices[i].lighthouse.is_some();
            let kinds = (0..n).filter(|&i| lighthouse(i)).count();
            if kinds >= 2 && n - kinds >= 2 && pairs.len() > n {
                let mut a = nalgebra::DMatrix::<f64>::zeros(pairs.len(), n + 1);
                let mut b = nalgebra::DVector::<f64>::zeros(pairs.len());
                for (k, &(i, j, v)) in pairs.iter().enumerate() {
                    a[(k, i)] = 1.0;
                    a[(k, j)] = 1.0;
                    if lighthouse(i) != lighthouse(j) {
                        a[(k, n)] = 1.0;
                    }
                    b[k] = v;
                }
                if let Some(sol) = (a.transpose() * &a)
                    .try_inverse()
                    .map(|m| m * a.transpose() * b)
                {
                    let parts: Vec<String> = (0..n)
                        .map(|i| format!("{} {:.2}", devices[i].name, sol[i].max(0.0).sqrt()))
                        .collect();
                    println!(
                        "  with a shared Lighthouse-vs-CV1 term ({:.2} {unit}): {}",
                        sol[n].max(0.0).sqrt(),
                        parts.join(", ")
                    );
                }
            }
        }
        Ok(fits)
    }
}

/// A rig capture (`eval-capture --free` with several controllers fixed together): every device
/// against every other. Errors are position median/p90/p99 and rotation median/p90.
fn eval_rig(base: &Path, replay: bool) -> i32 {
    let run = || -> Result<(), String> {
        let truth_path = base.with_extension("truth.json");
        let tf: eval::TruthFile = serde_json::from_str(
            &std::fs::read_to_string(&truth_path)
                .map_err(|e| format!("{}: {e}", truth_path.display()))?,
        )
        .map_err(|e| e.to_string())?;
        let reg = align::load_registration(&align::registration_path())?;
        let x = reg.lighthouse_from_world.iso();
        let mut devices = Vec::new();
        let refs: Vec<(String, Vec<[f64; 8]>)> =
            std::iter::once((tf.reference.clone(), tf.samples.clone()))
                .chain(
                    tf.others
                        .iter()
                        .filter(|o| o.kind != "base" && o.kind != "touch")
                        .map(|o| (o.serial.clone(), o.samples.clone())),
                )
                .collect();
        for (serial, rows) in refs {
            let ts = eval::truth_samples(&rows);
            let poses = ts
                .iter()
                .map(|s| eval::Published {
                    t_ns: s.t_ns,
                    pose: x.inverse() * s.pose,
                    vel: nalgebra::Vector3::zeros(),
                    ang_vel_world: nalgebra::Vector3::zeros(),
                })
                .collect();
            let kind = if tf
                .others
                .iter()
                .any(|o| o.serial == serial && o.kind == "hmd")
            {
                "HMD"
            } else {
                "Index"
            };
            devices.push(RigDevice {
                name: format!("{kind} {serial}"),
                lighthouse: Some(ts),
                poses,
            });
        }
        let hands = if replay {
            let cal = file::load(&file::default_path())?;
            let dir = track::factory::openhmd_config_dir();
            let r = track::replay::replay(
                &base.with_extension("rec"),
                &cal,
                &|l| track::factory::imu(&dir, l),
                &track::replay::Options::default(),
            )?;
            replay_warning(&r);
            r.hands
        } else {
            engine_published(&base.with_extension("rec"))?
        };
        for (h, poses) in hands.into_iter().enumerate() {
            if poses.len() > 1000 {
                devices.push(RigDevice {
                    name: format!("Touch {}", ["left", "right"][h]),
                    lighthouse: None,
                    poses,
                });
            }
        }
        for d in &devices {
            let span = d.poses.last().map_or(0, |p| p.t_ns) - d.poses.first().map_or(0, |p| p.t_ns);
            println!(
                "{}: {} poses over {:.1} s",
                d.name,
                d.poses.len(),
                span as f64 * 1e-9
            );
        }
        println!("with the installed registration (b vs a: b's pose against a's, the rig offset fitted):");
        for i in 0..devices.len() {
            for j in i + 1..devices.len() {
                rig_pair(&devices[i], &devices[j]);
            }
        }
        println!("Index vs Touch with a registration fitted to that pair (tracking alone):");
        for a in devices.iter().filter(|d| d.lighthouse.is_some()) {
            for b in devices.iter().filter(|d| d.lighthouse.is_none()) {
                let lh = a.lighthouse.as_ref().unwrap();
                let pairs: Vec<_> = b
                    .poses
                    .iter()
                    .filter_map(|p| Some((eval::interpolate(lh, p.t_ns)?, p.pose)))
                    .collect();
                match register::solve(
                    &pairs,
                    &register::Options {
                        min_pairs: 500,
                        ..register::Options::default()
                    },
                ) {
                    Ok(sol) => {
                        let d = sol.lighthouse_from_world.inverse() * x;
                        let fitted = RigDevice {
                            name: a.name.clone(),
                            lighthouse: None,
                            poses: lh
                                .iter()
                                .map(|s| eval::Published {
                                    t_ns: s.t_ns,
                                    pose: sol.lighthouse_from_world.inverse() * s.pose,
                                    vel: nalgebra::Vector3::zeros(),
                                    ang_vel_world: nalgebra::Vector3::zeros(),
                                })
                                .collect(),
                        };
                        print!(
                            "  (registration differs by {:.1} mm, {:.2} deg)",
                            d.translation.vector.norm() * 1e3,
                            d.rotation.angle().to_degrees()
                        );
                        println!();
                        rig_pair(&fitted, b);
                    }
                    Err(e) => println!("  {} vs {}: no fit ({e})", b.name, a.name),
                }
            }
        }
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Accuracy and latency of a capture (BASE.rec + BASE.truth.json) against its Lighthouse truth.
/// The engine's published poses per hand, from a recording's CONTROLLER_STATE records.
fn engine_published(rec: &Path) -> Result<[Vec<eval::Published>; 2], String> {
    let mut hands: [Vec<eval::Published>; 2] = [Vec::new(), Vec::new()];
    for rec in Reader::open(rec)? {
        if rec.rtype != recorder::CONTROLLER_STATE {
            continue;
        }
        let Some((h, st)) = recorder::decode_state(&rec.payload) else {
            continue;
        };
        // what SteamVR takes as a tracked pose: connected, with a position
        let tracked = cv1touch::ffi::CV1T_FLAG_CONNECTED | cv1touch::ffi::CV1T_FLAG_POSITION;
        if h > 1
            || st.flags & tracked != tracked
            || hands[h].last().is_some_and(|p| p.t_ns >= st.sample_host_ns)
        {
            continue;
        }
        hands[h].push(eval::published_from_state(&st));
    }
    Ok(hands)
}

/// Both Touches over a capture, for a registration: the poses the daemon published, when the
/// calibration has not been written since the capture ended (they are in the world frame the
/// calibration still has, and a daemon tracking throughout records no engine poses for a replay
/// to start from); otherwise the recording replayed under the installed calibration
/// (`replayed_now`), whose world frame the published poses may have turned away from.
fn capture_poses(base: &Path) -> Result<[Vec<eval::Published>; 2], String> {
    let rec = base.with_extension("rec");
    let modified = |p: &Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    let (Some(captured), Some(calibrated)) = (modified(&rec), modified(&file::default_path()))
    else {
        return replayed_now(base);
    };
    if !published_in_current_frame(captured, calibrated) {
        println!(
            "the calibration was written after this capture: replaying it under the installed one"
        );
        // a replay that tracks the controllers through most of what the daemon published; else
        // what it published, carried into the new calibration's world
        let replayed = replayed_now(base)?;
        let published = engine_published(&rec)?;
        let tracked = |h: usize| replayed[h].len() * 2 >= published[h].len();
        if replayed.iter().any(|h| !h.is_empty()) && (0..2).all(tracked) {
            return Ok(replayed);
        }
        return carried_now(&rec, published);
    }
    engine_published(&rec)
}

/// The poses the daemon published during a capture, carried into the installed calibration's
/// world frame: for a capture the replay cannot track (the daemon tracked throughout, so it
/// recorded no engine poses to start from), made under a calibration since replaced. The sensors
/// stay where they are mounted, so where each calibration puts them gives the change of frame.
/// `hands` are the poses the daemon published (`engine_published`).
fn carried_now(
    rec: &Path,
    mut hands: [Vec<eval::Published>; 2],
) -> Result<[Vec<eval::Published>; 2], String> {
    let then = file::recording_sensor_poses(rec)?;
    let now = file::sensor_poses(&file::load(&file::default_path())?);
    let w = file::world_change(&then, &now).ok_or_else(|| {
        format!(
            "{}: the replay found too little to track and the recording does not place two of the installed calibration's sensors",
            rec.display()
        )
    })?;
    if !w.within_tolerance() {
        return Err(format!(
            "the replay found too little to track, and the installed calibration has moved the sensors against each other since this capture (by up to {:.1} mm, {:.2} deg): capture again",
            w.worst_m * 1e3,
            w.worst_rad.to_degrees()
        ));
    }
    let change = w.change;
    println!(
        "the replay found too little to track (the daemon tracked throughout): carrying the poses it published into the installed calibration's world ({:.1} mm, {:.2} deg; sensors within {:.1} mm, {:.2} deg{})",
        change.translation.vector.norm() * 1e3,
        change.rotation.angle().to_degrees(),
        w.worst_m * 1e3,
        w.worst_rad.to_degrees(),
        w.left_out
            .as_ref()
            .map_or(String::new(), |s| format!("; {s}, which the calibration has moved, left out"))
    );
    for p in hands.iter_mut().flatten() {
        p.pose = change * p.pose;
        p.vel = change.rotation * p.vel;
        p.ang_vel_world = change.rotation * p.ang_vel_world;
    }
    Ok(hands)
}

/// The headset alignment `reg`, measured in the world frame of the calibration created at
/// `then_created`, carried by `change` (world_now <- world_then) into the frame of the one created
/// at `now_created`. Stations measured against other calibrations stay as they were.
fn carry_registration(
    reg: &mut align::Registration,
    change: &nalgebra::Isometry3<f64>,
    then_created: u64,
    now_created: u64,
) {
    reg.lighthouse_from_world =
        align::PoseEntry::from_iso(&(reg.lighthouse_from_world.iso() * change.inverse()));
    for m in reg
        .measured
        .iter_mut()
        .filter(|m| m.calibration_unix_s == then_created)
    {
        m.world_from_station = align::PoseEntry::from_iso(&(change * m.world_from_station.iso()));
        m.calibration_unix_s = now_created;
    }
}

/// The change of world frame from `then` to `now`, when the sensors both place (leaving out one
/// the newer calibration moved) agree within tolerance; else None.
fn unmoved_world_change(
    then: &file::CalibrationFile,
    now: &file::CalibrationFile,
) -> Option<file::WorldChange> {
    file::world_change(&file::sensor_poses(then), &file::sensor_poses(now))
        .filter(file::WorldChange::within_tolerance)
}

/// Carries the saved headset alignment at `reg_path` from calibration `then` into the one at
/// `cal_path`, when the sensors that stayed put agree. The hash of the file written, if it was.
fn carry_registration_file(
    then: &file::CalibrationFile,
    cal_path: &Path,
    reg_path: &Path,
) -> Result<Option<String>, String> {
    let now = file::load(cal_path)?;
    let Some(w) = unmoved_world_change(then, &now) else {
        println!("the sensors moved against each other: headset alignment must be redone");
        return Ok(None);
    };
    let mut reg = align::load_registration(reg_path)?;
    carry_registration(&mut reg, &w.change, then.created_unix_s, now.created_unix_s);
    align::save(reg_path, &reg)?;
    let written = cv1touch::setup::fingerprint(reg_path).map_err(|e| e.to_string())?;
    println!(
        "headset alignment carried into the new sensor calibration ({:.1} mm, {:.2} deg; sensors within {:.1} mm, {:.2} deg)",
        w.change.translation.vector.norm() * 1e3,
        w.change.rotation.angle().to_degrees(),
        w.worst_m * 1e3,
        w.worst_rad.to_degrees()
    );
    Ok(Some(written))
}

/// Whether the poses the daemon published during a capture (last written at `captured`) are in
/// the world frame of the calibration (last written at `calibrated`): yes unless the calibration
/// was written after the capture ended.
fn published_in_current_frame(
    captured: std::time::SystemTime,
    calibrated: std::time::SystemTime,
) -> bool {
    calibrated <= captured
}

/// Both Touches as the tracker follows them now: the recording replayed under the installed
/// calibration (for a capture from before the calibration last changed, whose published poses
/// are in a world frame the calibration has since turned away from).
fn replayed_now(base: &Path) -> Result<[Vec<eval::Published>; 2], String> {
    let cal = file::load(&file::default_path())?;
    replayed_with_calibration(base, &cal)
}

fn replayed_with_calibration(
    base: &Path,
    cal: &file::CalibrationFile,
) -> Result<[Vec<eval::Published>; 2], String> {
    let dir = track::factory::openhmd_config_dir();
    let r = track::replay::replay(
        &base.with_extension("rec"),
        cal,
        &|l| track::factory::imu(&dir, l),
        &track::replay::Options {
            apply_recorded_poses: false,
            ..Default::default()
        },
    )?;
    replay_warning(&r);
    Ok(r.hands)
}

fn replay_warning(r: &track::replay::Replay) {
    if let Some(message) = &r.stopped {
        eprintln!("cv1touch: {message}");
    }
}

fn eval_cmd(base: &Path) -> i32 {
    match engine_published(&base.with_extension("rec")) {
        Ok(hands) => eval_report(base, &hands),
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Parses `cv1touch track` options into replay options: --offset-ms X and --set key=value for
/// tracker parameters.
fn track_options(args: &[&str]) -> Result<track::replay::Options, String> {
    let mut o = track::replay::Options::default();
    let mut it = args.iter();
    while let Some(flag) = it.next() {
        let val = it.next().ok_or_else(|| format!("{flag} needs a value"))?;
        match *flag {
            "--offset-ms" => {
                o.exposure_offset_ns = (val
                    .parse::<f64>()
                    .map_err(|e| format!("--offset-ms: {e}"))?
                    * 1e6) as i64
            }
            "--set" => {
                let (k, v) = val.split_once('=').ok_or("--set takes key=value")?;
                let v: f64 = v.parse().map_err(|e| format!("--set {k}: {e}"))?;
                let p = &mut o.params;
                match k {
                    "gyro" => p.noise.gyro = v,
                    "accel" => p.noise.accel = v,
                    "gyro_bias" => p.noise.gyro_bias = v,
                    "accel_bias" => p.noise.accel_bias = v,
                    "accel_per_accel" => p.noise.accel_per_accel = v,
                    "accel_per_rate" => p.noise.accel_per_rate = v,
                    "sigma_px" => p.fit.update.sigma_px = v,
                    "huber_k" => p.fit.update.huber_k = v,
                    "gate" => p.fit.assoc.gate = v,
                    "max_px" => p.fit.assoc.max_px = v,
                    "merge_px" => p.fit.assoc.merge_px = v,
                    "margin" => p.fit.assoc.margin = v,
                    "min_facing" => p.fit.assoc.min_facing = v,
                    "min_leds" => p.fit.min_leds = v as usize,
                    "inlier_px" => p.fit.inlier_px = v,
                    "max_correction" => p.fit.max_correction = v,
                    "unexplained_ratio" => p.fit.unexplained_ratio = v,
                    "lost_ms" => p.lost_after_ns = (v * 1e6) as u64,
                    _ => return Err(format!("unknown tracker parameter {k}")),
                }
            }
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(o)
}

type UnlabelledSlices = BTreeMap<String, Vec<(usize, Vec<nalgebra::Vector2<f64>>)>>;

/// Each sensor's unlabelled blobs in ten consecutive time slices of a recording, with frame counts.
fn unlabelled_slices(rec: &Path) -> Result<UnlabelledSlices, String> {
    let mut frames: Vec<(String, u64, Vec<nalgebra::Vector2<f64>>)> = Vec::new();
    for r in Reader::open(rec)? {
        if r.rtype != recorder::FRAME_OBS {
            continue;
        }
        let Some((info, bl)) = recorder::decode_frame_obs(&r.payload) else {
            continue;
        };
        frames.push((
            cv1touch::engine::cstr_field(&info.serial),
            info.frame_start_host_ns,
            bl.iter()
                .filter(|b| b.led_id < 0)
                .map(|b| nalgebra::Vector2::new(b.x as f64, b.y as f64))
                .collect(),
        ));
    }
    let (t0, t1) = (
        frames.iter().map(|f| f.1).min().unwrap_or(0),
        frames.iter().map(|f| f.1).max().unwrap_or(0),
    );
    let span = (t1 - t0).max(1);
    let mut out = UnlabelledSlices::new();
    for (serial, t, blobs) in frames {
        let slots = out
            .entry(serial)
            .or_insert_with(|| vec![(0, Vec::new()); 10]);
        let k = (((t - t0) as u128 * 10 / span as u128) as usize).min(9);
        slots[k].0 += 1;
        slots[k].1.extend(blobs);
    }
    Ok(out)
}

/// Landmarks are kept only where a Lighthouse base station projects (other emitters in a room
/// get moved); the stations' poses come from SteamVR.
fn landmarks_learn(rec: &Path, write: bool) -> i32 {
    let run = || -> Result<(), String> {
        let client = vr::Client::connect()?;
        let poses = client.raw_poses();
        let stations: Vec<nalgebra::Isometry3<f64>> = client
            .devices()
            .into_iter()
            .filter(|d| {
                d.class == vr::CLASS_TRACKING_REFERENCE && d.tracking_system == "lighthouse"
            })
            .filter_map(|d| poses.get(d.index as usize).copied().flatten())
            .collect();
        drop(client);
        let cal = file::load(&file::default_path())?;
        let x = align::load_registration(&align::registration_path())?
            .lighthouse_from_world
            .iso();
        let (models, _) = track::refine::recording_models(rec)?;
        let near_station = |serial: &str, l: &track::landmarks::Landmark| -> bool {
            let (Some(e), Some(m)) = (cal.sensor(serial), models.get(serial)) else {
                return false;
            };
            let w = calib::iso_from_xyzw(e.orient_xyzw, e.pos);
            stations.iter().any(|st| {
                let pc = w.inverse() * (x.inverse() * calib::stations::station_point(st, 0.0));
                pc.z > 0.0
                    && m.project(&pc.coords)
                        .is_some_and(|uv| (uv - nalgebra::Vector2::new(l.x, l.y)).norm() < 15.0)
            })
        };
        let mut all = Vec::new();
        for (serial, slices) in unlabelled_slices(rec)? {
            let found: Vec<_> = track::landmarks::learn(&serial, &slices, 0.03)
                .into_iter()
                .filter(|l| near_station(&serial, l))
                .collect();
            for l in &found {
                println!(
                    "{serial}: landmark at ({:.2}, {:.2}), in {:.1}% of frames",
                    l.x,
                    l.y,
                    l.seen * 100.0
                );
            }
            all.extend(found);
        }
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        let f = track::landmarks::LandmarkFile {
            format: track::landmarks::FORMAT.into(),
            version: 1,
            created_unix_s: unix_now(),
            source: rec.display().to_string(),
            landmarks: all,
        };
        let path = track::landmarks::default_path();
        let b = align::save(&path, &f)?;
        println!("wrote {}{}", path.display(), backup_note(&b));
        Ok(())
    };
    run().map_or_else(
        |e| {
            eprintln!("cv1touch: {e}");
            1
        },
        |()| 0,
    )
}

/// Replays a recording's frames through the landmark monitor: each sensor's shift per window.
fn landmarks_check(rec: &Path) -> i32 {
    let run = || -> Result<(), String> {
        let f = track::landmarks::load(&track::landmarks::default_path())?;
        let mut m = track::landmarks::Monitor::new(f.landmarks, 30_000_000_000);
        for r in Reader::open(rec)? {
            if r.rtype != recorder::FRAME_OBS {
                continue;
            }
            let Some((info, bl)) = recorder::decode_frame_obs(&r.payload) else {
                continue;
            };
            let blobs: Vec<nalgebra::Vector2<f64>> = bl
                .iter()
                .filter(|b| b.led_id < 0)
                .map(|b| nalgebra::Vector2::new(b.x as f64, b.y as f64))
                .collect();
            if let Some(shifts) = m.frame(
                &cv1touch::engine::cstr_field(&info.serial),
                info.frame_start_host_ns,
                &blobs,
                20,
            ) {
                let parts: Vec<String> = shifts
                    .iter()
                    .map(|s| {
                        format!(
                            "{} ({:+.2}, {:+.2}) px over {}",
                            s.serial, s.shift.x, s.shift.y, s.landmarks
                        )
                    })
                    .collect();
                println!("{}", parts.join("; "));
            }
        }
        Ok(())
    };
    run().map_or_else(
        |e| {
            eprintln!("cv1touch: {e}");
            1
        },
        |()| 0,
    )
}

/// Registration from a rig capture's static holds: each Touch's tracked pose against the
/// reference controller's, per hold, fitted (one fit per Touch, their mean taken). The sensors
/// are left as they are.
/// A capture's Lighthouse track by serial, or the headset's with "hmd" (the capture's own
/// reference when None): (serial, samples).
fn resolve_lighthouse_serial<'a>(
    requested: &str,
    serials: impl Iterator<Item = &'a str>,
) -> Result<Option<&'a str>, String> {
    let mut candidates = Vec::new();
    for serial in serials {
        if serial == requested {
            return Ok(Some(serial));
        }
        if serial.eq_ignore_ascii_case(requested) && !candidates.contains(&serial) {
            candidates.push(serial);
        }
    }
    if candidates.len() > 1 {
        return Err(format!(
            "Lighthouse serial {requested} matches more than one recorded device: {}; use one of those exact spellings",
            candidates.join(", ")
        ));
    }
    Ok(candidates.first().copied())
}

fn truth_track(
    tf: &eval::TruthFile,
    which: Option<&str>,
) -> Result<(String, Vec<eval::TruthSample>), String> {
    let Some(which) = which else {
        return Ok((tf.reference.clone(), tf.truth()));
    };
    let selected = resolve_lighthouse_serial(
        which,
        std::iter::once(tf.reference.as_str()).chain(tf.others.iter().map(|o| o.serial.as_str())),
    )?;
    if selected == Some(tf.reference.as_str()) {
        return Ok((tf.reference.clone(), tf.truth()));
    }
    let track = match selected {
        Some(serial) => tf.others.iter().find(|o| o.serial == serial),
        None if which == "hmd" => tf.others.iter().find(|o| o.kind == "hmd"),
        None => None,
    };
    match track {
        Some(track) => Ok((track.serial.clone(), eval::truth_samples(&track.samples))),
        // The headset is always recorded; when absent from others it is the reference.
        None if which == "hmd" => Ok((tf.reference.clone(), tf.truth())),
        None => Err(format!("the capture has no Lighthouse track {which}")),
    }
}

// Resolve typed names at the capture boundary; saved SteamVR names keep their spelling.
fn capture_tracking_base(
    tf: &eval::TruthFile,
    requested: Option<&str>,
    reference: &str,
) -> Result<Option<String>, String> {
    match requested {
        Some(serial) => {
            let selected = resolve_lighthouse_serial(
                serial,
                tf.others
                    .iter()
                    .filter(|o| o.kind == "base")
                    .map(|o| o.serial.as_str()),
            )?;
            Ok(Some(selected.unwrap_or(serial).to_string()))
        }
        None => Ok(tf.tracking_bases.get(reference).cloned()),
    }
}

fn register_holds(base: &Path, write: bool, reference: Option<&str>) -> i32 {
    register_from_capture(base, write, reference, false)
}

/// The mean of some poses' positions (raw, m): a registration's play area.
fn mean_position<'a>(
    poses: impl Iterator<Item = &'a nalgebra::Isometry3<f64>>,
) -> Option<[f64; 3]> {
    let (sum, n) = poses.fold((nalgebra::Vector3::zeros(), 0usize), |(s, n), p| {
        (s + p.translation.vector, n + 1)
    });
    (n > 0).then(|| (sum / n as f64).into())
}

/// Each pair's Touch in the reference's frame under `x`, by the reference's heading in the world
/// (`world_x` turns the reference into the world), for `register::stir_radius`.
fn held_by_heading(
    pairs: &[(nalgebra::Isometry3<f64>, nalgebra::Isometry3<f64>)],
    world_x: &nalgebra::Isometry3<f64>,
    x: &nalgebra::Isometry3<f64>,
) -> Vec<(f64, nalgebra::Vector3<f64>)> {
    pairs
        .iter()
        .map(|(l, c)| {
            let fwd = (world_x.inverse() * l).rotation * -nalgebra::Vector3::z();
            (
                fwd.x.atan2(-fwd.z),
                (l.inverse() * x * c).translation.vector,
            )
        })
        .collect()
}

/// The history holds this many of a universe's layouts before a registration stops looking for
/// more in earlier captures.
const LAYOUTS_FROM_CAPTURES_BELOW: usize = 8;

/// The base station layouts earlier captures in the state directory saw in universe `universe`
/// (each capture's stations halfway through it), with when each was made, oldest first. Only the
/// base stations' tracks are read; the rest of each file is passed over.
fn capture_layouts(universe: u64) -> Vec<(u64, align::Stations)> {
    use serde::de::{Deserializer, IgnoredAny, MapAccess, Visitor};
    /// A track of the truth file's `others`: its samples kept only for a base station, whose
    /// serial the file writes before them.
    struct Track {
        serial: String,
        kind: String,
        samples: Option<Vec<[f64; 8]>>,
    }
    impl<'de> serde::Deserialize<'de> for Track {
        fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Track, D::Error> {
            struct V;
            impl<'de> Visitor<'de> for V {
                type Value = Track;
                fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                    f.write_str("a track")
                }
                fn visit_map<A: MapAccess<'de>>(self, mut m: A) -> Result<Track, A::Error> {
                    let mut t = Track {
                        serial: String::new(),
                        kind: String::new(),
                        samples: None,
                    };
                    while let Some(k) = m.next_key::<String>()? {
                        match k.as_str() {
                            "serial" => t.serial = m.next_value()?,
                            "kind" => t.kind = m.next_value()?,
                            "samples" if t.serial.starts_with("LHB-") => {
                                t.samples = Some(m.next_value()?)
                            }
                            _ => {
                                m.next_value::<IgnoredAny>()?;
                            }
                        }
                    }
                    Ok(t)
                }
            }
            d.deserialize_map(V)
        }
    }
    #[derive(serde::Deserialize)]
    struct Capture {
        universe_id: u64,
        #[serde(default)]
        others: Vec<Track>,
    }
    let Ok(dir) = std::fs::read_dir(state_dir()) else {
        return Vec::new();
    };
    let mut seen = std::collections::BTreeSet::new();
    let mut v: Vec<(u64, align::Stations)> = dir
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().ends_with(".truth.json"))
        // a capture linked under another name is read once
        .filter(|e| seen.insert(std::fs::canonicalize(e.path()).unwrap_or_else(|_| e.path())))
        .filter_map(|e| {
            let path = e.path();
            let at = std::fs::metadata(&path)
                .ok()?
                .modified()
                .ok()?
                .duration_since(std::time::UNIX_EPOCH)
                .ok()?
                .as_secs();
            let c: Capture =
                serde_json::from_reader(std::io::BufReader::new(std::fs::File::open(&path).ok()?))
                    .ok()?;
            let stations: align::Stations = c
                .others
                .iter()
                .filter(|t| t.kind == "base")
                .filter_map(|t| {
                    let s = eval::truth_samples(t.samples.as_ref()?);
                    Some((t.serial.clone(), s.get(s.len() / 2)?.pose))
                })
                .collect();
            (c.universe_id == universe && stations.len() >= 2).then_some((at, stations))
        })
        .collect();
    v.sort_by_key(|(at, _)| *at);
    v
}

/// A base station a capture's registration measures stays within this of where it was halfway
/// through the capture (SteamVR reports a station it has not moved to well under it).
const STATION_STILL_M: f64 = 0.0005;
const STATION_STILL_DEG: f64 = 0.05;

/// The base stations a registration fitted as `x` from capture `tf` measures, and that one
/// alone: the station SteamVR tracked `reference` from throughout (`tracking_base`), if it left
/// that station still; then those of `previous` it keeps (`align::merge_measured`). A capture that
/// measures none would drop them all, so while `previous` holds one against this calibration it
/// is refused, in one line for `cv1touch setup` to show.
fn capture_measurements(
    tf: &eval::TruthFile,
    tracking_base: Option<&str>,
    reference: &str,
    x: &nalgebra::Isometry3<f64>,
    previous: &[align::MeasuredStation],
    calibration_unix_s: u64,
) -> Result<(Option<align::MeasuredStation>, Vec<align::MeasuredStation>), String> {
    if !tracked_by_stations(tf, reference) {
        println!("base stations do not track {reference}: no station measured");
        return Ok((None, Vec::new()));
    }
    let track = |serial: &str| {
        let o = tf
            .others
            .iter()
            .find(|o| o.kind == "base" && o.serial == serial)?;
        let s = eval::truth_samples(&o.samples);
        Some((s.get(s.len() / 2)?.pose, eval::spread(&s)?))
    };
    let why = match tracking_base {
        Some(b) => match track(b) {
            Some((p, (m, r))) if m <= STATION_STILL_M && r <= STATION_STILL_DEG.to_radians() => {
                println!("SteamVR tracked {reference} from base station {b} throughout: the registration measures where that station is");
                let now =
                    align::MeasuredStation::from_fit(b, x, &p, unix_now(), calibration_unix_s);
                let merged = align::merge_measured(previous, Some(now.clone()), calibration_unix_s);
                return Ok((Some(now), merged));
            }
            Some((_, (m, r))) => format!("SteamVR moved base station {b}, which it tracked {reference} from, by up to {:.1} mm, {:.2} deg during the capture", m * 1e3, r.to_degrees()),
            None => format!("base station {b} is not among the stations this capture recorded"),
        },
        None => format!("SteamVR's log does not say which base station tracked {reference} throughout the capture"),
    };
    if previous
        .iter()
        .any(|m| m.calibration_unix_s == calibration_unix_s)
    {
        return Err(format!("{why}: no station measured, so the registration is unchanged and keeps the stations measured before; log again"));
    }
    println!("{why}: no station measured");
    Ok((None, Vec::new()))
}

/// Whether base stations tracked a device of the capture (`align::lighthouse_tracked`).
fn tracked_by_stations(tf: &eval::TruthFile, serial: &str) -> bool {
    let system = tf.tracking_systems.get(serial).map_or("", String::as_str);
    align::lighthouse_tracked(system, serial)
}

/// The base stations of a capture whose reference they tracked: none for a reference another
/// tracking system tracked, even with stations in the room tracking other devices.
fn capture_stations(tf: &eval::TruthFile, reference: &str) -> align::Stations {
    if tracked_by_stations(tf, reference) {
        truth_stations(tf)
    } else {
        Vec::new()
    }
}

/// Registration from a capture in which the Touches moved rigidly with the reference (pressed to
/// the headset while the wearer turns, looks up and down and tilts): every 20 ms a pair.
fn initial_registration(universe_id: u64) -> align::Registration {
    align::Registration {
        format: align::REGISTRATION_FORMAT.into(),
        version: align::VERSION,
        created_unix_s: unix_now(),
        lighthouse_from_world: align::PoseEntry::from_iso(&nalgebra::Isometry3::identity()),
        universe_id,
        touch: String::new(),
        reference: String::new(),
        reference_system: String::new(),
        pairs: 0,
        pos_rms_mm: 0.0,
        rot_rms_deg: 0.0,
        stations: Vec::new(),
        play_area: None,
        tracking_base: None,
        measured: Vec::new(),
    }
}

fn register_headset() -> i32 {
    let base = match capture_free(150,
        "Headset registration: logging runs from now, for up to 150 s; the fit keeps only the stretch in\n\
         which both Touches moved rigidly with the headset, so take your time. Press each Touch firmly to a side\n\
         of the headset, away from its tracking surface. Turn two slow circles each way, then nod and tilt your\n\
         head repeatedly. Keep the Touches attached for the entire motion; release them, then press Enter.\n\
         No reference controller is needed (cv1touch setup paces the same thing with haptic pulses).") {
        Ok(base) => base,
        Err(code) => return code,
    };
    let code = register_follow(&base, true, Some("hmd"), None);
    if code == 0 {
        send("alignment reload")
    } else {
        code
    }
}

fn register_follow(
    base: &Path,
    write: bool,
    reference: Option<&str>,
    tracking_base: Option<&str>,
) -> i32 {
    register_from_capture_with(base, write, reference, true, true, tracking_base, &COMMAND)
}

fn register_from_capture(base: &Path, write: bool, reference: Option<&str>, follow: bool) -> i32 {
    register_from_capture_with(base, write, reference, follow, true, None, &COMMAND)
}

/// What writes a registration, for its line in the alignment history, and where the line
/// saying how far it moves the controllers goes: the headset stage of `cv1touch setup` shows it
/// while the fit's own output goes to the stage's log.
struct Writer<'a> {
    stage: &'static str,
    say: &'a dyn Fn(&str),
}

const COMMAND: Writer = Writer {
    stage: "register",
    say: &|line| println!("{line}"),
};

fn registration_seed(
    path: &Path,
    universe_id: u64,
    reuse: bool,
) -> Result<(bool, align::Registration), String> {
    let had_registration = reuse && path.exists();
    let reg = if had_registration {
        align::load_registration(path)?
    } else {
        initial_registration(universe_id)
    };
    Ok((had_registration, reg))
}

/// Median time step between consecutive pairs (ns).
fn median_step_ns(pairs: &[(u64, nalgebra::Isometry3<f64>, nalgebra::Isometry3<f64>)]) -> u64 {
    let mut steps: Vec<u64> = pairs
        .windows(2)
        .map(|w| w[1].0.saturating_sub(w[0].0))
        .filter(|&d| d > 0)
        .collect();
    if steps.is_empty() {
        return 0;
    }
    steps.sort_unstable();
    steps[steps.len() / 2]
}

/// Searches for the relative timestamp shift `lag_ns` (where `reference` at `t + lag_ns` lines up
/// with Touch at `t`) minimizing held-offset spread under `rough`. Searches `+-100 ms` at 2 ms
/// resolution (centered on `center_ns` when coarse lag compensation shifted the bootstrap window).
fn search_lag_ns(
    span: &[(u64, nalgebra::Isometry3<f64>, nalgebra::Isometry3<f64>)],
    ref_samples: &[eval::TruthSample],
    rough: &nalgebra::Isometry3<f64>,
    center_ns: i64,
) -> i64 {
    let rot_w = register::Options::default().rot_weight_m;
    let spread = |lag_ns: i64| {
        let shifted: Vec<_> = span
            .iter()
            .filter_map(|p| {
                let t_ref = p.0.checked_add_signed(lag_ns)?;
                Some((eval::interpolate(ref_samples, t_ref)?, p.2))
            })
            .collect();
        if shifted.len() < 10 {
            return f64::INFINITY;
        }
        let (_, pos, rot) = register::check(&shifted, rough);
        pos.powi(2) + (rot.to_radians() * rot_w).powi(2)
    };
    (-50..=50)
        .map(|k| center_ns + k as i64 * 2_000_000)
        .min_by(|a, b| spread(*a).total_cmp(&spread(*b)))
        .unwrap_or(center_ns)
}

/// `tracking_base` names the base station SteamVR tracked the reference from throughout the
/// capture, for a capture whose truth does not record it (made before captures recorded it).
fn register_from_capture_with(
    base: &Path,
    write: bool,
    reference: Option<&str>,
    follow: bool,
    reuse: bool,
    tracking_base: Option<&str>,
    writer: &Writer,
) -> i32 {
    let run = || -> Result<(), String> {
        let truth_path = base.with_extension("truth.json");
        let tf: eval::TruthFile = serde_json::from_str(
            &std::fs::read_to_string(&truth_path)
                .map_err(|e| format!("{}: {e}", truth_path.display()))?,
        )
        .map_err(|e| e.to_string())?;
        let reg_path = align::registration_path();
        let (had_registration, mut reg) = registration_seed(&reg_path, tf.universe_id, reuse)?;
        let (ref_serial, ref_samples) = truth_track(&tf, reference)?;
        println!("reference {ref_serial}");
        let lighthouse = tracked_by_stations(&tf, &ref_serial);
        let tracking_base = capture_tracking_base(&tf, tracking_base, &ref_serial)?;
        let holds = calib::rig::holds(&ref_samples, 1_500_000_000);
        let published = capture_poses(base)?;
        // the registration as the daemon applied it during the capture: followed through any
        // re-solve of the universe since it was made
        let stations = capture_stations(&tf, &ref_serial);
        // SteamVR's layouts so far, with those earlier captures and this one saw: they place the
        // stations no registration measured
        let mut history = align::load_layouts(&align::layouts_path());
        let earlier =
            if lighthouse && history.of(tf.universe_id).len() < LAYOUTS_FROM_CAPTURES_BELOW {
                capture_layouts(tf.universe_id)
            } else {
                Vec::new()
            };
        let captured_at = std::fs::metadata(&truth_path)
            .and_then(|m| m.modified())
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map_or_else(unix_now, |d| d.as_secs());
        let added = earlier
            .iter()
            .filter(|(at, l)| history.record(tf.universe_id, *at, l))
            .count()
            + usize::from(history.record(tf.universe_id, captured_at, &stations));
        let layouts = history.of(tf.universe_id);
        // a registration as the daemon applies it now: followed through any re-solve of the
        // universe since it was made
        let applied = |r: &align::Registration| {
            let by_base = tracking_base
                .as_deref()
                .and_then(|b| r.follow_base(b, &stations, &r.station_map(&layouts)));
            match (by_base, r.follow(&stations)) {
                (Some(f), _) => (f.now_from_then * r.lighthouse_from_world.iso(), None),
                (None, Some(shift)) => (
                    shift.now_from_then * r.lighthouse_from_world.iso(),
                    Some(shift),
                ),
                (None, None) => (r.lighthouse_from_world.iso(), None),
            }
        };
        let (x0, shift) = applied(&reg);
        if let Some(shift) = shift {
            let s = shift.now_from_then;
            let play = reg.play_area_point();
            println!("the universe had moved {:.1} mm, {:.2} deg in the play area since the installed registration (stations disagreeing there by {:.1} mm rms)", (s * play - play).norm() * 1e3, s.rotation.angle().to_degrees(), shift.residual_m * 1e3);
        }
        let mut fits = Vec::new();
        let mut held_pairs = Vec::new();
        // the fit's rotation test, when it is why no stretch on the reference was found
        let mut turned_too_little = None;
        let options = if follow {
            register::Options::headset()
        } else {
            register::Options {
                min_pairs: 12,
                ..register::Options::default()
            }
        };
        for (h, pubs) in published.iter().enumerate() {
            let pairs: Vec<_> = if follow {
                // the IMU's 500 Hz outputs, one in ten, over the stretch the Touch stayed on the
                // reference: found under the installed registration, then again under a first fit
                let sample_timed = |lag_ns: i64| -> Vec<(
                    u64,
                    nalgebra::Isometry3<f64>,
                    nalgebra::Isometry3<f64>,
                )> {
                    pubs.iter()
                        .step_by(10)
                        .filter_map(|p| {
                            let t_ref = p.t_ns.checked_add_signed(lag_ns)?;
                            Some((p.t_ns, eval::interpolate(&ref_samples, t_ref)?, p.pose))
                        })
                        .collect()
                };
                let mut coarse_lag_ns = 0i64;
                let mut timed = sample_timed(0);
                let t0 = ref_samples.first().map_or(0, |s| s.t_ns);
                let first_span = if had_registration {
                    register::rigid_span(&timed, &x0, &register::Rigid::default()).map(Ok)
                } else {
                    None
                }
                .unwrap_or_else(|| {
                    match register::bootstrap_span(&timed) {
                        Ok(span) => Ok(span),
                        Err(err) => {
                            // Wireless links (Quest via Steam Link / Virtual Desktop / ALVR) can
                            // lag the headset stream by 30-80 ms relative to USB CV1 sensors; try
                            // frame-independent angular-speed lag alignment before giving up.
                            let (shift, corr) = register::estimate_timed_lag(&timed, 8);
                            let step_ns = median_step_ns(&timed);
                            if corr >= 0.7 && shift != 0 && step_ns > 0 {
                                let shifted_lag = shift as i64 * step_ns as i64;
                                let shifted = sample_timed(shifted_lag);
                                match register::bootstrap_span(&shifted) {
                                    Ok(span) => {
                                        coarse_lag_ns = shifted_lag;
                                        timed = shifted;
                                        Ok(span)
                                    }
                                    Err(_) => Err(err),
                                }
                            } else {
                                Err(err)
                            }
                        }
                    }
                });
                let first = match first_span {
                    Ok(first) => first,
                    Err(refusal) => {
                        println!(
                            "Touch {}: {}",
                            ["left", "right"][h],
                            refusal
                                .as_deref()
                                .unwrap_or("never moved with the reference")
                        );
                        turned_too_little = turned_too_little.or(refusal);
                        continue;
                    }
                };
                if first.is_empty() {
                    continue;
                }
                let first_t = (timed[first.start].0, timed[first.end - 1].0);
                let rough = register::solve(
                    &timed[first.clone()]
                        .iter()
                        .map(|p| (p.1, p.2))
                        .collect::<Vec<_>>(),
                    &options,
                )?;
                // the two streams' stamps lined up: the shift that holds the offset steadiest
                let lag_ns = search_lag_ns(
                    &timed[first.clone()],
                    &ref_samples,
                    &rough.lighthouse_from_world,
                    coarse_lag_ns,
                );
                let timed = sample_timed(lag_ns);
                let tight = register::Rigid {
                    tol_m: 0.015,
                    tol_rad: 3f64.to_radians(),
                    ..register::Rigid::default()
                };
                let r = register::rigid_span(&timed, &rough.lighthouse_from_world, &tight)
                    .unwrap_or_else(|| {
                        let start = timed.partition_point(|p| p.0 < first_t.0);
                        let end = timed.partition_point(|p| p.0 <= first_t.1);
                        start..end
                    });
                if r.is_empty() {
                    println!(
                        "Touch {}: no aligned samples after shifting timestamps",
                        ["left", "right"][h]
                    );
                    continue;
                }
                let secs = |i: usize| (timed[i].0.saturating_sub(t0)) as f64 * 1e-9;
                println!("Touch {}: on the reference from {:.1} s to {:.1} s; the reference's stamps {} ours by {:.0} ms", ["left", "right"][h], secs(r.start), secs(r.end - 1), if lag_ns >= 0 { "trail" } else { "lead" }, lag_ns.abs() as f64 * 1e-6);
                timed[r].iter().map(|p| (p.1, p.2)).collect()
            } else {
                holds
                    .iter()
                    .filter_map(|&(a, b, l)| Some((l, mean_pose(pubs, a, b)?)))
                    .collect()
            };
            if pairs.len() < options.min_pairs {
                continue;
            }
            let sol = register::solve(&pairs, &options)?;
            if sol.inliers * 5 < sol.pairs * 4 || sol.pos_rms_m > 0.010 || sol.rot_rms_deg > 3.0 {
                return Err(format!("Touch {}: registration rejected ({:.1} mm, {:.2} deg, {} of {} inliers); hold firmly and repeat", ["left", "right"][h], sol.pos_rms_m * 1e3, sol.rot_rms_deg, sol.inliers, sol.pairs));
            }
            let d = sol.lighthouse_from_world.inverse() * x0;
            println!(
                "Touch {} ({} {}): {:.1} mm, {:.2} deg rms",
                ["left", "right"][h],
                pairs.len(),
                if follow { "pairs" } else { "holds" },
                sol.pos_rms_m * 1e3,
                sol.rot_rms_deg
            );
            if had_registration {
                println!(
                    "  differs from the installed registration by {:.1} mm, {:.2} deg",
                    d.translation.vector.norm() * 1e3,
                    d.rotation.angle().to_degrees()
                );
            } else {
                println!("  initial registration from this capture");
            }
            if follow && had_registration {
                println!(
                    "  stir (radius of the circle it seems to trace as you turn): {:.1} mm as it was, {:.1} mm with this fit",
                    register::stir_radius(&held_by_heading(&pairs, &x0, &x0)) * 1e3,
                    register::stir_radius(&held_by_heading(&pairs, &x0, &sol.lighthouse_from_world)) * 1e3
                );
            }
            fits.push((
                sol.lighthouse_from_world,
                sol.pos_rms_m,
                sol.rot_rms_deg,
                pairs.len(),
            ));
            held_pairs.push(pairs);
        }
        let Some(first) = fits.first() else {
            return Err(turned_too_little.unwrap_or_else(|| {
                format!(
                    "no Touch tracked through enough {}",
                    if follow { "of the capture" } else { "holds" }
                )
            }));
        };
        let x = if let [a, b] = fits.as_slice() {
            let d = a.0.inverse() * b.0;
            println!(
                "the two fits differ by {:.1} mm, {:.2} deg",
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees()
            );
            if d.translation.vector.norm() > 0.020 || d.rotation.angle().to_degrees() > 2.0 {
                return Err("the two Touch registrations disagree; hold both firmly and repeat (not written)".into());
            }
            if follow {
                // out of sample: each Touch under the other's fit
                println!(
                    "  stir under the other Touch's fit: left {:.1} mm, right {:.1} mm",
                    register::stir_radius(&held_by_heading(&held_pairs[0], &x0, &b.0)) * 1e3,
                    register::stir_radius(&held_by_heading(&held_pairs[1], &x0, &a.0)) * 1e3
                );
            }
            nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::from(
                    (a.0.translation.vector + b.0.translation.vector) * 0.5,
                ),
                a.0.rotation.slerp(&b.0.rotation, 0.5),
            )
        } else {
            first.0
        };
        // SteamVR tracked the reference in its tracking base's frame: the fit put that station
        // where it is in the world, if SteamVR left the station where it was throughout (it moves
        // its tracking base too when it re-solves the layout)
        let calibration_unix_s = file::load(&file::default_path())?.created_unix_s;
        let previous = align::load_registration(&reg_path)
            .map(|r| r.measured)
            .unwrap_or_default();
        let (measured_now, measured) = capture_measurements(
            &tf,
            tracking_base.as_deref(),
            &ref_serial,
            &x,
            &previous,
            calibration_unix_s,
        )?;
        for m in &previous {
            let when = cv1touch::calendar::Utc::of(
                std::time::UNIX_EPOCH + Duration::from_secs(m.registered_unix_s),
            )
            .iso();
            match &measured_now {
                _ if measured.contains(m) => println!(
                    "  keeps the measurement of {} from the registration of {when}",
                    m.serial
                ),
                Some(n) if n.serial == m.serial => {
                    let d = m.world_from_station.iso().inverse() * n.world_from_station.iso();
                    println!("  replaces the measurement of {} from the registration of {when} ({:.1} mm, {:.2} deg from it)", m.serial, d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees());
                }
                _ if !lighthouse => println!(
                    "  drops the measurement of {} from the registration of {when}",
                    m.serial
                ),
                _ => println!("  drops the measurement of {} from the registration of {when}: it was against another calibration", m.serial),
            }
        }
        let mut preview = reg.clone();
        preview.lighthouse_from_world = align::PoseEntry::from_iso(&x);
        preview.measured = measured.clone();
        preview.stations = stations
            .iter()
            .map(|(serial, p)| align::StationPose {
                serial: serial.clone(),
                pose: align::PoseEntry::from_iso(p),
            })
            .collect();
        for (serial, w) in preview.station_map(&layouts) {
            println!("  {serial}: {}", w.placement);
        }
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        // where the person stood: how far this moves the controllers there, from the alignment
        // it replaces as the daemon applies it now
        let play_area = mean_position(held_pairs.iter().flatten().map(|p| &p.0));
        let moved = align::load_registration(&reg_path)
            .ok()
            .zip(play_area)
            .map(|(old, at)| align::moved_at(&applied(&old).0, &x, &at.into()));
        if let Some((m, a)) = moved {
            (writer.say)(&format!(
                "The new alignment moves the controllers {:.0} mm and {:.1}° where you play.",
                m * 1e3,
                a.to_degrees()
            ));
        }
        reg.lighthouse_from_world = align::PoseEntry::from_iso(&x);
        reg.created_unix_s = unix_now();
        reg.universe_id = tf.universe_id;
        reg.reference = ref_serial.clone();
        reg.reference_system = tf
            .tracking_systems
            .get(&ref_serial)
            .cloned()
            .unwrap_or_default();
        reg.touch = format!(
            "{} of {}",
            if follow {
                "moving with the reference"
            } else {
                "holds"
            },
            base.display()
        );
        // the universe the holds were measured in: the stations as the capture saw them
        reg.play_area = play_area;
        reg.stations = preview.stations;
        reg.tracking_base = measured_now.map(|m| m.serial);
        reg.measured = measured;
        if added > 0 {
            // what the daemon added meanwhile stays; a file that cannot be read is left alone
            let path = align::layouts_path();
            let kept = align::read_layouts(&path).and_then(|mut on_file| {
                for u in &history.universes {
                    for l in &u.layouts {
                        let stations: align::Stations = l
                            .stations
                            .iter()
                            .map(|s| (s.serial.clone(), s.pose.iso()))
                            .collect();
                        on_file.record(u.universe_id, l.seen_unix_s, &stations);
                    }
                }
                align::save_layouts(&path, &on_file)
            });
            if let Err(e) = kept {
                println!("  ({e}: the layouts found are not kept)");
            }
        }
        reg.pairs = fits.iter().map(|f| f.3).sum();
        reg.pos_rms_mm = fits.iter().map(|f| f.1).sum::<f64>() / fits.len() as f64 * 1e3;
        reg.rot_rms_deg = fits.iter().map(|f| f.2).sum::<f64>() / fits.len() as f64;
        let mut b = None;
        commit_fit(interrupted(), || {
            b = align::save(&reg_path, &reg)?;
            Ok(())
        })?;
        println!(
            "wrote {}{}; run cv1touch alignment reload",
            reg_path.display(),
            backup_note(&b)
        );
        let record = align::AlignmentRecord {
            unix_s: reg.created_unix_s,
            stage: writer.stage.into(),
            reference: reg.reference.clone(),
            tracking_system: reg.reference_system.clone(),
            universe_id: reg.universe_id,
            pairs: reg.pairs,
            pos_rms_mm: reg.pos_rms_mm,
            rot_rms_deg: reg.rot_rms_deg,
            moved_mm: moved.map(|m| m.0 * 1e3),
            moved_deg: moved.map(|m| m.1.to_degrees()),
        };
        if let Err(e) = align::append_history(&align::history_path(), &record) {
            println!("  ({e}: this alignment is not in the history)");
        }
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Resolve a calibration or CLI serial to the recording's own key. Frame records and
/// replay camera IDs use that key; a calibration entry keeps its original spelling.
fn recording_sensor<'a>(
    models: &'a BTreeMap<String, calib::camera::CameraModel>,
    serial: &str,
) -> Option<(&'a String, &'a calib::camera::CameraModel)> {
    models.iter().find(|(s, _)| status::same_sensor(s, serial))
}

fn recording_serials(
    models: &BTreeMap<String, calib::camera::CameraModel>,
    cal: &file::CalibrationFile,
) -> Result<Vec<String>, String> {
    cal.sensors
        .iter()
        .map(|entry| {
            recording_sensor(models, &entry.serial)
                .map(|(s, _)| s.clone())
                .ok_or_else(|| {
                    format!("no intrinsics for sensor {} in the recording", entry.serial)
                })
        })
        .collect()
}

/// Registration from the Lighthouse base stations the Rift sensors see (see `calib::stations`):
/// the stations' poses from SteamVR now, their spots from a recording's unlabelled blobs.
fn register_stations(rec: &Path, write: bool, out: Option<&Path>) -> i32 {
    register_stations_with(
        rec,
        write,
        out,
        &file::default_path(),
        &align::registration_path(),
        || {
            let client = vr::Client::connect()?;
            let poses = client.raw_poses();
            let stations: Vec<(String, nalgebra::Isometry3<f64>)> = client
                .devices()
                .into_iter()
                .filter(|d| {
                    d.class == vr::CLASS_TRACKING_REFERENCE && d.tracking_system == "lighthouse"
                })
                .filter_map(|d| {
                    Some((
                        d.serial.clone(),
                        poses.get(d.index as usize).copied().flatten()?,
                    ))
                })
                .collect();
            drop(client);
            Ok(stations)
        },
    )
}

fn register_stations_with(
    rec: &Path,
    write: bool,
    out: Option<&Path>,
    cal_path: &Path,
    reg_path: &Path,
    stations: impl FnOnce() -> Result<align::Stations, String>,
) -> i32 {
    use cv1touch::calib::stations;
    let run = || -> Result<(), String> {
        let stations = stations()?;
        if stations.is_empty() {
            return Err("SteamVR reports no base station poses (is it running?)".into());
        }
        let cal = file::load(cal_path)?;
        let mut reg = align::load_registration(reg_path)?;
        let x0 = reg.lighthouse_from_world.iso();
        let (models, _) = track::refine::recording_models(rec)?;
        let serials = recording_serials(&models, &cal)?;
        let cams = serials
            .iter()
            .map(|s| {
                models
                    .get(s)
                    .copied()
                    .ok_or(format!("no intrinsics for {s} in the recording"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let world_from_cam: Vec<nalgebra::Isometry3<f64>> = cal
            .sensors
            .iter()
            .map(|e| calib::iso_from_xyzw(e.orient_xyzw, e.pos))
            .collect();
        let mut blobs: Vec<Vec<nalgebra::Vector2<f64>>> = vec![Vec::new(); serials.len()];
        let mut frames = vec![0usize; serials.len()];
        for r in Reader::open(rec)? {
            if r.rtype != recorder::FRAME_OBS {
                continue;
            }
            let Some((info, bl)) = recorder::decode_frame_obs(&r.payload) else {
                continue;
            };
            let Some(c) = serials
                .iter()
                .position(|s| *s == cv1touch::engine::cstr_field(&info.serial))
            else {
                continue;
            };
            frames[c] += 1;
            blobs[c].extend(
                bl.iter()
                    .filter(|b| b.led_id < 0)
                    .map(|b| nalgebra::Vector2::new(b.x as f64, b.y as f64)),
            );
        }
        let station_poses: Vec<nalgebra::Isometry3<f64>> = stations.iter().map(|s| s.1).collect();
        let mut spots = Vec::new();
        for (c, cam) in cams.iter().enumerate() {
            for (i, (serial, st)) in stations.iter().enumerate() {
                let pc =
                    world_from_cam[c].inverse() * (x0.inverse() * stations::station_point(st, 0.0));
                let Some(uv) = cam.project(&pc.coords).filter(|uv| {
                    pc.z > 0.0
                        && uv.x >= 0.0
                        && uv.y >= 0.0
                        && uv.x < cam.width as f64
                        && uv.y < cam.height as f64
                }) else {
                    continue;
                };
                match stations::spot(&blobs[c], uv, 40.0, 3.0, 100) {
                    Some((xy, n)) => {
                        println!("station {serial} in sensor {}: predicted ({:.1}, {:.1}), seen at ({:.1}, {:.1}) in {n} of {} frames", serials[c], uv.x, uv.y, xy.x, xy.y, frames[c]);
                        spots.push(stations::Spot {
                            camera: c,
                            station: i,
                            xy,
                            frames: n,
                        });
                    }
                    None => println!(
                        "station {serial} in sensor {}: predicted ({:.1}, {:.1}), not seen",
                        serials[c], uv.x, uv.y
                    ),
                }
            }
        }
        let report = |name: &str, f: &stations::Fit| {
            let d = f.lighthouse_from_world.inverse() * x0;
            let r: Vec<String> = f.residuals.iter().map(|r| format!("{r:.2}")).collect();
            println!("{name}: residuals [{}] px; differs from the installed registration by {:.1} mm, {:.2} deg (aperture {:.1} mm)", r.join(", "), d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees(), f.aperture * 1e3);
        };
        let plain = stations::solve(
            &cams,
            &world_from_cam,
            &station_poses,
            &spots,
            &x0,
            0.0,
            false,
        )
        .ok_or("too few station spots to solve (need 3)")?;
        report("stations", &plain);
        let best = match stations::solve(
            &cams,
            &world_from_cam,
            &station_poses,
            &spots,
            &x0,
            0.0,
            true,
        ) {
            Some(f) => {
                report("stations, aperture fitted", &f);
                f
            }
            None => plain,
        };
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        reg.lighthouse_from_world = align::PoseEntry::from_iso(&best.lighthouse_from_world);
        reg.created_unix_s = unix_now();
        reg.touch = "base stations".into();
        // measured stations would be followed instead of this fit
        reg.measured.clear();
        reg.tracking_base = None;
        reg.pairs = spots.len();
        reg.pos_rms_mm = 0.0;
        reg.rot_rms_deg = 0.0;
        let reg_path = out.map_or_else(|| reg_path.to_path_buf(), Path::to_path_buf);
        let b = align::save(&reg_path, &reg)?;
        println!(
            "wrote {}{}; run cv1touch alignment reload",
            reg_path.display(),
            backup_note(&b)
        );
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Joint calibration from a rig capture's static holds (see `calib::rig`): the sensors (the
/// calibration's reference sensor held), the registration and the Touches' rig offsets.
fn calibrate_rig(base: &Path, write: bool, out_dir: Option<&Path>) -> i32 {
    match calibrate_rig_with(
        base,
        write,
        out_dir,
        &file::default_path(),
        &align::registration_path(),
    ) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn calibrate_rig_with(
    base: &Path,
    write: bool,
    out_dir: Option<&Path>,
    cal_path: &Path,
    reg_path: &Path,
) -> Result<(), String> {
    use cv1touch::calib::rig;
    let run = || -> Result<(), String> {
        let truth_path = base.with_extension("truth.json");
        let tf: eval::TruthFile = serde_json::from_str(
            &std::fs::read_to_string(&truth_path)
                .map_err(|e| format!("{}: {e}", truth_path.display()))?,
        )
        .map_err(|e| e.to_string())?;
        let mut cal = file::load(cal_path)?;
        let mut reg = align::load_registration(reg_path)?;
        if reg.reference != tf.reference {
            return Err(format!(
                "the capture's reference controller is {}, the registration's {}",
                tf.reference, reg.reference
            ));
        }
        let holds = rig::holds(&eval::truth_samples(&tf.samples), 1_500_000_000);
        let fixed = cal
            .sensors
            .iter()
            .position(|s| status::same_sensor(&s.serial, &cal.stats.reference))
            .ok_or("the calibration's reference sensor is not among its sensors")?;
        let (models, leds) = track::refine::recording_models(&base.with_extension("rec"))?;
        let serials = recording_serials(&models, &cal)?;
        let cameras = serials
            .iter()
            .map(|s| {
                models
                    .get(s)
                    .copied()
                    .ok_or(format!("no intrinsics for sensor {s} in the recording"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        // frames per hold and sensor; Touch hold means from the published poses
        let mut frames: Vec<Vec<Vec<Vec<nalgebra::Vector2<f64>>>>> =
            vec![vec![Vec::new(); serials.len()]; holds.len()];
        for rec in Reader::open(&base.with_extension("rec"))? {
            if rec.rtype != recorder::FRAME_OBS {
                continue;
            }
            let Some((info, blobs)) = recorder::decode_frame_obs(&rec.payload) else {
                continue;
            };
            let Some(c) = serials
                .iter()
                .position(|s| *s == cv1touch::engine::cstr_field(&info.serial))
            else {
                continue;
            };
            let t = info.frame_start_host_ns;
            if let Some(k) = holds.iter().position(|h| t >= h.0 && t <= h.1) {
                frames[k][c].push(
                    blobs
                        .iter()
                        .map(|b| nalgebra::Vector2::new(b.x as f64, b.y as f64))
                        .collect(),
                );
            }
        }
        let published = replayed_with_calibration(base, &cal)?;
        let x0 = reg.lighthouse_from_world.iso();
        let mut touches = Vec::new();
        let mut offsets = Vec::new();
        let mut names = Vec::new();
        for (h, pubs) in published.iter().enumerate() {
            let Some(model) = leds[h].clone() else {
                continue;
            };
            let ys: Vec<nalgebra::Isometry3<f64>> = holds
                .iter()
                .filter_map(|&(a, b, l)| Some(l.inverse() * x0 * mean_pose(pubs, a, b)?))
                .collect();
            if ys.len() < 8 {
                continue;
            }
            let t = ys
                .iter()
                .map(|y| y.translation.vector)
                .sum::<nalgebra::Vector3<f64>>()
                / ys.len() as f64;
            let r = calib::motion::chordal_mean(&ys.iter().map(|y| y.rotation).collect::<Vec<_>>());
            touches.push(model);
            offsets.push(nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::from(t),
                r,
            ));
            names.push(["left", "right"][h]);
        }
        if touches.is_empty() {
            return Err("no Touch was tracked through the holds".into());
        }
        let problem = rig::Problem {
            cameras,
            fixed,
            touches,
            holds: holds
                .iter()
                .zip(frames)
                .map(|(&(_, _, l), f)| rig::Hold {
                    lighthouse_from_ref: l,
                    frames: f,
                })
                .collect(),
        };
        let initial = rig::State {
            cam_from_world: cal
                .sensors
                .iter()
                .map(|e| calib::iso_from_xyzw(e.orient_xyzw, e.pos).inverse())
                .collect(),
            lighthouse_from_world: x0,
            ref_from_touch: offsets,
        };
        println!(
            "{} holds, Touches {}; fixed sensor {}",
            holds.len(),
            names.join(" and "),
            serials[fixed]
        );
        let stats = |state: &rig::State, obs: &[rig::Sighting]| -> String {
            (0..serials.len())
                .map(|c| {
                    let mut r: Vec<f64> = rig::residuals(
                        &problem,
                        state,
                        &obs.iter()
                            .filter(|o| o.camera == c)
                            .copied()
                            .collect::<Vec<_>>(),
                    );
                    r.sort_by(f64::total_cmp);
                    if r.is_empty() {
                        return format!("{}: -", serials[c]);
                    }
                    format!(
                        "{}: {} LEDs, median {:.3} p90 {:.3} px",
                        serials[c],
                        r.len(),
                        r[r.len() / 2],
                        r[r.len() * 9 / 10]
                    )
                })
                .collect::<Vec<_>>()
                .join("; ")
        };
        // validation: fit on even holds, compare on odd holds at a 1 px gate
        let half = rig::calibrate(&problem, &initial, &|k| k % 2 == 0);
        let odd = |state: &rig::State| -> Vec<rig::Sighting> {
            rig::associate(&problem, state, 1.0, 0.8)
                .into_iter()
                .filter(|o| o.hold % 2 == 1)
                .collect()
        };
        println!(
            "held-out holds, current calibration: {}",
            stats(&initial, &odd(&initial))
        );
        println!(
            "held-out holds, fitted on the others: {}",
            stats(&half.state, &odd(&half.state))
        );
        let full = rig::calibrate(&problem, &initial, &|_| true);
        println!(
            "all holds, current: {}",
            stats(&initial, &rig::associate(&problem, &initial, 1.0, 0.8))
        );
        println!(
            "all holds, fitted:  {}",
            stats(&full.state, &full.sightings)
        );
        for (c, serial) in serials.iter().enumerate() {
            let d = full.state.cam_from_world[c].inverse().inverse()
                * initial.cam_from_world[c].inverse();
            println!(
                "  sensor {} moves {:.2} mm, {:.3} deg",
                serial,
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees()
            );
        }
        let d = full.state.lighthouse_from_world.inverse() * x0;
        println!(
            "  registration moves {:.2} mm, {:.3} deg",
            d.translation.vector.norm() * 1e3,
            d.rotation.angle().to_degrees()
        );
        if full.state.ref_from_touch.len() == 2 {
            let lr = full.state.ref_from_touch[0].inverse() * full.state.ref_from_touch[1];
            println!(
                "  Touch {} <- Touch {} on the rig: {:.1} mm, {:.2} deg",
                names[0],
                names[1],
                lr.translation.vector.norm() * 1e3,
                lr.rotation.angle().to_degrees()
            );
        }
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        for (c, e) in cal.sensors.iter_mut().enumerate() {
            let (o, p) = calib::iso_to_xyzw(&full.state.cam_from_world[c].inverse());
            e.orient_xyzw = o;
            e.pos = p;
        }
        cal.source = format!("{}; rig-calibrated against {}", cal.source, base.display());
        let (cal_path, reg_path) = match out_dir {
            Some(d) => (d.join("calibration.json"), d.join("registration.json")),
            None => (cal_path.to_path_buf(), reg_path.to_path_buf()),
        };
        let cb = file::save(&cal_path, &cal)?;
        reg.lighthouse_from_world = align::PoseEntry::from_iso(&full.state.lighthouse_from_world);
        reg.created_unix_s = unix_now();
        reg.touch = format!("rig ({})", names.join("+"));
        // measured stations would be followed instead of this fit
        reg.measured.clear();
        reg.tracking_base = None;
        reg.pairs = full.sightings.len();
        // how far the tracked Touches sit from where the fitted rig puts them, over the holds
        let (mut se_t, mut se_r, mut n) = (0.0, 0.0, 0usize);
        for (ti, name) in names.iter().enumerate() {
            let h = if *name == "left" { 0 } else { 1 };
            for (k, &(a, b, _)) in holds.iter().enumerate() {
                if let Some(p) = mean_pose(&published[h], a, b) {
                    let d = full.state.world_from_touch(&problem.holds[k], ti).inverse() * p;
                    se_t += d.translation.vector.norm_squared();
                    se_r += d.rotation.angle().powi(2);
                    n += 1;
                }
            }
        }
        reg.pos_rms_mm = (se_t / n.max(1) as f64).sqrt() * 1e3;
        reg.rot_rms_deg = (se_r / n.max(1) as f64).sqrt().to_degrees();
        let rb = align::save(&reg_path, &reg)?;
        println!(
            "wrote {}{} and {}{}",
            cal_path.display(),
            backup_note(&cb),
            reg_path.display(),
            backup_note(&rb)
        );
        println!(
            "load them: cv1touch calibration load {} && cv1touch alignment reload",
            cal_path.display()
        );
        Ok(())
    };
    run()
}

/// Jointly refits connected sensors from tracker-associated multi-camera exposures in `rec`,
/// anchored rigidly onto the prior calibration and gated on chronological held-out RMS.
fn calibrate_refine(rec: &Path, path: &Path, write: bool) -> i32 {
    let run = || -> Result<i32, String> {
        let mut cal = file::load(path)?;
        let (_models, leds) = track::refine::recording_models(rec)?;
        let dir = track::factory::openhmd_config_dir();
        let imu = |l: &[cv1touch::calib::capture::Led]| track::factory::imu(&dir, l);
        let o = track::replay::Options {
            collect_refit: true,
            refit_max_samples: 0,
            apply_recorded_poses: false,
            ..Default::default()
        };
        let r = track::replay::replay(rec, &cal, &imu, &o)?;
        if r.stopped.is_some() {
            replay_warning(&r);
        }
        let mut serials = Vec::new();
        let mut cameras = Vec::new();
        let mut prior = Vec::new();
        let mut id_to_idx = std::collections::HashMap::new();
        for (cam_id, serial, cam) in &r.sensors {
            let Some(entry) = cal.sensor(serial) else {
                continue;
            };
            let idx = serials.len();
            id_to_idx.insert(*cam_id, idx);
            serials.push(entry.serial.clone());
            cameras.push(cam.model);
            prior.push(calib::iso_from_xyzw(entry.orient_xyzw, entry.pos));
        }
        let samples: Vec<calib::refit::RefitSample> = r
            .refit_samples
            .into_iter()
            .filter_map(|mut rs| {
                rs.sample.views.retain_mut(|v| {
                    let Some(&idx) = id_to_idx.get(&v.camera) else {
                        return false;
                    };
                    v.camera = idx;
                    true
                });
                (rs.sample.views.len() >= 2).then_some(rs)
            })
            .collect();
        let mut led_map = std::collections::BTreeMap::new();
        if let Some(l) = &leds[cv1touch::shm::HAND_LEFT] {
            led_map.insert(calib::DEVICE_LEFT, l.clone());
        }
        if let Some(l) = &leds[cv1touch::shm::HAND_RIGHT] {
            led_map.insert(calib::DEVICE_RIGHT, l.clone());
        }
        let res = calib::refit::joint_refit(
            &serials,
            &cameras,
            &prior,
            &led_map,
            &samples,
            &calib::refit::RefitOptions::default(),
        )?;
        println!(
            "joint refit: {} train + {} held-out multi-sensor exposures; held-out RMS {:.3} -> {:.3} px ({} obs)",
            res.train_samples,
            res.heldout_samples,
            res.before.pooled_rms_px,
            res.after.pooled_rms_px,
            res.after.total_obs
        );
        let bumped = res.bumped_sensor().map(|b| b.serial.as_str());
        for s in &res.sensors {
            let note = if bumped == Some(s.serial.as_str()) {
                " [moved relative to others]"
            } else {
                ""
            };
            println!(
                "  {}: held-out RMS {:.3} -> {:.3} px (median {:.3} -> {:.3} px, {} obs); moves {:.1} mm, {:.3} deg{note}",
                s.serial,
                s.before_rms_px,
                s.after_rms_px,
                s.before_median_px,
                s.after_median_px,
                s.heldout_obs,
                s.delta_m * 1e3,
                s.delta_rad.to_degrees()
            );
        }
        if !res.skipped_serials.is_empty() {
            println!(
                "  left unchanged (insufficient multi-sensor overlap): {}",
                res.skipped_serials.join(", ")
            );
        }
        if !res.accepted {
            if let Some(reason) = &res.reject_reason {
                println!("keeping current calibration ({reason})");
            }
            return Ok(0);
        }
        let mut changed = Vec::new();
        for s in &res.sensors {
            if let Some(entry) = cal.sensor_mut(&s.serial) {
                let (orient, pos) = calib::iso_to_xyzw(&s.world_from_cam);
                entry.orient_xyzw = orient;
                entry.pos = pos;
                entry.rms_px = s.after_rms_px;
                entry.observations = s.train_obs + s.heldout_obs;
                changed.push(s.serial.clone());
            }
        }
        if !write {
            println!(
                "(not written: run with --write to save {})",
                changed.join(", ")
            );
            return Ok(0);
        }
        cal.source = format!(
            "{}; jointly refitted {} against {}",
            cal.source,
            changed.join(", "),
            rec.display()
        );
        let mut backup = None;
        commit_fit(interrupted(), || {
            backup = file::save(path, &cal)?;
            Ok(())
        })?;
        println!("wrote {}{}", path.display(), backup_note(&backup));
        println!(
            "restart cv1touchd or run cv1touch calibration load {} to use it",
            path.display()
        );
        Ok(0)
    };
    run().unwrap_or_else(|e| {
        eprintln!("cv1touch: {e}");
        1
    })
}

fn universe_headset_status(bases: &cv1touch::steamvr_log::Bases, reference: &str) -> String {
    if bases.tracking_unknown(reference) {
        return "SteamVR's headset tracking state is unknown (log lines were skipped)".into();
    }
    let base = bases.last_of_headset(reference);
    let tracked = bases
        .headset
        .as_deref()
        .map_or_else(|| bases.of(reference), |h| bases.of(h));
    match (base, tracked) {
        (Some(b), Some(_)) => {
            format!("SteamVR tracks the headset from base station {b} (its log says)")
        }
        (Some(b), None) => format!(
            "SteamVR has lost the headset's tracking; it last tracked it from base station {b}"
        ),
        (None, _) => "SteamVR's log names no base station it has tracked the headset from".into(),
    }
}

/// What `cv1touch universe` says instead for a registration `reg` that records no base station:
/// one made with a headset that base stations do not track, which nothing follows.
fn universe_none(reg: &align::Registration) -> Option<&'static str> {
    reg.stations
        .is_empty()
        .then_some("Your headset is not tracked by base stations, so there is nothing to follow.")
}

/// The registration `cv1touch universe` describes; before setup has made one, what to do.
fn universe_registration(path: &Path) -> Result<align::Registration, String> {
    if !path.exists() {
        return Err(
            "the controllers aren't aligned with the headset yet: run cv1touch setup".into(),
        );
    }
    align::load_registration(path)
}

/// How the installed registration applies now: the base station SteamVR tracks the headset from
/// (its log), where each station is in the world and how, and how SteamVR has each since the
/// registration (what cv1touchd's universe watch follows).
fn universe_cmd() -> i32 {
    let run = || -> Result<(), String> {
        let reg = universe_registration(&align::registration_path())?;
        if let Some(note) = universe_none(&reg) {
            println!("{note}");
            return Ok(());
        }
        let client = vr::Client::connect()?;
        let now = client.stations();
        drop(client);
        let play = reg.play_area_point();
        println!(
            "play area (raw, when fitted): ({:+.2}, {:+.2}, {:+.2}){}",
            play.x,
            play.y,
            play.z,
            if reg.play_area.is_none() {
                " (guessed: the registration records none)"
            } else {
                ""
            }
        );
        let mut log = cv1touch::steamvr_log::Watch::new(&cv1touch::steamvr_log::server_log());
        if let Err(e) = log.poll() {
            println!("SteamVR's log {}: {e}", log.path().display());
        }
        // as the daemon follows it: the station SteamVR tracks the headset from, or last did
        let base = log
            .bases
            .last_of_headset(&reg.reference)
            .map(str::to_string);
        println!("{}", universe_headset_status(&log.bases, &reg.reference));
        let layouts = align::load_layouts(&align::layouts_path()).of(reg.universe_id);
        let map = reg.station_map(&layouts);
        let followed = base
            .as_deref()
            .and_then(|b| Some((b, reg.follow_base(b, &now, &map)?)));
        // the world <- raw transform the follow puts the headset's frame at
        let lh_now = followed
            .as_ref()
            .map(|(_, f)| f.now_from_then * reg.lighthouse_from_world.iso());
        let then = reg.fit_layout();
        let serials: std::collections::BTreeSet<&String> =
            map.keys().chain(then.iter().map(|(s, _)| s)).collect();
        for serial in serials {
            let placed = map
                .get(serial)
                .map_or("not placed".to_string(), |w| w.placement.to_string());
            match now.iter().find(|(s, _)| s == serial) {
                Some((_, n)) => {
                    let moved = then.iter().find(|(s, _)| s == serial).map_or(
                        "; not in the layout the registration was fitted in".to_string(),
                        |(_, t)| {
                            let d = n * t.inverse();
                            format!("; believed pose moved {:.2} mm, {:.3} deg since the registration, which moves what it tracks in the play area by {:.1} mm", d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees(), (d * play - play).norm() * 1e3)
                        },
                    );
                    let off = match (lh_now, map.get(serial)) {
                        (Some(l), Some(w)) => {
                            let e = n * (l * w.world_from_station).inverse();
                            format!("; SteamVR's layout puts what it alone tracks {:.1} mm from where the headset's frame has it", (e * play - play).norm() * 1e3)
                        }
                        _ => String::new(),
                    };
                    println!("{serial}: {placed}{moved}{off}");
                }
                None => println!("{serial}: {placed}; not tracked now"),
            }
        }
        if let Some((b, f)) = &followed {
            let s = f.now_from_then;
            println!(
                "registration follows {b} ({}): {:.1} mm, {:.2} deg in the play area since it was fitted",
                f.placement,
                (s * play - play).norm() * 1e3,
                s.rotation.angle().to_degrees()
            );
        }
        match reg.follow(&now) {
            Some(s) => println!(
                "{}universe moved {:.1} mm, {:.2} deg in the play area since the registration, as the stations agree on it ({} stations, disagreeing there by {:.1} mm rms)",
                if followed.is_some() { "(not followed) " } else { "" },
                (s.now_from_then * play - play).norm() * 1e3,
                s.now_from_then.rotation.angle().to_degrees(),
                s.stations,
                s.residual_m * 1e3
            ),
            None => println!("the stations do not agree on a move (fewer than two in common, or one was bumped)"),
        }
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Places a sensor that has no pose yet (or re-places one) from a recording of the controllers
/// moving in its view while the other sensors track them: the engine's LED labels on its blobs
/// give a first pose, `refine_sensor` the final one.
fn calibrate_place(serial: &str, rec: &Path, path: &Path, write: bool) -> i32 {
    let run = || -> Result<(), String> {
        let mut cal = file::load(path)?;
        let (models, leds) = track::refine::recording_models(rec)?;
        let (recorded, model) = recording_sensor(&models, serial)
            .ok_or_else(|| format!("{serial} is not in {}", rec.display()))?;
        let dir = track::factory::openhmd_config_dir();
        let imu = |l: &[capture::Led]| track::factory::imu(&dir, l);
        let mut without = cal.clone();
        without.remove_sensor(serial);
        let o = track::replay::Options {
            probe_sensors: vec![recorded.clone()],
            ..Default::default()
        };
        let r = track::replay::replay(rec, &without, &imu, &o)?;
        replay_warning(&r);
        let bodies = [leds[0].as_deref(), leds[1].as_deref()];
        let placed = track::refine::place_sensor(model, bodies, &r.probes, 0.002)?;
        println!(
            "{serial}: placed from {} of {} labeled LED sightings in {} frames, median {:.2} px",
            placed.inliers,
            placed.offered,
            r.probes.len(),
            placed.median_px
        );
        let rf =
            track::refine::refine_sensor(model, &placed.world_from_cam, bodies, &r.probes, 0.002)?;
        let d = rf.world_from_cam.inverse() * placed.world_from_cam;
        let p = rf.world_from_cam.translation.vector;
        let fwd = rf.world_from_cam.rotation * nalgebra::Vector3::z();
        println!(
            "refined on {} matches in {} frames: median {:.2} px (moved {:.1} mm, {:.2} deg); at ({:.2}, {:.2}, {:.2}) m looking ({:+.2}, {:+.2}, {:+.2})",
            rf.pairs, rf.frames, rf.after_px, d.translation.vector.norm() * 1e3, d.rotation.angle().to_degrees(), p.x, p.y, p.z, fwd.x, fwd.y, fwd.z
        );
        if let Some(old) = cal.sensor(serial) {
            let d = calib::iso_from_xyzw(old.orient_xyzw, old.pos).inverse() * rf.world_from_cam;
            println!(
                "the calibration had it {:.1} mm, {:.2} deg away",
                d.translation.vector.norm() * 1e3,
                d.rotation.angle().to_degrees()
            );
        }
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        store_placed_sensor(&mut cal, serial, &rf);
        cal.source = format!("{}; placed {serial} against {}", cal.source, rec.display());
        let mut backup = None;
        commit_fit(interrupted(), || {
            backup = file::save(path, &cal)?;
            Ok(())
        })?;
        println!(
            "wrote {}{}; restart cv1touchd to use it",
            path.display(),
            backup_note(&backup)
        );
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn store_placed_sensor(cal: &mut file::CalibrationFile, serial: &str, rf: &track::refine::Refined) {
    let (orient_xyzw, pos) = calib::iso_to_xyzw(&rf.world_from_cam);
    if let Some(entry) = cal.sensor_mut(serial) {
        entry.orient_xyzw = orient_xyzw;
        entry.pos = pos;
        entry.rms_px = rf.after_px;
        entry.observations = rf.pairs;
    } else {
        cal.sensors.push(file::SensorEntry {
            serial: serial.to_string(),
            orient_xyzw,
            pos,
            rms_px: rf.after_px,
            observations: rf.pairs,
        });
    }
}

/// Stage the related calibration and registration before changing either live file.
/// Backups are copied, so a failed commit never removes the previous live configuration.
fn save_gravity_files(
    cal: &Path,
    cal_bytes: &[u8],
    reg: Option<(&Path, &[u8])>,
) -> Result<(), String> {
    save_gravity_files_with(
        cal,
        cal_bytes,
        reg,
        platform::fs::rename_replacing_durably,
        cv1touch::config_file::write,
    )
}

/// `save_gravity_files`, putting each staged file in place with `commit` and restoring a file
/// from its backup with `restore` should a later one fail.
fn save_gravity_files_with(
    cal: &Path,
    cal_bytes: &[u8],
    reg: Option<(&Path, &[u8])>,
    mut commit: impl FnMut(&Path, &Path) -> io::Result<bool>,
    mut restore: impl FnMut(&Path, &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_nanos();
    let mut staged: Vec<(PathBuf, PathBuf, Option<PathBuf>)> = Vec::new();
    let mut payloads = vec![(cal, cal_bytes)];
    if let Some(r) = reg {
        payloads.push(r);
    }
    let stage = (|| -> Result<(), String> {
        for (path, bytes) in payloads {
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| format!("{}: {e}", parent.display()))?;
            }
            let tmp = path.with_file_name(format!(
                "{}.stage-{nonce}",
                path.file_name().unwrap_or_default().to_string_lossy()
            ));
            staged.push((path.to_path_buf(), tmp.clone(), None));
            platform::fs::create_private(&tmp)
                .and_then(|mut f| {
                    f.write_all(bytes)?;
                    // the live file's permissions carry over to its replacement
                    if let Ok(m) = std::fs::metadata(path) {
                        f.set_permissions(m.permissions())?;
                    }
                    f.sync_all()
                })
                .map_err(|e| format!("{}: {e}", tmp.display()))?;
            if path.exists() {
                let b = cv1touch::config_file::copy_backup(path)
                    .map_err(|e| format!("{}: {e}", path.display()))?;
                if let Some(last) = staged.last_mut() {
                    last.2 = Some(b);
                }
            }
        }
        Ok(())
    })();
    if let Err(e) = stage {
        for (_, tmp, backup) in &staged {
            let _ = std::fs::remove_file(tmp);
            if let Some(b) = backup {
                let _ = std::fs::remove_file(b);
            }
        }
        return Err(e);
    }
    let mut durable = true;
    for (i, (path, tmp, _)) in staged.iter().enumerate() {
        let committed = commit(tmp, path);
        durable &= committed.as_ref().is_ok_and(|&d| d);
        if let Err(e) = committed {
            let mut rollback = Vec::new();
            for (old, _, backup) in staged[..i].iter().rev() {
                let restored = if let Some(b) = backup {
                    // flushed, with the live file's permissions, before its backup goes
                    std::fs::read(b)
                        .map_err(|e| e.to_string())
                        .and_then(|bytes| restore(old, &bytes))
                } else {
                    std::fs::remove_file(old).map_err(|e| e.to_string())
                };
                if let Err(err) = restored {
                    rollback.push(format!("{}: {err}", old.display()));
                }
            }
            let mut kept = Vec::new();
            for (old, remaining, backup) in &staged {
                let _ = std::fs::remove_file(remaining);
                if let Some(b) = backup {
                    // with the file durably as it was, its backup would only displace older ones
                    if rollback.is_empty() {
                        cv1touch::config_file::remove_backup_if_unchanged(old, b);
                    }
                    if b.exists() {
                        kept.push(b.display().to_string());
                    }
                }
            }
            let mut outcome = if rollback.is_empty() {
                "completed".to_string()
            } else {
                rollback.join(", ")
            };
            if !kept.is_empty() {
                outcome += &format!("; previous versions kept in {}", kept.join(", "));
            }
            return Err(format!("{}: {e}; rollback {outcome}", path.display()));
        }
    }
    if !durable {
        return Err(format!(
            "{} written, but not yet durable: a rename could not be written through; previous versions kept",
            cal.display()
        ));
    }
    for (path, _, _) in &staged {
        let dir = platform::fs::parent_dir(path);
        // in place, but not yet durable: every backup stays
        cv1touch::config_file::sync_dir(dir).map_err(|e| {
            format!(
                "{} is written but not yet durable ({}: {e}); previous versions kept",
                path.display(),
                dir.display()
            )
        })?;
    }
    for (path, _, backup) in staged {
        cv1touch::config_file::thin_backups(&path, backup.as_deref());
        println!("wrote {}{}", path.display(), backup_note(&backup));
    }
    Ok(())
}

/// Levels the calibration's world with gravity from the static holds in a recording (see
/// `calib::gravity`): each Touch's accelerometer is calibrated from its holds, and the tracked
/// orientations carry the measured up into the world. Turning the world turns the registration
/// with it, so SteamVR sees the same poses.
fn calibrate_gravity(rec: &Path, path: &Path, write: bool) -> i32 {
    calibrate_gravity_with(rec, path, write, true)
}

const FROZEN_HOLD_MIN_SAMPLES: usize = 100;

/// Measures a frozen hold set against one replay round's tracked poses, requiring every original
/// hold window to remain reliably tracked so the secant step never treats a changed hold subset
/// as a tilt response.
fn measure_frozen_holds(
    poses: &[cv1touch::eval::Published],
    windows: &[(u64, u64)],
    ups: &[nalgebra::Vector3<f64>],
) -> Result<(nalgebra::Vector3<f64>, f64), usize> {
    let mut rots = Vec::with_capacity(windows.len());
    let mut missing = 0usize;
    for &(a, b) in windows {
        let span: Vec<nalgebra::UnitQuaternion<f64>> = poses
            .iter()
            .filter(|p| p.t_ns >= a && p.t_ns <= b)
            .map(|p| p.pose.rotation)
            .collect();
        if span.len() < FROZEN_HOLD_MIN_SAMPLES {
            missing += 1;
            continue;
        }
        rots.push(calib::motion::chordal_mean(&span));
    }
    if missing > 0 || rots.is_empty() {
        return Err(missing);
    }
    let (corr, res) = cv1touch::calib::gravity::world_tilt(&rots, ups);
    let rms = (res.iter().map(|x| x * x).sum::<f64>() / res.len() as f64).sqrt();
    Ok((corr, rms))
}

fn calibrate_gravity_with(
    rec: &Path,
    path: &Path,
    write: bool,
    compensate_registration: bool,
) -> i32 {
    use cv1touch::calib::gravity;
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
    let run = || -> Result<(), String> {
        let cal0 = file::load(path)?;
        let dir = track::factory::openhmd_config_dir();
        let imu = |l: &[capture::Led]| track::factory::imu(&dir, l);
        let turned = |c: &UnitQuaternion<f64>| {
            let mut cal = cal0.clone();
            let turn = Isometry3::from_parts(Translation3::identity(), *c);
            for s in &mut cal.sensors {
                (s.orient_xyzw, s.pos) =
                    calib::iso_to_xyzw(&(turn * calib::iso_from_xyzw(s.orient_xyzw, s.pos)));
            }
            cal
        };
        // Primary path: pure-vision pose refinement against the fixed cameras + motion gravity.
        // Works in a single pass from normal waving motion with zero filter tilt-lean bias.
        let mut motion_opts = track::replay::Options {
            apply_recorded_poses: false,
            collect_refit: true,
            refit_unthinned: true,
            refit_max_samples: 0,
            ..Default::default()
        };
        (
            motion_opts.params.noise.accel,
            motion_opts.params.noise.accel_bias,
            motion_opts.params.noise.accel_per_accel,
        ) = (2.0, 0.05, 0.0);
        motion_opts.params.max_accel_bias = 5.0;
        motion_opts.params.max_accel_bias_cold = 5.0;
        motion_opts.params.still_max_tilt_rad = 30f64.to_radians();
        let mut warned = false;
        let motion_replay = track::replay::replay(rec, &cal0, &imu, &motion_opts)?;
        if motion_replay.stopped.is_some() {
            replay_warning(&motion_replay);
            warned = true;
        }
        let cameras: Vec<(usize, calib::camera::CameraModel, Isometry3<f64>)> = motion_replay
            .sensors
            .iter()
            .map(|&(id, _, cam)| (id, cam.model, cam.world_from_cam))
            .collect();
        let motion_result = gravity::estimate_from_fixed_cameras_epochs(
            &cameras,
            &motion_replay.refit_epochs,
            &calib::motion::MotionParams::default(),
        )
        .and_then(|mg| {
            gravity::check_motion(&mg, &solve::Acceptance::default())?;
            Ok(mg)
        });
        let (total, source_kind) = match motion_result {
            Ok(mg) => {
                let spread = mg
                    .spread_deg()
                    .map_or("n/a".to_string(), |d| format!("{d:.2} deg"));
                println!(
                    "gravity {:.3} m/s^2 from {} motion segments (residual median {:.1} mm, p90 {:.1} mm); independent estimates within {spread}",
                    mg.gravity.norm(),
                    mg.segments,
                    mg.residual_median_m * 1e3,
                    mg.residual_p90_m * 1e3
                );
                let total = gravity::tilt_from_up(&mg.gravity);
                if total.angle() < 0.02f64.to_radians() {
                    println!("level already");
                    return Ok(());
                }
                (total, "the motion")
            }
            Err(motion_err) => {
                // Fallback for legacy static-hold recordings (e.g. rigid tabletop captures with
                // too little waving motion). Hold windows are frozen after round 1 so borderline
                // holds cannot drop out mid-secant.
                let mut accel: [Vec<(u64, Vector3<f64>)>; 2] = [vec![], vec![]];
                for r in Reader::open(rec)? {
                    if r.rtype == recorder::CONTROLLER_STATE {
                        if let Some((h, st)) = recorder::decode_state(&r.payload) {
                            if h < 2 && accel[h].last().is_none_or(|p| p.0 < st.sample_host_ns) {
                                accel[h].push((st.sample_host_ns, calib::vec3(st.imu_accel)));
                            }
                        }
                    }
                }
                struct FrozenHand {
                    name: &'static str,
                    hand: usize,
                    windows: Vec<(u64, u64)>,
                    ups: Vec<Vector3<f64>>,
                }
                let hold_replay = |cal: &file::CalibrationFile,
                                   warned: &mut bool|
                 -> Result<track::replay::Replay, String> {
                    let mut o = track::replay::Options {
                        apply_recorded_poses: false,
                        ..Default::default()
                    };
                    (
                        o.params.noise.accel,
                        o.params.noise.accel_bias,
                        o.params.noise.accel_per_accel,
                    ) = (0.05, 2e-3, 0.0);
                    let r = track::replay::replay(rec, cal, &imu, &o)?;
                    if !*warned && r.stopped.is_some() {
                        replay_warning(&r);
                        *warned = true;
                    }
                    Ok(r)
                };
                let r1 = hold_replay(&cal0, &mut warned)?;
                let mut frozen: Vec<FrozenHand> = Vec::new();
                let mut m0_sum = Vector3::zeros();
                let mut m0_n = 0usize;
                for (h, hand_accel) in accel.iter().enumerate() {
                    let poses: Vec<eval::TruthSample> = r1.hands[h]
                        .iter()
                        .map(|p| eval::TruthSample {
                            t_ns: p.t_ns,
                            pose: p.pose,
                        })
                        .collect();
                    let name = ["left", "right"][h];
                    let extract = |holds: Vec<(u64, u64, Isometry3<f64>)>| {
                        let (mut windows, mut rots, mut raw) = (vec![], vec![], vec![]);
                        for (a, b, pose) in holds {
                            let s: Vec<Vector3<f64>> = hand_accel
                                .iter()
                                .filter(|x| x.0 >= a && x.0 <= b)
                                .map(|x| x.1)
                                .collect();
                            if s.len() >= 100 {
                                windows.push((a, b));
                                rots.push(pose.rotation);
                                raw.push(s.iter().sum::<Vector3<f64>>() / s.len() as f64);
                            }
                        }
                        (windows, rots, raw)
                    };
                    let (mut windows, mut rots, mut raw) =
                        extract(calib::rig::holds(&poses, 1_500_000_000));
                    let mut cal_ac = gravity::accel_cal(&raw, gravity::STANDARD_GRAVITY);
                    if cal_ac.is_none() {
                        let (hw, hr, hraw) = extract(calib::rig::holds_within(
                            &poses,
                            1_200_000_000,
                            0.008,
                            1.5f64.to_radians(),
                        ));
                        if let Some(ac) = gravity::accel_cal(&hraw, gravity::STANDARD_GRAVITY) {
                            windows = hw;
                            rots = hr;
                            raw = hraw;
                            cal_ac = Some(ac);
                        }
                    }
                    let Some(ac) = cal_ac else {
                        println!(
                            "Touch {name}: {} holds, too few or too alike to calibrate its accelerometer",
                            raw.len()
                        );
                        continue;
                    };
                    println!(
                        "Touch {name}: {} holds; accelerometer bias ({:+.3}, {:+.3}, {:+.3}) m/s^2, scale ({:.4}, {:.4}, {:.4}), fits |g| to {:.4} m/s^2 rms",
                        raw.len(), ac.b.x, ac.b.y, ac.b.z, ac.d[(0, 0)], ac.d[(1, 1)], ac.d[(2, 2)], ac.rms
                    );
                    let ups: Vec<Vector3<f64>> = raw.iter().map(|a| ac.apply(a)).collect();
                    let (corr, res) = gravity::world_tilt(&rots, &ups);
                    let rms = (res.iter().map(|x| x * x).sum::<f64>() / res.len() as f64).sqrt();
                    println!(
                        "round 1: Touch {name}: reads {:.3} deg of tilt; tracked tilt vs accelerometer {:.3} deg rms per hold",
                        corr.norm().to_degrees(),
                        rms.to_degrees()
                    );
                    m0_sum += corr * raw.len() as f64;
                    m0_n += raw.len();
                    frozen.push(FrozenHand {
                        name,
                        hand: h,
                        windows,
                        ups,
                    });
                }
                if m0_n == 0 {
                    return Err(format!(
                        "{motion_err}; wave both controllers for 30 s, turning your wrists where the sensors can see them"
                    ));
                }
                let m0 = m0_sum / m0_n as f64;
                if m0.norm() < 0.02f64.to_radians() {
                    println!("level already");
                    return Ok(());
                }
                let mut c = m0;
                let mut m_prev = m0;
                let mut c_prev = Vector3::zeros();
                let mut gain = 1.0;
                for round in 2..=4 {
                    let r =
                        hold_replay(&turned(&UnitQuaternion::from_scaled_axis(c)), &mut warned)?;
                    let (mut sum, mut n) = (Vector3::zeros(), 0usize);
                    for fh in &frozen {
                        let (corr, rms) =
                            measure_frozen_holds(&r.hands[fh.hand], &fh.windows, &fh.ups).map_err(
                                |missing| {
                                    format!(
                                        "round {round}: Touch {} lost tracking in {missing} of {} frozen holds under trial tilt",
                                        fh.name,
                                        fh.windows.len()
                                    )
                                },
                            )?;
                        println!(
                            "round {round}: Touch {}: reads {:.3} deg of tilt; tracked tilt vs accelerometer {:.3} deg rms per hold",
                            fh.name,
                            corr.norm().to_degrees(),
                            rms.to_degrees()
                        );
                        sum += corr * fh.windows.len() as f64;
                        n += fh.windows.len();
                    }
                    if n == 0 {
                        return Err("tracked poses lost during hold leveling".into());
                    }
                    let m = sum / n as f64;
                    let dc = c - c_prev;
                    gain = ((m_prev - m).dot(&dc) / dc.norm_squared()).clamp(0.3, 1.5);
                    if m.norm() < 0.02f64.to_radians() {
                        break;
                    }
                    (c_prev, m_prev) = (c, m);
                    c += m / gain;
                }
                println!("the tracker read {:.0}% of the tilt", gain * 100.0);
                (UnitQuaternion::from_scaled_axis(c), "the holds")
            }
        };
        let cal = turned(&total);
        let v = total.scaled_axis().map(|x| x.to_degrees());
        println!(
            "world turned ({:+.3}, {:+.3}, {:+.3}) deg ({:.3} deg) to gravity",
            v.x,
            v.y,
            v.z,
            total.angle().to_degrees()
        );
        if !write {
            println!("(not written: run with --write)");
            return Ok(());
        }
        let mut cal = cal;
        cal.source = format!(
            "{}; leveled ({:+.3}, {:+.3}, {:+.3}) deg from {source_kind} of {}",
            cal.source,
            v.x,
            v.y,
            v.z,
            rec.display()
        );
        cal.validate()?;
        let reg_path = align::registration_path();
        let turned_reg = if compensate_registration && reg_path.exists() {
            let mut reg = align::load_registration(&reg_path)?;
            let turn = nalgebra::Isometry3::from_parts(nalgebra::Translation3::identity(), total);
            reg.lighthouse_from_world =
                align::PoseEntry::from_iso(&(reg.lighthouse_from_world.iso() * turn.inverse()));
            // the stations a registration measured, in the levelled world
            for m in &mut reg.measured {
                m.world_from_station =
                    align::PoseEntry::from_iso(&(turn * m.world_from_station.iso()));
            }
            Some(serde_json::to_vec_pretty(&reg).map_err(|e| e.to_string())?)
        } else {
            None
        };
        let cal_bytes = serde_json::to_vec_pretty(&cal).map_err(|e| e.to_string())?;
        commit_fit(interrupted(), || {
            save_gravity_files(
                path,
                &cal_bytes,
                turned_reg.as_deref().map(|b| (reg_path.as_path(), b)),
            )
        })?;
        println!("restart cv1touchd to use them");
        Ok(())
    };
    match run() {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Replays a recording through the Rust tracker and evaluates its output against the jig truth.
fn track_cmd(base: &Path, args: &[&str]) -> i32 {
    let run = || -> Result<track::replay::Replay, String> {
        let (mut cal_path, mut rest) = (file::default_path(), Vec::new());
        let mut custom_cal = false;
        let mut it = args.iter();
        while let Some(a) = it.next() {
            match *a {
                "--calibration" => {
                    cal_path = PathBuf::from(*it.next().ok_or("--calibration needs a path")?);
                    custom_cal = true;
                }
                "--registration" => {
                    it.next().ok_or("--registration needs a path")?;
                }
                "--fit-registration" => {}
                _ => rest.push(*a),
            }
        }
        let mut o = track_options(&rest)?;
        if custom_cal {
            o.apply_recorded_poses = false;
        }
        let cal = file::load(&cal_path)?;
        let dir = track::factory::openhmd_config_dir();
        track::replay::replay(
            &base.with_extension("rec"),
            &cal,
            &|leds| track::factory::imu(&dir, leds),
            &o,
        )
    };
    match run() {
        Ok(r) => {
            replay_warning(&r);
            for (hand, st) in r.stats.iter().enumerate() {
                if st.frames > 0 {
                    println!(
                        "tracker {}: {} frames: {} updates ({:.1} LEDs each, {} out of order, {} dropped on rebuild), {} not in view, {} too few matches, {} rejected; {} acquisitions ({} failed, {} refused); {} too old; {} outputs while tracking",
                        ["left", "right"][hand],
                        st.frames,
                        st.updates,
                        st.leds_used as f64 / st.updates.max(1) as f64,
                        st.out_of_order,
                        st.dropped_on_rebuild,
                        st.not_visible,
                        st.too_few,
                        st.rejected,
                        st.acquisitions,
                        st.failed_acquisitions,
                        st.refused_acquisitions,
                        st.too_old,
                        r.hands[hand].len()
                    );
                }
            }
            for (serial, a) in &r.agreement {
                println!("{}", agreement_line(serial, a));
            }
            let mut registration = args
                .iter()
                .position(|a| *a == "--registration")
                .and_then(|i| args.get(i + 1))
                .map_or_else(align::registration_path, PathBuf::from);
            if args.contains(&"--fit-registration") {
                // a registration fitted to this capture (for a calibration in another world frame)
                match fit_capture_registration(base, &r.hands, &registration) {
                    Ok(path) => registration = path,
                    Err(e) => eprintln!("cv1touch: no registration fitted: {e}"),
                }
            }
            eval_report_with(base, &r.hands, &registration)
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

/// Fits a registration to a capture (the tracked Touch against its truth) and writes it beside the
/// capture for the evaluation.
fn fit_capture_registration(
    base: &Path,
    hands: &[Vec<eval::Published>; 2],
    template: &Path,
) -> Result<PathBuf, String> {
    let truth_path = base.with_extension("truth.json");
    let tf: eval::TruthFile =
        serde_json::from_str(&std::fs::read_to_string(&truth_path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let truth = tf.truth();
    let (hand, _) = eval::pick_hand([&hands[0], &hands[1]], &truth)
        .ok_or("no Touch moved with the reference")?;
    let pairs: Vec<_> = hands[hand]
        .iter()
        .filter_map(|p| Some((eval::interpolate(&truth, p.t_ns)?, p.pose)))
        .collect();
    let sol = register::solve(
        &pairs,
        &register::Options {
            min_pairs: 500,
            ..register::Options::default()
        },
    )?;
    let mut reg = align::load_registration(template)?;
    reg.lighthouse_from_world = align::PoseEntry::from_iso(&sol.lighthouse_from_world);
    reg.measured.clear();
    reg.tracking_base = None;
    let out = std::env::temp_dir().join(format!(
        "cv1touch-fitted-registration-{}.json",
        std::process::id()
    ));
    align::save(&out, &reg)?;
    Ok(out)
}

/// Accuracy and latency of published poses against the jig truth recorded beside them.
fn eval_report(base: &Path, hands: &[Vec<eval::Published>; 2]) -> i32 {
    eval_report_with(base, hands, &align::registration_path())
}

fn eval_report_with(base: &Path, hands: &[Vec<eval::Published>; 2], registration: &Path) -> i32 {
    let truth_path = base.with_extension("truth.json");
    let tf: eval::TruthFile = match std::fs::read_to_string(&truth_path)
        .map_err(|e| e.to_string())
        .and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string()))
    {
        Ok(t) => t,
        Err(e) => {
            eprintln!("cv1touch: {}: {e}", truth_path.display());
            return 1;
        }
    };
    let truth = tf.truth();
    let reg = match align::load_registration(registration) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            return 1;
        }
    };
    let Some((hand, corr)) = eval::pick_hand([&hands[0], &hands[1]], &truth) else {
        eprintln!("cv1touch: no Touch moved with the reference");
        return 1;
    };
    let pubs = &hands[hand];
    let window = |name: &str, k: usize| {
        tf.windows
            .iter()
            .filter(|w| w.0 == name)
            .nth(k)
            .map(|w| (w.1, w.2))
    };
    let in_window = |w: Option<(u64, u64)>| -> Vec<eval::Published> {
        w.map_or(Vec::new(), |(a, b)| {
            pubs.iter()
                .filter(|p| p.t_ns >= a && p.t_ns <= b)
                .copied()
                .collect()
        })
    };
    let (still1, moving, still2) = (
        in_window(window("still", 0)),
        in_window(window("move", 0)),
        in_window(window("still", 1)),
    );
    let name = ["left", "right"][hand];
    println!(
        "{name} Touch on the jig (correlation {corr:.2}); {} published poses, {} truth samples",
        pubs.len(),
        truth.len()
    );
    // a still phase counts only while the truth itself is still (the pair may have been handled)
    let truly_still = |set: &[eval::Published]| -> Vec<eval::Published> {
        let Some(mid) = set
            .get(set.len() / 2)
            .and_then(|p| eval::interpolate(&truth, p.t_ns))
        else {
            return Vec::new();
        };
        set.iter()
            .filter(|p| {
                eval::interpolate(&truth, p.t_ns).is_some_and(|l| {
                    (l.translation.vector - mid.translation.vector).norm() < 0.002
                        && l.rotation.angle_to(&mid.rotation) < 0.3f64.to_radians()
                })
            })
            .copied()
            .collect()
    };
    let (still1, still2) = (truly_still(&still1), truly_still(&still2));
    let report = |label: &str, x: &nalgebra::Isometry3<f64>| -> f64 {
        let params = eval::SegmentParams::default();
        let first = eval::Truth {
            samples: &truth,
            world_from_lh: x.inverse(),
            segments: eval::offset_segments(pubs, &truth, x, 0, &params),
        };
        let (lag, _) = eval::lag_ms(&moving, &first, (-50, 150));
        if !lag.is_finite() {
            println!("== {label}");
            println!("  lag: unavailable (no comparable moving poses)");
            return lag;
        }
        let lag_ns = (lag * 1e6) as i64;
        let segments = eval::offset_segments(pubs, &truth, x, lag_ns, &params);
        let tr = eval::Truth {
            samples: &truth,
            world_from_lh: x.inverse(),
            segments,
        };
        let e0 = eval::errors(&moving, &tr, 0);
        let el = eval::errors(&moving, &tr, lag_ns);
        let (hops, n) = eval::hops(&moving, &tr, lag_ns, 0.005);
        println!("== {label}");
        let t0 = pubs.first().map_or(0, |p| p.t_ns);
        let segs: Vec<String> = tr
            .segments
            .iter()
            .map(|s| {
                format!(
                    "{:.1}-{:.1} s",
                    (s.start_ns - t0) as f64 * 1e-9,
                    (s.end_ns - t0) as f64 * 1e-9
                )
            })
            .collect();
        println!(
            "  jig segments (offset constant within each): {}",
            segs.join(", ")
        );
        println!(
            "  lag: {lag:.1} ms (published pose vs truth, moving; negative: the Touch runs ahead \
             of the reference)"
        );
        println!("  moving, as published: position median {:.1} p90 {:.1} p99 {:.1} max {:.1} mm (rms {:.1}); rotation median {:.2} p90 {:.2} deg ({} poses)", e0.pos_median_mm, e0.pos_p90_mm, e0.pos_p99_mm, e0.pos_max_mm, e0.pos_rms_mm, e0.rot_median_deg, e0.rot_p90_deg, e0.n);
        println!("  moving, lag removed:  position median {:.1} p90 {:.1} p99 {:.1} max {:.1} mm (rms {:.1}); rotation median {:.2} p90 {:.2} deg", el.pos_median_mm, el.pos_p90_mm, el.pos_p99_mm, el.pos_max_mm, el.pos_rms_mm, el.rot_median_deg, el.rot_p90_deg);
        println!(
            "  hops (error jumps > 5 mm between consecutive poses): {hops} of {n} ({:.1}%)",
            100.0 * hops as f64 / n.max(1) as f64
        );
        for h in [0.0, 20.0, 40.0] {
            let p = eval::prediction(&moving, &tr, h);
            println!("  predicted {h:>2.0} ms ahead with published velocities: position median {:.1} p90 {:.1} mm; rotation median {:.2} deg", p.pos_median_mm, p.pos_p90_mm, p.rot_median_deg);
        }
        for (label, set) in [("still 1", &still1), ("still 2", &still2)] {
            let (rms, max) = eval::jitter(set);
            let hf = eval::jitter_hf(set, 100_000_000);
            let e = eval::errors(set, &tr, 0);
            println!("  {label} (truth still): shake {hf:.2} mm rms (vs 100 ms mean); spread rms {rms:.2} mm max {max:.2} mm; error vs truth median {:.1} mm, {:.2} deg ({} poses)", e.pos_median_mm, e.rot_median_deg, set.len());
        }
        lag
    };
    let installed = reg.lighthouse_from_world.iso();
    let lag = report(
        "with the installed registration (what SteamVR shows)",
        &installed,
    );
    if !lag.is_finite() {
        println!("(no best-fit registration: moving lag unavailable)");
        return 0;
    }
    let lag_ns = (lag * 1e6) as i64;
    // best fit to this capture on its longest jig segment, the lag removed: tracking error alone
    let segs = eval::offset_segments(
        pubs,
        &truth,
        &installed,
        lag_ns,
        &eval::SegmentParams::default(),
    );
    if let Some(longest) = segs.iter().max_by_key(|s| s.end_ns - s.start_ns) {
        let pairs: Vec<_> = pubs
            .iter()
            .filter(|p| p.t_ns >= longest.start_ns && p.t_ns <= longest.end_ns)
            .filter_map(|p| {
                Some((
                    eval::interpolate(&truth, (p.t_ns as i64 - lag_ns).max(0) as u64)?,
                    p.pose,
                ))
            })
            .collect();
        match register::solve(
            &pairs,
            &register::Options {
                min_pairs: 500,
                ..register::Options::default()
            },
        ) {
            Ok(sol) => {
                let d = sol.lighthouse_from_world.inverse() * installed;
                println!(
                    "(best-fit registration differs from the installed one by {:.1} mm, {:.2} deg)",
                    d.translation.vector.norm() * 1e3,
                    d.rotation.angle().to_degrees()
                );
                report(
                    "with a best-fit registration (tracking error alone)",
                    &sol.lighthouse_from_world,
                );
            }
            Err(e) => println!("(no best-fit registration: {e})"),
        }
    }
    0
}

fn consistency_cmd(rec: &Path, cal: &Path) -> i32 {
    let result = capture::load(rec).and_then(|c| consistency::from_capture(&c, &file::load(cal)?));
    match result {
        Ok(c) => {
            println!("{c}");
            0
        }
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut words: Vec<&str> = args.iter().map(String::as_str).collect();
    // `setup --events` takes setup's other flags, in any place
    if words.first() == Some(&"setup") && !words.contains(&"--check") {
        if let Some(at) = words.iter().position(|w| *w == "--events") {
            words.remove(at);
            guided_setup::EVENTS.store(true, Ordering::Relaxed);
        }
    }
    if let Some((code, text)) = help(&words) {
        if code == 0 {
            print!("{text}");
        } else {
            eprint!("{text}");
        }
        process::exit(code);
    }
    let code = match words.as_slice() {
        ["setup"] => guided_setup::run(false, false, None),
        ["setup", "--redo", stage, flags @ ..] | ["setup", "--no-slip-check", "--redo", stage, flags @ ..]
            if flags.iter().all(|f| matches!(*f, "--no-slip-check" | "--quick")) =>
        {
            if args.iter().any(|a| a == "--no-slip-check") {
                guided_setup::SLIP_CHECK.store(false, Ordering::Relaxed);
            }
            // --quick named the short headset alignment, now the only one
            match cv1touch::setup::Stage::from_redo_name(stage) {
                Some(s) => guided_setup::run(false, false, Some(s)),
                None => {
                    eprintln!("cv1touch: --redo takes sensors, floor, model, buttons or headset");
                    2
                }
            }
        }
        ["setup", "--no-slip-check"] => {
            guided_setup::SLIP_CHECK.store(false, Ordering::Relaxed);
            guided_setup::run(false, false, None)
        }
        ["setup", "--check"] => guided_setup::run(true, false, None),
        ["setup", "--check", "--json"] | ["setup", "--json", "--check"] => guided_setup::run(true, true, None),
        ["status"] => status_board(shm::DEFAULT_NAME),
        ["status", "--shm", name] => status_board(name),
        ["status", "--json"] => json_status(),
        ["inputs", "--json"] => raw_inputs_json(),
        ["inputs", "reload"] => send("inputs reload"),
        ["--version"] | ["-V"] => { println!("cv1touch {} (shm ABI {})", env!("CARGO_PKG_VERSION"), cv1touch::ffi::CV1T_SHM_VERSION); 0 },
        ["doctor"] => doctor(false),
        ["doctor", "--json"] => doctor(true),
        ["alignment", "reload"] => send("alignment reload"),
        ["stop"] => stop(),
        ["pair", rest @ ..] => match pair::flags(rest) {
            Ok((mode, radio)) => pair::run(mode, radio),
            Err(why) => {
                if let Some(why) = why {
                    eprintln!("cv1touch: {why}");
                }
                usage()
            }
        },
        ["report", flags @ ..] if report::flags(flags).is_some() => {
            let (out, json, open) = report::flags(flags).unwrap();
            report::run(out, json, open)
        }
        ["sensors"] => sensors::status(),
        ["sensors", "install"] => sensors::install(),
        ["sensors", "remove"] => sensors::remove(),
        ["finish-setup"] => finish_setup::run(false),
        ["finish-setup", "--json"] => finish_setup::run(true),
        ["steamvr", "check-stopped"] => steamvr_stopped(),
        ["calibration", "capture"] => send("calibration capture"),
        ["calibration", "provisional"] => send("calibration provisional"),
        ["calibration", "load", path] => {
            let abs = std::path::absolute(PathBuf::from(path)).unwrap_or_else(|_| PathBuf::from(path));
            send_path(control::calibration_load_line(&abs))
        }
        ["haptic", hand, d, f, a] => send(&format!("haptic {hand} {d} {f} {a}")),
        ["test-inject"] => send("test-inject"),
        ["test-inject", on] => send(&format!("test-inject {on}")),
        ["inject", hand, inputs, ms] => send(&format!("inject {hand} {inputs} {ms}")),
        ["record", "start", path] => {
            let abs = std::path::absolute(PathBuf::from(path)).unwrap_or_else(|_| PathBuf::from(path));
            send_path(control::record_start_line(&abs, false))
        }
        ["record", "start", path, "--frames"] => {
            let abs = std::path::absolute(PathBuf::from(path)).unwrap_or_else(|_| PathBuf::from(path));
            send_path(control::record_start_line(&abs, true))
        }
        ["record", "stop"] => send("record stop"),
        ["rec-summary", path, rest @ ..] => {
            let mut windows = Vec::new();
            let mut it = rest.iter();
            while let Some(flag) = it.next() {
                if *flag != "--window" {
                    usage();
                }
                match it.next().map(|w| summary::parse_window(w)) {
                    Some(Ok(w)) => windows.push(w),
                    Some(Err(e)) => {
                        eprintln!("cv1touch: {e}");
                        process::exit(2);
                    }
                    None => usage(),
                }
            }
            rec_summary(Path::new(path), &windows)
        }
        ["calibrate", "inputs", rest @ ..] => {
            let mut out: Option<PathBuf> = None;
            let mut reset = false;
            let mut hand: Option<usize> = None;
            let mut it = rest.iter();
            while let Some(&arg) = it.next() {
                match arg {
                    "--out" => match it.next() {
                        Some(p) => out = Some(PathBuf::from(p)),
                        None => usage(),
                    },
                    "--reset" => reset = true,
                    "--hand" => match it.next().copied() {
                        Some("left") => hand = Some(0),
                        Some("right") => hand = Some(1),
                        _ => usage(),
                    },
                    _ => usage(),
                }
            }
            if reset && hand.is_some() {
                usage();
            }
            calibrate_inputs_for_hand(out.as_deref(), reset, hand, false)
        }
        ["calibrate"] => calibrate(&file::default_path()),
        ["calibrate", "--out", out] => calibrate(Path::new(out)),
        ["calibrate", "solve", rec, rest @ ..] => {
            let (mut out, mut force) = (file::default_path(), false);
            let mut it = rest.iter();
            while let Some(flag) = it.next() {
                match *flag {
                    "--out" => out = PathBuf::from(*it.next().unwrap_or_else(|| usage())),
                    "--force" => force = true,
                    _ => usage(),
                }
            }
            with_config_lock(true, || calibrate_solve(Path::new(rec), &out, force))
        }
        ["calibrate", "rig", base] => calibrate_rig(Path::new(base), false, None),
        ["calibrate", "rig", base, "--write"] => with_config_lock(true, || calibrate_rig(Path::new(base), true, None)),
        ["calibrate", "rig", base, "--out-dir", dir] => with_config_lock(true, || calibrate_rig(Path::new(base), true, Some(Path::new(dir)))),
        ["calibrate", "place", serial, rec, rest @ ..] => {
            let (mut cal, mut write) = (file::default_path(), false);
            let mut it = rest.iter();
            while let Some(flag) = it.next() {
                match *flag {
                    "--calibration" => cal = PathBuf::from(*it.next().unwrap_or_else(|| usage())),
                    "--write" => write = true,
                    _ => usage(),
                }
            }
            with_config_lock(write, || calibrate_place(serial, &Path::new(rec).with_extension("rec"), &cal, write))
        }
        ["calibrate", "gravity", rec, rest @ ..] => {
            let (mut cal, mut write) = (file::default_path(), false);
            let mut it = rest.iter();
            while let Some(flag) = it.next() {
                match *flag {
                    "--calibration" => cal = PathBuf::from(*it.next().unwrap_or_else(|| usage())),
                    "--write" => write = true,
                    _ => usage(),
                }
            }
            with_config_lock(write, || calibrate_gravity(&Path::new(rec).with_extension("rec"), &cal, write))
        }
        ["calibrate", "refine", rec, rest @ ..] => {
            let (mut cal, mut write) = (file::default_path(), false);
            let mut it = rest.iter();
            while let Some(flag) = it.next() {
                match *flag {
                    "--calibration" => cal = PathBuf::from(*it.next().unwrap_or_else(|| usage())),
                    "--write" => write = true,
                    _ => usage(),
                }
            }
            with_config_lock(write, || calibrate_refine(Path::new(rec), &cal, write))
        }
        ["register", "--headset"] => register_headset(),
        ["register"] => register_cmd(false, false),
        ["register", "--force"] => register_cmd(false, true),
        ["register", "--check"] => register_cmd(true, false),
        ["landmarks", "learn", rec] => landmarks_learn(Path::new(rec), false),
        ["landmarks", "learn", rec, "--write"] => with_config_lock(true, || landmarks_learn(Path::new(rec), true)),
        ["landmarks", "check", rec] => landmarks_check(Path::new(rec)),
        ["register", "--jig"] => register_jig(),
        ["register", "--holds", base] => register_holds(Path::new(base), false, None),
        ["register", "--holds", base, "--write"] => with_config_lock(true, || register_holds(Path::new(base), true, None)),
        ["register", "--holds", base, "--reference", r] => register_holds(Path::new(base), false, Some(r)),
        ["register", "--holds", base, "--reference", r, "--write"] => with_config_lock(true, || register_holds(Path::new(base), true, Some(r))),
        ["register", "--follow", base, "--reference", r] => register_follow(Path::new(base), false, Some(r), None),
        ["register", "--follow", base, "--reference", r, "--write"] => with_config_lock(true, || register_follow(Path::new(base), true, Some(r), None)),
        ["register", "--follow", base, "--reference", r, "--tracking-base", t] => register_follow(Path::new(base), false, Some(r), Some(t)),
        ["register", "--follow", base, "--reference", r, "--tracking-base", t, "--write"] => with_config_lock(true, || register_follow(Path::new(base), true, Some(r), Some(t))),
        ["register", "--stations", rec] => register_stations(Path::new(rec), false, None),
        ["register", "--stations", rec, "--write"] => with_config_lock(true, || register_stations(Path::new(rec), true, None)),
        ["register", "--stations", rec, "--out", out] => with_config_lock(true, || register_stations(Path::new(rec), true, Some(Path::new(out)))),
        ["register", "--solve", file] => register_solve_file(Path::new(file), false),
        ["register", "--solve", file, "--force"] => register_solve_file(Path::new(file), true),
        ["steamvr", "install"] => steamvr_install(None),
        ["steamvr", "install", "--legacy-assets", so, manifest] => steamvr_install(Some((Path::new(so), Path::new(manifest)))),
        ["steamvr", "check"] => steamvr_check(None, false),
        ["steamvr", "check", "--install-script"] => steamvr_check(None, true),
        ["steamvr", "check", "--legacy-assets", so, manifest] => steamvr_check(Some((Path::new(so), Path::new(manifest))), false),
        ["steamvr", "check", "--legacy-assets", so, manifest, "--install-script"] => steamvr_check(Some((Path::new(so), Path::new(manifest))), true),
        ["steamvr", "uninstall"] => steamvr_uninstall(),
        ["eval-capture"] => eval_capture(),
        ["input-test"] => input_test(),
        ["eval-capture", "--free"] => eval_capture_free(180),
        ["eval-capture", "--free", secs] => eval_capture_free(secs.parse().unwrap_or_else(|_| usage())),
        ["eval-capture", "--free", secs, "--frames"] => match capture_free_with(secs.parse().unwrap_or_else(|_| usage()), "Switch the controllers on, then move the jig through the play space: reach, swing, turn, fast and slow.", true) {
            Ok(_) => 0,
            Err(code) => code,
        },
        ["eval", base] => eval_cmd(Path::new(base)),
        ["track", base, rest @ ..] => track_cmd(Path::new(base), rest),
        ["eval-rig", base] => eval_rig(Path::new(base), false),
        ["eval-holds", base] => eval_holds(Path::new(base)),
        ["eval-rig", base, "--replay"] => eval_rig(Path::new(base), true),
        ["vr-devices"] => vr_devices(),
        ["monado-offset"] => monado_offset(),
        ["universe"] => universe_cmd(),
        ["universe-watch"] => send("universe-watch"),
        ["universe-watch", on @ ("on" | "off")] => send(&format!("universe-watch {on}")),
        ["tilt"] => send("tilt"),
        ["tilt", deg] => send(&format!("tilt {deg}")),
        ["sleep"] => show_sleep(),
        ["sleep", what, value] => send(&format!("sleep {what} {value}")),
        ["pin-base-station"] => pin_base_station(None),
        ["pin-base-station", "on"] => pin_base_station(Some(true)),
        ["pin-base-station", "off"] => pin_base_station(Some(false)),
        ["radio"] => radio(None),
        ["radio", mode] => radio(Some(mode)),
        ["vr-pulse", index] => vr_pulse(index, "300"),
        ["vr-pulse", index, ms] => vr_pulse(index, ms),
        ["fit-render"] => fit_render(None),
        ["fit-render", rec] => fit_render(Some(Path::new(rec))),
        ["consistency", rec] => consistency_cmd(Path::new(rec), &file::default_path()),
        ["consistency", rec, "--calibration", cal] => consistency_cmd(Path::new(rec), Path::new(cal)),
        ["pace", phases @ ..] if !phases.is_empty() => pace(&phases.iter().map(|s| s.to_string()).collect::<Vec<_>>()),
        _ => usage(),
    };
    process::exit(code);
}
#[cfg(test)]
mod tests {
    /// A stop read but unanswered counts once both locks clear, even if a later attempt found no
    /// socket.
    #[test]
    fn an_unanswered_stop_counts_once_nothing_runs() {
        use std::io::{Error, ErrorKind};
        let gone: std::io::Result<String> = Err(Error::from(ErrorKind::NotFound));
        assert!(super::stop_taken(&gone, true, false, false));
        assert!(!super::stop_taken(&gone, true, false, true));
        assert!(!super::stop_taken(&gone, false, false, false));
        assert!(super::stop_taken(&gone, false, true, true));
        assert!(!super::stop_taken(
            &Ok("ok stopping".into()),
            true,
            false,
            false
        ));
        assert!(super::unanswered(&super::answered(Ok(String::new()))));
    }

    /// A stop request the daemon read but never answered is not taken as acknowledged.
    #[test]
    fn an_empty_stop_reply_is_unanswered() {
        let unanswered = super::answered(Ok(String::new())).unwrap_err();
        assert_eq!(unanswered.kind(), std::io::ErrorKind::UnexpectedEof);
        assert!(super::answered(Ok("\n".into())).is_err());
        assert_eq!(
            super::answered(Ok("ok stopping".into())).unwrap(),
            "ok stopping"
        );
    }

    /// The stop file is created, never reopened: one already there, or a link in its place,
    /// is left as it is and still counts as asked.
    #[test]
    fn the_stop_file_is_created_only_when_missing() {
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join(cv1touch::supervise::STOP_FILE);
        assert!(super::request_stop_file(tmp.path()));
        assert!(file.is_file());
        std::fs::write(&file, b"kept").unwrap();
        assert!(super::request_stop_file(tmp.path()));
        assert_eq!(std::fs::read(&file).unwrap(), b"kept");
        assert!(!super::request_stop_file(&tmp.path().join("missing")));
    }

    #[test]
    fn redoing_sensor_positions_keeps_the_alignment_only_while_unmoved_sensors_agree() {
        use super::*;
        use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
        let sensor = |serial: &str, orient: [f64; 4], pos: [f64; 3]| {
            serde_json::json!({"serial": serial, "orient_xyzw": orient, "pos": pos,
                "rms_px": 0.1, "observations": 100})
        };
        let then: file::CalibrationFile = serde_json::from_value(serde_json::json!({
            "format": file::FORMAT, "version": 1, "created_unix_s": 1,
            "world": "test", "source": "synthetic recording",
            "sensors": [
                sensor("WMTD1", [0.0, 0.38268343, 0.0, 0.9238795], [0.3, 2.2, -2.6]),
                sensor("WMTD2", [0.0, -0.38268343, 0.0, 0.9238795], [-2.0, 2.3, -1.8]),
                sensor("WMTD3", [0.25881905, 0.0, 0.0, 0.96592583], [1.5, 0.8, 2.0]),
            ],
            "stats": {"reference": "WMTD1", "gravity_mps2": 9.81, "gravity_spread_deg": 0,
                "motion_segments": 10, "samples": 1000, "rejected_views": 0}
        }))
        .unwrap();
        let change = Isometry3::from_parts(
            Translation3::new(0.3, -0.1, 0.2),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.01, 1.2, -0.02)),
        );
        let moved = |cal: &file::CalibrationFile, by: &dyn Fn(usize) -> Isometry3<f64>| {
            let mut cal = cal.clone();
            for (i, s) in cal.sensors.iter_mut().enumerate() {
                let p = by(i) * calib::iso_from_xyzw(s.orient_xyzw, s.pos);
                let q = p.rotation.coords;
                s.orient_xyzw = [q.x as f32, q.y as f32, q.z as f32, q.w as f32];
                let t = p.translation.vector;
                s.pos = [t.x as f32, t.y as f32, t.z as f32];
            }
            cal.created_unix_s += 1;
            cal
        };
        // a new solve: the same sensors in a new world frame
        let now = moved(&then, &|_| change);
        let w = unmoved_world_change(&then, &now).expect("unmoved sensors agree");
        let d = w.change.inverse() * change;
        assert!(d.translation.vector.norm() < 1e-4 && d.rotation.angle() < 1e-4);
        // a sensor moved against the others, with no others to outvote it: realign
        let bump = Isometry3::translation(0.0, 0.0, 0.3);
        let bumped = moved(&then, &|i| if i == 0 { change * bump } else { change });
        assert!(unmoved_world_change(&then, &bumped).is_none());

        // the alignment maps every pose in the new world where it mapped it in the old one
        let lfw = Isometry3::from_parts(
            Translation3::new(1.0, 2.0, 3.0),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.2, -0.4, 0.1)),
        );
        let station = Isometry3::translation(2.0, 2.5, -1.0);
        let mut reg: align::Registration = serde_json::from_value(serde_json::json!({
            "format": align::REGISTRATION_FORMAT, "version": align::VERSION, "created_unix_s": 1,
            "lighthouse_from_world": align::PoseEntry::from_iso(&lfw),
            "universe_id": 1, "touch": "left", "reference": "LHR-1", "pairs": 1,
            "pos_rms_mm": 1.0, "rot_rms_deg": 1.0,
            "measured": [
                align::MeasuredStation::from_fit("LHB-1", &Isometry3::identity(), &station, 1, then.created_unix_s),
                align::MeasuredStation::from_fit("LHB-2", &Isometry3::identity(), &station, 1, 7),
            ],
        }))
        .unwrap();
        carry_registration(&mut reg, &change, then.created_unix_s, now.created_unix_s);
        let pose = Isometry3::translation(0.5, 1.0, -0.5);
        let e = (reg.lighthouse_from_world.iso() * change * pose).inverse() * (lfw * pose);
        assert!(e.translation.vector.norm() < 1e-5 && e.rotation.angle() < 1e-5);
        assert_eq!(reg.measured[0].calibration_unix_s, now.created_unix_s);
        let e = reg.measured[0].world_from_station.iso().inverse() * (change * station);
        assert!(e.translation.vector.norm() < 1e-5);
        assert_eq!(reg.measured[1].calibration_unix_s, 7);
    }

    /// Through a running daemon the command is passed on and its reply worded; with none it is
    /// read from or written to the settings file, keeping the tilt; anything else is an error.
    #[test]
    fn pin_base_station_goes_through_the_daemon_or_the_settings_file() {
        use std::io;
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("settings.json");
        let mut sent = String::new();
        let text = super::pin_base_station_with(Some(false), &path, |line| {
            sent = line.to_string();
            Ok("ok off".into())
        })
        .unwrap();
        assert_eq!(sent, "pin-base-station off");
        assert!(text.starts_with("Base-station pinning: off"), "{text}");
        assert!(!path.exists(), "the daemon saves it, not the command");
        let text =
            super::pin_base_station_with(
                None,
                &path,
                |_| Ok("ok on (not saved: disk full)".into()),
            )
            .unwrap();
        assert!(
            text.starts_with("Base-station pinning: on")
                && text.ends_with(" (not saved: disk full)"),
            "{text}"
        );
        let down = |_: &str| Err(io::Error::new(io::ErrorKind::ConnectionRefused, "down"));
        cv1touch::settings::save(
            &path,
            &cv1touch::settings::Settings {
                tilt_deg: Some(5.0),
                ..Default::default()
            },
        )
        .unwrap();
        let text = super::pin_base_station_with(Some(false), &path, down).unwrap();
        assert!(text.starts_with("Base-station pinning: off"), "{text}");
        assert_eq!(
            cv1touch::settings::load(&path).map(|s| (s.pin_base_station, s.tilt_deg)),
            Ok((false, Some(5.0)))
        );
        let text = super::pin_base_station_with(None, &path, down).unwrap();
        assert!(text.starts_with("Base-station pinning: off"), "{text}");
        assert!(
            super::pin_base_station_with(None, &path, |_| Ok("err unknown command".into()))
                .is_err()
        );
        let busy = |_: &str| Err(io::Error::new(io::ErrorKind::TimedOut, "slow"));
        assert!(super::pin_base_station_with(Some(true), &path, busy).is_err());
        assert_eq!(
            cv1touch::settings::load(&path).map(|s| s.pin_base_station),
            Ok(false),
            "a daemon that does not answer is not bypassed"
        );
    }

    #[test]
    fn help_lists_the_user_commands_and_how_to_see_the_rest() {
        let (code, text) = super::help(&["--help"]).unwrap();
        assert_eq!(code, 0);
        for command in [
            "setup",
            "doctor",
            "status",
            "input-test",
            "tilt",
            "sleep",
            "report",
            "stop",
        ] {
            assert!(
                text.contains(&format!("cv1touch {command} ")),
                "{command}: {text}"
            );
            assert!(super::command_help(command).is_some(), "{command}");
        }
        assert!(
            text.contains("cv1touch COMMAND --help") && text.contains("cv1touch help expert"),
            "{text}"
        );
        for expert in [
            "calibrate",
            "register",
            "track",
            "eval",
            "inject",
            "record",
            "BASE",
            "REC",
            "SHM",
            "rig",
            "jig",
        ] {
            assert!(!text.contains(&format!(" {expert}")), "{expert}: {text}");
        }
        assert_eq!(super::help(&[]).unwrap(), (2, text.clone()));
        assert_eq!(super::help(&["help"]).unwrap(), (0, text));
    }

    #[test]
    fn help_expert_lists_every_command_main_runs() {
        let (code, text) = super::help(&["help", "expert"]).unwrap();
        assert_eq!(code, 0);
        let source = include_str!("cv1touch.rs");
        let main =
            &source[source.find("\nfn main()").unwrap()..source.find("\nmod tests").unwrap()];
        let mut seen = 0;
        for line in main.lines() {
            let Some(rest) = line.trim_start().strip_prefix("[\"") else {
                continue;
            };
            let command = &rest[..rest.find('"').unwrap()];
            if command.starts_with('-') {
                continue;
            }
            seen += 1;
            assert!(text.contains(&format!("  cv1touch {command}")), "{command}");
            assert_eq!(
                super::help(&[command, "--help"]).map(|(code, _)| code),
                Some(0),
                "{command}"
            );
        }
        assert!(seen > 50, "{seen}");
    }

    #[test]
    fn command_help_shows_only_that_command() {
        for args in [
            &["setup", "--help"][..],
            &["setup", "-h"],
            &["setup", "--check", "--help"],
            &["help", "setup"],
        ] {
            let (code, text) = super::help(args).unwrap();
            assert_eq!(code, 0, "{args:?}");
            assert!(
                text.contains("cv1touch setup [--events] [--no-slip-check]")
                    && text.contains("setup --check"),
                "{text}"
            );
            assert_eq!(text.lines().count(), 2, "{text}");
        }
        let (_, text) = super::help(&["calibrate", "--help"]).unwrap();
        assert!(
            text.contains("calibrate solve REC") && !text.contains("cv1touch register"),
            "{text}"
        );
        assert_eq!(super::help(&["doctor"]), None);
        assert_eq!(super::help(&["--version"]), None);
    }

    #[test]
    fn an_unknown_command_says_so_and_fails() {
        for args in [
            &["bogus"][..],
            &["bogus", "--help"],
            &["help", "bogus"],
            &["--bogus"],
        ] {
            let (code, text) = super::help(args).unwrap();
            assert_eq!(code, 2, "{args:?}");
            assert!(
                text.contains("no command \"") && text.contains("See cv1touch --help."),
                "{text}"
            );
            assert!(!text.contains("usage:"), "{text}");
        }
    }

    #[test]
    fn steamvr_usage_shows_install_script_only_on_check() {
        let line = include_str!("cv1touch.rs")
            .lines()
            .find(|line| line.contains("steamvr uninstall"))
            .unwrap();
        assert!(
            line.contains("steamvr install [--legacy-assets SO MANIFEST] | steamvr check [--legacy-assets SO MANIFEST] [--install-script] | steamvr check-stopped | steamvr uninstall"),
            "{line}"
        );
        assert!(!line.contains("install|check"), "{line}");
    }

    #[test]
    fn universe_reports_skipped_tracking_as_unknown_and_recovers() {
        use std::io::Write;
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("vrserver.txt");
        std::fs::write(
            &path,
            "x lighthouse: LHR-REFERENCE: ----- BOOTSTRAPPED base 1234ABCD (best)\n",
        )
        .unwrap();
        let mut watch = cv1touch::steamvr_log::Watch::new(&path);
        watch.poll().unwrap();
        let mut file = std::fs::OpenOptions::new()
            .append(true)
            .open(&path)
            .unwrap();
        writeln!(
            file,
            "x lighthouse: LHR-EXAMPLE H: ----- BOOTSTRAPPED base 8765DCBA (best){}",
            "x".repeat(8192)
        )
        .unwrap();
        writeln!(
            file,
            "x lighthouse: LHR-REFERENCE: ----- BOOTSTRAPPED base 11112222 (best)"
        )
        .unwrap();
        watch.poll().unwrap();
        assert_eq!(
            universe_headset_status(&watch.bases, "LHR-REFERENCE"),
            "SteamVR's headset tracking state is unknown (log lines were skipped)"
        );
        writeln!(
            file,
            "x lighthouse: LHR-EXAMPLE H: ----- BOOTSTRAPPED base 8765DCBA (best)"
        )
        .unwrap();
        watch.poll().unwrap();
        assert_eq!(
            universe_headset_status(&watch.bases, "LHR-REFERENCE"),
            "SteamVR tracks the headset from base station LHB-8765DCBA (its log says)"
        );
        watch.bases.apply(&cv1touch::steamvr_log::Event::Lost {
            device: "LHR-EXAMPLE".into(),
        });
        assert!(universe_headset_status(&watch.bases, "LHR-REFERENCE")
            .starts_with("SteamVR has lost the headset's tracking;"));
    }

    use super::*;

    /// The board redraws over its last frame instead of clearing the screen, so an error on it
    /// is not copied into the scrollback on every frame; leftovers of a longer frame are erased.
    #[test]
    fn board_frame_redraws_in_place() {
        let frame = board_frame(
            "cv1touchd: last update 1 ms ago\ncv1touchd is running, but ...",
            None,
        );
        assert_eq!(
            frame,
            "\x1b[Hcv1touchd: last update 1 ms ago\x1b[K\ncv1touchd is running, but ...\x1b[K\n\x1b[J"
        );
        assert!(!frame.contains("\x1b[2J"), "{frame:?}");
    }

    /// A line that fills the terminal's width, or a multiple of it, leaves the cursor on the
    /// last column, where an erase would take the line's last character; shorter lines, empty
    /// ones and any line when the width is unknown are erased after as before.
    #[test]
    fn board_frame_keeps_the_last_column_of_a_full_line() {
        let erased =
            |line: &str, width| board_frame(&format!("{line}\n"), width).contains("\x1b[K");
        assert!(!erased("abcd", Some(4)));
        assert!(!erased("abcdefgh", Some(4)));
        assert!(erased("abc", Some(4)));
        assert!(erased("abcde", Some(4)));
        assert!(erased("", Some(4)));
        assert!(erased("abcd", None));
    }

    #[test]
    fn universe_says_a_registration_without_stations_follows_nothing() {
        let mut reg = initial_registration(7);
        assert_eq!(
            universe_none(&reg),
            Some("Your headset is not tracked by base stations, so there is nothing to follow.")
        );
        reg.stations = vec![align::StationPose {
            serial: "LHB-A".into(),
            pose: align::PoseEntry::from_iso(&nalgebra::Isometry3::identity()),
        }];
        assert_eq!(universe_none(&reg), None);
    }

    fn serial_fixture() -> (
        tempfile::TempDir,
        PathBuf,
        PathBuf,
        PathBuf,
        file::CalibrationFile,
    ) {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let rec = dir.join("capture.rec");
        let path = dir.join("calibration.json");
        let reg = dir.join("registration.json");
        let cal: file::CalibrationFile = serde_json::from_value(serde_json::json!({
            "format": file::FORMAT, "version": 1, "created_unix_s": 1,
            "world": "test", "source": "synthetic recording",
            "sensors": [{"serial": "camera1", "orient_xyzw": [0,0,0,1], "pos": [0,0,0], "rms_px": 0, "observations": 100}],
            "stats": {"reference": "camera1", "gravity_mps2": 9.81, "gravity_spread_deg": 0,
                "motion_segments": 10, "samples": 1000, "rejected_views": 0}
        })).unwrap();
        file::save(&path, &cal).unwrap();
        let mut registration = initial_registration(1);
        registration.reference = "REFERENCE".into();
        align::save(&reg, &registration).unwrap();
        let recorder = recorder::Recorder::new(1 << 20);
        recorder.start(&rec, 1).unwrap();
        let mut sensor = recorder::SensorInfo {
            width: 1280,
            height: 960,
            fx: 715.0,
            fy: 715.0,
            cx: 640.0,
            cy: 480.0,
            ..Default::default()
        };
        for (out, byte) in sensor.serial.iter_mut().zip(b"CAMERA1") {
            *out = *byte as _;
        }
        recorder.write(recorder::SENSOR_INFO, 1, &[recorder::as_bytes(&sensor)]);
        let spots = [(-0.5, -0.3, 2.0), (0.6, -0.2, 2.5), (0.0, 0.6, 3.0)];
        let model = calib::camera::CameraModel::from_sensor(&sensor);
        let blobs: Vec<_> = spots
            .iter()
            .map(|&(x, y, z)| {
                let xy = model.project(&nalgebra::Vector3::new(x, y, z)).unwrap();
                recorder::Blob {
                    x: xy.x as _,
                    y: xy.y as _,
                    led_id: -1,
                    ..Default::default()
                }
            })
            .collect();
        for k in 0..120 {
            let info = recorder::FrameInfo {
                serial: sensor.serial,
                frame_start_host_ns: 1 + k,
                ..Default::default()
            };
            recorder.write(
                recorder::FRAME_OBS,
                1 + k,
                &[recorder::as_bytes(&info), recorder::slice_bytes(&blobs)],
            );
        }
        let stats = recorder.stop();
        assert_eq!((stats.dropped, stats.write_errors), (0, 0));
        (tmp, rec, path, reg, cal)
    }

    #[test]
    fn mixed_case_station_command_uses_recorded_models_and_frames() {
        let (_dir, rec, path, reg, _) = serial_fixture();
        let stations = [(-0.5, -0.3, 2.0), (0.6, -0.2, 2.5), (0.0, 0.6, 3.0)]
            .into_iter()
            .enumerate()
            .map(|(i, (x, y, z))| {
                (
                    format!("BASE{i}"),
                    nalgebra::Isometry3::translation(x, y, z),
                )
            })
            .collect();
        assert_eq!(
            register_stations_with(&rec, false, None, &path, &reg, || Ok(stations)),
            0
        );
        std::fs::remove_dir_all(rec.parent().unwrap()).unwrap();
    }

    #[test]
    fn mixed_case_rig_command_gets_past_reference_and_intrinsics() {
        let (_dir, rec, path, reg, mut cal) = serial_fixture();
        cal.stats.reference = "CAMERA1".into();
        file::save(&path, &cal).unwrap();
        std::fs::write(rec.with_extension("truth.json"), serde_json::to_vec(&serde_json::json!({
            "format": "cv1touch-truth", "version": 1, "reference": "REFERENCE", "universe_id": 1,
            "windows": [], "samples": []
        })).unwrap()).unwrap();
        // No controllers were recorded: the command must reach that diagnosis,
        // rather than rejecting the reference or silently losing the camera model.
        let error = calibrate_rig_with(&rec, false, None, &path, &reg).unwrap_err();
        assert_eq!(error, "no Touch was tracked through the holds");
        std::fs::remove_dir_all(rec.parent().unwrap()).unwrap();
    }

    #[test]
    fn mixed_case_place_preserves_the_saved_spelling_and_reference() {
        let (_dir, rec, path, _, mut cal) = serial_fixture();
        let rf = track::refine::Refined {
            world_from_cam: nalgebra::Isometry3::translation(0.1, 0.2, 0.3),
            before_px: 1.0,
            after_px: 0.2,
            pairs: 500,
            frames: 100,
        };
        store_placed_sensor(&mut cal, "CAMERA1", &rf);
        assert_eq!(cal.sensors.len(), 1);
        assert_eq!(cal.sensors[0].serial, "camera1");
        assert_eq!(cal.stats.reference, cal.sensors[0].serial);
        assert_eq!(cal.sensors[0].observations, 500);
        assert_eq!(cal.sensors[0].pos, [0.1, 0.2, 0.3]);
        file::save(&path, &cal).unwrap();
        let saved = file::load(&path).unwrap();
        assert_eq!(saved.sensors[0].serial, "camera1");
        assert_eq!(saved.stats.reference, saved.sensors[0].serial);
        store_placed_sensor(&mut cal, "CAMERA2", &rf);
        assert_eq!(cal.sensors.len(), 2);
        assert_eq!(cal.sensors[1].serial, "CAMERA2");
        std::fs::remove_dir_all(rec.parent().unwrap()).unwrap();
    }

    fn capture_device(index: u32, class: vr::DeviceClass, serial: &str) -> vr::Device {
        vr::Device {
            index,
            class,
            serial: serial.into(),
            model: String::new(),
            tracking_system: "lighthouse".into(),
            controller_type: "knuckles".into(),
        }
    }

    #[test]
    fn capture_review_inventory_delay_does_not_stamp_the_pose_early() {
        let clock = std::cell::Cell::new(1);
        let pose_at = std::cell::Cell::new(0);
        let reference = capture_device(0, vr::CLASS_CONTROLLER, "REFERENCE");
        let mut sampled = TruthSampler::new(vec![reference.clone()]);
        let frame = sampled.sample(
            || clock.get(),
            || {
                clock.set(clock.get() + 1_000_000);
                pose_at.set(clock.get());
                vec![Some(nalgebra::Isometry3::identity())]
            },
            |i| {
                clock.set(clock.get() + 250_000);
                (i == 0).then(|| reference.clone())
            },
        );
        assert_eq!(frame.t_ns, pose_at.get());
        assert_eq!(clock.get() - frame.t_ns, 250_000);
        let sampled = sampled.finish(|i| (i == 0).then(|| reference.clone()));
        assert_eq!(sampled.tracks["REFERENCE"][0][0], pose_at.get() as f64);
    }

    #[test]
    fn capture_review_index_reuse_between_scans_drops_the_mixed_interval() {
        let mut sampled = TruthSampler::new(vec![capture_device(
            0,
            vr::CLASS_TRACKING_REFERENCE,
            "BASE-A",
        )]);
        for step in 0..=65 {
            let serial = if step < 2 { "BASE-A" } else { "BASE-B" };
            let x = if step < 2 { 1. } else { 99. };
            sampled.sample(
                || step * 8_000_000,
                || vec![Some(nalgebra::Isometry3::translation(x, 0., 0.))],
                |i| (i == 0).then(|| capture_device(i, vr::CLASS_TRACKING_REFERENCE, serial)),
            );
        }
        let sampled = sampled.finish(|i| {
            (i == 0).then(|| capture_device(i, vr::CLASS_TRACKING_REFERENCE, "BASE-B"))
        });
        assert_eq!(sampled.tracks["BASE-A"].len(), 1);
        assert!(sampled.tracks["BASE-A"].iter().all(|r| r[5] == 1.));
        assert_eq!(sampled.tracks["BASE-B"].len(), 1);
        assert!(sampled.tracks["BASE-B"].iter().all(|r| r[5] == 99.));
        assert_eq!(sampled.tracks["BASE-B"][0][0], 520_000_000.);
    }

    #[test]
    fn capture_review_validity_transition_drops_unconfirmed_poses() {
        let reference = capture_device(0, vr::CLASS_CONTROLLER, "REFERENCE");
        let mut sampled = TruthSampler::new(vec![reference.clone()]);
        for (now, x) in [
            (0, Some(1.)),
            (2_000_000, Some(1.)),
            (4_000_000, None),
            (6_000_000, Some(99.)),
        ] {
            sampled.sample(
                || now,
                || vec![x.map(|x| nalgebra::Isometry3::translation(x, 0., 0.))],
                |i| (i == 0).then(|| reference.clone()),
            );
        }
        let sampled = sampled.finish(|i| (i == 0).then(|| reference.clone()));
        assert_eq!(sampled.tracks["REFERENCE"].len(), 1);
        assert_eq!(sampled.tracks["REFERENCE"][0][5], 1.);
    }

    #[test]
    fn capture_review_an_unreadable_serial_cannot_confirm_a_track() {
        let unknown = capture_device(0, vr::CLASS_TRACKING_REFERENCE, "");
        let mut sampled = TruthSampler::new(vec![unknown.clone()]);
        sampled.sample(
            || 0,
            || vec![Some(nalgebra::Isometry3::identity())],
            |i| (i == 0).then(|| unknown.clone()),
        );
        let sampled = sampled.finish(|i| (i == 0).then(|| unknown.clone()));
        assert!(sampled.tracks.is_empty());
    }

    fn lighthouse_case_collisions() -> eval::TruthFile {
        serde_json::from_value(serde_json::json!({
            "format": eval::TRUTH_FORMAT, "version": 1, "reference": "REFERENCE", "universe_id": 1,
            "windows": [], "samples": [[1,0,0,0,1,0,0,0]],
            "others": [
                {"serial": "reference", "kind": "controller", "samples": [[2,0,0,0,1,0,0,0]]},
                {"serial": "BASE-A", "kind": "base", "samples": [[3,0,0,0,1,0,0,0]]},
                {"serial": "BASE-a", "kind": "base", "samples": [[4,0,0,0,1,0,0,0]]}
            ],
            "tracking_bases": {"REFERENCE": "BASE-A", "reference": "BASE-a"}
        }))
        .unwrap()
    }

    #[test]
    fn lighthouse_reference_prefers_exact_spelling_and_refuses_ambiguous_case() {
        let tf = lighthouse_case_collisions();
        let (reference, samples) = truth_track(&tf, Some("reference")).unwrap();
        assert_eq!(reference, "reference");
        assert_eq!(samples[0].t_ns, 2);
        let (reference, samples) = truth_track(&tf, Some("REFERENCE")).unwrap();
        assert_eq!(reference, "REFERENCE");
        assert_eq!(samples[0].t_ns, 1);
        assert_eq!(truth_track(&tf, None).unwrap().0, "REFERENCE");
        let error = truth_track(&tf, Some("Reference")).unwrap_err();
        assert!(
            error.contains("REFERENCE") && error.contains("reference"),
            "{error}"
        );
        assert!(
            error.contains("more than one") && error.contains("exact"),
            "{error}"
        );
    }

    #[test]
    fn lighthouse_tracking_base_prefers_exact_spelling_and_refuses_ambiguous_case() {
        let tf = lighthouse_case_collisions();
        assert_eq!(
            capture_tracking_base(&tf, Some("BASE-a"), "REFERENCE")
                .unwrap()
                .as_deref(),
            Some("BASE-a")
        );
        assert_eq!(
            capture_tracking_base(&tf, Some("BASE-A"), "REFERENCE")
                .unwrap()
                .as_deref(),
            Some("BASE-A")
        );
        assert_eq!(
            capture_tracking_base(&tf, None, "reference")
                .unwrap()
                .as_deref(),
            Some("BASE-a")
        );
        let error = capture_tracking_base(&tf, Some("base-a"), "REFERENCE").unwrap_err();
        assert!(
            error.contains("BASE-A") && error.contains("BASE-a"),
            "{error}"
        );
        assert!(
            error.contains("more than one") && error.contains("exact"),
            "{error}"
        );
    }

    #[test]
    fn lighthouse_cli_serials_resolve_to_recorded_spelling() {
        let tf: eval::TruthFile = serde_json::from_value(serde_json::json!({
            "format": eval::TRUTH_FORMAT, "version": 1, "reference": "REFERENCE", "universe_id": 1,
            "windows": [], "samples": [[1,0,0,0,1,0,0,0]],
            "others": [
                {"serial": "HEADSET", "kind": "hmd", "samples": [[2,0,0,0,1,0,0,0]]},
                {"serial": "BASE-A", "kind": "base", "samples": [[3,0,0,0,1,0,0,0]]}
            ],
            "tracking_bases": {"REFERENCE": "BASE-B"}
        }))
        .unwrap();
        let (reference, samples) = truth_track(&tf, Some("reference")).unwrap();
        assert_eq!(reference, "REFERENCE");
        assert_eq!(samples[0].t_ns, 1);
        let (headset, samples) = truth_track(&tf, Some("headset")).unwrap();
        assert_eq!(headset, "HEADSET");
        assert_eq!(samples[0].t_ns, 2);
        assert_eq!(truth_track(&tf, Some("hmd")).unwrap().0, "HEADSET");
        assert!(truth_track(&tf, Some("missing")).is_err());
        assert_eq!(
            capture_tracking_base(&tf, Some("base-a"), &reference)
                .unwrap()
                .as_deref(),
            Some("BASE-A")
        );
        assert_eq!(
            capture_tracking_base(&tf, None, &reference)
                .unwrap()
                .as_deref(),
            Some("BASE-B")
        );
        assert_eq!(
            capture_tracking_base(&tf, Some("unknown"), &reference)
                .unwrap()
                .as_deref(),
            Some("unknown")
        );
    }

    #[test]
    fn capture_review_paced_truth_file_round_trips_into_registration_readers() {
        let mut devices = vec![
            capture_device(0, vr::CLASS_HMD, "HEADSET"),
            capture_device(1, vr::CLASS_CONTROLLER, "INDEX-REFERENCE"),
            capture_device(2, vr::CLASS_CONTROLLER, "OTHER-CONTROLLER"),
            capture_device(3, vr::CLASS_TRACKING_REFERENCE, "BASE-A"),
            capture_device(4, vr::CLASS_TRACKING_REFERENCE, "BASE-OFFLINE"),
        ];
        // a headset of another tracking system, beside Lighthouse devices
        devices[0].tracking_system = "oculus".into();
        let mut sampled = TruthSampler::new(devices.clone());
        let polls = std::cell::Cell::new(0);
        let scans = std::cell::Cell::new(0);
        for (now, valid) in [
            (0, true),
            (8_000_000, true),
            (10_000_000, false),
            (12_000_000, true),
        ] {
            sampled.sample(
                || now,
                || {
                    polls.set(polls.get() + 1);
                    vec![
                        Some(nalgebra::Isometry3::identity()),
                        valid.then(nalgebra::Isometry3::identity),
                        Some(nalgebra::Isometry3::translation(1., 0., 0.)),
                        Some(nalgebra::Isometry3::translation(0., 2., 0.)),
                        None,
                    ]
                },
                |i| {
                    scans.set(scans.get() + 1);
                    devices.iter().find(|d| d.index == i).cloned()
                },
            );
        }
        assert_eq!((polls.get(), scans.get()), (4, 2));
        let sampled = sampled.finish(|i| devices.iter().find(|d| d.index == i).cloned());
        let windows = vec![("still".into(), 0, 12_000_000)];
        let bases = BTreeMap::from([("INDEX-REFERENCE".into(), "BASE-A".into())]);
        let file = paced_truth_file(
            "INDEX-REFERENCE".into(),
            42,
            windows.clone(),
            sampled,
            bases.clone(),
        );
        let encoded = serde_json::to_vec(&file).unwrap();
        let decoded: eval::TruthFile = serde_json::from_slice(&encoded).unwrap();
        assert_eq!(decoded.reference, "INDEX-REFERENCE");
        assert_eq!(
            (
                decoded.format.as_str(),
                decoded.version,
                decoded.universe_id
            ),
            (eval::TRUTH_FORMAT, 1, 42)
        );
        assert_eq!(decoded.windows, windows);
        assert_eq!(decoded.tracking_bases, bases);
        let (reference, poses) = truth_track(&decoded, None).unwrap();
        assert_eq!(reference, "INDEX-REFERENCE");
        assert_eq!(
            poses.len(),
            2,
            "keep the selected reference despite its tracking gap"
        );
        assert_eq!(poses[1].t_ns, 8_000_000);
        assert_eq!(decoded.others.len(), 3);
        assert!(decoded.others.iter().any(|t| t.kind == "hmd"));
        assert!(decoded
            .others
            .iter()
            .any(|t| t.kind == "controller" && t.samples.len() == 4));
        let stations = truth_stations(&decoded);
        assert_eq!(stations.len(), 1);
        assert_eq!(stations[0].0, "BASE-A");
        assert_eq!(stations[0].1.translation.vector.y, 2.);
        assert_eq!(decoded.tracking_systems["HEADSET"], "oculus");
        assert_eq!(decoded.tracking_systems["INDEX-REFERENCE"], "lighthouse");
        assert_eq!(capture_stations(&decoded, "INDEX-REFERENCE"), stations);
        assert!(capture_stations(&decoded, "HEADSET").is_empty());
    }

    #[test]
    fn a_capture_is_in_the_headset_universe() {
        let devices = [
            capture_device(0, vr::CLASS_TRACKING_REFERENCE, "BASE-A"),
            capture_device(1, vr::CLASS_CONTROLLER, "INDEX"),
            capture_device(2, vr::CLASS_HMD, "HEADSET"),
        ];
        let universe = |headset: Option<u64>| {
            capture_universe(&devices, |d| {
                if d.class == vr::CLASS_HMD {
                    headset
                } else {
                    Some(7)
                }
            })
        };
        assert_eq!(universe(Some(9)), 9);
        // a headset without one: any device's
        assert_eq!(universe(Some(0)), 7);
        assert_eq!(universe(None), 7);
        assert_eq!(capture_universe(&devices, |_| None), 0);
        // a non-Lighthouse headset with universe 0 must not inherit a stale CV1T or Lighthouse
        // device's universe ID
        let mut quest = capture_device(0, vr::CLASS_HMD, "QUEST-3");
        quest.tracking_system = "vrlink".into();
        let mut cv1t = capture_device(1, vr::CLASS_CONTROLLER, "CV1T-LEFT");
        cv1t.tracking_system = "oculus".into();
        let lh_base = capture_device(2, vr::CLASS_TRACKING_REFERENCE, "LHB-TEST-A");
        let mixed = [quest, cv1t, lh_base];
        assert_eq!(
            capture_universe(&mixed, |d| {
                if d.class == vr::CLASS_HMD {
                    Some(0)
                } else {
                    Some(1772213422)
                }
            }),
            0
        );
    }

    #[test]
    fn capture_review_delayed_inventory_is_spread_across_pose_ticks() {
        let delay = Duration::from_micros(250);
        let begin = Instant::now();
        for _ in 0..vr::MAX_DEVICES {
            thread::sleep(delay);
        }
        let full_scan = begin.elapsed();
        let reference = capture_device(0, vr::CLASS_CONTROLLER, "REFERENCE");
        let mut sampled = TruthSampler::new(vec![reference.clone()]);
        let clock = std::cell::Cell::new(0);
        let probes = std::cell::Cell::new(0);
        let mut previous = None;
        let mut max_gap = 0;
        let mut max_wall_step = Duration::ZERO;
        for _ in 0..256 {
            let before = probes.get();
            let start = Instant::now();
            let frame = sampled.sample(
                || clock.get(),
                || vec![Some(nalgebra::Isometry3::identity())],
                |i| {
                    probes.set(probes.get() + 1);
                    thread::sleep(delay);
                    clock.set(clock.get() + 250_000);
                    (i == 0).then(|| reference.clone())
                },
            );
            max_wall_step = max_wall_step.max(start.elapsed());
            assert!(probes.get() - before <= 1);
            if let Some(was) = previous {
                max_gap = max_gap.max(frame.t_ns - was);
            }
            previous = Some(frame.t_ns);
            clock.set(clock.get() + 2_000_000);
        }
        assert_eq!(probes.get(), 64);
        assert_eq!(max_gap, 2_250_000);
        eprintln!("delayed inventory (250 us/index): full scan {:.3} ms wall / 16.000 ms injected; incremental max {:.3} ms wall work per tick / 0.250 ms injected; max modeled pose gap {:.3} ms", full_scan.as_secs_f64() * 1000., max_wall_step.as_secs_f64() * 1000., max_gap as f64 * 1e-6);
    }

    fn control_error_board_note(kind: io::ErrorKind) -> String {
        let socket = Path::new("/fixture/run/cv1touch/control.sock");
        let mut description = None;
        let (complete, note) = board_status(42, false, |line, timeout| {
            assert_eq!(line, "status");
            assert_eq!(timeout, Duration::from_millis(200));
            let error = daemon_error(
                io::Error::new(kind, "fixture OS detail"),
                socket,
                timeout,
                DaemonPurpose::Command,
            );
            assert_eq!(error.kind(), kind);
            description = Some(error.to_string());
            Err(error)
        });
        assert!(complete.is_none());
        let note = note.expect("the board discarded the request failure");
        let (sensors, note) = board_sensors(complete.as_ref(), Some(&note), || {
            vec![shm::SensorStatus {
                frames: 77,
                ..Default::default()
            }]
        });
        assert_eq!(sensors[0].frames, 77);
        assert!(note.starts_with(&description.unwrap()), "{note}");
        assert!(!note.contains("first eight"), "{note}");
        note
    }

    #[test]
    fn missing_and_refused_control_errors_name_the_start_command() {
        for kind in [io::ErrorKind::NotFound, io::ErrorKind::ConnectionRefused] {
            let note = control_error_board_note(kind);
            assert!(note.contains("cv1touchd isn't running"), "{note}");
            #[cfg(unix)]
            assert!(note.contains("systemctl --user start cv1touchd"), "{note}");
            #[cfg(windows)]
            assert!(
                note.contains("Open cv1touch from the Start menu and choose Start daemon."),
                "{note}"
            );
            assert!(!note.contains("fixture OS detail"), "{note}");
            let line = cannot_reach(
                Path::new("/fixture/control.sock"),
                &daemon_error(
                    io::Error::new(kind, "fixture OS detail"),
                    Path::new("/fixture/control.sock"),
                    Duration::from_secs(1),
                    DaemonPurpose::Command,
                ),
            );
            assert_eq!(
                line,
                format!("cv1touch: cv1touchd isn't running. {START_DAEMON}")
            );
        }
    }

    /// The board says how to start a daemon whose shared memory is absent, as other commands do.
    #[test]
    fn the_board_says_how_to_start_a_stopped_daemon() {
        assert_eq!(
            board_waiting(&shm::ShmError::NotRunning),
            format!("cv1touchd isn't running. {START_DAEMON}")
        );
        let other = shm::ShmError::Io(io::Error::other("fixture OS detail"));
        assert_eq!(
            board_waiting(&other),
            "waiting for cv1touchd: fixture OS detail"
        );
    }

    /// Before setup has lined the controllers up, `universe` says so and what to run.
    #[test]
    fn universe_before_setup_says_to_run_setup() {
        let dir = tempfile::tempdir().unwrap();
        let error = universe_registration(&dir.path().join("registration.json"))
            .err()
            .unwrap();
        assert_eq!(
            error,
            "the controllers aren't aligned with the headset yet: run cv1touch setup"
        );
        let broken = dir.path().join("broken.json");
        std::fs::write(&broken, "{").unwrap();
        let error = universe_registration(&broken).err().unwrap();
        assert!(error.contains("broken.json"), "{error}");
    }

    /// With a fresh heartbeat in shared memory the daemon runs: a missing socket means this
    /// command looks for it elsewhere, so the board says that rather than how to start it.
    #[test]
    fn a_running_daemons_missing_socket_is_not_called_stopped() {
        for kind in [
            io::ErrorKind::NotFound,
            io::ErrorKind::ConnectionRefused,
            io::ErrorKind::PermissionDenied,
        ] {
            let (complete, note) = board_status(42, true, |_, timeout| {
                Err(daemon_error(
                    io::Error::new(kind, "fixture OS detail"),
                    Path::new("/fixture/control.sock"),
                    timeout,
                    DaemonPurpose::Command,
                ))
            });
            assert!(complete.is_none());
            let note = note.unwrap();
            assert!(!note.contains("isn't running"), "{note}");
            assert!(!note.contains("SHM"), "{note}");
            let unreachable = format!(
                "cv1touchd is running, but cv1touch can't reach its control socket at {}: run cv1touch as the same user, in the same login session, as cv1touchd",
                control::socket_path().display()
            );
            if kind == io::ErrorKind::PermissionDenied {
                assert!(note.contains("another user"), "{note}");
            } else {
                assert_eq!(note, unreachable);
            }
        }
    }

    #[test]
    fn denied_control_errors_name_the_socket_and_permissions() {
        let note = control_error_board_note(io::ErrorKind::PermissionDenied);
        assert!(
            note.contains("/fixture/run/cv1touch/control.sock"),
            "{note}"
        );
        assert!(note.contains("another user"), "{note}");
        assert!(note.contains("wrong permissions"), "{note}");
        assert!(note.contains("(fixture OS detail)"), "{note}");
    }

    #[test]
    fn timed_out_control_errors_name_the_budget_and_logs() {
        for kind in [io::ErrorKind::TimedOut, io::ErrorKind::WouldBlock] {
            let note = control_error_board_note(kind);
            assert!(
                note.contains("cv1touchd didn't answer within 0.2 s"),
                "{note}"
            );
            #[cfg(unix)]
            assert!(note.contains("journalctl --user _COMM=cv1touchd"), "{note}");
            #[cfg(windows)]
            assert!(
                note.contains(&cv1touch::supervise::log_file().display().to_string()),
                "{note}"
            );
            assert!(note.contains("(fixture OS detail)"), "{note}");
            for (timeout, seconds) in [
                (Duration::from_millis(750), "0.75"),
                (Duration::from_secs(1), "1"),
                (Duration::from_secs(5), "5"),
            ] {
                let error = daemon_error(
                    io::Error::new(kind, "fixture OS detail"),
                    Path::new("/fixture/control.sock"),
                    timeout,
                    DaemonPurpose::Command,
                );
                assert_eq!(error.kind(), kind);
                assert!(
                    error.to_string().contains(&format!("within {seconds} s")),
                    "{error}"
                );
            }
        }
    }

    #[test]
    fn unknown_control_errors_keep_their_details() {
        let note = control_error_board_note(io::ErrorKind::InvalidData);
        assert!(note.starts_with("fixture OS detail."), "{note}");
        assert!(!note.contains("isn't running"), "{note}");
        assert!(!note.contains("permissions"), "{note}");
    }

    #[test]
    fn control_error_messages_keep_the_raw_os_detail() {
        #[cfg(unix)]
        let error = io::Error::from_raw_os_error(13);
        #[cfg(windows)]
        let error = io::Error::from_raw_os_error(5);
        let raw = error.to_string();
        let error = daemon_error(
            error,
            Path::new("/fixture/control.sock"),
            Duration::from_secs(1),
            DaemonPurpose::Command,
        );
        assert_eq!(error.kind(), io::ErrorKind::PermissionDenied);
        assert!(error.to_string().ends_with(&format!("({raw})")), "{error}");
    }

    #[cfg(unix)]
    #[test]
    fn the_board_keeps_the_control_path_length_error() {
        let path = format!("/{}/control.sock", "r".repeat(94));
        let socket = Path::new(&path);
        let (complete, note) = board_status(42, false, |_, timeout| {
            let long = platform::ipc::path_too_long(socket).unwrap();
            Err(daemon_error(
                io::Error::new(io::ErrorKind::InvalidInput, long),
                socket,
                timeout,
                DaemonPurpose::Command,
            ))
        });
        assert!(complete.is_none());
        let unavailable = note.unwrap();
        let (_, note) = board_sensors(complete.as_ref(), Some(&unavailable), Vec::new);
        for expected in [
            "too long (108 bytes",
            "at most 107 bytes",
            "XDG_RUNTIME_DIR",
            &path,
        ] {
            assert!(note.contains(expected), "{note}");
        }
        assert!(!note.contains("isn't running"), "{note}");
    }

    #[test]
    fn the_board_status_read_keeps_the_budget_and_generation_filter() {
        for (reply, expected) in [
            ("ok {\"generation\":42}", true),
            ("ok {\"generation\":41}", false),
            ("ok {\"generation\":\"42\"}", false),
            ("err unavailable", false),
            ("ok {", false),
            ("{\"generation\":42}", false),
        ] {
            let mut calls = 0;
            let (complete, problem) = board_status(42, false, |line, timeout| {
                calls += 1;
                assert_eq!(line, "status");
                assert_eq!(timeout, Duration::from_millis(200));
                Ok(reply.into())
            });
            assert_eq!(calls, 1);
            assert_eq!(complete.is_some(), expected, "{reply}");
            assert!(
                problem.is_none(),
                "a protocol response was diagnosed as a transport error"
            );
        }
    }

    #[test]
    fn stop_reports_an_absent_daemon_without_start_advice() {
        for kind in [io::ErrorKind::NotFound, io::ErrorKind::ConnectionRefused] {
            let (code, message) = stop_failure(
                Path::new("/fixture/control.sock"),
                io::Error::new(kind, "fixture OS detail"),
                false,
            );
            assert_eq!(code, 1);
            assert_eq!(message, "cv1touch: cv1touchd isn't running");
        }
    }

    #[test]
    fn stop_reports_a_running_daemon_with_an_unreachable_socket_consistently() {
        for kind in [io::ErrorKind::NotFound, io::ErrorKind::ConnectionRefused] {
            let (code, message) = stop_failure(
                Path::new("/fixture/control.sock"),
                io::Error::new(kind, "fixture OS detail"),
                true,
            );
            assert_eq!(code, 2);
            assert!(
                message.contains("cv1touchd is running but isn't answering its control socket"),
                "{message}"
            );
            assert!(message.contains("/fixture/control.sock"), "{message}");
            #[cfg(unix)]
            assert!(
                message.contains("journalctl --user _COMM=cv1touchd"),
                "{message}"
            );
            #[cfg(windows)]
            assert!(message.contains("cv1touchd.log"), "{message}");
            assert!(!message.contains("isn't running"), "{message}");
            assert!(!message.contains("start cv1touchd"), "{message}");
            assert!(!message.contains("Start daemon"), "{message}");
        }
    }

    #[test]
    fn checks_report_expected_absence_without_start_advice() {
        for kind in [io::ErrorKind::NotFound, io::ErrorKind::ConnectionRefused] {
            let error = daemon_error(
                io::Error::new(kind, "fixture OS detail"),
                Path::new("/fixture/control.sock"),
                Duration::from_secs(5),
                DaemonPurpose::Check,
            );
            assert_eq!(error.kind(), kind);
            assert_eq!(error.to_string(), "cv1touchd isn't running");
        }
    }

    #[test]
    fn board_sensor_selection_keeps_complete_legacy_and_fallback_diagnostics() {
        for (value, expected) in [
            (serde_json::json!({"sensors": [], "sensor_total": 0}), ""),
            (
                serde_json::json!({"sensors": []}),
                "This cv1touchd is older than cv1touch and shows only the first eight sensors.",
            ),
        ] {
            let (sensors, note) = board_sensors(Some(&value), Some("unused failure"), || {
                panic!("complete diagnostics must not read the prefix")
            });
            assert!(sensors.is_empty());
            assert_eq!(note, expected);
        }
        for value in [
            None,
            Some(serde_json::json!({"sensors": [] , "sensor_total": 1})),
        ] {
            let (sensors, note) = board_sensors(value.as_ref(), None, || {
                vec![shm::SensorStatus {
                    frames: 77,
                    ..Default::default()
                }]
            });
            assert_eq!(sensors[0].frames, 77);
            assert_eq!(note, "cv1touchd's status couldn't be read.");
        }
        // a full prefix may leave sensors out; a shorter one holds them all
        for (count, expected) in [
            (shm::MAX_SENSORS - 1, "cv1touchd's status couldn't be read."),
            (
                shm::MAX_SENSORS,
                "cv1touchd's status couldn't be read. Only the first eight sensors are shown.",
            ),
        ] {
            let (sensors, note) =
                board_sensors(None, None, || vec![shm::SensorStatus::default(); count]);
            assert_eq!(sensors.len(), count);
            assert_eq!(note, expected);
        }
    }

    /// A control socket path Linux cannot address is named as the reason the daemon cannot be
    /// reached, with the remedy; one it can address keeps the connection error.
    #[cfg(unix)]
    #[test]
    fn a_control_socket_path_over_the_linux_limit_is_explained() {
        let refused = io::Error::from(io::ErrorKind::ConnectionRefused);
        for socket in [
            format!("/{}/control.sock", "r".repeat(93)),
            format!("/{}r/control.sock", "é".repeat(46)),
        ] {
            assert_eq!(socket.len(), 107);
            let socket = Path::new(&socket);
            assert_eq!(socket_path_problem(socket), None);
            let line = cannot_reach(socket, &refused);
            assert!(
                line.starts_with("cv1touch: cannot reach cv1touchd at /"),
                "{line}"
            );
            assert!(line.contains(&refused.to_string()), "{line}");
        }
        for socket in [
            format!("/{}/control.sock", "r".repeat(94)),
            format!("/{}/control.sock", "é".repeat(47)),
        ] {
            assert_eq!(socket.len(), 108);
            let socket = Path::new(&socket);
            let long = platform::ipc::path_too_long(socket).unwrap();
            let error = daemon_error(
                io::Error::new(io::ErrorKind::InvalidInput, long),
                socket,
                Duration::from_secs(5),
                DaemonPurpose::Command,
            );
            let line = cannot_reach(socket, &error);
            assert!(
                line.starts_with("cv1touch: cannot reach cv1touchd at "),
                "{line}"
            );
            assert!(
                line.contains("too long (108 bytes; Linux allows at most 107 bytes)"),
                "{line}"
            );
            assert!(line.contains("XDG_RUNTIME_DIR"), "{line}");
            assert!(!line.contains("--runtime-dir"), "{line}");
            assert!(line.ends_with(&socket.display().to_string()), "{line}");
            assert!(!line.contains("invalid input"), "{line}");
        }
    }

    /// A replay reports the observed counts the pose watch judges by, beside the raw ones.
    #[test]
    fn a_replayed_agreement_reports_observed_checks() {
        let a = track::tracker::CameraAgreement {
            median_px: 0.5,
            samples: 30,
            checks: 100,
            misses: 70,
            observed_checks: 40,
            observed_misses: 3,
            ..Default::default()
        };
        assert_eq!(
            agreement_line("S0", &a),
            "sensor S0: agrees with the others to 0.50 px median, offset 0.00 px (30 cross-checks); missed 3 of 40 frames with observed LEDs (70 of 100 checks including unlabeled blobs)"
        );
    }

    /// `doctor`'s checks from the daemon's status: the sensors' poses and hot-plug state, and a
    /// warning, which does not fail, while SteamVR tracks the headset from a base station no
    /// registration measured; nothing of the last otherwise.
    /// The headset's USB presence: connected passes, unplugged fails with the plain advice, and
    /// a USB listing that fails is a warning.
    #[test]
    fn doctor_first_checks_the_headset_is_on_usb() {
        let node = |product| platform::usb::Node {
            id: "1-2".into(),
            product,
            name: String::new(),
            driver: None,
            problem: None,
            parent: None,
        };
        assert!(rift_usb_check(Ok(vec![node(0x0211), node(RIFT_CV1)]), false).1);
        assert_eq!(
            rift_usb_check(Ok(vec![node(0x0211)]), false),
            ("headset_usb", false, status::RIFT_UNPLUGGED.to_string())
        );
        // on auto a FreeTouch dongle would do too: no radio is connected
        assert_eq!(
            rift_usb_check(Ok(vec![node(0x0211)]), true),
            ("headset_usb", false, status::NO_RADIO.to_string())
        );
        assert!(rift_usb_check(Ok(vec![node(RIFT_CV1)]), true).1);
        let listing = rift_usb_check(Err(io::Error::other("denied")), true);
        assert!(listing.1 && listing.2.starts_with("warning: "));
        let unlisted = || -> io::Result<Vec<platform::usb::Node>> { Ok(vec![]) };
        let open = serde_json::json!({"rift": {"open": true}});
        assert!(
            headset_check(Some(&open), false, || panic!("no USB probe while open"))
                .unwrap()
                .1
        );
        let legacy = serde_json::json!({"engine_ready": false});
        assert_eq!(
            headset_check(Some(&legacy), false, || panic!("no USB probe")),
            None
        );
        assert!(!headset_check(None, false, unlisted).unwrap().1);
        assert_eq!(
            headset_check(None, true, unlisted).unwrap().2,
            status::NO_RADIO
        );
        let closed = serde_json::json!({"rift": {"open": false, "error": null}});
        assert!(!headset_check(Some(&closed), false, unlisted).unwrap().1);
        let failing = serde_json::json!({"rift": {"open": false, "error": "no Rift CV1 found"}, "sensors": []});
        let checks = daemon_checks(&failing, &Default::default());
        assert_eq!((checks[0].0, checks[0].1), ("headset", false));
    }

    /// The newest backup beside a damaged calibration that still loads; damaged backups and
    /// unrelated files are passed over.
    #[test]
    fn doctor_names_the_newest_calibration_backup_that_loads() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        assert_eq!(newest_valid_backup(&path), None);
        let cal: file::CalibrationFile = serde_json::from_value(serde_json::json!({
            "format": file::FORMAT, "version": 1, "created_unix_s": 1,
            "world": "test", "source": "synthetic recording",
            "sensors": [{"serial": "camera1", "orient_xyzw": [0,0,0,1], "pos": [0,0,0], "rms_px": 0, "observations": 100}],
            "stats": {"reference": "camera1", "gravity_mps2": 9.81, "gravity_spread_deg": 0,
                "motion_segments": 10, "samples": 1000, "rejected_views": 0}
        })).unwrap();
        let at = |name: &str, secs: u64, valid: bool| {
            let p = tmp.path().join(name);
            if valid {
                file::save(&p, &cal).unwrap();
            } else {
                std::fs::write(&p, "{\"format").unwrap();
            }
            std::fs::File::options()
                .write(true)
                .open(&p)
                .unwrap()
                .set_modified(UNIX_EPOCH + Duration::from_secs(secs))
                .unwrap();
            p
        };
        at("calibration.json", 50, false);
        at("calibration.json.bak-1", 10, true);
        let newer = at("calibration.json.bak-2", 20, true);
        at("calibration.json.bak-3", 30, false);
        at("other.json.bak-4", 40, true);
        assert_eq!(newest_valid_backup(&path), Some(newer));
    }

    #[test]
    fn doctor_checks_the_daemons_status_including_the_headset_alignment() {
        let status = |base: Option<&str>| {
            serde_json::json!({
                "alignment": {"registration": true, "unmeasured_base": base},
                "sensors": [{"serial": "S0"}],
                "sensor_hotplug": {"pending": [{"serial": "S1", "state": "opening", "detail": "The engine is opening this sensor"}], "scan_error": null},
            })
        };
        let names = |checks: &[DoctorCheck]| checks.iter().map(|c| c.0).collect::<Vec<_>>();
        let none = std::collections::BTreeSet::new();
        assert_eq!(
            names(&daemon_checks(&status(None), &none)),
            ["sensor_poses", "sensor_hotplug"]
        );
        let checks = daemon_checks(&status(Some("LHB-X")), &none);
        assert_eq!(
            names(&checks),
            ["sensor_poses", "sensor_hotplug", "headset_alignment"]
        );
        assert_eq!(
            checks[2],
            (
                "headset_alignment",
                true,
                format!("warning: SteamVR tracks the headset from base station LHB-X, which no headset alignment measured, so the controllers can appear centimeters off: {} while SteamVR tracks the headset from LHB-X", track::repose::redo_headset(cfg!(windows)))
            )
        );
        let mut other = status(None);
        other["alignment"]["headset"] = "other".into();
        let checks = daemon_checks(&other, &none);
        assert_eq!(
            names(&checks),
            ["sensor_poses", "sensor_hotplug", "headset"]
        );
        assert!(
            checks[2].1
                && checks[2]
                    .2
                    .starts_with("warning: SteamVR's headset is not the one")
        );
        let mut waiting = status(None);
        waiting["alignment"]["base_pin"] =
            serde_json::json!({"base": null, "owner": null, "waiting_for": "LHB-0000000A"});
        let checks = daemon_checks(&waiting, &none);
        assert_eq!(
            names(&checks),
            ["sensor_poses", "sensor_hotplug", "base_station_pin"]
        );
        assert!(
            checks[2].1
                && checks[2]
                    .2
                    .starts_with("warning: SteamVR is waiting to see base station LHB-0000000A")
        );
    }

    /// With a FreeTouch dongle as the radio, doctor names it and asks nothing of the headset:
    /// no headset USB check and no headset failure, even with an open that failed earlier.
    #[test]
    fn doctor_passes_with_a_freetouch_dongle_as_the_radio() {
        use cv1touch::settings::RadioMode;
        let mut status = serde_json::json!({
            "rift": {"open": false, "error": "no Rift CV1 found"},
            "radio": {"kind": "freetouch", "mode": "auto", "mode_override": null, "firmware": "3.1", "firmware_newer": false, "drops": 0, "faults": 0},
            "sensors": [],
        });
        let none = std::collections::BTreeSet::new();
        let checks = daemon_checks(&status, &none);
        assert!(checks.iter().all(|c| c.0 != "headset"), "{checks:?}");
        assert!(checks.contains(&(
            "radio",
            true,
            "the FreeTouch dongle (firmware 3.1) is the controllers' radio".into()
        )));
        let never = || panic!("the daemon says");
        let unlisted = || panic!("the daemon lists the radios on USB");
        assert!(headset_not_needed(Some(&status), never, unlisted));
        // set to the dongle and waiting for one: no headset USB check, but the wait is said
        status["radio"] =
            serde_json::json!({"kind": null, "mode": "dongle", "mode_override": null});
        status["rift"]["error"] = "waiting for a FreeTouch dongle (radio is set to dongle)".into();
        assert!(headset_not_needed(Some(&status), never, unlisted));
        let checks = daemon_checks(&status, &none);
        assert!(checks.contains(&(
            "headset",
            false,
            "waiting for a FreeTouch dongle (radio is set to dongle)".into()
        )));
        // an override to the headset, auto, or a daemon too old to say: the headset is checked
        status["radio"]["mode_override"] = "headset".into();
        assert!(!headset_not_needed(Some(&status), never, unlisted));
        status["radio"] = serde_json::json!({"kind": null, "mode": "auto", "mode_override": null, "detected": ["headset", "dongle"]});
        assert!(!headset_not_needed(Some(&status), never, unlisted));
        // auto with only a dongle on USB, as the daemon lists it or, from an older one, USB does
        status["radio"]["detected"] = serde_json::json!(["dongle"]);
        assert!(headset_not_needed(Some(&status), never, unlisted));
        status["radio"]["detected"] = serde_json::json!([]);
        assert!(!headset_not_needed(Some(&status), never, unlisted));
        status["radio"]["detected"] = serde_json::Value::Null;
        assert!(headset_not_needed(Some(&status), never, || (false, true)));
        assert!(!headset_not_needed(Some(&status), never, || (true, true)));
        assert!(!headset_not_needed(
            Some(&serde_json::json!({})),
            never,
            unlisted
        ));
        // without a daemon, as this environment and the settings say
        let both = || (true, true);
        assert!(headset_not_needed(None, || RadioMode::Dongle, both));
        assert!(!headset_not_needed(None, || RadioMode::Auto, both));
        assert!(headset_not_needed(
            None,
            || RadioMode::Auto,
            || (false, true)
        ));
        assert!(!headset_not_needed(
            None,
            || RadioMode::Headset,
            || (false, true)
        ));
    }

    /// `radio` sets the mode through a running daemon or, with none, in the settings file, and
    /// shows the mode, any override and the radio in use.
    #[test]
    fn radio_goes_through_the_daemon_or_the_settings_file() {
        use cv1touch::settings::{self, RadioMode};
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("settings.json");
        let status = |radio: serde_json::Value| {
            format!(
                "ok {}",
                serde_json::json!({"radio": radio, "rift": {"open": true}})
            )
        };
        let mut sent = Vec::new();
        let unlisted = || panic!("the daemon lists the radios on USB");
        let text = super::radio_with(
            Some(RadioMode::Dongle),
            &path,
            None,
            |line| {
                sent.push(line.to_string());
                Ok(if line == "status" {
                    status(serde_json::json!({"kind": "freetouch", "firmware": "3.1", "mode": "dongle", "mode_override": null, "detected": ["headset", "dongle"]}))
                } else {
                    "ok dongle".into()
                })
            },
            unlisted,
        )
        .unwrap();
        assert_eq!(sent, ["radio dongle", "status"]);
        assert_eq!(
            text,
            "Radio: dongle\nIn use: the FreeTouch dongle (firmware 3.1)\nConnected: headset, dongle"
        );
        assert!(!path.exists(), "the daemon saves it, not the command");
        // an older daemon does not list the radios on USB: USB is listed here
        let text = super::radio_with(
            None,
            &path,
            None,
            |_| {
                Ok(status(serde_json::json!({"kind": "headset", "mode": "dongle", "mode_override": "headset"})))
            },
            || (true, false),
        )
        .unwrap();
        assert_eq!(
            text,
            "Radio: dongle, overridden by CV1TOUCH_RADIO=headset\nIn use: the Rift CV1 headset\nConnected: headset"
        );
        let down = |_: &str| Err(io::Error::new(io::ErrorKind::ConnectionRefused, "down"));
        settings::save(
            &path,
            &settings::Settings {
                tilt_deg: Some(5.0),
                ..Default::default()
            },
        )
        .unwrap();
        let text = super::radio_with(Some(RadioMode::Headset), &path, None, down, || {
            (false, false)
        })
        .unwrap();
        assert_eq!(
            text,
            "Radio: headset (cv1touchd uses it when it starts)\nIn use: none (cv1touchd is not running)\nConnected: none"
        );
        assert_eq!(
            settings::load(&path).map(|s| (s.radio_mode, s.tilt_deg)),
            Ok((RadioMode::Headset, Some(5.0)))
        );
        let text =
            super::radio_with(None, &path, Some(RadioMode::Auto), down, || (false, true)).unwrap();
        assert!(
            text.starts_with("Radio: headset, overridden by CV1TOUCH_RADIO=auto")
                && text.ends_with("\nConnected: dongle"),
            "{text}"
        );
        // an older daemon refuses the command or does not say
        assert!(super::radio_with(
            Some(RadioMode::Auto),
            &path,
            None,
            |_| Ok("err unknown command".into()),
            unlisted
        )
        .is_err());
        assert!(super::radio_with(
            None,
            &path,
            None,
            |_| Ok(status(serde_json::Value::Null)),
            unlisted
        )
        .is_err());
    }

    /// `cv1touch sleep` words an older daemon's controller sleep for a FreeTouch dongle, and
    /// leaves a reply that already does, or says never, as it is.
    #[test]
    fn sleep_with_a_dongle_says_the_controllers_own_timeout() {
        let sensors = "; sensors sleep after 300 s";
        assert_eq!(
            dongle_sleep_reply(&format!(
                "ok sleep: controllers sleep after 120 s without moving{sensors}"
            )),
            format!(
                "ok sleep: {}{sensors}",
                status::dongle_controller_sleep(120)
            )
        );
        for kept in [
            format!(
                "ok sleep: {}{sensors}",
                status::dongle_controller_sleep(120)
            ),
            format!("ok sleep: controllers never sleep{sensors}"),
            format!("ok sleep: controllers sleep after 0 s without moving{sensors}"),
            "err unknown command".to_string(),
        ] {
            assert_eq!(dongle_sleep_reply(&kept), kept);
        }
    }

    /// Setup files never made are one "todo" line that passes; one that is there but unusable
    /// fails and says setup makes it again; one that loads is named by its path.
    #[test]
    fn doctor_counts_setup_files_never_made_as_one_todo() {
        let dir = std::env::temp_dir().join(format!("cv1touch-doctor-{}", process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let broken = dir.join("registration.json");
        std::fs::write(&broken, "{").unwrap();
        let absent = |name: &str| (dir.join(name), Err(format!("{name}: no such file")));
        let ((c, c_err), (r, r_err)) = (absent("calibration.json"), absent("render.json"));
        let checks = setup_file_checks([
            ("calibration", "sensor calibration", c, c_err),
            (
                "registration",
                "headset alignment",
                broken.clone(),
                Err("bad JSON".into()),
            ),
            ("render_offsets", "controller model alignment", r, r_err),
        ]);
        assert_eq!(
            checks,
            [
                (
                    "registration",
                    false,
                    "the headset alignment can't be used (bad JSON): open Set up… (or run cv1touch setup) to make it again".to_string()
                ),
                (
                    "setup",
                    true,
                    "todo: not set up yet (no sensor calibration, no controller model alignment): open Set up… (or run cv1touch setup)".to_string()
                ),
            ]
        );
        assert_eq!(
            doctor_lines(&checks[1..]),
            ["todo setup: not set up yet (no sensor calibration, no controller model alignment): open Set up… (or run cv1touch setup)"]
        );
        // a file whose presence cannot be told is not "never made" (here its folder is a file,
        // which Unix refuses to search; Windows calls that path not found)
        #[cfg(unix)]
        {
            let hidden = broken.join("calibration.json");
            let checks = setup_file_checks([
                (
                    "calibration",
                    "sensor calibration",
                    hidden,
                    Err("cannot read it".into()),
                ),
                ("registration", "b", broken.clone(), Ok(())),
                ("render_offsets", "c", broken.clone(), Ok(())),
            ]);
            assert_eq!(
                checks[0],
                (
                    "calibration",
                    false,
                    "the sensor calibration can't be used (cannot read it): open Set up… (or run cv1touch setup) to make it again".to_string()
                )
            );
            assert!(checks.iter().all(|c| c.0 != "setup"));
        }
        let loaded = setup_file_checks([
            ("calibration", "a", broken.clone(), Ok(())),
            ("registration", "b", broken.clone(), Ok(())),
            ("render_offsets", "c", broken.clone(), Ok(())),
        ]);
        assert!(loaded
            .iter()
            .all(|c| c.1 && c.2 == broken.display().to_string()));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Without SteamVR, its files are not looked for: one line, with what to do.
    #[test]
    fn doctor_reports_missing_steamvr_once() {
        let runtime = Path::new("/fixture/no/SteamVR");
        let checks = steamvr_checks(runtime, false);
        assert_eq!(
            checks,
            [(
                "steamvr_runtime",
                false,
                steamvr::steamvr_not_found(runtime, steamvr::REINSTALL)
            )]
        );
        // with an OpenXR runtime that gives the headset (Monado), SteamVR is not needed
        let checks = steamvr_checks(runtime, true);
        assert_eq!(checks.len(), 1);
        assert_eq!((checks[0].0, checks[0].1), ("steamvr_runtime", true));
        assert!(checks[0].2.starts_with("not installed, and not needed"));
    }

    /// The OpenXR line: said when it gives the headset, and as a fault only without SteamVR.
    #[test]
    fn doctor_reports_the_openxr_runtime_where_it_matters() {
        assert_eq!(openxr_check(None, false), None);
        let usable = Ok(None);
        for steamvr in [true, false] {
            let check = openxr_check(Some(&usable), steamvr).unwrap();
            assert_eq!((check.0, check.1), ("openxr_runtime", true));
        }
        // SteamVR's own OpenXR runtime has no headless sessions: not a fault while SteamVR is there
        let steamvr_runtime = Ok(Some("XR_MND_headless"));
        assert_eq!(openxr_check(Some(&steamvr_runtime), true), None);
        let check = openxr_check(Some(&steamvr_runtime), false).unwrap();
        assert!(
            !check.1 && check.2.contains("lacks XR_MND_headless"),
            "{check:?}"
        );
        let none = Err("the OpenXR loader (libopenxr_loader.so.1) is not installed".to_string());
        assert_eq!(openxr_check(Some(&none), true), None);
        let check = openxr_check(Some(&none), false).unwrap();
        assert!(!check.1 && check.2.contains("install Monado"), "{check:?}");
    }

    /// The footer appears only after a failure; passes, warnings and todos print one line each.
    #[test]
    fn doctor_prints_the_footer_only_after_a_failure() {
        let passing = [
            ("a", true, "fine".to_string()),
            ("b", true, "warning: look".to_string()),
            ("c", true, "todo: later".to_string()),
        ];
        assert_eq!(
            doctor_lines(&passing),
            ["ok a: fine", "warning b: look", "todo c: later"]
        );
        let failing = [("a", false, "broken: fix it".to_string())];
        let lines = doctor_lines(&failing);
        assert_eq!(lines[0], "FAIL a: broken: fix it");
        assert_eq!(lines.len(), 3);
        assert!(lines[2].ends_with("cv1touch report"));
    }

    /// `doctor`'s sensor_poses check reads the daemon's pose watch: moved beats placed, given up
    /// beats moved, and unsure beats all.
    #[test]
    fn doctor_tells_what_the_pose_watch_found() {
        let status = |unsure: bool, states: &[Option<&str>]| {
            serde_json::json!({
                "sensors_unsure": unsure,
                "sensors": states.iter().enumerate().map(|(i, st)| {
                    serde_json::json!({"serial": format!("S{i}"), "pose": st.map(|s| serde_json::json!({"state": s}))})
                }).collect::<Vec<_>>()
            })
        };
        assert_eq!(
            sensor_poses_check(&status(false, &[None, None])),
            (true, "2 sensors stand where calibrated".to_string())
        );
        let (ok, detail) = sensor_poses_check(&status(false, &[None, Some("placed")]));
        assert!(ok && detail.contains("S1 placed again"), "{detail}");
        let (ok, detail) = sensor_poses_check(&status(false, &[Some("placed"), Some("moved")]));
        assert!(!ok && detail.starts_with("S1 moved"), "{detail}");
        let waiting = serde_json::json!({"sensors": [{"serial": "S0", "pose": {"state": "moved", "retry_ns": shm::now_ns() + 90_000_000_000u64}}]});
        let (ok, detail) = sensor_poses_check(&waiting);
        assert!(!ok);
        assert!(
            detail.contains("tries again to place itself in 9"),
            "{detail}"
        );
        let spent = serde_json::json!({"sensors": [{"serial": "S0", "pose": {"state": "moved", "unplaced": true, "retry_ns": shm::now_ns() + 90_000_000_000u64}}]});
        let (ok, detail) = sensor_poses_check(&spent);
        assert!(!ok);
        assert!(detail.contains("it tries again in 9"), "{detail}");
        let unplaced = serde_json::json!({"sensors": [{"serial": "S0", "pose": {"state": "moved", "unplaced": true}}]});
        let (ok, detail) = sensor_poses_check(&unplaced);
        assert!(
            !ok && detail.contains("stays out of tracking")
                && detail.ends_with(track::repose::REDO_SENSORS),
            "{detail}"
        );
        let (ok, detail) = sensor_poses_check(&status(false, &[Some("moved"), Some("given_up")]));
        assert!(
            !ok && detail.starts_with("sensor S1 moved, and no new position"),
            "{detail}"
        );
        let (ok, detail) = sensor_poses_check(&status(true, &[Some("given_up")]));
        assert!(
            !ok && detail.starts_with("cv1touch is still checking whether a sensor moved")
                && detail.ends_with(&format!(
                    "if it stays unsure for several minutes, {}",
                    track::repose::REDO_SENSORS
                )),
            "{detail}"
        );
    }

    /// A sensor let go, or left out, is reported for the cause the daemon gives: a timed-out
    /// placing is not a false alarm, and it and a starved one are warnings that come first and
    /// say when the sensor is checked again.
    #[test]
    fn doctor_tells_why_a_sensor_was_let_go_or_left_out() {
        let status = |pose: serde_json::Value| serde_json::json!({"sensors": [{"serial": "S0", "pose": pose}, {"serial": "S1"}]});
        let in_5_minutes = shm::now_ns() + 300_000_000_000;
        let released = |cause: &str, next: u64| {
            sensor_poses_check(&status(
                serde_json::json!({"state": "released", "cause": cause, "next_check_ns": next}),
            ))
        };
        let (ok, detail) = released("timed_out", in_5_minutes);
        assert!(ok, "{detail}");
        assert!(
            detail.starts_with(
                "warning: sensor S0 looks moved, but no new position for it was found in 3 minutes"
            ),
            "{detail}"
        );
        assert!(
            detail.contains("checks it again in about 5 minutes"),
            "{detail}"
        );
        assert!(
            detail.contains(&format!(
                "If that does not place it, {};",
                track::repose::REDO_SENSORS
            )),
            "{detail}"
        );
        assert!(
            detail.ends_with("; 1 other sensor stands where calibrated"),
            "{detail}"
        );
        let (ok, detail) = released("timed_out", 0);
        assert!(
            ok && detail.contains("checks it again whenever the controllers are in its view"),
            "{detail}"
        );
        let (ok, detail) = released("starved", in_5_minutes);
        assert!(
            ok && detail.starts_with("warning: sensor S0 may have moved")
                && detail.contains("checks it again in about 5 minutes"),
            "{detail}"
        );
        for cause in ["false_alarm", "unseen"] {
            let (ok, detail) = released(cause, in_5_minutes);
            assert!(
                ok && detail.starts_with(
                    "2 sensors stand where calibrated; sensor S0 looked as if it had moved"
                ),
                "{detail}"
            );
            assert!(detail.ends_with("nothing to do"), "{detail}");
        }
        let (ok, detail) = released("unknown", 0);
        assert!(
            ok && detail
                .ends_with("sensor S0 looked as if it had moved and is used as calibrated again"),
            "{detail}"
        );
        let (ok, detail) = sensor_poses_check(&status(
            serde_json::json!({"state": "given_up", "cause": "keeps_moving"}),
        ));
        assert!(
            !ok && detail == format!("sensor S0 moved three times in half an hour, so it is left out of tracking: fix it in place so that it cannot shift, then {}", track::repose::REDO_SENSORS),
            "{detail}"
        );
    }

    /// `stop` waits for the daemon to end: true once it has, false when the time is up while it
    /// still runs. The first look comes before any sleep, so a zero timeout still looks once.
    #[test]
    fn stop_waits_until_the_daemon_has_ended_or_the_time_is_up() {
        let mut looks = 0;
        let gone_at_third = || {
            looks += 1;
            looks < 3
        };
        assert!(ended(
            gone_at_third,
            Duration::from_secs(5),
            Duration::from_millis(1)
        ));
        assert_eq!(looks, 3);
        let mut looks = 0;
        let forever = || {
            looks += 1;
            true
        };
        assert!(!ended(
            forever,
            Duration::from_millis(20),
            Duration::from_millis(5)
        ));
        assert!(looks >= 2, "{looks}");
        assert!(ended(|| false, Duration::ZERO, Duration::from_secs(1)));
    }

    /// A lock file is `locked` while a process holds it, and a missing one is not.
    #[test]
    fn a_configuration_write_waits_for_setup() {
        let tmp = tempfile::tempdir().unwrap();
        let state = tmp.path().join("state");
        let held = config_lock(&state).unwrap();
        let error = config_lock(&state).unwrap_err();
        assert!(error.contains("setup"), "{error}");
        drop(held);
        assert!(config_lock(&state).is_ok());
    }

    #[test]
    fn a_lock_held_by_the_daemon_is_seen() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("daemon.lock");
        assert!(!locked(&path));
        let held = control::lock_single_instance(&path).unwrap();
        assert!(locked(&path));
        drop(held);
        assert!(!locked(&path));
        assert!(!locked(&dir.join("no-such-dir").join("daemon.lock")));
    }

    fn raw_hand(trigger: f32, grip: f32, stick: [f32; 2]) -> RawInput {
        RawInput {
            buttons: Some(0),
            identity: "1".repeat(32),
            connected: true,
            received_host_ns: 1,
            trigger,
            grip,
            stick,
        }
    }

    #[test]
    fn only_enter_starts_a_step_and_quit_works_in_any_case() {
        assert_eq!(start_line("\n"), Some(true));
        assert_eq!(start_line("  "), Some(true));
        for quit in ["q", "Q", "quit", "EXIT\n"] {
            assert_eq!(start_line(quit), Some(false), "{quit}");
        }
        for again in ["n", "no", "yes", "qq", "x"] {
            assert_eq!(start_line(again), None, "{again}");
        }
    }

    #[test]
    fn each_input_step_knows_when_a_hand_is_in_position() {
        let rest = raw_hand(0.02, 0.05, [0.03, -0.04]);
        let triggers = raw_hand(0.93, 0.1, [0.0, 0.0]);
        let grips = raw_hand(0.1, 0.9, [0.0, 0.0]);
        let edge = raw_hand(0.0, 0.0, [0.55, 0.6]);
        assert!(CalStep::Rest.in_position(&rest) && !CalStep::Rest.in_position(&triggers));
        assert!(CalStep::Triggers.in_position(&triggers) && !CalStep::Triggers.in_position(&grips));
        assert!(CalStep::Grips.in_position(&grips) && !CalStep::Grips.in_position(&triggers));
        assert!(CalStep::Sticks.in_position(&edge) && !CalStep::Sticks.in_position(&rest));
        let mut asleep = triggers.clone();
        asleep.connected = false;
        assert!(
            !CalStep::Triggers.in_position(&asleep),
            "a sleeping controller is not in position"
        );
    }

    #[test]
    fn a_step_starts_once_both_hands_hold_position_long_enough() {
        let mut gate = InPosition::default();
        let both = |t, g| RawInputs {
            hands: [raw_hand(t, g, [0.; 2]), raw_hand(t, g, [0.; 2])],
        };
        let one = RawInputs {
            hands: [raw_hand(0.95, 0., [0.; 2]), raw_hand(0.1, 0., [0.; 2])],
        };
        assert!(!gate.update(CalStep::Triggers, &one, 0));
        assert!(!gate.update(CalStep::Triggers, &both(0.95, 0.), 100_000_000));
        assert!(
            !gate.update(CalStep::Triggers, &both(0.95, 0.), 300_000_000),
            "held only 200 ms"
        );
        assert!(
            !gate.update(CalStep::Triggers, &one, 350_000_000),
            "a dropout restarts the hold"
        );
        assert!(!gate.update(CalStep::Triggers, &both(0.9, 0.), 400_000_000));
        assert!(gate.update(CalStep::Triggers, &both(0.9, 0.), 700_000_000));
    }
    use cv1touch::shm::ControllerState;

    #[test]
    fn guided_start_requires_ack_and_reconciles_ambiguous_failures() {
        for response in [
            Err("timeout".to_owned()),
            Ok(String::new()),
            Ok("unexpected".into()),
        ] {
            let stops = std::cell::Cell::new(0);
            assert!(guided_record_start_with(
                || false,
                || response,
                || {
                    stops.set(stops.get() + 1);
                    Ok(())
                }
            )
            .is_err());
            assert_eq!(stops.get(), 1);
        }
        let stops = std::cell::Cell::new(0);
        assert!(guided_record_start_with(
            || false,
            || Ok("err already recording".into()),
            || {
                stops.set(1);
                Ok(())
            }
        )
        .is_err());
        assert_eq!(stops.get(), 0);
        assert!(guided_record_start_with(
            || false,
            || Ok("ok".into()),
            || panic!("acknowledged start needs no reconciliation")
        )
        .is_ok());
        assert!(guided_record_start_with(
            || false,
            || Ok(String::new()),
            || Err("stop failed".into())
        )
        .unwrap_err()
        .contains("stop failed"));
    }
    #[test]
    fn cancelled_guided_dispatch_never_starts_or_stops_recording() {
        let requests = std::cell::Cell::new(0);
        let cleanup = std::cell::Cell::new(0);
        let result = guided_record_start_with(
            || true,
            || {
                requests.set(1);
                Ok("ok".into())
            },
            || {
                cleanup.set(1);
                Ok(())
            },
        );
        assert!(result.is_err());
        assert_eq!(requests.get(), 0);
        assert_eq!(cleanup.get(), 0);
    }
    #[test]
    fn another_clients_early_end_acknowledgement_never_completes_our_capture() {
        use std::io::{BufRead, BufReader};
        for outcome in [
            "err recording failed: test write failed",
            "err recording ended early: disk reserve",
        ] {
            let fixture = socket_dir::SocketDir::new();
            let dir = fixture.path();
            let endpoint = dir.join("control.sock");
            let mut listener = platform::ipc::Listener::bind(&endpoint).unwrap();
            let server = thread::spawn(move || {
                for reply in [outcome, "ok not-matching"] {
                    let mut reader = BufReader::new(listener.accept(true).unwrap());
                    let mut line = String::new();
                    reader.read_line(&mut line).unwrap();
                    writeln!(reader.get_mut(), "{reply}").unwrap();
                }
            });
            // Another connection gets and acknowledges the failure before this capture stops.
            let other = control::request(&endpoint, "record stop", Duration::from_secs(2)).unwrap();
            let mut guard = ScopedRecordingGuard {
                command: control::record_stop_if_line(&dir.join("capture.rec")).unwrap(),
                armed: true,
            };
            let result = guard.finish_with(|line, within| {
                control::request(&endpoint, line, within).map_err(|e| e.to_string())
            });
            let still_armed = guard.armed;
            // Tests never let a cleanup guard contact the installed daemon.
            guard.armed = false;
            server.join().unwrap();
            assert!(other.starts_with("err "));
            assert!(result
                .unwrap_err()
                .contains("another client already stopped"));
            assert!(still_armed);
        }
    }

    #[test]
    fn recording_start_keeps_the_status_request_error() {
        for reason in [
            "control socket path is too long",
            "control request timed out",
        ] {
            let mut commands = Vec::new();
            let result = start_recording_with(Path::new("capture.rec"), false, |line, _| {
                commands.push(line.to_string());
                Err(reason.to_string())
            });
            let error = match result {
                Err(error) => error,
                Ok(mut guard) => {
                    guard.armed = false;
                    panic!("a failed status request started a recording");
                }
            };
            assert_eq!(error, reason);
            assert_eq!(commands, ["status"]);
        }
    }

    #[test]
    fn older_daemon_is_refused_before_record_start_with_platform_restart_steps() {
        let old = serde_json::json!({"recording_scoped_stop": true, "recording": false});
        for (windows, remedy) in [
            (false, "systemctl --user restart cv1touchd"),
            (
                true,
                "open cv1touch from the Start menu and choose Restart daemon",
            ),
        ] {
            let error = recording_daemon_status(Some(old.clone()), windows).unwrap_err();
            assert!(error.contains("older than this cv1touch"));
            assert!(error.contains(remedy), "{error}");
        }
        let mut requests = Vec::new();
        let result = start_recording_with(
            &std::env::temp_dir().join("capture.rec"),
            false,
            |line, _| {
                requests.push(line.to_string());
                Ok(format!("ok {old}"))
            },
        );
        assert!(result
            .err()
            .unwrap()
            .contains("can't confirm tracking logs"));
        assert_eq!(requests, ["status"]);
        let new = serde_json::json!({"recording_scoped_stop":true,"recording_durable_stop":true,"recording":false});
        assert!(recording_daemon_status(Some(new), false).is_ok());
    }

    #[test]
    fn scoped_cleanup_accepts_stopped_or_absent_but_not_empty_or_rejection() {
        assert!(scoped_cleanup_reply(
            "ok stopped records=1 dropped=0 write_errors=0 bytes=48"
        ));
        assert!(scoped_cleanup_reply("ok not-matching"));
        for reply in ["", "ok", "err failed", "ok stopping", "unexpected"] {
            assert!(!scoped_cleanup_reply(reply));
        }
    }
    /// Review fix 1: samples from before Enter (reading the briefing, picking things up) or after the
    /// final beep do not enter the solve.
    #[test]
    fn wizard_recording_path_is_a_single_control_argument() {
        let root = if cfg!(windows) { "C:/tmp" } else { "/tmp" };
        let state = PathBuf::from(format!(
            "{root}/custom state directory/quoted \"name\"\nstate"
        ));
        let recording = state.join("cv1touch/calib-123.rec");
        let line = control::record_start_line(&recording, false).unwrap();
        assert!(!line.contains('\n'));
        assert_eq!(
            control::parse(&line).unwrap(),
            control::Command::RecordStart(recording, false)
        );
        let calibration = state.join("cv1touch/calibration.json");
        let line = control::calibration_load_line(&calibration).unwrap();
        assert_eq!(
            control::parse(&line).unwrap(),
            control::Command::CalibrationLoad(calibration)
        );
    }

    #[test]
    fn gravity_files_are_unchanged_when_second_file_cannot_stage() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let cal = dir.join("calibration.json");
        let blocker = dir.join("not-a-directory");
        std::fs::write(&cal, b"old calibration").unwrap();
        std::fs::write(&blocker, b"block").unwrap();
        assert!(save_gravity_files(
            &cal,
            b"new calibration",
            Some((&blocker.join("registration.json"), b"new registration"))
        )
        .is_err());
        assert_eq!(std::fs::read(&cal).unwrap(), b"old calibration");
        assert_eq!(std::fs::read_dir(dir).unwrap().count(), 2);
    }

    #[test]
    fn gravity_files_save_both_and_keep_previous_versions() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let cal = dir.join("calibration.json");
        let reg = dir.join("registration.json");
        std::fs::write(&cal, b"old calibration").unwrap();
        std::fs::write(&reg, b"old registration").unwrap();
        save_gravity_files(&cal, b"new calibration", Some((&reg, b"new registration"))).unwrap();
        assert_eq!(std::fs::read(&cal).unwrap(), b"new calibration");
        assert_eq!(std::fs::read(&reg).unwrap(), b"new registration");
        let backups: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().contains(".bak-"))
            .map(|e| std::fs::read(e.path()).unwrap())
            .collect();
        assert!(
            backups.contains(&b"old calibration".to_vec())
                && backups.contains(&b"old registration".to_vec())
        );
    }

    #[test]
    fn gravity_rollback_keeps_the_backup_until_the_restore_is_durable() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let cal = dir.join("calibration.json");
        let reg = dir.join("registration.json");
        std::fs::write(&cal, b"old calibration").unwrap();
        std::fs::write(&reg, b"old registration").unwrap();
        let mut commits = 0;
        let err = save_gravity_files_with(
            &cal,
            b"new calibration",
            Some((&reg, b"new registration")),
            |a, b| {
                commits += 1;
                if commits == 2 {
                    return Err(io::Error::other("registration cannot be replaced"));
                }
                std::fs::rename(a, b).map(|()| true)
            },
            // the file is back in place, but its directory could not be flushed
            |path, bytes| {
                std::fs::write(path, bytes).unwrap();
                Err("not yet durable".into())
            },
        )
        .unwrap_err();
        assert_eq!(std::fs::read(&cal).unwrap(), b"old calibration");
        assert_eq!(std::fs::read(&reg).unwrap(), b"old registration");
        assert!(err.contains("previous versions kept in"), "{err}");
        let backups: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().contains(".bak-"))
            .map(|e| std::fs::read(e.path()).unwrap())
            .collect();
        assert!(backups.contains(&b"old calibration".to_vec()), "{err}");
        // a durable restore leaves no backups behind
        let mut commits = 0;
        assert!(save_gravity_files_with(
            &cal,
            b"new calibration",
            Some((&reg, b"new registration")),
            |a, b| {
                commits += 1;
                if commits == 2 {
                    return Err(io::Error::other("registration cannot be replaced"));
                }
                std::fs::rename(a, b).map(|()| true)
            },
            cv1touch::config_file::write,
        )
        .unwrap_err()
        .contains("rollback completed"));
        assert_eq!(std::fs::read(&cal).unwrap(), b"old calibration");
        assert_eq!(std::fs::read_dir(dir).unwrap().count(), 2 + backups.len());
    }

    #[test]
    fn human_color_policy_respects_no_color_dumb_and_pipes() {
        assert!(human_color_enabled(false, false, true, false));
        assert!(human_color_enabled(false, false, false, true));
        assert!(!human_color_enabled(false, false, false, false));
        assert!(!human_color_enabled(true, false, true, true));
        assert!(!human_color_enabled(false, true, true, true));
    }
    fn raw_input_snapshot(timestamp: u64) -> RawInputs {
        RawInputs {
            hands: std::array::from_fn(|hand| RawInput {
                buttons: None,
                identity: format!("{:032x}", hand + 1),
                connected: true,
                received_host_ns: timestamp,
                trigger: 0.0,
                grip: 0.0,
                stick: [0.0; 2],
            }),
        }
    }

    #[test]
    fn paired_input_capture_tracks_each_hand_and_phase_independently() {
        let mut readings = raw_input_snapshot(1_000_000_000);
        let identities = std::array::from_fn(|hand| readings.hands[hand].identity.clone());
        let mut phase = PairedInputPhase::new([0; 2]);
        phase
            .observe(&readings, &identities, 1_000_000_010)
            .unwrap();
        readings.hands[0].received_host_ns += 1;
        phase
            .observe(&readings, &identities, 1_000_000_010)
            .unwrap();
        readings.hands[1].received_host_ns += 2;
        phase
            .observe(&readings, &identities, 1_000_000_010)
            .unwrap();
        // A duplicate response contributes neither hand; independent advances contribute one.
        phase
            .observe(&readings, &identities, 1_000_000_010)
            .unwrap();
        let last = phase.last_ns();
        let samples = phase.finish(2).unwrap();
        assert_eq!(
            samples[0]
                .iter()
                .map(|s| s.received_host_ns)
                .collect::<Vec<_>>(),
            [1_000_000_000, 1_000_000_001]
        );
        assert_eq!(
            samples[1]
                .iter()
                .map(|s| s.received_host_ns)
                .collect::<Vec<_>>(),
            [1_000_000_000, 1_000_000_002]
        );
        let mut next = PairedInputPhase::new(last);
        next.observe(&readings, &identities, 1_000_000_010).unwrap();
        assert!(
            next.finish(1).is_err(),
            "prior phase timestamps must not count again"
        );
    }

    #[test]
    fn paired_input_capture_rejects_invalid_peer_despite_fresh_other_hand() {
        for bad_hand in 0..2 {
            for fault in 0..6 {
                let mut readings = raw_input_snapshot(1_000_000_000);
                let identities = std::array::from_fn(|hand| readings.hands[hand].identity.clone());
                let mut phase = PairedInputPhase::new([0; 2]);
                phase
                    .observe(&readings, &identities, 1_000_000_001)
                    .unwrap();
                readings.hands[1 - bad_hand].received_host_ns += 100;
                match fault {
                    0 => readings.hands[bad_hand].connected = false,
                    1 => readings.hands[bad_hand].received_host_ns = 400_000_000,
                    2 => readings.hands[bad_hand].identity = "f".repeat(32),
                    3 => readings.hands[bad_hand].received_host_ns -= 1,
                    4 => readings.hands[bad_hand].received_host_ns = 1_000_000_200,
                    _ => {
                        readings.hands[bad_hand].received_host_ns += 1;
                        readings.hands[bad_hand].trigger = f32::NAN;
                    }
                }
                assert!(
                    phase
                        .observe(&readings, &identities, 1_000_000_100)
                        .is_err(),
                    "hand {bad_hand}, fault {fault}"
                );
            }
        }
    }

    #[test]
    fn paired_input_capture_requires_minimum_samples_from_both_hands() {
        for slower in 0..2 {
            let mut readings = raw_input_snapshot(1_000_000_000);
            let identities = std::array::from_fn(|hand| readings.hands[hand].identity.clone());
            let mut phase = PairedInputPhase::new([0; 2]);
            phase
                .observe(&readings, &identities, 1_000_000_001)
                .unwrap();
            readings.hands[1 - slower].received_host_ns += 1;
            phase
                .observe(&readings, &identities, 1_000_000_002)
                .unwrap();
            assert!(phase.finish(2).is_err());
        }
    }

    #[test]
    fn input_wizard_rejects_stale_duplicate_and_swapped_controller_samples() {
        let mut readings = raw_input_snapshot(1_000_000_000);
        let identities = std::array::from_fn(|hand| readings.hands[hand].identity.clone());
        let mut phase = InputPhase::default();
        assert!(phase
            .observe(&readings, &identities, 0, 1_000_000_001)
            .unwrap());
        assert!(!phase
            .observe(&readings, &identities, 0, 1_000_000_002)
            .unwrap());
        assert_eq!(phase.samples.len(), 1);
        assert!(phase
            .observe(&readings, &identities, 0, 1_600_000_000)
            .is_err());
        readings.hands[1].identity = "f".repeat(32);
        assert!(phase
            .observe(&readings, &identities, 0, 1_000_000_003)
            .is_err());
        readings.hands[1].identity = identities[1].clone();
        readings.hands[0].received_host_ns -= 1;
        assert!(phase
            .observe(&readings, &identities, 0, 1_000_000_003)
            .is_err());
        readings.hands[0].connected = false;
        assert!(phase
            .observe(&readings, &identities, 0, 1_000_000_003)
            .is_err());
        assert!(phase.finish(30).is_err());
    }

    #[test]
    fn input_wizard_rejects_null_axes_and_future_or_empty_identity() {
        let readings = raw_input_snapshot(100);
        let identities = std::array::from_fn(|hand| readings.hands[hand].identity.clone());
        let mut json = serde_json::json!({"hands": readings.hands});
        json["hands"][0]["grip"] = serde_json::Value::Null;
        assert!(parse_raw_inputs(&format!("ok {json}")).is_err());
        assert!(InputPhase::default()
            .observe(&readings, &identities, 0, 99)
            .is_err());
        let mut bad = readings;
        bad.hands[0].identity.clear();
        assert!(InputPhase::default()
            .observe(&bad, &identities, 0, 101)
            .is_err());
    }

    #[test]
    fn single_hand_input_phase_ignores_unselected_hand_identity() {
        let mut readings = raw_input_snapshot(1_000_000_000);
        let left_id = readings.hands[0].identity.clone();
        // Unselected right hand asleep/uncalibrated with empty identity must not block left.
        readings.hands[1].connected = false;
        readings.hands[1].identity.clear();
        let mut phase = InputPhase::default();
        assert!(phase
            .observe_single(&readings, 0, &left_id, 1_000_000_001)
            .unwrap());
        // Unselected hand swapping mid-calibration must not fail single-hand mode either.
        readings.hands[0].received_host_ns += 10_000_000;
        readings.hands[1].identity = "f".repeat(32);
        assert!(phase
            .observe_single(&readings, 0, &left_id, 1_010_000_001)
            .unwrap());
        // Selected hand swapping or losing identity still fails.
        readings.hands[0].received_host_ns += 10_000_000;
        readings.hands[0].identity = "e".repeat(32);
        assert!(phase
            .observe_single(&readings, 0, &left_id, 1_020_000_001)
            .is_err());
        readings.hands[0].identity.clear();
        assert!(phase
            .observe_single(&readings, 0, &left_id, 1_020_000_001)
            .is_err());
    }

    fn input_wizard_phases(hand: usize) -> [Vec<RawInput>; 4] {
        std::array::from_fn(|phase| {
            (0..if phase == 3 { 200 } else { 40 })
                .map(|i| {
                    let mut sample = raw_input_snapshot(100 + i as u64).hands[hand].clone();
                    match phase {
                        1 => sample.trigger = 1.0,
                        2 => sample.grip = 1.0,
                        3 => {
                            let angle = i as f32 * std::f32::consts::TAU / 200.0;
                            sample.stick = [angle.cos(), angle.sin()];
                        }
                        _ => {}
                    }
                    sample
                })
                .collect()
        })
    }

    fn input_wizard_candidate() -> cv1touch::input_calibration::CalibrationFile {
        cv1touch::input_calibration::CalibrationFile::new(std::array::from_fn(|hand| {
            measured_inputs(&format!("{:032x}", hand + 1), &input_wizard_phases(hand)).unwrap()
        }))
        .unwrap()
    }

    #[test]
    fn paired_input_capture_preserves_both_measurements_through_four_phases() {
        let fixtures = [input_wizard_phases(0), input_wizard_phases(1)];
        let identities = [format!("{:032x}", 1), format!("{:032x}", 2)];
        let mut last = [0; 2];
        let mut captured: [[Vec<RawInput>; 4]; 2] =
            std::array::from_fn(|_| std::array::from_fn(|_| Vec::new()));
        let mut timestamp = 1_000_000_000;
        for phase_index in 0..4 {
            let mut phase = PairedInputPhase::new(last);
            for (left, right) in fixtures[0][phase_index]
                .iter()
                .zip(&fixtures[1][phase_index])
            {
                timestamp += 10;
                let mut readings = RawInputs {
                    hands: [left.clone(), right.clone()],
                };
                for (hand, sample) in readings.hands.iter_mut().enumerate() {
                    sample.received_host_ns = timestamp + hand as u64;
                }
                // Distinct right-hand endpoints must not be replaced with left-hand data.
                readings.hands[1].trigger *= 0.8;
                readings.hands[1].grip *= 0.9;
                phase
                    .observe(&readings, &identities, timestamp + 2)
                    .unwrap();
            }
            last = phase.last_ns();
            for (hand, samples) in phase
                .finish(if phase_index == 3 { 150 } else { 30 })
                .unwrap()
                .into_iter()
                .enumerate()
            {
                captured[hand][phase_index] = samples;
            }
        }
        let candidate =
            cv1touch::input_calibration::CalibrationFile::new(std::array::from_fn(|hand| {
                measured_inputs(&identities[hand], &captured[hand]).unwrap()
            }))
            .unwrap();
        assert_eq!(candidate.hands[0].trigger.pressed, 1.0);
        assert_eq!(candidate.hands[1].trigger.pressed, 0.8);
        assert_eq!(candidate.hands[0].grip.pressed, 1.0);
        assert_eq!(candidate.hands[1].grip.pressed, 0.9);
        for bad_hand in 0..2 {
            for bad_phase in 1..4 {
                let mut incomplete = captured.clone();
                for sample in &mut incomplete[bad_hand][bad_phase] {
                    sample.trigger = 0.0;
                    sample.grip = 0.0;
                    sample.stick = [0.0; 2];
                }
                assert!(
                    cv1touch::input_calibration::CalibrationFile::new(std::array::from_fn(
                        |hand| measured_inputs(&identities[hand], &incomplete[hand]).unwrap()
                    ))
                    .is_err(),
                    "hand {bad_hand}, phase {bad_phase} lacks required travel"
                );
            }
        }
    }

    #[test]
    fn input_wizard_uses_hold_medians_and_circle_quantiles_not_single_spikes() {
        let mut phases = input_wizard_phases(0);
        phases[1][0].trigger = -4.0;
        phases[2][0].grip = 4.0;
        phases[3][0].stick = [-4.0, -4.0];
        phases[3][1].stick = [4.0, 4.0];
        let hand = measured_inputs(&"1".repeat(32), &phases).unwrap();
        assert_eq!(hand.trigger.pressed, 1.0);
        assert_eq!(hand.grip.pressed, 1.0);
        for axis in hand.stick {
            assert!(axis.min >= -1.0 && axis.min < -0.9);
            assert!(axis.max <= 1.0 && axis.max > 0.9);
            assert_eq!(axis.center, 0.0);
        }
        let mut incomplete = phases;
        for sample in &mut incomplete[3] {
            sample.stick = [0.3, 0.3];
        }
        let hand = measured_inputs(&"1".repeat(32), &incomplete).unwrap();
        assert!(cv1touch::input_calibration::CalibrationFile::new([
            hand,
            input_wizard_candidate().hands[1].clone()
        ])
        .is_err());
    }

    #[test]
    fn input_wizard_save_and_reset_restore_only_input_file_on_reload_failure() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("input-calibration.json");
        let unrelated = dir.join("calibration.json");
        std::fs::write(&unrelated, b"camera configuration").unwrap();
        let original = b"original input bytes";
        std::fs::write(&path, original).unwrap();
        let candidate = input_wizard_candidate();
        let mut reject_reload = || Err("mock reload rejected".into());
        assert!(
            write_input_calibration(&path, Some(&candidate), Some(&mut reject_reload)).is_err()
        );
        assert_eq!(std::fs::read(&path).unwrap(), original);
        assert_eq!(std::fs::read(&unrelated).unwrap(), b"camera configuration");
        assert!(write_input_calibration(&path, None, Some(&mut reject_reload)).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), original);
        // the restored file is its own record: failed attempts leave no backups to displace older ones
        assert!(!std::fs::read_dir(dir)
            .unwrap()
            .filter_map(Result::ok)
            .any(|entry| entry.file_name().to_string_lossy().contains(".bak-")));
        write_input_calibration(&path, Some(&candidate), None).unwrap();
        assert!(std::fs::read_dir(dir)
            .unwrap()
            .filter_map(Result::ok)
            .any(|entry| {
                entry.file_name().to_string_lossy().contains(".bak-")
                    && std::fs::read(entry.path()).unwrap() == original
            }));
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
                0o600
            );
        }
        assert_eq!(
            cv1touch::input_calibration::load(&path).unwrap(),
            Some(candidate)
        );
        write_input_calibration(&path, None, None).unwrap();
        assert!(!path.exists());
        assert_eq!(std::fs::read(&unrelated).unwrap(), b"camera configuration");
        assert!(write_input_calibration(
            &path,
            Some(&input_wizard_candidate()),
            Some(&mut reject_reload)
        )
        .is_err());
        assert!(!path.exists());
    }

    #[test]
    fn input_wizard_restores_malformed_previous_bytes_after_post_write_save_error() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("input-calibration.json");
        let old = b"{ malformed old configuration";
        std::fs::write(&path, old).unwrap();
        let error = write_input_calibration_with(
            &path,
            Some(&input_wizard_candidate()),
            None,
            |path, _| {
                std::fs::write(path, b"new bytes after rename").unwrap();
                Err("injected directory fsync failure after rename".into())
            },
        )
        .unwrap_err();
        assert!(error.contains("directory fsync failure"), "{error}");
        assert_eq!(std::fs::read(&path).unwrap(), old);
        std::fs::remove_file(&path).unwrap();
        assert!(write_input_calibration_with(
            &path,
            Some(&input_wizard_candidate()),
            None,
            |path, _| {
                std::fs::write(path, b"new file after rename").unwrap();
                Err("injected post-write failure".into())
            }
        )
        .is_err());
        assert!(!path.exists());
    }

    /// Unix only: a symlink takes privileges to make on Windows.
    #[cfg(unix)]
    #[test]
    fn input_wizard_never_follows_a_config_symlink_for_backup_or_reset() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let path = dir.join("input-calibration.json");
        let target = dir.join("unrelated.json");
        std::fs::write(&target, b"unrelated configuration").unwrap();
        std::os::unix::fs::symlink(&target, &path).unwrap();
        assert!(write_input_calibration(&path, None, None).is_err());
        assert!(write_input_calibration(&path, Some(&input_wizard_candidate()), None).is_err());
        assert_eq!(std::fs::read(&target).unwrap(), b"unrelated configuration");
        assert!(std::fs::symlink_metadata(&path)
            .unwrap()
            .file_type()
            .is_symlink());
        assert_eq!(std::fs::read_dir(dir).unwrap().count(), 2);
    }

    fn steam_input(axis: usize, x: f32, y: f32) -> vr::ControllerState {
        let mut state = (0, 0, [(0.0, 0.0); 5]);
        state.2[axis] = (x, y);
        state
    }

    #[test]
    fn input_delivery_rejects_unrelated_axis_and_wrong_direction() {
        let steps = input_steps(HAND_LEFT);
        let trigger = ControllerState {
            trigger: 1.0,
            ..Default::default()
        };
        assert!(!InputProgress::default().observe(
            &steps[0],
            Some(&trigger),
            Some(&steam_input(2, 1.0, 0.0))
        ));
        assert!(InputProgress::default().observe(
            &steps[0],
            Some(&trigger),
            Some(&steam_input(1, 1.0, 0.0))
        ));
        let grip = ControllerState {
            grip: 1.0,
            ..Default::default()
        };
        assert!(!InputProgress::default().observe(
            &steps[1],
            Some(&grip),
            Some(&steam_input(1, 1.0, 0.0))
        ));
        let forward = ControllerState {
            stick: [0.0, 1.0],
            ..Default::default()
        };
        assert!(!InputProgress::default().observe(
            &steps[2],
            Some(&forward),
            Some(&steam_input(0, 0.0, -1.0))
        ));
        assert!(!InputProgress::default().observe(
            &steps[2],
            Some(&forward),
            Some(&steam_input(0, 1.0, 0.0))
        ));
        assert!(InputProgress::default().observe(
            &steps[2],
            Some(&forward),
            Some(&steam_input(0, 0.0, 1.0))
        ));
    }

    #[test]
    fn input_delivery_accepts_held_full_grip_and_retries_driver_lag() {
        let steps = input_steps(HAND_LEFT);
        let grip = ControllerState {
            grip: 1.0,
            ..Default::default()
        };
        let mut progress = InputProgress::default();
        assert!(!progress.observe(&steps[1], Some(&grip), None));
        assert!(!progress.observe(&steps[1], Some(&grip), Some(&steam_input(2, 0.2, 0.0))));
        assert!(!progress.observe(&steps[1], Some(&grip), Some(&steam_input(2, 0.8, 0.0))));
        assert!(progress.observe(&steps[1], Some(&grip), Some(&steam_input(2, 1.0, 0.0))));
        assert!(InputProgress::default().observe(
            &steps[1],
            Some(&grip),
            Some(&steam_input(2, 1.0, 0.0))
        ));
        assert!(!InputProgress::default().observe(
            &steps[1],
            None,
            Some(&steam_input(2, 1.0, 0.0))
        ));
    }

    #[test]
    fn input_delivery_reports_partial_grip_without_relaxing_full_squeeze() {
        let steps = input_steps(HAND_LEFT);
        let mut progress = InputProgress::default();
        for value in [0.0, 0.25, 0.5, 0.9] {
            let grip = ControllerState {
                grip: value,
                ..Default::default()
            };
            assert!(!progress.observe(&steps[1], Some(&grip), Some(&steam_input(2, value, 0.0))));
        }
        let diagnostic = progress.analog_report(2);
        assert!(diagnostic.contains("daemon 0.000..0.900"), "{diagnostic}");
        assert!(diagnostic.contains("SteamVR 0.000..0.900"), "{diagnostic}");
        assert!(diagnostic.contains("> 0.9"), "{diagnostic}");
        assert!(!progress.daemon_seen);
    }

    #[test]
    fn input_delivery_reports_trigger_delivery_failure_separately_from_grip() {
        let steps = input_steps(HAND_LEFT);
        let mut progress = InputProgress::default();
        for value in [0.0, 0.5, 1.0] {
            let state = ControllerState {
                trigger: value,
                grip: 0.25,
                ..Default::default()
            };
            let mut steam = steam_input(1, 0.0, 0.0);
            steam.2[2].0 = 0.75;
            assert!(!progress.observe(&steps[0], Some(&state), Some(&steam)));
        }
        let diagnostic = progress.analog_report(1);
        assert!(
            diagnostic.contains("trigger range: daemon 0.000..1.000"),
            "{diagnostic}"
        );
        assert!(diagnostic.contains("SteamVR 0.000..0.000"), "{diagnostic}");
        assert!(progress.daemon_seen);
        assert!(!progress.steam_seen);
    }

    #[test]
    fn each_hand_ends_with_its_system_button_checked_by_hand() {
        for (hand, prompt) in [(HAND_LEFT, "menu button"), (HAND_RIGHT, "Oculus button")] {
            let steps = input_steps(hand);
            let last = steps.last().unwrap();
            assert!(last.prompt.contains(prompt), "{}", last.prompt);
            assert!(last.steam.is_none());
            let note = manual_steamvr_note(&last.prompt);
            if hand == HAND_RIGHT {
                assert!(
                    note.contains("bind it first in SteamVR with the game running (Settings, Controllers, Manage Controller Bindings, the game, right hand, the button named Oculus Button), then check it in that game")
                        && !note.contains("docs/"),
                    "{note}"
                );
            } else {
                assert!(
                    note.contains("check manually in SteamVR") && !note.contains("bind it first"),
                    "{note}"
                );
            }
            let pressed = ControllerState {
                buttons: cv1touch::hand::BTN_SYSTEM,
                ..Default::default()
            };
            assert!((last.done)(&pressed) && !(last.done)(&ControllerState::default()));
        }
    }

    #[test]
    fn input_delivery_requires_exact_button_and_unpressed_touch() {
        let steps = input_steps(HAND_RIGHT);
        let a = ControllerState {
            buttons: cv1touch::hand::BTN_A,
            ..Default::default()
        };
        assert!(!InputProgress::default().observe(
            &steps[7],
            Some(&a),
            Some(&(1 << 1, 0, [(0.0, 0.0); 5]))
        ));
        assert!(InputProgress::default().observe(
            &steps[7],
            Some(&a),
            Some(&(1 << 7, 0, [(0.0, 0.0); 5]))
        ));
        let touch = ControllerState {
            touches: cv1touch::hand::TOUCH_A,
            ..Default::default()
        };
        assert!(!InputProgress::default().observe(
            &steps[9],
            Some(&touch),
            Some(&(1 << 7, 1 << 7, [(0.0, 0.0); 5]))
        ));
        assert!(InputProgress::default().observe(
            &steps[9],
            Some(&touch),
            Some(&(0, 1 << 7, [(0.0, 0.0); 5]))
        ));
    }

    #[test]
    fn input_delivery_marks_legacy_unavailable_steps_as_manual() {
        let steps = input_steps(HAND_LEFT);
        let thumb = ControllerState {
            touches: cv1touch::hand::TOUCH_THUMBREST,
            ..Default::default()
        };
        assert!(steps[13].steam.is_none());
        assert!(InputProgress::default().observe(&steps[13], Some(&thumb), None));
        assert!(!InputProgress::default().observe(&steps[13], None, None));
        assert!(steps[14].steam.is_none());
    }

    #[test]
    fn input_delivery_requires_both_layers() {
        assert!(!input_delivery_ok(true, false));
        assert!(!input_delivery_ok(false, true));
        assert!(input_delivery_ok(true, true));
    }

    #[test]
    fn published_poses_count_unless_the_calibration_is_newer() {
        use std::time::{Duration, SystemTime};
        let captured = SystemTime::UNIX_EPOCH + Duration::from_secs(1_000);
        assert!(published_in_current_frame(
            captured,
            captured - Duration::from_secs(1)
        ));
        assert!(published_in_current_frame(captured, captured));
        assert!(!published_in_current_frame(
            captured,
            captured + Duration::from_secs(1)
        ));
    }

    #[test]
    fn fresh_registration_records_capture_universe() {
        let r = initial_registration(42);
        assert_eq!(r.universe_id, 42);
        assert_eq!(r.format, align::REGISTRATION_FORMAT);
        assert!(r.stations.is_empty());
    }

    /// A headset capture tracked from LHB-TEST-A, which SteamVR moves 3 mm halfway through when
    /// `moved`.
    fn tracked_capture(moved: bool) -> eval::TruthFile {
        let base: Vec<_> = (0..10)
            .map(|i| {
                let x = if moved && i >= 5 { 2.003 } else { 2.0 };
                serde_json::json!([i * 10_000_000, 0, 0, 0, 1, x, 2.2, -1.0])
            })
            .collect();
        serde_json::from_value(serde_json::json!({
            "format": eval::TRUTH_FORMAT, "version": 1, "reference": "LHR-TEST", "universe_id": 1,
            "windows": [], "samples": [[0,0,0,0,1,0,1.6,0]],
            "others": [
                {"serial": "LHB-TEST-A", "kind": "base", "samples": base},
                {"serial": "LHB-TEST-B", "kind": "base", "samples": [[0,0,0,0,1,-2,2.2,-1]]}
            ],
            "tracking_bases": {"LHR-TEST": "LHB-TEST-A"}
        }))
        .unwrap()
    }

    #[test]
    fn a_capture_that_measures_no_station_keeps_the_stations_measured_before() {
        let x = nalgebra::Isometry3::identity();
        let earlier = [align::MeasuredStation::from_fit(
            "LHB-TEST-B",
            &x,
            &x,
            5,
            100,
        )];
        let tf = tracked_capture(true);
        let base = Some("LHB-TEST-A");
        let refused = capture_measurements(&tf, base, "LHR-TEST", &x, &earlier, 100).unwrap_err();
        assert_eq!(
            refused,
            "SteamVR moved base station LHB-TEST-A, which it tracked LHR-TEST from, by up to 3.0 mm, 0.00 deg during the capture: no station measured, so the registration is unchanged and keeps the stations measured before; log again"
        );
        // nothing to keep: written as before, measuring none
        for previous in [
            vec![],
            vec![align::MeasuredStation::from_fit(
                "LHB-TEST-B",
                &x,
                &x,
                5,
                99,
            )],
        ] {
            assert_eq!(
                capture_measurements(&tf, base, "LHR-TEST", &x, &previous, 100),
                Ok((None, vec![]))
            );
        }
        // a base this capture did not record, or none named: the same
        for base in [Some("LHB-TEST-C"), None] {
            assert!(capture_measurements(&tf, base, "LHR-TEST", &x, &earlier, 100)
                .unwrap_err()
                .ends_with("no station measured, so the registration is unchanged and keeps the stations measured before; log again"));
        }
        // the base left still: measured, beside the earlier one
        let (now, kept) =
            capture_measurements(&tracked_capture(false), base, "LHR-TEST", &x, &earlier, 100)
                .unwrap();
        assert_eq!(now.as_ref().map(|m| m.serial.as_str()), Some("LHB-TEST-A"));
        assert_eq!(kept.len(), 2);
        assert!(kept.contains(&earlier[0]));
    }

    #[test]
    fn a_headset_base_stations_do_not_track_measures_no_station_and_is_not_refused() {
        let x = nalgebra::Isometry3::identity();
        let earlier = [align::MeasuredStation::from_fit(
            "LHB-TEST-B",
            &x,
            &x,
            5,
            100,
        )];
        // the stations in the room tracked other devices, not this headset
        let mut tf = tracked_capture(false);
        tf.reference = "HMD-TEST".into();
        tf.tracking_systems
            .insert("HMD-TEST".into(), "oculus".into());
        for base in [None, Some("LHB-TEST-A")] {
            assert_eq!(
                capture_measurements(&tf, base, "HMD-TEST", &x, &earlier, 100),
                Ok((None, vec![]))
            );
        }
        assert!(capture_stations(&tf, "HMD-TEST").is_empty());
        // a capture from before the system was recorded: by the serial
        tf.tracking_systems.clear();
        assert_eq!(
            capture_measurements(&tf, None, "HMD-TEST", &x, &earlier, 100),
            Ok((None, vec![]))
        );
        assert!(capture_measurements(&tf, None, "LHR-TEST", &x, &earlier, 100).is_err());
        // a Lighthouse headset: refused as before
        tf.tracking_systems
            .insert("LHR-TEST".into(), "lighthouse".into());
        assert!(capture_measurements(&tf, None, "LHR-TEST", &x, &earlier, 100).is_err());
        assert_eq!(capture_stations(&tf, "LHR-TEST").len(), 2);
    }

    #[test]
    fn cancelled_fits_never_call_the_writer_or_replace_previous_files() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("calibration.json");
        std::fs::write(&path, b"previous configuration").unwrap();
        let result = commit_fit(true, || {
            std::fs::write(&path, b"new fit").map_err(|e| e.to_string())
        });
        assert!(result.unwrap_err().contains("not installed"));
        assert_eq!(std::fs::read(&path).unwrap(), b"previous configuration");
        commit_fit(false, || {
            std::fs::write(&path, b"accepted fit").map_err(|e| e.to_string())
        })
        .unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"accepted fit");
    }

    #[test]
    fn stale_registration_does_not_seed_a_new_world_and_is_retained_until_fit() {
        use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("registration.json");
        std::fs::write(&path, b"malformed previous registration").unwrap();
        let (reuse, fresh) = registration_seed(&path, 42, false).unwrap();
        assert!(!reuse);
        assert_eq!(fresh.universe_id, 42);
        assert!(registration_seed(&path, 42, true).is_err());
        let world = Isometry3::from_parts(
            Translation3::new(2.0, -1.0, 3.0),
            UnitQuaternion::from_euler_angles(0.4, -0.7, 0.2),
        );
        let offset = Isometry3::translation(0.1, 0.05, 0.0);
        let timed: Vec<_> = (0..1000)
            .map(|i| {
                let t = i as f64 * 0.02;
                let reference = Isometry3::from_parts(
                    Translation3::new(0.1 * t.sin(), 1.6, 0.1 * t.cos()),
                    UnitQuaternion::from_scaled_axis(Vector3::new(
                        0.6 * t.sin(),
                        0.7 * (0.8 * t).cos(),
                        0.5 * (1.3 * t).sin(),
                    )),
                );
                (
                    i * 20_000_000,
                    reference,
                    world.inverse() * reference * offset,
                )
            })
            .collect();
        let range = register::bootstrap_span(&timed).unwrap();
        let pairs: Vec<_> = timed[range].iter().map(|p| (p.1, p.2)).collect();
        let fit = register::solve(&pairs, &register::Options::headset()).unwrap();
        let error = fit.lighthouse_from_world.inverse() * world;
        assert!(error.translation.vector.norm() < 0.001);
        assert!(error.rotation.angle() < 0.001);
        assert_eq!(
            std::fs::read(&path).unwrap(),
            b"malformed previous registration"
        );
    }

    #[test]
    fn only_samples_inside_the_paced_phase_count() {
        let mk = |t| register::Sample {
            t_ns: t,
            reference: nalgebra::Isometry3::identity(),
            touch: [None, None],
        };
        let kept = phase_samples(vec![mk(5), mk(10), mk(15), mk(20), mk(25)], 10, 20);
        assert_eq!(
            kept.iter().map(|s| s.t_ns).collect::<Vec<_>>(),
            vec![10, 15, 20]
        );
    }

    /// With no Index controller on, our Touches (shown by SteamVR as controllers, and with the
    /// most poses) must not become the reference, and the headset must not be lost from the file.
    #[test]
    fn a_capture_without_a_controller_is_measured_against_the_headset() {
        let kinds: std::collections::HashMap<String, String> = [
            ("CV1T-LEFT", "touch"),
            ("CV1T-RIGHT", "touch"),
            ("LHB-1", "base"),
            ("LHR-HMD", "hmd"),
        ]
        .iter()
        .map(|(a, b)| (a.to_string(), b.to_string()))
        .collect();
        let track = |s: &str, n: usize| (s.to_string(), vec![[0.0; 8]; n]);
        let tracks = vec![
            track("CV1T-LEFT", 300),
            track("LHR-HMD", 250),
            track("LHB-1", 300),
            track("CV1T-RIGHT", 290),
        ];
        let (reference, others) = reference_first(tracks.clone(), |s| {
            kinds.get(s).cloned().unwrap_or_default()
        })
        .unwrap();
        assert_eq!(reference.0, "LHR-HMD");
        assert_eq!(reference.1.len(), 250);
        let mut rest: Vec<&str> = others.iter().map(|t| t.0.as_str()).collect();
        rest.sort();
        assert_eq!(rest, vec!["CV1T-LEFT", "CV1T-RIGHT", "LHB-1"]);
        // an Index controller, when on, is the reference, and the headset stays among the others
        let mut with_index = tracks;
        with_index.push(track("LHR-INDEX", 200));
        let mut kinds = kinds;
        kinds.insert("LHR-INDEX".into(), "controller".into());
        let (reference, others) =
            reference_first(with_index, |s| kinds.get(s).cloned().unwrap_or_default()).unwrap();
        assert_eq!(reference.0, "LHR-INDEX");
        assert!(others.iter().any(|t| t.0 == "LHR-HMD"));
        assert!(reference_first(vec![track("LHB-1", 10)], |_| "base".into()).is_none());
    }

    #[test]
    fn only_fresh_positioned_touch_states_are_sampled() {
        let ok = ControllerState {
            flags: cv1touch::ffi::CV1T_FLAG_CONNECTED | cv1touch::ffi::CV1T_FLAG_POSITION,
            last_position_fix_host_ns: 1_000_000_000,
            orient: [0.0, 0.0, 0.0, 1.0],
            ..Default::default()
        };
        assert!(touch_sample(&ok, 1_050_000_000).is_some());
        assert!(touch_sample(&ok, 1_200_000_000).is_none()); // optical fix 200 ms old
        let asleep = ControllerState {
            flags: cv1touch::ffi::CV1T_FLAG_POSITION,
            ..ok
        };
        assert!(touch_sample(&asleep, 1_050_000_000).is_none());
    }

    #[test]
    fn event_capture_accepts_finish_and_rejects_other_commands() {
        // Terminal mode keeps Enter-to-stop and EOF behavior.
        assert!(!capture_line_stops(Line::NotYet));
        assert!(capture_line_stops(Line::Typed(String::new())));
        assert!(capture_line_stops(Line::Typed("recheck\n".into())));
        assert!(capture_line_stops(Line::Closed));

        // Event mode rejects unrelated commands and blank lines, accepts `finish`, and still
        // routes `quit` through `events::stopped()`.
        let sink = events::tests::scripted(&["recheck", "", "bogus", "finish", "quit"]);
        let wait = Duration::from_millis(1);
        assert!(!capture_line_stops(next_line(wait)));
        assert!(!capture_line_stops(next_line(wait)));
        assert!(!capture_line_stops(next_line(wait)));
        assert!(!events::stopped());
        assert!(capture_line_stops(next_line(wait)));
        assert!(!events::stopped());
        assert!(!capture_line_stops(next_line(wait)));
        assert!(events::stopped());
        events::end();

        let events = sink.events();
        assert_eq!(events.len(), 3);
        assert_eq!(events[0]["event"], "rejected");
        assert_eq!(events[0]["command"], "recheck");
        assert_eq!(events[1]["event"], "rejected");
        assert_eq!(events[1]["command"], "");
        assert_eq!(events[2]["event"], "rejected");
        assert_eq!(events[2]["command"], "bogus");
    }

    #[test]
    fn search_lag_ns_recovers_60_ms_wireless_headset_lag() {
        use nalgebra::{Isometry3, Translation3, UnitQuaternion};
        let x = Isometry3::from_parts(
            Translation3::new(0.4, -0.2, 0.7),
            UnitQuaternion::from_euler_angles(0.1, 0.8, -0.05),
        );
        let y = Isometry3::from_parts(
            Translation3::new(0.09, -0.02, 0.04),
            UnitQuaternion::from_euler_angles(0.2, -0.3, 0.5),
        );
        let pose_at = |t_s: f64| {
            let yaw = 1.1 * (1.2 * t_s).sin();
            let pitch = 0.5 * (1.7 * t_s).sin();
            let roll = 0.35 * (0.9 * t_s).cos();
            Isometry3::from_parts(
                Translation3::new(0.15 * t_s.cos(), 1.6, 0.15 * t_s.sin()),
                UnitQuaternion::from_euler_angles(roll, pitch, yaw),
            )
        };
        let lag_s = 0.060f64;
        // Reference samples at 100 Hz (10 ms), delayed by +60 ms.
        let ref_samples: Vec<eval::TruthSample> = (0..1200)
            .map(|k| {
                let t_s = k as f64 * 0.01;
                eval::TruthSample {
                    t_ns: 1_000_000_000 + k * 10_000_000,
                    pose: x * pose_at(t_s - lag_s) * y.inverse(),
                }
            })
            .collect();
        // Touch samples at 50 Hz (20 ms), unshifted.
        let span: Vec<_> = (20..500)
            .map(|k| {
                let t_ns = 1_000_000_000 + k * 20_000_000;
                let t_s = k as f64 * 0.02;
                let r = eval::interpolate(&ref_samples, t_ns).unwrap();
                (t_ns, r, pose_at(t_s))
            })
            .collect();
        let lag_ns = search_lag_ns(&span, &ref_samples, &x, 0);
        assert!(
            (lag_ns - 60_000_000).abs() <= 2_000_000,
            "expected ~60 ms lag, got {lag_ns} ns"
        );
    }

    #[test]
    fn measure_frozen_holds_requires_every_hold_window_reliably_tracked() {
        use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
        let windows = vec![(0, 1_000_000_000), (2_000_000_000, 3_000_000_000)];
        let ups = vec![Vector3::y(), Vector3::y()];
        let mk_window = |start: u64, count: usize| -> Vec<eval::Published> {
            (0..count)
                .map(|k| eval::Published {
                    t_ns: start + k as u64 * 2_000_000,
                    pose: Isometry3::from_parts(
                        Translation3::identity(),
                        UnitQuaternion::identity(),
                    ),
                    vel: Vector3::zeros(),
                    ang_vel_world: Vector3::zeros(),
                })
                .collect()
        };
        let mut full = mk_window(0, FROZEN_HOLD_MIN_SAMPLES);
        full.extend(mk_window(2_000_000_000, FROZEN_HOLD_MIN_SAMPLES));
        assert!(measure_frozen_holds(&full, &windows, &ups).is_ok());

        // Dropping the second window to a single pose must fail rather than returning a tilt
        // computed over only a subset of the original holds.
        let mut sparse = mk_window(0, FROZEN_HOLD_MIN_SAMPLES);
        sparse.extend(mk_window(2_000_000_000, 1));
        assert_eq!(measure_frozen_holds(&sparse, &windows, &ups), Err(1));
    }
}
