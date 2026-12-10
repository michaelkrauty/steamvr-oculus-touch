// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Control protocol over $XDG_RUNTIME_DIR/cv1touch/control.sock (AF_UNIX stream): one request line
//! gets one reply line starting with "ok" or "err <reason>".

use std::io::{self, BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::hand::{
    BTN_A, BTN_B, BTN_STICK, BTN_SYSTEM, BTN_X, BTN_Y, TOUCH_A, TOUCH_B, TOUCH_STICK,
    TOUCH_TRIGGER, TOUCH_X, TOUCH_Y,
};
use crate::platform::ipc;
use crate::shm::{HAND_LEFT, HAND_RIGHT};

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    AlignmentReload,
    Haptic {
        hand: usize,
        duration_s: f32,
        frequency_hz: f32,
        amplitude: f32,
    },
    /// Path, and whether to record the sensors' pixels too.
    RecordStart(PathBuf, bool),
    RecordStop,
    RecordStopIf(PathBuf),
    Status,
    /// Stop the daemon, as SIGTERM or Ctrl+C would; exit status 0.
    Stop,
    /// Factory-normalized inputs, before optional user calibration and output clamping.
    Inputs,
    InputsReload,
    CalibrationCapture,
    CalibrationProvisional,
    CalibrationLoad(PathBuf),
    /// The base stations' raw poses, as the SteamVR driver sees them from inside vrserver:
    /// (serial, [x, y, z, qx, qy, qz, qw]).
    Stations(Vec<(String, [f64; 7])>),
    /// SteamVR's headset, as the SteamVR driver sees it from inside vrserver; `start` until the
    /// daemon has taken one report in that SteamVR start.
    Headset {
        headset: crate::align::Headset,
        start: bool,
    },
    /// SteamVR's base-station setting and cv1touch's records of it, as the SteamVR driver reads
    /// them (`base_pin`), and whether it is the last report, as SteamVR quits (`quit`); the reply
    /// says what to write, if anything.
    Pin(crate::base_pin::Keys, bool),
    /// Turn the universe watch on or off (None shows it).
    UniverseWatch(Option<bool>),
    /// Degrees the controllers are shown pitched from their tracked pose, positive with the
    /// forward end up (None shows it).
    Tilt(Option<f64>),
    /// When idle controllers and sensors sleep (`sleep`; None shows it).
    Sleep(Option<SleepChange>),
    /// Whether the SteamVR driver keeps SteamVR starting from a measured base station
    /// (`settings::Settings::pin_base_station`; None shows it).
    PinBaseStation(Option<bool>),
    /// Which radio reaches the controllers (`settings::Settings::radio_mode`): `radio <mode>`,
    /// replied to with `ok <mode>`.
    Radio(crate::settings::RadioMode),
    /// Arm or disarm input injection for automated tests (None shows it). Armed, it disarms
    /// itself after a while.
    TestInject(Option<bool>),
    /// While armed: press `inputs` on `hand` for `ms` milliseconds (at most `INJECT_MAX_MS`),
    /// replacing what an earlier inject for that hand still pressed.
    Inject {
        hand: usize,
        inputs: Injected,
        ms: u32,
    },
    /// The sensors' latest images, max-pooled by `scale` (2 or 4), and their blobs: every
    /// sensor's, or only `serial`'s. Each keeps them coming for `preview::PREVIEW_LEASE_NS`.
    Preview {
        serial: Option<String>,
        scale: u8,
    },
    /// Stop taking images for `preview` now.
    PreviewStop,
}

/// The longest press one `inject` makes, ms.
pub const INJECT_MAX_MS: u32 = 2000;

/// One `sleep` change.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SleepChange {
    /// Seconds a motionless controller stays awake, 0 for always.
    Controllers(u32),
    Sensors(crate::settings::SensorSleepMode),
    /// Minutes in fast sleep before deep sleep, 0 for never.
    DeepMinutes(u32),
}

pub const SLEEP_USAGE: &str =
    "usage: sleep [controllers SECONDS|never | sensors fast|deep|off | deep MINUTES|never]";

pub const RADIO_USAGE: &str = "usage: radio auto|headset|dongle";

impl Command {
    /// The request line for `Command::Radio(mode)`.
    pub fn radio_line(mode: crate::settings::RadioMode) -> String {
        format!("radio {}", mode.name())
    }
}

fn parse_sleep(what: &str, value: &str) -> Result<SleepChange, String> {
    use crate::settings;
    let count = |range_error: fn(u32) -> Option<String>| match value {
        "never" => Ok(0),
        v => {
            let n = v
                .parse::<u32>()
                .map_err(|_| range_error(u32::MAX).unwrap())?;
            range_error(n).map_or(Ok(n), Err)
        }
    };
    match what {
        "controllers" => count(settings::controller_sleep_error).map(SleepChange::Controllers),
        "deep" => count(settings::deep_sleep_error).map(SleepChange::DeepMinutes),
        "sensors" => settings::SensorSleepMode::parse(value)
            .map(SleepChange::Sensors)
            .ok_or_else(|| "sensor sleep must be fast, deep or off".into()),
        _ => Err(SLEEP_USAGE.into()),
    }
}

/// What an `inject` presses: buttons (each with its touch, as a finger on it gives), the trigger
/// and grip held at 1.0.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Injected {
    pub buttons: u32,
    pub touches: u32,
    pub trigger: bool,
    pub grip: bool,
}

fn injected(hand: usize, list: &str) -> Result<Injected, String> {
    let left = hand == HAND_LEFT;
    let mut v = Injected::default();
    for name in list.split(',') {
        match (name, left) {
            ("x", true) => (v.buttons, v.touches) = (v.buttons | BTN_X, v.touches | TOUCH_X),
            ("y", true) => (v.buttons, v.touches) = (v.buttons | BTN_Y, v.touches | TOUCH_Y),
            ("system", _) => v.buttons |= BTN_SYSTEM,
            ("a", false) => (v.buttons, v.touches) = (v.buttons | BTN_A, v.touches | TOUCH_A),
            ("b", false) => (v.buttons, v.touches) = (v.buttons | BTN_B, v.touches | TOUCH_B),
            ("stick", _) => {
                (v.buttons, v.touches) = (v.buttons | BTN_STICK, v.touches | TOUCH_STICK)
            }
            ("trigger", _) => (v.trigger, v.touches) = (true, v.touches | TOUCH_TRIGGER),
            ("grip", _) => v.grip = true,
            _ => {
                return Err(format!(
                    "{name}: not an input of the {} Touch ({})",
                    if left { "left" } else { "right" },
                    if left {
                        "x y system stick trigger grip"
                    } else {
                        "a b system stick trigger grip"
                    }
                ))
            }
        }
    }
    Ok(v)
}

fn number(s: &str) -> Result<f32, String> {
    s.parse::<f32>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| "duration, frequency and amplitude must be finite numbers".to_string())
}

fn word(input: &str) -> Option<(&str, &str)> {
    let input = input.trim_start();
    if input.is_empty() {
        return None;
    }
    let end = input.find(char::is_whitespace).unwrap_or(input.len());
    Some((&input[..end], &input[end..]))
}

fn path_arguments(input: &str, frames_allowed: bool) -> Result<(PathBuf, bool), String> {
    let input = input.trim_start();
    let (path, rest) = if input.starts_with('"') {
        let mut decoder = serde_json::Deserializer::from_str(input).into_iter::<String>();
        let path = decoder
            .next()
            .ok_or("missing path")?
            .map_err(|e| format!("invalid JSON-quoted path: {e}"))?;
        let rest = &input[decoder.byte_offset()..];
        if rest.chars().next().is_some_and(|c| !c.is_whitespace()) {
            return Err("expected whitespace after JSON-quoted path".into());
        }
        (path, rest)
    } else {
        let (path, rest) = word(input).ok_or("missing absolute path")?;
        (path.to_owned(), rest)
    };
    let path = PathBuf::from(path);
    if !path.is_absolute() {
        return Err("needs an absolute path".into());
    }
    if path.as_os_str().as_encoded_bytes().contains(&0) {
        return Err("path must not contain NUL".into());
    }
    let frames = match rest.trim() {
        "" => false,
        "frames" if frames_allowed => true,
        _ => {
            return Err(if frames_allowed {
                "unexpected trailing arguments (only frames is allowed)"
            } else {
                "unexpected trailing arguments after path"
            }
            .into())
        }
    };
    Ok((path, frames))
}

fn quoted_path(path: &Path) -> Result<String, String> {
    let path = path.to_str().ok_or("control paths must be UTF-8")?;
    if !Path::new(path).is_absolute() {
        return Err("control paths must be absolute".into());
    }
    if path.contains('\0') {
        return Err("path must not contain NUL".into());
    }
    serde_json::to_string(path).map_err(|e| e.to_string())
}

/// JSON quoting keeps spaces, quotes and newlines inside a single protocol argument/line.
pub fn record_start_line(path: &Path, frames: bool) -> Result<String, String> {
    Ok(format!(
        "record start {}{}",
        quoted_path(path)?,
        if frames { " frames" } else { "" }
    ))
}

pub fn calibration_load_line(path: &Path) -> Result<String, String> {
    Ok(format!("calibration load {}", quoted_path(path)?))
}

/// Stop only the recording started with this exact path, even after a lost start reply.
pub fn record_stop_if_line(path: &Path) -> Result<String, String> {
    Ok(format!("record stop-if {}", quoted_path(path)?))
}

const PREVIEW_USAGE: &str = "usage: preview [SERIAL] [2|4] | preview stop";

/// `preview [SERIAL] [SCALE]`: scale 4 by default; 2, four times the pixels, only for one sensor,
/// so that a reply stays small.
fn preview(args: &[&str]) -> Result<Command, String> {
    let scale = |w: &str| match w {
        "2" => Ok(2),
        "4" => Ok(4),
        _ => Err(format!("preview: the scale is 2 or 4, not {w}")),
    };
    let (serial, scale) = match args {
        [] => (None, 4),
        [w] if w.bytes().all(|b| b.is_ascii_digit()) => (None, scale(w)?),
        [serial] => (Some(*serial), 4),
        [serial, w] => (Some(*serial), scale(w)?),
        _ => return Err(PREVIEW_USAGE.into()),
    };
    if let Some(serial) = serial {
        if !(1..=31).contains(&serial.len())
            || !serial
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
            || serial.eq_ignore_ascii_case("stop")
        {
            return Err(format!(
                "preview: {serial} is not a sensor serial; {PREVIEW_USAGE}"
            ));
        }
    } else if scale == 2 {
        return Err("preview: scale 2 is for one sensor: preview SERIAL 2".into());
    }
    Ok(Command::Preview {
        serial: serial.map(str::to_owned),
        scale,
    })
}

/// `headset [start] UNIVERSE SYSTEM SERIAL`, the serial last since it may hold spaces, and "-" for
/// a headset without a tracking system.
fn headset(args: &str) -> Result<Command, String> {
    const USAGE: &str = "usage: headset [start] <universe id> <tracking system> <serial>";
    let (first, rest) = word(args).ok_or(USAGE)?;
    let (start, (universe, rest)) = match first {
        "start" => (true, word(rest).ok_or(USAGE)?),
        _ => (false, (first, rest)),
    };
    let universe_id = universe
        .parse::<u64>()
        .map_err(|_| format!("headset: {universe} is not a universe id"))?;
    let (system, serial) = word(rest).ok_or(USAGE)?;
    let serial = serial.trim();
    if serial.is_empty() {
        return Err(USAGE.into());
    }
    Ok(Command::Headset {
        headset: crate::align::Headset {
            serial: serial.into(),
            system: if system == "-" { "" } else { system }.into(),
            universe_id,
        },
        start,
    })
}

pub fn parse(line: &str) -> Result<Command, String> {
    if let Some(("headset", args)) = word(line) {
        return headset(args);
    }
    if let Some((verb, rest)) = word(line) {
        if let Some((subcommand, args)) = word(rest) {
            match (verb, subcommand) {
                ("record", "stop-if") => {
                    return path_arguments(args, false)
                        .map(|(path, _)| Command::RecordStopIf(path))
                        .map_err(|e| format!("record stop-if: {e}"))
                }
                ("record", "start") => {
                    return path_arguments(args, true)
                        .map(|(path, frames)| Command::RecordStart(path, frames))
                        .map_err(|e| format!("record start: {e}"))
                }
                ("calibration", "load") => {
                    return path_arguments(args, false)
                        .map(|(path, _)| Command::CalibrationLoad(path))
                        .map_err(|e| format!("calibration load: {e}"))
                }
                _ => {}
            }
        }
    }
    let words: Vec<&str> = line.split_whitespace().collect();
    match words.as_slice() {
        [] => Err("empty command".into()),
        ["status"] => Ok(Command::Status),
        ["stop"] => Ok(Command::Stop),
        ["inputs"] => Ok(Command::Inputs),
        ["inputs", "reload"] => Ok(Command::InputsReload),
        ["inputs", ..] => Err("usage: inputs [reload]".into()),
        ["stations", rest @ ..] => {
            if rest.len() % 8 != 0 {
                return Err("stations: a serial and 7 numbers (x y z qx qy qz qw) per station".into());
            }
            rest.chunks(8)
                .map(|c| {
                    let mut v = [0.0; 7];
                    for (k, w) in c[1..].iter().enumerate() {
                        v[k] = w.parse::<f64>().ok().filter(|x| x.is_finite()).ok_or_else(|| format!("stations: {w} is not a finite number"))?;
                    }
                    if v[3..].iter().map(|x| x * x).sum::<f64>() < 0.25 {
                        return Err(format!("stations: {} has no orientation", c[0]));
                    }
                    Ok((c[0].to_string(), v))
                })
                .collect::<Result<Vec<_>, String>>()
                .map(Command::Stations)
        }
        ["pin", pin, ours, unpinned, rest @ ..] if matches!(rest, [] | ["quit"]) => {
            let v = |w: &str| w.parse::<i32>().map_err(|_| format!("pin: {w} is not a 32-bit integer"));
            Ok(Command::Pin(
                crate::base_pin::Keys {
                    pin: v(pin)?,
                    ours: v(ours)?,
                    unpinned: v(unpinned)?,
                },
                !rest.is_empty(),
            ))
        }
        ["pin", ..] => Err("usage: pin <setting> <ours> <unpinned> [quit]".into()),
        ["tilt"] => Ok(Command::Tilt(None)),
        ["tilt", deg] => deg
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && v.abs() <= crate::settings::MAX_TILT_DEG)
            .map(|v| Command::Tilt(Some(v)))
            .ok_or_else(|| {
                format!(
                    "tilt must be a number of degrees within +-{}",
                    crate::settings::MAX_TILT_DEG
                )
            }),
        ["tilt", ..] => Err("usage: tilt [DEGREES]".into()),
        ["sleep"] => Ok(Command::Sleep(None)),
        ["sleep", what, value] => parse_sleep(what, value).map(|c| Command::Sleep(Some(c))),
        ["sleep", ..] => Err(SLEEP_USAGE.into()),
        ["pin-base-station"] => Ok(Command::PinBaseStation(None)),
        ["pin-base-station", "on"] => Ok(Command::PinBaseStation(Some(true))),
        ["pin-base-station", "off"] => Ok(Command::PinBaseStation(Some(false))),
        ["pin-base-station", ..] => Err("usage: pin-base-station [on|off]".into()),
        ["radio", mode] => crate::settings::RadioMode::parse(mode)
            .map(Command::Radio)
            .ok_or_else(|| RADIO_USAGE.into()),
        ["radio", ..] => Err(RADIO_USAGE.into()),
        ["universe-watch"] => Ok(Command::UniverseWatch(None)),
        ["universe-watch", "on"] => Ok(Command::UniverseWatch(Some(true))),
        ["universe-watch", "off"] => Ok(Command::UniverseWatch(Some(false))),
        ["universe-watch", ..] => Err("usage: universe-watch [on|off]".into()),
        ["test-inject"] => Ok(Command::TestInject(None)),
        ["test-inject", "on"] => Ok(Command::TestInject(Some(true))),
        ["test-inject", "off"] => Ok(Command::TestInject(Some(false))),
        ["test-inject", ..] => Err("usage: test-inject [on|off]".into()),
        ["inject", hand, list, ms] => {
            let hand = match *hand {
                "left" => HAND_LEFT,
                "right" => HAND_RIGHT,
                _ => return Err("hand must be left or right".into()),
            };
            let inputs = injected(hand, list)?;
            let ms = ms.parse::<u32>().ok().filter(|m| (1..=INJECT_MAX_MS).contains(m)).ok_or_else(|| format!("duration must be 1 to {INJECT_MAX_MS} ms"))?;
            Ok(Command::Inject { hand, inputs, ms })
        }
        ["inject", ..] => Err("usage: inject <left|right> <x|y|a|b|system|stick|trigger|grip>[,...] <ms>".into()),
        ["status", ..] => Err("unexpected extra arguments".into()),
        ["record", "stop"] => Ok(Command::RecordStop),
        ["record", ..] => Err("usage: record start <absolute-path> | record stop".into()),
        ["haptic", hand, d, f, a] => {
            let hand = match *hand {
                "left" => HAND_LEFT,
                "right" => HAND_RIGHT,
                _ => return Err("hand must be left or right".into()),
            };
            let (duration_s, frequency_hz, amplitude) = (number(d)?, number(f)?, number(a)?);
            if !(duration_s > 0.0 && duration_s <= 10.0) {
                return Err("duration must be in (0, 10] seconds".into());
            }
            if !(frequency_hz > 0.0 && frequency_hz <= 1000.0) {
                return Err("frequency must be in (0, 1000] Hz".into());
            }
            if !(0.0..=1.0).contains(&amplitude) {
                return Err("amplitude must be in [0, 1]".into());
            }
            Ok(Command::Haptic { hand, duration_s, frequency_hz, amplitude })
        }
        ["haptic", ..] => Err("usage: haptic left|right <duration_s> <frequency_hz> <amplitude>".into()),
        ["calibration", "capture"] => Ok(Command::CalibrationCapture),
        ["calibration", "provisional"] => Ok(Command::CalibrationProvisional),
        ["calibration", ..] => Err("usage: calibration capture | calibration provisional | calibration load <absolute-path>".into()),
        ["preview", "stop"] => Ok(Command::PreviewStop),
        ["preview", args @ ..] => preview(args),
        ["alignment", "reload"] => Ok(Command::AlignmentReload),
        ["alignment", ..] => Err("usage: alignment reload".into()),
        [verb, ..] => Err(format!("unknown command '{verb}'")),
    }
}

/// Exclusive, non-blocking lock on `path`, released as soon as the returned lock is dropped.
pub fn lock_single_instance(path: &Path) -> io::Result<ipc::Lock> {
    ipc::lock_exclusive(path)
}

pub fn runtime_dir() -> PathBuf {
    ipc::runtime_dir()
}

pub fn socket_path() -> PathBuf {
    runtime_dir().join("control.sock")
}

/// Whether `runtime` names the same Windows control pipe as the default runtime directory,
/// however its separators or case are spelled.
pub fn is_default_runtime(runtime: &Path) -> bool {
    same_pipe(&runtime.join("control.sock"), &socket_path())
}

fn same_pipe(a: &Path, b: &Path) -> bool {
    let name = |p: &Path| {
        let wide: Vec<u16> = p.to_string_lossy().to_lowercase().encode_utf16().collect();
        crate::platform::pipe_name(&wide)
    };
    name(a).is_some_and(|n| Some(n) == name(b))
}

/// Serves complete requests indefinitely, allowing two seconds to send each next request.
/// The driver opens a new connection for each haptic or station report; persistent clients
/// also work while they keep sending complete requests. Partial bytes do not extend a deadline.
pub fn serve_client(conn: ipc::Connection, handle: impl FnMut(&str) -> String) {
    serve_client_with_initial_deadline(conn, REQUEST_IDLE, handle);
}

const REQUEST_IDLE: Duration = Duration::from_secs(2);

/// One client's request lines, each answered with one reply line. A client that stops reading
/// for a second, takes longer than `initial_idle` to send its first request (two seconds for
/// each subsequent request), or sends more than 4 KiB in one request is dropped. Fixtures can
/// allow more time between connecting and delivering their first request.
pub fn serve_client_with_initial_deadline(
    conn: ipc::Connection,
    initial_idle: Duration,
    handle: impl FnMut(&str) -> String,
) {
    serve_client_with_clock(conn, initial_idle, REQUEST_IDLE, Instant::now, handle);
}

fn request_time_left(deadline: Instant, now: Instant) -> Option<Duration> {
    deadline
        .checked_duration_since(now)
        .filter(|left| !left.is_zero())
}

// Production uses the same first/subsequent window and the real clock. Socket tests can
// separate initial thread scheduling from idle expiry, and advance time between exchanges.
fn serve_client_with_clock(
    mut conn: ipc::Connection,
    initial_idle: Duration,
    idle: Duration,
    mut now: impl FnMut() -> Instant,
    mut handle: impl FnMut(&str) -> String,
) {
    let mut buf = Vec::new();
    let mut chunk = [0u8; 1024];
    let mut deadline = now() + initial_idle;
    loop {
        let Some(left) = request_time_left(deadline, now()) else {
            return;
        };
        if conn.set_timeout(Some(left)).is_err() {
            return;
        }
        match conn.read(&mut chunk) {
            Ok(0) | Err(_) => return,
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
        }
        while let Some(pos) = buf.iter().position(|&b| b == b'\n') {
            if pos > 4096 {
                return;
            }
            let line: Vec<u8> = buf.drain(..=pos).collect();
            let reply = handle(String::from_utf8_lossy(&line).trim());
            if conn.set_timeout(Some(Duration::from_secs(1))).is_err() {
                return;
            }
            if conn.write_all(format!("{reply}\n").as_bytes()).is_err() {
                return;
            }
            deadline = now() + idle;
        }
        if buf.len() > 4096 {
            return; // no newline in 4 KiB: not a protocol client
        }
    }
}

pub fn request(socket: &Path, line: &str, timeout: Duration) -> io::Result<String> {
    let until = Instant::now().checked_add(timeout).ok_or_else(|| {
        io::Error::new(io::ErrorKind::InvalidInput, "control timeout is too long")
    })?;
    request_until(socket, line, until)
}

/// Sends a request and reads its reply within one deadline, including connecting.
pub fn request_until(socket: &Path, line: &str, until: Instant) -> io::Result<String> {
    let mut stream = ipc::Connection::connect_until(socket, until)?;
    stream.write_all(line.trim_end().as_bytes())?;
    stream.write_all(b"\n")?;
    let mut reply = String::new();
    BufReader::new(stream).read_line(&mut reply)?;
    Ok(reply.trim_end().to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader, Write};
    use std::thread;

    fn client_pair(
        tag: &str,
        idle: Duration,
    ) -> (
        crate::socket_dir::SocketDir,
        ipc::Connection,
        thread::JoinHandle<Vec<String>>,
    ) {
        client_pair_with_clock(tag, idle, idle, Instant::now)
    }

    fn client_pair_with_clock(
        tag: &str,
        initial_idle: Duration,
        idle: Duration,
        now: impl FnMut() -> Instant + Send + 'static,
    ) -> (
        crate::socket_dir::SocketDir,
        ipc::Connection,
        thread::JoinHandle<Vec<String>>,
    ) {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join(format!("{tag}.sock"));
        let mut listener = ipc::Listener::bind(&path).unwrap();
        let server = thread::spawn(move || {
            let conn = listener.accept(true).unwrap();
            let mut seen = Vec::new();
            serve_client_with_clock(conn, initial_idle, idle, now, |line| {
                seen.push(line.to_owned());
                format!("ok {line}")
            });
            seen
        });
        let mut conn = ipc::Connection::connect(&path).unwrap();
        conn.set_timeout(Some(Duration::from_secs(5))).unwrap();
        (fixture, conn, server)
    }

    fn reply(conn: &mut ipc::Connection) -> String {
        let mut line = Vec::new();
        loop {
            let mut byte = [0];
            conn.read_exact(&mut byte).unwrap();
            line.push(byte[0]);
            if byte[0] == b'\n' {
                return String::from_utf8(line).unwrap();
            }
        }
    }

    #[test]
    fn an_idle_client_is_closed_without_a_request() {
        let (fixture, mut conn, server) = client_pair("idle", Duration::from_millis(50));
        let closed = matches!(conn.read(&mut [0]), Ok(0));
        drop(conn); // releases a server with a missing deadline before asserting
        assert!(server.join().unwrap().is_empty());
        drop(fixture);
        assert!(closed, "an idle client kept its reader thread");
    }

    #[test]
    fn partial_bytes_do_not_extend_a_request_deadline() {
        // Establish the successful exchange without putting thread startup on the idle budget.
        let (fixture, mut conn, server) = client_pair_with_clock(
            "trickle",
            Duration::from_secs(5),
            Duration::from_millis(150),
            Instant::now,
        );
        conn.write_all(b"ping\n").unwrap();
        assert_eq!(reply(&mut conn), "ok ping\n");
        let mut ended = false;
        for _ in 0..20 {
            if server.is_finished() || conn.write_all(b"x").is_err() {
                ended = true;
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        ended |= server.is_finished();
        drop(conn);
        let seen = server.join().unwrap();
        drop(fixture);
        assert!(ended, "partial bytes kept the connection alive");
        assert_eq!(seen, ["ping"]);
    }

    #[test]
    fn complete_requests_keep_a_persistent_connection_alive() {
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::Arc;
        let idle = Duration::from_secs(10);
        let elapsed = Arc::new(AtomicU64::new(0));
        let clock = elapsed.clone();
        let began = Instant::now();
        let (fixture, mut conn, server) =
            client_pair_with_clock("persistent", idle, idle, move || {
                began + Duration::from_secs(clock.load(Ordering::SeqCst))
            });
        for step in 1..=8 {
            // Each exchange advances the server's clock by half its idle window, without
            // making either thread wait for wall time or requiring it to win a short deadline.
            elapsed.store(step * 5, Ordering::SeqCst);
            conn.write_all(b"ping\n").unwrap();
            assert_eq!(reply(&mut conn), "ok ping\n");
        }
        assert!(Duration::from_secs(elapsed.load(Ordering::SeqCst)) > idle);
        drop(conn);
        assert_eq!(server.join().unwrap(), ["ping"; 8]);
        drop(fixture);
    }

    #[test]
    fn the_initial_request_can_have_a_longer_window_than_later_requests() {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join("clock.sock");
        let mut listener = ipc::Listener::bind(&path).unwrap();
        let mut conn = ipc::Connection::connect(&path).unwrap();
        let server = listener.accept(true).unwrap();
        conn.write_all(b"ping\n").unwrap();
        let mut clock = Instant::now();
        let mut seen = Vec::new();
        serve_client_with_clock(
            server,
            Duration::from_secs(5),
            Duration::from_millis(150),
            || {
                let now = clock;
                clock += Duration::from_secs(1);
                now
            },
            |line| {
                assert_eq!(
                    line, "ping",
                    "a request after the short idle window was handled"
                );
                seen.push(line.to_owned());
                // Queue the next request only after the first read has completed. The
                // supplied clock expires the short window before the next read, so
                // reusing the initial window handles this request and fails immediately.
                conn.write_all(b"expired\n").unwrap();
                "ok".into()
            },
        );
        assert_eq!(seen, ["ping"]);
    }

    #[test]
    fn a_request_expired_on_the_supplied_clock_is_not_handled() {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join("clock.sock");
        let mut listener = ipc::Listener::bind(&path).unwrap();
        let mut conn = ipc::Connection::connect(&path).unwrap();
        let server = listener.accept(true).unwrap();
        conn.write_all(b"ping\n").unwrap();
        let mut clock = Instant::now();
        serve_client_with_clock(
            server,
            Duration::from_secs(5),
            Duration::from_secs(5),
            || {
                let now = clock;
                clock += Duration::from_secs(6);
                now
            },
            |_| panic!("an expired request was handled"),
        );
    }

    #[test]
    fn a_fixture_can_receive_its_first_request_after_three_seconds() {
        for (initial, expected) in [(Duration::from_secs(5), 1), (REQUEST_IDLE, 0)] {
            let fixture = crate::socket_dir::SocketDir::new();
            let path = fixture.path().join("delay.sock");
            let mut listener = ipc::Listener::bind(&path).unwrap();
            let mut client = ipc::Connection::connect(&path).unwrap();
            let server = listener.accept(true).unwrap();
            client.write_all(b"ping\n").unwrap();
            let mut clock = Instant::now();
            let mut handled = 0;
            serve_client_with_clock(
                server,
                initial,
                REQUEST_IDLE,
                || {
                    let now = clock;
                    clock += Duration::from_secs(3);
                    now
                },
                |_| {
                    handled += 1;
                    "ok".into()
                },
            );
            assert_eq!(handled, expected);
        }
    }

    #[test]
    fn the_supplied_initial_deadline_reaches_the_server() {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join("initial.sock");
        let mut listener = ipc::Listener::bind(&path).unwrap();
        let mut client = ipc::Connection::connect(&path).unwrap();
        let server = listener.accept(true).unwrap();
        client.write_all(b"ping\n").unwrap();
        serve_client_with_initial_deadline(server, Duration::ZERO, |_| {
            panic!("the expired initial deadline was replaced")
        });
    }

    #[test]
    fn a_reached_request_deadline_has_no_time_left() {
        let now = Instant::now();
        let next = now + Duration::from_nanos(1);
        assert_eq!(request_time_left(next, now), Some(Duration::from_nanos(1)));
        assert_eq!(request_time_left(now, now), None);
        assert_eq!(request_time_left(now, next), None);
    }

    #[test]
    fn an_overlong_complete_request_is_not_handled() {
        let (fixture, mut conn, server) = client_pair("long", Duration::from_secs(2));
        let bytes = [vec![b'x'; 5000], vec![b'\n']].concat();
        let _ = conn.write_all(&bytes);
        let _ = conn.read(&mut [0]);
        drop(conn);
        assert!(server.join().unwrap().is_empty());
        drop(fixture);
    }

    /// An absolute directory on this platform; `C:/` needs no escaping in the JSON-quoted form.
    const TMP: &str = if cfg!(windows) { "C:/tmp" } else { "/tmp" };

    /// Values the engine would silently mangle must be rejected.
    #[test]
    fn scoped_stop_quotes_paths_and_rejects_malformed_arguments() {
        let path = &PathBuf::from(format!("{TMP}/a \"quoted\" \\name\nframes.rec"));
        let line = record_stop_if_line(path).unwrap();
        assert!(!line.contains('\n'));
        assert_eq!(parse(&line), Ok(Command::RecordStopIf(path.to_path_buf())));
        for line in [
            "record stop-if".to_string(),
            "record stop-if relative.rec".to_string(),
            format!("record stop-if \"{TMP}/unterminated"),
            format!("record stop-if \"{TMP}/a\"frames"),
            format!("record stop-if \"{TMP}/a\" frames"),
            format!("record stop-if \"{TMP}/a\\u0000b\""),
        ] {
            assert!(parse(&line).is_err(), "{line}");
        }
    }

    #[test]
    fn quoted_paths_round_trip_spaces_quotes_newlines_and_frames() {
        let path = &PathBuf::from(format!(
            "{TMP}/state with spaces/a \"quoted\" \\name\nframes.rec"
        ));
        for frames in [false, true] {
            let line = record_start_line(path, frames).unwrap();
            assert!(!line.contains('\n'), "request must stay one wire line");
            assert_eq!(
                parse(&line).unwrap(),
                Command::RecordStart(path.to_path_buf(), frames)
            );
        }
        let line = calibration_load_line(path).unwrap();
        assert_eq!(
            parse(&line).unwrap(),
            Command::CalibrationLoad(path.to_path_buf())
        );
        assert_eq!(
            parse(&format!("record start \"{TMP}/file frames\"")).unwrap(),
            Command::RecordStart(PathBuf::from(format!("{TMP}/file frames")), false)
        );
    }

    #[test]
    fn quoted_path_syntax_rejects_invalid_or_trailing_input() {
        for line in [
            format!("record start \"{TMP}/unterminated"),
            format!("record start \"{TMP}/a\"frames"),
            format!("record start \"{TMP}/a\" trailing"),
            format!("record start \"{TMP}/a\" frames trailing"),
            format!("calibration load \"{TMP}/a\" frames"),
            "calibration load \"relative\"".to_string(),
            format!("record start \"{TMP}/a\\u0000b\""),
            "record start".to_string(),
            "calibration load".to_string(),
        ] {
            assert!(parse(&line).is_err(), "{line}");
        }
        assert_eq!(
            parse(&format!("  record\tstart\t{TMP}/legacy.rec frames  ")).unwrap(),
            Command::RecordStart(PathBuf::from(format!("{TMP}/legacy.rec")), true)
        );
    }

    #[test]
    #[cfg(windows)]
    fn native_windows_paths_round_trip() {
        let path = Path::new(r"C:\Users\someone\cv1touch state\a.rec");
        let line = record_start_line(path, true).unwrap();
        assert_eq!(
            parse(&line).unwrap(),
            Command::RecordStart(path.to_path_buf(), true)
        );
        assert_eq!(
            parse(r"record start C:\Users\someone\a.rec").unwrap(),
            Command::RecordStart(PathBuf::from(r"C:\Users\someone\a.rec"), false)
        );
        // Rooted but driveless: relative to the current drive, so not absolute.
        assert!(parse(r"record start \Users\a.rec").is_err());
    }

    #[test]
    #[cfg(unix)]
    fn generated_control_paths_reject_non_utf8_and_nul() {
        use std::os::unix::ffi::OsStringExt;
        let bad = PathBuf::from(std::ffi::OsString::from_vec(b"/tmp/non-utf8-\xff".to_vec()));
        assert!(record_start_line(&bad, false)
            .unwrap_err()
            .contains("UTF-8"));
        assert!(calibration_load_line(&bad).unwrap_err().contains("UTF-8"));
        assert!(record_start_line(Path::new("/tmp/nul\0path"), false).is_err());
    }

    #[test]
    fn parses_test_injection() {
        assert_eq!(
            parse("test-inject on").unwrap(),
            Command::TestInject(Some(true))
        );
        assert_eq!(
            parse("test-inject off").unwrap(),
            Command::TestInject(Some(false))
        );
        assert_eq!(parse("test-inject").unwrap(), Command::TestInject(None));
        assert_eq!(
            parse("inject left x,y 200").unwrap(),
            Command::Inject {
                hand: HAND_LEFT,
                inputs: Injected {
                    buttons: BTN_X | BTN_Y,
                    touches: TOUCH_X | TOUCH_Y,
                    trigger: false,
                    grip: false
                },
                ms: 200
            }
        );
        assert_eq!(
            parse("inject right a,trigger,grip,stick 2000").unwrap(),
            Command::Inject {
                hand: HAND_RIGHT,
                inputs: Injected {
                    buttons: BTN_A | BTN_STICK,
                    touches: TOUCH_A | TOUCH_TRIGGER | TOUCH_STICK,
                    trigger: true,
                    grip: true
                },
                ms: 2000
            }
        );
        assert_eq!(
            parse("inject left system 5").unwrap(),
            Command::Inject {
                hand: HAND_LEFT,
                inputs: Injected {
                    buttons: BTN_SYSTEM,
                    ..Default::default()
                },
                ms: 5
            }
        );
        // the right Oculus button is /input/home: system presses it, the same as the left Menu button
        assert_eq!(
            parse("inject right system 100").unwrap(),
            Command::Inject {
                hand: HAND_RIGHT,
                inputs: Injected {
                    buttons: BTN_SYSTEM,
                    ..Default::default()
                },
                ms: 100
            }
        );
        // the right Touch has no x or y; the left has no a or b; a press is at most 2 s
        let right_x = parse("inject right x 100").unwrap_err();
        assert!(
            right_x.contains("a b system stick trigger grip"),
            "{right_x}"
        );
        for bad in [
            "inject right x 100",
            "inject left a 100",
            "inject left x 2001",
            "inject left x 0",
            "inject left x -5",
            "inject left boost 100",
            "inject up x 100",
            "inject left x",
            "test-inject maybe",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn parse_preview() {
        let preview = |serial: Option<&str>, scale| {
            Ok(Command::Preview {
                serial: serial.map(str::to_owned),
                scale,
            })
        };
        assert_eq!(parse("preview"), preview(None, 4));
        assert_eq!(parse("preview 4"), preview(None, 4));
        assert_eq!(parse("preview WMTD123 2"), preview(Some("WMTD123"), 2));
        assert_eq!(parse("preview WMTD123"), preview(Some("WMTD123"), 4));
        assert_eq!(parse("preview wmtd-12_3 4"), preview(Some("wmtd-12_3"), 4));
        assert_eq!(parse("preview stop"), Ok(Command::PreviewStop));
        assert_eq!(
            parse(&format!("preview {}", "A".repeat(31))),
            preview(Some(&"A".repeat(31)), 4)
        );
        assert!(parse("preview 2").unwrap_err().contains("preview SERIAL 2"));
        for bad in [
            "preview 3",
            "preview WMTD123 3",
            "preview WMTD123 x",
            "preview bad/serial",
            "preview stop 2",
            "preview STOP",
            "preview WMTD123 2 extra",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
        assert!(parse(&format!("preview {}", "A".repeat(32))).is_err());
    }

    #[test]
    fn parse_sleep_changes() {
        use crate::settings::SensorSleepMode;
        let sleep = |c| Ok(Command::Sleep(Some(c)));
        assert_eq!(parse("sleep"), Ok(Command::Sleep(None)));
        assert_eq!(
            parse("sleep controllers 120"),
            sleep(SleepChange::Controllers(120))
        );
        assert_eq!(
            parse("sleep controllers 0"),
            sleep(SleepChange::Controllers(0))
        );
        assert_eq!(
            parse("sleep controllers never"),
            sleep(SleepChange::Controllers(0))
        );
        assert_eq!(
            parse("sleep sensors deep"),
            sleep(SleepChange::Sensors(SensorSleepMode::Deep))
        );
        assert_eq!(parse("sleep deep 0"), sleep(SleepChange::DeepMinutes(0)));
        assert_eq!(
            parse("sleep deep never"),
            sleep(SleepChange::DeepMinutes(0))
        );
        assert_eq!(
            parse("sleep deep 1440"),
            sleep(SleepChange::DeepMinutes(1440))
        );
        for bad in [
            "sleep controllers 4",
            "sleep controllers 86401",
            "sleep controllers x",
        ] {
            assert_eq!(
                parse(bad),
                Err("controller sleep must be 0 (never) or 5 to 86400 seconds".into())
            );
        }
        assert!(parse("sleep deep 1441")
            .unwrap_err()
            .starts_with("deep sleep"));
        assert!(parse("sleep sensors slow").is_err());
        for bad in ["sleep controllers", "sleep lamps 5", "sleep deep 1 2"] {
            assert_eq!(parse(bad), Err(SLEEP_USAGE.into()), "{bad}");
        }
    }

    #[test]
    fn parse_alignment_reload() {
        use crate::settings::RadioMode;
        for mode in [RadioMode::Auto, RadioMode::Headset, RadioMode::Dongle] {
            let line = Command::radio_line(mode);
            assert_eq!(line, format!("radio {}", mode.name()));
            assert_eq!(parse(&line), Ok(Command::Radio(mode)));
        }
        for bad in ["radio", "radio usb", "radio Dongle", "radio auto now"] {
            assert_eq!(parse(bad), Err(RADIO_USAGE.into()), "{bad}");
        }
        assert_eq!(parse("alignment reload"), Ok(Command::AlignmentReload));
        assert_eq!(parse("tilt"), Ok(Command::Tilt(None)));
        assert_eq!(parse("pin-base-station"), Ok(Command::PinBaseStation(None)));
        assert_eq!(
            parse("pin-base-station on"),
            Ok(Command::PinBaseStation(Some(true)))
        );
        assert_eq!(
            parse("pin-base-station off"),
            Ok(Command::PinBaseStation(Some(false)))
        );
        for bad in ["pin-base-station yes", "pin-base-station on off"] {
            assert_eq!(parse(bad), Err("usage: pin-base-station [on|off]".into()));
        }
        assert_eq!(parse("tilt 10"), Ok(Command::Tilt(Some(10.0))));
        assert_eq!(parse("tilt -7.5"), Ok(Command::Tilt(Some(-7.5))));
        assert_eq!(
            parse("tilt 50"),
            Err("tilt must be a number of degrees within +-45".into())
        );
        assert_eq!(
            parse("tilt up"),
            Err("tilt must be a number of degrees within +-45".into())
        );
        assert!(parse("alignment").is_err());
    }

    #[test]
    fn parse_haptic() {
        assert_eq!(
            parse("haptic right 0.25 160 1"),
            Ok(Command::Haptic {
                hand: HAND_RIGHT,
                duration_s: 0.25,
                frequency_hz: 160.0,
                amplitude: 1.0
            })
        );
        assert!(matches!(
            parse("haptic left 0.1 320 0\n"),
            Ok(Command::Haptic {
                hand: HAND_LEFT,
                ..
            })
        ));
        assert!(parse("haptic right 0.25 160 1.5")
            .unwrap_err()
            .contains("amplitude"));
        assert!(parse("haptic right 0.25 160 -0.1").is_err());
        assert!(parse("haptic right 0.25 160 nan").is_err());
        assert!(parse("haptic right 0 160 1")
            .unwrap_err()
            .contains("duration"));
        assert!(parse("haptic right 11 160 1").is_err());
        assert!(parse("haptic right 0.2 -5 1")
            .unwrap_err()
            .contains("frequency"));
        assert!(parse("haptic middle 0.2 160 1")
            .unwrap_err()
            .contains("left or right"));
        assert!(parse("haptic right 0.2 160").is_err());
        assert!(parse("haptic right 0.2 160 1 extra").is_err());
        assert!(parse("haptic right 0.2x 160 1").is_err());
    }

    /// The driver reports SteamVR's headset (`driver/src/stations.cpp` headset_line): universe
    /// id, tracking system ("-" for none) and the serial last, spaces and all.
    #[test]
    fn parse_the_headset() {
        let headset = |serial: &str, system: &str, universe_id| crate::align::Headset {
            serial: serial.into(),
            system: system.into(),
            universe_id,
        };
        assert_eq!(
            parse("headset start 1634567890123 oculus HMD-TEST\n"),
            Ok(Command::Headset {
                headset: headset("HMD-TEST", "oculus", 1_634_567_890_123),
                start: true
            })
        );
        assert_eq!(
            parse("headset 0 - Null Serial Number"),
            Ok(Command::Headset {
                headset: headset("Null Serial Number", "", 0),
                start: false
            })
        );
        for bad in [
            "headset",
            "headset start",
            "headset 1 oculus",
            "headset start 1 oculus  ",
            "headset -1 oculus HMD-TEST",
            "headset x oculus HMD-TEST",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    /// The driver reports the base stations' raw poses from inside SteamVR; serial, position (m),
    /// orientation (x y z w) per station.
    #[test]
    fn parse_stations_and_the_universe_watch_switch() {
        let c = parse("stations LHB-TEST-A 1.85 0.36 -2.61 0.01 0.38 -0.02 0.92 LHB-TEST-B -1.5 0.35 -2.56 0 0 0 1").unwrap();
        let Command::Stations(v) = c else {
            panic!("{c:?}")
        };
        assert_eq!(v.len(), 2);
        assert_eq!(v[0].0, "LHB-TEST-A");
        assert_eq!(v[1].1, [-1.5, 0.35, -2.56, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!(parse("stations"), Ok(Command::Stations(vec![])));
        assert!(
            parse("stations LHB-1 1 2 3 0 0 0").is_err(),
            "a station needs 7 numbers"
        );
        assert!(parse("stations LHB-1 1 2 3 0 0 0 nan").is_err());
        assert!(
            parse("stations LHB-1 1 2 3 0 0 0 0").is_err(),
            "a zero quaternion is no orientation"
        );
        assert_eq!(
            parse("pin 723088290 723088290 -1041880971"),
            Ok(Command::Pin(
                crate::base_pin::Keys {
                    pin: 723088290,
                    ours: 723088290,
                    unpinned: -1041880971
                },
                false
            ))
        );
        assert_eq!(
            parse("pin 1 1 0 quit"),
            Ok(Command::Pin(
                crate::base_pin::Keys {
                    pin: 1,
                    ours: 1,
                    unpinned: 0
                },
                true
            ))
        );
        for bad in [
            "pin",
            "pin 1 2",
            "pin 1 2 3 4",
            "pin 1 2 3 stop",
            "pin 1 2 3 quit quit",
            "pin 1 2 2147483648",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
        assert_eq!(parse("universe-watch"), Ok(Command::UniverseWatch(None)));
        assert_eq!(
            parse("universe-watch off"),
            Ok(Command::UniverseWatch(Some(false)))
        );
        assert_eq!(
            parse("universe-watch on"),
            Ok(Command::UniverseWatch(Some(true)))
        );
        assert!(parse("universe-watch maybe").is_err());
        // the published motion is the tracked one: nothing reshapes, scales or restamps it
        for gone in [
            "shaping off",
            "prediction 0",
            "prediction rotation 50",
            "latency 4",
        ] {
            assert!(
                parse(gone).unwrap_err().starts_with("unknown command"),
                "{gone}"
            );
        }
    }

    #[test]
    fn parse_other() {
        assert_eq!(parse("status"), Ok(Command::Status));
        assert!(parse("status now").is_err());
        assert_eq!(parse("stop"), Ok(Command::Stop));
        assert!(parse("stop now").is_err());
        assert_eq!(parse("record stop"), Ok(Command::RecordStop));
        assert_eq!(
            parse(&format!("record start {TMP}/a.rec")),
            Ok(Command::RecordStart(
                PathBuf::from(format!("{TMP}/a.rec")),
                false
            ))
        );
        assert_eq!(
            parse(&format!("record start {TMP}/a.rec frames")),
            Ok(Command::RecordStart(
                PathBuf::from(format!("{TMP}/a.rec")),
                true
            ))
        );
        assert!(parse("record start relative.rec")
            .unwrap_err()
            .contains("absolute"));
        assert!(parse("record").is_err());
        assert!(parse("").is_err());
        assert!(parse("frobnicate").unwrap_err().contains("unknown"));
    }

    /// A second daemon must not get the lock.
    #[test]
    fn single_instance_lock() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("lock");
        let first = lock_single_instance(&path).unwrap();
        let err = lock_single_instance(&path).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::WouldBlock);
        drop(first);
        let again = lock_single_instance(&path).unwrap();
        drop(again);
    }

    #[test]
    fn request_roundtrip() {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join("control.sock");
        let _ = std::fs::remove_file(&path);
        let mut listener = ipc::Listener::bind(&path).unwrap();
        let server = thread::spawn(move || {
            let mut stream = BufReader::new(listener.accept(true).unwrap());
            let mut line = String::new();
            stream.read_line(&mut line).unwrap();
            stream.get_mut().write_all(b"ok pong\n").unwrap();
            line
        });
        let reply = request(&path, "status", Duration::from_secs(5)).unwrap();
        assert_eq!(reply, "ok pong");
        assert_eq!(server.join().unwrap(), "status\n");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_request_times_out_when_the_daemon_does_not_accept_connections() {
        let fixture = crate::socket_dir::SocketDir::new();
        let path = fixture.path().join("control.sock");
        let _ = std::fs::remove_file(&path);
        #[cfg(unix)]
        let (listener, queued) = {
            use std::os::fd::AsRawFd;
            use std::os::unix::net::{UnixListener, UnixStream};
            let listener = UnixListener::bind(&path).unwrap();
            // SAFETY: a valid listening socket. A backlog of zero holds one pending connection.
            assert_eq!(unsafe { libc::listen(listener.as_raw_fd(), 0) }, 0);
            let queued = UnixStream::connect(&path).unwrap();
            (listener, queued)
        };
        #[cfg(windows)]
        let (listener, queued) = {
            let listener = ipc::Listener::bind(&path).unwrap();
            // Until the listener accepts this client, it offers no second pipe instance.
            let queued = ipc::Connection::connect(&path).unwrap();
            (listener, queued)
        };
        let until = Instant::now() + Duration::from_millis(200);
        let (done, finished) = std::sync::mpsc::channel();
        let cleanup = thread::spawn(move || {
            // Releases an old blocking connect too, so a regression fails rather than hangs.
            // The deadline was made before this watchdog, even if either thread runs late.
            let timed_out = matches!(
                finished.recv_timeout(Duration::from_secs(10)),
                Err(std::sync::mpsc::RecvTimeoutError::Timeout)
            );
            drop(listener);
            timed_out
        });
        let result = request_until(&path, "status", until);
        let _ = done.send(());
        let watchdog_intervened = cleanup.join().unwrap();
        drop(queued);
        let _ = std::fs::remove_file(path);
        // A deadline check after the watchdog unblocks connect can still return TimedOut.
        assert!(!watchdog_intervened, "the watchdog had to unblock connect");
        assert_eq!(
            result.err().map(|e| e.kind()),
            Some(io::ErrorKind::TimedOut)
        );
    }

    #[test]
    fn parse_calibration() {
        assert_eq!(
            parse("calibration capture"),
            Ok(Command::CalibrationCapture)
        );
        assert_eq!(
            parse("calibration provisional"),
            Ok(Command::CalibrationProvisional)
        );
        assert_eq!(
            parse(&format!(
                "calibration load {TMP}/cv1touch-test/.config/cv1touch/calibration.json"
            )),
            Ok(Command::CalibrationLoad(PathBuf::from(format!(
                "{TMP}/cv1touch-test/.config/cv1touch/calibration.json"
            ))))
        );
        assert!(parse("calibration load relative.json")
            .unwrap_err()
            .contains("absolute"));
        assert!(parse("calibration").unwrap_err().contains("usage"));
    }

    #[test]
    fn input_sampling_and_reload_have_no_implicit_write_command() {
        assert_eq!(parse("inputs"), Ok(Command::Inputs));
        assert_eq!(parse("inputs reload"), Ok(Command::InputsReload));
        for command in ["inputs reset", "inputs reload extra", "inputs write"] {
            assert!(parse(command).is_err());
        }
    }

    #[test]
    fn a_runtime_dir_matches_by_its_pipe_name() {
        let a = Path::new(r"C:\Users\A\AppData\Local\cv1touch\control.sock");
        assert!(same_pipe(
            a,
            Path::new("c:/users/a/appdata/local/cv1touch/control.sock")
        ));
        assert!(!same_pipe(
            a,
            Path::new(r"C:\Users\B\AppData\Local\cv1touch\control.sock")
        ));
        let long = Path::new(&"x".repeat(300)).to_path_buf();
        assert!(!same_pipe(&long, &long));
    }
}
