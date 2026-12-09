// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Interactive orchestration; the library planner has no hardware side effects.
use super::*;
use cv1touch::headset_watch::{Cue, HeadsetCapture, Progress, MIN_CAPTURE_NS};
use cv1touch::input_calibration;
use cv1touch::setup::{self, Artifact, Checkpoint, Snapshot, Stage, State};
use cv1touch::steamvr_log;
use serde::Serialize;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::cell::RefCell;
use std::collections::BTreeSet;
use std::io::IsTerminal;

#[path = "setup_ui.rs"]
mod ui;

#[derive(Serialize)]
struct Check {
    name: &'static str,
    ok: bool,
    detail: String,
}
struct Inspection {
    snapshot: Snapshot,
    checks: Vec<Check>,
    unplaced: Vec<String>,
    identities: Option<[String; 2]>,
    generation: Option<u64>,
    sensors: BTreeSet<String>,
    engine_ready: Option<bool>,
    /// `moved_sensors` of the daemon's status.
    moved: (Vec<String>, Vec<String>),
}

pub(super) fn journal_path() -> PathBuf {
    state_dir().join("setup.json")
}

fn artifact(path: &Path, validate: impl FnOnce() -> Result<(), String>) -> Artifact {
    let first = match setup::fingerprint(path) {
        Ok(hash) => hash,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Artifact::Missing,
        Err(error) => return Artifact::Invalid(error.to_string()),
    };
    if let Err(error) = validate() {
        return Artifact::Invalid(error);
    }
    match setup::fingerprint(path) {
        Ok(hash) if hash == first => Artifact::Valid(hash),
        _ => Artifact::Invalid("file changed while inspecting it; retry".into()),
    }
}

fn read_status() -> io::Result<Option<serde_json::Value>> {
    daemon_status(Duration::from_millis(750), DaemonPurpose::Command)
}

/// What the daemon's status says about sensors it judged moved: the sensors it left out of
/// tracking, which stay out until Sensor positions is set up again, then a sensor it is still
/// placing again or checking, which it settles by itself.
fn moved_sensors(status: &serde_json::Value) -> (Vec<String>, Vec<String>) {
    let (mut left_out, mut settling) = (Vec::new(), Vec::new());
    for sensor in status["sensors"].as_array().into_iter().flatten() {
        let serial = sensor["serial"].as_str().unwrap_or("?");
        let pose = &sensor["pose"];
        match pose["state"].as_str() {
            Some("given_up") => {
                let cause = serde_json::from_value(pose["cause"].clone())
                    .unwrap_or(track::repose::GaveUpOn::NoPose);
                left_out.push(format!(
                    "Sensor {serial} {}",
                    cause.advice("set up Sensor positions again")
                ));
            }
            Some("moved") => settling.push(format!(
                "Sensor {serial} moved and cv1touch is placing it again: move the controllers where it sees them"
            )),
            _ => {}
        }
    }
    if status["sensors_unsure"] == true {
        settling.push(track::repose::unsure_advice());
    }
    (left_out, settling)
}

/// Connected sensors the calibration has no pose for. It may spell a serial in another letter
/// case than the device does, as the engine allows.
fn unplaced_sensors(
    calibration: Option<&file::CalibrationFile>,
    sensors: &[shm::SensorStatus],
) -> Vec<String> {
    sensors
        .iter()
        .map(shm::serial_str)
        .filter(|serial| calibration.is_none_or(|cal| cal.sensor(serial).is_none()))
        .collect()
}

fn camera_artifact(path: &Path) -> (Artifact, Option<file::CalibrationFile>) {
    let mut calibration = None;
    let camera = artifact(path, || {
        calibration = Some(file::load(path)?);
        Ok(())
    });
    if !matches!(camera, Artifact::Valid(_)) {
        calibration = None;
    }
    (camera, calibration)
}

fn inspect(checkpoint: &Checkpoint) -> Inspection {
    let (camera, calibration) = camera_artifact(&file::default_path());
    let registration = artifact(&align::registration_path(), || {
        align::load_registration(&align::registration_path()).map(|_| ())
    });
    let raw = raw_inputs();
    let identities = raw
        .as_ref()
        .ok()
        .map(|r| std::array::from_fn(|h| r.hands[h].identity.clone()));
    let known_identities = raw
        .as_ref()
        .ok()
        .zip(identities.as_ref())
        .is_some_and(|(r, ids)| ids[0] != ids[1] && input_identities_match(r, ids).is_ok());
    let render = artifact(&align::render_path(), || {
        let value = align::load_render(&align::render_path())?;
        if !["left", "right"]
            .iter()
            .all(|hand| value.hands.iter().any(|h| h.hand == *hand))
        {
            return Err("render offsets must contain both hands".into());
        }
        if known_identities {
            let ids = identities.as_ref().unwrap();
            for (h, hand) in ["left", "right"].iter().enumerate() {
                if value.lookup(hand, Some(&ids[h])).is_none() {
                    return Err("render offsets do not include the active controller pair".into());
                }
            }
        }
        Ok(())
    });
    let fresh = raw
        .as_ref()
        .ok()
        .zip(identities.as_ref())
        .is_some_and(|(r, ids)| {
            PairedInputPhase::new([0, 0])
                .observe(r, ids, shm::now_ns())
                .is_ok()
        });
    let inputs = artifact(&input_calibration::default_path(), || {
        let value = input_calibration::load(&input_calibration::default_path())?
            .ok_or("input calibration is missing")?;
        if !known_identities {
            return Err("wake both controllers to verify input identities".into());
        }
        let ids = identities.as_ref().unwrap();
        if (0..2).all(|h| value.has_identity(h, &ids[h])) {
            Ok(())
        } else {
            Err("input calibration belongs to a different controller pair".into())
        }
    });
    let mut source_hash = Sha256::new();
    let source_result = (|| -> Result<(), String> {
        if !known_identities {
            return Err("wake both controllers to verify render geometry".into());
        }
        for left in [true, false] {
            let mesh = rendermodel::steamvr_body_obj(left);
            let validated = artifact(&mesh, || {
                let text = std::fs::read_to_string(&mesh).map_err(|e| e.to_string())?;
                rendermodel::parse_obj(&text).map(|_| ())
            });
            let Artifact::Valid(hash) = validated else {
                return Err("SteamVR controller mesh is missing, invalid or changed".into());
            };
            source_hash.update(hash.as_bytes());
        }
        Ok(())
    })();
    let render_sources = match source_result {
        Ok(()) => Artifact::Valid(format!("{:x}", source_hash.finalize())),
        Err(error) => Artifact::Invalid(error),
    };
    let first = daemon_status(Duration::from_millis(750), DaemonPurpose::Check)
        .ok()
        .flatten();
    thread::sleep(Duration::from_millis(300));
    let second = daemon_status(Duration::from_millis(750), DaemonPurpose::Check);
    let daemon_detail = match second.as_ref() {
        Err(error)
            if !matches!(
                error.kind(),
                io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
            ) =>
        {
            error.to_string()
        }
        _ => daemon_start_advice().to_string(),
    };
    let second = second.ok().flatten();
    let rift = rift_unusable(second.as_ref());
    let wake = wake_advice(second.as_ref());
    let streaming = sensors_streaming(first.as_ref(), second.as_ref());
    let sensors = second
        .as_ref()
        .and_then(|v| status::sensors_from_status(v).ok())
        .unwrap_or_default();
    let unplaced = unplaced_sensors(calibration.as_ref(), &sensors);
    let recording = second
        .as_ref()
        .is_some_and(|v| v["recording"] == true || v["recording_status"]["pending"] == true);
    let normal_mode = second
        .as_ref()
        .is_some_and(|v| matches!(v["mode"].as_str(), Some("calibrated" | "provisional")));
    let runtime = steamvr::runtime_root();
    let runtime_ok = vr::runtime_library().is_file() && steamvr::touch_profile(&runtime).is_file();
    let loaded = second.as_ref().is_some_and(|v| {
        v["mode"] == "calibrated"
            && !sensors.is_empty()
            && sensors.iter().all(|s| s.placed != 0)
            && v["alignment"]["registration"] == true
            && v["alignment"]["render"] == serde_json::json!([true, true])
            && v["input_calibration"]["calibrated"] == serde_json::json!([true, true])
    });
    let starting = second.as_ref().is_some_and(|v| v["engine_ready"] == false);
    let restart = sensor_streams::RESTART.trim_start_matches("then ");
    let idle_detail = if let Some(rift) = rift.as_ref().filter(|_| starting) {
        rift.clone()
    } else if starting {
        "tracking is starting up: wait a few seconds".to_string()
    } else if recording {
        if events::on() {
            "another tracking log is currently running; wait for it to finish (or stop it if you started one manually) and try again"
        } else {
            RECORDING_RUNNING
        }
        .to_string()
    } else {
        format!("another calibration is running: finish it first; if none is, {restart}")
    };
    let steamvr_assets = steamvr_problem(&runtime, runtime_ok);
    // enumerates USB devices: only when it is shown
    let stream_detail = if streaming {
        String::new()
    } else {
        sensor_streams::setup_detail(first.as_ref(), second.as_ref())
    };
    let saved = [&camera, &registration, &render, &inputs]
        .iter()
        .all(|a| matches!(a, Artifact::Valid(_)));
    let mut checks = vec![
        Check { name: "headset", ok: rift.is_none(), detail: rift.clone().unwrap_or_default() },
        Check { name: "daemon", ok: second.is_some(), detail: daemon_detail },
        Check { name: "sensor_streams", ok: streaming, detail: stream_detail },
        Check { name: "controllers_awake", ok: fresh, detail: format!("a controller is asleep or out of range: {wake}") },
        Check { name: "idle", ok: !recording && normal_mode && !starting, detail: idle_detail },
        Check { name: "steamvr_assets", ok: steamvr_assets.is_none(), detail: steamvr_assets.unwrap_or_default() },
        Check { name: "sensor_coverage", ok: unplaced.is_empty() && !sensors.is_empty(), detail: if sensors.is_empty() { "no sensor is connected: plug in the sensors" } else { "a connected sensor has no saved position: redo Sensor positions" }.into() },
        Check { name: "render_geometry", ok: matches!(render_sources, Artifact::Valid(_)), detail: if known_identities { "SteamVR's Rift controller models are missing or damaged: have Steam verify SteamVR's files (its Properties, Installed Files)" } else { "press a button on each controller so setup can tell which controllers these are" }.into() },
        Check { name: "tracking_configuration", ok: loaded, detail: if saved { format!("cv1touchd hasn't loaded the saved setup: {restart}") } else { "setup isn't finished: run cv1touch setup".into() } },
    ];
    // what needs the daemon cannot be judged without it
    if second.is_none() {
        for check in checks
            .iter_mut()
            .filter(|c| !matches!(c.name, "headset" | "daemon" | "steamvr_assets"))
        {
            check.detail = format!("not checked: {DAEMON_NOT_RUNNING}");
        }
    }
    let mut blocked = BTreeMap::new();
    for stage in [
        Stage::Camera,
        Stage::Gravity,
        Stage::Render,
        Stage::Registration,
        Stage::Inputs,
    ] {
        let reason = if let Some(rift) = &rift {
            Some(rift.as_str())
        } else if second.is_none() {
            Some(DAEMON_NOT_RUNNING)
        } else if second.as_ref().is_some_and(|v| v["engine_ready"] == false) {
            Some("tracking is starting up; wait a few seconds")
        } else if recording || !normal_mode {
            Some("cv1touchd is busy with a tracking log or another calibration")
        } else if !fresh {
            Some(wake)
        } else if stage != Stage::Inputs && !streaming {
            Some("a sensor isn't sending video")
        } else if matches!(stage, Stage::Gravity | Stage::Registration)
            && second.as_ref().is_none_or(|v| v["mode"] != "calibrated")
        {
            Some("finish Sensor positions first")
        } else if matches!(stage, Stage::Render | Stage::Registration) && !runtime_ok {
            Some("SteamVR or cv1touch's SteamVR driver is missing")
        } else {
            None
        };
        if let Some(reason) = reason {
            blocked.insert(stage, reason.into());
        }
    }
    let recordings = checkpoint
        .recordings
        .values()
        .flatten()
        .chain(checkpoint.completed.values().flat_map(|b| &b.recordings))
        .filter(|p| p.is_file())
        .cloned()
        .collect::<BTreeSet<_>>();
    Inspection {
        snapshot: Snapshot {
            camera,
            registration,
            render,
            render_sources,
            inputs,
            recordings,
            blocked,
        },
        checks,
        unplaced,
        identities: identities.filter(|_| known_identities),
        generation: second.as_ref().and_then(|v| v["generation"].as_u64()),
        sensors: sensors
            .iter()
            .map(|s| status::sensor_identity(&shm::serial_str(s)))
            .collect(),
        engine_ready: second.as_ref().and_then(|v| v["engine_ready"].as_bool()),
        moved: second.as_ref().map(moved_sensors).unwrap_or_default(),
    }
}

/// Whether every sensor reported by the daemon delivered usable video between two status reads.
/// Uses raw/decoded video counters (matching `doctor`) so sensors stay green while controllers
/// sleep and tracker frame consumption is gated; falls back to legacy counters on older daemons.
fn sensors_streaming(first: Option<&Value>, second: Option<&Value>) -> bool {
    let Some((a, b)) = first.zip(second) else {
        return false;
    };
    if a["generation"].as_u64().is_none()
        || a["generation"] != b["generation"]
        || a["mode"] != b["mode"]
        || a["engine_ready"] == false
        || b["engine_ready"] == false
    {
        return false;
    }
    let (Ok(old), Ok(new)) = (
        status::sensors_from_status(a),
        status::sensors_from_status(b),
    ) else {
        return false;
    };
    if new.is_empty() || old.len() != new.len() {
        return false;
    }
    let old_video = status::board_frame_counters(a);
    let new_video = status::board_frame_counters(b);
    new.iter().all(|sensor| {
        let serial = status::sensor_identity(&shm::serial_str(sensor));
        old_video
            .get(&serial)
            .zip(new_video.get(&serial))
            .is_some_and(|(&prev, &curr)| curr.advanced_from(prev))
    })
}

/// How to wake the controllers: press a button on each, and while one has never been heard from
/// (`hands[].flags` without the calibrated flag), pair it when pressing does nothing.
fn wake_advice(status: Option<&Value>) -> &'static str {
    let never_heard = status
        .and_then(|v| v["hands"].as_array())
        .is_some_and(|hands| {
            hands.iter().any(|h| {
                h["flags"]
                    .as_u64()
                    .is_some_and(|f| f & u64::from(cv1touch::hand::FLAG_CALIBRATED) == 0)
            })
        });
    if never_heard {
        "press a button on each controller; if pressing a button does nothing, pair the controllers: open Pair controllers… (or run cv1touch pair)"
    } else {
        "press a button on each controller"
    }
}

fn daemon_start_advice() -> &'static str {
    if cfg!(windows) {
        "The daemon isn't running: open cv1touch from the Start menu and choose Start daemon; if it still fails, choose Save report"
    } else {
        "cv1touchd isn't running: start it with systemctl --user start cv1touchd"
    }
}

/// What is wrong with the SteamVR installation or cv1touch's driver files, and the fix; `None`
/// when both are in place. `runtime_ok`: SteamVR's OpenVR library and Touch profile are there.
fn steamvr_problem(runtime: &Path, runtime_ok: bool) -> Option<String> {
    if !runtime_ok && !steamvr::steamvr_present(runtime) {
        Some(steamvr::steamvr_not_found(runtime, steamvr::REINSTALL))
    } else if !runtime_ok {
        Some("SteamVR's files are incomplete: have Steam verify SteamVR's files (its Properties, Installed Files)".into())
    } else if steamvr::driver_assets().is_err() {
        Some(if cfg!(windows) {
            "cv1touch's SteamVR driver files are missing: run the cv1touch installer again"
        } else {
            "cv1touch's SteamVR driver files are missing: run python3 scripts/install.py again in the folder you installed cv1touch from"
        }.into())
    } else {
        None
    }
}

fn reports(inspection: &Inspection, checkpoint: &Checkpoint) -> Vec<setup::StageReport> {
    let mut reports = setup::plan(&inspection.snapshot, checkpoint);
    if !inspection.unplaced.is_empty() && matches!(inspection.snapshot.camera, Artifact::Valid(_)) {
        reports[0].state = if inspection.snapshot.blocked.contains_key(&Stage::Camera) {
            State::Blocked
        } else {
            State::Stale
        };
        // a live blocker stays first, as `setup::plan` puts it
        let count = inspection.unplaced.len();
        let (noun, verb) = if count == 1 {
            ("sensor", "needs")
        } else {
            ("sensors", "need")
        };
        let unplaced = format!("{count} connected {noun} {verb} placement");
        reports[0].reason = match inspection.snapshot.blocked.get(&Stage::Camera) {
            Some(blocker) => format!("{blocker}; {unplaced}"),
            None => unplaced,
        };
        for report in reports
            .iter_mut()
            .filter(|r| matches!(r.stage, Stage::Gravity | Stage::Registration))
        {
            report.state = State::Blocked;
            report.reason = "place connected sensors before completing setup".into();
        }
    }
    reports
}

/// Whether setup is complete, the stages, and `setup --check --json`'s report.
fn report_json(
    inspection: &Inspection,
    checkpoint: &Checkpoint,
) -> (bool, Vec<setup::StageReport>, serde_json::Value) {
    let stages = reports(inspection, checkpoint);
    let ready =
        stages.iter().all(|r| r.state == State::Ready) && inspection.checks.iter().all(|c| c.ok);
    let json = serde_json::json!({"ready": ready, "checks": inspection.checks, "stages": stages, "note": "A stage done earlier is not measured again: check tracking in SteamVR. Setup never pairs or resets controllers."});
    (ready, stages, json)
}

/// `setup --check --json`'s report, or why there is none.
pub(super) fn check_json() -> Result<serde_json::Value, String> {
    let checkpoint = setup::load(&journal_path())
        .map_err(|e| journal_error(&journal_path(), &e))?
        .unwrap_or_default();
    Ok(report_json(&inspect(&checkpoint), &checkpoint).2)
}

fn print_report(inspection: &Inspection, checkpoint: &Checkpoint, json: bool) -> bool {
    let (ready, stages, report) = report_json(inspection, checkpoint);
    if json {
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
    } else {
        let g = glyphs();
        let views = check_views(inspection);
        println!("{}", ui::checks(&views, inspection.sensors.len(), &g));
        if !ui::daemon_down(&views) {
            println!("\n{}", ui::checklist(&stages, &g));
        }
    }
    ready
}

/// Reads one of the `allowed` answers at `prompt`, saying `hint` after anything else.
fn choice(prompt: &str, allowed: &[&str], hint: &str) -> Result<String, String> {
    // not flushed: a stray Enter here only advances to a step that itself waits for a deliberate
    // start (go_signal, input_gate and the recordings discard typed-ahead input)
    human_action(prompt);
    io::stdout().flush().map_err(|e| e.to_string())?;
    loop {
        if interrupted() {
            return Err("setup interrupted; completed steps are kept".into());
        }
        match next_line(Duration::from_millis(100)) {
            Line::Closed => {
                return Err("setup requires an interactive terminal; input closed".into())
            }
            Line::Typed(line) => {
                let answer = line.trim().to_ascii_lowercase();
                if allowed.contains(&answer.as_str()) {
                    return Ok(answer);
                }
                human_action(hint);
            }
            Line::NotYet => {}
        }
    }
}

/// A stage's log: solver and fit output goes here instead of the terminal, and a failure points
/// at it.
struct StageLog {
    path: PathBuf,
    /// Output going to the log, while `quiet` runs.
    to_log: RefCell<Option<console::OutputRedirect>>,
}

impl StageLog {
    fn new(stage: Stage) -> StageLog {
        StageLog {
            path: absolute(&state_dir().join(format!("setup-{stage:?}-{}.log", shm::now_ns()))),
            to_log: RefCell::new(None),
        }
    }

    fn redirect(&self) -> Option<console::OutputRedirect> {
        let log = platform::fs::append_private(&self.path).ok()?;
        console::redirect_output(&log).ok()
    }

    /// Runs `f` (which must not prompt) with stdout and stderr appended to the log; both are
    /// restored afterwards, also if the log cannot be opened (then `f` prints as usual).
    fn quiet<T>(&self, f: impl FnOnce() -> T) -> T {
        *self.to_log.borrow_mut() = self.redirect();
        let out = f();
        self.to_log.borrow_mut().take();
        out
    }

    /// Prints `line` on the terminal, also from within `quiet`.
    fn say(&self, line: &str) {
        if events::on() {
            return events::status(line);
        }
        let quiet = self.to_log.borrow_mut().take().is_some();
        let _ = writeln!(io::stdout(), "{line}");
        if quiet {
            *self.to_log.borrow_mut() = self.redirect();
        }
    }

    /// The last error the stage reported, for the one-line failure.
    fn last_error(&self) -> Option<String> {
        let text = std::fs::read_to_string(&self.path).ok()?;
        text.lines()
            .rev()
            .find_map(|l| l.strip_prefix("cv1touch: "))
            .map(str::to_owned)
    }

    fn failure(&self, fallback: &str) -> String {
        let error = self.last_error().unwrap_or_else(|| fallback.to_owned());
        if self.path.is_file() {
            format!("{error} (details: {})", self.path.display())
        } else {
            error
        }
    }
}

/// `send` without echoing the daemon's reply; 0 on "ok".
fn send_quiet(line: &str) -> i32 {
    match daemon_request(line, Duration::from_secs(5)) {
        Ok(reply) if !reply.starts_with("err") => 0,
        Ok(reply) => {
            eprintln!("cv1touch: {line}: {reply}");
            1
        }
        Err(e) => {
            eprintln!("cv1touch: cannot reach cv1touchd: {e}");
            1
        }
    }
}

fn glyphs() -> ui::Glyphs {
    ui::Glyphs::for_terminal(std::env::var("TERM").is_ok_and(|t| t == "dumb"))
}

fn check_views(inspection: &Inspection) -> Vec<ui::CheckView<'_>> {
    inspection
        .checks
        .iter()
        .map(|c| ui::CheckView {
            name: c.name,
            ok: c.ok,
            detail: &c.detail,
        })
        .collect()
}

/// The file a stage installs, parsed, for its result line.
fn installed(stage: Stage) -> Option<serde_json::Value> {
    let path = match stage {
        Stage::Camera | Stage::Gravity => file::default_path(),
        Stage::Render => cv1touch::align::render_path(),
        Stage::Registration => cv1touch::align::registration_path(),
        Stage::Inputs => input_calibration::default_path(),
    };
    serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()
}

/// Asks at a prompt for one of the `offered` answers.
fn ask(prompt: &str, offered: &[ui::Answer]) -> Result<ui::Answer, String> {
    let keys: Vec<&str> = offered.iter().flat_map(|a| a.words()).copied().collect();
    let line = choice(prompt, &keys, &ui::hint(&keys))?;
    ui::answer(&line, offered).ok_or_else(|| "unrecognized answer".to_string())
}

const START_OR_QUIT: &[ui::Answer] = &[ui::Answer::Start, ui::Answer::Quit];

fn persist(checkpoint: &Checkpoint) -> Result<(), String> {
    setup::save(&journal_path(), checkpoint).map_err(|e| format!("setup journal: {e}"))
}

fn capture_path(stage: Stage, checkpoint: &mut Checkpoint) -> Result<PathBuf, String> {
    let rec = absolute(&state_dir().join(format!("setup-{stage:?}-{}.rec", shm::now_ns())));
    // Remember the planned path BEFORE opening the recorder so interruptions keep it discoverable.
    checkpoint.recordings.insert(stage, vec![rec.clone()]);
    persist(checkpoint)?;
    Ok(rec)
}

/// A fresh press of A on the right controller: released in one fresh sample, pressed in a newer
/// one. While the controller is asleep or stale it is not known to be released, so the press
/// that wakes it, or one held from before, starts nothing.
struct PressA {
    last_ns: u64,
    released: bool,
}

impl PressA {
    fn new() -> PressA {
        PressA {
            last_ns: 0,
            released: false,
        }
    }

    fn pressed(&mut self, raw: &RawInputs, now_ns: u64) -> bool {
        let s = &raw.hands[HAND_RIGHT];
        let fresh = s.connected
            && s.received_host_ns != 0
            && now_ns
                .checked_sub(s.received_host_ns)
                .is_some_and(|age| age <= FRESH_INPUT_NS);
        if !fresh {
            self.released = false;
            return false;
        }
        if s.received_host_ns <= self.last_ns {
            return false;
        }
        self.last_ns = s.received_host_ns;
        let down = s.buttons.is_some_and(|b| b & cv1touch::hand::BTN_A != 0);
        let edge = down && self.released;
        self.released = !down;
        edge
    }
}

/// Shows `prompt` and waits for A on the right controller or Enter; q at the terminal stops.
fn go_signal(prompt: &str) -> Result<(), String> {
    discard_typed_ahead();
    if events::on() {
        events::prompt("start", prompt.trim(), &["go", "quit"], true);
    } else {
        human_action(prompt);
    }
    let mut a = PressA::new();
    loop {
        if interrupted() {
            return Err("interrupted; nothing was logged".into());
        }
        match next_line(Duration::from_millis(20)) {
            Line::Closed => {
                return Err("setup requires an interactive terminal; input closed".into())
            }
            Line::Typed(line) => match start_line(&line) {
                Some(true) => return Ok(()),
                Some(false) => return Err("stopped; nothing was logged".into()),
                None => println!("  (Enter or A starts, q quits)"),
            },
            Line::NotYet => {}
        }
        if raw_inputs().is_ok_and(|raw| a.pressed(&raw, shm::now_ns())) {
            return Ok(());
        }
    }
}

/// A timed step: a cue, a countdown on one line, two cues at the end.
fn timed_window(seconds: u64) -> Result<(), String> {
    cue(1);
    let start = Instant::now();
    let end = start + Duration::from_secs(seconds);
    loop {
        if interrupted() {
            println!();
            return Err("interrupted; your previous calibration is unchanged".into());
        }
        let left = end.saturating_duration_since(Instant::now());
        if left.is_zero() {
            break;
        }
        if events::on() {
            let elapsed = Some(start.elapsed().as_secs_f64());
            events::progress("capture", elapsed, Some(seconds as f64), "", Value::Null);
        } else {
            print!("\r  {:>3} s ", left.as_secs() + 1);
            let _ = io::stdout().flush();
        }
        thread::sleep(Duration::from_millis(200));
    }
    if !events::on() {
        print!("\r        \r");
        let _ = io::stdout().flush();
    }
    cue(2);
    Ok(())
}

const START: &str = "Press A on the right controller (or Enter) to start.";
const START_EVENTS: &str = "Press A on the right controller, or click Start capture when ready.";

fn timed_capture_prompt(stage: Stage, events_mode: bool) -> String {
    if events_mode {
        return START_EVENTS.to_string();
    }
    match stage {
        Stage::Render => format!("{RENDER_WAKE}\n{START}"),
        Stage::Gravity => format!("{GRAVITY_MOTION}\n{START}"),
        _ => format!("{CAMERA_MOTION}\n{START}"),
    }
}

fn headset_start_prompt(quick: bool, events_mode: bool) -> &'static str {
    if !events_mode {
        return instructions(Stage::Registration, quick);
    }
    if quick {
        "Put on the headset and press A on the right controller to start the 10-second countdown. During it, hold both controllers firmly against the headset."
    } else {
        "Put on the headset and press A on the right controller to start the 10-second countdown. During it, press both controllers firmly against the headset's sides."
    }
}

const CAMERA_MOTION: &str = "This works out where each of your Rift sensors is in the room. The sensors find their places by\nwatching the lights in the controllers' rings, and moments when two sensors see a controller at\nonce matter most. For 60 seconds, until the double beep, slowly wave both controllers around\nthe whole play area: high and low, close to each sensor and far from it, turning your wrists so\nthe rings face every way.";

const GRAVITY_MOTION: &str = "This finds which way is down, so the floor in VR is level. For 30 seconds, until the double beep,\nwave both controllers around the play area, turning your wrists so the rings face every way where\nthe sensors can see them.";

const RENDER_WAKE: &str = "This lines up the controller you see in VR with the real one: each controller reports where its\nlights are, and the guide moves SteamVR's 3D model to match. Nothing to aim or hold: just keep\nboth controllers awake (move them a little now and then) for 5 seconds, until the double beep.";

fn timed_capture(stage: Stage, checkpoint: &mut Checkpoint) -> Result<PathBuf, String> {
    let rec = capture_path(stage, checkpoint)?;
    let mut guard = start_recording(&rec, false)?;
    let seconds = match stage {
        Stage::Render => 5,
        Stage::Gravity => 30,
        _ => 60,
    };
    let result =
        go_signal(&timed_capture_prompt(stage, events::on())).and_then(|()| timed_window(seconds));
    let stopped =
        daemon_request(&guard.command, RECORD_STOP_TIMEOUT).map_err(|error| error.to_string());
    let stopped_ok = stopped
        .as_ref()
        .is_ok_and(|reply| reply.starts_with("ok stopped "));
    if stopped_ok {
        guard.armed = false;
    }
    result?;
    if !stopped_ok {
        return Err(format!(
            "logging did not stop cleanly; retrying cleanup: {}",
            stopped.unwrap_or_else(|error| error)
        ));
    }
    Ok(rec)
}

struct RestoreCamera(bool);
impl Drop for RestoreCamera {
    fn drop(&mut self) {
        if self.0 {
            restore_mode(&file::default_path());
        }
    }
}

fn verify_capture(inspection: &Inspection) -> Result<(), String> {
    if interrupted() {
        return Err("setup interrupted; your previous calibration is unchanged".into());
    }
    let ids = inspection
        .identities
        .as_ref()
        .ok_or("controller identities unavailable")?;
    let raw = raw_inputs()?;
    input_identities_match(&raw, ids)?;
    PairedInputPhase::new([0, 0]).observe(&raw, ids, shm::now_ns())?;
    let status = read_status()
        .map_err(|error| error.to_string())?
        .ok_or("cv1touchd stopped responding after logging; check it is running and try again")?;
    if inspection.generation.is_none() || status["generation"].as_u64() != inspection.generation {
        return Err(
            "cv1touchd restarted during logging; your previous calibration is unchanged".into(),
        );
    }
    if status["recording"] != false {
        return Err(if events::on() {
            "another tracking log is still running; wait for it to finish or stop it, then try again"
        } else {
            "another tracking log is still running; stop it (cv1touch record stop) and try again"
        }
        .into());
    }
    if let Artifact::Valid(before) = &inspection.snapshot.camera {
        let now = setup::fingerprint(&file::default_path()).map_err(|e| e.to_string())?;
        if &now != before {
            return Err(
                "the sensor calibration changed during logging; your previous calibration is unchanged"
                    .into(),
            );
        }
    }
    Ok(())
}

fn verify_fitted_dependencies(
    stage: Stage,
    before: &Inspection,
    after: &Inspection,
) -> Result<(), String> {
    if after.generation != before.generation || after.identities != before.identities {
        return Err("cv1touchd restarted or a different controller connected meanwhile; your previous calibration is unchanged".into());
    }
    if stage == Stage::Render && after.snapshot.render_sources != before.snapshot.render_sources {
        return Err("SteamVR's controller model files changed meanwhile; try again".into());
    }
    if stage == Stage::Registration && after.snapshot.camera != before.snapshot.camera {
        return Err("the sensor calibration changed meanwhile; try again".into());
    }
    Ok(())
}

// Calibration load acknowledges the requested mode before the engine reopens.
// Require two samples in the applied mode: counters reset during reopen, so compare the
// new stream with itself rather than requiring it to exceed pre-reload counters.
#[cfg(test)]
fn wait_reload_with(
    before: &Inspection,
    expected_mode: &str,
    timeout: Duration,
    sample: impl FnMut() -> Result<(Option<serde_json::Value>, Option<RawInputs>, u64), String>,
    elapsed: impl FnMut() -> Duration,
    pause: impl FnMut(),
) -> Result<(), String> {
    wait_reload_inner(
        before,
        expected_mode,
        timeout,
        sample,
        elapsed,
        pause,
        || {},
    )
}

fn wait_reload_inner(
    before: &Inspection,
    expected_mode: &str,
    timeout: Duration,
    mut sample: impl FnMut() -> Result<(Option<serde_json::Value>, Option<RawInputs>, u64), String>,
    mut elapsed: impl FnMut() -> Duration,
    mut pause: impl FnMut(),
    mut on_waiting_for_controllers: impl FnMut(),
) -> Result<(), String> {
    let generation = before
        .generation
        .ok_or("daemon generation unavailable before reload")?;
    let ids = before
        .identities
        .as_ref()
        .ok_or("controller identities unavailable before reload")?;
    if before.sensors.is_empty() {
        return Err("connected sensor set unavailable before reload".into());
    }
    let mut previous: Option<BTreeMap<String, u32>> = None;
    while elapsed() < timeout {
        let (status, raw, now_ns) = sample()?;
        if elapsed() >= timeout {
            break;
        }
        if status
            .as_ref()
            .and_then(|v| v["generation"].as_u64())
            .is_some_and(|g| g != generation)
        {
            return Err("cv1touchd restarted unexpectedly; try again".into());
        }
        if status
            .as_ref()
            .is_some_and(|v| v["engine_ready"].as_bool().is_none())
        {
            return Err(
                "this cv1touchd is older than cv1touch; install both from the same build".into(),
            );
        }
        if let Some(raw) = &raw {
            for (hand, expected) in raw.hands.iter().zip(ids) {
                let known = hand.identity.len() == 32
                    && hand
                        .identity
                        .bytes()
                        .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b));
                if known && &hand.identity != expected {
                    return Err(
                        "a different controller connected meanwhile; use the same two controllers and try again"
                            .into(),
                    );
                }
            }
        }
        let fresh = raw.as_ref().is_some_and(|raw| {
            input_identities_match(raw, ids).is_ok()
                && PairedInputPhase::new([0, 0])
                    .observe(raw, ids, now_ns)
                    .is_ok()
        });
        let sensors = status
            .as_ref()
            .filter(|v| {
                v["generation"].as_u64() == Some(generation)
                    && v["mode"] == expected_mode
                    && v["engine_ready"] == true
                    && v["recording"] == false
            })
            .and_then(|v| status::sensors_from_status(v).ok());
        let current = sensors
            .filter(|sensors| {
                !sensors.is_empty()
                    && (expected_mode != "calibrated"
                        || sensors.iter().all(|sensor| sensor.placed != 0))
                    && sensors
                        .iter()
                        .map(|s| status::sensor_identity(&shm::serial_str(s)))
                        .collect::<BTreeSet<_>>()
                        == before.sensors
                    && sensors.len() == before.sensors.len()
            })
            .map(|sensors| {
                sensors
                    .into_iter()
                    .map(|sensor| {
                        (
                            status::sensor_identity(&shm::serial_str(&sensor)),
                            sensor.frames,
                        )
                    })
                    .collect::<BTreeMap<_, _>>()
            });
        if let Some(current) = current {
            let advancing = previous.as_ref().is_some_and(|old| {
                current
                    .iter()
                    .all(|(serial, frames)| old.get(serial).is_some_and(|prior| frames > prior))
            });
            if advancing {
                if fresh {
                    return Ok(());
                }
                on_waiting_for_controllers();
            }
            previous = Some(current);
        } else {
            previous = None;
        }
        pause();
    }
    Err("tracking did not come back after restarting (a sensor not sending images, or a controller asleep); wake both controllers, check the sensors' USB cables and try again".into())
}

fn wait_reload(before: &Inspection, expected_mode: &str) -> Result<(), String> {
    say("Restarting tracking; keep the controllers awake.");
    let start = std::time::Instant::now();
    let mut ticker = events::Ticker::new(Duration::from_secs(1));
    let mut wake_noted = false;
    wait_reload_inner(
        before,
        expected_mode,
        Duration::from_secs(30),
        || {
            if interrupted() {
                return Err("setup interrupted; this step was not saved".into());
            }
            let status = match read_status() {
                Err(error) if error.kind() == io::ErrorKind::InvalidInput => {
                    return Err(error.to_string())
                }
                result => result.ok().flatten(),
            };
            let raw = raw_inputs().ok();
            if interrupted() {
                return Err("setup interrupted; this step was not saved".into());
            }
            Ok((status, raw, shm::now_ns()))
        },
        || start.elapsed(),
        || {
            if ticker.due() {
                let elapsed = Some(start.elapsed().as_secs_f64());
                events::progress("reload", elapsed, Some(30.0), "", Value::Null);
            }
            thread::sleep(Duration::from_millis(100))
        },
        || {
            if !wake_noted {
                say("Sensors are back; press a button on each controller to wake them.");
                wake_noted = true;
            }
        },
    )
}

/// A line the terminal shows plainly, or with `setup --events` a status event.
fn say(line: &str) {
    if events::on() {
        events::status(line);
    } else {
        println!("{line}");
    }
}

/// A wait for a controller button alone: a line at the terminal; with `setup --events` a prompt
/// only `quit` answers besides the button.
fn button_prompt(id: &str, message: &str) {
    if events::on() {
        events::prompt(id, message.trim(), &["quit"], true);
    } else {
        human_action(message);
    }
}

/// A fit or solve has started; it shows nothing at the terminal.
fn solving(detail: &str) {
    events::progress("solve", None, None, detail, Value::Null);
}

/// Input older than this is stale: the controller stopped sending (asleep, or out of range).
const FRESH_INPUT_NS: u64 = 500_000_000;

struct ButtonEdges {
    last_ns: [u64; 2],
    released: [u32; 2],
    armed_after_ns: u64,
    /// Preparation: per hand, whether its newest sample was asleep or stale.
    waiting: [bool; 2],
    /// Preparation: a controller dropped out since the last press check; both hands re-arm.
    rearm: bool,
}
impl ButtonEdges {
    fn new(armed_after_ns: u64) -> Self {
        Self {
            last_ns: [0; 2],
            released: [0; 2],
            armed_after_ns,
            waiting: [false; 2],
            rearm: false,
        }
    }
    /// Before the countdown, a controller that falls asleep (or goes stale) is waited for: None
    /// until both are fresh again, and then both hands need a fresh release and press, so a wake,
    /// held or queued press starts nothing. A changed controller, missing button support and a
    /// zero, future or backward timestamp still fail at once, and a fresh B on the right
    /// controller cancels even while the left one sleeps.
    fn observe_preparation(
        &mut self,
        raw: &RawInputs,
        ids: &[String; 2],
        now_ns: u64,
    ) -> Result<Option<[u32; 2]>, String> {
        input_identities_match(raw, ids)?;
        for (hand, sample) in raw.hands.iter().enumerate() {
            let buttons = sample
                .buttons
                .ok_or("this cv1touchd is older than cv1touch; install both from the same build")?;
            if sample.received_host_ns == 0 || sample.received_host_ns > now_ns {
                return Err(
                    "controller input has an invalid timestamp; headset alignment not started"
                        .into(),
                );
            }
            if sample.received_host_ns < self.last_ns[hand] {
                return Err(
                    "controller input timestamp moved backward; headset alignment canceled".into(),
                );
            }
            self.waiting[hand] =
                !sample.connected || now_ns - sample.received_host_ns > FRESH_INPUT_NS;
            if hand == HAND_RIGHT && !self.waiting[hand] && buttons & cv1touch::hand::BTN_B != 0 {
                return Err(
                    "headset alignment canceled with B on the right controller; no logging started"
                        .into(),
                );
            }
        }
        if self.waiting.contains(&true) {
            for (last, sample) in self.last_ns.iter_mut().zip(&raw.hands) {
                *last = (*last).max(sample.received_host_ns);
            }
            self.rearm = true;
            return Ok(None);
        }
        if std::mem::take(&mut self.rearm) {
            self.released = [0; 2];
        }
        self.observe(raw, ids, now_ns).map(Some)
    }
    fn observe(
        &mut self,
        raw: &RawInputs,
        ids: &[String; 2],
        now_ns: u64,
    ) -> Result<[u32; 2], String> {
        input_identities_match(raw, ids)?;
        let mut edges = [0; 2];
        for (hand, sample) in raw.hands.iter().enumerate() {
            let buttons = sample
                .buttons
                .ok_or("this cv1touchd is older than cv1touch; install both from the same build")?;
            if !sample.connected
                || sample.received_host_ns == 0
                || now_ns
                    .checked_sub(sample.received_host_ns)
                    .is_none_or(|age| age > FRESH_INPUT_NS)
            {
                return Err("a controller stopped responding (asleep or out of range); your previous calibration is unchanged".into());
            }
            if sample.received_host_ns < self.last_ns[hand] {
                return Err(
                    "controller input timestamp moved backward; headset alignment canceled".into(),
                );
            }
            if sample.received_host_ns == self.last_ns[hand] {
                continue;
            }
            self.last_ns[hand] = sample.received_host_ns;
            if sample.received_host_ns <= self.armed_after_ns {
                continue;
            }
            edges[hand] = buttons & self.released[hand];
            self.released[hand] = !buttons;
        }
        Ok(edges)
    }
}

const REGISTRATION_PREPARATION: &str =
    "Headset alignment: this lines up the controllers' tracking with the headset's, so in VR the
controllers appear exactly where your hands are. You'll wear the headset and hold both
controllers against it while you turn around and move your head, for about a minute.
Read all of this now: you won't see this screen with the headset on.
  1. Put on the headset (SteamVR running).
  2. Press A on the right controller with your thumb. You'll feel a 10-second countdown via
     controller haptic pulses, one a second. Nothing is logged yet.
  3. During the countdown, press the real controllers firmly against the outside of the
     headset: the left controller against the left side, the right controller against the
     right side. Keep your hands off the controllers' rings and the headset's tracking sensors.
     From the end of the countdown until the end, the controllers must not slide or twist on
     the headset: if one does, the calibration fails and you start this step again.
  4. Two quick pulses: logging starts. Slowly turn your whole body around on the spot:
     two full circles to your left, then two to your right, 5 to 10 seconds per circle.
     Keep turning until you feel a single pulse.
  5. Then look up and down, and tilt your head toward each shoulder, as far as is comfortable,
     a few times each, until you feel one long pulse: done. Take off the headset.
If you feel three quick pulses instead, logging stopped early (a controller slid on the
headset, you pressed B, or something else went wrong): take off the headset and read this
screen. To cancel at any time, take a controller off the headset and press B on the right
controller. What you see in the headset during this step doesn't matter.";

const QUICK_PREPARATION: &str =
    "Quick headset alignment: this lines up the controllers' tracking with the headset's again, so
in VR the controllers appear exactly where your hands are. You'll wear the headset and hold both
controllers against it while you move your head, for about 15 seconds.
Read all of this now: you won't see this screen with the headset on.
  1. Put on the headset (SteamVR running).
  2. Press A on the right controller with your thumb. You'll feel a 10-second countdown via
     controller haptic pulses, one a second. Nothing is logged yet.
  3. During the countdown, press the real controllers firmly against the outside of the
     headset, anywhere on it: one on each side is easiest. Keep your hands off the controllers'
     rings and the headset's sensors. From the end of the countdown until the end, the
     controllers must not slide or twist on the headset: if one does, the calibration fails
     and you start this step again.
  4. Two quick pulses: logging starts. Look down and up, tilt your head toward each shoulder,
     then look over your left shoulder and over your right shoulder (turn your body too if
     that is easier), as far as is comfortable, until you feel one long pulse: done. Take off
     the headset. Going on longer does no harm. If no long pulse comes, look further down and
     up and tilt your head further.
If you feel three quick pulses instead, logging stopped early (a controller slid on the
headset, you pressed B, or something else went wrong): take off the headset and read this
screen. If the result is refused, the next try is the full alignment, about a minute long.
To cancel at any time, take a controller off the headset and press B on the right controller.
What you see in the headset during this step doesn't matter.";

/// The controllers' raw inputs, with the daemon, its camera world and sensor placement checked
/// unchanged since `before`; the samples themselves are not judged here.
fn registration_context(before: &Inspection) -> Result<RawInputs, String> {
    if interrupted() {
        return Err("interrupted; your previous calibration is unchanged".into());
    }
    let reply = daemon_request("inputs", Duration::from_millis(500)).map_err(|e| e.to_string())?;
    let raw = parse_raw_inputs(&reply)?;
    let reply = daemon_request("status", Duration::from_millis(500)).map_err(|e| e.to_string())?;
    let status: serde_json::Value = serde_json::from_str(
        reply
            .strip_prefix("ok ")
            .ok_or("cannot reach cv1touchd; check it is running")?,
    )
    .map_err(|e| e.to_string())?;
    if before.generation.is_none() || status["generation"].as_u64() != before.generation {
        return Err("cv1touchd restarted; your previous calibration is unchanged".into());
    }
    let sensors = status::sensors_from_status(&status)?;
    if status["mode"] != "calibrated"
        || status["engine_ready"] == false
        || sensors.len() != before.sensors.len()
        || sensors.iter().any(|sensor| sensor.placed == 0)
        || sensors
            .iter()
            .map(|s| status::sensor_identity(&shm::serial_str(s)))
            .collect::<BTreeSet<_>>()
            != before.sensors
    {
        return Err(
            "the sensors or their calibration changed; your previous calibration is unchanged"
                .into(),
        );
    }
    if before.snapshot.camera
        != Artifact::Valid(setup::fingerprint(&file::default_path()).map_err(|e| e.to_string())?)
    {
        return Err(
            "the sensor calibration changed; your previous calibration is unchanged".into(),
        );
    }
    Ok(raw)
}

/// `registration_context` with both controllers required awake and fresh, as the countdown and
/// the recording need them.
fn registration_inputs(before: &Inspection) -> Result<RawInputs, String> {
    let raw = registration_context(before)?;
    let identities = before
        .identities
        .as_ref()
        .ok_or("controller identities unavailable")?;
    PairedInputPhase::new([0, 0]).observe(&raw, identities, shm::now_ns())?;
    if raw.hands.iter().any(|hand| hand.buttons.is_none()) {
        return Err(
            "this cv1touchd is older than cv1touch; install both from the same build".into(),
        );
    }
    if raw.hands[HAND_RIGHT]
        .buttons
        .is_some_and(|buttons| buttons & cv1touch::hand::BTN_B != 0)
    {
        return Err("canceled with B; your previous calibration is unchanged".into());
    }
    Ok(raw)
}

fn registration_haptic(
    hand: usize,
    duration: f32,
    frequency: f32,
    amplitude: f32,
) -> Result<(), String> {
    let command = format!(
        "haptic {} {duration} {frequency} {amplitude}",
        ["left", "right"][hand]
    );
    let reply = daemon_request(&command, Duration::from_millis(500)).map_err(|e| {
        format!("a haptic pulse could not be sent ({e}); check both controllers are awake")
    })?;
    if reply.trim() != "ok" {
        return Err(format!(
            "a haptic pulse was refused ({reply}); check both controllers are awake"
        ));
    }
    Ok(())
}

/// Waits up to 300 s, before the countdown, for a fresh release and press of `button` on `hand`
/// (`name` in prompts). A controller that falls asleep meanwhile is waited for, with one line when
/// it drops out and one when it is back; anything else wrong fails at once.
fn wait_preparation_press(
    before: &Inspection,
    hand: usize,
    button: u32,
    name: &str,
) -> Result<(), String> {
    let start = Instant::now();
    let mut edges = ButtonEdges::new(shm::now_ns());
    let ids = before
        .identities
        .as_ref()
        .ok_or("controller identities unavailable")?;
    let mut shown = [false; 2];
    while start.elapsed() < Duration::from_secs(300) {
        let raw = registration_context(before)?;
        let edge = edges.observe_preparation(&raw, ids, shm::now_ns())?;
        if let Some(line) = readiness_change(shown, edges.waiting, name) {
            human_action(&line);
        }
        shown = edges.waiting;
        if edge.is_some_and(|edges| edges[hand] & button != 0) {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(20));
    }
    Err("no button press within 5 minutes; nothing was logged".into())
}

/// The line to show when the controllers' readiness changes: which one fell asleep, or, once
/// both are back, the press still awaited. None while nothing changed.
fn readiness_change(shown: [bool; 2], waiting: [bool; 2], name: &str) -> Option<String> {
    let names = ["left", "right"];
    if let Some(hand) = (0..2).find(|&h| waiting[h] && !shown[h]) {
        // never "any button": B on the right controller cancels
        return Some(format!(
            "  The {} controller is asleep: press {} or its trigger to wake it.",
            names[hand],
            ["X", "A"][hand]
        ));
    }
    (shown.contains(&true) && !waiting.contains(&true))
        .then(|| format!("  Both awake. Press {name}."))
}

fn confirm_registration_controls_with(
    mut press: impl FnMut(usize, u32, &str) -> Result<(), String>,
    mut buzz: impl FnMut(usize) -> Result<(), String>,
) -> Result<(), String> {
    for (hand, button, name, key) in [
        (
            HAND_LEFT,
            cv1touch::hand::BTN_X,
            "X on the left controller",
            "X",
        ),
        (
            HAND_RIGHT,
            cv1touch::hand::BTN_A,
            "A on the right controller",
            "A",
        ),
    ] {
        button_prompt("button_check", &format!("  Press {name}."));
        press(hand, button, name)?;
        buzz(hand)?;
        button_prompt(
            "button_check",
            &format!("  Felt the pulse? Press {key} again."),
        );
        press(hand, button, name)?;
    }
    Ok(())
}

/// The countdown's line on screen, `remaining` seconds before the recording starts.
fn countdown_line(remaining: usize) -> String {
    format!("\r  logging starts in {remaining:>2} s ")
}

fn registration_countdown_with(
    mut tick: impl FnMut(usize) -> Result<(), String>,
    mut second: impl FnMut() -> Result<(), String>,
) -> Result<(), String> {
    let result = (|| {
        for remaining in (1..=10).rev() {
            if events::on() {
                let elapsed = Some((10 - remaining) as f64);
                let metrics = serde_json::json!({ "remaining_s": remaining });
                events::progress("countdown", elapsed, Some(10.0), "", metrics);
            } else {
                print!("{}", countdown_line(remaining));
                let _ = io::stdout().flush();
            }
            tick(HAND_LEFT)?;
            tick(HAND_RIGHT)?;
            second()?;
        }
        Ok(())
    })();
    if result.is_err() {
        // end the countdown line before the error
        println!();
    }
    result
}

fn registration_countdown(before: &Inspection) -> Result<(), String> {
    let ids = before
        .identities
        .as_ref()
        .ok_or("controller identities unavailable")?;
    let mut edges = ButtonEdges::new(shm::now_ns());
    registration_countdown_with(
        |hand| registration_haptic(hand, 0.08, 80., 0.35),
        || {
            let start = Instant::now();
            while start.elapsed() < Duration::from_secs(1) {
                let raw = registration_inputs(before)?;
                edges.observe(&raw, ids, shm::now_ns())?;
                thread::sleep(Duration::from_millis(20));
            }
            Ok(())
        },
    )
}

/// Whether the headset alignment watches for a controller slipping: `setup --no-slip-check`, or
/// the answer to a slip, turns it off for the rest of the guide.
pub(super) static SLIP_CHECK: AtomicBool = AtomicBool::new(true);
/// Set when the last headset alignment stopped because a controller slipped.
static SLIPPED: AtomicBool = AtomicBool::new(false);
/// `setup --redo headset --quick`: the short headset alignment, until a fit of it is refused.
pub(super) static QUICK: AtomicBool = AtomicBool::new(false);
/// `setup --events`: the guide for a program to show (`events`).
pub(super) static EVENTS: AtomicBool = AtomicBool::new(false);

/// `pulses` buzzes of `seconds` in both controllers, 0.1 s apart.
fn registration_buzz(
    pulses: u32,
    seconds: f32,
    frequency: f32,
    amplitude: f32,
) -> Result<(), String> {
    for pulse in 0..pulses {
        if pulse > 0 {
            thread::sleep(Duration::from_secs_f32(seconds + 0.1));
        }
        for hand in [HAND_LEFT, HAND_RIGHT] {
            registration_haptic(hand, seconds, frequency, amplitude)?;
        }
    }
    Ok(())
}

/// The headset recording: stops by itself once the person has turned, nodded and tilted enough
/// (a long buzz), or with three quick buzzes when a controller moves on the headset (with the slip
/// check), B cancels, or anything else goes wrong.
struct RegistrationFeedback<'a> {
    before: &'a Inspection,
    edges: ButtonEdges,
    capture: HeadsetCapture,
    /// What ended the recording early, in the person's words.
    error: Option<String>,
}

impl<'a> RegistrationFeedback<'a> {
    fn new(before: &'a Inspection, slip_check: bool, quick: bool) -> Self {
        Self {
            before,
            edges: ButtonEdges::new(shm::now_ns()),
            capture: HeadsetCapture::new(slip_check, quick),
            error: None,
        }
    }

    /// Keeps the first error, and tells the person wearing the headset at once: three quick
    /// buzzes, whatever went wrong.
    fn noted<T>(&mut self, result: Result<T, String>) -> Result<T, String> {
        if let Err(error) = &result {
            if self.error.is_none() {
                self.error = Some(error.clone());
                // the error says what matters; a buzz that fails too adds nothing
                let _ = registration_buzz(3, 0.1, 160., 0.8);
            }
        }
        result
    }

    fn check(&mut self) -> Result<bool, String> {
        let raw = registration_inputs(self.before)?;
        let ids = self
            .before
            .identities
            .as_ref()
            .ok_or("controller identities unavailable")?;
        // the controllers stay awake and their samples keep moving forward
        self.edges.observe(&raw, ids, shm::now_ns())?;
        match self.capture.cue() {
            Cue::Slipped(hand, deg) => Err(format!(
                "the {} controller slid on the headset (it turned {deg:.0}°); your previous calibration is unchanged",
                ["left", "right"][hand]
            )),
            Cue::Turned => registration_buzz(1, 0.25, 160., 0.65).map(|()| false),
            Cue::Done => Ok(true),
            Cue::Recording => Ok(false),
        }
    }
}

impl CaptureFeedback for RegistrationFeedback<'_> {
    fn before_start(&mut self) -> Result<(), String> {
        let result = registration_inputs(self.before).and_then(|raw| {
            let ids = self
                .before
                .identities
                .as_ref()
                .ok_or("controller identities unavailable")?;
            self.edges.observe(&raw, ids, shm::now_ns()).map(|_| ())
        });
        self.noted(result)
    }
    fn started(&mut self) -> Result<(), String> {
        let result = registration_buzz(2, 0.15, 160., 0.65);
        self.noted(result)
    }
    fn pose(&mut self, frame: &PoseFrame) {
        self.capture.push(frame.t_ns, frame.hmd, frame.touch);
    }
    fn poll(&mut self) -> Result<bool, String> {
        let result = self.check();
        self.noted(result)
    }
    fn timed_out(&mut self) -> Result<(), String> {
        // a quick alignment that ran out of time needs the full one's longer movements
        let result = Err(refused(
            Stage::Registration,
            timeout_reason(&self.capture.progress()),
        ));
        self.noted(result)
    }
    fn metrics(&self) -> Value {
        serde_json::to_value(self.capture.progress()).unwrap_or_default()
    }
    fn stopped(&mut self) -> Result<(), String> {
        // a recording stopped by an error has had its three buzzes
        if self.error.is_some() {
            return Ok(());
        }
        let result = registration_buzz(1, 0.7, 80., 0.45);
        self.noted(result)
    }
}

fn verify_registration_preparation(before: &Inspection, after: &Inspection) -> Result<(), String> {
    if before.generation.is_none() || before.identities.is_none() {
        return Err("headset alignment requires known daemon and controller identities".into());
    }
    verify_fitted_dependencies(Stage::Registration, before, after)?;
    if let Some(reason) = after.snapshot.blocked.get(&Stage::Registration) {
        return Err(format!(
            "headset alignment is not ready: {reason}; no logging started"
        ));
    }
    if !matches!(after.snapshot.camera, Artifact::Valid(_))
        || !after.unplaced.is_empty()
        || after.sensors != before.sensors
    {
        return Err("the sensors changed meanwhile (one connected, disconnected or recalibrated); nothing was logged".into());
    }
    Ok(())
}

fn registration_capture_after_preparation<T>(
    checkpoint: &mut Checkpoint,
    prepare: impl FnOnce() -> Result<(), String>,
    countdown: impl FnOnce() -> Result<(), String>,
    verify: impl FnOnce(&Checkpoint) -> Result<(), String>,
    capture: impl FnOnce(&mut Checkpoint) -> Result<T, String>,
) -> Result<T, String> {
    prepare()?;
    countdown()?;
    verify(checkpoint)?;
    capture(checkpoint)
}

/// Why a headset capture ran out of time, from how far it got.
fn timeout_reason(progress: &Progress) -> String {
    let need = progress.nod_needed_deg;
    let both_ways =
        |range: Option<(f64, f64)>| range.is_some_and(|(lo, hi)| lo <= -need && hi >= need);
    let why = if progress.pairs == 0 {
        "SteamVR never tracked the headset".to_string()
    } else if progress.turn_left_deg < progress.needed_deg
        || progress.turn_right_deg < progress.needed_deg
    {
        format!(
            "you turned {:.0}° to the left and {:.0}° to the right, but each needs {:.0}°",
            progress.turn_left_deg, progress.turn_right_deg, progress.needed_deg
        )
    } else if !both_ways(progress.pitch_deg) || !both_ways(progress.roll_deg) {
        format!("you didn't look up and down and tilt your head toward each shoulder far enough: each needs {need:.0}° from level")
    } else if progress.seconds < MIN_CAPTURE_NS as f64 * 1e-9 {
        format!(
            "the headset was tracked for only {:.0} of the {:.0} seconds needed",
            progress.seconds,
            MIN_CAPTURE_NS as f64 * 1e-9
        )
    } else {
        "the head movements weren't varied enough, or a controller kept shifting on the headset"
            .to_string()
    };
    format!("headset alignment ran out of time: {why}; your previous calibration is unchanged")
}

/// Whether SteamVR runs and tracks a headset now; `Ok(true)` when the headset is tracked by
/// base stations. Polled for up to a second, since a pose can drop out for a moment.
fn headset_ready() -> Result<bool, String> {
    let client = vr::Client::connect();
    let mut verdict = Err(String::new());
    for _ in 0..10 {
        let client = match client.as_ref() {
            Ok(client) => client,
            Err(error) => return headset_tracking(Err(error), |_| false),
        };
        let poses = client.raw_poses();
        let devices = client.devices();
        verdict = headset_tracking(Ok(&devices), |i| {
            poses.get(i as usize).is_some_and(Option::is_some)
        });
        if verdict.is_ok() {
            break;
        }
        thread::sleep(Duration::from_millis(100));
    }
    verdict
}

/// `devices`: SteamVR's devices, or why it could not be reached (`vr::Client::connect`);
/// `tracked`: whether the device with this index has a valid pose.
fn headset_tracking(
    devices: Result<&[vr::Device], &String>,
    tracked: impl Fn(u32) -> bool,
) -> Result<bool, String> {
    let devices = match devices {
        Ok(devices) => devices,
        Err(error) if error.starts_with("SteamVR is not running") => {
            return Err("SteamVR isn't running: start SteamVR, check it shows the headset, then start headset alignment again; nothing was logged".into());
        }
        Err(error) => {
            return Err(format!(
                "cannot connect to SteamVR ({error}); nothing was logged"
            ));
        }
    };
    let Some(hmd) = devices.iter().find(|d| d.class == vr::CLASS_HMD) else {
        return Err("SteamVR doesn't show a headset: connect the headset and check SteamVR shows it, then start headset alignment again; nothing was logged".into());
    };
    if !tracked(hmd.index) {
        return Err("SteamVR isn't tracking the headset: wake it (move it, or cover the sensor between its lenses) where its tracking can see it, check SteamVR shows it as tracked, then start headset alignment again; nothing was logged".into());
    }
    // a headset SteamVR tracks without base stations (Rift S, Quest) has none to measure
    Ok(hmd.tracking_system == "lighthouse")
}

/// The error for a fit that was refused; after a quick headset alignment, the next try is the
/// full one, which moves the head further and longer.
fn refused(stage: Stage, failure: String) -> String {
    if stage == Stage::Registration && QUICK.swap(false, Ordering::Relaxed) {
        format!("{failure}; the next try is the full headset alignment, about a minute")
    } else {
        failure
    }
}

fn run_stage(
    stage: Stage,
    inspection: &Inspection,
    checkpoint: &mut Checkpoint,
) -> Result<(), String> {
    if matches!(stage, Stage::Camera | Stage::Gravity) && inspection.engine_ready.is_none() {
        return Err(
            "this cv1touchd is older than cv1touch; install both from the same build (nothing was logged)".into(),
        );
    }
    // refuse now, before the headset goes on and before its saved result is set aside, rather
    // than after the countdown
    let lighthouse = if stage == Stage::Registration {
        headset_ready()?
    } else {
        true
    };
    // earlier attempts' files, before this one adds its own
    prune_now();
    let old = checkpoint.clone();
    let preserve = stage == Stage::Camera
        && !inspection.unplaced.is_empty()
        && matches!(inspection.snapshot.camera, Artifact::Valid(_));
    setup::begin_stage(stage, checkpoint);
    persist(checkpoint)?;
    let mut recordings = Vec::new();
    let mut accepted_camera_sha256 = None;
    // the hash of the headset alignment carried into a new sensor calibration
    let mut registration_carried = None;
    let log = StageLog::new(stage);
    let code = match stage {
        Stage::Camera if preserve => {
            say("New sensors join the existing ones; keep those where they are.");
            let rec = timed_capture(stage, checkpoint)?;
            recordings.push(rec.clone());
            verify_capture(inspection)?;
            solving("Placing the new sensors");
            for serial in &inspection.unplaced {
                if log.quiet(|| calibrate_place(serial, &rec, &file::default_path(), true)) != 0 {
                    return Err(log.failure("the new sensors could not be placed; your previous calibration is unchanged"));
                }
            }
            log.quiet(|| restore_mode(&file::default_path()))
        }
        Stage::Camera => {
            let mut restore = RestoreCamera(true);
            if log.quiet(|| send_quiet("calibration capture")) != 0 {
                return Err("cv1touchd did not switch to sensor calibration; try again".into());
            }
            wait_reload(inspection, "capture")?;
            // a headset alignment done against the calibration about to be replaced
            let then = setup::plan(&inspection.snapshot, &old)
                .iter()
                .any(|r| r.stage == Stage::Registration && r.state == State::Ready)
                .then(|| file::load(&file::default_path()).ok())
                .flatten();
            let rec = timed_capture(stage, checkpoint)?;
            recordings.push(rec.clone());
            verify_capture(inspection)?;
            solving("Working out where the sensors are");
            let solved =
                match log.quiet(|| calibrate_solve_saved(&rec, &file::default_path(), false)) {
                    Ok(fingerprint) => {
                        accepted_camera_sha256 = Some(fingerprint);
                        0
                    }
                    Err(code) => code,
                };
            let restored = log.quiet(|| restore_mode(&file::default_path()));
            if restored == 0 {
                restore.0 = false;
            }
            if solved != 0 || restored != 0 {
                solved.max(restored)
            } else if let Some(then) = then.filter(|_| {
                // only the alignment and calibration this was judged on, unchanged meanwhile
                let unchanged = |path: &Path, expected: Option<&str>| {
                    expected.is_some() && setup::fingerprint(path).ok().as_deref() == expected
                };
                let registration = match &inspection.snapshot.registration {
                    Artifact::Valid(hash) => Some(hash.as_str()),
                    _ => None,
                };
                unchanged(&align::registration_path(), registration)
                    && unchanged(&file::default_path(), accepted_camera_sha256.as_deref())
            }) {
                // the sensors stay where they are mounted: carry the alignment into the new
                // world frame instead of asking for it again
                log.quiet(|| {
                    match carry_registration_file(
                        &then,
                        &file::default_path(),
                        &align::registration_path(),
                    ) {
                        Ok(Some(written)) => {
                            // without the reload only the alignment is left to redo
                            if send_quiet("alignment reload") == 0 {
                                registration_carried = Some(written);
                            } else {
                                println!("cv1touchd did not reload the carried headset alignment");
                            }
                            0
                        }
                        Ok(None) => 0,
                        Err(error) => {
                            println!("headset alignment not carried: {error}");
                            0
                        }
                    }
                })
            } else {
                0
            }
        }
        Stage::Gravity => {
            let rec = timed_capture(stage, checkpoint)?;
            recordings.push(rec.clone());
            verify_capture(inspection)?;
            solving("Working out which way is down");
            let compensate = setup::plan(&inspection.snapshot, &old)
                .iter()
                .any(|r| r.stage == Stage::Registration && r.state == State::Ready);
            log.quiet(|| {
                let code = calibrate_gravity_with(&rec, &file::default_path(), true, compensate);
                if code == 0 && restore_mode(&file::default_path()) == 0 {
                    send_quiet("alignment reload")
                } else {
                    1
                }
            })
        }
        Stage::Render => {
            let rec = timed_capture(stage, checkpoint)?;
            recordings.push(rec.clone());
            verify_capture(inspection)?;
            solving("Fitting the controller model");
            log.quiet(|| fit_render(Some(&rec)))
        }
        Stage::Registration => {
            let quick = QUICK.load(Ordering::Relaxed);
            // the station this recording will measure, as SteamVR's log names it now
            let reg = align::load_registration(&align::registration_path()).ok();
            let mut steamvr = steamvr_log::Watch::new(&steamvr_log::server_log());
            let reference = reg.as_ref().map_or("", |r| r.reference.as_str());
            let tracked = steamvr.poll().is_ok() && !steamvr.bases.tracking_unknown(reference);
            let tracked_from = tracked
                .then(|| steamvr.bases.last_of_headset(reference))
                .flatten();
            say(&ui::headset_base_plan(
                tracked_from,
                reg.as_ref(),
                lighthouse,
            ));
            let (rec, base) = registration_capture_after_preparation(
                checkpoint,
                || {
                    // the recording reads the controllers' poses: fail now, not after the countdown
                    touch_reader()?;
                    human_action("Button and pulse check: with the headset on you'll press A and go by haptic pulses, so first\nmake sure both work. To cancel later, take a controller off the headset and press B on the right controller.");
                    confirm_registration_controls_with(
                        |hand, button, name| wait_preparation_press(inspection, hand, button, name),
                        |hand| registration_haptic(hand, 0.12, 80., 0.35),
                    )?;
                    button_prompt("headset_start", headset_start_prompt(quick, events::on()));
                    wait_preparation_press(
                        inspection,
                        HAND_RIGHT,
                        cv1touch::hand::BTN_A,
                        "A on the right controller",
                    )
                },
                || registration_countdown(inspection),
                |checkpoint| {
                    let current = inspect(checkpoint);
                    if interrupted() {
                        return Err("setup interrupted; nothing was logged".into());
                    }
                    verify_registration_preparation(inspection, &current)
                },
                |checkpoint| {
                    if interrupted() {
                        return Err("setup interrupted; nothing was logged".into());
                    }
                    let rec = capture_path(stage, checkpoint)?;
                    let base = rec.with_extension("");
                    checkpoint
                        .recordings
                        .entry(stage)
                        .or_default()
                        .push(base.with_extension("truth.json"));
                    persist(checkpoint)?;
                    if interrupted() {
                        return Err("setup interrupted; nothing was logged".into());
                    }
                    if !events::on() {
                        print!("\r                            \r");
                    }
                    let mut feedback = RegistrationFeedback::new(
                        inspection,
                        SLIP_CHECK.load(Ordering::Relaxed),
                        quick,
                    );
                    let captured = capture_free_named_with_feedback(
                        if quick { 60 } else { 150 },
                        if quick {
                            "Logging: look down and up, tilt your head, then look over each shoulder, until the long pulse. To cancel, take a controller off the headset and press B."
                        } else {
                            "Logging: two circles left, two right; after the single pulse, look up and down and tilt your head until the long pulse. To cancel, take a controller off the headset and press B."
                        },
                        false,
                        Some(&base),
                        Some(&mut feedback),
                    );
                    SLIPPED.store(feedback.capture.slipped(), Ordering::Relaxed);
                    captured.map_err(|code| {
                        feedback.error.take().unwrap_or_else(|| {
                            format!(
                                "logging failed ({code}); your previous calibration is unchanged"
                            )
                        })
                    })?;
                    Ok((rec, base))
                },
            )?;
            recordings.push(rec);
            recordings.push(base.with_extension("truth.json"));
            verify_capture(inspection)?;
            solving("Aligning controllers with the headset");
            let writer = Writer {
                stage: if quick { "quick" } else { "full" },
                say: &|line| log.say(line),
            };
            let code = log.quiet(|| {
                register_from_capture_with(&base, true, Some("hmd"), true, false, None, &writer)
            });
            if code != 0 {
                code
            } else {
                let reg = align::load_registration(&align::registration_path());
                if let Some(reg) = reg.as_ref().ok().filter(|_| lighthouse) {
                    let layouts = align::load_layouts(&align::layouts_path()).of(reg.universe_id);
                    say(&ui::station_summary(reg, &reg.station_map(&layouts)));
                    let enabled = cv1touch::settings::load(&cv1touch::settings::default_path())
                        .map_or(true, |s| s.pin_base_station);
                    let keys = steamvr::pin_keys(&steamvr::vrsettings_path());
                    if let Some(plan) = ui::pin_plan(reg, keys, enabled) {
                        say(&plan);
                    }
                }
                log.quiet(|| send_quiet("alignment reload"))
            }
        }
        // its own errors say what went wrong (a controller asleep, travel too short)
        Stage::Inputs => calibrate_inputs_result(None, false, true).map(|()| 0)?,
    };
    if interrupted() {
        return Err("interrupted; your previous calibration is unchanged".into());
    }
    if code != 0 {
        return Err(refused(
            stage,
            log.failure("the calibration failed; your previous calibration is unchanged"),
        ));
    }
    if matches!(stage, Stage::Camera | Stage::Gravity) {
        wait_reload(inspection, "calibrated")?;
    }
    let mut next = inspect(checkpoint);
    verify_fitted_dependencies(stage, inspection, &next)?;
    for path in &recordings {
        if path.is_file() {
            next.snapshot.recordings.insert(path.clone());
        }
    }
    if preserve || stage == Stage::Gravity {
        let mut carried = old.clone();
        setup::preserve_camera_update(
            &inspection.snapshot,
            &next.snapshot,
            &mut carried,
            stage == Stage::Gravity,
        )?;
        carried.recordings = checkpoint.recordings.clone();
        *checkpoint = carried;
    }
    if interrupted() {
        return Err("setup interrupted; this step was not saved".into());
    }
    if stage == Stage::Camera && !preserve {
        let accepted = accepted_camera_sha256
            .as_deref()
            .ok_or("the new sensor calibration could not be read back; try again")?;
        setup::record_full_camera_success(&next.snapshot, checkpoint, accepted, recordings)?;
        if registration_carried
            .is_some_and(|written| next.snapshot.registration == Artifact::Valid(written))
            && setup::carry_registration(&inspection.snapshot, &next.snapshot, &old, checkpoint)?
        {
            say("Your headset alignment still fits the sensors, so it is kept.");
        }
    } else {
        setup::record_success(stage, &next.snapshot, checkpoint, recordings)?;
    }
    persist(checkpoint)
}

/// Offers a finished `stage` again (redo, or keep): pending outranks a result that still
/// validates, as for the buttons stage. In memory only: the journal is written when the stage
/// starts or is kept, so quitting at its prompt changes nothing on disk.
fn offer_again(stage: Stage, checkpoint: &mut Checkpoint) {
    checkpoint.completed.remove(&stage);
    checkpoint.pending.insert(stage);
}

/// What the idle check says while a recording runs. The daemon's status does not say which client
/// started it: a `record start` capture runs until `record stop`, while another cv1touch command's
/// capture ends by itself and a `record stop` would cut it short.
const RECORDING_RUNNING: &str = "a tracking log is running: if you started it with cv1touch record start, stop it with cv1touch record stop; if setup, calibrate, eval-capture or register is logging, wait for it to finish";

/// Refuses an unaddressable endpoint or an older running daemon before preparation, with the
/// line to print. A daemon that is not running or is busy is for the guide's own checks to
/// explain and retry, and every capture looks again before it starts.
fn preflight() -> Result<(), String> {
    let status = match status_json() {
        Err(error) if error.kind() == io::ErrorKind::InvalidInput => {
            return Err(cannot_reach(&control::socket_path(), &error));
        }
        result => result.ok().flatten(),
    };
    if let Some(Err(error)) = status.map(|s| recording_capability(&s, cfg!(windows))) {
        return Err(format!("cv1touch: {error}"));
    }
    Ok(())
}

/// Whether a stage's result saved earlier may be kept as it is instead of redone.
fn can_keep(report: &setup::StageReport, inspection: &Inspection) -> bool {
    matches!(report.state, State::Unknown | State::Stale)
        && inspection.unplaced.is_empty()
        && report.stage != Stage::Inputs
}

/// What a stage asks of the person, as the guide shows it before the stage's first prompt.
fn instructions(stage: Stage, quick: bool) -> &'static str {
    match stage {
        Stage::Camera => CAMERA_MOTION,
        Stage::Gravity => GRAVITY_MOTION,
        Stage::Render => RENDER_WAKE,
        Stage::Registration if quick => QUICK_PREPARATION,
        Stage::Registration => REGISTRATION_PREPARATION,
        Stage::Inputs => INPUTS_GUIDE,
    }
}

/// What the event guide does to the system, so that a test can stand in for it.
trait Rig {
    fn inspect(&mut self, checkpoint: &Checkpoint) -> Inspection;
    /// Runs a stage; `quick`: the short headset alignment, which a refused fit turns off.
    fn run(
        &mut self,
        stage: Stage,
        quick: &mut bool,
        inspection: &Inspection,
        checkpoint: &mut Checkpoint,
    ) -> Result<(), String>;
    /// Whether the last headset alignment stopped because a controller slipped.
    fn slipped(&mut self) -> bool;
    /// Stops watching for a slip, for the rest of the guide.
    fn unwatch(&mut self);
    fn persist(&mut self, checkpoint: &Checkpoint) -> Result<(), String>;
    /// The file a stage installs, parsed.
    fn installed(&mut self, stage: Stage) -> Option<Value>;
}

struct Live;

impl Rig for Live {
    fn inspect(&mut self, checkpoint: &Checkpoint) -> Inspection {
        inspect(checkpoint)
    }
    fn run(
        &mut self,
        stage: Stage,
        quick: &mut bool,
        inspection: &Inspection,
        checkpoint: &mut Checkpoint,
    ) -> Result<(), String> {
        QUICK.store(*quick, Ordering::Relaxed);
        let result = run_stage(stage, inspection, checkpoint);
        *quick = QUICK.load(Ordering::Relaxed);
        result
    }
    fn slipped(&mut self) -> bool {
        SLIPPED.swap(false, Ordering::Relaxed)
    }
    fn unwatch(&mut self) {
        SLIP_CHECK.store(false, Ordering::Relaxed);
    }
    fn persist(&mut self, checkpoint: &Checkpoint) -> Result<(), String> {
        persist(checkpoint)
    }
    fn installed(&mut self, stage: Stage) -> Option<Value> {
        installed(stage)
    }
}

/// The `state` event: the checks and stages as `setup --check --json` reports them, with what
/// the window needs to offer each stage. Whether setup is complete, too.
fn state_event(inspection: &Inspection, checkpoint: &Checkpoint) -> (bool, Value) {
    let (ready, reports, report) = report_json(inspection, checkpoint);
    let views = check_views(inspection);
    let checks_pass = ui::checks_pass(&views);
    let stages: Vec<Value> = reports
        .iter()
        .map(|r| {
            serde_json::json!({
                "id": events::stage_id(r.stage),
                "title": ui::stage_name(r.stage),
                "state": r.state,
                "summary": ui::state_words(r),
                "reason": r.reason,
                "minutes": ui::stage_minutes(r.stage),
                "can_run": checks_pass
                    && r.state != State::Blocked
                    && !inspection.snapshot.blocked.contains_key(&r.stage),
                "can_keep": can_keep(r, inspection),
                "quick_available": r.stage == Stage::Registration,
            })
        })
        .collect();
    let next = reports
        .iter()
        .find(|r| r.state != State::Ready)
        .map(|r| events::stage_id(r.stage));
    let (left_out, settling) = &inspection.moved;
    let event = serde_json::json!({
        "event": "state",
        "ready": ready,
        "checks": report["checks"],
        "stages": stages,
        "next": next,
        "sensors": inspection.sensors.len(),
        "daemon_running": !ui::daemon_down(&views),
        "moved": {"left_out": left_out, "settling": settling},
    });
    (ready, event)
}

/// Waits at prompt `id` for a command `accept` takes; None once the guide is told to stop or its
/// input ends.
fn wait_command(
    id: &str,
    message: &str,
    choices: &[&str],
    accept: impl Fn(events::Command) -> bool,
) -> Option<events::Command> {
    events::prompt(id, message, choices, false);
    loop {
        if interrupted() {
            return None;
        }
        if let Line::Typed(line) = next_line(Duration::from_millis(100)) {
            match events::parse(&line) {
                Ok(command) if accept(command) => return Some(command),
                Ok(_) => events::rejected(
                    &line,
                    &format!("not at this prompt: {}", choices.join(", ")),
                ),
                Err(error) => events::rejected(&line, &error),
            }
        }
    }
}

/// Why a stage cannot start now, as the guide says it; None when it can.
fn not_ready(stage: Stage, inspection: &Inspection, checkpoint: &Checkpoint) -> Option<String> {
    let views = check_views(inspection);
    if let Some(check) = ui::first_failure(&views) {
        return Some(check.detail.to_string());
    }
    let report = reports(inspection, checkpoint)
        .into_iter()
        .find(|r| r.stage == stage)?;
    if report.state == State::Blocked {
        return Some(ui::waiting_for(&report).to_string());
    }
    inspection.snapshot.blocked.get(&stage).cloned()
}

/// `setup --events`: the guide's stages, run on command. Each starts after the same checks as at
/// the terminal, and a stage asked for with `--redo` runs first and ends the guide, as there.
/// Whether setup is complete when the guide ends.
fn drive_events(
    rig: &mut impl Rig,
    checkpoint: &mut Checkpoint,
    redo: Option<Stage>,
) -> Result<bool, String> {
    let mut next = redo.map(|stage| (stage, QUICK.load(Ordering::Relaxed)));
    loop {
        let inspection = rig.inspect(checkpoint);
        let (ready, state) = state_event(&inspection, checkpoint);
        events::emit(state);
        if interrupted() {
            return Ok(ready);
        }
        let (stage, quick) = match next.take() {
            Some(run) => run,
            None if redo.is_some() => return Ok(ready),
            None => {
                let menu = wait_command(
                    "menu",
                    "Choose a stage.",
                    &["go", "run", "keep", "recheck", "quit"],
                    |c| {
                        matches!(
                            c,
                            events::Command::Go
                                | events::Command::Run(..)
                                | events::Command::Keep(_)
                                | events::Command::Recheck
                        )
                    },
                );
                match menu {
                    None => return Ok(ready),
                    Some(events::Command::Go) => {
                        let first = reports(&inspection, checkpoint)
                            .into_iter()
                            .find(|r| r.state != State::Ready);
                        match first {
                            Some(r) => (r.stage, false),
                            None => {
                                events::rejected("go", "every stage is done");
                                continue;
                            }
                        }
                    }
                    Some(events::Command::Run(stage, quick)) => (stage, quick),
                    Some(events::Command::Keep(stage)) => {
                        let report = reports(&inspection, checkpoint)
                            .into_iter()
                            .find(|r| r.stage == stage);
                        if report.is_some_and(|r| can_keep(&r, &inspection)) {
                            setup::adopt(stage, &inspection.snapshot, checkpoint)?;
                            rig.persist(checkpoint)?;
                            events::emit(serde_json::json!({"event": "stage_done",
                                "stage": events::stage_id(stage), "summary": "kept"}));
                        } else {
                            events::rejected(
                                &format!("keep {}", events::stage_id(stage)),
                                "only a result saved earlier and not verified, or one an earlier step changed, can be kept",
                            );
                        }
                        continue;
                    }
                    Some(_) => continue,
                }
            }
        };
        let mut quick = quick && stage == Stage::Registration;
        let id = events::stage_id(stage);
        let current = rig.inspect(checkpoint);
        let result = match not_ready(stage, &current, checkpoint) {
            Some(reason) => Err(reason),
            None => {
                events::emit(serde_json::json!({"event": "stage_start", "stage": id,
                    "title": ui::stage_name(stage), "quick": quick,
                    "instructions": instructions(stage, quick)}));
                events::set_stage(Some(stage));
                let result = rig.run(stage, &mut quick, &current, checkpoint);
                events::set_stage(None);
                result
            }
        };
        let slipped = rig.slipped();
        match result {
            Ok(()) => {
                let summary = ui::result_summary(stage, rig.installed(stage).as_ref());
                events::emit(
                    serde_json::json!({"event": "stage_done", "stage": id, "summary": summary}),
                );
            }
            Err(error) => {
                events::emit(serde_json::json!({"event": "stage_failed", "stage": id,
                    "error": error, "slipped": slipped}));
                if interrupted() {
                    return Ok(false);
                }
                let mut choices = vec!["retry", "skip", "quit"];
                if slipped {
                    choices.insert(1, "unwatched");
                }
                let answer = wait_command(
                    "retry",
                    &format!("{} did not finish.", ui::stage_name(stage)),
                    &choices,
                    |c| {
                        matches!(c, events::Command::Retry | events::Command::Skip)
                            || (slipped && c == events::Command::Unwatched)
                    },
                );
                match answer {
                    None => return Ok(false),
                    Some(events::Command::Unwatched) => {
                        rig.unwatch();
                        next = Some((stage, quick));
                    }
                    Some(events::Command::Retry) => next = Some((stage, quick)),
                    _ => {}
                }
            }
        }
    }
}

/// `setup --events`, standard output kept for the events and the last one always `done`.
fn run_events(redo: Option<Stage>) -> i32 {
    let (out, _rest_to_stderr) = match console::reserve_stdout() {
        Ok(reserved) => reserved,
        Err(error) => {
            eprintln!("cv1touch: {error}");
            return 1;
        }
    };
    events::start(Box::new(out), Box::new(console::next_line));
    let mut ready = false;
    let result = (|| -> Result<(), String> {
        preflight().map_err(|e| e.trim_start_matches("cv1touch: ").to_string())?;
        catch_interrupts();
        std::fs::create_dir_all(state_dir()).map_err(|e| e.to_string())?;
        let _lock = control::lock_single_instance(&state_dir().join("setup.lock"))
            .map_err(|_| "another setup guide is running; finish it first".to_string())?;
        let _prune = PruneOnExit;
        let mut checkpoint = setup::load(&journal_path())
            .map_err(|e| journal_error(&journal_path(), &e))?
            .unwrap_or_default();
        ready = drive_events(&mut Live, &mut checkpoint, redo)?;
        Ok(())
    })();
    let mut done = serde_json::json!({"event": "done", "all_ready": ready});
    if let Err(error) = &result {
        done["error"] = error.as_str().into();
    }
    events::emit(done);
    i32::from(!(ready && result.is_ok()))
}

/// How many stage logs setup keeps.
const KEPT_LOGS: usize = 5;

/// A file setup wrote: `setup-<Stage>-<ns>.rec`, `.truth.json` or `.log`, as (stage, ns, log).
pub(super) fn setup_file(name: &str) -> Option<(&str, u64, bool)> {
    let rest = name.strip_prefix("setup-")?;
    let (stage, rest) = rest.split_once('-')?;
    let (ns, ext) = rest.split_once('.')?;
    let log = match ext {
        "log" => true,
        "rec" | "truth.json" => false,
        _ => return None,
    };
    let stages = [
        Stage::Camera,
        Stage::Gravity,
        Stage::Render,
        Stage::Registration,
        Stage::Inputs,
    ];
    let valid = stages.iter().any(|s| format!("{s:?}") == stage)
        && !ns.is_empty()
        && ns.chars().all(|c| c.is_ascii_digit());
    if !valid {
        return None;
    }
    Some((stage, ns.parse().ok()?, log))
}

/// Removes setup's older captures and logs from `dir`: each stage keeps its newest capture (the
/// recording and its truth file), the newest `KEPT_LOGS` stage logs stay, and so does everything
/// the progress file still names. Other files are never touched.
fn prune_setup_files(dir: &Path, keep: &BTreeSet<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    let keep: BTreeSet<_> = keep.iter().filter_map(|p| p.file_name()).collect();
    // (stage, ns, log, modified, path): the clock in the name restarts with the computer, so
    // age goes by the modification time first
    let files: Vec<(String, u64, bool, SystemTime, PathBuf)> = entries
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            let (stage, ns, log) = setup_file(&name)?;
            let modified = e.metadata().and_then(|m| m.modified()).ok()?;
            Some((stage.to_owned(), ns, log, modified, e.path()))
        })
        .collect();
    // each capture (a recording and its truth file share a name) by when it was last written
    let mut captures: BTreeMap<(&str, u64), SystemTime> = BTreeMap::new();
    for (stage, ns, _, modified, _) in files.iter().filter(|f| !f.2) {
        let age = captures.entry((stage, *ns)).or_insert(*modified);
        *age = (*age).max(*modified);
    }
    let mut newest_capture: BTreeMap<&str, (SystemTime, u64)> = BTreeMap::new();
    for (&(stage, ns), &modified) in &captures {
        let newest = newest_capture.entry(stage).or_insert((modified, ns));
        *newest = (*newest).max((modified, ns));
    }
    let mut logs: Vec<(SystemTime, u64)> =
        files.iter().filter(|f| f.2).map(|f| (f.3, f.1)).collect();
    logs.sort_unstable_by(|a, b| b.cmp(a));
    let kept_logs = &logs[..logs.len().min(KEPT_LOGS)];
    for (stage, ns, log, modified, path) in &files {
        let kept = if *log {
            kept_logs.contains(&(*modified, *ns))
        } else {
            newest_capture.get(stage.as_str()).map(|n| n.1) == Some(*ns)
        };
        if !kept && !path.file_name().is_some_and(|n| keep.contains(n)) {
            let _ = std::fs::remove_file(path);
        }
    }
}

/// Prunes setup's files when dropped, keeping what the saved progress file names; declared
/// after the setup lock, so it runs while the lock is still held.
struct PruneOnExit;
impl Drop for PruneOnExit {
    fn drop(&mut self) {
        prune_now();
    }
}

/// `prune_setup_files` in the state folder, keeping what the saved progress file names. Only
/// while holding the setup lock, between stages.
fn prune_now() {
    let Ok(checkpoint) = setup::load(&journal_path()) else {
        return;
    };
    let checkpoint = checkpoint.unwrap_or_default();
    let named = checkpoint
        .recordings
        .values()
        .flatten()
        .chain(checkpoint.completed.values().flat_map(|b| &b.recordings))
        .cloned()
        .collect();
    prune_setup_files(&state_dir(), &named);
}

/// An unreadable setup progress file, and what to do about it.
fn journal_error(path: &Path, error: &io::Error) -> String {
    format!(
        "setup can't read its progress file {} ({error}). Your calibration is unchanged: delete that file and run setup again",
        path.display()
    )
}

/// Why the guide ended when the person quit it.
fn stopped(checkpoint: &setup::Checkpoint) -> String {
    if checkpoint.completed.is_empty() {
        "setup stopped; no stage was done yet".into()
    } else {
        "setup stopped before finishing; completed stages are kept".into()
    }
}

pub(super) fn run(check_only: bool, json: bool, redo: Option<Stage>) -> i32 {
    if !check_only && EVENTS.load(Ordering::Relaxed) {
        return run_events(redo);
    }
    if !check_only && !io::stdin().is_terminal() {
        eprintln!("cv1touch: setup needs an interactive terminal. Use setup --check [--json] for a read-only report.");
        return 2;
    }
    if !check_only {
        if let Err(error) = preflight() {
            eprintln!("{error}");
            return 1;
        }
    }
    let mut checkpoint = match setup::load(&journal_path()) {
        Ok(value) => value.unwrap_or_default(),
        Err(error) => {
            eprintln!("cv1touch: {}", journal_error(&journal_path(), &error));
            return 1;
        }
    };
    if check_only {
        return if print_report(&inspect(&checkpoint), &checkpoint, json) {
            0
        } else {
            1
        };
    }
    catch_interrupts();
    let mut work = || -> Result<(), String> {
        std::fs::create_dir_all(state_dir()).map_err(|e| e.to_string())?;
        let _lock = control::lock_single_instance(&state_dir().join("setup.lock"))
            .map_err(|_| "another setup guide is running; finish it first".to_string())?;
        let _prune = PruneOnExit;
        checkpoint = setup::load(&journal_path())
            .map_err(|e| journal_error(&journal_path(), &e))?
            .unwrap_or_default();
        if let Some(stage) = redo {
            offer_again(stage, &mut checkpoint);
        }
        let g = glyphs();
        let mut shown_checks = String::new();
        // the stage list shows at the start and again after a failure; a finished stage is one
        // result line, then the next prompt
        let mut show_list = true;
        // a stage the person chose to try again starts without asking twice
        let mut retry = None;
        // a guide that finds nothing to do lists the stages to redo; one that did a stage, or was
        // asked for one with --redo, ends when it is done
        let mut menu = redo.is_none();
        loop {
            let inspection = inspect(&checkpoint);
            let views = check_views(&inspection);
            let check_text = ui::checks(&views, inspection.sensors.len(), &g);
            if check_text != shown_checks {
                println!("{check_text}");
                shown_checks = check_text;
            } else if !ui::checks_pass(&views) {
                println!("{}", ui::still_failing(&views, inspection.sensors.len()));
            }
            let stage_reports = reports(&inspection, &checkpoint);
            let unloaded = inspection
                .checks
                .iter()
                .find(|c| c.name == "tracking_configuration" && !c.ok);
            let show_menu = menu
                && stage_reports.iter().all(|r| r.state == State::Ready)
                && unloaded.is_none()
                && inspection.moved.0.is_empty();
            if (std::mem::take(&mut show_list) || show_menu) && !ui::daemon_down(&views) {
                let list = if show_menu {
                    ui::redo_menu(&stage_reports, &g)
                } else {
                    ui::checklist(&stage_reports, &g)
                };
                println!("\n{list}\n");
            }
            let Some(report) = stage_reports.iter().find(|r| r.state != State::Ready) else {
                if let Some(c) = unloaded {
                    println!(
                        "{} The daemon is not using the saved setup yet: {}",
                        g.fail, c.detail
                    );
                    if ask(
                        "Fix that, then press Enter to check again (q: quit).",
                        START_OR_QUIT,
                    )? == ui::Answer::Quit
                    {
                        return Err("setup is saved but the daemon has not loaded it".into());
                    }
                    continue;
                }
                // a sensor left out of tracking comes back only with this stage, as with --redo
                // sensors; one the daemon is still placing or checking settles by itself
                let (left_out, settling) = &inspection.moved;
                for line in left_out {
                    println!("{} {line}", g.fail);
                }
                for line in settling {
                    println!("{} {line}", g.later);
                }
                if !left_out.is_empty() {
                    if ask(&ui::stage_prompt(Stage::Camera, false), START_OR_QUIT)?
                        == ui::Answer::Quit
                    {
                        return Ok(());
                    }
                    offer_again(Stage::Camera, &mut checkpoint);
                    retry = Some(Stage::Camera);
                    continue;
                }
                human_action("Saved setup is complete. Check both hands in SteamVR: position, buttons and haptics.");
                if !show_menu {
                    return Ok(());
                }
                // a stage chosen here is offered as `--redo` offers it, with its own prompt
                let keys: Vec<String> = (1..=stage_reports.len()).map(|i| i.to_string()).collect();
                let mut allowed: Vec<&str> = keys.iter().map(String::as_str).collect();
                allowed.push("");
                allowed.extend(ui::Answer::Quit.words());
                let prompt = ui::redo_prompt(stage_reports.len());
                let line = choice(&prompt, &allowed, &prompt)?;
                let Some(stage) = ui::redo_choice(&line, &stage_reports) else {
                    return Ok(());
                };
                offer_again(stage, &mut checkpoint);
                continue;
            };
            if !ui::checks_pass(&views) || report.state == State::Blocked {
                if report.state == State::Blocked && !ui::daemon_down(&views) {
                    println!(
                        "{} {}: {}",
                        g.fail,
                        ui::stage_name(report.stage),
                        ui::waiting_for(report)
                    );
                }
                show_list = true;
                if ask(
                    "Fix that, then press Enter to check again (q: quit).",
                    START_OR_QUIT,
                )? == ui::Answer::Quit
                {
                    return Err(stopped(&checkpoint));
                }
                continue;
            }
            menu = false;
            let can_adopt = can_keep(report, &inspection);
            let offered: &[ui::Answer] = if can_adopt {
                &[ui::Answer::Start, ui::Answer::Keep, ui::Answer::Quit]
            } else {
                START_OR_QUIT
            };
            let answer = if retry.take() == Some(report.stage) {
                ui::Answer::Start
            } else {
                ask(&ui::stage_prompt(report.stage, can_adopt), offered)?
            };
            match answer {
                ui::Answer::Quit => return Err(stopped(&checkpoint)),
                ui::Answer::Keep => {
                    setup::adopt(report.stage, &inspection.snapshot, &mut checkpoint)?;
                    persist(&checkpoint)?;
                    println!("{} {}: kept", g.done, ui::stage_name(report.stage));
                }
                // (Unwatched is offered only after a slip, and turns the check off there)
                ui::Answer::Start | ui::Answer::Unwatched => {
                    // Recheck live prerequisites after the user has prepared the hardware.
                    let current = inspect(&checkpoint);
                    if let Some(reason) = current.snapshot.blocked.get(&report.stage) {
                        println!("{} {}: {reason}", g.fail, ui::stage_name(report.stage));
                        show_list = true;
                        continue;
                    }
                    let name = ui::stage_name(report.stage);
                    match run_stage(report.stage, &current, &mut checkpoint) {
                        Ok(()) => println!(
                            "{} {name}: {}",
                            g.done,
                            ui::result_summary(report.stage, installed(report.stage).as_ref())
                        ),
                        Err(error) => {
                            println!("{} {name}: {error}", g.fail);
                            show_list = true;
                            if interrupted() {
                                return Err("setup interrupted; completed stages are kept".into());
                            }
                            let slipped = SLIPPED.swap(false, Ordering::Relaxed);
                            let offered: &[ui::Answer] = if slipped {
                                &[ui::Answer::Start, ui::Answer::Unwatched, ui::Answer::Quit]
                            } else {
                                START_OR_QUIT
                            };
                            match ask(ui::retry_prompt(slipped), offered)? {
                                ui::Answer::Quit => {
                                    return Err(format!(
                                        "{name} not finished; completed stages are kept"
                                    ))
                                }
                                ui::Answer::Unwatched => SLIP_CHECK.store(false, Ordering::Relaxed),
                                ui::Answer::Start | ui::Answer::Keep => {}
                            }
                            retry = Some(report.stage);
                        }
                    }
                }
            }
        }
    };
    match work() {
        Ok(()) => 0,
        Err(error) => {
            eprintln!("cv1touch: {error}");
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensors_streaming_uses_video_counters_when_controllers_sleep() {
        let snap = |frames: u64, rx: u64, dec: u64| {
            serde_json::json!({
                "generation": 1,
                "mode": "calibrated",
                "engine_ready": true,
                "sensor_video_quality": true,
                "sensors": [
                    {"serial": "A", "placed": 1, "frames": frames, "fixes": [0, 0], "frames_received": rx, "video_format": "raw"},
                    {"serial": "B", "placed": 1, "frames": frames, "fixes": [0, 0], "frames_received": rx, "frames_decoded": dec, "video_format": "jpeg"},
                ]
            })
        };
        // Tracker-consumed `frames` stays flat while controllers sleep, but raw rx and jpeg dec advance.
        assert!(sensors_streaming(
            Some(&snap(2, 100, 100)),
            Some(&snap(2, 115, 115)),
        ));
        // JPEG receiving packets without decoding usable frames must still fail.
        assert!(!sensors_streaming(
            Some(&snap(2, 100, 100)),
            Some(&snap(2, 115, 100)),
        ));
        // Legacy daemon status with only `frames` still works.
        let legacy = |frames: u64| {
            serde_json::json!({
                "generation": 1,
                "mode": "calibrated",
                "sensors": [{"serial": "A", "placed": 1, "frames": frames, "fixes": [0, 0]}]
            })
        };
        assert!(sensors_streaming(Some(&legacy(10)), Some(&legacy(25))));
        assert!(!sensors_streaming(Some(&legacy(10)), Some(&legacy(10))));
    }

    /// Controllers never heard from are also told to pair; ones heard before only to wake.
    #[test]
    fn wake_advice_suggests_pairing_only_for_controllers_never_heard() {
        let flags = |a: u32, b: u32| serde_json::json!({"hands": [{"flags": a}, {"flags": b}]});
        let heard = cv1touch::hand::FLAG_CALIBRATED;
        assert_eq!(
            wake_advice(Some(&flags(heard, heard))),
            "press a button on each controller"
        );
        assert!(wake_advice(Some(&flags(heard, 0))).contains("pair the controllers"));
        assert_eq!(wake_advice(None), "press a button on each controller");
    }

    #[test]
    fn quitting_says_whether_any_stage_was_kept() {
        let mut checkpoint = Checkpoint::default();
        assert_eq!(stopped(&checkpoint), "setup stopped; no stage was done yet");
        checkpoint
            .completed
            .insert(Stage::Inputs, setup::Binding::default());
        assert_eq!(
            stopped(&checkpoint),
            "setup stopped before finishing; completed stages are kept"
        );
    }

    #[test]
    fn steamvr_check_names_the_problem_and_its_fix() {
        let root =
            std::env::temp_dir().join(format!("cv1touch-steamvr-check-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let missing = steamvr_problem(&root, false).unwrap();
        assert!(
            missing.starts_with("SteamVR was not found at "),
            "{missing}"
        );
        let tool = root.join(if cfg!(windows) {
            "bin/win64/vrpathreg.exe"
        } else {
            "bin/vrpathreg.sh"
        });
        std::fs::create_dir_all(tool.parent().unwrap()).unwrap();
        std::fs::write(&tool, "").unwrap();
        assert_eq!(
            steamvr_problem(&root, false).unwrap(),
            "SteamVR's files are incomplete: have Steam verify SteamVR's files (its Properties, Installed Files)"
        );
        std::fs::remove_dir_all(&root).unwrap();
    }
    /// Stands in for the system in `drive_events`: `inspection` is what every look finds, with
    /// a sensor calibration once Sensor positions has run, and each run takes the next of
    /// `results` ("wait for a stop": run until told to stop).
    struct FakeRig {
        inspection: fn() -> Inspection,
        results: std::collections::VecDeque<Result<(), String>>,
        runs: Vec<(Stage, bool)>,
        looks: usize,
        slipped: bool,
        unwatched: bool,
        persisted: usize,
        calibrated: bool,
    }

    impl FakeRig {
        fn new(inspection: fn() -> Inspection, results: &[Result<(), &str>]) -> FakeRig {
            FakeRig {
                inspection,
                results: results.iter().map(|r| r.map_err(str::to_owned)).collect(),
                runs: Vec::new(),
                looks: 0,
                slipped: false,
                unwatched: false,
                persisted: 0,
                calibrated: false,
            }
        }
    }

    impl Rig for FakeRig {
        fn inspect(&mut self, _: &Checkpoint) -> Inspection {
            self.looks += 1;
            assert!(self.looks < 100, "the guide never ended");
            let mut inspection = (self.inspection)();
            if self.calibrated {
                inspection.snapshot.camera = Artifact::Valid("a".repeat(64));
            }
            inspection
        }
        fn run(
            &mut self,
            stage: Stage,
            quick: &mut bool,
            _: &Inspection,
            _: &mut Checkpoint,
        ) -> Result<(), String> {
            self.runs.push((stage, *quick));
            events::status("running");
            let result = self.results.pop_front().expect("a result for every run");
            if result.as_ref().is_err_and(|e| e == "wait for a stop") {
                for _ in 0..10_000 {
                    if interrupted() {
                        return Err("setup interrupted; this step was not saved".into());
                    }
                }
                panic!("a stop never reached the stage");
            }
            self.slipped = result.as_ref().is_err_and(|e| e.contains("slid"));
            self.calibrated |= stage == Stage::Camera && result.is_ok();
            // a refused quick alignment is followed by the full one
            *quick &= result.is_ok();
            result
        }
        fn slipped(&mut self) -> bool {
            std::mem::take(&mut self.slipped)
        }
        fn unwatch(&mut self) {
            self.unwatched = true;
        }
        fn persist(&mut self, _: &Checkpoint) -> Result<(), String> {
            self.persisted += 1;
            Ok(())
        }
        fn installed(&mut self, _: Stage) -> Option<Value> {
            None
        }
    }

    /// Nothing set up yet, every check passing.
    fn fresh() -> Inspection {
        let mut inspection = saved();
        inspection.snapshot.camera = Artifact::Missing;
        inspection.snapshot.registration = Artifact::Missing;
        inspection.snapshot.render = Artifact::Missing;
        inspection.snapshot.inputs = Artifact::Missing;
        inspection
    }

    /// The events' kinds, each with the stage or prompt it names.
    fn kinds(events: &[Value]) -> Vec<String> {
        events
            .iter()
            .map(|e| {
                let name = e["event"].as_str().unwrap();
                match name {
                    "prompt" => format!("prompt {}", e["id"].as_str().unwrap()),
                    "stage_start" | "stage_done" | "stage_failed" => {
                        format!("{name} {}", e["stage"].as_str().unwrap())
                    }
                    _ => name.to_string(),
                }
            })
            .collect()
    }

    /// The event guide: every check and stage in each `state`, commands at the stage list, a
    /// blocked stage refused with its reason, a failure offered again, and the end of its input
    /// ending it.
    #[test]
    fn the_event_guide_runs_stages_on_command() {
        let sink = events::tests::scripted(&[
            "recheck",
            "dance",
            "run floor",
            "skip",
            "go",
            "run headset quick",
            "unwatched",
            "keep model",
            "retry",
        ]);
        let slid = "the left controller slid on the headset";
        let mut rig = FakeRig::new(fresh, &[Ok(()), Err(slid), Ok(())]);
        let mut checkpoint = Checkpoint::default();
        let ready = drive_events(&mut rig, &mut checkpoint, None);
        events::end();
        assert_eq!(ready, Ok(false));
        assert_eq!(
            rig.runs,
            [
                (Stage::Camera, false),
                (Stage::Registration, true),
                (Stage::Registration, false)
            ]
        );
        assert!(rig.unwatched);
        let events = sink.events();
        assert_eq!(
            kinds(&events),
            [
                "state",
                "prompt menu",
                "state",
                "prompt menu",
                "rejected",
                "stage_failed floor",
                "prompt retry",
                "state",
                "prompt menu",
                "stage_start sensors",
                "status",
                "stage_done sensors",
                "state",
                "prompt menu",
                "stage_start headset",
                "status",
                "stage_failed headset",
                "prompt retry",
                "state",
                "stage_start headset",
                "status",
                "stage_done headset",
                "state",
                "prompt menu",
                "rejected",
                "state",
                "prompt menu",
                "rejected",
            ]
        );
        let state = &events[0];
        let stages = state["stages"].as_array().unwrap();
        let ids: Vec<&str> = stages.iter().map(|s| s["id"].as_str().unwrap()).collect();
        assert_eq!(ids, ["sensors", "floor", "model", "buttons", "headset"]);
        assert_eq!(state["ready"], false);
        assert_eq!(state["next"], "sensors");
        assert_eq!(state["daemon_running"], true);
        assert_eq!(state["sensors"], 1);
        assert_eq!(stages[0]["state"], "missing");
        assert_eq!(stages[0]["title"], "Sensor positions");
        assert_eq!(stages[0]["can_run"], true);
        assert_eq!(stages[1]["state"], "blocked");
        assert_eq!(stages[1]["can_run"], false);
        assert_eq!(stages[4]["quick_available"], true);
        assert_eq!(stages[0]["quick_available"], false);
        let floor = &events[5];
        assert_eq!(floor["error"], "finish Sensor positions first");
        assert_eq!(floor["slipped"], false);
        assert_eq!(
            events[6]["choices"],
            serde_json::json!(["retry", "skip", "quit"])
        );
        let start = &events[14];
        assert_eq!(start["quick"], true);
        assert_eq!(start["title"], "Headset alignment");
        assert_eq!(start["instructions"], QUICK_PREPARATION);
        assert_eq!(events[15]["stage"], "headset", "events in a stage name it");
        assert_eq!(events[16]["error"], slid);
        assert_eq!(events[16]["slipped"], true);
        assert_eq!(
            events[17]["choices"],
            serde_json::json!(["retry", "unwatched", "skip", "quit"])
        );
        assert_eq!(events[18]["stages"][0]["state"], "unknown");
        assert_eq!(
            events[19]["quick"], false,
            "the full alignment follows a refusal"
        );
        assert_eq!(events[21]["summary"], "done");
        assert_eq!(events[24]["command"], "keep model");
        assert_eq!(events[27]["command"], "retry", "not at the stage list");
    }

    /// quit at the stage list, or abort while a stage runs, end the guide at once; a stage
    /// asked for with --redo runs first and ends it.
    #[test]
    fn the_event_guide_stops_when_told_and_ends_after_a_redo() {
        let sink = events::tests::scripted(&["quit", "go"]);
        let mut rig = FakeRig::new(fresh, &[]);
        assert_eq!(
            drive_events(&mut rig, &mut Checkpoint::default(), None),
            Ok(false)
        );
        events::end();
        assert_eq!(kinds(&sink.events()), ["state", "prompt menu"]);
        assert!(rig.runs.is_empty());

        let sink = events::tests::scripted(&["run model", "!abort", "retry"]);
        let mut rig = FakeRig::new(fresh, &[Err("wait for a stop")]);
        assert_eq!(
            drive_events(&mut rig, &mut Checkpoint::default(), None),
            Ok(false)
        );
        events::end();
        assert_eq!(
            kinds(&sink.events()),
            [
                "state",
                "prompt menu",
                "stage_start model",
                "status",
                "stage_failed model"
            ]
        );

        // never read: the guide ends after the stage
        let sink = events::tests::scripted(&["quit"]);
        let mut rig = FakeRig::new(saved, &[Ok(())]);
        let ready = drive_events(&mut rig, &mut Checkpoint::default(), Some(Stage::Inputs));
        events::end();
        assert_eq!(rig.runs, [(Stage::Inputs, false)]);
        assert_eq!(
            kinds(&sink.events()),
            [
                "state",
                "stage_start buttons",
                "status",
                "stage_done buttons",
                "state"
            ]
        );
        assert_eq!(ready, Ok(false), "a fake run records nothing");
    }

    /// A result saved earlier and not verified is kept on command, as k keeps it at a terminal.
    #[test]
    fn the_event_guide_keeps_a_saved_result() {
        let sink = events::tests::scripted(&["keep buttons", "keep sensors"]);
        let mut rig = FakeRig::new(saved, &[]);
        let mut checkpoint = Checkpoint::default();
        drive_events(&mut rig, &mut checkpoint, None).unwrap();
        events::end();
        let events = sink.events();
        assert_eq!(
            kinds(&events),
            [
                "state",
                "prompt menu",
                "rejected",
                "state",
                "prompt menu",
                "stage_done sensors",
                "state"
            ]
        );
        assert_eq!(events[0]["stages"][0]["can_keep"], true);
        assert_eq!(events[0]["stages"][3]["can_keep"], false);
        assert_eq!(events[5]["summary"], "kept");
        assert!(checkpoint.completed.contains_key(&Stage::Camera));
        assert_eq!(rig.persisted, 1);
    }

    fn saved() -> Inspection {
        let valid = || Artifact::Valid("a".repeat(64));
        Inspection {
            snapshot: Snapshot {
                camera: valid(),
                registration: valid(),
                render: valid(),
                render_sources: valid(),
                inputs: valid(),
                recordings: BTreeSet::new(),
                blocked: BTreeMap::new(),
            },
            checks: vec![],
            unplaced: vec![],
            identities: Some(["1".repeat(32), "2".repeat(32)]),
            generation: Some(1),
            sensors: BTreeSet::from(["CAMTEST".into()]),
            engine_ready: Some(true),
            moved: Default::default(),
        }
    }
    /// An unplaced sensor makes Sensor positions the next stage; what keeps it waiting stays
    /// the first thing its line says.
    #[test]
    fn an_unplaced_sensor_keeps_what_the_sensor_stage_waits_on() {
        let mut inspection = saved();
        inspection.unplaced = vec!["NEWCAM".into()];
        let checkpoint = Checkpoint::default();
        let report = &reports(&inspection, &checkpoint)[0];
        assert_eq!(
            (report.state, report.reason.as_str()),
            (State::Stale, "1 connected sensor needs placement")
        );
        inspection
            .snapshot
            .blocked
            .insert(Stage::Camera, "press a button on each controller".into());
        let report = &reports(&inspection, &checkpoint)[0];
        assert_eq!(report.state, State::Blocked);
        assert_eq!(ui::waiting_for(report), "press a button on each controller");
    }
    #[test]
    fn a_sensor_calibrated_in_another_letter_case_is_placed() {
        let sensor = |serial: &str| {
            let mut s = shm::SensorStatus::default();
            shm::set_serial(&mut s, serial);
            s
        };
        let entry = |serial: &str| file::SensorEntry {
            serial: serial.into(),
            orient_xyzw: [0.0, 0.0, 0.0, 1.0],
            pos: [0.0, 2.0, 1.0],
            rms_px: 0.3,
            observations: 100,
        };
        let calibration = file::CalibrationFile {
            format: file::FORMAT.into(),
            version: file::VERSION,
            created_unix_s: 1,
            world: "gravity".into(),
            source: "a test".into(),
            sensors: vec![entry("camtest")],
            stats: file::Stats {
                reference: "test".into(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 1,
                samples: 100,
                rejected_views: 0,
            },
        };
        let connected = [sensor("CAMTEST"), sensor("NEWCAM")];
        assert_eq!(unplaced_sensors(Some(&calibration), &connected), ["NEWCAM"]);
        assert_eq!(unplaced_sensors(None, &connected), ["CAMTEST", "NEWCAM"]);
    }

    #[test]
    fn controls_need_a_press_buzz_and_another_confirmation_press_for_each_hand() {
        let events = std::cell::RefCell::new(Vec::new());
        confirm_registration_controls_with(
            |hand, _, _| {
                events.borrow_mut().push(("press", hand));
                Ok(())
            },
            |hand| {
                events.borrow_mut().push(("buzz", hand));
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(
            *events.borrow(),
            [
                ("press", HAND_LEFT),
                ("buzz", HAND_LEFT),
                ("press", HAND_LEFT),
                ("press", HAND_RIGHT),
                ("buzz", HAND_RIGHT),
                ("press", HAND_RIGHT)
            ]
        );
    }
    #[test]
    fn countdown_ticks_both_hands_ten_times_before_capture() {
        let events = std::cell::RefCell::new(Vec::new());
        registration_capture_after_preparation(
            &mut Checkpoint::default(),
            || Ok(()),
            || {
                registration_countdown_with(
                    |hand| {
                        events.borrow_mut().push(hand);
                        Ok(())
                    },
                    || {
                        events.borrow_mut().push(2);
                        Ok(())
                    },
                )
            },
            |_| Ok(()),
            |_| {
                events.borrow_mut().push(3);
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(events.borrow().len(), 31);
        for second in events.borrow()[..30].chunks(3) {
            assert_eq!(second, [HAND_LEFT, HAND_RIGHT, 2]);
        }
        assert_eq!(events.borrow()[30], 3);
    }
    #[test]
    fn haptic_rejection_or_countdown_cancel_prevents_recording() {
        for haptic_failure in [true, false] {
            let starts = std::cell::Cell::new(0);
            let result = registration_capture_after_preparation(
                &mut Checkpoint::default(),
                || Ok(()),
                || {
                    registration_countdown_with(
                        |_| {
                            if haptic_failure {
                                Err("haptic rejected".into())
                            } else {
                                Ok(())
                            }
                        },
                        || Err("cancelled during the countdown; nothing was logged".into()),
                    )
                },
                |_| Ok(()),
                |_| {
                    starts.set(starts.get() + 1);
                    Ok(())
                },
            );
            assert!(result.is_err());
            assert_eq!(starts.get(), 0);
        }
        let presses = std::cell::Cell::new(0);
        assert!(confirm_registration_controls_with(
            |_, _, _| {
                presses.set(presses.get() + 1);
                Ok(())
            },
            |_| Err("haptic rejected".into())
        )
        .is_err());
        assert_eq!(
            presses.get(),
            1,
            "queue failure must not solicit or claim receipt confirmation"
        );
    }
    #[test]
    fn controller_start_requires_a_new_release_press_and_ignores_duplicate_reports() {
        let mut raw = reload_inputs();
        let ids = saved().identities.unwrap();
        let mut edges = ButtonEdges::new(999_999_999);
        raw.hands[1].buttons = Some(cv1touch::hand::BTN_A);
        assert_eq!(
            edges.observe(&raw, &ids, 1_000_000_010).unwrap()[1],
            0,
            "already held must not start"
        );
        raw.hands[1].buttons = Some(0);
        raw.hands[1].received_host_ns += 1;
        edges.observe(&raw, &ids, 1_000_000_010).unwrap();
        raw.hands[1].buttons = Some(cv1touch::hand::BTN_A);
        assert_eq!(
            edges.observe(&raw, &ids, 1_000_000_010).unwrap()[1],
            0,
            "same timestamp is not a new press"
        );
        raw.hands[1].received_host_ns += 1;
        assert_eq!(
            edges.observe(&raw, &ids, 1_000_000_010).unwrap()[1],
            cv1touch::hand::BTN_A
        );
        assert_eq!(edges.observe(&raw, &ids, 1_000_000_010).unwrap()[1], 0);
    }
    #[test]
    fn controller_start_rejects_missing_stale_disconnected_or_replaced_samples() {
        let ids = saved().identities.unwrap();
        let mut raw = reload_inputs();
        raw.hands[1].buttons = None;
        assert!(ButtonEdges::new(0)
            .observe(&raw, &ids, 1_000_000_010)
            .is_err());
        raw = reload_inputs();
        raw.hands[0].connected = false;
        assert!(ButtonEdges::new(0)
            .observe(&raw, &ids, 1_000_000_010)
            .is_err());
        raw = reload_inputs();
        raw.hands[0].identity = "3".repeat(32);
        assert!(ButtonEdges::new(0)
            .observe(&raw, &ids, 1_000_000_010)
            .is_err());
        raw = reload_inputs();
        assert!(ButtonEdges::new(0)
            .observe(&raw, &ids, 2_000_000_000)
            .is_err());
        raw = reload_inputs();
        let mut edges = ButtonEdges::new(0);
        edges.observe(&raw, &ids, 1_000_000_010).unwrap();
        raw.hands[0].received_host_ns -= 1;
        assert!(edges.observe(&raw, &ids, 1_000_000_010).is_err());
    }
    #[test]
    fn the_guides_messages_avoid_engineer_speak() {
        // everything after a stage's ✗ is read by someone who just wants it to work
        let source = include_str!("setup.rs");
        let code = &source[..source.find("#[cfg(test)]").unwrap()];
        for (n, line) in code.lines().enumerate() {
            let Some(quote) = line.find('"') else {
                continue;
            };
            if line.trim_start().starts_with("//") {
                continue;
            }
            for jargon in [
                "remains incomplete",
                "rerun setup",
                "retained",
                "no fit installed",
                "matching cv1touchd",
                "fitting",
                "timed out waiting",
                "stale or has",
                "load the saved sensor calibration",
                "inspect or move",
            ] {
                assert!(!line[quote..].contains(jargon), "line {}: {jargon}", n + 1);
            }
        }
    }

    /// `text` with its line breaks and indents as single spaces.
    fn one_line(text: &str) -> String {
        text.split_whitespace().collect::<Vec<_>>().join(" ")
    }

    #[test]
    fn every_timed_step_says_what_it_measures_and_when_it_ends() {
        for (text, why) in [
            (CAMERA_MOTION, "where each of your Rift sensors is"),
            (GRAVITY_MOTION, "so the floor in VR is level"),
            (
                RENDER_WAKE,
                "lines up the controller you see in VR with the real one",
            ),
            (INPUTS_GUIDE, "a full pull reads as a full pull"),
        ] {
            let text = one_line(text);
            assert!(text.contains(why), "{text}");
            assert!(text.contains("double beep"), "{text}");
        }
        for step in CalStep::ALL {
            assert!(step.guided().contains("until the double beep"), "{step:?}");
        }
    }

    #[test]
    fn headset_instructions_say_everything_before_the_headset_goes_on() {
        // once the headset is on the screen is out of sight: what to hold, when, how to move,
        // what each pulse means and why, and how it ends must all be read beforehand, in plain
        // words for someone who has never calibrated anything
        for needed in [
            "won't see this screen",
            "in VR the controllers appear exactly where your hands are",
            "real controllers",
            "the headset's tracking sensors",
            "the calibration fails",
            "10-second countdown via controller haptic pulses",
            "Nothing is logged yet",
            "Two quick pulses: logging starts",
            "two full circles to your left, then two to your right",
            "seconds per circle",
            "single pulse",
            "look up and down",
            "tilt your head toward each shoulder",
            "one long pulse: done",
            "three quick pulses",
            "To cancel at any time, take a controller off the headset and press B",
            "What you see in the headset during this step doesn't matter",
        ] {
            assert!(
                one_line(REGISTRATION_PREPARATION).contains(needed),
                "{needed}"
            );
        }
        // jargon, and asking for stillness nothing here measures
        for vague in ["fit", "settle", "grip", "still", "buzz"] {
            assert!(!REGISTRATION_PREPARATION.contains(vague), "{vague}");
        }
        assert!(!countdown_line(3).contains("still"));
        assert_eq!(countdown_line(3), "\r  logging starts in  3 s ");
        // it finishes by itself: pressing anything while holding the controllers to the
        // headset risks moving them
        assert!(!REGISTRATION_PREPARATION.contains("to finish"));
        // its cues are the controllers' haptics: buzzes; beeps are the speakers
        assert!(!REGISTRATION_PREPARATION.contains("beep"));
    }

    #[test]
    fn pruning_keeps_the_newest_capture_per_stage_and_the_newest_logs() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let mut names = vec![
            "setup-Camera-100.rec",
            "setup-Camera-300.rec",
            "setup-Registration-200.rec",
            "setup-Registration-200.truth.json",
            "setup-Registration-400.rec",
            "setup-Registration-400.truth.json",
            "eval-1.rec",
            "eval-1.truth.json",
            "setup.json",
            "setup-Camera-x1.rec",
            "setup-Manual-1.rec",
            "setup-Manual-2.rec",
            "setup-Camera-100.rec.bak",
            "register-1.json",
            "setup-Render-5.rec",
        ];
        let logs: Vec<String> = (1..=7).map(|i| format!("setup-Gravity-{i}.log")).collect();
        names.extend(logs.iter().map(String::as_str));
        // pin one modification time so the test does not depend on filesystem clock granularity
        let now = SystemTime::now();
        for name in &names {
            let file = std::fs::File::create(dir.join(name)).unwrap();
            file.set_modified(now).unwrap();
        }
        // older by the clock, including names whose clock is ahead (from before a restart)
        let earlier = now - Duration::from_secs(3600);
        for name in [
            "setup-Gravity-999.log",
            "setup-Render-999.rec",
            "setup-Registration-50.rec",
        ] {
            let file = std::fs::File::create(dir.join(name)).unwrap();
            file.set_modified(earlier).unwrap();
        }
        // a recording the progress file still names stays, however old
        let named = BTreeSet::from([dir.join("setup-Registration-50.rec")]);
        prune_setup_files(dir, &named);
        let mut left: Vec<String> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        let mut expected = vec![
            "eval-1.rec",
            "eval-1.truth.json",
            "register-1.json",
            "setup-Camera-100.rec.bak",
            "setup-Camera-300.rec",
            "setup-Camera-x1.rec",
            "setup-Manual-1.rec",
            "setup-Manual-2.rec",
            "setup-Gravity-3.log",
            "setup-Gravity-4.log",
            "setup-Gravity-5.log",
            "setup-Gravity-6.log",
            "setup-Gravity-7.log",
            "setup-Registration-400.rec",
            "setup-Registration-400.truth.json",
            "setup-Registration-50.rec",
            "setup-Render-5.rec",
            "setup.json",
        ];
        expected.sort();
        assert_eq!(left, expected);
    }

    #[test]
    fn an_unreadable_journal_names_the_file_and_the_fix() {
        let path = Path::new("state").join("setup.json");
        let error = io::Error::new(io::ErrorKind::InvalidData, "expected value");
        let text = journal_error(&path, &error);
        for needed in [
            path.display().to_string().as_str(),
            "expected value",
            "Your calibration is unchanged",
            "delete that file and run setup again",
        ] {
            assert!(text.contains(needed), "{text}");
        }
    }

    #[test]
    fn a_timed_out_headset_capture_says_what_was_missing() {
        let mut progress = Progress {
            pairs: 0,
            seconds: 0.0,
            turn_left_deg: 0.0,
            turn_right_deg: 0.0,
            needed_deg: 720.0,
            pitch_deg: None,
            roll_deg: None,
            nod_needed_deg: 15.0,
        };
        let reason = timeout_reason;
        assert!(reason(&progress).contains("never tracked the headset"));
        progress.pairs = 100;
        progress.turn_left_deg = 720.0;
        progress.turn_right_deg = 300.0;
        assert!(reason(&progress).contains("300° to the right"));
        progress.turn_right_deg = 720.0;
        progress.pitch_deg = Some((-20.0, 20.0));
        progress.roll_deg = Some((-5.0, 20.0));
        assert!(reason(&progress).contains("tilt your head"));
        progress.roll_deg = Some((-20.0, 20.0));
        progress.seconds = 9.0;
        assert!(reason(&progress).contains("only 9 of the 15 seconds"));
        progress.seconds = 30.0;
        assert!(reason(&progress).contains("varied enough"));
        assert!(reason(&progress).starts_with("headset alignment ran out of time"));
        assert!(reason(&progress).ends_with("your previous calibration is unchanged"));
    }

    #[test]
    fn headset_alignment_refuses_without_steamvr_or_a_tracked_headset() {
        let device = |index, class, system: &str| vr::Device {
            index,
            class,
            serial: String::new(),
            model: String::new(),
            tracking_system: system.into(),
            controller_type: String::new(),
        };
        let not_running = "SteamVR is not running; start it and try again".to_string();
        let closed = headset_tracking(Err(&not_running), |_| true).unwrap_err();
        let broken = "cannot load OpenVR client library".to_string();
        let unreachable = headset_tracking(Err(&broken), |_| true).unwrap_err();
        assert!(unreachable.contains(&broken), "{unreachable}");
        assert!(closed.starts_with("SteamVR isn't running"), "{closed}");
        let none = [device(1, vr::CLASS_TRACKING_REFERENCE, "lighthouse")];
        let missing = headset_tracking(Ok(&none), |_| true).unwrap_err();
        assert!(
            missing.starts_with("SteamVR doesn't show a headset"),
            "{missing}"
        );
        let rift = [
            device(1, vr::CLASS_TRACKING_REFERENCE, "lighthouse"),
            device(0, vr::CLASS_HMD, "lighthouse"),
        ];
        let lost = headset_tracking(Ok(&rift), |i| i != 0).unwrap_err();
        assert!(
            lost.starts_with("SteamVR isn't tracking the headset"),
            "{lost}"
        );
        for error in [&closed, &unreachable, &missing, &lost] {
            assert!(error.ends_with("nothing was logged"), "{error}");
        }
        assert_eq!(headset_tracking(Ok(&rift), |i| i == 0), Ok(true));
        let inside_out = [device(0, vr::CLASS_HMD, "oculus")];
        assert_eq!(headset_tracking(Ok(&inside_out), |_| true), Ok(false));
    }

    #[test]
    fn headset_instructions_press_a_before_seating_the_controllers() {
        // pressing A while holding the controllers to the headset moves them: A comes first,
        // and the controllers go on during the countdown
        for text in [
            one_line(REGISTRATION_PREPARATION),
            one_line(QUICK_PREPARATION),
            headset_start_prompt(false, true).to_string(),
            headset_start_prompt(true, true).to_string(),
        ] {
            let a = text
                .find("press A")
                .or_else(|| text.find("Press A"))
                .unwrap();
            let seat = text
                .find("During it")
                .or_else(|| text.find("During the countdown"));
            assert!(seat.is_some_and(|seat| a < seat), "{text}");
        }
    }

    #[test]
    fn the_quick_headset_instructions_say_everything_before_the_headset_goes_on() {
        let text = one_line(QUICK_PREPARATION);
        for needed in [
            "won't see this screen",
            "in VR the controllers appear exactly where your hands are",
            "about 15 seconds",
            "real controllers",
            "anywhere on it",
            "the calibration fails",
            "10-second countdown via controller haptic pulses",
            "Nothing is logged yet",
            "Two quick pulses: logging starts",
            "Look down and up",
            "tilt your head toward each shoulder",
            "look over your left shoulder and over your right shoulder",
            "one long pulse: done",
            "If no long pulse comes, look further down and up and tilt your head further",
            "three quick pulses",
            "If the result is refused, the next try is the full alignment",
            "To cancel at any time, take a controller off the headset and press B",
            "What you see in the headset during this step doesn't matter",
        ] {
            assert!(text.contains(needed), "{needed}");
        }
        for vague in [
            "fit",
            "settle",
            "grip",
            "still",
            "buzz",
            "beep",
            "to finish",
            "circle",
        ] {
            assert!(!QUICK_PREPARATION.contains(vague), "{vague}");
        }
    }

    #[test]
    fn a_stage_says_its_line_on_the_terminal_and_logs_the_rest() {
        // written to the process's output itself: the test harness captures `println!` apart
        let tmp = tempfile::tempdir().unwrap();
        let log = StageLog {
            path: tmp.path().join("stage.log"),
            to_log: RefCell::new(None),
        };
        log.quiet(|| {
            let _ = writeln!(io::stdout(), "solver output");
            log.say("The new alignment moves the controllers 3 mm and 0.2° where you play.");
            let _ = writeln!(io::stdout(), "more solver output");
        });
        // the log has the whole process's output meanwhile, so the harness's line for another
        // test can land in it
        let text = std::fs::read_to_string(&log.path).unwrap();
        let first = text.find("solver output\n");
        let second = text.find("more solver output\n");
        assert!(first.is_some() && first < second, "{text}");
        assert!(!text.contains("moves the controllers"), "{text}");
    }

    #[test]
    fn a_refused_quick_alignment_makes_the_next_try_the_full_one() {
        QUICK.store(true, Ordering::Relaxed);
        assert_eq!(refused(Stage::Render, "no".into()), "no");
        assert!(QUICK.load(Ordering::Relaxed), "another stage leaves it");
        assert_eq!(
            refused(Stage::Registration, "no".into()),
            "no; the next try is the full headset alignment, about a minute"
        );
        assert!(!QUICK.load(Ordering::Relaxed));
        assert_eq!(refused(Stage::Registration, "no".into()), "no");
    }

    #[test]
    fn readiness_lines_only_on_a_dropout_and_the_recovery() {
        let name = "A on the right controller";
        assert_eq!(readiness_change([false; 2], [false; 2], name), None);
        let left = readiness_change([false; 2], [true, false], name).unwrap();
        let right = readiness_change([false; 2], [false, true], name).unwrap();
        assert!(
            left.contains("press X or its trigger") && right.contains("press A or its trigger")
        );
        assert!(
            !left.contains("any button") && !right.contains("any button"),
            "B would cancel"
        );
        assert!(readiness_change([false; 2], [true, false], name)
            .unwrap()
            .contains("left controller is asleep"));
        assert_eq!(
            readiness_change([true, false], [true, false], name),
            None,
            "no repeats while it sleeps"
        );
        assert!(readiness_change([true, false], [true, true], name)
            .unwrap()
            .contains("right controller is asleep"));
        assert_eq!(
            readiness_change([true, true], [false, true], name),
            None,
            "the right one is still asleep"
        );
        assert_eq!(
            readiness_change([false, true], [false, false], name).as_deref(),
            Some("  Both awake. Press A on the right controller.")
        );
    }
    #[test]
    fn preparation_resumes_after_sleep_or_stale_only_with_a_fresh_release_press() {
        let ids = saved().identities.unwrap();
        for asleep in [true, false] {
            let mut edges = ButtonEdges::new(999_999_999);
            let mut raw = reload_inputs();
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_000_000_010)
                    .unwrap(),
                Some([0, 0])
            );
            if asleep {
                raw.hands[0].connected = false;
            }
            raw.hands[1].received_host_ns = 1_600_000_000;
            raw.hands[1].buttons = Some(cv1touch::hand::BTN_A);
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_600_000_010)
                    .unwrap(),
                None
            );
            raw.hands[0].connected = true;
            raw.hands[0].received_host_ns = 1_600_000_020;
            raw.hands[1].received_host_ns = 1_600_000_020;
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_600_000_030)
                    .unwrap(),
                Some([0, 0]),
                "wake/held press must not start"
            );
            raw.hands[1].buttons = Some(0);
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_600_000_040)
                    .unwrap(),
                Some([0, 0]),
                "duplicate/queued release must not arm"
            );
            raw.hands[1].buttons = Some(cv1touch::hand::BTN_A);
            raw.hands[1].received_host_ns = 1_600_000_050;
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_600_000_060)
                    .unwrap(),
                Some([0, 0])
            );
            raw.hands[1].buttons = Some(0);
            raw.hands[1].received_host_ns = 1_600_000_070;
            edges
                .observe_preparation(&raw, &ids, 1_600_000_080)
                .unwrap();
            raw.hands[1].buttons = Some(cv1touch::hand::BTN_A);
            raw.hands[1].received_host_ns = 1_600_000_090;
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_600_000_100)
                    .unwrap(),
                Some([0, cv1touch::hand::BTN_A])
            );
        }
    }
    #[test]
    fn preparation_cancels_on_fresh_right_b_even_when_left_is_sleeping() {
        let ids = saved().identities.unwrap();
        let mut raw = reload_inputs();
        raw.hands[0].connected = false;
        raw.hands[1].buttons = Some(cv1touch::hand::BTN_B);
        let error = ButtonEdges::new(0)
            .observe_preparation(&raw, &ids, 1_000_000_010)
            .unwrap_err();
        assert!(error.contains("canceled with B"), "{error}");
    }
    #[test]
    fn preparation_keeps_identity_support_and_timestamp_errors_strict_while_waiting() {
        let ids = saved().identities.unwrap();
        for fault in 0..5 {
            let mut edges = ButtonEdges::new(0);
            let mut raw = reload_inputs();
            edges
                .observe_preparation(&raw, &ids, 1_000_000_010)
                .unwrap();
            raw.hands[0].connected = false;
            assert_eq!(
                edges
                    .observe_preparation(&raw, &ids, 1_000_000_020)
                    .unwrap(),
                None
            );
            match fault {
                0 => raw.hands[0].identity = "3".repeat(32),
                1 => raw.hands[0].buttons = None,
                2 => raw.hands[0].received_host_ns = 0,
                3 => raw.hands[0].received_host_ns = 2_000_000_000,
                _ => raw.hands[0].received_host_ns -= 1,
            }
            assert!(
                edges
                    .observe_preparation(&raw, &ids, 1_000_000_030)
                    .is_err(),
                "fault {fault}"
            );
        }
    }
    #[test]
    fn registration_starts_only_after_ready_countdown_and_verification() {
        let events = std::cell::RefCell::new(Vec::new());
        let result = registration_capture_after_preparation(
            &mut Checkpoint::default(),
            || {
                events.borrow_mut().push("ready");
                Ok(())
            },
            || {
                events.borrow_mut().push("ten-second countdown complete");
                Ok(())
            },
            |_| {
                events.borrow_mut().push("prerequisites verified");
                Ok(())
            },
            |_| {
                events.borrow_mut().push("record-start");
                Ok("capture")
            },
        )
        .unwrap();
        assert_eq!(result, "capture");
        assert_eq!(
            *events.borrow(),
            [
                "ready",
                "ten-second countdown complete",
                "prerequisites verified",
                "record-start"
            ]
        );
    }
    #[test]
    fn registration_quit_interrupt_or_failed_readiness_never_starts_recording() {
        for rejected_phase in 0..3 {
            let starts = std::cell::Cell::new(0);
            let gate = |phase| {
                if phase == rejected_phase {
                    Err("preparation cancelled or unavailable".into())
                } else {
                    Ok(())
                }
            };
            let result = registration_capture_after_preparation(
                &mut Checkpoint::default(),
                || gate(0),
                || gate(1),
                |_| gate(2),
                |_| {
                    starts.set(starts.get() + 1);
                    Ok(())
                },
            );
            assert!(
                result.is_err(),
                "rejected preparation phase {rejected_phase}"
            );
            assert_eq!(
                starts.get(),
                0,
                "rejected preparation phase {rejected_phase}"
            );
        }
    }
    #[test]
    fn registration_preparation_rejects_changed_or_unready_prerequisites() {
        let before = saved();
        assert!(verify_registration_preparation(&before, &before).is_ok());
        let mut after = saved();
        after.generation = Some(2);
        assert!(verify_registration_preparation(&before, &after).is_err());
        after = saved();
        after.identities.as_mut().unwrap()[0] = "3".repeat(32);
        assert!(verify_registration_preparation(&before, &after).is_err());
        after = saved();
        after.snapshot.camera = Artifact::Valid("b".repeat(64));
        assert!(verify_registration_preparation(&before, &after).is_err());
        after = saved();
        after
            .snapshot
            .blocked
            .insert(Stage::Registration, "controllers asleep".into());
        assert!(verify_registration_preparation(&before, &after).is_err());
        after = saved();
        after.sensors.insert("NEWCAM".into());
        assert!(verify_registration_preparation(&before, &after).is_err());
    }
    fn reload_sample(generation: u64, frames: u32) -> serde_json::Value {
        serde_json::json!({"generation": generation, "mode": "calibrated", "recording": false, "engine_ready": true,
            "sensors": [{"serial": "CAMTEST", "placed": 1, "frames": frames, "fixes": [0,0]}]})
    }
    fn reload_inputs() -> RawInputs {
        RawInputs {
            hands: std::array::from_fn(|hand| RawInput {
                buttons: Some(0),
                identity: (hand + 1).to_string().repeat(32),
                connected: true,
                received_host_ns: 1_000_000_000,
                trigger: 0.,
                grip: 0.,
                stick: [0.; 2],
            }),
        }
    }
    fn simulated_engine(
        expected_mode: &str,
        samples: Vec<(Option<serde_json::Value>, Option<RawInputs>)>,
    ) -> Result<(), String> {
        let mut samples = samples.into_iter();
        let tick = std::cell::Cell::new(0);
        wait_reload_with(
            &saved(),
            expected_mode,
            Duration::from_secs(1),
            || {
                let (status, raw) = samples.next().unwrap_or((None, None));
                Ok((status, raw, 1_000_000_010))
            },
            || Duration::from_millis(tick.get()),
            || tick.set(tick.get() + 100),
        )
    }
    fn simulated_reload(
        samples: Vec<(Option<serde_json::Value>, Option<RawInputs>)>,
    ) -> Result<(), String> {
        simulated_engine("calibrated", samples)
    }
    #[test]
    fn mixed_case_reload_samples_keep_the_same_sensor() {
        let mut first = reload_sample(1, 10);
        first["sensors"][0]["serial"] = "camtest".into();
        let mut second = reload_sample(1, 11);
        second["sensors"][0]["serial"] = "CamTest".into();
        assert!(simulated_reload(vec![
            (Some(first), Some(reload_inputs())),
            (Some(second), Some(reload_inputs()))
        ])
        .is_ok());
    }

    #[test]
    fn reload_acknowledgement_must_survive_transient_disconnected_publication() {
        let disconnected = serde_json::json!({"generation": 1, "mode": "calibrated", "recording": false, "engine_ready": false, "sensors": []});
        let mut cleared = reload_inputs();
        for hand in &mut cleared.hands {
            hand.identity.clear();
            hand.connected = false;
        }
        assert!(simulated_reload(vec![
            (Some(disconnected), Some(cleared)),
            (Some(reload_sample(1, 1)), Some(reload_inputs())),
            (Some(reload_sample(1, 2)), Some(reload_inputs())),
        ])
        .is_ok());
    }
    #[test]
    fn capture_mode_waits_for_applied_engine_without_requiring_placed_sensors() {
        let samples = (1..3)
            .map(|frames| {
                let mut status = reload_sample(1, frames);
                status["mode"] = "capture".into();
                status["sensors"][0]["placed"] = 0.into();
                (Some(status), Some(reload_inputs()))
            })
            .collect();
        assert!(simulated_engine("capture", samples).is_ok());
    }
    #[test]
    fn reload_outage_or_stopped_streams_time_out() {
        assert!(simulated_reload(vec![])
            .unwrap_err()
            .contains("did not come back"));
        let stopped = (0..10)
            .map(|_| (Some(reload_sample(1, 1)), Some(reload_inputs())))
            .collect();
        assert!(simulated_reload(stopped)
            .unwrap_err()
            .contains("did not come back"));
    }
    #[test]
    fn reload_requires_matching_daemon_readiness_capability() {
        let mut legacy = reload_sample(1, 1);
        legacy.as_object_mut().unwrap().remove("engine_ready");
        assert!(
            simulated_reload(vec![(Some(legacy), Some(reload_inputs()))])
                .unwrap_err()
                .contains("older than cv1touch")
        );
    }
    #[test]
    fn reload_cannot_accept_old_engine_frames_before_reopen_applied() {
        let samples = (1..11)
            .map(|frames| {
                let mut status = reload_sample(1, frames);
                status["engine_ready"] = false.into();
                (Some(status), Some(reload_inputs()))
            })
            .collect();
        assert!(simulated_reload(samples)
            .unwrap_err()
            .contains("did not come back"));
    }
    #[test]
    fn reload_restart_or_replaced_controller_is_fatal() {
        assert!(
            simulated_reload(vec![(Some(reload_sample(2, 1)), Some(reload_inputs()))])
                .unwrap_err()
                .contains("restarted")
        );
        let mut replaced = reload_inputs();
        replaced.hands[1].identity = "3".repeat(32);
        assert!(
            simulated_reload(vec![(Some(reload_sample(1, 1)), Some(replaced))])
                .unwrap_err()
                .contains("different controller connected")
        );
    }
    #[test]
    fn reload_requires_original_sensor_set_and_fresh_inputs() {
        let mut changed = reload_sample(1, 1);
        changed["sensors"][0]["serial"] = "NEWCAM".into();
        let samples = (0..10)
            .map(|_| (Some(changed.clone()), Some(reload_inputs())))
            .collect();
        assert!(simulated_reload(samples)
            .unwrap_err()
            .contains("did not come back"));
        let samples = (1..11)
            .map(|frames| {
                let mut asleep = reload_inputs();
                asleep.hands[0].connected = false;
                (Some(reload_sample(1, frames)), Some(asleep))
            })
            .collect();
        assert!(simulated_reload(samples)
            .unwrap_err()
            .contains("did not come back"));
    }
    #[test]
    fn reload_notifies_when_sensors_are_back_and_controllers_are_asleep() {
        let asleep = || {
            let mut inputs = reload_inputs();
            inputs.hands[0].connected = false;
            inputs
        };
        let mut samples = vec![
            (Some(reload_sample(1, 1)), Some(asleep())),
            (Some(reload_sample(1, 2)), Some(asleep())),
            (Some(reload_sample(1, 3)), Some(reload_inputs())),
        ]
        .into_iter();
        let tick = std::cell::Cell::new(0);
        let mut notices = 0usize;
        wait_reload_inner(
            &saved(),
            "calibrated",
            Duration::from_secs(1),
            || {
                let (status, raw) = samples.next().unwrap_or((None, None));
                Ok((status, raw, 1_000_000_010))
            },
            || Duration::from_millis(tick.get()),
            || tick.set(tick.get() + 100),
            || notices += 1,
        )
        .unwrap();
        assert_eq!(notices, 1);
    }
    #[test]
    fn registration_cannot_complete_against_a_world_changed_during_fit() {
        let before = saved();
        let mut after = saved();
        after.snapshot.camera = Artifact::Valid("b".repeat(64));
        assert!(verify_fitted_dependencies(Stage::Registration, &before, &after).is_err());
        assert!(verify_fitted_dependencies(Stage::Render, &before, &after).is_ok());
        assert!(verify_fitted_dependencies(Stage::Registration, &before, &before).is_ok());
    }
    #[test]
    fn render_cannot_complete_against_replaced_meshes_or_controllers() {
        let before = saved();
        let mut after = saved();
        after.snapshot.render_sources = Artifact::Valid("b".repeat(64));
        assert!(verify_fitted_dependencies(Stage::Render, &before, &after).is_err());
        after = saved();
        after.identities.as_mut().unwrap()[1] = "3".repeat(32);
        assert!(verify_fitted_dependencies(Stage::Render, &before, &after).is_err());
        after = saved();
        after.generation = Some(2);
        assert!(verify_fitted_dependencies(Stage::Registration, &before, &after).is_err());
    }

    #[test]
    fn legacy_render_upgrade_keeps_source_hash_stable_and_validates_mixed_entries() {
        let before = saved();
        let mut after = saved();
        // Updating render-offsets.json from legacy to identity-tagged changes the render artifact
        // hash while leaving render_sources (mesh-only) and controller identities unchanged.
        after.snapshot.render = Artifact::Valid("9".repeat(64));
        assert!(verify_fitted_dependencies(Stage::Render, &before, &after).is_ok());

        let id_a = "a".repeat(32);
        let id_b = "b".repeat(32);
        let entry = |hand: &str, identity: Option<String>| align::RenderOffset {
            hand: hand.into(),
            identity,
            model_from_render: align::PoseEntry {
                orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                pos: [0.0, 0.0, 0.0],
            },
            rms_mm: 0.5,
            leds: 20,
            partner: None,
        };
        // Mixed legacy + tagged file still serves the original controller (id_a) via legacy fallback.
        let mixed = align::RenderOffsets {
            format: align::RENDER_FORMAT.into(),
            version: align::VERSION,
            created_unix_s: 0,
            source: String::new(),
            hands: vec![
                entry("left", None),
                entry("right", None),
                entry("left", Some(id_b.clone())),
                entry("right", Some(id_b.clone())),
            ],
        };
        assert!(mixed.lookup("left", Some(&id_a)).is_some());
        assert!(mixed.lookup("left", Some(&id_b)).is_some());
        // Tagged-only file rejects an unknown controller pair.
        let tagged_only = align::RenderOffsets {
            hands: vec![
                entry("left", Some(id_a.clone())),
                entry("right", Some(id_a.clone())),
            ],
            ..mixed
        };
        assert!(tagged_only.lookup("left", Some(&id_a)).is_some());
        assert!(tagged_only.lookup("left", Some(&id_b)).is_none());
    }

    /// In `setup --events`, `stage_start.instructions` already carries each stage's full
    /// instruction block, so follow-up `status` and `prompt` events must not duplicate it.
    #[test]
    fn event_mode_prompts_and_status_do_not_duplicate_stage_instructions() {
        let sink = events::tests::scripted(&[]);
        emit_inputs_guide();
        for quick in [false, true] {
            button_prompt("headset_start", headset_start_prompt(quick, events::on()));
        }
        let emitted = sink.events();
        events::end();

        assert!(
            !emitted.iter().any(|e| e["event"] == "status"),
            "gravity/inputs intros must not re-emit status in events mode: {emitted:?}"
        );
        let headset_prompts: Vec<&str> = emitted
            .iter()
            .filter(|e| e["event"] == "prompt" && e["id"] == "headset_start")
            .filter_map(|e| e["message"].as_str())
            .collect();
        assert_eq!(headset_prompts.len(), 2);
        for (prompt, quick) in headset_prompts.iter().zip([false, true]) {
            let full = instructions(Stage::Registration, quick);
            assert!(
                !prompt.contains(full),
                "duplicated full instructions: {prompt}"
            );
            let first_line = full.lines().next().unwrap();
            assert!(
                !prompt.contains(first_line),
                "duplicated instruction header: {prompt}"
            );
        }
        for (stage, full) in [
            (Stage::Camera, CAMERA_MOTION),
            (Stage::Gravity, GRAVITY_MOTION),
            (Stage::Render, RENDER_WAKE),
        ] {
            let event_prompt = timed_capture_prompt(stage, true);
            assert!(!event_prompt.contains(full));
            assert!(!event_prompt.contains(full.lines().next().unwrap()));
            let terminal_prompt = timed_capture_prompt(stage, false);
            assert!(terminal_prompt.contains(full));
            assert!(terminal_prompt.contains(START));
        }
        assert!(!INPUT_GATE_EVENTS_PROMPT.contains(INPUTS_GUIDE));
        for step in CalStep::ALL {
            assert!(!INPUT_GATE_EVENTS_PROMPT.contains(step.guided()));
        }
        assert_eq!(headset_start_prompt(false, false), REGISTRATION_PREPARATION);
        assert_eq!(headset_start_prompt(true, false), QUICK_PREPARATION);
    }
}
