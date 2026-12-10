// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

use crate::client::{StatusError, StatusResult};
use serde_json::Value;
use std::{collections::HashMap, time::Instant};

#[derive(Default)]
pub struct Snapshot {
    pub status: Option<Value>,
    pub status_error: Option<StatusError>,
    pub doctor: Option<Value>,
    pub doctor_error: Option<String>,
    pub rates: HashMap<String, f64>,
    pub video_rates: HashMap<String, f64>,
    /// Optical tracker updates per second, left and right.
    pub hand_rates: [Option<f64>; 2],
    previous: Option<(Instant, Value)>,
}

impl Snapshot {
    pub fn status(&mut self, result: StatusResult, now: Instant) {
        match result {
            Ok(value) => {
                self.rates.clear();
                self.video_rates.clear();
                self.hand_rates = [None; 2];
                if let Some((then, old)) = &self.previous {
                    let seconds = now.saturating_duration_since(*then).as_secs_f64();
                    if seconds > 0.0 && old["generation"] == value["generation"] {
                        for (i, rate) in self.hand_rates.iter_mut().enumerate() {
                            let updates = |v: &Value| v["hands"][i]["tracker"]["updates"].as_u64();
                            *rate = updates(&value)
                                .zip(updates(old))
                                .and_then(|(now, then)| now.checked_sub(then))
                                .map(|delta| delta as f64 / seconds);
                        }
                        let old_video = video_counters(old);
                        let old = counters(old);
                        for (serial, (kind, count)) in counters(&value) {
                            if let Some((old_kind, prior)) = old.get(&serial) {
                                if kind == *old_kind {
                                    if let Some(delta) = count.checked_sub(*prior) {
                                        self.rates.insert(serial, delta as f64 / seconds);
                                    }
                                }
                            }
                        }
                        for (serial, (kind, count)) in video_counters(&value) {
                            if let Some((old_kind, prior)) = old_video.get(&serial) {
                                if kind == *old_kind {
                                    if let Some(delta) = count.checked_sub(*prior) {
                                        self.video_rates.insert(serial, delta as f64 / seconds);
                                    }
                                }
                            }
                        }
                    }
                }
                self.previous = Some((now, value.clone()));
                self.status = Some(value);
                self.status_error = None;
            }
            Err(error) => {
                self.status = None;
                self.previous = None;
                self.rates.clear();
                self.video_rates.clear();
                self.hand_rates = [None; 2];
                self.status_error = Some(error);
            }
        }
    }

    /// Whether the checks say the daemon isn't running while it answers status: they predate
    /// its start and must be rerun.
    pub fn doctor_outdated(&self) -> bool {
        let Some(status) = &self.status else {
            return false;
        };
        let rift_open = status["rift"]["open"] == true;
        self.doctor.as_ref().is_some_and(|d| {
            d["checks"].as_array().into_iter().flatten().any(|c| {
                c["ok"] == false
                    && (c["name"] == "daemon"
                        || (matches!(c["name"].as_str(), Some("headset_usb" | "headset"))
                            && rift_open))
            })
        })
    }

    pub fn doctor(&mut self, result: Result<Value, String>) {
        match result {
            Ok(value) => {
                self.doctor = Some(value);
                self.doctor_error = None;
            }
            Err(error) => {
                self.doctor = None;
                self.doctor_error = Some(error);
            }
        }
    }
}

fn video_counters(value: &Value) -> HashMap<String, (String, u64)> {
    value["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|sensor| {
            let format = sensor["video_format"].as_str()?;
            let field = match format {
                "raw" => "frames_received",
                "jpeg" => "frames_decoded",
                _ => return None,
            };
            Some((
                sensor["serial"].as_str()?.to_ascii_uppercase(),
                (format.to_owned(), sensor[field].as_u64()?),
            ))
        })
        .collect()
}

fn counters(value: &Value) -> HashMap<String, (String, u64)> {
    value["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|sensor| {
            let serial = sensor["serial"].as_str()?.to_ascii_uppercase();
            Some((
                serial,
                ("received".to_owned(), sensor["frames_received"].as_u64()?),
            ))
        })
        .collect()
}

/// A controller's state from its status flags: a short label, what it means, and its level.
pub fn controller(flags: u64) -> (&'static str, &'static str, Level) {
    if flags & 1 == 0 {
        (
            "Not heard from",
            "Press a button to wake it. If that does nothing, pair it: choose Pair controllers… in the tray menu.",
            Level::Quiet,
        )
    } else if flags & 16 != 0 {
        ("Asleep", "Press a button to wake it.", Level::Quiet)
    } else if flags & 2 == 0 {
        (
            "Out of range",
            "Out of radio range or turned off.",
            Level::Warning,
        )
    } else if flags & 8 != 0 {
        (
            "Radio gap",
            "Its radio signal dropped for a moment.",
            Level::Warning,
        )
    } else if flags & 4 != 0 {
        (
            "Tracking",
            "Position tracked: a sensor sees it.",
            Level::Good,
        )
    } else {
        (
            "Rotation only",
            "No sensor sees it: only its rotation is tracked.",
            Level::Warning,
        )
    }
}

/// The controllers' radio the daemon uses (`radio.kind`): `headset` or `freetouch`.
pub fn radio_kind(status: &Value) -> Option<&str> {
    status["radio"]["kind"].as_str()
}

/// Whether the controllers' radio is a FreeTouch USB dongle rather than the Rift headset.
pub fn is_freetouch_dongle(status: &Value) -> bool {
    radio_kind(status) == Some("freetouch")
}

pub fn radio_firmware(status: &Value) -> Option<&str> {
    status["radio"]["firmware"].as_str()
}

/// Whether the dongle's firmware is newer than the one cv1touch was tested with.
pub fn radio_firmware_newer(status: &Value) -> bool {
    status["radio"]["firmware_newer"] == true
}

/// The saved radio choice: `auto`, `headset` or `dongle`.
pub fn radio_mode(status: &Value) -> Option<&str> {
    status["radio"]["mode"].as_str()
}

/// The radio choice `CV1TOUCH_RADIO` forces over the saved one, if set.
pub fn radio_mode_override(status: &Value) -> Option<&str> {
    status["radio"]["mode_override"].as_str()
}

/// USB transfers from the dongle that were lost.
pub fn radio_drops(status: &Value) -> Option<u64> {
    status["radio"]["drops"].as_u64()
}

/// Faults the dongle's radio reported.
pub fn radio_faults(status: &Value) -> Option<u64> {
    status["radio"]["faults"].as_u64()
}

/// Whether the daemon does without the Rift headset: a dongle is the radio, or one is chosen.
pub fn headset_unused(status: &Value) -> bool {
    is_freetouch_dongle(status) || radio_mode(status) == Some("dongle")
}

/// The active radio for display, and a note when something about it needs attention.
pub fn radio_summary(status: &Value) -> Option<(String, Option<String>)> {
    match radio_kind(status)? {
        "freetouch" => {
            let name = match radio_firmware(status) {
                Some(firmware) => format!("FreeTouch dongle (firmware {firmware})"),
                None => "FreeTouch dongle".to_owned(),
            };
            let mut notes = Vec::new();
            if radio_firmware_newer(status) {
                notes.push("firmware newer than tested".to_owned());
            }
            if let Some(faults) = radio_faults(status).filter(|n| *n > 0) {
                notes.push(format!(
                    "{faults} radio fault{}",
                    if faults == 1 { "" } else { "s" }
                ));
            }
            Some((name, (!notes.is_empty()).then(|| notes.join(", "))))
        }
        "headset" => Some(("Rift CV1 headset".to_owned(), None)),
        _ => None,
    }
}

/// Whether a doctor check only fails for want of the Rift headset while the daemon does
/// without it.
pub fn headset_check_moot(check: &Value, status: Option<&Value>) -> bool {
    check["ok"] == false
        && matches!(check["name"].as_str(), Some("headset_usb" | "headset"))
        && status.is_some_and(headset_unused)
}

/// The headset's state when it can't be used: unplugged (doctor's USB check failed), or the
/// daemon's last open of it failed (`rift` in its status). None while the daemon does without it.
pub fn headset_problem(snap: &Snapshot) -> Option<&'static str> {
    if snap
        .status
        .as_ref()
        .is_some_and(|s| s["rift"]["open"] == true || headset_unused(s))
    {
        return None;
    }
    let unplugged = snap.doctor.as_ref().is_some_and(|d| {
        d["checks"]
            .as_array()
            .into_iter()
            .flatten()
            .any(|c| c["name"] == "headset_usb" && c["ok"] == false)
    });
    if unplugged {
        Some("Headset unplugged")
    } else if snap
        .status
        .as_ref()
        .is_some_and(|s| s["rift"]["open"] == false && s["rift"]["error"].is_string())
    {
        Some("Headset unavailable")
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Good,
    Warning,
    Bad,
    Quiet,
}

/// A connected sensor that is not currently active.
pub struct PendingSensorRow<'a> {
    pub serial: &'a str,
    pub label: &'static str,
    pub detail: String,
    pub level: Level,
    pub failure: Option<&'a Value>,
}

/// Plain label for a sensor stream failure kind reported by the daemon.
pub fn stream_failure_label(kind: &str) -> Option<&'static str> {
    match kind {
        "likely_usb_bandwidth" => Some("USB bandwidth"),
        "likely_usb_memory" => Some("USB memory"),
        "sensor_init" => Some("Init failed"),
        "other" => Some("Start failed"),
        _ => None,
    }
}

pub fn inactive_sensors(status: &Value) -> Vec<PendingSensorRow<'_>> {
    let active = status["sensors"].as_array().into_iter().flatten();
    let mut seen: Vec<&str> = active.filter_map(|s| s["serial"].as_str()).collect();
    let failures: Vec<&Value> = status["sensor_streams"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|s| s["error_kind"].as_str().is_some_and(|kind| kind != "none"))
        .collect();
    let mut rows = Vec::new();
    for pending in status["sensor_hotplug"]["pending"]
        .as_array()
        .into_iter()
        .flatten()
    {
        let Some(serial) = pending["serial"].as_str() else {
            continue;
        };
        if seen.iter().any(|s| s.eq_ignore_ascii_case(serial)) {
            continue;
        }
        seen.push(serial);
        let (label, fallback, level) = match pending["state"].as_str().unwrap_or("") {
            "waiting_usb" => (
                "Waiting for USB",
                "Waiting for the USB device and its permissions to become ready.",
                Level::Warning,
            ),
            "checking_usb" => (
                "Checking USB",
                "Checking whether the USB device is ready.",
                Level::Warning,
            ),
            // An older daemon has no `radio`: its radio is always the headset.
            "waiting_headset" if status.get("radio").is_none_or(|r| r["kind"] == "headset") => (
                "Waiting for headset",
                "Waiting for the headset before opening the sensor.",
                Level::Warning,
            ),
            "waiting_headset" => (
                "Waiting for radio",
                "Waiting for the controllers' radio before opening the sensor.",
                Level::Warning,
            ),
            "opening" => (
                "Starting",
                "Opening the sensor and starting its stream.",
                Level::Warning,
            ),
            "waiting_engine_start" => (
                "Restart needed",
                "Waiting for the next engine start or restart.",
                Level::Warning,
            ),
            "open_failed" => (
                "Open failed",
                "The sensor could not be opened after retries.",
                Level::Bad,
            ),
            "waiting_replug" => (
                "Replug",
                "The USB device went away; unplug and replug the sensor.",
                Level::Bad,
            ),
            _ => ("Pending", "The sensor is waiting to start.", Level::Warning),
        };
        let detail = pending["detail"]
            .as_str()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or(fallback)
            .to_owned();
        let failure = failures.iter().copied().find(|s| {
            s["serial"]
                .as_str()
                .is_some_and(|s| s.eq_ignore_ascii_case(serial))
        });
        rows.push(PendingSensorRow {
            serial,
            label,
            detail,
            level,
            failure,
        });
    }
    for failure in failures {
        let Some(serial) = failure["serial"].as_str() else {
            continue;
        };
        if seen.iter().any(|s| s.eq_ignore_ascii_case(serial)) {
            continue;
        }
        seen.push(serial);
        let kind = failure["error_kind"].as_str().unwrap_or("");
        let label = stream_failure_label(kind).unwrap_or("Start failed");
        let explanation = match kind {
            "likely_usb_bandwidth" => {
                "The sensor could not start, possibly because USB bandwidth is exhausted."
            }
            "likely_usb_memory" => {
                "The sensor could not start, possibly because USB memory is exhausted."
            }
            "sensor_init" => "The sensor could not initialize.",
            _ => "The sensor stream could not start.",
        };
        let mut detail = explanation.to_owned();
        for (field, name) in [("error_code", "Error code"), ("os_error", "OS error")] {
            if let Some(code) = failure[field].as_i64().filter(|code| *code != 0) {
                detail.push_str(&format!(" {name}: {code}."));
            }
        }
        rows.push(PendingSensorRow {
            serial,
            label,
            detail,
            level: Level::Bad,
            failure: Some(failure),
        });
    }
    // while the engine is not ready its sensors may be connected but not listed yet
    if status["engine_ready"] != true {
        return rows;
    }
    let ignored: Vec<&str> = status["ignored_sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    for serial in status["calibrated_sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
    {
        if seen
            .iter()
            .chain(&ignored)
            .any(|s| s.eq_ignore_ascii_case(serial))
        {
            continue;
        }
        seen.push(serial);
        rows.push(PendingSensorRow {
            serial,
            label: "Unplugged",
            detail: "Calibrated but not connected: plug it in.".into(),
            level: Level::Warning,
            failure: None,
        });
    }
    rows
}

/// A sensor's state: a short label, what it means, and its level. A sensor the daemon reports
/// asleep (`video_suspended`: video stopped while the controllers are idle) is healthy.
pub fn sensor(
    value: &Value,
    rate: Option<f64>,
    video_rate: Option<f64>,
) -> (&'static str, &'static str, Level) {
    match value["stream_health"].as_str() {
        Some("wedged") => {
            return (
                "Replug",
                "Sensor stopped sending usable images; unplug and replug it.",
                Level::Bad,
            );
        }
        Some("recovering") => {
            return (
                "Restarting",
                "No usable images arrived; restarting this sensor.",
                Level::Warning,
            );
        }
        _ => {}
    }
    match value["pose"]["state"].as_str() {
        Some("given_up") => (
            "Left out",
            "Left out of tracking: no pose fits its view.",
            Level::Bad,
        ),
        Some("moved") => (
            "Moved",
            "It moved and is being placed again.",
            Level::Warning,
        ),
        Some("released") => (
            "Rechecking",
            "Accepted for now as calibrated; a recheck is scheduled.",
            Level::Warning,
        ),
        _ if value["placed"].as_u64() == Some(0) => {
            ("Not placed", "Not placed in the room yet.", Level::Warning)
        }
        _ if value["placed"].as_u64() != Some(1) => ("Unknown", "Placement unknown.", Level::Quiet),
        _ if value["video_suspended"] == true => (
            "Asleep",
            "Asleep (controllers idle); video resumes when a controller wakes.",
            Level::Good,
        ),
        _ if rate == Some(0.0) => (
            "No video",
            "No frames received in the last interval.",
            Level::Warning,
        ),
        _ if rate.is_none() => ("Checking", "Measuring its frame rate.", Level::Quiet),
        _ if video_rate == Some(0.0) && value["video_format"] == "jpeg" => {
            ("No video", "Frames arrive but none decode.", Level::Warning)
        }
        _ if video_rate.is_some_and(|rate| rate > 0.0) => ("Active", "Video working.", Level::Good),
        _ => (
            "Receiving",
            "Receiving frames; decoding not verified yet.",
            Level::Quiet,
        ),
    }
}

/// What the daemon is doing, as far as the GUI knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Daemon {
    Checking,
    Running,
    Stopped,
    Busy(crate::actions::ServiceAction),
}

impl Daemon {
    /// The daemon's state from the latest status sample and the action in flight.
    pub fn from(snap: &Snapshot, busy: Option<crate::actions::ServiceAction>) -> Self {
        if let Some(action) = busy {
            Self::Busy(action)
        } else if snap.status.is_some() {
            Self::Running
        } else {
            match &snap.status_error {
                Some(error) if error.down => Self::Stopped,
                // It is there but not answering: restarting it is the useful action.
                Some(_) => Self::Running,
                None => Self::Checking,
            }
        }
    }

    /// Whether `action` makes sense now: start only a stopped daemon, restart or stop only a
    /// running one, and nothing while the state is unknown or another action is in flight.
    pub fn allows(self, action: crate::actions::ServiceAction) -> bool {
        use crate::actions::ServiceAction::*;
        matches!(
            (self, action),
            (Self::Running, Restart | Stop) | (Self::Stopped, Start)
        )
    }
}

/// The doctor's failures and warnings, less those that do not apply to `status`.
pub fn problems(doctor: &Value, status: Option<&Value>) -> Vec<(Level, String)> {
    doctor["checks"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|c| !headset_check_moot(c, status))
        .filter_map(|c| {
            let detail = c["detail"].as_str().unwrap_or("No details available");
            if c["ok"].as_bool() != Some(true) {
                Some((Level::Bad, detail.to_owned()))
            } else if let Some(rest) = detail.strip_prefix("todo: ") {
                Some((Level::Warning, rest.to_owned()))
            } else {
                detail
                    .strip_prefix("warning: ")
                    .map(|rest| (Level::Warning, rest.to_owned()))
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::time::Duration;
    #[test]
    fn inactive_pending_states_and_details() {
        for (state, label, level) in [
            ("waiting_usb", "Waiting for USB", Level::Warning),
            ("checking_usb", "Checking USB", Level::Warning),
            ("waiting_headset", "Waiting for headset", Level::Warning),
            ("opening", "Starting", Level::Warning),
            ("waiting_engine_start", "Restart needed", Level::Warning),
            ("open_failed", "Open failed", Level::Bad),
            ("waiting_replug", "Replug", Level::Bad),
            ("future", "Pending", Level::Warning),
        ] {
            let status = serde_json::json!({"sensor_hotplug":{"pending":[{"serial":"TEST0001","state":state,"detail":"Live detail"}]}});
            let rows = inactive_sensors(&status);
            assert_eq!(
                (rows[0].label, rows[0].level, rows[0].detail.as_str()),
                (label, level, "Live detail")
            );
        }
    }

    /// A calibrated sensor that is not active, pending or failing shows as unplugged;
    /// an ignored one does not.
    #[test]
    fn unplugged_calibrated_sensors_are_listed() {
        let mut status = json!({"engine_ready": false, "sensors":[{"serial":"TEST0001"}], "calibrated_sensors":["test0001","TEST0002","TEST0003"], "ignored_sensors":["test0003"]});
        assert!(
            inactive_sensors(&status).is_empty(),
            "not judged while the engine opens"
        );
        status["engine_ready"] = json!(true);
        let rows = inactive_sensors(&status);
        assert_eq!(rows.len(), 1);
        assert_eq!(
            (rows[0].serial, rows[0].label, rows[0].level),
            ("TEST0002", "Unplugged", Level::Warning)
        );
    }

    /// A placed sensor the daemon reports asleep is healthy, but stream faults still show.
    #[test]
    fn suspended_sensors_are_asleep_and_healthy() {
        let mut v = json!({"serial": "A", "placed": 1, "video_suspended": true});
        assert_eq!(sensor(&v, Some(0.0), Some(0.0)).0, "Asleep");
        assert_eq!(sensor(&v, None, None).2, Level::Good);
        v["stream_health"] = json!("wedged");
        assert_eq!(sensor(&v, Some(0.0), None).0, "Replug");
    }

    /// Never heard from also suggests pairing; asleep is no fault.
    #[test]
    fn controllers_never_heard_suggest_pairing_and_asleep_is_no_fault() {
        assert!(controller(0).1.contains("pair it"));
        assert!(!controller(17).1.contains("pair"));
    }

    #[test]
    fn headset_problem_from_doctor_or_status() {
        let mut snap = Snapshot::default();
        assert_eq!(headset_problem(&snap), None);
        snap.status = Some(json!({"rift": {"open": false, "error": "no Rift CV1 found"}}));
        assert_eq!(headset_problem(&snap), Some("Headset unavailable"));
        snap.doctor = Some(json!({"checks": [{"name": "headset_usb", "ok": false}]}));
        assert_eq!(headset_problem(&snap), Some("Headset unplugged"));
        snap.status = Some(json!({"rift": {"open": true, "error": null}}));
        assert_eq!(
            headset_problem(&snap),
            None,
            "open now outranks older checks"
        );
    }

    /// With a FreeTouch dongle as the radio, a missing headset is no problem.
    #[test]
    fn a_freetouch_dongle_needs_no_headset() {
        let status = json!({
            "rift": {"open": false, "error": "no Rift CV1 found"},
            "radio": {"kind": "freetouch", "mode": "auto", "mode_override": "dongle",
                "firmware": "3.1", "firmware_newer": true, "drops": 2, "faults": 1},
        });
        assert!(is_freetouch_dongle(&status));
        assert_eq!(radio_kind(&status), Some("freetouch"));
        assert_eq!(radio_firmware(&status), Some("3.1"));
        assert_eq!(radio_mode(&status), Some("auto"));
        assert_eq!(radio_mode_override(&status), Some("dongle"));
        assert!(radio_firmware_newer(&status));
        assert_eq!(
            (radio_drops(&status), radio_faults(&status)),
            (Some(2), Some(1))
        );
        assert_eq!(
            radio_summary(&status),
            Some((
                "FreeTouch dongle (firmware 3.1)".to_owned(),
                Some("firmware newer than tested, 1 radio fault".to_owned())
            ))
        );
        let doctor = json!({"checks": [
            {"name": "headset_usb", "ok": false, "detail": "The Rift CV1 headset is not connected."},
            {"name": "headset", "ok": false, "detail": "cv1touchd cannot open the Rift CV1 headset"},
            {"name": "daemon", "ok": true, "detail": "running"}]});
        let mut snap = Snapshot {
            status: Some(status.clone()),
            doctor: Some(doctor.clone()),
            ..Default::default()
        };
        assert_eq!(headset_problem(&snap), None);
        assert!(problems(&doctor, Some(&status)).is_empty());
        let pending = json!({"radio": {"kind": null, "mode": "auto"},
            "sensor_hotplug": {"pending": [{"serial": "A", "state": "waiting_headset"}]}});
        assert_eq!(inactive_sensors(&pending)[0].label, "Waiting for radio");
        // The headset as the radio, or an older daemon without `radio`, keeps the headset.
        let rift = json!({"rift": {"open": false, "error": "no Rift CV1 found"},
            "radio": {"kind": "headset", "mode": "auto"}});
        assert!(!is_freetouch_dongle(&rift));
        assert_eq!(
            radio_summary(&rift),
            Some(("Rift CV1 headset".to_owned(), None))
        );
        assert_eq!(problems(&doctor, Some(&rift)).len(), 2);
        snap.status = Some(rift);
        assert_eq!(headset_problem(&snap), Some("Headset unplugged"));
        snap.status = Some(json!({"radio": {"kind": null, "mode": "dongle"}}));
        assert_eq!(headset_problem(&snap), None, "the dongle is chosen");
    }

    #[test]
    fn checks_from_before_the_daemon_started_are_outdated() {
        let mut snap = Snapshot::default();
        snap.doctor(Ok(json!({"checks": [{"name": "daemon", "ok": false}]})));
        assert!(!snap.doctor_outdated());
        snap.status(Ok(json!({"generation": 1})), Instant::now());
        assert!(snap.doctor_outdated());
        snap.doctor(Ok(json!({"checks": [{"name": "daemon", "ok": true}]})));
        assert!(!snap.doctor_outdated());
        snap.doctor(Ok(
            json!({"checks": [{"name": "headset_usb", "ok": false}]}),
        ));
        assert!(!snap.doctor_outdated());
        snap.status(
            Ok(json!({"generation": 1, "rift": {"open": true}})),
            Instant::now(),
        );
        assert!(snap.doctor_outdated(), "the headset is back");
        snap.doctor(Ok(json!({"checks": [{"name": "headset", "ok": false}]})));
        assert!(snap.doctor_outdated(), "the headset opened");
    }

    #[test]
    fn inactive_failures_and_precedence() {
        for (kind, label) in [
            ("likely_usb_bandwidth", "USB bandwidth"),
            ("likely_usb_memory", "USB memory"),
            ("sensor_init", "Init failed"),
            ("other", "Start failed"),
            ("future", "Start failed"),
        ] {
            let status = serde_json::json!({"sensor_streams":[{"serial":"TEST0001","error_kind":kind,"error_code":-1,"os_error":12}, {"serial":"TEST0002","error_kind":"none"}]});
            let rows = inactive_sensors(&status);
            assert_eq!(rows.len(), 1);
            assert_eq!((rows[0].label, rows[0].level), (label, Level::Bad));
            assert!(rows[0].detail.contains("-1") && rows[0].detail.contains("12"));
        }
        let status = serde_json::json!({"sensors":[{"serial":"TEST0001"}], "sensor_hotplug":{"pending":[{"serial":"test0001"},{"serial":"TEST0002","state":"opening"}]}, "sensor_streams":[{"serial":"TeSt0001","error_kind":"other"},{"serial":"test0002","error_kind":"sensor_init"}]});
        let rows = inactive_sensors(&status);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].label, "Starting");
        assert_eq!(rows[0].failure.unwrap()["error_kind"], "sensor_init");
    }

    #[test]
    fn rates_follow_identity_generation_and_counter_type() {
        let mut snap = Snapshot::default();
        let t = Instant::now();
        let status = |generation, format, n| json!({"generation": generation, "sensor_video_quality": true, "sensors": [{"serial":"abc", "video_format":format, "frames_received":n, "frames_decoded":n}]});
        snap.status(Ok(status(1, "raw", 100)), t);
        snap.status(Ok(status(1, "raw", 160)), t + Duration::from_secs(2));
        assert_eq!(snap.rates["ABC"], 30.0);
        snap.status(Ok(status(1, "jpeg", 200)), t + Duration::from_secs(4));
        assert_eq!(snap.rates["ABC"], 20.0);
        snap.status(Ok(status(2, "jpeg", 220)), t + Duration::from_secs(6));
        assert!(snap.rates.is_empty());
        snap.status(Err("offline".into()), t + Duration::from_secs(8));
        assert!(snap.status.is_none());
    }
    #[test]
    fn flags_and_checks() {
        assert_eq!(controller(0).0, "Not heard from");
        assert_eq!(controller(17).0, "Asleep");
        assert_eq!(controller(3).0, "Rotation only");
        assert_eq!(controller(11).0, "Radio gap");
        assert_eq!(
            controller(7),
            (
                "Tracking",
                "Position tracked: a sensor sees it.",
                Level::Good
            )
        );
        assert_eq!(problems(&json!({"checks":[{"ok":false,"detail":"failed"},{"ok":true,"detail":"warning: check"}]}), None).len(), 2);
    }
    #[test]
    fn video_proof_requires_matching_advanced_authoritative_counter() {
        let mut snap = Snapshot::default();
        let t = Instant::now();
        let status = |generation, format, received, decoded: Value| json!({"generation":generation,"sensors":[{"serial":"a","placed":1,"video_format":format,"frames_received":received,"frames_decoded":decoded}]});
        snap.status(Ok(status(1, "jpeg", 10, json!(0))), t);
        assert!(snap.video_rates.is_empty());
        snap.status(
            Ok(status(1, "jpeg", 20, json!(0))),
            t + Duration::from_secs(1),
        );
        assert!(
            sensor(
                &snap.status.as_ref().unwrap()["sensors"][0],
                snap.rates.get("A").copied(),
                snap.video_rates.get("A").copied()
            )
            .2 == Level::Warning
        );
        snap.status(
            Ok(status(1, "jpeg", 30, json!(5))),
            t + Duration::from_secs(2),
        );
        assert!(
            sensor(
                &snap.status.as_ref().unwrap()["sensors"][0],
                snap.rates.get("A").copied(),
                snap.video_rates.get("A").copied()
            )
            .2 == Level::Good
        );
        snap.status(
            Ok(status(1, "raw", 40, json!(5))),
            t + Duration::from_secs(3),
        );
        assert!(snap.video_rates.is_empty());
        snap.status(
            Ok(status(1, "raw", 50, json!(null))),
            t + Duration::from_secs(4),
        );
        assert_eq!(snap.video_rates["A"], 10.0);
        snap.status(
            Ok(status(2, "raw", 60, json!(null))),
            t + Duration::from_secs(5),
        );
        assert!(snap.video_rates.is_empty());
        snap.status(
            Ok(status(2, "jpeg", 70, json!(null))),
            t + Duration::from_secs(6),
        );
        snap.status(
            Ok(status(2, "jpeg", 80, json!(null))),
            t + Duration::from_secs(7),
        );
        assert!(snap.video_rates.is_empty());
        snap.status(
            Ok(status(2, "other", 90, json!(5))),
            t + Duration::from_secs(8),
        );
        assert!(snap.video_rates.is_empty());
    }
    #[test]
    fn sensor_states_and_rate_recovery() {
        for (state, expected) in [
            ("given_up", "Left out"),
            ("moved", "Moved"),
            ("released", "Rechecking"),
        ] {
            assert_eq!(
                sensor(&json!({"pose":{"state":state}}), Some(30.0), None).0,
                expected
            );
        }
        assert_eq!(sensor(&json!({}), Some(30.0), None).0, "Unknown");
        assert_eq!(sensor(&json!({"placed":1}), Some(0.0), None).0, "No video");
        assert_eq!(
            sensor(&json!({"placed":1}), Some(30.0), None).0,
            "Receiving"
        );
        assert_eq!(
            sensor(&json!({"placed":1}), Some(30.0), Some(30.0)).0,
            "Active"
        );
        let mut snap = Snapshot::default();
        let now = Instant::now();
        let status = |n| json!({"generation":1,"sensors":[{"serial":"a","frames_received":n}]});
        snap.status(Ok(status(100)), now);
        snap.status(Ok(status(1)), now + Duration::from_secs(1));
        assert!(snap.rates.is_empty());
        snap.status(Ok(status(10)), now + Duration::from_secs(2));
        assert_eq!(snap.rates["A"], 9.0);
        snap.status(Err("failed".into()), now + Duration::from_secs(3));
        snap.status(Ok(status(20)), now + Duration::from_secs(4));
        assert!(snap.rates.is_empty());
    }
    #[test]
    fn controller_update_rates_follow_tracker_updates() {
        let mut snap = Snapshot::default();
        let t = Instant::now();
        let status = |generation, l: u64, r: Value| {
            json!({"generation": generation, "sensors": [],
            "hands": [{"tracker": {"updates": l}}, {"tracker": {"updates": r}}]})
        };
        snap.status(Ok(status(1, 100, json!(50))), t);
        assert_eq!(snap.hand_rates, [None, None]);
        snap.status(
            Ok(status(1, 152, json!(null))),
            t + Duration::from_millis(500),
        );
        assert_eq!(snap.hand_rates, [Some(104.0), None]);
        // A restarted daemon's counters start again.
        snap.status(Ok(status(2, 10, json!(0))), t + Duration::from_secs(1));
        assert_eq!(snap.hand_rates, [None, None]);
        snap.status(Ok(status(2, 5, json!(30))), t + Duration::from_secs(2));
        assert_eq!(snap.hand_rates, [None, Some(30.0)]);
    }
}
