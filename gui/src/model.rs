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
    if flags & 1 == 0 || flags & 16 != 0 {
        ("Asleep", "Press a button to wake.", Level::Quiet)
    } else if flags & 2 == 0 {
        (
            "Out of range",
            "Out of radio range or turned off.",
            Level::Warning,
        )
    } else if flags & 8 != 0 {
        ("Radio gap", "Signal dropped briefly.", Level::Warning)
    } else if flags & 4 != 0 {
        ("Tracking", "Position tracked.", Level::Good)
    } else {
        (
            "Rotation only",
            "No sensor sees this controller.",
            Level::Warning,
        )
    }
}

/// Shown for a hand known to have no controller paired to the radio in use.
pub const NOT_PAIRED: (&str, &str, Level) = (
    "Not paired",
    "No controller paired to this radio yet.",
    Level::Quiet,
);

/// Shown while two awake controllers of one hand share one FreeTouch dongle reply slot.
pub const SLOT_COLLISION: (&str, &str, Level) = (
    "Slot collision",
    "Two controllers of this hand are awake on the same dongle slot.",
    Level::Warning,
);

/// Whether two controllers of this hand are colliding on the same FreeTouch dongle reply slot.
pub fn hand_slot_collision(hand: &Value) -> bool {
    hand["slot_collision"] == true
}

/// A controller's state from its `status.hands[i]` entry: as `controller`, except that a
/// silent hand the daemon knows has no controller paired to this radio reads "Not paired".
/// That is only said when another radio has paired controllers or the setup is not yet
/// calibrated (`calibrated_setup`): otherwise a silent controller is almost surely asleep.
pub fn hand_state(
    hand: &Value,
    status: &Value,
    calibrated_setup: bool,
) -> Option<(&'static str, &'static str, Level)> {
    if hand_slot_collision(hand) {
        return Some(SLOT_COLLISION);
    }
    let flags = hand["flags"].as_u64()?;
    let other_radio = status["radio"]["paired_radios"]
        .as_array()
        .is_some_and(|r| !r.is_empty());
    let unpaired = flags & 1 == 0 && hand["paired"] == false && (other_radio || !calibrated_setup);
    Some(if unpaired {
        NOT_PAIRED
    } else {
        controller(flags)
    })
}

/// Which hands have a controller paired to the radio in use, as "Left, Right", or "None
/// recorded"; `None` from a daemon that does not say.
pub fn paired_hands(status: &Value) -> Option<&'static str> {
    let paired: Vec<bool> = (0..2)
        .map(|i| status["hands"][i]["paired"].as_bool())
        .collect::<Option<_>>()?;
    Some(match paired[..] {
        [true, true] => "Left, Right",
        [true, false] => "Left",
        [false, true] => "Right",
        _ => "None recorded",
    })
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

/// The radio choice in effect: `CV1TOUCH_RADIO` when set, else the saved one.
pub fn effective_radio_mode(status: &Value) -> Option<&str> {
    radio_mode_override(status).or_else(|| radio_mode(status))
}

/// Which radios are plugged in, `(headset, dongle)`, from `radio.detected`; None from an
/// older daemon that does not report it.
pub fn radio_detected(status: &Value) -> Option<(bool, bool)> {
    let detected = status["radio"]["detected"].as_array()?;
    let has = |name: &str| detected.iter().any(|d| d == name);
    Some((has("headset"), has("dongle")))
}

/// Why a plugged-in FreeTouch dongle could not be opened.
pub fn radio_dongle_error(status: &Value) -> Option<&str> {
    status["radio"]["dongle_error"].as_str()
}

/// The open radio's plain name: `Rift CV1 headset` or `FreeTouch dongle`.
pub fn radio_name(status: &Value) -> Option<&'static str> {
    match radio_kind(status)? {
        "freetouch" => Some("FreeTouch dongle"),
        "headset" => Some("Rift CV1 headset"),
        _ => None,
    }
}

/// The plain name of a radio choice (`auto`, `headset` or `dongle`).
pub fn radio_mode_label(mode: &str) -> &str {
    match mode {
        "auto" => "Automatic",
        "headset" => "Rift CV1 headset",
        "dongle" => "FreeTouch dongle",
        other => other,
    }
}

/// A hand's radio slot on a FreeTouch dongle (1 to 4), while it is active.
pub fn hand_slot(hand: &Value) -> Option<u64> {
    hand["slot"].as_u64()
}

/// A hand's received signal strength in dBm on a FreeTouch dongle, while it is active.
pub fn hand_rssi(hand: &Value) -> Option<i64> {
    hand["rssi_dbm"].as_i64()
}

/// Whether the daemon does without the Rift headset: a dongle is the radio, the dongle is
/// chosen, or the choice is automatic and only a dongle is plugged in.
pub fn headset_unused(status: &Value) -> bool {
    is_freetouch_dongle(status)
        || match effective_radio_mode(status) {
            Some("dongle") => true,
            Some("auto") => radio_detected(status) == Some((false, true)),
            _ => false,
        }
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

/// Whether a failing doctor check only fails for want of the Rift headset while the daemon
/// does without it: a working dongle makes both headset checks moot, and a headset that is not
/// used makes its USB check moot. The `headset` check also carries dongle errors, so it is
/// never moot while no radio is open.
pub fn headset_check_moot(check: &Value, status: Option<&Value>) -> bool {
    let Some(status) = status else {
        return false;
    };
    check["ok"] == false
        && match check["name"].as_str() {
            Some("headset") => is_freetouch_dongle(status),
            Some("headset_usb") => headset_unused(status),
            _ => false,
        }
}

/// The controllers' radio's state when none can be used, for the headline. None while one is
/// open.
pub fn radio_problem(snap: &Snapshot) -> Option<&'static str> {
    if let Some(status) = &snap.status {
        if matches!(radio_kind(status), Some("headset" | "freetouch"))
            || status["rift"]["open"] == true
        {
            return None;
        }
        let detected = radio_detected(status);
        match effective_radio_mode(status) {
            Some("dongle") => {
                return Some(
                    if matches!(detected, Some((_, true))) || radio_dongle_error(status).is_some() {
                        "Dongle unavailable"
                    } else {
                        "Dongle unplugged"
                    },
                );
            }
            Some("auto") => match detected {
                Some((false, false)) => return Some("No controller radio"),
                Some((false, true)) => return Some("Dongle unavailable"),
                _ => {}
            },
            _ => {}
        }
    }
    headset_problem(snap)
}

/// The headset's state when it can't be used: unplugged (doctor's USB check failed), or the
/// daemon's last open of it failed (`rift` in its status).
fn headset_problem(snap: &Snapshot) -> Option<&'static str> {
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

    /// A silent controller is asleep unless the daemon knows this radio has none paired, and
    /// even then only says so when another radio has them or the setup is new.
    #[test]
    fn silent_controllers_are_asleep_unless_known_unpaired() {
        assert_eq!(controller(0), controller(17));
        assert!(!controller(0).1.contains("pair"));
        let hand = |paired: Value| json!({"flags": 0, "paired": paired});
        let status = json!({"radio": {"paired_radios": []}});
        let other = json!({"radio": {"paired_radios": ["headset"]}});
        let state = |h: &Value, s: &Value, c| hand_state(h, s, c).unwrap().0;
        assert_eq!(state(&hand(json!(true)), &other, false), "Asleep");
        assert_eq!(state(&hand(Value::Null), &other, false), "Asleep");
        assert_eq!(state(&hand(json!(false)), &status, true), "Asleep");
        assert_eq!(state(&hand(json!(false)), &json!({}), true), "Asleep");
        assert_eq!(state(&hand(json!(false)), &status, false), "Not paired");
        assert_eq!(state(&hand(json!(false)), &other, true), "Not paired");
        let awake = json!({"flags": 7, "paired": false});
        assert_eq!(state(&awake, &other, true), "Tracking");
        assert_eq!(hand_state(&json!({}), &other, true), None);
    }

    #[test]
    fn paired_hands_from_status() {
        let s = |l: Value, r: Value| json!({"hands": [{"paired": l}, {"paired": r}]});
        assert_eq!(
            paired_hands(&s(json!(true), json!(true))),
            Some("Left, Right")
        );
        assert_eq!(paired_hands(&s(json!(false), json!(true))), Some("Right"));
        assert_eq!(
            paired_hands(&s(json!(false), json!(false))),
            Some("None recorded")
        );
        assert_eq!(paired_hands(&s(json!(true), Value::Null)), None);
    }

    #[test]
    fn headset_problem_from_doctor_or_status() {
        let mut snap = Snapshot::default();
        assert_eq!(radio_problem(&snap), None);
        snap.status = Some(json!({"rift": {"open": false, "error": "no Rift CV1 found"}}));
        assert_eq!(radio_problem(&snap), Some("Headset unavailable"));
        snap.doctor = Some(json!({"checks": [{"name": "headset_usb", "ok": false}]}));
        assert_eq!(radio_problem(&snap), Some("Headset unplugged"));
        snap.status = Some(json!({"rift": {"open": true, "error": null}}));
        assert_eq!(radio_problem(&snap), None, "open now outranks older checks");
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
        assert_eq!(radio_problem(&snap), None);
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
        assert_eq!(radio_problem(&snap), None, "the headset is open");
        snap.status =
            Some(json!({"rift": {"open": false}, "radio": {"kind": null, "mode": "headset"}}));
        assert_eq!(radio_problem(&snap), Some("Headset unplugged"));
        snap.status = Some(json!({"radio": {"kind": null, "mode": "dongle"}}));
        assert_eq!(
            radio_problem(&snap),
            Some("Dongle unplugged"),
            "the dongle is chosen"
        );
    }

    #[test]
    fn radio_problem_follows_the_effective_choice_and_detection() {
        let snap = |radio: Value| Snapshot {
            status: Some(json!({"rift": {"open": false}, "radio": radio})),
            doctor: Some(json!({"checks": [{"name": "headset_usb", "ok": false}]})),
            ..Default::default()
        };
        for (radio, expected) in [
            (json!({"kind": "freetouch", "mode": "dongle"}), None),
            (json!({"kind": "headset", "mode": "auto"}), None),
            (
                json!({"kind": null, "mode": "dongle", "detected": []}),
                Some("Dongle unplugged"),
            ),
            (
                json!({"kind": null, "mode": "dongle", "detected": ["dongle"]}),
                Some("Dongle unavailable"),
            ),
            (
                json!({"kind": null, "mode": "dongle", "dongle_error": "permission denied"}),
                Some("Dongle unavailable"),
            ),
            (
                json!({"kind": null, "mode": "headset", "mode_override": "dongle"}),
                Some("Dongle unplugged"),
            ),
            (
                json!({"kind": null, "mode": "auto", "detected": []}),
                Some("No controller radio"),
            ),
            (
                json!({"kind": null, "mode": "auto", "detected": ["dongle"]}),
                Some("Dongle unavailable"),
            ),
            (
                json!({"kind": null, "mode": "auto", "detected": ["headset", "dongle"]}),
                Some("Headset unplugged"),
            ),
            (
                json!({"kind": null, "mode": "auto"}),
                Some("Headset unplugged"),
            ),
            (
                json!({"kind": null, "mode": "headset", "detected": ["dongle"]}),
                Some("Headset unplugged"),
            ),
        ] {
            assert_eq!(radio_problem(&snap(radio.clone())), expected, "{radio}");
        }
    }

    #[test]
    fn effective_mode_and_headset_use_respect_the_override() {
        let status = |radio: Value| json!({"radio": radio});
        let forced = status(json!({"kind": null, "mode": "headset", "mode_override": "dongle"}));
        assert_eq!(effective_radio_mode(&forced), Some("dongle"));
        assert!(headset_unused(&forced));
        let forced = status(json!({"kind": null, "mode": "dongle", "mode_override": "headset"}));
        assert_eq!(effective_radio_mode(&forced), Some("headset"));
        assert!(!headset_unused(&forced));
        let auto = status(json!({"kind": null, "mode": "auto", "detected": ["dongle"]}));
        assert_eq!(radio_detected(&auto), Some((false, true)));
        assert!(headset_unused(&auto));
        let auto = status(json!({"kind": null, "mode": "auto", "detected": ["headset", "dongle"]}));
        assert_eq!(radio_detected(&auto), Some((true, true)));
        assert!(!headset_unused(&auto));
        assert_eq!(radio_detected(&status(json!({"mode": "auto"}))), None);
        assert_eq!(effective_radio_mode(&json!({})), None);
    }

    /// The `headset` check carries dongle errors: with no radio open it is never hidden.
    #[test]
    fn headset_check_moot_keeps_real_dongle_errors() {
        let headset = |detail: &str| json!({"name": "headset", "ok": false, "detail": detail});
        let usb = json!({"name": "headset_usb", "ok": false});
        let waiting = json!({"radio": {"kind": null, "mode": "dongle", "dongle_error": "busy"}});
        for detail in [
            "waiting for a FreeTouch dongle",
            "cannot open the FreeTouch dongle: busy",
        ] {
            assert!(!headset_check_moot(&headset(detail), Some(&waiting)));
            assert_eq!(
                problems(&json!({"checks": [headset(detail)]}), Some(&waiting)).len(),
                1
            );
        }
        assert!(
            headset_check_moot(&usb, Some(&waiting)),
            "the headset is not used"
        );
        let open = json!({"radio": {"kind": "freetouch", "mode": "auto"}});
        assert!(headset_check_moot(
            &headset("no Rift CV1 found"),
            Some(&open)
        ));
        assert!(headset_check_moot(&usb, Some(&open)));
        let rift = json!({"radio": {"kind": null, "mode": "headset"}});
        assert!(!headset_check_moot(&usb, Some(&rift)));
        assert!(!headset_check_moot(&usb, None));
        let passing = json!({"name": "headset_usb", "ok": true});
        assert!(!headset_check_moot(&passing, Some(&open)));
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
        assert_eq!(controller(0).0, "Asleep");
        assert_eq!(controller(17).0, "Asleep");
        assert_eq!(controller(3).0, "Rotation only");
        assert_eq!(controller(11).0, "Radio gap");
        assert_eq!(
            controller(7),
            ("Tracking", "Position tracked.", Level::Good)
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
