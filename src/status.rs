// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Text rendering of the live status board (`cv1touch status`).

use std::collections::{BTreeSet, HashMap};

use crate::hand::{
    BTN_A, BTN_B, BTN_STICK, BTN_SYSTEM, BTN_X, BTN_Y, FLAG_ASLEEP, FLAG_CALIBRATED,
    FLAG_CONNECTED, FLAG_POSITION, FLAG_RADIO_GAP, TOUCH_A, TOUCH_B, TOUCH_STICK, TOUCH_THUMBREST,
    TOUCH_TRIGGER, TOUCH_X, TOUCH_Y,
};
use crate::shm::{serial_str, ControllerState, SensorStatus};

const BUTTONS: [(&str, u32); 6] = [
    ("A", BTN_A),
    ("B", BTN_B),
    ("X", BTN_X),
    ("Y", BTN_Y),
    ("system", BTN_SYSTEM),
    ("stick", BTN_STICK),
];
const TOUCHES: [(&str, u32); 7] = [
    ("A", TOUCH_A),
    ("B", TOUCH_B),
    ("X", TOUCH_X),
    ("Y", TOUCH_Y),
    ("trigger", TOUCH_TRIGGER),
    ("stick", TOUCH_STICK),
    ("thumbrest", TOUCH_THUMBREST),
];
const HAND_NAMES: [&str; 2] = ["left", "right"];

/// One identity for serials from calibration, USB enumeration, daemon diagnostics and the
/// `--ignore-sensor` option. The native engine ignores ASCII letter case when it matches serials,
/// so everything on the Rust side does too; each source keeps the spelling it reported.
pub fn sensor_identity(serial: &str) -> String {
    serial.to_ascii_uppercase()
}

/// Whether two serials name the same sensor.
pub fn same_sensor(a: &str, b: &str) -> bool {
    a.eq_ignore_ascii_case(b)
}

/// Released analysis-buffer counters, retained for setup and older daemons' board rates.
pub fn frame_counters(value: &serde_json::Value) -> HashMap<String, u64> {
    sensor_counters(value, "frames")
}

/// Frames delivered by the camera, before analysis queues or locks can delay them.
pub fn received_frame_counters(value: &serde_json::Value) -> HashMap<String, u64> {
    sensor_counters(value, "frames_received")
}

/// The capability flag distinguishes an empty modern sensor list from an older daemon.
pub fn has_received_frame_counters(value: &serde_json::Value) -> bool {
    value["sensor_frames_received"] == true
        || value["sensors"]
            .as_array()
            .is_some_and(|sensors| sensors.iter().any(|s| s.get("frames_received").is_some()))
}

/// The producing stage matters: counts from different stages are never comparable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VideoCounterKind {
    RawReceived,
    JpegDecoded,
    LegacyReceived,
    LegacyReleased,
}

impl VideoCounterKind {
    fn label(self) -> &'static str {
        match self {
            Self::RawReceived => "received frames/s",
            Self::JpegDecoded => "decoded frames/s",
            Self::LegacyReceived | Self::LegacyReleased => "video frames/s",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VideoFrameCounter {
    pub kind: VideoCounterKind,
    pub value: u64,
}

impl VideoFrameCounter {
    pub fn advanced_from(self, previous: Self) -> bool {
        self.kind == previous.kind && frames_advanced(previous.value, self.value)
    }
}

/// Raw capture or accepted JPEG decoding, selected only by explicit format metadata.
/// Unknown formats and unavailable JPEG decoding never fall back to payload counts.
pub fn video_frame_counters(value: &serde_json::Value) -> HashMap<String, VideoFrameCounter> {
    value["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|s| {
            let (kind, field) = match s["video_format"].as_str()? {
                "raw" => (VideoCounterKind::RawReceived, "frames_received"),
                "jpeg" => (VideoCounterKind::JpegDecoded, "frames_decoded"),
                _ => return None,
            };
            Some((
                sensor_identity(s["serial"].as_str()?),
                VideoFrameCounter {
                    kind,
                    value: s[field].as_u64()?,
                },
            ))
        })
        .collect()
}

/// Legacy rates remain visible, explicitly labelled, but never prove usable video.
/// A modern camera with an unavailable counter stays unavailable rather than showing zero.
pub fn board_frame_counters(value: &serde_json::Value) -> HashMap<String, VideoFrameCounter> {
    let mut counters = video_frame_counters(value);
    let received = has_received_frame_counters(value);
    for sensor in value["sensors"].as_array().into_iter().flatten() {
        if value["sensor_video_quality"] == true || sensor.get("video_format").is_some() {
            continue;
        }
        let (kind, field) = if received {
            (VideoCounterKind::LegacyReceived, "frames_received")
        } else {
            (VideoCounterKind::LegacyReleased, "frames")
        };
        if let (Some(serial), Some(count)) = (sensor["serial"].as_str(), sensor[field].as_u64()) {
            counters.insert(
                sensor_identity(serial),
                VideoFrameCounter { kind, value: count },
            );
        }
    }
    counters
}

fn video_context(value: &serde_json::Value) -> serde_json::Value {
    let calibrated = value["calibrated_sensors"].as_array().map(|s| {
        s.iter()
            .filter_map(|s| s.as_str())
            .map(sensor_identity)
            .collect::<std::collections::BTreeSet<_>>()
    });
    serde_json::json!([
        value["generation"],
        value["mode"],
        value["engine_ready"],
        calibrated
    ])
}

pub struct VideoDropNote {
    pub serial: String,
    pub count: u64,
}

impl VideoDropNote {
    pub fn warning(&self) -> bool {
        self.count >= 3
    }

    pub fn text(&self) -> String {
        let cause = if self.warning() {
            " (check the USB cable and available USB bandwidth)"
        } else {
            ""
        };
        format!(
            "{} discarded {} damaged image{} between video samples{cause}",
            self.serial,
            self.count,
            if self.count == 1 { "" } else { "s" }
        )
    }
}

/// Independent candidate rejection deltas. Never subtract them from capture/decode counts.
pub fn video_drop_notes(
    previous: &serde_json::Value,
    current: &serde_json::Value,
) -> Vec<VideoDropNote> {
    if previous["engine_ready"] == false
        || current["engine_ready"] == false
        || video_context(previous) != video_context(current)
    {
        return Vec::new();
    }
    let old = video_frame_counters(previous);
    let new = video_frame_counters(current);
    let before = sensor_counters(previous, "frames_dropped");
    sensor_counters(current, "frames_dropped")
        .into_iter()
        .filter_map(|(serial, count)| {
            let (a, b) = old.get(&serial).zip(new.get(&serial))?;
            if a.kind != b.kind || b.value < a.value {
                return None;
            }
            let delta = count.checked_sub(*before.get(&serial)?)?;
            (delta != 0).then_some(VideoDropNote {
                serial,
                count: delta,
            })
        })
        .collect()
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SensorRates {
    pub video: Option<(VideoCounterKind, f64)>,
    pub fixes: [f64; 2],
}

#[derive(Default)]
pub struct VideoRateHistory {
    context: Option<serde_json::Value>,
    sensors: HashMap<String, (Option<VideoCounterKind>, RateTracker)>,
}

impl VideoRateHistory {
    pub fn update(
        &mut self,
        now_ns: u64,
        generation: u64,
        sensors: &[SensorStatus],
        status: Option<&serde_json::Value>,
    ) -> HashMap<String, SensorRates> {
        let context = status.map_or_else(|| serde_json::json!([generation, "shm"]), video_context);
        if self.context.as_ref() != Some(&context) {
            self.sensors.clear();
            self.context = Some(context);
        }
        let counters = status.map(board_frame_counters);
        let mut rates = HashMap::new();
        let mut active = std::collections::HashSet::new();
        for sensor in sensors {
            let serial = serial_str(sensor);
            let key = sensor_identity(&serial);
            active.insert(key.clone());
            let counter = counters.as_ref().map_or(
                Some(VideoFrameCounter {
                    kind: VideoCounterKind::LegacyReleased,
                    value: u64::from(sensor.frames),
                }),
                |c| c.get(&key).copied(),
            );
            let kind = counter.map(|c| c.kind);
            let entry = self
                .sensors
                .entry(key)
                .or_insert_with(|| (kind, RateTracker::new(2_000_000_000)));
            if entry.0 != kind {
                *entry = (kind, RateTracker::new(2_000_000_000));
            }
            let [video, left, right] = entry.1.update(
                now_ns,
                [
                    counter.map_or(0, |c| c.value),
                    u64::from(sensor.pose_fixes[0]),
                    u64::from(sensor.pose_fixes[1]),
                ],
            );
            rates.insert(
                serial,
                SensorRates {
                    video: kind.map(|kind| (kind, video)),
                    fixes: [left, right],
                },
            );
        }
        self.sensors.retain(|serial, _| active.contains(serial));
        rates
    }
}

fn sensor_counters(value: &serde_json::Value, field: &str) -> HashMap<String, u64> {
    value["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|s| Some((sensor_identity(s["serial"].as_str()?), s[field].as_u64()?)))
        .collect()
}

/// Received counters are 64-bit. Any decrease, including an older u32 wrap, starts a new sample.
pub fn frames_advanced(previous: u64, current: u64) -> bool {
    current > previous
}

/// Decode the complete sensor list from control JSON, independently of the
/// fixed-size compatibility block in controller shared memory.
pub fn sensors_from_status(value: &serde_json::Value) -> Result<Vec<SensorStatus>, String> {
    #[derive(serde::Deserialize)]
    struct SensorSummary {
        serial: String,
        placed: u32,
        frames: u32,
        fixes: [u32; 2],
    }
    let entries: Vec<SensorSummary> = serde_json::from_value(value["sensors"].clone())
        .map_err(|e| format!("invalid sensor diagnostics: {e}"))?;
    if value["sensor_total"]
        .as_u64()
        .is_some_and(|n| n != entries.len() as u64)
    {
        return Err("sensor count disagrees with the complete sensor list".into());
    }
    entries
        .into_iter()
        .map(|s| {
            if s.serial.is_empty() || s.serial.len() >= 32 || s.serial.contains('\0') {
                return Err("invalid sensor serial in diagnostics".into());
            }
            let mut out = SensorStatus {
                placed: s.placed,
                frames: s.frames,
                pose_fixes: s.fixes,
                ..Default::default()
            };
            crate::shm::set_serial(&mut out, &s.serial);
            Ok(out)
        })
        .collect()
}

/// Pending sensors are not in the engine's roster yet; keep the reason visible until pickup.
/// `explained` holds the identities whose reason the same surface already shows, in its sensor
/// video line: each reason is given once.
pub fn sensor_hotplug_note(
    value: &serde_json::Value,
    explained: &BTreeSet<String>,
) -> Option<String> {
    hotplug_note(&unexplained_pending(value, explained), value)
}

/// While SteamVR tracks the headset from a base station no headset registration measured
/// (`alignment.unmeasured_base`), what doctor and the status board say about it: restarting
/// SteamVR fixes it when cv1touch has pinned a measured station for its next start
/// (`alignment.base_pin`), else a new headset recording does.
pub fn unmeasured_base_note(value: &serde_json::Value) -> Option<String> {
    let b = value["alignment"]["unmeasured_base"].as_str()?;
    let pin = &value["alignment"]["base_pin"];
    match pin["base"].as_str() {
        Some(p) if p != b && pin["owner"] == "cv1touch" => Some(format!("SteamVR tracks the headset from base station {b}, which no headset alignment measured, so the controllers can appear centimeters off: restart SteamVR to fix it (it then starts from base station {p}, which is measured)")),
        _ => Some(format!("SteamVR tracks the headset from base station {b}, which no headset alignment measured, so the controllers can appear centimeters off: {} while SteamVR tracks the headset from {b}", crate::track::repose::redo_headset(cfg!(windows)))),
    }
}

/// What the daemon's status says the controllers' radio is (`radio.kind`), for `status`, `doctor`
/// and `setup`: None for the Rift headset, or while no engine is open.
pub fn dongle_note(value: &serde_json::Value) -> Option<String> {
    (value["radio"]["kind"] == "freetouch").then(|| {
        format!(
            "The controllers' radio is a FreeTouch dongle (firmware {}), not a Rift headset. The sensors' camera exposures are timed from the dongle's clock, so controller position starts a few seconds after the sensors' video does.",
            value["radio"]["firmware"].as_str().unwrap_or("unknown")
        )
    })
}

/// doctor's radio check while a FreeTouch dongle is the controllers' radio: its firmware, and
/// whether that is newer than this version was made for or the dongle has recovered from radio
/// faults.
pub fn dongle_check_note(value: &serde_json::Value) -> Option<String> {
    let radio = &value["radio"];
    (radio["kind"] == "freetouch").then(|| {
        let mut note = format!(
            "the FreeTouch dongle (firmware {}) is the controllers' radio",
            radio["firmware"].as_str().unwrap_or("unknown")
        );
        if radio["firmware_newer"] == true {
            note.push_str(&format!(
                "; its firmware is newer than the {} this version of cv1touch was made for: if the controllers misbehave, run cv1touch report and attach the file it writes to your bug report",
                crate::dongle::firmware_text(crate::dongle::KNOWN_FIRMWARE)
            ));
        }
        if let Some(n) = radio["faults"].as_u64().filter(|&n| n > 0) {
            note.push_str(&format!(
                "; it has recovered from {n} radio fault{} since cv1touchd opened it",
                if n == 1 { "" } else { "s" }
            ));
        }
        note
    })
}

/// What to do about two controllers awake on one FreeTouch dongle slot. With more controllers
/// paired to the dongle than its four slots (`shared`), some have to share one.
pub fn slot_collision_advice(shared: bool) -> &'static str {
    if shared {
        "the dongle has more controllers than its four slots, so some share one; tracking settles once one of them sleeps (~1 min)"
    } else {
        "tracking settles once the spare sleeps (~1 min), or re-pair one with cv1touch pair so each gets its own slot"
    }
}

/// Warning note when two controllers are colliding on the same FreeTouch dongle reply slot, from
/// `status.hands[].slot_collision` and `status.radio.slots_shared`.
pub fn dongle_slot_collision_note(value: &serde_json::Value) -> Option<String> {
    let parts: Vec<String> = (0..2)
        .filter_map(|h| {
            let hand = &value["hands"][h];
            (hand["slot_collision"] == true).then(|| match hand["slot"].as_u64() {
                Some(slot) => format!("{} (slot {slot})", HAND_NAMES[h]),
                None => HAND_NAMES[h].to_owned(),
            })
        })
        .collect();
    (!parts.is_empty()).then(|| {
        format!(
            "two controllers are awake on the same FreeTouch dongle slot ({}); {}",
            parts.join(" and "),
            slot_collision_advice(value["radio"]["slots_shared"] == true)
        )
    })
}

/// While SteamVR's headset is another than the one the controllers were lined up with, or the
/// same non-Lighthouse headset started a new tracking universe (`alignment.headset`,
/// `align::Registration::headset_match`), what doctor and the status board say about it, with the
/// way to line them up again.
pub fn other_headset_note(value: &serde_json::Value) -> Option<String> {
    let align = if cfg!(windows) {
        "open cv1touch from the Start menu, choose Align controllers to headset (15 s)"
    } else {
        crate::track::repose::redo_headset(false)
    };
    match value["alignment"]["headset"].as_str() {
        Some("other") => Some(format!(
            "SteamVR's headset is not the one the controllers were aligned with, so they appear away from your hands. To align them with this headset, {align}, and follow its steps"
        )),
        Some("universe_changed") => Some(format!(
            "SteamVR started a new tracking space for this headset, so the controllers may appear away from your hands. If they do not align, {align}, and follow its steps"
        )),
        _ => None,
    }
}

/// While SteamVR waits for the base station its settings name before it tracks the headset
/// (`alignment.base_pin.waiting_for`), what doctor and the status board say about it. cv1touch
/// removes its own pin then (`base_pin::decide`), so a restart lets SteamVR pick another station;
/// a value the user set stays until they remove it.
pub fn base_pin_note(value: &serde_json::Value) -> Option<String> {
    let pin = &value["alignment"]["base_pin"];
    let p = pin["waiting_for"].as_str()?;
    if pin["base"] == p && pin["owner"] == "user" {
        return Some(format!("SteamVR is waiting to see base station {p} before it tracks the headset, because your SteamVR settings tell it to start from that one. If {p} is switched off, quit SteamVR, delete \"primarybasestation\" from the \"driver_lighthouse\" section of steamvr.vrsettings in Steam's config folder, and start SteamVR again"));
    }
    Some(format!("SteamVR is waiting to see base station {p} before it tracks the headset. If {p} is switched off, restart SteamVR: it then picks another base station"))
}

/// The daemon's note on two sensors that moved relative to each other when it could not tell
/// which one moved (`sensor_pair_unsure`).
pub fn pair_unsure_note(value: &serde_json::Value) -> Option<String> {
    let pair = &value["sensor_pair_unsure"];
    let sensors = pair["sensors"].as_array()?;
    let name = |i: usize| sensors.get(i).and_then(|s| s.as_str()).unwrap_or("?");
    Some(crate::track::repose::pair_unsure_advice(
        name(0),
        name(1),
        pair["moved_mm"].as_f64().unwrap_or(0.0),
        pair["turned_deg"].as_f64().unwrap_or(0.0),
    ))
}

/// The daemon's note on base stations whose light moved in two or more sensors
/// (`moved_base_stations`, calibration world frame in metres).
pub fn moved_station_note(value: &serde_json::Value) -> Option<String> {
    let at: Vec<String> = value["moved_base_stations"]
        .as_array()?
        .iter()
        .filter_map(|p| {
            let p: Vec<f64> = p.as_array()?.iter().filter_map(|v| v.as_f64()).collect();
            (p.len() == 3).then(|| format!("({:.1}, {:.1}, {:.1}) m", p[0], p[1], p[2]))
        })
        .collect();
    if at.is_empty() {
        return None;
    }
    Some(format!(
        "a base station, or another infrared light, near {} seems to have moved: its light shifted in two or more sensors. If the controllers sit off where SteamVR shows them, {}",
        at.join(" and another near "),
        crate::track::repose::redo_headset(cfg!(windows))
    ))
}

/// What every surface says when the Rift CV1 headset is not on USB.
pub const RIFT_UNPLUGGED: &str = "The Rift CV1 headset is not connected. Plug in its USB cable.";

/// The controllers' sleep, in words, while a FreeTouch dongle is their radio and they are let
/// sleep after `seconds` without moving: the dongle can only keep them awake or let them sleep on
/// their own timeout, so the setting applies with the headset only.
pub fn dongle_controller_sleep(seconds: u32) -> String {
    format!("controllers sleep after about 60 s without moving (their own timeout: a FreeTouch dongle can only keep them awake or not; {seconds} s applies with the headset)")
}

/// What every surface says when, with the radio on auto, neither radio is on USB.
pub const NO_RADIO: &str =
    "No controller radio is connected. Plug in the Rift CV1 headset or a FreeTouch dongle.";

/// The controller radios on USB as the daemon last listed them (`radio.detected`), as
/// (headset, FreeTouch dongle); None from a daemon that does not say.
pub fn radios_detected(value: &serde_json::Value) -> Option<(bool, bool)> {
    let detected = value["radio"]["detected"].as_array()?;
    let has = |kind: &str| detected.iter().any(|k| k == kind);
    Some((has("headset"), has("dongle")))
}

/// Why the daemon cannot reach the controllers' radio (`rift` in its status): its last open
/// failed. Worded for the radio it was set to (`radio.mode`, or `radio.mode_override` from
/// `CV1TOUCH_RADIO`) and, on auto, for the radios on USB (`radio.detected`) and why a dongle
/// would not open (`radio.dongle_error`): the headset for a daemon that does not say. None while
/// a radio is open, before its first open, or from a daemon that does not say.
pub fn rift_problem(value: &serde_json::Value) -> Option<String> {
    let radio = &value["radio"];
    if radio["kind"].is_string() {
        return None;
    }
    let rift = &value["rift"];
    let e = (rift["open"] == false)
        .then(|| rift["error"].as_str())
        .flatten()?;
    let mode = radio["mode_override"]
        .as_str()
        .or_else(|| radio["mode"].as_str());
    let dongle_error = radio["dongle_error"].as_str();
    let cannot_open = |why: &str| format!("cv1touchd cannot open the FreeTouch dongle: {why}");
    Some(match (mode, radios_detected(value)) {
        (Some("dongle"), _) => match dongle_error {
            Some(why) => cannot_open(why),
            None if e.starts_with("waiting for") => e.to_owned(),
            None => cannot_open(e),
        },
        (Some("auto"), Some((false, false))) => NO_RADIO.to_owned(),
        (Some("auto"), Some((false, true))) => cannot_open(dongle_error.unwrap_or(e)),
        (Some("auto"), _) => format!(
            "waiting for the controllers' radio (Rift CV1 headset or FreeTouch dongle): {e}"
        ),
        _ => format!("cv1touchd cannot open the Rift CV1 headset: {e}"),
    })
}

/// Why the daemon could not load the saved sensor calibration at startup, and so runs with
/// provisional placement (`calibration_error` in its status).
pub fn calibration_error(value: &serde_json::Value) -> Option<&str> {
    value["calibration_error"].as_str()
}

/// The doctor's `sensor_hotplug` check: whether it passes, and the note. A sensor the engine is
/// opening, one waiting for the headset the engine opens with (until opening it has failed), or one whose USB change is still
/// settling needs nothing of its own; one the engine could not open (`open_failed`), or that must
/// be plugged in again, does.
pub fn sensor_hotplug_check(
    value: &serde_json::Value,
    explained: &BTreeSet<String>,
) -> Option<(bool, String)> {
    let pending = unexplained_pending(value, explained);
    let note = hotplug_note(&pending, value)?;
    let in_progress = value["sensor_hotplug"]["scan_error"].is_null()
        && pending.iter().all(|s| {
            matches!(s["state"].as_str(), Some("opening" | "checking_usb"))
                || (s["state"] == "waiting_headset" && rift_problem(value).is_none())
        });
    Some((in_progress, note))
}

fn unexplained_pending<'a>(
    value: &'a serde_json::Value,
    explained: &BTreeSet<String>,
) -> Vec<&'a serde_json::Value> {
    value["sensor_hotplug"]["pending"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|s| {
            s["serial"]
                .as_str()
                .is_none_or(|serial| !explained.contains(&sensor_identity(serial)))
        })
        .collect()
}

fn hotplug_note(pending: &[&serde_json::Value], value: &serde_json::Value) -> Option<String> {
    let mut notes: Vec<String> = pending
        .iter()
        .filter_map(|s| {
            Some(format!(
                "Sensor {}: {}",
                s["serial"].as_str()?,
                s["detail"].as_str()?
            ))
        })
        .collect();
    if let Some(error) = value["sensor_hotplug"]["scan_error"].as_str() {
        notes.push(format!("Could not check for plugged-in sensors: {error}"));
    }
    (!notes.is_empty()).then(|| notes.join("\n"))
}

/// Whether the daemon suspended sensor video because the controllers and everything else that
/// uses it are idle.
pub fn video_suspended(value: &serde_json::Value) -> bool {
    value["video_suspended"] == true
}

/// Whether sensor `serial` is connected and asleep with the daemon's sensor video suspended.
/// The daemon does not mark a sensor it knows is unplugged, and a known stream fault is not
/// excused by sleep.
pub fn sensor_asleep(value: &serde_json::Value, serial: &str) -> bool {
    video_suspended(value)
        && value["sensors"].as_array().is_some_and(|sensors| {
            sensors.iter().any(|s| {
                s["video_suspended"] == true
                    && s.get("stream_health").is_none()
                    && s["serial"]
                        .as_str()
                        .is_some_and(|found| same_sensor(found, serial))
            })
        })
}

/// The board line while sensor video is asleep, fast or deep (`video_sleep_state`).
pub fn video_suspended_note(value: &serde_json::Value) -> Option<String> {
    video_suspended(value).then(|| {
        let how = match value["video_sleep_state"].as_str() {
            Some("deep") => "deep sleep, ",
            Some("fast") => "fast sleep, ",
            _ => "",
        };
        format!("sensors asleep ({how}controllers idle): video resumes when a controller wakes")
    })
}

/// Live stream health warnings for open sensors (`stream_health` / `stream_detail` on each
/// sensor in status JSON), excluding any sensor whose reason the same surface already gave.
pub fn sensor_stream_health_note(
    value: &serde_json::Value,
    explained: &BTreeSet<String>,
) -> Option<String> {
    stream_health_note(&unexplained_stream_health(value, explained))
}

/// Doctor check for open sensors with a live stream health problem not already explained by
/// `sensor_streams`: recovering sensors pass (in progress); wedged sensors fail with replug advice.
pub fn sensor_stream_health_check(
    value: &serde_json::Value,
    explained: &BTreeSet<String>,
) -> Option<(bool, String)> {
    let entries = unexplained_stream_health(value, explained);
    let note = stream_health_note(&entries)?;
    let recovering = entries
        .iter()
        .all(|s| s["stream_health"].as_str() == Some("recovering"));
    Some((recovering, note))
}

fn unexplained_stream_health<'a>(
    value: &'a serde_json::Value,
    explained: &BTreeSet<String>,
) -> Vec<&'a serde_json::Value> {
    value["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|s| {
            s["stream_health"].as_str().is_some()
                && s["stream_detail"].as_str().is_some()
                && s["serial"]
                    .as_str()
                    .is_some_and(|serial| !explained.contains(&sensor_identity(serial)))
        })
        .collect()
}

fn stream_health_note(entries: &[&serde_json::Value]) -> Option<String> {
    let notes: Vec<String> = entries
        .iter()
        .filter_map(|s| {
            Some(format!(
                "Sensor {}: {}",
                s["serial"].as_str()?,
                s["stream_detail"].as_str()?
            ))
        })
        .collect();
    (!notes.is_empty()).then(|| notes.join("\n"))
}

fn state_text(s: &ControllerState) -> &'static str {
    if s.flags & FLAG_CALIBRATED == 0 {
        "not heard from yet: press a button on it"
    } else if s.flags & FLAG_ASLEEP != 0 {
        "asleep"
    } else if s.flags & FLAG_CONNECTED == 0 {
        "standby / out of range"
    } else if s.flags & FLAG_RADIO_GAP != 0 {
        "radio silent: held as it was"
    } else if s.flags & FLAG_POSITION != 0 {
        "6DoF"
    } else {
        "rotation only (no optical fix)"
    }
}

/// The battery level the controller sent last, while it is on: the radio carries it only from an
/// awake controller, so the level of one asleep or out of range would be old news. A controller
/// that has just fallen asleep stays connected while its pose is held, so both flags are read.
pub fn battery_percent(s: &ControllerState) -> Option<i32> {
    let on = s.flags & (FLAG_CONNECTED | FLAG_ASLEEP) == FLAG_CONNECTED;
    (on && s.battery_percent >= 0).then_some(s.battery_percent)
}

fn battery_text(s: &ControllerState) -> String {
    battery_percent(s).map_or(String::new(), |p| format!(", battery {p}%"))
}

fn names(mask: u32, table: &[(&str, u32)]) -> String {
    let v: Vec<&str> = table
        .iter()
        .filter(|(_, bit)| mask & bit != 0)
        .map(|(n, _)| *n)
        .collect();
    if v.is_empty() {
        "-".into()
    } else {
        v.join(" ")
    }
}

pub fn render(
    hands: &[ControllerState; 2],
    sensors: &[SensorStatus],
    rates: &HashMap<String, SensorRates>,
    heartbeat_age_s: f64,
) -> String {
    let mut lines = vec![
        format!(
            "cv1touchd: last update {:.0} ms ago",
            heartbeat_age_s * 1000.0
        ),
        String::new(),
    ];
    for (i, s) in hands.iter().enumerate() {
        lines.push(format!(
            "{:>5}: {}{}",
            HAND_NAMES[i],
            state_text(s),
            battery_text(s)
        ));
    }
    lines.push(String::new());
    for (i, s) in hands.iter().enumerate() {
        if s.flags & FLAG_CONNECTED != 0 {
            let p = s.pos;
            lines.push(format!(
                "{:>5}  pos mm {:+8.1} {:+8.1} {:+8.1}   trig {:.2} grip {:.2} stick {:+.2} {:+.2}",
                HAND_NAMES[i],
                p[0] * 1000.0,
                p[1] * 1000.0,
                p[2] * 1000.0,
                s.trigger,
                s.grip,
                s.stick[0],
                s.stick[1]
            ));
            lines.push(format!(
                "       buttons {}   touch {}",
                names(s.buttons, &BUTTONS),
                names(s.touches, &TOUCHES)
            ));
        }
    }
    lines.push(String::new());
    for s in sensors {
        let serial = serial_str(s);
        let rate = rates.get(&serial).copied().unwrap_or_default();
        let [left, right] = rate.fixes;
        let video = rate.video.map_or_else(
            || "video frames/s    --".into(),
            |(kind, rate)| format!("{} {rate:5.1}", kind.label()),
        );
        let placed = if s.placed != 0 {
            "placed"
        } else {
            "NOT placed"
        };
        lines.push(format!(
            "sensor {serial}: {placed}  {video}  sightings/s L {left:5.1} R {right:5.1}"
        ));
    }
    lines.join("\n")
}

/// The minute `RadioLoss` looks back over.
pub const RADIO_LOSS_WINDOW_NS: u64 = 60_000_000_000;

/// Of 276 full awake minutes of recorded play, 274 lost at most 17.2 % of their motion reports
/// (median 7.7 %); the other two lost 29 and 45 %.
const RADIO_LOSS_NORMAL_PERCENT: f64 = 20.0;

/// The share of a controller's motion reports (IMU samples) the radio lost over the last minute,
/// from the tracker's running counts of samples received and lost.
#[derive(Default)]
pub struct RadioLoss {
    counts: std::collections::VecDeque<(u64, [u64; 2])>,
}

impl RadioLoss {
    /// Records the counts `[received, lost]` seen at `now_ns`; returns the percentage lost since
    /// a minute ago, or None when no sample arrived in that time (the controller was asleep).
    pub fn update(&mut self, now_ns: u64, counts: [u64; 2]) -> Option<f64> {
        // a new tracker counts from zero
        if self
            .counts
            .back()
            .is_some_and(|(_, c)| counts[0] < c[0] || counts[1] < c[1])
        {
            self.counts.clear();
        }
        self.counts.push_back((now_ns, counts));
        while self.counts.len() > 2 && self.counts[1].0 + RADIO_LOSS_WINDOW_NS <= now_ns {
            self.counts.pop_front();
        }
        let ([r0, l0], [r1, l1]) = (self.counts[0].1, counts);
        let (received, lost) = (r1 - r0, l1 - l0);
        (received > 0).then(|| lost as f64 * 100.0 / (received + lost) as f64)
    }
}

/// The status board's line while a transport thread runs below its priority or memory could not
/// be locked.
pub fn scheduling_note(value: &serde_json::Value) -> Option<String> {
    let mut parts: Vec<String> = [("radio", "radio"), ("usb", "USB")]
        .iter()
        .filter_map(|(key, name)| {
            let p = &value["priority"][key];
            (p["demoted"] == true).then(|| {
                format!(
                    "{name} thread at nice {} instead of {}",
                    p["actual"], p["target"]
                )
            })
        })
        .collect();
    if value["memory_lock"] == "failed" {
        parts.push("memory could not be locked".into());
    }
    (!parts.is_empty()).then(|| format!("priority: {}", parts.join(", ")))
}

/// The status board's radio line for the controllers that are on, from the status reply's
/// `radio_lost_percent`.
pub fn radio_loss_note(value: &serde_json::Value, hands: &[ControllerState; 2]) -> Option<String> {
    let parts: Vec<String> = (0..2)
        .filter(|&h| hands[h].flags & FLAG_CONNECTED != 0)
        .filter_map(|h| {
            let percent = value["hands"][h]["radio_lost_percent"].as_f64()?;
            Some(format!("{} {percent:.0}%", HAND_NAMES[h]))
        })
        .collect();
    (!parts.is_empty()).then(|| {
        format!(
            "radio: {} of motion reports lost in the last minute (normal is under {RADIO_LOSS_NORMAL_PERCENT:.0}%)",
            parts.join(", ")
        )
    })
}

/// Per-second rates of monotonically increasing counters (frames, fixes) for the status board.
/// The daemon publishes sensor counters in 250 ms steps while the board samples faster, so rates
/// are measured between the times counter changes were first observed, over at least `window_ns`.
pub struct RateTracker {
    window_ns: u64,
    changes: std::collections::VecDeque<(u64, [u64; 3])>,
}

impl RateTracker {
    pub fn new(window_ns: u64) -> Self {
        Self {
            window_ns,
            changes: std::collections::VecDeque::new(),
        }
    }

    /// Records the counters seen at `now_ns`; returns per-second rates (zeros if the counters
    /// have not changed within the window).
    pub fn update(&mut self, now_ns: u64, counts: [u64; 3]) -> [f64; 3] {
        if self
            .changes
            .back()
            .is_some_and(|(_, previous)| (0..3).any(|i| counts[i] < previous[i]))
        {
            self.changes.clear();
        }
        if self.changes.back().is_none_or(|(_, c)| *c != counts) {
            self.changes.push_back((now_ns, counts));
        }
        while self.changes.len() > 2 && self.changes[1].0 + self.window_ns <= now_ns {
            self.changes.pop_front();
        }
        let (t0, c0) = self.changes[0];
        let (t1, c1) = *self.changes.back().unwrap();
        if t1 == t0 || now_ns.saturating_sub(t1) > self.window_ns {
            return [0.0; 3];
        }
        let dt = (t1 - t0) as f64 / 1e9;
        [0, 1, 2].map(|i| c1[i].saturating_sub(c0[i]) as f64 / dt)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The dongle is named with its firmware, and that exposures are timed from it; the headset is not
    /// mentioned, nor a daemon without the field.
    #[test]
    fn a_dongle_radio_is_said_plainly() {
        let note =
            dongle_note(&serde_json::json!({"radio": {"kind": "freetouch", "firmware": "3.1"}}));
        let note = note.unwrap();
        assert!(
            note.contains("FreeTouch dongle (firmware 3.1)")
                && note.contains("timed from the dongle's clock")
        );
        assert_eq!(
            dongle_note(&serde_json::json!({"radio": {"kind": "headset"}})),
            None
        );
        assert_eq!(dongle_note(&serde_json::json!({})), None);
        assert_eq!(
            dongle_check_note(&serde_json::json!({"radio": {"kind": "freetouch", "firmware": "3.1", "firmware_newer": false, "faults": 0}})).as_deref(),
            Some("the FreeTouch dongle (firmware 3.1) is the controllers' radio")
        );
        let note = dongle_check_note(&serde_json::json!({"radio": {"kind": "freetouch", "firmware": "3.3", "firmware_newer": true, "faults": 2}})).unwrap();
        assert!(
            note.contains("newer than the 3.2") && note.contains("recovered from 2 radio faults"),
            "{note}"
        );
        assert_eq!(
            dongle_check_note(&serde_json::json!({"radio": {"kind": "headset"}})),
            None
        );
    }

    /// What doctor and the status board say about the base-station pin: the unmeasured base's
    /// remedy is a restart once cv1touch pinned a measured station, and a wait for the pinned
    /// station says how to get out of it, differently for the user's own value.
    #[test]
    fn the_base_station_notes() {
        let status = |unmeasured: Option<&str>, pin: serde_json::Value| serde_json::json!({"alignment": {"unmeasured_base": unmeasured, "base_pin": pin}});
        let pin = |base: Option<&str>, owner: Option<&str>, waiting: Option<&str>| serde_json::json!({"base": base, "owner": owner, "waiting_for": waiting});
        let redo = format!("SteamVR tracks the headset from base station LHB-C, which no headset alignment measured, so the controllers can appear centimeters off: {} while SteamVR tracks the headset from LHB-C", crate::track::repose::redo_headset(cfg!(windows)));
        for p in [
            pin(None, None, None),
            pin(Some("LHB-A"), Some("user"), None),
            pin(Some("LHB-C"), Some("cv1touch"), None),
            serde_json::Value::Null,
        ] {
            assert_eq!(
                unmeasured_base_note(&status(Some("LHB-C"), p)).as_deref(),
                Some(redo.as_str())
            );
        }
        assert_eq!(
            unmeasured_base_note(&status(Some("LHB-C"), pin(Some("LHB-A"), Some("cv1touch"), None))).as_deref(),
            Some("SteamVR tracks the headset from base station LHB-C, which no headset alignment measured, so the controllers can appear centimeters off: restart SteamVR to fix it (it then starts from base station LHB-A, which is measured)")
        );
        assert_eq!(
            unmeasured_base_note(&status(None, pin(Some("LHB-A"), Some("cv1touch"), None))),
            None
        );
        assert_eq!(
            base_pin_note(&status(None, pin(Some("LHB-A"), Some("cv1touch"), None))),
            None
        );
        for p in [
            pin(Some("LHB-A"), Some("cv1touch"), Some("LHB-A")),
            pin(None, None, Some("LHB-A")),
            pin(Some("LHB-B"), Some("user"), Some("LHB-A")),
        ] {
            assert_eq!(
                base_pin_note(&status(None, p)).as_deref(),
                Some("SteamVR is waiting to see base station LHB-A before it tracks the headset. If LHB-A is switched off, restart SteamVR: it then picks another base station")
            );
        }
        assert_eq!(
            base_pin_note(&status(None, pin(Some("LHB-A"), Some("user"), Some("LHB-A")))).as_deref(),
            Some("SteamVR is waiting to see base station LHB-A before it tracks the headset, because your SteamVR settings tell it to start from that one. If LHB-A is switched off, quit SteamVR, delete \"primarybasestation\" from the \"driver_lighthouse\" section of steamvr.vrsettings in Steam's config folder, and start SteamVR again")
        );
    }

    /// The note for another headset, only while the daemon says so; it points to the status
    /// window on Windows and the setup command elsewhere.
    #[test]
    fn the_other_headset_note() {
        let status =
            |headset: serde_json::Value| serde_json::json!({"alignment": {"headset": headset}});
        assert_eq!(other_headset_note(&status(serde_json::Value::Null)), None);
        assert_eq!(
            other_headset_note(&serde_json::json!({"alignment": {}})),
            None
        );
        let note = other_headset_note(&status("other".into())).unwrap();
        assert!(note.starts_with("SteamVR's headset is not the one the controllers were aligned with, so they appear away from your hands. To align them with this headset, "));
        assert!(note.ends_with(if cfg!(windows) {
            "open cv1touch from the Start menu, choose Align controllers to headset (15 s), and follow its steps"
        } else {
            "redo Headset alignment in cv1touch setup, and follow its steps"
        }));
        let changed = other_headset_note(&status("universe_changed".into())).unwrap();
        assert!(changed.starts_with("SteamVR started a new tracking space for this headset, so the controllers may appear away from your hands. If they do not align, "));
        assert!(changed.ends_with(if cfg!(windows) {
            "open cv1touch from the Start menu, choose Align controllers to headset (15 s), and follow its steps"
        } else {
            "redo Headset alignment in cv1touch setup, and follow its steps"
        }));
    }
    use crate::hand::{BTN_A, FLAG_CALIBRATED, FLAG_CONNECTED, FLAG_POSITION, TOUCH_TRIGGER};

    #[test]
    fn serials_name_the_same_sensor_whatever_their_ascii_letter_case() {
        assert!(same_sensor("WMTD000000001", "wmtd000000001"));
        assert!(same_sensor("Camera1", "cAMERA1"));
        assert!(!same_sensor("CAMERA1", "CAMERA10"));
        assert!(!same_sensor("CAMERA1", "CAMERA"));
        assert_eq!(sensor_identity("Camera1"), sensor_identity("cAMERA1"));
        assert_ne!(sensor_identity("CAMERA1"), sensor_identity("CAMERA2"));
    }

    fn state(flags: u32) -> ControllerState {
        ControllerState {
            flags,
            pos: [0.1, -0.2, 0.3],
            buttons: BTN_A,
            touches: TOUCH_TRIGGER,
            ..Default::default()
        }
    }

    #[test]
    fn complete_control_diagnostics_render_every_sensor_beyond_the_shm_prefix() {
        let value = serde_json::json!({"sensor_total": 65, "sensors": (0..65).map(|i|
            serde_json::json!({"serial": format!("camera-{i}"), "placed": 1,
                "frames": i + 1, "fixes": [i, i + 2]})).collect::<Vec<_>>()});
        let sensors = sensors_from_status(&value).unwrap();
        assert_eq!(sensors.len(), 65);
        assert_eq!(sensors[64].frames, 65);
        assert_eq!(serial_str(&sensors[64]), "camera-64");
        let text = render(
            &[ControllerState::default(); 2],
            &sensors,
            &HashMap::new(),
            0.0,
        );
        assert_eq!(
            text.lines().filter(|s| s.starts_with("sensor ")).count(),
            65
        );
        assert!(text.contains("sensor camera-64:"));
        let mut invalid = value.clone();
        invalid["sensor_total"] = serde_json::json!(66);
        assert!(sensors_from_status(&invalid).is_err());
        invalid = value;
        invalid["sensors"][64]["fixes"] = serde_json::json!([1]);
        assert!(sensors_from_status(&invalid).is_err());
    }

    #[test]
    fn only_marked_sensors_are_asleep_while_video_is_suspended() {
        let mut v = serde_json::json!({"video_suspended": true, "sensors": [
            {"serial": "AAA", "video_suspended": true}, {"serial": "BBB"}]});
        assert!(sensor_asleep(&v, "aaa"));
        assert!(!sensor_asleep(&v, "BBB"));
        assert!(!sensor_asleep(&v, "CCC"));
        v["sensors"][0]["stream_health"] = serde_json::json!("wedged");
        assert!(!sensor_asleep(&v, "AAA"), "a known fault stays visible");
        v["sensors"][0]
            .as_object_mut()
            .unwrap()
            .remove("stream_health");
        assert!(video_suspended_note(&v).is_some_and(|n| n.contains("asleep")));
        v["video_sleep_state"] = serde_json::json!("deep");
        assert!(video_suspended_note(&v).is_some_and(|n| n.contains("(deep sleep, ")));
        v["video_suspended"] = serde_json::json!(false);
        assert!(!sensor_asleep(&v, "AAA"));
        assert_eq!(video_suspended_note(&v), None);
    }

    #[test]
    fn render_states_and_rates() {
        let mut sensor = SensorStatus::default();
        crate::shm::set_serial(&mut sensor, "CAMERA1");
        sensor.placed = 1;
        let rates = HashMap::from([(
            "CAMERA1".to_string(),
            SensorRates {
                video: Some((VideoCounterKind::RawReceived, 50.0)),
                fixes: [0.0, 48.5],
            },
        )]);
        let text = render(
            &[
                state(FLAG_CALIBRATED),
                state(FLAG_CALIBRATED | FLAG_CONNECTED | FLAG_POSITION),
            ],
            &[sensor],
            &rates,
            0.004,
        );
        let lines: Vec<&str> = text.lines().collect();
        assert!(lines[2].contains("left") && lines[2].contains("standby"));
        assert!(lines[3].contains("right") && lines[3].contains("6DoF"));
        assert!(text.contains("+100.0") && text.contains("-200.0"));
        assert!(text.contains("buttons A") && text.contains("touch trigger"));
        assert!(text.contains("CAMERA1: placed") && text.contains("R  48.5"));
    }

    #[test]
    fn radio_loss_is_the_share_lost_in_the_last_minute() {
        const S: u64 = 1_000_000_000;
        let mut loss = RadioLoss::default();
        assert_eq!(loss.update(0, [0, 0]), None);
        // 30 s at 500 samples/s with 10 % lost, then 30 s with 20 % lost
        assert_eq!(loss.update(30 * S, [13_500, 1_500]), Some(10.0));
        assert_eq!(loss.update(60 * S, [25_500, 4_500]), Some(15.0));
        // the first half minute has left the window
        assert_eq!(loss.update(90 * S, [37_500, 7_500]), Some(20.0));
        // asleep for a minute: no samples, no figure
        assert_eq!(loss.update(150 * S, [37_500, 7_500]), None);
        // a new tracker counts from zero
        assert_eq!(loss.update(152 * S, [100, 0]), None);
        assert_eq!(loss.update(153 * S, [500, 100]), Some(20.0));
    }

    #[test]
    fn scheduling_note_only_when_degraded() {
        let thread = |target: i32, actual: i32| serde_json::json!({"target": target, "actual": actual, "demoted": actual > target, "reapplied": 0});
        let mut value = serde_json::json!({
            "priority": {"radio": thread(-15, -15), "usb": thread(-10, -10)},
            "memory_lock": "skipped",
        });
        assert_eq!(scheduling_note(&value), None);
        assert_eq!(scheduling_note(&serde_json::json!({})), None);
        value["priority"]["usb"] = thread(-10, 0);
        value["memory_lock"] = "failed".into();
        assert_eq!(
            scheduling_note(&value).unwrap(),
            "priority: USB thread at nice 0 instead of -10, memory could not be locked"
        );
    }

    #[test]
    fn radio_loss_note_names_only_controllers_that_are_on() {
        let value = serde_json::json!({"hands": [
            {"radio_lost_percent": 7.4}, {"radio_lost_percent": 12.6}
        ]});
        let on = state(FLAG_CALIBRATED | FLAG_CONNECTED);
        assert_eq!(
            radio_loss_note(&value, &[on, on]).unwrap(),
            "radio: left 7%, right 13% of motion reports lost in the last minute (normal is under 20%)"
        );
        let note = radio_loss_note(&value, &[state(FLAG_CALIBRATED | FLAG_ASLEEP), on]).unwrap();
        assert!(note.starts_with("radio: right 13% of"), "{note}");
        let unknown = serde_json::json!({"hands": [{"radio_lost_percent": null}, {}]});
        assert_eq!(radio_loss_note(&unknown, &[on, on]), None);
    }

    #[test]
    fn render_shows_the_battery_of_a_controller_that_is_on() {
        let with = |flags, battery_percent| ControllerState {
            battery_percent,
            ..state(flags)
        };
        let on = FLAG_CALIBRATED | FLAG_CONNECTED | FLAG_POSITION;
        let text = render(
            &[with(on, 87), with(FLAG_CALIBRATED | FLAG_ASLEEP, 50)],
            &[],
            &HashMap::new(),
            0.0,
        );
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[2], " left: 6DoF, battery 87%");
        assert!(!lines[3].contains("battery"), "{}", lines[3]);
        let text = render(&[with(on, -1), with(on, 0)], &[], &HashMap::new(), 0.0);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[2], " left: 6DoF");
        assert_eq!(lines[3], "right: 6DoF, battery 0%");
    }

    #[test]
    fn battery_is_not_reported_during_the_sleep_hold() {
        let held = || ControllerState {
            battery_percent: 50,
            ..state(FLAG_CALIBRATED | FLAG_CONNECTED | FLAG_RADIO_GAP | FLAG_ASLEEP)
        };
        assert_eq!(battery_percent(&held()), None);
        let text = render(&[held(), held()], &[], &HashMap::new(), 0.0);
        assert!(!text.contains("battery"), "{text}");
    }

    #[test]
    fn render_radio_gap() {
        let text = render(
            &[
                state(FLAG_CALIBRATED | FLAG_CONNECTED | FLAG_RADIO_GAP),
                state(FLAG_CALIBRATED | FLAG_CONNECTED),
            ],
            &[],
            &HashMap::new(),
            0.004,
        );
        let lines: Vec<&str> = text.lines().collect();
        assert!(lines[2].contains("left") && lines[2].contains("radio silent: held as it was"));
        assert!(lines[3].contains("right") && lines[3].contains("rotation only"));
    }

    #[test]
    fn render_sleep_during_the_hold_and_after_expiry() {
        let text = render(
            &[
                state(FLAG_CALIBRATED | FLAG_CONNECTED | FLAG_RADIO_GAP | FLAG_ASLEEP),
                state(FLAG_CALIBRATED | FLAG_ASLEEP),
            ],
            &[],
            &HashMap::new(),
            0.004,
        );
        let lines: Vec<&str> = text.lines().collect();
        assert!(lines[2].contains("left") && lines[2].contains("asleep"));
        assert!(lines[3].contains("right") && lines[3].contains("asleep"));
        assert!(!text.contains("radio silent") && !text.contains("standby"));
    }

    /// Sensor counters are published every 250 ms but the board samples every 200 ms; rates must
    /// not alias between 0 and 1.25x the real rate.
    #[test]
    fn rate_tracker_is_stable_with_stepped_counters() {
        let mut r = RateTracker::new(2_000_000_000);
        let mut last = [0.0; 3];
        for i in 0..20u64 {
            let now = 1_000_000_000 + i * 200_000_000;
            let steps = (now - 1_000_000_000) / 250_000_000; // publishes so far
            let frames = steps * 13; // 52 frames/s
            last = r.update(now, [frames, frames / 2, 0]);
        }
        assert!((last[0] - 52.0).abs() < 5.2, "frames/s {}", last[0]);
        assert!((last[1] - 26.0).abs() < 2.6, "fixes/s {}", last[1]);
        assert_eq!(last[2], 0.0);
    }

    #[test]
    fn rate_tracker_reports_zero_when_counters_stall() {
        let mut r = RateTracker::new(2_000_000_000);
        for i in 0..10u64 {
            r.update(i * 250_000_000, [i * 13, 0, 0]);
        }
        let stalled = r.update(10 * 250_000_000 + 2_500_000_000, [117, 0, 0]);
        assert_eq!(stalled, [0.0; 3]);
    }

    #[test]
    fn render_never_seen() {
        let text = render(
            &[ControllerState::default(), ControllerState::default()],
            &[],
            &HashMap::new(),
            0.0,
        );
        assert_eq!(
            text.matches("not heard from yet: press a button on it")
                .count(),
            2
        );
    }

    #[test]
    fn upper_half_counter_resets_do_not_make_video_or_rate_progress() {
        assert!(!frames_advanced(3_000_000_000, 0));
        let mut rates = RateTracker::new(2_000_000_000);
        rates.update(1_000_000_000, [3_000_000_000, 0, 0]);
        assert_eq!(rates.update(2_000_000_000, [0, 0, 0]), [0.0; 3]);
        assert_eq!(rates.update(3_000_000_000, [52, 0, 0]), [52.0, 0.0, 0.0]);
    }
    #[test]
    fn board_rates_use_received_video_and_keep_legacy_released_counts() {
        for (modern, expected) in [(true, 52.0), (false, 1.0)] {
            let mut tracker = RateTracker::new(2_000_000_000);
            let mut rate = [0.0; 3];
            for (step, frames, received) in [(1, 40, 4_294_967_296u64), (2, 41, 4_294_967_348)] {
                let mut value =
                    serde_json::json!({"sensors":[{"serial":"Camera1", "frames":frames}]});
                if modern {
                    value["sensors"][0]["frames_received"] = received.into();
                }
                let counts = board_frame_counters(&value);
                rate = tracker.update(step * 1_000_000_000, [counts["CAMERA1"].value, 0, 0]);
            }
            assert_eq!(rate[0], expected);
        }
    }

    fn quality_snapshot(
        format: serde_json::Value,
        received: u64,
        decoded: serde_json::Value,
    ) -> serde_json::Value {
        serde_json::json!({"generation":1,"mode":"calibrated","engine_ready":true,
            "calibrated_sensors":["Camera1"],"sensor_video_quality":true,
            "sensors":[{"serial":"Camera1","frames":1,"frames_received":received,
                "video_format":format,"frames_decoded":decoded,"frames_dropped":0}]})
    }

    #[test]
    fn quality_selector_keeps_kinds_zero_null_and_unknown_distinct() {
        use serde_json::json;
        for (format, decoded, expected) in [
            (
                json!("raw"),
                json!(null),
                Some(VideoFrameCounter {
                    kind: VideoCounterKind::RawReceived,
                    value: u64::MAX,
                }),
            ),
            (
                json!("jpeg"),
                json!(0),
                Some(VideoFrameCounter {
                    kind: VideoCounterKind::JpegDecoded,
                    value: 0,
                }),
            ),
            (json!("jpeg"), json!(null), None),
            (json!("other"), json!(30), None),
            (json!(null), json!(30), None),
        ] {
            let value = quality_snapshot(format, u64::MAX, decoded);
            assert_eq!(
                video_frame_counters(&value).get("CAMERA1").copied(),
                expected
            );
            assert_eq!(
                board_frame_counters(&value).get("CAMERA1").copied(),
                expected
            );
            assert_eq!(received_frame_counters(&value)["CAMERA1"], u64::MAX);
            assert_eq!(frame_counters(&value)["CAMERA1"], 1);
        }
    }

    #[test]
    fn quality_board_labels_usable_and_legacy_video_and_shows_unavailable() {
        use serde_json::json;
        let mut sensor = SensorStatus::default();
        crate::shm::set_serial(&mut sensor, "Camera1");
        for (format, decoded, expected) in [
            (json!("raw"), json!(null), "received frames/s   0.0"),
            (json!("jpeg"), json!(0), "decoded frames/s   0.0"),
            (json!("jpeg"), json!(null), "video frames/s    --"),
            (json!(null), json!(null), "video frames/s    --"),
        ] {
            let value = quality_snapshot(format, 0, decoded);
            let rates =
                VideoRateHistory::default().update(1_000_000_000, 1, &[sensor], Some(&value));
            let text = render(&[ControllerState::default(); 2], &[sensor], &rates, 0.0);
            assert!(text.contains(expected), "{text}");
        }
        for (field, expected) in [
            ("frames", "video frames/s   0.0"),
            ("frames_received", "video frames/s   0.0"),
        ] {
            let value = json!({"sensors":[{"serial":"camera1",field:0}]});
            let rates =
                VideoRateHistory::default().update(1_000_000_000, 1, &[sensor], Some(&value));
            assert!(
                render(&[ControllerState::default(); 2], &[sensor], &rates, 0.0).contains(expected)
            );
            assert!(video_frame_counters(&value).is_empty());
        }
    }

    #[test]
    fn quality_rate_history_resets_for_format_context_counter_and_removal() {
        use serde_json::json;
        let mut sensor = SensorStatus::default();
        crate::shm::set_serial(&mut sensor, "Camera1");
        let mut history = VideoRateHistory::default();
        let mut step = 0;
        let mut sample = |value: &serde_json::Value| {
            step += 1;
            history.update(step * 1_000_000_000, 1, &[sensor], Some(value))["Camera1"].video
        };
        let raw = quality_snapshot(json!("raw"), 100, json!(null));
        assert_eq!(sample(&raw), Some((VideoCounterKind::RawReceived, 0.0)));
        let raw_next = quality_snapshot(json!("raw"), 152, json!(null));
        assert_eq!(
            sample(&raw_next),
            Some((VideoCounterKind::RawReceived, 52.0))
        );
        let mut jpeg = quality_snapshot(json!("jpeg"), 500, json!(1_000_000));
        assert_eq!(sample(&jpeg), Some((VideoCounterKind::JpegDecoded, 0.0)));
        jpeg["sensors"][0]["frames_decoded"] = json!(1_000_052);
        assert_eq!(sample(&jpeg), Some((VideoCounterKind::JpegDecoded, 52.0)));
        jpeg["sensors"][0]["frames_decoded"] = json!(0);
        assert_eq!(sample(&jpeg), Some((VideoCounterKind::JpegDecoded, 0.0)));
        for (field, value) in [
            ("generation", json!(2)),
            ("mode", json!("paused")),
            ("calibrated_sensors", json!(["CAMERA1", "CAMERA2"])),
        ] {
            jpeg[field] = value;
            jpeg["sensors"][0]["frames_decoded"] = json!(2_000_000);
            assert_eq!(sample(&jpeg), Some((VideoCounterKind::JpegDecoded, 0.0)));
        }
        jpeg["sensors"][0]["frames_decoded"] = json!(null);
        assert_eq!(sample(&jpeg), None);
        jpeg["sensors"][0]["frames_decoded"] = json!(3_000_000);
        assert_eq!(sample(&jpeg), Some((VideoCounterKind::JpegDecoded, 0.0)));
        let now = (step + 1) * 1_000_000_000;
        history.update(now, 1, &[], Some(&jpeg));
        assert!(history.sensors.is_empty());
        assert_eq!(
            history.update(now + 1_000_000_000, 1, &[sensor], Some(&jpeg))["Camera1"].video,
            Some((VideoCounterKind::JpegDecoded, 0.0))
        );
        assert_eq!(
            history.update(now + 2_000_000_000, 1, &[sensor], None)["Camera1"].video,
            Some((VideoCounterKind::LegacyReleased, 0.0))
        );
    }

    #[test]
    fn quality_drop_notes_require_comparable_counters_and_context() {
        use serde_json::json;
        let old = quality_snapshot(json!("jpeg"), 10, json!(20));
        let mut new = quality_snapshot(json!("jpeg"), 62, json!(20));
        new["sensors"][0]["frames_dropped"] = json!(7);
        let notes = video_drop_notes(&old, &new);
        assert_eq!(notes.len(), 1);
        assert_eq!(notes[0].count, 7);
        assert!(notes[0].warning());
        for (field, value) in [
            ("generation", json!(2)),
            ("mode", json!("paused")),
            ("engine_ready", json!(false)),
            ("calibrated_sensors", json!([])),
        ] {
            let mut changed = new.clone();
            changed[field] = value;
            assert!(video_drop_notes(&old, &changed).is_empty());
        }
        for (field, value) in [
            ("frames_decoded", json!(null)),
            ("frames_decoded", json!(0)),
            ("frames_dropped", json!(null)),
            ("video_format", json!("raw")),
        ] {
            let mut changed = new.clone();
            changed["sensors"][0][field] = value;
            assert!(video_drop_notes(&old, &changed).is_empty());
        }
    }

    #[test]
    fn hotplug_an_open_in_progress_or_a_missing_headset_is_no_doctor_failure() {
        let pending = |states: &[&str]| {
            serde_json::json!({"sensor_hotplug": {"pending": states.iter().map(|state| serde_json::json!({
                "serial": "SENSORALPHA", "state": state, "detail": "Some detail."})).collect::<Vec<_>>()}})
        };
        let none = BTreeSet::new();
        assert_eq!(sensor_hotplug_check(&pending(&[]), &none), None);
        for (states, ok) in [
            (&["opening"][..], true),
            (&["waiting_headset", "opening"][..], true),
            (&["checking_usb"][..], true),
            (&["waiting_engine_start"][..], false),
            (&["opening", "waiting_usb"][..], false),
            (&["waiting_replug"][..], false),
            (&["open_failed"][..], false),
        ] {
            let (passed, note) = sensor_hotplug_check(&pending(states), &none).unwrap();
            assert_eq!(passed, ok, "{states:?}");
            assert!(note.contains("Sensor SENSORALPHA: Some detail."));
        }
        let mut headless = pending(&["waiting_headset"]);
        headless["rift"] = serde_json::json!({"open": false, "error": "no Rift CV1 found"});
        assert!(!sensor_hotplug_check(&headless, &none).unwrap().0);
        assert_eq!(
            rift_problem(&headless).as_deref(),
            Some("cv1touchd cannot open the Rift CV1 headset: no Rift CV1 found")
        );
        headless["rift"] = serde_json::json!({"open": true, "error": null});
        assert_eq!(rift_problem(&headless), None);
        // worded for the radio it is set to; none while a dongle is the radio
        headless["rift"] = serde_json::json!({"open": false, "error": "no Rift CV1 found"});
        headless["radio"] =
            serde_json::json!({"kind": null, "mode": "auto", "mode_override": null});
        assert_eq!(
            rift_problem(&headless).as_deref(),
            Some("waiting for the controllers' radio (Rift CV1 headset or FreeTouch dongle): no Rift CV1 found")
        );
        headless["radio"]["mode_override"] = "headset".into();
        assert_eq!(
            rift_problem(&headless).as_deref(),
            Some("cv1touchd cannot open the Rift CV1 headset: no Rift CV1 found")
        );
        headless["radio"] =
            serde_json::json!({"kind": null, "mode": "dongle", "mode_override": null});
        headless["rift"]["error"] =
            "waiting for a FreeTouch dongle (radio is set to dongle)".into();
        assert_eq!(
            rift_problem(&headless).as_deref(),
            Some("waiting for a FreeTouch dongle (radio is set to dongle)")
        );
        // a refusal the daemon gave wins over the engine's error
        headless["radio"]["dongle_error"] = "it has FreeTouch firmware 3.0, which ...".into();
        assert_eq!(
            rift_problem(&headless).as_deref(),
            Some("cv1touchd cannot open the FreeTouch dongle: it has FreeTouch firmware 3.0, which ...")
        );
        headless["radio"] =
            serde_json::json!({"kind": "freetouch", "mode": "auto", "mode_override": null});
        assert_eq!(rift_problem(&headless), None);
        headless["radio"]["kind"] = "headset".into();
        assert_eq!(rift_problem(&headless), None);
        let mut failed_scan = pending(&["opening"]);
        failed_scan["sensor_hotplug"]["scan_error"] = "USB listing interrupted".into();
        assert_eq!(
            sensor_hotplug_check(&failed_scan, &none).map(|(ok, _)| ok),
            Some(false)
        );
    }

    /// On auto, the wording follows the radios the daemon found on USB: neither, a dongle alone
    /// (with why it would not open), or a headset; a daemon that does not list them gets the
    /// older wording.
    #[test]
    fn failed_auto_radio_is_worded_for_what_is_on_usb() {
        let status = |detected: serde_json::Value, dongle_error: serde_json::Value| {
            serde_json::json!({
                "rift": {"open": false, "error": "no Rift CV1 found"},
                "radio": {"kind": null, "mode": "dongle", "mode_override": "auto",
                    "detected": detected, "dongle_error": dongle_error},
            })
        };
        let problem = |detected, dongle_error| rift_problem(&status(detected, dongle_error));
        assert_eq!(
            problem(serde_json::json!([]), serde_json::Value::Null).as_deref(),
            Some(NO_RADIO)
        );
        assert_eq!(
            problem(
                serde_json::json!(["dongle"]),
                "it could not be opened: busy".into()
            )
            .as_deref(),
            Some("cv1touchd cannot open the FreeTouch dongle: it could not be opened: busy")
        );
        assert_eq!(
            problem(serde_json::json!(["dongle"]), serde_json::Value::Null).as_deref(),
            Some("cv1touchd cannot open the FreeTouch dongle: no Rift CV1 found")
        );
        let waiting = Some(
            "waiting for the controllers' radio (Rift CV1 headset or FreeTouch dongle): no Rift CV1 found",
        );
        for detected in [
            serde_json::json!(["headset"]),
            serde_json::json!(["headset", "dongle"]),
        ] {
            assert_eq!(
                problem(detected, serde_json::Value::Null).as_deref(),
                waiting
            );
        }
        let mut older = status(serde_json::Value::Null, serde_json::Value::Null);
        assert_eq!(radios_detected(&older), None);
        assert_eq!(rift_problem(&older).as_deref(), waiting);
        older["radio"]["mode_override"] = serde_json::Value::Null;
        older["radio"]["dongle_error"] = "it could not be opened: busy".into();
        assert_eq!(
            rift_problem(&older).as_deref(),
            Some("cv1touchd cannot open the FreeTouch dongle: it could not be opened: busy")
        );
        assert_eq!(
            radios_detected(&status(
                serde_json::json!(["headset", "dongle"]),
                serde_json::Value::Null
            )),
            Some((true, true))
        );
    }

    #[test]
    fn hotplug_pending_note_is_shared_by_status_and_doctor() {
        let none = BTreeSet::new();
        assert!(sensor_hotplug_note(&serde_json::json!({}), &none).is_none());
        let value = serde_json::json!({"sensor_hotplug": {"pending": [{"serial": "SENSORALPHA",
            "detail": "This sensor will be used the next time the tracking engine starts."}],
            "scan_error": "USB listing interrupted"}});
        assert_eq!(
            sensor_hotplug_note(&value, &none).unwrap(),
            "Sensor SENSORALPHA: This sensor will be used the next time the tracking engine starts.\nCould not check for plugged-in sensors: USB listing interrupted"
        );
    }

    /// A reason the sensor video line already gives is not given again on the same surface:
    /// the remaining sensors, and a failed scan, are still reported and judged on their own.
    #[test]
    fn hotplug_a_reason_already_given_is_not_repeated() {
        let value = serde_json::json!({"sensor_hotplug": {"pending": [
            {"serial": "SensorAlpha", "state": "waiting_engine_start", "detail": "Restart."},
            {"serial": "SENSORBRAVO", "state": "opening", "detail": "Opening."}],
            "scan_error": null}});
        let alpha = BTreeSet::from(["SENSORALPHA".to_string()]);
        assert_eq!(
            sensor_hotplug_note(&value, &alpha).as_deref(),
            Some("Sensor SENSORBRAVO: Opening.")
        );
        assert_eq!(
            sensor_hotplug_check(&value, &alpha),
            Some((true, "Sensor SENSORBRAVO: Opening.".into()))
        );
        let both = BTreeSet::from(["SENSORALPHA".to_string(), "SENSORBRAVO".to_string()]);
        assert_eq!(sensor_hotplug_note(&value, &both), None);
        assert_eq!(sensor_hotplug_check(&value, &both), None);
        let mut failed_scan = value.clone();
        failed_scan["sensor_hotplug"]["scan_error"] = "USB listing interrupted".into();
        assert_eq!(
            sensor_hotplug_check(&failed_scan, &both),
            Some((
                false,
                "Could not check for plugged-in sensors: USB listing interrupted".into()
            ))
        );
    }

    #[test]
    fn stream_health_note_and_check_surface_recovering_and_wedged_without_duplicates() {
        let none = BTreeSet::new();
        let healthy = serde_json::json!({"sensors": [{"serial": "SENSORALPHA", "frames": 10}]});
        assert_eq!(sensor_stream_health_note(&healthy, &none), None);
        assert_eq!(sensor_stream_health_check(&healthy, &none), None);

        let value = serde_json::json!({"sensors": [
            {"serial": "SensorAlpha", "stream_health": "recovering", "stream_detail": "Restarting this sensor (attempt 1 of 2)."},
            {"serial": "SENSORBRAVO", "stream_health": "wedged", "stream_detail": "Unplug this sensor (SENSORBRAVO) and plug it back in."}
        ]});
        let (ok, note) = sensor_stream_health_check(&value, &none).unwrap();
        assert!(!ok);
        assert_eq!(
            note,
            "Sensor SensorAlpha: Restarting this sensor (attempt 1 of 2).\nSensor SENSORBRAVO: Unplug this sensor (SENSORBRAVO) and plug it back in."
        );
        let bravo = BTreeSet::from(["SENSORBRAVO".to_string()]);
        assert_eq!(
            sensor_stream_health_check(&value, &bravo),
            Some((
                true,
                "Sensor SensorAlpha: Restarting this sensor (attempt 1 of 2).".into()
            ))
        );
        let both = BTreeSet::from(["SENSORALPHA".to_string(), "SENSORBRAVO".to_string()]);
        assert_eq!(sensor_stream_health_note(&value, &both), None);
        assert_eq!(sensor_stream_health_check(&value, &both), None);
    }

    /// Two sensors whose relative pose changed without telling which moved are a warning; a
    /// status without them says nothing.
    #[test]
    fn an_unsure_sensor_pair_is_noted() {
        assert_eq!(pair_unsure_note(&serde_json::json!({})), None);
        assert_eq!(
            pair_unsure_note(&serde_json::json!({"sensor_pair_unsure": null})),
            None
        );
        let note = pair_unsure_note(&serde_json::json!({"sensor_pair_unsure": {"sensors": ["A", "B"], "moved_mm": 10.2, "turned_deg": 0.1}})).unwrap();
        assert!(
            note.starts_with("sensors A and B moved 10 mm") && note.contains("cannot tell which"),
            "{note}"
        );
    }

    /// A base station whose light moved is a warning; none says nothing.
    #[test]
    fn a_moved_base_station_is_noted() {
        assert_eq!(moved_station_note(&serde_json::json!({})), None);
        assert_eq!(
            moved_station_note(&serde_json::json!({"moved_base_stations": []})),
            None
        );
        let note =
            moved_station_note(&serde_json::json!({"moved_base_stations": [[2.0, 2.5, -1.25]]}))
                .unwrap();
        assert!(
            note.starts_with("a base station, or another infrared light, near (2.0, 2.5, -1.2) m seems to have moved"),
            "{note}"
        );
    }

    #[test]
    fn dongle_slot_collision_note_names_colliding_hands_and_slots() {
        assert_eq!(dongle_slot_collision_note(&serde_json::json!({})), None);
        assert_eq!(
            dongle_slot_collision_note(&serde_json::json!({
                "hands": [
                    {"hand": "left", "slot": 1, "slot_collision": false},
                    {"hand": "right", "slot": 2, "slot_collision": false},
                ]
            })),
            None
        );
        let note = dongle_slot_collision_note(&serde_json::json!({
            "hands": [
                {"hand": "left", "slot": 1, "slot_collision": true},
                {"hand": "right", "slot": 2, "slot_collision": false},
            ]
        }))
        .unwrap();
        assert!(
            note.contains("left (slot 1)") && note.contains("cv1touch pair"),
            "{note}"
        );
        let both = dongle_slot_collision_note(&serde_json::json!({
            "hands": [
                {"hand": "left", "slot": 1, "slot_collision": true},
                {"hand": "right", "slot": 2, "slot_collision": true},
            ]
        }))
        .unwrap();
        assert!(both.contains("left (slot 1) and right (slot 2)"), "{both}");
        let shared = dongle_slot_collision_note(&serde_json::json!({
            "radio": {"slots_shared": true},
            "hands": [{"hand": "left", "slot": 1, "slot_collision": true}, {}]
        }))
        .unwrap();
        assert!(
            shared.contains("four slots") && !shared.contains("cv1touch pair"),
            "{shared}"
        );
    }
}
