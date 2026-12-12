// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! The Stats tab: every figure the daemon and the saved calibration report.

use super::*;

/// What the figure named `key` measures and what its values mean.
fn tip(key: &str) -> &'static str {
    match key {
        // Controllers.
        "Optical rate" => "How many times a second the sensors' video updates this controller's position. It follows the sensors' frame rate while a sensor sees the controller, and drops to 0 when none does or the controller sleeps.",
        "Flags" => "The controller states currently reported by the daemon, including whether it is in range, tracked, or asleep.",
        "Radio slot" => "The slot on the FreeTouch dongle assigned to this controller.",
        "Signal" => "The strength of the controller's radio signal at the dongle. A value closer to zero means a stronger signal.",
        "Battery" => "The battery level the controller last reported. It is only known while the controller is awake; replace the AA battery when it gets low.",
        "Radio loss" => "The share of the controller's radio packets that did not arrive in the last minute. Under 20% is normal; higher loss can cause stutter, so move closer to the radio or clear the path between them.",
        "Tracking" => "Whether the tracker holds the controller's position from the sensors' video right now. No while it is out of every sensor's view or asleep.",
        "Updates" => "Sensor frames that updated the controller's position. It keeps rising while the controller is tracked.",
        "Frames" => "Sensor frames the tracker looked at for this controller.",
        "Acquisitions" => "How many times the tracker found the controller afresh, after a wake or a lost lock. One per wake is ideal; a steadily rising count means it keeps losing the controller.",
        "Good" => "Acquisitions from a pose fitted to one sensor view, rated good rather than strong. Such a pose is used only once a second sensor or a strong pose confirms it.",
        "Wrong locks" => "Tracks dropped because the controller's position had locked on wrongly, shown by its accelerometer bias running away. This should stay 0.",
        "Refused" => "Poses fitted to a sensor view, refused at acquisition because their orientation disagreed with the controller's gyroscope. This should stay at or near 0.",
        "Unconfirmed" => "Acquisitions dropped because no second sensor or strong pose confirmed them in time. Games never saw these.",
        "Rejected" => "Sensor frames whose LED fit did not match the controller well enough to use. Some are normal, more with LEDs partly hidden.",
        "Out of order" => "Sensor frames that arrived after a newer measurement and were fitted in behind it. A few are normal.",
        "Too few LEDs" => "Sensor frames, while tracking, with too few LEDs matched to fit the position. It rises while the controller's LEDs are partly hidden.",
        "Not visible" => "Sensor frames in which no LED of the controller faced that sensor, so there was nothing to see.",
        "Searched" => "Acquisitions found by the tracker's own search of the video, using the controller's known orientation.",
        "Accel bias" => "The size of the accelerometer error the tracker has estimated for this controller, which it corrects for. A value that keeps growing ends the track as a wrong lock.",
        "Bias x, y, z" => "The estimated accelerometer error along each of the controller's axes, in m/s².",
        "Verified bias" => "Whether this controller's accelerometer error has been confirmed and saved for later sessions, or is still being learned.",
        // Sensors.
        "Detail" => "Why this sensor is not active.",
        "Failure kind" => "The reported reason the sensor stream failed to start.",
        "Error code" => "The error code reported when starting the sensor.",
        "OS error" => "The operating system error reported when starting the sensor.",
        "Serial" => "The sensor's serial number, as printed on it and used in its calibration.",
        "Video" => "How the sensor sends video: raw is uncompressed, on a USB 3 port; jpeg is compressed, on a USB 2 port, and is decoded before tracking. The alt setting is the USB bandwidth mode its video uses.",
        "Frame rate" => "Video frames a second received from the sensor. All sensors should show the same steady rate; a lower one or 0 means its video is dropping.",
        "Dropped" => "Video frames from this sensor that were lost or could not be used. A few are normal; a rising count points to a USB bandwidth or cable problem.",
        "Fixes L / R" => "How many times this sensor's video fixed the left and the right controller's position. Both rise while the controllers are in its view.",
        "Agreement" => "How closely this sensor agrees with the other sensors on the controllers' positions, in pixels of its image: the median difference and the steady offset (bias). A median at or under 0.35 px is good, up to 0.60 px fair; more means the sensor may have moved.",
        "Checks" => "How often this sensor's view was compared with the other sensors', and how many comparisons disagreed. A small share of misses is normal.",
        "Calibration fit" => "How well the room calibration fits this sensor: the RMS error in pixels of the LEDs it saw during calibration, and how many views it used. Lower is better.",
        "Position" => "Where the room calibration puts this sensor, in meters from the room's origin (x, y, z).",
        "Pose" => "Whether this sensor's place in the room is in use: placed is calibrated and tracking, moved means it was bumped and is being placed again, released means it is accepted for now with a recheck to come, and given_up means no pose fits its view, so it is left out.",
        "Landmark shift" => "How far the fixed bright spots in this sensor's view have moved in its image since they were learned. Near 0 means the sensor has not moved; a growing shift suggests it was bumped.",
        // Room calibration.
        "Gravity spread" => "How much the controllers' measurements of which way is down disagreed during calibration, in degrees. Lower is better: the floor in VR is leveled from these.",
        "Gravity" => "The strength of gravity the calibration measured. Close to 9.81 m/s² means the controllers' accelerometers read true.",
        "Motion segments" => "Stretches of controller motion the room calibration used.",
        "Samples" => "LED sightings the room calibration used. More samples from more places in the room make a sturdier calibration.",
        "Rejected views" => "Sensor views the room calibration left out because they did not fit the others.",
        "Reference sensor" => "The sensor the room calibration measures the others from.",
        // Headset alignment.
        "Position RMS" => "How far, as an RMS in millimeters, the controllers' tracking and the headset's disagreed after alignment. Lower is better.",
        "Rotation RMS" => "How far, as an RMS in degrees, the controllers' and the headset's orientations disagreed after alignment. Lower is better.",
        "Pairs" => "Matched samples of controller and headset motion the alignment used. More pairs make a sturdier alignment.",
        "Reference system" => "The tracking the controllers are aligned with: lighthouse for base station tracking, or the headset's own tracking.",
        "Tracking base" => "The base station SteamVR tracked the headset from when it was aligned.",
        "Measured stations" => "How many of SteamVR's base stations the headset alignment measured, of those it saw.",
        "Universe" => "SteamVR's ID for the tracked space. If your headset starts a new tracking space or Room Setup runs again, the headset alignment may need redoing.",
        "Base pin" => "The base station cv1touch has SteamVR track the headset from, so that the alignment stays valid, and who set it.",
        // Controller calibration.
        "Left model" | "Right model" => "The controller model offset: how well the controller's 3D model lines up with its tracked LEDs, as an RMS in millimeters, and how many LEDs the fit used. Lower is better.",
        "Left input" | "Right input" => "Whether the controller's trigger, grip and thumbstick ranges use your input calibration or the factory values.",
        // Daemon.
        "Mode" => "What the daemon tracks with: calibrated is the saved room calibration, provisional a rough placement of the sensors before there is one, and capture is setup logging calibration data.",
        "Tracker" => "Whose controller poses the daemon publishes: cv1touch's own tracker (Rust) or OpenHMD's.",
        "Shared memory" => "The shared memory name through which the daemon hands poses to the SteamVR driver.",
        "Generation" => "A random number the daemon picks each time it starts. It changes when the daemon restarts.",
        "Queued frames" => "Sensor frames waiting to be processed now. 0 to a few means tracking keeps up with the video.",
        "Dropped frames" => "Sensor frames dropped because tracking fell behind and newer ones replaced them. It should rise only rarely.",
        "Dropped clocks" => "Sensor timing samples dropped before they could be used. It should stay at or near 0.",
        "Unknown frames" => "Frames from a sensor the tracker had not admitted, such as one just unplugged. It should stay at or near 0.",
        "Pending dropped" => "Frames the tracking pipeline dropped while they waited. It should stay at or near 0.",
        "Logging" => "A tracking log the daemon is writing, for diagnosis.",
        // Radio.
        "Radio" => "The radio the Touch controllers talk to: the Rift CV1 headset or a FreeTouch USB dongle.",
        "Radio choice" => "Which radio the daemon looks for. Automatic uses whichever is plugged in; with both, it prefers the one with paired controllers, else the Rift headset. Change it in Settings under Controller radio.",
        "Connected" => "Which radios are plugged in, whether or not the daemon is using them.",
        "Paired" => "Which hands have a controller paired to the radio in use, as seen this session or remembered from earlier ones.",
        "Dongle error" => "Why the daemon could not open a connected FreeTouch dongle.",
        "Firmware" => "The FreeTouch dongle's firmware version, and whether it is newer than the versions cv1touch was tested with.",
        "USB drops" => "Reports lost on the USB connection since the dongle was opened. A few are normal; a rising count points to a USB port or cable problem.",
        "Radio faults" => "Faults the dongle's radio reported. This should stay 0; replug the dongle if it rises.",
        "Exposure grid" => "The sensors' exposure timing, taken from the dongle's clock: its period, how often it was anchored, and how often it jumped. Controller position starts once it is anchored.",
        _ => "",
    }
}

fn check_title(name: &str) -> &'static str {
    match name {
        "steamvr_runtime" => "SteamVR runtime",
        "openvr_library" => "OpenVR library",
        "input_profile" => "Controller input profile",
        "render_models" => "Controller models",
        "driver_assets" | "steamvr_driver" => "SteamVR driver",
        "openxr_runtime" => "OpenXR runtime",
        "calibration" => "Room calibration",
        "calibration_loaded" => "Active calibration",
        "registration" | "headset_alignment" => "Headset alignment",
        "render_offsets" => "Controller model offsets",
        "setup" => "Setup",
        "sensors" => "Sensors",
        "sensor_drivers" => "Sensor drivers",
        "daemon" => "Tracking service",
        "sensor_streams" => "Sensor video",
        "sensor_poses" => "Sensor placement",
        "sensor_hotplug" => "Sensor connections",
        "sensor_stream_health" => "Sensor video health",
        "sensor_pair" => "Sensor placement agreement",
        "headset" => "Headset",
        "headset_usb" => "Headset USB",
        "base_station_pin" => "Base station pin",
        "base_stations" => "Base stations",
        "radio" => "Controller radio",
        "radio_slots" => "Dongle reply slots",
        _ => "System check",
    }
}

/// What the `doctor` check `name` looks at.
fn check_tip(name: &str) -> &'static str {
    match name {
        "steamvr_runtime" => "Whether SteamVR is installed where cv1touch looks for it.",
        "openvr_library" => "Whether SteamVR's OpenVR library, which cv1touch uses to talk to SteamVR, is there.",
        "input_profile" => "Whether cv1touch's controller input profile, made from SteamVR's Oculus Touch profile, is installed.",
        "render_models" => "Whether SteamVR's Rift CV1 controller models, which games show for your hands, are there.",
        "driver_assets" | "steamvr_driver" => "Whether cv1touch's SteamVR driver is installed completely.",
        "openxr_runtime" => "Whether the active OpenXR runtime, such as Monado, can give the headset's pose for headset alignment without SteamVR.",
        "calibration" => "Whether the room calibration of the sensors exists and can be used.",
        "calibration_loaded" => "Whether the running tracker has loaded the room calibration.",
        "registration" => "Whether the alignment of cv1touch's tracking with the headset's exists and can be used.",
        "render_offsets" => "Whether the fit of the controller models to their tracked LEDs exists and can be used.",
        "setup" => "Which parts of setup have not been done yet.",
        "sensors" => "Whether the system can see the tracking sensors.",
        "sensor_drivers" => "Whether the sensors have the USB driver cv1touch needs on Windows.",
        "daemon" => "Whether the cv1touchd daemon is running and answering.",
        "sensor_streams" => "Whether every sensor's video started and is running without trouble.",
        "sensor_poses" => "Whether every sensor has a usable place in the room.",
        "sensor_hotplug" => "Whether sensors plugged in or out have been picked up or let go.",
        "sensor_stream_health" => "Whether every open sensor is delivering usable images.",
        "sensor_pair" => "Whether the sensors agree about where they are placed in the room.",
        "headset" => "Whether the Rift headset can be used as a radio or SteamVR uses the headset cv1touch was aligned with.",
        "headset_usb" => "Whether the Rift headset is connected over USB and can be accessed.",
        "headset_alignment" => "Whether SteamVR tracks the headset from a base station the headset alignment measured.",
        "base_station_pin" => "Whether SteamVR tracks the headset from the base station cv1touch asked for.",
        "base_stations" => "Whether the base stations appear to have moved since headset alignment.",
        "radio" => "Which radio the Touch controllers talk to: the Rift headset or a FreeTouch USB dongle.",
        "radio_slots" => "Whether two controllers of the same hand are colliding on one FreeTouch dongle reply slot.",
        _ => "One of cv1touch doctor's checks of the installation and the daemon.",
    }
}

/// What a check's badge means.
fn badge_tip(label: &str) -> &'static str {
    match label {
        "FAIL" => "Failed: this needs fixing before cv1touch can work fully.",
        "TODO" => "Not done yet: run setup.",
        "WARN" => "Works, but something needs your attention.",
        "N/A" => "Not needed: the FreeTouch dongle is the controllers' radio.",
        _ => "Passed: nothing to do here.",
    }
}

const KEY_WIDTH: f32 = 115.0;
const COLUMN_GAP: f32 = 8.0;

fn wrap(ui: &Ui, text: impl Into<egui::WidgetText>, width: f32) -> std::sync::Arc<egui::Galley> {
    text.into().into_galley(
        ui,
        Some(egui::TextWrapMode::Wrap),
        width,
        egui::FontSelection::Default,
    )
}

/// One row of a figures grid: its name and value, both explaining the figure.
fn row(ui: &mut Ui, value_width: f32, key: &str, value: RichText, extra_tip: Option<String>) {
    let tip = tip(key);
    debug_assert!(!tip.is_empty(), "no tooltip for {key}");
    let tip = extra_tip.map_or_else(|| tip.into(), |extra| format!("{tip}\n{extra}"));
    ui.label(wrap(ui, RichText::new(key).weak(), KEY_WIDTH))
        .on_hover_text(&tip);
    ui.label(wrap(ui, value, value_width)).on_hover_text(tip);
    ui.end_row();
}

fn figures(ui: &mut Ui, add: impl FnOnce(&mut Ui, f32)) {
    // Measure before entering the grid: its reported width depends on the previous frame.
    let value_width = (ui.available_width() - KEY_WIDTH - COLUMN_GAP).max(1.0);
    egui::Grid::new(ui.next_auto_id())
        .num_columns(2)
        .min_col_width(KEY_WIDTH)
        .min_row_height(0.0)
        .spacing([COLUMN_GAP, 2.0])
        .show(ui, |ui| add(ui, value_width));
}

fn kv(ui: &mut Ui, rows: &[(&str, String)]) {
    figures(ui, |ui, width| {
        for (k, v) in rows {
            row(ui, width, k, RichText::new(v), None);
        }
    });
}

fn num(value: &Value, digits: usize) -> String {
    match value.as_f64() {
        Some(v) if value.is_f64() => format!("{v:.digits$}"),
        Some(_) => value.to_string(),
        None => "–".to_owned(),
    }
}

fn flags_text(flags: Option<u64>) -> String {
    let Some(flags) = flags else {
        return "–".into();
    };
    if flags == 0 {
        return "none".into();
    }
    let mut words: Vec<_> = ["heard", "in range", "tracked", "radio gap", "asleep"]
        .into_iter()
        .enumerate()
        .filter_map(|(bit, word)| (flags & (1 << bit) != 0).then_some(word))
        .collect();
    if flags & !0x1f != 0 {
        words.push("unknown state");
    }
    words.join(" · ")
}

fn hand_stats(ui: &mut Ui, snap: &Snapshot, status: &Value, i: usize) {
    let hand = &status["hands"][i];
    let t = &hand["tracker"];
    let flags = hand["flags"].as_u64();
    let mut rows = vec![
        (
            "Optical rate",
            snap.hand_rates[i].map_or("–".into(), |r| format!("{r:.1} Hz")),
        ),
        ("Flags", flags_text(flags)),
        (
            "Battery",
            hand["battery_percent"]
                .as_i64()
                .map_or("–".into(), |b| format!("{b}%")),
        ),
        (
            "Radio loss",
            hand["radio_lost_percent"]
                .as_f64()
                .map_or("–".into(), |l| format!("{l:.2}%")),
        ),
        (
            "Tracking",
            t["tracking"]
                .as_bool()
                .map_or("–".into(), |b| if b { "yes" } else { "no" }.into()),
        ),
    ];
    if model::is_freetouch_dongle(status) {
        if let Some(slot) = model::hand_slot(hand) {
            rows.push(("Radio slot", slot.to_string()));
        }
        if let Some(rssi) = model::hand_rssi(hand) {
            rows.push(("Signal", format!("{rssi} dBm")));
        }
    }
    for (field, label) in [
        ("updates", "Updates"),
        ("frames", "Frames"),
        ("acquisitions", "Acquisitions"),
        ("good", "Good"),
        ("wrong_locks", "Wrong locks"),
        ("refused", "Refused"),
        ("unconfirmed", "Unconfirmed"),
        ("rejected", "Rejected"),
        ("out_of_order", "Out of order"),
        ("too_few", "Too few LEDs"),
        ("not_visible", "Not visible"),
        ("searched", "Searched"),
    ] {
        rows.push((label, num(&t[field], 0)));
    }
    let bias = vec3(&t["accel_bias"]);
    rows.push((
        "Accel bias",
        bias.map_or("–".into(), |b| format!("{:.3} m/s²", norm(b))),
    ));
    rows.push((
        "Bias x, y, z",
        bias.map_or("–".into(), |b| {
            format!("{:.3}, {:.3}, {:.3}", b[0], b[1], b[2])
        }),
    ));
    rows.push((
        "Verified bias",
        vec3(&t["verified_accel_bias"]).map_or("Learning".into(), |b| {
            format!("Verified, {:.3} m/s²", norm(b))
        }),
    ));
    figures(ui, |ui, width| {
        for (k, v) in rows {
            let flag_level = match k {
                "Wrong locks" if t["wrong_locks"].as_u64().is_some_and(|n| n > 0) => {
                    Some(Level::Bad)
                }
                "Refused" if t["refused"].as_u64().is_some_and(|n| n > 0) => Some(Level::Warning),
                _ => None,
            };
            let text = if k == "Flags" {
                RichText::new(v)
            } else {
                mono(v)
            };
            let text = if let Some(level) = flag_level {
                text.color(color(ui, level))
            } else {
                text
            };
            let extra = (k == "Flags")
                .then_some(flags)
                .flatten()
                .map(|f| format!("Raw flags: {f:#04x}"));
            row(ui, width, k, text, extra);
        }
    });
}

fn sensor_stats(
    ui: &mut Ui,
    snap: &Snapshot,
    status: &Value,
    config: &ConfigStats,
    i: usize,
    sensor: &Value,
) {
    let serial = sensor["serial"].as_str().unwrap_or("unknown");
    let (state, hint, level) = sensor_state(snap, sensor);
    let alt = status["sensor_streams"]
        .as_array()
        .into_iter()
        .flatten()
        .find(|s| {
            s["serial"]
                .as_str()
                .is_some_and(|s| s.eq_ignore_ascii_case(serial))
        })
        .and_then(|s| s["alt_setting"].as_i64());
    let a = &sensor["agreement"];
    let miss = match (a["checks"].as_u64(), a["misses"].as_u64()) {
        (Some(c), Some(m)) if c > 0 => format!("{m} ({:.1}%)", m as f64 * 100.0 / c as f64),
        (_, Some(m)) => m.to_string(),
        _ => "–".into(),
    };
    let fit = config.sensor(serial);
    let position = vec3(&sensor["camera_pos"]).map_or("–".into(), |p| {
        format!("({:.3}, {:.3}, {:.3}) m", p[0], p[1], p[2])
    });
    let mut rows = vec![
        ("Serial", serial.to_owned()),
        (
            "Video",
            format!(
                "{}{}",
                sensor["video_format"].as_str().unwrap_or("–"),
                alt.map_or(String::new(), |a| format!(", alt setting {a}"))
            ),
        ),
        (
            "Frame rate",
            snap.rates
                .get(&key(sensor))
                .map_or("–".into(), |r| format!("{r:.1} fps")),
        ),
        ("Dropped", num(&sensor["frames_dropped"], 0)),
        (
            "Fixes L / R",
            format!(
                "{} / {}",
                num(&sensor["fixes"][0], 0),
                num(&sensor["fixes"][1], 0)
            ),
        ),
        (
            "Agreement",
            format!(
                "median {} px, bias {} px",
                num(&a["median_px"], 2),
                num(&a["bias_px"], 2)
            ),
        ),
        ("Checks", format!("{}, misses {miss}", num(&a["checks"], 0))),
        (
            "Calibration fit",
            fit.map_or("–".into(), |f| {
                format!(
                    "{} px over {} views",
                    num(&f["rms_px"], 3),
                    num(&f["observations"], 0)
                )
            }),
        ),
        ("Position", position),
        ("Pose", {
            let placement = if sensor["placed"] == 1 {
                "placed"
            } else {
                "not placed"
            };
            match sensor["pose"]["state"].as_str() {
                Some(state) if state != placement => format!("{state} ({placement})"),
                _ => placement.to_owned(),
            }
        }),
    ];
    if let Some(shift) = sensor["landmark_shift"].as_object() {
        rows.push((
            "Landmark shift",
            format!(
                "dx {} dy {} px over {} landmarks",
                num(&shift["dx"], 2),
                num(&shift["dy"], 2),
                shift.get("landmarks").map_or("–".into(), Value::to_string)
            ),
        ));
    }
    card(ui, |ui| {
        ui.horizontal(|ui| {
            dot(ui, level);
            ui.label(RichText::new(format!("Sensor {}", i + 1)).strong());
            ui.label(RichText::new(state).color(color(ui, level)));
        })
        .response
        .on_hover_text(hint);
        kv(ui, &rows);
    });
}

fn connected_text(detected: Option<(bool, bool)>) -> &'static str {
    match detected {
        Some((true, true)) => "Rift headset, FreeTouch dongle",
        Some((true, false)) => "Rift headset",
        Some((false, true)) => "FreeTouch dongle",
        Some((false, false)) => "None",
        None => "–",
    }
}

/// The controllers' radio, and for a FreeTouch dongle its health and exposure timing.
fn radio_stats(ui: &mut Ui, status: &Value) {
    let mut choice = model::effective_radio_mode(status)
        .map_or("–", model::radio_mode_label)
        .to_owned();
    if model::radio_mode_override(status).is_some() {
        choice.push_str(" (set by CV1TOUCH_RADIO)");
    }
    let mut rows = vec![
        (
            "Radio",
            model::radio_name(status).unwrap_or("–").to_owned(),
            None,
        ),
        ("Radio choice", choice, None),
        (
            "Connected",
            connected_text(model::radio_detected(status)).to_owned(),
            None,
        ),
    ];
    if let Some(paired) = model::paired_hands(status) {
        rows.push(("Paired", paired.to_owned(), None));
    }
    if let Some(error) = model::radio_dongle_error(status) {
        rows.push(("Dongle error", error.to_owned(), Some(Level::Warning)));
    }
    if model::is_freetouch_dongle(status) {
        let newer = model::radio_firmware_newer(status);
        rows.push((
            "Firmware",
            format!(
                "{}{}",
                model::radio_firmware(status).unwrap_or("–"),
                if newer { ", newer than tested" } else { "" }
            ),
            newer.then_some(Level::Warning),
        ));
        let drops = model::radio_drops(status);
        rows.push((
            "USB drops",
            drops.map_or("–".into(), |n| n.to_string()),
            None,
        ));
        let faults = model::radio_faults(status);
        rows.push((
            "Radio faults",
            faults.map_or("–".into(), |n| n.to_string()),
            faults.filter(|n| *n > 0).map(|_| Level::Bad),
        ));
        let e = &status["radio"]["exposure"];
        if e.is_object() {
            let anchors = e["anchors"].as_u64().unwrap_or(0);
            let grid = if anchors == 0 {
                "waiting for the dongle's clock".to_owned()
            } else {
                format!(
                    "{} ms period, {anchors} anchor{}, {} jumps",
                    e["period_us"]
                        .as_f64()
                        .map_or("–".into(), |us| format!("{:.1}", us / 1000.0)),
                    if anchors == 1 { "" } else { "s" },
                    num(&e["jumps"], 0)
                )
            };
            rows.push((
                "Exposure grid",
                grid,
                (anchors == 0).then_some(Level::Warning),
            ));
        }
    }
    card(ui, |ui| {
        title(ui, "Radio");
        figures(ui, |ui, width| {
            for (key, value, level) in rows {
                let text = RichText::new(value);
                let text = match level {
                    Some(level) => text.color(color(ui, level)),
                    None => text,
                };
                row(ui, width, key, text, None);
            }
        });
    });
}

fn inactive_sensor_stats(
    ui: &mut Ui,
    config: &ConfigStats,
    i: usize,
    sensor: &model::PendingSensorRow<'_>,
) {
    card(ui, |ui| {
        ui.horizontal(|ui| {
            dot(ui, sensor.level);
            ui.label(RichText::new(format!("Sensor {}", i + 1)).strong());
            ui.label(RichText::new(sensor.label).color(color(ui, sensor.level)));
        })
        .response
        .on_hover_text(&sensor.detail);
        let mut rows = vec![
            ("Serial", sensor.serial.to_owned()),
            ("Detail", sensor.detail.clone()),
        ];
        if let Some(fit) = config.sensor(sensor.serial) {
            rows.push((
                "Calibration fit",
                format!(
                    "{} px over {} views",
                    num(&fit["rms_px"], 3),
                    num(&fit["observations"], 0)
                ),
            ));
        }
        if let Some(failure) = sensor.failure {
            let kind = failure["error_kind"].as_str().unwrap_or("unknown");
            rows.push((
                "Failure kind",
                crate::model::stream_failure_label(kind)
                    .unwrap_or(kind)
                    .to_owned(),
            ));
            for (field, name) in [("error_code", "Error code"), ("os_error", "OS error")] {
                if let Some(code) = failure[field].as_i64().filter(|code| *code != 0) {
                    rows.push((name, code.to_string()));
                }
            }
        }
        kv(ui, &rows);
    });
}

fn sensors(ui: &mut Ui, snap: &Snapshot, status: &Value, config: &ConfigStats) {
    enum Sensor<'a> {
        Active(&'a Value),
        Inactive(&'a model::PendingSensorRow<'a>),
    }
    let inactive = model::inactive_sensors(status);
    let sensors: Vec<_> = status["sensors"]
        .as_array()
        .into_iter()
        .flatten()
        .map(Sensor::Active)
        .chain(inactive.iter().map(Sensor::Inactive))
        .enumerate()
        .collect();
    for pair in sensors.chunks(2) {
        ui.columns(2, |columns| {
            for (ui, (i, sensor)) in columns.iter_mut().zip(pair) {
                match sensor {
                    Sensor::Active(sensor) => sensor_stats(ui, snap, status, config, *i, sensor),
                    Sensor::Inactive(sensor) => inactive_sensor_stats(ui, config, *i, sensor),
                }
            }
        });
    }
}

fn room_stats(ui: &mut Ui, config: &ConfigStats, status: Option<&Value>) {
    card(ui, |ui| {
        title(ui, "Room calibration");
        let c = config.calibration.as_ref();
        let s = c.map(|c| &c["stats"]);
        let get = |name: &str, digits| s.map_or("–".into(), |s| num(&s[name], digits));
        kv(
            ui,
            &[
                (
                    "Gravity spread",
                    format!("{}°", get("gravity_spread_deg", 3)),
                ),
                ("Gravity", format!("{} m/s²", get("gravity_mps2", 4))),
                ("Motion segments", get("motion_segments", 0)),
                ("Samples", get("samples", 0)),
                ("Rejected views", get("rejected_views", 0)),
                (
                    "Reference sensor",
                    s.and_then(|s| s["reference"].as_str())
                        .unwrap_or("–")
                        .to_owned(),
                ),
            ],
        );
        title(ui, "Controller calibration");
        let fit = |hand: &str| {
            config.render_fit(hand).map_or("–".into(), |(mm, leds)| {
                format!("{mm:.3} mm, {leds} LEDs")
            })
        };
        let input = status.map(|s| &s["input_calibration"]["calibrated"]);
        let calibrated = |i: usize| {
            input
                .and_then(|c| c[i].as_bool())
                .map_or("–", |b| if b { "calibrated" } else { "factory" })
                .to_owned()
        };
        kv(
            ui,
            &[
                ("Left model", fit("left")),
                ("Right model", fit("right")),
                ("Left input", calibrated(0)),
                ("Right input", calibrated(1)),
            ],
        );
    });
}

fn alignment_stats(ui: &mut Ui, config: &ConfigStats, status: Option<&Value>) {
    card(ui, |ui| {
        title(ui, "Headset alignment");
        let r = config.registration.as_ref();
        let get = |name: &str, digits| r.map_or("–".into(), |r| num(&r[name], digits));
        let pin = status.map(|s| &s["alignment"]["base_pin"]);
        kv(
            ui,
            &[
                ("Position RMS", format!("{} mm", get("pos_rms_mm", 2))),
                ("Rotation RMS", format!("{}°", get("rot_rms_deg", 2))),
                ("Pairs", get("pairs", 0)),
                (
                    "Reference system",
                    r.and_then(|r| r["reference_system"].as_str())
                        .unwrap_or("–")
                        .to_owned(),
                ),
                (
                    "Tracking base",
                    r.and_then(|r| r["tracking_base"].as_str())
                        .unwrap_or("–")
                        .to_owned(),
                ),
                (
                    "Measured stations",
                    r.map_or("–".into(), |r| {
                        format!(
                            "{} of {}",
                            r["measured"].as_array().map_or(0, Vec::len),
                            r["stations"].as_array().map_or(0, Vec::len)
                        )
                    }),
                ),
                (
                    "Universe",
                    status
                        .map(|s| &s["alignment"]["universe"])
                        .filter(|u| !u.is_null())
                        .or(r.map(|r| &r["universe_id"]))
                        .map_or("–".into(), |u| num(u, 0)),
                ),
                (
                    "Base pin",
                    pin.map_or("–".into(), |p| {
                        match (p["base"].as_str(), p["waiting_for"].as_str()) {
                            (_, Some(w)) => format!("waiting for {w}"),
                            (Some(b), None) => {
                                format!("{b} ({})", p["owner"].as_str().unwrap_or("owner unknown"))
                            }
                            (None, None) => "none".into(),
                        }
                    }),
                ),
            ],
        );
    });
}

fn daemon_stats(ui: &mut Ui, status: &Value) {
    card(ui, |ui| {
        title(ui, "Daemon");
        let q = &status["camera_queue"];
        let mut rows = vec![
            ("Mode", status["mode"].as_str().unwrap_or("–").to_owned()),
            (
                "Tracker",
                status["tracker"].as_str().unwrap_or("–").to_owned(),
            ),
            (
                "Shared memory",
                status["shm"].as_str().unwrap_or("–").to_owned(),
            ),
            ("Generation", num(&status["generation"], 0)),
            ("Queued frames", num(&q["queued_frames"], 0)),
            ("Dropped frames", num(&q["dropped_frames"], 0)),
            ("Dropped clocks", num(&q["dropped_clocks"], 0)),
            ("Unknown frames", num(&q["unknown_frames"], 0)),
            ("Pending dropped", num(&q["pending_frames_dropped"], 0)),
        ];
        let log = &status["recording_status"];
        if log["state"].as_str().is_some_and(|s| s != "idle") {
            let raw = log["message"]
                .as_str()
                .filter(|s| !s.is_empty())
                .or(log["state"].as_str())
                .unwrap_or("–");
            let text = raw
                .strip_prefix("Recording")
                .map(|rest| format!("Logging{rest}"))
                .or_else(|| {
                    raw.strip_prefix("recording")
                        .map(|rest| format!("logging{rest}"))
                })
                .unwrap_or_else(|| raw.to_owned());
            rows.push(("Logging", text));
        }
        kv(ui, &rows);
    });
}

fn check_state<'a>(check: &'a Value, status: Option<&Value>) -> (&'static str, Level, &'a str) {
    let detail = check["detail"].as_str().unwrap_or("");
    if model::headset_check_moot(check, status) {
        ("N/A", Level::Quiet, badge_tip("N/A"))
    } else if check["ok"] != true {
        ("FAIL", Level::Bad, detail)
    } else if let Some(rest) = detail.strip_prefix("todo: ") {
        ("TODO", Level::Warning, rest)
    } else if let Some(rest) = detail.strip_prefix("warning: ") {
        ("WARN", Level::Warning, rest)
    } else {
        ("OK", Level::Good, detail)
    }
}

fn checks(snap: &Snapshot) -> impl Iterator<Item = &Value> {
    snap.doctor
        .as_ref()
        .and_then(|doctor| doctor["checks"].as_array())
        .into_iter()
        .flatten()
}

fn diagnostics(ui: &mut Ui, snap: &Snapshot) {
    card(ui, |ui| {
        title(ui, "Diagnostic checks");
        match (&snap.doctor, &snap.doctor_error) {
            (Some(_), _) => {
                let title_width = 145.0;
                let detail_width = (ui.available_width() - title_width - 65.0).max(1.0);
                egui::Grid::new("checks")
                    .num_columns(3)
                    .min_row_height(0.0)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        for check in checks(snap) {
                            let (label, level, detail) = check_state(check, snap.status.as_ref());
                            let name = check["name"].as_str().unwrap_or("check");
                            let tip = format!("{}\nCheck ID: {name}", check_tip(name));
                            badge(ui, level, label).on_hover_text(badge_tip(label));
                            ui.label(wrap(ui, check_title(name), title_width))
                                .on_hover_text(&tip);
                            ui.label(wrap(ui, detail, detail_width)).on_hover_text(tip);
                            ui.end_row();
                        }
                    });
            }
            (None, Some(error)) => {
                ui.label(error);
            }
            (None, None) => {
                ui.label(RichText::new("Running checks…").weak());
            }
        }
    });
}

pub(super) fn tab(ui: &mut Ui, view: &View) {
    let snap = view.snap;
    let config = view.config;
    let status = snap.status.as_ref();
    let checks_first = checks(snap)
        .any(|check| matches!(check_state(check, status).1, Level::Bad | Level::Warning));
    if checks_first {
        diagnostics(ui, snap);
    }
    if let Some(status) = status {
        ui.columns(2, |columns| {
            for (i, ui) in columns.iter_mut().enumerate() {
                card(ui, |ui| {
                    title(
                        ui,
                        if i == 0 {
                            "Left controller"
                        } else {
                            "Right controller"
                        },
                    );
                    hand_stats(ui, snap, status, i);
                });
            }
        });
        ui.columns(2, |columns| {
            radio_stats(&mut columns[0], status);
            daemon_stats(&mut columns[1], status);
        });
        sensors(ui, snap, status, config);
    } else {
        card(ui, |ui| {
            ui.label(RichText::new("No live status from the daemon.").weak());
        });
    }
    ui.columns(2, |columns| {
        room_stats(&mut columns[0], config, status);
        alignment_stats(&mut columns[1], config, status);
    });
    if !checks_first {
        diagnostics(ui, snap);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain(text: &str) -> bool {
        text.ends_with('.') && text.split_whitespace().count() >= 4
    }

    #[test]
    fn every_doctor_check_and_badge_is_explained() {
        for name in [
            "steamvr_runtime",
            "openvr_library",
            "input_profile",
            "render_models",
            "driver_assets",
            "steamvr_driver",
            "openxr_runtime",
            "calibration",
            "calibration_loaded",
            "registration",
            "render_offsets",
            "setup",
            "sensor_drivers",
            "sensors",
            "daemon",
            "sensor_streams",
            "sensor_poses",
            "sensor_hotplug",
            "sensor_stream_health",
            "sensor_pair",
            "headset",
            "headset_usb",
            "headset_alignment",
            "base_station_pin",
            "base_stations",
            "radio",
            "radio_slots",
        ] {
            assert!(plain(check_tip(name)), "{name}");
            assert_ne!(check_tip(name), check_tip("a future check"), "{name}");
        }
        assert!(plain(check_tip("a future check")));
        for label in ["OK", "WARN", "TODO", "FAIL", "N/A"] {
            assert!(plain(badge_tip(label)), "{label}");
        }
    }

    #[test]
    fn flags_decode_known_and_unknown_states() {
        assert_eq!(flags_text(None), "–");
        assert_eq!(flags_text(Some(0)), "none");
        assert_eq!(flags_text(Some(0x07)), "heard · in range · tracked");
        assert_eq!(flags_text(Some(0x19)), "heard · radio gap · asleep");
        assert_eq!(flags_text(Some(0x21)), "heard · unknown state");
    }

    #[test]
    fn check_titles_translate_ids() {
        for (id, title) in [
            ("sensor_streams", "Sensor video"),
            ("headset_usb", "Headset USB"),
            ("steamvr_runtime", "SteamVR runtime"),
            ("radio", "Controller radio"),
            ("future_check", "System check"),
        ] {
            assert_eq!(check_title(id), title);
        }
    }

    #[test]
    fn connected_text_distinguishes_none_from_unreported() {
        assert_eq!(connected_text(None), "–");
        assert_eq!(connected_text(Some((false, false))), "None");
        assert_eq!(connected_text(Some((true, false))), "Rift headset");
        assert_eq!(connected_text(Some((false, true))), "FreeTouch dongle");
        assert_eq!(
            connected_text(Some((true, true))),
            "Rift headset, FreeTouch dongle"
        );
    }

    #[test]
    fn moot_headset_check_does_not_count_as_a_failure() {
        use serde_json::json;

        let headset = json!({"name": "headset_usb", "ok": false});
        let dongle = json!({"radio": {"kind": "freetouch"}});
        let warning = json!({"name": "sensor_streams", "ok": true, "detail": "warning: Low rate"});
        assert_eq!(check_state(&headset, Some(&dongle)).0, "N/A");
        assert_eq!(check_state(&headset, None).0, "FAIL");
        assert_eq!(check_state(&warning, Some(&dongle)).0, "WARN");
    }

    /// Every figure goes through `row`, which explains it; rendering the full Stats tab
    /// (`screenshots`) fails on a figure `tip` does not know.
    #[test]
    fn every_figure_goes_through_row() {
        let source = include_str!("stats.rs");
        let grid_labels = source
            .matches(&["RichText::new(key)", ".weak()"].concat())
            .count();
        assert_eq!(grid_labels, 1, "a figure is labelled outside row()");
        for key in [
            "Optical rate",
            "Landmark shift",
            "Logging",
            "Pending dropped",
            "Searched",
            "Detail",
            "Failure kind",
            "Error code",
            "OS error",
            "Radio",
            "Radio choice",
            "Connected",
            "Paired",
            "Dongle error",
            "Radio slot",
            "Signal",
            "Firmware",
            "USB drops",
            "Radio faults",
            "Exposure grid",
        ] {
            assert!(plain(tip(key)), "{key}");
        }
        assert_eq!(tip("not a figure"), "");
    }
}
