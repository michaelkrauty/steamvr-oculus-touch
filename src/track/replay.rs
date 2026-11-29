// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Offline replay of a cv1touchd recording through the tracking pipeline, in the order the daemon
//! wrote the records: a frame's record is written after its image processing, so frames reach the
//! trackers as late as they reached the engine live.

use std::path::Path;

use nalgebra::{Isometry3, Vector3};

use super::factory::Imu;
use super::pipeline::{device_hand, FrameEvent, Pipeline, Probe};
use super::tracker::Stats;
use crate::calib::camera::CameraModel;
use crate::calib::capture::Led;
use crate::calib::file::CalibrationFile;
use crate::calib::{iso_from_xyzw, vec3};
use crate::engine::cstr_field;
use crate::eval::Published;
use crate::recorder::{self, Reader};

pub use super::pipeline::Options;

#[derive(Debug, Clone, Default)]
pub struct Replay {
    /// Per hand: every output while tracking, stamped with its IMU sample's host time.
    pub hands: [Vec<Published>; 2],
    /// Per hand, alongside `hands`: the filter's (gyro, accel) biases.
    pub biases: [Vec<(Vector3<f64>, Vector3<f64>)>; 2],
    /// With `Options::delayed_ns`: per hand, the pose that long before each output, with the
    /// frames that arrived since applied (stamped at that earlier time).
    pub delayed: [Vec<Published>; 2],
    pub stats: [Stats; 2],
    /// With `Options::trace`: each tracker's miss diagnostics (see `Tracker::misses`).
    pub misses: [Vec<(usize, usize, usize, usize)>; 2],
    pub fits: [Vec<(usize, usize)>; 2],
    /// Why replay stopped before the end of the recording, if applicable.
    pub stopped: Option<String>,
    pub frames_skipped: u64,
    /// Pending frames evicted by each registered camera's bounded backlog.
    pub frames_dropped: u64,
    pub events: Vec<FrameEvent>,
    pub probes: Vec<Probe>,
    /// Each sensor's agreement with the others at the end (see `Pipeline::camera_agreement`).
    pub agreement: Vec<(String, super::tracker::CameraAgreement)>,
}

/// `imu` finds a controller's factory IMU data from its LED model (see `factory`).
pub fn replay(
    path: &Path,
    cal: &CalibrationFile,
    imu: &dyn Fn(&[Led]) -> Option<Imu>,
    o: &Options,
) -> Result<Replay, String> {
    let mut p = Pipeline::new(o.clone());
    let mut out = Replay::default();
    let mut last_body: [Option<(i32, Vec<Led>, Imu)>; 2] = [None, None];
    let o_delayed = o.delayed_ns;
    let reader = Reader::open(path)?;
    let start_host_ns = reader.start_host_ns;
    for rec in reader {
        match rec.rtype {
            recorder::SENSOR_ADDED => {
                let serial = String::from_utf8_lossy(&rec.payload);
                let elapsed = rec.host_ns.saturating_sub(start_host_ns) as f64 * 1e-9;
                out.stopped = Some(format!("replay stopped {elapsed:.1} s into the recording when sensor {serial} was plugged in: the recording cannot be reproduced exactly past that point, so the rest was left out"));
                break;
            }
            recorder::SENSOR_INFO => {
                let Some(s) = recorder::decode_sensor_info(&rec.payload) else {
                    continue;
                };
                let serial = cstr_field(&s.serial);
                // as live: the calibration's serial may be spelled in another letter case
                if let Some(entry) = cal.sensor(&serial) {
                    let w = iso_from_xyzw(entry.orient_xyzw, entry.pos);
                    p.sensor(&serial, CameraModel::from_sensor(&s), w);
                } else if o
                    .probe_sensors
                    .iter()
                    .any(|s| crate::status::same_sensor(s, &serial))
                {
                    // a sensor being placed has no pose yet; probing needs only its frames
                    p.sensor(&serial, CameraModel::from_sensor(&s), Isometry3::identity());
                }
            }
            recorder::LED_MODEL => {
                let Some((device, model)) = recorder::decode_led_model(&rec.payload) else {
                    continue;
                };
                let Some(hand) = device_hand(device) else {
                    continue;
                };
                let leds: Vec<Led> = model
                    .iter()
                    .map(|l| Led {
                        pos: vec3(l.pos),
                        dir: vec3(l.dir),
                    })
                    .collect();
                let imu = imu(&leds).ok_or_else(|| format!("no factory IMU position for device {device} (no cached Touch configuration matches its LED model)"))?;
                if let Some(tr) = p.tracker(hand) {
                    if tr.body.leds == leds && tr.body.imu_pos == imu.position {
                        continue;
                    }
                }
                if p.has_body(hand) {
                    // Preserve already-finalized probes (each carries its own LED model) before
                    // `body` resets this hand's pipeline state for the replacement controller.
                    out.probes.append(&mut p.probes);
                }
                last_body[hand] = Some((device, leds.clone(), imu));
                p.body(device, leds, imu.position);
                p.gyro_range(device, imu.gyro);
            }
            recorder::TRACKER_RESET => {
                let Some((device, _gen)) = recorder::decode_tracker_reset(&rec.payload) else {
                    continue;
                };
                let Some(hand) = device_hand(device) else {
                    continue;
                };
                if let Some((body_dev, leds, imu)) = last_body[hand].clone() {
                    if p.has_body(hand) {
                        out.probes.append(&mut p.probes);
                    }
                    p.body(body_dev, leds, imu.position);
                    p.gyro_range(body_dev, imu.gyro);
                }
            }
            recorder::RAW_REPORT => {
                if let Some((0, d)) = recorder::decode_raw(&rec.payload) {
                    p.hmd_report(rec.host_ns, d);
                }
            }
            recorder::CONTROLLER_STATE => {
                let Some((hand, st)) = recorder::decode_state(&rec.payload) else {
                    continue;
                };
                if hand > 1 {
                    continue;
                }
                if let Some(s) = p.imu(
                    hand,
                    st.device_time_ns,
                    st.received_host_ns,
                    vec3(st.imu_gyro),
                    vec3(st.imu_accel),
                ) {
                    let o = s.output;
                    out.hands[hand].push(Published {
                        t_ns: s.host_ns,
                        pose: o.world_from_model,
                        vel: o.vel,
                        ang_vel_world: o.ang_vel_world,
                    });
                    out.biases[hand].push((o.gyro_bias, o.accel_bias));
                    if let (Some(d), Some(tr)) = (o_delayed, p.tracker(hand)) {
                        if let Some(f) = tr.filter_at(o.t.saturating_sub(d)) {
                            out.delayed[hand].push(Published {
                                t_ns: s.host_ns - d,
                                pose: tr.body.world_from_model(&f.x),
                                vel: f.x.v,
                                ang_vel_world: Vector3::zeros(),
                            });
                        }
                    }
                }
            }
            recorder::INSPECTION_IDENTITY => {
                if let Some(event) = recorder::decode_inspection_identity(&rec.payload) {
                    p.inspection_identity(&event);
                }
            }
            // As live, where each engine gets a new pipeline and the restored pose's
            // acknowledgement retires the sensor's tombstones: the frames before these
            // records were the engine's last for them.
            recorder::ENGINE_SESSION => {
                out.probes.append(&mut p.probes);
                p.new_engine_session();
            }
            recorder::IDENTITIES_RETIRED => {
                if let Ok(serial) = std::str::from_utf8(&rec.payload) {
                    p.retire_identities(serial);
                }
            }
            recorder::FRAME_OBS => {
                if let Some((info, blobs)) = recorder::decode_frame_obs(&rec.payload) {
                    p.frame(&info, &blobs);
                }
            }
            _ => {}
        }
    }
    for hand in 0..2 {
        out.stats[hand] = p.stats(hand);
        out.misses[hand] = p.tracker(hand).map_or_else(Vec::new, |t| t.misses.clone());
        out.fits[hand] = p.tracker(hand).map_or_else(Vec::new, |t| t.fits.clone());
    }
    out.frames_skipped = p.frames_skipped;
    out.frames_dropped = p.frames_dropped;
    out.agreement = p.camera_agreement();
    out.events = std::mem::take(&mut p.events);
    out.probes.append(&mut p.probes);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::file::CalibrationFile;
    use crate::engine::{LedEntry, Sensor};
    use crate::recorder::{as_bytes, led_model_prefix, Recorder, LED_MODEL, SENSOR_INFO};
    use crate::shm::{ControllerState, HAND_LEFT};

    #[test]
    fn replay_keeps_identical_led_model_and_replaces_on_swap() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("swap.rec");
        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1).unwrap();

        let mut sensor = Sensor::default();
        for (dst, &b) in sensor.serial.iter_mut().zip(b"CAM1") {
            *dst = b as std::ffi::c_char;
        }
        sensor.width = 1280;
        sensor.height = 960;
        sensor.fx = 715.0;
        sensor.fy = 715.0;
        sensor.cx = 640.0;
        sensor.cy = 480.0;
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);

        let model_a = [LedEntry {
            pos: [0.01, 0.0, 0.0],
            dir: [0.0, 0.0, 1.0],
        }];
        let model_b = [LedEntry {
            pos: [0.03, 0.01, 0.0],
            dir: [0.0, 0.0, 1.0],
        }];
        let write_model = |t: u64, m: &[LedEntry]| {
            let p = led_model_prefix(crate::calib::DEVICE_LEFT, m.len());
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + m.len());
            parts.push(&p);
            for l in m {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, t, &parts);
        };
        let write_imu = |t: u64, dev_ns: u64| {
            let c = ControllerState {
                device_time_ns: dev_ns,
                received_host_ns: t,
                imu_accel: [0.0, 9.81, 0.0],
                ..Default::default()
            };
            let mut hand = [0u8; 8];
            hand[..4].copy_from_slice(&(HAND_LEFT as u32).to_le_bytes());
            rec.write(recorder::CONTROLLER_STATE, t, &[&hand, as_bytes(&c)]);
        };

        let cal = CalibrationFile {
            format: crate::calib::file::FORMAT.into(),
            version: crate::calib::file::VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![],
            stats: crate::calib::file::Stats {
                reference: String::new(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        // Recording 1: initial model A + duplicate identical model A (e.g., engine reopen).
        // Tracker must NOT reset, so both IMU samples accumulate.
        write_model(20, &model_a);
        write_imu(1_000_000, 10_000_000);
        write_model(1_500_000, &model_a);
        write_imu(2_000_000, 12_000_000);
        rec.stop();
        let dup = replay(
            &path,
            &cal,
            &|leds| Some(Imu::from(Vector3::new(leds[0].pos.x, 0.0, 0.0))),
            &Options::default(),
        )
        .unwrap();
        assert_eq!(dup.stats[HAND_LEFT].imu_samples, 2);

        // Recording 2: same start, then live swap to model B.
        // Tracker MUST replace and reset, so only the post-swap IMU sample counts.
        let swap_path = tmp.path().join("swap2.rec");
        rec.start(&swap_path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);
        write_model(20, &model_a);
        write_imu(1_000_000, 10_000_000);
        write_model(1_500_000, &model_a);
        write_imu(2_000_000, 12_000_000);
        write_model(3_000_000, &model_b);
        write_imu(4_000_000, 50_000_000);
        rec.stop();
        let result = replay(
            &swap_path,
            &cal,
            &|leds| {
                let x = leds[0].pos.x;
                Some(Imu::from(Vector3::new(x, 0.0, 0.0)))
            },
            &Options::default(),
        )
        .unwrap();
        assert_eq!(result.stats[HAND_LEFT].imu_samples, 1);
    }

    #[test]
    fn replay_resets_tracker_on_tracker_reset_with_unchanged_geometry() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("reset.rec");
        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1).unwrap();

        let mut sensor = Sensor::default();
        for (dst, &b) in sensor.serial.iter_mut().zip(b"CAM1") {
            *dst = b as std::ffi::c_char;
        }
        sensor.width = 1280;
        sensor.height = 960;
        sensor.fx = 715.0;
        sensor.fy = 715.0;
        sensor.cx = 640.0;
        sensor.cy = 480.0;
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);

        let model_a = [LedEntry {
            pos: [0.01, 0.0, 0.0],
            dir: [0.0, 0.0, 1.0],
        }];
        let write_model = |t: u64, dev: i32, m: &[LedEntry]| {
            let p = led_model_prefix(dev, m.len());
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + m.len());
            parts.push(&p);
            for l in m {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, t, &parts);
        };
        let write_imu = |t: u64, hand_idx: usize, dev_ns: u64| {
            let c = ControllerState {
                device_time_ns: dev_ns,
                received_host_ns: t,
                imu_accel: [0.0, 9.81, 0.0],
                ..Default::default()
            };
            let mut hand = [0u8; 8];
            hand[..4].copy_from_slice(&(hand_idx as u32).to_le_bytes());
            rec.write(recorder::CONTROLLER_STATE, t, &[&hand, as_bytes(&c)]);
        };

        let cal = CalibrationFile {
            format: crate::calib::file::FORMAT.into(),
            version: crate::calib::file::VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![],
            stats: crate::calib::file::Stats {
                reference: String::new(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        // Control without TRACKER_RESET: smaller restarted timestamps (< 50 ms) are rejected.
        write_model(20, crate::calib::DEVICE_LEFT, &model_a);
        write_model(21, crate::calib::DEVICE_RIGHT, &model_a);
        write_imu(1_000_000, HAND_LEFT, 50_000_000);
        write_imu(1_000_000, crate::shm::HAND_RIGHT, 50_000_000);
        write_imu(3_000_000, HAND_LEFT, 1_000_000);
        write_imu(4_000_000, HAND_LEFT, 3_000_000);
        write_imu(4_000_000, crate::shm::HAND_RIGHT, 52_000_000);
        rec.stop();
        let without_reset = replay(
            &path,
            &cal,
            &|leds| Some(Imu::from(Vector3::new(leds[0].pos.x, 0.0, 0.0))),
            &Options::default(),
        )
        .unwrap();
        assert_eq!(without_reset.stats[HAND_LEFT].imu_samples, 1);
        assert_eq!(without_reset.stats[crate::shm::HAND_RIGHT].imu_samples, 2);

        // With TRACKER_RESET for left: its clock/tracker resets so both smaller post-reset
        // timestamps are accepted while right stays intact.
        let reset_path = tmp.path().join("reset_with_boundary.rec");
        rec.start(&reset_path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);
        write_model(20, crate::calib::DEVICE_LEFT, &model_a);
        write_model(21, crate::calib::DEVICE_RIGHT, &model_a);
        write_imu(1_000_000, HAND_LEFT, 50_000_000);
        write_imu(1_000_000, crate::shm::HAND_RIGHT, 50_000_000);
        rec.write(
            recorder::TRACKER_RESET,
            2_000_000,
            &[&recorder::tracker_reset_payload(
                crate::calib::DEVICE_LEFT,
                2,
            )],
        );
        write_imu(3_000_000, HAND_LEFT, 1_000_000);
        write_imu(4_000_000, HAND_LEFT, 3_000_000);
        write_imu(4_000_000, crate::shm::HAND_RIGHT, 52_000_000);
        rec.stop();

        let result = replay(
            &reset_path,
            &cal,
            &|leds| Some(Imu::from(Vector3::new(leds[0].pos.x, 0.0, 0.0))),
            &Options::default(),
        )
        .unwrap();
        assert_eq!(result.stats[HAND_LEFT].imu_samples, 2);
        assert_eq!(result.stats[crate::shm::HAND_RIGHT].imu_samples, 2);
    }
}
