// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Offline replay of a cv1touchd recording through the tracking pipeline, in the order the daemon
//! wrote the records: a frame's record is written after its image processing, so frames reach the
//! trackers as late as they reached the engine live.

use std::collections::HashMap;
use std::path::Path;

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};

use super::factory::Imu;
use super::pipeline::{device_hand, FrameEvent, OverlapHint, Pipeline, Probe};
use super::tracker::Stats;
use super::vision::Camera;
use crate::calib::camera::CameraModel;
use crate::calib::capture::{ImuSample, Led};
use crate::calib::file::CalibrationFile;
use crate::calib::refit::{RefitEpoch, RefitSample};
use crate::calib::{iso_from_xyzw, vec3};
use crate::engine::cstr_field;
use crate::eval::Published;
use crate::recorder::{self, Reader};

pub use super::pipeline::Options;

fn flush_hand_diagnostics(out: &mut Replay, p: &Pipeline, hand: usize) {
    out.stats[hand].accumulate(&p.stats(hand));
    if let Some(t) = p.tracker(hand) {
        out.misses[hand].extend_from_slice(&t.misses);
        out.fits[hand].extend_from_slice(&t.fits);
    }
}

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
    /// With `Options::collect_refit`: thinned synchronised multi-camera tracker observations.
    pub refit_samples: Vec<RefitSample>,
    /// With `Options::collect_refit`: tracker observations split at `LED_MODEL` swaps and
    /// `TRACKER_RESET` boundaries, each paired with its own LED model and monotonic IMU stream.
    pub refit_epochs: Vec<RefitEpoch>,
    /// Registered sensors at the end of replay: `(camera_id, serial, Camera)` in serial order.
    pub sensors: Vec<(usize, String, Camera)>,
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
    let mut pending_poses: std::collections::BTreeMap<String, Isometry3<f64>> = Default::default();
    let mut last_body: [Option<(i32, Vec<Led>, Imu)>; 2] = [None, None];
    struct ActiveEpoch {
        device_id: i32,
        leds: Vec<Led>,
        imu: Vec<ImuSample>,
    }
    let mut active_epoch: [Option<ActiveEpoch>; 2] = [None, None];
    let enforce_refit_cap = |out: &mut Replay| {
        if o.refit_max_samples == 0 {
            return;
        }
        if out.refit_samples.len() > o.refit_max_samples {
            out.refit_samples.sort_by_key(|s| s.sample.host_ns);
            let drop = out.refit_samples.len() - o.refit_max_samples;
            out.refit_samples.drain(..drop);
        }
        let total: usize = out.refit_epochs.iter().map(|e| e.samples.len()).sum();
        if total > o.refit_max_samples {
            let mut order: Vec<(u64, usize, usize)> = Vec::with_capacity(total);
            for (ep_idx, ep) in out.refit_epochs.iter().enumerate() {
                for (s_idx, s) in ep.samples.iter().enumerate() {
                    order.push((s.sample.host_ns, ep_idx, s_idx));
                }
            }
            order.sort_by_key(|&(host_ns, ep_idx, s_idx)| (host_ns, ep_idx, s_idx));
            let drop = total - o.refit_max_samples;
            let mut keep: Vec<Vec<bool>> = out
                .refit_epochs
                .iter()
                .map(|ep| vec![true; ep.samples.len()])
                .collect();
            for &(_, ep_idx, s_idx) in &order[..drop] {
                keep[ep_idx][s_idx] = false;
            }
            for (ep, mask) in out.refit_epochs.iter_mut().zip(keep) {
                let mut idx = 0usize;
                ep.samples.retain(|_| {
                    let k = mask[idx];
                    idx += 1;
                    k
                });
            }
            out.refit_epochs.retain(|e| !e.samples.is_empty());
        }
    };
    let flush_hand_epoch = |out: &mut Replay,
                            p: &mut Pipeline,
                            active_epoch: &mut [Option<ActiveEpoch>; 2],
                            hand: usize| {
        if !o.collect_refit {
            return;
        }
        let samples = p.take_hand_refit_samples(hand);
        out.refit_samples.extend(samples.iter().cloned());
        if let Some(ep) = active_epoch[hand].take() {
            if !samples.is_empty() || !ep.imu.is_empty() {
                out.refit_epochs.push(RefitEpoch {
                    device_id: ep.device_id,
                    leds: ep.leds,
                    samples,
                    imu: ep.imu,
                });
            }
        }
        enforce_refit_cap(out);
    };
    let o_delayed = o.delayed_ns;
    // Live, a frame's bridge hints are computed after its FRAME_OBS is written, so their
    // records follow it; collect them first. The frame is identified by serial and stamp.
    let mut hints: HashMap<(String, u64), [Option<OverlapHint>; 2]> = HashMap::new();
    let mut hint_reader = Reader::open(path)?;
    while let Some(rec) = hint_reader.next_of(recorder::OVERLAP_HINT) {
        if let Some((serial, ns, hand, hint)) = recorder::decode_overlap_hint(&rec.payload) {
            hints.entry((serial, ns)).or_default()[hand] = Some(hint);
        }
    }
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
                let id = crate::status::sensor_identity(&serial);
                // as live: the calibration's serial may be spelled in another letter case
                if let Some(entry) = cal.sensor(&serial) {
                    let w = if o.apply_recorded_poses {
                        pending_poses
                            .remove(&id)
                            .or_else(|| {
                                p.registered_sensors()
                                    .into_iter()
                                    .find(|(_, existing, _)| {
                                        crate::status::same_sensor(existing, &serial)
                                    })
                                    .map(|(_, _, cam)| cam.world_from_cam)
                            })
                            .unwrap_or_else(|| iso_from_xyzw(entry.orient_xyzw, entry.pos))
                    } else {
                        iso_from_xyzw(entry.orient_xyzw, entry.pos)
                    };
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
            recorder::SENSOR_POSES if o.apply_recorded_poses => {
                let Some(poses) = recorder::decode_sensor_poses(&rec.payload) else {
                    continue;
                };
                let registered = p.registered_sensors();
                let mut applied_live = false;
                for entry in poses {
                    let (serial, orient, pos) = (entry.serial, entry.orient_xyzw, entry.pos);
                    let w = Isometry3::from_parts(
                        Translation3::new(pos[0], pos[1], pos[2]),
                        UnitQuaternion::new_normalize(Quaternion::new(
                            orient[3], orient[0], orient[1], orient[2],
                        )),
                    );
                    if let Some((_, existing, cam)) = registered
                        .iter()
                        .find(|(_, s, _)| crate::status::same_sensor(s, &serial))
                    {
                        p.sensor(existing, cam.model, w);
                        p.reset_agreement(existing);
                        applied_live = true;
                    } else {
                        pending_poses.insert(crate::status::sensor_identity(&serial), w);
                    }
                }
                if applied_live {
                    p.reset_refit_samples();
                    out.refit_samples.clear();
                    out.refit_epochs.clear();
                    for ep in active_epoch.iter_mut().flatten() {
                        ep.imu.clear();
                    }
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
                    // `body` resets this hand's pipeline state for the replacement controller,
                    // and accumulate the outgoing tracker's diagnostics so whole-recording
                    // output counts match whole-recording stats/misses/fits.
                    flush_hand_diagnostics(&mut out, &p, hand);
                    out.probes.append(&mut p.probes);
                    flush_hand_epoch(&mut out, &mut p, &mut active_epoch, hand);
                }
                last_body[hand] = Some((device, leds.clone(), imu));
                if o.collect_refit {
                    active_epoch[hand] = Some(ActiveEpoch {
                        device_id: device,
                        leds: leds.clone(),
                        imu: Vec::new(),
                    });
                }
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
                        flush_hand_diagnostics(&mut out, &p, hand);
                        out.probes.append(&mut p.probes);
                        flush_hand_epoch(&mut out, &mut p, &mut active_epoch, hand);
                    }
                    if o.collect_refit {
                        active_epoch[hand] = Some(ActiveEpoch {
                            device_id: body_dev,
                            leds: leds.clone(),
                            imu: Vec::new(),
                        });
                    }
                    p.body(body_dev, leds, imu.position);
                    p.gyro_range(body_dev, imu.gyro);
                }
            }
            recorder::STREAM_OVERLAP => {
                if let Some((hand, overlap)) = recorder::decode_stream_overlap(&rec.payload) {
                    p.set_overlap(hand, overlap);
                }
            }
            recorder::RAW_REPORT => {
                if let Some((0, d)) = recorder::decode_raw(&rec.payload) {
                    p.hmd_report(rec.host_ns, d);
                }
            }
            recorder::RADIO_CLOCK => {
                if let Some(us) = recorder::decode_radio_clock(&rec.payload) {
                    p.hmd_clock_sample(rec.host_ns, us);
                }
            }
            recorder::CONTROLLER_STATE => {
                let Some((hand, st)) = recorder::decode_state(&rec.payload) else {
                    continue;
                };
                if hand > 1 {
                    continue;
                }
                if o.collect_refit {
                    if let Some(ep) = active_epoch[hand].as_mut() {
                        if st.device_time_ns != 0
                            && ep
                                .imu
                                .last()
                                .is_none_or(|l| l.device_time_ns < st.device_time_ns)
                        {
                            ep.imu.push(ImuSample {
                                device_time_ns: st.device_time_ns,
                                accel: vec3(st.imu_accel),
                                gyro: vec3(st.imu_gyro),
                            });
                        }
                    }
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
                p.set_overlap(0, false);
                p.set_overlap(1, false);
            }
            recorder::IDENTITIES_RETIRED => {
                if let Ok(serial) = std::str::from_utf8(&rec.payload) {
                    p.retire_identities(serial);
                }
            }
            recorder::FRAME_OBS => {
                if let Some((info, blobs)) = recorder::decode_frame_obs(&rec.payload) {
                    let h = if hints.is_empty() {
                        None
                    } else {
                        hints.remove(&(cstr_field(&info.serial), info.frame_start_host_ns))
                    };
                    p.frame_with_overlap_hints(&info, &blobs, h.unwrap_or_default());
                }
            }
            _ => {}
        }
    }
    for hand in 0..2 {
        flush_hand_diagnostics(&mut out, &p, hand);
    }
    out.frames_skipped = p.frames_skipped;
    out.frames_dropped = p.frames_dropped;
    out.agreement = p.camera_agreement();
    out.events = std::mem::take(&mut p.events);
    out.probes.append(&mut p.probes);
    let tail = p.take_refit_samples();
    out.refit_samples.extend(tail.iter().cloned());
    if o.collect_refit {
        let mut by_hand: [Vec<RefitSample>; 2] = [Vec::new(), Vec::new()];
        for sample in tail {
            if let Some(hand) = device_hand(sample.sample.device_id) {
                by_hand[hand].push(sample);
            }
        }
        for (hand, samples) in by_hand.into_iter().enumerate() {
            if let Some(ep) = active_epoch[hand].take() {
                if !samples.is_empty() || !ep.imu.is_empty() {
                    out.refit_epochs.push(RefitEpoch {
                        device_id: ep.device_id,
                        leds: ep.leds,
                        samples,
                        imu: ep.imu,
                    });
                }
            }
        }
        enforce_refit_cap(&mut out);
    }
    out.sensors = p.registered_sensors();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::file::{CalibrationFile, SensorEntry, Stats as CalStats, FORMAT, VERSION};
    use crate::engine::Sensor as SensorInfo;
    use crate::engine::{LedEntry, Sensor};
    use crate::recorder::{as_bytes, led_model_prefix, Recorder, LED_MODEL, SENSOR_INFO};
    use crate::shm::{ControllerState, HAND_LEFT};

    fn sensor_info(serial: &str) -> SensorInfo {
        let mut s = SensorInfo::default();
        for (dst, b) in s.serial.iter_mut().zip(serial.bytes()) {
            *dst = b as _;
        }
        s.width = 1280;
        s.height = 960;
        s.fx = 715.0;
        s.fy = 715.0;
        s.cx = 640.0;
        s.cy = 480.0;
        s
    }

    #[test]
    fn replay_applies_recorded_sensor_poses_and_respects_opt_out() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("poses.rec");
        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1_000).unwrap();
        // Pose recorded before SENSOR_INFO (e.g. recording started after an earlier session refit).
        let pre = recorder::encode_sensor_poses(&[("A", [0.0, 0.0, 0.0, 1.0], [1.5, 2.5, 3.5])]);
        rec.write_boundary(recorder::SENSOR_POSES, 1_100, &[&pre]);
        let sa = sensor_info("A");
        let sb = sensor_info("B");
        rec.write(recorder::SENSOR_INFO, 1_200, &[recorder::as_bytes(&sa)]);
        rec.write(recorder::SENSOR_INFO, 1_200, &[recorder::as_bytes(&sb)]);
        // Mid-recording session refit updating both sensors (including case-insensitive serial).
        let mid = recorder::encode_sensor_poses(&[
            ("a", [0.0, 0.0, 0.0, 1.0], [1.6, 2.6, 3.6]),
            ("B", [0.0, 0.0, 0.0, 1.0], [-0.5, 1.0, 2.0]),
        ]);
        rec.write_boundary(recorder::SENSOR_POSES, 2_000, &[&mid]);
        rec.stop();

        let cal = CalibrationFile {
            format: FORMAT.into(),
            version: VERSION,
            created_unix_s: 0,
            world: "test".into(),
            source: "test".into(),
            sensors: vec![
                SensorEntry {
                    serial: "A".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [0.0, 0.0, 0.0],
                    rms_px: 0.1,
                    observations: 100,
                },
                SensorEntry {
                    serial: "B".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [0.0, 0.0, 0.0],
                    rms_px: 0.1,
                    observations: 100,
                },
            ],
            stats: CalStats {
                reference: "A".into(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 1,
                samples: 10,
                rejected_views: 0,
            },
        };

        let applied = replay(&path, &cal, &|_| None, &Options::default()).unwrap();
        let pos_a = applied
            .sensors
            .iter()
            .find(|(_, s, _)| s == "A")
            .unwrap()
            .2
            .world_from_cam
            .translation
            .vector;
        let pos_b = applied
            .sensors
            .iter()
            .find(|(_, s, _)| s == "B")
            .unwrap()
            .2
            .world_from_cam
            .translation
            .vector;
        assert!((pos_a - Vector3::new(1.6, 2.6, 3.6)).norm() < 1e-9);
        assert!((pos_b - Vector3::new(-0.5, 1.0, 2.0)).norm() < 1e-9);

        let fixed = replay(
            &path,
            &cal,
            &|_| None,
            &Options {
                apply_recorded_poses: false,
                ..Default::default()
            },
        )
        .unwrap();
        for (_, _, cam) in &fixed.sensors {
            assert!(cam.world_from_cam.translation.vector.norm() < 1e-9);
        }
    }

    #[test]
    fn replay_preserves_recorded_poses_across_repeated_sensor_info_after_reopen() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("reopen_poses.rec");
        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1_000).unwrap();
        // Session 1 starts with pre-bump poses in SENSOR_POSES, then emits SENSOR_INFO.
        let pre = recorder::encode_sensor_poses(&[
            ("A", [0.0, 0.0, 0.0, 1.0], [1.5, 2.5, 3.5]),
            ("B", [0.0, 0.0, 0.0, 1.0], [-1.0, 0.5, 2.0]),
        ]);
        rec.write_boundary(recorder::SENSOR_POSES, 1_100, &[&pre]);
        let sa = sensor_info("A");
        let sb = sensor_info("B");
        rec.write(recorder::SENSOR_INFO, 1_200, &[recorder::as_bytes(&sa)]);
        rec.write(recorder::SENSOR_INFO, 1_200, &[recorder::as_bytes(&sb)]);
        // Engine reopen: ENGINE_SESSION, then session-2 SENSOR_POSES snapshot (with updated pose
        // for A, and same pre-bump pose for B), followed by repeated SENSOR_INFO.
        rec.write_boundary(recorder::ENGINE_SESSION, 2_000, &[]);
        let reopen = recorder::encode_sensor_poses(&[
            ("A", [0.0, 0.0, 0.0, 1.0], [1.7, 2.7, 3.7]),
            ("B", [0.0, 0.0, 0.0, 1.0], [-1.0, 0.5, 2.0]),
        ]);
        rec.write_boundary(recorder::SENSOR_POSES, 2_100, &[&reopen]);
        rec.write(recorder::SENSOR_INFO, 2_200, &[recorder::as_bytes(&sa)]);
        rec.write(recorder::SENSOR_INFO, 2_200, &[recorder::as_bytes(&sb)]);
        // Another reopen with repeated SENSOR_INFO and no new SENSOR_POSES still keeps poses.
        rec.write_boundary(recorder::ENGINE_SESSION, 3_000, &[]);
        rec.write(recorder::SENSOR_INFO, 3_100, &[recorder::as_bytes(&sa)]);
        rec.write(recorder::SENSOR_INFO, 3_100, &[recorder::as_bytes(&sb)]);
        rec.stop();

        // Calibration file on disk reflects a later post-bump pose (e.g. [9.0, 9.0, 9.0]).
        let cal = CalibrationFile {
            format: FORMAT.into(),
            version: VERSION,
            created_unix_s: 0,
            world: "test".into(),
            source: "test".into(),
            sensors: vec![
                SensorEntry {
                    serial: "A".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [9.0, 9.0, 9.0],
                    rms_px: 0.1,
                    observations: 100,
                },
                SensorEntry {
                    serial: "B".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [8.0, 8.0, 8.0],
                    rms_px: 0.1,
                    observations: 100,
                },
            ],
            stats: CalStats {
                reference: "A".into(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 1,
                samples: 10,
                rejected_views: 0,
            },
        };

        let applied = replay(&path, &cal, &|_| None, &Options::default()).unwrap();
        let pos_a = applied
            .sensors
            .iter()
            .find(|(_, s, _)| s == "A")
            .unwrap()
            .2
            .world_from_cam
            .translation
            .vector;
        let pos_b = applied
            .sensors
            .iter()
            .find(|(_, s, _)| s == "B")
            .unwrap()
            .2
            .world_from_cam
            .translation
            .vector;
        assert!((pos_a - Vector3::new(1.7, 2.7, 3.7)).norm() < 1e-9);
        assert!((pos_b - Vector3::new(-1.0, 0.5, 2.0)).norm() < 1e-9);

        let fixed = replay(
            &path,
            &cal,
            &|_| None,
            &Options {
                apply_recorded_poses: false,
                ..Default::default()
            },
        )
        .unwrap();
        let fixed_a = fixed
            .sensors
            .iter()
            .find(|(_, s, _)| s == "A")
            .unwrap()
            .2
            .world_from_cam
            .translation
            .vector;
        assert!((fixed_a - Vector3::new(9.0, 9.0, 9.0)).norm() < 1e-9);
    }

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
        // Tracker MUST replace and reset so the smaller post-swap timestamp (< 12 ms) is accepted,
        // while diagnostics accumulate across the swap (2 pre-swap + 1 post-swap = 3).
        let swap_path = tmp.path().join("swap2.rec");
        rec.start(&swap_path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);
        write_model(20, &model_a);
        write_imu(1_000_000, 10_000_000);
        write_model(1_500_000, &model_a);
        write_imu(2_000_000, 12_000_000);
        write_model(3_000_000, &model_b);
        write_imu(4_000_000, 5_000_000);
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
        assert_eq!(result.stats[HAND_LEFT].imu_samples, 3);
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
        // timestamps are accepted while right stays intact, and diagnostics accumulate across
        // the reset (1 pre-reset + 2 post-reset = 3).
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
        assert_eq!(result.stats[HAND_LEFT].imu_samples, 3);
        assert_eq!(result.stats[crate::shm::HAND_RIGHT].imu_samples, 2);
    }

    #[test]
    fn replay_restores_stream_overlap_before_body_swap() {
        use crate::calib::capture::{MATCH_GOOD, MATCH_STRONG};
        use crate::calib::file::SensorEntry;
        use crate::calib::synth;
        use crate::engine::{Blob as EngineBlob, FrameInfo};
        use crate::track::pipeline::HMD_SENSORS_REPORT;
        use nalgebra::Point3;

        let tmp = tempfile::tempdir().unwrap();
        let model_a_leds = synth::touch_leds();
        let mut model_b_leds = model_a_leds.clone();
        model_b_leds[0].pos.x += 0.002;
        let to_entries = |leds: &[Led]| -> Vec<LedEntry> {
            leds.iter()
                .map(|l| LedEntry {
                    pos: [l.pos.x as f32, l.pos.y as f32, l.pos.z as f32],
                    dir: [l.dir.x as f32, l.dir.y as f32, l.dir.z as f32],
                })
                .collect()
        };
        let model_a = to_entries(&model_a_leds);
        let model_b = to_entries(&model_b_leds);
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cam0_pose = synth::look_at(Vector3::new(-2.0, 2.3, 1.8), target, true);
        let cam1_pose = synth::look_at(Vector3::new(2.0, 2.3, 1.8), target, false);
        let cam_model = synth::camera_model();
        let pose_a = nalgebra::Isometry3::translation(0.0, 1.0, 0.0);

        let make_sensor = |serial: &str| {
            let mut sensor = Sensor::default();
            for (dst, b) in sensor.serial.iter_mut().zip(serial.bytes()) {
                *dst = b as std::ffi::c_char;
            }
            sensor.width = cam_model.width as i32;
            sensor.height = cam_model.height as i32;
            sensor.fx = cam_model.fx as f32;
            sensor.fy = cam_model.fy as f32;
            sensor.cx = cam_model.cx as f32;
            sensor.cy = cam_model.cy as f32;
            sensor
        };
        let make_sensor_entry = |serial: &str, iso: &nalgebra::Isometry3<f64>| {
            let (orient_xyzw, pos) = crate::calib::iso_to_xyzw(iso);
            SensorEntry {
                serial: serial.into(),
                orient_xyzw,
                pos,
                rms_px: 0.2,
                observations: 100,
            }
        };
        let cal = CalibrationFile {
            format: crate::calib::file::FORMAT.into(),
            version: crate::calib::file::VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![
                make_sensor_entry("CAM0", &cam0_pose),
                make_sensor_entry("CAM1", &cam1_pose),
            ],
            stats: crate::calib::file::Stats {
                reference: "CAM0".into(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        let run_case = |name: &str, record_overlap: bool| {
            let path = tmp.path().join(name);
            let rec = Recorder::new(4 << 20);
            rec.start(&path, 1).unwrap();
            let s0 = make_sensor("CAM0");
            let s1 = make_sensor("CAM1");
            rec.write(SENSOR_INFO, 10, &[as_bytes(&s0)]);
            rec.write(SENSOR_INFO, 11, &[as_bytes(&s1)]);

            let write_model = |t: u64, m: &[LedEntry]| {
                let p = led_model_prefix(crate::calib::DEVICE_LEFT, m.len());
                let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + m.len());
                parts.push(&p);
                for l in m {
                    parts.push(as_bytes(l));
                }
                rec.write(LED_MODEL, t, &parts);
            };
            let write_hmd_and_imu = |base_ns: u64, dev_offset_ns: u64, steps: u64| {
                for step in 0..=steps {
                    let h = base_ns + step * 2_000_000;
                    let mut raw = [0u8; 64];
                    raw[0] = HMD_SENSORS_REPORT;
                    raw[8..12].copy_from_slice(&((h / 1000) as u32).to_le_bytes());
                    let src = 0u32.to_le_bytes();
                    rec.write(recorder::RAW_REPORT, h, &[&src, &raw]);
                    let c = ControllerState {
                        device_time_ns: dev_offset_ns + step * 2_000_000,
                        received_host_ns: h,
                        imu_accel: [0.0, 9.80665, 0.0],
                        ..Default::default()
                    };
                    let mut hand = [0u8; 8];
                    hand[..4].copy_from_slice(&(HAND_LEFT as u32).to_le_bytes());
                    rec.write(recorder::CONTROLLER_STATE, h, &[&hand, as_bytes(&c)]);
                }
            };
            let write_frame =
                |serial: &str, cam_pose: &nalgebra::Isometry3<f64>, leds: &[Led], exp_ns: u64| {
                    let cam_from_obj = cam_pose.inverse() * pose_a;
                    let blobs: Vec<EngineBlob> = leds
                        .iter()
                        .enumerate()
                        .filter_map(|(i, l)| {
                            let pc = cam_from_obj * Point3::from(l.pos);
                            if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm()
                                < 0.3
                            {
                                return None;
                            }
                            let uv = cam_model.project(&pc.coords)?;
                            Some(EngineBlob {
                                x: uv.x as f32,
                                y: uv.y as f32,
                                width: 3,
                                height: 3,
                                area: 9,
                                led_id: (crate::calib::DEVICE_LEFT << 8) | i as i32,
                            })
                        })
                        .collect();
                    assert!(blobs.len() >= 5);
                    let mut serial_bytes = [0 as std::ffi::c_char; 32];
                    for (dst, b) in serial_bytes.iter_mut().zip(serial.bytes()) {
                        *dst = b as std::ffi::c_char;
                    }
                    let mut info = FrameInfo {
                        serial: serial_bytes,
                        frame_start_host_ns: exp_ns,
                        exposure_valid: 1,
                        exposure_count: 1,
                        exposure_hmd_ts: (exp_ns / 1000) as u32,
                        n_devices: 1,
                        ..Default::default()
                    };
                    let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
                    info.devices[0].device_id = crate::calib::DEVICE_LEFT;
                    info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
                    info.devices[0].pose_valid = 1;
                    info.devices[0].cam_orient = o;
                    info.devices[0].cam_pos = q;
                    let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + blobs.len());
                    parts.push(as_bytes(&info));
                    for b in &blobs {
                        parts.push(as_bytes(b));
                    }
                    rec.write(recorder::FRAME_OBS, exp_ns + 5_000_000, &parts);
                };

            // Acquire controller A at pose_a so the pipeline records its parked pose.
            let t0 = 1_000_000_000u64;
            write_model(t0 - 1000, &model_a);
            write_hmd_and_imu(t0, 10_000_000, 45);
            write_frame("CAM0", &cam0_pose, &model_a_leds, t0 + 40_000_000);
            write_frame("CAM1", &cam1_pose, &model_a_leds, t0 + 42_000_000);
            write_hmd_and_imu(t0 + 92_000_000, 102_000_000, 5);

            // Swap to controller B; record STREAM_OVERLAP before LED_MODEL when enabled.
            let t1 = t0 + 200_000_000;
            if record_overlap {
                rec.write(
                    recorder::STREAM_OVERLAP,
                    t1 - 2000,
                    &[&recorder::stream_overlap_payload(HAND_LEFT, true)],
                );
            }
            write_model(t1 - 1000, &model_b);
            write_hmd_and_imu(t1, 500_000_000, 45);
            // Only CAM0 sees the parked controller A at pose_a after the swap.
            write_frame("CAM0", &cam0_pose, &model_a_leds, t1 + 40_000_000);
            write_hmd_and_imu(t1 + 92_000_000, 592_000_000, 5);
            rec.stop();

            replay(
                &path,
                &cal,
                &|_| Some(Imu::from(imu_pos)),
                &Options::default(),
            )
            .unwrap()
        };

        let without_overlap = run_case("swap_no_overlap.rec", false);
        let with_overlap = run_case("swap_with_overlap.rec", true);

        // Without STREAM_OVERLAP, both the pre-swap controller A and the post-swap single-camera
        // observation at pose_a acquire (1 + 1 = 2).
        assert_eq!(without_overlap.stats[HAND_LEFT].acquisitions, 2);
        // With STREAM_OVERLAP restored before the body swap, parked-pose / multi-camera gating
        // rejects the post-swap single-camera observation of the outgoing controller (only the
        // pre-swap acquisition remains: 1 + 0 = 1).
        assert_eq!(with_overlap.stats[HAND_LEFT].acquisitions, 1);
    }
    #[test]
    fn replay_offers_recorded_overlap_hints_to_their_frames() {
        use crate::calib::file::SensorEntry;
        use crate::calib::synth;
        use crate::engine::{Blob as EngineBlob, FrameInfo};
        use crate::track::pipeline::HMD_SENSORS_REPORT;
        use nalgebra::Point3;

        let tmp = tempfile::tempdir().unwrap();
        let model_a_leds = synth::touch_leds();
        let to_entries = |leds: &[Led]| -> Vec<LedEntry> {
            leds.iter()
                .map(|l| LedEntry {
                    pos: [l.pos.x as f32, l.pos.y as f32, l.pos.z as f32],
                    dir: [l.dir.x as f32, l.dir.y as f32, l.dir.z as f32],
                })
                .collect()
        };
        let model_a = to_entries(&model_a_leds);
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cam0_pose = synth::look_at(Vector3::new(-2.0, 2.3, 1.8), target, true);
        let cam1_pose = synth::look_at(Vector3::new(2.0, 2.3, 1.8), target, false);
        let cam_model = synth::camera_model();
        let pose_a = nalgebra::Isometry3::translation(0.0, 1.0, 0.0);

        let make_sensor = |serial: &str| {
            let mut sensor = Sensor::default();
            for (dst, b) in sensor.serial.iter_mut().zip(serial.bytes()) {
                *dst = b as std::ffi::c_char;
            }
            sensor.width = cam_model.width as i32;
            sensor.height = cam_model.height as i32;
            sensor.fx = cam_model.fx as f32;
            sensor.fy = cam_model.fy as f32;
            sensor.cx = cam_model.cx as f32;
            sensor.cy = cam_model.cy as f32;
            sensor
        };
        let make_sensor_entry = |serial: &str, iso: &nalgebra::Isometry3<f64>| {
            let (orient_xyzw, pos) = crate::calib::iso_to_xyzw(iso);
            SensorEntry {
                serial: serial.into(),
                orient_xyzw,
                pos,
                rms_px: 0.2,
                observations: 100,
            }
        };
        let cal = CalibrationFile {
            format: crate::calib::file::FORMAT.into(),
            version: crate::calib::file::VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![
                make_sensor_entry("CAM0", &cam0_pose),
                make_sensor_entry("CAM1", &cam1_pose),
            ],
            stats: crate::calib::file::Stats {
                reference: "CAM0".into(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        // Hints: 0 none, 1 matching, 2 matching neither serial nor stamp of any frame.
        let run_case = |name: &str, hints: u8| {
            let path = tmp.path().join(name);
            let rec = Recorder::new(4 << 20);
            rec.start(&path, 1).unwrap();
            let s0 = make_sensor("CAM0");
            let s1 = make_sensor("CAM1");
            rec.write(SENSOR_INFO, 10, &[as_bytes(&s0)]);
            rec.write(SENSOR_INFO, 11, &[as_bytes(&s1)]);
            let p = led_model_prefix(crate::calib::DEVICE_LEFT, model_a.len());
            let mut parts: Vec<&[u8]> = vec![&p];
            for l in &model_a {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, 100, &parts);
            rec.write(
                recorder::STREAM_OVERLAP,
                200,
                &[&recorder::stream_overlap_payload(HAND_LEFT, true)],
            );
            let write_hmd_and_imu = |base_ns: u64, dev_offset_ns: u64, steps: u64| {
                for step in 0..=steps {
                    let h = base_ns + step * 2_000_000;
                    let mut raw = [0u8; 64];
                    raw[0] = HMD_SENSORS_REPORT;
                    raw[8..12].copy_from_slice(&((h / 1000) as u32).to_le_bytes());
                    let src = 0u32.to_le_bytes();
                    rec.write(recorder::RAW_REPORT, h, &[&src, &raw]);
                    let c = ControllerState {
                        device_time_ns: dev_offset_ns + step * 2_000_000,
                        received_host_ns: h,
                        imu_accel: [0.0, 9.80665, 0.0],
                        ..Default::default()
                    };
                    let mut hand = [0u8; 8];
                    hand[..4].copy_from_slice(&(HAND_LEFT as u32).to_le_bytes());
                    rec.write(recorder::CONTROLLER_STATE, h, &[&hand, as_bytes(&c)]);
                }
            };
            // A frame with blobs but no usable native pose, then its hint record (as live).
            let write_frame = |serial: &str, cam_pose: &nalgebra::Isometry3<f64>, exp_ns: u64| {
                let cam_from_obj = cam_pose.inverse() * pose_a;
                let blobs: Vec<EngineBlob> = model_a_leds
                    .iter()
                    .enumerate()
                    .filter_map(|(i, l)| {
                        let pc = cam_from_obj * Point3::from(l.pos);
                        if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm()
                            < 0.3
                        {
                            return None;
                        }
                        let uv = cam_model.project(&pc.coords)?;
                        Some(EngineBlob {
                            x: uv.x as f32,
                            y: uv.y as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: (crate::calib::DEVICE_LEFT << 8) | i as i32,
                        })
                    })
                    .collect();
                assert!(blobs.len() >= 5);
                let mut serial_bytes = [0 as std::ffi::c_char; 32];
                for (dst, b) in serial_bytes.iter_mut().zip(serial.bytes()) {
                    *dst = b as std::ffi::c_char;
                }
                let mut info = FrameInfo {
                    serial: serial_bytes,
                    frame_start_host_ns: exp_ns,
                    exposure_valid: 1,
                    exposure_count: 1,
                    exposure_hmd_ts: (exp_ns / 1000) as u32,
                    n_devices: 1,
                    ..Default::default()
                };
                info.devices[0].device_id = crate::calib::DEVICE_LEFT;
                let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + blobs.len());
                parts.push(as_bytes(&info));
                for b in &blobs {
                    parts.push(as_bytes(b));
                }
                rec.write(recorder::FRAME_OBS, exp_ns, &parts);
                let hint = OverlapHint {
                    world_from_model: pose_a,
                    imu_vel: Some(Vector3::zeros()),
                };
                let (hint_serial, hint_ns) = match hints {
                    1 => (serial, exp_ns),
                    _ => ("CAM9", exp_ns + 1),
                };
                if hints != 0 {
                    let p = recorder::overlap_hint_payload(hint_serial, hint_ns, HAND_LEFT, &hint);
                    rec.write(recorder::OVERLAP_HINT, exp_ns, &[&p]);
                }
            };

            let t0 = 1_000_000_000u64;
            write_hmd_and_imu(t0, 10_000_000, 45);
            write_frame("CAM0", &cam0_pose, t0 + 40_000_000);
            write_frame("CAM1", &cam1_pose, t0 + 42_000_000);
            write_hmd_and_imu(t0 + 92_000_000, 102_000_000, 5);
            rec.stop();

            replay(
                &path,
                &cal,
                &|_| Some(Imu::from(imu_pos)),
                &Options::default(),
            )
            .unwrap()
        };

        assert_eq!(
            run_case("hints.rec", 1).stats[HAND_LEFT].acquisitions,
            1,
            "the recorded bridge hint reacquires the unacquired hand"
        );
        assert_eq!(run_case("no_hints.rec", 0).stats[HAND_LEFT].acquisitions, 0);
        assert_eq!(
            run_case("stray_hints.rec", 2).stats[HAND_LEFT].acquisitions,
            0,
            "a hint for no recorded frame changes nothing"
        );
    }

    /// Replay preserves accumulated tracker diagnostics (`stats`, `misses`, `fits`) across both
    /// a controller swap (`LED_MODEL`) and a `TRACKER_RESET` instead of keeping only the last
    /// tracker generation.
    #[test]
    fn replay_preserves_diagnostics_across_swap_and_reset() {
        use crate::calib::capture::{MATCH_GOOD, MATCH_STRONG};
        use crate::calib::file::SensorEntry;
        use crate::calib::synth;
        use crate::engine::{Blob as EngineBlob, FrameInfo};
        use crate::track::pipeline::HMD_SENSORS_REPORT;
        use nalgebra::Point3;

        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("diag_swap_reset.rec");
        let model_a = synth::touch_leds();
        let mut model_b = model_a.clone();
        model_b[0].pos.x += 0.002;
        let to_entries = |leds: &[Led]| -> Vec<LedEntry> {
            leds.iter()
                .map(|l| LedEntry {
                    pos: [l.pos.x as f32, l.pos.y as f32, l.pos.z as f32],
                    dir: [l.dir.x as f32, l.dir.y as f32, l.dir.z as f32],
                })
                .collect()
        };
        let imu_pos = Vector3::new(0.0, 0.0, 0.05);
        let cam_pose = Isometry3::translation(0.0, 0.0, 0.0);
        let mut sensor = Sensor::default();
        for (dst, &b) in sensor.serial.iter_mut().zip(b"CAM0") {
            *dst = b as std::ffi::c_char;
        }
        sensor.width = 1280;
        sensor.height = 960;
        sensor.fx = 715.0;
        sensor.fy = 715.0;
        sensor.cx = 640.0;
        sensor.cy = 480.0;
        let cam_model = CameraModel::from_sensor(&sensor);
        let cal = CalibrationFile {
            format: crate::calib::file::FORMAT.into(),
            version: crate::calib::file::VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![SensorEntry {
                serial: "CAM0".into(),
                orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                pos: [0.0, 0.0, 0.0],
                rms_px: 0.2,
                observations: 100,
            }],
            stats: crate::calib::file::Stats {
                reference: String::new(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&sensor)]);
        let write_model = |t: u64, entries: &[LedEntry]| {
            let p = led_model_prefix(crate::calib::DEVICE_LEFT, entries.len());
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + entries.len());
            parts.push(&p);
            for l in entries {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, t, &parts);
        };
        let write_hmd_and_imu = |host_start: u64, dev_start: u64, count: usize| {
            let mut hmd = [0u8; 64];
            hmd[0] = HMD_SENSORS_REPORT;
            let mut hmd_hdr = [0u8; 4];
            hmd_hdr[0..4].copy_from_slice(&0i32.to_le_bytes());
            for i in 0..count {
                let host_ns = host_start + i as u64 * 2_000_000;
                let dev_ns = dev_start + i as u64 * 2_000_000;
                let hmd_us = (host_ns / 1000) as u32;
                hmd[8..12].copy_from_slice(&hmd_us.to_le_bytes());
                rec.write(recorder::RAW_REPORT, host_ns, &[&hmd_hdr, &hmd]);
                let c = ControllerState {
                    device_time_ns: dev_ns,
                    received_host_ns: host_ns,
                    imu_accel: [0.0, 9.80665, 0.0],
                    ..Default::default()
                };
                let mut hand = [0u8; 8];
                hand[..4].copy_from_slice(&(HAND_LEFT as u32).to_le_bytes());
                rec.write(recorder::CONTROLLER_STATE, host_ns, &[&hand, as_bytes(&c)]);
            }
        };
        let pose = Isometry3::translation(0.0, 0.0, 1.0);
        let write_frame = |leds: &[Led], exp_ns: u64, strong_pose: bool, with_blobs: bool| {
            let blobs: Vec<EngineBlob> = if with_blobs {
                let cam_from_obj = cam_pose.inverse() * pose;
                leds.iter()
                    .enumerate()
                    .filter_map(|(i, l)| {
                        let pc = cam_from_obj * Point3::from(l.pos);
                        if pc.z <= 0.1 {
                            return None;
                        }
                        if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm()
                            < 0.3
                        {
                            return None;
                        }
                        let uv = cam_model.project(&pc.coords)?;
                        Some(EngineBlob {
                            x: uv.x as f32,
                            y: uv.y as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: (crate::calib::DEVICE_LEFT << 8) | i as i32,
                        })
                    })
                    .collect()
            } else {
                Vec::new()
            };
            let mut serial_bytes = [0 as std::ffi::c_char; 32];
            for (dst, &b) in serial_bytes.iter_mut().zip(b"CAM0") {
                *dst = b as std::ffi::c_char;
            }
            let mut info = FrameInfo {
                serial: serial_bytes,
                frame_start_host_ns: exp_ns,
                exposure_valid: 1,
                exposure_count: 1,
                exposure_hmd_ts: (exp_ns / 1000) as u32,
                n_devices: 1,
                ..Default::default()
            };
            info.devices[0].device_id = crate::calib::DEVICE_LEFT;
            if strong_pose {
                let (o, q) = crate::calib::iso_to_xyzw(&(cam_pose.inverse() * pose));
                info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
                info.devices[0].pose_valid = 1;
                info.devices[0].cam_orient = o;
                info.devices[0].cam_pos = q;
            }
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + blobs.len());
            parts.push(as_bytes(&info));
            for b in &blobs {
                parts.push(as_bytes(b));
            }
            rec.write(recorder::FRAME_OBS, exp_ns + 5_000_000, &parts);
        };

        let mut t = 1_000_000_000u64;
        // Segment 1 (model A): acquire, get a fit, and get a miss (empty frame).
        write_model(t - 1_000_000, &to_entries(&model_a));
        write_hmd_and_imu(t, 10_000_000, 30);
        write_frame(&model_a, t + 20_000_000, true, true);
        write_frame(&model_a, t + 40_000_000, true, true);
        write_frame(&model_a, t + 50_000_000, false, false);
        // Segment 2 (swap to model B): acquire, get a fit, and get a miss.
        t += 100_000_000;
        write_model(t - 1_000_000, &to_entries(&model_b));
        write_hmd_and_imu(t, 10_000_000, 30);
        write_frame(&model_b, t + 20_000_000, true, true);
        write_frame(&model_b, t + 40_000_000, true, true);
        write_frame(&model_b, t + 50_000_000, false, false);
        // Segment 3 (TRACKER_RESET on model B): acquire, get a fit, and get a miss.
        t += 100_000_000;
        rec.write(
            recorder::TRACKER_RESET,
            t - 1_000_000,
            &[&recorder::tracker_reset_payload(
                crate::calib::DEVICE_LEFT,
                2,
            )],
        );
        write_hmd_and_imu(t, 10_000_000, 30);
        write_frame(&model_b, t + 20_000_000, true, true);
        write_frame(&model_b, t + 40_000_000, true, true);
        write_frame(&model_b, t + 50_000_000, false, false);
        rec.stop();

        let opts = Options {
            trace: true,
            ..Default::default()
        };
        let out = replay(&path, &cal, &|_| Some(Imu::from(imu_pos)), &opts).unwrap();
        let s = &out.stats[HAND_LEFT];
        assert_eq!(s.imu_samples, 90, "all three segments' IMU samples kept");
        assert_eq!(s.frames, 9, "all three segments' frames kept");
        assert_eq!(s.acquisitions, 3, "one acquisition per segment");
        assert_eq!(s.updates, 3, "one tracked update per segment");
        assert_eq!(out.fits[HAND_LEFT].len(), 3, "fits from all three segments");
        assert_eq!(
            out.misses[HAND_LEFT].len(),
            3,
            "misses from all three segments"
        );

        // Single-sensor unthinned refit collection (used by offline fixed-camera floor leveling)
        // also collects validated single-camera observations split cleanly per epoch.
        let single_opts = Options {
            collect_refit: true,
            refit_unthinned: true,
            refit_max_samples: 0,
            ..Default::default()
        };
        let single = replay(&path, &cal, &|_| Some(Imu::from(imu_pos)), &single_opts).unwrap();
        assert_eq!(single.refit_epochs.len(), 3);
        for (idx, ep) in single.refit_epochs.iter().enumerate() {
            assert_eq!(
                ep.samples.len(),
                1,
                "single-sensor epoch {idx} kept its tracked optical update"
            );
        }
    }

    #[test]
    fn replay_splits_refit_epochs_at_tracker_reset_and_led_model_swap() {
        use crate::calib::capture::{MATCH_GOOD, MATCH_STRONG};
        use crate::calib::synth;
        use crate::engine::{Blob as EngineBlob, FrameInfo};
        use crate::track::pipeline::HMD_SENSORS_REPORT;
        use nalgebra::Point3;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("refit_epochs.rec");
        let model_a = synth::touch_leds();
        let mut model_b = model_a.clone();
        model_b[0].pos.x += 0.002;
        let to_entries = |leds: &[Led]| -> Vec<LedEntry> {
            leds.iter()
                .map(|l| LedEntry {
                    pos: [l.pos.x as f32, l.pos.y as f32, l.pos.z as f32],
                    dir: [l.dir.x as f32, l.dir.y as f32, l.dir.z as f32],
                })
                .collect()
        };
        let roundtrip = |leds: &[Led]| -> Vec<Led> {
            to_entries(leds)
                .into_iter()
                .map(|l| Led {
                    pos: vec3(l.pos),
                    dir: vec3(l.dir),
                })
                .collect()
        };
        let imu_pos = Vector3::new(0.0, 0.0, 0.05);
        let cam0_pose = Isometry3::translation(-0.4, 0.0, 0.0);
        let cam1_pose = Isometry3::translation(0.4, 0.0, 0.0);
        let s0 = sensor_info("CAM0");
        let s1 = sensor_info("CAM1");
        let cam_model = CameraModel::from_sensor(&s0);
        let cal = CalibrationFile {
            format: FORMAT.into(),
            version: VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![
                SensorEntry {
                    serial: "CAM0".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [-0.4, 0.0, 0.0],
                    rms_px: 0.2,
                    observations: 100,
                },
                SensorEntry {
                    serial: "CAM1".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [0.4, 0.0, 0.0],
                    rms_px: 0.2,
                    observations: 100,
                },
            ],
            stats: CalStats {
                reference: String::new(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&s0)]);
        rec.write(SENSOR_INFO, 10, &[as_bytes(&s1)]);
        let write_model = |t: u64, entries: &[LedEntry]| {
            let p = led_model_prefix(crate::calib::DEVICE_LEFT, entries.len());
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + entries.len());
            parts.push(&p);
            for l in entries {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, t, &parts);
        };
        let write_hmd_and_imu = |host_start: u64, dev_start: u64, count: usize| {
            let mut hmd = [0u8; 64];
            hmd[0] = HMD_SENSORS_REPORT;
            let hmd_hdr = 0i32.to_le_bytes();
            for i in 0..count {
                let host_ns = host_start + i as u64 * 2_000_000;
                let dev_ns = dev_start + i as u64 * 2_000_000;
                let hmd_us = (host_ns / 1000) as u32;
                hmd[8..12].copy_from_slice(&hmd_us.to_le_bytes());
                rec.write(recorder::RAW_REPORT, host_ns, &[&hmd_hdr, &hmd]);
                let c = ControllerState {
                    device_time_ns: dev_ns,
                    received_host_ns: host_ns,
                    imu_accel: [0.0, 9.80665, 0.0],
                    ..Default::default()
                };
                let mut hand = [0u8; 8];
                hand[..4].copy_from_slice(&(HAND_LEFT as u32).to_le_bytes());
                rec.write(recorder::CONTROLLER_STATE, host_ns, &[&hand, as_bytes(&c)]);
            }
        };
        let pose = Isometry3::translation(0.0, 0.0, 1.2);
        let write_frame = |serial: &[u8], cam_pose: Isometry3<f64>, leds: &[Led], exp_ns: u64| {
            let cam_from_obj = cam_pose.inverse() * pose;
            let blobs: Vec<EngineBlob> = leds
                .iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let pc = cam_from_obj * Point3::from(l.pos);
                    if pc.z <= 0.1 {
                        return None;
                    }
                    if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm() < 0.3 {
                        return None;
                    }
                    let uv = cam_model.project(&pc.coords)?;
                    Some(EngineBlob {
                        x: uv.x as f32,
                        y: uv.y as f32,
                        width: 3,
                        height: 3,
                        area: 9,
                        led_id: (crate::calib::DEVICE_LEFT << 8) | i as i32,
                    })
                })
                .collect();
            let mut serial_bytes = [0 as std::ffi::c_char; 32];
            for (dst, &b) in serial_bytes.iter_mut().zip(serial) {
                *dst = b as std::ffi::c_char;
            }
            let mut info = FrameInfo {
                serial: serial_bytes,
                frame_start_host_ns: exp_ns,
                exposure_valid: 1,
                exposure_count: 1,
                exposure_hmd_ts: (exp_ns / 1000) as u32,
                n_devices: 1,
                ..Default::default()
            };
            let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
            info.devices[0].device_id = crate::calib::DEVICE_LEFT;
            info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
            info.devices[0].pose_valid = 1;
            info.devices[0].cam_orient = o;
            info.devices[0].cam_pos = q;
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + blobs.len());
            parts.push(as_bytes(&info));
            for b in &blobs {
                parts.push(as_bytes(b));
            }
            rec.write(recorder::FRAME_OBS, exp_ns + 5_000_000, &parts);
        };

        let mut t = 1_000_000_000u64;
        write_model(t - 1_000_000, &to_entries(&model_a));
        write_hmd_and_imu(t, 10_000_000, 35);
        write_frame(b"CAM0", cam0_pose, &model_a, t + 20_000_000);
        write_frame(b"CAM1", cam1_pose, &model_a, t + 40_000_000);
        t += 120_000_000;
        write_model(t - 1_000_000, &to_entries(&model_b));
        write_hmd_and_imu(t, 10_000_000, 35);
        write_frame(b"CAM0", cam0_pose, &model_b, t + 20_000_000);
        write_frame(b"CAM1", cam1_pose, &model_b, t + 40_000_000);
        t += 120_000_000;
        rec.write(
            recorder::TRACKER_RESET,
            t - 1_000_000,
            &[&recorder::tracker_reset_payload(
                crate::calib::DEVICE_LEFT,
                2,
            )],
        );
        write_hmd_and_imu(t, 10_000_000, 35);
        write_frame(b"CAM0", cam0_pose, &model_b, t + 20_000_000);
        write_frame(b"CAM1", cam1_pose, &model_b, t + 40_000_000);
        rec.stop();

        let refit_opts = Options {
            collect_refit: true,
            refit_unthinned: true,
            refit_max_samples: 0,
            ..Default::default()
        };
        let refit_out = replay(&path, &cal, &|_| Some(Imu::from(imu_pos)), &refit_opts).unwrap();
        assert_eq!(refit_out.refit_epochs.len(), 3, "one epoch per segment");
        assert_eq!(refit_out.refit_epochs[0].leds, roundtrip(&model_a));
        assert_eq!(refit_out.refit_epochs[1].leds, roundtrip(&model_b));
        assert_eq!(refit_out.refit_epochs[2].leds, roundtrip(&model_b));
        assert_ne!(
            refit_out.refit_epochs[0].leds,
            refit_out.refit_epochs[1].leds
        );
        assert_eq!(
            refit_out.refit_epochs[1].leds,
            refit_out.refit_epochs[2].leds
        );
        for (idx, ep) in refit_out.refit_epochs.iter().enumerate() {
            assert_eq!(
                ep.imu.len(),
                35,
                "epoch {idx} kept its 35 restarted IMU samples"
            );
            assert_eq!(ep.imu[0].device_time_ns, 10_000_000);
            assert_eq!(
                ep.samples.len(),
                1,
                "epoch {idx} kept its own confirmed optical update"
            );
            assert!(
                ep.samples[0].sample.device_time_ns >= ep.imu[0].device_time_ns
                    && ep.samples[0].sample.device_time_ns <= ep.imu.last().unwrap().device_time_ns,
                "epoch {idx} optical pose timestamp falls within its own epoch IMU span"
            );
        }

        // A nonzero refit_max_samples cap stays enforced across tracker resets and model swaps.
        let capped_opts = Options {
            refit_max_samples: 1,
            ..refit_opts
        };
        let capped = replay(&path, &cal, &|_| Some(Imu::from(imu_pos)), &capped_opts).unwrap();
        assert_eq!(capped.refit_samples.len(), 1);
        let epoch_samples: usize = capped.refit_epochs.iter().map(|e| e.samples.len()).sum();
        assert_eq!(epoch_samples, 1);
        assert_eq!(
            capped.refit_epochs[0].samples[0],
            refit_out.refit_epochs[2].samples[0]
        );
    }

    /// When one hand resets after the other hand recorded an older exposure, a nonzero
    /// `refit_max_samples` cap evicts by exposure time across both hands rather than append order.
    #[test]
    fn replay_caps_refit_samples_chronologically_across_hands_and_resets() {
        use crate::calib::capture::{MATCH_GOOD, MATCH_STRONG};
        use crate::calib::synth;
        use crate::engine::{Blob as EngineBlob, FrameInfo};
        use crate::shm::HAND_RIGHT;
        use crate::track::pipeline::HMD_SENSORS_REPORT;
        use nalgebra::Point3;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("cap_two_hands.rec");
        let model = synth::touch_leds();
        let entries: Vec<LedEntry> = model
            .iter()
            .map(|l| LedEntry {
                pos: [l.pos.x as f32, l.pos.y as f32, l.pos.z as f32],
                dir: [l.dir.x as f32, l.dir.y as f32, l.dir.z as f32],
            })
            .collect();
        let imu_pos = Vector3::new(0.0, 0.0, 0.05);
        let cam0_pose = Isometry3::translation(-0.4, 0.0, 0.0);
        let cam1_pose = Isometry3::translation(0.4, 0.0, 0.0);
        let s0 = sensor_info("CAM0");
        let s1 = sensor_info("CAM1");
        let cam_model = CameraModel::from_sensor(&s0);
        let cal = CalibrationFile {
            format: FORMAT.into(),
            version: VERSION,
            created_unix_s: 0,
            world: String::new(),
            source: String::new(),
            sensors: vec![
                SensorEntry {
                    serial: "CAM0".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [-0.4, 0.0, 0.0],
                    rms_px: 0.2,
                    observations: 100,
                },
                SensorEntry {
                    serial: "CAM1".into(),
                    orient_xyzw: [0.0, 0.0, 0.0, 1.0],
                    pos: [0.4, 0.0, 0.0],
                    rms_px: 0.2,
                    observations: 100,
                },
            ],
            stats: CalStats {
                reference: String::new(),
                gravity_mps2: 9.81,
                gravity_spread_deg: None,
                motion_segments: 0,
                samples: 0,
                rejected_views: 0,
            },
        };

        let rec = Recorder::new(1 << 20);
        rec.start(&path, 1).unwrap();
        rec.write(SENSOR_INFO, 10, &[as_bytes(&s0)]);
        rec.write(SENSOR_INFO, 10, &[as_bytes(&s1)]);
        for dev in [crate::calib::DEVICE_LEFT, crate::calib::DEVICE_RIGHT] {
            let p = led_model_prefix(dev, entries.len());
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + entries.len());
            parts.push(&p);
            for l in &entries {
                parts.push(as_bytes(l));
            }
            rec.write(LED_MODEL, 999_000_000, &parts);
        }
        let write_hmd_and_imu = |host_start: u64, dev_start: u64, count: usize| {
            let mut hmd = [0u8; 64];
            hmd[0] = HMD_SENSORS_REPORT;
            let hmd_hdr = 0i32.to_le_bytes();
            for i in 0..count {
                let host_ns = host_start + i as u64 * 2_000_000;
                let dev_ns = dev_start + i as u64 * 2_000_000;
                let hmd_us = (host_ns / 1000) as u32;
                hmd[8..12].copy_from_slice(&hmd_us.to_le_bytes());
                rec.write(recorder::RAW_REPORT, host_ns, &[&hmd_hdr, &hmd]);
                for h in [HAND_LEFT, HAND_RIGHT] {
                    let c = ControllerState {
                        device_time_ns: dev_ns,
                        received_host_ns: host_ns,
                        imu_accel: [0.0, 9.80665, 0.0],
                        ..Default::default()
                    };
                    let mut hand = [0u8; 8];
                    hand[..4].copy_from_slice(&(h as u32).to_le_bytes());
                    rec.write(recorder::CONTROLLER_STATE, host_ns, &[&hand, as_bytes(&c)]);
                }
            }
        };
        let write_frame = |serial: &[u8],
                           cam_pose: Isometry3<f64>,
                           dev: i32,
                           pose: Isometry3<f64>,
                           exp_ns: u64| {
            let cam_from_obj = cam_pose.inverse() * pose;
            let blobs: Vec<EngineBlob> = model
                .iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let pc = cam_from_obj * Point3::from(l.pos);
                    if pc.z <= 0.1 {
                        return None;
                    }
                    if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm() < 0.3 {
                        return None;
                    }
                    let uv = cam_model.project(&pc.coords)?;
                    Some(EngineBlob {
                        x: uv.x as f32,
                        y: uv.y as f32,
                        width: 3,
                        height: 3,
                        area: 9,
                        led_id: (dev << 8) | i as i32,
                    })
                })
                .collect();
            let mut serial_bytes = [0 as std::ffi::c_char; 32];
            for (dst, &b) in serial_bytes.iter_mut().zip(serial) {
                *dst = b as std::ffi::c_char;
            }
            let mut info = FrameInfo {
                serial: serial_bytes,
                frame_start_host_ns: exp_ns,
                exposure_valid: 1,
                exposure_count: 1,
                exposure_hmd_ts: (exp_ns / 1000) as u32,
                n_devices: 1,
                ..Default::default()
            };
            let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
            info.devices[0].device_id = dev;
            info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
            info.devices[0].pose_valid = 1;
            info.devices[0].cam_orient = o;
            info.devices[0].cam_pos = q;
            let mut parts: Vec<&[u8]> = Vec::with_capacity(1 + blobs.len());
            parts.push(as_bytes(&info));
            for b in &blobs {
                parts.push(as_bytes(b));
            }
            rec.write(recorder::FRAME_OBS, exp_ns + 5_000_000, &parts);
        };

        let left_pose = Isometry3::translation(-0.2, 0.0, 1.2);
        let right_pose = Isometry3::translation(0.2, 0.0, 1.2);
        let t0 = 1_000_000_000u64;
        write_hmd_and_imu(t0, 10_000_000, 120);
        // Older confirmed exposure on RIGHT at t0 + 40 ms (never resets, flushed at end of replay).
        write_frame(
            b"CAM0",
            cam0_pose,
            crate::calib::DEVICE_RIGHT,
            right_pose,
            t0 + 20_000_000,
        );
        write_frame(
            b"CAM1",
            cam1_pose,
            crate::calib::DEVICE_RIGHT,
            right_pose,
            t0 + 40_000_000,
        );
        // Newer confirmed exposure on LEFT at t0 + 180 ms, then LEFT resets immediately after
        // (flushed BEFORE RIGHT's older exposure).
        write_frame(
            b"CAM0",
            cam0_pose,
            crate::calib::DEVICE_LEFT,
            left_pose,
            t0 + 160_000_000,
        );
        write_frame(
            b"CAM1",
            cam1_pose,
            crate::calib::DEVICE_LEFT,
            left_pose,
            t0 + 180_000_000,
        );
        rec.write(
            recorder::TRACKER_RESET,
            t0 + 220_000_000,
            &[&recorder::tracker_reset_payload(
                crate::calib::DEVICE_LEFT,
                2,
            )],
        );
        rec.stop();

        let opts = Options {
            collect_refit: true,
            refit_unthinned: true,
            refit_max_samples: 1,
            ..Default::default()
        };
        let out = replay(&path, &cal, &|_| Some(Imu::from(imu_pos)), &opts).unwrap();
        assert_eq!(out.refit_samples.len(), 1);
        assert_eq!(
            out.refit_samples[0].sample.device_id,
            crate::calib::DEVICE_LEFT,
            "must keep newer LEFT exposure instead of older RIGHT exposure flushed at end"
        );
        let epoch_samples: Vec<&RefitSample> = out
            .refit_epochs
            .iter()
            .flat_map(|e| e.samples.iter())
            .collect();
        assert_eq!(epoch_samples.len(), 1);
        assert_eq!(epoch_samples[0].sample.device_id, crate::calib::DEVICE_LEFT);
    }
}
