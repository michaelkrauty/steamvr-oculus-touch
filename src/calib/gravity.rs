// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! The world's up from controller motion against fixed calibrated cameras, or from static holds.
//!
//! With fixed calibrated cameras, each exposure's controller pose is fitted purely from its LED
//! observations (zero IMU or gravity prior) and passed to `calib::motion::estimate` to recover the
//! gravity vector in the calibration's world frame in a single pass.
//!
//! For legacy static-hold recordings, a Touch's accelerometer calibrates itself over holds in many
//! orientations (every hold reads the same |g|), measuring gravity in the controller frame to about
//! 0.1 degree; where the tracked orientation carries it off +Y on average, the world is tilted.

use std::collections::{BTreeMap, HashMap};

use nalgebra::{
    DMatrix, DVector, Isometry3, Matrix2x6, Matrix3, Matrix6, Point3, Translation3, UnitQuaternion,
    Vector2, Vector3, Vector6,
};

use super::camera::CameraModel;
use super::capture::{ImuSample, Led, View, WandSample, MIN_VIEW_OBS};
use super::motion::{self, MotionGravity, MotionParams};
use super::refit::{RefitEpoch, RefitSample};
use super::solve::Acceptance;

pub const STANDARD_GRAVITY: f64 = 9.80665;

/// An accelerometer's correction from the holds alone: calibrated = d * (raw - b).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelCal {
    /// Symmetric: per-axis scale and cross-axis coupling.
    pub d: Matrix3<f64>,
    pub b: Vector3<f64>,
    /// rms of |calibrated| - g over the holds, m/s^2.
    pub rms: f64,
}

impl AccelCal {
    pub fn apply(&self, raw: &Vector3<f64>) -> Vector3<f64> {
        self.d * (raw - self.b)
    }
}

/// Fits `AccelCal` to each hold's mean accelerometer reading so that every calibrated reading
/// has magnitude `g`. None with fewer than 12 holds, or when the holds do not span enough
/// orientations to separate the bias from the scale.
pub fn accel_cal(holds: &[Vector3<f64>], g: f64) -> Option<AccelCal> {
    if holds.len() < 12 {
        return None;
    }
    // the directions must fill all three axes, or the bias trades against the scale
    let dirs: Matrix3<f64> = holds
        .iter()
        .map(|a| a.normalize() * a.normalize().transpose())
        .sum::<Matrix3<f64>>()
        / holds.len() as f64;
    if dirs.symmetric_eigenvalues().min() < 0.05 {
        return None;
    }
    let unpack = |x: &[f64; 9]| {
        (
            Matrix3::new(x[0], x[3], x[4], x[3], x[1], x[5], x[4], x[5], x[2]),
            Vector3::new(x[6], x[7], x[8]),
        )
    };
    let mut x = [1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let residual = |x: &[f64; 9], a: &Vector3<f64>| {
        let (d, b) = unpack(x);
        (d * (a - b)).norm() - g
    };
    for _ in 0..20 {
        let mut jm = DMatrix::<f64>::zeros(holds.len(), 9);
        let mut r = DVector::<f64>::zeros(holds.len());
        for (k, a) in holds.iter().enumerate() {
            r[k] = residual(&x, a);
            for i in 0..9 {
                let mut y = x;
                y[i] += 1e-7;
                jm[(k, i)] = (residual(&y, a) - r[k]) / 1e-7;
            }
        }
        let step = (jm.transpose() * &jm)
            .cholesky()?
            .solve(&(jm.transpose() * -r));
        for i in 0..9 {
            x[i] += step[i];
        }
        if step.norm() < 1e-12 {
            break;
        }
    }
    let (d, b) = unpack(&x);
    let rms =
        (holds.iter().map(|a| residual(&x, a).powi(2)).sum::<f64>() / holds.len() as f64).sqrt();
    Some(AccelCal { d, b, rms })
}

/// The correction to the world, as a rotation vector with no component about +Y: the smallest
/// rotation taking the mean measured up, `world_from_body[k] * up_body[k]`, onto +Y. Corrected
/// world poses are this rotation times the old ones. With it, each hold's remaining angle (rad).
pub fn world_tilt(
    world_from_body: &[UnitQuaternion<f64>],
    up_body: &[Vector3<f64>],
) -> (Vector3<f64>, Vec<f64>) {
    let up: Vec<Vector3<f64>> = world_from_body
        .iter()
        .zip(up_body)
        .map(|(q, u)| q * u.normalize())
        .collect();
    let mean = up.iter().sum::<Vector3<f64>>();
    let y = Vector3::y();
    let correction =
        UnitQuaternion::rotation_between(&mean, &y).map_or(Vector3::zeros(), |c| c.scaled_axis());
    let c = UnitQuaternion::from_scaled_axis(correction);
    (
        Vector3::new(correction.x, 0.0, correction.z),
        up.iter().map(|u| (c * u).angle(&y)).collect(),
    )
}

/// Zero-yaw rotation taking `up` (in the current world frame) onto `+Y`.
pub fn tilt_from_up(up: &Vector3<f64>) -> UnitQuaternion<f64> {
    if up.norm() < 1e-9 {
        return UnitQuaternion::identity();
    }
    let corr = UnitQuaternion::rotation_between(up, &Vector3::y())
        .map_or(Vector3::zeros(), |c| c.scaled_axis());
    UnitQuaternion::from_scaled_axis(Vector3::new(corr.x, 0.0, corr.z))
}

/// Checks a motion-based gravity estimate against the standard calibration acceptance bounds
/// (plausible `|g|` and an independent cross-check within `max_spread_deg`).
pub fn check_motion(g: &MotionGravity, a: &Acceptance) -> Result<(), String> {
    let mut problems = Vec::new();
    let norm = g.gravity.norm();
    if !(norm >= a.gravity_range.0 && norm <= a.gravity_range.1) {
        problems.push(format!(
            "gravity magnitude {norm:.3} m/s^2 outside {:.1}-{:.1}",
            a.gravity_range.0, a.gravity_range.1
        ));
    }
    let min_spread = MotionParams::default().min_rotation_spread;
    if g.rotation_spread
        .partial_cmp(&min_spread)
        .is_none_or(|o| o.is_lt())
    {
        problems.push(format!(
            "controller rotation spread {:.3} < {:.2}: wave and turn the controllers through varied orientations",
            g.rotation_spread, min_spread
        ));
    }
    match (g.spread_deg(), g.pooled_spread_deg()) {
        (Some(spread), Some(pooled)) => {
            let exceeds = |v: f64| v.partial_cmp(&a.max_spread_deg).is_none_or(|o| o.is_gt());
            if exceeds(spread) || exceeds(pooled) {
                let worst = if spread.is_nan() || pooled.is_nan() {
                    f64::NAN
                } else {
                    spread.max(pooled)
                };
                problems.push(format!(
                    "independent gravity estimates disagree by {worst:.2} deg > {:.2} deg",
                    a.max_spread_deg
                ));
            }
        }
        _ => problems.push(
            "gravity has no independent cross-check: wave both controllers, or one for longer"
                .into(),
        ),
    }
    if problems.is_empty() {
        Ok(())
    } else {
        Err(problems.join("; "))
    }
}

const FIXED_VIEW_MAX_RMS_PX: f64 = 2.0;
const FIXED_FINAL_MAX_RMS_PX: f64 = 1.5;
const FIXED_HUBER_PX: f64 = 2.0;

fn view_rms(
    cam: &(CameraModel, Isometry3<f64>),
    model: &[Led],
    pose: &Isometry3<f64>,
    view: &View,
) -> Option<(f64, usize)> {
    let mut sq = 0.0;
    let mut count = 0usize;
    for ob in &view.obs {
        let Some(led) = model.get(ob.led) else {
            continue;
        };
        let pc = cam.1 * (pose * Point3::from(led.pos));
        let uv = cam.0.project(&pc.coords)?;
        sq += (uv - ob.xy).norm_squared();
        count += 1;
    }
    (count >= MIN_VIEW_OBS).then(|| ((sq / count as f64).sqrt(), count))
}

fn refine_pose_fixed(
    cams: &HashMap<usize, (CameraModel, Isometry3<f64>)>,
    model: &[Led],
    views: &[View],
    mut wfo: Isometry3<f64>,
) -> Option<Isometry3<f64>> {
    let h_step = 1e-6;
    for _ in 0..10 {
        let mut h = Matrix6::<f64>::zeros();
        let mut b = Vector6::<f64>::zeros();
        let mut used = 0usize;
        for view in views {
            let Some((cam, cfw)) = cams.get(&view.camera) else {
                continue;
            };
            for ob in &view.obs {
                let Some(led) = model.get(ob.led) else {
                    continue;
                };
                let eval = |pose: &Isometry3<f64>| -> Option<Vector2<f64>> {
                    let pc = cfw * (pose * Point3::from(led.pos));
                    cam.project(&pc.coords).map(|uv| uv - ob.xy)
                };
                let Some(r) = eval(&wfo) else {
                    continue;
                };
                let mut j = Matrix2x6::<f64>::zeros();
                let mut ok = true;
                for a in 0..6 {
                    let mut dp = [0.0; 6];
                    dp[a] = h_step;
                    let pp = Isometry3::from_parts(
                        Translation3::from(
                            wfo.translation.vector + Vector3::new(dp[0], dp[1], dp[2]),
                        ),
                        wfo.rotation
                            * UnitQuaternion::from_scaled_axis(Vector3::new(dp[3], dp[4], dp[5])),
                    );
                    dp[a] = -h_step;
                    let pm = Isometry3::from_parts(
                        Translation3::from(
                            wfo.translation.vector + Vector3::new(dp[0], dp[1], dp[2]),
                        ),
                        wfo.rotation
                            * UnitQuaternion::from_scaled_axis(Vector3::new(dp[3], dp[4], dp[5])),
                    );
                    let (Some(rp), Some(rm)) = (eval(&pp), eval(&pm)) else {
                        ok = false;
                        break;
                    };
                    let col = (rp - rm) / (2.0 * h_step);
                    j[(0, a)] = col.x;
                    j[(1, a)] = col.y;
                }
                if !ok {
                    continue;
                }
                let n = r.norm();
                let wt = if n <= FIXED_HUBER_PX {
                    1.0
                } else {
                    FIXED_HUBER_PX / n
                };
                h += j.transpose() * j * wt;
                b -= j.transpose() * r * wt;
                used += 1;
            }
        }
        if used < MIN_VIEW_OBS {
            return None;
        }
        for d in 0..6 {
            h[(d, d)] += 1e-6;
        }
        let step = h.cholesky()?.solve(&b);
        wfo = Isometry3::from_parts(
            Translation3::from(wfo.translation.vector + Vector3::new(step[0], step[1], step[2])),
            wfo.rotation
                * UnitQuaternion::from_scaled_axis(Vector3::new(step[3], step[4], step[5])),
        );
        if step.norm() < 1e-7 {
            break;
        }
    }
    Some(wfo)
}

/// Estimates gravity in the calibrated cameras' world frame from tracker-associated exposure
/// observations (`RefitSample`) and raw IMU streams. Every exposure's controller pose is re-fitted
/// purely from the fixed cameras' LED pixels (no IMU or gravity prior), eliminating filter
/// tilt-lean bias in a single pass.
pub fn estimate_from_fixed_cameras(
    cameras: &[(usize, CameraModel, Isometry3<f64>)],
    leds: &BTreeMap<i32, Vec<Led>>,
    samples: &[RefitSample],
    imu: &BTreeMap<i32, Vec<ImuSample>>,
    p: &MotionParams,
) -> Result<MotionGravity, String> {
    let cam_map: HashMap<usize, (CameraModel, Isometry3<f64>)> = cameras
        .iter()
        .map(|&(id, model, wfc)| (id, (model, wfc.inverse())))
        .collect();
    let mut fitted_samples = Vec::with_capacity(samples.len());
    let mut fitted_poses = Vec::with_capacity(samples.len());
    for rs in samples {
        let Some(model) = leds.get(&rs.sample.device_id) else {
            continue;
        };
        let mut views: Vec<View> = rs
            .sample
            .views
            .iter()
            .filter(|v| cam_map.contains_key(&v.camera) && v.obs.len() >= MIN_VIEW_OBS)
            .cloned()
            .collect();
        if views.is_empty() {
            continue;
        }
        let Some(mut pose) = refine_pose_fixed(&cam_map, model, &views, rs.seed) else {
            continue;
        };
        if views.len() >= 2 {
            let before = views.len();
            views.retain(|v| {
                cam_map
                    .get(&v.camera)
                    .and_then(|c| view_rms(c, model, &pose, v))
                    .is_some_and(|(rms, _)| rms <= FIXED_VIEW_MAX_RMS_PX)
            });
            if views.len() < before {
                if views.len() < 2 {
                    continue;
                }
                let Some(refit) = refine_pose_fixed(&cam_map, model, &views, pose) else {
                    continue;
                };
                pose = refit;
            }
        }
        let (mut sq, mut count) = (0.0, 0usize);
        for view in &views {
            if let Some((rms, n)) = cam_map
                .get(&view.camera)
                .and_then(|c| view_rms(c, model, &pose, view))
            {
                sq += rms * rms * n as f64;
                count += n;
            }
        }
        if count < MIN_VIEW_OBS || (sq / count as f64).sqrt() > FIXED_FINAL_MAX_RMS_PX {
            continue;
        }
        fitted_samples.push(WandSample {
            views,
            ..rs.sample.clone()
        });
        fitted_poses.push(Some(pose));
    }
    motion::estimate(&fitted_samples, &fitted_poses, imu, p)
}

/// Estimates gravity from per-epoch tracker observations (`RefitEpoch`), keeping optical poses
/// paired strictly with the LED model and monotonic IMU stream from the same tracker epoch.
///
/// When a hand's controller was swapped (different LED model), only the dominant LED model for
/// that device is used so distinct physical IMUs never share one bias or lever-arm fit. When the
/// same controller restarted (`TRACKER_RESET`), later epochs are shifted past the previous epoch's
/// end by a large gap so segments never bridge a reset and restarted clocks never cross-pair.
pub fn estimate_from_fixed_cameras_epochs(
    cameras: &[(usize, CameraModel, Isometry3<f64>)],
    epochs: &[RefitEpoch],
    p: &MotionParams,
) -> Result<MotionGravity, String> {
    let mut by_dev: BTreeMap<i32, Vec<&RefitEpoch>> = BTreeMap::new();
    for ep in epochs {
        if !ep.samples.is_empty() && !ep.imu.is_empty() && !ep.leds.is_empty() {
            by_dev.entry(ep.device_id).or_default().push(ep);
        }
    }
    let gap_ns = p.max_gap_ns.saturating_mul(10).max(10_000_000_000);
    let mut leds: BTreeMap<i32, Vec<Led>> = BTreeMap::new();
    let mut samples: Vec<RefitSample> = Vec::new();
    let mut imu: BTreeMap<i32, Vec<ImuSample>> = BTreeMap::new();
    for (device_id, dev_epochs) in by_dev {
        let mut groups: Vec<(&[Led], Vec<&RefitEpoch>)> = Vec::new();
        for ep in dev_epochs {
            if let Some((_, list)) = groups.iter_mut().find(|(m, _)| *m == ep.leds.as_slice()) {
                list.push(ep);
            } else {
                groups.push((ep.leds.as_slice(), vec![ep]));
            }
        }
        let Some((model, best_epochs)) = groups
            .into_iter()
            .max_by_key(|(_, list)| list.iter().map(|e| e.samples.len()).sum::<usize>())
        else {
            continue;
        };
        leds.insert(device_id, model.to_vec());
        let stream = imu.entry(device_id).or_default();
        let mut clock_base: Option<u64> = None;
        for ep in best_epochs {
            let min_t = ep
                .imu
                .iter()
                .map(|s| s.device_time_ns)
                .chain(ep.samples.iter().map(|s| s.sample.device_time_ns))
                .filter(|&t| t != 0)
                .min();
            let Some(min_t) = min_t else {
                continue;
            };
            let remap = |t: u64| -> u64 {
                match clock_base {
                    None => t,
                    Some(base) => base
                        .saturating_add(gap_ns)
                        .saturating_add(t.saturating_sub(min_t)),
                }
            };
            let mut max_mapped = clock_base.unwrap_or(0);
            for s in &ep.imu {
                if s.device_time_ns == 0 {
                    continue;
                }
                let t = remap(s.device_time_ns);
                if stream.last().is_none_or(|l| l.device_time_ns < t) {
                    stream.push(ImuSample {
                        device_time_ns: t,
                        accel: s.accel,
                        gyro: s.gyro,
                    });
                    max_mapped = max_mapped.max(t);
                }
            }
            for rs in &ep.samples {
                if rs.sample.device_time_ns == 0 {
                    continue;
                }
                let t = remap(rs.sample.device_time_ns);
                let mut shifted = rs.clone();
                shifted.sample.device_time_ns = t;
                samples.push(shifted);
                max_mapped = max_mapped.max(t);
            }
            clock_base = Some(max_mapped);
        }
    }
    estimate_from_fixed_cameras(cameras, &leds, &samples, &imu, p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::synth::{self, Rng, TrajectoryParams};

    fn random_rotation(rng: &mut Rng) -> UnitQuaternion<f64> {
        let v = rng.gauss3(1.0);
        UnitQuaternion::from_scaled_axis(v.normalize() * (rng.uniform() * std::f64::consts::PI))
    }

    /// 30 holds in random orientations through a biased, mis-scaled accelerometer.
    fn holds(
        rng: &mut Rng,
        d_true: &Matrix3<f64>,
        b_true: &Vector3<f64>,
        noise: f64,
    ) -> (Vec<UnitQuaternion<f64>>, Vec<Vector3<f64>>) {
        let up = Vector3::new(0.0, STANDARD_GRAVITY, 0.0);
        let rots: Vec<UnitQuaternion<f64>> = (0..30).map(|_| random_rotation(rng)).collect();
        let raw = rots
            .iter()
            .map(|q| {
                d_true.try_inverse().unwrap() * (q.inverse() * up) + b_true + rng.gauss3(noise)
            })
            .collect();
        (rots, raw)
    }

    #[test]
    fn the_accelerometer_calibrates_itself_from_holds() {
        let mut rng = Rng::new(7);
        let d_true = Matrix3::new(
            1.002, 0.0004, -0.0003, 0.0004, 0.998, 0.0002, -0.0003, 0.0002, 1.001,
        );
        let b_true = Vector3::new(0.018, 0.449, -0.081);
        let (_, raw) = holds(&mut rng, &d_true, &b_true, 0.001);
        let c = accel_cal(&raw, STANDARD_GRAVITY).unwrap();
        assert!((c.b - b_true).norm() < 0.005, "b {:?}", c.b);
        assert!((c.d - d_true).norm() < 1e-3, "d {:?}", c.d);
        assert!(c.rms < 0.002, "rms {}", c.rms);
    }

    #[test]
    fn holds_in_one_orientation_cannot_calibrate() {
        let mut rng = Rng::new(8);
        let up = Vector3::new(0.0, STANDARD_GRAVITY, 0.0);
        let raw: Vec<Vector3<f64>> = (0..30).map(|_| up + rng.gauss3(0.001)).collect();
        assert!(accel_cal(&raw, STANDARD_GRAVITY).is_none());
        assert!(accel_cal(&raw[..5], STANDARD_GRAVITY).is_none());
    }

    #[test]
    fn a_tilted_world_is_found_from_the_tracked_holds() {
        let mut rng = Rng::new(9);
        // the tracker's world is turned 0.6 degree from true: its "up" is off +Y
        let tilt = Vector3::new(0.6f64.to_radians(), 0.0, -0.11f64.to_radians());
        let true_from_world = UnitQuaternion::from_scaled_axis(tilt);
        let mut rots = vec![];
        let mut ups = vec![];
        for _ in 0..30 {
            let world_from_body = random_rotation(&mut rng);
            rots.push(world_from_body);
            // gravity is +Y up in the true frame; the body measures it there
            let up_true = Vector3::y();
            let body = (true_from_world * world_from_body).inverse() * up_true;
            ups.push((body + rng.gauss3(0.002)).normalize());
        }
        let (e, res) = world_tilt(&rots, &ups);
        assert!(
            (e - tilt).norm() < 0.05f64.to_radians(),
            "tilt {:?} deg",
            e.map(|x| x.to_degrees())
        );
        assert_eq!(e.y, 0.0);
        assert_eq!(res.len(), 30);
        let rms = (res.iter().map(|r| r * r).sum::<f64>() / 30.0).sqrt();
        assert!(
            rms < 0.3f64.to_radians(),
            "residual {} deg",
            rms.to_degrees()
        );
    }

    /// Pure-vision pose refinement against tilted fixed cameras recovers both moderate (2.5 deg)
    /// and large (12 deg) world tilts in one pass, even when the input pose seeds are biased.
    #[test]
    fn fixed_camera_motion_gravity_recovers_tilted_world_without_seed_bias() {
        let tr = synth::trajectory(&TrajectoryParams {
            duration_s: 20.0,
            pixel_noise: 0.15,
            ..Default::default()
        });
        for tilt_deg in [(2.5f64, -1.8f64), (10.0, -7.0)] {
            let tilt = Vector3::new(tilt_deg.0.to_radians(), 0.0, tilt_deg.1.to_radians());
            let tilt_q = UnitQuaternion::from_scaled_axis(tilt);
            let tilt_iso = Isometry3::from_parts(Translation3::identity(), tilt_q);
            let cameras: Vec<(usize, CameraModel, Isometry3<f64>)> = tr
                .scene
                .cameras
                .iter()
                .zip(&tr.scene.world_from_cam)
                .enumerate()
                .map(|(id, (&model, &wfc))| (id, model, tilt_iso * wfc))
                .collect();
            // Bias every seed toward the un-tilted world (simulating an ESKF leaning toward +Y).
            let seed_bias =
                UnitQuaternion::from_scaled_axis(Vector3::new(-tilt.x * 0.4, 0.0, -tilt.z * 0.4));
            let samples: Vec<RefitSample> = tr
                .scene
                .samples
                .iter()
                .zip(&tr.scene.world_from_obj)
                .map(|(s, &wfo)| {
                    let true_tilted = tilt_iso * wfo;
                    let seed = Isometry3::from_parts(
                        Translation3::from(
                            true_tilted.translation.vector + Vector3::new(0.005, -0.004, 0.006),
                        ),
                        seed_bias * true_tilted.rotation,
                    );
                    RefitSample {
                        sample: s.clone(),
                        seed,
                    }
                })
                .collect();
            let mg = estimate_from_fixed_cameras(
                &cameras,
                &tr.scene.leds,
                &samples,
                &tr.imu,
                &MotionParams::default(),
            )
            .unwrap();
            check_motion(&mg, &Acceptance::default()).unwrap();
            let corr = tilt_from_up(&mg.gravity);
            let err_deg = (corr * tilt_q).angle().to_degrees();
            assert!(
                err_deg < 0.1,
                "tilt {tilt_deg:?}: residual error {err_deg:.3} deg"
            );
        }
    }

    #[test]
    fn check_motion_enforces_magnitude_and_crosscheck() {
        let ok = MotionGravity {
            gravity: Vector3::new(0.0, 9.81, 0.0),
            segments: 60,
            residual_median_m: 0.001,
            residual_p90_m: 0.003,
            rotation_spread: 0.4,
            devices: vec![],
            independent: vec![
                (motion::Subset::Device(1), Vector3::new(0.0, 9.81, 0.0)),
                (motion::Subset::Device(2), Vector3::new(0.01, 9.81, 0.0)),
            ],
        };
        check_motion(&ok, &Acceptance::default()).unwrap();
        let mut no_check = ok.clone();
        no_check.independent.clear();
        assert!(check_motion(&no_check, &Acceptance::default())
            .unwrap_err()
            .contains("cross-check"));
        let mut bad_g = ok.clone();
        bad_g.gravity = Vector3::new(0.0, 12.0, 0.0);
        assert!(check_motion(&bad_g, &Acceptance::default())
            .unwrap_err()
            .contains("magnitude"));
        let mut flat_rot = ok.clone();
        flat_rot.rotation_spread = 0.01;
        assert!(check_motion(&flat_rot, &Acceptance::default())
            .unwrap_err()
            .contains("rotation spread"));
        let mut pooled_mismatch = ok.clone();
        pooled_mismatch.gravity =
            UnitQuaternion::from_scaled_axis(Vector3::new(2.0f64.to_radians(), 0.0, 0.0))
                * ok.gravity;
        assert!(check_motion(&pooled_mismatch, &Acceptance::default())
            .unwrap_err()
            .contains("disagree"));
    }

    /// A stationary 30 s capture with 0.2 m/s^2 horizontal accelerometer bias must be rejected by
    /// the fixed-camera motion solver rather than producing a spurious ~1.2 deg tilt.
    #[test]
    fn fixed_camera_motion_rejects_stationary_capture_with_accel_bias() {
        let tr = synth::trajectory(&TrajectoryParams {
            duration_s: 2.0,
            pixel_noise: 0.0,
            ..Default::default()
        });
        let dev = crate::calib::DEVICE_RIGHT;
        let model = &tr.scene.leds[&dev];
        let cameras: Vec<(usize, CameraModel, Isometry3<f64>)> = tr
            .scene
            .cameras
            .iter()
            .zip(&tr.scene.world_from_cam)
            .enumerate()
            .map(|(id, (&m, &wfc))| (id, m, wfc))
            .collect();
        // Pick one real visible pose from the synthetic scene and hold it completely still for 30 s.
        let idx = tr
            .scene
            .samples
            .iter()
            .position(|s| s.device_id == dev && s.views.len() >= 2)
            .unwrap();
        let base_sample = &tr.scene.samples[idx];
        let base_pose = tr.scene.world_from_obj[idx];
        let gravity = Vector3::new(0.0, STANDARD_GRAVITY, 0.0);
        let bias = Vector3::new(0.2, 0.0, 0.0);
        let mut imu = Vec::new();
        for k in 0..=15_000u64 {
            imu.push(ImuSample {
                device_time_ns: 1_000_000_000 + k * 2_000_000,
                accel: base_pose.rotation.inverse() * gravity + bias,
                gyro: Vector3::zeros(),
            });
        }
        let mut samples = Vec::new();
        for k in 0..1_500u64 {
            let t = 1_000_000_000 + k * 20_000_000;
            let mut s = base_sample.clone();
            s.device_time_ns = t;
            s.host_ns = t;
            samples.push(RefitSample {
                sample: s,
                seed: base_pose,
            });
        }
        let mut imu_map = BTreeMap::new();
        imu_map.insert(dev, imu);
        let mut leds = BTreeMap::new();
        leds.insert(dev, model.clone());
        let err = estimate_from_fixed_cameras(
            &cameras,
            &leds,
            &samples,
            &imu_map,
            &MotionParams::default(),
        )
        .unwrap_err();
        assert!(
            err.contains("orientations") && err.contains("rotation spread"),
            "{err}"
        );
    }

    /// Splitting epochs at a controller clock restart keeps post-reset optical poses paired with
    /// post-reset IMU readings, and a shorter swapped-model epoch does not corrupt the dominant
    /// controller's fit.
    #[test]
    fn fixed_camera_epochs_isolate_restarted_device_clocks_and_led_swaps() {
        let tr = synth::trajectory(&TrajectoryParams {
            duration_s: 24.0,
            pixel_noise: 0.1,
            ..Default::default()
        });
        let dev = crate::calib::DEVICE_RIGHT;
        let tilt_q = UnitQuaternion::from_scaled_axis(Vector3::new(
            3.5f64.to_radians(),
            0.0,
            -2.0f64.to_radians(),
        ));
        let tilt_iso = Isometry3::from_parts(Translation3::identity(), tilt_q);
        let cameras: Vec<(usize, CameraModel, Isometry3<f64>)> = tr
            .scene
            .cameras
            .iter()
            .zip(&tr.scene.world_from_cam)
            .enumerate()
            .map(|(id, (&model, &wfc))| (id, model, tilt_iso * wfc))
            .collect();
        let mid_ns = 13_000_000_000u64;
        let mut ep1_samples = Vec::new();
        let mut ep2_samples = Vec::new();
        for (s, &wfo) in tr.scene.samples.iter().zip(&tr.scene.world_from_obj) {
            if s.device_id != dev {
                continue;
            }
            let rs = RefitSample {
                sample: s.clone(),
                seed: tilt_iso * wfo,
            };
            if s.device_time_ns < mid_ns {
                ep1_samples.push(rs);
            } else {
                // Simulate a controller power-cycle restarting device_time_ns at 100 ms.
                let mut restarted = rs;
                restarted.sample.device_time_ns = s.device_time_ns - mid_ns + 100_000_000;
                ep2_samples.push(restarted);
            }
        }
        let mut ep1_imu = Vec::new();
        let mut ep2_imu = Vec::new();
        for im in &tr.imu[&dev] {
            if im.device_time_ns < mid_ns {
                ep1_imu.push(*im);
            } else {
                ep2_imu.push(ImuSample {
                    device_time_ns: im.device_time_ns - mid_ns + 100_000_000,
                    accel: im.accel,
                    gyro: im.gyro,
                });
            }
        }
        // Add a short swapped-controller epoch with a perturbed LED model that must be ignored.
        let mut swapped_leds = tr.scene.leds[&dev].clone();
        for l in &mut swapped_leds {
            l.pos.x += 0.05;
        }
        let swapped_ep = RefitEpoch {
            device_id: dev,
            leds: swapped_leds,
            samples: ep1_samples.iter().take(10).cloned().collect(),
            imu: ep1_imu.iter().take(100).copied().collect(),
        };
        let epochs = vec![
            RefitEpoch {
                device_id: dev,
                leds: tr.scene.leds[&dev].clone(),
                samples: ep1_samples,
                imu: ep1_imu,
            },
            RefitEpoch {
                device_id: dev,
                leds: tr.scene.leds[&dev].clone(),
                samples: ep2_samples,
                imu: ep2_imu,
            },
            swapped_ep,
        ];
        let mg = estimate_from_fixed_cameras_epochs(&cameras, &epochs, &MotionParams::default())
            .unwrap();
        check_motion(&mg, &Acceptance::default()).unwrap();
        let err_deg = (tilt_from_up(&mg.gravity) * tilt_q).angle().to_degrees();
        assert!(err_deg < 0.1, "residual error {err_deg:.3} deg");
    }
}
