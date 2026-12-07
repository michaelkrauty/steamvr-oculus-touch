// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Gravity from motion. While a controller is tracked continuously, its camera-measured positions
//! must match its accelerometer integrated twice, rotated by its orientation, minus gravity:
//!
//!   p_k - p_ref + (R_k - R_0) r = dp0 + v0 t_k + D_k - B_k b - G t_k^2 / 2
//!
//! with D_k the double integral of R f, B_k the double integral of R, b the accelerometer bias and
//! r the IMU's position in the LED model frame. Linear in (dp0, v0) (per segment), G (shared) and
//! b, r (per controller); least squares with Huber reweighting, (dp0, v0) eliminated per segment so
//! noise in a segment's first pose cannot bias gravity. Orientation
//! R(t) = A Q(t): the gyro track anchored per segment by the chordal mean of its camera
//! orientations. Needs no still moments: every orientation the controllers pass through counts.

use std::collections::BTreeMap;

use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector3};

use super::capture::{ImuSample, WandSample};
use super::gyro::Track;

#[derive(Debug, Clone, Copy)]
pub struct MotionParams {
    /// Consecutive sightings further apart than this end a segment.
    pub max_gap_ns: u64,
    /// Segments are cut at this length: orientation error integrates into position quadratically.
    pub max_segment_ns: u64,
    pub min_segment_ns: u64,
    pub min_samples: usize,
    /// Fewest segments for an estimate (per controller for its own estimate).
    pub min_segments: usize,
    /// Position noise of a sighting (m), and the Huber threshold (m).
    pub sigma_m: f64,
    pub huber_m: f64,
    /// Relative precision weight for single-camera poses compared to triangulated multi-camera
    /// poses (single-camera PnP has much larger depth noise along the viewing ray).
    pub single_view_weight: f64,
    pub iterations: usize,
    /// Weak priors keeping the bias and lever arm bounded when the motion does not determine them.
    pub prior_bias: f64,
    pub prior_lever_m: f64,
    /// Minimum orientation dispersion (`min_eig(I - R_bar * R_bar^T)` in `[0, 1]`) required to
    /// separate gravity from constant accelerometer bias. Zero when stationary or rotating around
    /// only a single axis.
    pub min_rotation_spread: f64,
}

impl Default for MotionParams {
    fn default() -> Self {
        MotionParams {
            max_gap_ns: 60_000_000,
            max_segment_ns: 400_000_000,
            min_segment_ns: 150_000_000,
            min_samples: 8,
            min_segments: 20,
            sigma_m: 0.002,
            huber_m: 0.005,
            single_view_weight: 0.15,
            iterations: 8,
            prior_bias: 3.0,
            prior_lever_m: 0.05,
            min_rotation_spread: 0.05,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DeviceFit {
    pub device: i32,
    pub segments: usize,
    pub accel_bias: Vector3<f64>,
    pub lever_arm: Vector3<f64>,
}

/// Which segments an independent gravity estimate came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Subset {
    Device(i32),
    FirstHalf(i32),
    SecondHalf(i32),
}

#[derive(Debug, Clone, PartialEq)]
pub struct MotionGravity {
    /// g * up, in the frame of the given poses.
    pub gravity: Vector3<f64>,
    pub segments: usize,
    pub residual_median_m: f64,
    pub residual_p90_m: f64,
    /// Orientation dispersion (`min_eig(I - R_bar * R_bar^T)` in `[0, 1]`): measures how well
    /// controller rotation separated gravity from constant accelerometer bias.
    pub rotation_spread: f64,
    pub devices: Vec<DeviceFit>,
    /// Estimates from disjoint sets of segments: each controller alone, or with one controller its
    /// first and second halves. The cross-check.
    pub independent: Vec<(Subset, Vector3<f64>)>,
}

impl MotionGravity {
    /// Largest angle (degrees) between two independent estimates; None without a pair.
    pub fn spread_deg(&self) -> Option<f64> {
        let g = &self.independent;
        (0..g.len())
            .flat_map(|i| (i + 1..g.len()).map(move |j| g[i].1.angle(&g[j].1).to_degrees()))
            .reduce(f64::max)
    }

    /// Largest angle (degrees) between `self.gravity` and any independent estimate; None without
    /// an independent pair.
    pub fn pooled_spread_deg(&self) -> Option<f64> {
        (self.independent.len() >= 2).then(|| {
            self.independent
                .iter()
                .map(|(_, g)| self.gravity.angle(g).to_degrees())
                .fold(0.0_f64, |acc, v| {
                    if acc.is_nan() || v.is_nan() {
                        f64::NAN
                    } else {
                        acc.max(v)
                    }
                })
        })
    }
}

/// `ref_from_obj[i]` is sample i's controller pose (None: not posed).
pub fn estimate(
    samples: &[WandSample],
    ref_from_obj: &[Option<Isometry3<f64>>],
    imu: &BTreeMap<i32, Vec<ImuSample>>,
    p: &MotionParams,
) -> Result<MotionGravity, String> {
    let mut segs: Vec<Segment> = Vec::new();
    let mut devices: Vec<i32> = Vec::new();
    for (&device, stream) in imu {
        let found = segments(samples, ref_from_obj, device, stream, devices.len(), p);
        if !found.is_empty() {
            devices.push(device);
            segs.extend(found);
        }
    }
    if segs.len() < p.min_segments {
        return Err(format!(
            "only {} tracked segments of motion (need {}): wave the controllers for longer, turning them, where the sensors can see them",
            segs.len(),
            p.min_segments
        ));
    }
    let (x, residuals, weights) = solve(&segs, devices.len(), p);
    let counts: Vec<usize> = (0..devices.len())
        .map(|d| segs.iter().filter(|s| s.dev == d).count())
        .collect();
    let per_dev = device_dispersion(&segs, &weights, devices.len());
    let rotation_spread = combined_rotation_spread(&per_dev, &counts, p.min_segments);
    if rotation_spread < p.min_rotation_spread {
        return Err(format!(
            "controllers were not turned through enough orientations to separate gravity from accelerometer bias (rotation spread {rotation_spread:.3} < {:.2}): wave and turn the controllers through varied orientations",
            p.min_rotation_spread
        ));
    }
    let mut sorted = residuals.clone();
    sorted.sort_by(f64::total_cmp);
    let fits: Vec<DeviceFit> = devices
        .iter()
        .enumerate()
        .map(|(d, &device)| DeviceFit {
            device,
            segments: counts[d],
            accel_bias: block(&x, 3 + 6 * d),
            lever_arm: block(&x, 6 + 6 * d),
        })
        .collect();
    let alone = |own: Vec<&Segment>| -> Option<Vector3<f64>> {
        let own: Vec<Segment> = own
            .into_iter()
            .map(|s| Segment {
                dev: 0,
                t0: s.t0,
                rows: s.rows.clone(),
            })
            .collect();
        let (x, _, w) = solve(&own, 1, p);
        let spread = device_dispersion(&own, &w, 1)[0].2;
        (spread >= p.min_rotation_spread).then(|| block(&x, 0))
    };
    let qualified: Vec<usize> = (0..devices.len())
        .filter(|&d| counts[d] >= p.min_segments && per_dev[d].2 >= p.min_rotation_spread)
        .collect();
    let mut independent: Vec<(Subset, Vector3<f64>)> = if qualified.len() >= 2 {
        qualified
            .iter()
            .filter_map(|&d| {
                alone(segs.iter().filter(|s| s.dev == d).collect())
                    .map(|g| (Subset::Device(devices[d]), g))
            })
            .collect()
    } else {
        Vec::new()
    };
    if independent.len() < 2 {
        independent.clear();
        if let Some(d) = (0..devices.len())
            .filter(|&d| per_dev[d].2 >= p.min_rotation_spread)
            .max_by_key(|&d| counts[d])
        {
            let mut own: Vec<&Segment> = segs.iter().filter(|s| s.dev == d).collect();
            own.sort_by_key(|s| s.t0);
            if own.len() >= 2 * p.min_segments {
                let second = own.split_off(own.len() / 2);
                if let (Some(g1), Some(g2)) = (alone(own), alone(second)) {
                    independent.push((Subset::FirstHalf(devices[d]), g1));
                    independent.push((Subset::SecondHalf(devices[d]), g2));
                }
            }
        }
    }
    // When only a subset of controllers was corroborated (for example one controller was waved
    // while the other sat still or turned on one axis), re-solve the returned gravity from only
    // the corroborated controllers so uncorroborated data cannot pull the floor tilt.
    let mut corrob: Vec<usize> = Vec::new();
    for (sub, _) in &independent {
        let dev_id = match *sub {
            Subset::Device(id) | Subset::FirstHalf(id) | Subset::SecondHalf(id) => id,
        };
        if let Some(idx) = devices.iter().position(|&id| id == dev_id) {
            if !corrob.contains(&idx) {
                corrob.push(idx);
            }
        }
    }
    if !corrob.is_empty() && corrob.len() < devices.len() {
        let kept_segs: Vec<Segment> = segs
            .iter()
            .filter_map(|s| {
                let new_dev = corrob.iter().position(|&old| old == s.dev)?;
                Some(Segment {
                    dev: new_dev,
                    t0: s.t0,
                    rows: s.rows.clone(),
                })
            })
            .collect();
        let (cx, cres, cw) = solve(&kept_segs, corrob.len(), p);
        let kept_counts: Vec<usize> = (0..corrob.len())
            .map(|d| kept_segs.iter().filter(|s| s.dev == d).count())
            .collect();
        let kept_per_dev = device_dispersion(&kept_segs, &cw, corrob.len());
        let kept_spread = combined_rotation_spread(&kept_per_dev, &kept_counts, p.min_segments);
        let mut kept_sorted = cres;
        kept_sorted.sort_by(f64::total_cmp);
        let kept_fits: Vec<DeviceFit> = corrob
            .iter()
            .enumerate()
            .map(|(new_d, &old_d)| DeviceFit {
                device: devices[old_d],
                segments: kept_counts[new_d],
                accel_bias: block(&cx, 3 + 6 * new_d),
                lever_arm: block(&cx, 6 + 6 * new_d),
            })
            .collect();
        return Ok(MotionGravity {
            independent,
            gravity: block(&cx, 0),
            segments: kept_segs.len(),
            residual_median_m: kept_sorted[kept_sorted.len() / 2],
            residual_p90_m: kept_sorted[kept_sorted.len() * 9 / 10],
            rotation_spread: kept_spread,
            devices: kept_fits,
        });
    }
    Ok(MotionGravity {
        independent,
        gravity: block(&x, 0),
        segments: segs.len(),
        residual_median_m: sorted[sorted.len() / 2],
        residual_p90_m: sorted[sorted.len() * 9 / 10],
        rotation_spread,
        devices: fits,
    })
}

#[derive(Debug, Clone)]
struct Row {
    tau: f64,
    /// Double integrals of R f and of R from the segment start.
    d: Vector3<f64>,
    b: Matrix3<f64>,
    /// R_k - R_0 (lever arm) and the measured displacement p_k - p_0.
    dr: Matrix3<f64>,
    /// Body-to-world rotation matrix R_k at this sighting.
    rot: Matrix3<f64>,
    y: Vector3<f64>,
    /// Precision multiplier from view count (1.0 for multi-camera, `single_view_weight` for 1).
    view_w: f64,
}

struct Segment {
    dev: usize,
    /// Device time of the segment's first sighting.
    t0: u64,
    rows: Vec<Row>,
}

fn block(x: &DVector<f64>, at: usize) -> Vector3<f64> {
    Vector3::new(x[at], x[at + 1], x[at + 2])
}

/// Accelerometer reading at `t`, linearly interpolated.
fn accel_at(imu: &[ImuSample], t: u64) -> Option<Vector3<f64>> {
    let k = imu.partition_point(|s| s.device_time_ns <= t);
    if k == 0 || k == imu.len() {
        return (k > 0 && imu[k - 1].device_time_ns == t).then(|| imu[k - 1].accel);
    }
    let (a, b) = (&imu[k - 1], &imu[k]);
    let f = (t - a.device_time_ns) as f64 / (b.device_time_ns - a.device_time_ns) as f64;
    Some(a.accel + (b.accel - a.accel) * f)
}

/// One controller's tracked stretches, cut into segments, each integrated from its first sighting.
fn segments(
    samples: &[WandSample],
    ref_from_obj: &[Option<Isometry3<f64>>],
    device: i32,
    imu: &[ImuSample],
    dev: usize,
    p: &MotionParams,
) -> Vec<Segment> {
    let track = Track::new(imu);
    let mut seq: Vec<(u64, Isometry3<f64>, usize)> = samples
        .iter()
        .zip(ref_from_obj)
        .filter(|(s, w)| s.device_id == device && w.is_some())
        .map(|(s, w)| (s.device_time_ns, w.unwrap(), s.views.len()))
        .collect();
    seq.sort_by_key(|x| x.0);
    seq.dedup_by_key(|x| x.0);
    let mut out = Vec::new();
    let mut start = 0;
    while start < seq.len() {
        let mut end = start + 1;
        while end < seq.len()
            && seq[end].0 - seq[end - 1].0 <= p.max_gap_ns
            && seq[end].0 - seq[start].0 <= p.max_segment_ns
        {
            end += 1;
        }
        let seg = &seq[start..end];
        start = end;
        if seg.len() < p.min_samples || seg[seg.len() - 1].0 - seg[0].0 < p.min_segment_ns {
            continue;
        }
        if let Some(rows) = integrate(seg, &track, imu, p.single_view_weight) {
            out.push(Segment {
                dev,
                t0: seg[0].0,
                rows,
            });
        }
    }
    out
}

fn integrate(
    seg: &[(u64, Isometry3<f64>, usize)],
    track: &Track,
    imu: &[ImuSample],
    single_view_weight: f64,
) -> Option<Vec<Row>> {
    let anchors: Vec<UnitQuaternion<f64>> = seg
        .iter()
        .map(|(t, w, _)| Some(w.rotation * track.at(*t)?.inverse()))
        .collect::<Option<_>>()?;
    let a = chordal_mean(&anchors);
    let rot = |t: u64| -> Option<Matrix3<f64>> {
        Some((a * track.at(t)?).to_rotation_matrix().into_inner())
    };
    let (t0, p_ref) = (seg[0].0, seg[0].1.translation.vector);
    let r0 = rot(t0)?;
    let (mut v, mut pos, mut vb, mut pb) = (
        Vector3::zeros(),
        Vector3::zeros(),
        Matrix3::zeros(),
        Matrix3::zeros(),
    );
    let mut ta = t0;
    let mut rows = Vec::with_capacity(seg.len());
    let view_weight = |nviews: usize| if nviews == 1 { single_view_weight } else { 1.0 };
    for &(tk, w, nviews) in seg {
        while ta < tk {
            let next = imu.partition_point(|s| s.device_time_ns <= ta);
            let tb = imu.get(next).map_or(tk, |s| s.device_time_ns.min(tk));
            let mid = ta + (tb - ta) / 2;
            let dt = (tb - ta) as f64 * 1e-9;
            let r = rot(mid)?;
            let acc = r * accel_at(imu, mid)?;
            pos += v * dt + acc * (0.5 * dt * dt);
            v += acc * dt;
            pb += vb * dt + r * (0.5 * dt * dt);
            vb += r * dt;
            ta = tb;
        }
        let r = rot(tk)?;
        rows.push(Row {
            tau: (tk - t0) as f64 * 1e-9,
            d: pos,
            b: pb,
            dr: r - r0,
            rot: r,
            y: w.translation.vector - p_ref,
            view_w: view_weight(nviews),
        });
    }
    Some(rows)
}

/// Per-device `(weight_sum, I - R_bar * R_bar^T, min_eig)` under the final IRLS row weights.
fn device_dispersion(
    segs: &[Segment],
    weights: &[Vec<f64>],
    ndev: usize,
) -> Vec<(f64, Matrix3<f64>, f64)> {
    let mut sum_w = vec![0.0; ndev];
    let mut sum_r = vec![Matrix3::<f64>::zeros(); ndev];
    for (s, ws) in segs.iter().zip(weights) {
        for (row, &wt) in s.rows.iter().zip(ws) {
            let w = wt * row.view_w;
            sum_w[s.dev] += w;
            sum_r[s.dev] += row.rot * w;
        }
    }
    (0..ndev)
        .map(|d| {
            if sum_w[d] <= 0.0 {
                return (0.0, Matrix3::zeros(), 0.0);
            }
            let r_bar = sum_r[d] / sum_w[d];
            let disp = Matrix3::identity() - r_bar * r_bar.transpose();
            let spread = disp.symmetric_eigenvalues().min().max(0.0);
            (sum_w[d], disp, spread)
        })
        .collect()
}

/// Overall orientation spread in `[0, 1]`: uses the stronger of the weight-averaged dispersion
/// across all devices and any individual device meeting `min_segments` (so a second controller
/// resting stationary on a desk does not dilute a waved controller).
fn combined_rotation_spread(
    per_dev: &[(f64, Matrix3<f64>, f64)],
    seg_counts: &[usize],
    min_segments: usize,
) -> f64 {
    let total_w: f64 = per_dev.iter().map(|(w, _, _)| *w).sum();
    let avg_spread = if total_w > 0.0 {
        let avg_disp: Matrix3<f64> = per_dev.iter().map(|(w, d, _)| *d * (*w / total_w)).sum();
        avg_disp.symmetric_eigenvalues().min().max(0.0)
    } else {
        0.0
    };
    let best_device = per_dev
        .iter()
        .zip(seg_counts)
        .filter(|&(_, &n)| n >= min_segments)
        .map(|((_, _, s), _)| *s)
        .fold(0.0_f64, f64::max);
    avg_spread.max(best_device)
}

/// Global unknowns: G (3), then per controller accel bias (3) and lever arm (3). Returns them,
/// every row's residual norm (m), and the final IRLS row weights.
fn solve(
    segs: &[Segment],
    ndev: usize,
    p: &MotionParams,
) -> (DVector<f64>, Vec<f64>, Vec<Vec<f64>>) {
    let ng = 3 + 6 * ndev;
    let jacobian = |row: &Row, dev: usize| {
        let mut j = DMatrix::<f64>::zeros(3, ng);
        for c in 0..3 {
            j[(c, c)] = -0.5 * row.tau * row.tau;
        }
        j.view_mut((0, 3 + 6 * dev), (3, 3)).copy_from(&(-row.b));
        j.view_mut((0, 6 + 6 * dev), (3, 3)).copy_from(&(-(row.dr)));
        j
    };
    let rhs = |row: &Row| row.y - row.d;
    let mut weights: Vec<Vec<f64>> = segs.iter().map(|s| vec![1.0; s.rows.len()]).collect();
    let mut x = DVector::zeros(ng);
    let mut residuals = Vec::new();
    for _ in 0..p.iterations.max(1) {
        let mut hgg = DMatrix::<f64>::zeros(ng, ng);
        let mut bg = DVector::<f64>::zeros(ng);
        let mut per_seg = Vec::with_capacity(segs.len());
        for (s, ws) in segs.iter().zip(&weights) {
            let (mut s0, mut s1, mut s2) = (0.0, 0.0, 0.0);
            let (mut h0g, mut h1g) = (DMatrix::<f64>::zeros(3, ng), DMatrix::<f64>::zeros(3, ng));
            let (mut b0, mut b1) = (Vector3::zeros(), Vector3::zeros());
            for (row, wt) in s.rows.iter().zip(ws) {
                let w = wt * row.view_w / (p.sigma_m * p.sigma_m);
                let (j, y) = (jacobian(row, s.dev), rhs(row));
                s0 += w;
                s1 += w * row.tau;
                s2 += w * row.tau * row.tau;
                h0g += &j * w;
                h1g += &j * (w * row.tau);
                b0 += y * w;
                b1 += y * (w * row.tau);
                hgg += j.transpose() * &j * w;
                bg += j.transpose() * DVector::from_column_slice(y.as_slice()) * w;
            }
            let det = s0 * s2 - s1 * s1;
            if det > 1e-18 {
                let h0t = h0g.transpose();
                let h1t = h1g.transpose();
                let h01 = &h0t * &h1g;
                hgg -=
                    ((&h0t * &h0g) * s2 - (&h01 + h01.transpose()) * s1 + (&h1t * &h1g) * s0) / det;
                let inv_b0 = (b0 * s2 - b1 * s1) / det;
                let inv_b1 = (b1 * s0 - b0 * s1) / det;
                bg -= &h0t * DVector::from_column_slice(inv_b0.as_slice())
                    + &h1t * DVector::from_column_slice(inv_b1.as_slice());
            }
            per_seg.push((s0, s1, s2, det, h0g, h1g, b0, b1));
        }
        for d in 0..ndev {
            for c in 0..3 {
                hgg[(3 + 6 * d + c, 3 + 6 * d + c)] += 1.0 / (p.prior_bias * p.prior_bias);
                hgg[(6 + 6 * d + c, 6 + 6 * d + c)] += 1.0 / (p.prior_lever_m * p.prior_lever_m);
            }
        }
        x = match hgg.clone().cholesky() {
            Some(c) => c.solve(&bg),
            None => hgg.lu().solve(&bg).unwrap_or(x),
        };
        residuals.clear();
        for ((s, ws), (s0, s1, s2, det, h0g, h1g, b0, b1)) in
            segs.iter().zip(weights.iter_mut()).zip(&per_seg)
        {
            let (dp0, v0) = if *det > 1e-18 {
                let r0 = *b0 - Vector3::from_column_slice((h0g * &x).as_slice());
                let r1 = *b1 - Vector3::from_column_slice((h1g * &x).as_slice());
                ((r0 * *s2 - r1 * *s1) / *det, (r1 * *s0 - r0 * *s1) / *det)
            } else {
                (Vector3::zeros(), Vector3::zeros())
            };
            for (row, wt) in s.rows.iter().zip(ws.iter_mut()) {
                let e = dp0
                    + v0 * row.tau
                    + Vector3::from_column_slice((jacobian(row, s.dev) * &x).as_slice())
                    - rhs(row);
                let n = e.norm();
                *wt = if n <= p.huber_m { 1.0 } else { p.huber_m / n };
                residuals.push(n);
            }
        }
    }
    (x, residuals, weights)
}

/// The rotation nearest (Frobenius) to the mean of the rotation matrices.
pub fn chordal_mean(rs: &[UnitQuaternion<f64>]) -> UnitQuaternion<f64> {
    let m: Matrix3<f64> = rs.iter().map(|r| r.to_rotation_matrix().into_inner()).sum();
    let svd = m.svd(true, true);
    let (u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    let mut d = Matrix3::identity();
    if (u * vt).determinant() < 0.0 {
        d[(2, 2)] = -1.0;
    }
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(u * d * vt))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::synth::{self, Rng, TrajectoryParams, TrajectoryScene};
    use crate::calib::{DEVICE_LEFT, DEVICE_RIGHT};

    fn poses(tr: &TrajectoryScene) -> Vec<Option<Isometry3<f64>>> {
        tr.scene.world_from_obj.iter().copied().map(Some).collect()
    }

    fn check_devices(m: &MotionGravity, p: &TrajectoryParams, bias_tol: f64, lever_tol: f64) {
        for (k, d) in [DEVICE_RIGHT, DEVICE_LEFT].iter().enumerate() {
            let fit = m.devices.iter().find(|f| f.device == *d).unwrap();
            assert!(
                (fit.accel_bias - p.accel_bias[k]).norm() < bias_tol,
                "device {d} bias {:?}",
                fit.accel_bias
            );
            assert!(
                (fit.lever_arm - p.lever_arm[k]).norm() < lever_tol,
                "device {d} lever {:?}",
                fit.lever_arm
            );
        }
    }

    /// Exact poses: gravity, both accelerometer biases and both IMU lever arms come back.
    #[test]
    fn recovers_gravity_bias_and_lever_arm_from_exact_motion() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.3, 9.79, -0.4),
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let m = estimate(
            &tr.scene.samples,
            &poses(&tr),
            &tr.imu,
            &MotionParams::default(),
        )
        .unwrap();
        assert!((m.gravity - p.gravity).norm() < 2e-3, "{:?}", m.gravity);
        assert!(m.residual_median_m < 1e-4, "{}", m.residual_median_m);
        check_devices(&m, &p, 0.01, 0.001);
        assert!(m.spread_deg().unwrap() < 0.02, "{:?}", m.spread_deg());
    }

    /// Sightings carry ~1 mm / ~0.3 deg of independent pose noise: the up direction stays within
    /// a tenth of a degree.
    #[test]
    fn tolerates_pose_noise() {
        let p = TrajectoryParams {
            duration_s: 40.0,
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut rng = Rng::new(3);
        let noisy: Vec<Option<Isometry3<f64>>> = tr
            .scene
            .world_from_obj
            .iter()
            .map(|w| {
                Some(Isometry3::from_parts(
                    (w.translation.vector + rng.gauss3(0.001)).into(),
                    w.rotation * UnitQuaternion::from_scaled_axis(rng.gauss3(0.005)),
                ))
            })
            .collect();
        let m = estimate(&tr.scene.samples, &noisy, &tr.imu, &MotionParams::default()).unwrap();
        let err = m.gravity.angle(&p.gravity).to_degrees();
        assert!(err < 0.1, "{err} deg");
        assert!(
            (m.gravity.norm() - p.gravity.norm()).abs() < 0.05,
            "{}",
            m.gravity.norm()
        );
        assert!(m.spread_deg().unwrap() < 0.2, "{:?}", m.spread_deg());
    }

    /// A stretch of wrong positions (a mislabelled run the vision rejection missed) is outvoted.
    #[test]
    fn a_corrupted_stretch_is_outvoted() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut ps = poses(&tr);
        for (i, s) in tr.scene.samples.iter().enumerate() {
            if s.device_time_ns > 5_000_000_000 && s.device_time_ns < 7_000_000_000 {
                let w = ps[i].unwrap();
                ps[i] = Some(Isometry3::from_parts(
                    (w.translation.vector + Vector3::new(0.08, -0.05, 0.02)).into(),
                    w.rotation,
                ));
            }
        }
        let m = estimate(&tr.scene.samples, &ps, &tr.imu, &MotionParams::default()).unwrap();
        assert!(
            m.gravity.angle(&p.gravity).to_degrees() < 0.05,
            "{}",
            m.gravity.angle(&p.gravity).to_degrees()
        );
    }

    /// Too little tracked motion: say what to do instead of guessing.
    #[test]
    fn too_little_motion_is_an_error() {
        let tr = synth::trajectory(&TrajectoryParams {
            duration_s: 1.5,
            ..Default::default()
        });
        let err = estimate(
            &tr.scene.samples,
            &poses(&tr),
            &tr.imu,
            &MotionParams::default(),
        )
        .unwrap_err();
        assert!(err.contains("segments") && err.contains("wave"), "{err}");
    }

    /// One controller alone still gives an estimate; the other has none to compare.
    #[test]
    fn one_controller_is_enough() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let right: BTreeMap<i32, Vec<ImuSample>> = tr
            .imu
            .iter()
            .filter(|(d, _)| **d == DEVICE_RIGHT)
            .map(|(d, s)| (*d, s.clone()))
            .collect();
        let m = estimate(
            &tr.scene.samples,
            &poses(&tr),
            &right,
            &MotionParams::default(),
        )
        .unwrap();
        assert!((m.gravity - p.gravity).norm() < 2e-3);
        assert_eq!(m.devices.len(), 1);
    }

    #[test]
    fn chordal_mean_of_nearby_rotations() {
        let a = UnitQuaternion::from_scaled_axis(Vector3::new(0.1, 0.2, 0.3));
        let rs = [
            a * UnitQuaternion::from_scaled_axis(Vector3::new(0.01, 0.0, 0.0)),
            a * UnitQuaternion::from_scaled_axis(Vector3::new(-0.01, 0.0, 0.0)),
        ];
        assert!(chordal_mean(&rs).angle_to(&a) < 1e-4);
    }

    /// Controllers with large factory accelerometer bias (~2 m/s^2) still solve cleanly.
    #[test]
    fn recovers_large_accelerometer_bias_from_exact_motion() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.3, 9.79, -0.4),
            accel_bias: [Vector3::new(0.0, 2.0, 0.0), Vector3::new(-1.8, 0.5, -0.3)],
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let m = estimate(
            &tr.scene.samples,
            &poses(&tr),
            &tr.imu,
            &MotionParams::default(),
        )
        .unwrap();
        assert!((m.gravity - p.gravity).norm() < 5e-3, "{:?}", m.gravity);
        check_devices(&m, &p, 1e-2, 1e-3);
    }

    /// Eliminating both dp0 and v0 per segment keeps a noisy first sighting from biasing gravity.
    #[test]
    fn noisy_first_sample_in_segments_does_not_bias_gravity() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.3, 9.79, -0.4),
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut ps = poses(&tr);
        // Perturb every ~20th pose (hitting segment starts) by 15 mm along +X.
        for (i, slot) in ps.iter_mut().enumerate() {
            if i % 20 == 0 {
                if let Some(iso) = slot {
                    iso.translation.vector.x += 0.015;
                }
            }
        }
        let m = estimate(&tr.scene.samples, &ps, &tr.imu, &MotionParams::default()).unwrap();
        assert!(
            m.gravity.angle(&p.gravity).to_degrees() < 0.1,
            "angle {:.3} deg",
            m.gravity.angle(&p.gravity).to_degrees()
        );
        assert!(m.spread_deg().unwrap() < 0.1, "{:?}", m.spread_deg());
    }

    /// Single-camera poses with large depth noise are down-weighted relative to multi-camera poses
    /// so independent gravity estimates stay tightly aligned.
    #[test]
    fn single_view_depth_noise_is_downweighted_relative_to_multi_view() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.2, 9.80, -0.3),
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut rng = Rng::new(77);
        let mut samples = tr.scene.samples.clone();
        let mut ps = poses(&tr);
        for (i, (s, slot)) in samples.iter_mut().zip(ps.iter_mut()).enumerate() {
            // Make 70% of samples single-view with 15 mm depth noise.
            if i % 10 < 7 && s.views.len() > 1 {
                s.views.truncate(1);
                if let Some(iso) = slot {
                    iso.translation.vector += rng.gauss3(0.015);
                }
            }
        }
        let m = estimate(&samples, &ps, &tr.imu, &MotionParams::default()).unwrap();
        assert!(
            m.gravity.angle(&p.gravity).to_degrees() < 0.15,
            "angle {:.3} deg",
            m.gravity.angle(&p.gravity).to_degrees()
        );
        assert!(m.spread_deg().unwrap() < 0.25, "{:?}", m.spread_deg());
    }

    /// A single stationary controller with a horizontal accelerometer bias must be rejected:
    /// without orientation diversity, constant bias is collinear with gravity and both halves agree
    /// on the same tilted gravity vector.
    #[test]
    fn rejects_stationary_controller_with_horizontal_accel_bias() {
        let gravity = Vector3::new(0.0, 9.80665, 0.0);
        let bias = Vector3::new(0.2, 0.0, 0.0);
        let mut imu = Vec::new();
        for k in 0..=15_000u64 {
            imu.push(ImuSample {
                device_time_ns: 1_000_000_000 + k * 2_000_000,
                accel: gravity + bias,
                gyro: Vector3::zeros(),
            });
        }
        let mut samples = Vec::new();
        let mut ps = Vec::new();
        for k in 0..1_500u64 {
            let t = 1_000_000_000 + k * 20_000_000;
            samples.push(WandSample {
                device_id: DEVICE_RIGHT,
                device_time_ns: t,
                host_ns: t,
                views: vec![],
            });
            ps.push(Some(Isometry3::identity()));
        }
        let mut map = BTreeMap::new();
        map.insert(DEVICE_RIGHT, imu);
        let err = estimate(&samples, &ps, &map, &MotionParams::default()).unwrap_err();
        assert!(
            err.contains("orientations") && err.contains("rotation spread"),
            "{err}"
        );
    }

    /// Pure single-axis rotation (yaw only) leaves the rotation axis collinear with bias and must
    /// also be rejected.
    #[test]
    fn rejects_single_axis_rotation_with_accel_bias() {
        let gravity = Vector3::new(0.0, 9.80665, 0.0);
        let bias = Vector3::new(0.0, 0.2, 0.0);
        let omega_y = 0.6_f64;
        let mut imu = Vec::new();
        for k in 0..=15_000u64 {
            let t_s = k as f64 * 0.002;
            let q = UnitQuaternion::from_scaled_axis(Vector3::new(0.0, omega_y * t_s, 0.0));
            imu.push(ImuSample {
                device_time_ns: 1_000_000_000 + k * 2_000_000,
                accel: q.inverse() * gravity + bias,
                gyro: Vector3::new(0.0, omega_y, 0.0),
            });
        }
        let mut samples = Vec::new();
        let mut ps = Vec::new();
        for k in 0..1_500u64 {
            let t_s = k as f64 * 0.02;
            let t = 1_000_000_000 + k * 20_000_000;
            samples.push(WandSample {
                device_id: DEVICE_RIGHT,
                device_time_ns: t,
                host_ns: t,
                views: vec![],
            });
            ps.push(Some(Isometry3::from_parts(
                nalgebra::Translation3::identity(),
                UnitQuaternion::from_scaled_axis(Vector3::new(0.0, omega_y * t_s, 0.0)),
            )));
        }
        let mut map = BTreeMap::new();
        map.insert(DEVICE_RIGHT, imu);
        let err = estimate(&samples, &ps, &map, &MotionParams::default()).unwrap_err();
        assert!(
            err.contains("orientations") && err.contains("rotation spread"),
            "{err}"
        );
    }

    /// A second controller resting still on a desk must neither dilute the waved controller's
    /// rotation spread nor pollute the independent cross-check with a bias-corrupted estimate.
    #[test]
    fn stationary_second_controller_does_not_block_waved_controller() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.0, 9.80665, 0.0),
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut samples: Vec<WandSample> = tr
            .scene
            .samples
            .iter()
            .filter(|s| s.device_id == DEVICE_RIGHT)
            .cloned()
            .collect();
        let mut ps: Vec<Option<Isometry3<f64>>> = tr
            .scene
            .samples
            .iter()
            .zip(&tr.scene.world_from_obj)
            .filter(|(s, _)| s.device_id == DEVICE_RIGHT)
            .map(|(_, &w)| Some(w))
            .collect();
        // Add a stationary left controller with 0.5 m/s^2 horizontal bias for the entire capture.
        let mut left_imu = Vec::new();
        for k in 0..=15_000u64 {
            left_imu.push(ImuSample {
                device_time_ns: 1_000_000_000 + k * 2_000_000,
                accel: p.gravity + Vector3::new(0.5, 0.0, -0.3),
                gyro: Vector3::zeros(),
            });
        }
        for k in 0..1_500u64 {
            let t = 1_000_000_000 + k * 20_000_000;
            samples.push(WandSample {
                device_id: DEVICE_LEFT,
                device_time_ns: t,
                host_ns: t,
                views: vec![],
            });
            ps.push(Some(Isometry3::identity()));
        }
        let mut imu = BTreeMap::new();
        imu.insert(DEVICE_RIGHT, tr.imu[&DEVICE_RIGHT].clone());
        imu.insert(DEVICE_LEFT, left_imu);
        let m = estimate(&samples, &ps, &imu, &MotionParams::default()).unwrap();
        assert!(
            m.gravity.angle(&p.gravity).to_degrees() < 0.05,
            "angle {:.3} deg",
            m.gravity.angle(&p.gravity).to_degrees()
        );
        assert!(m.spread_deg().unwrap() < 0.05, "{:?}", m.spread_deg());
        assert!(m.independent.iter().all(|(sub, _)| matches!(
            sub,
            Subset::FirstHalf(DEVICE_RIGHT) | Subset::SecondHalf(DEVICE_RIGHT)
        )));
        assert_eq!(m.devices.len(), 1);
        assert_eq!(m.devices[0].device, DEVICE_RIGHT);
        assert!(m.pooled_spread_deg().unwrap() < 0.05);
    }

    /// An uncorroborated second controller with tilted optical/IMU data must not pull the returned
    /// gravity vector away from the corroborated controller's independent halves.
    #[test]
    fn uncorroborated_second_controller_with_tilted_imu_cannot_corrupt_gravity() {
        let p = TrajectoryParams {
            duration_s: 30.0,
            gravity: Vector3::new(0.0, 9.80665, 0.0),
            ..Default::default()
        };
        let tr = synth::trajectory(&p);
        let mut samples: Vec<WandSample> = tr
            .scene
            .samples
            .iter()
            .filter(|s| s.device_id == DEVICE_RIGHT)
            .cloned()
            .collect();
        let mut ps: Vec<Option<Isometry3<f64>>> = tr
            .scene
            .samples
            .iter()
            .zip(&tr.scene.world_from_obj)
            .filter(|(s, _)| s.device_id == DEVICE_RIGHT)
            .map(|(_, &w)| Some(w))
            .collect();
        // Left controller rotates only around Y (single axis: rotation_spread == 0) while carrying
        // a 5-degree tilted gravity/accelerometer error that would pull an uncorroborated pooled
        // gravity solve far off true +Y.
        let tilted_g =
            UnitQuaternion::from_scaled_axis(Vector3::new(5f64.to_radians(), 0.0, 0.0)) * p.gravity;
        let omega_y = 0.8_f64;
        let mut left_imu = Vec::new();
        for k in 0..=15_000u64 {
            let t_s = k as f64 * 0.002;
            let q = UnitQuaternion::from_scaled_axis(Vector3::new(0.0, omega_y * t_s, 0.0));
            left_imu.push(ImuSample {
                device_time_ns: 1_000_000_000 + k * 2_000_000,
                accel: q.inverse() * tilted_g,
                gyro: Vector3::new(0.0, omega_y, 0.0),
            });
        }
        for k in 0..1_500u64 {
            let t_s = k as f64 * 0.02;
            let t = 1_000_000_000 + k * 20_000_000;
            samples.push(WandSample {
                device_id: DEVICE_LEFT,
                device_time_ns: t,
                host_ns: t,
                views: vec![],
            });
            ps.push(Some(Isometry3::from_parts(
                nalgebra::Translation3::identity(),
                UnitQuaternion::from_scaled_axis(Vector3::new(0.0, omega_y * t_s, 0.0)),
            )));
        }
        let mut imu = BTreeMap::new();
        imu.insert(DEVICE_RIGHT, tr.imu[&DEVICE_RIGHT].clone());
        imu.insert(DEVICE_LEFT, left_imu);
        let m = estimate(&samples, &ps, &imu, &MotionParams::default()).unwrap();
        let err_deg = m.gravity.angle(&p.gravity).to_degrees();
        assert!(err_deg < 0.05, "pooled gravity tilted by {err_deg:.3} deg");
        assert!(m.spread_deg().unwrap() < 0.05);
        assert!(m.pooled_spread_deg().unwrap() < 0.05);
        assert_eq!(m.devices.len(), 1);
        assert_eq!(m.devices[0].device, DEVICE_RIGHT);
    }
}
