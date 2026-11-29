// SPDX-License-Identifier: Apache-2.0

//! Optical-only overlap bridge for radio-silent CV1 Touch controllers.
//!
//! When two controllers of the same hand overlap on the same radio slot, the active
//! controller can experience radio silence (40 ms to 5 s) while cameras still observe its
//! IR LEDs. This module fits poses directly from raw camera blobs via `vision::fit_frame`
//! (with parked-controller LED foreign masking) without synthesizing IMU samples, without
//! mutating `Tracker`/`ESKF` internals, and without faking `received_host_ns`.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

use super::eskf::{Cov, Filter, Nominal, POS, ROT};
use super::vision::{self, Blob, Body, Camera, FitParams};

/// Minimum radio silence before the optical bridge may publish (40 ms).
pub const BRIDGE_QUIET_MIN_NS: u64 = 40_000_000;
/// Maximum radio silence for which the optical bridge may publish (10 s, matching `Hand`'s
/// radio-gap ride-through window).
pub const BRIDGE_QUIET_MAX_NS: u64 = 10_000_000_000;
/// Maximum age of an accepted optical observation before it expires (100 ms, matching SteamVR kStaleSampleNs).
pub const BRIDGE_MAX_AGE_NS: u64 = 100_000_000;

/// Parked-controller rejection radius (meters).
pub const PARKED_POS_M: f64 = 0.15;
/// Position-only parked-controller rejection radius for jumps/re-locks (meters, blocks ring aliases).
pub const PARKED_JUMP_POS_M: f64 = 0.22;
/// Parked-controller rejection angle (radians, 25 deg).
pub const PARKED_ROT_RAD: f64 = 25.0 * std::f64::consts::PI / 180.0;
/// Pixel radius around projected parked LEDs used to mask foreign blobs.
pub const PARKED_FOREIGN_MASK_PX: f64 = 12.0;

/// Base linear jump allowance (meters) before speed scaling.
pub const JUMP_BASE_POS_M: f64 = 0.05;
/// Maximum plausible linear speed without 2-camera corroboration (m/s).
pub const JUMP_MAX_LIN_SPEED_M_S: f64 = 4.0;
/// Hard single-camera linear step cap (meters); larger steps require 2-camera corroboration.
pub const JUMP_HARD_POS_M: f64 = 0.35;
/// Base angular jump allowance (radians, 10 deg) before speed scaling.
pub const JUMP_BASE_ROT_RAD: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Maximum plausible angular speed without 2-camera corroboration (rad/s).
pub const JUMP_MAX_ANG_SPEED_RAD_S: f64 = 20.0;
/// Hard single-camera angular step cap (radians, 60 deg); larger turns require 2-camera corroboration.
pub const JUMP_HARD_ROT_RAD: f64 = 60.0 * std::f64::consts::PI / 180.0;
/// Maximum reference age (seconds) for single-camera continuity without 2-camera corroboration.
pub const REFERENCE_MAX_DT_S: f64 = 0.25;

/// Time window for 2-camera corroboration of an implausible jump (30 ms).
pub const CORROBORATION_WINDOW_NS: u64 = 30_000_000;
/// Maximum translation disagreement between two corroborating cameras (meters).
pub const CORROBORATION_POS_M: f64 = 0.08;
/// Maximum rotation disagreement between two corroborating cameras (radians, 20 deg).
pub const CORROBORATION_ROT_RAD: f64 = 20.0 * std::f64::consts::PI / 180.0;

/// Exponential smoothing factor for damped velocity estimation.
pub const VEL_DAMP_ALPHA: f64 = 0.35;
/// Maximum clamped linear velocity for prior prediction (m/s).
pub const VEL_CLAMP_LIN_M_S: f64 = 3.0;
/// Maximum clamped angular velocity for prior prediction (rad/s).
pub const VEL_CLAMP_ANG_RAD_S: f64 = 15.0;

/// Result of attempting to ingest an optical observation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObserveOutcome {
    Accepted,
    CorroboratedJumpAccepted,
    PendingCorroboration,
    RejectedOverlapInactive,
    RejectedNotQuiet,
    RejectedUnanchored,
    RejectedStale,
    RejectedNonMonotonic,
    RejectedParked,
    RejectedFitFailed,
}

/// An optical pose candidate (either fitted from raw blobs or supplied for gating).
#[derive(Debug, Clone, Copy)]
pub struct OpticalCandidate {
    pub exposure_host_ns: u64,
    pub world_from_model: Isometry3<f64>,
    pub camera_id: usize,
    pub matched_leds: usize,
}

/// Active optical bridge pose ready for publication.
#[derive(Debug, Clone, Copy)]
pub struct BridgePose {
    pub exposure_host_ns: u64,
    pub world_from_model: Isometry3<f64>,
    pub camera_id: usize,
    pub matched_leds: usize,
    pub damped_lin_vel: Vector3<f64>,
    pub damped_ang_vel: Vector3<f64>,
}

#[derive(Debug, Clone, Copy)]
struct Anchor {
    host_ns: u64,
    pose: Isometry3<f64>,
}

#[derive(Debug, Clone, Copy)]
struct ReferenceState {
    host_ns: u64,
    pose: Isometry3<f64>,
    lin_vel: Vector3<f64>,
    ang_vel: Vector3<f64>,
}

/// Lock-free frame fitting plan prepared under the bridge mutex so `vision::fit_frame` runs
/// without blocking radio/heartbeat hand publication.
#[derive(Debug, Clone, Copy)]
pub struct FramePlan {
    reference: Option<ReferenceState>,
    exposure_host_ns: u64,
}

/// Per-hand optical-only overlap bridge state.
#[derive(Debug, Default)]
pub struct OverlapBridge {
    /// Timestamp of the last real radio report (host ns).
    last_radio_host_ns: u64,
    /// Last live tracked pose before radio quiet (seeded on every normal tracked publish).
    anchor: Option<Anchor>,
    /// Most recently accepted optical bridge pose.
    active: Option<BridgePose>,
    /// Pending implausible-jump candidate awaiting 2-camera corroboration within 30 ms.
    pending_jump: Option<OpticalCandidate>,
}

impl OverlapBridge {
    pub fn new() -> Self {
        Self::default()
    }

    /// Clears all bridge state (e.g. on body swap/release or when overlap ends).
    pub fn reset(&mut self) {
        self.last_radio_host_ns = 0;
        self.anchor = None;
        self.active = None;
        self.pending_jump = None;
    }

    /// Records the host timestamp of a real radio report without faking anything.
    /// Does not clear `active` — an untracked radio blip after a gap still relies on the live
    /// optical trajectory until `note_live_pose` confirms the tracker has re-acquired.
    pub fn note_radio_sample(&mut self, received_host_ns: u64) {
        if received_host_ns > self.last_radio_host_ns {
            self.last_radio_host_ns = received_host_ns;
        }
    }

    /// Clears only active bridge outputs while keeping the live anchor.
    pub fn clear_active(&mut self) {
        self.active = None;
        self.pending_jump = None;
    }

    /// Records a live tracked pose from the normal IMU+ESKF path.
    /// Repeated calls with the same or older `host_ns` (such as periodic refreshes of a cached
    /// radio sample during a 40–100 ms radio gap) are ignored so they do not discard an accepted
    /// optical bridge pose or pending jump corroboration.
    pub fn note_live_pose(&mut self, host_ns: u64, world_from_model: Isometry3<f64>) {
        if self.anchor.is_some_and(|prev| host_ns <= prev.host_ns) {
            return;
        }
        if self.last_radio_host_ns == 0 {
            self.last_radio_host_ns = host_ns;
        }
        self.anchor = Some(Anchor {
            host_ns,
            pose: world_from_model,
        });
        self.active = None;
        self.pending_jump = None;
    }

    /// Returns whether the radio quiet duration is within the active bridge window [40 ms, 10 s].
    pub fn in_quiet_window(last_radio_received_host_ns: u64, now_ns: u64) -> bool {
        if last_radio_received_host_ns == 0 {
            return false;
        }
        let quiet_ns = now_ns.saturating_sub(last_radio_received_host_ns);
        (BRIDGE_QUIET_MIN_NS..=BRIDGE_QUIET_MAX_NS).contains(&quiet_ns)
    }

    /// Whether the bridge should actively observe/publish: either radio is in the quiet window,
    /// or the tracker currently lacks a confirmed position during overlap (e.g. re-acquiring
    /// after an IMU gap) while radio silence has not exceeded `BRIDGE_QUIET_MAX_NS`.
    pub fn should_bridge(
        tracker_tracking: bool,
        last_radio_received_host_ns: u64,
        now_ns: u64,
    ) -> bool {
        if !tracker_tracking {
            return last_radio_received_host_ns == 0
                || now_ns.saturating_sub(last_radio_received_host_ns) <= BRIDGE_QUIET_MAX_NS;
        }
        Self::in_quiet_window(last_radio_received_host_ns, now_ns)
    }

    /// Returns true if `pose` is within `0.15 m` translation AND `25 deg` rotation of `parked`.
    pub fn is_parked_pose(pose: &Isometry3<f64>, parked: Option<Isometry3<f64>>) -> bool {
        parked.is_some_and(|p| {
            (p.translation.vector - pose.translation.vector).norm() <= PARKED_POS_M
                && p.rotation.angle_to(&pose.rotation) <= PARKED_ROT_RAD
        })
    }

    /// Returns true if `pose` is within `PARKED_JUMP_POS_M` of `parked` regardless of rotation
    /// (catches ring-aliased or nudged poses at the parked controller's physical location).
    pub fn near_parked_position(pose: &Isometry3<f64>, parked: Option<Isometry3<f64>>) -> bool {
        parked.is_some_and(|p| {
            (p.translation.vector - pose.translation.vector).norm() <= PARKED_JUMP_POS_M
        })
    }

    /// Prepares a lock-free fitting plan under the bridge mutex, or returns the rejection reason.
    pub fn prepare_frame(
        &mut self,
        overlap: bool,
        tracker_tracking: bool,
        exposure_host_ns: u64,
        has_engine_seed: bool,
        now_ns: u64,
    ) -> Result<FramePlan, ObserveOutcome> {
        if !overlap {
            self.clear_active();
            return Err(ObserveOutcome::RejectedOverlapInactive);
        }
        if !Self::should_bridge(tracker_tracking, self.last_radio_host_ns, now_ns) {
            return Err(ObserveOutcome::RejectedNotQuiet);
        }
        if let Some(active) = self.active {
            if now_ns.saturating_sub(active.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
                self.active = None;
            }
        }
        let reference = self.reference_state();
        if reference.is_none() && !has_engine_seed {
            return Err(ObserveOutcome::RejectedUnanchored);
        }
        if now_ns.saturating_sub(exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            return Err(ObserveOutcome::RejectedStale);
        }
        Ok(FramePlan {
            reference,
            exposure_host_ns,
        })
    }

    /// Fits a pose from raw camera blobs with parked-controller LED foreign masking, then
    /// applies all bridge gates (overlap, anchor, staleness, parked rejection, jump/corroboration).
    #[allow(clippy::too_many_arguments)]
    pub fn observe_frame(
        &mut self,
        overlap: bool,
        tracker_tracking: bool,
        cam: &Camera,
        camera_id: usize,
        body: &Body,
        blobs: &[Blob],
        hints: &[(usize, usize)],
        exposure_host_ns: u64,
        parked_pose: Option<Isometry3<f64>>,
        parked_body: Option<&Body>,
        engine_seed: Option<Isometry3<f64>>,
        now_ns: u64,
        fit_params: &FitParams,
    ) -> ObserveOutcome {
        let plan = match self.prepare_frame(
            overlap,
            tracker_tracking,
            exposure_host_ns,
            engine_seed.is_some(),
            now_ns,
        ) {
            Ok(plan) => plan,
            Err(reason) => return reason,
        };
        let Some(cand) = fit_optical_candidate(
            &plan,
            cam,
            camera_id,
            body,
            blobs,
            hints,
            parked_pose,
            parked_body,
            None,
            None,
            engine_seed,
            fit_params,
        ) else {
            return ObserveOutcome::RejectedFitFailed;
        };
        self.observe_candidate(overlap, tracker_tracking, cand, parked_pose, now_ns)
    }

    /// Evaluates an already-fitted optical candidate against all bridge gates.
    pub fn observe_candidate(
        &mut self,
        overlap: bool,
        tracker_tracking: bool,
        cand: OpticalCandidate,
        parked_pose: Option<Isometry3<f64>>,
        now_ns: u64,
    ) -> ObserveOutcome {
        if !overlap {
            self.clear_active();
            return ObserveOutcome::RejectedOverlapInactive;
        }
        if !Self::should_bridge(tracker_tracking, self.last_radio_host_ns, now_ns) {
            return ObserveOutcome::RejectedNotQuiet;
        }
        if now_ns.saturating_sub(cand.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            return ObserveOutcome::RejectedStale;
        }
        if let Some(active) = self.active {
            if cand.exposure_host_ns < active.exposure_host_ns {
                return ObserveOutcome::RejectedNonMonotonic;
            }
        }
        if Self::is_parked_pose(&cand.world_from_model, parked_pose) {
            return ObserveOutcome::RejectedParked;
        }

        let reference = self.reference_state();
        let (needs_corroboration, dt_s) = if let Some(r) = reference {
            let dt_s = cand.exposure_host_ns.saturating_sub(r.host_ns) as f64 * 1e-9;
            let dp = (cand.world_from_model.translation.vector - r.pose.translation.vector).norm();
            let dr = r.pose.rotation.angle_to(&cand.world_from_model.rotation);
            let max_dp = (JUMP_BASE_POS_M + JUMP_MAX_LIN_SPEED_M_S * dt_s).min(JUMP_HARD_POS_M);
            let max_dr =
                (JUMP_BASE_ROT_RAD + JUMP_MAX_ANG_SPEED_RAD_S * dt_s).min(JUMP_HARD_ROT_RAD);
            (
                dt_s > REFERENCE_MAX_DT_S || dp > max_dp || dr > max_dr,
                dt_s,
            )
        } else {
            (true, 0.0)
        };

        if needs_corroboration {
            // Never jump or cold-bootstrap onto the parked controller's location (even with an
            // aliased orientation) or teleport instantaneously across the room on a brief gap.
            if Self::near_parked_position(&cand.world_from_model, parked_pose) {
                return ObserveOutcome::RejectedParked;
            }
            if let Some(r) = reference {
                let dp =
                    (cand.world_from_model.translation.vector - r.pose.translation.vector).norm();
                let hard_dp = 0.45 + JUMP_MAX_LIN_SPEED_M_S * dt_s;
                if dt_s < 0.5 && dp > hard_dp {
                    return ObserveOutcome::PendingCorroboration;
                }
            }
            if let Some(pending) = self.pending_jump {
                let time_ok = cand.exposure_host_ns.abs_diff(pending.exposure_host_ns)
                    <= CORROBORATION_WINDOW_NS;
                let diff_cam = pending.camera_id != cand.camera_id;
                let pos_ok = (cand.world_from_model.translation.vector
                    - pending.world_from_model.translation.vector)
                    .norm()
                    <= CORROBORATION_POS_M;
                let rot_ok = cand
                    .world_from_model
                    .rotation
                    .angle_to(&pending.world_from_model.rotation)
                    <= CORROBORATION_ROT_RAD;

                if time_ok && diff_cam && pos_ok && rot_ok {
                    self.pending_jump = None;
                    self.active = Some(BridgePose {
                        exposure_host_ns: cand.exposure_host_ns,
                        world_from_model: cand.world_from_model,
                        camera_id: cand.camera_id,
                        matched_leds: cand.matched_leds,
                        damped_lin_vel: Vector3::zeros(),
                        damped_ang_vel: Vector3::zeros(),
                    });
                    return ObserveOutcome::CorroboratedJumpAccepted;
                }
            }
            self.pending_jump = Some(cand);
            return ObserveOutcome::PendingCorroboration;
        }

        let reference = reference.expect("corroboration branch handles None");
        self.pending_jump = None;
        let (damped_lin_vel, damped_ang_vel) = update_damped_velocity(
            &reference.pose,
            &cand.world_from_model,
            dt_s,
            &reference.lin_vel,
            &reference.ang_vel,
        );
        self.active = Some(BridgePose {
            exposure_host_ns: cand.exposure_host_ns,
            world_from_model: cand.world_from_model,
            camera_id: cand.camera_id,
            matched_leds: cand.matched_leds,
            damped_lin_vel,
            damped_ang_vel,
        });
        ObserveOutcome::Accepted
    }

    /// Returns the current bridge pose if overlap is active, the bridge is needed (tracker
    /// unacquired or radio quiet in [40 ms, 10 s]), and the accepted pose is <= 100 ms old.
    pub fn current(
        &mut self,
        overlap: bool,
        tracker_tracking: bool,
        last_radio_received_host_ns: u64,
        now_ns: u64,
    ) -> Option<BridgePose> {
        if !overlap {
            self.clear_active();
            return None;
        }
        if !Self::should_bridge(tracker_tracking, last_radio_received_host_ns, now_ns) {
            return None;
        }
        let active = self.active?;
        if now_ns.saturating_sub(active.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            self.active = None;
            return None;
        }
        Some(active)
    }

    fn reference_state(&self) -> Option<ReferenceState> {
        if let Some(active) = self.active {
            Some(ReferenceState {
                host_ns: active.exposure_host_ns,
                pose: active.world_from_model,
                lin_vel: active.damped_lin_vel,
                ang_vel: active.damped_ang_vel,
            })
        } else {
            let anchor = self.anchor?;
            Some(ReferenceState {
                host_ns: anchor.host_ns,
                pose: anchor.pose,
                lin_vel: Vector3::zeros(),
                ang_vel: Vector3::zeros(),
            })
        }
    }
}

/// Runs `vision::fit_frame` lock-free from a prepared `FramePlan`, masking out parked LEDs.
#[allow(clippy::too_many_arguments)]
pub fn fit_optical_candidate(
    plan: &FramePlan,
    cam: &Camera,
    camera_id: usize,
    body: &Body,
    blobs: &[Blob],
    hints: &[(usize, usize)],
    parked_pose: Option<Isometry3<f64>>,
    parked_body: Option<&Body>,
    other_hand_pose: Option<Isometry3<f64>>,
    other_hand_body: Option<&Body>,
    engine_seed: Option<Isometry3<f64>>,
    fit_params: &FitParams,
) -> Option<OpticalCandidate> {
    let (masked_blobs, masked_hints) =
        mask_parked_blobs(cam, blobs, hints, parked_pose, parked_body.unwrap_or(body));
    let (masked_blobs, masked_hints) =
        if let (Some(op), Some(ob)) = (other_hand_pose, other_hand_body) {
            mask_parked_blobs(cam, &masked_blobs, &masked_hints, Some(op), ob)
        } else {
            (masked_blobs, masked_hints)
        };
    if masked_blobs.len() < fit_params.min_leds {
        return None;
    }

    let from_ref = plan.reference.and_then(|reference| {
        let dt_s = plan
            .exposure_host_ns
            .saturating_sub(reference.host_ns)
            .min(BRIDGE_MAX_AGE_NS) as f64
            * 1e-9;
        let predicted = predict_pose(
            &reference.pose,
            &reference.lin_vel,
            &reference.ang_vel,
            dt_s,
        );
        let prior = make_optical_prior(body, &predicted, &reference.lin_vel, dt_s);
        vision::fit_frame(cam, body, &prior, &masked_blobs, &masked_hints, fit_params).ok()
    });

    let fit = from_ref.or_else(|| {
        let seed = engine_seed?;
        if OverlapBridge::near_parked_position(&seed, parked_pose) {
            return None;
        }
        let seed_prior = make_optical_prior(body, &seed, &Vector3::zeros(), 0.02);
        vision::fit_frame(
            cam,
            body,
            &seed_prior,
            &masked_blobs,
            &masked_hints,
            fit_params,
        )
        .ok()
    })?;

    Some(OpticalCandidate {
        exposure_host_ns: plan.exposure_host_ns,
        world_from_model: body.world_from_model(&fit.updated.filter.x),
        camera_id,
        matched_leds: fit.pairs.len(),
    })
}

/// Masks out blobs within `PARKED_FOREIGN_MASK_PX` of any visible projected LED of the parked
/// controller, remapping hint indices accordingly.
pub fn mask_parked_blobs(
    cam: &Camera,
    blobs: &[Blob],
    hints: &[(usize, usize)],
    parked_pose: Option<Isometry3<f64>>,
    parked_body: &Body,
) -> (Vec<Blob>, Vec<(usize, usize)>) {
    let Some(p_pose) = parked_pose else {
        return (blobs.to_vec(), hints.to_vec());
    };
    let x = nominal_from_pose(parked_body, &p_pose, &Vector3::zeros());
    let mut parked_uvs = Vec::new();
    for i in 0..parked_body.leds.len() {
        if let Some(proj) = vision::project(cam, parked_body, &x, i) {
            if proj.facing > 0.0 {
                parked_uvs.push(proj.uv);
            }
        }
    }
    if parked_uvs.is_empty() {
        return (blobs.to_vec(), hints.to_vec());
    }

    let mask_r2 = PARKED_FOREIGN_MASK_PX * PARKED_FOREIGN_MASK_PX;
    let mut remap = vec![None; blobs.len()];
    let mut kept = Vec::with_capacity(blobs.len());
    for (idx, b) in blobs.iter().enumerate() {
        let near_parked = parked_uvs
            .iter()
            .any(|uv| (b.xy - uv).norm_squared() <= mask_r2);
        if !near_parked {
            remap[idx] = Some(kept.len());
            kept.push(*b);
        }
    }
    let kept_hints = hints
        .iter()
        .filter_map(|&(led, b_idx)| {
            remap
                .get(b_idx)
                .and_then(|&new_idx| new_idx.map(|j| (led, j)))
        })
        .collect();
    (kept, kept_hints)
}

fn nominal_from_pose(body: &Body, world_from_model: &Isometry3<f64>, v: &Vector3<f64>) -> Nominal {
    let q = world_from_model.rotation;
    let p = world_from_model.translation.vector + q * body.imu_pos;
    Nominal {
        q,
        p,
        v: *v,
        bg: Vector3::zeros(),
        ba: Vector3::zeros(),
    }
}

fn predict_pose(
    pose: &Isometry3<f64>,
    lin_vel: &Vector3<f64>,
    ang_vel: &Vector3<f64>,
    dt_s: f64,
) -> Isometry3<f64> {
    if dt_s <= 0.0 {
        return *pose;
    }
    let pos = pose.translation.vector + lin_vel * dt_s;
    let dq = UnitQuaternion::from_scaled_axis(ang_vel * dt_s);
    Isometry3::from_parts(Translation3::from(pos), dq * pose.rotation)
}

fn make_optical_prior(
    body: &Body,
    world_from_model: &Isometry3<f64>,
    lin_vel: &Vector3<f64>,
    dt_s: f64,
) -> Filter {
    let mut cov = Cov::identity() * 1e-4;
    let rot_sigma = (0.10 + 4.0 * dt_s).min(0.60);
    let pos_sigma = (0.03 + 1.5 * dt_s).min(0.25);
    for i in 0..3 {
        cov[(ROT + i, ROT + i)] = rot_sigma * rot_sigma;
        cov[(POS + i, POS + i)] = pos_sigma * pos_sigma;
    }
    Filter {
        x: nominal_from_pose(body, world_from_model, lin_vel),
        cov,
    }
}

fn clamp_vec(v: Vector3<f64>, max_norm: f64) -> Vector3<f64> {
    let n = v.norm();
    if n > max_norm && n > 0.0 {
        v * (max_norm / n)
    } else {
        v
    }
}

fn update_damped_velocity(
    prev_pose: &Isometry3<f64>,
    next_pose: &Isometry3<f64>,
    dt_s: f64,
    prev_lin_vel: &Vector3<f64>,
    prev_ang_vel: &Vector3<f64>,
) -> (Vector3<f64>, Vector3<f64>) {
    if dt_s < 1e-4 {
        return (
            clamp_vec(*prev_lin_vel, VEL_CLAMP_LIN_M_S),
            clamp_vec(*prev_ang_vel, VEL_CLAMP_ANG_RAD_S),
        );
    }
    let raw_lin = (next_pose.translation.vector - prev_pose.translation.vector) / dt_s;
    let raw_ang = (next_pose.rotation * prev_pose.rotation.inverse()).scaled_axis() / dt_s;
    let lin = prev_lin_vel * (1.0 - VEL_DAMP_ALPHA) + raw_lin * VEL_DAMP_ALPHA;
    let ang = prev_ang_vel * (1.0 - VEL_DAMP_ALPHA) + raw_ang * VEL_DAMP_ALPHA;
    (
        clamp_vec(lin, VEL_CLAMP_LIN_M_S),
        clamp_vec(ang, VEL_CLAMP_ANG_RAD_S),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::camera::CameraModel;
    use crate::calib::capture::Led;

    fn test_camera() -> Camera {
        Camera {
            model: CameraModel {
                width: 1280,
                height: 960,
                fx: 720.0,
                fy: 720.0,
                cx: 640.0,
                cy: 480.0,
                k: [0.0; 4],
            },
            world_from_cam: Isometry3::translation(0.0, 0.0, 0.0),
        }
    }

    fn test_body() -> Body {
        let mut leds = Vec::new();
        for i in 0..12 {
            let a = (i as f64) * std::f64::consts::TAU / 12.0;
            let z = if i % 2 == 0 { 0.015 } else { -0.015 };
            leds.push(Led {
                pos: Vector3::new(0.05 * a.cos(), 0.05 * a.sin(), z),
                dir: Vector3::new(0.0, 0.0, -1.0),
            });
        }
        Body {
            leds,
            imu_pos: Vector3::zeros(),
        }
    }

    fn render_blobs(cam: &Camera, body: &Body, pose: &Isometry3<f64>) -> Vec<Blob> {
        let x = nominal_from_pose(body, pose, &Vector3::zeros());
        (0..body.leds.len())
            .filter_map(|i| {
                let p = vision::project(cam, body, &x, i)?;
                (p.facing > 0.0).then_some(Blob {
                    xy: p.uv,
                    led_id: -1,
                })
            })
            .collect()
    }

    #[test]
    fn inert_without_overlap() {
        let mut bridge = OverlapBridge::new();
        let p0 = Isometry3::translation(0.0, 0.0, 1.0);
        bridge.note_live_pose(1_000_000_000, p0);
        let cand = OpticalCandidate {
            exposure_host_ns: 1_050_000_000,
            world_from_model: Isometry3::translation(0.01, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(false, false, cand, None, 1_060_000_000),
            ObserveOutcome::RejectedOverlapInactive
        );
        assert!(bridge
            .current(false, false, 1_000_000_000, 1_060_000_000)
            .is_none());
    }

    #[test]
    fn quiet_window_and_expiry_bounds() {
        let mut bridge = OverlapBridge::new();
        let t0 = 10_000_000_000u64;
        let p0 = Isometry3::translation(0.0, 0.0, 1.0);
        bridge.note_live_pose(t0, p0);

        let cand = OpticalCandidate {
            exposure_host_ns: t0 + 35_000_000,
            world_from_model: Isometry3::translation(0.01, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, cand, None, t0 + 40_000_000),
            ObserveOutcome::Accepted
        );
        // Below 40 ms quiet while tracker is tracking -> None
        assert!(bridge.current(true, true, t0, t0 + 39_999_999).is_none());
        // Below 40 ms quiet while tracker is unacquired -> Some
        assert!(bridge.current(true, false, t0, t0 + 39_999_999).is_some());
        // At 40 ms quiet -> Some
        assert!(bridge.current(true, true, t0, t0 + 40_000_000).is_some());
        // At 100 ms age -> Some
        assert!(bridge
            .current(true, true, t0, t0 + 35_000_000 + 100_000_000)
            .is_some());
        // At 100 ms + 1 ns age -> expired
        assert!(bridge
            .current(true, true, t0, t0 + 35_000_000 + 100_000_001)
            .is_none());

        // Above 10 s quiet -> None even with fresh optical frame
        let fresh = OpticalCandidate {
            exposure_host_ns: t0 + BRIDGE_QUIET_MAX_NS,
            world_from_model: Isometry3::translation(0.02, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, fresh, None, t0 + BRIDGE_QUIET_MAX_NS),
            ObserveOutcome::PendingCorroboration
        );
        let fresh_cam1 = OpticalCandidate {
            camera_id: 1,
            ..fresh
        };
        assert_eq!(
            bridge.observe_candidate(true, true, fresh_cam1, None, t0 + BRIDGE_QUIET_MAX_NS),
            ObserveOutcome::CorroboratedJumpAccepted
        );
        assert!(bridge
            .current(true, true, t0, t0 + BRIDGE_QUIET_MAX_NS)
            .is_some());
        assert!(bridge
            .current(true, true, t0, t0 + BRIDGE_QUIET_MAX_NS + 1)
            .is_none());
    }

    #[test]
    fn stale_reference_requires_two_camera_corroboration() {
        let mut bridge = OverlapBridge::new();
        let t0 = 8_000_000_000u64;
        bridge.note_live_pose(t0, Isometry3::translation(0.0, 0.0, 1.0));

        // Reference is 600 ms old (> REFERENCE_MAX_DT_S), so even a small pose change needs 2 cameras.
        let c0 = OpticalCandidate {
            exposure_host_ns: t0 + 600_000_000,
            world_from_model: Isometry3::translation(0.05, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, false, c0, None, t0 + 610_000_000),
            ObserveOutcome::PendingCorroboration
        );
        let c1 = OpticalCandidate {
            exposure_host_ns: t0 + 610_000_000,
            world_from_model: Isometry3::translation(0.06, 0.0, 1.0),
            camera_id: 1,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, false, c1, None, t0 + 615_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );
    }

    #[test]
    fn parked_pose_rejection_exact_thresholds() {
        let parked = Isometry3::translation(0.0, 0.0, 1.0);
        let inside = Isometry3::from_parts(
            Translation3::new(0.149, 0.0, 1.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 24.9_f64.to_radians()),
        );
        assert!(OverlapBridge::is_parked_pose(&inside, Some(parked)));

        let outside_pos = Isometry3::translation(0.151, 0.0, 1.0);
        assert!(!OverlapBridge::is_parked_pose(&outside_pos, Some(parked)));

        let outside_rot = Isometry3::from_parts(
            Translation3::new(0.0, 0.0, 1.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 25.1_f64.to_radians()),
        );
        assert!(!OverlapBridge::is_parked_pose(&outside_rot, Some(parked)));
    }

    #[test]
    fn jump_rejected_unless_two_camera_corroboration_within_30ms() {
        let mut bridge = OverlapBridge::new();
        let t0 = 1_000_000_000u64;
        bridge.note_live_pose(t0, Isometry3::translation(0.0, 0.0, 1.0));

        // 0.50 m jump in 40 ms -> 12.5 m/s > 4 m/s
        let jump_cam0 = OpticalCandidate {
            exposure_host_ns: t0 + 40_000_000,
            world_from_model: Isometry3::translation(0.50, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam0, None, t0 + 45_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Same camera cannot corroborate itself
        let jump_cam0_again = OpticalCandidate {
            exposure_host_ns: t0 + 50_000_000,
            world_from_model: Isometry3::translation(0.50, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam0_again, None, t0 + 55_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Different camera within 30 ms corroborates
        let jump_cam1 = OpticalCandidate {
            exposure_host_ns: t0 + 70_000_000,
            world_from_model: Isometry3::translation(0.51, 0.0, 1.0),
            camera_id: 1,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam1, None, t0 + 75_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );
        let pose = bridge.current(true, true, t0, t0 + 80_000_000).unwrap();
        assert!((pose.world_from_model.translation.x - 0.51).abs() < 1e-9);
        assert_eq!(pose.damped_lin_vel, Vector3::zeros());
    }

    #[test]
    fn raw_blob_fit_masks_parked_leds() {
        let cam = test_camera();
        let body = test_body();
        let parked = Isometry3::translation(-0.25, 0.0, 1.0);
        let active_prev = Isometry3::translation(0.20, 0.0, 1.0);
        let active_next = Isometry3::translation(0.22, 0.01, 1.0);

        let mut blobs = render_blobs(&cam, &body, &parked);
        blobs.extend(render_blobs(&cam, &body, &active_next));

        let mut bridge = OverlapBridge::new();
        let t0 = 2_000_000_000u64;
        bridge.note_live_pose(t0, active_prev);

        let outcome = bridge.observe_frame(
            true,
            true,
            &cam,
            0,
            &body,
            &blobs,
            &[],
            t0 + 40_000_000,
            Some(parked),
            Some(&body),
            None,
            t0 + 45_000_000,
            &FitParams::default(),
        );
        assert_eq!(outcome, ObserveOutcome::Accepted);
        let fitted = bridge.current(true, true, t0, t0 + 45_000_000).unwrap();
        let err =
            (fitted.world_from_model.translation.vector - active_next.translation.vector).norm();
        assert!(err < 0.005, "expected fit near active_next, got err={err}");
        assert!(fitted.damped_lin_vel.norm() <= VEL_CLAMP_LIN_M_S);
    }

    #[test]
    fn damped_velocity_clamps_to_bounds() {
        let p0 = Isometry3::translation(0.0, 0.0, 1.0);
        let p1 = Isometry3::translation(0.10, 0.0, 1.0);
        let (v, w) = update_damped_velocity(
            &p0,
            &p1,
            0.005,
            &Vector3::new(3.0, 0.0, 0.0),
            &Vector3::new(0.0, 0.0, 15.0),
        );
        assert!(v.norm() <= VEL_CLAMP_LIN_M_S + 1e-9);
        assert!(w.norm() <= VEL_CLAMP_ANG_RAD_S + 1e-9);
    }

    #[test]
    fn live_pose_clears_active_while_untracked_radio_blip_bridges() {
        let mut bridge = OverlapBridge::new();
        let t0 = 5_000_000_000u64;
        bridge.note_live_pose(t0, Isometry3::translation(0.0, 0.0, 1.0));
        let cand = OpticalCandidate {
            exposure_host_ns: t0 + 45_000_000,
            world_from_model: Isometry3::translation(0.01, 0.0, 1.0),
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, false, cand, None, t0 + 50_000_000),
            ObserveOutcome::Accepted
        );
        assert!(bridge.current(true, false, t0, t0 + 55_000_000).is_some());

        // Untracked radio blip at t0 + 60 ms keeps fresh (<100 ms) active bridge alive while tracker re-acquires
        let t_blip = t0 + 60_000_000;
        bridge.note_radio_sample(t_blip);
        assert!(bridge
            .current(true, false, t_blip, t_blip + 5_000_000)
            .is_some());
        // Once tracker confirms a live pose, active bridge state is cleared cleanly
        bridge.note_live_pose(t_blip + 10_000_000, Isometry3::translation(0.01, 0.0, 1.0));
        assert!(bridge
            .current(true, true, t_blip + 10_000_000, t_blip + 15_000_000)
            .is_none());
        // And never resurfaces even after 45 ms quiet without a new optical frame
        assert!(bridge
            .current(true, true, t_blip + 10_000_000, t_blip + 55_000_000)
            .is_none());
    }

    #[test]
    fn jump_to_parked_position_with_aliased_rotation_is_rejected() {
        let mut bridge = OverlapBridge::new();
        let t0 = 6_000_000_000u64;
        let parked = Isometry3::translation(-0.40, 0.0, 1.0);
        bridge.note_live_pose(t0, Isometry3::translation(0.40, 0.0, 1.0));

        // 180-deg aliased pose at parked position passes is_parked_pose (rot > 25 deg),
        // but must still be rejected on a jump/re-lock.
        let aliased_parked = Isometry3::from_parts(
            Translation3::new(-0.40, 0.01, 1.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::PI),
        );
        assert!(!OverlapBridge::is_parked_pose(
            &aliased_parked,
            Some(parked)
        ));
        assert!(OverlapBridge::near_parked_position(
            &aliased_parked,
            Some(parked)
        ));
        let cand = OpticalCandidate {
            exposure_host_ns: t0 + 45_000_000,
            world_from_model: aliased_parked,
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, false, cand, Some(parked), t0 + 50_000_000),
            ObserveOutcome::RejectedParked
        );
    }

    #[test]
    fn lock_free_fit_masks_other_hand_blobs() {
        let cam = test_camera();
        let body = test_body();
        let other_hand = Isometry3::translation(-0.20, 0.0, 1.0);
        let active_prev = Isometry3::translation(0.20, 0.0, 1.0);
        let active_next = Isometry3::translation(0.21, 0.01, 1.0);

        let mut blobs = render_blobs(&cam, &body, &other_hand);
        blobs.extend(render_blobs(&cam, &body, &active_next));

        let mut bridge = OverlapBridge::new();
        let t0 = 7_000_000_000u64;
        bridge.note_live_pose(t0, active_prev);

        let plan = bridge
            .prepare_frame(true, false, t0 + 40_000_000, false, t0 + 45_000_000)
            .expect("plan");
        let cand = fit_optical_candidate(
            &plan,
            &cam,
            0,
            &body,
            &blobs,
            &[],
            None,
            None,
            Some(other_hand),
            Some(&body),
            None,
            &FitParams::default(),
        )
        .expect("fitted");
        let err =
            (cand.world_from_model.translation.vector - active_next.translation.vector).norm();
        assert!(err < 0.005, "expected active fit, got err={err}");
    }

    #[test]
    fn repeated_live_pose_timestamp_preserves_active_bridge_and_pending_jump() {
        let mut bridge = OverlapBridge::new();
        let t0 = 8_000_000_000u64;
        let p0 = Isometry3::translation(0.0, 0.0, 1.0);
        bridge.note_radio_sample(t0);
        bridge.note_live_pose(t0, p0);

        // During a 60 ms radio gap, a continuous optical observation is accepted.
        let p1 = Isometry3::translation(0.02, 0.01, 1.0);
        let cand1 = OpticalCandidate {
            exposure_host_ns: t0 + 55_000_000,
            world_from_model: p1,
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, cand1, None, t0 + 60_000_000),
            ObserveOutcome::Accepted
        );

        // Refreshing the cached radio sample passes the same live pose timestamp again.
        bridge.note_live_pose(t0, p0);
        let active = bridge
            .current(true, true, t0, t0 + 60_000_000)
            .expect("repeated live pose timestamp must preserve accepted bridge pose");
        assert!((active.world_from_model.translation.vector - p1.translation.vector).norm() < 1e-9);

        // A pending jump candidate awaiting second-camera corroboration is also preserved.
        let jump_pose = Isometry3::translation(0.40, 0.0, 1.0);
        let jump0 = OpticalCandidate {
            exposure_host_ns: t0 + 70_000_000,
            world_from_model: jump_pose,
            camera_id: 0,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, jump0, None, t0 + 75_000_000),
            ObserveOutcome::PendingCorroboration
        );
        bridge.note_live_pose(t0, p0);
        let jump1 = OpticalCandidate {
            exposure_host_ns: t0 + 75_000_000,
            world_from_model: jump_pose,
            camera_id: 1,
            matched_leds: 8,
        };
        assert_eq!(
            bridge.observe_candidate(true, true, jump1, None, t0 + 80_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );

        // A genuinely newer live tracked pose clears the active bridge state.
        let t_new = t0 + 90_000_000;
        bridge.note_radio_sample(t_new);
        bridge.note_live_pose(t_new, Isometry3::translation(0.41, 0.0, 1.0));
        assert!(
            bridge
                .current(true, false, t_new, t_new + 5_000_000)
                .is_none(),
            "newer live tracked pose must clear active optical bridge pose"
        );
    }
}
