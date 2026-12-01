// SPDX-License-Identifier: Apache-2.0

//! Optical-only overlap bridge for radio-silent CV1 Touch controllers.
//!
//! When two controllers of the same hand overlap on the same radio slot, the active
//! controller can experience radio silence (40 ms to 5 s) while cameras still observe its
//! IR LEDs. This module fits poses directly from raw camera blobs via `vision::fit_frame`
//! (with parked-controller LED foreign masking) without synthesizing IMU samples, without
//! mutating `Tracker`/`ESKF` internals, and without faking `received_host_ns`.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

use super::eskf::UpdateParams;
use super::eskf::{Cov, Filter, Nominal, POS, ROT};
use super::vision::{self, Blob, Body, Camera, FitParams};

/// Minimum radio silence before the optical bridge may publish (40 ms).
pub const BRIDGE_QUIET_MIN_NS: u64 = 40_000_000;
/// Maximum radio silence for which the optical bridge may publish (10 s, matching `Hand`'s
/// radio-gap ride-through window).
pub const BRIDGE_QUIET_MAX_NS: u64 = 10_000_000_000;
/// Maximum age of an accepted optical observation before it expires (100 ms, matching SteamVR kStaleSampleNs).
pub const BRIDGE_MAX_AGE_NS: u64 = 100_000_000;
/// Maximum age of an active optical bridge lock for suppressing OpenHMD's blocking brute-force
/// correspondence search during overlap (70 ms). Tolerates two consecutive missed 52 Hz frames
/// across all cameras without false long-analysis stalls while waking full search 30 ms before
/// `BRIDGE_MAX_AGE_NS` expiry if the bridge genuinely loses sight of the controller.
pub const BRIDGE_LOCK_SKIP_MAX_AGE_NS: u64 = 70_000_000;
/// Gentle Ornstein-Uhlenbeck velocity decay time constants (seconds) for published optical bridge
/// velocities (`v_eff = v * tau/dt * (1 - exp(-dt/tau))`). Preserves >90% of linear/angular
/// prediction at normal 20 ms latency while smoothly curbing 60–95 ms angular overshoots without
/// braking real arm swings.
const PUB_LIN_TAU_S: f64 = 0.200;
const PUB_ANG_TAU_S: f64 = 0.100;
/// Maximum wait for a second camera to fuse into a new exposure before publishing a single-camera
/// bridge pose (5 ms). Multi-camera exposures (2+ sensors) publish immediately.
pub const BRIDGE_SINGLE_CAM_COALESCE_NS: u64 = 5_000_000;
/// Number of pending jump-corroboration slots retained so stray detections from one camera
/// (e.g. a parked/aliased view) cannot clobber another camera's valid pending jump.
const PENDING_JUMP_SLOTS: usize = 8;

/// Parked-controller rejection radius (meters).
pub const PARKED_POS_M: f64 = 0.15;
/// Position-only parked-controller rejection radius for jumps/re-locks (meters, blocks ring aliases).
pub const PARKED_JUMP_POS_M: f64 = 0.22;
/// Parked-controller rejection angle (radians, 25 deg).
pub const PARKED_ROT_RAD: f64 = 25.0 * std::f64::consts::PI / 180.0;
/// Pixel radius around projected parked LEDs used to mask foreign blobs.
pub const PARKED_FOREIGN_MASK_PX: f64 = 12.0;
/// Minimum physical separation from the other hand's tracked pose (meters).
pub const OTHER_HAND_POS_M: f64 = 0.06;
/// Maximum disagreement between OpenHMD's engine seed and our predicted pose before ignoring
/// OpenHMD's blob hints during trajectory fitting.
pub const HINT_MAX_POS_M: f64 = 0.12;
pub const HINT_MAX_ROT_RAD: f64 = 25.0 * std::f64::consts::PI / 180.0;
/// Tighter single-camera acceptance bounds for fallback fits seeded by OpenHMD when trajectory
/// prediction failed to fit.
pub const SEED_MAX_POS_M: f64 = 0.06;
pub const SEED_MAX_ROT_RAD: f64 = 20.0 * std::f64::consts::PI / 180.0;
/// Small inter-camera calibration floor added to covariance when fusing another camera at the
/// exact same exposure (meters, radians).
const SAME_EXPOSURE_POS_FLOOR_M: f64 = 0.002;
const SAME_EXPOSURE_ROT_FLOOR_RAD: f64 = 0.01;

/// Base linear jump allowance (meters) before speed scaling.
pub const JUMP_BASE_POS_M: f64 = 0.05;
/// Maximum plausible linear speed without 2-camera corroboration (m/s).
pub const JUMP_MAX_LIN_SPEED_M_S: f64 = 4.0;
/// Hard single-camera linear step cap (meters); larger steps require 2-camera corroboration.
pub const JUMP_HARD_POS_M: f64 = 0.22;
/// Base angular jump allowance (radians, 10 deg) before speed scaling.
pub const JUMP_BASE_ROT_RAD: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Maximum plausible angular speed without 2-camera corroboration (rad/s).
pub const JUMP_MAX_ANG_SPEED_RAD_S: f64 = 20.0;
/// Hard single-camera angular step cap (radians, 45 deg); larger turns require 2-camera corroboration.
pub const JUMP_HARD_ROT_RAD: f64 = 45.0 * std::f64::consts::PI / 180.0;
/// Innovation bounds relative to the velocity-predicted pose when velocity is grounded.
const PRED_BASE_POS_M: f64 = 0.045;
const PRED_MAX_ACCEL_ERR_M_S: f64 = 2.2;
const PRED_HARD_POS_M: f64 = 0.14;
const PRED_BASE_ROT_RAD: f64 = 12.0 * std::f64::consts::PI / 180.0;
const PRED_MAX_ANG_ERR_RAD_S: f64 = 14.0;
const PRED_HARD_ROT_RAD: f64 = 32.0 * std::f64::consts::PI / 180.0;
/// Same-exposure rotation guard when a weak partial view (< 8 LEDs) refines a dense (>= 8 LEDs)
/// first-camera fit: allows full MAP stereo depth triangulation while blocking large orientation pulls.
const SAME_EXP_STRONG_LEDS: usize = 8;
const SAME_EXP_WEAK_PULL_ROT_RAD: f64 = 25.0 * std::f64::consts::PI / 180.0;
/// Minimum rotation angle considered an in-place ring-alias flip when a fresh track is active.
const ALIAS_FLIP_ROT_RAD: f64 = 75.0 * std::f64::consts::PI / 180.0;
const ALIAS_FLIP_POS_M: f64 = 0.15;
const ALIAS_FLIP_GUARD_S: f64 = 0.08;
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
/// Minimum inter-exposure separation (seconds) required before finite-differencing poses for
/// velocity estimation; shorter intervals amplify millimetre pose noise into clamped spikes.
const VEL_MIN_DT_S: f64 = 0.010;
/// Maximum clamped linear velocity for prior prediction (m/s).
pub const VEL_CLAMP_LIN_M_S: f64 = 3.0;
/// Maximum clamped angular velocity for prior prediction (rad/s).
pub const VEL_CLAMP_ANG_RAD_S: f64 = 15.0;

/// Default optical-only fit parameters for the overlap bridge: require at least 4 LEDs to avoid
/// single-camera P3P flips without an IMU prior, and use a 1.0 px measurement sigma so multi-camera
/// sequential fusion absorbs millimetre-scale inter-camera calibration residuals cleanly.
pub fn bridge_fit_params() -> FitParams {
    FitParams {
        min_leds: 4,
        update: UpdateParams {
            sigma_px: 1.0,
            ..UpdateParams::default()
        },
        ..FitParams::default()
    }
}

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
    RejectedOtherHand,
    RejectedFitFailed,
}

/// An optical pose candidate (either fitted from raw blobs or supplied for gating).
#[derive(Debug, Clone, Copy)]
pub struct OpticalCandidate {
    pub exposure_host_ns: u64,
    pub world_from_model: Isometry3<f64>,
    pub camera_id: usize,
    pub matched_leds: usize,
    /// Posterior ESKF filter from `vision::fit_frame` (carries the anisotropic 6x6 pose covariance
    /// for sequential multi-camera fusion).
    pub posterior: Option<Filter>,
    /// Active bridge revision this candidate was MAP-fused onto at the same exposure.
    pub fused_revision: Option<u64>,
    /// True when the candidate came from an OpenHMD `engine_seed` fallback after trajectory
    /// prediction failed to fit.
    pub from_engine_seed: bool,
}

impl OpticalCandidate {
    /// Constructs a standalone optical candidate without an attached posterior filter.
    pub fn from_pose(
        exposure_host_ns: u64,
        world_from_model: Isometry3<f64>,
        camera_id: usize,
        matched_leds: usize,
    ) -> Self {
        Self {
            exposure_host_ns,
            world_from_model,
            camera_id,
            matched_leds,
            posterior: None,
            fused_revision: None,
            from_engine_seed: false,
        }
    }
}

/// Active optical bridge pose ready for publication.
#[derive(Debug, Clone, Copy)]
pub struct BridgePose {
    pub exposure_host_ns: u64,
    pub world_from_model: Isometry3<f64>,
    pub camera_id: usize,
    pub matched_leds: usize,
    /// Number of distinct cameras fused into `exposure_host_ns` (1 for single-camera, 2+ stereo).
    pub camera_count: u8,
    pub damped_lin_vel: Vector3<f64>,
    pub damped_ang_vel: Vector3<f64>,
    /// Whether `damped_lin_vel` / `damped_ang_vel` are grounded by consecutive observations or a
    /// live anchor (false immediately after a cold corroborated jump).
    pub has_velocity: bool,
    pub pos_stddev: Vector3<f64>,
    pub rot_stddev: Vector3<f64>,
}

impl BridgePose {
    /// Effective (linear, world-angular) velocities to publish at `now_ns`.
    /// Applies gentle Ornstein-Uhlenbeck attenuation (`tau/age * (1 - exp(-age/tau))`) so normal
    /// 20 ms frames extrapolate crisply while delayed 60–95 ms exposures curb angular overshoot.
    pub fn published_velocities(&self, now_ns: u64) -> (Vector3<f64>, Vector3<f64>) {
        if !self.has_velocity {
            return (Vector3::zeros(), Vector3::zeros());
        }
        let age_s = now_ns.saturating_sub(self.exposure_host_ns) as f64 * 1e-9;
        if age_s <= 1e-6 {
            return (self.damped_lin_vel, self.damped_ang_vel);
        }
        let ou = |tau: f64| ((tau / age_s) * (1.0 - (-age_s / tau).exp())).clamp(0.0, 1.0);
        (
            self.damped_lin_vel * ou(PUB_LIN_TAU_S),
            self.damped_ang_vel * ou(PUB_ANG_TAU_S),
        )
    }
}

#[derive(Debug, Clone, Copy)]
struct Anchor {
    host_ns: u64,
    pose: Isometry3<f64>,
    lin_vel: Vector3<f64>,
    ang_vel: Vector3<f64>,
}

#[derive(Debug, Clone, Copy)]
struct ReferenceState {
    host_ns: u64,
    pose: Isometry3<f64>,
    lin_vel: Vector3<f64>,
    ang_vel: Vector3<f64>,
    has_velocity: bool,
}

#[derive(Debug, Clone, Copy)]
struct ActiveState {
    pose: BridgePose,
    filter: Option<Filter>,
    revision: u64,
    cameras_mask: u64,
    /// Finalized pose/velocity from the exposure (or live anchor) strictly before
    /// `pose.exposure_host_ns`, used to recompute damped velocity as additional cameras fuse
    /// into this same exposure without double-filtering.
    prev_ref: Option<ReferenceState>,
}

/// Lock-free frame fitting plan prepared under the bridge mutex so `vision::fit_frame` runs
/// without blocking radio/heartbeat hand publication.
#[derive(Debug, Clone, Copy)]
pub struct FramePlan {
    reference: Option<ReferenceState>,
    active_filter: Option<Filter>,
    active_revision: u64,
    same_exposure: bool,
    exposure_host_ns: u64,
}

/// Per-hand optical-only overlap bridge state.
#[derive(Debug, Default)]
pub struct OverlapBridge {
    /// Timestamp of the last real radio report (host ns).
    last_radio_host_ns: u64,
    /// Last live tracked pose before radio quiet (seeded on every normal tracked publish).
    anchor: Option<Anchor>,
    /// Most recently accepted optical bridge pose and posterior filter.
    active: Option<ActiveState>,
    /// Monotonic revision counter for `active` to verify same-exposure fusion lock-free.
    next_revision: u64,
    /// Recent pending jump candidates (keyed by camera) awaiting 2-camera corroboration within 30 ms.
    pending_jumps: [Option<OpticalCandidate>; PENDING_JUMP_SLOTS],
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
        self.pending_jumps = [None; PENDING_JUMP_SLOTS];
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
        self.pending_jumps = [None; PENDING_JUMP_SLOTS];
    }

    /// Records a live tracked pose from the normal IMU+ESKF path.
    /// Repeated calls with the same or older `host_ns` (such as periodic refreshes of a cached
    /// radio sample during a 40–100 ms radio gap) are ignored so they do not discard an accepted
    /// optical bridge pose or pending jump corroboration.
    pub fn note_live_pose(&mut self, host_ns: u64, world_from_model: Isometry3<f64>) {
        self.note_live_state(
            host_ns,
            world_from_model,
            Vector3::zeros(),
            Vector3::zeros(),
        );
    }

    /// Records a live tracked pose and world-frame linear/angular velocities from the normal
    /// IMU+ESKF path so optical prediction carries motion seamlessly across radio gaps.
    pub fn note_live_state(
        &mut self,
        host_ns: u64,
        world_from_model: Isometry3<f64>,
        lin_vel: Vector3<f64>,
        ang_vel_world: Vector3<f64>,
    ) {
        if self.anchor.is_some_and(|prev| host_ns <= prev.host_ns) {
            return;
        }
        if self.last_radio_host_ns == 0 {
            self.last_radio_host_ns = host_ns;
        }
        self.anchor = Some(Anchor {
            host_ns,
            pose: world_from_model,
            lin_vel: clamp_vec(lin_vel, VEL_CLAMP_LIN_M_S),
            ang_vel: clamp_vec(ang_vel_world, VEL_CLAMP_ANG_RAD_S),
        });
        self.active = None;
        self.pending_jumps = [None; PENDING_JUMP_SLOTS];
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

    /// Returns true if `pose` lands impossibly close to the other hand's tracked position.
    pub fn near_other_hand(pose: &Isometry3<f64>, other_hand: Option<Isometry3<f64>>) -> bool {
        other_hand.is_some_and(|o| {
            (o.translation.vector - pose.translation.vector).norm() <= OTHER_HAND_POS_M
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
            if now_ns.saturating_sub(active.pose.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
                self.active = None;
            } else if exposure_host_ns < active.pose.exposure_host_ns {
                return Err(ObserveOutcome::RejectedNonMonotonic);
            }
        }
        if self.active.is_none() {
            if let Some(anchor) = self.anchor {
                if exposure_host_ns <= anchor.host_ns {
                    return Err(ObserveOutcome::RejectedNonMonotonic);
                }
            }
        }
        let reference = self.reference_state();
        if reference.is_none() && !has_engine_seed {
            return Err(ObserveOutcome::RejectedUnanchored);
        }
        if now_ns.saturating_sub(exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            return Err(ObserveOutcome::RejectedStale);
        }
        let (active_filter, active_revision, same_exposure) = match self.active {
            Some(active) => (
                active.filter,
                active.revision,
                exposure_host_ns == active.pose.exposure_host_ns,
            ),
            None => (None, 0, false),
        };
        Ok(FramePlan {
            reference,
            active_filter,
            active_revision,
            same_exposure,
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
        self.observe_candidate_with_other(
            overlap,
            tracker_tracking,
            cand,
            parked_pose,
            None,
            now_ns,
        )
    }

    /// Evaluates an already-fitted optical candidate against all bridge gates, including
    /// multi-camera same-exposure fusion and cross-hand rejection.
    pub fn observe_candidate_with_other(
        &mut self,
        overlap: bool,
        tracker_tracking: bool,
        cand: OpticalCandidate,
        parked_pose: Option<Isometry3<f64>>,
        other_hand_pose: Option<Isometry3<f64>>,
        now_ns: u64,
    ) -> ObserveOutcome {
        if !overlap {
            self.clear_active();
            return ObserveOutcome::RejectedOverlapInactive;
        }
        if !Self::should_bridge(tracker_tracking, self.last_radio_host_ns, now_ns) {
            return ObserveOutcome::RejectedNotQuiet;
        }
        if self
            .active
            .is_some_and(|a| now_ns.saturating_sub(a.pose.exposure_host_ns) > BRIDGE_MAX_AGE_NS)
        {
            self.active = None;
        }
        if now_ns.saturating_sub(cand.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            return ObserveOutcome::RejectedStale;
        }
        if let Some(active) = self.active {
            if cand.exposure_host_ns < active.pose.exposure_host_ns {
                return ObserveOutcome::RejectedNonMonotonic;
            }
        } else if let Some(anchor) = self.anchor {
            if cand.exposure_host_ns <= anchor.host_ns {
                return ObserveOutcome::RejectedNonMonotonic;
            }
        }
        if Self::is_parked_pose(&cand.world_from_model, parked_pose) {
            return ObserveOutcome::RejectedParked;
        }
        if Self::near_other_hand(&cand.world_from_model, other_hand_pose) {
            return ObserveOutcome::RejectedOtherHand;
        }

        let cam_bit = if cand.camera_id < 64 {
            1u64 << cand.camera_id
        } else {
            0
        };

        // Same exposure as active: fuse additional cameras instead of overwriting.
        if let Some(active) = self.active {
            if cand.exposure_host_ns == active.pose.exposure_host_ns {
                if cam_bit != 0 && (active.cameras_mask & cam_bit) != 0 {
                    return ObserveOutcome::RejectedNonMonotonic;
                }
                let dp = (cand.world_from_model.translation.vector
                    - active.pose.world_from_model.translation.vector)
                    .norm();
                let dr = active
                    .pose
                    .world_from_model
                    .rotation
                    .angle_to(&cand.world_from_model.rotation);
                let same_exp_ok = if cand.fused_revision == Some(active.revision) {
                    let max_dr = if active.pose.matched_leds >= SAME_EXP_STRONG_LEDS
                        && cand.matched_leds < SAME_EXP_STRONG_LEDS
                    {
                        SAME_EXP_WEAK_PULL_ROT_RAD
                    } else {
                        JUMP_HARD_ROT_RAD
                    };
                    dp <= JUMP_HARD_POS_M && dr <= max_dr
                } else if cand.from_engine_seed {
                    dp <= SEED_MAX_POS_M && dr <= SEED_MAX_ROT_RAD
                } else {
                    dp <= JUMP_BASE_POS_M && dr <= JUMP_BASE_ROT_RAD
                };
                if same_exp_ok {
                    // Retain any pending jump from a strictly newer exposure so a trailing
                    // same-exposure camera cannot wipe out a newer fast-motion candidate.
                    for slot in &mut self.pending_jumps {
                        if slot.is_some_and(|p| p.exposure_host_ns <= cand.exposure_host_ns) {
                            *slot = None;
                        }
                    }
                    let (damped_lin_vel, damped_ang_vel, has_velocity) = if let Some(prev) =
                        active.prev_ref
                    {
                        let dt_prev =
                            cand.exposure_host_ns.saturating_sub(prev.host_ns) as f64 * 1e-9;
                        if dt_prev >= VEL_MIN_DT_S {
                            let (v, w) = if prev.has_velocity {
                                update_damped_velocity(
                                    &prev.pose,
                                    &cand.world_from_model,
                                    dt_prev,
                                    &prev.lin_vel,
                                    &prev.ang_vel,
                                )
                            } else {
                                init_damped_velocity(&prev.pose, &cand.world_from_model, dt_prev)
                            };
                            (v, w, true)
                        } else {
                            (
                                active.pose.damped_lin_vel,
                                active.pose.damped_ang_vel,
                                active.pose.has_velocity,
                            )
                        }
                    } else {
                        (
                            active.pose.damped_lin_vel,
                            active.pose.damped_ang_vel,
                            active.pose.has_velocity,
                        )
                    };
                    let filter = cand.posterior.or(active.filter);
                    let (pos_stddev, rot_stddev) = filter_stddevs(filter.as_ref());
                    self.next_revision = self.next_revision.wrapping_add(1).max(1);
                    let matched_leds = if cand.fused_revision == Some(active.revision) {
                        active.pose.matched_leds.saturating_add(cand.matched_leds)
                    } else {
                        cand.matched_leds
                    };
                    self.active = Some(ActiveState {
                        pose: BridgePose {
                            exposure_host_ns: cand.exposure_host_ns,
                            world_from_model: cand.world_from_model,
                            camera_id: cand.camera_id,
                            matched_leds,
                            camera_count: active.pose.camera_count.saturating_add(1),
                            damped_lin_vel,
                            damped_ang_vel,
                            has_velocity,
                            pos_stddev,
                            rot_stddev,
                        },
                        filter,
                        revision: self.next_revision,
                        cameras_mask: active.cameras_mask | cam_bit,
                        prev_ref: active.prev_ref,
                    });
                    return ObserveOutcome::Accepted;
                }
                if active.pose.camera_count >= 2 {
                    return ObserveOutcome::RejectedFitFailed;
                }
                // Fall through to corroboration when a same-exposure camera disagrees strongly.
            }
        }

        let reference = self.reference_state();
        let (needs_corroboration, dt_s) = if let Some(r) = reference {
            let dt_s = cand.exposure_host_ns.saturating_sub(r.host_ns) as f64 * 1e-9;
            let predicted = predict_pose(&r.pose, &r.lin_vel, &r.ang_vel, dt_s);
            let dp_raw =
                (cand.world_from_model.translation.vector - r.pose.translation.vector).norm();
            let dr_raw = r.pose.rotation.angle_to(&cand.world_from_model.rotation);
            let dp_pred =
                (cand.world_from_model.translation.vector - predicted.translation.vector).norm();
            let dr_pred = predicted.rotation.angle_to(&cand.world_from_model.rotation);
            let (step_ok, pred_ok) = if cand.from_engine_seed {
                let max_dp = (SEED_MAX_POS_M + 2.0 * dt_s).min(0.15);
                let max_dr =
                    (SEED_MAX_ROT_RAD + 10.0 * dt_s).min(35.0 * std::f64::consts::PI / 180.0);
                (
                    dp_raw.min(dp_pred) <= max_dp && dr_raw.min(dr_pred) <= max_dr,
                    true,
                )
            } else {
                let max_dp_raw =
                    (JUMP_BASE_POS_M + JUMP_MAX_LIN_SPEED_M_S * dt_s).min(JUMP_HARD_POS_M);
                let max_dr_raw =
                    (JUMP_BASE_ROT_RAD + JUMP_MAX_ANG_SPEED_RAD_S * dt_s).min(JUMP_HARD_ROT_RAD);
                let step_ok =
                    dp_raw.min(dp_pred) <= max_dp_raw && dr_raw.min(dr_pred) <= max_dr_raw;
                let pred_ok = if r.has_velocity {
                    let max_dp_pred =
                        (PRED_BASE_POS_M + PRED_MAX_ACCEL_ERR_M_S * dt_s).min(PRED_HARD_POS_M);
                    let max_dr_pred =
                        (PRED_BASE_ROT_RAD + PRED_MAX_ANG_ERR_RAD_S * dt_s).min(PRED_HARD_ROT_RAD);
                    dp_pred <= max_dp_pred && dr_pred <= max_dr_pred
                } else {
                    true
                };
                (step_ok, pred_ok)
            };
            (dt_s > REFERENCE_MAX_DT_S || !step_ok || !pred_ok, dt_s)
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
                let dr = r.pose.rotation.angle_to(&cand.world_from_model.rotation);
                let trusted_ref = self.active.is_none_or(|a| a.pose.camera_count >= 2);
                // Guard a fresh active trajectory against an in-place symmetric-ring alias flip.
                if r.has_velocity
                    && trusted_ref
                    && dt_s < ALIAS_FLIP_GUARD_S
                    && dp < ALIAS_FLIP_POS_M
                    && dr > ALIAS_FLIP_ROT_RAD
                {
                    return ObserveOutcome::PendingCorroboration;
                }
                let hard_dp = 0.45 + JUMP_MAX_LIN_SPEED_M_S * dt_s;
                if trusted_ref && dt_s < 0.5 && dp > hard_dp {
                    return ObserveOutcome::PendingCorroboration;
                }
            }
            // Prune expired pending candidates while checking all active slots so stray detections
            // from one camera cannot clobber another camera's valid jump candidate.
            let mut matched_pending: Option<OpticalCandidate> = None;
            for slot in &mut self.pending_jumps {
                let Some(pending) = *slot else {
                    continue;
                };
                if now_ns.saturating_sub(pending.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
                    *slot = None;
                    continue;
                }
                let dt_corrob_ns = cand.exposure_host_ns.abs_diff(pending.exposure_host_ns);
                let dt_corrob_s = dt_corrob_ns as f64 * 1e-9;
                let time_ok = dt_corrob_ns <= CORROBORATION_WINDOW_NS;
                let diff_cam = pending.camera_id != cand.camera_id;
                let max_pos = CORROBORATION_POS_M + JUMP_MAX_LIN_SPEED_M_S * dt_corrob_s;
                let max_rot = CORROBORATION_ROT_RAD + JUMP_MAX_ANG_SPEED_RAD_S * dt_corrob_s;
                let pos_ok = (cand.world_from_model.translation.vector
                    - pending.world_from_model.translation.vector)
                    .norm()
                    <= max_pos;
                let rot_ok = cand
                    .world_from_model
                    .rotation
                    .angle_to(&pending.world_from_model.rotation)
                    <= max_rot;

                if time_ok && diff_cam && pos_ok && rot_ok {
                    matched_pending = Some(pending);
                    break;
                }
            }
            if let Some(pending) = matched_pending {
                self.pending_jumps = [None; PENDING_JUMP_SLOTS];
                let (pos_stddev, rot_stddev) = filter_stddevs(cand.posterior.as_ref());
                self.next_revision = self.next_revision.wrapping_add(1).max(1);
                let same_exp = cand.exposure_host_ns == pending.exposure_host_ns;
                let pending_bit = if same_exp && pending.camera_id < 64 {
                    1u64 << pending.camera_id
                } else {
                    0
                };
                self.active = Some(ActiveState {
                    pose: BridgePose {
                        exposure_host_ns: cand.exposure_host_ns,
                        world_from_model: cand.world_from_model,
                        camera_id: cand.camera_id,
                        matched_leds: cand.matched_leds,
                        camera_count: if same_exp { 2 } else { 1 },
                        damped_lin_vel: Vector3::zeros(),
                        damped_ang_vel: Vector3::zeros(),
                        has_velocity: false,
                        pos_stddev,
                        rot_stddev,
                    },
                    filter: cand.posterior,
                    revision: self.next_revision,
                    cameras_mask: cam_bit | pending_bit,
                    prev_ref: None,
                });
                return ObserveOutcome::CorroboratedJumpAccepted;
            }
            self.store_pending_jump(cand);
            return ObserveOutcome::PendingCorroboration;
        }

        let reference = reference.expect("corroboration branch handles None");
        // Retain same-exposure or strictly newer pending jump candidates until a second camera
        // confirms this exposure, so one weak single-camera fit cannot wipe out a same-exposure
        // multi-camera jump before the second camera arrives to corroborate it.
        for slot in &mut self.pending_jumps {
            if slot.is_some_and(|p| p.exposure_host_ns < cand.exposure_host_ns) {
                *slot = None;
            }
        }
        let (damped_lin_vel, damped_ang_vel, has_velocity) = if dt_s >= VEL_MIN_DT_S {
            let (v, w) = if reference.has_velocity {
                update_damped_velocity(
                    &reference.pose,
                    &cand.world_from_model,
                    dt_s,
                    &reference.lin_vel,
                    &reference.ang_vel,
                )
            } else {
                init_damped_velocity(&reference.pose, &cand.world_from_model, dt_s)
            };
            (v, w, true)
        } else {
            (
                clamp_vec(reference.lin_vel, VEL_CLAMP_LIN_M_S),
                clamp_vec(reference.ang_vel, VEL_CLAMP_ANG_RAD_S),
                reference.has_velocity,
            )
        };
        let (pos_stddev, rot_stddev) = filter_stddevs(cand.posterior.as_ref());
        self.next_revision = self.next_revision.wrapping_add(1).max(1);
        self.active = Some(ActiveState {
            pose: BridgePose {
                exposure_host_ns: cand.exposure_host_ns,
                world_from_model: cand.world_from_model,
                camera_id: cand.camera_id,
                matched_leds: cand.matched_leds,
                camera_count: 1,
                damped_lin_vel,
                damped_ang_vel,
                has_velocity,
                pos_stddev,
                rot_stddev,
            },
            filter: cand.posterior,
            revision: self.next_revision,
            cameras_mask: cam_bit,
            prev_ref: Some(reference),
        });
        ObserveOutcome::Accepted
    }

    fn store_pending_jump(&mut self, cand: OpticalCandidate) {
        if let Some(slot) = self
            .pending_jumps
            .iter_mut()
            .find(|s| s.is_some_and(|p| p.camera_id == cand.camera_id))
        {
            *slot = Some(cand);
            return;
        }
        if let Some(slot) = self.pending_jumps.iter_mut().find(|s| s.is_none()) {
            *slot = Some(cand);
            return;
        }
        if let Some(oldest) = self
            .pending_jumps
            .iter_mut()
            .min_by_key(|s| s.map_or(0, |p| p.exposure_host_ns))
        {
            *oldest = Some(cand);
        }
    }

    /// Returns the most recently accepted bridge pose (without re-evaluating quiet window),
    /// used right after `observe_candidate_with_other` returns Accepted/CorroboratedJumpAccepted.
    pub fn active_pose(&self) -> Option<BridgePose> {
        self.active.map(|a| a.pose)
    }

    /// Whether the bridge holds a fresh optical lock at `now_ns` so OpenHMD can skip blocking
    /// brute-force correspondence search for this hand during overlap.
    pub fn has_recent_lock(&self, now_ns: u64) -> bool {
        self.active.is_some_and(|a| {
            now_ns.saturating_sub(a.pose.exposure_host_ns) <= BRIDGE_LOCK_SKIP_MAX_AGE_NS
        })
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
        if now_ns.saturating_sub(active.pose.exposure_host_ns) > BRIDGE_MAX_AGE_NS {
            self.active = None;
            return None;
        }
        Some(active.pose)
    }

    fn reference_state(&self) -> Option<ReferenceState> {
        if let Some(active) = self.active {
            Some(ReferenceState {
                host_ns: active.pose.exposure_host_ns,
                pose: active.pose.world_from_model,
                lin_vel: active.pose.damped_lin_vel,
                ang_vel: active.pose.damped_ang_vel,
                has_velocity: active.pose.has_velocity,
            })
        } else {
            let anchor = self.anchor?;
            Some(ReferenceState {
                host_ns: anchor.host_ns,
                pose: anchor.pose,
                lin_vel: anchor.lin_vel,
                ang_vel: anchor.ang_vel,
                has_velocity: true,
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
        let (dt_s, predicted) = if plan.same_exposure {
            (0.0, reference.pose)
        } else {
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
            (dt_s, predicted)
        };
        // Drop OpenHMD blob hints when OpenHMD's own pose disagrees with our trajectory prediction
        // (e.g. parked-controller labels or ring alias flip).
        let hints_off = engine_seed.is_some_and(|seed| {
            (seed.translation.vector - predicted.translation.vector).norm() > HINT_MAX_POS_M
                || seed.rotation.angle_to(&predicted.rotation) > HINT_MAX_ROT_RAD
        });
        let ref_hints: &[(usize, usize)] = if hints_off { &[] } else { &masked_hints };
        let (prior, fused_revision) = if plan.same_exposure {
            if let Some(mut f) = plan.active_filter {
                for i in 0..3 {
                    f.cov[(ROT + i, ROT + i)] +=
                        SAME_EXPOSURE_ROT_FLOOR_RAD * SAME_EXPOSURE_ROT_FLOOR_RAD;
                    f.cov[(POS + i, POS + i)] +=
                        SAME_EXPOSURE_POS_FLOOR_M * SAME_EXPOSURE_POS_FLOOR_M;
                }
                (f, Some(plan.active_revision))
            } else {
                (
                    make_optical_prior(body, &predicted, &reference.lin_vel, 0.0),
                    None,
                )
            }
        } else if let Some(prev_f) = plan.active_filter {
            (
                propagate_optical_prior(
                    body,
                    &prev_f,
                    &reference.pose,
                    &predicted,
                    &reference.lin_vel,
                    reference.has_velocity,
                    dt_s,
                ),
                None,
            )
        } else {
            (
                make_optical_prior(body, &predicted, &reference.lin_vel, dt_s),
                None,
            )
        };
        vision::fit_frame(cam, body, &prior, &masked_blobs, ref_hints, fit_params)
            .ok()
            .map(|fit| (fit, fused_revision, false))
    });

    let (fit, fused_revision, from_engine_seed) = from_ref.or_else(|| {
        let seed = engine_seed?;
        if OverlapBridge::near_parked_position(&seed, parked_pose)
            || OverlapBridge::near_other_hand(&seed, other_hand_pose)
        {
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
        .map(|fit| (fit, None, true))
    })?;

    Some(OpticalCandidate {
        exposure_host_ns: plan.exposure_host_ns,
        world_from_model: body.world_from_model(&fit.updated.filter.x),
        camera_id,
        matched_leds: fit.pairs.len(),
        posterior: Some(fit.updated.filter),
        fused_revision,
        from_engine_seed,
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

fn propagate_optical_prior(
    body: &Body,
    prev: &Filter,
    prev_pose: &Isometry3<f64>,
    predicted: &Isometry3<f64>,
    lin_vel: &Vector3<f64>,
    has_velocity: bool,
    dt_s: f64,
) -> Filter {
    let mut cov = Cov::identity() * 1e-4;
    // Carry the 6x6 (ROT, POS) posterior covariance block forward, rotating the local-frame
    // rotation error block into the predicted orientation and adding dt-scaled process noise.
    let dr = (prev_pose.rotation.inverse() * predicted.rotation).to_rotation_matrix();
    let dr_m = dr.matrix();
    let p_rr = prev.cov.fixed_view::<3, 3>(ROT, ROT);
    let p_rp = prev.cov.fixed_view::<3, 3>(ROT, POS);
    let p_pp = prev.cov.fixed_view::<3, 3>(POS, POS);
    let rot_rr = dr_m.transpose() * p_rr * dr_m;
    let rot_rp = dr_m.transpose() * p_rp;
    cov.fixed_view_mut::<3, 3>(ROT, ROT).copy_from(&rot_rr);
    cov.fixed_view_mut::<3, 3>(ROT, POS).copy_from(&rot_rp);
    cov.fixed_view_mut::<3, 3>(POS, ROT)
        .copy_from(&rot_rp.transpose());
    cov.fixed_view_mut::<3, 3>(POS, POS).copy_from(&p_pp);

    let (q_rot, q_pos) = if has_velocity {
        (
            (0.02 + 3.5 * dt_s).min(0.60),
            (0.005 + 1.2 * dt_s).min(0.25),
        )
    } else {
        ((0.06 + 5.0 * dt_s).min(0.60), (0.02 + 2.0 * dt_s).min(0.25))
    };
    let q_rot2 = q_rot * q_rot;
    let q_pos2 = q_pos * q_pos;
    for i in 0..3 {
        cov[(ROT + i, ROT + i)] = (cov[(ROT + i, ROT + i)] + q_rot2).min(0.60 * 0.60);
        cov[(POS + i, POS + i)] = (cov[(POS + i, POS + i)] + q_pos2).min(0.25 * 0.25);
    }
    Filter {
        x: nominal_from_pose(body, predicted, lin_vel),
        cov,
    }
}

fn filter_stddevs(filter: Option<&Filter>) -> (Vector3<f64>, Vector3<f64>) {
    if let Some(f) = filter {
        let pos =
            Vector3::from_fn(|i, _| f.cov[(POS + i, POS + i)].max(0.0).sqrt().clamp(0.002, 0.25));
        let rot =
            Vector3::from_fn(|i, _| f.cov[(ROT + i, ROT + i)].max(0.0).sqrt().clamp(0.005, 0.50));
        (pos, rot)
    } else {
        (Vector3::repeat(0.01), Vector3::repeat(0.05))
    }
}

fn init_damped_velocity(
    prev_pose: &Isometry3<f64>,
    next_pose: &Isometry3<f64>,
    dt_s: f64,
) -> (Vector3<f64>, Vector3<f64>) {
    if dt_s < VEL_MIN_DT_S {
        return (Vector3::zeros(), Vector3::zeros());
    }
    let raw_lin = (next_pose.translation.vector - prev_pose.translation.vector) / dt_s;
    let raw_ang = (next_pose.rotation * prev_pose.rotation.inverse()).scaled_axis() / dt_s;
    (
        clamp_vec(raw_lin * 0.7, VEL_CLAMP_LIN_M_S),
        clamp_vec(raw_ang * 0.7, VEL_CLAMP_ANG_RAD_S),
    )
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
        let cand = OpticalCandidate::from_pose(
            1_050_000_000,
            Isometry3::translation(0.01, 0.0, 1.0),
            0,
            8,
        );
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

        let cand = OpticalCandidate::from_pose(
            t0 + 35_000_000,
            Isometry3::translation(0.01, 0.0, 1.0),
            0,
            8,
        );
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
        let fresh = OpticalCandidate::from_pose(
            t0 + BRIDGE_QUIET_MAX_NS,
            Isometry3::translation(0.02, 0.0, 1.0),
            0,
            8,
        );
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
        let c0 = OpticalCandidate::from_pose(
            t0 + 600_000_000,
            Isometry3::translation(0.05, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, false, c0, None, t0 + 610_000_000),
            ObserveOutcome::PendingCorroboration
        );
        let c1 = OpticalCandidate::from_pose(
            t0 + 610_000_000,
            Isometry3::translation(0.06, 0.0, 1.0),
            1,
            8,
        );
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
        let jump_cam0 = OpticalCandidate::from_pose(
            t0 + 40_000_000,
            Isometry3::translation(0.50, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam0, None, t0 + 45_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Same camera cannot corroborate itself
        let jump_cam0_again = OpticalCandidate::from_pose(
            t0 + 50_000_000,
            Isometry3::translation(0.50, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam0_again, None, t0 + 55_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Different camera within 30 ms corroborates
        let jump_cam1 = OpticalCandidate::from_pose(
            t0 + 70_000_000,
            Isometry3::translation(0.51, 0.0, 1.0),
            1,
            8,
        );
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
        let cand = OpticalCandidate::from_pose(
            t0 + 45_000_000,
            Isometry3::translation(0.01, 0.0, 1.0),
            0,
            8,
        );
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
        let cand = OpticalCandidate::from_pose(t0 + 45_000_000, aliased_parked, 0, 8);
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
        let cand1 = OpticalCandidate::from_pose(t0 + 55_000_000, p1, 0, 8);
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
        let jump0 = OpticalCandidate::from_pose(t0 + 70_000_000, jump_pose, 0, 8);
        assert_eq!(
            bridge.observe_candidate(true, true, jump0, None, t0 + 75_000_000),
            ObserveOutcome::PendingCorroboration
        );
        bridge.note_live_pose(t0, p0);
        let jump1 = OpticalCandidate::from_pose(t0 + 75_000_000, jump_pose, 1, 8);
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

    #[test]
    fn same_exposure_multi_camera_fusion_tightens_pose_and_increments_camera_count() {
        let cam0 = test_camera();
        let mut cam1 = test_camera();
        cam1.world_from_cam = Isometry3::translation(0.35, 0.0, 0.0);
        let body = test_body();
        let t0 = 9_000_000_000u64;
        let t_exp = t0 + 45_000_000;
        let target = Isometry3::translation(0.05, 0.02, 1.0);

        let mut bridge = OverlapBridge::new();
        bridge.note_live_state(
            t0,
            Isometry3::translation(0.03, 0.02, 1.0),
            Vector3::new(0.4, 0.0, 0.0),
            Vector3::zeros(),
        );

        let blobs0 = render_blobs(&cam0, &body, &target);
        let blobs1 = render_blobs(&cam1, &body, &target);
        let fit_params = bridge_fit_params();

        let plan0 = bridge
            .prepare_frame(true, true, t_exp, false, t0 + 47_000_000)
            .expect("first camera plan");
        assert!(!plan0.same_exposure);
        let cand0 = fit_optical_candidate(
            &plan0,
            &cam0,
            0,
            &body,
            &blobs0,
            &[],
            None,
            None,
            None,
            None,
            None,
            &fit_params,
        )
        .expect("cam0 fit");
        assert_eq!(
            bridge.observe_candidate(true, true, cand0, None, t0 + 47_000_000),
            ObserveOutcome::Accepted
        );
        let p1 = bridge
            .current(true, true, t0, t0 + 47_000_000)
            .expect("cam0 active");
        assert_eq!(p1.camera_count, 1);
        assert!(p1.has_velocity);

        let plan1 = bridge
            .prepare_frame(true, true, t_exp, false, t0 + 48_000_000)
            .expect("second camera same-exposure plan");
        assert!(plan1.same_exposure);
        let cand1 = fit_optical_candidate(
            &plan1,
            &cam1,
            1,
            &body,
            &blobs1,
            &[],
            None,
            None,
            None,
            None,
            None,
            &fit_params,
        )
        .expect("cam1 fused fit");
        assert!(cand1.fused_revision.is_some());
        assert_eq!(
            bridge.observe_candidate(true, true, cand1, None, t0 + 48_000_000),
            ObserveOutcome::Accepted
        );
        let p2 = bridge
            .current(true, true, t0, t0 + 48_000_000)
            .expect("fused active");
        assert_eq!(p2.camera_count, 2);
        assert!(p2.matched_leds > p1.matched_leds);
        assert!(
            p2.pos_stddev.norm() < p1.pos_stddev.norm(),
            "stereo fusion should tighten pos_stddev: {:?} vs {:?}",
            p2.pos_stddev,
            p1.pos_stddev
        );
        let err = (p2.world_from_model.translation.vector - target.translation.vector).norm();
        assert!(err < 0.003, "expected accurate fused pose, got err={err}");

        // Duplicate observation from an already-fused camera on the same exposure is rejected.
        assert_eq!(
            bridge.observe_candidate(true, true, cand0, None, t0 + 49_000_000),
            ObserveOutcome::RejectedNonMonotonic
        );
    }

    #[test]
    fn live_velocity_anchor_predicts_fast_swing_across_gap() {
        let mut bridge = OverlapBridge::new();
        let t0 = 11_000_000_000u64;
        bridge.note_live_state(
            t0,
            Isometry3::translation(0.0, 0.0, 1.0),
            Vector3::new(2.0, 0.0, 0.0),
            Vector3::zeros(),
        );

        let t_exp = t0 + 50_000_000;
        let swung = Isometry3::translation(0.10, 0.0, 1.0);
        let cand = OpticalCandidate::from_pose(t_exp, swung, 0, 8);
        assert_eq!(
            bridge.observe_candidate(true, true, cand, None, t0 + 52_000_000),
            ObserveOutcome::Accepted
        );
        let active = bridge
            .current(true, true, t0, t0 + 52_000_000)
            .expect("active pose after fast swing");
        assert!(active.has_velocity);
        assert!(
            (active.damped_lin_vel.x - 2.0).abs() < 0.05,
            "expected damped velocity near 2.0 m/s, got {:?}",
            active.damped_lin_vel
        );
    }

    #[test]
    fn pre_anchor_other_hand_and_short_dt_velocity_guards() {
        let mut bridge = OverlapBridge::new();
        let t0 = 12_000_000_000u64;
        let v0 = Vector3::new(0.6, 0.0, 0.0);
        bridge.note_live_state(
            t0,
            Isometry3::translation(0.0, 0.0, 1.0),
            v0,
            Vector3::zeros(),
        );

        // Exposures at or before the live anchor are rejected to prevent backward timestamps.
        assert_eq!(
            bridge
                .prepare_frame(true, true, t0, false, t0 + 45_000_000)
                .unwrap_err(),
            ObserveOutcome::RejectedNonMonotonic
        );
        let pre = OpticalCandidate::from_pose(t0, Isometry3::translation(0.0, 0.0, 1.0), 0, 8);
        assert_eq!(
            bridge.observe_candidate_with_other(true, true, pre, None, None, t0 + 45_000_000),
            ObserveOutcome::RejectedNonMonotonic
        );

        // Candidate colliding with the other hand's pose is rejected.
        let other_hand = Isometry3::translation(0.02, 0.0, 1.0);
        let near_other = OpticalCandidate::from_pose(
            t0 + 42_000_000,
            Isometry3::translation(0.03, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate_with_other(
                true,
                true,
                near_other,
                None,
                Some(other_hand),
                t0 + 45_000_000,
            ),
            ObserveOutcome::RejectedOtherHand
        );

        // Very short dt (< VEL_MIN_DT_S) keeps the anchored velocity instead of spiking from noise.
        let short_dt = OpticalCandidate::from_pose(
            t0 + 4_000_000,
            Isometry3::translation(0.025, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate_with_other(true, false, short_dt, None, None, t0 + 8_000_000),
            ObserveOutcome::Accepted
        );
        let after_short = bridge
            .current(true, false, t0, t0 + 8_000_000)
            .expect("accepted short-dt pose");
        assert!((after_short.damped_lin_vel - v0).norm() < 1e-9);

        // Normal dt (>= VEL_MIN_DT_S) updates damped velocity smoothly.
        let normal_dt = OpticalCandidate::from_pose(
            t0 + 24_000_000,
            Isometry3::translation(0.045, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate_with_other(
                true,
                false,
                normal_dt,
                None,
                None,
                t0 + 28_000_000
            ),
            ObserveOutcome::Accepted
        );
        let after_normal = bridge
            .current(true, false, t0, t0 + 28_000_000)
            .expect("accepted normal-dt pose");
        assert!(after_normal.damped_lin_vel.x > v0.x);
        assert!(after_normal.damped_lin_vel.x < 1.2);
    }

    #[test]
    fn pending_jump_ring_survives_stray_camera_and_scales_with_dt() {
        let mut bridge = OverlapBridge::new();
        let t0 = 13_000_000_000u64;
        bridge.note_live_pose(t0, Isometry3::translation(0.0, 0.0, 1.0));

        let jump_cam0 = OpticalCandidate::from_pose(
            t0 + 50_000_000,
            Isometry3::translation(0.35, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam0, None, t0 + 52_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Interleaved stray outlier from camera 2 must not evict camera 0's pending jump.
        let stray_cam2 = OpticalCandidate::from_pose(
            t0 + 55_000_000,
            Isometry3::translation(-0.35, 0.20, 1.0),
            2,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, stray_cam2, None, t0 + 57_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Camera 1 sees the moving controller 20 ms later, 10 cm further (> 8 cm base tolerance,
        // within dt-scaled corroboration tolerance) and corroborates camera 0.
        let jump_cam1 = OpticalCandidate::from_pose(
            t0 + 70_000_000,
            Isometry3::translation(0.45, 0.0, 1.0),
            1,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, jump_cam1, None, t0 + 72_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );
    }

    #[test]
    fn velocity_innovation_gate_blocks_single_camera_jump_outlier() {
        let mut bridge = OverlapBridge::new();
        let t0 = 14_000_000_000u64;
        bridge.note_live_state(
            t0,
            Isometry3::translation(0.0, 0.0, 1.0),
            Vector3::new(2.5, 0.0, 0.0),
            Vector3::zeros(),
        );

        // At +45 ms, predicted x = 0.1125 m. An outlier at x = -0.04 m is within the raw step cap
        // (0.04 m), but exceeds the velocity-innovation cap (0.1525 m > 0.14 m).
        let outlier = OpticalCandidate::from_pose(
            t0 + 45_000_000,
            Isometry3::translation(-0.04, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, outlier, None, t0 + 47_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // A single-camera active pose must not block 2-camera corroborated recovery past hard_dp.
        let single_cam = OpticalCandidate::from_pose(
            t0 + 45_000_000,
            Isometry3::translation(0.11, 0.0, 1.0),
            0,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, single_cam, None, t0 + 48_000_000),
            ObserveOutcome::Accepted
        );
        assert_eq!(
            bridge
                .current(true, true, t0, t0 + 48_000_000)
                .unwrap()
                .camera_count,
            1
        );
        let recover_cam1 = OpticalCandidate::from_pose(
            t0 + 65_000_000,
            Isometry3::translation(0.75, 0.0, 1.0),
            1,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, recover_cam1, None, t0 + 66_000_000),
            ObserveOutcome::PendingCorroboration
        );
        let recover_cam2 = OpticalCandidate::from_pose(
            t0 + 67_000_000,
            Isometry3::translation(0.75, 0.0, 1.0),
            2,
            8,
        );
        assert_eq!(
            bridge.observe_candidate(true, true, recover_cam2, None, t0 + 68_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );
    }

    #[test]
    fn published_velocities_decay_smoothly_with_exposure_age() {
        let t_exp = 10_000_000_000u64;
        let bp = BridgePose {
            exposure_host_ns: t_exp,
            world_from_model: Isometry3::identity(),
            camera_id: 0,
            matched_leds: 10,
            camera_count: 2,
            damped_lin_vel: Vector3::new(2.0, 0.0, 0.0),
            damped_ang_vel: Vector3::new(0.0, 10.0, 0.0),
            has_velocity: true,
            pos_stddev: Vector3::repeat(0.005),
            rot_stddev: Vector3::repeat(0.02),
        };
        let (v0, w0) = bp.published_velocities(t_exp);
        assert!((v0.x - 2.0).abs() < 1e-9);
        assert!((w0.y - 10.0).abs() < 1e-9);

        let (v20, w20) = bp.published_velocities(t_exp + 20_000_000);
        assert!(v20.x > 1.85 && v20.x < 2.0, "20 ms linear={}", v20.x);
        assert!(w20.y > 9.0 && w20.y < 10.0, "20 ms angular={}", w20.y);

        let (v80, w80) = bp.published_velocities(t_exp + 80_000_000);
        assert!(v80.x < v20.x && v80.x > 1.5, "80 ms linear={}", v80.x);
        assert!(w80.y < w20.y && w80.y > 6.5, "80 ms angular={}", w80.y);

        let cold = BridgePose {
            has_velocity: false,
            ..bp
        };
        assert_eq!(
            cold.published_velocities(t_exp + 20_000_000),
            (Vector3::zeros(), Vector3::zeros())
        );
    }

    #[test]
    fn single_camera_accept_retains_same_exposure_pending_jump_and_stereo_blocks_pull() {
        let mut bridge = OverlapBridge::new();
        let t0 = 11_000_000_000u64;
        bridge.note_live_pose(t0, Isometry3::translation(0.0, 0.0, 1.0));

        let t_exp = t0 + 50_000_000;
        let jumped = Isometry3::translation(0.28, 0.0, 1.0);

        // Camera 4 sees the true moved controller (9 LEDs) -> stored in pending_jumps.
        let cam4 = OpticalCandidate::from_pose(t_exp, jumped, 4, 9);
        assert_eq!(
            bridge.observe_candidate(true, false, cam4, None, t_exp + 20_000_000),
            ObserveOutcome::PendingCorroboration
        );

        // Camera 3 lands a weak 4-LED fit near the stale pose -> accepted as single-camera active,
        // but must retain cam4's same-exposure pending jump.
        let cam3_stale =
            OpticalCandidate::from_pose(t_exp, Isometry3::translation(0.01, 0.0, 1.0), 3, 4);
        assert_eq!(
            bridge.observe_candidate(true, false, cam3_stale, None, t_exp + 21_000_000),
            ObserveOutcome::Accepted
        );
        assert!(bridge.has_recent_lock(t_exp + BRIDGE_LOCK_SKIP_MAX_AGE_NS));
        assert!(!bridge.has_recent_lock(t_exp + BRIDGE_LOCK_SKIP_MAX_AGE_NS + 1));

        // Camera 1 arrives on the same exposure matching cam4 (11 LEDs) -> corroborates cam4 and
        // replaces the stale single-camera pose with a 2-camera lock.
        let cam1 = OpticalCandidate::from_pose(t_exp, jumped, 1, 11);
        assert_eq!(
            bridge.observe_candidate(true, false, cam1, None, t_exp + 22_000_000),
            ObserveOutcome::CorroboratedJumpAccepted
        );
        let active = bridge.active_pose().expect("corroborated active pose");
        assert_eq!(active.camera_count, 2);
        assert!(
            (active.world_from_model.translation.vector - jumped.translation.vector).norm() < 1e-6
        );

        // A 3rd camera on the already stereo-confirmed exposure that strongly disagrees is
        // rejected instead of seeding a competing jump.
        let cam2_bad = OpticalCandidate::from_pose(
            t_exp,
            Isometry3::from_parts(
                Translation3::new(0.28, 0.0, 1.0),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 1.2),
            ),
            2,
            5,
        );
        assert_eq!(
            bridge.observe_candidate(true, false, cam2_bad, None, t_exp + 23_000_000),
            ObserveOutcome::RejectedFitFailed
        );
    }
}
