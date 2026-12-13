// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Everything between the engine's raw inputs and the trackers' outputs: clock fits, exposure
//! timing, frame queueing and the per-controller trackers. The daemon feeds it live; `replay`
//! feeds it from a recording, in the order the daemon wrote it, so offline results carry over.
//!
//! Exposure time: the headset's hardware exposure stamp, mapped to host time through the headset
//! clock fit, then into each controller's clock through its own fit, plus a constant offset (the
//! difference of the two links' minimum transport delays and the exposure midpoint).

use std::collections::{BTreeMap, VecDeque};

use nalgebra::{Isometry3, Vector2, Vector3};

use super::clock::{LinearClock, Unwrap32};
use super::epochs::{Checks, Evidence, State};
use super::factory::Gyro;
use super::tracker::{
    AcceptedObs, CameraAgreement, EnginePose, ForeignLed, ImuSample, Outcome, Output, Params,
    Stats, Tracker,
};
use super::vision::{Blob, Body, Camera};
use crate::calib::camera::CameraModel;
use crate::calib::capture::{Led, View, WandSample, MATCH_GOOD, MATCH_STRONG, MIN_VIEW_OBS};
use crate::calib::refit::RefitSample;
use crate::calib::{iso_from_xyzw, DEVICE_LEFT, DEVICE_RIGHT};
use crate::engine::{cstr_field, FrameInfo};
use crate::shm::{HAND_LEFT, HAND_RIGHT};

/// Report id of the headset's IMU report, which carries its clock and the exposure stamps.
pub const HMD_SENSORS_REPORT: u8 = 11;

/// How much later than the headset's the controllers' IMU samples are stamped: the radio link's
/// fastest delivery plus the IMU's own filtering, beyond the headset's report delay. Estimated from
/// development image alignment: over frames turning faster than 3 rad/s, the
/// predicted LEDs land nearest the blobs at +3.9 to 4.0 ms. Exposures are mapped this much later
/// into a controller's clock, and published poses are stamped this much earlier than their IMU
/// sample's arrival-based time, so that SteamVR predicts from when the controller was there.
pub const DEFAULT_EXPOSURE_OFFSET_NS: i64 = 4_000_000;

/// Wait this long past an exposure before probing it, so frames of it (and of the next exposure)
/// from the tracked sensors are in.
pub const PROBE_DELAY_NS: u64 = 80_000_000;
/// Probed frames waiting for the track to pass their exposure, per hand at most: about a second
/// of one sensor; a controller asleep drains none.
pub const PROBING_CAP: usize = 64;

/// Maximum tracker pose standard deviation (metres) for a frame to contribute to a joint refit.
pub const REFIT_MAX_POS_SD: f64 = 0.004;
/// Maximum tracker pose standard deviation (metres) when collecting unthinned exposures for
/// offline fixed-camera gravity leveling (which re-fits each exposure purely from vision).
const REFIT_UNTHINNED_MAX_POS_SD: f64 = 0.02;
/// Minimum controller motion between consecutively kept joint-refit exposures per hand (metres,
/// radians), so a resting controller contributes one sample instead of filling the buffer.
pub const REFIT_THIN_M: f64 = 0.040;
pub const REFIT_THIN_RAD: f64 = 8.0 * std::f64::consts::PI / 180.0;
/// Minimum host-time spacing between consecutively kept joint-refit exposures per hand so the
/// bounded ring buffer spans tens of seconds of varied play instead of one brief wrist burst.
pub const REFIT_MIN_INTERVAL_NS: u64 = 100_000_000;
/// Default cap on kept multi-camera joint-refit samples when `Options::collect_refit` is set.
pub const DEFAULT_REFIT_MAX_SAMPLES: usize = 800;
/// Keep staged exposures open this long so cameras with differing USB/decode latency join the
/// same multi-camera sample before it is emitted.
const REFIT_STAGE_TIMEOUT_NS: u64 = 100_000_000;
const REFIT_STAGING_CAP: usize = 16;

/// The headset clock (microseconds) of one of its IMU reports.
pub fn hmd_report_timestamp(d: &[u8]) -> Option<u32> {
    (d.len() == 64 && d[0] == HMD_SENSORS_REPORT)
        .then(|| u32::from_le_bytes([d[8], d[9], d[10], d[11]]))
}

pub fn device_hand(device_id: i32) -> Option<usize> {
    match device_id {
        DEVICE_RIGHT => Some(HAND_RIGHT),
        DEVICE_LEFT => Some(HAND_LEFT),
        _ => None,
    }
}

/// The inspection identity a frame's labels for `device_id` carry: 0 for ordinary matching,
/// None for an identified result without its epoch.
fn identity_epoch(info: &FrameInfo, device_id: i32) -> Option<u64> {
    info.devices[..(info.n_devices as usize).min(info.devices.len())]
        .iter()
        .find(|d| d.device_id == device_id)
        .map(|d| {
            if d.match_flags & crate::engine::MATCH_INSPECTION_IDENTITY == 0 {
                Some(0)
            } else {
                let epoch = u64::from(d.identity_epoch_lo) | (u64::from(d.identity_epoch_hi) << 32);
                (epoch != 0).then_some(epoch)
            }
        })
        .unwrap_or(Some(0))
}

#[derive(Debug, Clone, PartialEq)]
pub struct Options {
    pub params: Params,
    /// Added to every exposure time mapped into a controller's clock.
    pub exposure_offset_ns: i64,
    /// Keep every frame's outcome in `Pipeline::events` and the trackers' miss diagnostics.
    pub trace: bool,
    /// These sensors' frames are not tracked with: each is kept in `Pipeline::probes` with the
    /// controller's pose at its exposure, once the other sensors' frames up to then are applied.
    /// A sensor being placed, or one that moved and is being re-placed (`Pipeline::probe`).
    pub probe_sensors: Vec<String>,
    /// Replay only: also keep each output's pose this long before, as the filter holds it once
    /// the frames that arrive in the meantime are in (`Replay::delayed`).
    pub delayed_ns: Option<u64>,
    /// Per hand, a gyro bias to start each new tracker from, as the daemon does with the
    /// remembered one (see `track::biases`).
    pub seed_biases: [Option<Vector3<f64>>; 2],
    /// Per hand, a verified constant accelerometer bias to start each new tracker from (see
    /// `track::biases::Entry::verified_accel`).
    pub seed_verified_accel: [Option<Vector3<f64>>; 2],
    /// Collect thinned, synchronised multi-camera tracker observations for joint sensor refit.
    pub collect_refit: bool,
    /// Replay only: when paired with `collect_refit`, keep single- and multi-camera exposures
    /// without motion/interval thinning (for offline fixed-camera gravity leveling).
    pub refit_unthinned: bool,
    /// Maximum kept joint-refit samples (oldest evicted first); 0 keeps all thinned samples.
    pub refit_max_samples: usize,
    /// Replay only: apply recorded `SENSOR_POSES` updates at their application point to reproduce
    /// live session refits; set false when evaluating a fixed calibration across the recording.
    pub apply_recorded_poses: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            params: Params::default(),
            exposure_offset_ns: DEFAULT_EXPOSURE_OFFSET_NS,
            trace: false,
            probe_sensors: Vec::new(),
            delayed_ns: None,
            seed_biases: [None, None],
            seed_verified_accel: [None, None],
            collect_refit: false,
            refit_unthinned: false,
            refit_max_samples: DEFAULT_REFIT_MAX_SAMPLES,
            apply_recorded_poses: true,
        }
    }
}

/// A remembered gyro bias, with the accelerometer's as unknown as at a cold start: a remembered
/// one can be stale by more than the tracker's wrong-lock margin, and fixes correcting it then
/// look like a wrong lock to every new track (see `track::biases`).
fn seed_gyro_bias(tr: &mut Tracker, gyro: Vector3<f64>) {
    let sd_accel = tr.params.acquire_sd[4];
    tr.seed_biases(
        gyro,
        Vector3::zeros(),
        super::biases::SEED_SD_GYRO,
        sd_accel,
    );
}

/// Optical-only overlap bridge hint for a hand on one camera frame: the multi-camera pose and
/// optional world-frame IMU linear velocity (m/s) carried across a same-hand radio gap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverlapHint {
    pub world_from_model: Isometry3<f64>,
    pub imu_vel: Option<Vector3<f64>>,
}

/// One frame's outcome for one controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameEvent {
    pub hand: usize,
    /// Stable sensor ID assigned when its serial is first registered.
    pub camera: usize,
    /// Exposure, controller clock and host clock.
    pub t_e: u64,
    pub exposure_host_ns: u64,
    /// The frame's start on the host clock (its FRAME_OBS / RAW_FRAME stamp).
    pub frame_start_host_ns: u64,
    pub outcome: Outcome,
    /// The engine's pose on this frame, and the tracker's at the exposure before it.
    pub engine: Option<EnginePose>,
    pub tracked: Option<Isometry3<f64>>,
}

/// A probed sensor's frame with the tracked pose of one controller at its exposure.
#[derive(Debug, Clone, PartialEq)]
pub struct Probe {
    /// The sensor's registration id (`Pipeline::serial_of`).
    pub camera: usize,
    pub hand: usize,
    /// The engine device id of that hand's controller, which its blob labels carry.
    pub device_id: i32,
    /// Native correspondence lifetime; zero denotes ordinary matching.
    pub identity_epoch: u64,
    pub world_from_model: Isometry3<f64>,
    /// Position standard deviation of that pose, metres (the largest axis).
    pub pos_sd: f64,
    pub blobs: Vec<Vector2<f64>>,
    /// The engine's label of each blob, (device id << 8) | LED index, or -1.
    pub labels: Vec<i32>,
    /// Controller LED geometry active when this probe was captured, if known.
    pub leds: Option<std::sync::Arc<[Led]>>,
}

/// A tracker output stamped with its IMU sample's host time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stamped {
    pub host_ns: u64,
    pub output: Output,
    /// Body-frame gyro sample and the filter's gyro bias, rad/s.
    pub gyro: Vector3<f64>,
    pub gyro_bias: Vector3<f64>,
    /// Host time of the newest optical fix.
    pub last_fix_host_ns: u64,
}

/// Keep counter overflow as conservative as lost lifecycle notices. Frames can arrive before
/// the radio loop's next mailbox extraction, so counting may reach the bound first.
fn count_observed(
    observed: &mut Evidence,
    lifetimes: &mut Evidence,
    agreement: &mut CameraAgreement,
    epoch: u64,
    checks: Checks,
) -> bool {
    let before = observed.forgotten_through;
    observed.count(epoch, checks);
    if observed.forgotten_through > before {
        lifetimes.lifecycle(observed);
        observed.lifecycle(lifetimes);
        *agreement = Default::default();
        true
    } else {
        false
    }
}

struct Pending {
    t_e: u64,
    exposure_hmd_ns: u64,
    exposure_host_ns: u64,
    frame_start_host_ns: u64,
    camera: usize,
    cam: Camera,
    blobs: Vec<Blob>,
    engine: Option<EnginePose>,
    identity_epoch: Option<u64>,
}

struct OpenExposure {
    exposure_hmd_ns: u64,
    device_id: i32,
    device_time_ns: u64,
    host_ns: u64,
    seed: Isometry3<f64>,
    views: Vec<View>,
}

/// Collects synchronised multi-camera LED observations from confirmed tracker updates, thinned by
/// controller motion so resting controllers do not crowd out varied poses.
struct RefitCollector {
    staging: [Vec<OpenExposure>; 2],
    last_kept: [Option<(Isometry3<f64>, u64)>; 2],
    samples: VecDeque<RefitSample>,
    max_samples: usize,
    unthinned: bool,
    total_emitted: u64,
}

impl RefitCollector {
    fn new(max_samples: usize, unthinned: bool) -> Self {
        Self {
            staging: [Vec::new(), Vec::new()],
            last_kept: [None, None],
            samples: VecDeque::new(),
            max_samples,
            unthinned,
            total_emitted: 0,
        }
    }

    fn push(
        &mut self,
        hand: usize,
        device_id: i32,
        exposure_hmd_ns: u64,
        host_ns: u64,
        obs: AcceptedObs,
    ) {
        let max_pos_sd = if self.unthinned {
            REFIT_UNTHINNED_MAX_POS_SD
        } else {
            REFIT_MAX_POS_SD
        };
        if obs.obs.len() < MIN_VIEW_OBS || obs.pos_sd > max_pos_sd {
            return;
        }
        self.drain_ready(hand, host_ns);
        if let Some(entry) = self.staging[hand].iter_mut().find(|e| {
            e.exposure_hmd_ns == exposure_hmd_ns
                && e.host_ns.abs_diff(host_ns) <= REFIT_STAGE_TIMEOUT_NS
        }) {
            if !entry.views.iter().any(|v| v.camera == obs.camera) {
                entry.views.push(View {
                    camera: obs.camera,
                    cam_from_obj: None,
                    strong: false,
                    obs: obs.obs,
                });
                entry.seed = obs.world_from_model;
            }
            return;
        }
        if self.staging[hand].len() >= REFIT_STAGING_CAP {
            let oldest = self.staging[hand].remove(0);
            self.emit(hand, oldest);
        }
        self.staging[hand].push(OpenExposure {
            exposure_hmd_ns,
            device_id,
            device_time_ns: obs.t_e,
            host_ns,
            seed: obs.world_from_model,
            views: vec![View {
                camera: obs.camera,
                cam_from_obj: None,
                strong: false,
                obs: obs.obs,
            }],
        });
    }

    fn drain_ready(&mut self, hand: usize, now_host_ns: u64) {
        let mut ready = Vec::new();
        let mut i = 0;
        while i < self.staging[hand].len() {
            let aged = now_host_ns.saturating_sub(self.staging[hand][i].host_ns)
                > REFIT_STAGE_TIMEOUT_NS
                || self.staging[hand][i].host_ns.saturating_sub(now_host_ns) > 1_000_000_000;
            if aged {
                ready.push(self.staging[hand].remove(i));
            } else {
                i += 1;
            }
        }
        ready.sort_by_key(|e| e.host_ns);
        for entry in ready {
            self.emit(hand, entry);
        }
    }

    fn expire(&mut self, now_host_ns: u64) {
        let mut ready: Vec<(usize, OpenExposure)> = Vec::new();
        for (hand, staged) in self.staging.iter_mut().enumerate() {
            let mut i = 0;
            while i < staged.len() {
                let aged = now_host_ns.saturating_sub(staged[i].host_ns) > REFIT_STAGE_TIMEOUT_NS
                    || staged[i].host_ns.saturating_sub(now_host_ns) > 1_000_000_000;
                if aged {
                    ready.push((hand, staged.remove(i)));
                } else {
                    i += 1;
                }
            }
        }
        ready.sort_by_key(|(_, e)| e.host_ns);
        for (hand, entry) in ready {
            self.emit(hand, entry);
        }
    }
    fn emit(&mut self, hand: usize, entry: OpenExposure) {
        if !self.unthinned {
            if entry.views.len() < 2 {
                return;
            }
            if let Some((last, last_t)) = &self.last_kept[hand] {
                let dt = entry.host_ns.abs_diff(*last_t);
                let d = last.inverse() * entry.seed;
                let moved = d.translation.vector.norm() >= REFIT_THIN_M
                    || d.rotation.angle() >= REFIT_THIN_RAD;
                if dt < REFIT_MIN_INTERVAL_NS || !moved {
                    return;
                }
            }
        } else if entry.views.is_empty() {
            return;
        }
        self.last_kept[hand] = Some((entry.seed, entry.host_ns));
        self.samples.push_back(RefitSample {
            sample: WandSample {
                device_id: entry.device_id,
                device_time_ns: entry.device_time_ns,
                host_ns: entry.host_ns,
                views: entry.views,
            },
            seed: entry.seed,
        });
        self.total_emitted = self.total_emitted.saturating_add(1);
        if self.max_samples > 0 && self.samples.len() > self.max_samples {
            self.samples.pop_front();
        }
    }

    fn flush(&mut self) {
        let mut pending: Vec<(usize, OpenExposure)> = Vec::new();
        for (hand, staged) in self.staging.iter_mut().enumerate() {
            for entry in staged.drain(..) {
                pending.push((hand, entry));
            }
        }
        pending.sort_by_key(|(_, e)| e.host_ns);
        for (hand, entry) in pending {
            self.emit(hand, entry);
        }
    }

    fn flush_hand(&mut self, hand: usize) {
        let mut pending: Vec<OpenExposure> = std::mem::take(&mut self.staging[hand]);
        pending.sort_by_key(|e| e.host_ns);
        for entry in pending {
            self.emit(hand, entry);
        }
    }

    fn clear_hand(&mut self, hand: usize) {
        self.staging[hand].clear();
        self.last_kept[hand] = None;
    }

    fn remove_camera(&mut self, id: usize) {
        for staged in &mut self.staging {
            for entry in staged.iter_mut() {
                entry.views.retain(|v| v.camera != id);
            }
            staged.retain(|e| !e.views.is_empty());
        }
        for sample in &mut self.samples {
            sample.sample.views.retain(|v| v.camera != id);
        }
        let min_views = if self.unthinned { 1 } else { 2 };
        self.samples.retain(|s| s.sample.views.len() >= min_views);
    }

    fn clear(&mut self) {
        self.staging[0].clear();
        self.staging[1].clear();
        self.last_kept = [None, None];
        self.samples.clear();
    }
}

struct PendingProbe {
    t_e: u64,
    camera: usize,
    blobs: Vec<Blob>,
    identity_epoch: u64,
}

/// What an inspected or probed sensor's engine search reported about a hand since the
/// inspection or probing began.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IdentityEvidence {
    /// A correspondence of this hand matched well enough to be checked against its IMU.
    pub seen: bool,
    /// The hand's own turn could establish (or had established) its identity: without it, a
    /// hand that was seen was too still, or moved together with the other one.
    pub judgeable: bool,
}

impl IdentityEvidence {
    /// The search found the requested hands but they never turned enough to be told apart:
    /// no verdict, only a reason to look again soon.
    pub fn starved(evidence: &[IdentityEvidence; 2], hands: [bool; 2]) -> bool {
        let requested = || {
            (0..2)
                .filter(|&hand| hands[hand])
                .map(|hand| evidence[hand])
        };
        requested().any(|e| e.seen) && !requested().any(|e| e.judgeable)
    }
}

struct InspectionExposure {
    camera: usize,
    frame_start_host_ns: u64,
    t_e: u64,
    until: u64,
    held: bool,
}

#[derive(Clone, Copy)]
struct RegisteredCamera {
    id: usize,
    camera: Camera,
}

// Frame dispatch visits hand 0 then hand 1. The last consumer can own the
// original allocation; the first still needs an independent, mutable buffer.
fn frame_blobs_for_hand(blobs: &mut Vec<Blob>, hand: usize) -> Vec<Blob> {
    if hand == 1 {
        std::mem::take(blobs)
    } else {
        blobs.clone()
    }
}

pub struct Pipeline {
    pub opts: Options,
    hmd_clock: LinearClock,
    hmd_stamps: Unwrap32,
    clocks: [LinearClock; 2],
    trackers: [Option<Tracker>; 2],
    overlap: [bool; 2],
    slot_ambiguous: [bool; 2],
    body_leds: [Option<std::sync::Arc<[Led]>>; 2],
    cams: BTreeMap<String, RegisteredCamera>,
    camera_slots: usize,
    /// Registration ids of the sensors whose frames are probed, not tracked with.
    probed: std::collections::BTreeSet<usize>,
    /// Registration ids of the sensors whose frames are dropped (given up on).
    ignored: std::collections::BTreeSet<usize>,
    pending: [Vec<Pending>; 2],
    inspection_starts: [Vec<InspectionExposure>; 2],
    inspecting: std::collections::BTreeSet<usize>,
    /// Per inspected or probed sensor, by registration id.
    identity_evidence: BTreeMap<usize, [IdentityEvidence; 2]>,
    observed_evidence: BTreeMap<usize, [Evidence; 2]>,
    /// Sticky tombstones outlive inspection counters, until the engine acknowledges the
    /// sensor's restored pose (`retire_identities`). A new engine gets a new Pipeline, or a
    /// replay's `new_engine_session`; within it forgotten epochs stay behind the watermark.
    identity_lifetimes: BTreeMap<usize, [Evidence; 2]>,
    /// Lifecycle changes not yet handed to the movement and placement consumers.
    lifecycle_changes: BTreeMap<usize, [Evidence; 2]>,
    /// Per hand: a probed sensor's frames (exposure, camera, blobs) waiting for the track to
    /// pass their exposure.
    probing: [Vec<PendingProbe>; 2],
    latest: [Option<Stamped>; 2],
    last_tracked: [Option<(u64, Isometry3<f64>)>; 2],
    last_received: [u64; 2],
    last_device_ns: [u64; 2],
    last_gyro: [Vector3<f64>; 2],
    /// Frames before the headset clock had a fit, from sensors without a pose, or from sensors
    /// given up on (`ignore`).
    pub frames_skipped: u64,
    /// Pending frames evicted by the per-camera two-frame limit, summed across hands.
    pub frames_dropped: u64,
    /// Lifecycle watermarks advanced by producer or consumer overflow.
    pub lifecycle_overflows: u64,
    pub events: Vec<FrameEvent>,
    pub probes: Vec<Probe>,
    refit: RefitCollector,
}

impl Pipeline {
    pub fn new(opts: Options) -> Pipeline {
        let max_refit = opts.refit_max_samples;
        let refit_unthinned = opts.refit_unthinned;
        Pipeline {
            opts,
            hmd_clock: LinearClock::default(),
            hmd_stamps: Unwrap32::default(),
            clocks: [LinearClock::default(), LinearClock::default()],
            trackers: [None, None],
            overlap: [false; 2],
            slot_ambiguous: [false; 2],
            last_tracked: [None; 2],
            last_received: [0; 2],
            last_device_ns: [0; 2],
            last_gyro: [Vector3::zeros(); 2],
            body_leds: [None, None],
            cams: BTreeMap::new(),
            camera_slots: 0,
            probed: Default::default(),
            ignored: Default::default(),
            pending: [Vec::new(), Vec::new()],
            inspection_starts: [Vec::new(), Vec::new()],
            inspecting: Default::default(),
            identity_evidence: BTreeMap::new(),
            observed_evidence: BTreeMap::new(),
            identity_lifetimes: BTreeMap::new(),
            lifecycle_changes: BTreeMap::new(),
            probing: [Vec::new(), Vec::new()],
            latest: [None, None],
            frames_skipped: 0,
            frames_dropped: 0,
            lifecycle_overflows: 0,
            events: Vec::new(),
            probes: Vec::new(),
            refit: RefitCollector::new(max_refit, refit_unthinned),
        }
    }

    fn is_tracking_camera(&self, id: usize) -> bool {
        !self.probed.contains(&id) && !self.ignored.contains(&id)
    }

    /// Registers a sensor and its calibrated pose (camera -> world, OpenCV axes).
    /// IDs remain stable across pose updates and later metadata, including replay registration.
    pub fn sensor(&mut self, serial: &str, model: CameraModel, world_from_cam: Isometry3<f64>) {
        let camera = Camera {
            model,
            world_from_cam,
        };
        if let Some(registered) = self.cams.get_mut(serial) {
            registered.camera = camera;
            return;
        }
        let id = self.camera_slots;
        self.camera_slots += 1;
        self.cams
            .insert(serial.to_string(), RegisteredCamera { id, camera });
        if self
            .opts
            .probe_sensors
            .iter()
            .any(|s| crate::status::same_sensor(s, serial))
        {
            self.probed.insert(id);
        }
        let active = self.is_tracking_camera(id);
        for tracker in self.trackers.iter_mut().flatten() {
            tracker.register_camera(active);
        }
    }

    /// Retire the camera and everything waiting to use it. IDs are never reused within this
    /// pipeline: a solver result still in flight must not apply to a later camera. Returns its
    /// retired ID so placement state can be forgotten under the same identity.
    pub fn remove_sensor(&mut self, serial: &str) -> Option<usize> {
        let serial = self
            .cams
            .keys()
            .find(|s| crate::status::same_sensor(s, serial))
            .cloned()?;
        self.ignore(&serial, true);
        let camera = self.cams.remove(&serial)?;
        let id = camera.id;
        self.probed.remove(&id);
        self.ignored.remove(&id);
        self.inspecting.remove(&id);
        self.identity_evidence.remove(&id);
        self.observed_evidence.remove(&id);
        self.identity_lifetimes.remove(&id);
        self.lifecycle_changes.remove(&id);
        for starts in &mut self.inspection_starts {
            starts.retain(|s| s.camera != id);
        }
        self.events.retain(|e| e.camera != id);
        self.probes.retain(|p| p.camera != id);
        self.refit.remove_camera(id);
        for tracker in self.trackers.iter_mut().flatten() {
            tracker.forget_camera(id);
        }
        Some(id)
    }

    /// Probes the sensor `serial` from now on (`on`), or tracks with it again: false when no
    /// such sensor is registered. Frames of it already queued for tracking are dropped.
    pub fn probe(&mut self, serial: &str, on: bool) -> bool {
        let Some(registered) = self.cams.get(serial) else {
            return false;
        };
        let id = registered.id;
        if on {
            self.probed.insert(id);
            self.identity_evidence.insert(id, Default::default());
            for pending in &mut self.pending {
                pending.retain(|p| p.camera != id);
            }
        } else {
            self.probed.remove(&id);
            if !self.inspecting.contains(&id) {
                self.identity_evidence.remove(&id);
            }
            for probing in &mut self.probing {
                probing.retain(|p| p.camera != id);
            }
        }
        let active = self.is_tracking_camera(id);
        for tracker in self.trackers.iter_mut().flatten() {
            tracker.set_camera_active(id, active);
        }
        true
    }

    /// Drops the sensor `serial`'s frames from now on (`on`), neither tracked with nor probed, or
    /// takes them again: false when no such sensor is registered.
    pub fn ignore(&mut self, serial: &str, on: bool) -> bool {
        let Some(id) = self.cams.get(serial).map(|c| c.id) else {
            return false;
        };
        if on {
            self.ignored.insert(id);
            for probing in &mut self.probing {
                probing.retain(|p| p.camera != id);
            }
            for pending in &mut self.pending {
                pending.retain(|p| p.camera != id);
            }
        } else {
            self.ignored.remove(&id);
        }
        let active = self.is_tracking_camera(id);
        for tracker in self.trackers.iter_mut().flatten() {
            tracker.set_camera_active(id, active);
        }
        true
    }

    /// Forgets how the sensor `serial` agreed with the others, as when it was placed again.
    pub fn reset_agreement(&mut self, serial: &str) {
        let Some(id) = self.cams.get(serial).map(|c| c.id) else {
            return;
        };
        for tr in self.trackers.iter_mut().flatten() {
            if let Some(a) = tr.agreement.get_mut(id) {
                *a = CameraAgreement::default();
            }
        }
    }

    /// Whether the sensor `serial`'s frames are probed rather than tracked with.
    pub fn is_probed(&self, serial: &str) -> bool {
        self.cams
            .get(serial)
            .is_some_and(|c| self.probed.contains(&c.id))
    }

    /// Whether the sensor `serial`'s frames are ignored (neither tracked with nor probed).
    pub fn is_ignored(&self, serial: &str) -> bool {
        self.cams
            .get(serial)
            .is_some_and(|c| self.ignored.contains(&c.id))
    }

    /// The registration id of the sensor `serial`.
    pub fn camera_id(&self, serial: &str) -> Option<usize> {
        self.cams.get(serial).map(|c| c.id)
    }

    /// The serial of the sensor registered with id `camera`.
    pub fn serial_of(&self, camera: usize) -> Option<&str> {
        self.cams
            .iter()
            .find(|(_, c)| c.id == camera)
            .map(|(serial, _)| serial.as_str())
    }

    /// The sensor `serial`'s camera model and the pose it is tracked with.
    pub fn camera(&self, serial: &str) -> Option<&Camera> {
        self.cams.get(serial).map(|c| &c.camera)
    }

    /// Currently registered sensors: `(camera_id, serial, Camera)` in serial order.
    pub fn registered_sensors(&self) -> Vec<(usize, String, Camera)> {
        self.cams
            .iter()
            .map(|(serial, reg)| (reg.id, serial.clone(), reg.camera))
            .collect()
    }

    /// Flushes any open multi-camera exposures into the joint-refit sample buffer.
    pub fn flush_refit_samples(&mut self) {
        self.refit.flush();
    }

    /// Emits staged joint-refit exposures older than the staging window at `now_host_ns` while
    /// keeping fresh in-flight exposures open so late sibling sensor views merge without splitting.
    pub fn expire_refit_samples(&mut self, now_host_ns: u64) {
        self.refit.expire(now_host_ns);
    }

    /// Number of multi-camera joint-refit samples currently buffered.
    pub fn refit_sample_count(&self) -> usize {
        self.refit.samples.len()
    }

    /// Chronological duration spanned by the currently buffered joint-refit samples (nanoseconds).
    pub fn refit_sample_span_ns(&self) -> u64 {
        let mut lo = u64::MAX;
        let mut hi = 0u64;
        for s in &self.refit.samples {
            lo = lo.min(s.sample.host_ns);
            hi = hi.max(s.sample.host_ns);
        }
        hi.saturating_sub(lo)
    }

    /// Total multi-camera joint-refit samples emitted into the buffer so far (monotonic even
    /// when the ring buffer is at capacity or trimmed).
    pub fn refit_total_samples(&self) -> u64 {
        self.refit.total_emitted
    }

    /// Copies the currently buffered multi-camera joint-refit samples in chronological order.
    pub fn refit_samples(&self) -> Vec<RefitSample> {
        self.refit.samples.iter().cloned().collect()
    }

    /// Borrows the buffered joint-refit samples, so a caller copies only those it keeps.
    pub fn refit_samples_iter(&self) -> impl Iterator<Item = &RefitSample> {
        self.refit.samples.iter()
    }

    /// Flushes and takes all buffered multi-camera joint-refit samples.
    pub fn take_refit_samples(&mut self) -> Vec<RefitSample> {
        self.refit.flush();
        self.refit.samples.drain(..).collect()
    }

    /// Flushes and takes buffered joint-refit samples for one hand only, leaving the other hand's
    /// staged and buffered samples untouched.
    pub fn take_hand_refit_samples(&mut self, hand: usize) -> Vec<RefitSample> {
        if hand >= 2 {
            return Vec::new();
        }
        self.refit.flush_hand(hand);
        let mut taken = Vec::new();
        let mut kept = VecDeque::with_capacity(self.refit.samples.len());
        for sample in self.refit.samples.drain(..) {
            if device_hand(sample.sample.device_id) == Some(hand) {
                taken.push(sample);
            } else {
                kept.push_back(sample);
            }
        }
        self.refit.samples = kept;
        taken
    }

    /// Discards buffered and staged joint-refit samples (for instance after sensor poses change).
    pub fn reset_refit_samples(&mut self) {
        self.refit.clear();
    }

    /// Drops the oldest half of the buffered joint-refit samples so recent exposures dominate
    /// after a mid-session regime shift (for instance a bumped sensor late in a play session).
    pub fn trim_refit_samples_oldest_half(&mut self) {
        let drop = self.refit.samples.len() / 2;
        self.refit.samples.drain(..drop);
    }

    /// Number of currently buffered joint-refit samples that include a view from `camera_id`.
    pub fn refit_camera_views(&self, camera_id: usize) -> usize {
        self.refit
            .samples
            .iter()
            .filter(|s| s.sample.views.iter().any(|v| v.camera == camera_id))
            .count()
    }

    /// The sensor `serial`'s registration id and camera if it is eligible for live tracking
    /// (neither probed nor ignored).
    pub fn tracking_camera(&self, serial: &str) -> Option<(usize, &Camera)> {
        let reg = self.cams.get(serial)?;
        self.is_tracking_camera(reg.id)
            .then_some((reg.id, &reg.camera))
    }

    /// Maps a frame's HMD exposure timestamp to host time without mutating pipeline state.
    pub fn frame_exposure_host_ns(&self, info: &FrameInfo) -> Option<u64> {
        if info.exposure_valid == 0 {
            return None;
        }
        self.hmd_stamps
            .relative(info.exposure_hmd_ts)
            .and_then(|e| self.hmd_clock.to_host(e))
    }

    /// Read-only access to the hand's parked predecessor pose during overlap.
    pub fn parked_pose(&self, hand: usize) -> Option<Isometry3<f64>> {
        self.trackers.get(hand)?.as_ref()?.parked_pose
    }

    /// Read-only access to the hand's active LED body.
    pub fn tracker_body(&self, hand: usize) -> Option<&Body> {
        self.trackers.get(hand)?.as_ref().map(|t| &t.body)
    }

    /// Whether the hand's tracker currently has a confirmed live tracked pose.
    pub fn is_tracking(&self, hand: usize) -> bool {
        self.trackers
            .get(hand)
            .and_then(|t| t.as_ref())
            .is_some_and(|t| t.tracking())
    }

    /// Read-only access to the hand's parked predecessor LED body during overlap.
    pub fn parked_body(&self, hand: usize) -> Option<&Body> {
        self.trackers.get(hand)?.as_ref()?.parked_body.as_ref()
    }

    pub fn has_body(&self, hand: usize) -> bool {
        self.trackers[hand].is_some()
    }

    /// Whether another controller of this hand is currently marked overlapping on `hand`.
    pub fn overlap(&self, hand: usize) -> bool {
        self.overlap.get(hand).copied().unwrap_or(false)
    }

    /// Whether another controller of this hand is also sending on the same radio slot.
    pub fn set_overlap(&mut self, hand: usize, overlap: bool) {
        if hand >= 2 {
            return;
        }
        self.overlap[hand] = overlap;
        if let Some(tr) = &mut self.trackers[hand] {
            tr.set_overlap(overlap);
        }
    }

    /// Whether a spare controller shares this hand's radio slot (including a dozing spare).
    pub fn slot_ambiguous(&self, hand: usize) -> bool {
        self.slot_ambiguous.get(hand).copied().unwrap_or(false)
    }

    /// Marks whether another controller shares this hand's radio slot so online accelerometer
    /// bias verification does not lock onto a mismatched factory calibration.
    pub fn set_slot_ambiguous(&mut self, hand: usize, ambiguous: bool) {
        if hand >= 2 {
            return;
        }
        self.slot_ambiguous[hand] = ambiguous;
        if let Some(tr) = &mut self.trackers[hand] {
            tr.set_slot_ambiguous(ambiguous);
        }
    }

    /// A controller's LED model and factory IMU position; replaces any existing tracker for that hand.
    pub fn body(&mut self, device_id: i32, leds: Vec<Led>, imu_pos: Vector3<f64>) {
        let Some(hand) = device_hand(device_id) else {
            return;
        };
        let replacing = self.trackers[hand].is_some();
        let parked = if replacing && self.overlap[hand] {
            self.last_tracked[hand]
                .filter(|(t, _)| self.last_received[hand].saturating_sub(*t) <= 30_000_000_000)
                .map(|(_, pose)| pose)
        } else {
            None
        };
        let parked_body = parked.and_then(|_| self.trackers[hand].as_ref().map(|t| t.body.clone()));
        if replacing {
            self.clear_hand_state(hand);
        }
        let mut tr = Tracker::new(
            device_id,
            Body { leds, imu_pos },
            self.opts.params,
            self.camera_slots,
        );
        for id in 0..self.camera_slots {
            tr.set_camera_active(id, false);
        }
        for cam in self.cams.values() {
            tr.set_camera_active(cam.id, self.is_tracking_camera(cam.id));
        }
        tr.set_overlap(self.overlap[hand]);
        tr.set_slot_ambiguous(self.slot_ambiguous[hand]);
        tr.parked_pose = parked;
        tr.parked_body = parked_body;
        tr.debug = self.opts.trace;
        tr.collect_obs = self.opts.collect_refit;
        tr.collect_obs_unconfirmed = self.opts.collect_refit && self.opts.refit_unthinned;
        if !replacing {
            if let Some(g) = self.opts.seed_biases[hand] {
                seed_gyro_bias(&mut tr, g);
            }
            if let Some(a) = self.opts.seed_verified_accel[hand] {
                tr.seed_verified_accel(a, super::biases::SEED_SD_ACCEL);
            }
        }
        self.body_leds[hand] = Some(std::sync::Arc::from(tr.body.leds.as_slice()));
        self.trackers[hand] = Some(tr);
    }

    /// Removes a hand's tracker and discards its in-flight state (for example when a swapped
    /// replacement controller has no cached factory IMU and falls back to OpenHMD).
    pub fn remove_body(&mut self, hand: usize) {
        if hand >= 2 {
            return;
        }
        self.trackers[hand] = None;
        self.body_leds[hand] = None;
        self.clear_hand_state(hand);
    }

    /// Discards clock fit, pending optical exposures, probes, and latest output for one hand so
    /// nothing mapped through a previous controller's clock leaks across a swap or removal.
    fn clear_hand_state(&mut self, hand: usize) {
        self.clocks[hand] = LinearClock::default();
        self.pending[hand].clear();
        self.refit.clear_hand(hand);
        self.inspection_starts[hand].clear();
        self.probing[hand].clear();
        self.latest[hand] = None;
        self.last_tracked[hand] = None;
        self.last_received[hand] = 0;
        self.last_device_ns[hand] = 0;
        self.last_gyro[hand] = Vector3::zeros();
        self.probes.retain(|p| p.hand != hand);
        for evidence in self.identity_evidence.values_mut() {
            evidence[hand] = IdentityEvidence::default();
        }
        for (&camera, observed) in &mut self.observed_evidence {
            observed[hand] = self
                .identity_lifetimes
                .get(&camera)
                .map(|l| l[hand].clone())
                .unwrap_or_default();
        }
    }

    /// Starts a hand's gyro bias from an earlier run's (see `track::biases`).
    pub fn seed_biases(&mut self, hand: usize, gyro: Vector3<f64>) {
        if let Some(tr) = self.trackers[hand].as_mut() {
            seed_gyro_bias(tr, gyro);
        }
    }

    /// Starts a hand's accelerometer bias from a verified constant offset (see `track::biases`).
    pub fn seed_verified_accel(&mut self, hand: usize, accel: Vector3<f64>) {
        if let Some(tr) = self.trackers[hand].as_mut() {
            tr.seed_verified_accel(accel, super::biases::SEED_SD_ACCEL);
        }
    }

    /// The hand's verified constant hardware accelerometer bias, if known.
    pub fn verified_accel_bias(&self, hand: usize) -> Option<Vector3<f64>> {
        self.trackers[hand]
            .as_ref()
            .and_then(Tracker::verified_accel_bias)
    }

    /// Whether a previously seeded verified accelerometer bias for `hand` was invalidated.
    pub fn accel_bias_invalidated(&self, hand: usize) -> bool {
        self.trackers[hand]
            .as_ref()
            .is_some_and(Tracker::accel_bias_invalidated)
    }

    /// The accelerometer bias that triggered a hand's most recent wrong-lock drop, if any.
    pub fn last_wrong_lock_ba(&self, hand: usize) -> Option<Vector3<f64>> {
        self.trackers[hand]
            .as_ref()
            .and_then(Tracker::last_wrong_lock_ba)
    }

    /// Where a controller's gyro readings end (see `Tracker::gyro_range`).
    pub fn gyro_range(&mut self, device_id: i32, gyro: Gyro) {
        if let Some(tr) = device_hand(device_id).and_then(|h| self.trackers[h].as_mut()) {
            tr.gyro_range = Some(gyro);
        }
    }

    pub fn tracker(&self, hand: usize) -> Option<&Tracker> {
        self.trackers[hand].as_ref()
    }

    /// Keeps the controllers separate while judging a sensor: agreement on one hand cannot
    /// establish the other hand's prior, especially when that hand is occluded.
    pub fn camera_agreement_by_hand(&self) -> Vec<(String, [CameraAgreement; 2])> {
        self.cams
            .iter()
            .map(|(serial, camera)| {
                let hands = [0, 1].map(|hand| {
                    self.trackers[hand]
                        .as_ref()
                        .and_then(|tr| tr.agreement.get(camera.id))
                        .copied()
                        .unwrap_or_default()
                });
                (serial.clone(), hands)
            })
            .collect()
    }

    /// Each sensor (by serial) with its agreement with the others, both controllers' samples
    /// combined: the residual and bias weighted by samples, the counts summed.
    pub fn camera_agreement(&self) -> Vec<(String, CameraAgreement)> {
        self.cams
            .iter()
            .map(|(serial, camera)| {
                let mut all = CameraAgreement::default();
                for tr in self.trackers.iter().flatten() {
                    if let Some(a) = tr.agreement.get(camera.id) {
                        all.median_px += a.median_px * a.samples as f64;
                        all.bias_px += a.bias_px * a.samples as f64;
                        all.samples += a.samples;
                        all.checks += a.checks;
                        all.misses += a.misses;
                        all.observed_checks += a.observed_checks;
                        all.observed_misses += a.observed_misses;
                    }
                }
                let k = if all.samples > 0 {
                    1.0 / all.samples as f64
                } else {
                    f64::NAN
                };
                all.median_px *= k;
                all.bias_px *= k;
                (serial.clone(), all)
            })
            .collect()
    }

    pub fn stats(&self, hand: usize) -> Stats {
        self.trackers[hand]
            .as_ref()
            .map_or_else(Stats::default, |t| t.stats)
    }

    /// A raw report from the headset (source 0): its IMU reports carry the headset clock.
    pub fn hmd_report(&mut self, host_ns: u64, data: &[u8]) {
        if let Some(ts) = hmd_report_timestamp(data) {
            self.hmd_clock_sample(host_ns, ts);
        }
    }

    /// The headset clock (microseconds) of a report received at `host_ns`.
    pub fn hmd_clock_sample(&mut self, host_ns: u64, us: u32) {
        if self.hmd_clock.observe(self.hmd_stamps.extend(us), host_ns) {
            self.refit.flush();
            for hand in [HAND_LEFT, HAND_RIGHT] {
                self.clear_exposure_work(hand);
            }
        }
    }

    /// Discard work whose exposure was mapped through a clock fit that no longer exists.
    /// Keeping future-dated frames would make the bounded queue evict every fresh frame.
    fn clear_exposure_work(&mut self, hand: usize) {
        self.pending[hand].clear();
        self.probing[hand].clear();
        self.inspection_starts[hand].clear();
        if let Some(tr) = self.trackers[hand].as_mut() {
            tr.clear_inspection_priors();
        }
    }

    fn ingest_imu(
        &mut self,
        hand: usize,
        device_ns: u64,
        received_host_ns: u64,
        gyro: Vector3<f64>,
        accel: Vector3<f64>,
    ) -> bool {
        let Some(tr) = self.trackers[hand].as_mut() else {
            return false;
        };
        if device_ns == 0 || tr.newest_imu().is_some_and(|n| device_ns <= n) {
            return false;
        }
        self.last_received[hand] = received_host_ns;
        self.last_device_ns[hand] = device_ns;
        self.last_gyro[hand] = gyro;
        let host_gap = tr
            .newest_imu()
            .and_then(|t| self.clocks[hand].to_host(t))
            .is_some_and(|t| received_host_ns.saturating_sub(t) > tr.imu_gap_limit());
        let gaps = tr.stats.imu_gaps;
        // A short FIFO stall is not evidence of a positive clock discontinuity. Outside
        // the existing host continuity bound, retain immediate re-lock/reset so a sleep
        // hidden by the native device clock cannot re-stamp old fixes or queued frames.
        let relocked = if host_gap {
            self.clocks[hand].observe(device_ns, received_host_ns)
        } else {
            self.clocks[hand].observe_continuous(device_ns, received_host_ns)
        };
        if relocked && host_gap {
            tr.reset_clock();
            self.latest[hand] = None;
        }
        tr.imu(ImuSample {
            t: device_ns,
            gyro,
            accel,
            hidden: None,
        });
        if tr.stats.imu_gaps != gaps {
            // A sleep/dropout or clock re-lock invalidates the old exposure mappings.
            self.clear_exposure_work(hand);
        }
        self.inspection_starts[hand].retain(|s| s.until > device_ns);
        true
    }

    fn flush_probes(&mut self, hand: usize, device_ns: u64) {
        let Some(tr) = self.trackers[hand].as_mut() else {
            return;
        };
        while self.probing[hand]
            .first()
            .is_some_and(|p| p.t_e + PROBE_DELAY_NS <= device_ns)
        {
            let PendingProbe {
                t_e,
                camera,
                blobs,
                identity_epoch,
            } = self.probing[hand].remove(0);
            if self
                .identity_lifetimes
                .get(&camera)
                .is_some_and(|e| !e[hand].permits(identity_epoch))
            {
                continue;
            }
            if let Some(f) = tr.filter_at(t_e) {
                let pos_sd = (0..3)
                    .map(|i| f.cov[(3 + i, 3 + i)])
                    .fold(0.0, f64::max)
                    .sqrt();
                self.probes.push(Probe {
                    camera,
                    hand,
                    device_id: tr.device_id,
                    identity_epoch,
                    world_from_model: tr.body.world_from_model(&f.x),
                    pos_sd,
                    blobs: blobs.iter().map(|b| b.xy).collect(),
                    labels: blobs.iter().map(|b| b.led_id).collect(),
                    leds: self.body_leds[hand].clone(),
                });
            }
        }
    }

    fn snapshot_output(
        &mut self,
        hand: usize,
        device_ns: u64,
        received_host_ns: u64,
        gyro: Vector3<f64>,
    ) -> Option<Stamped> {
        let tr = self.trackers[hand].as_ref()?;
        let Some(out) = tr.output() else {
            // no state yet, dropped, or a track no second sensor has confirmed with no position
            // held from before: nothing of ours to publish
            self.latest[hand] = None;
            return None;
        };
        // the clock fit stamps a sample at its fastest arrival; the motion it measured happened the
        // radio link's extra delay (the exposure offset) earlier
        let physical = |host: u64| {
            (host as i64)
                .saturating_sub(self.opts.exposure_offset_ns)
                .max(0) as u64
        };
        let host_ns = physical(self.clocks[hand].to_host(device_ns)?);
        let bg = out.gyro_bias;
        // a fix counts only while the track is published (see `Output::last_fix`)
        let last_fix_host_ns = match out.last_fix {
            0 => 0,
            t => self.clocks[hand].to_host(t).map_or(0, physical),
        };
        let s = Stamped {
            host_ns,
            output: out,
            gyro,
            gyro_bias: bg,
            last_fix_host_ns,
        };
        self.latest[hand] = Some(s);
        if out.tracking {
            self.last_tracked[hand] = Some((received_host_ns, out.world_from_model));
        }
        out.tracking.then_some(s)
    }

    /// One factory-calibrated IMU sample of a controller (repeats are ignored). Drains all ready
    /// queued optical frames before returning the tracker's output when the position is tracked.
    pub fn imu(
        &mut self,
        hand: usize,
        device_ns: u64,
        received_host_ns: u64,
        gyro: Vector3<f64>,
        accel: Vector3<f64>,
    ) -> Option<Stamped> {
        if !self.ingest_imu(hand, device_ns, received_host_ns, gyro, accel) {
            return None;
        }
        self.drain(hand);
        self.flush_probes(hand, device_ns);
        self.snapshot_output(hand, device_ns, received_host_ns, gyro)
    }

    /// Ingests an IMU sample and computes the fresh IMU-propagated output without draining queued
    /// optical frames. Live radio publication uses this so fresh poses reach SHM before optical
    /// fitting runs; follow with `drain_pending` to process ready frames in bounded steps.
    pub fn imu_without_drain(
        &mut self,
        hand: usize,
        device_ns: u64,
        received_host_ns: u64,
        gyro: Vector3<f64>,
        accel: Vector3<f64>,
    ) -> Option<Stamped> {
        if !self.ingest_imu(hand, device_ns, received_host_ns, gyro, accel) {
            return None;
        }
        self.snapshot_output(hand, device_ns, received_host_ns, gyro)
    }

    /// Whether `hand` has a queued camera frame ready for optical fitting (or a revoked-epoch
    /// entry waiting to be discarded).
    pub fn hand_has_ready_pending(&self, hand: usize) -> bool {
        let Some(tr) = self.trackers[hand].as_ref() else {
            return false;
        };
        let Some(first) = self.pending[hand].first() else {
            return false;
        };
        let revoked = first.identity_epoch.is_some_and(|epoch| {
            self.identity_lifetimes
                .get(&first.camera)
                .is_some_and(|e| !e[hand].permits(epoch))
        });
        revoked || tr.newest_imu().is_some_and(|n| first.t_e <= n)
    }

    /// Whether either hand has a queued camera frame ready to drain.
    pub fn has_ready_pending(&self) -> bool {
        self.hand_has_ready_pending(HAND_LEFT) || self.hand_has_ready_pending(HAND_RIGHT)
    }

    /// Drains at most `max_frames` ready queued optical frames for `hand`, flushing probes and
    /// refreshing `latest(hand)` when any frame was processed. Returns how many frames ran.
    pub fn drain_pending(&mut self, hand: usize, max_frames: usize) -> usize {
        let processed = self.drain_limit(hand, Some(max_frames));
        if let Some(device_ns) = self.trackers[hand].as_ref().and_then(|tr| tr.newest_imu()) {
            self.flush_probes(hand, device_ns);
            if processed > 0 && self.last_device_ns[hand] == device_ns {
                self.snapshot_output(
                    hand,
                    device_ns,
                    self.last_received[hand],
                    self.last_gyro[hand],
                );
            }
        }
        processed
    }

    /// The newest output for a hand, tracking or not.
    pub fn latest(&self, hand: usize) -> Option<Stamped> {
        self.latest[hand]
    }

    /// Tracked world-from-model pose of `hand` at exposure/output host timestamp `host_ns`
    /// (as returned by `frame_exposure_host_ns` / `Stamped::host_ns`), evaluated from its ESKF
    /// filter history when available, or falling back to `latest` if tracking and within 60 ms.
    pub fn pose_at_host_ns(&self, hand: usize, host_ns: u64) -> Option<Isometry3<f64>> {
        let tr = self.trackers.get(hand)?.as_ref()?;
        if let Some(t_dev) = self.clocks.get(hand)?.to_device(host_ns) {
            let t_e = (t_dev as i64 + self.opts.exposure_offset_ns).max(0) as u64;
            if let Some(f) = tr.filter_at(t_e) {
                return Some(tr.body.world_from_model(&f.x));
            }
        }
        self.latest
            .get(hand)?
            .filter(|s| s.output.tracking && s.host_ns.abs_diff(host_ns) <= 60_000_000)
            .map(|s| s.output.world_from_model)
    }

    /// A frame's exposure on the controller clock, using the same mapping for early search
    /// notifications and completed frames.
    pub fn exposure_time(&self, info: &FrameInfo, hand: usize) -> Option<u64> {
        if info.exposure_valid == 0 {
            return None;
        }
        let exposure = self
            .hmd_clock
            .to_host(self.hmd_stamps.relative(info.exposure_hmd_ts)?)?;
        let t = self.clocks.get(hand)?.to_device(exposure)?;
        Some((t as i64 + self.opts.exposure_offset_ns).max(0) as u64)
    }

    pub fn begin_inspection(&mut self, serial: &str) {
        if let Some(camera) = self.cams.get(serial) {
            self.inspecting.insert(camera.id);
            self.identity_evidence.insert(camera.id, Default::default());
            self.observed_evidence.insert(
                camera.id,
                self.identity_lifetimes
                    .get(&camera.id)
                    .cloned()
                    .unwrap_or_default(),
            );
        }
    }

    /// The inspection's actual observed counter deltas, tagged by their native identity epoch.
    pub fn observed_evidence(&self, serial: &str) -> [Evidence; 2] {
        self.camera_id(serial)
            .and_then(|id| self.observed_evidence.get(&id))
            .cloned()
            .unwrap_or_default()
    }

    pub fn inspection_identity(&mut self, event: &crate::engine::InspectionIdentity) {
        let Some(hand) = device_hand(event.device_id) else {
            return;
        };
        let Some(state) = State::from_native(event.state) else {
            return;
        };
        let mut states: [Evidence; 2] = Default::default();
        states[hand].note(event.epoch, state);
        let serial = cstr_field(&event.serial);
        self.inspection_lifecycle(&serial, &states);
    }

    /// Apply retained lifecycle notices before a movement decision. A normal end preserves
    /// earlier checks. An invalidation also clears the affected agreement's residual history,
    /// so the small-bias rule cannot keep using a disproved identity's fitted residuals.
    pub fn inspection_lifecycle(&mut self, serial: &str, states: &[Evidence; 2]) {
        let Some(camera) = self.camera_id(serial) else {
            return;
        };
        let lifetimes = self.identity_lifetimes.entry(camera).or_default();
        for hand in 0..2 {
            let invalidated = states[hand].invalidates(&lifetimes[hand]);
            let before = lifetimes[hand].forgotten_through;
            lifetimes[hand].lifecycle(&states[hand]);
            let overflow = lifetimes[hand].forgotten_through > before;
            if overflow {
                self.lifecycle_overflows += 1;
            }
            if let Some(observed) = self.observed_evidence.get_mut(&camera) {
                observed[hand].lifecycle(&lifetimes[hand]);
            }
            if invalidated || overflow {
                self.lifecycle_changes.entry(camera).or_default()[hand].lifecycle(&states[hand]);
                if let Some(tr) = &mut self.trackers[hand] {
                    tr.agreement[camera] = Default::default();
                }
                self.probing[hand]
                    .retain(|p| p.camera != camera || lifetimes[hand].permits(p.identity_epoch));
                self.probes.retain(|p| {
                    p.camera != camera
                        || p.hand != hand
                        || lifetimes[hand].permits(p.identity_epoch)
                });
            }
        }
    }

    /// A sensor's tombstones and watermark, kept through placement until its restored pose is
    /// acknowledged.
    pub fn identity_lifetimes(&self, camera: usize) -> [Evidence; 2] {
        self.identity_lifetimes
            .get(&camera)
            .cloned()
            .unwrap_or_default()
    }

    /// New tombstones and watermarks since the last call, by registration id: what the movement
    /// and placement consumers have not yet seen, never the whole history.
    pub fn take_lifecycle_changes(&mut self) -> Vec<(usize, [Evidence; 2])> {
        std::mem::take(&mut self.lifecycle_changes)
            .into_iter()
            .collect()
    }

    /// Whether a hand of this sensor frame carries an identity epoch its tombstones reject.
    pub fn retracts(&self, info: &FrameInfo) -> bool {
        let Some(lifetimes) = self
            .camera_id(&cstr_field(&info.serial))
            .and_then(|camera| self.identity_lifetimes.get(&camera))
        else {
            return false;
        };
        [(HAND_LEFT, DEVICE_LEFT), (HAND_RIGHT, DEVICE_RIGHT)]
            .into_iter()
            .any(|(hand, device)| {
                identity_epoch(info, device).is_some_and(|e| !lifetimes[hand].permits(e))
            })
    }

    /// The engine acknowledges a restored pose only after ending the sensor's identities and
    /// delivering every frame and lifecycle notice it tagged (`apply_pending_pose`,
    /// `rift_sensor_cv1touch_pose_applied`). The caller first drops that sensor's frames still
    /// queued that the tombstones retract (`retracts`); the rest carry no tombstoned epoch.
    /// Pending frames are checked again only when consumed, so those of an invalidated epoch
    /// go now; probing and probes lost theirs when each tombstone arrived. A search's counts
    /// went when it was cancelled at the restoration request, unless the sensor was still
    /// probed then (placed again or given up): those go now. The tombstones retire; the
    /// watermark stays. Movement and placement have finished with the search, and a new one
    /// takes new epochs.
    pub fn retire_identities(&mut self, serial: &str) {
        let Some(camera) = self.camera_id(serial) else {
            return;
        };
        self.observed_evidence.remove(&camera);
        let Some(lifetimes) = self.identity_lifetimes.get_mut(&camera) else {
            return;
        };
        for (pending, lifetimes) in self.pending.iter_mut().zip(lifetimes) {
            pending.retain(|p| {
                p.camera != camera || p.identity_epoch.is_none_or(|e| lifetimes.permits(e))
            });
            lifetimes.retire();
        }
    }

    /// The engine reopened and numbers its identities afresh, so nothing of the old engine's
    /// can judge the new one's: its searches, counts and tombstones go, with the frames and
    /// probes still tagged by its epochs. The daemon gives each engine session a new Pipeline;
    /// a replay keeps one across the reopen, for its tracking, and calls this.
    pub fn new_engine_session(&mut self) {
        self.refit.flush();
        self.inspecting.clear();
        self.identity_evidence.clear();
        self.observed_evidence.clear();
        self.identity_lifetimes.clear();
        self.lifecycle_changes.clear();
        for hand in 0..2 {
            self.inspection_starts[hand].clear();
            self.pending[hand].retain(|p| p.identity_epoch.is_none_or(|e| e == 0));
            self.probing[hand].retain(|p| p.identity_epoch == 0);
            if let Some(tr) = self.trackers[hand].as_mut() {
                for camera in self.cams.values() {
                    tr.cancel_inspection(camera.id);
                }
            }
        }
    }

    /// What the engine reported about each hand's identity on `serial` since its inspection or
    /// probing began (nothing for a sensor never inspected).
    pub fn identity_evidence(&self, serial: &str) -> [IdentityEvidence; 2] {
        self.cams
            .get(serial)
            .and_then(|camera| self.identity_evidence.get(&camera.id))
            .copied()
            .unwrap_or_default()
    }

    /// The native worker announces a search before it can outlive normal filter history.
    /// Keep only its outstanding capture-buffer exposures, independently of ordinary frames.
    pub fn hold_inspection(&mut self, info: &FrameInfo, remaining_ns: u64) {
        let serial = cstr_field(&info.serial);
        let Some(registered) = self.cams.get(&serial).copied() else {
            return;
        };
        if info.exposure_valid == 0
            || remaining_ns == 0
            || !(self.inspecting.contains(&registered.id) || self.probed.contains(&registered.id))
        {
            return;
        }
        for hand in 0..2 {
            let Some(t_e) = self.exposure_time(info, hand) else {
                continue;
            };
            let newest = self.trackers[hand]
                .as_ref()
                .and_then(|tr| tr.newest_imu())
                .unwrap_or(t_e);
            let starts = &mut self.inspection_starts[hand];
            starts.retain(|s| {
                s.camera != registered.id || s.frame_start_host_ns != info.frame_start_host_ns
            });
            if starts.iter().filter(|s| s.camera == registered.id).count() >= 4 {
                let k = starts
                    .iter()
                    .position(|s| s.camera == registered.id)
                    .unwrap();
                starts.remove(k);
            }
            starts.push(InspectionExposure {
                camera: registered.id,
                frame_start_host_ns: info.frame_start_host_ns,
                t_e,
                until: newest.saturating_add(remaining_ns),
                held: false,
            });
            self.drain(hand);
        }
    }

    pub fn cancel_inspection(&mut self, serial: &str) {
        if let Some(camera) = self.cams.get(serial) {
            self.inspecting.remove(&camera.id);
            if !self.probed.contains(&camera.id) {
                self.identity_evidence.remove(&camera.id);
                self.observed_evidence.remove(&camera.id);
            }
            for hand in 0..2 {
                self.inspection_starts[hand].retain(|s| s.camera != camera.id);
                if let Some(tr) = self.trackers[hand].as_mut() {
                    tr.cancel_inspection(camera.id);
                }
            }
        }
    }

    /// One sensor frame from the engine.
    pub fn frame(&mut self, info: &FrameInfo, blobs: &[crate::engine::Blob]) {
        self.frame_with_overlap_hints(info, blobs, [None, None]);
    }

    /// One sensor frame from the engine, with optional optical-only overlap bridge poses used as
    /// unconfirmed (`needs_peer`) re-acquisition seeds when the tracker is unacquired during
    /// overlap and OpenHMD yielded no non-parked pose.
    pub fn frame_with_overlap_hints(
        &mut self,
        info: &FrameInfo,
        blobs: &[crate::engine::Blob],
        overlap_hints: [Option<OverlapHint>; 2],
    ) {
        self.frame_with_overlap_hints_inner(info, blobs, overlap_hints, None);
    }

    /// Same as `frame_with_overlap_hints`, but drains at most `max_drain` ready pending frames per
    /// hand so multi-camera exposure bursts stay bounded per live radio pass.
    pub fn frame_with_overlap_hints_bounded(
        &mut self,
        info: &FrameInfo,
        blobs: &[crate::engine::Blob],
        overlap_hints: [Option<OverlapHint>; 2],
        max_drain: usize,
    ) {
        self.frame_with_overlap_hints_inner(info, blobs, overlap_hints, Some(max_drain));
    }

    fn frame_with_overlap_hints_inner(
        &mut self,
        info: &FrameInfo,
        blobs: &[crate::engine::Blob],
        overlap_hints: [Option<OverlapHint>; 2],
        max_drain: Option<usize>,
    ) {
        let serial = cstr_field(&info.serial);
        let registered = self.cams.get(&serial).copied();
        if let Some(evidence) = registered.and_then(|r| self.identity_evidence.get_mut(&r.id)) {
            for d in &info.devices[..(info.n_devices as usize).min(info.devices.len())] {
                let Some(hand) = device_hand(d.device_id) else {
                    continue;
                };
                // An inspected hand's good match is exported only once identified; otherwise
                // its identity check withheld the pose. A pose exported without identity is
                // ordinary tracking from before the inspection reached the engine.
                let identified = d.match_flags & crate::engine::MATCH_INSPECTION_IDENTITY != 0;
                evidence[hand].seen |=
                    d.match_flags & MATCH_GOOD != 0 && (d.pose_valid == 0 || identified);
                evidence[hand].judgeable |=
                    identified || d.match_flags & crate::engine::MATCH_INSPECTION_MOTION != 0;
            }
        }
        let exposure_hmd_ns = self.hmd_stamps.relative(info.exposure_hmd_ts);
        let exposure = exposure_hmd_ns.and_then(|e| self.hmd_clock.to_host(e));
        let (Some(registered), Some(exposure_hmd_ns), Some(exposure), true) = (
            registered,
            exposure_hmd_ns,
            exposure,
            info.exposure_valid != 0,
        ) else {
            self.frames_skipped += 1;
            return;
        };
        if self.ignored.contains(&registered.id) {
            self.frames_skipped += 1;
            return;
        }
        let camera = registered.id;
        let cam = registered.camera;
        let mut list: Vec<Blob> = blobs
            .iter()
            .map(|b| Blob {
                xy: Vector2::new(b.x as f64, b.y as f64),
                led_id: b.led_id,
            })
            .collect();
        let probe = self.probed.contains(&camera);
        for hand in 0..2 {
            // Clock fits can improve during a multi-second search. Match the stable frame ID,
            // and reuse the exposure mapping its retained prior actually belongs to.
            let saved = self.inspection_starts[hand]
                .iter()
                .position(|s| {
                    s.camera == camera && s.frame_start_host_ns == info.frame_start_host_ns
                })
                .map(|k| self.inspection_starts[hand].remove(k).t_e);
            let Some(t_e) = saved.or_else(|| self.exposure_time(info, hand)) else {
                continue;
            };
            let other_pose = self.overlap[hand]
                .then(|| self.pose_at_host_ns(1 - hand, exposure))
                .flatten();
            let Some(tr) = self.trackers[hand].as_mut() else {
                continue;
            };
            let identity_epoch = identity_epoch(info, tr.device_id);
            if identity_epoch.is_some_and(|epoch| {
                self.identity_lifetimes
                    .get(&camera)
                    .is_some_and(|e| !e[hand].permits(epoch))
            }) {
                tr.take_inspection_prior(camera, t_e);
                continue;
            }
            if probe {
                let Some(identity_epoch) = identity_epoch else {
                    continue;
                };
                // Labels that arrive after their exposure left the filter history can only use
                // its held prior. Any other waits in `probing` until the IMU is past it.
                let held = tr.take_inspection_prior(camera, t_e);
                if tr.before_history(t_e) {
                    if let Some(f) = held {
                        let pos_sd = (0..3)
                            .map(|i| f.cov[(3 + i, 3 + i)])
                            .fold(0.0, f64::max)
                            .sqrt();
                        self.probes.push(Probe {
                            camera,
                            hand,
                            device_id: tr.device_id,
                            identity_epoch,
                            world_from_model: tr.body.world_from_model(&f.x),
                            pos_sd,
                            blobs: list.iter().map(|b| b.xy).collect(),
                            labels: list.iter().map(|b| b.led_id).collect(),
                            leds: self.body_leds[hand].clone(),
                        });
                    }
                    continue;
                }
                if self.probing[hand].len() >= PROBING_CAP {
                    self.probing[hand].remove(0);
                }
                self.probing[hand].push(PendingProbe {
                    t_e,
                    camera,
                    blobs: frame_blobs_for_hand(&mut list, hand),
                    identity_epoch,
                });
                continue;
            }
            let engine = info.devices[..(info.n_devices as usize).min(info.devices.len())]
                .iter()
                .find(|d| {
                    d.device_id == tr.device_id
                        && d.pose_valid != 0
                        && d.match_flags & (MATCH_GOOD | MATCH_STRONG) != 0
                })
                .map(|d| EnginePose {
                    world_from_model: cam.world_from_cam * iso_from_xyzw(d.cam_orient, d.cam_pos),
                    strong: d.match_flags & MATCH_STRONG != 0,
                    identified: d.match_flags & crate::engine::MATCH_INSPECTION_IDENTITY != 0,
                    from_bridge: false,
                    initial_vel: None,
                });
            let engine = match engine.filter(|e| {
                !tr.is_parked(&e.world_from_model)
                    && (e.identified
                        || !super::overlap_bridge::OverlapBridge::near_other_hand(
                            &e.world_from_model,
                            other_pose,
                        ))
            }) {
                Some(mut e) => {
                    if self.overlap[hand] && !tr.tracking() {
                        if let Some(hint) = overlap_hints[hand] {
                            let pos_ok = (e.world_from_model.translation.vector
                                - hint.world_from_model.translation.vector)
                                .norm()
                                <= 0.15;
                            let rot_ok = e
                                .world_from_model
                                .rotation
                                .angle_to(&hint.world_from_model.rotation)
                                <= 30.0_f64.to_radians();
                            if pos_ok && rot_ok {
                                e.initial_vel = hint.imu_vel;
                            }
                        }
                    }
                    Some(e)
                }
                None => (self.overlap[hand] && !tr.tracking())
                    .then_some(overlap_hints[hand])
                    .flatten()
                    .map(|h| EnginePose::bridge_with_vel(h.world_from_model, h.imu_vel)),
            };
            // Bound each registered camera independently: a fast producer cannot evict another
            // camera's sole pending frame. Drop its oldest exposure, including a late incoming one.
            let at = self.pending[hand].partition_point(|p| p.t_e <= t_e);
            self.pending[hand].insert(
                at,
                Pending {
                    t_e,
                    exposure_hmd_ns,
                    exposure_host_ns: exposure,
                    frame_start_host_ns: info.frame_start_host_ns,
                    camera,
                    cam,
                    blobs: frame_blobs_for_hand(&mut list, hand),
                    engine,
                    identity_epoch,
                },
            );
            if self.pending[hand]
                .iter()
                .filter(|p| p.camera == camera)
                .count()
                > 2
            {
                let oldest = self.pending[hand]
                    .iter()
                    .position(|p| p.camera == camera)
                    .unwrap();
                self.pending[hand].remove(oldest);
                self.frames_dropped += 1;
            }
            match max_drain {
                Some(limit) => {
                    self.drain_pending(hand, limit);
                }
                None => self.drain(hand),
            }
        }
    }

    /// Applies a hand's pending frames whose exposure its IMU has reached, each with the other
    /// controller's LEDs as tracked at the same exposure (in the other's clock).
    fn drain(&mut self, hand: usize) {
        self.drain_limit(hand, None);
    }

    fn drain_limit(&mut self, hand: usize, max_frames: Option<usize>) -> usize {
        let Pipeline {
            trackers,
            pending,
            inspection_starts,
            inspecting,
            observed_evidence,
            identity_lifetimes,
            lifecycle_changes,
            lifecycle_overflows,
            clocks,
            events,
            opts,
            refit,
            ..
        } = self;
        let (left, right) = trackers.split_at_mut(1);
        let (tr, other) = if hand == 0 {
            (left[0].as_mut(), right[0].as_ref())
        } else {
            (right[0].as_mut(), left[0].as_ref())
        };
        let Some(tr) = tr else { return 0 };
        for start in &mut inspection_starts[hand] {
            if !start.held && tr.newest_imu().is_some_and(|t| t >= start.t_e) {
                tr.hold_inspection(
                    start.camera,
                    start.t_e,
                    start.until.saturating_sub(tr.newest_imu().unwrap()),
                );
                start.held = true;
            }
        }
        let pending = &mut pending[hand];
        let other_clock = &clocks[1 - hand];
        let min_facing = opts.params.fit.assoc.min_facing;
        let mut processed = 0usize;
        while let Some(p) = pending.first() {
            if max_frames.is_some_and(|limit| processed >= limit) {
                break;
            }
            if p.identity_epoch.is_some_and(|epoch| {
                identity_lifetimes
                    .get(&p.camera)
                    .is_some_and(|e| !e[hand].permits(epoch))
            }) {
                tr.take_inspection_prior(p.camera, p.t_e);
                pending.remove(0);
                continue;
            }
            let foreign: Vec<ForeignLed> = other
                .filter(|o| o.tracking())
                .and_then(|o| {
                    let t = (other_clock.to_device(p.exposure_host_ns)? as i64
                        + opts.exposure_offset_ns)
                        .max(0) as u64;
                    let f = o.filter_at(t)?;
                    let seen = o.seen_by(p.camera, t);
                    Some(
                        super::vision::predicted_near(
                            &p.cam,
                            &o.body,
                            &f,
                            &p.blobs,
                            opts.params.fit.assoc.max_px,
                            opts.params.fit.update.sigma_px,
                            min_facing,
                        )
                        .into_iter()
                        .map(|(uv, cov)| ForeignLed { uv, cov, seen })
                        .collect(),
                    )
                })
                .unwrap_or_default();
            let tracked = if opts.trace {
                tr.filter_at(p.t_e).map(|f| tr.body.world_from_model(&f.x))
            } else {
                None
            };
            let before = tr.agreement[p.camera];
            let outcome = tr.frame(p.t_e, p.camera, &p.cam, &p.blobs, p.engine, &foreign);
            if outcome == Outcome::Early {
                break;
            }
            if let Some(obs) = tr.take_last_obs() {
                if p.identity_epoch == Some(0) && !inspecting.contains(&p.camera) {
                    refit.push(
                        hand,
                        tr.device_id,
                        p.exposure_hmd_ns,
                        p.exposure_host_ns,
                        obs,
                    );
                }
            }
            if let (Some(epoch), Some(evidence)) =
                (p.identity_epoch, observed_evidence.get_mut(&p.camera))
            {
                let after = tr.agreement[p.camera];
                let lifetimes = &mut identity_lifetimes.entry(p.camera).or_default()[hand];
                if count_observed(
                    &mut evidence[hand],
                    lifetimes,
                    &mut tr.agreement[p.camera],
                    epoch,
                    Checks {
                        checks: after.observed_checks.saturating_sub(before.observed_checks),
                        misses: after.observed_misses.saturating_sub(before.observed_misses),
                    },
                ) {
                    *lifecycle_overflows += 1;
                    lifecycle_changes.entry(p.camera).or_default()[hand].lifecycle(lifetimes);
                }
            }
            if opts.trace {
                events.push(FrameEvent {
                    hand,
                    camera: p.camera,
                    t_e: p.t_e,
                    exposure_host_ns: p.exposure_host_ns,
                    frame_start_host_ns: p.frame_start_host_ns,
                    outcome,
                    engine: p.engine,
                    tracked,
                });
            }
            pending.remove(0);
            processed += 1;
        }
        processed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::synth::{self, Motion, Rng};
    use crate::engine::{Blob as EngineBlob, FrameInfo};
    use nalgebra::Point3;
    use std::os::raw::c_char;

    const H0: u64 = 5_000_000_000_000; // host clock at t = 0
    const C0: u64 = 4_000_000_000_000; // controller clock = host - C0
    const HMD_DELAY: u64 = 300_000; // fastest headset report
    const IMU_DELAY: u64 = 1_000_000; // fastest radio report

    fn hmd_us(host: u64) -> u32 {
        ((host - H0) / 1000 + 77_000) as u32
    }

    fn serial(i: usize) -> [c_char; 32] {
        let mut s = [0 as c_char; 32];
        for (d, b) in s.iter_mut().zip(format!("SENSOR{i}").bytes()) {
            *d = b as c_char;
        }
        s
    }

    #[test]
    fn delayed_inspection_checks_survive_normal_end_but_not_invalidation() {
        for state in [State::Ended, State::Invalidated] {
            let (_, _, mut p, _) = run_with_inspection_lifecycle(
                3.5,
                None,
                IMU_DELAY,
                3,
                None,
                (
                    MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                    Some(1_000_000_000),
                ),
                Some((state, false, false)),
            );
            let evidence = p.observed_evidence("SENSOR2");
            let epoch = &evidence[HAND_RIGHT].epochs[&((1 << 32) | 1)];
            // A normal end keeps no lifecycle state: the late frame's checks simply count.
            assert_eq!(
                epoch.state,
                if state == State::Ended {
                    State::Started
                } else {
                    state
                }
            );
            assert_eq!(
                epoch.observed,
                if state == State::Ended {
                    Checks {
                        checks: 1,
                        misses: 1,
                    }
                } else {
                    Checks::default()
                }
            );
            assert!(evidence[HAND_LEFT].epochs.is_empty());
            assert_eq!(
                p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
                u64::from(state == State::Ended),
                "an invalid late frame must not rebuild residual or miss statistics"
            );
            if state == State::Ended {
                let peers = p.tracker(HAND_RIGHT).unwrap().agreement[..2].to_vec();
                let pose = p.latest(HAND_RIGHT).unwrap().output.world_from_model;
                p.cancel_inspection("SENSOR2");
                p.inspection_identity(&crate::engine::InspectionIdentity {
                    serial: serial(2),
                    epoch: (1 << 32) | 1,
                    device_id: DEVICE_RIGHT,
                    state: crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED,
                });
                assert_eq!(
                    p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
                    0
                );
                for (i, peer) in peers.iter().enumerate() {
                    let actual = &p.tracker(HAND_RIGHT).unwrap().agreement[i];
                    assert_eq!(actual.observed_checks, peer.observed_checks);
                    assert_eq!(actual.bias_px, peer.bias_px);
                }
                assert_eq!(p.latest(HAND_RIGHT).unwrap().output.world_from_model, pose);
            }
        }
    }

    #[test]
    fn invalidation_survives_cancellation_and_delayed_frames() {
        let (_, _, p, _) = run_with_inspection_lifecycle(
            3.5,
            None,
            IMU_DELAY,
            3,
            None,
            (
                MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                Some(100_000_000),
            ),
            Some((State::Invalidated, true, false)),
        );
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            0
        );
    }

    #[test]
    fn invalidated_epochs_cannot_supply_delayed_placement_probes() {
        for delay in [0, 1_000_000_000] {
            for state in [State::Ended, State::Invalidated] {
                let (_, _, p, _) = run_with_inspection_lifecycle(
                    3.5,
                    None,
                    IMU_DELAY,
                    3,
                    None,
                    (
                        MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                        Some(delay),
                    ),
                    Some((state, false, true)),
                );
                let probes: Vec<_> = p.probes.iter().filter(|p| p.camera == 2).collect();
                assert_eq!(
                    probes.len(),
                    usize::from(state == State::Ended),
                    "{state:?}, {delay}"
                );
                if let Some(probe) = probes.first() {
                    assert_eq!(probe.identity_epoch, (1 << 32) | 1);
                }
            }
        }
    }

    #[test]
    fn invalidation_retracts_already_queued_placement_probes() {
        let (_, _, mut p, _) = run_with_inspection_lifecycle(
            3.5,
            None,
            IMU_DELAY,
            3,
            None,
            (
                MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                Some(1_000_000_000),
            ),
            Some((State::Ended, false, true)),
        );
        let probe = p.probes.iter().find(|p| p.camera == 2).unwrap().clone();
        p.probing[HAND_RIGHT].push(PendingProbe {
            t_e: 0,
            camera: 2,
            identity_epoch: probe.identity_epoch,
            blobs: probe
                .blobs
                .iter()
                .zip(&probe.labels)
                .map(|(&xy, &led_id)| Blob { xy, led_id })
                .collect(),
        });
        let mut event = crate::engine::InspectionIdentity {
            serial: serial(2),
            epoch: probe.identity_epoch,
            device_id: DEVICE_RIGHT,
            state: crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED,
        };
        p.inspection_identity(&event);
        assert_eq!(p.probing[HAND_RIGHT].len(), 1);
        assert_eq!(p.probes.len(), 1);
        event.state = crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED;
        p.inspection_identity(&event);
        assert!(p.probing[HAND_RIGHT].is_empty());
        assert!(p.probes.is_empty());
        p.cancel_inspection("SENSOR2");
        p.begin_inspection("SENSOR2");
        assert!(!p.identity_lifetimes(2)[HAND_RIGHT].permits(probe.identity_epoch));
    }

    #[test]
    fn lost_lifecycle_events_clear_residual_history() {
        let (_, _, mut p, _) = run_with_inspection_lifecycle(
            3.5,
            None,
            IMU_DELAY,
            3,
            None,
            (
                MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                Some(1_000_000_000),
            ),
            Some((State::Ended, false, false)),
        );
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            1
        );
        let mut mailbox = super::super::epochs::Mailbox::default();
        mailbox.register([("SENSOR2".into(), 1)]);
        let epoch = (1 << 32) | 1;
        // A stalled consumer: normal ends leave nothing to deliver, so only invalidations of
        // later epochs can fill the mailbox, which forgets the oldest behind its watermark.
        for offset in 0..4096 {
            mailbox.note(
                &crate::engine::InspectionIdentity {
                    serial: serial(2),
                    epoch: epoch + offset,
                    device_id: DEVICE_RIGHT,
                    state: if offset < 2048 {
                        crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED
                    } else {
                        crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED
                    },
                },
                1,
            );
        }
        let updates = mailbox.take();
        assert!(updates[0].1[HAND_RIGHT].forgotten_through >= epoch);
        p.inspection_lifecycle("SENSOR2", &updates[0].1);
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            0
        );
    }

    #[test]
    fn counter_overflow_retracts_residual_history_and_leaves_a_tombstone() {
        let mut observed = Evidence::default();
        let mut lifetimes = Evidence::default();
        let mut agreement = CameraAgreement {
            observed_checks: 100,
            observed_misses: 0,
            samples: 100,
            median_px: 0.9,
            bias_px: Vector2::new(0.9, 0.0),
            ..Default::default()
        };
        for epoch in 1..=1024 {
            observed.count(
                epoch,
                Checks {
                    checks: 1,
                    misses: 0,
                },
            );
        }
        let overflow = count_observed(
            &mut observed,
            &mut lifetimes,
            &mut agreement,
            1025,
            Checks {
                checks: 1,
                misses: 0,
            },
        );
        assert!(overflow);
        assert_eq!(agreement.observed_checks, 0);
        assert_eq!(agreement.samples, 0);
        assert!(!lifetimes.permits(1));
        lifetimes.note(1, State::Started);
        assert!(
            !lifetimes.permits(1),
            "a delayed notice cannot revive lost evidence"
        );
        assert!(lifetimes.permits(1025));
    }

    #[test]
    fn locally_forgotten_lifetimes_clear_residual_history() {
        let (_, _, mut p, _) = run_with_inspection_lifecycle(
            3.5,
            None,
            IMU_DELAY,
            3,
            None,
            (
                MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                Some(1_000_000_000),
            ),
            Some((State::Ended, false, false)),
        );
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            1
        );
        let epoch = (1 << 32) | 1;
        let notice = |offset, state| crate::engine::InspectionIdentity {
            serial: serial(2),
            epoch: epoch + offset,
            device_id: DEVICE_RIGHT,
            state,
        };
        // Normal ends can never be retracted, so any number of them keeps nothing.
        for offset in 1..=2048 {
            p.inspection_identity(&notice(offset, crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED));
            p.inspection_identity(&notice(offset, crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED));
        }
        assert_eq!(p.identity_lifetimes(2)[HAND_RIGHT], Evidence::default());
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            1
        );
        assert_eq!(p.lifecycle_overflows, 0);
        // Individual notices do not overflow the mailbox; one search with more tombstones
        // than the bound still forgets the oldest behind a watermark.
        for offset in 2049..=2049 + 1024 {
            p.inspection_identity(&notice(
                offset,
                crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED,
            ));
        }
        assert_eq!(
            p.identity_lifetimes(2)[HAND_RIGHT].forgotten_through,
            epoch + 2049
        );
        assert_eq!(
            p.tracker(HAND_RIGHT).unwrap().agreement[2].observed_checks,
            0
        );
        assert_eq!(p.lifecycle_overflows, 1);
    }

    /// A long engine session ends many correspondences normally, and none of them can be
    /// retracted any more. A knocked sensor whose identity starts afresh in each window must
    /// still be judged moved, without an overflow or a reset of its agreement.
    #[test]
    fn normally_ended_epochs_of_a_long_session_leave_no_lifecycle_state() {
        use super::super::repose;
        for hand in 0..2 {
            let device = if hand == HAND_LEFT {
                DEVICE_LEFT
            } else {
                DEVICE_RIGHT
            };
            let mut p = Pipeline::new(Default::default());
            for i in 0..3 {
                p.sensor(
                    &format!("SENSOR{i}"),
                    synth::camera_model(),
                    Isometry3::identity(),
                );
            }
            p.body(device, synth::touch_leds(), Vector3::zeros());
            let held = CameraAgreement {
                observed_checks: 300,
                samples: 300,
                median_px: 0.4,
                bias_px: Vector2::new(0.3, 0.0),
                ..Default::default()
            };
            p.trackers[hand].as_mut().unwrap().agreement[2] = held;
            let notice = |epoch, state| crate::engine::InspectionIdentity {
                serial: serial(2),
                epoch,
                device_id: device,
                state,
            };
            // Earlier inspections and placements: every break started and ended an epoch.
            for epoch in 1..=1100 {
                p.inspection_identity(&notice(epoch, crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED));
                p.inspection_identity(&notice(epoch, crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED));
            }
            let mut monitor = repose::Monitor::new(repose::WINDOW_NS);
            let agreement = |w: u64, observed: (u64, u64)| {
                ["A", "B", "SENSOR2"]
                    .into_iter()
                    .map(|serial| {
                        let c = serial == "SENSOR2";
                        let mut hands = [CameraAgreement::default(); 2];
                        hands[hand] = CameraAgreement {
                            checks: 100 * w,
                            misses: if c { 100 * w } else { 0 },
                            observed_checks: if c { observed.0 } else { 100 * w },
                            observed_misses: if c { observed.1 } else { 0 },
                            samples: if c { 0 } else { 100 * w },
                            median_px: 0.1,
                            bias_px: Vector2::zeros(),
                        };
                        (serial.to_string(), hands)
                    })
                    .collect::<Vec<_>>()
            };
            let mut observed = (0, 0);
            for w in 0..=4 {
                let mut count = |p: &mut Pipeline, epoch, checks, misses| {
                    p.observed_evidence.get_mut(&2).unwrap()[hand]
                        .count(epoch, Checks { checks, misses });
                    observed.0 += checks;
                    observed.1 += misses;
                };
                if w == 3 {
                    // Ordinary matching continues beside the inspection's fresh identity.
                    count(&mut p, 0, 20, 0);
                    p.inspection_identity(&notice(
                        1101,
                        crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED,
                    ));
                    count(&mut p, 1101, 50, 50);
                } else if w == 4 {
                    p.inspection_identity(&notice(1101, crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED));
                    p.inspection_identity(&notice(
                        1102,
                        crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED,
                    ));
                    count(&mut p, 1102, 30, 30);
                }
                monitor.lifecycle("SENSOR2", &p.identity_lifetimes(2));
                monitor.observed_evidence("SENSOR2", &p.observed_evidence("SENSOR2"));
                let changes = monitor.update(1 + w * repose::WINDOW_NS, &agreement(w, observed));
                assert_eq!(
                    changes,
                    match w {
                        2 => vec![repose::Change::Inspect("SENSOR2".into())],
                        4 => {
                            // ordinary matching's 20 checks count beside both identities'
                            let mut decided = [None; 2];
                            decided[hand] = Some((
                                Checks {
                                    checks: 100,
                                    misses: 80,
                                },
                                2,
                            ));
                            vec![repose::Change::Moved {
                                serial: "SENSOR2".into(),
                                by: repose::MovedBy::Inspection(decided),
                            }]
                        }
                        _ => vec![],
                    },
                    "hand {hand}, window {w}"
                );
                if w == 2 {
                    p.begin_inspection("SENSOR2");
                }
            }
            assert_eq!(p.lifecycle_overflows, 0, "hand {hand}");
            assert_eq!(
                p.tracker(hand).unwrap().agreement[2],
                held,
                "a normal end cannot reset agreement"
            );
            assert_eq!(p.identity_lifetimes(2), <[Evidence; 2]>::default());
        }
    }

    /// The engine acknowledges a restored pose only after delivering every frame it tagged.
    /// The tombstone outlives those still queued then, however many epochs ended normally
    /// around it, and retires without moving the watermark.
    #[test]
    fn a_tombstone_outlives_the_frames_queued_at_restoration() {
        let (_, _, mut p, _) = run_with_inspection_lifecycle(
            3.5,
            None,
            IMU_DELAY,
            3,
            None,
            (
                MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                Some(1_000_000_000),
            ),
            Some((State::Invalidated, false, true)),
        );
        let invalid = (1 << 32) | 1;
        for epoch in (invalid - 1500..invalid).chain(invalid + 1..invalid + 1500) {
            for state in [
                crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED,
                crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED,
            ] {
                p.inspection_identity(&crate::engine::InspectionIdentity {
                    serial: serial(2),
                    epoch,
                    device_id: DEVICE_RIGHT,
                    state,
                });
            }
        }
        let lifetimes = &p.identity_lifetimes(2)[HAND_RIGHT];
        assert_eq!(
            lifetimes.epochs.keys().copied().collect::<Vec<_>>(),
            [invalid]
        );
        assert_eq!(lifetimes.forgotten_through, 0);
        let host = p.latest(HAND_RIGHT).unwrap().host_ns;
        let frame = |epoch: u64, at: u64| {
            let mut info = FrameInfo {
                serial: serial(2),
                frame_start_host_ns: at,
                exposure_valid: 1,
                exposure_hmd_ts: hmd_us(at),
                n_devices: 1,
                ..Default::default()
            };
            info.devices[0].device_id = DEVICE_RIGHT;
            info.devices[0].match_flags = MATCH_GOOD | crate::engine::MATCH_INSPECTION_IDENTITY;
            info.devices[0].identity_epoch_lo = epoch as u32;
            info.devices[0].identity_epoch_hi = (epoch >> 32) as u32;
            info
        };
        let blobs = [EngineBlob {
            x: 600.0,
            y: 400.0,
            width: 3,
            height: 3,
            area: 9,
            led_id: (DEVICE_RIGHT << 8) | 1,
        }];
        let probing = |p: &Pipeline| {
            p.probing[HAND_RIGHT]
                .iter()
                .map(|q| q.identity_epoch)
                .collect::<Vec<_>>()
        };
        let before = probing(&p);
        assert!(!before.contains(&invalid));
        // A frame delivered before the acknowledgement is still rejected, and one of them
        // queued for tracking before the invalidation has not been consumed yet.
        p.frame(&frame(invalid, host - 200_000_000), &blobs);
        assert_eq!(probing(&p), before);
        let cam = *p.camera("SENSOR2").unwrap();
        let valid = invalid + 2000;
        for epoch in [valid, invalid] {
            p.pending[HAND_RIGHT].push(Pending {
                t_e: u64::MAX,
                exposure_hmd_ns: host,
                exposure_host_ns: host,
                frame_start_host_ns: host,
                camera: 2,
                cam,
                blobs: Vec::new(),
                engine: None,
                identity_epoch: Some(epoch),
            });
        }
        // At the acknowledgement, a frame of each epoch still waits in the daemon's queue. The
        // retracted one goes before the tombstone retires: nothing would reject it after.
        let queued = [
            frame(invalid, host - 150_000_000),
            frame(valid, host - 100_000_000),
        ];
        let kept: Vec<_> = queued.iter().filter(|info| !p.retracts(info)).collect();
        assert_eq!(kept.len(), 1);
        p.retire_identities("SENSOR2");
        assert!(!p.retracts(&queued[0]));
        for info in kept {
            p.frame(info, &blobs);
        }
        assert_eq!(probing(&p), [before, vec![valid]].concat());
        assert_eq!(
            p.pending[HAND_RIGHT]
                .iter()
                .map(|q| q.identity_epoch)
                .collect::<Vec<_>>(),
            [Some(valid)]
        );
        assert_eq!(p.identity_lifetimes(2), <[Evidence; 2]>::default());
        assert!(p.observed_evidence("SENSOR2")[HAND_RIGHT].epochs.is_empty());
    }

    /// Consumers get each new tombstone or watermark once: nothing for starts, normal ends or
    /// a tombstone the pipeline already holds.
    #[test]
    fn lifecycle_changes_are_handed_over_once() {
        let mut p = Pipeline::new(Default::default());
        for i in 0..2 {
            p.sensor(
                &format!("SENSOR{i}"),
                synth::camera_model(),
                Isometry3::identity(),
            );
        }
        let notice = |epoch, state| crate::engine::InspectionIdentity {
            serial: serial(1),
            epoch,
            device_id: DEVICE_LEFT,
            state,
        };
        for epoch in 1..=100 {
            p.inspection_identity(&notice(epoch, crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED));
            p.inspection_identity(&notice(epoch, crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED));
        }
        assert!(p.take_lifecycle_changes().is_empty());
        for _ in 0..2 {
            p.inspection_identity(&notice(50, crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED));
        }
        let changes = p.take_lifecycle_changes();
        assert_eq!(changes.len(), 1);
        assert_eq!(changes[0].0, 1);
        assert_eq!(
            changes[0].1[HAND_LEFT]
                .epochs
                .keys()
                .copied()
                .collect::<Vec<_>>(),
            [50]
        );
        assert!(changes[0].1[HAND_RIGHT].epochs.is_empty());
        p.inspection_identity(&notice(50, crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED));
        assert!(p.take_lifecycle_changes().is_empty());
    }

    #[test]
    fn invalidation_after_mailbox_extraction_prevents_movement() {
        use super::super::{epochs, repose};
        use std::sync::{Arc, Barrier, Mutex};
        for hand in 0..2 {
            let mut p = Pipeline::new(Default::default());
            p.sensor("SENSOR2", synth::camera_model(), Isometry3::identity());
            p.begin_inspection("SENSOR2");
            let mut monitor = repose::Monitor::new(repose::WINDOW_NS);
            let agreement = |w: u64, observed| {
                ["A", "B", "SENSOR2"]
                    .into_iter()
                    .map(|serial| {
                        let mut hands = [super::super::tracker::CameraAgreement::default(); 2];
                        hands[hand] = super::super::tracker::CameraAgreement {
                            checks: 100 * w,
                            misses: if serial == "SENSOR2" { 100 * w } else { 0 },
                            observed_checks: if serial == "SENSOR2" {
                                observed
                            } else {
                                100 * w
                            },
                            observed_misses: if serial == "SENSOR2" { observed } else { 0 },
                            samples: if serial == "SENSOR2" { 0 } else { 100 * w },
                            median_px: 0.1,
                            bias_px: Vector2::zeros(),
                        };
                        (serial.to_string(), hands)
                    })
                    .collect::<Vec<_>>()
            };
            for w in 0..=3 {
                if w == 3 {
                    p.observed_evidence.get_mut(&0).unwrap()[hand].count(
                        1,
                        Checks {
                            checks: 50,
                            misses: 50,
                        },
                    );
                }
                monitor.observed_evidence("SENSOR2", &p.observed_evidence("SENSOR2"));
                let changes = monitor.update(
                    1 + w * repose::WINDOW_NS,
                    &agreement(w, if w == 3 { 50 } else { 0 }),
                );
                assert_eq!(
                    changes,
                    if w == 2 {
                        vec![repose::Change::Inspect("SENSOR2".into())]
                    } else {
                        vec![]
                    }
                );
            }
            p.observed_evidence.get_mut(&0).unwrap()[hand].count(
                2,
                Checks {
                    checks: 30,
                    misses: 30,
                },
            );
            let mailbox = Arc::new(Mutex::new(epochs::Mailbox::default()));
            mailbox.lock().unwrap().register([("SENSOR2".into(), 1)]);
            // The radio loop extracted its mailbox, then tracking ran while a native callback arrived.
            assert!(mailbox.lock().unwrap().take().is_empty());
            let barrier = Arc::new(Barrier::new(2));
            std::thread::scope(|scope| {
                let (incoming, ready) = (Arc::clone(&mailbox), Arc::clone(&barrier));
                scope.spawn(move || {
                    incoming.lock().unwrap().note(
                        &crate::engine::InspectionIdentity {
                            serial: serial(2),
                            epoch: 2,
                            device_id: if hand == HAND_LEFT {
                                DEVICE_LEFT
                            } else {
                                DEVICE_RIGHT
                            },
                            state: crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED,
                        },
                        1,
                    );
                    ready.wait();
                });
                barrier.wait();
                let changes = epochs::commit(&mailbox, &mut p, |pipe| {
                    monitor.observed_evidence("SENSOR2", &pipe.observed_evidence("SENSOR2"));
                    monitor.update(1 + 4 * repose::WINDOW_NS, &agreement(4, 80))
                });
                assert!(
                    changes.is_empty(),
                    "late invalidation must precede verdict: {changes:?}"
                );
                assert!(!monitor.handed_over("SENSOR2"));
                epochs::commit(&mailbox, &mut p, |_| {
                    assert!(
                        mailbox.try_lock().is_err(),
                        "lifecycle callbacks cannot interleave with commitment"
                    );
                });
            });
        }
    }

    enum Ev {
        Hmd(u64, u32),
        Imu(u64, u64, Vector3<f64>, Vector3<f64>),
        Frame(Box<FrameInfo>, Vec<EngineBlob>),
        Search(Box<FrameInfo>),
        Identity(crate::engine::InspectionIdentity),
    }

    /// A Touch swept for `seconds`, its IMU silent in `gap`: every output while tracking (host
    /// time, position error), and whether a pose from before the gap was still published after it.
    fn run(seconds: f64, gap: Option<(f64, f64)>) -> (Vec<(f64, f64)>, bool) {
        run_with(seconds, gap, IMU_DELAY)
    }

    /// As `run`, with the radio link's fastest delay `imu_delay`. Errors are against the truth at
    /// the published stamp less the headset link's delay: stamps are meant to be the motion's own
    /// time, as near as the headset's clock can tell it.
    fn run_with(seconds: f64, gap: Option<(f64, f64)>, imu_delay: u64) -> (Vec<(f64, f64)>, bool) {
        let (errors, stale, _, _) =
            run_with_sensors(seconds, gap, imu_delay, 3, None, MATCH_GOOD | MATCH_STRONG);
        (errors, stale)
    }

    thread_local! {
        /// Per published sample of the last simulation on this thread: |error| of the linear
        /// velocity against the model origin's true velocity and against the IMU's, and of the
        /// body rate the driver hands SteamVR (gyro less bias) against the true body rate.
        static MOTION_ERRORS: std::cell::RefCell<Vec<[f64; 3]>> = const { std::cell::RefCell::new(Vec::new()) };
    }

    /// The published linear velocity is the reported point's (the model origin, which the pose
    /// places), not the IMU's, and the gyro less the filter's bias is the true body rate.
    #[test]
    fn the_published_velocities_are_the_reported_points_and_the_body_rate() {
        MOTION_ERRORS.with(|m| m.borrow_mut().clear());
        let _ = run(5.0, None);
        let m = MOTION_ERRORS.with(|m| m.take());
        let late = &m[m.len() / 2..];
        let median = |k: usize| {
            let mut v: Vec<f64> = late.iter().map(|e| e[k]).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        let (origin, imu, rate) = (median(0), median(1), median(2));
        assert!(late.len() > 1000, "{}", late.len());
        assert!(
            origin < 0.02 && origin < imu / 2.0,
            "origin {origin} imu {imu} m/s"
        );
        assert!(rate < 0.02, "body rate {rate} rad/s");
    }

    type Simulation = (
        Vec<(f64, f64)>,
        bool,
        Pipeline,
        crate::calib::file::CalibrationFile,
    );

    fn run_with_sensors(
        seconds: f64,
        gap: Option<(f64, f64)>,
        imu_delay: u64,
        camera_count: usize,
        recording: Option<&crate::recorder::Recorder>,
        match_flags: u32,
    ) -> Simulation {
        run_with_inspection(
            seconds,
            gap,
            imu_delay,
            camera_count,
            recording,
            (match_flags, None),
        )
    }

    fn run_with_inspection(
        seconds: f64,
        gap: Option<(f64, f64)>,
        imu_delay: u64,
        camera_count: usize,
        recording: Option<&crate::recorder::Recorder>,
        frame_mode: (u32, Option<u64>),
    ) -> Simulation {
        run_with_inspection_lifecycle(
            seconds,
            gap,
            imu_delay,
            camera_count,
            recording,
            frame_mode,
            None,
        )
    }

    fn run_with_inspection_lifecycle(
        seconds: f64,
        gap: Option<(f64, f64)>,
        imu_delay: u64,
        camera_count: usize,
        recording: Option<&crate::recorder::Recorder>,
        frame_mode: (u32, Option<u64>),
        lifecycle: Option<(State, bool, bool)>,
    ) -> Simulation {
        let mut rng = Rng::new(5);
        let motion = Motion::random(&mut rng, Vector3::new(0.0, 1.0, 0.0));
        run_moving(
            (rng, motion),
            seconds,
            gap,
            imu_delay,
            camera_count,
            recording,
            frame_mode,
            lifecycle,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn run_moving(
        (mut rng, motion): (Rng, Motion),
        seconds: f64,
        gap: Option<(f64, f64)>,
        imu_delay: u64,
        camera_count: usize,
        recording: Option<&crate::recorder::Recorder>,
        frame_mode: (u32, Option<u64>),
        lifecycle: Option<(State, bool, bool)>,
    ) -> Simulation {
        let (match_flags, inspection_delay) = frame_mode;
        use crate::recorder::{self, as_bytes, slice_bytes};
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cams: Vec<Isometry3<f64>> = [
            (Vector3::new(-2.0, 2.3, 1.8), true),
            (Vector3::new(2.0, 2.3, 1.8), false),
            (Vector3::new(0.3, 2.4, -2.2), true),
            (Vector3::new(-1.5, 2.2, -1.7), false),
            (Vector3::new(1.5, 2.2, -1.7), true),
        ]
        .iter()
        .take(camera_count)
        .map(|&(p, flip)| synth::look_at(p, target, flip))
        .collect();
        let model = synth::camera_model();
        // the clocks map with each link's fastest delay, so the exposure lands that much off:
        // the offset makes it exact here
        let mut p = Pipeline::new(Options {
            exposure_offset_ns: imu_delay as i64 - HMD_DELAY as i64,
            trace: recording.is_some(),
            ..Options::default()
        });
        let mut calibration = crate::calib::file::CalibrationFile::example();
        calibration.sensors.clear();
        for (i, w) in cams.iter().enumerate() {
            let calibrated = if inspection_delay.is_some() && i == 2 {
                let mut moved = nalgebra::Translation3::new(0.4, 0.0, 0.0) * w;
                moved.rotation *= nalgebra::UnitQuaternion::from_axis_angle(
                    &Vector3::y_axis(),
                    20f64.to_radians(),
                );
                moved
            } else {
                *w
            };
            p.sensor(&format!("SENSOR{i}"), model, calibrated);
            let (orient_xyzw, pos) = crate::calib::iso_to_xyzw(w);
            calibration.sensors.push(crate::calib::file::SensorEntry {
                serial: format!("SENSOR{i}"),
                orient_xyzw,
                pos,
                rms_px: 0.0,
                observations: 1,
            });
            if let Some(rec) = recording {
                let sensor = recorder::SensorInfo {
                    serial: serial(i),
                    width: model.width as i32,
                    height: model.height as i32,
                    fx: model.fx as f32,
                    fy: model.fy as f32,
                    cx: model.cx as f32,
                    cy: model.cy as f32,
                    k: model.k.map(|v| v as f32),
                    ..Default::default()
                };
                rec.write(recorder::SENSOR_INFO, H0, &[as_bytes(&sensor)]);
            }
        }
        if let Some(rec) = recording {
            let model: Vec<_> = leds
                .iter()
                .map(|l| recorder::LedEntry {
                    pos: l.pos.map(|v| v as f32).into(),
                    dir: l.dir.map(|v| v as f32).into(),
                })
                .collect();
            rec.write(
                recorder::LED_MODEL,
                H0,
                &[
                    &recorder::led_model_prefix(DEVICE_RIGHT, model.len()),
                    slice_bytes(&model),
                ],
            );
        }
        p.body(crate::calib::DEVICE_RIGHT, leds.clone(), imu_pos);
        let mut evs: Vec<(u64, Ev)> = Vec::new();
        let end = H0 + (seconds * 1e9) as u64;
        let mut h = H0;
        while h < end {
            let mut d = [0u8; 64];
            d[0] = HMD_SENSORS_REPORT;
            d[8..12].copy_from_slice(&hmd_us(h).to_le_bytes());
            evs.push((
                h + HMD_DELAY + rng.range(0.0, 1e6) as u64,
                Ev::Hmd(h + HMD_DELAY, hmd_us(h)),
            ));
            h += 1_000_000;
        }
        let mut h = H0 + 2_000_000;
        while h < end {
            let t = (h - H0) as f64 * 1e-9;
            if !gap.is_some_and(|(a, b)| t >= a && t < b) {
                let recv = h + imu_delay + rng.range(0.0, 1e6) as u64;
                let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
                evs.push((recv, Ev::Imu(h - C0, recv, motion.gyro(t), accel)));
            }
            h += 2_000_000;
        }
        let mut k = 0u32;
        let mut e = H0 + 10_000_000;
        while e < end {
            let t = (e - H0) as f64 * 1e-9;
            let pose = motion.pose(t);
            for (c, w) in cams.iter().enumerate() {
                let cam_from_obj = w.inverse() * pose;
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
                        let uv = model.project(&pc.coords)?;
                        Some(EngineBlob {
                            x: (uv.x + rng.gauss() * 0.2) as f32,
                            y: (uv.y + rng.gauss() * 0.2) as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: (1 << 8) | i as i32,
                        })
                    })
                    .collect();
                let mut info = FrameInfo {
                    serial: serial(c),
                    frame_start_host_ns: e,
                    exposure_valid: 1,
                    exposure_count: k,
                    exposure_hmd_ts: hmd_us(e),
                    n_devices: 1,
                    ..Default::default()
                };
                let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
                info.devices[0].device_id = crate::calib::DEVICE_RIGHT;
                info.devices[0].match_flags = match_flags;
                info.devices[0].pose_valid = 1;
                info.devices[0].cam_orient = o;
                info.devices[0].cam_pos = q;
                if let Some(delay) = inspection_delay.filter(|_| c == 2) {
                    // A single outstanding cold search, after two peers establish the track.
                    if k == 104 {
                        assert!(
                            blobs.len() >= 5,
                            "a successful cold search needs labels: {}",
                            blobs.len()
                        );
                        info.devices[0].identity_epoch_lo = 1;
                        info.devices[0].identity_epoch_hi = 1;
                        if let Some((state, _, _)) = lifecycle {
                            evs.push((
                                e + 25_000_000 + delay - 1,
                                Ev::Identity(crate::engine::InspectionIdentity {
                                    serial: info.serial,
                                    epoch: (1 << 32) | 1,
                                    device_id: DEVICE_RIGHT,
                                    state: match state {
                                        State::Started => {
                                            crate::ffi::OHMD_CV1TOUCH_IDENTITY_STARTED
                                        }
                                        State::Ended => crate::ffi::OHMD_CV1TOUCH_IDENTITY_ENDED,
                                        State::Invalidated => {
                                            crate::ffi::OHMD_CV1TOUCH_IDENTITY_INVALIDATED
                                        }
                                    },
                                }),
                            ));
                        }
                        evs.push((e + 25_000_000, Ev::Search(Box::new(info))));
                        evs.push((e + 25_000_000 + delay, Ev::Frame(Box::new(info), blobs)));
                    }
                } else {
                    evs.push((
                        e + 25_000_000 + c as u64 * 1_000_000,
                        Ev::Frame(Box::new(info), blobs),
                    ));
                }
            }
            k += 1;
            e += (1e9 / 52.0) as u64;
        }
        evs.sort_by_key(|e| e.0);
        let (mut errors, mut stale) = (Vec::new(), false);
        for (at, ev) in evs {
            match ev {
                Ev::Hmd(host, us) => {
                    if let Some(rec) = recording {
                        let mut report = [0u8; 64];
                        report[0] = HMD_SENSORS_REPORT;
                        report[8..12].copy_from_slice(&us.to_le_bytes());
                        rec.write(recorder::RAW_REPORT, host, &[&0u32.to_le_bytes(), &report]);
                    }
                    p.hmd_clock_sample(host, us);
                }
                Ev::Identity(event) => {
                    if let Some(rec) = recording {
                        rec.write(recorder::INSPECTION_IDENTITY, at, &[as_bytes(&event)]);
                    }
                    p.inspection_identity(&event);
                    if lifecycle.is_some_and(|(_, cancel, _)| cancel) {
                        p.cancel_inspection(&cstr_field(&event.serial));
                    }
                }
                Ev::Search(info) => {
                    p.begin_inspection(&cstr_field(&info.serial));
                    p.hold_inspection(&info, 30_000_000_000);
                    if lifecycle.is_some_and(|(_, _, probe)| probe) {
                        p.probe(&cstr_field(&info.serial), true);
                    }
                }
                Ev::Frame(info, blobs) => {
                    if let Some(rec) = recording {
                        rec.write(
                            recorder::FRAME_OBS,
                            at,
                            &[as_bytes(&*info), slice_bytes(&blobs)],
                        );
                    }
                    p.frame(&info, &blobs);
                }
                Ev::Imu(dev, recv, gyro, accel) => {
                    if let Some(rec) = recording {
                        let state = crate::shm::ControllerState {
                            device_time_ns: dev,
                            received_host_ns: recv,
                            imu_gyro: gyro.map(|v| v as f32).into(),
                            imu_accel: accel.map(|v| v as f32).into(),
                            ..Default::default()
                        };
                        rec.write(
                            recorder::CONTROLLER_STATE,
                            recv,
                            &[
                                &(HAND_RIGHT as u32).to_le_bytes(),
                                &0u32.to_le_bytes(),
                                as_bytes(&state),
                            ],
                        );
                    }
                    let s = p.imu(HAND_RIGHT, dev, recv, gyro, accel);
                    let t = (at - H0) as f64 * 1e-9;
                    // stale: something stamped before the gap still published after it
                    if let (Some((_, b)), Some(l)) = (gap, p.latest(HAND_RIGHT)) {
                        if t >= b && l.host_ns < H0 + (b * 1e9) as u64 {
                            stale = true;
                        }
                    }
                    if let Some(s) = s {
                        let tt = (s.host_ns - HMD_DELAY - H0) as f64 * 1e-9;
                        let truth = motion.pose(tt);
                        // the published motion against the truth's: see
                        // `the_published_velocities_are_the_reported_points_and_the_body_rate`
                        let h = 1e-4;
                        let at = |lever: Vector3<f64>| {
                            (motion.pose(tt + h) * nalgebra::Point3::from(lever)
                                - motion.pose(tt - h) * nalgebra::Point3::from(lever))
                                / (2.0 * h)
                        };
                        MOTION_ERRORS.with(|m| {
                            m.borrow_mut().push([
                                (s.output.vel - at(Vector3::zeros())).norm(),
                                (s.output.vel - at(imu_pos)).norm(),
                                (s.gyro - s.gyro_bias - motion.gyro(tt)).norm(),
                            ])
                        });
                        errors.push((
                            t,
                            (s.output.world_from_model.translation.vector
                                - truth.translation.vector)
                                .norm(),
                        ));
                    }
                }
            }
        }
        (errors, stale, p, calibration)
    }

    /// Cameras 0 and 1 see the right Touch from frame 80 on, the engine rating its poses only
    /// good: camera 0 acquires it alone, provisionally, and camera 1 confirms the track from
    /// the next frame. Probed camera 2 announces a cold search for frame `search`, if any, and
    /// delivers labels for frame `labelled` `delay_ns` after its capture. Radio reports sent
    /// during `stall` (host time from the start) arrive at its end. Returns the pipeline, and
    /// whether the track was still provisional when the search was announced.
    fn run_probed_search(
        search: Option<u32>,
        labelled: u32,
        delay_ns: u64,
        stall: Option<(u64, u64)>,
    ) -> (Pipeline, bool) {
        const FIRST: u32 = 80;
        let mut rng = Rng::new(5);
        let motion = Motion::random(&mut rng, Vector3::new(0.0, 1.0, 0.0));
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cams: Vec<Isometry3<f64>> = [
            (Vector3::new(-2.0, 2.3, 1.8), true),
            (Vector3::new(2.0, 2.3, 1.8), false),
            (Vector3::new(0.3, 2.4, -2.2), true),
        ]
        .iter()
        .map(|&(p, flip)| synth::look_at(p, target, flip))
        .collect();
        let model = synth::camera_model();
        let mut p = Pipeline::new(Options {
            exposure_offset_ns: IMU_DELAY as i64 - HMD_DELAY as i64,
            ..Options::default()
        });
        for (i, w) in cams.iter().enumerate() {
            p.sensor(&format!("SENSOR{i}"), model, *w);
        }
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        p.probe("SENSOR2", true);
        let exposure = |k: u32| H0 + 10_000_000 + (f64::from(k) * 1e9 / 52.0) as u64;
        let end = exposure(labelled) + delay_ns + 500_000_000;
        let mut evs: Vec<(u64, Ev)> = Vec::new();
        let mut h = H0;
        while h < end {
            evs.push((
                h + HMD_DELAY + rng.range(0.0, 1e6) as u64,
                Ev::Hmd(h + HMD_DELAY, hmd_us(h)),
            ));
            h += 1_000_000;
        }
        let mut h = H0 + 2_000_000;
        while h < end {
            let t = (h - H0) as f64 * 1e-9;
            let mut recv = h + IMU_DELAY + rng.range(0.0, 1e6) as u64;
            if let Some((from, to)) = stall {
                if (H0 + from..H0 + to).contains(&recv) {
                    recv = H0 + to;
                }
            }
            let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
            evs.push((recv, Ev::Imu(h - C0, recv, motion.gyro(t), accel)));
            h += 2_000_000;
        }
        let mut k = FIRST;
        while exposure(k) + 25_000_000 < end {
            let e = exposure(k);
            let pose = motion.pose((e - H0) as f64 * 1e-9);
            for (c, w) in cams.iter().enumerate() {
                let cam_from_obj = w.inverse() * pose;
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
                        let uv = model.project(&pc.coords)?;
                        Some(EngineBlob {
                            x: (uv.x + rng.gauss() * 0.2) as f32,
                            y: (uv.y + rng.gauss() * 0.2) as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: (DEVICE_RIGHT << 8) | i as i32,
                        })
                    })
                    .collect();
                let mut info = FrameInfo {
                    serial: serial(c),
                    frame_start_host_ns: e,
                    exposure_valid: 1,
                    exposure_count: k,
                    exposure_hmd_ts: hmd_us(e),
                    n_devices: 1,
                    ..Default::default()
                };
                let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
                info.devices[0].device_id = DEVICE_RIGHT;
                info.devices[0].match_flags = MATCH_GOOD;
                info.devices[0].pose_valid = 1;
                info.devices[0].cam_orient = o;
                info.devices[0].cam_pos = q;
                match c {
                    0 => evs.push((e + 25_000_000, Ev::Frame(Box::new(info), blobs))),
                    1 if k > FIRST => evs.push((e + 26_000_000, Ev::Frame(Box::new(info), blobs))),
                    2 => {
                        if search == Some(k) {
                            // after camera 0's frame of this exposure, before camera 1's
                            evs.push((e + 25_500_000, Ev::Search(Box::new(info))));
                        }
                        if k == labelled {
                            assert!(blobs.len() >= 5, "the search found the controller");
                            info.devices[0].match_flags |= crate::engine::MATCH_INSPECTION_IDENTITY;
                            info.devices[0].identity_epoch_lo = 1;
                            evs.push((e + 25_000_000 + delay_ns, Ev::Frame(Box::new(info), blobs)));
                        }
                    }
                    _ => {}
                }
            }
            k += 1;
        }
        evs.sort_by_key(|e| e.0);
        let mut provisional = false;
        for (_, ev) in evs {
            match ev {
                Ev::Hmd(host, us) => p.hmd_clock_sample(host, us),
                Ev::Imu(dev, recv, gyro, accel) => {
                    p.imu(HAND_RIGHT, dev, recv, gyro, accel);
                }
                Ev::Frame(info, blobs) => p.frame(&info, &blobs),
                Ev::Search(info) => {
                    let tr = p.tracker(HAND_RIGHT).unwrap();
                    provisional = tr.stats.good_acquisitions == 1 && !tr.tracking();
                    p.hold_inspection(&info, 30_000_000_000);
                }
                Ev::Identity(_) => unreachable!(),
            }
        }
        (p, provisional)
    }

    /// A held prior stands in for the history only for a track its peers confirmed, as for
    /// held evidence: a search announced while one sensor alone had the controller supplies no
    /// placement probe, even once a second sensor has confirmed that track.
    #[test]
    fn a_prior_held_while_provisional_supplies_no_probe() {
        for (search, was_provisional, probes) in [(80, true, 0), (90, false, 1)] {
            let (p, provisional) = run_probed_search(Some(search), search, 1_000_000_000, None);
            assert_eq!(provisional, was_provisional, "search at frame {search}");
            let tr = p.tracker(HAND_RIGHT).unwrap();
            assert!(tr.tracking() && tr.stats.unconfirmed_acquisitions == 0);
            assert_eq!(
                p.probes.iter().filter(|q| q.camera == 2).count(),
                probes,
                "search at frame {search}"
            );
        }
    }

    /// Labels whose exposure the controller's IMU has not reached yet wait for it: a radio stall
    /// does not lose them.
    #[test]
    fn probed_labels_ahead_of_the_imu_wait_for_it() {
        // frame 90 is captured 1.741 s in; its labels arrive in the stall's middle
        let stall = Some((1_720_000_000, 1_800_000_000));
        let (p, _) = run_probed_search(None, 90, 2_000_000, stall);
        let probes: Vec<_> = p.probes.iter().filter(|q| q.camera == 2).collect();
        assert_eq!(probes.len(), 1);
        assert_eq!(probes[0].identity_epoch, 1);
        assert_eq!(p.stats(HAND_RIGHT).imu_gaps, 0);
    }

    #[test]
    fn outstanding_searches_keep_exposure_priors_for_multi_second_results() {
        // Native identity survives a disputed camera rotation. The late labels may judge it,
        // but cannot move the live filter through that calibration.
        for delay in [1, 5, 20] {
            let (_, _, mut p, _) = run_with_inspection(
                delay as f64 + 3.0,
                None,
                IMU_DELAY,
                3,
                None,
                (
                    MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                    Some(delay * 1_000_000_000),
                ),
            );
            let tr = p.tracker(HAND_RIGHT).unwrap();
            let a = tr.agreement[2];
            assert_eq!(a.observed_checks, 1, "{delay}s: {a:?}");
            assert_eq!(a.observed_misses, 1, "{delay}s: {a:?}");
            assert_eq!(
                tr.stats.too_old, 1,
                "old labels judge the sensor without fusion"
            );
            assert!(p.inspection_starts[HAND_RIGHT].is_empty());
            p.cancel_inspection("SENSOR2");
            let host = p.latest(HAND_RIGHT).unwrap().host_ns + 20_000_000;
            let stale_start = FrameInfo {
                serial: serial(2),
                exposure_valid: 1,
                exposure_hmd_ts: hmd_us(host),
                ..Default::default()
            };
            p.hold_inspection(&stale_start, 30_000_000_000);
            assert!(
                p.inspection_starts[HAND_RIGHT].is_empty(),
                "cancelled callbacks cannot retain again"
            );
        }
    }

    /// Consume the actual native overlap/revocation outputs, rather than inventing a window
    /// of counters. The one ambiguous exposure cannot demote a sensor; the following rejected
    /// outputs supply no labelled evidence, and the sensor never enters probe collection.
    #[cfg(all(target_os = "linux", feature = "engine"))]
    #[test]
    fn a_crossing_revoked_by_native_identity_does_not_start_placement() {
        use crate::track::repose::{Change, Monitor, WINDOW_NS};
        // Cargo builds only the engine and the driver; the fixture is built here.
        let built = std::process::Command::new("meson")
            .args([
                "compile",
                "-C",
                env!("CV1TOUCH_NATIVE_DIR"),
                "test_inspection_handoff",
            ])
            .output()
            .unwrap();
        assert!(
            built.status.success(),
            "{}{}",
            String::from_utf8_lossy(&built.stdout),
            String::from_utf8_lossy(&built.stderr)
        );
        let output = std::process::Command::new(
            std::path::Path::new(env!("CV1TOUCH_NATIVE_DIR")).join("tests/test_inspection_handoff"),
        )
        .arg("migration-trace")
        .output()
        .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let rows: Vec<Vec<u32>> = String::from_utf8(output.stdout)
            .unwrap()
            .lines()
            .filter_map(|line| line.strip_prefix("crossing "))
            .map(|line| {
                line.split_whitespace()
                    .map(|v| v.parse().unwrap())
                    .collect()
            })
            .filter(|row: &Vec<u32>| row[0] == DEVICE_RIGHT as u32)
            .collect();
        assert_eq!(rows.len(), 4);
        assert_eq!(
            rows.iter().map(|row| row[1]).collect::<Vec<_>>(),
            [1, 0, 0, 0]
        );
        let (_, _, mut p, _) =
            run_with_sensors(3.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
        let before = p.tracker(HAND_RIGHT).unwrap().agreement[2];
        let mut monitor = Monitor::new(WINDOW_NS);
        assert!(monitor.update(1, &p.camera_agreement_by_hand()).is_empty());
        p.begin_inspection("SENSOR2");
        let start = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
        for (k, row) in rows.iter().enumerate() {
            let at = start + (k as u64 + 1) * 20_000_000;
            let host = at + C0;
            p.hmd_clock_sample(host + HMD_DELAY, hmd_us(host));
            p.imu(
                HAND_RIGHT,
                at,
                host + IMU_DELAY,
                Vector3::zeros(),
                Vector3::new(0.0, 9.80665, 0.0),
            );
            // Fresh independent peers make every suspect exposure judgeable.
            for c in 0..3 {
                let tr = p.tracker(HAND_RIGHT).unwrap();
                let camera = p.cams[&format!("SENSOR{c}")].camera;
                let pose = tr.body.world_from_model(&tr.filter_at(at).unwrap().x);
                let camera_pose = camera.world_from_cam.inverse() * pose;
                let blobs: Vec<EngineBlob> = tr
                    .body
                    .leds
                    .iter()
                    .enumerate()
                    .filter_map(|(i, led)| {
                        let point = camera_pose * Point3::from(led.pos);
                        if (camera_pose.rotation * led.dir).dot(&(-point.coords))
                            / point.coords.norm()
                            < 0.3
                        {
                            return None;
                        }
                        let pixel = camera.model.project(&point.coords)?;
                        Some(EngineBlob {
                            x: (pixel.x + if c == 2 { 5.0 } else { 0.0 }) as f32,
                            y: pixel.y as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: if c != 2 || row[3] > 0 {
                                (DEVICE_RIGHT << 8) | i as i32
                            } else {
                                -1
                            },
                        })
                    })
                    .collect();
                assert!(blobs.len() >= 5);
                let mut info = FrameInfo {
                    serial: serial(c),
                    frame_start_host_ns: host,
                    exposure_valid: 1,
                    exposure_hmd_ts: hmd_us(host),
                    n_devices: 1,
                    ..Default::default()
                };
                let (orient, pos) = crate::calib::iso_to_xyzw(&camera_pose);
                info.devices[0].device_id = DEVICE_RIGHT;
                info.devices[0].pose_valid = if c == 2 { row[1] } else { 1 };
                info.devices[0].match_flags = if c == 2 {
                    row[2]
                } else {
                    MATCH_GOOD | MATCH_STRONG
                };
                info.devices[0].cam_orient = orient;
                info.devices[0].cam_pos = pos;
                p.frame(&info, &blobs);
                // Finish the exposure even if clock-fit rounding placed it just beyond the last
                // IMU sample, as normal radio delivery does after the camera callback.
                p.imu(
                    HAND_RIGHT,
                    at + 2_000_000,
                    host + IMU_DELAY + 2_000_000,
                    Vector3::zeros(),
                    Vector3::new(0.0, 9.80665, 0.0),
                );
            }
        }
        let after = p.tracker(HAND_RIGHT).unwrap().agreement[2];
        assert!(p.pending[HAND_RIGHT].is_empty());
        assert_eq!(
            after.observed_checks - before.observed_checks,
            1,
            "before {before:?}; after {after:?}"
        );
        for window in 1..=2 {
            let changes = monitor.update(1 + window * WINDOW_NS, &p.camera_agreement_by_hand());
            assert!(!changes
                .iter()
                .any(|change| matches!(change, Change::Moved { .. })));
        }
        assert!(!monitor.handed_over("SENSOR2"));
        assert!(!p.is_probed("SENSOR2"));
        assert!(p.probes.is_empty());
        assert!(p.probing.iter().all(Vec::is_empty));
    }

    /// The engine's poses reach the tracker rated as the engine rated them: one rated only good
    /// is taken too, and published once a second sensor confirms it.
    #[test]
    fn a_pose_the_engine_rates_only_good_is_tracked_once_confirmed() {
        let (errors, _, p, _) = run_with_sensors(3.0, None, IMU_DELAY, 3, None, MATCH_GOOD);
        let st = p.stats(HAND_RIGHT);
        assert!(
            st.good_acquisitions >= 1 && st.unconfirmed_acquisitions == 0,
            "{st:?}"
        );
        let late: Vec<f64> = errors.iter().filter(|e| e.0 > 1.0).map(|e| e.1).collect();
        assert!(late.len() > 900 && late.iter().all(|e| *e < 5e-3), "{st:?}");
    }

    /// What one sensor alone sees is never published: no tracking sample, and no fix time
    /// either (which the driver would report as a pose in range).
    #[test]
    fn nothing_one_sensor_alone_sees_is_published() {
        let (errors, _, p, _) = run_with_sensors(3.0, None, IMU_DELAY, 1, None, MATCH_GOOD);
        let st = p.stats(HAND_RIGHT);
        assert!(
            errors.is_empty() && st.unconfirmed_acquisitions > 0,
            "{st:?}"
        );
        assert!(
            p.latest(HAND_RIGHT)
                .is_none_or(|s| !s.output.tracking && s.last_fix_host_ns == 0),
            "{st:?}"
        );
    }

    /// A recording of a controller at 6 m/s and 26 rad/s whose radio drops out in mid-swing
    /// replays with the frames after it wakes followed, and is shown where it is.
    #[test]
    fn a_fast_controller_is_acquired_again_in_a_replay() {
        for wakes in [0.95, 1.0, 1.05] {
            let tmp = tempfile::tempdir().unwrap();
            let path = tmp.path().join("cv1t-fast-replay.rec");
            let recorder = crate::recorder::Recorder::new(4 << 20);
            recorder.start(&path, H0).unwrap();
            let motion = Motion::fast(6.0, 26.0);
            let (_, _, p, calibration) = run_moving(
                (Rng::new(5), motion.clone()),
                wakes + 0.4,
                Some((wakes - 0.3, wakes)),
                IMU_DELAY,
                3,
                Some(&recorder),
                (MATCH_GOOD | MATCH_STRONG, None),
                None,
            );
            assert_eq!(recorder.stop().dropped, 0);
            let replay = super::super::replay::replay(
                &path,
                &calibration,
                &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
                &p.opts,
            )
            .unwrap();
            let st = replay.stats[HAND_RIGHT];
            assert_eq!(
                (st.imu_gaps, st.wrong_locks, st.refuted),
                (1, 0, 0),
                "{st:?}"
            );
            let woke = H0 + (wakes * 1e9) as u64;
            let missed = replay
                .events
                .iter()
                .filter(|e| (woke..woke + 100_000_000).contains(&e.exposure_host_ns))
                .filter(|e| e.outcome == Outcome::Missed)
                .count();
            assert!(missed <= 1, "woken at {wakes} s: {missed} frames missed");
            let late: Vec<f64> = replay.hands[HAND_RIGHT]
                .iter()
                .filter(|o| o.t_ns > woke + 100_000_000)
                .map(|o| {
                    let t = (o.t_ns - HMD_DELAY - H0) as f64 * 1e-9;
                    (o.pose.translation.vector - motion.pose(t).translation.vector).norm()
                })
                .collect();
            let worst = late.iter().fold(0.0f64, |a, &b| a.max(b));
            assert!(
                late.len() > 100 && worst < 0.01,
                "woken at {wakes} s: {worst} m"
            );
        }
    }

    #[test]
    fn dynamic_sensors_fifth_camera_survives_recording_and_replay() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("cv1t-five-sensor-replay.rec");
        let recorder = crate::recorder::Recorder::new(4 << 20);
        recorder.start(&path, H0).unwrap();
        let (_, _, p, calibration) = run_with_sensors(
            1.5,
            None,
            IMU_DELAY,
            5,
            Some(&recorder),
            MATCH_GOOD | MATCH_STRONG,
        );
        let stats = recorder.stop();
        assert_eq!(stats.dropped, 0);
        assert_eq!(stats.write_errors, 0);
        let participates = |event: &FrameEvent| {
            event.camera == 4 && matches!(event.outcome, Outcome::Updated(_) | Outcome::Acquired(_))
        };
        assert!(
            p.events.iter().any(participates),
            "fifth sensor never updated pipeline"
        );
        let replay = super::super::replay::replay(
            &path,
            &calibration,
            &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
            &p.opts,
        )
        .unwrap();
        assert_eq!(replay.agreement.len(), 5);
        assert!(
            replay.events.iter().any(participates),
            "fifth sensor never updated replay"
        );
        assert!(!replay.hands[HAND_RIGHT].is_empty());
        let records: Vec<_> = crate::recorder::Reader::open(&path).unwrap().collect();
        // A dongle recording carries RADIO_CLOCK instead of source-0 RAW_REPORT and must replay
        // identically without skipping frames.
        let dongle_path = tmp.path().join("cv1t-dongle-clock-replay.rec");
        let dongle_rec = crate::recorder::Recorder::new(4 << 20);
        dongle_rec.start(&dongle_path, H0).unwrap();
        let mut clock_records = 0usize;
        for r in &records {
            if r.rtype == crate::recorder::RAW_REPORT {
                if let Some((0, data)) = crate::recorder::decode_raw(&r.payload) {
                    if let Some(us) = hmd_report_timestamp(data) {
                        dongle_rec.write(
                            crate::recorder::RADIO_CLOCK,
                            r.host_ns,
                            &[&us.to_le_bytes()],
                        );
                        clock_records += 1;
                    }
                    continue;
                }
            }
            dongle_rec.write(r.rtype, r.host_ns, &[&r.payload]);
        }
        assert!(clock_records > 100, "expected radio clock samples");
        let dongle_stats = dongle_rec.stop();
        assert_eq!(dongle_stats.dropped, 0);
        assert_eq!(dongle_stats.write_errors, 0);
        let dongle_replay = super::super::replay::replay(
            &dongle_path,
            &calibration,
            &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
            &p.opts,
        )
        .unwrap();
        assert_eq!(dongle_replay.frames_skipped, 0);
        assert_eq!(
            dongle_replay.hands[HAND_RIGHT].len(),
            replay.hands[HAND_RIGHT].len()
        );
        assert_eq!(
            dongle_replay.stats[HAND_RIGHT].updates,
            replay.stats[HAND_RIGHT].updates
        );
        std::fs::remove_file(&path).unwrap();
        let split = records.len() * 3 / 4;
        let prefix_path = path.with_extension("prefix.rec");
        let _ = std::fs::remove_file(&prefix_path);
        for (file, marked) in [(&prefix_path, false), (&path, true)] {
            recorder.start(file, H0).unwrap();
            for (i, record) in records.iter().enumerate() {
                if i == split {
                    if !marked {
                        break;
                    }
                    recorder.write_boundary(
                        crate::recorder::SENSOR_ADDED,
                        H0 + 1_000_000_000,
                        &[b"fictional"],
                    );
                }
                recorder.write(record.rtype, record.host_ns, &[&record.payload]);
            }
            assert_eq!(recorder.stop().dropped, 0);
        }
        let run = |file: &std::path::Path| {
            super::super::replay::replay(
                file,
                &calibration,
                &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
                &p.opts,
            )
            .unwrap()
        };
        let prefix = run(&prefix_path);
        let stopped = run(&path);
        assert!(prefix.stopped.is_none());
        let warning = stopped.stopped.as_deref().unwrap();
        assert!(
            warning.contains("fictional")
                && warning.contains("1.0 s")
                && warning.contains("cannot be reproduced exactly")
        );
        assert!(!prefix.hands[HAND_RIGHT].is_empty());
        for hand in 0..2 {
            assert_eq!(prefix.hands[hand].len(), stopped.hands[hand].len());
            for (before, after) in prefix.hands[hand].iter().zip(&stopped.hands[hand]) {
                assert_eq!(before.t_ns, after.t_ns);
                assert_eq!(before.pose, after.pose);
                assert_eq!(before.vel, after.vel);
                assert_eq!(before.ang_vel_world, after.ang_vel_world);
            }
        }
        assert!(replay.hands[HAND_RIGHT].len() > prefix.hands[HAND_RIGHT].len());
        assert_eq!(prefix.events.len(), stopped.events.len());
        std::fs::remove_file(path).unwrap();
        std::fs::remove_file(prefix_path).unwrap();
    }

    /// A recording outlives an engine reopen, and the new engine numbers its identities afresh.
    /// As the daemon's new pipeline does, replay forgets the old engine's tombstones at the
    /// reopen; it also retires a sensor's at its recorded acknowledgement. Without either, the
    /// old tombstone rejects a later frame of the same epoch.
    #[test]
    fn replay_follows_the_engine_sessions_identity_lifetimes() {
        use crate::recorder::{self, Reader, Recorder};
        let epoch = (1u64 << 32) | 1;
        for (marker, probes) in [
            (Some(recorder::ENGINE_SESSION), 1),
            (Some(recorder::IDENTITIES_RETIRED), 1),
            (None, 0),
        ] {
            let tmp = tempfile::tempdir().unwrap();
            let (first, second) = (tmp.path().join("first.rec"), tmp.path().join("second.rec"));
            let recording = Recorder::new(8 << 20);
            recording.start(&first, H0).unwrap();
            // Camera 2's labels of `epoch` are invalidated before they arrive.
            let (_, _, p, calibration) = run_with_inspection_lifecycle(
                3.5,
                None,
                IMU_DELAY,
                3,
                Some(&recording),
                (
                    MATCH_GOOD | MATCH_STRONG | crate::engine::MATCH_INSPECTION_IDENTITY,
                    Some(0),
                ),
                Some((State::Invalidated, false, false)),
            );
            assert_eq!(recording.stop().dropped, 0);
            // After the invalidation, the marker; half a second later, a frame of camera 2
            // carries the same epoch.
            let rewritten = Recorder::new(8 << 20);
            rewritten.start(&second, H0).unwrap();
            let mut retag_after = None;
            for r in Reader::open(&first).unwrap() {
                if r.rtype == recorder::FRAME_OBS && retag_after.is_some_and(|t| r.host_ns >= t) {
                    let (mut info, blobs) = recorder::decode_frame_obs(&r.payload).unwrap();
                    if cstr_field(&info.serial) == "SENSOR2" {
                        info.devices[0].identity_epoch_lo = epoch as u32;
                        info.devices[0].identity_epoch_hi = (epoch >> 32) as u32;
                        retag_after = None;
                        rewritten.write(
                            r.rtype,
                            r.host_ns,
                            &[recorder::as_bytes(&info), recorder::slice_bytes(&blobs)],
                        );
                        continue;
                    }
                }
                rewritten.write(r.rtype, r.host_ns, &[&r.payload]);
                if r.rtype == recorder::INSPECTION_IDENTITY {
                    match marker {
                        Some(recorder::IDENTITIES_RETIRED) => {
                            rewritten.write(recorder::IDENTITIES_RETIRED, r.host_ns, &[b"SENSOR2"])
                        }
                        Some(marker) => rewritten.write(marker, r.host_ns, &[]),
                        None => {}
                    }
                    retag_after = Some(r.host_ns + 500_000_000);
                }
            }
            assert_eq!(rewritten.stop().dropped, 0);
            let opts = Options {
                probe_sensors: vec!["SENSOR2".into()],
                ..p.opts.clone()
            };
            let replay = super::super::replay::replay(
                &second,
                &calibration,
                &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
                &opts,
            )
            .unwrap();
            assert_eq!(
                replay
                    .probes
                    .iter()
                    .filter(|q| q.identity_epoch == epoch)
                    .count(),
                probes,
                "{marker:?}"
            );
        }
    }

    /// The daemon places a camera whose calibration is spelled in another letter case than the
    /// device's, and so does the replay of its recording, under the recording's spelling.
    #[test]
    fn replay_places_sensors_calibrated_in_another_letter_case() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("cv1t-letter-case-replay.rec");
        let recorder = crate::recorder::Recorder::new(4 << 20);
        recorder.start(&path, H0).unwrap();
        let (_, _, p, mut calibration) = run_with_sensors(
            1.5,
            None,
            IMU_DELAY,
            3,
            Some(&recorder),
            MATCH_GOOD | MATCH_STRONG,
        );
        let stats = recorder.stop();
        assert_eq!((stats.dropped, stats.write_errors), (0, 0));
        for sensor in &mut calibration.sensors {
            sensor.serial = sensor.serial.to_ascii_lowercase();
        }
        let replay = super::super::replay::replay(
            &path,
            &calibration,
            &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
            &p.opts,
        )
        .unwrap();
        let mut registered: Vec<_> = replay.agreement.iter().map(|(s, _)| s.as_str()).collect();
        registered.sort();
        assert_eq!(registered, ["SENSOR0", "SENSOR1", "SENSOR2"]);
        assert!(!replay.hands[HAND_RIGHT].is_empty());
    }

    #[test]
    fn mixed_case_probe_options_keep_recorded_frames_out_of_tracking() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("cv1t-probe-case.rec");
        let recorder = crate::recorder::Recorder::new(4 << 20);
        recorder.start(&path, H0).unwrap();
        let (_, _, p, mut cal) = run_with_sensors(
            2.0,
            None,
            IMU_DELAY,
            3,
            Some(&recorder),
            MATCH_GOOD | MATCH_STRONG,
        );
        let stats = recorder.stop();
        assert_eq!((stats.dropped, stats.write_errors), (0, 0));
        let options = Options {
            probe_sensors: vec!["sensor0".into()],
            ..p.opts
        };
        for unposed in [false, true] {
            if unposed {
                cal.remove_sensor("SENSOR0");
            }
            let replay = super::super::replay::replay(
                &path,
                &cal,
                &|_| Some(Vector3::new(0.015, -0.012, 0.008).into()),
                &options,
            )
            .unwrap();
            assert!(!replay.probes.is_empty(), "unposed={unposed}");
            assert!(replay.probes.iter().all(|p| p.camera == 0));
        }
    }

    #[test]
    fn the_whole_pipeline_tracks_to_a_millimetre() {
        let (errors, _) = run(5.0, None);
        let late: Vec<f64> = errors.iter().filter(|e| e.0 > 1.0).map(|e| e.1).collect();
        assert!(late.len() > 1500, "{} outputs", late.len());
        let mut v = late.clone();
        v.sort_by(|a, b| a.total_cmp(b));
        assert!(
            v[v.len() / 2] < 1e-3 && v[v.len() * 99 / 100] < 3e-3,
            "p50 {} p99 {}",
            v[v.len() / 2],
            v[v.len() * 99 / 100]
        );
    }

    /// A radio link 5 ms slower than the headset's: the published pose still carries the time the
    /// controller was there, not the time its report arrived, so SteamVR predicts from the right
    /// moment.
    #[test]
    fn a_slow_radio_link_does_not_delay_the_published_pose() {
        let (errors, _) = run_with(5.0, None, 5_000_000);
        let mut v: Vec<f64> = errors.iter().filter(|e| e.0 > 1.0).map(|e| e.1).collect();
        v.sort_by(|a, b| a.total_cmp(b));
        assert!(v[v.len() / 2] < 1e-3, "p50 {} m", v[v.len() / 2]);
    }

    /// The controller's IMU goes quiet for a second (sleep, radio dropout): nothing of the old
    /// track is published after it, and tracking comes back.
    #[test]
    fn nothing_stale_is_published_after_an_imu_gap() {
        let (errors, stale) = run(6.0, Some((3.0, 4.0)));
        assert!(!stale, "the pre-gap pose was still published after the gap");
        assert!(
            errors.iter().any(|e| e.0 > 4.5),
            "tracking did not come back"
        );
        let after: Vec<f64> = errors.iter().filter(|e| e.0 > 5.0).map(|e| e.1).collect();
        assert!(
            after.iter().all(|&e| e < 5e-3),
            "max error after re-acquisition {}",
            after.iter().copied().fold(0.0, f64::max)
        );
    }

    #[test]
    fn a_controller_clock_relock_retires_frames_from_before_compressed_sleep() {
        let mut p = Pipeline::new(Options {
            exposure_offset_ns: 0,
            ..Options::default()
        });
        for camera in 0..3 {
            p.sensor(
                &format!("SENSOR{camera}"),
                synth::camera_model(),
                Isometry3::identity(),
            );
        }
        for device in [DEVICE_LEFT, DEVICE_RIGHT] {
            p.body(device, synth::touch_leds(), Vector3::zeros());
        }
        p.hmd_clock_sample(H0, hmd_us(H0));
        for hand in [HAND_LEFT, HAND_RIGHT] {
            p.imu(hand, H0 - C0, H0, Vector3::zeros(), Vector3::y() * 9.8);
        }
        // The native clock's u32 microseconds-to-nanoseconds product compresses this
        // long sleep to 2 ms: too little to trigger the tracker's 100 ms IMU-gap reset.
        let sleep_us = (1u32 << 29) + 2_000;
        let sleep_ns = u64::from(sleep_us) * 1_000;
        let device_gap = u64::from(sleep_us.wrapping_mul(1_000));
        assert_eq!(device_gap, 2_000_000);
        for ago in [40_000_000, 20_000_000] {
            let host = H0 + sleep_ns - ago;
            p.hmd_clock_sample(host, hmd_us(host));
            p.imu(
                HAND_LEFT,
                host - C0,
                host,
                Vector3::zeros(),
                Vector3::y() * 9.8,
            );
            for camera in 0..3 {
                p.frame(
                    &FrameInfo {
                        serial: serial(camera),
                        exposure_valid: 1,
                        exposure_hmd_ts: hmd_us(host),
                        ..Default::default()
                    },
                    &[],
                );
            }
        }
        assert_eq!(p.pending[HAND_RIGHT].len(), 6);
        assert!(p.pending[HAND_LEFT].is_empty());
        let left_imu = p.tracker(HAND_LEFT).unwrap().newest_imu();
        let left_gaps = p.stats(HAND_LEFT).imu_gaps;
        let before = p.stats(HAND_RIGHT).frames;
        // New frames now map *before* both old queued frames for each camera. Without
        // invalidation, the bounded queue discards every fresh frame as its oldest one.
        for elapsed in [0, 20_000_000, 40_000_000] {
            let host = H0 + sleep_ns + elapsed;
            p.hmd_clock_sample(host, hmd_us(host));
            p.imu(
                HAND_RIGHT,
                H0 - C0 + device_gap + elapsed,
                host,
                Vector3::zeros(),
                Vector3::y() * 9.8,
            );
            for camera in 0..3 {
                p.frame(
                    &FrameInfo {
                        serial: serial(camera),
                        exposure_valid: 1,
                        exposure_hmd_ts: hmd_us(host),
                        ..Default::default()
                    },
                    &[],
                );
            }
        }
        assert!(
            p.stats(HAND_RIGHT).frames > before,
            "fresh optical frames stayed blocked"
        );
        assert!(p.pending[HAND_RIGHT].is_empty());
        assert_eq!(p.tracker(HAND_LEFT).unwrap().newest_imu(), left_imu);
        assert_eq!(p.stats(HAND_LEFT).imu_gaps, left_gaps);
    }

    mod clock_publication {
        include!("../../tests/support/clock_publication.rs");
    }

    fn fifo_clock_seed() -> (Pipeline, Motion, Vector3<f64>) {
        let (_, _, mut p, _) =
            run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
        let mut rng = Rng::new(5);
        let motion = Motion::random(&mut rng, Vector3::new(0.0, 1.0, 0.0));
        let lever = Vector3::new(0.015, -0.012, 0.008);
        let dev = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap() + 2_000_000;
        let recv = p.clocks[HAND_RIGHT].to_host(dev).unwrap();
        let t = (dev + C0 - H0) as f64 * 1e-9;
        p.imu(
            HAND_RIGHT,
            dev,
            recv,
            motion.gyro(t),
            motion.accel(t, &lever, &(Vector3::y() * 9.80665)),
        );
        assert!(p.pending[HAND_RIGHT].is_empty());
        assert!(p.probing[HAND_RIGHT].is_empty());
        let output = p.latest(HAND_RIGHT).unwrap().output;
        assert!(output.tracking);
        assert!(
            output.vel.norm() > 0.1,
            "FIFO fixture must exercise moving state"
        );
        (p, motion, lever)
    }

    #[test]
    fn fifo_receive_stalls_preserve_physical_state_and_fix_age() {
        let mut publications = Vec::new();
        let mut failures = Vec::new();
        for horizon in [20, 49, 51, 60, 80, 99, 100, 101] {
            let (mut stalled, motion, lever) = fifo_clock_seed();
            let (mut normal, _, _) = fifo_clock_seed();
            let first = stalled.latest(HAND_RIGHT).unwrap();
            let dev = stalled.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
            let recv0 = stalled.clocks[HAND_RIGHT].to_host(dev).unwrap();
            let gaps = stalled.stats(HAND_RIGHT).imu_gaps;
            let mut last_recv = recv0;
            let mut max_shift = 0;
            for tick in 1..=80 {
                let elapsed = tick * 2_000_000;
                // FIFO release after the previous receive, then drain at 50 us/report.
                // The exact 100 ms control deliberately includes no first-report drain time.
                let drain = if horizon == 100 {
                    (tick - 1) * 50_000
                } else {
                    tick * 50_000
                };
                let recv = (recv0 + elapsed).max(recv0 + horizon * 1_000_000 + drain);
                assert!(recv > last_recv);
                last_recv = recv;
                let t = (dev + elapsed + C0 - H0) as f64 * 1e-9;
                let gyro = motion.gyro(t);
                let accel = motion.accel(t, &lever, &(Vector3::y() * 9.80665));
                normal.imu(HAND_RIGHT, dev + elapsed, recv0 + elapsed, gyro, accel);
                stalled.imu(HAND_RIGHT, dev + elapsed, recv, gyro, accel);
                let b = normal.latest(HAND_RIGHT).unwrap();
                if horizon == 101 {
                    assert_eq!(stalled.tracker(HAND_RIGHT).unwrap().last_fix(), 0);
                    assert!(stalled.latest(HAND_RIGHT).is_none());
                    continue;
                }
                let a = stalled.latest(HAND_RIGHT).unwrap();
                assert_eq!(
                    a.output, b.output,
                    "physical output changed at {horizon} ms"
                );
                assert_eq!(a.output.last_fix, first.output.last_fix);
                assert_eq!(
                    stalled
                        .tracker(HAND_RIGHT)
                        .unwrap()
                        .filter_at(dev + elapsed)
                        .unwrap(),
                    normal
                        .tracker(HAND_RIGHT)
                        .unwrap()
                        .filter_at(dev + elapsed)
                        .unwrap(),
                    "nominal state or covariance changed at {horizon} ms"
                );
                max_shift = max_shift.max(a.host_ns.abs_diff(b.host_ns));
                if a.host_ns != b.host_ns || a.last_fix_host_ns != b.last_fix_host_ns {
                    failures.push((
                        horizon,
                        tick,
                        a.host_ns,
                        b.host_ns,
                        a.last_fix_host_ns,
                        b.last_fix_host_ns,
                    ));
                }
                if tick == 1 {
                    publications.push((
                        horizon,
                        recv + 1_000_000,
                        clock_publication::Publication::from(b),
                        clock_publication::Publication::from(a),
                    ));
                }
            }
            assert_eq!(
                stalled.stats(HAND_RIGHT).imu_gaps - gaps,
                u64::from(horizon == 101)
            );
            println!(
                "FIFO horizon_ms={horizon} max_restamp_ns={max_shift} resets={}",
                stalled.stats(HAND_RIGHT).imu_gaps - gaps
            );
        }
        // Optional offline boundary runner consumes these actual Pipeline outputs, even on
        // failure, so its daemon/driver oracle can independently expose the same regression.
        if let Some(path) = std::env::var_os("CV1TOUCH_CLOCK_PUBLICATIONS") {
            std::fs::write(path, serde_json::to_vec(&publications).unwrap()).unwrap();
        }
        assert!(failures.is_empty(), "FIFO host restamping: {failures:?}");
    }

    #[test]
    fn sustained_positive_host_clock_step_recovers_without_changing_physical_state() {
        let (mut shifted, motion, lever) = fifo_clock_seed();
        let (mut normal, _, _) = fifo_clock_seed();
        let dev = shifted.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
        let recv0 = shifted.clocks[HAND_RIGHT].to_host(dev).unwrap();
        let gaps = shifted.stats(HAND_RIGHT).imu_gaps;
        for tick in 1..=700 {
            let elapsed = tick * 2_000_000;
            let t = (dev + elapsed + C0 - H0) as f64 * 1e-9;
            let gyro = motion.gyro(t);
            let accel = motion.accel(t, &lever, &(Vector3::y() * 9.80665));
            normal.imu(HAND_RIGHT, dev + elapsed, recv0 + elapsed, gyro, accel);
            shifted.imu(
                HAND_RIGHT,
                dev + elapsed,
                recv0 + elapsed + 60_000_000,
                gyro,
                accel,
            );
            assert_eq!(
                shifted.latest(HAND_RIGHT).unwrap().output,
                normal.latest(HAND_RIGHT).unwrap().output
            );
            assert_eq!(
                shifted
                    .tracker(HAND_RIGHT)
                    .unwrap()
                    .filter_at(dev + elapsed),
                normal.tracker(HAND_RIGHT).unwrap().filter_at(dev + elapsed)
            );
        }
        assert_eq!(shifted.stats(HAND_RIGHT).imu_gaps, gaps);
        assert_eq!(
            shifted.clocks[HAND_RIGHT].to_host(dev + 1_400_000_000),
            Some(recv0 + 1_460_000_000)
        );
        let out = shifted.latest(HAND_RIGHT).unwrap();
        assert!(!out.output.tracking);
        assert_eq!(
            out.last_fix_host_ns, 0,
            "expired optical evidence was revived by clock recovery"
        );
    }

    #[test]
    fn a_controller_clock_relock_cannot_restamp_an_old_fix() {
        for host_gap in [120_000_000, 536_872_912_000] {
            let (_, _, mut p, _) =
                run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
            let old = p.latest(HAND_RIGHT).unwrap().output;
            assert!(old.tracking);
            let device = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
            let received = p.clocks[HAND_RIGHT].to_host(device).unwrap();
            let gaps = p.stats(HAND_RIGHT).imu_gaps;
            p.imu(
                HAND_RIGHT,
                device + 2_000_000,
                received + host_gap,
                Vector3::zeros(),
                Vector3::y() * 9.8,
            );
            assert!(
                p.latest(HAND_RIGHT).is_none(),
                "pre-sleep pose was re-stamped as current"
            );
            assert_eq!(p.tracker(HAND_RIGHT).unwrap().last_fix(), 0);
            assert_eq!(p.stats(HAND_RIGHT).imu_gaps, gaps + 1);
            // The reset must recover position, not merely exchange one permanent hold for
            // another. Supply fresh optical observations of a controller moved while asleep.
            let mut pose = old.world_from_model;
            pose.translation.vector.x += 0.1;
            let leds = synth::touch_leds();
            for tick in 1..31 {
                let elapsed = tick * 2_000_000;
                let at = received + host_gap + elapsed - IMU_DELAY;
                p.hmd_clock_sample(at + HMD_DELAY, hmd_us(at));
                p.imu(
                    HAND_RIGHT,
                    device + 2_000_000 + elapsed,
                    at + IMU_DELAY,
                    Vector3::zeros(),
                    pose.rotation.inverse() * (Vector3::y() * 9.80665),
                );
                for camera in 0..3 {
                    let cam = p.cams[&format!("SENSOR{camera}")].camera;
                    let relative = cam.world_from_cam.inverse() * pose;
                    let blobs: Vec<EngineBlob> = leds
                        .iter()
                        .enumerate()
                        .filter_map(|(i, led)| {
                            let point = relative * Point3::from(led.pos);
                            if (relative.rotation * led.dir).dot(&-point.coords)
                                / point.coords.norm()
                                < 0.3
                            {
                                return None;
                            }
                            let uv = cam.model.project(&point.coords)?;
                            Some(EngineBlob {
                                x: uv.x as f32,
                                y: uv.y as f32,
                                led_id: (DEVICE_RIGHT << 8) | i as i32,
                                ..Default::default()
                            })
                        })
                        .collect();
                    let mut info = FrameInfo {
                        serial: serial(camera),
                        exposure_valid: 1,
                        exposure_hmd_ts: hmd_us(at),
                        n_devices: 1,
                        ..Default::default()
                    };
                    let (orient, pos) = crate::calib::iso_to_xyzw(&relative);
                    info.devices[0].device_id = DEVICE_RIGHT;
                    info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
                    info.devices[0].pose_valid = 1;
                    info.devices[0].cam_orient = orient;
                    info.devices[0].cam_pos = pos;
                    p.frame(&info, &blobs);
                }
            }
            let recovered = p
                .latest(HAND_RIGHT)
                .expect("fresh position was not reacquired");
            assert!(recovered.output.tracking);
            assert!(
                (recovered.output.world_from_model.translation.vector - pose.translation.vector)
                    .norm()
                    < 0.005
            );
        }
    }

    #[test]
    fn a_headset_clock_relock_clears_exposure_work_not_controller_history() {
        let (_, _, mut p, _) =
            run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
        let tracked = p.latest(HAND_RIGHT).unwrap();
        assert!(tracked.output.tracking);
        let device = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
        let host = p.clocks[HAND_RIGHT].to_host(device).unwrap();
        p.body(DEVICE_LEFT, synth::touch_leds(), Vector3::zeros());
        p.imu(
            HAND_LEFT,
            device,
            host,
            Vector3::zeros(),
            Vector3::y() * 9.8,
        );
        let tr = p.trackers[HAND_RIGHT].as_mut().unwrap();
        let camera = (0..3)
            .find(|&camera| {
                tr.hold_inspection(camera, device, 1_000_000_000);
                tr.take_inspection_prior(camera, device).is_some()
            })
            .expect("the tracked hand has a peer-confirmed inspection prior");
        tr.hold_inspection(camera, device, 1_000_000_000);
        let cam = p.cams[&format!("SENSOR{camera}")].camera;
        for hand in [HAND_LEFT, HAND_RIGHT] {
            p.pending[hand].push(Pending {
                t_e: device + 100_000_000,
                exposure_hmd_ns: host + 100_000_000,
                exposure_host_ns: host + 100_000_000,
                frame_start_host_ns: host + 100_000_000,
                camera,
                cam,
                blobs: Vec::new(),
                engine: None,
                identity_epoch: Some(0),
            });
            p.probing[hand].push(PendingProbe {
                t_e: device + 100_000_000,
                camera,
                blobs: Vec::new(),
                identity_epoch: 0,
            });
            p.inspection_starts[hand].push(InspectionExposure {
                camera,
                frame_start_host_ns: host,
                t_e: device,
                until: device + 1_000_000_000,
                held: hand == HAND_RIGHT,
            });
        }
        let gaps = [HAND_LEFT, HAND_RIGHT].map(|hand| p.stats(hand).imu_gaps);
        p.hmd_clock_sample(host + 1_000_000_000, hmd_us(host));
        for hand in [HAND_LEFT, HAND_RIGHT] {
            assert!(p.pending[hand].is_empty());
            assert!(p.probing[hand].is_empty());
            assert!(p.inspection_starts[hand].is_empty());
            assert_eq!(p.tracker(hand).unwrap().newest_imu(), Some(device));
            assert_eq!(p.stats(hand).imu_gaps, gaps[hand]);
        }
        assert!(p.trackers[HAND_RIGHT]
            .as_mut()
            .unwrap()
            .take_inspection_prior(camera, device)
            .is_none());
        let after = p.latest(HAND_RIGHT).unwrap();
        assert!(after.output.tracking);
        assert_eq!(after.host_ns, tracked.host_ns);
        assert_eq!(after.last_fix_host_ns, tracked.last_fix_host_ns);
    }
    /// A sensor is probed when the options name it, or from the moment `probe` says so, and
    /// tracked with again when it says not; its frames queued the other way are dropped.
    #[test]
    fn probing_is_switched_live_per_sensor() {
        let mut p = Pipeline::new(Options {
            probe_sensors: vec!["B".to_string()],
            ..Options::default()
        });
        p.sensor("A", synth::camera_model(), Isometry3::identity());
        p.sensor("B", synth::camera_model(), Isometry3::identity());
        assert!(!p.is_probed("A") && p.is_probed("B"));
        assert_eq!(
            (p.serial_of(0), p.serial_of(1), p.serial_of(2)),
            (Some("A"), Some("B"), None)
        );
        assert!(p.probe("A", true) && p.probe("B", false));
        assert!(p.is_probed("A") && !p.is_probed("B"));
        assert!(!p.probe("X", true));
        p.probing[0].push(PendingProbe {
            t_e: 1,
            camera: 1,
            blobs: Vec::new(),
            identity_epoch: 0,
        });
        p.probing[0].push(PendingProbe {
            t_e: 2,
            camera: 0,
            blobs: Vec::new(),
            identity_epoch: 0,
        });
        assert!(p.probe("A", false));
        assert_eq!(
            p.probing[0].iter().map(|p| p.camera).collect::<Vec<_>>(),
            [1]
        );
        assert!(p.camera("B").is_some() && p.camera("X").is_none());
        // ignored: its queued probes go, and its agreement can be forgotten
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        p.trackers[HAND_RIGHT].as_mut().unwrap().agreement[1].misses = 9;
        assert!(p.ignore("B", true) && !p.ignore("X", true));
        assert!(p.probing[0].is_empty());
        p.reset_agreement("B");
        assert_eq!(
            p.trackers[HAND_RIGHT].as_ref().unwrap().agreement[1].misses,
            0
        );
        assert!(p.ignore("B", false));
    }

    #[test]
    fn hotplug_removed_sensor_cannot_leave_probes_or_reuse_another_cameras_id() {
        let mut p = Pipeline::new(Options::default());
        for serial in ["SENSORALPHA", "SENSORBETA"] {
            p.sensor(serial, synth::camera_model(), Isometry3::identity());
        }
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        p.trackers[HAND_RIGHT].as_mut().unwrap().agreement[1].samples = 7;
        for (t_e, camera) in [(1, 0), (2, 1)] {
            p.probing[0].push(PendingProbe {
                t_e,
                camera,
                blobs: Vec::new(),
                identity_epoch: 0,
            });
        }
        p.probe("SENSORALPHA", true);
        let removed_camera = *p.camera("SENSORALPHA").unwrap();
        p.pending[0].push(Pending {
            camera: 0,
            cam: removed_camera,
            t_e: 1,
            exposure_hmd_ns: 1,
            exposure_host_ns: 1,
            frame_start_host_ns: 1,
            blobs: Vec::new(),
            engine: None,
            identity_epoch: None,
        });
        p.events.push(FrameEvent {
            camera: 0,
            hand: 0,
            t_e: 1,
            exposure_host_ns: 1,
            frame_start_host_ns: 1,
            outcome: Outcome::Waiting,
            engine: None,
            tracked: None,
        });
        p.probes.push(Probe {
            camera: 0,
            hand: 0,
            device_id: DEVICE_RIGHT,
            identity_epoch: 0,
            world_from_model: Isometry3::identity(),
            pos_sd: 0.0,
            blobs: Vec::new(),
            labels: Vec::new(),
            leds: None,
        });
        assert!(p.remove_sensor("SENSORALPHA").is_some());
        assert!(p.pending[0].is_empty());
        assert!(p.events.is_empty());
        assert!(p.probes.is_empty());
        assert!(p.camera("SENSORALPHA").is_none());
        assert!(!p.is_probed("SENSORALPHA"));
        assert_eq!(p.serial_of(0), None);
        assert_eq!(
            p.probing[0].iter().map(|p| p.camera).collect::<Vec<_>>(),
            [1]
        );
        assert_eq!(p.camera_agreement().len(), 1);
        p.sensor("SENSORGAMMA", synth::camera_model(), Isometry3::identity());
        assert_eq!(p.camera_id("SENSORBETA"), Some(1));
        assert_eq!(p.camera_id("SENSORGAMMA"), Some(2));
        assert_eq!(
            p.trackers[HAND_RIGHT].as_ref().unwrap().agreement[1].samples,
            7
        );
        let mut early = Pipeline::new(Options::default());
        early.sensor("SENSORALPHA", synth::camera_model(), Isometry3::identity());
        early.sensor("SENSORBETA", synth::camera_model(), Isometry3::identity());
        assert!(early.remove_sensor("SENSORALPHA").is_some());
        early.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        assert_eq!(
            early.trackers[HAND_RIGHT].as_ref().unwrap().agreement.len(),
            2
        );
    }

    /// A removed sensor's inspection, its held search exposures and its identity lifetimes go
    /// with it, including lifecycle changes no consumer has taken: none can be handed over for
    /// a camera that no longer has a serial. The other sensor keeps all of its own.
    #[test]
    fn hotplug_a_removed_sensor_leaves_no_inspection_or_identity_state() {
        let mut p = Pipeline::new(Options::default());
        for serial in ["SENSORALPHA", "SENSORBETA"] {
            p.sensor(serial, synth::camera_model(), Isometry3::identity());
            p.begin_inspection(serial);
            let mut invalidated: [Evidence; 2] = Default::default();
            invalidated[HAND_RIGHT].note(3, State::Invalidated);
            p.inspection_lifecycle(serial, &invalidated);
        }
        for (hand, camera) in [(HAND_LEFT, 0), (HAND_RIGHT, 0), (HAND_RIGHT, 1)] {
            p.inspection_starts[hand].push(InspectionExposure {
                camera,
                frame_start_host_ns: 1,
                t_e: 1,
                until: 2,
                held: false,
            });
        }
        assert!(p.remove_sensor("SENSORALPHA").is_some());
        let beta = [1];
        assert_eq!(p.inspecting.iter().copied().collect::<Vec<_>>(), beta);
        assert_eq!(
            p.identity_evidence.keys().copied().collect::<Vec<_>>(),
            beta
        );
        assert_eq!(
            p.observed_evidence.keys().copied().collect::<Vec<_>>(),
            beta
        );
        assert_eq!(
            p.identity_lifetimes.keys().copied().collect::<Vec<_>>(),
            beta
        );
        assert_eq!(
            p.take_lifecycle_changes()
                .into_iter()
                .map(|(camera, _)| camera)
                .collect::<Vec<_>>(),
            beta
        );
        assert!(p.inspection_starts[HAND_LEFT].is_empty());
        assert_eq!(
            p.inspection_starts[HAND_RIGHT]
                .iter()
                .map(|s| s.camera)
                .collect::<Vec<_>>(),
            beta
        );
    }

    #[test]
    fn dynamic_sensors_registration_keeps_existing_identity() {
        let mut p = Pipeline::new(Options::default());
        p.sensor("Z", synth::camera_model(), Isometry3::identity());
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        p.trackers[HAND_RIGHT].as_mut().unwrap().agreement[0].samples = 7;
        p.sensor("A", synth::camera_model(), Isometry3::identity());
        assert_eq!(
            p.camera_agreement()
                .into_iter()
                .find(|a| a.0 == "Z")
                .unwrap()
                .1
                .samples,
            7
        );
        p.sensor(
            "Z",
            synth::camera_model(),
            Isometry3::translation(1.0, 0.0, 0.0),
        );
        assert_eq!(p.camera_agreement().len(), 2);
    }

    #[test]
    fn dynamic_sensors_pending_backlog_keeps_every_registered_camera() {
        let mut p = Pipeline::new(Options {
            trace: true,
            ..Options::default()
        });
        for camera in 0..65 {
            p.sensor(
                &format!("SENSOR{camera}"),
                synth::camera_model(),
                Isometry3::identity(),
            );
        }
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        p.hmd_clock_sample(H0, hmd_us(H0));
        p.imu(
            HAND_RIGHT,
            H0 - C0,
            H0,
            Vector3::zeros(),
            Vector3::y() * 9.8,
        );
        for camera in 0..65 {
            let info = FrameInfo {
                serial: serial(camera),
                exposure_valid: 1,
                exposure_hmd_ts: hmd_us(H0 + 10_000_000),
                ..Default::default()
            };
            p.frame(&info, &[]);
        }
        assert_eq!(p.pending[HAND_RIGHT].len(), 65);
        for _ in 0..100 {
            let info = FrameInfo {
                serial: serial(64),
                exposure_valid: 1,
                exposure_hmd_ts: hmd_us(H0 + 20_000_000),
                ..Default::default()
            };
            p.frame(&info, &[]);
        }
        for camera in 0..65 {
            let count = p.pending[HAND_RIGHT]
                .iter()
                .filter(|p| p.camera == camera)
                .count();
            assert!((1..=2).contains(&count), "camera {camera}: {count} queued");
        }
        assert_eq!(p.frames_dropped, 99);
        // An out-of-order old frame must not evict the newest observations for that sensor.
        let old = FrameInfo {
            serial: serial(64),
            exposure_valid: 1,
            exposure_hmd_ts: hmd_us(H0 + 5_000_000),
            ..Default::default()
        };
        p.frame(&old, &[]);
        assert_eq!(p.frames_dropped, 100);
        p.imu(
            HAND_RIGHT,
            H0 + 30_000_000 - C0,
            H0 + 30_000_000,
            Vector3::zeros(),
            Vector3::y() * 9.8,
        );
        assert!(p.pending[HAND_RIGHT].is_empty());
        let serviced: std::collections::BTreeSet<_> =
            p.events.iter().map(|event| event.camera).collect();
        assert_eq!(serviced.len(), 65);
    }

    /// An inspection's outcome depends on what the engine reported about each hand's identity
    /// meanwhile: a good match whose pose it withheld was seen, motion or identity made it
    /// judgeable, and ordinary tracking from before the inspection reached the engine counts
    /// for nothing. Each inspection starts afresh.
    #[test]
    fn an_inspection_gathers_what_the_engine_could_tell_of_each_hand() {
        use crate::engine::{MATCH_INSPECTION_IDENTITY, MATCH_INSPECTION_MOTION};
        let mut p = Pipeline::new(Options::default());
        p.sensor("SENSOR0", synth::camera_model(), Isometry3::identity());
        let frame = |devices: &[(i32, u32, u32)]| {
            let mut info = FrameInfo {
                serial: serial(0),
                n_devices: devices.len() as u32,
                ..Default::default()
            };
            for (d, &(device_id, match_flags, pose_valid)) in info.devices.iter_mut().zip(devices) {
                d.device_id = device_id;
                d.match_flags = match_flags;
                d.pose_valid = pose_valid;
            }
            info
        };
        let none = [IdentityEvidence::default(); 2];
        let still = IdentityEvidence {
            seen: true,
            judgeable: false,
        };
        // Not inspected: nothing is gathered.
        p.frame(&frame(&[(DEVICE_RIGHT, MATCH_GOOD, 0)]), &[]);
        assert_eq!(p.identity_evidence("SENSOR0"), none);
        p.begin_inspection("SENSOR0");
        // Ordinary tracking, exported before the inspection applied: not a sighting of it.
        p.frame(&frame(&[(DEVICE_RIGHT, MATCH_GOOD | MATCH_STRONG, 1)]), &[]);
        assert_eq!(p.identity_evidence("SENSOR0"), none);
        // A withheld match: the right hand was seen, too still to identify.
        p.frame(
            &frame(&[(DEVICE_RIGHT, MATCH_GOOD, 0), (DEVICE_LEFT, 0, 0)]),
            &[],
        );
        assert_eq!(p.identity_evidence("SENSOR0")[HAND_RIGHT], still);
        assert_eq!(
            p.identity_evidence("SENSOR0")[HAND_LEFT],
            IdentityEvidence::default()
        );
        assert!(IdentityEvidence::starved(
            &p.identity_evidence("SENSOR0"),
            [false, true]
        ));
        // The left hand was neither seen nor judgeable: no verdict either way for it alone.
        assert!(!IdentityEvidence::starved(
            &p.identity_evidence("SENSOR0"),
            [true, false]
        ));
        p.frame(
            &frame(&[(DEVICE_LEFT, MATCH_GOOD | MATCH_INSPECTION_MOTION, 0)]),
            &[],
        );
        assert!(p.identity_evidence("SENSOR0")[HAND_LEFT].judgeable);
        assert!(!IdentityEvidence::starved(
            &p.identity_evidence("SENSOR0"),
            [true, true]
        ));
        p.cancel_inspection("SENSOR0");
        assert_eq!(p.identity_evidence("SENSOR0"), none);
        p.begin_inspection("SENSOR0");
        assert_eq!(p.identity_evidence("SENSOR0"), none);
        p.frame(
            &frame(&[(DEVICE_RIGHT, MATCH_GOOD | MATCH_INSPECTION_IDENTITY, 1)]),
            &[],
        );
        assert_eq!(
            p.identity_evidence("SENSOR0")[HAND_RIGHT],
            IdentityEvidence {
                seen: true,
                judgeable: true
            }
        );
        // A probation keeps its own, from when the sensor is probed until it is let go.
        p.cancel_inspection("SENSOR0");
        p.probe("SENSOR0", true);
        p.frame(&frame(&[(DEVICE_LEFT, MATCH_GOOD, 0)]), &[]);
        assert_eq!(p.identity_evidence("SENSOR0")[HAND_LEFT], still);
        p.probe("SENSOR0", false);
        assert_eq!(p.identity_evidence("SENSOR0"), none);
    }
    #[test]
    fn overlap_gap_resets_tracking_and_clock_mapping() {
        for gap in [120_000_000, 350_000_000] {
            let (_, _, mut p, _) =
                run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
            p.set_overlap(HAND_RIGHT, true);
            let device = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
            let received = p.clocks[HAND_RIGHT].to_host(device).unwrap();
            let fix = p.tracker(HAND_RIGHT).unwrap().last_fix();
            let gaps = p.stats(HAND_RIGHT).imu_gaps;
            p.imu(
                HAND_RIGHT,
                device + gap,
                received + gap,
                Vector3::zeros(),
                Vector3::y() * 9.8,
            );
            assert_eq!(p.stats(HAND_RIGHT).imu_gaps, gaps + 1);
            assert_ne!(p.tracker(HAND_RIGHT).unwrap().last_fix(), fix);
        }
    }

    #[test]
    fn queued_exposure_crosses_overlap_gap_but_not_normal_gap() {
        for overlap in [false, true] {
            let (_, _, mut p, _) =
                run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
            p.set_overlap(HAND_RIGHT, overlap);
            let device = p.tracker(HAND_RIGHT).unwrap().newest_imu().unwrap();
            let host = p.clocks[HAND_RIGHT].to_host(device).unwrap();
            let frames = p.stats(HAND_RIGHT).frames;
            let gaps = p.stats(HAND_RIGHT).imu_gaps;
            let cam = p.cams["SENSOR0"].camera;
            p.pending[HAND_RIGHT].push(Pending {
                t_e: device + 60_000_000,
                exposure_hmd_ns: 0,
                exposure_host_ns: host + 60_000_000,
                frame_start_host_ns: host + 60_000_000,
                camera: 0,
                cam,
                blobs: Vec::new(),
                engine: None,
                identity_epoch: Some(0),
            });
            p.imu(
                HAND_RIGHT,
                device + 150_000_000,
                host + 150_000_000,
                Vector3::zeros(),
                Vector3::y() * 9.8,
            );
            assert!(p.pending[HAND_RIGHT].is_empty());
            assert_eq!(p.stats(HAND_RIGHT).imu_gaps, gaps + 1);
            assert_eq!(p.stats(HAND_RIGHT).frames, frames);
        }
    }

    #[test]
    fn overlap_replacement_retains_recent_pose_and_outgoing_geometry() {
        for (age, expected) in [(30_000_000_000, true), (30_000_000_001, false)] {
            let (_, _, mut p, _) =
                run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
            let (at, pose) = p.last_tracked[HAND_RIGHT].unwrap();
            let outgoing = p.tracker(HAND_RIGHT).unwrap().body.clone();
            p.latest[HAND_RIGHT] = None;
            p.last_received[HAND_RIGHT] = at + age;
            p.set_overlap(HAND_RIGHT, true);
            p.body(DEVICE_RIGHT, Vec::new(), Vector3::zeros());
            let tr = p.tracker(HAND_RIGHT).unwrap();
            assert_eq!(tr.parked_pose, expected.then_some(pose));
            assert_eq!(tr.parked_body, expected.then_some(outgoing));
        }
    }

    #[test]
    fn overlap_replacement_parks_only_the_outgoing_pose() {
        let (_, _, mut p, _) =
            run_with_sensors(2.0, None, IMU_DELAY, 3, None, MATCH_GOOD | MATCH_STRONG);
        let pose = p.latest(HAND_RIGHT).unwrap().output.world_from_model;
        p.set_overlap(HAND_RIGHT, true);
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        assert_eq!(p.tracker(HAND_RIGHT).unwrap().parked_pose, Some(pose));
        p.body(DEVICE_RIGHT, synth::touch_leds(), Vector3::zeros());
        assert!(p.tracker(HAND_RIGHT).unwrap().parked_pose.is_none());
        p.set_overlap(HAND_RIGHT, false);
        assert!(p.tracker(HAND_RIGHT).unwrap().parked_pose.is_none());
    }

    /// Overlap peer-confirmation gating must count active tracking cameras, not historical
    /// `camera_slots`: unplugging a peer, unplugging and reconnecting a single sensor, or probing
    /// / ignoring a peer must allow single-camera strong acquisition, while restoring a second
    /// active tracking camera re-enables peer confirmation.
    #[test]
    fn overlap_single_remaining_tracking_camera_acquires_without_peer() {
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cam0 = synth::look_at(Vector3::new(-2.0, 2.3, 1.8), target, true);
        let cam1 = synth::look_at(Vector3::new(2.0, 2.3, 1.8), target, false);
        let model = synth::camera_model();
        let mut rng = Rng::new(19);
        let motion = Motion::random(&mut rng, target);

        let feed_at = |p: &mut Pipeline,
                       cam_serial: &str,
                       cam_pose: &Isometry3<f64>,
                       base_ns: u64,
                       shift: Vector3<f64>| {
            for step in 0..=45u64 {
                let h = base_ns + step * 2_000_000;
                let mut d = [0u8; 64];
                d[0] = HMD_SENSORS_REPORT;
                d[8..12].copy_from_slice(&hmd_us(h).to_le_bytes());
                p.hmd_report(h + HMD_DELAY, &d);
                let t = (h - base_ns) as f64 * 1e-9;
                let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
                p.imu(HAND_RIGHT, h - C0, h + IMU_DELAY, motion.gyro(t), accel);
            }
            let e = base_ns + 40_000_000;
            let t = (e - base_ns) as f64 * 1e-9;
            let mut pose = motion.pose(t);
            pose.translation.vector += shift;
            let cam_from_obj = cam_pose.inverse() * pose;
            let blobs: Vec<EngineBlob> = leds
                .iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let pc = cam_from_obj * Point3::from(l.pos);
                    if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm() < 0.3 {
                        return None;
                    }
                    let uv = model.project(&pc.coords)?;
                    Some(EngineBlob {
                        x: uv.x as f32,
                        y: uv.y as f32,
                        width: 3,
                        height: 3,
                        area: 9,
                        led_id: (1 << 8) | i as i32,
                    })
                })
                .collect();
            assert!(blobs.len() >= 5, "expected visible LEDs from {cam_serial}");
            let mut serial_bytes = [0 as std::ffi::c_char; 32];
            for (dst, b) in serial_bytes.iter_mut().zip(cam_serial.bytes()) {
                *dst = b as std::ffi::c_char;
            }
            let mut info = FrameInfo {
                serial: serial_bytes,
                frame_start_host_ns: e,
                exposure_valid: 1,
                exposure_count: 1,
                exposure_hmd_ts: hmd_us(e),
                n_devices: 1,
                ..Default::default()
            };
            let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
            info.devices[0].device_id = DEVICE_RIGHT;
            info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
            info.devices[0].pose_valid = 1;
            info.devices[0].cam_orient = o;
            info.devices[0].cam_pos = q;
            p.frame(&info, &blobs);
            let h = base_ns + 92_000_000;
            let t_after = (h - base_ns) as f64 * 1e-9;
            let accel = motion.accel(t_after, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
            p.imu(
                HAND_RIGHT,
                h - C0,
                h + IMU_DELAY,
                motion.gyro(t_after),
                accel,
            );
        };

        let make_pipeline = || {
            Pipeline::new(Options {
                exposure_offset_ns: IMU_DELAY as i64 - HMD_DELAY as i64,
                ..Options::default()
            })
        };

        // Scenario A: 2 sensors, unplug one (including across body replacement).
        let mut p = make_pipeline();
        p.sensor("SENSOR0", model, cam0);
        p.sensor("SENSOR1", model, cam1);
        p.set_overlap(HAND_RIGHT, true);
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        assert!(p.remove_sensor("SENSOR1").is_some());
        feed_at(&mut p, "SENSOR0", &cam0, H0, Vector3::zeros());
        assert!(
            p.is_tracking(HAND_RIGHT),
            "unplugging peer must allow single-camera overlap acquisition"
        );
        // Body replacement after removal must also keep the retired slot inactive.
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        feed_at(
            &mut p,
            "SENSOR0",
            &cam0,
            H0 + 200_000_000,
            Vector3::new(0.35, 0.0, 0.0),
        );
        assert!(
            p.is_tracking(HAND_RIGHT),
            "body replacement after unplugging peer must keep retired slot inactive"
        );

        // Scenario B: single sensor unplugged and reconnected in the same session.
        let mut p = make_pipeline();
        p.sensor("SENSOR0", model, cam0);
        p.set_overlap(HAND_RIGHT, true);
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        assert!(p.remove_sensor("SENSOR0").is_some());
        p.sensor("SENSOR0", model, cam0);
        assert_eq!(p.camera_slots, 2);
        feed_at(&mut p, "SENSOR0", &cam0, H0, Vector3::zeros());
        assert!(
            p.is_tracking(HAND_RIGHT),
            "reconnecting a single sensor must not require peer confirmation"
        );

        // Scenario C: second sensor is probing or ignored -> 1 active tracking camera.
        let mut p = make_pipeline();
        p.sensor("SENSOR0", model, cam0);
        p.sensor("SENSOR1", model, cam1);
        assert!(p.probe("SENSOR1", true));
        p.set_overlap(HAND_RIGHT, true);
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        feed_at(&mut p, "SENSOR0", &cam0, H0, Vector3::zeros());
        assert!(
            p.is_tracking(HAND_RIGHT),
            "probed peer must not block single-camera overlap acquisition"
        );
        assert!(p.probe("SENSOR1", false));
        assert!(p.ignore("SENSOR1", true));
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        feed_at(
            &mut p,
            "SENSOR0",
            &cam0,
            H0 + 200_000_000,
            Vector3::new(0.35, 0.0, 0.0),
        );
        assert!(
            p.is_tracking(HAND_RIGHT),
            "ignored peer must not block single-camera overlap acquisition"
        );

        // Scenario D: restoring the second tracking camera re-enables peer confirmation.
        assert!(p.ignore("SENSOR1", false));
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        feed_at(
            &mut p,
            "SENSOR0",
            &cam0,
            H0 + 400_000_000,
            Vector3::new(-0.35, 0.0, 0.0),
        );
        assert!(
            !p.is_tracking(HAND_RIGHT),
            "two active tracking cameras must keep overlap acquisition provisional until peer confirms"
        );
    }

    #[test]
    fn overlap_rejects_unidentified_engine_pose_near_other_hand() {
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let right_target = Vector3::new(0.30, 1.0, 0.0);
        let cam0 = synth::look_at(Vector3::new(-2.0, 2.3, 1.8), right_target, true);
        let cam1 = synth::look_at(Vector3::new(2.0, 2.3, 1.8), right_target, false);
        let model = synth::camera_model();
        let mut rng = Rng::new(29);
        let motion = Motion::random(&mut rng, right_target);

        let mut p = Pipeline::new(Options {
            exposure_offset_ns: IMU_DELAY as i64 - HMD_DELAY as i64,
            ..Options::default()
        });
        p.sensor("S0", model, cam0);
        p.sensor("S1", model, cam1);
        p.body(DEVICE_LEFT, leds.clone(), imu_pos);
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);
        p.set_overlap(HAND_LEFT, true);

        let base_ns = H0;
        for step in 0..=45u64 {
            let h = base_ns + step * 2_000_000;
            let mut d = [0u8; 64];
            d[0] = HMD_SENSORS_REPORT;
            d[8..12].copy_from_slice(&hmd_us(h).to_le_bytes());
            p.hmd_report(h + HMD_DELAY, &d);
            let t = (h - base_ns) as f64 * 1e-9;
            let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
            p.imu(HAND_RIGHT, h - C0, h + IMU_DELAY, motion.gyro(t), accel);
            p.imu(
                HAND_LEFT,
                h - C0,
                h + IMU_DELAY,
                Vector3::zeros(),
                Vector3::new(0.0, 9.80665, 0.0),
            );
        }
        let e = base_ns + 40_000_000;
        let t = (e - base_ns) as f64 * 1e-9;
        let right_pose = motion.pose(t);

        let make_frame = |cam_serial: &str, cam_pose: &Isometry3<f64>, dev_id: i32, flags: u32| {
            let cam_from_obj = cam_pose.inverse() * right_pose;
            let blobs: Vec<EngineBlob> = leds
                .iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let pc = cam_from_obj * Point3::from(l.pos);
                    if (cam_from_obj.rotation * l.dir).dot(&(-pc.coords)) / pc.coords.norm() < 0.3 {
                        return None;
                    }
                    let uv = model.project(&pc.coords)?;
                    Some(EngineBlob {
                        x: uv.x as f32,
                        y: uv.y as f32,
                        width: 3,
                        height: 3,
                        area: 9,
                        led_id: ((if dev_id == DEVICE_RIGHT { 1 } else { 0 }) << 8) | i as i32,
                    })
                })
                .collect();
            let mut serial_bytes = [0 as std::ffi::c_char; 32];
            for (dst, b) in serial_bytes.iter_mut().zip(cam_serial.bytes()) {
                *dst = b as std::ffi::c_char;
            }
            let mut info = FrameInfo {
                serial: serial_bytes,
                frame_start_host_ns: e,
                exposure_valid: 1,
                exposure_count: 1,
                exposure_hmd_ts: hmd_us(e),
                n_devices: 1,
                ..Default::default()
            };
            let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
            info.devices[0].device_id = dev_id;
            info.devices[0].match_flags = flags;
            info.devices[0].pose_valid = 1;
            info.devices[0].cam_orient = o;
            info.devices[0].cam_pos = q;
            (info, blobs)
        };

        // First acquire the right hand cleanly across both sensors.
        let (ri0, rb0) = make_frame("S0", &cam0, DEVICE_RIGHT, MATCH_GOOD | MATCH_STRONG);
        let (ri1, rb1) = make_frame("S1", &cam1, DEVICE_RIGHT, MATCH_GOOD | MATCH_STRONG);
        p.frame(&ri0, &rb0);
        p.frame(&ri1, &rb1);
        assert!(p.is_tracking(HAND_RIGHT), "right hand should be tracked");

        // Now present an un-identified OpenHMD pose for the overlapping left hand sitting right on
        // top of the tracked right hand; it must be filtered out instead of locking left onto right.
        let (li0, lb0) = make_frame("S0", &cam0, DEVICE_LEFT, MATCH_GOOD | MATCH_STRONG);
        let (li1, lb1) = make_frame("S1", &cam1, DEVICE_LEFT, MATCH_GOOD | MATCH_STRONG);
        p.frame(&li0, &lb0);
        p.frame(&li1, &lb1);
        assert!(
            !p.is_tracking(HAND_LEFT),
            "unidentified engine pose near opposite tracked hand must be rejected during overlap"
        );
    }

    #[test]
    fn pose_at_host_ns_interpolates_tracked_filter_history() {
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.015, -0.012, 0.008);
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cam0 = synth::look_at(Vector3::new(-2.0, 2.3, 1.8), target, true);
        let cam1 = synth::look_at(Vector3::new(2.0, 2.3, 1.8), target, false);
        let model = synth::camera_model();
        let mut rng = Rng::new(29);
        let motion = Motion::random(&mut rng, target);

        let mut p = Pipeline::new(Options {
            exposure_offset_ns: IMU_DELAY as i64 - HMD_DELAY as i64,
            ..Options::default()
        });
        p.sensor("SENSOR0", model, cam0);
        p.sensor("SENSOR1", model, cam1);
        p.body(DEVICE_RIGHT, leds.clone(), imu_pos);

        for step in 0..=100u64 {
            let h = H0 + step * 2_000_000;
            let mut d = [0u8; 64];
            d[0] = HMD_SENSORS_REPORT;
            d[8..12].copy_from_slice(&hmd_us(h).to_le_bytes());
            p.hmd_report(h + HMD_DELAY, &d);
            let t = (h - H0) as f64 * 1e-9;
            let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
            p.imu(HAND_RIGHT, h - C0, h + IMU_DELAY, motion.gyro(t), accel);

            if step >= 10 && step % 10 == 0 {
                let e = h;
                let pose = motion.pose(t);
                for (serial, cam) in [("SENSOR0", &cam0), ("SENSOR1", &cam1)] {
                    let cam_from_obj = cam.inverse() * pose;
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
                            let uv = model.project(&pc.coords)?;
                            Some(EngineBlob {
                                x: uv.x as f32,
                                y: uv.y as f32,
                                width: 3,
                                height: 3,
                                area: 9,
                                led_id: (1 << 8) | i as i32,
                            })
                        })
                        .collect();
                    let mut serial_bytes = [0 as std::ffi::c_char; 32];
                    for (dst, b) in serial_bytes.iter_mut().zip(serial.bytes()) {
                        *dst = b as std::ffi::c_char;
                    }
                    let mut info = FrameInfo {
                        serial: serial_bytes,
                        frame_start_host_ns: e,
                        exposure_valid: 1,
                        exposure_count: step as u32,
                        exposure_hmd_ts: hmd_us(e),
                        n_devices: 1,
                        ..Default::default()
                    };
                    let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
                    info.devices[0].device_id = DEVICE_RIGHT;
                    info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
                    info.devices[0].pose_valid = 1;
                    info.devices[0].cam_orient = o;
                    info.devices[0].cam_pos = q;
                    p.frame(&info, &blobs);
                }
            }
        }
        assert!(p.is_tracking(HAND_RIGHT));
        // Query 80 ms before latest (> 60 ms fallback window) to verify ESKF history interpolation.
        let mid_host_ns = H0 + 120_000_000 + HMD_DELAY;
        assert!(p.pose_at_host_ns(HAND_LEFT, mid_host_ns).is_none());

        let mid_pose = p
            .pose_at_host_ns(HAND_RIGHT, mid_host_ns)
            .expect("historical pose at mid_host_ns");
        let truth_mid = motion.pose(0.12);
        let latest = p.latest(HAND_RIGHT).expect("latest tracked pose");
        let err_mid = (mid_pose.translation.vector - truth_mid.translation.vector).norm();
        let err_latest = (latest.output.world_from_model.translation.vector
            - truth_mid.translation.vector)
            .norm();
        assert!(
            err_mid < 0.005,
            "expected close historical pose, got {err_mid:.4} m"
        );
        assert!(
            err_mid < err_latest,
            "expected pose_at_host_ns ({err_mid:.4} m) to beat latest ({err_latest:.4} m)"
        );
    }

    #[test]
    fn imu_without_drain_publishes_before_bounded_drain_and_matches_replay() {
        let mut rng = Rng::new(0x5eed_cafe);
        let leds = synth::touch_leds();
        let imu_pos = Vector3::new(0.01, -0.02, 0.015);
        let model = synth::camera_model();
        let target = Vector3::new(0.0, 1.0, 0.0);
        let cams: Vec<Isometry3<f64>> = [
            (Vector3::new(-2.0, 2.3, 1.8), true),
            (Vector3::new(2.0, 2.3, 1.8), false),
            (Vector3::new(0.3, 2.4, -2.2), true),
        ]
        .iter()
        .map(|&(p, flip)| synth::look_at(p, target, flip))
        .collect();
        let motion = Motion::random(&mut rng, target);
        let serial = |c: usize| -> [c_char; 32] {
            let mut s = [0 as c_char; 32];
            for (d, b) in s.iter_mut().zip(format!("CAM{c}").bytes()) {
                *d = b as c_char;
            }
            s
        };
        let hmd_us = |h: u64| ((h - H0) / 1000 + 1_000_000) as u32;

        let opts = Options {
            exposure_offset_ns: IMU_DELAY as i64 - HMD_DELAY as i64,
            ..Options::default()
        };
        let mut replay = Pipeline::new(opts.clone());
        let mut live = Pipeline::new(opts);
        for (c, &w) in cams.iter().enumerate() {
            let name = format!("CAM{c}");
            replay.sensor(&name, model, w);
            live.sensor(&name, model, w);
        }
        replay.body(crate::calib::DEVICE_RIGHT, leds.clone(), imu_pos);
        live.body(crate::calib::DEVICE_RIGHT, leds.clone(), imu_pos);

        // Seed HMD clock and an initial IMU before the first camera exposure so frames arrive early.
        enum Ev {
            Hmd(u64),
            Imu(u64, u64, Vector3<f64>, Vector3<f64>),
            Frame(Box<FrameInfo>, Vec<EngineBlob>),
        }
        let mut h = H0;
        let end = H0 + 1_200_000_000;
        let mut evs: Vec<(u64, u8, Ev)> = Vec::new();
        while h < end {
            evs.push((h + HMD_DELAY, 0, Ev::Hmd(h)));
            h += 2_000_000;
        }
        let mut h = H0 + 2_000_000;
        while h < end {
            let t = (h - H0) as f64 * 1e-9;
            let recv = h + IMU_DELAY;
            let accel = motion.accel(t, &imu_pos, &Vector3::new(0.0, 9.80665, 0.0));
            evs.push((recv, 1, Ev::Imu(h - C0, recv, motion.gyro(t), accel)));
            h += 2_000_000;
        }
        let mut k = 0u32;
        let mut e = H0 + 20_000_000;
        while e < end - 40_000_000 {
            let t = (e - H0) as f64 * 1e-9;
            let pose = motion.pose(t);
            for (c, w) in cams.iter().enumerate() {
                let cam_from_obj = w.inverse() * pose;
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
                        let uv = model.project(&pc.coords)?;
                        Some(EngineBlob {
                            x: (uv.x + rng.gauss() * 0.15) as f32,
                            y: (uv.y + rng.gauss() * 0.15) as f32,
                            width: 3,
                            height: 3,
                            area: 9,
                            led_id: (1 << 8) | i as i32,
                        })
                    })
                    .collect();
                let mut info = FrameInfo {
                    serial: serial(c),
                    frame_start_host_ns: e,
                    exposure_valid: 1,
                    exposure_count: k,
                    exposure_hmd_ts: hmd_us(e),
                    n_devices: 1,
                    ..Default::default()
                };
                let (o, q) = crate::calib::iso_to_xyzw(&cam_from_obj);
                info.devices[0].device_id = crate::calib::DEVICE_RIGHT;
                info.devices[0].match_flags = MATCH_GOOD | MATCH_STRONG;
                info.devices[0].pose_valid = 1;
                info.devices[0].cam_orient = o;
                info.devices[0].cam_pos = q;
                // Deliver all 3 cameras slightly before the IMU sample for exposure `e` lands,
                // reproducing the exact multi-camera Early queue burst on live radio arrival.
                evs.push((
                    e + 500_000 + c as u64 * 10_000,
                    2,
                    Ev::Frame(Box::new(info), blobs),
                ));
            }
            k += 1;
            e += 19_200_000;
        }
        evs.sort_by_key(|&(at, kind, _)| (at, kind));

        let mut verified_deferred_multi_cam_burst = false;
        for (at, _, ev) in evs {
            match ev {
                Ev::Hmd(h_ns) => {
                    replay.hmd_clock_sample(at, hmd_us(h_ns));
                    live.hmd_clock_sample(at, hmd_us(h_ns));
                }
                Ev::Imu(dev, recv, gyro, accel) => {
                    let _ = replay.imu(HAND_RIGHT, dev, recv, gyro, accel);

                    let before_frames = live.stats(HAND_RIGHT).frames;
                    let _ = live.imu_without_drain(HAND_RIGHT, dev, recv, gyro, accel);
                    // Fresh IMU publication never blocks on optical frame draining.
                    assert_eq!(live.stats(HAND_RIGHT).frames, before_frames);
                    let mut drained = 0usize;
                    while live.has_ready_pending() {
                        let n = live.drain_pending(HAND_RIGHT, 1);
                        assert!(n <= 1);
                        drained += n;
                    }
                    if drained == 3 {
                        verified_deferred_multi_cam_burst = true;
                    }
                }
                Ev::Frame(info, blobs) => {
                    replay.frame(&info, &blobs);
                    live.frame_with_overlap_hints_bounded(&info, &blobs, [None, None], 1);
                    while live.has_ready_pending() {
                        let n = live.drain_pending(HAND_RIGHT, 1);
                        assert!(n <= 1);
                    }
                }
            }
        }
        assert!(
            verified_deferred_multi_cam_burst,
            "expected at least one 3-camera exposure burst deferred past IMU publication"
        );
        let r_stats = replay.stats(HAND_RIGHT);
        let l_stats = live.stats(HAND_RIGHT);
        assert!(r_stats.updates > 50);
        assert_eq!(l_stats.imu_samples, r_stats.imu_samples);
        assert_eq!(l_stats.frames, r_stats.frames);
        assert_eq!(l_stats.updates, r_stats.updates);
        let r_out = replay.latest(HAND_RIGHT).unwrap();
        let l_out = live.latest(HAND_RIGHT).unwrap();
        assert_eq!(l_out.host_ns, r_out.host_ns);
        assert_eq!(l_out.last_fix_host_ns, r_out.last_fix_host_ns);
        assert!(
            (l_out.output.world_from_model.translation.vector
                - r_out.output.world_from_model.translation.vector)
                .norm()
                < 1e-12
        );
        assert!(
            l_out
                .output
                .world_from_model
                .rotation
                .angle_to(&r_out.output.world_from_model.rotation)
                < 1e-12
        );
        assert!((l_out.output.vel - r_out.output.vel).norm() < 1e-12);
        assert!((l_out.output.gyro_bias - r_out.output.gyro_bias).norm() < 1e-12);
        assert!((l_out.output.accel_bias - r_out.output.accel_bias).norm() < 1e-12);
    }
}

#[cfg(test)]
mod frame_allocation_tests {
    use super::*;
    use crate::track::tracker::stillness_tests::counted;

    #[test]
    fn last_hand_owns_frame_buffer_without_copying() {
        for n in [0, 1, 24, 100] {
            for left_consumes in [false, true] {
                let mut blobs: Vec<_> = (0..n)
                    .map(|i| Blob {
                        xy: Vector2::new(i as f64, -(i as f64)),
                        led_id: i,
                    })
                    .collect();
                let original = blobs.clone();
                let ptr = blobs.as_ptr();
                let left = left_consumes.then(|| frame_blobs_for_hand(&mut blobs, 0));
                assert_eq!(blobs, original);
                let (right, counts) = counted(|| frame_blobs_for_hand(&mut blobs, 1));
                assert_eq!(right, original);
                assert_eq!(right.as_ptr(), ptr);
                assert!(blobs.is_empty());
                assert_eq!(counts.0, 0);
                if let Some(mut left) = left {
                    assert_eq!(left, original);
                    left.clear();
                    assert_eq!(right, original);
                }
            }
        }
    }

    #[test]
    fn body_replacement_resets_hand_clock_and_pending_work() {
        let mut p = Pipeline::new(Options::default());
        let led = |x: f64| Led {
            pos: Vector3::new(x, 0.0, 0.0),
            dir: Vector3::new(0.0, 0.0, 1.0),
        };
        p.body(DEVICE_LEFT, vec![led(0.01)], Vector3::zeros());
        p.body(DEVICE_RIGHT, vec![led(0.02)], Vector3::zeros());
        // Seed left and right clocks with distinct offsets.
        p.clocks[HAND_LEFT].observe_continuous(1_000_000_000, 1_500_000_000);
        p.clocks[HAND_RIGHT].observe_continuous(1_000_000_000, 1_600_000_000);
        assert!(p.clocks[HAND_LEFT].valid());
        assert!(p.clocks[HAND_RIGHT].valid());
        p.probing[HAND_LEFT].push(PendingProbe {
            t_e: 1,
            camera: 0,
            blobs: Vec::new(),
            identity_epoch: 1,
        });
        p.identity_evidence.insert(
            0,
            [
                IdentityEvidence {
                    seen: true,
                    judgeable: true,
                },
                IdentityEvidence {
                    seen: true,
                    judgeable: false,
                },
            ],
        );
        // Replace left controller body; left clock and pending work reset, right stays intact.
        p.body(DEVICE_LEFT, vec![led(0.03)], Vector3::new(0.0, 0.01, 0.0));
        assert!(!p.clocks[HAND_LEFT].valid());
        assert!(p.probing[HAND_LEFT].is_empty());
        assert!(p.pending[HAND_LEFT].is_empty());
        assert!(p.inspection_starts[HAND_LEFT].is_empty());
        assert!(p.latest[HAND_LEFT].is_none());
        assert_eq!(
            p.identity_evidence[&0][HAND_LEFT],
            IdentityEvidence::default()
        );
        assert!(p.clocks[HAND_RIGHT].valid());
        assert!(p.identity_evidence[&0][HAND_RIGHT].seen);
        // Removing left drops its tracker and cached LEDs without touching right.
        p.remove_body(HAND_LEFT);
        assert!(!p.has_body(HAND_LEFT));
        assert!(p.body_leds[HAND_LEFT].is_none());
        assert!(p.has_body(HAND_RIGHT));
        assert!(p.body_leds[HAND_RIGHT].is_some());
    }
}

#[cfg(test)]
mod refit_collector_tests {
    use super::*;
    use crate::calib::capture::Observation;
    use nalgebra::{Translation3, UnitQuaternion};

    fn obs(camera: usize, t_e: u64, x_m: f64) -> AcceptedObs {
        AcceptedObs {
            camera,
            t_e,
            world_from_model: Isometry3::from_parts(
                Translation3::new(x_m, 1.0, 0.0),
                UnitQuaternion::identity(),
            ),
            pos_sd: 0.001,
            obs: (0..MIN_VIEW_OBS)
                .map(|led| Observation {
                    led,
                    xy: Vector2::new(100.0 + led as f64, 200.0),
                })
                .collect(),
        }
    }

    #[test]
    fn groups_by_hmd_exposure_and_preserves_newer_exposures_when_late_frame_arrives() {
        let mut c = RefitCollector::new(100, false);
        // Exposure 1 arrives from camera 0 and camera 1; camera 2 arrives 40 ms later (within the
        // staging window) after exposure 2 has already started arriving.
        c.push(0, DEVICE_LEFT, 10_000_000, 100_000_000, obs(0, 1, 0.0));
        c.push(0, DEVICE_LEFT, 10_000_000, 102_000_000, obs(1, 1, 0.0));
        c.push(0, DEVICE_LEFT, 110_000_000, 200_000_000, obs(0, 2, 0.05));
        c.push(0, DEVICE_LEFT, 10_000_000, 101_000_000, obs(2, 1, 0.0));
        assert_eq!(c.samples.len(), 0);
        // Exposure 3 arrives >100 ms after exposure 1 (flushes exposure 1 with all 3 cameras, while
        // keeping exposure 2 open).
        c.push(0, DEVICE_LEFT, 210_000_000, 300_000_000, obs(0, 3, 0.10));
        assert_eq!(c.samples.len(), 1);
        assert_eq!(c.samples[0].sample.views.len(), 3);
        // A late stray frame must not prematurely flush exposure 2 or 3.
        c.push(0, DEVICE_LEFT, 5_000_000, 95_000_000, obs(3, 0, -0.05));
        assert_eq!(c.samples.len(), 1);
        // Camera 1 completes exposure 2 and exposure 3.
        c.push(0, DEVICE_LEFT, 110_000_000, 202_000_000, obs(1, 2, 0.05));
        c.push(0, DEVICE_LEFT, 210_000_000, 302_000_000, obs(1, 3, 0.10));
        c.flush();
        assert_eq!(c.samples.len(), 3);
        assert_eq!(c.samples[1].sample.views.len(), 2);
        assert_eq!(c.samples[2].sample.views.len(), 2);
    }

    #[test]
    fn thins_stationary_poses_caps_storage_and_prunes_removed_cameras() {
        let mut c = RefitCollector::new(3, false);
        // Stationary controller: 10 exposures at the same pose collapse to 1 sample.
        for k in 0..10u64 {
            let t = (k + 1) * 150_000_000;
            c.push(0, DEVICE_LEFT, t, t, obs(0, t, 0.0));
            c.push(0, DEVICE_LEFT, t, t + 1_000_000, obs(1, t, 0.0));
        }
        c.flush();
        assert_eq!(c.samples.len(), 1);
        // Moving rapidly within REFIT_MIN_INTERVAL_NS of the kept sample (t=150 ms) is thinned.
        let burst_t = 200_000_000;
        c.push(0, DEVICE_LEFT, burst_t, burst_t, obs(0, burst_t, 0.08));
        c.push(
            0,
            DEVICE_LEFT,
            burst_t,
            burst_t + 1_000_000,
            obs(1, burst_t, 0.08),
        );
        c.flush();
        assert_eq!(c.samples.len(), 1);
        // Moving exposures beyond the cap evict the oldest.
        for k in 1..=5u64 {
            let t = (k + 20) * 150_000_000;
            let x = k as f64 * 0.05;
            c.push(0, DEVICE_LEFT, t, t, obs(0, t, x));
            c.push(0, DEVICE_LEFT, t, t + 1_000_000, obs(1, t, x));
            if k >= 4 {
                c.push(0, DEVICE_LEFT, t, t + 2_000_000, obs(2, t, x));
            }
        }
        c.flush();
        assert_eq!(c.samples.len(), 3);
        // Removing camera 0 leaves only the 2 samples that also had camera 1 + camera 2.
        c.remove_camera(0);
        assert_eq!(c.samples.len(), 2);
        assert!(c
            .samples
            .iter()
            .all(|s| s.sample.views.iter().all(|v| v.camera != 0)));

        // Trimming the oldest half keeps only the newest sample.
        let newest_t = c.samples.back().unwrap().sample.host_ns;
        let drop = c.samples.len() / 2;
        c.samples.drain(..drop);
        assert_eq!(c.samples.len(), 1);
        assert_eq!(c.samples[0].sample.host_ns, newest_t);
    }

    #[test]
    fn expire_keeps_fresh_staged_exposure_open_until_timeout() {
        let mut c = RefitCollector::new(100, false);
        c.push(0, DEVICE_LEFT, 10_000_000, 100_000_000, obs(0, 1, 0.0));
        c.push(0, DEVICE_LEFT, 10_000_000, 102_000_000, obs(1, 1, 0.0));
        // Tick 20 ms later must NOT flush this in-flight exposure prematurely.
        c.expire(120_000_000);
        assert_eq!(c.samples.len(), 0);
        // Sibling sensor arriving 30 ms after exposure merges into the exact same sample.
        c.push(0, DEVICE_LEFT, 10_000_000, 130_000_000, obs(2, 1, 0.0));
        assert_eq!(c.samples.len(), 0);
        // Once past REFIT_STAGE_TIMEOUT_NS (100 ms), expire emits one combined 3-view sample.
        c.expire(250_000_000);
        assert_eq!(c.samples.len(), 1);
        assert_eq!(c.samples[0].sample.views.len(), 3);
        assert_eq!(c.total_emitted, 1);
    }

    #[test]
    fn unthinned_refit_collector_keeps_single_view_and_dense_exposures() {
        let mut c = RefitCollector::new(0, true);
        for k in 0..5u64 {
            let t = (k + 1) * 20_000_000;
            let mut o = obs(0, t, 0.0);
            o.pos_sd = 0.015;
            c.push(0, DEVICE_LEFT, t, t, o);
        }
        c.flush();
        assert_eq!(c.samples.len(), 5);
        assert!(c.samples.iter().all(|s| s.sample.views.len() == 1));
    }

    #[test]
    fn clear_hand_state_clears_staged_refit_exposures() {
        let mut c = RefitCollector::new(0, true);
        c.push(
            0,
            DEVICE_LEFT,
            10_000_000,
            100_000_000,
            obs(0, 10_000_000, 0.0),
        );
        c.push(
            1,
            DEVICE_RIGHT,
            10_000_000,
            100_000_000,
            obs(0, 10_000_000, 0.0),
        );
        c.clear_hand(0);
        c.flush();
        assert_eq!(c.samples.len(), 1);
        assert_eq!(c.samples[0].sample.device_id, DEVICE_RIGHT);
    }
}
