// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Safe wrapper over the vendored OpenHMD engine. Not Send: create and use it on one thread, the
//! engine thread, with OpenHMD's auto-update thread disabled. Only `SensorRetirement` reaches it
//! from another thread.

use std::ffi::{c_char, c_int};
#[cfg(feature = "engine")]
use std::ffi::{c_void, CStr};
#[cfg(feature = "engine")]
use std::ptr;
#[cfg(feature = "engine")]
use std::sync::{Arc, Mutex};

use crate::ffi;
#[cfg(feature = "engine")]
use crate::shm::{HAND_LEFT, HAND_RIGHT};
use crate::status::sensor_identity;

#[cfg(any(feature = "engine", test))]
mod identity;
#[cfg(feature = "engine")]
pub use identity::ControllerIdentity;

pub use ffi::ohmd_cv1touch_blob as Blob;
pub use ffi::ohmd_cv1touch_controller as Controller;

/// The engine's `MAX_IMU_GAP_NS` (rift-tracker.c): over a longer gap between samples it restarts
/// a controller's motion.
const ENGINE_MAX_IMU_GAP_NS: u64 = 100_000_000;

/// A radio thread's sample (`RadioDecoder::decode`) over the engine's last view of its
/// controller: the sample's times, IMU and inputs, with the engine's estimates as of its last update.
/// The engine's orientations are turned on to the sample's time by the sample's rate less the
/// engine's bias, as the engine integrates the sample when it gets it, so a controller shown with
/// them is not a sample behind. The Touch IMU is unrotated in the controller, so the rate turns
/// them in their own frame.
pub fn with_radio_sample(last: &Controller, fast: &Controller) -> Controller {
    // both clocks extend the controller's 32-bit microsecond counter
    let ahead_us = ((fast.device_time_ns / 1000) as u32)
        .wrapping_sub((last.device_time_ns / 1000) as u32) as i32;
    // past its gap limit the engine restarts its motion; nothing to carry on then
    let turn = (ahead_us > 0 && ahead_us as u64 * 1000 <= ENGINE_MAX_IMU_GAP_NS).then(|| {
        let rate = |a: [f32; 3]| nalgebra::Vector3::new(a[0] as f64, a[1] as f64, a[2] as f64);
        nalgebra::UnitQuaternion::from_scaled_axis(
            (rate(fast.imu_gyro) - rate(last.gyro_bias)) * (ahead_us as f64 * 1e-6),
        )
    });
    let turned = |q: [f32; 4]| match turn {
        Some(turn) => {
            let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                q[3] as f64,
                q[0] as f64,
                q[1] as f64,
                q[2] as f64,
            )) * turn;
            [q.i as f32, q.j as f32, q.k as f32, q.w as f32]
        }
        None => q,
    };
    Controller {
        device_time_ns: fast.device_time_ns,
        received_host_ns: fast.received_host_ns,
        filter_ns: 0,
        imu_accel: fast.imu_accel,
        imu_gyro: fast.imu_gyro,
        view_orient: turned(last.view_orient),
        raw_orient: turned(last.raw_orient),
        buttons: fast.buttons,
        trigger: fast.trigger,
        grip: fast.grip,
        stick: fast.stick,
        cap: fast.cap,
        ..*last
    }
}
pub use ffi::ohmd_cv1touch_frame_info as FrameInfo;
pub use ffi::ohmd_cv1touch_inspection_identity as InspectionIdentity;
pub use ffi::ohmd_cv1touch_led as LedEntry;
pub use ffi::ohmd_cv1touch_sensor as Sensor;

/// Frames delivered by a camera, independent of analysis-buffer completion.
#[derive(Clone, Debug)]
pub struct SensorVideo {
    pub serial: String,
    pub frames_received: u64,
}

impl From<ffi::ohmd_cv1touch_sensor_video> for SensorVideo {
    fn from(video: ffi::ohmd_cv1touch_sensor_video) -> Self {
        Self {
            serial: cstr_field(&video.serial),
            frames_received: video.frames_received,
        }
    }
}

/// Negotiated camera input; JPEG frames become GRAY8 only after decoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum VideoFormat {
    Raw,
    Jpeg,
}

/// Independent quality stages. Raw video has no JPEG-decoded counter.
#[derive(Clone, Debug)]
pub struct SensorVideoQuality {
    pub serial: String,
    pub video_format: Option<VideoFormat>,
    pub frames_decoded: Option<u64>,
    pub frames_dropped: u64,
}

impl From<ffi::ohmd_cv1touch_sensor_video_quality> for SensorVideoQuality {
    fn from(quality: ffi::ohmd_cv1touch_sensor_video_quality) -> Self {
        let video_format = match quality.video_format {
            ffi::OHMD_CV1TOUCH_VIDEO_RAW => Some(VideoFormat::Raw),
            ffi::OHMD_CV1TOUCH_VIDEO_JPEG => Some(VideoFormat::Jpeg),
            _ => None,
        };
        Self {
            serial: cstr_field(&quality.serial),
            frames_decoded: (video_format == Some(VideoFormat::Jpeg))
                .then_some(quality.frames_decoded),
            frames_dropped: quality.frames_dropped,
            video_format,
        }
    }
}

/// Last USB video start attempt, retained through cleanup and until detach is reported.
#[derive(Clone, Debug, serde::Serialize)]
pub struct SensorStreamStart {
    scope: &'static str,
    pub serial: String,
    #[serde(skip)]
    pub attachment: Option<String>,
    pub error_kind: &'static str,
    pub error_code: i32,
    pub os_error: i32,
    /// Setting used by that attempt if it succeeded; none if it failed.
    pub alt_setting: Option<i32>,
}

impl From<ffi::ohmd_cv1touch_sensor_stream> for SensorStreamStart {
    fn from(s: ffi::ohmd_cv1touch_sensor_stream) -> Self {
        let serial = cstr_field(&s.serial);
        let attachment = sensor_attachment(&serial, s.attachment);
        Self {
            scope: "last_start_attempt",
            attachment,
            serial,
            error_kind: match s.error_kind {
                ffi::OHMD_CV1TOUCH_STREAM_ERROR_NONE => "none",
                ffi::OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH => "likely_usb_bandwidth",
                ffi::OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT => "sensor_init",
                ffi::OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY => "likely_usb_memory",
                _ => "other",
            },
            error_code: s.error_code,
            os_error: s.os_error,
            alt_setting: (s.alt_setting > 0).then_some(s.alt_setting),
        }
    }
}

/// Decode only complete discovery identities. Unknown/invalid data cannot spend an attempt.
fn sensor_attachment(serial: &str, key: ffi::ohmd_cv1touch_sensor_attachment) -> Option<String> {
    match key.kind {
        ffi::OHMD_CV1TOUCH_ATTACHMENT_SYSFS => {
            let bus = key.data[0] & 255;
            let address = (key.data[0] >> 8) & 255;
            let inode = u64::from(key.data[1]) | (u64::from(key.data[2]) << 32);
            (bus != 0 && address != 0 && inode != 0)
                .then(|| format!("sysfs:{bus}:{address}@{inode:016x}"))
        }
        ffi::OHMD_CV1TOUCH_ATTACHMENT_WINDOWS => {
            let arrival = u64::from(key.data[0]) | (u64::from(key.data[1]) << 32);
            (arrival != 0).then(|| {
                format!(
                    r"USB\VID_2833&PID_0211\{}@{arrival:016x}",
                    serial.to_ascii_uppercase()
                )
            })
        }
        _ => None,
    }
}

/// The native key of a watcher attachment (`platform::usb::Sensor::attachment`): the inverse of
/// `sensor_attachment`. Linux: "sysfs:{bus}:{address}@{inode:016x}", verified natively against the
/// pinned directory. Windows: "USB\VID_2833&PID_0211\{SERIAL}@{arrival:016x}", recorded as given.
/// None for anything else, such as an inode the scan could not read: that sensor is never opened
/// by a live add.
pub fn attachment_key(attachment: &str) -> Option<ffi::ohmd_cv1touch_sensor_attachment> {
    let (place, incarnation) = attachment.rsplit_once('@')?;
    let incarnation = u64::from_str_radix(incarnation, 16)
        .ok()
        .filter(|&i| i != 0)?;
    if let Some(place) = place.strip_prefix("sysfs:") {
        let (bus, address) = place.split_once(':')?;
        let (bus, address) = (bus.parse::<u8>().ok()?, address.parse::<u8>().ok()?);
        if bus == 0 || address == 0 {
            return None;
        }
        return Some(ffi::ohmd_cv1touch_sensor_attachment {
            kind: ffi::OHMD_CV1TOUCH_ATTACHMENT_SYSFS,
            data: [
                u32::from(bus) | (u32::from(address) << 8),
                incarnation as u32,
                (incarnation >> 32) as u32,
            ],
        });
    }
    place
        .to_ascii_uppercase()
        .starts_with(r"USB\VID_2833&PID_0211\")
        .then_some(ffi::ohmd_cv1touch_sensor_attachment {
            kind: ffi::OHMD_CV1TOUCH_ATTACHMENT_WINDOWS,
            data: [incarnation as u32, (incarnation >> 32) as u32, 0],
        })
}

/// How a live add ended (`Engine::poll_sensor_adds`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AddOutcome {
    /// In the engine's roster now, with its last-start record.
    Started,
    /// Opened, but its video did not start; the start is recorded (`SensorStreamStart`).
    StartFailed,
    /// No such USB device when the engine looked.
    NotFound,
    /// Another connection was at that place by then: nothing was opened.
    Stale,
    /// Opening or setting up the USB device failed (`SensorAdded::error_code`).
    OpenFailed,
    /// Ignored, unreadable, another serial than the one asked for, or already open.
    Rejected,
}

/// One finished live add.
#[derive(Clone, Debug)]
pub struct SensorAdded {
    pub outcome: AddOutcome,
    /// Serial and attachment as asked for; for `Started` and `StartFailed`, the start attempt.
    pub start: SensorStreamStart,
    /// libusb's code (or a negative errno) for `OpenFailed` and `StartFailed`.
    pub error_code: i32,
    /// Finding, opening and setting up the device, its calibration read included.
    pub open_ms: u32,
    /// Starting its video, through its radio setup.
    pub start_ms: u32,
    /// For `Started`, the lifetime its callbacks carry; else 0.
    pub lifetime: u64,
}

impl SensorAdded {
    // used by the engine, and by tests on any build
    #[cfg_attr(not(feature = "engine"), allow(dead_code))]
    fn from_native(added: &ffi::ohmd_cv1touch_sensor_added) -> Option<Self> {
        let outcome = match added.outcome {
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_STARTED => AddOutcome::Started,
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_START_FAILED => AddOutcome::StartFailed,
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_NOT_FOUND => AddOutcome::NotFound,
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_STALE => AddOutcome::Stale,
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_OPEN_FAILED => AddOutcome::OpenFailed,
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_REJECTED => AddOutcome::Rejected,
            _ => return None,
        };
        Some(Self {
            outcome,
            start: added.stream.into(),
            error_code: added.error_code,
            open_ms: added.open_ms,
            start_ms: added.start_ms,
            lifetime: added.lifetime,
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SensorPose {
    pub serial: String,
    /// camera -> world, x y z w (OpenCV camera axes).
    pub orient: [f32; 4],
    pub pos: [f32; 3],
}

#[derive(Debug, Clone, Default)]
pub struct EngineOptions {
    pub radio_wait_ms: i32,
    pub hmd_leds_off: bool,
    /// Rift sensor serials to leave closed.
    pub ignore_sensors: Vec<String>,
    /// Never place sensors at runtime; sensors without a fixed pose only observe.
    pub fixed_poses_only: bool,
    /// Calibrated sensor poses, copied into native context ownership before discovery.
    pub fixed_poses: Vec<SensorPose>,
    /// Seconds a motionless controller stays awake (0: always, else 5..=86400).
    pub controller_idle_timeout_s: u32,
}

/// Sensor video while idle (`Engine::set_video_state`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum VideoState {
    /// Streaming.
    #[default]
    Active = 0,
    /// Fast sleep: image sensors in standby, waking in about 50 ms.
    Standby = 1,
    /// Deep sleep: video stopped and its USB bandwidth freed, waking in about a second.
    Suspended = 2,
}

// used by the engine, and by tests on any build
#[cfg_attr(not(feature = "engine"), allow(dead_code))]
fn copy_cstr(dst: &mut [c_char], s: &str) {
    let room = dst.len() - 1;
    for (d, b) in dst.iter_mut().zip(s.bytes().take(room)) {
        *d = b as c_char;
    }
}

pub fn build_config(opts: &EngineOptions) -> ffi::ohmd_cv1touch_config {
    ffi::ohmd_cv1touch_config {
        radio_wait_ms: opts.radio_wait_ms,
        hmd_tracking: false,
        hmd_leds_off: opts.hmd_leds_off,
        fixed_poses_only: opts.fixed_poses_only,
        manage_idle_timeout: true,
        controller_idle_timeout_s: opts.controller_idle_timeout_s,
        ..Default::default()
    }
}

// used by the engine, and by tests on any build
#[cfg_attr(not(feature = "engine"), allow(dead_code))]
struct SensorConfig {
    ignored: Vec<[c_char; 32]>,
    poses: Vec<ffi::ohmd_cv1touch_sensor_pose>,
}

// used by the engine, and by tests on any build
/// A sensor serial as the engine takes it: 1 to 31 ASCII letters or digits, NUL-terminated.
fn serial(s: &str) -> Result<[c_char; 32], String> {
    if s.is_empty() || s.len() > 31 || !s.bytes().all(|b| b.is_ascii_alphanumeric()) {
        return Err("sensor serials must contain 1 to 31 ASCII letters or digits".into());
    }
    let mut out = [0; 32];
    copy_cstr(&mut out, s);
    Ok(out)
}

/// The engine matches serials without regard to ASCII letter case and refuses a list that names
/// one sensor twice, for every open attempt. Say which entries clash instead.
#[cfg_attr(not(feature = "engine"), allow(dead_code))]
fn refuse_repeated_sensors<'a>(
    serials: impl IntoIterator<Item = &'a str>,
    what: &str,
) -> Result<(), String> {
    let mut seen = std::collections::HashMap::new();
    for serial in serials {
        if let Some(first) = seen.insert(sensor_identity(serial), serial) {
            return Err(format!(
                "{what} {serial} names the same sensor as {first} (serial letter case does not matter)"
            ));
        }
    }
    Ok(())
}

#[cfg_attr(not(feature = "engine"), allow(dead_code))]
fn build_sensor_config(opts: &EngineOptions) -> Result<SensorConfig, String> {
    if opts.ignore_sensors.len() > c_int::MAX as usize
        || opts.fixed_poses.len() > c_int::MAX as usize
    {
        return Err("sensor configuration exceeds native index range".into());
    }
    let ignored = opts
        .ignore_sensors
        .iter()
        .map(|s| serial(s))
        .collect::<Result<Vec<_>, _>>()?;
    let poses = opts
        .fixed_poses
        .iter()
        .map(|p| {
            Ok(ffi::ohmd_cv1touch_sensor_pose {
                serial: serial(&p.serial)?,
                orient: p.orient,
                pos: p.pos,
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    refuse_repeated_sensors(
        opts.ignore_sensors.iter().map(String::as_str),
        "ignored sensor",
    )?;
    refuse_repeated_sensors(
        opts.fixed_poses.iter().map(|p| p.serial.as_str()),
        "calibrated sensor",
    )?;
    Ok(SensorConfig { ignored, poses })
}

/// Independent readers of the radio; device and receive clocks must stay with their reader.
#[derive(Clone, Copy, Debug, Default)]
pub enum RadioReader {
    #[default]
    Engine = 0,
    Radio = 1,
}

/// Native identity evidence from relative motion, never a waiver of the fusion attitude gate.
pub const MATCH_INSPECTION_IDENTITY: u32 = ffi::OHMD_CV1TOUCH_MATCH_INSPECTION_IDENTITY;
/// The inspected hand turned enough, on its own, for that identity to be judged.
pub const MATCH_INSPECTION_MOTION: u32 = ffi::OHMD_CV1TOUCH_MATCH_INSPECTION_MOTION;

/// Engine callbacks. `frame` runs on sensor analysis threads with the sensor lock held and
/// `report` on the engine thread: both must only copy data.
/// `lifetime` names the native sensor object a callback came from: never 0 and never reused in
/// the process (`SensorAdded::lifetime`, `Engine::sensor_lifetime`).
pub trait EngineSink: Send + Sync {
    fn frame(&self, info: &FrameInfo, lifetime: u64, blobs: &[Blob]);
    /// A native label search is about to start; retain its exposure until its deadline.
    fn search_started(&self, _info: &FrameInfo, _lifetime: u64, _remaining_ns: u64) {}
    /// Identity lifetimes are control evidence; retain invalidations even when dropping frames.
    /// `retired`: the object was retired first, so this may follow its successor's start.
    fn inspection_identity(
        &self,
        _event: &InspectionIdentity,
        _lifetime: u64,
        _retired: bool,
        _host_ns: u64,
    ) {
    }
    fn report(&self, source: i32, host_ns: u64, data: &[u8]);
    /// Runs in decoded message order on the named reader. Copy and return without waiting.
    #[allow(clippy::too_many_arguments)]
    fn activity(
        &self,
        _reader: RadioReader,
        _device: i32,
        _device_ns: u64,
        _host_ns: u64,
        _asleep: bool,
        _gyro_squared: f32,
    ) {
    }
    /// The frame's GRAY8 pixels, just before `frame` for the same frame (valid only for the call).
    fn image(
        &self,
        _info: &FrameInfo,
        _width: usize,
        _height: usize,
        _stride: usize,
        _pixels: &[u8],
    ) {
    }
}

/// The only native operation allowed away from the engine thread. Only the engine thread
/// changes the native sensor roster, under the roster lock that retirement holds while it takes
/// each sensor's lock. Drop invalidates this target before closing any native device and waits
/// for an in-flight retirement first.
#[cfg(feature = "engine")]
struct RetirementDevice(*mut ffi::ohmd_device);
#[cfg(feature = "engine")]
// SAFETY: only SensorRetirement uses the pointer, under its lifetime mutex, for retirement.
unsafe impl Send for RetirementDevice {}

/// The device a retirement targets, and per serial (`status::sensor_identity`) how many times the
/// engine thread released that serial's sensors (`Engine::release_sensor`).
#[cfg(feature = "engine")]
#[derive(Default)]
struct RetirementTarget {
    device: Option<RetirementDevice>,
    releases: std::collections::BTreeMap<String, u64>,
}

#[cfg(feature = "engine")]
#[derive(Clone, Default)]
pub struct SensorRetirement(Arc<Mutex<RetirementTarget>>);

/// A retirement as it was decided: of the serial's sensors in the engine's roster then. Taken
/// with the sensor watch held, it reaches no sensor the engine adds after releasing those.
#[cfg(feature = "engine")]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RetirementStamp {
    pub serial: String,
    releases: u64,
}

#[cfg(feature = "engine")]
impl SensorRetirement {
    fn invalidate(&self) {
        self.0.lock().unwrap().device.take();
    }

    /// A retirement of `serial`'s sensors in the roster now.
    pub fn stamp(&self, serial: &str) -> RetirementStamp {
        let serial = serial.to_string();
        let releases = self.0.lock().unwrap().releases_of(&serial);
        RetirementStamp { serial, releases }
    }

    /// The engine thread released `serial`'s sensors: retirements decided before reach none of
    /// its later ones.
    fn released(&self, serial: &str) {
        *self
            .0
            .lock()
            .unwrap()
            .releases
            .entry(sensor_identity(serial))
            .or_default() += 1;
    }

    /// Retires the sensors `stamp` was decided about; Ok(false) when the engine released them
    /// since, and any sensor of that serial in the roster now is a later one.
    pub fn retire(&self, stamp: &RetirementStamp) -> Result<bool, String> {
        let serial = self::serial(&stamp.serial)?;
        let target = self.0.lock().unwrap();
        if target.releases_of(&stamp.serial) != stamp.releases {
            return Ok(false);
        }
        let Some(device) = &target.device else {
            return Ok(true);
        };
        // SAFETY: the guard keeps the device alive; only this locked native operation is
        // exposed here. Native callbacks never acquire this guard.
        match unsafe { ffi::ohmd_cv1touch_retire_sensor(device.0, serial.as_ptr()) } {
            0 => Ok(true),
            _ => Err("the engine could not retire a sensor".into()),
        }
    }
}

#[cfg(feature = "engine")]
impl RetirementTarget {
    fn releases_of(&self, serial: &str) -> u64 {
        self.releases
            .get(&sensor_identity(serial))
            .copied()
            .unwrap_or(0)
    }
}

#[cfg(feature = "engine")]
pub struct Engine {
    ctx: *mut ffi::ohmd_context,
    hands: [*mut ffi::ohmd_device; 2],
    last_io_errors: u32,
    retirement: SensorRetirement,
    sink: *mut Arc<dyn EngineSink>,
    #[cfg(windows)]
    _sensor_attachments: Box<SensorAttachments>,
    /// The radio in place of the headset's, if any: the context's callbacks point at it, and it
    /// drops after the context.
    dongle: Option<Arc<crate::dongle::Dongle>>,
}

#[cfg(feature = "engine")]
mod callbacks;
#[cfg(feature = "engine")]
use callbacks::{activity_cb, frame_cb, identity_cb, image_cb, report_cb, search_cb};

/// Run Rust entered from C. A panic must not reach Rust's non-unwinding ABI diagnostic,
/// which writes directly to stderr. The daemon installs its nonblocking panic hook first.
#[cfg(feature = "engine")]
pub fn ffi_callback(run: impl FnOnce()) {
    if let Err(payload) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(run)) {
        // A user panic payload's destructor could panic again. We are terminating anyway.
        std::mem::forget(payload);
        // SAFETY: the native fatal path drains once within its bound and never returns.
        unsafe { ffi::ohmd_cv1touch_abort() };
    }
}

#[cfg(all(feature = "engine", any(windows, test)))]
struct SensorAttachments {
    // Box this owner so the callback's user pointer stays valid when Engine moves.
    sensors: Vec<crate::platform::usb::Sensor>,
}

#[cfg(all(feature = "engine", any(windows, test)))]
unsafe extern "C" fn sensor_attachment_cb(
    user: *mut std::ffi::c_void,
    serial: *const std::ffi::c_char,
    out: *mut crate::ffi::ohmd_cv1touch_sensor_attachment,
) {
    ffi_callback(|| unsafe {
        if user.is_null() || serial.is_null() || out.is_null() {
            return;
        }
        *out = Default::default();
        let snapshot = &*(user as *const SensorAttachments);
        let serial = std::ffi::CStr::from_ptr(serial).to_string_lossy();
        if let Some(sensor) = snapshot
            .sensors
            .iter()
            .find(|s| crate::status::same_sensor(&s.serial, &serial))
        {
            if let Some((_, arrival)) = sensor.attachment.rsplit_once('@') {
                if let Ok(arrival) = u64::from_str_radix(arrival, 16) {
                    if arrival != 0 {
                        (*out).kind = crate::ffi::OHMD_CV1TOUCH_ATTACHMENT_WINDOWS;
                        (*out).data = [arrival as u32, (arrival >> 32) as u32, 0];
                    }
                }
            }
        }
    });
}

/// A NUL-terminated C char array field as a String.
pub fn cstr_field(s: &[c_char]) -> String {
    let bytes: Vec<u8> = s
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

pub fn sensor_serial(s: &Sensor) -> String {
    cstr_field(&s.serial)
}

#[cfg(feature = "engine")]
impl Engine {
    /// Probes and opens both Touch controllers with OpenHMD's auto-update thread disabled: on
    /// `dongle` when given, with no headset, else on the headset's radio.
    pub fn open(
        opts: &EngineOptions,
        sink: Arc<dyn EngineSink>,
        dongle: Option<Arc<crate::dongle::Dongle>>,
    ) -> Result<Engine, String> {
        let sensors = build_sensor_config(opts)?;
        // Capture before creating the native context: a later USB listing can belong to a
        // replacement whose predecessor's failed stream object has already been freed.
        #[cfg(windows)]
        let sensor_attachments = Box::new(SensorAttachments {
            sensors: crate::platform::usb::sensors().unwrap_or_default(),
        });
        // SAFETY: FFI into OpenHMD; every pointer passed is valid for the call, and `sink` outlives
        // the context (freed in Drop after ohmd_ctx_destroy joins the engine's threads).
        unsafe {
            let ctx = ffi::ohmd_ctx_create();
            if ctx.is_null() {
                return Err("ohmd_ctx_create failed".into());
            }
            let sink = Box::into_raw(Box::new(sink));
            let mut engine = Engine {
                ctx,
                hands: [ptr::null_mut(); 2],
                last_io_errors: 0,
                retirement: SensorRetirement::default(),
                sink,
                #[cfg(windows)]
                _sensor_attachments: sensor_attachments,
                dongle,
            };
            if let Some(dongle) = &engine.dongle {
                ffi::ohmd_cv1touch_set_radio(ctx, &dongle_radio(dongle));
            }
            #[cfg(windows)]
            ffi::ohmd_cv1touch_set_sensor_attachment_callback(
                ctx,
                Some(sensor_attachment_cb),
                engine._sensor_attachments.as_ref() as *const SensorAttachments as *mut c_void,
            );
            let cfg = build_config(opts);
            ffi::ohmd_cv1touch_configure(ctx, &cfg);
            if ffi::ohmd_cv1touch_configure_sensors(
                ctx,
                sensors.ignored.as_ptr(),
                sensors.ignored.len(),
                sensors.poses.as_ptr(),
                sensors.poses.len(),
            ) != 0
            {
                return Err("native sensor configuration rejected (invalid/duplicate entry or allocation failure)".into());
            }
            ffi::ohmd_cv1touch_set_frame_callback(ctx, Some(frame_cb), sink as *mut c_void);
            ffi::ohmd_cv1touch_set_search_callback(ctx, Some(search_cb), sink as *mut c_void);
            ffi::ohmd_cv1touch_set_identity_callback(ctx, Some(identity_cb), sink as *mut c_void);
            ffi::ohmd_cv1touch_set_image_callback(ctx, Some(image_cb), sink as *mut c_void);
            ffi::ohmd_cv1touch_set_report_callback(ctx, Some(report_cb), sink as *mut c_void);
            ffi::ohmd_cv1touch_set_activity_callback(ctx, Some(activity_cb), sink as *mut c_void);

            let n = ffi::ohmd_ctx_probe(ctx);
            let settings = ffi::ohmd_device_settings_create(ctx);
            let manual: c_int = 0;
            ffi::ohmd_device_settings_seti(settings, ffi::OHMD_IDS_AUTOMATIC_UPDATE, &manual);
            for i in 0..n {
                let mut flags: c_int = 0;
                ffi::ohmd_list_geti(ctx, i, ffi::OHMD_DEVICE_FLAGS, &mut flags);
                // a C enum: unsigned under GCC, int under MSVC
                #[allow(clippy::unnecessary_cast)]
                let flags = flags as ffi::ohmd_device_flags;
                if flags & ffi::OHMD_DEVICE_FLAGS_NULL_DEVICE != 0 {
                    continue;
                }
                let hand = if flags & ffi::OHMD_DEVICE_FLAGS_LEFT_CONTROLLER != 0 {
                    HAND_LEFT
                } else if flags & ffi::OHMD_DEVICE_FLAGS_RIGHT_CONTROLLER != 0 {
                    HAND_RIGHT
                } else {
                    continue;
                };
                if engine.hands[hand].is_null() {
                    engine.hands[hand] = ffi::ohmd_list_open_device_s(ctx, i, settings);
                }
            }
            ffi::ohmd_device_settings_destroy(settings);
            if engine.hands.iter().any(|h| h.is_null()) {
                let why = CStr::from_ptr(ffi::ohmd_ctx_get_error(ctx))
                    .to_string_lossy()
                    .into_owned();
                return Err(controllers_unavailable(engine.dongle.is_some(), &why));
            }
            engine.last_io_errors = ffi::ohmd_cv1touch_get_io_errors(engine.hands[HAND_RIGHT]);
            engine.retirement.0.lock().unwrap().device =
                Some(RetirementDevice(engine.hands[HAND_RIGHT]));
            Ok(engine)
        }
    }

    /// One engine iteration: blocks up to radio_wait_ms for radio data, then drains pending
    /// reports. Err(()) when headset I/O failed during this iteration (unplugged).
    // The engine exposes only an I/O failure flag, with no error details to retain.
    #[allow(clippy::result_unit_err)]
    pub fn update(&mut self) -> Result<(), ()> {
        // SAFETY: valid context and device.
        unsafe {
            ffi::ohmd_ctx_update(self.ctx);
            let io = ffi::ohmd_cv1touch_get_io_errors(self.hands[HAND_RIGHT]);
            let failed = io != self.last_io_errors;
            self.last_io_errors = io;
            if failed {
                Err(())
            } else {
                Ok(())
            }
        }
    }

    /// A decoder for the radio thread (see `RadioDecoder`).
    ///
    /// # Safety
    /// The decoder points into the engine's headset: it must be dropped before the engine is.
    pub unsafe fn radio_decoder(&self) -> Option<RadioDecoder> {
        // SAFETY: valid device; the caller drops the decoder before the engine.
        let dec = unsafe { ffi::ohmd_cv1touch_radio_decoder_new(self.hands[HAND_RIGHT]) };
        (!dec.is_null()).then_some(RadioDecoder(dec))
    }

    /// Stable factory-calibration identity for this physical controller. Available after
    /// calibration is loaded; query on the engine thread and keep out of public logs.
    pub fn controller_identity(&self, hand: usize) -> Option<ControllerIdentity> {
        let device = *self.hands.get(hand)?;
        ControllerIdentity::query(|buf| {
            // SAFETY: buffer has the advertised size and this Engine owns the device.
            unsafe { ffi::ohmd_cv1touch_get_controller_identity(device, buf.as_mut_ptr(), 33) }
        })
    }

    /// Monotonic calibration generation for this controller (0 until calibrated; increments on
    /// every live controller swap).
    pub fn controller_calibration_gen(&self, hand: usize) -> u32 {
        let Some(&device) = self.hands.get(hand) else {
            return 0;
        };
        // SAFETY: valid device owned by this Engine.
        unsafe { ffi::ohmd_cv1touch_get_controller_calibration_gen(device) }
    }

    pub fn controller(&self, hand: usize) -> Option<Controller> {
        let mut c = Controller::default();
        // SAFETY: valid device and out-pointer.
        (unsafe { ffi::ohmd_cv1touch_get_controller(self.hands[hand], &mut c) } == 0).then_some(c)
    }

    pub fn sensors(&self) -> Vec<Sensor> {
        // SAFETY: valid device and out-pointers.
        unsafe {
            let n = ffi::ohmd_cv1touch_get_sensor_count(self.hands[HAND_RIGHT]);
            (0..n)
                .filter_map(|i| {
                    let mut s = Sensor::default();
                    (ffi::ohmd_cv1touch_get_sensor(self.hands[HAND_RIGHT], i, &mut s) == 0)
                        .then_some(s)
                })
                .collect()
        }
    }

    /// Read current acquisition counters by serial; discovery can change their set/order.
    pub fn sensor_video(&self) -> Vec<SensorVideo> {
        (0..c_int::MAX)
            .map_while(|index| {
                let mut video = ffi::ohmd_cv1touch_sensor_video::default();
                // SAFETY: this engine owns the device; output matches the native record.
                (unsafe {
                    ffi::ohmd_cv1touch_get_sensor_video(self.hands[HAND_RIGHT], index, &mut video)
                } == 0)
                    .then(|| video.into())
            })
            .collect()
    }

    /// Enumerate quality afresh and join by serial: native indices can change.
    pub fn sensor_video_quality(&self) -> Vec<SensorVideoQuality> {
        (0..c_int::MAX)
            .map_while(|index| {
                let mut quality = ffi::ohmd_cv1touch_sensor_video_quality::default();
                // SAFETY: this engine owns the device and the output matches the native ABI.
                (unsafe {
                    ffi::ohmd_cv1touch_get_sensor_video_quality(
                        self.hands[HAND_RIGHT],
                        index,
                        &mut quality,
                    )
                } == 0)
                    .then(|| quality.into())
            })
            .collect()
    }

    /// Read the complete last-start table each time: discovery changes its set/order.
    /// These records can outlive unplugging; they do not establish current USB presence.
    pub fn sensor_streams(&self) -> Vec<SensorStreamStart> {
        (0..c_int::MAX)
            .map_while(|index| {
                let mut stream = ffi::ohmd_cv1touch_sensor_stream::default();
                // SAFETY: this engine owns the device; the output has the advertised layout.
                (unsafe {
                    ffi::ohmd_cv1touch_get_sensor_stream(self.hands[HAND_RIGHT], index, &mut stream)
                } == 0)
                    .then(|| stream.into())
            })
            .collect()
    }

    /// The lifetime the callbacks of this serial's open, unretired sensor object carry. Call on
    /// the engine thread.
    pub fn sensor_lifetime(&self, serial: &str) -> Option<u64> {
        let serial_c = self::serial(serial).ok()?;
        let mut lifetime = 0;
        // SAFETY: this engine owns the device; serial is NUL-terminated and the output valid.
        (unsafe {
            ffi::ohmd_cv1touch_get_sensor_lifetime(
                self.hands[HAND_RIGHT],
                serial_c.as_ptr(),
                &mut lifetime,
            )
        } == 0)
            .then_some(lifetime)
    }

    /// Drop a detached serial's diagnostic without freeing its native sensor object.
    /// Repeated detach notifications are harmless. Call on the engine thread.
    pub fn forget_sensor_stream(&self, serial: &str) -> Result<(), String> {
        let serial_c = self::serial(serial)?;
        // SAFETY: valid device and a complete, NUL-terminated serial.
        if unsafe {
            ffi::ohmd_cv1touch_forget_sensor_stream(self.hands[HAND_RIGHT], serial_c.as_ptr())
        } == 0
        {
            Ok(())
        } else {
            Err(format!(
                "the engine could not clear video diagnostics for sensor {serial}"
            ))
        }
    }

    /// A retirement-only handle; safe to call from a watcher while an update is blocked.
    pub fn sensor_retirement(&self) -> SensorRetirement {
        self.retirement.clone()
    }

    /// Asks the engine's own worker to open and start sensor `serial` at the watcher's
    /// `attachment`, with `pose` (camera -> world) from its first frame; never blocks on USB.
    /// Ok(true) when queued, Ok(false) when that serial is already open or on its way.
    /// Engine thread only.
    pub fn add_sensor(
        &self,
        serial: &str,
        attachment: &str,
        pose: Option<&SensorPose>,
    ) -> Result<bool, String> {
        self.add_sensor_with_reset(serial, attachment, pose, false, false)
    }

    /// As [`Self::add_sensor`]; when `reset_usb` is true, requests a USB device reset before
    /// claiming interfaces and starting the stream (after confirming the device's serial); when
    /// `parked`, the engine keeps it out of tracking from its first frame until a pose is set.
    /// Engine thread only.
    pub fn add_sensor_with_reset(
        &self,
        serial: &str,
        attachment: &str,
        pose: Option<&SensorPose>,
        reset_usb: bool,
        parked: bool,
    ) -> Result<bool, String> {
        let serial_c = self::serial(serial)?;
        let key = attachment_key(attachment)
            .ok_or_else(|| format!("sensor {serial} has no attachment the engine can open"))?;
        let pose = pose
            .map(|p| {
                Ok::<_, String>(ffi::ohmd_cv1touch_sensor_pose {
                    serial: self::serial(&p.serial)?,
                    orient: p.orient,
                    pos: p.pos,
                })
            })
            .transpose()?;
        let flags = if reset_usb {
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_RESET_USB
        } else {
            0
        } | if parked {
            ffi::OHMD_CV1TOUCH_SENSOR_ADD_PARKED
        } else {
            0
        };
        // SAFETY: this engine owns the device; every pointer is valid for the call, and the
        // engine copies what it keeps.
        match unsafe {
            ffi::ohmd_cv1touch_add_sensor_with_flags(
                self.hands[HAND_RIGHT],
                serial_c.as_ptr(),
                &key,
                pose.as_ref().map_or(ptr::null(), |p| p as *const _),
                flags,
            )
        } {
            0 => Ok(true),
            1 => Ok(false),
            _ => Err(format!(
                "the engine could not queue sensor {serial} to be opened"
            )),
        }
    }

    /// The live adds that finished since the last call, in the order they finished. A started
    /// sensor is in the engine's roster now. Engine thread only.
    pub fn poll_sensor_adds(&self) -> Vec<SensorAdded> {
        let mut out = Vec::new();
        let mut batch = [ffi::ohmd_cv1touch_sensor_added::default(); 8];
        loop {
            // SAFETY: this engine owns the device; the buffer holds `batch.len()` records.
            let n = unsafe {
                ffi::ohmd_cv1touch_poll_sensor_adds(
                    self.hands[HAND_RIGHT],
                    batch.as_mut_ptr(),
                    batch.len() as c_int,
                )
            };
            let n = n.clamp(0, batch.len() as c_int) as usize;
            out.extend(batch[..n].iter().filter_map(SensorAdded::from_native));
            if n < batch.len() {
                return out;
            }
        }
    }

    /// Retires sensor `serial`, takes it out of the engine's roster and has the engine's worker
    /// free it; its last-start record stays until `forget_sensor_stream`. A retirement decided
    /// before reaches none of the serial's later sensors (`SensorRetirement::retire`). Engine
    /// thread only.
    pub fn release_sensor(&self, serial: &str) -> Result<(), String> {
        let serial_c = self::serial(serial)?;
        // SAFETY: valid device and a NUL-terminated serial.
        if unsafe { ffi::ohmd_cv1touch_release_sensor(self.hands[HAND_RIGHT], serial_c.as_ptr()) }
            == 0
        {
            self.retirement.released(serial);
            Ok(())
        } else {
            Err(format!("the engine could not release sensor {serial}"))
        }
    }

    /// Has the sensor worker bring every sensor's video to `state` while keeping the sensors
    /// open, calibrated and in the roster; the headset radio keeps running. Never waits for USB:
    /// Ok(true) while the worker may not have reached the state yet, which `poll_video_state`
    /// settles. A request while another is applied runs once it ends. Engine thread only.
    pub fn set_video_state(&self, state: VideoState) -> Result<bool, String> {
        // SAFETY: this engine owns the device.
        let n =
            unsafe { ffi::ohmd_cv1touch_set_video_state(self.hands[HAND_RIGHT], state as c_int) };
        match n {
            0 | 1 => Ok(n == 1),
            _ => Err("the engine could not start its sensor worker".to_string()),
        }
    }

    /// Settles `set_video_state`: None while the sensor worker may not have reached the
    /// requested state, then once Some with the number of sensors a wake released because
    /// their video did not restart, with their error in their last-start record. Engine thread
    /// only.
    pub fn poll_video_state(&self) -> Option<u32> {
        let mut failed: c_int = 0;
        // SAFETY: this engine owns the device; `failed` outlives the call.
        let pending =
            unsafe { ffi::ohmd_cv1touch_poll_video_state(self.hands[HAND_RIGHT], &mut failed) };
        (pending == 0).then(|| u32::try_from(failed).unwrap_or(0))
    }

    /// The video state last requested (`set_video_state`). Engine thread only.
    pub fn video_state(&self) -> VideoState {
        // SAFETY: this engine owns the device.
        match unsafe { ffi::ohmd_cv1touch_get_video_state(self.hands[HAND_RIGHT]) } {
            1 => VideoState::Standby,
            2 => VideoState::Suspended,
            _ => VideoState::Active,
        }
    }

    /// The 5-byte address of the radio serving the controllers: the headset's, or the
    /// FreeTouch dongle's. Keep it out of public logs.
    pub fn radio_address(&self) -> Option<[u8; 5]> {
        let mut buf = [0u8; 5];
        // SAFETY: this engine owns the device; `buf` holds the 5 bytes written.
        match unsafe {
            ffi::ohmd_cv1touch_get_radio_address(self.hands[HAND_RIGHT], buf.as_mut_ptr())
        } {
            0 => Some(buf),
            _ => self.dongle.as_ref().map(|d| d.identity.address),
        }
    }

    /// Seconds a motionless controller stays awake from now on (0: always, else 5..=86400).
    /// Err when the engine refuses it.
    pub fn set_controller_idle_timeout(&self, seconds: u32) -> Result<(), String> {
        // SAFETY: the context lives as long as this engine; the call is thread-safe.
        match unsafe { ffi::ohmd_cv1touch_set_controller_idle_timeout(self.ctx, seconds) } {
            0 => Ok(()),
            _ => Err(format!(
                "the engine refused a {seconds} s controller sleep timeout"
            )),
        }
    }

    /// Gives the open sensor `serial` the camera -> world pose it tracks with from its next frame
    /// on (its calibrated pose at start, until then). Err when no such sensor is open.
    pub fn set_sensor_pose(
        &self,
        serial: &str,
        orient_xyzw: [f64; 4],
        pos: [f64; 3],
    ) -> Result<(), String> {
        let pose = ffi::ohmd_cv1touch_sensor_pose {
            serial: self::serial(serial)?,
            orient: orient_xyzw.map(|v| v as f32),
            pos: pos.map(|v| v as f32),
        };
        // SAFETY: valid device and a complete, NUL-terminated pose structure.
        if unsafe { ffi::ohmd_cv1touch_set_sensor_pose(self.hands[HAND_RIGHT], &pose) } == 0 {
            Ok(())
        } else {
            Err(format!("the engine has no open sensor {serial}"))
        }
    }

    /// Requests labels with a native deadline, independently of the daemon's inspection timer.
    pub fn inspect_sensor(
        &self,
        serial: &str,
        hands: [bool; 2],
        timeout_ns: u64,
    ) -> Result<(), String> {
        let serial_c = self::serial(serial)?;
        // SAFETY: owned device and a complete, NUL-terminated serial.
        if unsafe {
            ffi::ohmd_cv1touch_inspect_sensor(
                self.hands[HAND_RIGHT],
                serial_c.as_ptr(),
                device_mask(hands),
                timeout_ns,
            )
        } == 0
        {
            Ok(())
        } else {
            Err(format!("the engine cannot inspect sensor {serial}"))
        }
    }

    /// Whether a queued restoration has reached the sensor and its preceding search stopped.
    /// A sensor no longer open has no search to wait for.
    pub fn sensor_pose_applied(&self, serial: &str) -> bool {
        let Ok(serial_c) = self::serial(serial) else {
            return false;
        };
        // SAFETY: owned device and a complete, NUL-terminated serial.
        unsafe {
            ffi::ohmd_cv1touch_sensor_pose_applied(self.hands[HAND_RIGHT], serial_c.as_ptr()) != 0
        }
    }

    /// The controller's factory LED model (empty until its calibration has been read over the radio).
    pub fn led_model(&self, hand: usize) -> Vec<LedEntry> {
        let mut buf = vec![LedEntry::default(); 64];
        // SAFETY: valid device; buf holds 64 entries.
        let n = unsafe {
            ffi::ohmd_cv1touch_get_led_model(self.hands[hand], buf.as_mut_ptr(), buf.len() as c_int)
        };
        buf.truncate(n.max(0) as usize);
        buf
    }

    /// The dongle the controllers are on, or None for the headset's radio.
    pub fn dongle(&self) -> Option<&Arc<crate::dongle::Dongle>> {
        self.dongle.as_ref()
    }

    pub fn haptic(&mut self, hand: usize, duration_s: f32, frequency_hz: f32, amplitude: f32) {
        // SAFETY: valid device.
        unsafe {
            if amplitude <= 0.0 {
                ffi::ohmd_device_set_haptics_off(self.hands[hand]);
            } else {
                ffi::ohmd_device_set_haptics_on(
                    self.hands[hand],
                    duration_s,
                    frequency_hz,
                    amplitude,
                );
            }
        }
    }
}

#[cfg(feature = "engine")]
impl Drop for Engine {
    fn drop(&mut self) {
        self.retirement.invalidate();
        // SAFETY: we own the context; destroying it stops all engine threads before the sink is freed.
        unsafe {
            for h in self.hands {
                if !h.is_null() {
                    ffi::ohmd_close_device(h);
                }
            }
            ffi::ohmd_ctx_destroy(self.ctx);
            drop(Box::from_raw(self.sink));
        }
    }
}

/// Why the engine did not open: the controllers are missing from the headset or the dongle.
#[cfg(feature = "engine")]
fn controllers_unavailable(dongle: bool, why: &str) -> String {
    if dongle {
        format!("Rift CV1 controllers not available (is the FreeTouch dongle plugged in?) {why}")
    } else {
        format!("Rift CV1 controllers not available (is the headset on USB?) {why}")
    }
}

/// The engine's view of `dongle` (`ohmd_cv1touch_set_radio`): callbacks into it, and its address.
#[cfg(feature = "engine")]
fn dongle_radio(dongle: &Arc<crate::dongle::Dongle>) -> ffi::ohmd_cv1touch_radio {
    use crate::dongle::{Dongle, Flash};
    use std::time::Duration;
    // SAFETY (all five): `user` is the engine's dongle, which outlives the context; buffers are
    // the engine's, of the sizes it passes.
    unsafe extern "C" fn read_report(
        user: *mut c_void,
        buf: *mut u8,
        size: c_int,
        wait_ms: c_int,
    ) -> c_int {
        let mut ret = -1;
        ffi_callback(|| unsafe {
            let dongle = &*(user as *const Dongle);
            let buf = std::slice::from_raw_parts_mut(buf, size.max(0) as usize);
            let wait = Duration::from_millis(wait_ms.max(0) as u64);
            ret = match dongle.read_report(buf, wait) {
                Ok(Some(n)) => n as c_int,
                Ok(None) => 0,
                Err(_) => -1,
            };
        });
        ret
    }
    unsafe extern "C" fn read_flash(
        user: *mut c_void,
        device_type: u8,
        offset: u16,
        length: u16,
        data: *mut u8,
    ) -> c_int {
        let mut ret = -1;
        ffi_callback(|| unsafe {
            let dongle = &*(user as *const Dongle);
            let data = std::slice::from_raw_parts_mut(data, usize::from(length));
            ret = match dongle.read_flash(device_type, offset, length, data) {
                Flash::Pending => 1,
                Flash::Done => 0,
                Flash::Failed => -1,
            };
        });
        ret
    }
    unsafe extern "C" fn send_haptics(
        user: *mut c_void,
        device_type: u8,
        low_freq: bool,
        amplitude: u8,
    ) -> c_int {
        let mut ret = -1;
        ffi_callback(|| unsafe {
            let dongle = &*(user as *const Dongle);
            ret = if dongle.haptic(device_type, low_freq, amplitude).is_ok() {
                0
            } else {
                -1
            };
        });
        ret
    }
    unsafe extern "C" fn cancel(user: *mut c_void) {
        ffi_callback(|| unsafe { (*(user as *const Dongle)).cancel_read() });
    }
    unsafe extern "C" fn exposure(
        user: *mut c_void,
        poll_ts: *mut u32,
        exposure_ts: *mut u32,
        count: *mut u16,
        host_ns: *mut u64,
    ) -> c_int {
        let mut ret = 0;
        ffi_callback(|| unsafe {
            if let Some(e) = (*(user as *const Dongle)).take_exposure() {
                (*poll_ts, *exposure_ts, *count, *host_ns) =
                    (e.poll_us, e.exposure_us, e.count, e.host_ns);
                ret = 1;
            }
        });
        ret
    }
    ffi::ohmd_cv1touch_radio {
        user: Arc::as_ptr(dongle) as *mut c_void,
        read_report: Some(read_report),
        read_flash: Some(read_flash),
        send_haptics: Some(send_haptics),
        cancel: Some(cancel),
        exposure: Some(exposure),
        address: dongle.identity.address,
    }
}

#[cfg(feature = "engine")]
/// Decodes radio reports the radio thread reads through a hidraw handle of its own, on its own copy
/// of each controller's state (`ohmd_cv1touch_radio_decode`): it never waits on the engine. Its
/// samples' device times run on its own clocks. It points into the engine's headset, so it must be
/// dropped before the engine that made it closes.
pub struct RadioDecoder(*mut ffi::ohmd_cv1touch_radio_decoder);

// SAFETY: the decoder's state is its own; of the engine's it reads only each controller's
// calibration, after a flag the engine sets once with release ordering.
#[cfg(feature = "engine")]
unsafe impl Send for RadioDecoder {}

#[cfg(feature = "engine")]
impl RadioDecoder {
    /// The calibrated controllers' samples (IMU, inputs, times) in one radio report received at
    /// `received_ns`: `out[..n]`.
    pub fn decode(&mut self, report: &[u8], received_ns: u64) -> ([Controller; 2], usize) {
        let mut out = [Controller::default(); 2];
        // SAFETY: valid decoder; `out` has room for the two messages a report carries.
        let n = unsafe {
            ffi::ohmd_cv1touch_radio_decode(
                self.0,
                report.as_ptr(),
                report.len() as c_int,
                received_ns,
                out.as_mut_ptr(),
            )
        };
        (out, n.clamp(0, 2) as usize)
    }

    /// Update every live sensor by serial while the native roster is stable.
    pub fn set_images_wanted(&mut self, wanted: impl Fn(&str, u64) -> bool) {
        fn set<F: Fn(&str, u64) -> bool>(decoder: &mut RadioDecoder, wanted: &F) {
            unsafe extern "C" fn visit<F: Fn(&str, u64) -> bool>(
                serial: *const std::ffi::c_char,
                lifetime: u64,
                data: *mut std::ffi::c_void,
            ) -> c_int {
                // SAFETY: the synchronous call supplies a native C string and our live closure.
                let serial = unsafe { std::ffi::CStr::from_ptr(serial) };
                let wanted = unsafe { &*data.cast::<F>() };
                // Fail open, including on panic: never unwind across the native roster lock.
                i32::from(
                    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        serial
                            .to_str()
                            .map_or(true, |serial| wanted(serial, lifetime))
                    }))
                    .unwrap_or(true),
                )
            }
            // SAFETY: native code does not retain the callback or its data.
            unsafe {
                ffi::ohmd_cv1touch_radio_decoder_set_images_wanted(
                    decoder.0,
                    Some(visit::<F>),
                    std::ptr::from_ref(wanted).cast_mut().cast(),
                );
            }
        }
        set(self, &wanted);
    }

    /// Leaves the controllers of `hands` (by hand index) out of the engine's brute-force pose
    /// search until the next call or the decoder's drop: the caller's tracker holds them, or they
    /// are asleep. The engine still matches them against its own priors.
    pub fn set_search_skip(&mut self, hands: [bool; 2]) {
        // SAFETY: valid decoder.
        unsafe { ffi::ohmd_cv1touch_radio_decoder_set_search_skip(self.0, device_mask(hands)) }
    }

    /// Calibration generation currently loaded in the decoder for `hand` (0 until calibrated).
    pub fn calibration_gen(&self, hand: usize) -> u32 {
        let device_id = match hand {
            HAND_RIGHT => 1,
            HAND_LEFT => 2,
            _ => return 0,
        };
        // SAFETY: valid decoder.
        unsafe { ffi::ohmd_cv1touch_radio_decoder_calibration_gen(self.0, device_id) }
    }
}

/// The engine's device mask for hands (bit 1 << OpenHMD device id; the headset, 0, never), as
/// its search skip and inspection requests take it.
#[cfg_attr(not(feature = "engine"), allow(dead_code))]
fn device_mask(hands: [bool; 2]) -> u32 {
    let mut mask = 0u32;
    if hands[crate::shm::HAND_LEFT] {
        mask |= 1 << crate::calib::DEVICE_LEFT;
    }
    if hands[crate::shm::HAND_RIGHT] {
        mask |= 1 << crate::calib::DEVICE_RIGHT;
    }
    mask
}

#[cfg(feature = "engine")]
impl Drop for RadioDecoder {
    fn drop(&mut self) {
        // SAFETY: made by ohmd_cv1touch_radio_decoder_new, freed once.
        unsafe { ffi::ohmd_cv1touch_radio_decoder_free(self.0) }
    }
}

#[cfg(test)]
mod tests {
    /// A failed open names the radio the controllers were to come from.
    #[cfg(feature = "engine")]
    #[test]
    fn a_failed_open_names_the_radio() {
        assert!(super::controllers_unavailable(true, "").contains("FreeTouch dongle plugged in"));
        assert!(super::controllers_unavailable(false, "").contains("headset on USB"));
    }

    #[test]
    fn discovery_identity_round_trips_pinned_sysfs_and_windows_arrival() {
        use crate::ffi;
        let mut key = ffi::ohmd_cv1touch_sensor_attachment {
            kind: ffi::OHMD_CV1TOUCH_ATTACHMENT_SYSFS,
            data: [1 | (7 << 8), 0x9abcdef0, 0x12345678],
        };
        assert_eq!(
            super::sensor_attachment("SENSORALPHA", key).as_deref(),
            Some("sysfs:1:7@123456789abcdef0")
        );
        let mut raw = ffi::ohmd_cv1touch_sensor_stream {
            attachment: key,
            ..Default::default()
        };
        for (out, byte) in raw.serial.iter_mut().zip(b"SENSORALPHA") {
            *out = *byte as std::ffi::c_char;
        }
        let start: super::SensorStreamStart = raw.into();
        assert_eq!(
            start.attachment.as_deref(),
            Some("sysfs:1:7@123456789abcdef0")
        );
        key.data[1] = 0;
        key.data[2] = 0;
        assert!(super::sensor_attachment("SENSORALPHA", key).is_none());
        key.kind = ffi::OHMD_CV1TOUCH_ATTACHMENT_USB;
        assert!(
            super::sensor_attachment("SENSORALPHA", key).is_none(),
            "location alone has no incarnation"
        );
        key.kind = ffi::OHMD_CV1TOUCH_ATTACHMENT_WINDOWS;
        key.data = [0x9abcdef0, 0x12345678, 0];
        assert_eq!(
            super::sensor_attachment("SensorAlpha", key).as_deref(),
            Some(r"USB\VID_2833&PID_0211\SENSORALPHA@123456789abcdef0")
        );
        key.data = [0; 3];
        assert!(super::sensor_attachment("SENSORALPHA", key).is_none());
        assert_eq!(std::mem::size_of::<ffi::ohmd_cv1touch_sensor_stream>(), 64);
    }

    /// A live add hands the engine the key the watcher's attachment names: the exact inverse of
    /// how the engine reports a start's attachment, on both platforms.
    #[test]
    fn a_watcher_attachment_round_trips_to_the_engines_key() {
        use crate::ffi;
        for attachment in [
            "sysfs:1:7@123456789abcdef0",
            "sysfs:255:127@0000000000000001",
            r"USB\VID_2833&PID_0211\SENSORALPHA@123456789abcdef0",
        ] {
            let key = super::attachment_key(attachment).expect(attachment);
            assert_eq!(
                super::sensor_attachment("SensorAlpha", key).as_deref(),
                Some(attachment)
            );
        }
        let key = super::attachment_key("sysfs:3:20@00000000deadbeef").unwrap();
        assert_eq!(key.kind, ffi::OHMD_CV1TOUCH_ATTACHMENT_SYSFS);
        assert_eq!(key.data, [3 | (20 << 8), 0xdeadbeef, 0]);
        // lower-case Windows instance IDs are the same device
        let key = super::attachment_key(r"usb\vid_2833&pid_0211\SENSORALPHA@0000000000000002");
        assert_eq!(
            key.map(|k| (k.kind, k.data)),
            Some((ffi::OHMD_CV1TOUCH_ATTACHMENT_WINDOWS, [2, 0, 0]))
        );
        for unusable in [
            "",
            "sysfs:1:7@unknown",
            "sysfs:1:7@0000000000000000",
            "sysfs:0:7@0000000000000001",
            "sysfs:1:0@0000000000000001",
            "sysfs:1:256@0000000000000001",
            "sysfs:1@0000000000000001",
            "port-a-1",
            r"USB\VID_2833&PID_0201\SENSORALPHA@0000000000000002",
            r"USB\VID_2833&PID_0211\SENSORALPHA",
        ] {
            assert!(super::attachment_key(unusable).is_none(), "{unusable}");
        }
    }

    #[test]
    fn a_finished_add_keeps_its_outcome_record_and_times() {
        use crate::ffi;
        let mut native = ffi::ohmd_cv1touch_sensor_added {
            outcome: ffi::OHMD_CV1TOUCH_SENSOR_ADD_START_FAILED,
            error_code: -1,
            open_ms: 65,
            start_ms: 1130,
            lifetime: 41,
            ..Default::default()
        };
        for (out, byte) in native.stream.serial.iter_mut().zip(b"SENSORALPHA") {
            *out = *byte as std::ffi::c_char;
        }
        native.stream.error_kind = ffi::OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_BANDWIDTH;
        native.stream.attachment = super::attachment_key("sysfs:1:7@0000000000000009").unwrap();
        let added = super::SensorAdded::from_native(&native).unwrap();
        assert_eq!(added.outcome, super::AddOutcome::StartFailed);
        assert_eq!(
            (
                added.error_code,
                added.open_ms,
                added.start_ms,
                added.lifetime
            ),
            (-1, 65, 1130, 41)
        );
        assert_eq!(added.start.serial, "SENSORALPHA");
        assert_eq!(added.start.error_kind, "likely_usb_bandwidth");
        native.stream.error_kind = ffi::OHMD_CV1TOUCH_STREAM_ERROR_LIKELY_USB_MEMORY;
        assert_eq!(
            super::SensorAdded::from_native(&native)
                .unwrap()
                .start
                .error_kind,
            "likely_usb_memory"
        );
        native.stream.error_kind = ffi::OHMD_CV1TOUCH_STREAM_ERROR_SENSOR_INIT;
        assert_eq!(
            super::SensorAdded::from_native(&native)
                .unwrap()
                .start
                .error_kind,
            "sensor_init"
        );
        assert_eq!(
            added.start.attachment.as_deref(),
            Some("sysfs:1:7@0000000000000009")
        );
        native.outcome = 99;
        assert!(super::SensorAdded::from_native(&native).is_none());
        assert_eq!(std::mem::size_of::<ffi::ohmd_cv1touch_sensor_added>(), 88);
    }

    #[cfg(feature = "engine")]
    #[test]
    fn windows_discovery_callback_uses_only_its_pre_enumeration_snapshot() {
        let mut snapshot = super::SensorAttachments {
            sensors: vec![crate::platform::usb::Sensor {
                serial: "SensorAlpha".into(),
                attachment: r"USB\VID_2833&PID_0211\SENSORALPHA@123456789abcdef0".into(),
                ready: true,
            }],
        };
        let serial = std::ffi::CString::new("sensoralpha").unwrap();
        let mut out = crate::ffi::ohmd_cv1touch_sensor_attachment::default();
        // SAFETY: all callback pointers refer to live fixtures for the entire call.
        unsafe {
            super::sensor_attachment_cb(
                &mut snapshot as *mut _ as *mut _,
                serial.as_ptr(),
                &mut out,
            );
        }
        assert_eq!(
            super::sensor_attachment("SENSORALPHA", out).as_deref(),
            Some(r"USB\VID_2833&PID_0211\SENSORALPHA@123456789abcdef0")
        );
        let later = std::ffi::CString::new("SENSORLATER").unwrap();
        // It arrived after the snapshot, so a completion listing cannot invent its generation.
        unsafe {
            super::sensor_attachment_cb(
                &mut snapshot as *mut _ as *mut _,
                later.as_ptr(),
                &mut out,
            );
        }
        assert!(super::sensor_attachment("SENSORLATER", out).is_none());
    }

    use super::*;

    /// A retirement decided before the engine released the serial's sensors reaches none it
    /// added since: decided with the sensor watch held, it was about the released ones.
    #[cfg(feature = "engine")]
    #[test]
    fn hotplug_a_retirement_reaches_no_sensor_added_after_a_release() {
        // no native device: a retirement that goes ahead calls nothing
        let retirement = SensorRetirement::default();
        let before = retirement.stamp("SensorAlpha");
        assert_eq!(retirement.retire(&before), Ok(true));
        retirement.released("SENSORALPHA");
        assert_eq!(
            retirement.retire(&before),
            Ok(false),
            "decided before the release"
        );
        assert_eq!(
            retirement.retire(&retirement.stamp("sensoralpha")),
            Ok(true)
        );
        assert_eq!(
            retirement.retire(&retirement.stamp("SENSORBETA")),
            Ok(true),
            "another serial"
        );
    }

    #[cfg(feature = "engine")]
    #[test]
    fn hotplug_retirement_cannot_outlive_its_native_device() {
        use std::sync::mpsc;
        use std::time::Duration;
        let retirement = SensorRetirement::default();
        retirement.0.lock().unwrap().device =
            Some(RetirementDevice(std::ptr::NonNull::dangling().as_ptr()));
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        let (closed_tx, closed_rx) = mpsc::channel();
        std::thread::scope(|scope| {
            let r = &retirement;
            scope.spawn(move || {
                // a retirement in flight holds the target
                let _target = r.0.lock().unwrap();
                entered_tx.send(()).unwrap();
                release_rx.recv_timeout(Duration::from_secs(2)).unwrap();
            });
            entered_rx.recv_timeout(Duration::from_secs(1)).unwrap();
            scope.spawn(move || {
                r.invalidate();
                closed_tx.send(()).unwrap();
            });
            let early = closed_rx.recv_timeout(Duration::from_millis(50)).is_ok();
            release_tx.send(()).unwrap();
            if !early {
                closed_rx.recv_timeout(Duration::from_secs(1)).unwrap();
            }
            assert!(
                !early,
                "close must wait for the retirement using its native device"
            );
        });
        assert!(
            retirement.0.lock().unwrap().device.is_none(),
            "a retained handle must never touch a closed device"
        );
    }

    #[test]
    fn quality_mapping_preserves_unknown_raw_jpeg_and_u64_values() {
        for (format, expected) in [
            (ffi::OHMD_CV1TOUCH_VIDEO_RAW, Some(VideoFormat::Raw)),
            (ffi::OHMD_CV1TOUCH_VIDEO_JPEG, Some(VideoFormat::Jpeg)),
            (ffi::OHMD_CV1TOUCH_VIDEO_UNKNOWN, None),
            (99, None),
        ] {
            for count in [0, u64::MAX] {
                let mut native = ffi::ohmd_cv1touch_sensor_video_quality {
                    video_format: format,
                    frames_decoded: count,
                    frames_dropped: count,
                    ..Default::default()
                };
                native.serial[0] = b'X' as _;
                let q = SensorVideoQuality::from(native);
                assert_eq!(q.serial, "X");
                assert_eq!(q.video_format, expected);
                assert_eq!(
                    q.frames_decoded,
                    (expected == Some(VideoFormat::Jpeg)).then_some(count)
                );
                assert_eq!(q.frames_dropped, count);
            }
        }
        assert_eq!(std::mem::size_of::<ffi::ohmd_cv1touch_sensor_video>(), 40);
        assert_eq!(
            std::mem::size_of::<ffi::ohmd_cv1touch_sensor_video_quality>(),
            56
        );
    }

    #[test]
    fn the_device_mask_names_controllers_by_engine_device_id() {
        assert_eq!(device_mask([false, false]), 0);
        assert_eq!(device_mask([true, false]), 1 << 2, "left is device 2");
        assert_eq!(device_mask([false, true]), 1 << 1, "right is device 1");
        assert_eq!(device_mask([true, true]), 0b110, "never the headset");
    }

    #[test]
    fn config_carries_fixed_poses_and_ignores() {
        let opts = EngineOptions {
            radio_wait_ms: 2,
            hmd_leds_off: true,
            ignore_sensors: vec!["WMTD000000004".into()],
            fixed_poses_only: true,
            fixed_poses: vec![SensorPose {
                serial: "WMTD000000001".into(),
                orient: [0.0, 0.0, 0.0, 1.0],
                pos: [1.0, 2.0, 3.0],
            }],
            controller_idle_timeout_s: 120,
        };
        let cfg = build_config(&opts);
        assert_eq!(cfg.controller_idle_timeout_s, 120);
        assert!(cfg.fixed_poses_only && cfg.hmd_leds_off && cfg.radio_wait_ms == 2);
        assert!(cfg.manage_idle_timeout);
        let sensors = build_sensor_config(&opts).unwrap();
        assert_eq!(cstr_field(&sensors.ignored[0]), "WMTD000000004");
        assert_eq!(cstr_field(&sensors.poses[0].serial), "WMTD000000001");
        assert_eq!(sensors.poses[0].pos, [1.0, 2.0, 3.0]);
        assert_eq!(sensors.poses.len(), 1);
    }

    #[test]
    fn all_sensor_configuration_entries_are_marshaled_without_truncation() {
        let mut opts = EngineOptions::default();
        for i in 0..65 {
            opts.ignore_sensors.push(format!("TEST{i:06}"));
            opts.fixed_poses.push(SensorPose {
                serial: format!("POSE{i:06}"),
                orient: [0., 0., 0., 1.],
                pos: [i as f32, 0., 0.],
            });
        }
        let sensors = build_sensor_config(&opts).unwrap();
        assert_eq!(sensors.ignored.len(), 65);
        assert_eq!(sensors.poses.len(), 65);
        assert_eq!(cstr_field(&sensors.ignored[64]), "TEST000064");
        assert_eq!(sensors.poses[64].pos[0], 64.);
        for bad in ["", "bad/name", "01234567890123456789012345678901é"] {
            opts.ignore_sensors[0] = bad.into();
            assert!(build_sensor_config(&opts).is_err());
        }
    }

    /// The engine refuses a sensor named twice, case included: say which entries clash, not
    /// "rejected" on every open attempt.
    #[test]
    fn sensors_named_twice_in_any_letter_case_are_refused_by_name() {
        let pose = |serial: &str| SensorPose {
            serial: serial.into(),
            orient: [0., 0., 0., 1.],
            pos: [0., 0., 0.],
        };
        let mut opts = EngineOptions {
            ignore_sensors: vec!["camera1".into(), "CAMERA2".into()],
            fixed_poses: vec![pose("camera3"), pose("CAMERA4")],
            ..Default::default()
        };
        assert!(build_sensor_config(&opts).is_ok());
        opts.ignore_sensors.push("CAMERA1".into());
        let err = build_sensor_config(&opts).err().unwrap();
        assert!(
            err.contains("ignored sensor CAMERA1 names the same sensor as camera1"),
            "{err}"
        );
        opts.ignore_sensors.pop();
        opts.fixed_poses.push(pose("Camera3"));
        let err = build_sensor_config(&opts).err().unwrap();
        assert!(
            err.contains("calibrated sensor Camera3 names the same sensor as camera3"),
            "{err}"
        );
    }

    #[test]
    fn a_radio_sample_rides_on_the_engines_last_controller() {
        let mut last = Controller {
            calibrated: true,
            device_time_ns: 1_000,
            received_host_ns: 5_000,
            last_pose_fix_device_ns: 900,
            filter_ns: 70,
            buttons: 1,
            trigger: 0.1,
            ..Default::default()
        };
        last.view_pos = [1.0, 2.0, 3.0];
        last.gyro_bias = [0.01, 0.0, 0.0];
        last.imu_gyro = [0.5, 0.0, 0.0];
        let fast = Controller {
            calibrated: true,
            device_time_ns: 3_500,
            received_host_ns: 7_600,
            buttons: 3,
            trigger: 0.8,
            grip: 0.4,
            stick: [0.2, -0.1],
            cap: [1.0, 0.0, 0.5, 0.0, 1.2],
            device_id: 2,
            imu_accel: [0.0, 9.8, 0.0],
            imu_gyro: [2.0, 0.0, 0.0],
            ..Default::default()
        };
        let c = with_radio_sample(&last, &fast);
        // the new sample: its times, IMU and inputs
        assert_eq!(
            (c.device_time_ns, c.received_host_ns, c.filter_ns),
            (3_500, 7_600, 0)
        );
        assert_eq!((c.imu_gyro, c.imu_accel), (fast.imu_gyro, fast.imu_accel));
        assert_eq!(
            (c.buttons, c.trigger, c.grip, c.stick, c.cap),
            (3, 0.8, 0.4, [0.2, -0.1], fast.cap)
        );
        // the engine's estimates as of its last update
        assert_eq!(
            (c.view_pos, c.gyro_bias, c.last_pose_fix_device_ns),
            ([1.0, 2.0, 3.0], [0.01, 0.0, 0.0], 900)
        );
        assert!(c.calibrated);
    }

    #[test]
    fn a_radio_sample_turns_the_engines_orientation_by_its_own_rate() {
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let last = Controller {
            // a quarter turn about z, 1 ms before the 32-bit microsecond counter wraps
            device_time_ns: (u32::MAX as u64 + 1 - 1000) * 1000,
            view_orient: [0.0, 0.0, half, half],
            raw_orient: [0.0, 0.0, 0.0, 1.0],
            gyro_bias: [0.5, 0.0, 0.0],
            ..Default::default()
        };
        let fast = Controller {
            // 1 ms after: the radio thread's clock, started after the wrap, does not count it
            device_time_ns: 1_000_000,
            imu_gyro: [4.5, 0.0, 0.0],
            ..Default::default()
        };
        // 2 ms at 4 rad/s about the controller's own x: 8 mrad
        let (s, w) = (0.004f32.sin(), 0.004f32.cos());
        let c = with_radio_sample(&last, &fast);
        let close = |a: [f32; 4], b: [f32; 4]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-6);
        assert!(close(c.raw_orient, [s, 0.0, 0.0, w]), "{:?}", c.raw_orient);
        // body frame: x turned onto y by the quarter turn about z
        assert!(
            close(c.view_orient, [s * half, s * half, w * half, w * half]),
            "{:?}",
            c.view_orient
        );
        // a sample the engine already has, or one past its gap limit, turns nothing
        for device_time_ns in [last.device_time_ns, last.device_time_ns + 100_001_000] {
            let c = with_radio_sample(
                &last,
                &Controller {
                    device_time_ns,
                    ..fast
                },
            );
            assert_eq!(
                (c.view_orient, c.raw_orient),
                (last.view_orient, last.raw_orient)
            );
        }
    }
}
