// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Minimal headless OpenXR client over the C API, loaded at runtime from the OpenXR loader: the
//! headset's pose in the runtime's STAGE space, for headset alignment without SteamVR. The active
//! runtime needs `XR_MND_headless` (Monado has it) to run a session without rendering, and
//! `XR_KHR_convert_timespec_time` to locate the headset at a CLOCK_MONOTONIC instant, the clock
//! cv1touchd stamps the controllers with.

use std::ffi::{c_char, c_void, CStr};
use std::path::Path;

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};

use crate::platform::dylib::Library;
use crate::vr;

/// The tracking system name a registration made through OpenXR records for its headset.
pub const TRACKING_SYSTEM: &str = crate::align::OPENXR_SYSTEM;

const LOADERS: [&str; 2] = ["libopenxr_loader.so.1", "libopenxr_loader.so"];
const HEADLESS: &CStr = c"XR_MND_headless";
const TIMESPEC: &CStr = c"XR_KHR_convert_timespec_time";

type XrResult = i32;
type Handle = u64;

const TYPE_EXTENSION_PROPERTIES: i32 = 2;
const TYPE_INSTANCE_CREATE_INFO: i32 = 3;
const TYPE_SYSTEM_GET_INFO: i32 = 4;
const TYPE_SYSTEM_PROPERTIES: i32 = 5;
const TYPE_SESSION_CREATE_INFO: i32 = 8;
const TYPE_INSTANCE_PROPERTIES: i32 = 32;
const TYPE_REFERENCE_SPACE_CREATE_INFO: i32 = 37;
const TYPE_SPACE_LOCATION: i32 = 42;
const FORM_FACTOR_HEAD_MOUNTED_DISPLAY: i32 = 1;
const REFERENCE_SPACE_VIEW: i32 = 1;
const REFERENCE_SPACE_STAGE: i32 = 3;
/// Orientation and position both valid and tracked.
const LOCATION_TRACKED: u64 = 0xf;
/// XR_MAKE_VERSION(1, 0, 0): every runtime that speaks OpenXR 1.x accepts it.
const API_VERSION_1_0: u64 = 1 << 48;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Posef {
    /// x y z w
    pub orientation: [f32; 4],
    pub position: [f32; 3],
}

#[repr(C)]
struct ExtensionProperties {
    ty: i32,
    next: *mut c_void,
    name: [c_char; 128],
    version: u32,
}

#[repr(C)]
struct ApplicationInfo {
    application_name: [c_char; 128],
    application_version: u32,
    engine_name: [c_char; 128],
    engine_version: u32,
    api_version: u64,
}

#[repr(C)]
struct InstanceCreateInfo {
    ty: i32,
    next: *const c_void,
    flags: u64,
    application: ApplicationInfo,
    layer_count: u32,
    layers: *const *const c_char,
    extension_count: u32,
    extensions: *const *const c_char,
}

#[repr(C)]
struct InstanceProperties {
    ty: i32,
    next: *mut c_void,
    runtime_version: u64,
    runtime_name: [c_char; 128],
}

#[repr(C)]
struct SystemGetInfo {
    ty: i32,
    next: *const c_void,
    form_factor: i32,
}

#[repr(C)]
struct SystemProperties {
    ty: i32,
    next: *mut c_void,
    system_id: u64,
    vendor_id: u32,
    system_name: [c_char; 256],
    graphics: [u32; 3],
    tracking: [u32; 2],
}

#[repr(C)]
struct SessionCreateInfo {
    ty: i32,
    next: *const c_void,
    flags: u64,
    system_id: u64,
}

#[repr(C)]
struct ReferenceSpaceCreateInfo {
    ty: i32,
    next: *const c_void,
    space_type: i32,
    pose: Posef,
}

#[repr(C)]
struct SpaceLocation {
    ty: i32,
    next: *mut c_void,
    flags: u64,
    pose: Posef,
}

type VoidFn = unsafe extern "C" fn();
type GetInstanceProcAddrFn =
    unsafe extern "C" fn(Handle, *const c_char, *mut Option<VoidFn>) -> XrResult;
type EnumerateExtensionsFn =
    unsafe extern "C" fn(*const c_char, u32, *mut u32, *mut ExtensionProperties) -> XrResult;
type CreateInstanceFn = unsafe extern "C" fn(*const InstanceCreateInfo, *mut Handle) -> XrResult;
type DestroyInstanceFn = unsafe extern "C" fn(Handle) -> XrResult;
type GetInstancePropertiesFn = unsafe extern "C" fn(Handle, *mut InstanceProperties) -> XrResult;
type GetSystemFn = unsafe extern "C" fn(Handle, *const SystemGetInfo, *mut u64) -> XrResult;
type GetSystemPropertiesFn = unsafe extern "C" fn(Handle, u64, *mut SystemProperties) -> XrResult;
type CreateSessionFn =
    unsafe extern "C" fn(Handle, *const SessionCreateInfo, *mut Handle) -> XrResult;
type CreateReferenceSpaceFn =
    unsafe extern "C" fn(Handle, *const ReferenceSpaceCreateInfo, *mut Handle) -> XrResult;
type LocateSpaceFn = unsafe extern "C" fn(Handle, Handle, i64, *mut SpaceLocation) -> XrResult;
type ConvertTimespecFn = unsafe extern "C" fn(Handle, *const libc::timespec, *mut i64) -> XrResult;

/// Text from a fixed-size C string field.
fn text(chars: &[c_char]) -> String {
    let bytes: Vec<u8> = chars
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).trim().to_string()
}

/// A fixed-size C string field holding `s`, cut to fit with its terminating NUL.
fn field<const N: usize>(s: &str) -> [c_char; N] {
    let mut out = [0 as c_char; N];
    for (o, b) in out.iter_mut().zip(s.bytes().take(N - 1)) {
        *o = b as c_char;
    }
    out
}

/// The OpenXR pose as an isometry. STAGE and VIEW spaces share OpenVR's conventions (right
/// handed, +Y up, -Z forward, metres), so the result is used as SteamVR's raw poses are.
pub fn iso_from_pose(p: &Posef) -> Isometry3<f64> {
    let [x, y, z, w] = p.orientation.map(f64::from);
    let [px, py, pz] = p.position.map(f64::from);
    Isometry3::from_parts(
        Translation3::new(px, py, pz),
        UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z)),
    )
}

/// `iso_from_pose` the other way.
pub fn pose_from_iso(iso: &Isometry3<f64>) -> Posef {
    let q = iso.rotation;
    let t = iso.translation.vector;
    Posef {
        orientation: [q.i, q.j, q.k, q.w].map(|v| v as f32),
        position: [t.x, t.y, t.z].map(|v| v as f32),
    }
}

/// The universe id a registration through OpenXR records: OpenXR has none, so it is made from
/// the headset's name. The top bit is set, which keeps it apart from SteamVR's universe ids
/// (Lighthouse names a universe by the time Room Setup made it).
pub fn universe_id(system: &str) -> u64 {
    let hash = format!("{TRACKING_SYSTEM}\0{system}")
        .bytes()
        .fold(0xcbf2_9ce4_8422_2325u64, |h, b| {
            (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)
        });
    hash | (1 << 63)
}

struct Loader {
    _lib: Library,
    get: GetInstanceProcAddrFn,
}

impl Loader {
    fn open() -> Result<Loader, String> {
        let lib = LOADERS
            .iter()
            .find_map(|name| Library::open(Path::new(name)))
            .ok_or("the OpenXR loader (libopenxr_loader.so.1) is not installed")?;
        let get = lib.symbol(c"xrGetInstanceProcAddr");
        if get.is_null() {
            return Err("the OpenXR loader lacks xrGetInstanceProcAddr".into());
        }
        // SAFETY: the loader exports xrGetInstanceProcAddr with this signature.
        let get = unsafe { std::mem::transmute::<*mut c_void, GetInstanceProcAddrFn>(get) };
        Ok(Loader { _lib: lib, get })
    }

    /// `name`'s function in `instance` (0 for the global functions), or None.
    fn function(&self, instance: Handle, name: &CStr) -> Option<VoidFn> {
        let mut f = None;
        // SAFETY: a NUL-terminated name and a place for the result.
        let r = unsafe { (self.get)(instance, name.as_ptr(), &mut f) };
        f.filter(|_| r >= 0)
    }

    /// The active runtime's instance extensions.
    fn extensions(&self) -> Result<Vec<String>, String> {
        let f = self
            .function(0, c"xrEnumerateInstanceExtensionProperties")
            .ok_or("the OpenXR loader lacks xrEnumerateInstanceExtensionProperties")?;
        // SAFETY: the loader returns this function for this name.
        let f = unsafe { std::mem::transmute::<VoidFn, EnumerateExtensionsFn>(f) };
        let mut count = 0;
        // SAFETY: a count query, then a fill of exactly `count` initialized entries.
        unsafe {
            if f(std::ptr::null(), 0, &mut count, std::ptr::null_mut()) < 0 {
                return Err("no OpenXR runtime is active (set one with XR_RUNTIME_JSON or the system's active_runtime.json)".into());
            }
            let mut props: Vec<ExtensionProperties> = (0..count)
                .map(|_| ExtensionProperties {
                    ty: TYPE_EXTENSION_PROPERTIES,
                    next: std::ptr::null_mut(),
                    name: [0; 128],
                    version: 0,
                })
                .collect();
            if f(std::ptr::null(), count, &mut count, props.as_mut_ptr()) < 0 {
                return Err("the OpenXR runtime did not list its extensions".into());
            }
            props.truncate(count as usize);
            Ok(props.iter().map(|p| text(&p.name)).collect())
        }
    }
}

/// What `probe` finds of the active OpenXR runtime.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Probe {
    /// It can run the headless session headset alignment needs.
    pub headless: bool,
    /// It converts CLOCK_MONOTONIC times.
    pub timespec: bool,
}

impl Probe {
    pub fn usable(&self) -> bool {
        self.headless && self.timespec
    }

    fn of(extensions: &[String]) -> Probe {
        let has = |name: &CStr| extensions.iter().any(|e| e.as_bytes() == name.to_bytes());
        Probe {
            headless: has(HEADLESS),
            timespec: has(TIMESPEC),
        }
    }
}

/// The active OpenXR runtime's support for headless pose reading, without starting it.
pub fn probe() -> Result<Probe, String> {
    Ok(Probe::of(&Loader::open()?.extensions()?))
}

/// A headless session on the active OpenXR runtime, reading the headset's pose in STAGE space.
pub struct Client {
    // dropped after the instance is destroyed in Drop
    _loader: Loader,
    instance: Handle,
    view: Handle,
    stage: Handle,
    locate: LocateSpaceFn,
    convert: ConvertTimespecFn,
    destroy: DestroyInstanceFn,
    /// The runtime's name, as it gives it.
    pub runtime: String,
    /// The headset: the only device, at index 0.
    pub headset: vr::Device,
}

// SAFETY: OpenXR functions may be called from any thread; the client is used by one thread at a
// time.
unsafe impl Send for Client {}

fn check(what: &str, r: XrResult) -> Result<(), String> {
    if r < 0 {
        Err(format!("OpenXR {what} failed (XrResult {r})"))
    } else {
        Ok(())
    }
}

impl Client {
    pub fn connect() -> Result<Client, String> {
        let loader = Loader::open()?;
        if !Probe::of(&loader.extensions()?).usable() {
            return Err("the active OpenXR runtime lacks XR_MND_headless or XR_KHR_convert_timespec_time (Monado has both)".into());
        }
        let create = loader
            .function(0, c"xrCreateInstance")
            .ok_or("the OpenXR loader lacks xrCreateInstance")?;
        let extensions = [HEADLESS.as_ptr(), TIMESPEC.as_ptr()];
        let info = InstanceCreateInfo {
            ty: TYPE_INSTANCE_CREATE_INFO,
            next: std::ptr::null(),
            flags: 0,
            application: ApplicationInfo {
                application_name: field("cv1touch"),
                application_version: 1,
                engine_name: field("cv1touch"),
                engine_version: 1,
                api_version: API_VERSION_1_0,
            },
            layer_count: 0,
            layers: std::ptr::null(),
            extension_count: extensions.len() as u32,
            extensions: extensions.as_ptr(),
        };
        let mut instance = 0;
        // SAFETY: the loader returns xrCreateInstance for this name; `info` and the extension
        // names outlive the call.
        let r = unsafe {
            std::mem::transmute::<VoidFn, CreateInstanceFn>(create)(&info, &mut instance)
        };
        if r < 0 {
            return Err(format!("cannot start the OpenXR runtime (XrResult {r}): is it running (monado-service for Monado)?"));
        }
        let destroy = loader.function(instance, c"xrDestroyInstance");
        let Some(destroy) = destroy else {
            return Err("the OpenXR runtime lacks xrDestroyInstance".into());
        };
        // SAFETY: the runtime returns xrDestroyInstance for this name.
        let destroy = unsafe { std::mem::transmute::<VoidFn, DestroyInstanceFn>(destroy) };
        // from here the instance is destroyed on every path: by Drop, or below on an error
        let session = Self::session(&loader, instance);
        match session {
            Ok((view, stage, locate, convert, runtime, system)) => Ok(Client {
                _loader: loader,
                instance,
                view,
                stage,
                locate,
                convert,
                destroy,
                headset: vr::Device {
                    index: 0,
                    class: vr::CLASS_HMD,
                    serial: system.clone(),
                    model: system,
                    tracking_system: TRACKING_SYSTEM.into(),
                    controller_type: String::new(),
                },
                runtime,
            }),
            Err(e) => {
                // SAFETY: created above and not used again.
                unsafe { destroy(instance) };
                Err(e)
            }
        }
    }

    /// The session's VIEW and STAGE spaces, its functions, and the runtime's and headset's names.
    #[allow(clippy::type_complexity)]
    fn session(
        loader: &Loader,
        instance: Handle,
    ) -> Result<
        (
            Handle,
            Handle,
            LocateSpaceFn,
            ConvertTimespecFn,
            String,
            String,
        ),
        String,
    > {
        let f = |name: &CStr| {
            loader.function(instance, name).ok_or_else(|| {
                format!(
                    "the OpenXR runtime lacks {}",
                    name.to_str().unwrap_or_default()
                )
            })
        };
        // SAFETY: each function comes from the runtime for its own name, so it has the declared
        // signature; every struct passed is initialized with its type and outlives its call.
        unsafe {
            let properties = std::mem::transmute::<VoidFn, GetInstancePropertiesFn>(f(
                c"xrGetInstanceProperties",
            )?);
            let get_system = std::mem::transmute::<VoidFn, GetSystemFn>(f(c"xrGetSystem")?);
            let system_properties =
                std::mem::transmute::<VoidFn, GetSystemPropertiesFn>(f(c"xrGetSystemProperties")?);
            let create_session =
                std::mem::transmute::<VoidFn, CreateSessionFn>(f(c"xrCreateSession")?);
            let create_space = std::mem::transmute::<VoidFn, CreateReferenceSpaceFn>(f(
                c"xrCreateReferenceSpace",
            )?);
            let locate = std::mem::transmute::<VoidFn, LocateSpaceFn>(f(c"xrLocateSpace")?);
            let convert = std::mem::transmute::<VoidFn, ConvertTimespecFn>(f(
                c"xrConvertTimespecTimeToTimeKHR",
            )?);

            let mut ip = InstanceProperties {
                ty: TYPE_INSTANCE_PROPERTIES,
                next: std::ptr::null_mut(),
                runtime_version: 0,
                runtime_name: [0; 128],
            };
            check("xrGetInstanceProperties", properties(instance, &mut ip))?;
            let get = SystemGetInfo {
                ty: TYPE_SYSTEM_GET_INFO,
                next: std::ptr::null(),
                form_factor: FORM_FACTOR_HEAD_MOUNTED_DISPLAY,
            };
            let mut system = 0;
            if get_system(instance, &get, &mut system) < 0 {
                return Err(
                    "the OpenXR runtime has no headset: connect it and check the runtime shows it"
                        .into(),
                );
            }
            let mut sp = SystemProperties {
                ty: TYPE_SYSTEM_PROPERTIES,
                next: std::ptr::null_mut(),
                system_id: 0,
                vendor_id: 0,
                system_name: [0; 256],
                graphics: [0; 3],
                tracking: [0; 2],
            };
            check(
                "xrGetSystemProperties",
                system_properties(instance, system, &mut sp),
            )?;
            // XR_MND_headless: no graphics binding in `next`
            let info = SessionCreateInfo {
                ty: TYPE_SESSION_CREATE_INFO,
                next: std::ptr::null(),
                flags: 0,
                system_id: system,
            };
            let mut session = 0;
            check(
                "xrCreateSession",
                create_session(instance, &info, &mut session),
            )?;
            let space = |space_type| {
                let info = ReferenceSpaceCreateInfo {
                    ty: TYPE_REFERENCE_SPACE_CREATE_INFO,
                    next: std::ptr::null(),
                    space_type,
                    pose: Posef {
                        orientation: [0.0, 0.0, 0.0, 1.0],
                        position: [0.0; 3],
                    },
                };
                let mut space = 0;
                check(
                    "xrCreateReferenceSpace",
                    create_space(session, &info, &mut space),
                )
                .map(|()| space)
            };
            let (view, stage) = (space(REFERENCE_SPACE_VIEW)?, space(REFERENCE_SPACE_STAGE)?);
            let system = Some(text(&sp.system_name))
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "OpenXR headset".into());
            Ok((view, stage, locate, convert, text(&ip.runtime_name), system))
        }
    }

    /// The headset's pose in STAGE space at `now_ns` (CLOCK_MONOTONIC), when it is tracked.
    pub fn headset_pose(&self, now_ns: u64) -> Option<Isometry3<f64>> {
        let ts = libc::timespec {
            tv_sec: (now_ns / 1_000_000_000) as libc::time_t,
            tv_nsec: (now_ns % 1_000_000_000) as libc::c_long,
        };
        let mut time = 0;
        let mut location = SpaceLocation {
            ty: TYPE_SPACE_LOCATION,
            next: std::ptr::null_mut(),
            flags: 0,
            pose: Posef::default(),
        };
        // SAFETY: functions and handles from `connect`, alive until Drop.
        let ok = unsafe {
            (self.convert)(self.instance, &ts, &mut time) >= 0
                && (self.locate)(self.view, self.stage, time, &mut location) >= 0
        };
        (ok && location.flags & LOCATION_TRACKED == LOCATION_TRACKED)
            .then(|| iso_from_pose(&location.pose))
    }

    /// The universe id of the headset (`universe_id`).
    pub fn universe(&self) -> u64 {
        universe_id(&self.headset.serial)
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        // SAFETY: created in connect; destroying the instance ends its session and spaces.
        unsafe {
            (self.destroy)(self.instance);
        }
    }
}

impl vr::Tracker for Client {
    fn devices(&self) -> Vec<vr::Device> {
        vec![self.headset.clone()]
    }

    fn device(&self, index: u32) -> Option<vr::Device> {
        (index == 0).then(|| self.headset.clone())
    }

    fn raw_poses(&self) -> Vec<Option<Isometry3<f64>>> {
        vec![self.headset_pose(crate::platform::now_ns())]
    }

    fn universe(&self, device: &vr::Device) -> Option<u64> {
        (device.index == 0).then(|| self.universe())
    }

    fn name(&self) -> String {
        self.runtime.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    #[test]
    fn struct_layouts_match_the_openxr_headers() {
        use std::mem::{offset_of, size_of};
        assert_eq!(size_of::<Posef>(), 28);
        assert_eq!(size_of::<ApplicationInfo>(), 272);
        assert_eq!(offset_of!(InstanceCreateInfo, application), 24);
        assert_eq!(size_of::<InstanceCreateInfo>(), 328);
        assert_eq!(offset_of!(SystemProperties, system_name), 28);
        assert_eq!(size_of::<SystemProperties>(), 304);
        assert_eq!(size_of::<SessionCreateInfo>(), 32);
        assert_eq!(size_of::<SystemGetInfo>(), 24);
        assert_eq!(offset_of!(ReferenceSpaceCreateInfo, pose), 20);
        assert_eq!(size_of::<ReferenceSpaceCreateInfo>(), 48);
        assert_eq!(offset_of!(SpaceLocation, pose), 24);
        assert_eq!(size_of::<SpaceLocation>(), 56);
        assert_eq!(size_of::<ExtensionProperties>(), 152);
        assert_eq!(offset_of!(InstanceProperties, runtime_name), 24);
    }

    #[test]
    fn poses_convert_with_x_y_z_w_order_and_right_handed_axes() {
        // 90 degrees about +Y (a head turned left): -Z, forward, turns to -X
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let pose = Posef {
            orientation: [0.0, h, 0.0, h],
            position: [0.25, 1.5, -0.5],
        };
        let iso = iso_from_pose(&pose);
        assert!((iso.translation.vector - Vector3::new(0.25, 1.5, -0.5)).norm() < 1e-6);
        let forward = iso.rotation * -Vector3::z();
        assert!((forward - -Vector3::x()).norm() < 1e-6, "{forward}");
        // the same rotation as SteamVR's matrix for it (`vr::iso_from_matrix34`)
        let m = [
            [0.0, 0.0, 1.0, 0.25],
            [0.0, 1.0, 0.0, 1.5],
            [-1.0, 0.0, 0.0, -0.5],
        ];
        let openvr = vr::iso_from_matrix34(&m);
        assert!(iso.rotation.angle_to(&openvr.rotation) < 1e-6);
        assert!((iso.translation.vector - openvr.translation.vector).norm() < 1e-6);
    }

    #[test]
    fn universe_ids_are_stable_per_headset_and_apart_from_steamvr_ones() {
        let a = universe_id("Pimax Crystal");
        assert_eq!(a, universe_id("Pimax Crystal"));
        assert_ne!(a, universe_id("Valve Index"));
        // Lighthouse universe ids, Unix times of Room Setup, never set the top bit
        assert!(a >> 63 == 1);
    }

    #[test]
    fn names_round_trip_through_c_fields() {
        let f: [c_char; 8] = field("cv1touch-long");
        assert_eq!(f[7], 0);
        assert_eq!(text(&f), "cv1touc");
        assert_eq!(text(&field::<16>("Monado")), "Monado");
    }

    /// Needs an OpenXR runtime with XR_MND_headless running:
    /// `cargo test --lib openxr::tests::live -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn live_headset_pose() {
        let c = Client::connect().unwrap();
        eprintln!(
            "{} {:?} {:?}",
            c.runtime,
            c.headset,
            c.headset_pose(crate::platform::now_ns())
        );
    }
}
