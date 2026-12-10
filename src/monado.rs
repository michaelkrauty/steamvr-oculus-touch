// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Giving Monado a headset alignment made through OpenXR, over libmonado (loaded at runtime).
//! Monado's cv1touch driver shows the controllers in the cv1touch world, on a tracking origin of
//! their own named `ORIGIN`; placing that origin puts them where the alignment says. Monado keeps
//! the placement until monado-service exits.

use std::ffi::{c_char, c_void, CStr};
use std::path::Path;

use nalgebra::Isometry3;

use crate::openxr::{iso_from_pose, pose_from_iso, Posef};
use crate::platform::dylib::Library;

/// The tracking origin Monado's cv1touch driver gives the controllers.
pub const ORIGIN: &str = "cv1touch";

/// Candidate shared library names for libmonado: unversioned first (local builds and
/// development symlinks), then versioned SONAMEs shipped by distribution runtime packages.
const LIBRARIES: [&str; 4] = [
    "libmonado.so",
    "libmonado.so.26",
    "libmonado.so.25",
    "libmonado.so.24",
];
const SUCCESS: i32 = 0;
/// `MND_SPACE_REFERENCE_TYPE_STAGE`
const STAGE: i32 = 3;

type Root = *mut c_void;
type CreateFn = unsafe extern "C" fn(*mut Root) -> i32;
type DestroyFn = unsafe extern "C" fn(*mut Root);
type CountFn = unsafe extern "C" fn(Root, *mut u32) -> i32;
type NameFn = unsafe extern "C" fn(Root, u32, *mut *const c_char) -> i32;
type GetSpaceOffsetFn = unsafe extern "C" fn(Root, i32, *mut Posef) -> i32;
type SetOriginOffsetFn = unsafe extern "C" fn(Root, u32, *const Posef) -> i32;

/// Monado's root <- cv1touch world, the offset the cv1touch origin needs: Monado places a
/// tracking origin by its pose in its root space, and STAGE by its own (`root_from_stage`), while
/// an alignment made through OpenXR is STAGE <- cv1touch world.
pub fn origin_offset(
    root_from_stage: &Isometry3<f64>,
    stage_from_world: &Isometry3<f64>,
) -> Isometry3<f64> {
    root_from_stage * stage_from_world
}

/// The index of the tracking origin named `name` among `names`.
fn origin_index<'a>(names: impl IntoIterator<Item = &'a str>, name: &str) -> Option<u32> {
    names.into_iter().position(|n| n == name).map(|i| i as u32)
}

struct Api {
    _lib: Library,
    create: CreateFn,
    destroy: DestroyFn,
    count: CountFn,
    name: NameFn,
    get_space_offset: GetSpaceOffsetFn,
    set_origin_offset: SetOriginOffsetFn,
}

impl Api {
    fn open() -> Result<Api, String> {
        let lib = LIBRARIES
            .iter()
            .find_map(|name| Library::open(Path::new(name)))
            .ok_or(
                "libmonado is not installed: install Monado (libmonado.so or libmonado.so.25)",
            )?;
        let symbol = |name: &CStr| {
            let f = lib.symbol(name);
            if f.is_null() {
                Err(format!(
                    "libmonado lacks {}; update Monado",
                    name.to_str().unwrap_or_default()
                ))
            } else {
                Ok(f)
            }
        };
        // SAFETY: libmonado exports these functions with these C signatures (monado.h, API 1.3).
        unsafe {
            Ok(Api {
                create: std::mem::transmute::<*mut c_void, CreateFn>(symbol(c"mnd_root_create")?),
                destroy: std::mem::transmute::<*mut c_void, DestroyFn>(symbol(
                    c"mnd_root_destroy",
                )?),
                count: std::mem::transmute::<*mut c_void, CountFn>(symbol(
                    c"mnd_root_get_tracking_origin_count",
                )?),
                name: std::mem::transmute::<*mut c_void, NameFn>(symbol(
                    c"mnd_root_get_tracking_origin_name",
                )?),
                get_space_offset: std::mem::transmute::<*mut c_void, GetSpaceOffsetFn>(symbol(
                    c"mnd_root_get_reference_space_offset",
                )?),
                set_origin_offset: std::mem::transmute::<*mut c_void, SetOriginOffsetFn>(symbol(
                    c"mnd_root_set_tracking_origin_offset",
                )?),
                _lib: lib,
            })
        }
    }
}

/// Places Monado's cv1touch tracking origin for an alignment made through OpenXR
/// (`stage_from_world`); the offset it set.
pub fn apply(stage_from_world: &Isometry3<f64>) -> Result<Isometry3<f64>, String> {
    let api = Api::open()?;
    let mut root: Root = std::ptr::null_mut();
    // SAFETY: a place for the handle; destroyed below on every path.
    let r = unsafe { (api.create)(&mut root) };
    if r != SUCCESS || root.is_null() {
        return Err(format!(
            "cannot connect to Monado (libmonado error {r}): is monado-service running?"
        ));
    }
    let result = place(&api, root, stage_from_world);
    // SAFETY: created above.
    unsafe { (api.destroy)(&mut root) };
    result
}

fn place(
    api: &Api,
    root: Root,
    stage_from_world: &Isometry3<f64>,
) -> Result<Isometry3<f64>, String> {
    // SAFETY: a live root; each out pointer is valid for its call, and the names libmonado gives
    // are NUL-terminated strings it keeps while the root lives.
    unsafe {
        let mut count = 0;
        if (api.count)(root, &mut count) != SUCCESS {
            return Err("Monado did not list its tracking origins".into());
        }
        let names: Vec<String> = (0..count)
            .map(|i| {
                let mut name = std::ptr::null();
                if (api.name)(root, i, &mut name) == SUCCESS && !name.is_null() {
                    CStr::from_ptr(name).to_string_lossy().into_owned()
                } else {
                    String::new()
                }
            })
            .collect();
        let index = origin_index(names.iter().map(String::as_str), ORIGIN).ok_or(
            "Monado has no cv1touch tracking origin: start monado-service while cv1touchd runs, with a Monado that has the cv1touch driver",
        )?;
        let mut stage = Posef::default();
        let r = (api.get_space_offset)(root, STAGE, &mut stage);
        if r != SUCCESS {
            return Err(format!("Monado did not give its stage's offset (libmonado error {r}); its headset driver may track the stage itself"));
        }
        let offset = origin_offset(&iso_from_pose(&stage), stage_from_world);
        let r = (api.set_origin_offset)(root, index, &pose_from_iso(&offset));
        if r != SUCCESS {
            return Err(format!(
                "Monado refused the cv1touch origin's offset (libmonado error {r})"
            ));
        }
        Ok(offset)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Translation3, UnitQuaternion, Vector3};

    #[test]
    fn the_origin_offset_puts_the_controllers_where_the_alignment_does_in_stage_space() {
        let root_from_stage = Isometry3::from_parts(
            Translation3::new(0.3, 0.0, -1.2),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.7),
        );
        let stage_from_world = Isometry3::from_parts(
            Translation3::new(-0.5, 1.1, 0.25),
            UnitQuaternion::from_euler_angles(0.1, -0.4, 2.0),
        );
        let offset = origin_offset(&root_from_stage, &stage_from_world);
        // a controller at p in the cv1touch world: Monado puts it at offset * p in its root, which
        // its STAGE space shows at root_from_stage⁻¹ of that
        let p = Point3::new(0.2, -0.3, 0.9);
        let in_stage = root_from_stage.inverse() * (offset * p);
        assert!((in_stage - stage_from_world * p).norm() < 1e-12);
        // with Monado's usual stage, the root's own frame, the offset is the alignment itself
        let plain = origin_offset(&Isometry3::identity(), &stage_from_world);
        assert!((plain.to_homogeneous() - stage_from_world.to_homogeneous()).norm() < 1e-12);
    }

    #[test]
    fn the_offset_round_trips_through_monados_pose() {
        let iso = Isometry3::from_parts(
            Translation3::new(1.0, 2.0, -3.0),
            UnitQuaternion::from_euler_angles(0.3, 0.2, -1.1),
        );
        let back = iso_from_pose(&pose_from_iso(&iso));
        assert!((back.translation.vector - iso.translation.vector).norm() < 1e-6);
        assert!(back.rotation.angle_to(&iso.rotation) < 1e-6);
    }

    #[test]
    fn the_origin_is_found_by_its_name() {
        assert_eq!(
            origin_index(["Simulated", "cv1touch", "other"], ORIGIN),
            Some(1)
        );
        assert_eq!(origin_index(["Simulated"], ORIGIN), None);
    }

    #[test]
    fn library_candidates_cover_unversioned_and_versioned_sonames() {
        assert_eq!(LIBRARIES[0], "libmonado.so");
        assert!(LIBRARIES.contains(&"libmonado.so.25"));
    }

    /// Needs monado-service running with the cv1touch driver while cv1touchd runs:
    /// `cargo test --lib monado::tests::live -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn live_apply() {
        let offset = apply(&Isometry3::translation(0.0, 0.01, 0.0)).unwrap();
        eprintln!("{offset}");
    }
}
