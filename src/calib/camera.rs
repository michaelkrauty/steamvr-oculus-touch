// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Rift CV1 sensor camera model: OpenCV fisheye (Kannala-Brandt, k1..k4, zero skew) with the
//! factory intrinsics the engine reads from each sensor's flash.

use nalgebra::{Matrix2x3, Vector2, Vector3};

use crate::ffi;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraModel {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub k: [f64; 4],
}

impl CameraModel {
    pub fn from_sensor(s: &ffi::ohmd_cv1touch_sensor) -> CameraModel {
        CameraModel {
            width: s.width.max(0) as u32,
            height: s.height.max(0) as u32,
            fx: s.fx as f64,
            fy: s.fy as f64,
            cx: s.cx as f64,
            cy: s.cy as f64,
            k: s.k.map(|v| v as f64),
        }
    }

    /// Pixel position of a point in camera coordinates (cv::fisheye::projectPoints). None at or
    /// behind the camera plane.
    pub fn project(&self, p: &Vector3<f64>) -> Option<Vector2<f64>> {
        #[cfg(test)]
        if option_env!("CV1TOUCH_NO_PROJECTION_COUNT").is_none() {
            projection_count::PROJECTIONS.with(|n| n.set(n.get() + 1));
        }
        if p.z <= 1e-6 {
            return None;
        }
        let (a, b) = (p.x / p.z, p.y / p.z);
        let r = (a * a + b * b).sqrt();
        let theta = r.atan();
        let t2 = theta * theta;
        let [k1, k2, k3, k4] = self.k;
        let theta_d = theta * (1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))));
        let scale = if r > 1e-12 { theta_d / r } else { 1.0 };
        Some(Vector2::new(
            self.fx * a * scale + self.cx,
            self.fy * b * scale + self.cy,
        ))
    }

    /// `project` with its exact derivative with respect to the camera-frame point.
    pub fn project_with_jacobian(
        &self,
        p: &Vector3<f64>,
    ) -> Option<(Vector2<f64>, Matrix2x3<f64>)> {
        let uv = self.project(p)?;
        let (a, b) = (p.x / p.z, p.y / p.z);
        let r2 = a * a + b * b;
        let r = r2.sqrt();
        let [k1, k2, k3, k4] = self.k;
        let (scale, g) = if r > 1e-4 {
            let theta = r.atan();
            let t2 = theta * theta;
            let theta_d = theta * (1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))));
            let dtheta_d =
                1.0 + t2 * (3.0 * k1 + t2 * (5.0 * k2 + t2 * (7.0 * k3 + t2 * 9.0 * k4)));
            // g = scale'(r) / r, so d(scale)/da = g * a
            let g = (dtheta_d * r / (1.0 + r2) - theta_d) / (r2 * r);
            (theta_d / r, g)
        } else {
            // scale = 1 + c r^2 + O(r^4) with c = k1 - 1/3; matches `project` within 1e-8
            let c = k1 - 1.0 / 3.0;
            let scale = if r > 1e-12 { 1.0 + c * r2 } else { 1.0 };
            (scale, 2.0 * c)
        };
        let dab = nalgebra::Matrix2::new(
            self.fx * (scale + g * a * a),
            self.fx * g * a * b,
            self.fy * g * a * b,
            self.fy * (scale + g * b * b),
        );
        let iz = 1.0 / p.z;
        let dp = Matrix2x3::new(iz, 0.0, -a * iz, 0.0, iz, -b * iz);
        Some((uv, dab * dp))
    }
}

impl CameraModel {
    /// The unit direction (camera frame) a pixel sees: the projection inverted by Newton steps.
    pub fn unproject(&self, uv: &Vector2<f64>) -> Option<Vector3<f64>> {
        let mut d = Vector3::new((uv.x - self.cx) / self.fx, (uv.y - self.cy) / self.fy, 1.0);
        for _ in 0..30 {
            let p = self.project(&d)?;
            let e = uv - p;
            if e.norm() < 1e-9 {
                break;
            }
            // the projection is close to fx, fy times the normalised coordinates locally
            let h = 1e-6;
            let px = (self.project(&(d + Vector3::new(h, 0.0, 0.0)))? - p) / h;
            let py = (self.project(&(d + Vector3::new(0.0, h, 0.0)))? - p) / h;
            let j = nalgebra::Matrix2::from_columns(&[px, py]);
            let step = j.try_inverse()? * e;
            d.x += step.x;
            d.y += step.y;
        }
        Some(d.normalize())
    }
}

#[cfg(test)]
pub(crate) mod projection_count {
    // Count in ordinary tests; compile-time opt-out for the uninstrumented fit benchmark.
    std::thread_local! {
        pub static PROJECTIONS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ffi;

    fn model() -> CameraModel {
        CameraModel {
            width: 1280,
            height: 960,
            fx: 715.0,
            fy: 715.0,
            cx: 640.0,
            cy: 480.0,
            k: [0.1, 0.01, 0.0, 0.0],
        }
    }

    #[test]
    fn optical_axis_maps_to_principal_point() {
        let uv = model().project(&Vector3::new(0.0, 0.0, 2.0)).unwrap();
        assert!((uv - Vector2::new(640.0, 480.0)).norm() < 1e-9);
    }

    #[test]
    fn fisheye_distortion_follows_opencv() {
        // theta = 0.5 rad off axis: theta_d = 0.5 * (1 + 0.1 * 0.25 + 0.01 * 0.0625) = 0.5128125
        let along_x = model()
            .project(&Vector3::new(0.5f64.tan() * 3.0, 0.0, 3.0))
            .unwrap();
        assert!(
            (along_x.x - (640.0 + 715.0 * 0.5128125)).abs() < 1e-9
                && (along_x.y - 480.0).abs() < 1e-9
        );
        let up_in_image = model()
            .project(&Vector3::new(0.0, -(0.5f64.tan()), 1.0))
            .unwrap();
        assert!((up_in_image.y - (480.0 - 715.0 * 0.5128125)).abs() < 1e-9);
    }

    #[test]
    fn unproject_inverts_project() {
        let m = model();
        for p in [
            Vector3::new(0.3, -0.2, 2.0),
            Vector3::new(-1.5, 1.0, 1.2),
            Vector3::new(0.0, 0.0, 1.0),
        ] {
            let d = m.unproject(&m.project(&p).unwrap()).unwrap();
            assert!(
                (d - p.normalize()).norm() < 1e-9,
                "{d:?} vs {:?}",
                p.normalize()
            );
        }
    }

    #[test]
    fn points_behind_the_camera_do_not_project() {
        assert!(model().project(&Vector3::new(0.1, 0.0, -1.0)).is_none());
        assert!(model().project(&Vector3::new(0.1, 0.0, 0.0)).is_none());
    }

    #[test]
    fn from_sensor_copies_the_factory_intrinsics() {
        let s = ffi::ohmd_cv1touch_sensor {
            width: 1280,
            height: 960,
            fx: 716.5,
            fy: 716.5,
            cx: 641.25,
            cy: 479.5,
            k: [0.1, -0.2, 0.3, -0.4],
            ..Default::default()
        };
        let m = CameraModel::from_sensor(&s);
        assert_eq!((m.width, m.fx, m.cx, m.cy), (1280, 716.5, 641.25, 479.5));
        assert!((m.k[3] + 0.4).abs() < 1e-7);
    }

    fn central(m: &CameraModel, p: &Vector3<f64>) -> nalgebra::Matrix2x3<f64> {
        let h = 1e-6 * p.norm();
        nalgebra::Matrix2x3::from_fn(|row, k| {
            let (mut a, mut b) = (*p, *p);
            a[k] += h;
            b[k] -= h;
            (m.project(&a).unwrap() - m.project(&b).unwrap())[row] / (2.0 * h)
        })
    }

    #[test]
    fn analytical_jacobian_matches_central_differences_across_the_fov() {
        // xorshift keeps the parameter draws reproducible without a dependency
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        let mut models = vec![model()];
        for _ in 0..20 {
            models.push(CameraModel {
                fx: 700.0 + 100.0 * rnd(),
                fy: 700.0 + 100.0 * rnd(),
                cx: 640.0 + 20.0 * rnd(),
                cy: 480.0 + 20.0 * rnd(),
                k: [0.4 * rnd(), 0.2 * rnd(), 0.1 * rnd(), 0.05 * rnd()],
                ..model()
            });
        }
        for m in &models {
            for theta in [0.0, 1e-8, 1e-5, 1e-4, 2e-4, 0.1, 0.5, 1.0, 1.3, 1.5] {
                for phi in [0.0f64, 0.7, 2.0, 4.0] {
                    let z = 1.0 + rnd().abs();
                    let r = z * f64::tan(theta);
                    let p = Vector3::new(r * phi.cos(), r * phi.sin(), z);
                    let (uv, j) = m.project_with_jacobian(&p).unwrap();
                    assert!(j.iter().all(|v| v.is_finite()));
                    assert_eq!(uv, m.project(&p).unwrap());
                    let num = central(m, &p);
                    let err = (j - num).norm();
                    assert!(err < 1e-6 * (1.0 + num.norm()), "theta {theta} err {err}");
                }
            }
        }
        assert!(model()
            .project_with_jacobian(&Vector3::new(0.0, 0.0, -1.0))
            .is_none());
    }
}
