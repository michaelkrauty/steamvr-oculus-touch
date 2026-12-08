// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! The SteamVR CV1 Touch render models against the tracked LED model: SteamVR draws
//! `oculus_cv1_controller_left/right` at the device pose, the engine tracks the factory LED frame.
//! The constant offset between them is measured by fitting the LEDs (positions and emission
//! directions) to the body mesh: a coarse fit onto the surface (ICP from 24 starting
//! orientations), then a refinement in which each LED is matched to the window its emission ray
//! leaves the mesh through and all LEDs sit a common depth under their windows (`refine`). An LED
//! whose ray leaves through a face that does not face it is under no window the mesh models and
//! is left out (`WINDOW_FACING_DEG`).

use std::path::PathBuf;

use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};

use crate::calib::capture::Led;

#[derive(Debug)]
pub struct Mesh {
    pub tris: Vec<[Vector3<f64>; 3]>,
}

pub fn steamvr_body_obj(hand_left: bool) -> PathBuf {
    let side = if hand_left { "left" } else { "right" };
    crate::steamvr::runtime_root()
        .join("resources/rendermodels")
        .join(format!("oculus_cv1_controller_{side}"))
        .join(format!("oculus_cv1_controller_{side}_body.obj"))
}

/// `v x y z` and `f a b c ...` (indices may carry `/vt/vn`; polygons are fanned into triangles).
pub fn parse_obj(text: &str) -> Result<Mesh, String> {
    let mut verts: Vec<Vector3<f64>> = Vec::new();
    let mut tris = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let mut it = line.split_whitespace();
        match it.next() {
            Some("v") => {
                let c: Vec<f64> = it
                    .take(3)
                    .map(|s| s.parse::<f64>())
                    .collect::<Result<_, _>>()
                    .map_err(|e| format!("line {}: {e}", n + 1))?;
                if c.len() != 3 {
                    return Err(format!("line {}: vertex needs 3 coordinates", n + 1));
                }
                verts.push(Vector3::new(c[0], c[1], c[2]));
            }
            Some("f") => {
                let idx: Vec<usize> = it
                    .map(|s| {
                        s.split('/')
                            .next()
                            .unwrap_or("")
                            .parse::<usize>()
                            .map_err(|e| format!("line {}: {e}", n + 1))
                    })
                    .collect::<Result<_, _>>()?;
                let get = |i: usize| {
                    verts
                        .get(i.wrapping_sub(1))
                        .copied()
                        .ok_or(format!("line {}: face refers to missing vertex {i}", n + 1))
                };
                for k in 1..idx.len().saturating_sub(1) {
                    tris.push([get(idx[0])?, get(idx[k])?, get(idx[k + 1])?]);
                }
            }
            _ => {}
        }
    }
    Ok(Mesh { tris })
}

/// Closest point on triangle (a, b, c) to p (Ericson, Real-Time Collision Detection 5.1.5).
fn closest_on_triangle(
    p: &Vector3<f64>,
    a: &Vector3<f64>,
    b: &Vector3<f64>,
    c: &Vector3<f64>,
) -> Vector3<f64> {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(&ap), ac.dot(&ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return *a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(&bp), ac.dot(&bp));
    if d3 >= 0.0 && d4 <= d3 {
        return *b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(&cp), ac.dot(&cp));
    if d6 >= 0.0 && d5 <= d6 {
        return *c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

/// The closest surface point and that triangle's unit normal (counter-clockwise winding = outward).
pub fn closest_point(m: &Mesh, p: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let mut best = (f64::MAX, Vector3::zeros(), Vector3::z());
    for t in &m.tris {
        let q = closest_on_triangle(p, &t[0], &t[1], &t[2]);
        let d = (q - p).norm_squared();
        if d < best.0 {
            let n = (t[1] - t[0]).cross(&(t[2] - t[0]));
            best = (
                d,
                q,
                if n.norm() > 0.0 {
                    n.normalize()
                } else {
                    Vector3::z()
                },
            );
        }
    }
    (best.1, best.2)
}

pub struct Fit {
    pub render_from_model: Isometry3<f64>,
    /// How far each LED's depth under its window departs from the common depth (rms, max), m.
    pub rms_m: f64,
    pub max_m: f64,
    /// The common depth of the LEDs under the surface, m (the cover over them).
    pub depth_m: f64,
    /// LEDs under windows the mesh models: the fit and its figures are over these.
    pub used: usize,
    /// LEDs left out because their rays leave the mesh through no face once the others sit under
    /// their windows: they point out of the mesh's gaps.
    pub gaps: usize,
}

/// Where the ray from `p` along `dir` leaves the mesh: the nearest triangle it crosses outward
/// (`dir` along the triangle's outward normal) within `reach` m behind `p` or ahead of it, with the
/// crossing point, the signed depth of `p` under it along `dir`, and the triangle's unit normal.
/// None when the ray leaves through no face (an LED pointing out of the mesh's gaps).
pub fn ray_exit(
    m: &Mesh,
    p: &Vector3<f64>,
    dir: &Vector3<f64>,
    reach: f64,
) -> Option<(Vector3<f64>, f64, Vector3<f64>)> {
    let mut best: Option<(f64, Vector3<f64>, Vector3<f64>)> = None;
    for t in &m.tris {
        let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
        let n = e1.cross(&e2);
        if n.dot(dir) <= 0.0 {
            continue; // entering, or edge-on
        }
        // Möller-Trumbore
        let h = dir.cross(&e2);
        let a = e1.dot(&h);
        if a.abs() < 1e-18 {
            continue;
        }
        let f = 1.0 / a;
        let s = p - t[0];
        let u = f * s.dot(&h);
        if !(-1e-9..=1.0 + 1e-9).contains(&u) {
            continue;
        }
        let q = s.cross(&e1);
        let v = f * dir.dot(&q);
        if v < -1e-9 || u + v > 1.0 + 1e-9 {
            continue;
        }
        let d = f * e2.dot(&q);
        if d < -reach || d > reach {
            continue;
        }
        // the nearest crossing in absolute distance: the LED's own window
        if best.is_none_or(|b| d.abs() < b.0.abs()) {
            best = Some((d, p + dir * d, n.normalize()));
        }
    }
    best.map(|(d, q, n)| (q, d, n))
}

/// How far the LEDs' rays reach to find their windows: generous against the coarse fit's error.
const WINDOW_REACH_M: f64 = 0.02;

/// An LED's window faces the LED: a face further off its emission direction than this is not its
/// window, and the LED is under no window the mesh models. The Touch's ring LEDs leave the body
/// mesh within 13 degrees of their windows' normals; its two handle LEDs leave it through faces
/// 34 to 50 degrees off, 3 to 5 mm in front of them (the mesh has no cover over them that the
/// factory positions sit under), and matched to those faces they pulled the fit 4.5 degrees off
/// the ring.
const WINDOW_FACING_DEG: f64 = 30.0;

/// What the mesh offers an LED at `p` shining along `a`.
enum Window {
    /// The window its ray leaves through: the exit point and the window's normal.
    Found(Vector3<f64>, Vector3<f64>),
    /// Its ray leaves through no face (the pose has it off its window): the nearest surface point
    /// and that face's normal, to pull it back.
    Nearest(Vector3<f64>, Vector3<f64>),
    /// Its ray leaves through a face that does not face it: no window the mesh models.
    None,
}

fn window(m: &Mesh, p: &Vector3<f64>, a: &Vector3<f64>) -> Window {
    let a = a.normalize();
    match ray_exit(m, p, &a, WINDOW_REACH_M) {
        Some((q, _, n)) if a.dot(&n) >= WINDOW_FACING_DEG.to_radians().cos() => Window::Found(q, n),
        Some(_) => Window::None,
        None => {
            let (q, n) = closest_point(m, p);
            Window::Nearest(q, n)
        }
    }
}

/// The coarse fit refined: each LED matched to the window its emission ray leaves the mesh
/// through, and every LED a common depth under its window (the cover, fitted along).
/// Gauss-Newton on pose and depth, point-to-plane at the window. The emission direction chooses
/// the window and rules out faces that do not face the LED (`window`); it does not pull the pose:
/// the body meshes are faceted (neighbouring facets of the ring's tube differ by 15 to 30
/// degrees), so a facet's normal says too little about the window's true normal for that. An LED
/// whose ray leaves through no face is held the common depth under the nearest surface instead,
/// which brings it back under its window as the pose improves; one still without a window once
/// the others sit under theirs points out of a gap in the mesh and is left out: after each pass
/// every LED is classified at the pose found, and `refine_pass` runs again over those with a
/// window (at most three passes; an LED dropped by a pass that was still pulled off is taken back
/// once it finds its window). Returns the transform, the depth and which LEDs the last pass
/// fitted; the start is kept when fewer than six LEDs have a window or a surface to hold to.
fn refine(
    leds: &[Led],
    m: &Mesh,
    start: Isometry3<f64>,
    iterations: usize,
) -> (Isometry3<f64>, f64, Vec<bool>) {
    let mut keep = vec![true; leds.len()];
    let (mut t, mut depth) = (start, 0.0);
    for pass in 0..3 {
        (t, depth) = refine_pass(leds, &keep, m, t, iterations);
        let now: Vec<bool> = leds
            .iter()
            .map(|l| {
                let p = (t * Point3::from(l.pos)).coords;
                !matches!(window(m, &p, &(t.rotation * l.dir)), Window::Nearest(..))
            })
            .collect();
        if now == keep || pass == 2 {
            break;
        }
        keep = now;
    }
    (t, depth, keep)
}

/// One run of the refinement over the LEDs `keep` marks.
fn refine_pass(
    leds: &[Led],
    keep: &[bool],
    m: &Mesh,
    start: Isometry3<f64>,
    iterations: usize,
) -> (Isometry3<f64>, f64) {
    let mut t = start;
    let mut depth = 0.0;
    for _ in 0..iterations {
        let mut h = nalgebra::SMatrix::<f64, 7, 7>::zeros();
        let mut g = nalgebra::SVector::<f64, 7>::zeros();
        let mut hits = 0usize;
        for (l, _) in leds.iter().zip(keep).filter(|(_, k)| **k) {
            let p = (t * Point3::from(l.pos)).coords;
            let a = t.rotation * l.dir;
            let (q, n) = match window(m, &p, &a) {
                Window::Found(q, n) | Window::Nearest(q, n) => (q, n),
                Window::None => continue,
            };
            hits += 1;
            // depth: p sits `depth` under the window along its normal
            let r = n.dot(&(p - q)) + depth;
            let mut j = nalgebra::SVector::<f64, 7>::zeros();
            let pxn = p.cross(&n);
            j[0] = pxn.x;
            j[1] = pxn.y;
            j[2] = pxn.z;
            j[3] = n.x;
            j[4] = n.y;
            j[5] = n.z;
            j[6] = 1.0;
            h += j * j.transpose();
            g -= j * r;
        }
        if hits < 6 {
            return (start, 0.0);
        }
        for k in 0..7 {
            h[(k, k)] += 1e-9 + 1e-6 * h[(k, k)];
        }
        let Some(d) = h.cholesky().map(|ch| ch.solve(&g)) else {
            break;
        };
        let step = Isometry3::from_parts(
            Translation3::new(d[3], d[4], d[5]),
            UnitQuaternion::from_scaled_axis(Vector3::new(d[0], d[1], d[2])),
        );
        t = step * t;
        depth = (depth + d[6]).max(0.0);
        if d.norm() < 1e-10 {
            break;
        }
    }
    (t, depth)
}

/// The fit's figures for the LEDs `keep` marks, placed by `render_from_model` with the LEDs
/// `depth` under their windows: depth deviation rms and max (m), and how many LEDs are under a
/// window. An LED whose ray leaves through no face is measured against the nearest surface point
/// but not counted as under a window; one whose ray leaves through a face that does not face it
/// is left out, as in the fit.
fn measure(
    leds: &[Led],
    keep: &[bool],
    m: &Mesh,
    render_from_model: &Isometry3<f64>,
    depth: f64,
) -> (f64, f64, usize) {
    let (mut d2, mut dmax, mut n, mut used) = (0.0, 0.0, 0usize, 0usize);
    for (l, _) in leds.iter().zip(keep).filter(|(_, k)| **k) {
        let p = (render_from_model * Point3::from(l.pos)).coords;
        let a = render_from_model.rotation * l.dir;
        let (q, nn) = match window(m, &p, &a) {
            Window::Found(q, nn) => {
                used += 1;
                (q, nn)
            }
            Window::Nearest(q, nn) => (q, nn),
            Window::None => continue,
        };
        let dev = nn.dot(&(p - q)) + depth;
        d2 += dev * dev;
        dmax = f64::max(dmax, dev.abs());
        n += 1;
    }
    ((d2 / n.max(1) as f64).sqrt(), dmax, used)
}

/// One ICP run from `start`: Gauss-Newton on point-to-plane distances (an LED may slide along the
/// surface; point-to-point ICP crawls on smooth tubes). Returns the transform and its cost: mean
/// squared LED-to-surface distance, with an LED whose normal points into the surface charged as
/// if 5 mm off.
fn icp(leds: &[Led], m: &Mesh, start: Isometry3<f64>, iterations: usize) -> (Isometry3<f64>, f64) {
    let mut t = start;
    let mut cost = f64::MAX;
    for _ in 0..iterations {
        let mut h = nalgebra::Matrix6::<f64>::zeros();
        let mut g = nalgebra::Vector6::<f64>::zeros();
        let mut c = 0.0;
        for l in leds {
            let p = (t * nalgebra::Point3::from(l.pos)).coords;
            let (q, n) = closest_point(m, &p);
            let facing = (t.rotation * l.dir).dot(&n) > 0.0;
            let w = if facing { 1.0 } else { 0.05 };
            c += if facing {
                (q - p).norm_squared()
            } else {
                0.005f64.powi(2)
            };
            let r = n.dot(&(p - q));
            let j = nalgebra::Vector6::new(
                p.y * n.z - p.z * n.y,
                p.z * n.x - p.x * n.z,
                p.x * n.y - p.y * n.x,
                n.x,
                n.y,
                n.z,
            );
            h += j * j.transpose() * w;
            g -= j * (r * w);
        }
        cost = c / leds.len() as f64;
        for k in 0..6 {
            h[(k, k)] += 1e-9 + 1e-6 * h[(k, k)];
        }
        let Some(d) = h.cholesky().map(|ch| ch.solve(&g)) else {
            break;
        };
        let step = Isometry3::from_parts(
            Translation3::new(d[3], d[4], d[5]),
            UnitQuaternion::from_scaled_axis(Vector3::new(d[0], d[1], d[2])),
        );
        t = step * t;
        if d.norm() < 1e-10 {
            break;
        }
    }
    (t, cost)
}

pub fn fit(leds: &[Led], m: &Mesh) -> Fit {
    fit_kept(leds, m).0
}

/// `fit`, with which LEDs the fit kept (the rest point out of the mesh's gaps).
fn fit_kept(leds: &[Led], m: &Mesh) -> (Fit, Vec<bool>) {
    let centroid = |pts: &mut dyn Iterator<Item = Vector3<f64>>| {
        let (s, n) = pts.fold((Vector3::zeros(), 0usize), |(s, n), p| (s + p, n + 1));
        s / n.max(1) as f64
    };
    let c_mesh = centroid(&mut m.tris.iter().map(|t| (t[0] + t[1] + t[2]) / 3.0));
    let c_leds = centroid(&mut leds.iter().map(|l| l.pos));
    // 24 orientations of a cube, as starting points
    let axes = [
        Vector3::x(),
        -Vector3::x(),
        Vector3::y(),
        -Vector3::y(),
        Vector3::z(),
        -Vector3::z(),
    ];
    let mut starts = Vec::new();
    for a in axes {
        let base = UnitQuaternion::rotation_between(&Vector3::z(), &a).unwrap_or_else(|| {
            UnitQuaternion::from_scaled_axis(Vector3::x() * std::f64::consts::PI)
        });
        for k in 0..4 {
            let r = base
                * UnitQuaternion::from_scaled_axis(
                    Vector3::z() * (k as f64 * std::f64::consts::FRAC_PI_2),
                );
            starts.push(Isometry3::from_parts(
                Translation3::from(c_mesh - r * c_leds),
                r,
            ));
        }
    }
    let (mut best, mut best_cost) = (starts[0], f64::MAX);
    for s in starts {
        let (t, c) = icp(leds, m, s, 15);
        if c < best_cost {
            (best, best_cost) = (t, c);
        }
    }
    let (coarse, _) = icp(leds, m, best, 200);
    let (t, depth, keep) = refine(leds, m, coarse, 60);
    (placed(leds, &keep, m, t, depth), keep)
}

/// The fit of the LEDs `keep` marks, placed by `render_from_model` with the LEDs `depth` under
/// their windows.
fn placed(
    leds: &[Led],
    keep: &[bool],
    m: &Mesh,
    render_from_model: Isometry3<f64>,
    depth: f64,
) -> Fit {
    let (rms_m, max_m, used) = measure(leds, keep, m, &render_from_model, depth);
    Fit {
        render_from_model,
        rms_m,
        max_m,
        depth_m: depth,
        used,
        gaps: keep.iter().filter(|k| !**k).count(),
    }
}

/// The rigid move best taking `a` onto `b` (same order).
fn kabsch(a: &[Vector3<f64>], b: &[Vector3<f64>]) -> Isometry3<f64> {
    let n = a.len().max(1) as f64;
    let (ca, cb) = (
        a.iter().sum::<Vector3<f64>>() / n,
        b.iter().sum::<Vector3<f64>>() / n,
    );
    let h: Matrix3<f64> = a
        .iter()
        .zip(b)
        .map(|(x, y)| (y - cb) * (x - ca).transpose())
        .sum();
    let svd = h.svd(true, true);
    let (u, vt) = (
        svd.u.unwrap_or_else(Matrix3::identity),
        svd.v_t.unwrap_or_else(Matrix3::identity),
    );
    let d = if (u * vt).determinant() < 0.0 {
        -1.0
    } else {
        1.0
    };
    let r = u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d)) * vt;
    Isometry3::from_parts(
        Translation3::from(cb - r * ca),
        UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r)),
    )
}

/// Maximum LED-centroid translation (m) and rotation (deg) a per-hand local refinement may move
/// from the mirrored joint initializer before being rejected in favor of the mirrored pose.
const MIRRORED_REFINE_MAX_SHIFT_M: f64 = 0.003;
const MIRRORED_REFINE_MAX_ROT_DEG: f64 = 2.0;

/// Locally refines one hand against its own mesh starting from the mirrored joint pose, keeping
/// the refined pose only when it stays in the mirrored basin, keeps at least as many windows (and
/// at least six), and does not worsen RMS.
fn refine_from_mirrored(leds: &[Led], m: &Mesh, mirrored: Fit) -> Fit {
    let (t, depth, keep) = refine(leds, m, mirrored.render_from_model, 60);
    let refined = placed(leds, &keep, m, t, depth);
    let centroid = leds.iter().map(|l| l.pos).sum::<Vector3<f64>>() / leds.len().max(1) as f64;
    let shift_m = (refined.render_from_model * Point3::from(centroid)
        - mirrored.render_from_model * Point3::from(centroid))
    .norm();
    let rot_rad = mirrored
        .render_from_model
        .rotation
        .angle_to(&refined.render_from_model.rotation);
    if refined.used >= mirrored.used.max(6)
        && shift_m < MIRRORED_REFINE_MAX_SHIFT_M
        && rot_rad < MIRRORED_REFINE_MAX_ROT_DEG.to_radians()
        && refined.rms_m <= mirrored.rms_m
    {
        refined
    } else {
        mirrored
    }
}

/// One hand's fit (`left` or right), and the other hand's: both mirror-consistent when the
/// other's LEDs and mesh are given (`fit_mirrored`), this one on its own (`fit`) otherwise.
pub fn fit_hand(
    left: bool,
    leds: &[Led],
    mesh: &Mesh,
    other: Option<(&[Led], &Mesh)>,
) -> (Fit, Option<Fit>) {
    match other {
        Some((o, om)) if left => {
            let (l, r) = fit_mirrored(leds, o, mesh, om);
            (l, Some(r))
        }
        Some((o, om)) => {
            let (l, r) = fit_mirrored(o, leds, om, mesh);
            (r, Some(l))
        }
        None => (fit(leds, mesh), None),
    }
}

/// Both hands at once. The left and right bodies are mirror images (x -> -x), and so, to about a
/// millimetre, are the two LED layouts (same LED index, mirrored). Fitted alone, a hand can settle
/// several degrees off in a minimum that fits its LEDs almost as well (the left Touch did, by
/// 8 degrees, drawing its handle visibly off). Here the right mesh is first fitted jointly to the
/// right LEDs and the mirrored left LEDs to lock both hands into the same global basin, then each
/// hand is refined locally against its own mesh from that mirrored start so tangential azimuth
/// differences between the two hands' LED layouts do not bias the normal fit. Layouts that do not
/// correspond fall back to fitting each hand alone.
/// Whether the two hands' LED layouts correspond, mirrored, so `fit_mirrored` fits them
/// together rather than each alone.
pub fn mirrorable(left: &[Led], right: &[Led]) -> bool {
    mirror(left, right).is_some()
}

/// The right model <- mirrored left model map, when the layouts correspond within 3 mm rms.
fn mirror(left: &[Led], right: &[Led]) -> Option<Isometry3<f64>> {
    if left.len() != right.len() || left.len() < 6 {
        return None;
    }
    let mx = |v: &Vector3<f64>| Vector3::new(-v.x, v.y, v.z);
    let lm: Vec<Vector3<f64>> = left.iter().map(|l| mx(&l.pos)).collect();
    let rp: Vec<Vector3<f64>> = right.iter().map(|l| l.pos).collect();
    let s = kabsch(&lm, &rp);
    let misfit = (lm
        .iter()
        .zip(&rp)
        .map(|(a, b)| (s * Point3::from(*a) - Point3::from(*b)).norm_squared())
        .sum::<f64>()
        / lm.len() as f64)
        .sqrt();
    (misfit <= 0.003).then_some(s)
}

pub fn fit_mirrored(
    left: &[Led],
    right: &[Led],
    left_mesh: &Mesh,
    right_mesh: &Mesh,
) -> (Fit, Fit) {
    let mx = |v: &Vector3<f64>| Vector3::new(-v.x, v.y, v.z);
    let Some(s) = mirror(left, right) else {
        return (fit(left, left_mesh), fit(right, right_mesh));
    };
    let both: Vec<Led> = right
        .iter()
        .cloned()
        .chain(left.iter().map(|l| Led {
            pos: (s * Point3::from(mx(&l.pos))).coords,
            dir: s.rotation * mx(&l.dir),
        }))
        .collect();
    let (right_fit, keep) = fit_kept(&both, right_mesh);
    let right_from = right_fit.render_from_model;
    // a left LED p: in the right model frame s(M p), in the right render frame right_from(s(M p)),
    // and in the left render frame (the mirror of the right one) M of that
    let t = right_from * s;
    let m = Matrix3::from_diagonal(&Vector3::new(-1.0, 1.0, 1.0));
    let r = m * t.rotation.to_rotation_matrix().into_inner() * m;
    let left_from = Isometry3::from_parts(
        Translation3::from(mx(&t.translation.vector)),
        UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r)),
    );
    let (keep_right, keep_left) = keep.split_at(right.len());
    let left_mirrored = placed(left, keep_left, left_mesh, left_from, right_fit.depth_m);
    let right_mirrored = placed(right, keep_right, right_mesh, right_from, right_fit.depth_m);
    (
        refine_from_mirrored(left, left_mesh, left_mirrored),
        refine_from_mirrored(right, right_mesh, right_mirrored),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion};

    /// An asymmetric closed body: a box with a torus on one end (a stand-in for the ring), triangulated.
    fn body() -> Mesh {
        let mut tris = Vec::new();
        // box 0.03 x 0.1 x 0.04, centred at (0, -0.05, 0)
        let (hx, hy, hz, cy) = (0.015, 0.05, 0.02, -0.05);
        let v = |sx: f64, sy: f64, sz: f64| Vector3::new(sx * hx, cy + sy * hy, sz * hz);
        let faces = [
            [(-1., -1., 1.), (1., -1., 1.), (1., 1., 1.), (-1., 1., 1.)],
            [
                (1., -1., -1.),
                (-1., -1., -1.),
                (-1., 1., -1.),
                (1., 1., -1.),
            ],
            [(1., -1., 1.), (1., -1., -1.), (1., 1., -1.), (1., 1., 1.)],
            [
                (-1., -1., -1.),
                (-1., -1., 1.),
                (-1., 1., 1.),
                (-1., 1., -1.),
            ],
            [(-1., 1., 1.), (1., 1., 1.), (1., 1., -1.), (-1., 1., -1.)],
            [
                (-1., -1., -1.),
                (1., -1., -1.),
                (1., -1., 1.),
                (-1., -1., 1.),
            ],
        ];
        for f in faces {
            let q: Vec<Vector3<f64>> = f.iter().map(|&(a, b, c)| v(a, b, c)).collect();
            tris.push([q[0], q[1], q[2]]);
            tris.push([q[0], q[2], q[3]]);
        }
        // ring in the x-z plane centred at (0.02, 0.01, 0): tube radius 8 mm around a centreline
        // whose radius varies (no rotational or mirror symmetry, unlike a circular torus)
        let (n, m) = (RING, TUBE);
        let p = |i: usize, j: usize| ring_point(i, j);
        for i in 0..n {
            for j in 0..m {
                let (a, b, c, d) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1));
                // wound so (v1 - v0) x (v2 - v0) points out of the tube
                tris.push([a, c, b]);
                tris.push([a, d, c]);
            }
        }
        Mesh { tris }
    }

    const RING: usize = 48;
    const TUBE: usize = 12;

    fn ring_point(i: usize, j: usize) -> Vector3<f64> {
        let (u, w) = (
            i as f64 * std::f64::consts::TAU / RING as f64,
            j as f64 * std::f64::consts::TAU / TUBE as f64,
        );
        let r = 0.045 + 0.008 * u.cos() + 0.004 * (2.0 * u).sin() + 0.008 * w.cos();
        Vector3::new(0.02 + r * u.cos(), 0.01 + 0.008 * w.sin(), r * u.sin())
    }

    /// LEDs at mesh vertices along the outer equator and the upper side of 80% of the ring,
    /// with outward normals (so they lie exactly on the triangulated surface).
    fn leds() -> Vec<Led> {
        (0..20)
            .map(|k| {
                let (i, j) = (2 * k, if k % 2 == 0 { 0 } else { 2 });
                let (u, w) = (
                    i as f64 * std::f64::consts::TAU / RING as f64,
                    j as f64 * std::f64::consts::TAU / TUBE as f64,
                );
                let dir = Vector3::new(w.cos() * u.cos(), w.sin(), w.cos() * u.sin());
                Led {
                    pos: ring_point(i, j),
                    dir,
                }
            })
            .collect()
    }

    #[test]
    fn parses_obj_with_slashes_and_polygons() {
        let text = "# test\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nvn 0 0 1\nf 1/1/1 2/1/1 3/1/1 4/1/1\nf 1 3 4\n";
        let m = parse_obj(text).unwrap();
        assert_eq!(m.tris.len(), 3);
        assert_eq!(m.tris[0][2], Vector3::new(1.0, 1.0, 0.0));
        assert!(parse_obj("f 1 2 3\n").unwrap_err().contains("vertex"));
    }

    #[test]
    fn closest_point_on_a_face_and_its_normal() {
        let m = body();
        let (q, nrm) = closest_point(&m, &Vector3::new(0.0, -0.05, 0.05));
        assert!((q - Vector3::new(0.0, -0.05, 0.02)).norm() < 1e-9, "{q:?}");
        assert!((nrm - Vector3::z()).norm() < 1e-9, "{nrm:?}");
    }

    /// The body mirrored x -> -x, wound so its faces still point out.
    fn mirrored(m: &Mesh) -> Mesh {
        let mx = |v: &Vector3<f64>| Vector3::new(-v.x, v.y, v.z);
        Mesh {
            tris: m
                .tris
                .iter()
                .map(|t| [mx(&t[0]), mx(&t[2]), mx(&t[1])])
                .collect(),
        }
    }

    /// The two hands' bodies are mirror images and so are their LED layouts, each in its own model
    /// frame: fitted together, both come back where they are.
    #[test]
    fn a_mirrored_pair_is_fitted_together() {
        let right = body();
        let left = mirrored(&right);
        let truth_r = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let truth_l = Isometry3::from_parts(
            Translation3::new(-0.009, 0.003, 0.011),
            UnitQuaternion::from_scaled_axis(Vector3::new(-0.4, 1.3, 0.2)),
        );
        let mx = |v: Vector3<f64>| Vector3::new(-v.x, v.y, v.z);
        let model_r: Vec<Led> = leds()
            .iter()
            .map(|l| Led {
                pos: truth_r.inverse_transform_point(&l.pos.into()).coords,
                dir: truth_r.rotation.inverse() * l.dir,
            })
            .collect();
        let model_l: Vec<Led> = leds()
            .iter()
            .map(|l| Led {
                pos: truth_l.inverse_transform_point(&mx(l.pos).into()).coords,
                dir: truth_l.rotation.inverse() * mx(l.dir),
            })
            .collect();
        let (fl, fr) = fit_mirrored(&model_l, &model_r, &left, &right);
        // one hand's fit, with the other's LEDs at hand, is the mirrored pair's
        let (one_l, other_r) = fit_hand(true, &model_l, &left, Some((&model_r, &right)));
        let (one_r, other_l) = fit_hand(false, &model_r, &right, Some((&model_l, &left)));
        for (a, b) in [
            (one_l, &fl),
            (other_l.unwrap(), &fl),
            (one_r, &fr),
            (other_r.unwrap(), &fr),
        ] {
            assert_eq!(a.render_from_model, b.render_from_model);
        }
        let (alone, none) = fit_hand(false, &model_r, &right, None);
        assert!(none.is_none());
        assert_eq!(
            alone.render_from_model,
            fit(&model_r, &right).render_from_model
        );
        for (f, truth, hand) in [(fl, truth_l, "left"), (fr, truth_r, "right")] {
            let err = f.render_from_model * truth.inverse();
            assert!(
                err.translation.vector.norm() < 1e-4 && err.rotation.angle() < 0.1f64.to_radians(),
                "{hand}: {:?} {}",
                err.translation.vector,
                err.rotation.angle().to_degrees()
            );
            assert!(f.rms_m < 1e-4, "{hand}: {}", f.rms_m);
        }
    }

    /// Left and right factory LED layouts can differ tangentially along the ring by ~1 mm while
    /// sitting at the exact same normal depth under their own surfaces. Point-to-point Kabsch
    /// absorbs that tangential difference with a radial bias; refining each hand locally from the
    /// mirrored start recovers both hands to near-zero normal RMS without losing symmetry lock.
    #[test]
    fn mirrored_fit_recovers_both_hands_despite_tangential_led_azimuth_offsets() {
        let right = body();
        let left = mirrored(&right);
        let truth_r = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let truth_l = Isometry3::from_parts(
            Translation3::new(-0.009, 0.003, 0.011),
            UnitQuaternion::from_scaled_axis(Vector3::new(-0.4, 1.3, 0.2)),
        );
        let mx = |v: Vector3<f64>| Vector3::new(-v.x, v.y, v.z);
        let depth = 0.0015;

        // Place each LED strictly inside a ring triangle (a, c, b), recessed `depth` along that
        // face's outward normal. Shift the left hand's LEDs ~1.2 mm tangentially along the ring's
        // azimuth edge (still strictly inside the same triangle, zero normal error).
        let ring_leds = |azimuth_frac: f64| -> Vec<(Vector3<f64>, Vector3<f64>)> {
            (0..20)
                .map(|k| {
                    let (i, j) = (2 * k, if k % 2 == 0 { 0 } else { 2 });
                    let (a, b, c) = (
                        ring_point(i, j),
                        ring_point(i + 1, j),
                        ring_point(i + 1, j + 1),
                    );
                    let n = (c - a).cross(&(b - a)).normalize();
                    let w_b = 0.15 + azimuth_frac;
                    let w_c = 0.15;
                    let w_a = 1.0 - w_b - w_c;
                    let surf = a * w_a + b * w_b + c * w_c;
                    (surf - n * depth, n)
                })
                .collect()
        };
        let right_render = ring_leds(0.0);
        let left_render_unmirrored = ring_leds(0.22);

        let model_r: Vec<Led> = right_render
            .iter()
            .map(|&(pos, dir)| Led {
                pos: truth_r.inverse_transform_point(&pos.into()).coords,
                dir: truth_r.rotation.inverse() * dir,
            })
            .collect();
        let model_l: Vec<Led> = left_render_unmirrored
            .iter()
            .map(|&(pos, dir)| Led {
                pos: truth_l.inverse_transform_point(&mx(pos).into()).coords,
                dir: truth_l.rotation.inverse() * mx(dir),
            })
            .collect();

        // Confirm the tangential mismatch stays inside `fit_mirrored`'s Kabsch threshold (< 3 mm)
        // while inducing a real Kabsch bias (> 0.3 mm) if unrefined.
        let lm: Vec<Vector3<f64>> = model_l.iter().map(|l| mx(l.pos)).collect();
        let rp: Vec<Vector3<f64>> = model_r.iter().map(|l| l.pos).collect();
        let s = kabsch(&lm, &rp);
        let misfit = (lm
            .iter()
            .zip(&rp)
            .map(|(a, b)| (s * Point3::from(*a) - Point3::from(*b)).norm_squared())
            .sum::<f64>()
            / lm.len() as f64)
            .sqrt();
        assert!(
            misfit > 0.0002 && misfit < 0.003,
            "expected Kabsch tangential misfit inside mirrored path, got {:.4} mm",
            misfit * 1e3
        );

        let (fl, fr) = fit_mirrored(&model_l, &model_r, &left, &right);
        for (f, truth, hand) in [(fl, truth_l, "left"), (fr, truth_r, "right")] {
            let err = f.render_from_model * truth.inverse();
            assert!(
                err.translation.vector.norm() < 1e-4 && err.rotation.angle() < 0.1f64.to_radians(),
                "{hand}: trans {:?} mm, rot {:.4} deg",
                err.translation.vector * 1e3,
                err.rotation.angle().to_degrees()
            );
            assert!(
                f.rms_m < 1e-4,
                "{hand}: expected near-zero normal rms, got {:.4} mm",
                f.rms_m * 1e3
            );
            assert!(
                (f.depth_m - depth).abs() < 1e-4,
                "{hand}: depth {:.4} mm",
                f.depth_m * 1e3
            );
            assert_eq!(f.used, 20, "{hand}: used");
        }
    }

    /// A ray from inside the box leaves through the face it points at, at the right depth.
    #[test]
    fn a_ray_leaves_the_mesh_through_the_face_it_points_at() {
        let m = body();
        let p = Vector3::new(0.0, -0.05, 0.019);
        let (q, depth, n) = ray_exit(&m, &p, &Vector3::z(), 0.01).unwrap();
        assert!((q - Vector3::new(0.0, -0.05, 0.02)).norm() < 1e-9, "{q:?}");
        assert!((depth - 0.001).abs() < 1e-9, "{depth}");
        assert!((n - Vector3::z()).norm() < 1e-9, "{n:?}");
        // pointing along the face, it leaves through nothing within reach
        assert!(ray_exit(&m, &p, &Vector3::x(), 0.01).is_none());
    }

    /// LEDs under a cover: 1.5 mm inside the surface, each shining along its window's normal. The
    /// fit finds the pose and the depth; a fit of the LEDs onto the surface itself would tilt the
    /// asymmetric ring to bring them up.
    #[test]
    fn recovers_a_known_offset_with_recessed_leds() {
        let m = body();
        let truth = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let model: Vec<Led> = leds()
            .iter()
            .map(|l| Led {
                pos: truth
                    .inverse_transform_point(&(l.pos - l.dir * 0.0015).into())
                    .coords,
                dir: truth.rotation.inverse() * l.dir,
            })
            .collect();
        let f = fit(&model, &m);
        let err = f.render_from_model * truth.inverse();
        assert!(
            err.translation.vector.norm() < 3e-4 && err.rotation.angle() < 0.2f64.to_radians(),
            "{:?} {}",
            err.translation.vector,
            err.rotation.angle().to_degrees()
        );
        assert!((f.depth_m - 0.0015).abs() < 3e-4, "{}", f.depth_m);
        assert!(f.rms_m < 3e-4, "{}", f.rms_m);
    }

    /// Two LEDs 3 mm in front of a face that does not face them, their rays leaving the mesh 40
    /// degrees off its normal (the Touch's handle LEDs are like this against the body mesh: 3 to
    /// 5 mm in front of faces 34 to 50 degrees off). They are under no window the mesh models;
    /// matched to that face they pull the ring's fit 4.7 degrees and 2.4 mm off.
    #[test]
    fn leds_in_front_of_a_face_that_does_not_face_them_are_left_out() {
        let m = body();
        let truth = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let (s, c) = 40f64.to_radians().sin_cos();
        let strays = [
            (Vector3::new(0.005, -0.05, 0.023), Vector3::new(s, 0.0, c)),
            (Vector3::new(-0.005, -0.08, 0.023), Vector3::new(s, 0.0, c)),
        ];
        let model: Vec<Led> = leds()
            .iter()
            .map(|l| (l.pos - l.dir * 0.0015, l.dir))
            .chain(strays)
            .map(|(pos, dir)| Led {
                pos: truth.inverse_transform_point(&pos.into()).coords,
                dir: truth.rotation.inverse() * dir,
            })
            .collect();
        let f = fit(&model, &m);
        let err = f.render_from_model * truth.inverse();
        assert!(
            err.translation.vector.norm() < 3e-4 && err.rotation.angle() < 0.2f64.to_radians(),
            "{:?} {}",
            err.translation.vector,
            err.rotation.angle().to_degrees()
        );
        assert!((f.depth_m - 0.0015).abs() < 3e-4, "{}", f.depth_m);
        assert!(f.rms_m < 3e-4, "{}", f.rms_m);
        assert_eq!(f.used, 20);
    }

    /// LEDs whose rays leave through no face at the start (the pose has the ring lifted off its
    /// windows, as the coarse fit can leave the Touch's front ring LEDs) are held under the
    /// nearest surface and come back under their windows; dropped, they would leave the rest to
    /// settle the pose, which they cannot.
    #[test]
    fn leds_off_their_windows_are_brought_back_under_them() {
        let m = body();
        let truth = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let model: Vec<Led> = leds()
            .iter()
            .map(|l| Led {
                pos: truth
                    .inverse_transform_point(&(l.pos - l.dir * 0.0015).into())
                    .coords,
                dir: truth.rotation.inverse() * l.dir,
            })
            .collect();
        let start = Translation3::new(0.0, 0.012, 0.0) * truth;
        let off = model
            .iter()
            .filter(|l| {
                let p = (start * Point3::from(l.pos)).coords;
                ray_exit(&m, &p, &(start.rotation * l.dir), WINDOW_REACH_M).is_none()
            })
            .count();
        assert!(off >= 6, "{off} LEDs off their windows at the start");
        let (t, depth, keep) = refine(&model, &m, start, 200);
        assert!(keep.iter().all(|&k| k), "{keep:?}");
        let err = t * truth.inverse();
        assert!(
            err.translation.vector.norm() < 1e-4 && err.rotation.angle() < 0.1f64.to_radians(),
            "{:?} {} (depth {})",
            err.translation.vector,
            err.rotation.angle().to_degrees(),
            depth
        );
        assert!((depth - 0.0015).abs() < 1e-4, "{depth}");
    }

    /// An LED pointing out through a gap in the mesh (here the box's +z face is missing) finds no
    /// window at any pose. Held under the nearest surface for good it would pull the fit toward
    /// the box's side; once the other LEDs sit under their windows it is left out instead.
    #[test]
    fn an_led_pointing_out_of_a_gap_in_the_mesh_is_left_out() {
        let full = body();
        let m = Mesh {
            tris: full
                .tris
                .into_iter()
                .filter(|t| !t.iter().all(|v| (v.z - 0.02).abs() < 1e-9 && v.y <= 1e-9))
                .collect(),
        };
        assert_eq!(m.tris.len(), full_tris() - 2);
        let truth = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        let gap = (Vector3::new(0.0, -0.05, 0.0185), Vector3::z());
        let model: Vec<Led> = leds()
            .iter()
            .map(|l| (l.pos - l.dir * 0.0015, l.dir))
            .chain([gap])
            .map(|(pos, dir)| Led {
                pos: truth.inverse_transform_point(&pos.into()).coords,
                dir: truth.rotation.inverse() * dir,
            })
            .collect();
        let f = fit(&model, &m);
        let err = f.render_from_model * truth.inverse();
        assert!(
            err.translation.vector.norm() < 3e-4 && err.rotation.angle() < 0.2f64.to_radians(),
            "{:?} {}",
            err.translation.vector,
            err.rotation.angle().to_degrees()
        );
        assert_eq!((f.used, f.gaps), (20, 1));
        assert!(f.rms_m < 3e-4, "{}", f.rms_m);
    }

    fn full_tris() -> usize {
        body().tris.len()
    }

    #[test]
    fn recovers_a_known_offset() {
        let m = body();
        let truth = Isometry3::from_parts(
            Translation3::new(0.004, -0.012, 0.007),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.9, -2.1, 0.4)),
        );
        // LEDs expressed in a "model" frame: render_from_model = truth
        let model: Vec<Led> = leds()
            .iter()
            .map(|l| Led {
                pos: truth.inverse_transform_point(&l.pos.into()).coords,
                dir: truth.rotation.inverse() * l.dir,
            })
            .collect();
        let f = fit(&model, &m);
        let err = f.render_from_model * truth.inverse();
        assert!(
            err.translation.vector.norm() < 1e-4 && err.rotation.angle() < 0.1f64.to_radians(),
            "{:?} {}",
            err.translation.vector,
            err.rotation.angle().to_degrees()
        );
        assert!(f.rms_m < 1e-4, "{}", f.rms_m);
    }
}
