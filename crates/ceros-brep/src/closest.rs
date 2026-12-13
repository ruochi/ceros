//! Closest-point queries on curves and (trimmed) B-Rep faces, and minimum 3D clearance
//! distance between arbitrary [`ModelObject`]s.

use ceros_core::curve::{curve_point, CurveData};
use ceros_core::errors::{fail, NurbsResult};
use ceros_core::geom2d::{dist_to_region_boundary, map_region, point_in_region, Region};
use ceros_core::measure::curve_closest_param;
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::surface::{surface_derivs, surface_point};
use ceros_core::tessellate::{curve_params, tessellate_surface};
use ceros_core::vec::{dot, length, sub, Vec2, Vec3};

use crate::brep::face_region;
use crate::objects::{ModelObject, NurbsCurve, NurbsSurface};

/// Result of a closest-point query on a curve or B-Rep face set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    pub point: Vec3,
    pub d: f64,
    pub t: Option<f64>,
    pub face: Option<usize>,
    pub uv: Option<Vec2>,
}

/// Cached sample probe for fast repeated closest-point queries on a [`NurbsCurve`].
#[derive(Debug, Clone)]
pub struct CurveProbe {
    pub curve: CurveData,
    pub samples: Vec<Vec3>,
}

impl CurveProbe {
    pub fn closest(&self, p: Vec3) -> Hit {
        let t = curve_closest_param(&self.curve, p);
        let q = curve_point(&self.curve, t);
        Hit {
            point: q,
            d: length(sub(q, p)),
            t: Some(t),
            face: None,
            uv: None,
        }
    }
}

pub fn curve_probe(c: &NurbsCurve, tol: f64) -> CurveProbe {
    let ts = curve_params(
        &c.data,
        TessellateOptions {
            tolerance: Some(tol),
            max_divisions: None,
        },
    );
    let samples = ts.into_iter().map(|t| curve_point(&c.data, t)).collect();
    CurveProbe {
        curve: c.data.clone(),
        samples,
    }
}

/// Gauss-Newton projection of `p` onto `s` starting from `uv`, clamped to `s`'s domain.
fn project_onto_surface(s: &NurbsSurface, p: Vec3, uv: Vec2) -> Vec2 {
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    let [mut u, mut v] = uv;
    for _ in 0..30 {
        let d = surface_derivs(&s.data, u, v, 1);
        let r = sub(p, d[0][0]);
        let su = d[1][0];
        let sv = d[0][1];
        let a = dot(su, su);
        let b = dot(su, sv);
        let c = dot(sv, sv);
        let det = a * c - b * b;
        let f = dot(r, su);
        let g = dot(r, sv);
        let (du, dv) = if det.abs() > 1e-18 * (a * c).max(1e-24) {
            ((c * f - b * g) / det, (a * g - b * f) / det)
        } else if a >= c && a > 1e-24 {
            // Polar singularity along `v` (e.g. center of revolved disk, cone apex, sphere pole): step along `u`.
            (f / a, 0.0)
        } else if c > 1e-24 {
            // Polar singularity along `u`: step along `v`.
            (0.0, g / c)
        } else {
            break;
        };
        let nu = (u + du).clamp(u0, u1);
        let nv = (v + dv).clamp(v0, v1);
        let done =
            (nu - u).abs() < 1e-13 * (u1 - u0) && (nv - v).abs() < 1e-13 * (v1 - v0);
        u = nu;
        v = nv;
        if done {
            break;
        }
    }
    [u, v]
}

#[derive(Debug, Clone)]
struct EdgeSeg {
    a: Vec2,
    b: Vec2,
    pa: Vec3,
    pb: Vec3,
}

#[derive(Debug, Clone)]
struct PreparedFace {
    s: NurbsSurface,
    norm_region: Region,
    u0: f64,
    du: f64,
    v0: f64,
    dv: f64,
    samples: Vec<(Vec3, Vec2)>,
    edges: Vec<EdgeSeg>,
}

impl PreparedFace {
    #[inline]
    fn inside(&self, uv: Vec2) -> bool {
        let q = [(uv[0] - self.u0) / self.du, (uv[1] - self.v0) / self.dv];
        point_in_region(q, &self.norm_region) || dist_to_region_boundary(q, &self.norm_region) < 1e-9
    }
}

fn prepare_face(s: &NurbsSurface, tol: f64) -> PreparedFace {
    let region = face_region(s);
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    let du = u1 - u0;
    let dv = v1 - v0;
    let norm_region = map_region(&region, |q| [(q[0] - u0) / du, (q[1] - v0) / dv]);
    let m = tessellate_surface(
        &s.data,
        s.trim.as_ref(),
        TessellateOptions {
            tolerance: Some((tol * 10.0).max(1e-6)),
            max_divisions: None,
        },
    );
    let mut samples = Vec::with_capacity(m.uvs.len() / 2 + 9);
    for i in 0..(m.uvs.len() / 2) {
        let uv = [u0 + (m.uvs[i * 2] as f64) * du, v0 + (m.uvs[i * 2 + 1] as f64) * dv];
        let p = [
            m.positions[i * 3] as f64,
            m.positions[i * 3 + 1] as f64,
            m.positions[i * 3 + 2] as f64,
        ];
        samples.push((p, uv));
    }
    // Always include non-singular interior `(u, v)` seeds across all 8 azimuths so revolved
    // polar disks, cones, and spheres never get trapped on a 9-way tied pole vertex (`u = u0`).
    for &fu in &[0.25, 0.5, 0.75] {
        for k in 0..8 {
            let fv = (k as f64 + 0.5) / 8.0;
            if point_in_region([fu, fv], &norm_region) {
                let uv = [u0 + fu * du, v0 + fv * dv];
                samples.push((surface_point(&s.data, uv[0], uv[1]), uv));
            }
        }
    }

    fn refine_edge(
        s: &NurbsSurface,
        a: Vec2,
        pa: Vec3,
        b: Vec2,
        pb: Vec3,
        tol: f64,
        depth: usize,
        edges: &mut Vec<EdgeSeg>,
    ) {
        let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        let pm = surface_point(&s.data, mid[0], mid[1]);
        let chord = length(sub(
            pm,
            [
                (pa[0] + pb[0]) * 0.5,
                (pa[1] + pb[1]) * 0.5,
                (pa[2] + pb[2]) * 0.5,
            ],
        ));
        if depth < 12 && chord > tol {
            refine_edge(s, a, pa, mid, pm, tol, depth + 1, edges);
            refine_edge(s, mid, pm, b, pb, tol, depth + 1, edges);
        } else {
            edges.push(EdgeSeg { a, b, pa, pb });
        }
    }

    let mut edges = Vec::new();
    for loop_pts in std::iter::once(&region.outer).chain(region.holes.iter()) {
        for i in 0..loop_pts.len() {
            let a = loop_pts[i];
            let b = loop_pts[(i + 1) % loop_pts.len()];
            let pa = surface_point(&s.data, a[0], a[1]);
            let pb = surface_point(&s.data, b[0], b[1]);
            refine_edge(s, a, pa, b, pb, tol, 0, &mut edges);
        }
    }

    PreparedFace {
        s: s.clone(),
        norm_region,
        u0,
        du,
        v0,
        dv,
        samples,
        edges,
    }
}

fn closest_on_prepared_face(f: &PreparedFace, p: Vec3) -> (Vec3, Vec2, f64) {
    let mut best_pt = f.samples.first().map_or([0.0; 3], |s| s.0);
    let mut best_uv = f.samples.first().map_or([f.u0, f.v0], |s| s.1);
    let mut best_d = f64::INFINITY;

    // 1. Interior: Gauss-Newton from the 3 nearest mesh vertices.
    let mut near: Vec<(usize, f64)> = f
        .samples
        .iter()
        .enumerate()
        .map(|(i, &(sp, _))| (i, length(sub(sp, p))))
        .collect();
    near.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
    let mut tried_pts: Vec<Vec3> = Vec::with_capacity(4);
    for &(si, _) in &near {
        let sp = f.samples[si].0;
        if tried_pts.iter().any(|&q| length(sub(sp, q)) <= 1e-9) {
            continue;
        }
        tried_pts.push(sp);
        let uv = project_onto_surface(&f.s, p, f.samples[si].1);
        if !f.inside(uv) {
            if tried_pts.len() >= 4 {
                break;
            }
            continue;
        }
        let q = surface_point(&f.s.data, uv[0], uv[1]);
        let d = length(sub(q, p));
        if d < best_d {
            best_pt = q;
            best_uv = uv;
            best_d = d;
        }
        if tried_pts.len() >= 4 {
            break;
        }
    }

    // 2. Boundary: nearest chord, then 60-step golden-section search along its (u, v) segment.
    let mut bi: Option<usize> = None;
    let mut bd = f64::INFINITY;
    for (i, e) in f.edges.iter().enumerate() {
        let ab = sub(e.pb, e.pa);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 {
            (dot(sub(p, e.pa), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = length(sub(
            p,
            [e.pa[0] + ab[0] * t, e.pa[1] + ab[1] * t, e.pa[2] + ab[2] * t],
        ));
        if d < bd {
            bd = d;
            bi = Some(i);
        }
    }

    if let Some(edge_idx) = bi {
        if bd < best_d + 1e-12 {
            let e = &f.edges[edge_idx];
            let at = |t: f64| -> Vec2 {
                [e.a[0] + (e.b[0] - e.a[0]) * t, e.a[1] + (e.b[1] - e.a[1]) * t]
            };
            let dist_at = |t: f64| -> f64 {
                let uv = at(t);
                length(sub(surface_point(&f.s.data, uv[0], uv[1]), p))
            };
            let mut lo = 0.0;
            let mut hi = 1.0;
            let phi = (5.0_f64.sqrt() - 1.0) * 0.5;
            for _ in 0..60 {
                let m1 = hi - phi * (hi - lo);
                let m2 = lo + phi * (hi - lo);
                if dist_at(m1) < dist_at(m2) {
                    hi = m2;
                } else {
                    lo = m1;
                }
            }
            let uv = at((lo + hi) * 0.5);
            let q = surface_point(&f.s.data, uv[0], uv[1]);
            let d = length(sub(q, p));
            if d < best_d {
                best_pt = q;
                best_uv = uv;
                best_d = d;
            }
        }
    }

    (best_pt, best_uv, best_d)
}

/// Cached sample & trim-boundary probe for fast repeated closest-point queries across B-Rep faces.
#[derive(Debug, Clone)]
pub struct FacesProbe {
    faces: Vec<PreparedFace>,
    boxes: Vec<[Vec3; 2]>,
    pub samples: Vec<Vec3>,
}

impl FacesProbe {
    pub fn closest(&self, p: Vec3) -> Hit {
        let mut best = Hit {
            point: p,
            d: f64::INFINITY,
            t: None,
            face: None,
            uv: None,
        };
        let mut order: Vec<(usize, f64)> = self
            .boxes
            .iter()
            .enumerate()
            .map(|(i, &[lo, hi])| {
                let dx = (lo[0] - p[0]).max(0.0).max(p[0] - hi[0]);
                let dy = (lo[1] - p[1]).max(0.0).max(p[1] - hi[1]);
                let dz = (lo[2] - p[2]).max(0.0).max(p[2] - hi[2]);
                (i, (dx * dx + dy * dy + dz * dz).sqrt())
            })
            .collect();
        order.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));

        for (i, box_d) in order {
            if box_d > best.d {
                break;
            }
            let (pt, uv, d) = closest_on_prepared_face(&self.faces[i], p);
            if d < best.d {
                best = Hit {
                    point: pt,
                    d,
                    t: None,
                    face: Some(i),
                    uv: Some(uv),
                };
            }
        }
        best
    }
}

pub fn faces_probe(faces: &[NurbsSurface], tol: f64) -> FacesProbe {
    let prepared: Vec<PreparedFace> = faces.iter().map(|s| prepare_face(s, tol)).collect();
    let boxes: Vec<[Vec3; 2]> = prepared
        .iter()
        .map(|f| {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for q in f.s.points() {
                for k in 0..3 {
                    lo[k] = lo[k].min(q[k]);
                    hi[k] = hi[k].max(q[k]);
                }
            }
            [lo, hi]
        })
        .collect();
    let samples: Vec<Vec3> = prepared
        .iter()
        .flat_map(|f| f.samples.iter().map(|s| s.0))
        .collect();
    FacesProbe {
        faces: prepared,
        boxes,
        samples,
    }
}

/// Polymorphic closest-point probe over any [`ModelObject`].
#[derive(Debug, Clone)]
pub enum ObjectProbe {
    Curve(CurveProbe),
    Faces(FacesProbe),
}

impl ObjectProbe {
    pub fn samples(&self) -> &[Vec3] {
        match self {
            Self::Curve(c) => &c.samples,
            Self::Faces(f) => &f.samples,
        }
    }

    pub fn closest(&self, p: Vec3) -> Hit {
        match self {
            Self::Curve(c) => c.closest(p),
            Self::Faces(f) => f.closest(p),
        }
    }
}

pub fn object_probe(obj: &ModelObject, tol: f64) -> ObjectProbe {
    match obj {
        ModelObject::Curve(c) => ObjectProbe::Curve(curve_probe(c, tol)),
        ModelObject::Surface(s) => ObjectProbe::Faces(faces_probe(std::slice::from_ref(s), tol)),
        ModelObject::PolySurface(p) => ObjectProbe::Faces(faces_probe(&p.surfaces, tol)),
    }
}

/// Minimum 3D distance `(distance, hit_on_a, hit_on_b)` between two probes by alternating projections
/// seeded from the 6 closest coarse sample pairs.
pub fn minimum_distance(a: &ObjectProbe, b: &ObjectProbe) -> (f64, Hit, Hit) {
    let sa_all = a.samples();
    let sb_all = b.samples();
    if sa_all.is_empty() || sb_all.is_empty() {
        let dummy = Hit {
            point: [0.0; 3],
            d: f64::INFINITY,
            t: None,
            face: None,
            uv: None,
        };
        return (f64::INFINITY, dummy, dummy);
    }
    let step_a = (sa_all.len() / 600).max(1);
    let step_b = (sb_all.len() / 600).max(1);
    let sa: Vec<Vec3> = sa_all.iter().step_by(step_a).copied().collect();
    let sb: Vec<Vec3> = sb_all.iter().step_by(step_b).copied().collect();

    let mut pairs: Vec<(usize, f64)> = sa
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let bd = sb
                .iter()
                .map(|&q| length(sub(p, q)))
                .fold(f64::INFINITY, f64::min);
            (i, bd)
        })
        .collect();
    pairs.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap_or(std::cmp::Ordering::Equal));

    let mut best: Option<(f64, Hit, Hit)> = None;
    for &(i, _) in pairs.iter().take(6) {
        let mut ha = a.closest(sa[i]);
        let mut hb = b.closest(ha.point);
        for _ in 0..60 {
            let ha2 = a.closest(hb.point);
            let hb2 = b.closest(ha2.point);
            let improved = hb2.d < hb.d - 1e-14;
            ha = ha2;
            hb = hb2;
            if !improved {
                break;
            }
        }
        let d = length(sub(ha.point, hb.point));
        if best.map_or(true, |(bd, _, _)| d < bd) {
            best = Some((d, ha, hb));
        }
    }
    best.unwrap()
}

/// Closest point on a (trimmed) B-Rep face set: `(point, uv, face_index, unit_normal)`.
pub fn brep_closest_point(
    faces: &[NurbsSurface],
    point: Vec3,
    tol: f64,
) -> NurbsResult<(Vec3, Vec2, usize, Vec3)> {
    if faces.is_empty() {
        return fail("EMPTY", "brep_closest_point: faces slice is empty.");
    }
    let probe = faces_probe(faces, tol);
    let h = probe.closest(point);
    let fi = h.face.unwrap_or(0);
    let uv = h.uv.unwrap_or([0.0, 0.0]);
    let n = faces[fi].normal_at(uv[0], uv[1]);
    Ok((h.point, uv, fi, n))
}

/// Shortest 3D distance `(distance, point_on_a, point_on_b)` between any two [`ModelObject`]s.
pub fn object_distance(a: &ModelObject, b: &ModelObject, tol: f64) -> (f64, Vec3, Vec3) {
    let pa = object_probe(a, tol);
    let pb = object_probe(b, tol);
    let (d, ha, hb) = minimum_distance(&pa, &pb);
    (d, ha.point, hb.point)
}
