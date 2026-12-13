//! Adaptive curve polyline tessellation and untrimmed / trimmed NURBS surface meshing.

use crate::basis::{basis_funs, find_span};
use crate::curve::{curve_domain, curve_point, CurveData};
use crate::geom2d::{
    clean_loop, densify_loop, dist_to_region_boundary, map_region, orient, point_in_region, Region,
};
use crate::knots::{knot_spans, KNOT_TOL};
use crate::mesh_types::{MeshData, PolylineData, TessellateOptions};
use crate::surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_normal_raw, surface_point,
    SurfaceData,
};
use crate::triangulate::triangulate_loops;
use crate::vec::{cross, dot, from_homogeneous, length, normalize, sub, Vec2, Vec3, Vec4};

const MAX_DEPTH: usize = 8;

fn cartesian(cv: &[Vec4]) -> Vec<Vec3> {
    cv.iter().map(|&h| from_homogeneous(h)).collect()
}

/// Default tessellation tolerance: `0.1%` of the bounding box diagonal of `points` (lower bound `1e-6`).
pub fn default_tolerance(points: &[Vec3]) -> f64 {
    if points.is_empty() {
        return crate::DEFAULT_TOLERANCE;
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    (length(sub(hi, lo)) * 1e-3).max(1e-6)
}

fn dist_to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    length(sub(p, [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t]))
}

#[allow(clippy::too_many_arguments)]
fn subdivide<F: Fn(f64) -> Vec3>(
    f: &F,
    a: f64,
    b: f64,
    pa: Vec3,
    pb: Vec3,
    tol: f64,
    depth: usize,
    out: &mut Vec<f64>,
) {
    if depth >= MAX_DEPTH {
        return;
    }
    let m = (a + b) * 0.5;
    let pm = f(m);
    let q1 = f((a + m) * 0.5);
    let q3 = f((m + b) * 0.5);
    let dev = dist_to_segment(pm, pa, pb)
        .max(dist_to_segment(q1, pa, pb))
        .max(dist_to_segment(q3, pa, pb));
    if dev <= tol {
        return;
    }
    subdivide(f, a, m, pa, pm, tol, depth + 1, out);
    out.push(m);
    subdivide(f, m, b, pm, pb, tol, depth + 1, out);
}

/// Sorted parameters such that the chordal polyline stays within `opts.tolerance` of `c`.
pub fn curve_params(c: &CurveData, opts: TessellateOptions) -> Vec<f64> {
    let tol = opts
        .tolerance
        .unwrap_or_else(|| default_tolerance(&cartesian(&c.cv)));
    let f = |t: f64| curve_point(c, t);
    let mut out = Vec::new();
    for [a, b] in knot_spans(&c.knots, c.degree) {
        let n = if c.degree == 1 { 1 } else { 2 * c.degree };
        for i in 0..n {
            let t0 = a + ((b - a) * i as f64) / n as f64;
            let t1 = a + ((b - a) * (i + 1) as f64) / n as f64;
            out.push(t0);
            if c.degree > 1 {
                subdivide(&f, t0, t1, f(t0), f(t1), tol, 0, &mut out);
            }
        }
    }
    out.push(curve_domain(c)[1]);
    out
}

/// Tessellate a NURBS curve into a flat `f32` [`PolylineData`].
pub fn tessellate_curve(c: &CurveData, opts: TessellateOptions) -> PolylineData {
    let ts = curve_params(c, opts);
    let mut positions = Vec::with_capacity(ts.len() * 3);
    for t in ts {
        let p = curve_point(c, t);
        positions.push(p[0] as f32);
        positions.push(p[1] as f32);
        positions.push(p[2] as f32);
    }
    PolylineData { positions }
}

/// Isocurve in the `u` direction at fixed `v`.
pub fn iso_curve_u(s: &SurfaceData, v: f64) -> CurveData {
    let q = s.degree_v;
    let span = find_span(s.cv[0].len() - 1, q, v, &s.knots_v);
    let n_vals = basis_funs(span, v, q, &s.knots_v);
    let cv: Vec<Vec4> = s
        .cv
        .iter()
        .map(|row| {
            let mut h = [0.0; 4];
            for l in 0..=q {
                let pt = row[span - q + l];
                let b = n_vals[l];
                for k in 0..4 {
                    h[k] += b * pt[k];
                }
            }
            h
        })
        .collect();
    CurveData {
        degree: s.degree_u,
        knots: s.knots_u.clone(),
        cv,
    }
}

/// Isocurve in the `v` direction at fixed `u`.
pub fn iso_curve_v(s: &SurfaceData, u: f64) -> CurveData {
    let p = s.degree_u;
    let span = find_span(s.cv.len() - 1, p, u, &s.knots_u);
    let n_vals = basis_funs(span, u, p, &s.knots_u);
    let cols = s.cv[0].len();
    let mut cv = Vec::with_capacity(cols);
    for j in 0..cols {
        let mut h = [0.0; 4];
        for r in 0..=p {
            let pt = s.cv[span - p + r][j];
            let b = n_vals[r];
            for k in 0..4 {
                h[k] += b * pt[k];
            }
        }
        cv.push(h);
    }
    CurveData {
        degree: s.degree_v,
        knots: s.knots_v.clone(),
        cv,
    }
}

fn merge_params(lists: Vec<Vec<f64>>, max: usize) -> Vec<f64> {
    let mut all: Vec<f64> = lists.into_iter().flatten().collect();
    all.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    if all.is_empty() {
        return Vec::new();
    }
    let range = all[all.len() - 1] - all[0];
    let min_step = (range * 1e-6).max(KNOT_TOL);
    let mut out: Vec<f64> = Vec::new();
    for &t in &all {
        if out.last().map_or(true, |&prev| t - prev > min_step) {
            out.push(t);
        }
    }
    let last_val = *all.last().unwrap();
    if let Some(last) = out.last_mut() {
        *last = last_val;
    }
    if out.len() <= max + 1 {
        return out;
    }
    let mut sub_out = Vec::with_capacity(max + 1);
    let denom = max.max(1) as f64;
    let n_minus_1 = (out.len() - 1) as f64;
    for i in 0..=max {
        let idx = ((i as f64 * n_minus_1) / denom).round() as usize;
        sub_out.push(out[idx]);
    }
    sub_out
}

/// Unit surface normal `Su × Sv`, nudged into the interior where derivatives vanish (poles, collapsed edges).
pub fn safe_normal(s: &SurfaceData, u: f64, v: f64) -> Vec3 {
    let mut n = surface_normal_raw(s, u, v);
    if length(n) > 0.5 {
        return n;
    }
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let du = (u1 - u0) * 1e-4 * if u < (u0 + u1) * 0.5 { 1.0 } else { -1.0 };
    let dv = (v1 - v0) * 1e-4 * if v < (v0 + v1) * 0.5 { 1.0 } else { -1.0 };
    for [a, b] in [[u + du, v], [u, v + dv], [u + du, v + dv]] {
        n = surface_normal_raw(s, a, b);
        if length(n) > 0.5 {
            return n;
        }
    }
    [0.0, 0.0, 1.0]
}

/// Parameter lists `(us, vs)` in `u` and `v` such that sampled isocurve polylines stay within tolerance.
pub fn surface_grid_params(s: &SurfaceData, opts: TessellateOptions) -> (Vec<f64>, Vec<f64>) {
    let flat_cv: Vec<Vec4> = s.cv.iter().flat_map(|r| r.iter().copied()).collect();
    let tol = opts
        .tolerance
        .unwrap_or_else(|| default_tolerance(&cartesian(&flat_cv)));
    let max = opts.max_divisions.unwrap_or(256);
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let k_samples = 5usize;
    let curve_opts = TessellateOptions {
        tolerance: Some(tol),
        max_divisions: None,
    };
    let u_lists: Vec<Vec<f64>> = (0..k_samples)
        .map(|k| {
            let v = v0 + ((v1 - v0) * k as f64) / (k_samples - 1) as f64;
            curve_params(&iso_curve_u(s, v), curve_opts)
        })
        .collect();
    let v_lists: Vec<Vec<f64>> = (0..k_samples)
        .map(|k| {
            let u = u0 + ((u1 - u0) * k as f64) / (k_samples - 1) as f64;
            curve_params(&iso_curve_v(s, u), curve_opts)
        })
        .collect();
    (merge_params(u_lists, max), merge_params(v_lists, max))
}

/// Unit normal of CCW triangle `(a, b, c)`.
#[inline]
pub fn face_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    normalize(cross(sub(b, a), sub(c, a)))
}

/// Tessellate a NURBS surface into an indexed triangle [`MeshData`].
/// When `trim` is `Some(region)`, only the portion inside `region` in `(u, v)` parameter space is meshed.
pub fn tessellate_surface(
    s: &SurfaceData,
    trim: Option<&Region>,
    opts: TessellateOptions,
) -> MeshData {
    if let Some(region) = trim {
        return tessellate_trimmed(s, region, opts);
    }
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let (us, vs) = surface_grid_params(s, opts);
    let nu = us.len();
    let nv = vs.len();
    if nu < 2 || nv < 2 {
        return MeshData::default();
    }

    let mut positions = Vec::with_capacity(nu * nv * 3);
    let mut normals = Vec::with_capacity(nu * nv * 3);
    let mut uvs = Vec::with_capacity(nu * nv * 2);
    for &u in &us {
        for &v in &vs {
            let p = surface_point(s, u, v);
            let n = safe_normal(s, u, v);
            positions.extend_from_slice(&[p[0] as f32, p[1] as f32, p[2] as f32]);
            normals.extend_from_slice(&[n[0] as f32, n[1] as f32, n[2] as f32]);
            uvs.push(((u - u0) / (u1 - u0)) as f32);
            uvs.push(((v - v0) / (v1 - v0)) as f32);
        }
    }

    let mut indices = Vec::with_capacity((nu - 1) * (nv - 1) * 6);
    for i in 0..(nu - 1) {
        for j in 0..(nv - 1) {
            let a = (i * nv + j) as u32;
            let b = ((i + 1) * nv + j) as u32;
            let c = ((i + 1) * nv + j + 1) as u32;
            let d = (i * nv + j + 1) as u32;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }

    MeshData {
        positions,
        normals,
        uvs,
        indices,
    }
}

/// Mesh the part of `s` inside `region` in `(u, v)` parameter space via constrained Delaunay triangulation.
pub fn tessellate_trimmed(s: &SurfaceData, region: &Region, opts: TessellateOptions) -> MeshData {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let (mut us, mut vs) = surface_grid_params(s, opts);
    if us.len() < 2 || vs.len() < 2 {
        return MeshData::default();
    }

    // Average |Su|, |Sv| so distances in the scaled parameter plane match surface stretch.
    let mut su = 0.0;
    let mut sv = 0.0;
    for a in [0.2, 0.5, 0.8] {
        for b in [0.2, 0.5, 0.8] {
            let d = surface_derivs(s, u0 + (u1 - u0) * a, v0 + (v1 - v0) * b, 1);
            su += length(d[1][0]);
            sv += length(d[0][1]);
        }
    }
    su = (su / 9.0).max(1e-9);
    sv = (sv / 9.0).max(1e-9);

    let refine = |ts: &[f64], scale_of: f64, target: f64| -> Vec<f64> {
        let mut out = vec![ts[0]];
        for w in ts.windows(2) {
            let k = ((((w[1] - w[0]) * scale_of) / target).ceil() as usize).clamp(1, 64);
            for j in 1..=k {
                out.push(w[0] + ((w[1] - w[0]) * j as f64) / k as f64);
            }
        }
        out
    };
    let max_gap = |ts: &[f64], f: f64| -> f64 {
        ts.windows(2)
            .map(|w| (w[1] - w[0]) * f)
            .fold(0.0_f64, f64::max)
    };
    let target = (max_gap(&us, su).min(max_gap(&vs, sv)) * 3.0).max(1e-12);
    if us.len() < 256 {
        us = refine(&us, su, target);
    }
    if vs.len() < 256 {
        vs = refine(&vs, sv, target);
    }

    let fwd = |p: Vec2| -> Vec2 { [(p[0] - u0) * su, (p[1] - v0) * sv] };
    let back = |p: Vec2| -> Vec2 { [u0 + p[0] / su, v0 + p[1] / sv] };
    let scaled = map_region(region, fwd);

    let min_u = us
        .windows(2)
        .map(|w| (w[1] - w[0]) * su)
        .fold(f64::INFINITY, f64::min);
    let min_v = vs
        .windows(2)
        .map(|w| (w[1] - w[0]) * sv)
        .fold(f64::INFINITY, f64::min);
    let cell = min_u.min(min_v).max(1e-12);
    let eps = cell * 1e-6;

    let prep = |loop_pts: &[Vec2], ccw: bool| -> Vec<Vec2> {
        orient(&clean_loop(&densify_loop(loop_pts, cell * 1.5), eps), ccw)
    };
    let outer = prep(&scaled.outer, true);
    if outer.len() < 3 {
        return MeshData::default();
    }
    let holes: Vec<Vec<Vec2>> = scaled
        .holes
        .iter()
        .map(|h| prep(h, false))
        .filter(|h| h.len() >= 3)
        .collect();
    let reg = Region {
        outer: outer.clone(),
        holes: holes.clone(),
    };

    let mut interior: Vec<Vec2> = Vec::new();
    for &u in &us {
        for &v in &vs {
            let p = fwd([u, v]);
            if point_in_region(p, &reg) && dist_to_region_boundary(p, &reg) > cell * 0.4 {
                interior.push(p);
            }
        }
    }

    let tri = triangulate_loops(&outer, &holes, &interior);
    let n = tri.points.len();
    let mut positions = Vec::with_capacity(n * 3);
    let mut normals = Vec::with_capacity(n * 3);
    let mut uvs = Vec::with_capacity(n * 2);
    for q in &tri.points {
        let [u, v] = back(*q);
        let uc = u.clamp(u0, u1);
        let vc = v.clamp(v0, v1);
        let p = surface_point(s, uc, vc);
        let nrm = safe_normal(s, uc, vc);
        positions.extend_from_slice(&[p[0] as f32, p[1] as f32, p[2] as f32]);
        normals.extend_from_slice(&[nrm[0] as f32, nrm[1] as f32, nrm[2] as f32]);
        uvs.push(((uc - u0) / (u1 - u0)) as f32);
        uvs.push(((vc - v0) / (v1 - v0)) as f32);
    }

    MeshData {
        positions,
        normals,
        uvs,
        indices: tri.indices_u32(),
    }
}
