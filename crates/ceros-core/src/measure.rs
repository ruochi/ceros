//! Gauss-Legendre arc length, inverse arc-length parameterization, equal-length curve division,
//! closest-point projection, and differential curvature (curves and openNURBS principal surface curvatures).

use crate::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use crate::errors::{fail, NurbsResult};
use crate::knots::knot_spans;
use crate::surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_point, SurfaceData,
};
use crate::tessellate::safe_normal;
use crate::vec::{
    add, cross, distance, dot, from_homogeneous, length, normalize, scale, sub, Vec2, Vec3,
};

// 8-point Gauss-Legendre on [-1, 1]
const GX: [f64; 8] = [
    -0.960_289_856_497_536_3,
    -0.796_666_477_413_627,
    -0.525_532_409_916_329,
    -0.183_434_642_495_649_8,
    0.183_434_642_495_649_8,
    0.525_532_409_916_329,
    0.796_666_477_413_627,
    0.960_289_856_497_536_3,
];
const GW: [f64; 8] = [
    0.101_228_536_290_376_3,
    0.222_381_034_453_374_5,
    0.313_706_645_877_887_3,
    0.362_683_783_378_362,
    0.362_683_783_378_362,
    0.313_706_645_877_887_3,
    0.222_381_034_453_374_5,
    0.101_228_536_290_376_3,
];

fn gauss_length(c: &CurveData, a: f64, b: f64) -> f64 {
    let h = (b - a) * 0.5;
    let m = (a + b) * 0.5;
    let mut s = 0.0;
    for i in 0..8 {
        let d = curve_derivs(c, m + h * GX[i], 1);
        s += GW[i] * length(d[1]);
    }
    s * h
}

/// Sub-intervals of `[t0, t1]` split at knots and subdivided `per` times.
fn intervals(c: &CurveData, t0: f64, t1: f64, per: usize) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for [a, b] in knot_spans(&c.knots, c.degree) {
        let lo = a.max(t0);
        let hi = b.min(t1);
        if hi - lo <= 0.0 {
            continue;
        }
        for i in 0..per {
            out.push([
                lo + ((hi - lo) * i as f64) / per as f64,
                lo + ((hi - lo) * (i + 1) as f64) / per as f64,
            ]);
        }
    }
    out
}

/// Total arc length of `c` over its full knot domain.
pub fn curve_length(c: &CurveData) -> f64 {
    let [a, b] = curve_domain(c);
    curve_length_sub(c, a, b)
}

/// Arc length of `c` over the sub-domain `[t0, t1]`.
pub fn curve_length_sub(c: &CurveData, t0: f64, t1: f64) -> f64 {
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    let mut s = 0.0;
    for [x, y] in intervals(c, lo, hi, 4) {
        s += gauss_length(c, x, y);
    }
    s
}

/// Precomputed cumulative arc-length table for fast, `1e-12`-accurate inverse arc-length solves.
fn cumulative_length_table(c: &CurveData) -> (Vec<[f64; 2]>, Vec<f64>) {
    let [a, b] = curve_domain(c);
    let iv = intervals(c, a, b, 16);
    let mut cum = Vec::with_capacity(iv.len() + 1);
    cum.push(0.0);
    for &[x, y] in &iv {
        let prev = *cum.last().unwrap();
        cum.push(prev + gauss_length(c, x, y));
    }
    (iv, cum)
}

fn solve_param_at_target(
    c: &CurveData,
    iv: &[[f64; 2]],
    cum: &[f64],
    target: f64,
    hint_k: &mut usize,
) -> f64 {
    let [a, b] = curve_domain(c);
    let total = *cum.last().unwrap_or(&0.0);
    if target <= 0.0 || iv.is_empty() {
        return a;
    }
    if target >= total {
        return b;
    }
    while *hint_k < iv.len() - 1 && cum[*hint_k + 1] < target {
        *hint_k += 1;
    }
    let k = *hint_k;
    let [x, y] = iv[k];
    let seg = cum[k + 1] - cum[k];
    let mut t = if seg > 0.0 {
        x + ((y - x) * (target - cum[k])) / seg
    } else {
        x
    };
    for _ in 0..8 {
        let g = cum[k] + gauss_length(c, x, t) - target;
        let speed = length(curve_derivs(c, t, 1)[1]);
        if speed < 1e-14 {
            break;
        }
        t = (t - g / speed).clamp(x, y);
        if g.abs() < 1e-12 * total.max(1.0) {
            break;
        }
    }
    t
}

/// Parameter `t` on `c` at arc length `length_from_start` measured from the domain start.
/// Clamped to the curve domain `[t_min, t_max]`.
pub fn param_at_length(c: &CurveData, length_from_start: f64) -> f64 {
    let (iv, cum) = cumulative_length_table(c);
    let mut k = 0usize;
    solve_param_at_target(c, &iv, &cum, length_from_start, &mut k)
}

/// Divide `c` into `count` pieces of equal arc length, returning `count + 1` parameters `[a, ..., b]`.
pub fn divide_by_count(c: &CurveData, count: usize) -> NurbsResult<Vec<f64>> {
    if count < 1 {
        return fail(
            "BAD_COUNT",
            format!("divide_by_count: count must be >= 1, got {count}."),
        );
    }
    let [a, b] = curve_domain(c);
    let (iv, cum) = cumulative_length_table(c);
    let total = *cum.last().unwrap_or(&0.0);
    let mut out = Vec::with_capacity(count + 1);
    out.push(a);
    let mut k = 0usize;
    for i in 1..count {
        let target = (total * i as f64) / count as f64;
        out.push(solve_param_at_target(c, &iv, &cum, target, &mut k));
    }
    out.push(b);
    Ok(out)
}

/// Divide `c` at consecutive arc-length multiples `0, segment_length, 2 * segment_length, ... <= total_length`.
pub fn divide_by_length(c: &CurveData, segment_length: f64) -> NurbsResult<Vec<f64>> {
    if !(segment_length > 0.0 && segment_length.is_finite()) {
        return fail(
            "BAD_LENGTH",
            format!("divide_by_length: segment_length must be > 0, got {segment_length}."),
        );
    }
    let [a, _b] = curve_domain(c);
    let (iv, cum) = cumulative_length_table(c);
    let total = *cum.last().unwrap_or(&0.0);
    let mut out = vec![a];
    let mut k = 0usize;
    let mut step_idx = 1usize;
    loop {
        let target = step_idx as f64 * segment_length;
        if target > total + 1e-12 * total.max(1.0) {
            break;
        }
        out.push(solve_param_at_target(c, &iv, &cum, target.min(total), &mut k));
        step_idx += 1;
    }
    Ok(out)
}

/// Parameter `t` of the point on `c` closest to 3D point `p`.
pub fn curve_closest_param(c: &CurveData, p: Vec3) -> f64 {
    let [a, b] = curve_domain(c);
    let mut best = a;
    let mut best_d = f64::INFINITY;
    for [x, y] in intervals(c, a, b, 16) {
        for t in [x, (x + y) * 0.5, y] {
            let d = distance(curve_point(c, t), p);
            if d < best_d {
                best_d = d;
                best = t;
            }
        }
    }
    // Newton on f(t) = C'(t) · (C(t) - p)
    let mut t = best;
    for _ in 0..20 {
        let d = curve_derivs(c, t, 2);
        let (pt, d1, d2) = (d[0], d[1], d[2]);
        let r = sub(pt, p);
        let f = dot(d1, r);
        let df = dot(d2, r) + dot(d1, d1);
        if df.abs() < 1e-14 {
            break;
        }
        let next = (t - f / df).clamp(a, b);
        if (next - t).abs() < 1e-12 {
            t = next;
            break;
        }
        t = next;
    }
    if distance(curve_point(c, t), p) <= best_d {
        t
    } else {
        best
    }
}

/// Parameters `[u, v]` of the point on `s` closest to 3D point `p`.
pub fn surface_closest_param(s: &SurfaceData, p: Vec3) -> [f64; 2] {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let n = 24usize;
    let mut bu = u0;
    let mut bv = v0;
    let mut best_d = f64::INFINITY;
    for i in 0..=n {
        let u = u0 + ((u1 - u0) * i as f64) / n as f64;
        for j in 0..=n {
            let v = v0 + ((v1 - v0) * j as f64) / n as f64;
            let d = distance(surface_point(s, u, v), p);
            if d < best_d {
                best_d = d;
                bu = u;
                bv = v;
            }
        }
    }
    let mut u = bu;
    let mut v = bv;
    for _ in 0..20 {
        let d = surface_derivs(s, u, v, 2);
        let r = sub(d[0][0], p);
        let su = d[1][0];
        let sv = d[0][1];
        let f = dot(r, su);
        let g = dot(r, sv);
        let a11 = dot(su, su) + dot(r, d[2][0]);
        let a12 = dot(su, sv) + dot(r, d[1][1]);
        let a22 = dot(sv, sv) + dot(r, d[0][2]);
        let det = a11 * a22 - a12 * a12;
        if det.abs() < 1e-16 {
            break;
        }
        let du = (a22 * f - a12 * g) / det;
        let dv = (a11 * g - a12 * f) / det;
        u = (u - du).clamp(u0, u1);
        v = (v - dv).clamp(v0, v1);
        if du.abs() < 1e-12 && dv.abs() < 1e-12 {
            break;
        }
    }
    if distance(surface_point(s, u, v), p) <= best_d {
        [u, v]
    } else {
        [bu, bv]
    }
}

/// True when the curve's start and end points coincide within scale-relative tolerance (`1e-9`).
pub fn is_curve_closed(c: &CurveData) -> bool {
    let mut m = 0.0_f64;
    for &h in &c.cv {
        let p = from_homogeneous(h);
        m = m.max(p[0].abs()).max(p[1].abs()).max(p[2].abs());
    }
    let tol = m.max(1.0) * 1e-9;
    let [a, b] = curve_domain(c);
    distance(curve_point(c, a), curve_point(c, b)) <= tol
}

// ---------------------------------------------------------------- Curvature

/// Differential curvature of a 3D curve at parameter `t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveCurvature {
    pub point: Vec3,
    pub tangent: Vec3,
    pub center: Vec3,
    pub radius: f64,
    pub kappa: Vec3,
}

/// Raw `(point, unit_tangent, curvature_vector)` at `t` (zero vectors where tangent vanishes).
pub fn curve_curvature_raw(c: &CurveData, t: f64) -> (Vec3, Vec3, Vec3) {
    let d = curve_derivs(c, t, 2);
    let (pt, d1, d2) = (d[0], d[1], d[2]);
    let l = length(d1);
    if l < 1e-300 {
        return (pt, [0.0; 3], [0.0; 3]);
    }
    let tan = scale(d1, 1.0 / l);
    let kappa = scale(sub(d2, scale(tan, dot(d2, tan))), 1.0 / (l * l));
    (pt, tan, kappa)
}

/// Curvature of `c` at parameter `t`; returns `None` where the curve is locally straight
/// (`|kappa| < 2^-26`, matching Rhino's `CurveCurvature`).
pub fn curve_curvature(c: &CurveData, t: f64) -> Option<CurveCurvature> {
    let (point, tangent, kappa) = curve_curvature_raw(c, t);
    let k = length(kappa);
    if length(tangent) == 0.0 || k < 1.490_116_119_384_765_6e-8 {
        return None;
    }
    let rv = scale(kappa, 1.0 / (k * k));
    Some(CurveCurvature {
        point,
        tangent,
        center: add(point, rv),
        radius: 1.0 / k,
        kappa,
    })
}

/// Principal curvatures and directions of a surface at `(u, v)` following openNURBS (`ON_EvPrincipalCurvatures`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceCurvature {
    pub point: Vec3,
    pub normal: Vec3,
    /// Principal curvature of largest absolute value (signed: positive bends toward `normal`).
    pub k1: f64,
    pub d1: Vec3,
    pub k2: f64,
    pub d2: Vec3,
    pub gaussian: f64,
    pub mean: f64,
}

/// Principal surface curvatures at `(u, v)` relative to a given unit `normal`.
pub fn surface_curvature_with_normal(
    s: &SurfaceData,
    u: f64,
    v: f64,
    normal: Vec3,
) -> Option<SurfaceCurvature> {
    let d = surface_derivs(s, u, v, 2);
    let pt = d[0][0];
    let su = d[1][0];
    let sv = d[0][1];
    let nrm = normal;
    let l = dot(nrm, d[2][0]);
    let m = dot(nrm, d[1][1]);
    let n = dot(nrm, d[0][2]);
    let e = dot(su, su);
    let f = dot(su, sv);
    let g = dot(sv, sv);
    let jac = e * g - f * f;
    if jac == 0.0 || !jac.is_finite() {
        return None;
    }
    let det = (l * n - m * m) / jac;
    let trace = (g * l - 2.0 * f * m + e * n) / jac;

    let (k1, k2) = {
        let x = trace * trace;
        if x < 4.0 * det - det.abs() * 1e-12 {
            // Numerically an umbilic
            (trace * 0.5, trace * 0.5)
        } else if x == 0.0 {
            let root = (-det).max(0.0).sqrt();
            (root, -root)
        } else {
            let r = ((4.0 * det) / x).min(1.0);
            let mut k1 = 0.5 * trace.abs() * (1.0 + (1.0 - r).sqrt());
            if trace < 0.0 {
                k1 = -k1;
            }
            let mut k2 = det / k1;
            if k2.abs() > k1.abs() {
                k2 = if det < 0.0 { -k1 } else { k1 };
            }
            (k1, k2)
        }
    };

    let mut d1 = if (k1 - k2).abs() > 1e-6 * (k1.abs() + k2.abs()) {
        let a = (g * l - f * m) / jac;
        let b = (g * m - f * n) / jac;
        let c = (e * m - f * l) / jac;
        let dd = (e * n - f * m) / jac;
        let r1: Vec2 = [b, k1 - a];
        let r2: Vec2 = [k1 - dd, c];
        let [xx, yy] = if r1[0].hypot(r1[1]) >= r2[0].hypot(r2[1]) {
            r1
        } else {
            r2
        };
        let cand = add(scale(su, xx), scale(sv, yy));
        if length(cand) < 1e-300 {
            su
        } else {
            cand
        }
    } else {
        su
    };
    d1 = normalize(sub(d1, scale(nrm, dot(d1, nrm))));
    let d2 = cross(nrm, d1);

    Some(SurfaceCurvature {
        point: pt,
        normal: nrm,
        k1,
        d1,
        k2,
        d2,
        gaussian: det,
        mean: trace * 0.5,
    })
}

/// Principal surface curvatures at `(u, v)` using [`safe_normal`].
pub fn surface_curvature(s: &SurfaceData, u: f64, v: f64) -> Option<SurfaceCurvature> {
    let nrm = safe_normal(s, u, v);
    surface_curvature_with_normal(s, u, v, nrm)
}
