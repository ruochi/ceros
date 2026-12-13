//! Knot insertion, refinement, clamping, splitting, degree elevation, and curve compatibility
//! following *The NURBS Book* (Piegl & Tiller), Chapter 5.

use crate::curve::{curve_domain, CurveData};
use crate::errors::{fail_hint, NurbsResult};
use crate::geom2d::Region;
use crate::knots::{
    distinct_knots, is_clamped, merge_knot_vectors, missing_knots, multiplicity, reparam_knots,
    KNOT_TOL,
};
use crate::surface::SurfaceData;
use crate::vec::{Vec2, Vec4};
use crate::xform::{apply_to_homogeneous, Xform};

#[inline]
fn lerp4(a: Vec4, b: Vec4, t: f64) -> Vec4 {
    [
        (1.0 - t) * a[0] + t * b[0],
        (1.0 - t) * a[1] + t * b[1],
        (1.0 - t) * a[2] + t * b[2],
        (1.0 - t) * a[3] + t * b[3],
    ]
}

/// A5.1 — insert knot `u` up to `times` times (limited so multiplicity never exceeds `degree`).
/// The curve shape and parameterization are unchanged.
pub fn insert_curve_knot(c: &CurveData, mut u: f64, times: usize) -> CurveData {
    let p = c.degree;
    let u_vec = &c.knots;
    // Snap to an existing knot so equality tests stay exact.
    for &k in u_vec {
        if (k - u).abs() <= KNOT_TOL {
            u = k;
        }
    }
    let s = multiplicity(u_vec, u);
    if s >= p || times == 0 {
        return c.clone();
    }
    let r = times.min(p - s);

    // k = last index with U[k] <= u
    let mut k_isize: isize = -1;
    for (i, &kv) in u_vec.iter().enumerate() {
        if kv <= u {
            k_isize = i as isize;
        }
    }
    if k_isize >= (u_vec.len() as isize) - 1 {
        k_isize = (u_vec.len() as isize) - 2;
    }
    let k = (k_isize.max(p as isize)) as usize;

    let np = c.cv.len() - 1;
    let mut uq = Vec::with_capacity(u_vec.len() + r);
    uq.extend_from_slice(&u_vec[..=k]);
    for _ in 0..r {
        uq.push(u);
    }
    uq.extend_from_slice(&u_vec[k + 1..]);

    let mut q = vec![[0.0; 4]; np + 1 + r];
    for i in 0..=(k - p) {
        q[i] = c.cv[i];
    }
    for i in (k - s)..=np {
        q[i + r] = c.cv[i];
    }
    let mut rw = vec![[0.0; 4]; p - s + 1];
    for i in 0..=(p - s) {
        rw[i] = c.cv[k - p + i];
    }

    let mut l = 0usize;
    for j in 1..=r {
        l = k - p + j;
        for i in 0..=(p - j - s) {
            let denom = u_vec[i + k + 1] - u_vec[l + i];
            let alpha = if denom.abs() > 0.0 {
                (u - u_vec[l + i]) / denom
            } else {
                0.0
            };
            rw[i] = lerp4(rw[i], rw[i + 1], alpha);
        }
        q[l] = rw[0];
        q[k + r - j - s] = rw[p - j - s];
    }
    if l + 1 < k - s {
        for i in (l + 1)..(k - s) {
            q[i] = rw[i - l];
        }
    }

    CurveData {
        degree: p,
        knots: uq,
        cv: q,
    }
}

/// Alias for [`insert_curve_knot`].
#[inline]
pub fn insert_knot(c: &CurveData, u: f64, times: usize) -> CurveData {
    insert_curve_knot(c, u, times)
}

/// Insert every knot in `values` (may contain repeats).
pub fn refine_curve_knots(c: &CurveData, values: &[f64]) -> CurveData {
    let mut out = c.clone();
    for &v in values {
        out = insert_curve_knot(&out, v, 1);
    }
    out
}

/// Alias for [`refine_curve_knots`].
#[inline]
pub fn refine_knots(c: &CurveData, values: &[f64]) -> CurveData {
    refine_curve_knots(c, values)
}

/// Drop the part of the curve before parameter `a`; the result starts clamped at `a`.
fn trim_start(c: &CurveData, a: f64) -> CurveData {
    let p = c.degree;
    let out = insert_curve_knot(c, a, p);
    let mut l = p;
    for (i, &k) in out.knots.iter().enumerate() {
        if (k - a).abs() <= KNOT_TOL {
            l = i;
        }
    }
    let first = l - p;
    let mut knots = Vec::with_capacity(out.knots.len() - first);
    knots.push(out.knots[l]);
    knots.extend_from_slice(&out.knots[first + 1..]);
    CurveData {
        degree: p,
        knots,
        cv: out.cv[first..].to_vec(),
    }
}

/// Drop the part of the curve after parameter `b`; the result ends clamped at `b`.
fn trim_end(c: &CurveData, b: f64) -> CurveData {
    let p = c.degree;
    let out = insert_curve_knot(c, b, p);
    let mut f = out.cv.len();
    for (i, &k) in out.knots.iter().enumerate() {
        if (k - b).abs() <= KNOT_TOL {
            f = i;
            break;
        }
    }
    let last = f - 1;
    let mut knots = Vec::with_capacity(f + p + 1);
    knots.extend_from_slice(&out.knots[..f + p]);
    knots.push(out.knots[f]);
    CurveData {
        degree: p,
        knots,
        cv: out.cv[..=last].to_vec(),
    }
}

/// Make the knot vector clamped at both ends without changing the curve on its domain.
pub fn clamp_curve(c: &CurveData) -> CurveData {
    let p = c.degree;
    if is_clamped(&c.knots, p) {
        return c.clone();
    }
    let start = trim_start(c, c.knots[p]);
    let end_knot = start.knots[start.cv.len()];
    trim_end(&start, end_knot)
}

/// Exact clamped sub-curve on `[t0, t1]` (`t0 < t1`, inside the domain).
pub fn sub_curve(c: &CurveData, t0: f64, t1: f64) -> CurveData {
    let clamped = clamp_curve(c);
    let started = trim_start(&clamped, t0);
    trim_end(&started, t1)
}

/// Validated curve trim to `[t0, t1]` (clamped to the curve's domain).
pub fn trim_curve(c: &CurveData, t0: f64, t1: f64) -> NurbsResult<CurveData> {
    let [d0, d1] = curve_domain(c);
    let a = t0.max(d0);
    let b = t1.min(d1);
    if !(b - a > 1e-12 * (d1 - d0).max(1.0)) {
        return fail_hint(
            "BAD_INTERVAL",
            format!("trim_curve: interval [{t0}, {t1}] leaves nothing of the domain [{d0}, {d1}]."),
            "Pass [t0, t1] with t0 < t1 inside the curve domain.",
        );
    }
    Ok(sub_curve(c, a, b))
}

/// Split `c` at interior parameter `t` into two exact clamped curves `(left, right)`.
pub fn split_curve(c: &CurveData, t: f64) -> NurbsResult<(CurveData, CurveData)> {
    let [d0, d1] = curve_domain(c);
    let tol = 1e-12 * (d1 - d0).max(1.0);
    if !(t > d0 + tol && t < d1 - tol) {
        return fail_hint(
            "BAD_PARAMETER",
            format!("split_curve: parameter {t} must lie strictly inside domain ({d0}, {d1})."),
            "Choose a parameter strictly between the curve start and end.",
        );
    }
    let clamped = clamp_curve(c);
    Ok((sub_curve(&clamped, d0, t), sub_curve(&clamped, t, d1)))
}

/// Split `c` at multiple parameters (values outside `(d0, d1)` are ignored).
pub fn split_curve_many(c: &CurveData, params: &[f64]) -> Vec<CurveData> {
    let [d0, d1] = curve_domain(c);
    let tol = 1e-12 * (d1 - d0).max(1.0);
    let mut cuts: Vec<f64> = params
        .iter()
        .copied()
        .filter(|&t| t > d0 + tol && t < d1 - tol)
        .collect();
    cuts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut ts = vec![d0];
    for t in cuts {
        if t - *ts.last().unwrap() > tol {
            ts.push(t);
        }
    }
    ts.push(d1);
    if ts.len() == 2 {
        return vec![clamp_curve(c)];
    }
    let clamped = clamp_curve(c);
    ts.windows(2).map(|w| sub_curve(&clamped, w[0], w[1])).collect()
}

/// Reverse curve direction while preserving its knot domain `[a, b]`.
pub fn reverse_curve(c: &CurveData) -> CurveData {
    let a = c.knots[0];
    let b = *c.knots.last().unwrap_or(&a);
    let mut knots: Vec<f64> = c.knots.iter().map(|&k| a + b - k).collect();
    knots.reverse();
    let mut cv = c.cv.clone();
    cv.reverse();
    CurveData {
        degree: c.degree,
        knots,
        cv,
    }
}

/// Apply a 4×4 transform `m` to every homogeneous control point of `c`.
pub fn transform_curve(c: &CurveData, m: &Xform) -> CurveData {
    CurveData {
        degree: c.degree,
        knots: c.knots.clone(),
        cv: c.cv.iter().map(|&h| apply_to_homogeneous(m, h)).collect(),
    }
}

/// Raise a Bezier segment (`p + 1` homogeneous points) by one degree.
fn elevate_bezier(pts: &[Vec4]) -> Vec<Vec4> {
    let p = pts.len() - 1;
    let mut q = Vec::with_capacity(p + 2);
    q.push(pts[0]);
    for i in 1..=p {
        q.push(lerp4(pts[i], pts[i - 1], i as f64 / (p + 1) as f64));
    }
    q.push(pts[p]);
    q
}

/// Raise curve degree by `add_degree` via exact Bezier decomposition.
pub fn elevate_curve_degree(c: &CurveData, add_degree: usize) -> CurveData {
    if add_degree == 0 {
        return c.clone();
    }
    let clamped = clamp_curve(c);
    let p = clamped.degree;
    let u_vec = &clamped.knots;
    let a = u_vec[0];
    let b = u_vec[u_vec.len() - 1];
    let interior: Vec<f64> = distinct_knots(u_vec)
        .into_iter()
        .filter(|&k| k > a + KNOT_TOL && k < b - KNOT_TOL)
        .collect();

    let mut dec = clamped;
    for &k in &interior {
        dec = insert_curve_knot(&dec, k, p);
    }

    let mut segments: Vec<Vec<Vec4>> = Vec::with_capacity(interior.len() + 1);
    for s in 0..=interior.len() {
        let mut seg = dec.cv[s * p..s * p + p + 1].to_vec();
        for _ in 0..add_degree {
            seg = elevate_bezier(&seg);
        }
        segments.push(seg);
    }

    let q = p + add_degree;
    let mut cv = segments[0].clone();
    for seg in segments.iter().skip(1) {
        cv.extend_from_slice(&seg[1..]);
    }
    let mut knots = vec![a; q + 1];
    for &k in &interior {
        for _ in 0..q {
            knots.push(k);
        }
    }
    for _ in 0..=q {
        knots.push(b);
    }
    CurveData {
        degree: q,
        knots,
        cv,
    }
}

/// Alias for [`elevate_curve_degree`].
#[inline]
pub fn elevate_degree(c: &CurveData, add_degree: usize) -> CurveData {
    elevate_curve_degree(c, add_degree)
}

/// Bring curves to a common degree and knot vector on `[0, 1]` so their control points correspond 1:1.
pub fn make_curves_compatible(curves: &[CurveData]) -> Vec<CurveData> {
    if curves.is_empty() {
        return Vec::new();
    }
    let max_deg = curves.iter().map(|c| c.degree).max().unwrap_or(1);
    let elevated: Vec<CurveData> = curves
        .iter()
        .map(|c| {
            let clamped = clamp_curve(c);
            let e = elevate_curve_degree(&clamped, max_deg - clamped.degree);
            CurveData {
                degree: e.degree,
                knots: reparam_knots(&e.knots, 0.0, 1.0),
                cv: e.cv,
            }
        })
        .collect();
    let knot_vecs: Vec<Vec<f64>> = elevated.iter().map(|c| c.knots.clone()).collect();
    let merged = merge_knot_vectors(&knot_vecs);
    elevated
        .into_iter()
        .map(|c| {
            let miss = missing_knots(&c.knots, &merged);
            let r = refine_curve_knots(&c, &miss);
            CurveData {
                degree: r.degree,
                knots: merged.clone(),
                cv: r.cv,
            }
        })
        .collect()
}

/// Alias for [`make_curves_compatible`].
#[inline]
pub fn make_compatible(curves: &[CurveData]) -> Vec<CurveData> {
    make_curves_compatible(curves)
}

/// Apply a curve operation to every `u`-direction column of a surface (one curve per `v` index).
pub fn surface_op_u<F: Fn(&CurveData) -> CurveData>(s: &SurfaceData, op: F) -> SurfaceData {
    let cols = s.cv[0].len();
    let mut curves = Vec::with_capacity(cols);
    for j in 0..cols {
        let col_cv: Vec<Vec4> = s.cv.iter().map(|row| row[j]).collect();
        let col_curve = CurveData {
            degree: s.degree_u,
            knots: s.knots_u.clone(),
            cv: col_cv,
        };
        curves.push(op(&col_curve));
    }
    let rows = curves[0].cv.len();
    let mut cv = Vec::with_capacity(rows);
    for i in 0..rows {
        cv.push(curves.iter().map(|c| c.cv[i]).collect());
    }
    SurfaceData {
        degree_u: curves[0].degree,
        degree_v: s.degree_v,
        knots_u: curves[0].knots.clone(),
        knots_v: s.knots_v.clone(),
        cv,
    }
}

/// Apply a curve operation to every `v`-direction row of a surface.
pub fn surface_op_v<F: Fn(&CurveData) -> CurveData>(s: &SurfaceData, op: F) -> SurfaceData {
    let curves: Vec<CurveData> = s
        .cv
        .iter()
        .map(|row| {
            let row_curve = CurveData {
                degree: s.degree_v,
                knots: s.knots_v.clone(),
                cv: row.clone(),
            };
            op(&row_curve)
        })
        .collect();
    SurfaceData {
        degree_u: s.degree_u,
        degree_v: curves[0].degree,
        knots_u: s.knots_u.clone(),
        knots_v: curves[0].knots.clone(),
        cv: curves.into_iter().map(|c| c.cv).collect(),
    }
}

/// Insert knot `u` in the `u` direction of `s` up to `times` times.
pub fn insert_surface_knot_u(s: &SurfaceData, u: f64, times: usize) -> SurfaceData {
    surface_op_u(s, |c| insert_curve_knot(c, u, times))
}

/// Insert knot `v` in the `v` direction of `s` up to `times` times.
pub fn insert_surface_knot_v(s: &SurfaceData, v: f64, times: usize) -> SurfaceData {
    surface_op_v(s, |c| insert_curve_knot(c, v, times))
}

/// Refine knots in the `u` direction of `s`.
pub fn refine_surface_knots_u(s: &SurfaceData, values: &[f64]) -> SurfaceData {
    surface_op_u(s, |c| refine_curve_knots(c, values))
}

/// Refine knots in the `v` direction of `s`.
pub fn refine_surface_knots_v(s: &SurfaceData, values: &[f64]) -> SurfaceData {
    surface_op_v(s, |c| refine_curve_knots(c, values))
}

/// Clamp a surface's knot vectors in both `u` and `v`.
pub fn clamp_surface(s: &SurfaceData) -> SurfaceData {
    let mut out = s.clone();
    if !is_clamped(&out.knots_u, out.degree_u) {
        out = surface_op_u(&out, clamp_curve);
    }
    if !is_clamped(&out.knots_v, out.degree_v) {
        out = surface_op_v(&out, clamp_curve);
    }
    out
}

/// Elevate degree of `s` in the `u` direction by `add_degree`.
pub fn elevate_surface_degree_u(s: &SurfaceData, add_degree: usize) -> SurfaceData {
    if add_degree == 0 {
        return s.clone();
    }
    surface_op_u(s, |c| elevate_curve_degree(c, add_degree))
}

/// Elevate degree of `s` in the `v` direction by `add_degree`.
pub fn elevate_surface_degree_v(s: &SurfaceData, add_degree: usize) -> SurfaceData {
    if add_degree == 0 {
        return s.clone();
    }
    surface_op_v(s, |c| elevate_curve_degree(c, add_degree))
}

/// Extract exact clamped sub-patch on `[u0, u1] × [v0, v1]`.
pub fn sub_surface(s: &SurfaceData, u0: f64, u1: f64, v0: f64, v1: f64) -> SurfaceData {
    let su = surface_op_u(s, |c| sub_curve(c, u0, u1));
    surface_op_v(&su, |c| sub_curve(c, v0, v1))
}

/// Reverse a surface's normal by reversing its `v` direction.
pub fn flip_surface(s: &SurfaceData) -> SurfaceData {
    let a = s.knots_v[0];
    let b = *s.knots_v.last().unwrap_or(&a);
    let mut knots_v: Vec<f64> = s.knots_v.iter().map(|&k| a + b - k).collect();
    knots_v.reverse();
    let cv: Vec<Vec<Vec4>> = s
        .cv
        .iter()
        .map(|row| {
            let mut r = row.clone();
            r.reverse();
            r
        })
        .collect();
    SurfaceData {
        degree_u: s.degree_u,
        degree_v: s.degree_v,
        knots_u: s.knots_u.clone(),
        knots_v,
        cv,
    }
}

/// Map a trim region along with [`flip_surface`] so `outer` remains CCW and `holes` remain CW.
pub fn flip_region_v(s: &SurfaceData, r: &Region) -> Region {
    let a = s.knots_v[0];
    let b = *s.knots_v.last().unwrap_or(&a);
    let map_pt = |p: Vec2| -> Vec2 { [p[0], a + b - p[1]] };
    let mut outer: Vec<Vec2> = r.outer.iter().map(|&p| map_pt(p)).collect();
    outer.reverse();
    let holes: Vec<Vec<Vec2>> = r
        .holes
        .iter()
        .map(|h| {
            let mut mapped: Vec<Vec2> = h.iter().map(|&p| map_pt(p)).collect();
            mapped.reverse();
            mapped
        })
        .collect();
    Region { outer, holes }
}

/// Apply a 4×4 transform `m` to every homogeneous control point of `s`.
pub fn transform_surface(s: &SurfaceData, m: &Xform) -> SurfaceData {
    SurfaceData {
        degree_u: s.degree_u,
        degree_v: s.degree_v,
        knots_u: s.knots_u.clone(),
        knots_v: s.knots_v.clone(),
        cv: s
            .cv
            .iter()
            .map(|row| row.iter().map(|&h| apply_to_homogeneous(m, h)).collect())
            .collect(),
    }
}

/// Split a curve at interior geometric `C0` kinks (`multiplicity >= degree` where left/right
/// unit tangents differ by more than ~1.8°), preserving smooth `G1` double knots such as rational arcs.
pub fn split_curve_at_creases(c: &CurveData) -> Vec<CurveData> {
    use crate::curve::{curve_derivs, curve_domain};
    use crate::knots::distinct_knots;
    use crate::vec::{dot, length, normalize};

    let cl = clamp_curve(c);
    let [d0, d1] = curve_domain(&cl);
    let ks: Vec<f64> = distinct_knots(&cl.knots)
        .into_iter()
        .filter(|&k| k >= d0 && k <= d1)
        .collect();
    if ks.len() <= 2 {
        return vec![cl];
    }

    let mut cuts = Vec::new();
    for idx in 1..(ks.len() - 1) {
        let k = ks[idx];
        if multiplicity(&cl.knots, k) < cl.degree {
            continue;
        }
        let eps_l = (k - ks[idx - 1]) * 1e-5;
        let eps_r = (ks[idx + 1] - k) * 1e-5;
        let dl = curve_derivs(&cl, k - eps_l, 1)[1];
        let dr = curve_derivs(&cl, k + eps_r, 1)[1];
        if length(dl) > 1e-12 && length(dr) > 1e-12 {
            let tl = normalize(dl);
            let tr = normalize(dr);
            if dot(tl, tr) < 0.9995 {
                cuts.push(k);
            }
        }
    }

    if cuts.is_empty() {
        return vec![cl];
    }
    split_curve_many(&cl, &cuts)
}

/// Split a surface along interior geometric `C0` crease iso-lines (`multiplicity >= degree` where
/// left/right surface normals differ by more than ~1.8°), matching Rhino's `CreaseSplitting` while
/// keeping smooth `G1` rational circles/cylinders/spheres intact as single surfaces.
pub fn split_surface_at_creases(s: &SurfaceData) -> Vec<SurfaceData> {
    use crate::knots::distinct_knots;
    use crate::surface::{surface_domain_u, surface_domain_v, surface_normal_raw};
    use crate::vec::{dot, length};

    let cl = clamp_surface(s);
    let [u0, u1] = surface_domain_u(&cl);
    let [v0, v1] = surface_domain_v(&cl);

    let ks_u: Vec<f64> = distinct_knots(&cl.knots_u)
        .into_iter()
        .filter(|&k| k >= u0 && k <= u1)
        .collect();
    let ks_v: Vec<f64> = distinct_knots(&cl.knots_v)
        .into_iter()
        .filter(|&k| k >= v0 && k <= v1)
        .collect();

    let mut u_breaks = vec![u0];
    for idx in 1..ks_u.len().saturating_sub(1) {
        let k = ks_u[idx];
        if multiplicity(&cl.knots_u, k) < cl.degree_u {
            continue;
        }
        let eps_l = (k - ks_u[idx - 1]) * 1e-5;
        let eps_r = (ks_u[idx + 1] - k) * 1e-5;
        let creased = [0.2, 0.5, 0.8].into_iter().any(|f| {
            let v = v0 + (v1 - v0) * f;
            let nl = surface_normal_raw(&cl, k - eps_l, v);
            let nr = surface_normal_raw(&cl, k + eps_r, v);
            length(nl) > 0.5 && length(nr) > 0.5 && dot(nl, nr) < 0.9995
        });
        if creased {
            u_breaks.push(k);
        }
    }
    u_breaks.push(u1);

    let mut v_breaks = vec![v0];
    for idx in 1..ks_v.len().saturating_sub(1) {
        let k = ks_v[idx];
        if multiplicity(&cl.knots_v, k) < cl.degree_v {
            continue;
        }
        let eps_l = (k - ks_v[idx - 1]) * 1e-5;
        let eps_r = (ks_v[idx + 1] - k) * 1e-5;
        let creased = [0.2, 0.5, 0.8].into_iter().any(|f| {
            let u = u0 + (u1 - u0) * f;
            let nl = surface_normal_raw(&cl, u, k - eps_l);
            let nr = surface_normal_raw(&cl, u, k + eps_r);
            length(nl) > 0.5 && length(nr) > 0.5 && dot(nl, nr) < 0.9995
        });
        if creased {
            v_breaks.push(k);
        }
    }
    v_breaks.push(v1);

    if u_breaks.len() == 2 && v_breaks.len() == 2 {
        return vec![cl];
    }

    let mut pieces = Vec::with_capacity((u_breaks.len() - 1) * (v_breaks.len() - 1));
    for uw in u_breaks.windows(2) {
        for vw in v_breaks.windows(2) {
            pieces.push(sub_surface(&cl, uw[0], uw[1], vw[0], vw[1]));
        }
    }
    pieces
}
