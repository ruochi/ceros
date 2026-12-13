//! Coplanar 2D curve fillets (`fillet_curves`, `curve_fillet_points`) and constant-radius
//! rolling-ball surface fillets (`fillet_surfaces`).

use std::f64::consts::PI;

use crate::arc::make_arc;
use crate::construct::{loft, LoftOptions};
use crate::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use crate::errors::{fail, fail_hint, NurbsResult};
use crate::intersect::{intersect_param_surfaces, nurbs_param};
use crate::knot_ops::flip_surface;
use crate::measure::{curve_closest_param, curve_length_sub, surface_closest_param};
use crate::mesh_types::TessellateOptions;
use crate::surface::{surface_domain_u, surface_domain_v, surface_point, SurfaceData};
use crate::tessellate::{curve_params, safe_normal};
use crate::vec::{add, cross, dot, length, normalize, scale, sub, to_homogeneous, Vec2, Vec3, Vec4};

// ---------------------------------------------------------------- Coplanar Curve Fillets

/// Find a common plane `(origin, unit_normal)` containing all `curves` within `tol`,
/// or `None` when the curves are collinear or non-coplanar.
pub fn common_plane(curves: &[&CurveData], tol: f64) -> Option<(Vec3, Vec3)> {
    let opts = TessellateOptions {
        tolerance: Some(tol),
        max_divisions: None,
    };
    let pts: Vec<Vec3> = curves
        .iter()
        .flat_map(|c| {
            let ts = curve_params(c, opts);
            ts.into_iter().map(move |t| curve_point(c, t))
        })
        .collect();
    if pts.is_empty() {
        return None;
    }
    let o = pts[0];
    let mut a = o;
    for &p in &pts {
        if length(sub(p, o)) > length(sub(a, o)) {
            a = p;
        }
    }
    let d = normalize(sub(a, o));
    if length(d) < 0.5 {
        return None;
    }
    let mut best = 0.0;
    let mut normal_opt: Option<Vec3> = None;
    for &p in &pts {
        let n = cross(d, sub(p, o));
        let l = length(n);
        if l > best {
            best = l;
            normal_opt = Some(scale(n, 1.0 / l));
        }
    }
    let normal = normal_opt?;
    if best < tol {
        return None;
    }
    for &p in &pts {
        if dot(sub(p, o), normal).abs() > tol {
            return None;
        }
    }
    Some((o, normal))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveFillet {
    pub t0: f64,
    pub t1: f64,
    pub p0: Vec3,
    pub p1: Vec3,
    pub center: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilletFrame {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub sweep: f64,
}

/// Complete geometric result of [`curve_fillet_points`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveFilletInfo {
    pub p0: Vec3,
    pub p1: Vec3,
    pub center: Vec3,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub z_axis: Vec3,
    pub t0: f64,
    pub t1: f64,
    pub sweep: f64,
}

struct OffsetEval {
    p: Vec3,
    q: Vec3,
    dq: Vec3,
}

fn offset_eval(c: &CurveData, normal: Vec3, r: f64, t: f64) -> OffsetEval {
    let d = curve_derivs(c, t, 2);
    let (p, d1, d2) = (d[0], d[1], d[2]);
    let mut s = length(d1);
    if s == 0.0 {
        s = 1e-300;
    }
    let tan = scale(d1, 1.0 / s);
    let d_tan = scale(sub(d2, scale(tan, dot(tan, d2))), 1.0 / s);
    OffsetEval {
        p,
        q: add(p, scale(cross(normal, tan), r)),
        dq: add(d1, scale(cross(normal, d_tan), r)),
    }
}

fn dense_params(c: &CurveData, tol: f64, step: f64) -> Vec<f64> {
    let ts = curve_params(
        c,
        TessellateOptions {
            tolerance: Some(tol),
            max_divisions: None,
        },
    );
    let mut out = vec![ts[0]];
    for w in ts.windows(2) {
        let chord = length(sub(curve_point(c, w[1]), curve_point(c, w[0])));
        let k = ((chord / step).ceil() as usize).max(1);
        for j in 1..=k {
            out.push(w[0] + ((w[1] - w[0]) * j as f64) / k as f64);
        }
    }
    out
}

fn seg_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Option<[f64; 2]> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let den = r[0] * s[1] - r[1] * s[0];
    if den.abs() < 1e-300 {
        return None;
    }
    let w = [c[0] - a[0], c[1] - a[1]];
    let u = (w[0] * s[1] - w[1] * s[0]) / den;
    let v = (w[0] * r[1] - w[1] * r[0]) / den;
    if (0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v) {
        Some([u, v])
    } else {
        None
    }
}

/// All circles of radius `r` in the plane with normal `normal` tangent to both `c0` and `c1`.
pub fn curve_fillets(
    c0: &CurveData,
    c1: &CurveData,
    r: f64,
    normal: Vec3,
    tol: f64,
) -> Vec<CurveFillet> {
    let x_axis = normalize(if normal[0].abs() < 0.9 {
        cross(normal, [1.0, 0.0, 0.0])
    } else {
        cross(normal, [0.0, 1.0, 0.0])
    });
    let y_axis = cross(normal, x_axis);
    let to2 = |p: Vec3| -> Vec2 { [dot(p, x_axis), dot(p, y_axis)] };

    let [a0, b0] = curve_domain(c0);
    let [a1, b1] = curve_domain(c1);
    let step = (r * 0.25).max(tol);
    let ts0 = dense_params(c0, tol, step);
    let ts1 = dense_params(c1, tol, step);
    let mut out: Vec<CurveFillet> = Vec::new();

    for s0 in [1.0, -1.0] {
        for s1 in [1.0, -1.0] {
            let q0: Vec<Vec2> = ts0
                .iter()
                .map(|&t| to2(offset_eval(c0, normal, s0 * r, t).q))
                .collect();
            let q1: Vec<Vec2> = ts1
                .iter()
                .map(|&t| to2(offset_eval(c1, normal, s1 * r, t).q))
                .collect();

            for i in 0..q0.len().saturating_sub(1) {
                for j in 0..q1.len().saturating_sub(1) {
                    let Some(hit) = seg_cross(q0[i], q0[i + 1], q1[j], q1[j + 1]) else {
                        continue;
                    };
                    let mut t0 = ts0[i] + (ts0[i + 1] - ts0[i]) * hit[0];
                    let mut t1 = ts1[j] + (ts1[j + 1] - ts1[j]) * hit[1];
                    let mut ok = false;
                    for _ in 0..40 {
                        let e0 = offset_eval(c0, normal, s0 * r, t0);
                        let e1 = offset_eval(c1, normal, s1 * r, t1);
                        let f = sub(e0.q, e1.q);
                        if length(f) < tol * 1e-3 {
                            ok = true;
                            break;
                        }
                        let [f0, f1] = to2(f);
                        let [j00, j10] = to2(e0.dq);
                        let [j01, j11] = to2(scale(e1.dq, -1.0));
                        let det = j00 * j11 - j01 * j10;
                        if det.abs() < 1e-300 {
                            break;
                        }
                        t0 = (t0 - (f0 * j11 - j01 * f1) / det).clamp(a0, b0);
                        t1 = (t1 - (j00 * f1 - f0 * j10) / det).clamp(a1, b1);
                    }
                    if !ok {
                        continue;
                    }
                    let e0 = offset_eval(c0, normal, s0 * r, t0);
                    let p1 = curve_point(c1, t1);
                    let cand = CurveFillet {
                        t0,
                        t1,
                        p0: e0.p,
                        p1,
                        center: e0.q,
                    };
                    if !out.iter().any(|g| {
                        length(sub(g.center, cand.center)) < tol
                            && length(sub(g.p0, cand.p0)) < tol
                    }) {
                        out.push(cand);
                    }
                }
            }
        }
    }
    out
}

/// Pick the fillet from `fillets` closest to `(base0, base1)` by arc length along each curve.
pub fn nearest_fillet(
    c0: &CurveData,
    c1: &CurveData,
    fillets: &[CurveFillet],
    base0: f64,
    base1: f64,
) -> Option<CurveFillet> {
    let mut best: Option<CurveFillet> = None;
    let mut best_d = f64::INFINITY;
    for &f in fillets {
        let d = curve_length_sub(c0, base0, f.t0) + curve_length_sub(c1, base1, f.t1);
        if d < best_d {
            best_d = d;
            best = Some(f);
        }
    }
    best
}

/// Local orthonormal frame of fillet arc `f` (`x` toward `p0`, CCW sweep in `(0, π]`).
pub fn fillet_frame(f: &CurveFillet, normal: Vec3) -> FilletFrame {
    let x = normalize(sub(f.p0, f.center));
    let e = sub(f.p1, f.center);
    let c = cross(x, e);
    let z = if length(c) > 1e-12 * length(e) {
        normalize(c)
    } else {
        normal
    };
    let y = cross(z, x);
    let mut sweep = dot(e, y).atan2(dot(e, x));
    if sweep <= 0.0 {
        sweep = PI;
    }
    FilletFrame { x, y, z, sweep }
}

/// Compute contact points, center, frame axes, parameters, and sweep angle for a circular fillet
/// of `radius` between two coplanar curves `c0` and `c1`.
pub fn curve_fillet_points(
    c0: &CurveData,
    c1: &CurveData,
    radius: f64,
    base_point0: Option<Vec3>,
    base_point1: Option<Vec3>,
    tol: f64,
) -> NurbsResult<CurveFilletInfo> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("curve_fillet_points: radius must be > 0, got {radius}."));
    }
    let Some((_, normal)) = common_plane(&[c0, c1], tol) else {
        return fail_hint(
            "NOT_PLANAR",
            "curve_fillet_points: the two curves do not lie in one plane.",
            "Fillet curves must be coplanar and not collinear.",
        );
    };
    let t0 = base_point0.map_or_else(|| curve_domain(c0)[0], |p| curve_closest_param(c0, p));
    let t1 = base_point1.map_or_else(|| curve_domain(c1)[0], |p| curve_closest_param(c1, p));
    let candidates = curve_fillets(c0, c1, radius, normal, tol);
    let Some(f) = nearest_fillet(c0, c1, &candidates, t0, t1) else {
        return fail_hint(
            "NO_FILLET",
            format!("curve_fillet_points: no arc of radius {radius} touches both curves."),
            "Try a smaller radius, or check that the curves come close enough.",
        );
    };
    let frame = fillet_frame(&f, normal);
    Ok(CurveFilletInfo {
        p0: f.p0,
        p1: f.p1,
        center: f.center,
        x_axis: frame.x,
        y_axis: frame.y,
        z_axis: frame.z,
        t0: f.t0,
        t1: f.t1,
        sweep: frame.sweep,
    })
}

/// Construct the exact rational circular fillet arc of `radius` tangent to two coplanar curves `c0` and `c1`.
pub fn fillet_curves(
    c0: &CurveData,
    c1: &CurveData,
    radius: f64,
    base_point0: Option<Vec3>,
    base_point1: Option<Vec3>,
    tol: f64,
) -> NurbsResult<CurveData> {
    let info = curve_fillet_points(c0, c1, radius, base_point0, base_point1, tol)?;
    Ok(make_arc(
        info.center,
        info.x_axis,
        info.y_axis,
        radius,
        radius,
        0.0,
        info.sweep,
    ))
}

// ---------------------------------------------------------------- Rolling-Ball Surface Fillets

/// Traced rolling-ball spine between two surfaces.
#[derive(Debug, Clone, PartialEq)]
pub struct FilletSpine {
    pub centers: Vec<Vec3>,
    pub on_a: Vec<Vec3>,
    pub on_b: Vec<Vec3>,
    pub uv_a: Vec<Vec2>,
    pub uv_b: Vec<Vec2>,
    pub closed: bool,
}

/// Trace all rolling-ball center spines of radius `r` between `a` (offset by `side_a * r`)
/// and `b` (offset by `side_b * r`).
pub fn rolling_ball_spines(
    a: &SurfaceData,
    b: &SurfaceData,
    r: f64,
    side_a: f64,
    side_b: f64,
    tol: f64,
) -> NurbsResult<Vec<FilletSpine>> {
    let branches = intersect_param_surfaces(&nurbs_param(a, side_a * r), &nurbs_param(b, side_b * r), tol)?;
    Ok(branches
        .into_iter()
        .filter(|br| br.points.len() >= 2)
        .map(|br| FilletSpine {
            centers: br.points,
            on_a: br.uv_a.iter().map(|&[u, v]| surface_point(a, u, v)).collect(),
            on_b: br.uv_b.iter().map(|&[u, v]| surface_point(b, u, v)).collect(),
            uv_a: br.uv_a,
            uv_b: br.uv_b,
            closed: br.closed,
        })
        .collect())
}

fn arc_section(c: Vec3, a: Vec3, b: Vec3, segs: usize) -> CurveData {
    let r = length(sub(a, c));
    let x = normalize(sub(a, c));
    let e = sub(b, c);
    let ey = sub(e, scale(x, dot(e, x)));
    let y = if length(ey) > 1e-12 * r {
        normalize(ey)
    } else {
        [0.0; 3]
    };
    let sweep = dot(e, y).atan2(dot(e, x));
    let d = sweep / segs as f64;
    let w = (d * 0.5).cos();
    let at = |ang: f64, k: f64| -> Vec3 {
        let (s, cs) = ang.sin_cos();
        add(c, add(scale(x, cs * r * k), scale(y, s * r * k)))
    };

    let mut cv: Vec<Vec4> = Vec::with_capacity(2 * segs + 1);
    cv.push(to_homogeneous(at(0.0, 1.0), 1.0));
    let mut knots = vec![0.0, 0.0, 0.0];
    for i in 0..segs {
        cv.push(to_homogeneous(at((i as f64 + 0.5) * d, 1.0 / w), w));
        cv.push(to_homogeneous(at((i + 1) as f64 * d, 1.0), 1.0));
        if i + 1 < segs {
            let kv = (i + 1) as f64 / segs as f64;
            knots.push(kv);
            knots.push(kv);
        }
    }
    knots.extend_from_slice(&[1.0, 1.0, 1.0]);
    CurveData {
        degree: 2,
        knots,
        cv,
    }
}

fn evenly(pts: &[Vec3], count: usize) -> Vec<usize> {
    let mut acc = Vec::with_capacity(pts.len());
    acc.push(0.0);
    for i in 1..pts.len() {
        acc.push(acc[i - 1] + length(sub(pts[i], pts[i - 1])));
    }
    let total = *acc.last().unwrap_or(&0.0);
    let mut out: Vec<usize> = Vec::with_capacity(count + 1);
    let mut j = 0usize;
    let denom = count.saturating_sub(1).max(1) as f64;
    for k in 0..count {
        let target = (total * k as f64) / denom;
        while j + 1 < acc.len() && acc[j + 1] <= target {
            j += 1;
        }
        let pick = if j + 1 < acc.len() && acc[j + 1] - target < target - acc[j] {
            j + 1
        } else {
            j
        };
        if out.last().copied() != Some(pick) {
            out.push(pick);
        }
    }
    if out.last().copied() != Some(pts.len() - 1) {
        out.push(pts.len() - 1);
    }
    out
}

fn mid_arc(c: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let r = length(sub(a, c));
    let m = add(normalize(sub(a, c)), normalize(sub(b, c)));
    add(c, scale(normalize(m), r))
}

/// Loft a rolling-ball fillet surface along `sp`, adaptively refining cross-section count until
/// mid-span arcs lie within `tol`.
pub fn fillet_surface_from_spine(sp: &FilletSpine, tol: f64) -> NurbsResult<SurfaceData> {
    let n0 = if sp.closed {
        sp.centers.len() - 1
    } else {
        sp.centers.len()
    };
    let c_pts = &sp.centers[..n0];
    let pa = &sp.on_a[..n0];
    let pb = &sp.on_b[..n0];

    let max_sweep = c_pts
        .iter()
        .enumerate()
        .map(|(i, &c)| {
            let a = sub(pa[i], c);
            let b = sub(pb[i], c);
            let denom = (length(a) * length(b)).max(1e-30);
            (dot(a, b) / denom).clamp(-1.0, 1.0).acos()
        })
        .fold(0.0_f64, f64::max);
    let segs = if max_sweep > PI * 0.5 + 1e-9 { 2 } else { 1 };
    let r = length(sub(pa[0], c_pts[0])).max(tol);

    let mut spine_len = 0.0;
    for w in c_pts.windows(2) {
        spine_len += length(sub(w[1], w[0]));
    }
    if sp.closed && !c_pts.is_empty() {
        spine_len += length(sub(c_pts[0], *c_pts.last().unwrap()));
    }
    let mut loop_pts = c_pts.to_vec();
    if sp.closed {
        loop_pts.push(c_pts[0]);
    }

    let min_sections = if sp.closed { 6 } else { 4 };
    let mut count = c_pts
        .len()
        .min(min_sections.max((spine_len / r).ceil() as usize + 1));

    loop {
        let mut idx = evenly(&loop_pts, count);
        if sp.closed {
            idx.retain(|&i| i < c_pts.len());
        }
        let sections: Vec<CurveData> = idx
            .iter()
            .map(|&i| arc_section(c_pts[i], pa[i], pb[i], segs))
            .collect();
        let s = loft(
            &sections,
            LoftOptions {
                closed: sp.closed,
                ..LoftOptions::default()
            },
        )?;
        if count >= c_pts.len() {
            return Ok(s);
        }
        let mut worst = 0.0_f64;
        let mut ends = idx.clone();
        if sp.closed {
            ends.push(c_pts.len());
        }
        for w in ends.windows(2) {
            if worst > tol {
                break;
            }
            let m = ((w[0] + w[1]) / 2) % c_pts.len();
            if m == w[0] {
                continue;
            }
            let mid = mid_arc(c_pts[m], pa[m], pb[m]);
            let [u, v] = surface_closest_param(&s, mid);
            worst = worst.max(length(sub(surface_point(&s, u, v), mid)));
        }
        if worst <= tol {
            return Ok(s);
        }
        count = c_pts.len().min(count * 2);
    }
}

/// Shortest Euclidean distance from `p` to polyline `pts`.
pub fn dist_to_points(p: Vec3, pts: &[Vec3]) -> f64 {
    let mut d = f64::INFINITY;
    for i in 0..pts.len() {
        let a = pts[i];
        if i + 1 < pts.len() {
            let ab = sub(pts[i + 1], a);
            let l2 = dot(ab, ab);
            let t = if l2 > 0.0 {
                (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            d = d.min(length(sub(p, add(a, scale(ab, t)))));
        } else {
            d = d.min(length(sub(p, a)));
        }
    }
    d
}

/// Constant-radius rolling-ball fillet surfaces between `surface0` and `surface1`.
/// When `uv_param0` and `uv_param1` are both `None`, the ball rolls on the `+normal` side of both
/// surfaces; when both are `Some`, all four normal-side combinations are searched and the fillet
/// closest to those `(u, v)` seed locations is returned.
pub fn fillet_surfaces(
    surface0: &SurfaceData,
    surface1: &SurfaceData,
    radius: f64,
    uv_param0: Option<Vec2>,
    uv_param1: Option<Vec2>,
    tol: f64,
) -> NurbsResult<Vec<SurfaceData>> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("fillet_surfaces: radius must be > 0, got {radius}."));
    }
    let spines: Vec<FilletSpine> = match (uv_param0, uv_param1) {
        (Some(uv0), Some(uv1)) => {
            let pa = surface_point(surface0, uv0[0], uv0[1]);
            let pb = surface_point(surface1, uv1[0], uv1[1]);
            let mut best: Option<(FilletSpine, f64)> = None;
            for sa in [1.0, -1.0] {
                for sb in [1.0, -1.0] {
                    for sp in rolling_ball_spines(surface0, surface1, radius, sa, sb, tol)? {
                        let d = dist_to_points(pa, &sp.on_a) + dist_to_points(pb, &sp.on_b);
                        if best.as_ref().map_or(true, |(_, bd)| d < *bd) {
                            best = Some((sp, d));
                        }
                    }
                }
            }
            best.into_iter().map(|(sp, _)| sp).collect()
        }
        _ => rolling_ball_spines(surface0, surface1, radius, 1.0, 1.0, tol)?,
    };

    if spines.is_empty() {
        let has_uv = uv_param0.is_some() && uv_param1.is_some();
        return fail_hint(
            "NO_FILLET",
            format!(
                "fillet_surfaces: a ball of radius {radius} does not touch both surfaces{}.",
                if has_uv {
                    ""
                } else {
                    " on the side their normals point to"
                }
            ),
            if has_uv {
                "Try a smaller radius."
            } else {
                "Flip a surface (flip_surface), pass uv_param0 / uv_param1 near the fillet, or use a smaller radius."
            },
        );
    }

    let mut out = Vec::with_capacity(spines.len());
    for sp in &spines {
        let mut s = fillet_surface_from_spine(sp, tol)?;
        let [u0, u1] = surface_domain_u(&s);
        let [v0, v1] = surface_domain_v(&s);
        let um = (u0 + u1) * 0.5;
        let vm = (v0 + v1) * 0.5;
        let p = surface_point(&s, um, vm);
        let mut c = sp.centers[0];
        for &q in &sp.centers {
            if dot(sub(q, p), sub(q, p)) < dot(sub(c, p), sub(c, p)) {
                c = q;
            }
        }
        if dot(safe_normal(&s, um, vm), sub(c, p)) < 0.0 {
            s = flip_surface(&s);
        }
        out.push(s);
    }
    Ok(out)
}
