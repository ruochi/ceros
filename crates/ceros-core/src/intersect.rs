//! Geometric intersections: curve/curve, curve/plane, curve/surface, and marching
//! surface/surface intersection (SSI) returning fitted cubic [`CurveData`] plus `(u, v)` polylines.

use crate::construct::{bilinear_surface, Plane};
use crate::curve::{curve_derivs, curve_domain, CurveData};
use crate::errors::{fail, NurbsResult};
use crate::geom2d::{dist_to_region_boundary, map_region, point_in_region, Region};
use crate::interp::fit_polyline_cubic;
use crate::knot_ops::{sub_curve, surface_op_u, surface_op_v};
use crate::surface::{surface_derivs, surface_domain_u, surface_domain_v, SurfaceData};
use crate::tessellate::safe_normal;
use crate::vec::{
    add, cross, dot, from_homogeneous, length, normalize, scale, sub, Vec2, Vec3, Vec4,
};

type Box3 = [Vec3; 2];

fn hull_box(points: &[Vec3]) -> Box3 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            if p[k] < lo[k] {
                lo[k] = p[k];
            }
            if p[k] > hi[k] {
                hi[k] = p[k];
            }
        }
    }
    [lo, hi]
}

#[inline]
fn boxes_overlap(a: &Box3, b: &Box3, eps: f64) -> bool {
    a[0][0] <= b[1][0] + eps
        && b[0][0] <= a[1][0] + eps
        && a[0][1] <= b[1][1] + eps
        && b[0][1] <= a[1][1] + eps
        && a[0][2] <= b[1][2] + eps
        && b[0][2] <= a[1][2] + eps
}

#[inline]
fn box_diag(b: &Box3) -> f64 {
    length(sub(b[1], b[0]))
}

#[inline]
fn cart(h: Vec4) -> Vec3 {
    from_homogeneous(h)
}

// ---------------------------------------------------------------- Parametric Surfaces (with Normal Offset)

/// A parametric surface for SSI: a base NURBS surface, optionally offset along its unit normal.
#[derive(Debug, Clone, Copy)]
pub struct ParamSurface<'a> {
    pub base: &'a SurfaceData,
    /// Offset distance along the unit normal (`0.0` for the surface itself).
    pub offset: f64,
}

#[inline]
pub fn nurbs_param(base: &SurfaceData, offset: f64) -> ParamSurface<'_> {
    ParamSurface { base, offset }
}

#[derive(Debug, Clone, Copy)]
pub struct SurfaceEval {
    pub p: Vec3,
    pub du: Vec3,
    pub dv: Vec3,
}

pub fn eval_param(ps: &ParamSurface<'_>, u: f64, v: f64) -> SurfaceEval {
    if ps.offset == 0.0 {
        let d = surface_derivs(ps.base, u, v, 1);
        return SurfaceEval {
            p: d[0][0],
            du: d[1][0],
            dv: d[0][1],
        };
    }
    let d = surface_derivs(ps.base, u, v, 2);
    let su = d[1][0];
    let sv = d[0][1];
    let n = cross(su, sv);
    let mut ln = length(n);
    if ln == 0.0 {
        ln = 1e-300;
    }
    let nrm = scale(n, 1.0 / ln);
    let nu = add(cross(d[2][0], sv), cross(su, d[1][1]));
    let nv = add(cross(d[1][1], sv), cross(su, d[0][2]));
    let nrm_u = scale(sub(nu, scale(nrm, dot(nrm, nu))), 1.0 / ln);
    let nrm_v = scale(sub(nv, scale(nrm, dot(nrm, nv))), 1.0 / ln);
    let r = ps.offset;
    SurfaceEval {
        p: add(d[0][0], scale(nrm, r)),
        du: add(su, scale(nrm_u, r)),
        dv: add(sv, scale(nrm_v, r)),
    }
}

struct Patch {
    s: SurfaceData,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    box3: Box3,
}

fn make_patch(s: SurfaceData, offset: f64) -> Patch {
    let [u0, u1] = surface_domain_u(&s);
    let [v0, v1] = surface_domain_v(&s);
    let pts: Vec<Vec3> = s
        .cv
        .iter()
        .flat_map(|row| row.iter().map(|&h| cart(h)))
        .collect();
    let hull = hull_box(&pts);
    if offset == 0.0 {
        return Patch {
            s,
            u0,
            u1,
            v0,
            v1,
            box3: hull,
        };
    }
    let mut ns = Vec::with_capacity(9);
    for a in [0.0, 0.5, 1.0] {
        for b in [0.0, 0.5, 1.0] {
            ns.push(safe_normal(&s, u0 + (u1 - u0) * a, v0 + (v1 - v0) * b));
        }
    }
    let mut spread = 0.0_f64;
    for &n in &ns {
        for &m in &ns {
            spread = spread.max(length(sub(n, m)));
        }
    }
    let g = offset.abs() * spread * 0.5;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &n in &ns {
        for k in 0..3 {
            lo[k] = lo[k].min(hull[0][k] + offset * n[k] - g);
            hi[k] = hi[k].max(hull[1][k] + offset * n[k] + g);
        }
    }
    Patch {
        s,
        u0,
        u1,
        v0,
        v1,
        box3: [lo, hi],
    }
}

fn split_patch(p: &Patch, offset: f64) -> [Patch; 2] {
    let pts: Vec<Vec<Vec3>> = p
        .s
        .cv
        .iter()
        .map(|row| row.iter().map(|&h| cart(h)).collect())
        .collect();
    let mut du = 0.0_f64;
    let mut dv = 0.0_f64;
    for j in 0..pts[0].len() {
        let mut l = 0.0;
        for i in 1..pts.len() {
            l += length(sub(pts[i][j], pts[i - 1][j]));
        }
        du = du.max(l);
    }
    for row in &pts {
        let mut l = 0.0;
        for j in 1..row.len() {
            l += length(sub(row[j], row[j - 1]));
        }
        dv = dv.max(l);
    }
    if du >= dv {
        let m = (p.u0 + p.u1) * 0.5;
        [
            make_patch(surface_op_u(&p.s, |c| sub_curve(c, p.u0, m)), offset),
            make_patch(surface_op_u(&p.s, |c| sub_curve(c, m, p.u1)), offset),
        ]
    } else {
        let m = (p.v0 + p.v1) * 0.5;
        [
            make_patch(surface_op_v(&p.s, |c| sub_curve(c, p.v0, m)), offset),
            make_patch(surface_op_v(&p.s, |c| sub_curve(c, m, p.v1)), offset),
        ]
    }
}

struct Span {
    c: CurveData,
    t0: f64,
    t1: f64,
    box3: Box3,
}

fn make_span(c: CurveData) -> Span {
    let [t0, t1] = curve_domain(&c);
    let pts: Vec<Vec3> = c.cv.iter().map(|&h| cart(h)).collect();
    let box3 = hull_box(&pts);
    Span { c, t0, t1, box3 }
}

fn split_span(s: &Span) -> [Span; 2] {
    let m = (s.t0 + s.t1) * 0.5;
    [
        make_span(sub_curve(&s.c, s.t0, m)),
        make_span(sub_curve(&s.c, m, s.t1)),
    ]
}

// ---------------------------------------------------------------- Small Linear Algebra

fn solve_linear(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut m: Vec<Vec<f64>> = a
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let mut row = Vec::with_capacity(n + 1);
            row.extend_from_slice(r);
            row.push(b[i]);
            row
        })
        .collect();

    for c in 0..n {
        let mut piv = c;
        for r in (c + 1)..n {
            if m[r][c].abs() > m[piv][c].abs() {
                piv = r;
            }
        }
        if m[piv][c].abs() < 1e-300 {
            return None;
        }
        m.swap(c, piv);
        let diag = m[c][c];
        for r in (c + 1)..n {
            let f = m[r][c] / diag;
            for k in c..=n {
                m[r][k] -= f * m[c][k];
            }
        }
    }

    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let mut s = m[r][n];
        for k in (r + 1)..n {
            s -= m[r][k] * x[k];
        }
        x[r] = s / m[r][r];
    }
    if x.iter().all(|v| v.is_finite()) {
        Some(x)
    } else {
        None
    }
}

fn param_step(a: Vec3, b: Vec3, d: Vec3) -> [f64; 2] {
    let aa = dot(a, a);
    let ab = dot(a, b);
    let bb = dot(b, b);
    let det = aa * bb - ab * ab;
    if det.abs() < 1e-300 {
        return [
            if aa > 0.0 { dot(a, d) / aa } else { 0.0 },
            if bb > 0.0 { dot(b, d) / bb } else { 0.0 },
        ];
    }
    let ad = dot(a, d);
    let bd = dot(b, d);
    [(bb * ad - ab * bd) / det, (aa * bd - ab * ad) / det]
}

// ---------------------------------------------------------------- Curve / Curve Intersection

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveCurveHit {
    pub point: Vec3,
    pub point_b: Vec3,
    pub ta: f64,
    pub tb: f64,
}

/// All transverse intersection points between curves `a` and `b` within `tol`, sorted by `ta`.
pub fn curve_curve_intersection(
    a: &CurveData,
    b: &CurveData,
    tol: f64,
) -> NurbsResult<Vec<CurveCurveHit>> {
    let [a0, a1] = curve_domain(a);
    let [b0, b1] = curve_domain(b);
    let sa = make_span(a.clone());
    let sb = make_span(b.clone());
    let big_d = box_diag(&sa.box3).max(box_diag(&sb.box3)).max(tol);
    let leaf = big_d / 64.0;
    let mut hits: Vec<CurveCurveHit> = Vec::new();
    let mut stack: Vec<(Span, Span)> = vec![(sa, sb)];
    let mut work = 0usize;

    while let Some((p, q)) = stack.pop() {
        if !boxes_overlap(&p.box3, &q.box3, tol) {
            continue;
        }
        work += 1;
        if work > 200_000 {
            return fail(
                "INTERSECT_TOO_COMPLEX",
                "curve_curve_intersection did not converge (overlapping curves?).",
            );
        }
        let dp = box_diag(&p.box3);
        let dq = box_diag(&q.box3);
        if dp <= leaf && dq <= leaf {
            let mut x = [(p.t0 + p.t1) * 0.5, (q.t0 + q.t1) * 0.5];
            let scale_dom = (a1 - a0).max(b1 - b0).max(1.0);
            for _ in 0..30 {
                let da = curve_derivs(a, x[0], 1);
                let db = curve_derivs(b, x[1], 1);
                let f = sub(da[0], db[0]);
                let [s0, s1] = param_step(da[1], scale(db[1], -1.0), scale(f, -1.0));
                x = [(x[0] + s0).clamp(a0, a1), (x[1] + s1).clamp(b0, b1)];
                if s0.hypot(s1) < 1e-14 * scale_dom {
                    break;
                }
            }
            let pa = curve_derivs(a, x[0], 0)[0];
            let pb = curve_derivs(b, x[1], 0)[0];
            if length(sub(pa, pb)) <= tol && !hits.iter().any(|h| length(sub(h.point, pa)) <= tol) {
                hits.push(CurveCurveHit {
                    point: pa,
                    point_b: pb,
                    ta: x[0],
                    tb: x[1],
                });
            }
            continue;
        }
        if dp >= dq {
            let [c0, c1] = split_span(&p);
            stack.push((c0, Span { c: q.c.clone(), ..q }));
            stack.push((c1, q));
        } else {
            let [c0, c1] = split_span(&q);
            stack.push((Span { c: p.c.clone(), ..p }, c0));
            stack.push((p, c1));
        }
    }

    hits.sort_by(|h, k| h.ta.partial_cmp(&k.ta).unwrap_or(std::cmp::Ordering::Equal));
    Ok(hits)
}

/// Alias for [`curve_curve_intersection`].
#[inline]
pub fn intersect_curves(
    a: &CurveData,
    b: &CurveData,
    tol: f64,
) -> NurbsResult<Vec<CurveCurveHit>> {
    curve_curve_intersection(a, b, tol)
}

// ---------------------------------------------------------------- Curve / Surface & Curve / Plane

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveSurfaceHit {
    pub point: Vec3,
    pub t: f64,
    pub uv: Vec2,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurvePlaneHit {
    pub point: Vec3,
    pub t: f64,
    pub plane_uv: Vec2,
}

fn inside_trim(s: &SurfaceData, trim: Option<&Region>, uv: Vec2) -> bool {
    let Some(r) = trim else {
        return true;
    };
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let norm = |p: Vec2| -> Vec2 { [(p[0] - u0) / (u1 - u0), (p[1] - v0) / (v1 - v0)] };
    let nr = map_region(r, norm);
    let q = norm(uv);
    point_in_region(q, &nr) || dist_to_region_boundary(q, &nr) < 1e-9
}

/// Untrimmed curve/surface intersection points sorted by curve parameter `t`.
pub fn intersect_curve_surface(
    c: &CurveData,
    s: &SurfaceData,
    tol: f64,
) -> NurbsResult<Vec<CurveSurfaceHit>> {
    let [t0, t1] = curve_domain(c);
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let sc = make_span(c.clone());
    let ss = make_patch(s.clone(), 0.0);
    let big_d = box_diag(&sc.box3).max(box_diag(&ss.box3)).max(tol);
    let leaf = big_d / 48.0;
    let mut hits: Vec<CurveSurfaceHit> = Vec::new();
    let mut stack: Vec<(Span, Patch)> = vec![(sc, ss)];
    let mut work = 0usize;

    while let Some((p, q)) = stack.pop() {
        if !boxes_overlap(&p.box3, &q.box3, tol) {
            continue;
        }
        work += 1;
        if work > 400_000 {
            return fail(
                "INTERSECT_TOO_COMPLEX",
                "curve_surface_intersection did not converge (curve lying on the surface?).",
            );
        }
        let dp = box_diag(&p.box3);
        let dq = box_diag(&q.box3);
        if dp <= leaf && dq <= leaf {
            let mut x = [(p.t0 + p.t1) * 0.5, (q.u0 + q.u1) * 0.5, (q.v0 + q.v1) * 0.5];
            let dom_scale = (t1 - t0).max(u1 - u0).max(v1 - v0).max(1.0);
            for _ in 0..30 {
                let dc = curve_derivs(c, x[0], 1);
                let ds = surface_derivs(s, x[1], x[2], 1);
                let f = sub(dc[0], ds[0][0]);
                let jac = vec![
                    vec![dc[1][0], -ds[1][0][0], -ds[0][1][0]],
                    vec![dc[1][1], -ds[1][0][1], -ds[0][1][1]],
                    vec![dc[1][2], -ds[1][0][2], -ds[0][1][2]],
                ];
                let Some(step) = solve_linear(&jac, &[-f[0], -f[1], -f[2]]) else {
                    break;
                };
                x = [
                    (x[0] + step[0]).clamp(t0, t1),
                    (x[1] + step[1]).clamp(u0, u1),
                    (x[2] + step[2]).clamp(v0, v1),
                ];
                let step_norm = (step[0] * step[0] + step[1] * step[1] + step[2] * step[2]).sqrt();
                if step_norm < 1e-14 * dom_scale {
                    break;
                }
            }
            let pc = curve_derivs(c, x[0], 0)[0];
            let ps = surface_derivs(s, x[1], x[2], 0)[0][0];
            if length(sub(pc, ps)) <= tol && !hits.iter().any(|h| length(sub(h.point, pc)) <= tol) {
                hits.push(CurveSurfaceHit {
                    point: pc,
                    t: x[0],
                    uv: [x[1], x[2]],
                });
            }
            continue;
        }
        if dp >= dq {
            let [k0, k1] = split_span(&p);
            stack.push((k0, Patch { s: q.s.clone(), ..q }));
            stack.push((k1, q));
        } else {
            let [k0, k1] = split_patch(&q, 0.0);
            stack.push((Span { c: p.c.clone(), ..p }, k0));
            stack.push((p, k1));
        }
    }

    hits.sort_by(|h, k| h.t.partial_cmp(&k.t).unwrap_or(std::cmp::Ordering::Equal));
    Ok(hits)
}

/// Curve/surface intersection points within `tol`, optionally restricted to `trim`.
pub fn curve_surface_intersection(
    c: &CurveData,
    s: &SurfaceData,
    trim: Option<&Region>,
    tol: f64,
) -> NurbsResult<Vec<CurveSurfaceHit>> {
    let raw = intersect_curve_surface(c, s, tol)?;
    Ok(raw
        .into_iter()
        .filter(|h| inside_trim(s, trim, h.uv))
        .collect())
}

/// Transverse intersections of `c` with an infinite `plane`, reporting curve `t` and local `plane_uv`.
pub fn curve_plane_intersection(
    c: &CurveData,
    plane: &Plane,
    tol: f64,
) -> NurbsResult<Vec<CurvePlaneHit>> {
    let mut reach = 1.0_f64;
    for &h in &c.cv {
        let p = cart(h);
        reach = reach.max(length(sub(p, plane.origin)) * 2.0);
    }
    let patch = bilinear_surface(
        plane.point_at(-reach, -reach, 0.0),
        plane.point_at(reach, -reach, 0.0),
        plane.point_at(reach, reach, 0.0),
        plane.point_at(-reach, reach, 0.0),
    );
    let hits = intersect_curve_surface(c, &patch, tol)?;
    Ok(hits
        .into_iter()
        .map(|h| {
            let d = sub(h.point, plane.origin);
            CurvePlaneHit {
                point: h.point,
                t: h.t,
                plane_uv: [dot(d, plane.x_axis), dot(d, plane.y_axis)],
            }
        })
        .collect())
}

// ---------------------------------------------------------------- Surface / Surface Marching SSI

/// One branch of a surface-surface intersection, carrying the fitted cubic 3D [`CurveData`],
/// the marched 3D polyline `points`, and matching `(u, v)` parameter polylines on both surfaces.
#[derive(Debug, Clone, PartialEq)]
pub struct SsiBranch {
    pub curve: CurveData,
    pub points: Vec<Vec3>,
    pub uv_a: Vec<Vec2>,
    pub uv_b: Vec<Vec2>,
    pub closed: bool,
}

type X4 = [f64; 4];

struct SsiCtx<'a> {
    a: ParamSurface<'a>,
    b: ParamSurface<'a>,
    dom: [[f64; 2]; 4],
    tol: f64,
}

#[inline]
fn eval_both(ctx: &SsiCtx<'_>, x: X4) -> (SurfaceEval, SurfaceEval) {
    (eval_param(&ctx.a, x[0], x[1]), eval_param(&ctx.b, x[2], x[3]))
}

fn in_domain(ctx: &SsiCtx<'_>, x: X4, slack: f64) -> bool {
    for k in 0..4 {
        let [lo, hi] = ctx.dom[k];
        let m = (hi - lo) * slack;
        if x[k] < lo - m || x[k] > hi + m {
            return false;
        }
    }
    true
}

/// Minimum-norm Gauss-Newton seed refinement to `A(u, v) = B(s, t)`.
fn refine_seed(ctx: &SsiCtx<'_>, x0: X4) -> Option<X4> {
    let mut x = x0;
    for _ in 0..40 {
        let (ea, eb) = eval_both(ctx, x);
        let f = sub(ea.p, eb.p);
        if length(f) < ctx.tol * 1e-4 {
            return Some(x);
        }
        let cols = [ea.du, ea.dv, scale(eb.du, -1.0), scale(eb.dv, -1.0)];
        let mut jjt = vec![vec![0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                jjt[i][j] = cols.iter().map(|c| c[i] * c[j]).sum();
            }
        }
        let y = solve_linear(&jjt, &[-f[0], -f[1], -f[2]])?;
        for k in 0..4 {
            let c = cols[k];
            let step_k = c[0] * y[0] + c[1] * y[1] + c[2] * y[2];
            x[k] = (x[k] + step_k).clamp(ctx.dom[k][0], ctx.dom[k][1]);
        }
    }
    let (ea, eb) = eval_both(ctx, x);
    if length(sub(ea.p, eb.p)) < ctx.tol * 0.1 {
        Some(x)
    } else {
        None
    }
}

fn tangent_at(ctx: &SsiCtx<'_>, x: X4) -> Option<Vec3> {
    let (ea, eb) = eval_both(ctx, x);
    let na = normalize(cross(ea.du, ea.dv));
    let nb = normalize(cross(eb.du, eb.dv));
    let t = cross(na, nb);
    if length(t) < 1e-7 {
        None
    } else {
        Some(normalize(t))
    }
}

/// Corrector solving `A(u, v) = B(s, t)` and `(A(u, v) - target) · dir = 0`.
fn correct(ctx: &SsiCtx<'_>, x0: X4, target: Vec3, dir: Vec3) -> Option<X4> {
    let mut x = x0;
    for _ in 0..12 {
        let (ea, eb) = eval_both(ctx, x);
        let f = sub(ea.p, eb.p);
        let g = dot(sub(ea.p, target), dir);
        if length(f) < ctx.tol * 1e-4 && g.abs() < ctx.tol * 1e-4 {
            return Some(x);
        }
        let jac = vec![
            vec![ea.du[0], ea.dv[0], -eb.du[0], -eb.dv[0]],
            vec![ea.du[1], ea.dv[1], -eb.du[1], -eb.dv[1]],
            vec![ea.du[2], ea.dv[2], -eb.du[2], -eb.dv[2]],
            vec![dot(ea.du, dir), dot(ea.dv, dir), 0.0, 0.0],
        ];
        let step = solve_linear(&jac, &[-f[0], -f[1], -f[2], -g])?;
        for k in 0..4 {
            x[k] += step[k];
        }
        if !in_domain(ctx, x, 0.5) {
            return None;
        }
    }
    let (ea, eb) = eval_both(ctx, x);
    if length(sub(ea.p, eb.p)) < ctx.tol * 0.01 {
        Some(x)
    } else {
        None
    }
}

/// Solve `A(u, v) = B(s, t)` with parameter `fixed_k` locked to `value`.
fn solve_on_boundary(ctx: &SsiCtx<'_>, x0: X4, fixed_k: usize, value: f64) -> Option<X4> {
    let mut x = x0;
    x[fixed_k] = value;
    let free: Vec<usize> = (0..4).filter(|&i| i != fixed_k).collect();
    for _ in 0..30 {
        let (ea, eb) = eval_both(ctx, x);
        let f = sub(ea.p, eb.p);
        if length(f) < ctx.tol * 1e-4 {
            return Some(x);
        }
        let cols = [ea.du, ea.dv, scale(eb.du, -1.0), scale(eb.dv, -1.0)];
        let jac: Vec<Vec<f64>> = (0..3)
            .map(|r| free.iter().map(|&i| cols[i][r]).collect())
            .collect();
        let step = solve_linear(&jac, &[-f[0], -f[1], -f[2]])?;
        for (j, &i) in free.iter().enumerate() {
            x[i] += step[j];
        }
    }
    let (ea, eb) = eval_both(ctx, x);
    if length(sub(ea.p, eb.p)) < ctx.tol * 0.1 {
        Some(x)
    } else {
        None
    }
}

fn land_on_edge(ctx: &SsiCtx<'_>, x: X4, dir: Vec3) -> Option<X4> {
    let p_cur = eval_param(&ctx.a, x[0], x[1]).p;
    let mut best: Option<X4> = None;
    let mut best_d = f64::INFINITY;

    for k in 0..4 {
        let [lo, hi] = ctx.dom[k];
        for bound in [lo, hi] {
            if (x[k] - bound).abs() > (hi - lo) * 0.05 {
                continue;
            }
            let mut cand = solve_on_boundary(ctx, x, k, bound);
            if cand.is_none() {
                // Check for a degenerate pole edge where the whole boundary collapses to one 3D point.
                let own = if k < 2 { &ctx.a } else { &ctx.b };
                let base = if k < 2 { 0 } else { 2 };
                let other_local = base + if k % 2 == 0 { 1 } else { 0 };
                let at = |t: f64| -> Vec3 {
                    let mut y = x;
                    y[k] = bound;
                    y[other_local] = t;
                    eval_param(own, y[base], y[base + 1]).p
                };
                let [o0, o1] = ctx.dom[other_local];
                if length(sub(at(o0), at((o0 + o1) * 0.5))) > ctx.tol
                    || length(sub(at(o0), at(o1 * 0.3 + o0 * 0.7))) > ctx.tol
                {
                    continue;
                }
                let pole = at(o0);
                let other = if k < 2 { &ctx.b } else { &ctx.a };
                let ob = if k < 2 { 2 } else { 0 };
                let mut y = x;
                y[k] = bound;
                for _ in 0..30 {
                    let e = eval_param(other, y[ob], y[ob + 1]);
                    let [du, dv] = param_step(e.du, e.dv, sub(pole, e.p));
                    y[ob] = (y[ob] + du).clamp(ctx.dom[ob][0], ctx.dom[ob][1]);
                    y[ob + 1] = (y[ob + 1] + dv).clamp(ctx.dom[ob + 1][0], ctx.dom[ob + 1][1]);
                    if du.hypot(dv) < 1e-14 {
                        break;
                    }
                }
                if length(sub(eval_param(other, y[ob], y[ob + 1]).p, pole)) > ctx.tol * 0.1 {
                    continue;
                }
                cand = Some(y);
            }
            let Some(c_val) = cand else {
                continue;
            };
            let q = eval_param(&ctx.a, c_val[0], c_val[1]).p;
            let d = length(sub(q, p_cur));
            if d > ctx.tol * 1e-3 && dot(sub(q, p_cur), dir) >= -ctx.tol && d < best_d {
                best_d = d;
                best = Some([
                    c_val[0].clamp(ctx.dom[0][0], ctx.dom[0][1]),
                    c_val[1].clamp(ctx.dom[1][0], ctx.dom[1][1]),
                    c_val[2].clamp(ctx.dom[2][0], ctx.dom[2][1]),
                    c_val[3].clamp(ctx.dom[3][0], ctx.dom[3][1]),
                ]);
            }
        }
    }
    best
}

struct Trace {
    xs: Vec<X4>,
    ps: Vec<Vec3>,
    closed: bool,
}

fn march(ctx: &SsiCtx<'_>, seed: X4, sign: f64, big_d: f64) -> Trace {
    let mut xs = vec![seed];
    let mut ps = vec![eval_param(&ctx.a, seed[0], seed[1]).p];
    let hmax = big_d / 12.0;
    let hmin = (ctx.tol * 0.05).max(big_d * 1e-9);
    let mut h = big_d / 60.0;
    let Some(t_init) = tangent_at(ctx, seed) else {
        return Trace {
            xs,
            ps,
            closed: false,
        };
    };
    let mut t0 = scale(t_init, sign);

    for _ in 0..20_000 {
        let x = *xs.last().unwrap();
        let p_cur = *ps.last().unwrap();
        let (ea, eb) = eval_both(ctx, x);
        let mut next_opt: Option<X4> = None;
        let mut t1_opt: Option<Vec3> = None;

        while h >= hmin {
            let step_vec = scale(t0, h);
            let target = add(p_cur, step_vec);
            let da = param_step(ea.du, ea.dv, step_vec);
            let db = param_step(eb.du, eb.dv, step_vec);
            let guess: X4 = [x[0] + da[0], x[1] + da[1], x[2] + db[0], x[3] + db[1]];
            if let Some(c) = correct(ctx, guess, target, t0) {
                if let Some(t) = tangent_at(ctx, c) {
                    let same_way = if dot(t, t0) >= 0.0 { t } else { scale(t, -1.0) };
                    let angle = dot(same_way, t0).clamp(-1.0, 1.0).acos();
                    if angle < 0.25 && (h * angle) / 8.0 <= ctx.tol {
                        next_opt = Some(c);
                        t1_opt = Some(same_way);
                        break;
                    }
                }
            }
            h *= 0.5;
        }

        let (Some(next), Some(t1)) = (next_opt, t1_opt) else {
            if let Some(landed) = land_on_edge(ctx, x, t0) {
                xs.push(landed);
                ps.push(eval_param(&ctx.a, landed[0], landed[1]).p);
            }
            return Trace {
                xs,
                ps,
                closed: false,
            };
        };

        let pn = eval_param(&ctx.a, next[0], next[1]).p;
        if !in_domain(ctx, next, 0.0) {
            let mut best_f = f64::INFINITY;
            let mut best_k = 0usize;
            let mut best_val = 0.0;
            for k in 0..4 {
                let [lo, hi] = ctx.dom[k];
                let bound = if next[k] < lo {
                    Some(lo)
                } else if next[k] > hi {
                    Some(hi)
                } else {
                    None
                };
                if let Some(bv) = bound {
                    let f = (bv - x[k]) / (next[k] - x[k]);
                    if f < best_f {
                        best_f = f;
                        best_k = k;
                        best_val = bv;
                    }
                }
            }
            let fc = best_f.clamp(0.0, 1.0);
            let start: X4 = [
                x[0] + (next[0] - x[0]) * fc,
                x[1] + (next[1] - x[1]) * fc,
                x[2] + (next[2] - x[2]) * fc,
                x[3] + (next[3] - x[3]) * fc,
            ];
            let end_opt = solve_on_boundary(ctx, start, best_k, best_val)
                .map(|b| {
                    [
                        b[0].clamp(ctx.dom[0][0], ctx.dom[0][1]),
                        b[1].clamp(ctx.dom[1][0], ctx.dom[1][1]),
                        b[2].clamp(ctx.dom[2][0], ctx.dom[2][1]),
                        b[3].clamp(ctx.dom[3][0], ctx.dom[3][1]),
                    ]
                })
                .or_else(|| land_on_edge(ctx, x, t0));
            if let Some(end) = end_opt {
                xs.push(end);
                ps.push(eval_param(&ctx.a, end[0], end[1]).p);
            }
            return Trace {
                xs,
                ps,
                closed: false,
            };
        }

        if xs.len() > 3 {
            let s_pt = ps[0];
            let seg = sub(pn, p_cur);
            let l2 = dot(seg, seg);
            let f = if l2 > 0.0 {
                dot(sub(s_pt, p_cur), seg) / l2
            } else {
                -1.0
            };
            if f > 0.0
                && f <= 1.0
                && length(sub(s_pt, add(p_cur, scale(seg, f)))) < (ctx.tol * 20.0).max(h * 0.05)
            {
                let first_x = xs[0];
                xs.push(first_x);
                ps.push(s_pt);
                return Trace {
                    xs,
                    ps,
                    closed: true,
                };
            }
        }

        xs.push(next);
        ps.push(pn);
        t0 = t1;
        h = hmax.min(h * 1.5);
    }

    Trace {
        xs,
        ps,
        closed: false,
    }
}

fn dist_to_polyline(p: Vec3, pts: &[Vec3]) -> f64 {
    if pts.len() == 1 {
        return length(sub(p, pts[0]));
    }
    let mut d = f64::INFINITY;
    for w in pts.windows(2) {
        let a = w[0];
        let ab = sub(w[1], a);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 {
            (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        d = d.min(length(sub(p, add(a, scale(ab, t)))));
    }
    d
}

/// Intersect two (possibly normal-offset) parametric surfaces `a` and `b`, returning all [`SsiBranch`]es.
pub fn intersect_param_surfaces(
    a: &ParamSurface<'_>,
    b: &ParamSurface<'_>,
    tol: f64,
) -> NurbsResult<Vec<SsiBranch>> {
    let ctx = SsiCtx {
        a: *a,
        b: *b,
        dom: [
            surface_domain_u(a.base),
            surface_domain_v(a.base),
            surface_domain_u(b.base),
            surface_domain_v(b.base),
        ],
        tol,
    };
    let pa = make_patch(a.base.clone(), a.offset);
    let pb = make_patch(b.base.clone(), b.offset);
    let big_d = box_diag(&pa.box3).max(box_diag(&pb.box3)).max(tol);
    let leaf = big_d / 20.0;
    let mut seeds: Vec<X4> = Vec::new();
    let mut stack: Vec<(Patch, Patch, usize)> = vec![(pa, pb, 0)];
    let mut work = 0usize;

    while let Some((p, q, depth)) = stack.pop() {
        if !boxes_overlap(&p.box3, &q.box3, tol) {
            continue;
        }
        work += 1;
        if work > 60_000 {
            return fail(
                "INTERSECT_TOO_COMPLEX",
                "intersect_surfaces did not converge (tangent or overlapping surfaces?).",
            );
        }
        let dp = box_diag(&p.box3);
        let dq = box_diag(&q.box3);
        if (dp <= leaf && dq <= leaf) || depth > 24 {
            if let Some(x) = refine_seed(
                &ctx,
                [
                    (p.u0 + p.u1) * 0.5,
                    (p.v0 + p.v1) * 0.5,
                    (q.u0 + q.u1) * 0.5,
                    (q.v0 + q.v1) * 0.5,
                ],
            ) {
                seeds.push(x);
            }
            continue;
        }
        if dp >= dq {
            let [k0, k1] = split_patch(&p, a.offset);
            stack.push((k0, Patch { s: q.s.clone(), ..q }, depth + 1));
            stack.push((k1, q, depth + 1));
        } else {
            let [k0, k1] = split_patch(&q, b.offset);
            stack.push((Patch { s: p.s.clone(), ..p }, k0, depth + 1));
            stack.push((p, k1, depth + 1));
        }
    }

    let mut branches: Vec<SsiBranch> = Vec::new();
    let mut traced: Vec<Vec<Vec3>> = Vec::new();
    let near = (tol * 10.0).max(big_d * 1e-6);

    for seed in seeds {
        let p_seed = eval_param(a, seed[0], seed[1]).p;
        if traced.iter().any(|pts| dist_to_polyline(p_seed, pts) < near) {
            continue;
        }
        if tangent_at(&ctx, seed).is_none() {
            continue;
        }
        let fwd = march(&ctx, seed, 1.0, big_d);
        let mut xs = fwd.xs;
        let mut ps = fwd.ps;
        if !fwd.closed {
            let back = march(&ctx, seed, -1.0, big_d);
            let mut merged_xs: Vec<X4> = back.xs.into_iter().skip(1).rev().collect();
            merged_xs.extend(xs);
            xs = merged_xs;

            let mut merged_ps: Vec<Vec3> = back.ps.into_iter().skip(1).rev().collect();
            merged_ps.extend(ps);
            ps = merged_ps;
        }
        if ps.len() < 2 {
            continue;
        }
        let mut poly_len = 0.0;
        for w in ps.windows(2) {
            poly_len += length(sub(w[1], w[0]));
        }
        if poly_len < tol {
            continue;
        }
        let Ok(curve) = fit_polyline_cubic(&ps) else {
            continue;
        };
        traced.push(ps.clone());
        branches.push(SsiBranch {
            curve,
            points: ps,
            uv_a: xs.iter().map(|x| [x[0], x[1]]).collect(),
            uv_b: xs.iter().map(|x| [x[2], x[3]]).collect(),
            closed: fwd.closed,
        });
    }
    Ok(branches)
}

/// Surface-surface intersection (SSI) between NURBS surfaces `a` and `b` within `tol`.
/// Each returned [`SsiBranch`] contains a fitted cubic 3D [`CurveData`] along with the marched 3D
/// `points` and `(u, v)` parameter-space polylines `uv_a` and `uv_b`.
pub fn intersect_surfaces(
    a: &SurfaceData,
    b: &SurfaceData,
    tol: f64,
) -> NurbsResult<Vec<SsiBranch>> {
    intersect_param_surfaces(&nurbs_param(a, 0.0), &nurbs_param(b, 0.0), tol)
}
