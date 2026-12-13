//! Planar curve offsetting (corner styles `1` sharp, `2` round, `4` chamfer, with self-intersection
//! loop pruning) and exact / adaptive-bicubic NURBS surface offsetting.

use std::collections::{HashMap, HashSet};

use crate::arc::make_arc;
use crate::construct::{loft, LoftOptions};
use crate::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use crate::errors::{fail, fail_hint, NurbsResult};
use crate::fillet::common_plane;
use crate::geom2d::Region;
use crate::interp::{averaged_knots, interpolate, interpolate_points, section_params, ParamStyle};
use crate::knot_ops::{elevate_curve_degree, sub_curve};
use crate::knots::{distinct_knots, multiplicity};
use crate::measure::curve_closest_param;
use crate::mesh_types::TessellateOptions;
use crate::surface::{surface_domain_u, surface_domain_v, surface_point, SurfaceData};
use crate::tessellate::{curve_params, safe_normal};
use crate::vec::{
    add, cross, dot, from_homogeneous, length, normalize, scale, sub, to_homogeneous, Vec2, Vec3,
    Vec4,
};

// ---------------------------------------------------------------- Planar Curve Offset

/// Outside-corner join style for [`offset_planar_curve`] and [`offset_curve`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CornerStyle {
    /// Style `1` (or `0`): extend offset tangents to their intersection.
    Sharp,
    /// Style `2` (or `3`): connect with an exact circular arc around the corner vertex.
    Round,
    /// Style `4`: connect with a straight chamfer line segment.
    Chamfer,
}

impl CornerStyle {
    pub fn from_style_code(style: u8) -> NurbsResult<Self> {
        match style {
            0 | 1 => Ok(Self::Sharp),
            2 | 3 => Ok(Self::Round),
            4 => Ok(Self::Chamfer),
            _ => fail(
                "BAD_STYLE",
                format!("offset_curve: style must be 0..=4 (1 sharp, 2 round, 4 chamfer), got {style}."),
            ),
        }
    }
}

fn line_seg(a: Vec3, b: Vec3) -> CurveData {
    CurveData {
        degree: 1,
        knots: vec![0.0, 0.0, 1.0, 1.0],
        cv: vec![to_homogeneous(a, 1.0), to_homogeneous(b, 1.0)],
    }
}

#[inline]
fn start_of(c: &CurveData) -> Vec3 {
    curve_point(c, curve_domain(c)[0])
}

#[inline]
fn end_of(c: &CurveData) -> Vec3 {
    curve_point(c, curve_domain(c)[1])
}

#[inline]
fn tangent_at(c: &CurveData, t: f64) -> Vec3 {
    normalize(curve_derivs(c, t, 1)[1])
}

/// Split `c` at interior kinks (`multiplicity >= degree`).
fn smooth_pieces(c: &CurveData) -> Vec<CurveData> {
    let [a, b] = curve_domain(c);
    let cuts: Vec<f64> = distinct_knots(&c.knots)
        .into_iter()
        .filter(|&k| k > a && k < b && multiplicity(&c.knots, k) >= c.degree)
        .collect();
    if cuts.is_empty() {
        return vec![c.clone()];
    }
    let mut ts = Vec::with_capacity(cuts.len() + 2);
    ts.push(a);
    ts.extend_from_slice(&cuts);
    ts.push(b);
    ts.windows(2).map(|w| sub_curve(c, w[0], w[1])).collect()
}

fn as_arc(c: &CurveData) -> Option<(Vec3, f64)> {
    if c.degree < 2 {
        return None;
    }
    let [a, b] = curve_domain(c);
    let pt_at = |f: f64| curve_point(c, a + (b - a) * f);
    let p0 = pt_at(0.0);
    let p1 = pt_at(0.5);
    let p2 = pt_at(1.0);
    let u = sub(p1, p0);
    let v = sub(p2, p0);
    let w = cross(u, v);
    let ww = dot(w, w);
    if ww < 1e-24 * dot(u, u) * dot(v, v) {
        return None;
    }
    let center = add(
        p0,
        scale(
            add(scale(cross(w, u), dot(v, v)), scale(cross(v, w), dot(u, u))),
            1.0 / (2.0 * ww),
        ),
    );
    let radius = length(sub(p0, center));
    for i in 1..12 {
        if (length(sub(pt_at(i as f64 / 12.0), center)) - radius).abs() > 1e-9 * radius {
            return None;
        }
    }
    Some((center, radius))
}

fn fit_curve_offset<F: Fn(f64) -> Vec3>(c: &CurveData, off: F, tol: f64) -> NurbsResult<CurveData> {
    let [a, b] = curve_domain(c);
    let spans: Vec<f64> = distinct_knots(&c.knots)
        .into_iter()
        .filter(|&k| k >= a && k <= b)
        .collect();
    let mut per = 4usize;
    loop {
        let mut ts = Vec::with_capacity((spans.len().saturating_sub(1)) * per + 1);
        for w in spans.windows(2) {
            for j in 0..per {
                ts.push(w[0] + ((w[1] - w[0]) * j as f64) / per as f64);
            }
        }
        ts.push(b);
        let pts: Vec<Vec3> = ts.iter().map(|&t| off(t)).collect();
        let sections: Vec<Vec<Vec3>> = pts.iter().map(|&q| vec![q]).collect();
        let params = section_params(&sections, ParamStyle::Chord)?;
        let knots = averaged_knots(&params, 3);
        let cv_pts = interpolate_points(&pts, 3, &params, &knots)?;
        let fit = CurveData {
            degree: 3,
            knots,
            cv: cv_pts.into_iter().map(|q| to_homogeneous(q, 1.0)).collect(),
        };
        let mut worst = 0.0_f64;
        for w in ts.windows(2) {
            if worst > tol * 0.5 {
                break;
            }
            let q = off((w[0] + w[1]) * 0.5);
            let tc = curve_closest_param(&fit, q);
            worst = worst.max(length(sub(curve_point(&fit, tc), q)));
        }
        if worst <= tol * 0.5 || ts.len() > 2000 {
            return Ok(fit);
        }
        per *= 2;
    }
}

fn offset_piece(c: &CurveData, d: f64, normal: Vec3, tol: f64) -> NurbsResult<CurveData> {
    let left = |t: f64| normalize(cross(normal, tangent_at(c, t)));
    if c.degree == 1 && c.cv.len() == 2 {
        let m = scale(left(curve_domain(c)[0]), d);
        return Ok(CurveData {
            degree: c.degree,
            knots: c.knots.clone(),
            cv: c
                .cv
                .iter()
                .map(|&h| [h[0] + m[0] * h[3], h[1] + m[1] * h[3], h[2] + m[2] * h[3], h[3]])
                .collect(),
        });
    }
    if let Some((center, radius)) = as_arc(c) {
        let t0 = curve_domain(c)[0];
        let p = curve_point(c, t0);
        let delta = d * dot(left(t0), normalize(sub(p, center)));
        let k = (radius + delta) / radius;
        return Ok(CurveData {
            degree: c.degree,
            knots: c.knots.clone(),
            cv: c
                .cv
                .iter()
                .map(|&h| {
                    let w = h[3];
                    let q = add(center, scale(sub(from_homogeneous(h), center), k));
                    to_homogeneous(q, w)
                })
                .collect(),
        });
    }
    fit_curve_offset(c, |t| add(curve_point(c, t), scale(left(t), d)), tol)
}

#[allow(clippy::too_many_arguments)]
fn corner_fill(
    vertex: Vec3,
    a: Vec3,
    b: Vec3,
    t1: Vec3,
    t2: Vec3,
    normal: Vec3,
    style: CornerStyle,
    d: f64,
) -> Vec<CurveData> {
    let make_round = || -> Vec<CurveData> {
        let x = normalize(sub(a, vertex));
        let e = sub(b, vertex);
        let y = normalize(sub(e, scale(x, dot(e, x))));
        let sweep = dot(e, y).atan2(dot(e, x));
        if !(sweep > 1e-9) {
            vec![line_seg(a, b)]
        } else {
            vec![make_arc(vertex, x, y, d.abs(), d.abs(), 0.0, sweep)]
        }
    };
    match style {
        CornerStyle::Chamfer => vec![line_seg(a, b)],
        CornerStyle::Round => make_round(),
        CornerStyle::Sharp => {
            let x = t1;
            let y = cross(normal, t1);
            let r = sub(b, a);
            let det = dot(t1, x) * dot(t2, y) - dot(t2, x) * dot(t1, y);
            if det.abs() < 1e-9 {
                return make_round();
            }
            let s = (dot(r, x) * dot(t2, y) - dot(t2, x) * dot(r, y)) / det;
            let meet = add(a, scale(t1, s));
            if s < 0.0 || length(sub(meet, vertex)) > 10.0 * d.abs() {
                return make_round();
            }
            vec![line_seg(a, meet), line_seg(meet, b)]
        }
    }
}

#[derive(Clone, Copy)]
struct Event {
    piece: usize,
    t: f64,
    partner: usize,
}

fn refine_crossing(
    a: &CurveData,
    b: &CurveData,
    mut ta: f64,
    mut tb: f64,
    x: Vec3,
    y: Vec3,
) -> [f64; 2] {
    let [a0, a1] = curve_domain(a);
    let [b0, b1] = curve_domain(b);
    for _ in 0..20 {
        let da_all = curve_derivs(a, ta, 1);
        let db_all = curve_derivs(b, tb, 1);
        let (pa, da) = (da_all[0], da_all[1]);
        let (pb, db) = (db_all[0], db_all[1]);
        let f = sub(pa, pb);
        let m00 = dot(da, x);
        let m01 = -dot(db, x);
        let m10 = dot(da, y);
        let m11 = -dot(db, y);
        let det = m00 * m11 - m01 * m10;
        if det.abs() < 1e-300 {
            break;
        }
        let r0 = -dot(f, x);
        let r1 = -dot(f, y);
        let dta = (r0 * m11 - m01 * r1) / det;
        let dtb = (m00 * r1 - r0 * m10) / det;
        ta = (ta + dta).clamp(a0, a1);
        tb = (tb + dtb).clamp(b0, b1);
        if dta.abs() + dtb.abs() < 1e-14 * (a1 - a0 + b1 - b0) {
            break;
        }
    }
    [ta, tb]
}

fn seg_hit(p: Vec3, q: Vec3, r: Vec3, s: Vec3, x: Vec3, y: Vec3) -> Option<[f64; 2]> {
    let p2 = [dot(p, x), dot(p, y)];
    let q2 = [dot(q, x), dot(q, y)];
    let r2 = [dot(r, x), dot(r, y)];
    let s2 = [dot(s, x), dot(s, y)];
    let d1 = [q2[0] - p2[0], q2[1] - p2[1]];
    let d2 = [s2[0] - r2[0], s2[1] - r2[1]];
    let den = d1[0] * d2[1] - d1[1] * d2[0];
    if den.abs() < 1e-300 {
        return None;
    }
    let w = [r2[0] - p2[0], r2[1] - p2[1]];
    let t = (w[0] * d2[1] - w[1] * d2[0]) / den;
    let u = (w[0] * d1[1] - w[1] * d1[0]) / den;
    if (0.0..1.0).contains(&t) && (0.0..1.0).contains(&u) {
        Some([t, u])
    } else {
        None
    }
}

fn simplify_polyline(c: CurveData) -> CurveData {
    if c.degree != 1 {
        return c;
    }
    let pts: Vec<Vec3> = c.cv.iter().map(|&h| from_homogeneous(h)).collect();
    if pts.len() < 2 {
        return c;
    }
    let mut keep: Vec<Vec3> = vec![pts[0]];
    for i in 1..(pts.len() - 1) {
        let a = sub(pts[i], *keep.last().unwrap());
        let b = sub(pts[i + 1], pts[i]);
        if length(a) < 1e-12 {
            continue;
        }
        if length(cross(a, b)) > 1e-9 * length(a) * length(b) || dot(a, b) < 0.0 {
            keep.push(pts[i]);
        }
    }
    keep.push(*pts.last().unwrap());

    if keep.len() > 4 && length(sub(keep[0], *keep.last().unwrap())) < 1e-12 {
        let a = sub(keep[0], keep[keep.len() - 2]);
        let b = sub(keep[1], keep[0]);
        if length(cross(a, b)) <= 1e-9 * length(a) * length(b) && dot(a, b) > 0.0 {
            keep.remove(0);
            let first = keep[0];
            let last_idx = keep.len() - 1;
            keep[last_idx] = first;
        }
    }

    let mut knots = Vec::with_capacity(keep.len() + 2);
    knots.extend_from_slice(&[0.0, 0.0]);
    for i in 1..keep.len() {
        let prev = *knots.last().unwrap();
        knots.push(prev + length(sub(keep[i], keep[i - 1])));
    }
    knots.push(*knots.last().unwrap());

    CurveData {
        degree: 1,
        knots,
        cv: keep.into_iter().map(|q| to_homogeneous(q, 1.0)).collect(),
    }
}

/// Concatenate contiguous curves meeting end-to-start into a single C0-joined NURBS curve.
pub fn join_curves(parts: &[CurveData]) -> NurbsResult<CurveData> {
    if parts.is_empty() {
        return fail("TOO_FEW_CURVES", "join_curves: cannot join empty list.");
    }
    if parts.len() == 1 {
        let [a, b] = curve_domain(&parts[0]);
        return Ok(sub_curve(&parts[0], a, b));
    }
    let p = parts.iter().map(|c| c.degree).max().unwrap_or(1);
    let mut cv: Vec<Vec4> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();
    let mut at = 0.0;

    for (i, raw) in parts.iter().enumerate() {
        let [ra, rb] = curve_domain(raw);
        let c = elevate_curve_degree(&sub_curve(raw, ra, rb), p - raw.degree);
        let [a, b] = curve_domain(&c);
        let ts = curve_params(&c, TessellateOptions::default());
        let mut l = 0.0;
        for w in ts.windows(2) {
            l += length(sub(curve_point(&c, w[1]), curve_point(&c, w[0])));
        }
        l = l.max(1e-12);
        let map = |k: f64| at + ((k - a) / (b - a)) * l;
        let mut pts = c.cv;
        if i == 0 {
            knots.extend(c.knots[..c.knots.len() - p - 1].iter().map(|&k| map(k)));
            cv.extend_from_slice(&pts);
        } else {
            let w_ratio = cv.last().unwrap()[3] / pts[0][3];
            for h in &mut pts {
                h[0] *= w_ratio;
                h[1] *= w_ratio;
                h[2] *= w_ratio;
                h[3] *= w_ratio;
            }
            let prev = *cv.last().unwrap();
            *cv.last_mut().unwrap() = [
                (prev[0] + pts[0][0]) * 0.5,
                (prev[1] + pts[0][1]) * 0.5,
                (prev[2] + pts[0][2]) * 0.5,
                prev[3],
            ];
            knots.extend(
                c.knots[p + 1..c.knots.len() - p - 1]
                    .iter()
                    .map(|&k| map(k)),
            );
            cv.extend_from_slice(&pts[1..]);
        }
        at += l;
        let mult = if i + 1 == parts.len() { p + 1 } else { p };
        for _ in 0..mult {
            knots.push(at);
        }
    }

    Ok(CurveData {
        degree: p,
        knots,
        cv,
    })
}

/// Offset a planar curve `c` by signed distance `d` (`> 0` toward `normal × tangent`) in the plane
/// with unit normal `normal`, pruning all self-intersection loops and inside-corner overlaps.
pub fn offset_planar_curve(
    c: &CurveData,
    d: f64,
    normal: Vec3,
    style: CornerStyle,
    tol: f64,
) -> NurbsResult<Vec<CurveData>> {
    let n = normalize(normal);
    let [c0, c1] = curve_domain(c);
    let closed = length(sub(curve_point(c, c0), curve_point(c, c1))) < tol;
    let pieces = smooth_pieces(c);
    let mut offs = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        offs.push(offset_piece(piece, d, n, tol)?);
    }

    let mut raw: Vec<CurveData> = Vec::new();
    let mut is_raw_fill: Vec<bool> = Vec::new();
    let joints = if closed {
        pieces.len()
    } else {
        pieces.len().saturating_sub(1)
    };

    for k in 0..pieces.len() {
        raw.push(offs[k].clone());
        is_raw_fill.push(false);
        if k >= joints {
            break;
        }
        let k2 = (k + 1) % pieces.len();
        let a = end_of(&offs[k]);
        let b = start_of(&offs[k2]);
        if length(sub(a, b)) < tol {
            continue;
        }
        let v_corner = end_of(&pieces[k]);
        let t1 = tangent_at(&pieces[k], curve_domain(&pieces[k])[1]);
        let t2 = tangent_at(&pieces[k2], curve_domain(&pieces[k2])[0]);
        let turn = dot(cross(t1, t2), n);
        if turn * d < 0.0 {
            let fill = corner_fill(v_corner, a, b, t1, t2, n, style, d);
            for f in fill {
                raw.push(f);
                is_raw_fill.push(true);
            }
        } else {
            raw.push(line_seg(a, v_corner));
            is_raw_fill.push(false);
            raw.push(line_seg(v_corner, b));
            is_raw_fill.push(false);
        }
    }

    struct PolySeg {
        a: Vec3,
        b: Vec3,
        piece: usize,
        t0: f64,
        t1: f64,
    }

    let mut segs: Vec<PolySeg> = Vec::new();
    let tess_opts = TessellateOptions {
        tolerance: Some(tol),
        max_divisions: None,
    };
    for (i, r) in raw.iter().enumerate() {
        let mut ts = curve_params(r, tess_opts);
        let [_, t1] = curve_domain(r);
        if *ts.last().unwrap() < t1 {
            ts.push(t1);
        }
        for w in ts.windows(2) {
            segs.push(PolySeg {
                a: curve_point(r, w[0]),
                b: curve_point(r, w[1]),
                piece: i,
                t0: w[0],
                t1: w[1],
            });
        }
    }

    let x_axis = normalize(if n[0].abs() < 0.9 {
        cross(n, [1.0, 0.0, 0.0])
    } else {
        cross(n, [0.0, 1.0, 0.0])
    });
    let y_axis = cross(n, x_axis);

    let mut events: Vec<Event> = Vec::new();
    let m = segs.len();
    let lo_x = |i: usize| dot(segs[i].a, x_axis).min(dot(segs[i].b, x_axis));
    let hi_x = |i: usize| dot(segs[i].a, x_axis).max(dot(segs[i].b, x_axis));
    let mut order: Vec<usize> = (0..m).collect();
    order.sort_by(|&i, &j| {
        lo_x(i)
            .partial_cmp(&lo_x(j))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for oi in 0..order.len() {
        let i = order[oi];
        let hi_i = hi_x(i);
        for &j in &order[(oi + 1)..] {
            if lo_x(j) > hi_i {
                break;
            }
            if i.abs_diff(j) <= 1 || (closed && i.min(j) == 0 && i.max(j) + 1 == m) {
                continue;
            }
            let Some(h) = seg_hit(segs[i].a, segs[i].b, segs[j].a, segs[j].b, x_axis, y_axis) else {
                continue;
            };
            let si = &segs[i];
            let sj = &segs[j];
            let [ra, rb] = refine_crossing(
                &raw[si.piece],
                &raw[sj.piece],
                si.t0 + (si.t1 - si.t0) * h[0],
                sj.t0 + (sj.t1 - sj.t0) * h[1],
                x_axis,
                y_axis,
            );
            let ea = events.len();
            events.push(Event {
                piece: si.piece,
                t: ra,
                partner: ea + 1,
            });
            events.push(Event {
                piece: sj.piece,
                t: rb,
                partner: ea,
            });
        }
    }

    let abs_d = d.abs();
    let keep = |parts: &[CurveData], fill: &[bool]| -> bool {
        parts.iter().enumerate().any(|(i, _)| !fill[i])
            && parts.iter().enumerate().all(|(i, part)| {
                if fill[i] {
                    return true;
                }
                let [a, b] = curve_domain(part);
                let q = curve_point(part, (a + b) * 0.5);
                let nearest = curve_point(c, curve_closest_param(c, q));
                length(sub(nearest, q)) > abs_d - (tol * 10.0).max(abs_d * 1e-3)
            })
    };

    let pos = |piece: usize, t: f64| -> f64 {
        let [d0, d1] = curve_domain(&raw[piece]);
        let denom = if (d1 - d0).abs() > 0.0 { d1 - d0 } else { 1.0 };
        piece as f64 + ((t - d0) / denom) * 0.999_999
    };

    struct IndexedEvent {
        piece: usize,
        t: f64,
        idx: usize,
    }

    let mut sorted: Vec<IndexedEvent> = events
        .iter()
        .enumerate()
        .map(|(i, e)| IndexedEvent {
            piece: e.piece,
            t: e.t,
            idx: i,
        })
        .collect();
    sorted.sort_by(|a, b| {
        pos(a.piece, a.t)
            .partial_cmp(&pos(b.piece, b.t))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    struct Chain {
        from: Option<usize>,
        to: Option<usize>,
        parts: Vec<CurveData>,
        fill: Vec<bool>,
    }

    let span = |from_p: usize, from_t: f64, to_p: usize, to_t: f64| -> (Vec<CurveData>, Vec<bool>) {
        let mut out_parts = Vec::new();
        let mut out_fill = Vec::new();
        let mut p = from_p;
        let mut t = from_t;
        for guard in 0..=(raw.len() + 1) {
            let [s0, e] = curve_domain(&raw[p]);
            let stop = p == to_p && to_t >= t - 1e-15 && !(guard == 0 && to_p == from_p && to_t < from_t);
            let end = if stop { to_t } else { e };
            if end - t > 1e-12 * (e - s0 + 1.0) {
                let tc = t.clamp(s0, e);
                let ec = end.clamp(s0, e);
                if ec > tc {
                    out_parts.push(sub_curve(&raw[p], tc, ec));
                    out_fill.push(is_raw_fill[p]);
                }
            }
            if stop {
                break;
            }
            p = (p + 1) % raw.len();
            t = curve_domain(&raw[p])[0];
        }
        (out_parts, out_fill)
    };

    let mut chains: Vec<Chain> = Vec::new();
    if sorted.is_empty() {
        chains.push(Chain {
            from: None,
            to: None,
            parts: raw.clone(),
            fill: is_raw_fill.clone(),
        });
    } else {
        for k in 0..sorted.len() {
            if k + 1 == sorted.len() && !closed {
                break;
            }
            let a = &sorted[k];
            let b = &sorted[(k + 1) % sorted.len()];
            let (parts, fill) = span(a.piece, a.t, b.piece, b.t);
            chains.push(Chain {
                from: Some(a.idx),
                to: Some(b.idx),
                parts,
                fill,
            });
        }
        if !closed {
            let f = &sorted[0];
            let l = sorted.last().unwrap();
            let (p_head, f_head) = span(0, curve_domain(&raw[0])[0], f.piece, f.t);
            chains.push(Chain {
                from: None,
                to: Some(f.idx),
                parts: p_head,
                fill: f_head,
            });
            let last_raw = raw.len() - 1;
            let (p_tail, f_tail) = span(l.piece, l.t, last_raw, curve_domain(&raw[last_raw])[1]);
            chains.push(Chain {
                from: Some(l.idx),
                to: None,
                parts: p_tail,
                fill: f_tail,
            });
        }
    }

    let kept: Vec<Chain> = chains
        .into_iter()
        .filter(|ch| !ch.parts.is_empty() && keep(&ch.parts, &ch.fill))
        .collect();

    let mut start_at: HashMap<usize, usize> = HashMap::new();
    let mut incoming_partners: HashSet<usize> = HashSet::new();
    for (ci, ch) in kept.iter().enumerate() {
        if let Some(from_e) = ch.from {
            start_at.insert(from_e, ci);
        }
        if let Some(to_e) = ch.to {
            incoming_partners.insert(events[to_e].partner);
        }
    }

    let mut begin_order: Vec<usize> = (0..kept.len())
        .filter(|&ci| match kept[ci].from {
            None => true,
            Some(fe) => !incoming_partners.contains(&fe),
        })
        .collect();
    begin_order.extend(0..kept.len());

    let mut used = vec![false; kept.len()];
    let mut out: Vec<CurveData> = Vec::new();
    for first in begin_order {
        if used[first] {
            continue;
        }
        let mut parts: Vec<CurveData> = Vec::new();
        let mut cur_opt = Some(first);
        while let Some(ci) = cur_opt {
            if used[ci] {
                break;
            }
            used[ci] = true;
            parts.extend_from_slice(&kept[ci].parts);
            cur_opt = kept[ci]
                .to
                .and_then(|to_e| start_at.get(&events[to_e].partner).copied());
        }
        if !parts.is_empty() {
            out.push(simplify_polyline(join_curves(&parts)?));
        }
    }
    Ok(out)
}

/// Rhino-style planar curve offset toward `direction_point` by `distance` with corner `style`:
/// `1` sharp (also `0`), `2` round (also `3`), `4` chamfer.
pub fn offset_curve(
    c: &CurveData,
    direction_point: Vec3,
    distance: f64,
    normal: Option<Vec3>,
    style: u8,
    tol: f64,
) -> NurbsResult<Vec<CurveData>> {
    if !(distance.abs() > tol && distance.is_finite()) {
        return fail(
            "BAD_DISTANCE",
            format!("offset_curve: distance {distance} is not larger than tolerance {tol}."),
        );
    }
    let corner = CornerStyle::from_style_code(style)?;
    let user_n = normal.map(normalize);

    let plane_n = if let Some((_, pl_n)) = common_plane(&[c], tol) {
        let n = normalize(pl_n);
        if let Some(un) = user_n {
            if dot(un, n).abs() < 1.0 - 1e-6 {
                return fail_hint(
                    "BAD_NORMAL",
                    "offset_curve: normal is not perpendicular to the curve's plane.",
                    "Omit normal to use the curve's plane.",
                );
            }
        }
        n
    } else {
        let [d0, d1] = curve_domain(c);
        let a = curve_point(c, d0);
        let axis = normalize(sub(curve_point(c, d1), a));
        let straight = length(axis) > 0.0
            && [0.25, 0.5, 0.75].iter().all(|&f| {
                let q = sub(curve_point(c, d0 + (d1 - d0) * f), a);
                length(sub(q, scale(axis, dot(q, axis)))) < tol
            });
        if !straight {
            return fail_hint(
                "NOT_PLANAR",
                format!("offset_curve: the curve is not planar within tolerance {tol}."),
                "Offset requires a planar curve; project the curve onto a plane first.",
            );
        }
        let hint_n = user_n.unwrap_or(if axis[2].abs() > 0.99 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        });
        normalize(cross(axis, cross(hint_n, axis)))
    };

    let t = curve_closest_param(c, direction_point);
    let p = curve_point(c, t);
    let tan = tangent_at(c, t);
    let side = if dot(sub(direction_point, p), cross(plane_n, tan)) >= 0.0 {
        1.0
    } else {
        -1.0
    };

    let curves = offset_planar_curve(c, side * distance, plane_n, corner, tol)?;
    if curves.is_empty() {
        return fail_hint(
            "OFFSET_FAILED",
            format!("offset_curve: nothing is left of the offset at distance {distance}."),
            "The curve is narrower than twice the offset distance on that side; use a smaller distance.",
        );
    }
    Ok(curves)
}

// ---------------------------------------------------------------- Surface Offset

struct SurfaceSample {
    p: Vec3,
    n: Vec3,
}

fn samples_of_surface(s: &SurfaceData, n: usize) -> Vec<SurfaceSample> {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let mut out = Vec::with_capacity(n * n);
    for i in 0..n {
        let u = u0 + ((u1 - u0) * (i as f64 + 0.37)) / n as f64;
        for j in 0..n {
            let v = v0 + ((v1 - v0) * (j as f64 + 0.61)) / n as f64;
            out.push(SurfaceSample {
                p: surface_point(s, u, v),
                n: safe_normal(s, u, v),
            });
        }
    }
    out
}

fn surface_size(s: &SurfaceData) -> f64 {
    let pts: Vec<Vec3> = s
        .cv
        .iter()
        .flat_map(|row| row.iter().map(|&h| from_homogeneous(h)))
        .collect();
    if pts.is_empty() {
        return 1.0;
    }
    let mut d = 0.0_f64;
    for p in &pts {
        d = d.max(length(sub(*p, pts[0])));
    }
    if d > 0.0 {
        d
    } else {
        1.0
    }
}

fn map_surface_points<F: Fn(Vec3) -> Vec3>(s: &SurfaceData, f: F) -> SurfaceData {
    SurfaceData {
        degree_u: s.degree_u,
        degree_v: s.degree_v,
        knots_u: s.knots_u.clone(),
        knots_v: s.knots_v.clone(),
        cv: s
            .cv
            .iter()
            .map(|row| {
                row.iter()
                    .map(|&h| {
                        let q = f(from_homogeneous(h));
                        to_homogeneous(q, h[3])
                    })
                    .collect()
            })
            .collect(),
    }
}

/// Exact offset for planes, spheres, and circular cylinders (preserving rational weights and knot domains).
fn exact_offset_surface(s: &SurfaceData, d: f64) -> NurbsResult<Option<SurfaceData>> {
    let sm = samples_of_surface(s, 6);
    let eps = 1e-9 * surface_size(s);

    // 1. Plane: constant normal across samples and all control points coplanar.
    let n0 = sm[0].n;
    if sm.iter().all(|x| length(sub(x.n, n0)) < 1e-12)
        && s.cv
            .iter()
            .flat_map(|r| r.iter())
            .all(|&h| dot(sub(from_homogeneous(h), sm[0].p), n0).abs() < eps)
    {
        return Ok(Some(map_surface_points(s, |p| add(p, scale(n0, d)))));
    }

    // 2. Constant signed radius R: p - R * n is a fixed point (sphere) or lies on a line (cylinder).
    let mut r_signed = f64::NAN;
    for x in sm.iter().skip(1) {
        let dn = sub(sm[0].n, x.n);
        if dot(dn, dn) > 1e-6 {
            r_signed = dot(sub(sm[0].p, x.p), dn) / dot(dn, dn);
            break;
        }
    }
    if !r_signed.is_finite() || r_signed.abs() < eps {
        return Ok(None);
    }

    let centers: Vec<Vec3> = sm.iter().map(|x| sub(x.p, scale(x.n, r_signed))).collect();
    if !sm
        .iter()
        .zip(&centers)
        .all(|(x, &c)| (length(sub(x.p, c)) - r_signed.abs()).abs() < eps)
    {
        return Ok(None);
    }

    let k = (r_signed + d) / r_signed;
    if k <= 1e-12 {
        return fail_hint(
            "OFFSET_FAILED",
            format!("offset_surface: offset {d} collapses surface of signed radius {r_signed}."),
            "Use a smaller inward offset distance.",
        );
    }

    let c0 = centers[0];
    // Sphere: all centers coincide at c0.
    if centers.iter().all(|&c| length(sub(c, c0)) < eps) {
        return Ok(Some(map_surface_points(s, |p| {
            add(c0, scale(sub(p, c0), k))
        })));
    }

    // Cylinder: all centers lie on one axis line.
    let mut far = c0;
    for &c in &centers {
        if length(sub(c, c0)) > length(sub(far, c0)) {
            far = c;
        }
    }
    let axis = normalize(sub(far, c0));
    let off_axis = |c: Vec3| -> Vec3 {
        let r = sub(c, c0);
        sub(r, scale(axis, dot(r, axis)))
    };
    if !centers.iter().all(|&c| length(off_axis(c)) < eps) {
        return Ok(None);
    }

    Ok(Some(map_surface_points(s, |p| {
        let r = sub(p, c0);
        let along = scale(axis, dot(r, axis));
        add(add(c0, along), scale(sub(r, along), k))
    })))
}

struct GridBreaks {
    ts: Vec<f64>,
    breaks: Vec<usize>,
}

fn span_grid(knots: &[f64], a: f64, b: f64, per: usize) -> GridBreaks {
    let ks: Vec<f64> = distinct_knots(knots)
        .into_iter()
        .filter(|&k| k >= a && k <= b)
        .collect();
    let mut ts = Vec::new();
    let mut breaks = vec![0usize];
    for i in 0..ks.len().saturating_sub(1) {
        for j in 0..per {
            ts.push(ks[i] + ((ks[i + 1] - ks[i]) * j as f64) / per as f64);
        }
        // Double interior knots (e.g. rational arcs) are only C0 in parameter; fit each smooth span separately.
        if i + 2 < ks.len() && multiplicity(knots, ks[i + 1]) >= 2 {
            breaks.push(ts.len());
        }
    }
    ts.push(b);
    breaks.push(ts.len() - 1);
    GridBreaks { ts, breaks }
}

struct PiecewiseFit {
    cv: Vec<Vec<f64>>,
    knots: Vec<f64>,
    degree: usize,
}

fn piecewise_cubic(
    points: &[Vec<f64>],
    params: &[f64],
    breaks: &[usize],
) -> NurbsResult<PiecewiseFit> {
    let pieces: Vec<[usize; 2]> = breaks.windows(2).map(|w| [w[0], w[1]]).collect();
    let p = pieces
        .iter()
        .map(|&[a, e]| e - a)
        .min()
        .unwrap_or(1)
        .min(3)
        .max(1);
    let mut cv: Vec<Vec<f64>> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();

    for (k, &[a, e]) in pieces.iter().enumerate() {
        let pts = &points[a..=e];
        let t0 = params[a];
        let t1 = params[e];
        let local: Vec<f64> = params[a..=e].iter().map(|&t| (t - t0) / (t1 - t0)).collect();
        let kl = averaged_knots(&local, p);
        let c = interpolate(pts, p, &local, &kl)?;
        let map = |x: f64| t0 + x * (t1 - t0);
        if k == 0 {
            knots.extend(kl[..kl.len() - p - 1].iter().map(|&x| map(x)));
            cv.extend(c);
        } else {
            knots.extend(kl[p + 1..kl.len() - p - 1].iter().map(|&x| map(x)));
            cv.extend(c.into_iter().skip(1));
        }
        let mult = if k + 1 == pieces.len() { p + 1 } else { p };
        for _ in 0..mult {
            knots.push(t1);
        }
    }

    Ok(PiecewiseFit {
        cv,
        knots,
        degree: p,
    })
}

fn fit_offset_surface(s: &SurfaceData, d: f64, tol: f64) -> NurbsResult<SurfaceData> {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let off = |u: f64, v: f64| -> Vec3 { add(surface_point(s, u, v), scale(safe_normal(s, u, v), d)) };

    let mut per = 4usize;
    loop {
        let per_u = if s.degree_u == 1 { (per / 4).max(1) } else { per };
        let per_v = if s.degree_v == 1 { (per / 4).max(1) } else { per };
        let gu = span_grid(&s.knots_u, u0, u1, per_u);
        let gv = span_grid(&s.knots_v, v0, v1, per_v);
        let us = &gu.ts;
        let vs = &gv.ts;
        let nu01: Vec<f64> = us.iter().map(|&u| (u - u0) / (u1 - u0)).collect();
        let nv01: Vec<f64> = vs.iter().map(|&v| (v - v0) / (v1 - v0)).collect();

        let mut ku: Vec<f64> = Vec::new();
        let mut pu = 3usize;
        let mut rows: Vec<Vec<f64>> = Vec::with_capacity(vs.len());
        for &v in vs {
            let row_pts: Vec<Vec<f64>> = us
                .iter()
                .map(|&u| {
                    let q = off(u, v);
                    vec![q[0], q[1], q[2]]
                })
                .collect();
            let r = piecewise_cubic(&row_pts, &nu01, &gu.breaks)?;
            ku = r.knots;
            pu = r.degree;
            rows.push(r.cv.into_iter().flatten().collect());
        }

        let cols = piecewise_cubic(&rows, &nv01, &gv.breaks)?;
        let pv = cols.degree;
        let nu = rows[0].len() / 3;
        let mut cv: Vec<Vec<Vec4>> = Vec::with_capacity(nu);
        for i in 0..nu {
            cv.push(
                cols.cv
                    .iter()
                    .map(|r| [r[3 * i], r[3 * i + 1], r[3 * i + 2], 1.0])
                    .collect(),
            );
        }

        let fit = SurfaceData {
            degree_u: pu,
            degree_v: pv,
            knots_u: ku.into_iter().map(|k| u0 + k * (u1 - u0)).collect(),
            knots_v: cols.knots.into_iter().map(|k| v0 + k * (v1 - v0)).collect(),
            cv,
        };

        let mut worst = 0.0_f64;
        for wu in us.windows(2) {
            if worst > tol * 0.5 {
                break;
            }
            let u = (wu[0] + wu[1]) * 0.5;
            for wv in vs.windows(2) {
                let v = (wv[0] + wv[1]) * 0.5;
                worst = worst.max(length(sub(surface_point(&fit, u, v), off(u, v))));
            }
        }
        if worst <= tol * 0.5 || us.len() * vs.len() > 40_000 {
            return Ok(fit);
        }
        per *= 2;
    }
}

/// Offset a NURBS surface by `distance` along its unit normal (`Su × Sv`).
/// Exact for planes, spheres, and circular cylinders; adaptive C0-at-creases bicubic refit across
/// knot spans within `tol` for general freeform surfaces. Parameterization is preserved, so any
/// parameter-space trim [`Region`] carries over unchanged.
pub fn offset_surface(s: &SurfaceData, distance: f64, tol: f64) -> NurbsResult<SurfaceData> {
    if !(distance.abs() > tol && distance.is_finite()) {
        return fail(
            "BAD_DISTANCE",
            format!("offset_surface: distance {distance} is not larger than tolerance {tol}."),
        );
    }
    if let Some(exact) = exact_offset_surface(s, distance)? {
        return Ok(exact);
    }
    fit_offset_surface(s, distance, tol)
}

// ---------------------------------------------------------------- Side Walls for Solid Offset

fn refine_uv_loop(s: &SurfaceData, loop_pts: &[Vec2], tol: f64) -> Vec<Vec2> {
    if loop_pts.is_empty() {
        return Vec::new();
    }
    fn seg(s: &SurfaceData, a: Vec2, b: Vec2, depth: usize, tol: f64, out: &mut Vec<Vec2>) {
        let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        let pa = surface_point(s, a[0], a[1]);
        let pb = surface_point(s, b[0], b[1]);
        let pm = surface_point(s, m[0], m[1]);
        let chord = length(sub(pm, scale(add(pa, pb), 0.5)));
        if depth < 12 && chord > tol * 0.25 {
            seg(s, a, m, depth + 1, tol, out);
            seg(s, m, b, depth + 1, tol, out);
        } else {
            out.push(a);
        }
    }
    let mut out = Vec::new();
    for i in 0..loop_pts.len() {
        seg(s, loop_pts[i], loop_pts[(i + 1) % loop_pts.len()], 0, tol, &mut out);
    }
    out.push(loop_pts[0]);
    out
}

fn ruled_strip(a: &SurfaceData, b: &SurfaceData, uv: &[Vec2]) -> Option<SurfaceData> {
    let pa: Vec<Vec3> = uv.iter().map(|&q| surface_point(a, q[0], q[1])).collect();
    let pb: Vec<Vec3> = uv.iter().map(|&q| surface_point(b, q[0], q[1])).collect();
    if pa.iter().zip(&pb).all(|(&p, &q)| length(sub(p, q)) < 1e-12) {
        return None;
    }
    let mut knots = Vec::with_capacity(pa.len() + 2);
    knots.extend_from_slice(&[0.0, 0.0]);
    for i in 1..pa.len() {
        let prev = *knots.last().unwrap();
        knots.push(prev + length(sub(pa[i], pa[i - 1])).max(1e-12));
    }
    knots.push(*knots.last().unwrap());
    Some(SurfaceData {
        degree_u: 1,
        degree_v: 1,
        knots_u: knots,
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
        cv: pa
            .into_iter()
            .zip(pb)
            .map(|(p, q)| vec![to_homogeneous(p, 1.0), to_homogeneous(q, 1.0)])
            .collect(),
    })
}

/// Ruled side walls closing the gap between `base` and `offset` (sharing optional `trim`).
/// Skips pole edges and closed seams automatically.
pub fn offset_surface_walls(
    base: &SurfaceData,
    offset: &SurfaceData,
    trim: Option<&Region>,
    tol: f64,
) -> NurbsResult<Vec<SurfaceData>> {
    if let Some(r) = trim {
        let mut walls = Vec::new();
        for loop_pts in std::iter::once(&r.outer).chain(r.holes.iter()) {
            let refined = refine_uv_loop(base, loop_pts, tol);
            if let Some(s) = ruled_strip(base, offset, &refined) {
                walls.push(s);
            }
        }
        return Ok(walls);
    }

    let iso_side = |s: &SurfaceData, side: usize| -> CurveData {
        let nu = s.cv.len();
        let nv = s.cv[0].len();
        match side {
            0 => CurveData {
                degree: s.degree_v,
                knots: s.knots_v.clone(),
                cv: s.cv[0].clone(),
            },
            1 => CurveData {
                degree: s.degree_v,
                knots: s.knots_v.clone(),
                cv: s.cv[nu - 1].clone(),
            },
            2 => CurveData {
                degree: s.degree_u,
                knots: s.knots_u.clone(),
                cv: s.cv.iter().map(|row| row[0]).collect(),
            },
            _ => CurveData {
                degree: s.degree_u,
                knots: s.knots_u.clone(),
                cv: s.cv.iter().map(|row| row[nv - 1]).collect(),
            },
        }
    };

    let same_cv = |p: &[Vec4], q: &[Vec4]| -> bool {
        p.len() == q.len()
            && p.iter()
                .zip(q)
                .all(|(&hp, &hq)| length(sub(from_homogeneous(hp), from_homogeneous(hq))) < tol)
    };

    let mut walls = Vec::new();
    for side in 0..4 {
        let ia = iso_side(base, side);
        let pts: Vec<Vec3> = ia.cv.iter().map(|&h| from_homogeneous(h)).collect();
        if pts.iter().all(|&p| length(sub(p, pts[0])) < tol) {
            continue; // Pole edge
        }
        let opp = iso_side(base, side ^ 1);
        let mut opp_rev = opp.cv.clone();
        opp_rev.reverse();
        if same_cv(&ia.cv, &opp.cv) || same_cv(&ia.cv, &opp_rev) {
            continue; // Closed seam
        }
        let ib = iso_side(offset, side);
        walls.push(loft(
            &[ia, ib],
            LoftOptions {
                degree: 1,
                ..LoftOptions::default()
            },
        )?);
    }
    Ok(walls)
}
