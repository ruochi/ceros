//! Direct face-surgery rolling-ball edge fillets on B-Rep solids (`fillet_edge`, `fillet_solid_edges`),
//! supporting index, 3D point, `All`, and AI-friendly semantic edge selectors (`"top"`, `"bottom"`,
//! `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, and `+`/`&` combinations).

use std::collections::{BTreeSet, HashMap, HashSet};

use ceros_core::construct::{bilinear_surface, loft, LoftOptions};
use ceros_core::curve::CurveData;
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::fillet::{dist_to_points, fillet_surface_from_spine, rolling_ball_spines, FilletSpine};
use ceros_core::geom2d::{dist_to_region_boundary, map_region, point_in_region};
use ceros_core::intersect::{intersect_surfaces, SsiBranch};
use ceros_core::measure::surface_closest_param;
use ceros_core::surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_point, SurfaceData,
};
use ceros_core::vec::{add, cross, dot, length, normalize, scale, sub, to_homogeneous, Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::brep::{
    clip_branch, face_region, face_sample, is_closed_solid, orient_outward, outward_signs,
    planar_faces, solid_mesh, split_face, Cut,
};
use crate::objects::{curve_through, NurbsCurve, NurbsSurface};
use crate::topo::{brep_topology, TrimType};

// ---------------------------------------------------------------- B-Rep Edge Extraction

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum EdgeKind {
    Mated,
    Naked,
    Seam,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepEdge {
    pub faces: Vec<usize>,
    pub points: Vec<Vec3>,
    pub closed: bool,
    pub kind: EdgeKind,
}

/// Extract all topological edges of `faces` in canonical B-Rep export order.
pub fn brep_edges(faces: &[NurbsSurface], tol: f64) -> Vec<BrepEdge> {
    let b = brep_topology(faces, tol, true);
    b.edges
        .iter()
        .map(|e| {
            let fs: Vec<usize> = e.trims.iter().map(|&t| b.loops[b.trims[t].loop_idx].face).collect();
            let seam = e.trims.iter().any(|&t| b.trims[t].trim_type == TrimType::Seam);
            let points: Vec<Vec3> = b.c3[e.c3]
                .cv
                .iter()
                .map(|p| [p[0], p[1], p[2]])
                .collect();
            BrepEdge {
                faces: fs.clone(),
                closed: e.vertices[0] == e.vertices[1] && points.len() > 2,
                points,
                kind: if seam {
                    EdgeKind::Seam
                } else if fs.len() >= 2 {
                    EdgeKind::Mated
                } else {
                    EdgeKind::Naked
                },
            }
        })
        .collect()
}

/// Duplicate all B-Rep edges of `faces` as fitted 3D [`NurbsCurve`]s in canonical edge-index order.
pub fn duplicate_edge_curves(faces: &[NurbsSurface], tol: f64) -> NurbsResult<Vec<NurbsCurve>> {
    brep_edges(faces, tol)
        .into_iter()
        .enumerate()
        .map(|(i, e)| curve_through(format!("edge-{i}"), &e.points))
        .collect()
}

// ---------------------------------------------------------------- Polyline & Spine Helpers

fn cumulative(pts: &[Vec3]) -> Vec<f64> {
    let mut acc = Vec::with_capacity(pts.len());
    acc.push(0.0);
    for i in 1..pts.len() {
        acc.push(acc[i - 1] + length(sub(pts[i], pts[i - 1])));
    }
    acc
}

fn project_arc_len(pts: &[Vec3], acc: &[f64], p: Vec3) -> (f64, f64) {
    let mut best_s = 0.0;
    let mut best_d = f64::INFINITY;
    for i in 0..pts.len().saturating_sub(1) {
        let ab = sub(pts[i + 1], pts[i]);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 {
            (dot(sub(p, pts[i]), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = length(sub(p, add(pts[i], scale(ab, t))));
        if d < best_d {
            best_d = d;
            best_s = acc[i] + t * (acc[i + 1] - acc[i]);
        }
    }
    (best_s, best_d)
}

fn midpoint_of(pts: &[Vec3]) -> (Vec3, Vec3) {
    if pts.len() < 2 {
        return (pts.first().copied().unwrap_or([0.0; 3]), [0.0, 0.0, 1.0]);
    }
    let acc = cumulative(pts);
    let half = *acc.last().unwrap() * 0.5;
    let mut i = 0usize;
    while i + 2 < acc.len() && acc[i + 1] < half {
        i += 1;
    }
    let seg_len = acc[i + 1] - acc[i];
    let f = if seg_len > 0.0 {
        (half - acc[i]) / seg_len
    } else {
        0.0
    };
    let d = sub(pts[i + 1], pts[i]);
    (add(pts[i], scale(d, f)), normalize(d))
}

#[derive(Clone, Copy)]
struct Station {
    c: Vec3,
    a: Vec3,
    b: Vec3,
    ua: Vec2,
    ub: Vec2,
}

#[inline]
fn lerp2(p: Vec2, q: Vec2, f: f64) -> Vec2 {
    [p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f]
}

#[inline]
fn lerp3(p: Vec3, q: Vec3, f: f64) -> Vec3 {
    [
        p[0] + (q[0] - p[0]) * f,
        p[1] + (q[1] - p[1]) * f,
        p[2] + (q[2] - p[2]) * f,
    ]
}

fn stations_of(sp: &FilletSpine) -> Vec<Station> {
    (0..sp.centers.len())
        .map(|i| Station {
            c: sp.centers[i],
            a: sp.on_a[i],
            b: sp.on_b[i],
            ua: sp.uv_a[i],
            ub: sp.uv_b[i],
        })
        .collect()
}

fn mix_station(s: Station, t: Station, f: f64) -> Station {
    Station {
        c: lerp3(s.c, t.c, f),
        a: lerp3(s.a, t.a, f),
        b: lerp3(s.b, t.b, f),
        ua: lerp2(s.ua, t.ua, f),
        ub: lerp2(s.ub, t.ub, f),
    }
}

fn clip_spine(st: &[Station], s0: f64, s1: f64) -> Vec<Station> {
    let cs: Vec<Vec3> = st.iter().map(|x| x.c).collect();
    let acc = cumulative(&cs);
    let total = *acc.last().unwrap();
    let at = |s: f64| -> Station {
        if s <= 0.0 {
            let f = if acc[1] > 0.0 { s / acc[1] } else { 0.0 };
            return mix_station(st[0], st[1], f);
        }
        if s >= total {
            let n = st.len();
            let seg = acc[n - 1] - acc[n - 2];
            return mix_station(st[n - 2], st[n - 1], if seg > 0.0 { 1.0 + (s - total) / seg } else { 1.0 });
        }
        let mut i = 0usize;
        while i + 2 < acc.len() && acc[i + 1] < s {
            i += 1;
        }
        let denom = if acc[i + 1] - acc[i] > 0.0 {
            acc[i + 1] - acc[i]
        } else {
            1.0
        };
        mix_station(st[i], st[i + 1], (s - acc[i]) / denom)
    };

    let mut out = vec![at(s0)];
    for (i, &s) in acc.iter().enumerate() {
        if s > s0 + 1e-12 && s < s1 - 1e-12 {
            out.push(st[i]);
        }
    }
    out.push(at(s1));

    let mut dense = vec![out[0]];
    let step = ((s1 - s0) / 16.0).max(1e-9);
    for w in out.windows(2) {
        let gap = length(sub(w[1].c, w[0].c));
        let k = ((gap / step).ceil() as usize).max(1);
        for j in 1..=k {
            dense.push(mix_station(w[0], w[1], j as f64 / k as f64));
        }
    }
    dense
}

fn to_spine(st: &[Station], closed: bool) -> FilletSpine {
    FilletSpine {
        centers: st.iter().map(|x| x.c).collect(),
        on_a: st.iter().map(|x| x.a).collect(),
        on_b: st.iter().map(|x| x.b).collect(),
        uv_a: st.iter().map(|x| x.ua).collect(),
        uv_b: st.iter().map(|x| x.ub).collect(),
        closed,
    }
}

fn in_fillet_zone(st: &[Station], p: Vec3, r: f64) -> bool {
    let cs: Vec<Vec3> = st.iter().map(|x| x.c).collect();
    let acc = cumulative(&cs);
    let (s, _) = project_arc_len(&cs, &acc, p);
    let mut i = 0usize;
    while i + 2 < acc.len() && acc[i + 1] < s {
        i += 1;
    }
    let denom = if acc[i + 1] - acc[i] > 0.0 {
        acc[i + 1] - acc[i]
    } else {
        1.0
    };
    let x = mix_station(st[i], st[i + 1], (s - acc[i]) / denom);
    let tan = normalize(sub(st[i + 1].c, st[i].c));
    let flat = |v: Vec3| sub(v, scale(tan, dot(v, tan)));
    let a = flat(sub(x.a, x.c));
    let b = flat(sub(x.b, x.c));
    let q = flat(sub(p, x.c));
    if length(q) < r * (1.0 + 1e-6) {
        return false;
    }
    let n = cross(a, b);
    dot(cross(a, q), n) >= 0.0 && dot(cross(q, b), n) >= 0.0
}

fn inside_face(s: &NurbsSurface, uv: Vec2) -> bool {
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    let nz = |q: Vec2| -> Vec2 { [(q[0] - u0) / (u1 - u0), (q[1] - v0) / (v1 - v0)] };
    let r = map_region(&face_region(s), nz);
    let q = nz(uv);
    point_in_region(q, &r) || dist_to_region_boundary(q, &r) < 1e-9
}

fn chain_of(edges: &[BrepEdge], picked: &BrepEdge, snap: f64) -> BrepEdge {
    let same = |f: &BrepEdge| -> bool {
        f.kind == EdgeKind::Mated
            && f.faces.len() == 2
            && f.faces.iter().all(|x| picked.faces.contains(x))
    };
    let mut skipped_self = false;
    let mut pool: Vec<&BrepEdge> = Vec::new();
    for f in edges {
        if !skipped_self && f == picked {
            skipped_self = true;
            continue;
        }
        if same(f) {
            pool.push(f);
        }
    }

    let mut pts = picked.points.clone();
    let near = |p: Vec3, q: Vec3| length(sub(p, q)) < snap;
    let mut grew = true;
    while grew && !(pts.len() > 2 && near(pts[0], *pts.last().unwrap())) {
        grew = false;
        for i in 0..pool.len() {
            let q = &pool[i].points;
            let end = *pts.last().unwrap();
            if near(end, q[0]) {
                pts.extend_from_slice(&q[1..]);
            } else if near(end, *q.last().unwrap()) {
                let mut rev = q.clone();
                rev.reverse();
                pts.extend_from_slice(&rev[1..]);
            } else if near(pts[0], *q.last().unwrap()) {
                let mut next = q[..q.len() - 1].to_vec();
                next.extend_from_slice(&pts);
                pts = next;
            } else if near(pts[0], q[0]) {
                let mut rev = q.clone();
                rev.reverse();
                let mut next = rev[..rev.len() - 1].to_vec();
                next.extend_from_slice(&pts);
                pts = next;
            } else {
                continue;
            }
            pool.remove(i);
            grew = true;
            break;
        }
    }
    let closed = picked.closed || (pts.len() > 2 && near(pts[0], *pts.last().unwrap()));
    BrepEdge {
        faces: picked.faces.clone(),
        points: pts,
        closed,
        kind: picked.kind,
    }
}

fn join_runs(runs: Vec<Vec<Station>>, snap: f64) -> Vec<Vec<Station>> {
    let mut pool: Vec<Vec<Station>> = runs.into_iter().filter(|r| r.len() >= 2).collect();
    let mut out = Vec::new();
    let near = |p: Station, q: Station| length(sub(p.c, q.c)) < snap;

    while !pool.is_empty() {
        let mut cur = pool.remove(0);
        let mut grew = true;
        while grew && !(cur.len() > 3 && near(cur[0], *cur.last().unwrap())) {
            grew = false;
            for i in 0..pool.len() {
                let q = &pool[i];
                let end = *cur.last().unwrap();
                if near(end, q[0]) {
                    cur.extend_from_slice(&q[1..]);
                } else if near(end, *q.last().unwrap()) {
                    let mut rev = q.clone();
                    rev.reverse();
                    cur.extend_from_slice(&rev[1..]);
                } else if near(cur[0], *q.last().unwrap()) {
                    let mut next = q[..q.len() - 1].to_vec();
                    next.extend_from_slice(&cur);
                    cur = next;
                } else if near(cur[0], q[0]) {
                    let mut rev = q.clone();
                    rev.reverse();
                    let mut next = rev[..rev.len() - 1].to_vec();
                    next.extend_from_slice(&cur);
                    cur = next;
                } else {
                    continue;
                }
                pool.remove(i);
                grew = true;
                break;
            }
        }
        out.push(cur);
    }
    out
}

fn faces_at(
    faces: &[NurbsSurface],
    edges: &[BrepEdge],
    v: Vec3,
    exclude: &[usize],
    snap: f64,
) -> Vec<usize> {
    let mut set = BTreeSet::new();
    for e in edges {
        if e.closed || e.points.is_empty() {
            continue;
        }
        let ends = [e.points[0], *e.points.last().unwrap()];
        if ends.iter().any(|&q| length(sub(q, v)) < snap) {
            for &f in &e.faces {
                if !exclude.contains(&f) && f < faces.len() {
                    set.insert(f);
                }
            }
        }
    }
    set.into_iter().collect()
}

fn plane_patch(origin: Vec3, normal: Vec3, fillet_srf: &NurbsSurface) -> NurbsResult<NurbsSurface> {
    let n = normalize(normal);
    let x = normalize(if n[0].abs() < 0.9 {
        cross(n, [1.0, 0.0, 0.0])
    } else {
        cross(n, [0.0, 1.0, 0.0])
    });
    let y = cross(n, x);
    let mut half = 1.0_f64;
    for p in fillet_srf.points() {
        half = half.max(length(sub(p, origin)));
    }
    half *= 1.5;
    let at = |a: f64, b: f64| -> Vec3 {
        add(origin, add(scale(x, a * half), scale(y, b * half)))
    };
    NurbsSurface::new(
        "fillet-end-plane",
        bilinear_surface(at(-1.0, -1.0), at(1.0, -1.0), at(1.0, 1.0), at(-1.0, 1.0)),
    )
}

fn solve_3x3(mut m: [[f64; 4]; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut piv = col;
        for r in (col + 1)..3 {
            if m[r][col].abs() > m[piv][col].abs() {
                piv = r;
            }
        }
        if !(m[piv][col].abs() > 1e-30) {
            return None;
        }
        m.swap(col, piv);
        let diag = m[col][col];
        for c in col..4 {
            m[col][c] /= diag;
        }
        for r in 0..3 {
            if r != col {
                let f = m[r][col];
                for c in col..4 {
                    m[r][c] -= f * m[col][c];
                }
            }
        }
    }
    Some([m[0][3], m[1][3], m[2][3]])
}

/// Damped Gauss-Newton solve of `A(u_a, v_a) = B(u_b, v_b)` with parameter `fixed_k` locked to `val`.
fn solve_locked_one(
    a: &SurfaceData,
    b: &SurfaceData,
    dom: &[[f64; 2]; 4],
    x0: [f64; 4],
    fixed_k: usize,
    val: f64,
    tol: f64,
) -> Option<[f64; 4]> {
    let mut x = x0;
    x[fixed_k] = val;
    let free: [usize; 3] = match fixed_k {
        0 => [1, 2, 3],
        1 => [0, 2, 3],
        2 => [0, 1, 3],
        _ => [0, 1, 2],
    };
    for _ in 0..30 {
        let da = surface_derivs(a, x[0], x[1], 1);
        let db = surface_derivs(b, x[2], x[3], 1);
        let f = sub(da[0][0], db[0][0]);
        if length(f) < tol * 1e-4 {
            return Some(x);
        }
        let cols = [da[1][0], da[0][1], scale(db[1][0], -1.0), scale(db[0][1], -1.0)];
        let jcols = [cols[free[0]], cols[free[1]], cols[free[2]]];
        let mut aug = [[0.0; 4]; 3];
        for r in 0..3 {
            for c in 0..3 {
                aug[r][c] = dot(jcols[r], jcols[c]) + if r == c { 1e-12 } else { 0.0 };
            }
            aug[r][3] = -dot(jcols[r], f);
        }
        let step = solve_3x3(aug)?;
        for (idx, &fk) in free.iter().enumerate() {
            x[fk] = (x[fk] + step[idx]).clamp(dom[fk][0], dom[fk][1]);
        }
        if step[0].abs() + step[1].abs() + step[2].abs() < 1e-14 {
            break;
        }
    }
    let pa = surface_point(a, x[0], x[1]);
    let pb = surface_point(b, x[2], x[3]);
    if length(sub(pa, pb)) < tol * 0.1 {
        Some(x)
    } else {
        None
    }
}

/// Damped Gauss-Newton solve of `A(u_a, v_a) = B(u_b, v_b)` locking `ka` (on `A`) and `kb` (on `B`).
fn solve_locked_two(
    a: &SurfaceData,
    b: &SurfaceData,
    dom: &[[f64; 2]; 4],
    x0: [f64; 4],
    ka: usize,
    val_a: f64,
    kb: usize,
    val_b: f64,
    tol: f64,
) -> Option<[f64; 4]> {
    let mut x = x0;
    x[ka] = val_a;
    x[kb] = val_b;
    let fa = if ka == 0 { 1 } else { 0 };
    let fb = if kb == 2 { 3 } else { 2 };
    for _ in 0..25 {
        let da = surface_derivs(a, x[0], x[1], 1);
        let db = surface_derivs(b, x[2], x[3], 1);
        let f = sub(da[0][0], db[0][0]);
        if length(f) < tol * 1e-4 {
            return Some(x);
        }
        let ca = if fa == 0 { da[1][0] } else { da[0][1] };
        let cb = scale(if fb == 2 { db[1][0] } else { db[0][1] }, -1.0);
        let a00 = dot(ca, ca) + 1e-14;
        let a01 = dot(ca, cb);
        let a11 = dot(cb, cb) + 1e-14;
        let det = a00 * a11 - a01 * a01;
        if !(det.abs() > 1e-28) {
            break;
        }
        let b0 = -dot(ca, f);
        let b1 = -dot(cb, f);
        let s0 = (a11 * b0 - a01 * b1) / det;
        let s1 = (a00 * b1 - a01 * b0) / det;
        x[fa] = (x[fa] + s0).clamp(dom[fa][0], dom[fa][1]);
        x[fb] = (x[fb] + s1).clamp(dom[fb][0], dom[fb][1]);
        if s0.abs() + s1.abs() < 1e-14 {
            break;
        }
    }
    let pa = surface_point(a, x[0], x[1]);
    let pb = surface_point(b, x[2], x[3]);
    if length(sub(pa, pb)) < tol * 0.1 {
        Some(x)
    } else {
        None
    }
}

/// Extend an open [`SsiBranch`] whose march stalled just short of a tangential boundary contact
/// (such as where two equal-radius rolling-ball fillets meet on a shared face) onto the exact boundary.
fn extend_ssi_branch_to_boundaries(
    br: &SsiBranch,
    a: &SurfaceData,
    b: &SurfaceData,
    tol: f64,
) -> SsiBranch {
    if br.closed || br.points.len() < 2 {
        return br.clone();
    }
    let dom = [
        surface_domain_u(a),
        surface_domain_v(a),
        surface_domain_u(b),
        surface_domain_v(b),
    ];

    let try_extend_end = |x_cur: [f64; 4], p_cur: Vec3, out_dir: Vec3| -> Vec<([f64; 4], Vec3)> {
        let on_wall = (0..4).any(|k| {
            let span = (dom[k][1] - dom[k][0]).max(1e-12);
            (x_cur[k] - dom[k][0]).abs() < span * 1e-6
                || (x_cur[k] - dom[k][1]).abs() < span * 1e-6
        });
        if on_wall {
            return Vec::new();
        }

        let mut near_a = Vec::new();
        let mut near_b = Vec::new();
        for k in 0..4 {
            let [lo, hi] = dom[k];
            let thr = (hi - lo) * 0.25;
            for bound in [lo, hi] {
                if (x_cur[k] - bound).abs() <= thr {
                    if k < 2 {
                        near_a.push((k, bound));
                    } else {
                        near_b.push((k, bound));
                    }
                }
            }
        }

        let mut best: Option<([f64; 4], Vec3, usize, f64)> = None;
        let mut consider = |cand: [f64; 4], lock_k: usize| {
            let pa = surface_point(a, cand[0], cand[1]);
            let pb = surface_point(b, cand[2], cand[3]);
            let q = scale(add(pa, pb), 0.5);
            let d = length(sub(q, p_cur));
            if d > tol * 1e-3
                && dot(sub(q, p_cur), out_dir) >= -tol
                && best.map_or(true, |(_, _, _, bd)| d < bd)
            {
                best = Some((cand, q, lock_k, d));
            }
        };

        for &(ka, ba) in &near_a {
            for &(kb, bb) in &near_b {
                if let Some(cand) = solve_locked_two(a, b, &dom, x_cur, ka, ba, kb, bb, tol) {
                    consider(cand, ka);
                }
            }
        }
        for &(k, bv) in near_a.iter().chain(near_b.iter()) {
            if let Some(cand) = solve_locked_one(a, b, &dom, x_cur, k, bv, tol) {
                consider(cand, k);
            }
        }

        let Some((end_x, end_q, lock_k, dist)) = best else {
            return Vec::new();
        };
        let steps = ((dist / (tol * 15.0)).ceil() as usize).clamp(1, 8);
        let mut chain = Vec::with_capacity(steps);
        let mut prev_x = x_cur;
        for s in 1..steps {
            let f = s as f64 / steps as f64;
            let target_val = x_cur[lock_k] + (end_x[lock_k] - x_cur[lock_k]) * f;
            if let Some(mid_x) = solve_locked_one(a, b, &dom, prev_x, lock_k, target_val, tol) {
                let mp = surface_point(a, mid_x[0], mid_x[1]);
                chain.push((mid_x, mp));
                prev_x = mid_x;
            }
        }
        chain.push((end_x, end_q));
        chain
    };

    let start_x = [br.uv_a[0][0], br.uv_a[0][1], br.uv_b[0][0], br.uv_b[0][1]];
    let start_dir = normalize(sub(br.points[0], br.points[1]));
    let head_ext = try_extend_end(start_x, br.points[0], start_dir);

    let last = br.points.len() - 1;
    let end_x = [
        br.uv_a[last][0],
        br.uv_a[last][1],
        br.uv_b[last][0],
        br.uv_b[last][1],
    ];
    let end_dir = normalize(sub(br.points[last], br.points[last - 1]));
    let tail_ext = try_extend_end(end_x, br.points[last], end_dir);

    if head_ext.is_empty() && tail_ext.is_empty() {
        return br.clone();
    }

    let total_len = head_ext.len() + br.points.len() + tail_ext.len();
    let mut points = Vec::with_capacity(total_len);
    let mut uv_a = Vec::with_capacity(total_len);
    let mut uv_b = Vec::with_capacity(total_len);

    for &(x, p) in head_ext.iter().rev() {
        points.push(p);
        uv_a.push([x[0], x[1]]);
        uv_b.push([x[2], x[3]]);
    }
    points.extend_from_slice(&br.points);
    uv_a.extend_from_slice(&br.uv_a);
    uv_b.extend_from_slice(&br.uv_b);
    for &(x, p) in &tail_ext {
        points.push(p);
        uv_a.push([x[0], x[1]]);
        uv_b.push([x[2], x[3]]);
    }

    SsiBranch {
        curve: br.curve.clone(),
        points,
        uv_a,
        uv_b,
        closed: false,
    }
}

/// Evaluate local dihedral convexity of a mated edge:
/// returns `Some(true)` for convex, `Some(false)` for concave, or `None` when faces meet smoothly.
pub fn edge_dihedral_convex(
    faces: &[NurbsSurface],
    outward: &[f64],
    edges: &[BrepEdge],
    picked: &BrepEdge,
    tol: f64,
) -> Option<bool> {
    if picked.kind != EdgeKind::Mated || picked.faces.len() != 2 || picked.faces[0] == picked.faces[1]
    {
        return None;
    }
    let edge = chain_of(edges, picked, tol * 10.0);
    let (ia, ib) = (edge.faces[0], edge.faces[1]);
    let a = &faces[ia];
    let b = &faces[ib];
    let (mid_p, mid_t) = midpoint_of(&edge.points);
    let uv_a = surface_closest_param(&a.data, mid_p);
    let uv_b = surface_closest_param(&b.data, mid_p);
    let n_a = scale(a.normal_at(uv_a[0], uv_a[1]), outward[ia]);
    let n_b = scale(b.normal_at(uv_b[0], uv_b[1]), outward[ib]);
    if length(cross(n_a, n_b)) < 1e-3 {
        return None;
    }
    let span = tol * 20.0;
    let mut into = normalize(cross(n_a, mid_t));
    if !inside_face(a, surface_closest_param(&a.data, add(mid_p, scale(into, span)))) {
        into = scale(into, -1.0);
    }
    Some(dot(n_b, into) < 0.0)
}

// ---------------------------------------------------------------- Single-Edge Rolling-Ball Surgery

/// Fillet a single mated edge `picked` of `faces` with rolling-ball radius `r`, returning the updated faces.
pub fn fillet_edge(
    faces: &[NurbsSurface],
    edges: &[BrepEdge],
    picked: &BrepEdge,
    r: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    if picked.kind != EdgeKind::Mated || picked.faces.len() != 2 || picked.faces[0] == picked.faces[1]
    {
        return fail(
            "BAD_EDGE",
            format!(
                "fillet_edge: edge is {}; only edges shared by two distinct faces can be filleted.",
                if picked.kind == EdgeKind::Seam {
                    "a seam of a closed surface"
                } else {
                    "not shared by two faces"
                }
            ),
        );
    }

    let snap = tol * 10.0;
    let edge = chain_of(edges, picked, snap);
    let (ia, ib) = (edge.faces[0], edge.faces[1]);
    let a = &faces[ia];
    let b = &faces[ib];
    let signs_ab = outward_signs(faces, &[a.clone(), b.clone()]);
    let (sa, sb) = (signs_ab[0], signs_ab[1]);

    let (mid_p, mid_t) = midpoint_of(&edge.points);
    let uv_a = surface_closest_param(&a.data, mid_p);
    let uv_b = surface_closest_param(&b.data, mid_p);
    let n_a = scale(a.normal_at(uv_a[0], uv_a[1]), sa);
    let n_b = scale(b.normal_at(uv_b[0], uv_b[1]), sb);
    if length(cross(n_a, n_b)) < 1e-3 {
        return fail(
            "SMOOTH_EDGE",
            "fillet_edge: the faces meet smoothly along this edge; there is nothing to fillet.",
        );
    }

    let span = (tol * 20.0).max(r * 0.05);
    let mut into = normalize(cross(n_a, mid_t));
    if !inside_face(a, surface_closest_param(&a.data, add(mid_p, scale(into, span)))) {
        into = scale(into, -1.0);
    }
    let convex = dot(n_b, into) < 0.0;
    let side = if convex { -1.0 } else { 1.0 };

    let raw_spines = rolling_ball_spines(&a.data, &b.data, r, side * sa, side * sb, tol)?;
    let runs = join_runs(raw_spines.iter().map(stations_of).collect(), snap);

    let mut best: Option<(Vec<Station>, f64)> = None;
    for run in runs {
        let cs: Vec<Vec3> = run.iter().map(|x| x.c).collect();
        let acc = cumulative(&cs);
        let (_, d) = project_arc_len(&cs, &acc, mid_p);
        if best.as_ref().map_or(true, |(_, bd)| d < *bd) {
            best = Some((run, d));
        }
    }
    let Some((mut st, best_d)) = best else {
        return fail_hint(
            "NO_FILLET",
            format!("fillet_edge: a ball of radius {r} does not fit along this edge."),
            "Try a smaller radius.",
        );
    };
    if best_d > r * 20.0 {
        return fail_hint(
            "NO_FILLET",
            format!("fillet_edge: a ball of radius {r} does not fit along this edge."),
            "Try a smaller radius.",
        );
    }

    let loops = st.len() > 3 && length(sub(st[0].c, st.last().unwrap().c)) < snap;
    let closed = edge.closed && loops;
    if edge.closed && !closed {
        return fail_hint(
            "NO_FILLET",
            format!("fillet_edge: the fillet of radius {r} does not run the whole closed edge."),
            "Try a smaller radius.",
        );
    }
    if closed {
        let first = st[0];
        let last = st.last_mut().unwrap();
        last.c = first.c;
        last.a = first.a;
        last.b = first.b;
    } else {
        if loops {
            let mut far = 0usize;
            for (i, s) in st.iter().enumerate() {
                if length(sub(s.c, mid_p)) > length(sub(st[far].c, mid_p)) {
                    far = i;
                }
            }
            let n_minus_1 = st.len() - 1;
            let mut reopened = st[far..n_minus_1].to_vec();
            reopened.extend_from_slice(&st[..=far]);
            st = reopened;
        }
        let cs: Vec<Vec3> = st.iter().map(|x| x.c).collect();
        let acc = cumulative(&cs);
        let (mut p0, _) = project_arc_len(&cs, &acc, edge.points[0]);
        let (mut p1, _) = project_arc_len(&cs, &acc, *edge.points.last().unwrap());
        if p0 > p1 {
            st.reverse();
            let cs2: Vec<Vec3> = st.iter().map(|x| x.c).collect();
            let acc2 = cumulative(&cs2);
            p0 = project_arc_len(&cs2, &acc2, edge.points[0]).0;
            p1 = project_arc_len(&cs2, &acc2, *edge.points.last().unwrap()).0;
        }
        st = clip_spine(&st, p0 - 3.0 * r, p1 + 3.0 * r);
    }

    let fillet_data = fillet_surface_from_spine(&to_spine(&st, closed), tol)?;
    let fillet_srf = NurbsSurface::new("fillet-srf", fillet_data)?;
    let zone = |f: &NurbsSurface| in_fillet_zone(&st, face_sample(f).0, r);

    let cuts_on = |s: &NurbsSurface, is_a: bool| -> Vec<Cut> {
        let [u0, u1] = s.domain_u();
        let [v0, v1] = s.domain_v();
        let du = (u1 - u0) * 0.25;
        let dv = (v1 - v0) * 0.25;
        let mut out = Vec::new();
        let mut cur = Cut {
            uv: Vec::new(),
            pts: Vec::new(),
        };
        for x in &st {
            let uv = if is_a { x.ua } else { x.ub };
            let pt = if is_a { x.a } else { x.b };
            if let Some(&prev) = cur.uv.last() {
                if (uv[0] - prev[0]).abs() > du || (uv[1] - prev[1]).abs() > dv {
                    if cur.uv.len() >= 2 {
                        out.push(cur);
                    }
                    cur = Cut {
                        uv: Vec::new(),
                        pts: Vec::new(),
                    };
                }
            }
            cur.uv.push(uv);
            cur.pts.push(pt);
        }
        if cur.uv.len() >= 2 {
            out.push(cur);
        }
        out
    };

    let kept_a: Vec<NurbsSurface> = split_face(a, &cuts_on(a, true), tol)
        .into_iter()
        .filter(|f| !zone(f))
        .collect();
    let kept_b: Vec<NurbsSurface> = split_face(b, &cuts_on(b, false), tol)
        .into_iter()
        .filter(|f| !zone(f))
        .collect();
    if kept_a.is_empty() || kept_b.is_empty() {
        return fail_hint(
            "NO_FILLET",
            format!("fillet_edge: radius {r} is wider than a face along the edge."),
            "Try a smaller radius.",
        );
    }

    let mut removed: HashSet<usize> = HashSet::from([ia, ib]);
    let mut added: Vec<NurbsSurface> = Vec::new();
    added.extend(kept_a);
    added.extend(kept_b);
    let mut fillet_cuts: Vec<Cut> = Vec::new();

    if !closed {
        let mut convex_end_pieces: HashMap<usize, Vec<NurbsSurface>> = HashMap::new();
        for v in [edge.points[0], *edge.points.last().unwrap()] {
            let ends = faces_at(faces, edges, v, &[ia, ib], snap);
            let through = |target: &NurbsSurface| -> NurbsResult<(Vec<Cut>, Vec<Cut>)> {
                let mut on_f = Vec::new();
                let mut on_e = Vec::new();
                for raw_br in intersect_surfaces(&fillet_srf.data, &target.data, tol)? {
                    let br =
                        extend_ssi_branch_to_boundaries(&raw_br, &fillet_srf.data, &target.data, tol);
                    for piece in clip_branch(&br, &fillet_srf, target) {
                        on_f.push(Cut {
                            uv: piece.uv_a,
                            pts: piece.pts.clone(),
                        });
                        on_e.push(Cut {
                            uv: piece.uv_b,
                            pts: piece.pts,
                        });
                    }
                }
                Ok((on_f, on_e))
            };

            if convex {
                for ie in ends {
                    let current_frags = convex_end_pieces
                        .remove(&ie)
                        .unwrap_or_else(|| vec![faces[ie].clone()]);
                    let mut next_frags = Vec::new();
                    let mut hit_any = false;
                    for frag in current_frags {
                        let (on_f, on_e) = through(&frag)?;
                        if on_f.is_empty() {
                            next_frags.push(frag);
                        } else {
                            hit_any = true;
                            fillet_cuts.extend(on_f);
                            next_frags.extend(
                                split_face(&frag, &on_e, tol)
                                    .into_iter()
                                    .filter(|f| !zone(f)),
                            );
                        }
                    }
                    if hit_any {
                        removed.insert(ie);
                        convex_end_pieces.insert(ie, next_frags);
                    } else if removed.contains(&ie) {
                        convex_end_pieces.insert(ie, next_frags);
                    }
                }
            } else {
                if ends.is_empty() {
                    continue;
                }
                let e0 = &faces[ends[0]];
                let (pl_origin, raw_n, _) = face_sample(e0);
                let pl_normal = normalize(raw_n);
                let max_off = ends
                    .iter()
                    .flat_map(|&ie| faces[ie].points())
                    .map(|p| dot(sub(p, pl_origin), pl_normal).abs())
                    .fold(0.0_f64, f64::max);
                if max_off > tol {
                    return fail_hint(
                        "NOT_SUPPORTED",
                        "fillet_edge: a concave edge can only end on planar faces.",
                        "Fillet a convex edge, or end the concave edge on a flat face.",
                    );
                }
                let patch = plane_patch(pl_origin, pl_normal, &fillet_srf)?;
                let (on_f, on_e) = through(&patch)?;
                fillet_cuts.extend(on_f);
                for c in on_e {
                    let mut loop_pts = c.pts;
                    loop_pts.push(v);
                    let (caps, _) = planar_faces(&[loop_pts], tol);
                    added.extend(caps);
                }
            }
        }
        for (_, frags) in convex_end_pieces {
            added.extend(frags);
        }
    }

    let mut fillet_pieces = vec![fillet_srf.clone()];
    if !fillet_cuts.is_empty() {
        let center = st[st.len() / 2];
        let mid_contact = lerp3(center.a, center.b, 0.5);
        let probe_pt = add(center.c, scale(normalize(sub(mid_contact, center.c)), r));
        let [mu, mv] = surface_closest_param(&fillet_srf.data, probe_pt);
        fillet_pieces = split_face(&fillet_srf, &fillet_cuts, tol)
            .into_iter()
            .filter(|f| inside_face(f, [mu, mv]))
            .collect();
        if fillet_pieces.is_empty() {
            fillet_pieces = vec![fillet_srf.clone()];
        }
    }

    let mut out: Vec<NurbsSurface> = faces
        .iter()
        .enumerate()
        .filter_map(|(i, f)| if removed.contains(&i) { None } else { Some(f.clone()) })
        .collect();
    out.extend(added);
    out.extend(fillet_pieces);

    if is_closed_solid(faces, tol) {
        if !is_closed_solid(&out, tol) {
            return fail_hint(
                "FILLET_FAILED",
                format!("fillet_edge: the fillet of radius {r} did not close up with surrounding faces."),
                "Try a smaller radius, or fillet fewer edges at a time.",
            );
        }
        orient_outward(&mut out);
    }
    Ok(out)
}

// ---------------------------------------------------------------- Semantic & Multi-Edge Selectors

/// Flexible edge selector for [`pick_brep_edges`] and [`fillet_solid_edges`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum EdgeSelector {
    /// All mated sharp (non-smooth) edges of the solid.
    All,
    /// Specific edge index matching [`brep_edges`] / [`duplicate_edge_curves`].
    Index(usize),
    /// Mated edge closest to a 3D world point.
    Point(Vec3),
    /// Case-insensitive semantic query (`"all"`, `"top"`, `"bottom"`, `"vertical"`, `"horizontal"`,
    /// `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, or `+` / `&` intersections like `"top+convex"`).
    Semantic(String),
}

fn matches_semantic_token(
    tok: &str,
    edge: &BrepEdge,
    mid_p: Vec3,
    convex: bool,
    z_min: f64,
    z_max: f64,
    dz: f64,
    tol: f64,
) -> NurbsResult<bool> {
    let top_band = (dz * 0.08).max(tol * 50.0);
    let horiz_band = (dz * 0.03).max(tol * 20.0);
    let is_top = || mid_p[2] >= z_max - top_band;
    let is_bottom = || mid_p[2] <= z_min + top_band;
    let is_horizontal = || {
        let mut ez_min = f64::INFINITY;
        let mut ez_max = f64::NEG_INFINITY;
        for p in &edge.points {
            ez_min = ez_min.min(p[2]);
            ez_max = ez_max.max(p[2]);
        }
        (ez_max - ez_min) <= horiz_band
    };
    let is_vertical = || {
        if edge.closed || edge.points.len() < 2 {
            return false;
        }
        edge.points.windows(2).all(|w| {
            let d = sub(w[1], w[0]);
            let l = length(d);
            if l <= 1e-12 {
                true
            } else {
                (d[2].abs() / l) >= 0.85
            }
        })
    };

    match tok {
        "all" => Ok(true),
        "top" => Ok(is_top()),
        "bottom" => Ok(is_bottom()),
        "vertical" => Ok(is_vertical()),
        "horizontal" => Ok(is_horizontal()),
        "top_rim" | "top-rim" => Ok(is_top() && is_horizontal()),
        "bottom_rim" | "bottom-rim" => Ok(is_bottom() && is_horizontal()),
        "convex" => Ok(convex),
        "concave" => Ok(!convex),
        other => fail_hint(
            "BAD_EDGE_SELECTOR",
            format!("Unknown semantic edge selector token '{other}'."),
            "Supported tokens: all, top, bottom, vertical, horizontal, top_rim, bottom_rim, convex, concave (combine with '+' or '&').",
        ),
    }
}

/// Resolve [`EdgeSelector`]s against `faces` and `edges`, deduplicating seam-split chained edges.
pub fn pick_brep_edges(
    faces: &[NurbsSurface],
    edges: &[BrepEdge],
    selectors: &[EdgeSelector],
    tol: f64,
) -> NurbsResult<Vec<BrepEdge>> {
    let effective_selectors: &[EdgeSelector] = if selectors.is_empty() {
        &[EdgeSelector::All]
    } else {
        selectors
    };

    let needs_semantic = effective_selectors
        .iter()
        .any(|s| matches!(s, EdgeSelector::All | EdgeSelector::Semantic(_)));
    let (outward, z_min, z_max, dz) = if needs_semantic {
        let signs = outward_signs(faces, faces);
        let sm = solid_mesh(faces, Some(tol));
        let z0 = if sm.lo[2].is_finite() { sm.lo[2] } else { 0.0 };
        let z1 = if sm.hi[2].is_finite() { sm.hi[2] } else { 0.0 };
        (signs, z0, z1, (z1 - z0).max(tol))
    } else {
        (Vec::new(), 0.0, 0.0, tol)
    };

    let snap = tol * 10.0;
    let mut picked: Vec<BrepEdge> = Vec::new();
    let mut picked_chains: Vec<Vec<Vec3>> = Vec::new();

    let mut push_unique = |e: &BrepEdge| {
        let chained = chain_of(edges, e, snap);
        let (mid_p, _) = midpoint_of(&chained.points);
        if picked_chains
            .iter()
            .any(|pts| dist_to_points(mid_p, pts) < snap)
        {
            return;
        }
        picked_chains.push(chained.points);
        picked.push(e.clone());
    };

    for sel in effective_selectors {
        match sel {
            EdgeSelector::All => {
                for e in edges {
                    if edge_dihedral_convex(faces, &outward, edges, e, tol).is_some() {
                        push_unique(e);
                    }
                }
            }
            EdgeSelector::Index(idx) => {
                if *idx >= edges.len() {
                    return fail_hint(
                        "BAD_EDGE",
                        format!(
                            "pick_brep_edges: edge index {idx} is out of range (0..{}).",
                            edges.len().saturating_sub(1)
                        ),
                        "Edge indices follow brep_edges / duplicate_edge_curves.",
                    );
                }
                let e = &edges[*idx];
                if e.kind != EdgeKind::Mated {
                    return fail(
                        "BAD_EDGE",
                        format!(
                            "pick_brep_edges: edge {idx} is {}; only mated edges between two faces can be filleted.",
                            if e.kind == EdgeKind::Seam {
                                "a seam of a closed surface"
                            } else {
                                "a naked edge (only one face)"
                            }
                        ),
                    );
                }
                push_unique(e);
            }
            EdgeSelector::Point(p) => {
                let mut best: Option<(&BrepEdge, f64)> = None;
                for e in edges {
                    if e.kind != EdgeKind::Mated {
                        continue;
                    }
                    let d = dist_to_points(*p, &e.points);
                    if best.map_or(true, |(_, bd)| d < bd) {
                        best = Some((e, d));
                    }
                }
                let Some((e, _)) = best else {
                    return fail("BAD_EDGE", "pick_brep_edges: the object has no mated edges between two faces.");
                };
                push_unique(e);
            }
            EdgeSelector::Semantic(query) => {
                // First check if query lists explicit visual badge tags like `"E28"`, `"P1E28"`, `"E16,E17"`
                let comma_parts: Vec<String> = query
                    .split([',', '|'])
                    .map(|t| t.trim().to_ascii_lowercase())
                    .filter(|t| !t.is_empty())
                    .collect();
                let parse_edge_badge = |s: &str| -> Option<usize> {
                    if let Some(r) = s.strip_prefix("edge_").or_else(|| s.strip_prefix("edge")) {
                        return r.parse::<usize>().ok();
                    }
                    if let Some(r) = s.strip_prefix('e') {
                        if !r.is_empty() && r.chars().all(|c| c.is_ascii_digit()) {
                            return r.parse::<usize>().ok();
                        }
                    }
                    if let Some(r) = s.strip_prefix('p') {
                        if let Some((_, ep)) = r.split_once('e') {
                            if !ep.is_empty() && ep.chars().all(|c| c.is_ascii_digit()) {
                                return ep.parse::<usize>().ok();
                            }
                        }
                    }
                    None
                };
                if !comma_parts.is_empty() && comma_parts.iter().all(|p| parse_edge_badge(p).is_some()) {
                    for part in &comma_parts {
                        let idx = parse_edge_badge(part).unwrap();
                        if idx >= edges.len() {
                            return fail_hint(
                                "BAD_EDGE",
                                format!(
                                    "pick_brep_edges: edge badge '{part}' (index {idx}) is out of range (0..{}).",
                                    edges.len().saturating_sub(1)
                                ),
                                "Use an edge tag visible in `--style selectors` (`E0..En`).",
                            );
                        }
                        let e = &edges[idx];
                        if e.kind != EdgeKind::Mated {
                            return fail(
                                "BAD_EDGE",
                                format!("pick_brep_edges: edge E{idx} is not a two-face mated edge."),
                            );
                        }
                        push_unique(e);
                    }
                    continue;
                }

                let tokens: Vec<String> = query
                    .split(['+', '&'])
                    .map(|t| t.trim().to_ascii_lowercase())
                    .filter(|t| !t.is_empty())
                    .collect();
                if tokens.is_empty() {
                    return fail("BAD_EDGE_SELECTOR", "Empty semantic edge selector string.");
                }
                let mut matched_any = false;
                for e in edges {
                    let Some(convex) = edge_dihedral_convex(faces, &outward, edges, e, tol) else {
                        continue;
                    };
                    let chained = chain_of(edges, e, snap);
                    let (mid_p, _) = midpoint_of(&chained.points);
                    let mut all_ok = true;
                    for tok in &tokens {
                        if !matches_semantic_token(tok, &chained, mid_p, convex, z_min, z_max, dz, tol)? {
                            all_ok = false;
                            break;
                        }
                    }
                    if all_ok {
                        matched_any = true;
                        push_unique(e);
                    }
                }
                if !matched_any {
                    return fail_hint(
                        "NO_MATCHING_EDGES",
                        format!("pick_brep_edges: semantic selector '{query}' matched 0 sharp mated edges."),
                        "Inspect edges or try another selector such as 'all', 'top', 'bottom', 'vertical', 'horizontal', 'convex', or 'concave'.",
                    );
                }
            }
        }
    }

    Ok(picked)
}

/// Sequentially fillet all edges selected by `selectors` on `faces` with constant rolling-ball `radius`,
/// tracking edges by their 3D midpoints as face indices evolve after each surgery step.
pub fn fillet_solid_edges(
    faces: &[NurbsSurface],
    selectors: &[EdgeSelector],
    radius: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("fillet_solid_edges: radius must be > 0, got {radius}."));
    }
    let mut current: Vec<NurbsSurface> = faces.to_vec();
    let initial_edges = brep_edges(&current, tol);
    let selected = pick_brep_edges(&current, &initial_edges, selectors, tol)?;
    let marks: Vec<Vec3> = selected
        .iter()
        .map(|e| midpoint_of(&e.points).0)
        .collect();

    for m in marks {
        let now = brep_edges(&current, tol);
        let mut best: Option<(&BrepEdge, f64)> = None;
        for e in &now {
            if e.kind != EdgeKind::Mated {
                continue;
            }
            let d = dist_to_points(m, &e.points);
            if best.map_or(true, |(_, bd)| d < bd) {
                best = Some((e, d));
            }
        }
        let Some((picked_edge, dist)) = best else {
            return fail_hint(
                "FILLET_FAILED",
                format!(
                    "fillet_solid_edges: an earlier fillet consumed the edge near [{:.4}, {:.4}, {:.4}].",
                    m[0], m[1], m[2]
                ),
                "Use a smaller radius.",
            );
        };
        if dist > tol * 10.0 {
            return fail_hint(
                "FILLET_FAILED",
                format!(
                    "fillet_solid_edges: an earlier fillet consumed the edge near [{:.4}, {:.4}, {:.4}].",
                    m[0], m[1], m[2]
                ),
                "Use a smaller radius.",
            );
        }
        let picked_clone = picked_edge.clone();
        current = fillet_edge(&current, &now, &picked_clone, radius, tol)?;
    }

    Ok(current)
}

// ---------------------------------------------------------------- Solid Edge Chamfers

fn evenly_spaced_indices(pts: &[Vec3], count: usize) -> Vec<usize> {
    let acc = cumulative(pts);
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
    if !pts.is_empty() && out.last().copied() != Some(pts.len() - 1) {
        out.push(pts.len() - 1);
    }
    out
}

/// Construct a degree-1-across (`u`), cubic-along (`v`) ruled chamfer NURBS surface connecting
/// `sp.on_a` (`u = 0`) directly to `sp.on_b` (`u = 1`), adaptively refining stations within `tol`.
pub fn chamfer_surface_from_spine(sp: &FilletSpine, tol: f64) -> NurbsResult<SurfaceData> {
    let n0 = if sp.closed {
        sp.centers.len().saturating_sub(1)
    } else {
        sp.centers.len()
    };
    if n0 < 2 {
        return fail("TOO_FEW_POINTS", "chamfer_surface_from_spine: spine needs at least 2 stations.");
    }
    let c_pts = &sp.centers[..n0];
    let pa = &sp.on_a[..n0];
    let pb = &sp.on_b[..n0];

    let r = length(sub(pa[0], c_pts[0])).max(tol);
    let mut spine_len = 0.0;
    for w in c_pts.windows(2) {
        spine_len += length(sub(w[1], w[0]));
    }
    if sp.closed {
        spine_len += length(sub(c_pts[0], *c_pts.last().unwrap()));
    }

    let mut loop_pts = c_pts.to_vec();
    if sp.closed {
        loop_pts.push(c_pts[0]);
    }

    let min_sections = if sp.closed { 8 } else { 4 };
    let mut count = c_pts
        .len()
        .min(min_sections.max((spine_len / r).ceil() as usize + 1));

    loop {
        let mut idx = evenly_spaced_indices(&loop_pts, count);
        if sp.closed {
            idx.retain(|&i| i < c_pts.len());
        }
        let sections: Vec<CurveData> = idx
            .iter()
            .map(|&i| CurveData {
                degree: 1,
                knots: vec![0.0, 0.0, 1.0, 1.0],
                cv: vec![to_homogeneous(pa[i], 1.0), to_homogeneous(pb[i], 1.0)],
            })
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
        for w in idx.windows(2) {
            let mid = (w[0] + w[1]) / 2;
            if mid == w[0] || mid == w[1] {
                continue;
            }
            let target = lerp3(pa[mid], pb[mid], 0.5);
            let uv = surface_closest_param(&s, target);
            worst = worst.max(length(sub(surface_point(&s, uv[0], uv[1]), target)));
        }
        if worst <= tol {
            return Ok(s);
        }
        count = (count * 2).min(c_pts.len());
    }
}

/// Test whether `p` lies in the cut-off corner half-plane beyond the flat chamfer chord `a -- b`.
fn in_chamfer_zone(st: &[Station], p: Vec3) -> bool {
    let cs: Vec<Vec3> = st.iter().map(|x| x.c).collect();
    let acc = cumulative(&cs);
    let (s, _) = project_arc_len(&cs, &acc, p);
    let mut i = 0usize;
    while i + 2 < acc.len() && acc[i + 1] < s {
        i += 1;
    }
    let denom = if acc[i + 1] - acc[i] > 0.0 {
        acc[i + 1] - acc[i]
    } else {
        1.0
    };
    let x = mix_station(st[i], st[i + 1], (s - acc[i]) / denom);
    let tan = normalize(sub(st[i + 1].c, st[i].c));
    let flat = |v: Vec3| sub(v, scale(tan, dot(v, tan)));
    let a = flat(sub(x.a, x.c));
    let b = flat(sub(x.b, x.c));
    let q = flat(sub(p, x.c));

    // Chord `a -- b` has outward corner bisector `m_dir = a + b`; points on the sharp-corner side
    // of the chord satisfy `dot(q, m_dir) > dot(a, m_dir)` while lying in the sector `a..b`.
    let m_dir = add(a, b);
    let chord_level = dot(a, m_dir);
    if dot(q, m_dir) <= chord_level * (1.0 + 1e-6) {
        return false;
    }
    let n = cross(a, b);
    dot(cross(a, q), n) >= 0.0 && dot(cross(q, b), n) >= 0.0
}

/// Chamfer a single mated edge `picked` of `faces` with symmetric setback `distance` along both
/// adjacent faces, returning the updated closed B-Rep faces.
pub fn chamfer_edge(
    faces: &[NurbsSurface],
    edges: &[BrepEdge],
    picked: &BrepEdge,
    distance: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    if !(distance > 0.0 && distance.is_finite()) {
        return fail(
            "BAD_DISTANCE",
            format!("chamfer_edge: distance must be > 0, got {distance}."),
        );
    }
    if picked.kind != EdgeKind::Mated || picked.faces.len() != 2 || picked.faces[0] == picked.faces[1]
    {
        return fail(
            "BAD_EDGE",
            format!(
                "chamfer_edge: edge is {}; only edges shared by two distinct faces can be chamfered.",
                if picked.kind == EdgeKind::Seam {
                    "a seam of a closed surface"
                } else {
                    "not shared by two faces"
                }
            ),
        );
    }

    let snap = tol * 10.0;
    let edge = chain_of(edges, picked, snap);
    let (ia, ib) = (edge.faces[0], edge.faces[1]);
    let a = &faces[ia];
    let b = &faces[ib];
    let signs_ab = outward_signs(faces, &[a.clone(), b.clone()]);
    let (sa, sb) = (signs_ab[0], signs_ab[1]);

    let (mid_p, mid_t) = midpoint_of(&edge.points);
    let uv_a = surface_closest_param(&a.data, mid_p);
    let uv_b = surface_closest_param(&b.data, mid_p);
    let n_a = normalize(scale(a.normal_at(uv_a[0], uv_a[1]), sa));
    let n_b = normalize(scale(b.normal_at(uv_b[0], uv_b[1]), sb));
    if length(cross(n_a, n_b)) < 1e-3 {
        return fail(
            "SMOOTH_EDGE",
            "chamfer_edge: the faces meet smoothly along this edge; there is nothing to chamfer.",
        );
    }

    // Tangent ball radius giving symmetric setback `distance` along both faces:
    // r_ball = distance * tan(beta / 2) = distance * sqrt((1 + n_a · n_b) / (1 - n_a · n_b)).
    let c = dot(n_a, n_b).clamp(-0.999, 0.999);
    let r = distance * ((1.0 + c) / (1.0 - c)).max(1e-6).sqrt();

    let span = (tol * 20.0).max(r * 0.05);
    let mut into = normalize(cross(n_a, mid_t));
    if !inside_face(a, surface_closest_param(&a.data, add(mid_p, scale(into, span)))) {
        into = scale(into, -1.0);
    }
    let convex = dot(n_b, into) < 0.0;
    let side = if convex { -1.0 } else { 1.0 };

    let raw_spines = rolling_ball_spines(&a.data, &b.data, r, side * sa, side * sb, tol)?;
    let runs = join_runs(raw_spines.iter().map(stations_of).collect(), snap);

    let mut best: Option<(Vec<Station>, f64)> = None;
    for run in runs {
        let cs: Vec<Vec3> = run.iter().map(|x| x.c).collect();
        let acc = cumulative(&cs);
        let (_, d) = project_arc_len(&cs, &acc, mid_p);
        if best.as_ref().map_or(true, |(_, bd)| d < *bd) {
            best = Some((run, d));
        }
    }
    let Some((mut st, best_d)) = best else {
        return fail_hint(
            "NO_CHAMFER",
            format!("chamfer_edge: a chamfer of setback {distance} does not fit along this edge."),
            "Try a smaller distance.",
        );
    };
    if best_d > r * 20.0 {
        return fail_hint(
            "NO_CHAMFER",
            format!("chamfer_edge: a chamfer of setback {distance} does not fit along this edge."),
            "Try a smaller distance.",
        );
    }

    let loops = st.len() > 3 && length(sub(st[0].c, st.last().unwrap().c)) < snap;
    let closed = edge.closed && loops;
    if edge.closed && !closed {
        return fail_hint(
            "NO_CHAMFER",
            format!("chamfer_edge: the chamfer of distance {distance} does not run the whole closed edge."),
            "Try a smaller distance.",
        );
    }
    if closed {
        let first = st[0];
        let last = st.last_mut().unwrap();
        last.c = first.c;
        last.a = first.a;
        last.b = first.b;
    } else {
        if loops {
            let mut far = 0usize;
            for (i, s) in st.iter().enumerate() {
                if length(sub(s.c, mid_p)) > length(sub(st[far].c, mid_p)) {
                    far = i;
                }
            }
            let n_minus_1 = st.len() - 1;
            let mut reopened = st[far..n_minus_1].to_vec();
            reopened.extend_from_slice(&st[..=far]);
            st = reopened;
        }
        let cs: Vec<Vec3> = st.iter().map(|x| x.c).collect();
        let acc = cumulative(&cs);
        let (mut p0, _) = project_arc_len(&cs, &acc, edge.points[0]);
        let (mut p1, _) = project_arc_len(&cs, &acc, *edge.points.last().unwrap());
        if p0 > p1 {
            st.reverse();
            let cs2: Vec<Vec3> = st.iter().map(|x| x.c).collect();
            let acc2 = cumulative(&cs2);
            p0 = project_arc_len(&cs2, &acc2, edge.points[0]).0;
            p1 = project_arc_len(&cs2, &acc2, *edge.points.last().unwrap()).0;
        }
        st = clip_spine(&st, p0 - 3.0 * r, p1 + 3.0 * r);
    }

    let chamfer_data = chamfer_surface_from_spine(&to_spine(&st, closed), tol)?;
    let chamfer_srf = NurbsSurface::new("chamfer-srf", chamfer_data)?;
    let zone = |f: &NurbsSurface| in_chamfer_zone(&st, face_sample(f).0);

    let cuts_on = |s: &NurbsSurface, is_a: bool| -> Vec<Cut> {
        let [u0, u1] = s.domain_u();
        let [v0, v1] = s.domain_v();
        let du = (u1 - u0) * 0.25;
        let dv = (v1 - v0) * 0.25;
        let mut out = Vec::new();
        let mut cur = Cut {
            uv: Vec::new(),
            pts: Vec::new(),
        };
        for x in &st {
            let uv = if is_a { x.ua } else { x.ub };
            let pt = if is_a { x.a } else { x.b };
            if let Some(&prev) = cur.uv.last() {
                if (uv[0] - prev[0]).abs() > du || (uv[1] - prev[1]).abs() > dv {
                    if cur.uv.len() >= 2 {
                        out.push(cur);
                    }
                    cur = Cut {
                        uv: Vec::new(),
                        pts: Vec::new(),
                    };
                }
            }
            cur.uv.push(uv);
            cur.pts.push(pt);
        }
        if cur.uv.len() >= 2 {
            out.push(cur);
        }
        out
    };

    let kept_a: Vec<NurbsSurface> = split_face(a, &cuts_on(a, true), tol)
        .into_iter()
        .filter(|f| !zone(f))
        .collect();
    let kept_b: Vec<NurbsSurface> = split_face(b, &cuts_on(b, false), tol)
        .into_iter()
        .filter(|f| !zone(f))
        .collect();
    if kept_a.is_empty() || kept_b.is_empty() {
        return fail_hint(
            "NO_CHAMFER",
            format!("chamfer_edge: distance {distance} is wider than a face along the edge."),
            "Try a smaller distance.",
        );
    }

    let mut removed: HashSet<usize> = HashSet::from([ia, ib]);
    let mut added: Vec<NurbsSurface> = Vec::new();
    added.extend(kept_a);
    added.extend(kept_b);
    let mut chamfer_cuts: Vec<Cut> = Vec::new();

    if !closed {
        let mut convex_end_pieces: HashMap<usize, Vec<NurbsSurface>> = HashMap::new();
        for v in [edge.points[0], *edge.points.last().unwrap()] {
            let ends = faces_at(faces, edges, v, &[ia, ib], snap);
            let through = |target: &NurbsSurface| -> NurbsResult<(Vec<Cut>, Vec<Cut>)> {
                let mut on_f = Vec::new();
                let mut on_e = Vec::new();
                for raw_br in intersect_surfaces(&chamfer_srf.data, &target.data, tol)? {
                    let br = extend_ssi_branch_to_boundaries(
                        &raw_br,
                        &chamfer_srf.data,
                        &target.data,
                        tol,
                    );
                    for piece in clip_branch(&br, &chamfer_srf, target) {
                        on_f.push(Cut {
                            uv: piece.uv_a,
                            pts: piece.pts.clone(),
                        });
                        on_e.push(Cut {
                            uv: piece.uv_b,
                            pts: piece.pts,
                        });
                    }
                }
                Ok((on_f, on_e))
            };

            if convex {
                for ie in ends {
                    let current_frags = convex_end_pieces
                        .remove(&ie)
                        .unwrap_or_else(|| vec![faces[ie].clone()]);
                    let mut next_frags = Vec::new();
                    let mut hit_any = false;
                    for frag in current_frags {
                        let (on_f, on_e) = through(&frag)?;
                        if on_f.is_empty() {
                            next_frags.push(frag);
                        } else {
                            hit_any = true;
                            chamfer_cuts.extend(on_f);
                            next_frags.extend(
                                split_face(&frag, &on_e, tol)
                                    .into_iter()
                                    .filter(|f| !zone(f)),
                            );
                        }
                    }
                    if hit_any {
                        removed.insert(ie);
                        convex_end_pieces.insert(ie, next_frags);
                    } else if removed.contains(&ie) {
                        convex_end_pieces.insert(ie, next_frags);
                    }
                }
            } else {
                if ends.is_empty() {
                    continue;
                }
                let e0 = &faces[ends[0]];
                let (pl_origin, raw_n, _) = face_sample(e0);
                let pl_normal = normalize(raw_n);
                let max_off = ends
                    .iter()
                    .flat_map(|&ie| faces[ie].points())
                    .map(|p| dot(sub(p, pl_origin), pl_normal).abs())
                    .fold(0.0_f64, f64::max);
                if max_off > tol {
                    return fail_hint(
                        "NOT_SUPPORTED",
                        "chamfer_edge: a concave edge can only end on planar faces.",
                        "Chamfer a convex edge, or end the concave edge on a flat face.",
                    );
                }
                let patch = plane_patch(pl_origin, pl_normal, &chamfer_srf)?;
                let (on_f, on_e) = through(&patch)?;
                chamfer_cuts.extend(on_f);
                for c in on_e {
                    let mut loop_pts = c.pts;
                    loop_pts.push(v);
                    let (caps, _) = planar_faces(&[loop_pts], tol);
                    added.extend(caps);
                }
            }
        }
        for (_, frags) in convex_end_pieces {
            added.extend(frags);
        }
    }

    let mut chamfer_pieces = vec![chamfer_srf.clone()];
    if !chamfer_cuts.is_empty() {
        let center = st[st.len() / 2];
        let probe_pt = lerp3(center.a, center.b, 0.5);
        let [mu, mv] = surface_closest_param(&chamfer_srf.data, probe_pt);
        chamfer_pieces = split_face(&chamfer_srf, &chamfer_cuts, tol)
            .into_iter()
            .filter(|f| inside_face(f, [mu, mv]))
            .collect();
        if chamfer_pieces.is_empty() {
            chamfer_pieces = vec![chamfer_srf];
        }
    }

    let mut out: Vec<NurbsSurface> = faces
        .iter()
        .enumerate()
        .filter_map(|(i, f)| if removed.contains(&i) { None } else { Some(f.clone()) })
        .collect();
    out.extend(added);
    out.extend(chamfer_pieces);

    if is_closed_solid(faces, tol) {
        if !is_closed_solid(&out, tol) {
            return fail_hint(
                "CHAMFER_FAILED",
                format!("chamfer_edge: the chamfer of distance {distance} did not close up with surrounding faces."),
                "Try a smaller distance, or chamfer fewer edges at a time.",
            );
        }
        orient_outward(&mut out);
    }
    Ok(out)
}

/// Sequentially chamfer all edges selected by `selectors` on `faces` with symmetric setback `distance`,
/// tracking edges by their 3D midpoints across face surgeries.
pub fn chamfer_solid_edges(
    faces: &[NurbsSurface],
    selectors: &[EdgeSelector],
    distance: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    if !(distance > 0.0 && distance.is_finite()) {
        return fail(
            "BAD_DISTANCE",
            format!("chamfer_solid_edges: distance must be > 0, got {distance}."),
        );
    }
    let mut current: Vec<NurbsSurface> = faces.to_vec();
    let initial_edges = brep_edges(&current, tol);
    let selected = pick_brep_edges(&current, &initial_edges, selectors, tol)?;
    let marks: Vec<Vec3> = selected
        .iter()
        .map(|e| midpoint_of(&e.points).0)
        .collect();

    for m in marks {
        let now = brep_edges(&current, tol);
        let mut best: Option<(&BrepEdge, f64)> = None;
        for e in &now {
            if e.kind != EdgeKind::Mated {
                continue;
            }
            let d = dist_to_points(m, &e.points);
            if best.map_or(true, |(_, bd)| d < bd) {
                best = Some((e, d));
            }
        }
        let Some((picked_edge, dist)) = best else {
            return fail_hint(
                "CHAMFER_FAILED",
                format!(
                    "chamfer_solid_edges: an earlier chamfer consumed the edge near [{:.4}, {:.4}, {:.4}].",
                    m[0], m[1], m[2]
                ),
                "Use a smaller distance.",
            );
        };
        if dist > tol * 10.0 {
            return fail_hint(
                "CHAMFER_FAILED",
                format!(
                    "chamfer_solid_edges: an earlier chamfer consumed the edge near [{:.4}, {:.4}, {:.4}].",
                    m[0], m[1], m[2]
                ),
                "Use a smaller distance.",
            );
        }
        let picked_clone = picked_edge.clone();
        current = chamfer_edge(&current, &now, &picked_clone, distance, tol)?;
    }

    Ok(current)
}
