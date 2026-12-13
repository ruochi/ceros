//! Trimmed B-Rep solid kernel: face splitting along SSI curves, naked-edge detection, ray-parity
//! point-in-solid voting, outward shell orientation, exact NURBS booleans (including coplanar
//! faces and inner void shells), planar hole capping, and Brep splitting / trimming.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use ceros_core::arrange::split_region_default;
use ceros_core::bvh::TriBvh;
use ceros_core::construct::{bilinear_surface, extrude_straight, Plane};
use ceros_core::curve::CurveData;
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::geom2d::{
    closest_on_loop, dist_to_region_boundary, interior_point, map_region, orient, point_in_loop,
    point_in_region, region_area, segment_intersection, signed_area, Region,
};
use ceros_core::intersect::{intersect_surfaces, SsiBranch};
use ceros_core::knot_ops::{split_curve_at_creases, transform_curve};
use ceros_core::measure::surface_closest_param;
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::tessellate::{surface_grid_params, tessellate_surface};
use ceros_core::vec::{add, cross, dot, from_homogeneous, length, normalize, scale, sub, Vec2, Vec3};
use ceros_core::xform::translation;
use serde::{Deserialize, Serialize};

use crate::objects::{copy_region, curve_through, NurbsCurve, NurbsSurface};

// ---------------------------------------------------------------- Regions & Normalization

/// Return `s.trim` if trimmed, or its full `[u0, u1] × [v0, v1]` parameter rectangle (CCW).
pub fn face_region(s: &NurbsSurface) -> Region {
    if let Some(ref r) = s.trim {
        return copy_region(r);
    }
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    Region {
        outer: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
        holes: Vec::new(),
    }
}

struct Normalizer {
    u0: f64,
    du: f64,
    v0: f64,
    dv: f64,
}

impl Normalizer {
    fn new(s: &NurbsSurface) -> Self {
        let [u0, u1] = s.domain_u();
        let [v0, v1] = s.domain_v();
        Self {
            u0,
            du: u1 - u0,
            v0,
            dv: v1 - v0,
        }
    }

    #[inline]
    fn to(&self, p: Vec2) -> Vec2 {
        [(p[0] - self.u0) / self.du, (p[1] - self.v0) / self.dv]
    }

    #[inline]
    fn from(&self, p: Vec2) -> Vec2 {
        [self.u0 + p[0] * self.du, self.v0 + p[1] * self.dv]
    }
}

#[inline]
fn lerp2(a: Vec2, b: Vec2, f: f64) -> Vec2 {
    [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]
}

#[inline]
fn lerp3(a: Vec3, b: Vec3, f: f64) -> Vec3 {
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
    ]
}

// ---------------------------------------------------------------- Cuts & Face Splitting

/// Cutting polyline on one face: `(u, v)` parameters and matching 3D points.
#[derive(Debug, Clone, PartialEq)]
pub struct Cut {
    pub uv: Vec<Vec2>,
    pub pts: Vec<Vec3>,
}

/// Portion of an [`SsiBranch`] clipped to lie inside both faces' trim regions.
#[derive(Debug, Clone, PartialEq)]
pub struct Piece {
    pub pts: Vec<Vec3>,
    pub uv_a: Vec<Vec2>,
    pub uv_b: Vec<Vec2>,
}

fn collect_region_crossings(p: Vec2, q: Vec2, r: &Region, out: &mut Vec<f64>) {
    for loop_pts in std::iter::once(&r.outer).chain(r.holes.iter()) {
        for i in 0..loop_pts.len() {
            if let Some((ht, _)) =
                segment_intersection(p, q, loop_pts[i], loop_pts[(i + 1) % loop_pts.len()])
            {
                if ht > 1e-9 && ht < 1.0 - 1e-9 {
                    out.push(ht);
                }
            }
        }
    }
}

/// Keep the segments of `br` that lie inside both `a` and `b`'s trim regions,
/// splitting accurately at every trim boundary crossing of either face.
pub fn clip_branch(br: &SsiBranch, a: &NurbsSurface, b: &NurbsSurface) -> Vec<Piece> {
    if !a.is_trimmed() && !b.is_trimmed() {
        return vec![Piece {
            pts: br.points.clone(),
            uv_a: br.uv_a.clone(),
            uv_b: br.uv_b.clone(),
        }];
    }
    let ra = face_region(a);
    let rb = face_region(b);
    let na = Normalizer::new(a);
    let nb = Normalizer::new(b);
    let nra = map_region(&ra, |p| na.to(p));
    let nrb = map_region(&rb, |p| nb.to(p));

    let in_both = |pa: Vec2, pb: Vec2| -> bool {
        (point_in_region(pa, &nra) || dist_to_region_boundary(pa, &nra) < 1e-9)
            && (point_in_region(pb, &nrb) || dist_to_region_boundary(pb, &nrb) < 1e-9)
    };

    let mut pieces: Vec<Piece> = Vec::new();
    let n = br.points.len();
    if n < 2 {
        return pieces;
    }

    let mut cur: Option<Piece> = None;
    let mut ts: Vec<f64> = Vec::with_capacity(8);
    let mut ended_at_one = false;

    for i in 1..n {
        let pa0 = na.to(br.uv_a[i - 1]);
        let pa1 = na.to(br.uv_a[i]);
        let pb0 = nb.to(br.uv_b[i - 1]);
        let pb1 = nb.to(br.uv_b[i]);

        ts.clear();
        ts.push(0.0);
        ts.push(1.0);
        if a.is_trimmed() {
            collect_region_crossings(pa0, pa1, &nra, &mut ts);
        }
        if b.is_trimmed() {
            collect_region_crossings(pb0, pb1, &nrb, &mut ts);
        }
        ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));

        // Deduplicate closely spaced crossing fractions.
        let mut uniq: Vec<f64> = Vec::with_capacity(ts.len());
        for &t in &ts {
            if uniq.last().is_none_or(|&prev| t - prev > 1e-9) {
                uniq.push(t);
            }
        }
        if let Some(last) = uniq.last_mut() {
            *last = 1.0;
        }

        for w in uniq.windows(2) {
            let f0 = w[0];
            let f1 = w[1];
            if f1 - f0 <= 1e-9 {
                continue;
            }
            let fm = 0.5 * (f0 + f1);
            let sub_in = in_both(lerp2(pa0, pa1, fm), lerp2(pb0, pb1, fm));
            if sub_in {
                let p1 = lerp3(br.points[i - 1], br.points[i], f1);
                let ua1 = lerp2(br.uv_a[i - 1], br.uv_a[i], f1);
                let ub1 = lerp2(br.uv_b[i - 1], br.uv_b[i], f1);
                if let Some(ref mut c) = cur {
                    c.pts.push(p1);
                    c.uv_a.push(ua1);
                    c.uv_b.push(ub1);
                } else {
                    let p0 = lerp3(br.points[i - 1], br.points[i], f0);
                    let ua0 = lerp2(br.uv_a[i - 1], br.uv_a[i], f0);
                    let ub0 = lerp2(br.uv_b[i - 1], br.uv_b[i], f0);
                    cur = Some(Piece {
                        pts: vec![p0, p1],
                        uv_a: vec![ua0, ua1],
                        uv_b: vec![ub0, ub1],
                    });
                }
                ended_at_one = (1.0 - f1).abs() <= 1e-9 && i + 1 == n;
            } else {
                ended_at_one = false;
                if let Some(c) = cur.take() {
                    if c.pts.len() >= 2 {
                        pieces.push(c);
                    }
                }
            }
        }
    }

    if let Some(c) = cur {
        if c.pts.len() >= 2 {
            let starts_at_zero = !pieces.is_empty()
                && length(sub(pieces[0].pts[0], br.points[0])) <= 1e-9;
            if br.closed && starts_at_zero && ended_at_one {
                let first = &pieces[0];
                let mut merged_pts = c.pts;
                merged_pts.extend_from_slice(&first.pts[1..]);
                let mut merged_ua = c.uv_a;
                merged_ua.extend_from_slice(&first.uv_a[1..]);
                let mut merged_ub = c.uv_b;
                merged_ub.extend_from_slice(&first.uv_b[1..]);
                pieces[0] = Piece {
                    pts: merged_pts,
                    uv_a: merged_ua,
                    uv_b: merged_ub,
                };
            } else {
                pieces.push(c);
            }
        }
    }
    pieces
}

/// Split face `s` along `cuts` in parameter space, snapping 3D-coincident cut endpoints and
/// boundary-touching endpoints before running planar arrangement.
pub fn split_face(s: &NurbsSurface, cuts: &[Cut], tol: f64) -> Vec<NurbsSurface> {
    if cuts.is_empty() {
        return vec![s.clone()];
    }
    let norm = Normalizer::new(s);
    let region = map_region(&face_region(s), |p| norm.to(p));
    let snap = tol * 10.0;

    struct NormLine {
        uv: Vec<Vec2>,
        pts: Vec<Vec3>,
    }

    let mut lines: Vec<NormLine> = cuts
        .iter()
        .map(|c| NormLine {
            uv: c.uv.iter().map(|&p| norm.to(p)).collect(),
            pts: c.pts.clone(),
        })
        .collect();

    let mut ends: Vec<(usize, usize)> = Vec::new();
    for (i, l) in lines.iter_mut().enumerate() {
        if l.uv.is_empty() {
            continue;
        }
        let s0 = l.uv[0];
        let last_idx = l.uv.len() - 1;
        let s1 = l.uv[last_idx];
        let closed = length(sub(l.pts[0], l.pts[last_idx])) < snap
            && l.pts.len() > 2
            && (s1[0] - s0[0]).hypot(s1[1] - s0[1]) < 0.01;
        if !closed {
            ends.push((i, 0));
            ends.push((i, last_idx));
        } else {
            l.uv[last_idx] = s0;
        }
    }

    let mut joined: HashSet<usize> = HashSet::new();
    for i in 0..ends.len() {
        let (li, ai) = ends[i];
        let p_i = lines[li].pts[ai];
        let mut group = vec![ends[i]];
        for &(lj, aj) in &ends[(i + 1)..] {
            let du = lines[lj].uv[aj][0] - lines[li].uv[ai][0];
            let dv = lines[lj].uv[aj][1] - lines[li].uv[ai][1];
            if length(sub(p_i, lines[lj].pts[aj])) < snap && du.hypot(dv) < 0.01 {
                group.push((lj, aj));
            }
        }
        if group.len() > 1 {
            let mut avg = [0.0, 0.0];
            for &(gl, ga) in &group {
                avg[0] += lines[gl].uv[ga][0] / group.len() as f64;
                avg[1] += lines[gl].uv[ga][1] / group.len() as f64;
            }
            for (gl, ga) in group {
                lines[gl].uv[ga] = avg;
                joined.insert(gl * 2 + usize::from(ga != 0));
            }
        }
    }

    // Snap free ends onto the trim boundary when they coincide in 3D.
    for (li, ai) in ends {
        if joined.contains(&(li * 2 + usize::from(ai != 0))) {
            continue;
        }
        let uv_pt = lines[li].uv[ai];
        let mut best: Option<(Vec2, f64)> = None;
        for loop_pts in std::iter::once(&region.outer).chain(region.holes.iter()) {
            let c = closest_on_loop(uv_pt, loop_pts);
            if best.map_or(true, |(_, bd)| c.dist < bd) {
                best = Some((c.point, c.dist));
            }
        }
        if let Some((best_pt, _)) = best {
            let [u, v] = norm.from(best_pt);
            let q = s.point_at(u, v);
            if length(sub(q, lines[li].pts[ai])) < snap {
                lines[li].uv[ai] = best_pt;
            }
        }
    }

    let cut_polylines: Vec<Vec<Vec2>> = lines.into_iter().map(|l| l.uv).collect();
    let parts = split_region_default(&region, &cut_polylines);
    if parts.len() <= 1
        && (region_area(parts.first().unwrap_or(&region)) - region_area(&region)).abs() < 1e-9
    {
        return vec![s.clone()];
    }

    parts
        .into_iter()
        .map(|r| {
            let mut f = s.clone();
            f.trim = Some(map_region(&r, |p| norm.from(p)));
            f
        })
        .collect()
}

// ---------------------------------------------------------------- Solid Mesh & Inside/Outside Tests

/// Flat triangle soup (`9` `f64`s per triangle), AABB, and [`TriBvh`] for $O(\log N)$ ray-parity & distance queries.
#[derive(Debug, Clone)]
pub struct SolidMesh {
    pub tri: Vec<f64>,
    pub lo: Vec3,
    pub hi: Vec3,
    pub bvh: TriBvh,
}

pub fn solid_mesh(faces: &[NurbsSurface], tolerance: Option<f64>) -> SolidMesh {
    let opts = TessellateOptions {
        tolerance,
        max_divisions: None,
    };
    let mut tri = Vec::new();
    for f in faces {
        let m = tessellate_surface(&f.data, f.trim.as_ref(), opts);
        for &idx in &m.indices {
            let k = (idx as usize) * 3;
            tri.push(m.positions[k] as f64);
            tri.push(m.positions[k + 1] as f64);
            tri.push(m.positions[k + 2] as f64);
        }
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for chunk in tri.chunks_exact(3) {
        for k in 0..3 {
            lo[k] = lo[k].min(chunk[k]);
            hi[k] = hi[k].max(chunk[k]);
        }
    }
    let bvh = TriBvh::build(&tri);
    SolidMesh { tri, lo, hi, bvh }
}

#[inline]
fn ray_crossings(m: &SolidMesh, o: Vec3, d: Vec3, min_t: f64) -> usize {
    m.bvh.ray_crossings(&m.tri, o, d, min_t)
}

/// Ray-parity point-in-solid test voted over three skew directions.
pub fn point_in_solid(p: Vec3, m: &SolidMesh) -> bool {
    for k in 0..3 {
        if p[k] < m.lo[k] || p[k] > m.hi[k] {
            return false;
        }
    }
    let dirs = [
        normalize([0.5773, 0.6142, 0.5381]),
        normalize([-0.7071, 0.1234, 0.6963]),
        normalize([0.2113, -0.8812, -0.4228]),
    ];
    let mut votes = 0usize;
    for d in dirs {
        if ray_crossings(m, p, d, 1e-12) % 2 == 1 {
            votes += 1;
        }
    }
    votes >= 2
}

/// A well-centered interior point on `f`, its unit normal, and `(u, v)` coordinates.
pub fn face_sample(f: &NurbsSurface) -> (Vec3, Vec3, Vec2) {
    let norm = Normalizer::new(f);
    let r = map_region(&face_region(f), |p| norm.to(p));
    let uv = norm.from(interior_point(&r));
    (f.point_at(uv[0], uv[1]), f.normal_at(uv[0], uv[1]), uv)
}

/// Multiple interior sample `(point, normal)` pairs spread across `f`.
pub fn face_samples(f: &NurbsSurface, count: usize) -> Vec<(Vec3, Vec3)> {
    let norm = Normalizer::new(f);
    let r = map_region(&face_region(f), |p| norm.to(p));
    let c = interior_point(&r);
    let mut out_uv = vec![c];
    let loop_pts = &r.outer;
    if !loop_pts.is_empty() && count > 1 {
        let denom = count - 1;
        for k in 0..denom {
            let v = loop_pts[(k * loop_pts.len()) / denom];
            let q = [c[0] + (v[0] - c[0]) * 0.5, c[1] + (v[1] - c[1]) * 0.5];
            if point_in_region(q, &r) && dist_to_region_boundary(q, &r) > 1e-6 {
                out_uv.push(q);
            }
        }
    }
    out_uv
        .into_iter()
        .map(|q| {
            let uv = norm.from(q);
            (f.point_at(uv[0], uv[1]), f.normal_at(uv[0], uv[1]))
        })
        .collect()
}

// ---------------------------------------------------------------- Face Boundaries & Naked Edges

struct BSeg {
    a: Vec3,
    b: Vec3,
    face: usize,
    loop_id: usize,
    k: usize,
    n: usize,
}

/// Boundary loops of face `f` as 3D polylines (each open vertex list of a closed loop, refined within `tol`).
pub fn face_boundary_3d(f: &NurbsSurface, tol: f64) -> Vec<Vec<Vec3>> {
    let r = face_region(f);
    let (us, vs) = surface_grid_params(
        &f.data,
        TessellateOptions {
            tolerance: Some(tol),
            max_divisions: None,
        },
    );
    let norm = Normalizer::new(f);
    let du = 1.0 / (us.len().saturating_sub(1).max(1) as f64);
    let dv = 1.0 / (vs.len().saturating_sub(1).max(1) as f64);
    let nus: Vec<f64> = us.iter().map(|&u| norm.to([u, 0.0])[0]).collect();
    let nvs: Vec<f64> = vs.iter().map(|&v| norm.to([0.0, v])[1]).collect();

    let mut out = Vec::new();
    for loop_pts in std::iter::once(&r.outer).chain(r.holes.iter()) {
        let nl: Vec<Vec2> = loop_pts.iter().map(|&p| norm.to(p)).collect();
        let mut pts: Vec<Vec3> = Vec::new();
        for i in 0..nl.len() {
            let a = nl[i];
            let b = nl[(i + 1) % nl.len()];
            let k = (((b[0] - a[0]).abs() / du).max((b[1] - a[1]).abs() / dv)).ceil() as usize;
            let k = k.max(1);
            let mut ts: Vec<f64> = (0..k).map(|j| j as f64 / k as f64).collect();
            let add_crossings = |ts: &mut Vec<f64>, lines: &[f64], a0: f64, b0: f64| {
                if (b0 - a0).abs() < 1e-15 {
                    return;
                }
                for &g in lines {
                    let t = (g - a0) / (b0 - a0);
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        ts.push(t);
                    }
                }
            };
            add_crossings(&mut ts, &nus, a[0], b[0]);
            add_crossings(&mut ts, &nvs, a[1], b[1]);
            ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
            for j in 0..ts.len() {
                if j == 0 || ts[j] - ts[j - 1] > 1e-9 {
                    let [u, v] = norm.from(lerp2(a, b, ts[j]));
                    pts.push(f.point_at(u, v));
                }
            }
        }
        out.push(pts);
    }
    out
}

fn boundary_segments(faces: &[NurbsSurface], tol: f64) -> Vec<BSeg> {
    let mut segs = Vec::new();
    let mut loop_id = 0usize;
    for (fi, f) in faces.iter().enumerate() {
        for loop_pts in face_boundary_3d(f, tol) {
            let n = loop_pts.len();
            for k in 0..n {
                let a = loop_pts[k];
                let b = loop_pts[(k + 1) % n];
                if length(sub(b, a)) > tol * 0.5 {
                    segs.push(BSeg {
                        a,
                        b,
                        face: fi,
                        loop_id,
                        k,
                        n,
                    });
                }
            }
            loop_id += 1;
        }
    }
    segs
}

fn dist_point_seg(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    length(sub(p, add(a, scale(ab, t))))
}

fn match_segments(segs: &[BSeg], tol: f64) -> Vec<BTreeSet<usize>> {
    if segs.is_empty() {
        return Vec::new();
    }
    let thr = tol * 20.0;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut avg = 0.0;
    for s in segs {
        for p in [s.a, s.b] {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        avg += length(sub(s.b, s.a));
    }
    let cell = ((avg / segs.len() as f64) * 2.0).max(thr * 4.0);
    let cell_of = |p: Vec3| -> [i64; 3] {
        [
            ((p[0] - lo[0]) / cell).floor() as i64,
            ((p[1] - lo[1]) / cell).floor() as i64,
            ((p[2] - lo[2]) / cell).floor() as i64,
        ]
    };

    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, s) in segs.iter().enumerate() {
        let c0 = cell_of([
            s.a[0].min(s.b[0]) - thr,
            s.a[1].min(s.b[1]) - thr,
            s.a[2].min(s.b[2]) - thr,
        ]);
        let c1 = cell_of([
            s.a[0].max(s.b[0]) + thr,
            s.a[1].max(s.b[1]) + thr,
            s.a[2].max(s.b[2]) + thr,
        ]);
        for x in c0[0]..=c1[0] {
            for y in c0[1]..=c1[1] {
                for z in c0[2]..=c1[2] {
                    grid.entry([x, y, z]).or_default().push(i);
                }
            }
        }
    }

    let mut partners = vec![BTreeSet::new(); segs.len()];
    for (i, s) in segs.iter().enumerate() {
        let m = scale(add(s.a, s.b), 0.5);
        let c = cell_of(m);
        let Some(bucket) = grid.get(&c) else {
            continue;
        };
        let ds = sub(s.b, s.a);
        let len_ds = length(ds);
        for &j in bucket {
            if j == i {
                continue;
            }
            let o = &segs[j];
            if o.loop_id == s.loop_id {
                let d = o.k.abs_diff(s.k);
                if d.min(s.n - d) <= 1 {
                    continue;
                }
            }
            let d_o = sub(o.b, o.a);
            let l2 = dot(d_o, d_o);
            if l2 == 0.0 {
                continue;
            }
            let t = dot(sub(m, o.a), d_o) / l2;
            if !(-0.01..=1.01).contains(&t) {
                continue;
            }
            if length(sub(m, add(o.a, scale(d_o, t)))) >= thr {
                continue;
            }
            if dot(ds, d_o).abs() < 0.5 * len_ds * l2.sqrt() {
                continue;
            }
            partners[i].insert(o.face);
        }
    }
    partners
}

/// Unshared (naked) boundary segments across `faces`, chained into 3D polylines.
pub fn naked_edges(faces: &[NurbsSurface], tol: f64) -> Vec<Vec<Vec3>> {
    let segs = boundary_segments(faces, tol);
    let partners = match_segments(&segs, tol);
    let naked: Vec<&BSeg> = segs
        .iter()
        .enumerate()
        .filter_map(|(i, s)| if partners[i].is_empty() { Some(s) } else { None })
        .collect();
    let snap = tol * 20.0;
    let mut used = vec![false; naked.len()];
    let mut chains = Vec::new();

    for i in 0..naked.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = vec![naked[i].a, naked[i].b];
        let mut grew = true;
        while grew {
            grew = false;
            for j in 0..naked.len() {
                if used[j] {
                    continue;
                }
                let s = naked[j];
                let end = *chain.last().unwrap();
                let start = chain[0];
                if length(sub(s.a, end)) < snap {
                    chain.push(s.b);
                } else if length(sub(s.b, end)) < snap {
                    chain.push(s.a);
                } else if length(sub(s.b, start)) < snap {
                    chain.insert(0, s.a);
                } else if length(sub(s.a, start)) < snap {
                    chain.insert(0, s.b);
                } else {
                    continue;
                }
                used[j] = true;
                grew = true;
            }
        }
        chains.push(chain);
    }
    chains
}

/// True when `faces` form a watertight closed solid (zero naked edges).
pub fn is_closed_solid(faces: &[NurbsSurface], tol: f64) -> bool {
    !faces.is_empty() && naked_edges(faces, tol).is_empty()
}

fn signed_mesh_volume(m: &SolidMesh) -> f64 {
    let t = &m.tri;
    let mut v = 0.0;
    let mut i = 0usize;
    while i + 8 < t.len() {
        v += (t[i] * (t[i + 4] * t[i + 8] - t[i + 5] * t[i + 7])
            - t[i + 1] * (t[i + 3] * t[i + 8] - t[i + 5] * t[i + 6])
            + t[i + 2] * (t[i + 3] * t[i + 7] - t[i + 4] * t[i + 6]))
            / 6.0;
        i += 9;
    }
    v
}

/// Group closed shells into solids: inward-facing void shells join the smallest enclosing outward shell.
pub fn group_shells(shells: Vec<Vec<NurbsSurface>>) -> Vec<Vec<NurbsSurface>> {
    if shells.len() < 2 {
        return shells;
    }
    struct ShellInfo {
        faces: Vec<NurbsSurface>,
        mesh: SolidMesh,
        vol: f64,
    }
    let infos: Vec<ShellInfo> = shells
        .into_iter()
        .map(|faces| {
            let mesh = solid_mesh(&faces, None);
            let vol = signed_mesh_volume(&mesh);
            ShellInfo { faces, mesh, vol }
        })
        .collect();

    struct HostSolid {
        mesh: SolidMesh,
        vol: f64,
        members: Vec<NurbsSurface>,
    }

    let mut solids: Vec<HostSolid> = Vec::new();
    let mut voids: Vec<ShellInfo> = Vec::new();
    for info in infos {
        if info.vol >= 0.0 {
            solids.push(HostSolid {
                mesh: info.mesh,
                vol: info.vol,
                members: info.faces,
            });
        } else {
            voids.push(info);
        }
    }

    let mut loose: Vec<Vec<NurbsSurface>> = Vec::new();
    for v in voids {
        let p = face_sample(&v.faces[0]).0;
        let mut host_idx: Option<usize> = None;
        for (si, s) in solids.iter().enumerate() {
            if point_in_solid(p, &s.mesh) && host_idx.map_or(true, |hi| s.vol < solids[hi].vol) {
                host_idx = Some(si);
            }
        }
        if let Some(hi) = host_idx {
            solids[hi].members.extend(v.faces);
        } else {
            loose.push(v.faces);
        }
    }

    let mut out: Vec<Vec<NurbsSurface>> = solids.into_iter().map(|s| s.members).collect();
    out.extend(loose);
    out
}

/// Connected-component index lists of `faces` through shared edges (severed across `cuts` if provided).
pub fn connected_component_indices(
    faces: &[NurbsSurface],
    tol: f64,
    cuts: &[Vec<Vec3>],
) -> Vec<Vec<usize>> {
    if faces.is_empty() {
        return Vec::new();
    }
    if faces.len() == 1 {
        return vec![vec![0]];
    }
    let segs = boundary_segments(faces, tol);
    let mut partners = match_segments(&segs, tol);
    if !cuts.is_empty() {
        for (i, s) in segs.iter().enumerate() {
            let m = scale(add(s.a, s.b), 0.5);
            let on_cut = cuts
                .iter()
                .any(|c| c.windows(2).any(|w| dist_point_seg(m, w[0], w[1]) < tol * 20.0));
            if on_cut {
                partners[i].clear();
            }
        }
    }

    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn find(parent: &mut [usize], i: usize) -> usize {
        if parent[i] == i {
            i
        } else {
            let r = find(parent, parent[i]);
            parent[i] = r;
            r
        }
    }

    for (i, s) in segs.iter().enumerate() {
        for &f in &partners[i] {
            let ra = find(&mut parent, s.face);
            let rb = find(&mut parent, f);
            parent[ra] = rb;
        }
    }

    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..faces.len() {
        let r = find(&mut parent, i);
        groups.entry(r).or_default().push(i);
    }
    groups.into_values().collect()
}

/// Groups of faces connected through shared edges (severed across `cuts` if provided).
pub fn connected_components(
    faces: &[NurbsSurface],
    tol: f64,
    cuts: &[Vec<Vec3>],
) -> Vec<Vec<NurbsSurface>> {
    connected_component_indices(faces, tol, cuts)
        .into_iter()
        .map(|idxs| idxs.into_iter().map(|i| faces[i].clone()).collect())
        .collect()
}

// ---------------------------------------------------------------- Solid Intersections & Booleans

pub struct FaceIntersections {
    pub cuts_a: Vec<Vec<Cut>>,
    pub cuts_b: Vec<Vec<Cut>>,
    pub curves: Vec<Vec<Vec3>>,
}

/// Clipped intersection polylines between two face lists `a` and `b`.
pub fn face_intersections(
    a: &[NurbsSurface],
    b: &[NurbsSurface],
    tol: f64,
) -> NurbsResult<FaceIntersections> {
    let mut cuts_a = vec![Vec::new(); a.len()];
    let mut cuts_b = vec![Vec::new(); b.len()];
    let mut curves = Vec::new();

    let boxes = |fs: &[NurbsSurface]| -> Vec<[Vec3; 2]> {
        fs.iter()
            .map(|f| {
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                for row in &f.data.cv {
                    for &h in row {
                        let p = from_homogeneous(h);
                        for k in 0..3 {
                            lo[k] = lo[k].min(p[k]);
                            hi[k] = hi[k].max(p[k]);
                        }
                    }
                }
                [lo, hi]
            })
            .collect()
    };

    let ba = boxes(a);
    let bb = boxes(b);

    for i in 0..a.len() {
        for j in 0..b.len() {
            let [l1, h1] = ba[i];
            let [l2, h2] = bb[j];
            if (0..3).any(|k| l1[k] > h2[k] + tol || l2[k] > h1[k] + tol) {
                continue;
            }
            for br in intersect_surfaces(&a[i].data, &b[j].data, tol)? {
                for piece in clip_branch(&br, &a[i], &b[j]) {
                    cuts_a[i].push(Cut {
                        uv: piece.uv_a,
                        pts: piece.pts.clone(),
                    });
                    cuts_b[j].push(Cut {
                        uv: piece.uv_b,
                        pts: piece.pts.clone(),
                    });
                    curves.push(piece.pts);
                }
            }
        }
    }

    Ok(FaceIntersections {
        cuts_a,
        cuts_b,
        curves,
    })
}

/// Chain polylines whose endpoints meet within `tol * 20` into longer polylines.
pub fn join_polylines(lines: &[Vec<Vec3>], tol: f64) -> Vec<Vec<Vec3>> {
    let snap = tol * 20.0;
    let mut rest: Vec<Vec<Vec3>> = lines.to_vec();
    let mut out = Vec::new();

    while !rest.is_empty() {
        let mut cur = rest.remove(0);
        let mut grew = true;
        while grew {
            grew = false;
            for i in 0..rest.len() {
                let l = &rest[i];
                if l.is_empty() || cur.is_empty() {
                    continue;
                }
                let s = cur[0];
                let e = *cur.last().unwrap();
                if length(sub(l[0], e)) < snap {
                    cur.extend_from_slice(&l[1..]);
                } else if length(sub(*l.last().unwrap(), e)) < snap {
                    let mut rev = l.clone();
                    rev.reverse();
                    cur.extend_from_slice(&rev[1..]);
                } else if length(sub(*l.last().unwrap(), s)) < snap {
                    let mut next = l.clone();
                    next.extend_from_slice(&cur[1..]);
                    cur = next;
                } else if length(sub(l[0], s)) < snap {
                    let mut next = l.clone();
                    next.reverse();
                    next.extend_from_slice(&cur[1..]);
                    cur = next;
                } else {
                    continue;
                }
                rest.remove(i);
                grew = true;
                break;
            }
        }
        out.push(cur);
    }
    out
}

/// Solid Boolean operation kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum BooleanOp {
    Union,
    Difference,
    Intersection,
}

fn find_on_faces(faces: &[NurbsSurface], boxes: &[[Vec3; 2]], thr: f64, p: Vec3) -> Option<(usize, Vec3)> {
    for (i, f) in faces.iter().enumerate() {
        let [lo, hi] = boxes[i];
        if (0..3).any(|k| p[k] < lo[k] - thr || p[k] > hi[k] + thr) {
            continue;
        }
        let uv = surface_closest_param(&f.data, p);
        if length(sub(f.point_at(uv[0], uv[1]), p)) > thr {
            continue;
        }
        let norm = Normalizer::new(f);
        let r = map_region(&face_region(f), |pt| norm.to(pt));
        let q = norm.to(uv);
        if !point_in_region(q, &r) && dist_to_region_boundary(q, &r) > 1e-6 {
            continue;
        }
        return Some((i, f.normal_at(uv[0], uv[1])));
    }
    None
}

fn face_boxes(faces: &[NurbsSurface]) -> Vec<[Vec3; 2]> {
    faces
        .iter()
        .map(|f| {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for p in f.points() {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            [lo, hi]
        })
        .collect()
}

/// Boolean of two closed solids given as face lists `a` and `b`.
/// Handles general transverse intersections, coplanar / identical faces, seams, poles, and inner voids.
pub fn boolean_faces(
    a: &[NurbsSurface],
    b: &[NurbsSurface],
    op: BooleanOp,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    let fi = face_intersections(a, b, tol)?;
    let frag_a: Vec<(NurbsSurface, usize)> = a
        .iter()
        .enumerate()
        .flat_map(|(i, f)| split_face(f, &fi.cuts_a[i], tol).into_iter().map(move |g| (g, i)))
        .collect();
    let frag_b: Vec<NurbsSurface> = b
        .iter()
        .enumerate()
        .flat_map(|(j, f)| split_face(f, &fi.cuts_b[j], tol))
        .collect();

    let mesh_a = solid_mesh(a, None);
    let mesh_b = solid_mesh(b, None);
    let thr = tol * 10.0;
    let boxes_a = face_boxes(a);
    let boxes_b = face_boxes(b);
    let mut cached_signs: Option<(Vec<f64>, Vec<f64>)> = None;

    let keep_a = |inside: bool| -> bool {
        if op == BooleanOp::Intersection {
            inside
        } else {
            !inside
        }
    };
    let keep_b = |inside: bool| -> bool {
        if op == BooleanOp::Union {
            !inside
        } else {
            inside
        }
    };

    enum ClassResult {
        Free(Vec3),
        Coincident { n: Vec3, hit_face: usize, hit_n: Vec3 },
    }

    let classify = |g: &NurbsSurface, other: &[NurbsSurface], other_boxes: &[[Vec3; 2]]| -> ClassResult {
        let samples = face_samples(g, 5);
        let hits: Vec<Option<(usize, Vec3)>> = samples
            .iter()
            .map(|&(p, _)| find_on_faces(other, other_boxes, thr, p))
            .collect();
        if let Some((idx, _)) = hits.iter().enumerate().find(|(_, h)| h.is_none()) {
            ClassResult::Free(samples[idx].0)
        } else {
            let (hit_face, hit_n) = hits[0].unwrap();
            ClassResult::Coincident {
                n: samples[0].1,
                hit_face,
                hit_n,
            }
        }
    };

    let mut out: Vec<NurbsSurface> = Vec::new();
    for (g, from_i) in frag_a {
        match classify(&g, b, &boxes_b) {
            ClassResult::Free(free_pt) => {
                if keep_a(point_in_solid(free_pt, &mesh_b)) {
                    out.push(g);
                }
            }
            ClassResult::Coincident { n, hit_face, hit_n } => {
                let (sa, sb) = cached_signs
                    .get_or_insert_with(|| (outward_signs(a, a), outward_signs(b, b)));
                let same = sa[from_i] * sb[hit_face] * dot(n, hit_n) > 0.0;
                let keep = if op == BooleanOp::Difference { !same } else { same };
                if keep {
                    out.push(g);
                }
            }
        }
    }

    for g in frag_b {
        if let ClassResult::Free(free_pt) = classify(&g, a, &boxes_a) {
            if keep_b(point_in_solid(free_pt, &mesh_a)) {
                out.push(g);
            }
        }
    }

    if !out.is_empty() {
        orient_outward(&mut out);
    }
    Ok(out)
}

/// Validated closed-solid Boolean returning separate grouped solid shells (e.g. disjoint components or hollow void shells).
pub fn boolean_solids(
    a: &[NurbsSurface],
    b: &[NurbsSurface],
    op: BooleanOp,
    tol: f64,
) -> NurbsResult<Vec<Vec<NurbsSurface>>> {
    require_closed(a, tol, "boolean_solids")?;
    require_closed(b, tol, "boolean_solids")?;
    let faces = boolean_faces(a, b, op, tol)?;
    if faces.is_empty() {
        return Ok(Vec::new());
    }
    Ok(group_shells(connected_components(&faces, tol, &[])))
}

// ---------------------------------------------------------------- Planar Faces, Orientation, Split/Trim/Cap

/// Best-fit plane `(origin, unit_normal, max_deviation)` of a closed 3D polyline via Newell's method.
pub fn fit_plane(loop_pts: &[Vec3]) -> (Vec3, Vec3, f64) {
    if loop_pts.is_empty() {
        return ([0.0; 3], [0.0, 0.0, 1.0], 0.0);
    }
    let mut n = [0.0; 3];
    let mut c = [0.0; 3];
    let len = loop_pts.len();
    for i in 0..len {
        let p = loop_pts[i];
        let q = loop_pts[(i + 1) % len];
        n[0] += (p[1] - q[1]) * (p[2] + q[2]);
        n[1] += (p[2] - q[2]) * (p[0] + q[0]);
        n[2] += (p[0] - q[0]) * (p[1] + q[1]);
        for k in 0..3 {
            c[k] += p[k] / len as f64;
        }
    }
    let normal = normalize(n);
    let mut deviation = 0.0_f64;
    for &p in loop_pts {
        deviation = deviation.max(dot(sub(p, c), normal).abs());
    }
    (c, normal, deviation)
}

/// Build trimmed planar [`NurbsSurface`] faces from closed coplanar 3D polylines,
/// automatically nesting inner loops as holes (even-odd). Returns `(faces, skipped_non_planar_count)`.
pub fn planar_faces(loops: &[Vec<Vec3>], tol: f64) -> (Vec<NurbsSurface>, usize) {
    struct LoopPlane<'a> {
        loop_pts: &'a [Vec3],
        origin: Vec3,
        normal: Vec3,
        deviation: f64,
    }

    let planes: Vec<LoopPlane<'_>> = loops
        .iter()
        .map(|l| {
            let (origin, normal, deviation) = fit_plane(l);
            LoopPlane {
                loop_pts: l,
                origin,
                normal,
                deviation,
            }
        })
        .collect();

    let mut skipped = 0usize;
    let mut groups: Vec<Vec<LoopPlane<'_>>> = Vec::new();
    for p in planes {
        if p.deviation > tol * 10.0 || p.loop_pts.len() < 3 || length(p.normal) < 0.5 {
            skipped += 1;
            continue;
        }
        if let Some(g) = groups.iter_mut().find(|g| {
            (dot(g[0].normal, p.normal).abs() - 1.0).abs() < 1e-6
                && dot(sub(p.origin, g[0].origin), g[0].normal).abs() < tol * 10.0
        }) {
            g.push(p);
        } else {
            groups.push(vec![p]);
        }
    }

    let mut faces = Vec::new();
    let mut cap_idx = 0usize;
    for g in groups {
        let normal = g[0].normal;
        let origin = g[0].origin;
        let edge0 = sub(g[0].loop_pts[1], g[0].loop_pts[0]);
        let mut x_axis = normalize(sub(edge0, scale(normal, dot(edge0, normal))));
        if length(x_axis) < 0.5 {
            x_axis = ceros_core::vec::perpendicular(normal);
        }
        let y_axis = cross(normal, x_axis);
        let to2 = |p: Vec3| -> Vec2 { [dot(sub(p, origin), x_axis), dot(sub(p, origin), y_axis)] };

        let flat: Vec<Vec<Vec2>> = g
            .iter()
            .map(|lp| lp.loop_pts.iter().map(|&pt| to2(pt)).collect())
            .collect();
        let depth: Vec<usize> = flat
            .iter()
            .enumerate()
            .map(|(i, l)| {
                flat.iter()
                    .enumerate()
                    .filter(|&(j, o)| j != i && point_in_loop(l[0], o))
                    .count()
            })
            .collect();

        for (i, outer_2d) in flat.iter().enumerate() {
            if depth[i] % 2 != 0 {
                continue;
            }
            let holes_2d: Vec<&Vec<Vec2>> = flat
                .iter()
                .enumerate()
                .filter(|&(j, h)| depth[j] == depth[i] + 1 && point_in_loop(h[0], outer_2d))
                .map(|(_, h)| h)
                .collect();

            let mut lo = [f64::INFINITY, f64::INFINITY];
            let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY];
            for pt in outer_2d
                .iter()
                .chain(holes_2d.iter().flat_map(|h| h.iter()))
            {
                lo[0] = lo[0].min(pt[0]);
                lo[1] = lo[1].min(pt[1]);
                hi[0] = hi[0].max(pt[0]);
                hi[1] = hi[1].max(pt[1]);
            }
            let pad = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-9) * 0.01;
            lo[0] -= pad;
            lo[1] -= pad;
            hi[0] += pad;
            hi[1] += pad;

            let pt3 = |x: f64, y: f64| -> Vec3 {
                add(origin, add(scale(x_axis, x), scale(y_axis, y)))
            };
            let data = bilinear_surface(
                pt3(lo[0], lo[1]),
                pt3(hi[0], lo[1]),
                pt3(hi[0], hi[1]),
                pt3(lo[0], hi[1]),
            );
            let to_uv = |p: Vec2| -> Vec2 {
                [(p[0] - lo[0]) / (hi[0] - lo[0]), (p[1] - lo[1]) / (hi[1] - lo[1])]
            };
            let trim = Region {
                outer: orient(&outer_2d.iter().map(|&p| to_uv(p)).collect::<Vec<_>>(), true),
                holes: holes_2d
                    .iter()
                    .map(|h| orient(&h.iter().map(|&p| to_uv(p)).collect::<Vec<_>>(), false))
                    .collect(),
            };
            if signed_area(&trim.outer).abs() > 0.0 {
                if let Ok(mut srf) = NurbsSurface::new(format!("planar-{cap_idx}"), data) {
                    cap_idx += 1;
                    srf.trim = Some(trim);
                    faces.push(srf);
                }
            }
        }
    }

    (faces, skipped)
}

/// For each face in `which`: `+1.0` when its normal points out of the solid enclosed by `faces`, else `-1.0`.
pub fn outward_signs(faces: &[NurbsSurface], which: &[NurbsSurface]) -> Vec<f64> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for f in faces {
        for p in f.points() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    let size = length(sub(hi, lo)).max(1e-6);
    let chord = size * 2e-4;
    let mesh = solid_mesh(faces, Some(chord));
    let tilts: [Vec3; 3] = [
        [0.0123, 0.0457, -0.0311],
        [-0.0389, 0.0172, 0.0264],
        [0.0291, -0.0336, 0.0148],
    ];
    which
        .iter()
        .map(|f| {
            let (p, n, _) = face_sample(f);
            let mut votes = 0usize;
            for t in tilts {
                if ray_crossings(&mesh, p, normalize(add(n, t)), chord * 5.0) % 2 == 1 {
                    votes += 1;
                }
            }
            if votes >= 2 {
                -1.0
            } else {
                1.0
            }
        })
        .collect()
}

/// Flip any inward-pointing faces in `faces` in place so all normals point outward.
pub fn orient_outward(faces: &mut [NurbsSurface]) {
    let signs = outward_signs(faces, faces);
    for (i, &sign) in signs.iter().enumerate() {
        if sign < 0.0 {
            faces[i].flip();
        }
    }
}

/// Verify that `faces` form a closed solid within `tol`, returning a descriptive [`NurbsError`](ceros_core::NurbsError) otherwise.
pub fn require_closed(faces: &[NurbsSurface], tol: f64, what: &str) -> NurbsResult<()> {
    if !is_closed_solid(faces, tol) {
        return fail_hint(
            "NOT_CLOSED",
            format!("{what}: the input is not a closed solid."),
            "Close it first, e.g. with cap_planar_holes_faces, or use split_brep_faces / trim_brep_faces for open surfaces.",
        );
    }
    Ok(())
}

/// Split `target` faces with `cutter` faces, returning connected face groups (`[]` if they do not intersect).
pub fn split_brep_faces(
    target: &[NurbsSurface],
    cutter: &[NurbsSurface],
    tol: f64,
) -> NurbsResult<Vec<Vec<NurbsSurface>>> {
    let fi = face_intersections(target, cutter, tol)?;
    if fi.curves.is_empty() {
        return Ok(Vec::new());
    }
    let pieces: Vec<NurbsSurface> = target
        .iter()
        .enumerate()
        .flat_map(|(i, f)| split_face(f, &fi.cuts_a[i], tol))
        .collect();
    Ok(connected_components(&pieces, tol, &fi.curves))
}

/// Trim `target` faces with oriented `cutter` faces: removes fragments on the `+normal` side of the nearest cutter face.
pub fn trim_brep_faces(
    target: &[NurbsSurface],
    cutter: &[NurbsSurface],
    tol: f64,
) -> NurbsResult<Vec<Vec<NurbsSurface>>> {
    let fi = face_intersections(target, cutter, tol)?;
    let pieces: Vec<NurbsSurface> = target
        .iter()
        .enumerate()
        .flat_map(|(i, f)| split_face(f, &fi.cuts_a[i], tol))
        .collect();
    let kept: Vec<NurbsSurface> = pieces
        .into_iter()
        .filter(|f| {
            let (p, _, _) = face_sample(f);
            let mut best_d = f64::INFINITY;
            let mut best_side = 0.0;
            for c in cutter {
                let [u, v] = surface_closest_param(&c.data, p);
                let q = c.point_at(u, v);
                let d = length(sub(p, q));
                if d < best_d {
                    best_d = d;
                    best_side = dot(sub(p, q), c.normal_at(u, v));
                }
            }
            best_side < 0.0
        })
        .collect();
    if kept.is_empty() {
        return Ok(Vec::new());
    }
    Ok(connected_components(&kept, tol, &fi.curves))
}

/// Trim `target` faces against an infinite oriented `plane` (removing the `+plane.z_axis` half-space).
pub fn trim_brep_with_plane(
    target: &[NurbsSurface],
    plane: &Plane,
    tol: f64,
) -> NurbsResult<Vec<Vec<NurbsSurface>>> {
    let mut reach = 1.0_f64;
    for f in target {
        for p in f.points() {
            reach = reach.max(length(sub(p, plane.origin)) * 2.0);
        }
    }
    let patch_data = bilinear_surface(
        plane.point_at(-reach, -reach, 0.0),
        plane.point_at(reach, -reach, 0.0),
        plane.point_at(reach, reach, 0.0),
        plane.point_at(-reach, reach, 0.0),
    );
    let cutter = NurbsSurface::new("trim-plane", patch_data)?;
    trim_brep_faces(target, &[cutter], tol)
}

/// Cap planar naked edge loops of `faces` with trimmed planar faces and orient outward if closed.
/// Returns `(updated_faces, did_cap)`.
pub fn cap_planar_holes_faces(faces: &[NurbsSurface], tol: f64) -> (Vec<NurbsSurface>, bool) {
    let loops: Vec<Vec<Vec3>> = naked_edges(faces, tol)
        .into_iter()
        .filter(|c| c.len() > 3 && length(sub(c[0], *c.last().unwrap())) < tol * 20.0)
        .map(|mut c| {
            c.pop();
            c
        })
        .collect();
    let (caps, _) = planar_faces(&loops, tol);
    if caps.is_empty() {
        return (faces.to_vec(), false);
    }
    let mut all = faces.to_vec();
    all.extend(caps);
    if is_closed_solid(&all, tol) {
        orient_outward(&mut all);
    }
    (all, true)
}

// ---------------------------------------------------------------- Curve Projection & Plane Sectioning

fn polylines_to_nurbs_curves(
    raw_curves: &[Vec<Vec3>],
    prefix: &str,
    tol: f64,
) -> NurbsResult<Vec<NurbsCurve>> {
    // Deduplicate near-identical raw intersection branches (e.g. along shared B-Rep edges).
    let snap = tol * 10.0;
    let mut unique: Vec<Vec<Vec3>> = Vec::new();
    for c in raw_curves {
        if c.len() < 2 {
            continue;
        }
        let c0 = c[0];
        let c1 = *c.last().unwrap();
        let cm = c[c.len() / 2];
        let is_dup = unique.iter().any(|u| {
            let u0 = u[0];
            let u1 = *u.last().unwrap();
            let um = u[u.len() / 2];
            let same_ends = (length(sub(c0, u0)) < snap && length(sub(c1, u1)) < snap)
                || (length(sub(c0, u1)) < snap && length(sub(c1, u0)) < snap);
            same_ends && length(sub(cm, um)) < snap
        });
        if !is_dup {
            unique.push(c.clone());
        }
    }

    let joined = join_polylines(&unique, tol);
    let mut out = Vec::new();
    for (idx, mut poly) in joined.into_iter().enumerate() {
        let total_len: f64 = poly.windows(2).map(|w| length(sub(w[1], w[0]))).sum();
        if !(total_len > tol) {
            continue;
        }
        if poly.len() > 3 && length(sub(poly[0], *poly.last().unwrap())) < tol * 20.0 {
            let start = poly[0];
            *poly.last_mut().unwrap() = start;
        }
        out.push(curve_through(format!("{prefix}-{idx}"), &poly)?);
    }
    Ok(out)
}

/// Intersect (possibly trimmed) B-Rep `faces` with an infinite `plane`, chaining cross-face
/// intersection polylines into smooth [`NurbsCurve`]s.
pub fn section_faces_with_plane(
    faces: &[NurbsSurface],
    plane: &Plane,
    tol: f64,
) -> NurbsResult<Vec<NurbsCurve>> {
    if !(tol > 0.0 && tol.is_finite()) {
        return fail("BAD_TOLERANCE", format!("section_faces_with_plane: invalid tolerance {tol}."));
    }
    if faces.is_empty() {
        return Ok(Vec::new());
    }
    let mut reach = 1.0_f64;
    for f in faces {
        for p in f.points() {
            reach = reach.max(length(sub(p, plane.origin)) * 2.0 + 10.0);
        }
    }
    let patch_data = bilinear_surface(
        plane.point_at(-reach, -reach, 0.0),
        plane.point_at(reach, -reach, 0.0),
        plane.point_at(reach, reach, 0.0),
        plane.point_at(-reach, reach, 0.0),
    );
    let cutter = NurbsSurface::new("section-plane", patch_data)?;
    let fi = face_intersections(faces, &[cutter], tol)?;
    polylines_to_nurbs_curves(&fi.curves, "section", tol)
}

/// Project a 3D NURBS `curve` onto (possibly trimmed) B-Rep `faces` along `±dir`, returning
/// the projected curves chained smoothly across face boundaries.
pub fn project_curve_to_faces(
    curve: &CurveData,
    faces: &[NurbsSurface],
    dir: Vec3,
    tol: f64,
) -> NurbsResult<Vec<NurbsCurve>> {
    if !(tol > 0.0 && tol.is_finite()) {
        return fail("BAD_TOLERANCE", format!("project_curve_to_faces: invalid tolerance {tol}."));
    }
    let d_unit = normalize(dir);
    if length(d_unit) < 0.5 {
        return fail(
            "BAD_DIRECTION",
            "project_curve_to_faces: projection direction vector must be non-zero.",
        );
    }
    if faces.is_empty() {
        return Ok(Vec::new());
    }

    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for f in faces {
        for p in f.points() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    for &h in &curve.cv {
        let p = from_homogeneous(h);
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let span = (length(sub(hi, lo)) + 10.0) * 2.0;
    let shift_xf = translation(scale(d_unit, -span));
    let ext_vec = scale(d_unit, 2.0 * span);

    // Split at G1 kinks (e.g. polyline corners) so each extruded curtain has smooth derivatives.
    let smooth_pieces = split_curve_at_creases(curve);
    let mut curtains = Vec::with_capacity(smooth_pieces.len());
    for (idx, piece) in smooth_pieces.iter().enumerate() {
        // Skip pieces completely parallel to `d_unit` (degenerate collapsed curtain).
        let p0 = from_homogeneous(piece.cv[0]);
        let max_perp = piece
            .cv
            .iter()
            .map(|&h| {
                let rel = sub(from_homogeneous(h), p0);
                length(sub(rel, scale(d_unit, dot(rel, d_unit))))
            })
            .fold(0.0_f64, f64::max);
        if max_perp <= tol * 0.1 {
            continue;
        }
        let shifted = transform_curve(piece, &shift_xf);
        let srf_data = extrude_straight(&shifted, ext_vec)?;
        curtains.push(NurbsSurface::new(format!("proj-curtain-{idx}"), srf_data)?);
    }
    if curtains.is_empty() {
        return Ok(Vec::new());
    }

    let fi = face_intersections(faces, &curtains, tol)?;
    polylines_to_nurbs_curves(&fi.curves, "projected", tol)
}
