//! openNURBS `ON_Brep` topological builder (`brep_topology`) and binary version-60 archive
//! serializer (`encode_on_brep`, `crc32`).

use ceros_core::geom2d::signed_area;
use ceros_core::knots::rhino_knots;
use ceros_core::vec::{add, dot, from_homogeneous, length, scale, sub, Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::brep::face_region;
use crate::objects::NurbsSurface;

// ---------------------------------------------------------------- openNURBS Data Model

/// 2D (parameter-space trim) or 3D (world-space edge) NURBS curve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnCurve {
    /// `2` for trim curves, `3` for 3D edge curves.
    pub dim: u8,
    pub rational: bool,
    pub degree: usize,
    /// Full NURBS Book knot vector (`count + degree + 1`); superfluous end knots are omitted on binary write.
    pub knots: Vec<f64>,
    pub cv: Vec<Vec<f64>>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnSurface {
    pub rational: bool,
    pub degree_u: usize,
    pub degree_v: usize,
    pub knots_u: Vec<f64>,
    pub knots_v: Vec<f64>,
    pub cv: Vec<Vec<Vec<f64>>>,
}

#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TrimType {
    Boundary = 1,
    Mated = 2,
    Seam = 3,
    Singular = 4,
}

/// `ON_Surface::ISO` classification for a parameter-space trim curve.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Iso {
    None = 0,
    X = 1,
    Y = 2,
    W = 3,
    S = 4,
    E = 5,
    N = 6,
}

#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoopType {
    Outer = 1,
    Inner = 2,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnVertex {
    pub point: Vec3,
    pub edges: Vec<usize>,
    pub tolerance: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnEdge {
    pub c3: usize,
    pub vertices: [usize; 2],
    pub trims: Vec<usize>,
    pub tolerance: f64,
    pub domain: [f64; 2],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnTrim {
    pub c2: usize,
    /// `-1` for singular (collapsed pole) trims, otherwise index into `OnBrep::edges`.
    pub edge: i32,
    pub vertices: [usize; 2],
    pub rev3d: bool,
    pub trim_type: TrimType,
    pub iso: Iso,
    pub loop_idx: usize,
    pub tolerance: [f64; 2],
    pub domain: [f64; 2],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnLoop {
    pub trims: Vec<usize>,
    pub loop_type: LoopType,
    pub face: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnFace {
    pub loops: Vec<usize>,
    pub surface: usize,
    pub reversed: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct OnBrep {
    pub c2: Vec<OnCurve>,
    pub c3: Vec<OnCurve>,
    pub surfaces: Vec<OnSurface>,
    pub vertices: Vec<OnVertex>,
    pub edges: Vec<OnEdge>,
    pub trims: Vec<OnTrim>,
    pub loops: Vec<OnLoop>,
    pub faces: Vec<OnFace>,
}

#[derive(Debug, Clone, Copy)]
pub struct TopologyOptions {
    pub join: bool,
}

impl Default for TopologyOptions {
    fn default() -> Self {
        Self { join: true }
    }
}

// ---------------------------------------------------------------- Brep Topology Extraction

#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    None,
    W,
    E,
    S,
    N,
}

impl Side {
    fn is_some(self) -> bool {
        self != Self::None
    }

    fn opposite(self) -> Self {
        match self {
            Self::W => Self::E,
            Self::E => Self::W,
            Self::S => Self::N,
            Self::N => Self::S,
            Self::None => Self::None,
        }
    }

    fn to_iso(self) -> Option<Iso> {
        match self {
            Self::W => Some(Iso::W),
            Self::E => Some(Iso::E),
            Self::S => Some(Iso::S),
            Self::N => Some(Iso::N),
            Self::None => None,
        }
    }
}

#[derive(Clone)]
struct Run {
    face: usize,
    uv: Vec<Vec2>,
    p: Vec<Vec3>,
    side: Side,
    closed: bool,
    trim_type: TrimType,
    edge: i32,
    rev3d: bool,
}

struct FaceInfo<'a> {
    s: &'a NurbsSurface,
    dom: [[f64; 2]; 2],
    closed_u: bool,
    closed_v: bool,
}

fn poly_len(p: &[Vec3]) -> f64 {
    p.windows(2).map(|w| length(sub(w[1], w[0]))).sum()
}

fn dist_to_polyline(q: Vec3, p: &[Vec3]) -> f64 {
    if p.len() == 1 {
        return length(sub(q, p[0]));
    }
    let mut d = f64::INFINITY;
    for w in p.windows(2) {
        let ab = sub(w[1], w[0]);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 {
            (dot(sub(q, w[0]), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        d = d.min(length(sub(q, add(w[0], scale(ab, t)))));
    }
    d
}

fn polyline_2d(points: &[Vec2], params: &[f64]) -> OnCurve {
    let mut knots = Vec::with_capacity(params.len() + 2);
    knots.push(params[0]);
    knots.extend_from_slice(params);
    knots.push(*params.last().unwrap());
    OnCurve {
        dim: 2,
        rational: false,
        degree: 1,
        knots,
        cv: points.iter().map(|p| vec![p[0], p[1]]).collect(),
    }
}

fn polyline_3d(points: &[Vec3], params: &[f64]) -> OnCurve {
    let mut knots = Vec::with_capacity(params.len() + 2);
    knots.push(params[0]);
    knots.extend_from_slice(params);
    knots.push(*params.last().unwrap());
    OnCurve {
        dim: 3,
        rational: false,
        degree: 1,
        knots,
        cv: points.iter().map(|p| vec![p[0], p[1], p[2]]).collect(),
    }
}

fn chord_params(p: &[Vec3], uv: &[Vec2]) -> Vec<f64> {
    let use_3d = poly_len(p) > 1e-12;
    let mut t = Vec::with_capacity(p.len());
    t.push(0.0);
    for i in 1..p.len() {
        let d = if use_3d {
            length(sub(p[i], p[i - 1]))
        } else {
            (uv[i][0] - uv[i - 1][0]).hypot(uv[i][1] - uv[i - 1][1])
        };
        t.push(t[i - 1] + d.max(1e-12));
    }
    t
}

fn to_on_surface(s: &NurbsSurface) -> OnSurface {
    let rational = s.is_rational();
    let cv = s
        .data
        .cv
        .iter()
        .map(|row| {
            row.iter()
                .map(|&h| {
                    if rational {
                        vec![h[0], h[1], h[2], h[3]]
                    } else {
                        let p = from_homogeneous(h);
                        vec![p[0], p[1], p[2]]
                    }
                })
                .collect()
        })
        .collect();
    OnSurface {
        rational,
        degree_u: s.data.degree_u,
        degree_v: s.data.degree_v,
        knots_u: s.data.knots_u.clone(),
        knots_v: s.data.knots_v.clone(),
        cv,
    }
}

fn make_face_info(s: &NurbsSurface, tol: f64) -> FaceInfo<'_> {
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    let ts = [0.0, 0.13, 0.37, 0.5, 0.71, 0.93, 1.0];
    let closed_u = ts.iter().all(|&a| {
        let v = v0 + (v1 - v0) * a;
        length(sub(s.point_at(u0, v), s.point_at(u1, v))) < tol
    });
    let closed_v = ts.iter().all(|&a| {
        let u = u0 + (u1 - u0) * a;
        length(sub(s.point_at(u, v0), s.point_at(u, v1))) < tol
    });
    FaceInfo {
        s,
        dom: [[u0, u1], [v0, v1]],
        closed_u,
        closed_v,
    }
}

fn side_of(a: Vec2, b: Vec2, f: &FaceInfo<'_>) -> Side {
    let [[u0, u1], [v0, v1]] = f.dom;
    let eu = (u1 - u0) * 1e-9;
    let ev = (v1 - v0) * 1e-9;
    if (a[0] - u0).abs() < eu && (b[0] - u0).abs() < eu {
        Side::W
    } else if (a[0] - u1).abs() < eu && (b[0] - u1).abs() < eu {
        Side::E
    } else if (a[1] - v0).abs() < ev && (b[1] - v0).abs() < ev {
        Side::S
    } else if (a[1] - v1).abs() < ev && (b[1] - v1).abs() < ev {
        Side::N
    } else {
        Side::None
    }
}

fn snap_to_domain(q: Vec2, f: &FaceInfo<'_>) -> Vec2 {
    let [[u0, u1], [v0, v1]] = f.dom;
    let eu = (u1 - u0) * 1e-8;
    let ev = (v1 - v0) * 1e-8;
    let u = if (q[0] - u0).abs() < eu {
        u0
    } else if (q[0] - u1).abs() < eu {
        u1
    } else {
        q[0]
    };
    let v = if (q[1] - v0).abs() < ev {
        v0
    } else if (q[1] - v1).abs() < ev {
        v1
    } else {
        q[1]
    };
    [u, v]
}

fn refine_run(f: &FaceInfo<'_>, uv: &[Vec2], tol: f64) -> (Vec<Vec2>, Vec<Vec3>) {
    fn seg(
        s: &NurbsSurface,
        a: Vec2,
        pa: Vec3,
        b: Vec2,
        pb: Vec3,
        tol: f64,
        depth: usize,
        out_uv: &mut Vec<Vec2>,
        out_p: &mut Vec<Vec3>,
    ) {
        let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        let pm = s.point_at(m[0], m[1]);
        if depth < 10 && length(sub(pm, scale(add(pa, pb), 0.5))) > tol * 0.25 {
            seg(s, a, pa, m, pm, tol, depth + 1, out_uv, out_p);
            seg(s, m, pm, b, pb, tol, depth + 1, out_uv, out_p);
        } else {
            out_uv.push(b);
            out_p.push(pb);
        }
    }
    let p0 = f.s.point_at(uv[0][0], uv[0][1]);
    let mut out_uv = vec![uv[0]];
    let mut out_p = vec![p0];
    for i in 0..(uv.len() - 1) {
        let pa = *out_p.last().unwrap();
        let pb = f.s.point_at(uv[i + 1][0], uv[i + 1][1]);
        seg(f.s, uv[i], pa, uv[i + 1], pb, tol, 0, &mut out_uv, &mut out_p);
    }
    (out_uv, out_p)
}

fn loop_breaks(f: &FaceInfo<'_>, loop_uv: &[Vec2], p: &[Vec3]) -> Vec<usize> {
    let n = loop_uv.len();
    let sides: Vec<Side> = (0..n)
        .map(|i| side_of(loop_uv[i], loop_uv[(i + 1) % n], f))
        .collect();
    let cos30 = (30.0_f64.to_radians()).cos();
    let mut out = Vec::new();
    for i in 0..n {
        let prev = (i + n - 1) % n;
        if sides[i] != sides[prev] {
            out.push(i);
            continue;
        }
        let d0 = sub(p[i], p[prev]);
        let d1 = sub(p[(i + 1) % n], p[i]);
        let l0 = length(d0);
        let l1 = length(d1);
        if l0 > 1e-12 && l1 > 1e-12 && dot(d0, d1) < cos30 * l0 * l1 {
            out.push(i);
        }
    }
    out
}

fn project_on_poly(q: Vec3, p: &[Vec3]) -> (usize, f64, f64) {
    let mut best_i = 0usize;
    let mut best_t = 0.0;
    let mut best_d = f64::INFINITY;
    for i in 0..p.len().saturating_sub(1) {
        let ab = sub(p[i + 1], p[i]);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 {
            (dot(sub(q, p[i]), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = length(sub(q, add(p[i], scale(ab, t))));
        if d < best_d {
            best_i = i;
            best_t = t;
            best_d = d;
        }
    }
    (best_i, best_t, best_d)
}

fn point_on_poly(p: &[Vec3], seg_i: usize, t: f64) -> Vec3 {
    let a = p[seg_i];
    let b = p[(seg_i + 1).min(p.len() - 1)];
    add(a, scale(sub(b, a), t))
}

struct TempLoop {
    runs: Vec<Run>,
    outer: bool,
}

fn imprint(face_loops: &mut [Vec<TempLoop>], infos: &[FaceInfo<'_>], snap: f64) {
    let mut ends: Vec<(usize, Vec3)> = Vec::new();
    for ls in face_loops.iter() {
        for l in ls {
            for r in &l.runs {
                if r.trim_type == TrimType::Singular || r.closed {
                    continue;
                }
                ends.push((r.face, r.p[0]));
                ends.push((r.face, *r.p.last().unwrap()));
            }
        }
    }

    for ls in face_loops.iter_mut() {
        for l in ls.iter_mut() {
            let mut next: Vec<Run> = Vec::new();
            for r in l.runs.drain(..) {
                if r.trim_type == TrimType::Singular {
                    next.push(r);
                    continue;
                }
                let mut cuts: Vec<(usize, f64)> = Vec::new();
                for &(eface, eq) in &ends {
                    if eface == r.face {
                        continue;
                    }
                    if !r.closed
                        && (length(sub(eq, r.p[0])) < snap
                            || length(sub(eq, *r.p.last().unwrap())) < snap)
                    {
                        continue;
                    }
                    let (pi, pt, pd) = project_on_poly(eq, &r.p);
                    if pd >= snap {
                        continue;
                    }
                    if cuts
                        .iter()
                        .any(|&(ci, ct)| length(sub(point_on_poly(&r.p, ci, ct), point_on_poly(&r.p, pi, pt))) < snap)
                    {
                        continue;
                    }
                    cuts.push((pi, pt));
                }
                if cuts.is_empty() {
                    next.push(r);
                    continue;
                }
                cuts.sort_by(|a, b| {
                    (a.0 as f64 + a.1)
                        .partial_cmp(&(b.0 as f64 + b.1))
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
                let f = &infos[r.face];
                let mut uv = Vec::new();
                let mut p = Vec::new();
                let mut at: Vec<usize> = Vec::new();
                let mut c = 0usize;
                for i in 0..r.p.len() {
                    uv.push(r.uv[i]);
                    p.push(r.p[i]);
                    while c < cuts.len() && cuts[c].0 == i {
                        let t = cuts[c].1;
                        c += 1;
                        if t < 1e-9 {
                            at.push(p.len() - 1);
                            continue;
                        }
                        if t > 1.0 - 1e-9 {
                            at.push(p.len());
                            continue;
                        }
                        let m = [
                            r.uv[i][0] + (r.uv[i + 1][0] - r.uv[i][0]) * t,
                            r.uv[i][1] + (r.uv[i + 1][1] - r.uv[i][1]) * t,
                        ];
                        uv.push(m);
                        p.push(f.s.point_at(m[0], m[1]));
                        at.push(p.len() - 1);
                    }
                }
                at.retain(|&k| k < p.len());
                at.sort_unstable();
                at.dedup();

                if r.closed {
                    let n = p.len() - 1;
                    for k in 0..at.len() {
                        let a = at[k];
                        let b = if k + 1 < at.len() { at[k + 1] } else { at[0] + n };
                        let mut pu = Vec::with_capacity(b - a + 1);
                        let mut pp = Vec::with_capacity(b - a + 1);
                        for j in a..=b {
                            pu.push(uv[j % n]);
                            pp.push(p[j % n]);
                        }
                        next.push(Run {
                            uv: pu,
                            p: pp,
                            closed: false,
                            ..r.clone()
                        });
                    }
                } else {
                    let mut a = 0usize;
                    for &k in &at {
                        if k <= a || k >= p.len() - 1 {
                            continue;
                        }
                        next.push(Run {
                            uv: uv[a..=k].to_vec(),
                            p: p[a..=k].to_vec(),
                            closed: false,
                            ..r.clone()
                        });
                        a = k;
                    }
                    next.push(Run {
                        uv: uv[a..].to_vec(),
                        p: p[a..].to_vec(),
                        closed: false,
                        ..r
                    });
                }
            }
            l.runs = next;
        }
    }
}

fn rotate_closed(r: &mut Run, q: Vec3, f: &FaceInfo<'_>) {
    let n = r.p.len() - 1;
    let (i, t, _) = project_on_poly(q, &r.p[..=n]);
    if t < 1e-9 || t > 1.0 - 1e-9 {
        let k = if t < 1e-9 { i } else { (i + 1) % n };
        let mut new_uv = r.uv[k..n].to_vec();
        new_uv.extend_from_slice(&r.uv[..=k]);
        let mut new_p = r.p[k..n].to_vec();
        new_p.extend_from_slice(&r.p[..=k]);
        r.uv = new_uv;
        r.p = new_p;
        return;
    }
    let uvq = [
        r.uv[i][0] + (r.uv[i + 1][0] - r.uv[i][0]) * t,
        r.uv[i][1] + (r.uv[i + 1][1] - r.uv[i][1]) * t,
    ];
    let pq = f.s.point_at(uvq[0], uvq[1]);
    let mut new_uv = Vec::with_capacity(n + 2);
    new_uv.push(uvq);
    new_uv.extend_from_slice(&r.uv[(i + 1)..n]);
    new_uv.extend_from_slice(&r.uv[..=i]);
    new_uv.push(uvq);

    let mut new_p = Vec::with_capacity(n + 2);
    new_p.push(pq);
    new_p.extend_from_slice(&r.p[(i + 1)..n]);
    new_p.extend_from_slice(&r.p[..=i]);
    new_p.push(pq);

    r.uv = new_uv;
    r.p = new_p;
}

fn at_fraction(p: &[Vec3], f: f64) -> Vec3 {
    let target = poly_len(p) * f;
    let mut acc = 0.0;
    for i in 1..p.len() {
        let l = length(sub(p[i], p[i - 1]));
        if acc + l >= target && l > 0.0 {
            return add(p[i - 1], scale(sub(p[i], p[i - 1]), (target - acc) / l));
        }
        acc += l;
    }
    *p.last().unwrap()
}

fn interior_iso(r: &mut Run, f: &FaceInfo<'_>) -> Iso {
    let [[u0, u1], [v0, v1]] = f.dom;
    let u_first = r.uv[0][0];
    if r.uv.iter().all(|q| (q[0] - u_first).abs() < (u1 - u0) * 1e-8) {
        for q in &mut r.uv {
            q[0] = u_first;
        }
        return Iso::X;
    }
    let v_first = r.uv[0][1];
    if r.uv.iter().all(|q| (q[1] - v_first).abs() < (v1 - v0) * 1e-8) {
        for q in &mut r.uv {
            q[1] = v_first;
        }
        return Iso::Y;
    }
    Iso::None
}

/// Build complete openNURBS [`OnBrep`] topology (`vertices`, `edges`, `trims`, `loops`, `faces`)
/// from a slice of (possibly trimmed) [`NurbsSurface`]s.
pub fn brep_topology(faces: &[NurbsSurface], tol: f64, join: bool) -> OnBrep {
    let infos: Vec<FaceInfo<'_>> = faces.iter().map(|s| make_face_info(s, tol)).collect();
    let mut out = OnBrep::default();
    let mut temp_face_loops: Vec<Vec<TempLoop>> = Vec::with_capacity(infos.len());

    for (fi, f) in infos.iter().enumerate() {
        let r = face_region(f.s);
        let mut loops = Vec::new();
        for (k, raw) in std::iter::once(&r.outer).chain(r.holes.iter()).enumerate() {
            let mut loop_uv: Vec<Vec2> = Vec::with_capacity(raw.len());
            for (i, &q) in raw.iter().enumerate() {
                if i == 0 || (q[0] - raw[i - 1][0]).hypot(q[1] - raw[i - 1][1]) > 1e-14 {
                    loop_uv.push(q);
                }
            }
            if loop_uv.len() > 1 {
                let first = loop_uv[0];
                let last = *loop_uv.last().unwrap();
                if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-14 {
                    loop_uv.pop();
                }
            }
            if loop_uv.len() < 2 {
                continue;
            }
            let outer = k == 0;
            if (signed_area(&loop_uv) > 0.0) != outer {
                loop_uv.reverse();
            }
            for q in &mut loop_uv {
                *q = snap_to_domain(*q, f);
            }
            let p3: Vec<Vec3> = loop_uv.iter().map(|&q| f.s.point_at(q[0], q[1])).collect();
            let br = loop_breaks(f, &loop_uv, &p3);
            let n = loop_uv.len();
            let starts = if br.is_empty() { vec![0] } else { br.clone() };
            let mut runs: Vec<Run> = Vec::with_capacity(starts.len());
            for j in 0..starts.len() {
                let a = starts[j];
                let b = if j + 1 < starts.len() {
                    starts[j + 1]
                } else {
                    starts[0] + n
                };
                let mut uv_seg = Vec::with_capacity(b - a + 1);
                for idx in a..=b {
                    uv_seg.push(loop_uv[idx % n]);
                }
                let side = side_of(uv_seg[0], uv_seg[1], f);
                let (ref_uv, ref_p) = refine_run(f, &uv_seg, tol);
                runs.push(Run {
                    face: fi,
                    uv: ref_uv,
                    p: ref_p,
                    side,
                    closed: br.is_empty(),
                    trim_type: TrimType::Boundary,
                    edge: -1,
                    rev3d: false,
                });
            }

            // Merge tiny non-side slivers into an adjacent non-side run.
            let mut j = 0usize;
            while j < runs.len() && runs.len() > 1 {
                if runs[j].side.is_some() || poly_len(&runs[j].p) >= tol {
                    j += 1;
                    continue;
                }
                let pi = (j + runs.len() - 1) % runs.len();
                let ni = (j + 1) % runs.len();
                if !runs[pi].side.is_some() {
                    let removed = runs.remove(j);
                    let target = if pi < j { pi } else { pi - 1 };
                    runs[target].uv.extend_from_slice(&removed.uv[1..]);
                    runs[target].p.extend_from_slice(&removed.p[1..]);
                } else if !runs[ni].side.is_some() {
                    let removed = runs.remove(j);
                    let target = if ni < j { ni } else { ni - 1 };
                    let mut uvs = removed.uv;
                    uvs.extend_from_slice(&runs[target].uv[1..]);
                    let mut ps = removed.p;
                    ps.extend_from_slice(&runs[target].p[1..]);
                    runs[target].uv = uvs;
                    runs[target].p = ps;
                } else {
                    j += 1;
                }
            }
            loops.push(TempLoop { runs, outer });
        }
        temp_face_loops.push(loops);
    }

    for ls in &mut temp_face_loops {
        for l in ls {
            for r in &mut l.runs {
                if r.side.is_some() && poly_len(&r.p) < tol {
                    r.trim_type = TrimType::Singular;
                }
            }
        }
    }
    if join {
        imprint(&mut temp_face_loops, &infos, tol * 20.0);
    }

    // Flatten runs into an arena indexed by `usize`.
    struct IndexedLoop {
        run_ids: Vec<usize>,
        outer: bool,
    }
    let mut all_runs: Vec<Run> = Vec::new();
    let mut face_loops: Vec<Vec<IndexedLoop>> = Vec::with_capacity(temp_face_loops.len());
    for ls in temp_face_loops {
        let mut iloops = Vec::with_capacity(ls.len());
        for tl in ls {
            let mut run_ids = Vec::with_capacity(tl.runs.len());
            for r in tl.runs {
                run_ids.push(all_runs.len());
                all_runs.push(r);
            }
            iloops.push(IndexedLoop {
                run_ids,
                outer: tl.outer,
            });
        }
        face_loops.push(iloops);
    }

    let snap = tol * 20.0;
    let near = |a: Vec3, b: Vec3| length(sub(a, b)) < snap;
    let first_pt = |r: &Run| r.p[0];
    let last_pt = |r: &Run| *r.p.last().unwrap();
    let closed_3d = |r: &Run| near(first_pt(r), last_pt(r)) && poly_len(&r.p) > snap * 4.0;

    let vertex_at = |out: &mut OnBrep, q: Vec3| -> usize {
        for (i, v) in out.vertices.iter().enumerate() {
            if length(sub(v.point, q)) < snap {
                return i;
            }
        }
        out.vertices.push(OnVertex {
            point: q,
            edges: Vec::new(),
            tolerance: 0.0,
        });
        out.vertices.len() - 1
    };

    let new_edge = |out: &mut OnBrep, r: &Run| -> i32 {
        let t = chord_params(&r.p, &r.uv);
        out.c3.push(polyline_3d(&r.p, &t));
        let v0 = vertex_at(out, first_pt(r));
        let v1 = vertex_at(out, last_pt(r));
        let dom = [t[0], *t.last().unwrap()];
        out.edges.push(OnEdge {
            c3: out.c3.len() - 1,
            vertices: [v0, v1],
            trims: Vec::new(),
            tolerance: 0.0,
            domain: dom,
        });
        (out.edges.len() - 1) as i32
    };

    // 1. Seams on closed surface directions
    for ri in 0..all_runs.len() {
        if all_runs[ri].trim_type != TrimType::Boundary || all_runs[ri].edge >= 0 {
            continue;
        }
        let r_face = all_runs[ri].face;
        let r_side = all_runs[ri].side;
        let opp = r_side.opposite();
        let f = &infos[r_face];
        let dir_closed = match r_side {
            Side::W | Side::E => f.closed_u,
            Side::S | Side::N => f.closed_v,
            Side::None => false,
        };
        if !opp.is_some() || !dir_closed {
            continue;
        }
        let rf = first_pt(&all_runs[ri]);
        let rl = last_pt(&all_runs[ri]);
        let partner = (0..all_runs.len()).find(|&oi| {
            oi != ri
                && all_runs[oi].face == r_face
                && all_runs[oi].edge < 0
                && all_runs[oi].side == opp
                && all_runs[oi].trim_type == TrimType::Boundary
                && near(first_pt(&all_runs[oi]), rl)
                && near(last_pt(&all_runs[oi]), rf)
        });
        if let Some(mi) = partner {
            let eid = new_edge(&mut out, &all_runs[ri]);
            all_runs[ri].trim_type = TrimType::Seam;
            all_runs[mi].trim_type = TrimType::Seam;
            all_runs[ri].edge = eid;
            all_runs[mi].edge = eid;
            all_runs[mi].rev3d = true;
        }
    }

    // 2. Mated edges shared between distinct faces
    if join {
        for ri in 0..all_runs.len() {
            if all_runs[ri].trim_type != TrimType::Boundary || all_runs[ri].edge >= 0 {
                continue;
            }
            let r_closed3 = closed_3d(&all_runs[ri]);
            let r_len = poly_len(&all_runs[ri].p);
            let r_mid = all_runs[ri].p[all_runs[ri].p.len() / 2];

            let mut matched: Option<(usize, bool)> = None;
            for oi in 0..all_runs.len() {
                if oi == ri
                    || all_runs[oi].face == all_runs[ri].face
                    || all_runs[oi].trim_type != TrimType::Boundary
                    || all_runs[oi].edge >= 0
                {
                    continue;
                }
                if closed_3d(&all_runs[oi]) != r_closed3 {
                    continue;
                }
                if (poly_len(&all_runs[oi].p) - r_len).abs() > snap.max(r_len * 0.02) {
                    continue;
                }
                let o_mid = all_runs[oi].p[all_runs[oi].p.len() / 2];
                if dist_to_polyline(o_mid, &all_runs[ri].p) > snap
                    || dist_to_polyline(r_mid, &all_runs[oi].p) > snap
                {
                    continue;
                }

                let rev = if r_closed3 {
                    if all_runs[oi].closed {
                        let target = first_pt(&all_runs[ri]);
                        let oface = all_runs[oi].face;
                        rotate_closed(&mut all_runs[oi], target, &infos[oface]);
                    } else if all_runs[ri].closed {
                        let target = first_pt(&all_runs[oi]);
                        let rface = all_runs[ri].face;
                        rotate_closed(&mut all_runs[ri], target, &infos[rface]);
                    } else if !near(first_pt(&all_runs[oi]), first_pt(&all_runs[ri])) {
                        continue;
                    }
                    let q = at_fraction(&all_runs[ri].p, 0.25);
                    length(sub(at_fraction(&all_runs[oi].p, 0.75), q))
                        < length(sub(at_fraction(&all_runs[oi].p, 0.25), q))
                } else if near(first_pt(&all_runs[oi]), first_pt(&all_runs[ri]))
                    && near(last_pt(&all_runs[oi]), last_pt(&all_runs[ri]))
                {
                    false
                } else if near(first_pt(&all_runs[oi]), last_pt(&all_runs[ri]))
                    && near(last_pt(&all_runs[oi]), first_pt(&all_runs[ri]))
                {
                    true
                } else {
                    continue;
                };
                matched = Some((oi, rev));
                break;
            }

            if let Some((oi, rev)) = matched {
                let eid = new_edge(&mut out, &all_runs[ri]);
                all_runs[ri].trim_type = TrimType::Mated;
                all_runs[oi].trim_type = TrimType::Mated;
                all_runs[ri].edge = eid;
                all_runs[oi].edge = eid;
                all_runs[oi].rev3d = rev;
            }
        }
    }

    // 3. Remaining boundary trims get naked edges
    for r in &mut all_runs {
        if r.trim_type == TrimType::Boundary && r.edge < 0 {
            r.edge = new_edge(&mut out, r);
        }
    }

    // 4. Iso classification and corner re-joining in (u, v)
    let mut iso_of = vec![Iso::None; all_runs.len()];
    for (fi, f) in infos.iter().enumerate() {
        for l in &face_loops[fi] {
            for &ri in &l.run_ids {
                let side_iso = all_runs[ri].side.to_iso();
                iso_of[ri] = side_iso.unwrap_or_else(|| interior_iso(&mut all_runs[ri], f));
            }
            let n = l.run_ids.len();
            for j in 0..n {
                let ra = l.run_ids[j];
                let rb = l.run_ids[(j + 1) % n];
                let ia = iso_of[ra];
                let ib = iso_of[rb];
                let end = *all_runs[ra].uv.last().unwrap();
                let start = all_runs[rb].uv[0];
                let x_fixed = |iso: Iso| matches!(iso, Iso::X | Iso::W | Iso::E);
                let y_fixed = |iso: Iso| matches!(iso, Iso::Y | Iso::S | Iso::N);
                let cx = if x_fixed(ia) {
                    end[0]
                } else if x_fixed(ib) {
                    start[0]
                } else {
                    end[0]
                };
                let cy = if y_fixed(ia) {
                    end[1]
                } else if y_fixed(ib) {
                    start[1]
                } else {
                    end[1]
                };
                *all_runs[ra].uv.last_mut().unwrap() = [cx, cy];
                all_runs[rb].uv[0] = [cx, cy];
            }
        }
    }

    // 5. Populate surfaces, faces, loops, trims
    for (fi, f) in infos.iter().enumerate() {
        out.surfaces.push(to_on_surface(f.s));
        let mut loop_ids = Vec::with_capacity(face_loops[fi].len());
        for l in &face_loops[fi] {
            let li = out.loops.len();
            out.loops.push(OnLoop {
                trims: Vec::new(),
                loop_type: if l.outer {
                    LoopType::Outer
                } else {
                    LoopType::Inner
                },
                face: fi,
            });
            loop_ids.push(li);
            for &ri in &l.run_ids {
                let r = &all_runs[ri];
                let iso = iso_of[ri];
                let t = chord_params(&r.p, &r.uv);
                out.c2.push(polyline_2d(&r.uv, &t));
                let ti = out.trims.len();
                let v0 = vertex_at(&mut out, first_pt(r));
                let v1 = if r.trim_type == TrimType::Singular {
                    v0
                } else {
                    vertex_at(&mut out, last_pt(r))
                };
                let dom = [t[0], *t.last().unwrap()];
                out.trims.push(OnTrim {
                    c2: out.c2.len() - 1,
                    edge: if r.trim_type == TrimType::Singular {
                        -1
                    } else {
                        r.edge
                    },
                    vertices: [v0, v1],
                    rev3d: r.rev3d,
                    trim_type: r.trim_type,
                    iso,
                    loop_idx: li,
                    tolerance: [0.0, 0.0],
                    domain: dom,
                });
                out.loops[li].trims.push(ti);
                if r.edge >= 0 && r.trim_type != TrimType::Singular {
                    out.edges[r.edge as usize].trims.push(ti);
                }
            }
        }
        out.faces.push(OnFace {
            loops: loop_ids,
            surface: fi,
            reversed: false,
        });
    }

    for (ei, e) in out.edges.iter().enumerate() {
        out.vertices[e.vertices[0]].edges.push(ei);
        out.vertices[e.vertices[1]].edges.push(ei);
    }

    // 6. Edge and vertex tolerances
    for r in &all_runs {
        if r.edge < 0 || r.trim_type == TrimType::Singular {
            continue;
        }
        let ei = r.edge as usize;
        let c3_pts: Vec<Vec3> = out.c3[out.edges[ei].c3]
            .cv
            .iter()
            .map(|p| [p[0], p[1], p[2]])
            .collect();
        let mut d = 0.0_f64;
        for w in r.uv.windows(2) {
            let m = [(w[0][0] + w[1][0]) * 0.5, (w[0][1] + w[1][1]) * 0.5];
            d = d.max(dist_to_polyline(infos[r.face].s.point_at(m[0], m[1]), &c3_pts));
        }
        for &q in &r.p {
            d = d.max(dist_to_polyline(q, &c3_pts));
        }
        if d > 1e-9 {
            out.edges[ei].tolerance = out.edges[ei].tolerance.max(d * 1.01);
        }
    }
    for r in &all_runs {
        for q in [first_pt(r), last_pt(r)] {
            let vi = vertex_at(&mut out, q);
            let d = length(sub(out.vertices[vi].point, q));
            if d > 1e-9 {
                out.vertices[vi].tolerance = out.vertices[vi].tolerance.max(d * 1.01);
            }
        }
    }
    out
}

// ---------------------------------------------------------------- Binary Archive Encoder

const TCODE_CRC: u32 = 0x8000;
const TCODE_ANONYMOUS_CHUNK: u32 = 0x4000_0000 | TCODE_CRC;
const TCODE_OPENNURBS_CLASS: u32 = 0x0002_0000 | 0x7ffa;
const TCODE_OPENNURBS_CLASS_UUID: u32 = 0x0002_0000 | TCODE_CRC | 0x7ffb;
const TCODE_OPENNURBS_CLASS_DATA: u32 = 0x0002_0000 | TCODE_CRC | 0x7ffc;
const TCODE_OPENNURBS_CLASS_END: u32 = 0x0002_0000 | 0x8000_0000 | 0x7fff;
const ON_UNSET_VALUE: f64 = -1.234_321_012_343_21e308;

const UUID_BREP: &str = "60B5DBC5-E660-11d3-BFE4-0010830122F0";
const UUID_NURBS_CURVE: &str = "4ED7D4DD-E947-11d3-BFE5-0010830122F0";
const UUID_NURBS_SURFACE: &str = "4ED7D4DE-E947-11d3-BFE5-0010830122F0";
const UUID_ZERO: &str = "00000000-0000-0000-0000-000000000000";

const fn build_crc_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut n = 0usize;
    while n < 256 {
        let mut c = n as u32;
        let mut k = 0;
        while k < 8 {
            if (c & 1) != 0 {
                c = 0xEDB8_8320 ^ (c >> 1);
            } else {
                c >>= 1;
            }
            k += 1;
        }
        table[n] = c;
        n += 1;
    }
    table
}

const CRC_TABLE: [u32; 256] = build_crc_table();

/// Standard zlib / openNURBS `ON_CRC32` checksum.
pub fn crc32(bytes: &[u8], crc: u32) -> u32 {
    let mut c = !crc;
    for &b in bytes {
        c = CRC_TABLE[((c ^ (b as u32)) & 0xff) as usize] ^ (c >> 8);
    }
    !c
}

struct ChunkState {
    tcode: u32,
    start: usize,
    seg: usize,
    crc: u32,
}

struct ArchiveWriter {
    buf: Vec<u8>,
    chunks: Vec<ChunkState>,
}

impl ArchiveWriter {
    fn new() -> Self {
        Self {
            buf: Vec::with_capacity(16 * 1024),
            chunks: Vec::new(),
        }
    }

    #[inline]
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    #[inline]
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }

    #[inline]
    fn i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn i64(&mut self, v: i64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn f64s(&mut self, vs: &[f64]) {
        for &v in vs {
            self.f64(v);
        }
    }

    fn ints_usize(&mut self, vs: &[usize]) {
        self.i32(vs.len() as i32);
        for &v in vs {
            self.i32(v as i32);
        }
    }

    fn uuid(&mut self, s: &str) {
        let h: String = s.chars().filter(|&c| c != '-').collect();
        let d1 = u32::from_str_radix(&h[0..8], 16).unwrap_or(0);
        let d2 = u16::from_str_radix(&h[8..12], 16).unwrap_or(0);
        let d3 = u16::from_str_radix(&h[12..16], 16).unwrap_or(0);
        self.u32(d1);
        self.buf.extend_from_slice(&d2.to_le_bytes());
        self.buf.extend_from_slice(&d3.to_le_bytes());
        for i in (16..32).step_by(2) {
            let b = u8::from_str_radix(&h[i..i + 2], 16).unwrap_or(0);
            self.u8(b);
        }
    }

    #[inline]
    fn version(&mut self, major: u8, minor: u8) {
        self.u8(major * 16 + minor);
    }

    fn pause_parent(&mut self) {
        if let Some(p) = self.chunks.last_mut() {
            p.crc = crc32(&self.buf[p.seg..], p.crc);
        }
    }

    fn resume_parent(&mut self) {
        let len = self.buf.len();
        if let Some(p) = self.chunks.last_mut() {
            p.seg = len;
        }
    }

    fn begin(&mut self, tcode: u32) {
        self.pause_parent();
        self.u32(tcode);
        self.i64(0);
        let pos = self.buf.len();
        self.chunks.push(ChunkState {
            tcode,
            start: pos,
            seg: pos,
            crc: 0,
        });
    }

    fn end(&mut self) {
        let c = self.chunks.pop().expect("unbalanced chunk end");
        if (c.tcode & TCODE_CRC) != 0 {
            let crc_val = crc32(&self.buf[c.seg..], c.crc);
            self.u32(crc_val);
        }
        let body_len = (self.buf.len() - c.start) as i64;
        self.buf[(c.start - 8)..c.start].copy_from_slice(&body_len.to_le_bytes());
        self.resume_parent();
    }

    fn short(&mut self, tcode: u32, value: i64) {
        self.pause_parent();
        self.u32(tcode);
        self.i64(value);
        self.resume_parent();
    }
}

fn write_object<F: FnOnce(&mut ArchiveWriter)>(w: &mut ArchiveWriter, class_id: &str, body: F) {
    w.begin(TCODE_OPENNURBS_CLASS);
    w.begin(TCODE_OPENNURBS_CLASS_UUID);
    w.uuid(class_id);
    w.end();
    w.begin(TCODE_OPENNURBS_CLASS_DATA);
    body(w);
    w.end();
    w.short(TCODE_OPENNURBS_CLASS_END, 0);
    w.end();
}

fn write_on_curve(w: &mut ArchiveWriter, c: &OnCurve) {
    write_object(w, UUID_NURBS_CURVE, |w| {
        w.version(1, 1);
        w.i32(c.dim as i32);
        w.i32(i32::from(c.rational));
        w.i32((c.degree + 1) as i32);
        w.i32(c.cv.len() as i32);
        w.i32(0);
        w.i32(0);
        w.f64s(&[1.0, 0.0, 0.0, -1.0, 0.0, 0.0]);
        let rk = rhino_knots(&c.knots);
        w.i32(rk.len() as i32);
        w.f64s(&rk);
        w.i32(c.cv.len() as i32);
        let size = (c.dim as usize) + usize::from(c.rational);
        for p in &c.cv {
            w.f64s(&p[..size]);
        }
        w.bool(false);
    });
}

fn write_on_surface(w: &mut ArchiveWriter, s: &OnSurface) {
    write_object(w, UUID_NURBS_SURFACE, |w| {
        w.version(1, 0);
        w.i32(3);
        w.i32(i32::from(s.rational));
        w.i32((s.degree_u + 1) as i32);
        w.i32((s.degree_v + 1) as i32);
        w.i32(s.cv.len() as i32);
        w.i32(s.cv[0].len() as i32);
        w.i32(0);
        w.i32(0);
        w.f64s(&[1.0, 0.0, 0.0, -1.0, 0.0, 0.0]);
        let rku = rhino_knots(&s.knots_u);
        let rkv = rhino_knots(&s.knots_v);
        w.i32(rku.len() as i32);
        w.f64s(&rku);
        w.i32(rkv.len() as i32);
        w.f64s(&rkv);
        w.i32((s.cv.len() * s.cv[0].len()) as i32);
        let size = if s.rational { 4 } else { 3 };
        for row in &s.cv {
            for p in row {
                w.f64s(&p[..size]);
            }
        }
    });
}

fn write_array<T, F, A>(
    w: &mut ArchiveWriter,
    items: &[T],
    minor: u8,
    mut write_item: F,
    after: Option<A>,
) where
    F: FnMut(&mut ArchiveWriter, &T, usize),
    A: FnOnce(&mut ArchiveWriter),
{
    w.begin(TCODE_ANONYMOUS_CHUNK);
    w.version(1, minor);
    w.i32(items.len() as i32);
    for (i, item) in items.iter().enumerate() {
        write_item(w, item, i);
    }
    if let Some(after_fn) = after {
        after_fn(w);
    }
    w.end();
}

/// Encode [`OnBrep`] into `ON_BinaryArchive::WriteObject(ON_Brep)` bytes (openNURBS archive version 60).
pub fn encode_on_brep(b: &OnBrep) -> Vec<u8> {
    let mut w = ArchiveWriter::new();
    write_object(&mut w, UUID_BREP, |w| {
        w.version(3, 3);
        write_array(
            w,
            &b.c2,
            0,
            |w, c, _| {
                w.i32(1);
                write_on_curve(w, c);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.c3,
            0,
            |w, c, _| {
                w.i32(1);
                write_on_curve(w, c);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.surfaces,
            0,
            |w, s, _| {
                w.i32(1);
                write_on_surface(w, s);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.vertices,
            0,
            |w, v, i| {
                w.i32(i as i32);
                w.f64s(&v.point);
                w.ints_usize(&v.edges);
                w.f64(v.tolerance);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.edges,
            0,
            |w, e, i| {
                w.i32(i as i32);
                w.i32(e.c3 as i32);
                w.i32(0);
                w.f64s(&e.domain);
                w.i32(e.vertices[0] as i32);
                w.i32(e.vertices[1] as i32);
                w.ints_usize(&e.trims);
                w.f64(e.tolerance);
                w.f64s(&e.domain);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.trims,
            0,
            |w, t, i| {
                w.i32(i as i32);
                w.i32(t.c2 as i32);
                w.f64s(&t.domain);
                w.i32(t.edge);
                w.i32(t.vertices[0] as i32);
                w.i32(t.vertices[1] as i32);
                w.i32(i32::from(t.rev3d));
                w.i32(t.trim_type as i32);
                w.i32(t.iso as i32);
                w.i32(t.loop_idx as i32);
                w.f64s(&t.tolerance);
                w.f64s(&t.domain);
                for _ in 0..32 {
                    w.u8(0);
                }
                w.f64(ON_UNSET_VALUE);
                w.f64(ON_UNSET_VALUE);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        write_array(
            w,
            &b.loops,
            0,
            |w, l, i| {
                w.i32(i as i32);
                w.ints_usize(&l.trims);
                w.i32(l.loop_type as i32);
                w.i32(l.face as i32);
            },
            None::<fn(&mut ArchiveWriter)>,
        );
        let face_count = b.faces.len();
        write_array(
            w,
            &b.faces,
            1,
            |w, f, i| {
                w.i32(i as i32);
                w.ints_usize(&f.loops);
                w.i32(f.surface as i32);
                w.i32(i32::from(f.reversed));
                w.i32(0);
            },
            Some(|w: &mut ArchiveWriter| {
                for _ in 0..face_count {
                    w.uuid(UUID_ZERO);
                }
            }),
        );
        w.f64s(&[1.0, 0.0, 0.0, -1.0, 0.0, 0.0]);
        for _ in 0..2 {
            w.begin(TCODE_ANONYMOUS_CHUNK);
            for _ in 0..face_count {
                w.u8(0);
            }
            w.end();
        }
        w.i32(0);
        w.begin(TCODE_ANONYMOUS_CHUNK);
        w.i32(1);
        w.i32(1);
        w.bool(false);
        w.end();
    });
    w.buf
}
