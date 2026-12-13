use crate::vec::Vec2;

/// Trimmed 2D region in `(u, v)` parameter space: `outer` is CCW, `holes` are CW.
#[derive(Debug, Clone, PartialEq)]
pub struct Region {
    pub outer: Vec<Vec2>,
    pub holes: Vec<Vec<Vec2>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopClosest {
    pub index: usize,
    pub t: f64,
    pub point: Vec2,
    pub dist: f64,
}

pub fn signed_area(loop_pts: &[Vec2]) -> f64 {
    let n = loop_pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..n {
        let p = loop_pts[i];
        let q = loop_pts[(i + 1) % n];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

pub fn orient(loop_pts: &[Vec2], ccw: bool) -> Vec<Vec2> {
    if (signed_area(loop_pts) > 0.0) == ccw {
        loop_pts.to_vec()
    } else {
        let mut out = loop_pts.to_vec();
        out.reverse();
        out
    }
}

pub fn point_in_loop(p: Vec2, loop_pts: &[Vec2]) -> bool {
    let n = loop_pts.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = loop_pts[i];
        let b = loop_pts[j];
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < ((b[0] - a[0]) * (p[1] - a[1])) / (b[1] - a[1]) + a[0]
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

pub fn point_in_region(p: Vec2, r: &Region) -> bool {
    point_in_loop(p, &r.outer) && !r.holes.iter().any(|h| point_in_loop(p, h))
}

pub fn region_area(r: &Region) -> f64 {
    signed_area(&r.outer).abs() - r.holes.iter().map(|h| signed_area(h).abs()).sum::<f64>()
}

pub fn dist_to_segment2(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t)
}

pub fn closest_on_loop(p: Vec2, loop_pts: &[Vec2]) -> LoopClosest {
    let n = loop_pts.len();
    if n == 0 {
        return LoopClosest {
            index: 0,
            t: 0.0,
            point: p,
            dist: f64::INFINITY,
        };
    }
    let mut best = LoopClosest {
        index: 0,
        t: 0.0,
        point: loop_pts[0],
        dist: f64::INFINITY,
    };
    for i in 0..n {
        let a = loop_pts[i];
        let b = loop_pts[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 {
            (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = [a[0] + dx * t, a[1] + dy * t];
        let d = (p[0] - q[0]).hypot(p[1] - q[1]);
        if d < best.dist {
            best = LoopClosest {
                index: i,
                t,
                point: q,
                dist: d,
            };
        }
    }
    best
}

pub fn dist_to_region_boundary(p: Vec2, r: &Region) -> f64 {
    let mut d = closest_on_loop(p, &r.outer).dist;
    for h in &r.holes {
        d = d.min(closest_on_loop(p, h).dist);
    }
    d
}

/// Intersection of segments `ab` and `cd`: `(t, s)` both in `[0, 1]`. Parallel/collinear returns `None`.
pub fn segment_intersection(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Option<(f64, f64)> {
    let rx = b[0] - a[0];
    let ry = b[1] - a[1];
    let sx = d[0] - c[0];
    let sy = d[1] - c[1];
    let den = rx * sy - ry * sx;
    let scale = rx.hypot(ry) * sx.hypot(sy);
    if scale == 0.0 || den.abs() <= 1e-14 * scale {
        return None;
    }
    let qx = c[0] - a[0];
    let qy = c[1] - a[1];
    let t = (qx * sy - qy * sx) / den;
    let s = (qx * ry - qy * rx) / den;
    if !(0.0..=1.0).contains(&t) || !(0.0..=1.0).contains(&s) {
        return None;
    }
    Some((t, s))
}

pub fn bbox2(points: &[Vec2]) -> (Vec2, Vec2) {
    let mut lo = [f64::INFINITY, f64::INFINITY];
    let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in points {
        lo[0] = lo[0].min(p[0]);
        lo[1] = lo[1].min(p[1]);
        hi[0] = hi[0].max(p[0]);
        hi[1] = hi[1].max(p[1]);
    }
    (lo, hi)
}

pub fn interior_point(r: &Region) -> Vec2 {
    if r.outer.is_empty() {
        return [0.0, 0.0];
    }
    let (lo, hi) = bbox2(&r.outer);
    let mut best = r.outer[0];
    let mut best_d = -1.0;
    let lines = 23usize;
    for k in 1..=lines {
        let kf = k as f64;
        let y = lo[1] + ((hi[1] - lo[1]) * (kf - 0.5 + 0.0123456 * kf)) / (lines as f64 + 0.2);
        let mut xs = Vec::new();
        for loop_pts in std::iter::once(&r.outer).chain(r.holes.iter()) {
            let n = loop_pts.len();
            if n < 2 {
                continue;
            }
            let mut j = n - 1;
            for i in 0..n {
                let a = loop_pts[i];
                let b = loop_pts[j];
                if (a[1] > y) != (b[1] > y) {
                    xs.push(a[0] + ((y - a[1]) * (b[0] - a[0])) / (b[1] - a[1]));
                }
                j = i;
            }
        }
        xs.sort_by(|p, q| p.partial_cmp(q).unwrap_or(std::cmp::Ordering::Equal));
        let mut i = 0;
        while i + 1 < xs.len() {
            let p = [(xs[i] + xs[i + 1]) * 0.5, y];
            let d = dist_to_region_boundary(p, r).min((xs[i + 1] - xs[i]) * 0.5);
            if d > best_d {
                best_d = d;
                best = p;
            }
            i += 2;
        }
    }
    best
}

pub fn map_region<F: Fn(Vec2) -> Vec2>(r: &Region, f: F) -> Region {
    Region {
        outer: r.outer.iter().map(|&p| f(p)).collect(),
        holes: r.holes.iter().map(|h| h.iter().map(|&p| f(p)).collect()).collect(),
    }
}

pub fn densify_loop(loop_pts: &[Vec2], max_len: f64) -> Vec<Vec2> {
    let mut out = Vec::new();
    let n = loop_pts.len();
    if n == 0 || !(max_len > 0.0) {
        return loop_pts.to_vec();
    }
    for i in 0..n {
        let a = loop_pts[i];
        let b = loop_pts[(i + 1) % n];
        out.push(a);
        let k = ((b[0] - a[0]).hypot(b[1] - a[1]) / max_len).ceil() as usize;
        for j in 1..k {
            let t = j as f64 / k as f64;
            out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    }
    out
}

pub fn clean_loop(loop_pts: &[Vec2], eps: f64) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(loop_pts.len());
    for &p in loop_pts {
        if let Some(&q) = out.last() {
            if (p[0] - q[0]).hypot(p[1] - q[1]) > eps {
                out.push(p);
            }
        } else {
            out.push(p);
        }
    }
    while out.len() > 1 {
        let first = out[0];
        let last = out[out.len() - 1];
        if (first[0] - last[0]).hypot(first[1] - last[1]) <= eps {
            out.pop();
        } else {
            break;
        }
    }
    out
}
