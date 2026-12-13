//! 2D planar loop arrangement, cutting-polyline region splitting, and nested outer/hole
//! [`Region`] classification.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::geom2d::{
    bbox2, interior_point, orient, point_in_loop, point_in_region, segment_intersection,
    signed_area, Region,
};
use crate::vec::Vec2;

struct Seg {
    a: Vec2,
    b: Vec2,
    splits: Vec<(f64, Vec2)>,
}

fn on_seg(p: Vec2, s: &Seg, touch: f64) -> Option<f64> {
    let dx = s.b[0] - s.a[0];
    let dy = s.b[1] - s.a[1];
    let l2 = dx * dx + dy * dy;
    if l2 <= 0.0 {
        return None;
    }
    let t = ((p[0] - s.a[0]) * dx + (p[1] - s.a[1]) * dy) / l2;
    if t <= 0.0 || t >= 1.0 {
        return None;
    }
    if (s.a[0] + dx * t - p[0]).hypot(s.a[1] + dy * t - p[1]) <= touch {
        Some(t)
    } else {
        None
    }
}

/// Core planar arrangement solver: intersects all segments, splits T-junctions, snaps vertices,
/// prunes dangling branches, traces bounded CCW faces, and assigns inner CW contours as holes.
fn planar_arrangement_faces(mut segs: Vec<Seg>, eps: f64, touch: f64) -> Vec<Region> {
    if segs.is_empty() {
        return Vec::new();
    }

    // ---- Pairwise intersections accelerated with a uniform grid
    let mut endpoints = Vec::with_capacity(segs.len() * 2);
    for s in &segs {
        endpoints.push(s.a);
        endpoints.push(s.b);
    }
    let (lo, hi) = bbox2(&endpoints);
    let w = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(eps);
    let n = (((segs.len() as f64).sqrt() / 2.0).ceil() as isize).clamp(1, 256) as usize;
    let cell_of = |x: f64, y: f64| -> (usize, usize) {
        let cx = ((((x - lo[0]) / w) * n as f64).floor() as isize).clamp(0, n as isize - 1) as usize;
        let cy = ((((y - lo[1]) / w) * n as f64).floor() as isize).clamp(0, n as isize - 1) as usize;
        (cx, cy)
    };

    let mut grid: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, s) in segs.iter().enumerate() {
        let (x0, y0) = cell_of(s.a[0].min(s.b[0]) - touch, s.a[1].min(s.b[1]) - touch);
        let (x1, y1) = cell_of(s.a[0].max(s.b[0]) + touch, s.a[1].max(s.b[1]) + touch);
        for x in x0..=x1 {
            for y in y0..=y1 {
                grid.entry(x * n + y).or_default().push(i);
            }
        }
    }

    let mut tested: HashSet<(usize, usize)> = HashSet::new();
    for list in grid.values() {
        for x in 0..list.len() {
            for y in (x + 1)..list.len() {
                let i = list[x].min(list[y]);
                let j = list[x].max(list[y]);
                if i == j || !tested.insert((i, j)) {
                    continue;
                }

                // Touching endpoints (T-junctions) first: split the other segment at that endpoint.
                let mut splits_i: Vec<(f64, Vec2)> = Vec::new();
                let mut splits_j: Vec<(f64, Vec2)> = Vec::new();
                let mut touched = false;

                for e in [segs[i].a, segs[i].b] {
                    if let Some(t) = on_seg(e, &segs[j], touch) {
                        splits_j.push((t, e));
                        touched = true;
                    }
                }
                for e in [segs[j].a, segs[j].b] {
                    if let Some(t) = on_seg(e, &segs[i], touch) {
                        splits_i.push((t, e));
                        touched = true;
                    }
                }

                if touched {
                    segs[i].splits.extend(splits_i);
                    segs[j].splits.extend(splits_j);
                    continue;
                }

                if let Some((ht, hs)) = segment_intersection(segs[i].a, segs[i].b, segs[j].a, segs[j].b) {
                    let p = [
                        segs[i].a[0] + (segs[i].b[0] - segs[i].a[0]) * ht,
                        segs[i].a[1] + (segs[i].b[1] - segs[i].a[1]) * ht,
                    ];
                    if ht > 0.0 && ht < 1.0 {
                        segs[i].splits.push((ht, p));
                    }
                    if hs > 0.0 && hs < 1.0 {
                        segs[j].splits.push((hs, p));
                    }
                }
            }
        }
    }

    // ---- Snapped vertices and undirected planar graph edges
    let mut verts: Vec<Vec2> = Vec::new();
    let mut vhash: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let quant = |v: f64| -> i64 { (v / (eps * 4.0)).floor() as i64 };
    let mut vid = |p: Vec2| -> usize {
        let qx = quant(p[0]);
        let qy = quant(p[1]);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(bucket) = vhash.get(&(qx + dx, qy + dy)) {
                    for &id in bucket {
                        if (verts[id][0] - p[0]).hypot(verts[id][1] - p[1]) <= eps {
                            return id;
                        }
                    }
                }
            }
        }
        let id = verts.len();
        verts.push(p);
        vhash.entry((qx, qy)).or_default().push(id);
        id
    };

    let mut adj: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    let mut link = |a: usize, b: usize| {
        if a == b {
            return;
        }
        adj.entry(a).or_default().insert(b);
        adj.entry(b).or_default().insert(a);
    };

    for mut s in segs {
        s.splits
            .sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut ids = Vec::with_capacity(s.splits.len() + 2);
        ids.push(vid(s.a));
        for (_, sp) in s.splits {
            ids.push(vid(sp));
        }
        ids.push(vid(s.b));
        for w in ids.windows(2) {
            link(w[0], w[1]);
        }
    }

    // ---- Prune dangling ends (degree <= 1)
    let mut stack: Vec<usize> = adj
        .iter()
        .filter_map(|(&v, nb)| if nb.len() <= 1 { Some(v) } else { None })
        .collect();
    while let Some(v) = stack.pop() {
        let Some(nb) = adj.get(&v).cloned() else {
            continue;
        };
        if nb.len() > 1 {
            continue;
        }
        for u in nb {
            if let Some(u_nb) = adj.get_mut(&u) {
                u_nb.remove(&v);
                if u_nb.len() <= 1 {
                    stack.push(u);
                }
            }
        }
        adj.remove(&v);
    }

    // ---- Trace faces (each bounded face lies on the left of its directed half-edges)
    let mut order: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (&v, nb) in &adj {
        let p = verts[v];
        let mut sorted: Vec<usize> = nb.iter().copied().collect();
        sorted.sort_by(|&a, &b| {
            let ang_a = (verts[a][1] - p[1]).atan2(verts[a][0] - p[0]);
            let ang_b = (verts[b][1] - p[1]).atan2(verts[b][0] - p[0]);
            ang_a
                .partial_cmp(&ang_b)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        order.insert(v, sorted);
    }

    let mut used: HashSet<(usize, usize)> = HashSet::new();
    let mut cycles: Vec<Vec<usize>> = Vec::new();
    let max_guard = 4 * verts.len() + 8;
    for (&v, nb) in &order {
        for &w in nb {
            if used.contains(&(v, w)) {
                continue;
            }
            let mut cyc = Vec::new();
            let mut a = v;
            let mut b = w;
            for _ in 0..max_guard {
                used.insert((a, b));
                cyc.push(a);
                let list = &order[&b];
                let k = list.iter().position(|&x| x == a).unwrap_or(0);
                let c = list[(k + list.len() - 1) % list.len()];
                a = b;
                b = c;
                if a == v && b == w {
                    break;
                }
            }
            cycles.push(cyc);
        }
    }

    // ---- Connected components, outer CCW faces, and CW hole assignment
    let mut comp: HashMap<usize, usize> = HashMap::new();
    let mut n_comp = 0usize;
    for &v in adj.keys() {
        if comp.contains_key(&v) {
            continue;
        }
        let mut st = vec![v];
        comp.insert(v, n_comp);
        while let Some(x) = st.pop() {
            if let Some(nb) = adj.get(&x) {
                for &y in nb {
                    if !comp.contains_key(&y) {
                        comp.insert(y, n_comp);
                        st.push(y);
                    }
                }
            }
        }
        n_comp += 1;
    }

    struct Poly {
        pts: Vec<Vec2>,
        comp: usize,
        area: f64,
    }

    let mut faces: Vec<Poly> = Vec::new();
    let mut contours: Vec<Poly> = Vec::new();
    for c in cycles {
        if c.is_empty() {
            continue;
        }
        let cid = comp[&c[0]];
        let pts: Vec<Vec2> = c.into_iter().map(|i| verts[i]).collect();
        let area = signed_area(&pts);
        if area > eps * eps {
            faces.push(Poly { pts, comp: cid, area });
        } else if area < -eps * eps {
            contours.push(Poly { pts, comp: cid, area });
        }
    }

    let mut holes_of: Vec<Vec<Vec<Vec2>>> = vec![Vec::new(); faces.len()];
    for c in contours {
        let mut best: Option<usize> = None;
        for (fi, f) in faces.iter().enumerate() {
            if f.comp == c.comp {
                continue;
            }
            if point_in_loop(c.pts[0], &f.pts) {
                if best.map_or(true, |bi| f.area < faces[bi].area) {
                    best = Some(fi);
                }
            }
        }
        if let Some(bi) = best {
            holes_of[bi].push(c.pts);
        }
    }

    faces
        .into_iter()
        .zip(holes_of)
        .map(|(f, holes)| Region {
            outer: f.pts,
            holes,
        })
        .collect()
}

/// Split a 2D [`Region`] by cutting polylines (planar arrangement).
/// Coordinates should be normalized to roughly `[0, 1]` when using default `eps = 1e-9, touch = 1e-7`.
pub fn split_region(region: &Region, cuts: &[Vec<Vec2>], eps: f64, touch: f64) -> Vec<Region> {
    if cuts.is_empty() {
        return vec![region.clone()];
    }
    let mut segs: Vec<Seg> = Vec::new();
    let mut add_seg = |a: Vec2, b: Vec2| {
        if (b[0] - a[0]).hypot(b[1] - a[1]) > eps {
            segs.push(Seg {
                a,
                b,
                splits: Vec::new(),
            });
        }
    };

    for loop_pts in std::iter::once(&region.outer).chain(region.holes.iter()) {
        let n = loop_pts.len();
        for i in 0..n {
            add_seg(loop_pts[i], loop_pts[(i + 1) % n]);
        }
    }
    for cut in cuts {
        for w in cut.windows(2) {
            add_seg(w[0], w[1]);
        }
    }

    planar_arrangement_faces(segs, eps, touch)
        .into_iter()
        .filter(|r| point_in_region(interior_point(r), region))
        .collect()
}

/// Convenience wrapper for [`split_region`] with default normalized tolerances (`eps = 1e-9`, `touch = 1e-7`).
pub fn split_region_default(region: &Region, cuts: &[Vec<Vec2>]) -> Vec<Region> {
    split_region(region, cuts, 1e-9, 1e-7)
}

/// Classify non-intersecting closed 2D loops into nested outer/hole [`Region`]s using even-odd
/// containment depth (`outer` oriented CCW, direct `holes` oriented CW).
pub fn classify_nested_loops(loops: &[Vec<Vec2>]) -> Vec<Region> {
    let valid: Vec<&Vec<Vec2>> = loops
        .iter()
        .filter(|l| l.len() >= 3 && signed_area(l).abs() > 0.0)
        .collect();
    if valid.is_empty() {
        return Vec::new();
    }
    let depth: Vec<usize> = valid
        .iter()
        .enumerate()
        .map(|(i, l)| {
            valid
                .iter()
                .enumerate()
                .filter(|&(j, o)| j != i && point_in_loop(l[0], o))
                .count()
        })
        .collect();

    let mut out = Vec::new();
    for (i, &outer_raw) in valid.iter().enumerate() {
        if depth[i] % 2 != 0 {
            continue;
        }
        let holes: Vec<Vec<Vec2>> = valid
            .iter()
            .enumerate()
            .filter(|&(j, h)| depth[j] == depth[i] + 1 && point_in_loop(h[0], outer_raw))
            .map(|(_, h)| orient(h, false))
            .collect();
        let outer = orient(outer_raw, true);
        if signed_area(&outer).abs() > 0.0 {
            out.push(Region { outer, holes });
        }
    }
    out
}

/// Arrange arbitrary closed 2D loops (which may nest, touch, or intersect) into planar [`Region`]s
/// (`outer` CCW, `holes` CW) classified by even-odd parity.
pub fn arrange_regions(loops: &[Vec<Vec2>]) -> Vec<Region> {
    let non_empty: Vec<&Vec<Vec2>> = loops.iter().filter(|l| l.len() >= 3).collect();
    if non_empty.is_empty() {
        return Vec::new();
    }
    let all_pts: Vec<Vec2> = non_empty.iter().flat_map(|l| l.iter().copied()).collect();
    let (lo, hi) = bbox2(&all_pts);
    let scale = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-12);
    let eps = 1e-9 * scale;
    let touch = 1e-7 * scale;

    let mut segs: Vec<Seg> = Vec::new();
    for loop_pts in &non_empty {
        let n = loop_pts.len();
        for i in 0..n {
            let a = loop_pts[i];
            let b = loop_pts[(i + 1) % n];
            if (b[0] - a[0]).hypot(b[1] - a[1]) > eps {
                segs.push(Seg {
                    a,
                    b,
                    splits: Vec::new(),
                });
            }
        }
    }

    planar_arrangement_faces(segs, eps, touch)
        .into_iter()
        .filter(|r| {
            let p = interior_point(r);
            let parity = non_empty.iter().filter(|l| point_in_loop(p, l)).count();
            parity % 2 == 1
        })
        .collect()
}
