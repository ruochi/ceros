//! Constrained 2D polygon / [`Region`] (with holes) triangulation with Steiner interior point
//! refinement and constrained Delaunay edge flipping.
//!
//! Step 1 performs ear clipping with hole bridging (following mapbox/earcut, ISC license) using a
//! safe arena-allocated circular doubly-linked list. Step 2 inserts interior Steiner points and
//! restores the constrained Delaunay property via Lawson edge flips that never cross boundary loops.

use std::collections::{BTreeMap, BTreeSet};

use crate::geom2d::Region;
use crate::vec::Vec2;

/// Output of constrained 2D region triangulation.
#[derive(Debug, Clone, PartialEq)]
pub struct Triangulation {
    /// Output vertices: boundary loop vertices (outer followed by holes) plus inserted Steiner points.
    pub points: Vec<Vec2>,
    /// Flat CCW triangle index triples into `points`.
    pub triangles: Vec<usize>,
}

impl Triangulation {
    pub fn indices_u32(&self) -> Vec<u32> {
        self.triangles.iter().map(|&i| i as u32).collect()
    }
}

#[derive(Clone, Copy)]
struct Node {
    i: usize,
    x: f64,
    y: f64,
    prev: usize,
    next: usize,
    steiner: bool,
}

/// Ear-clipping triangulation of a polygon whose loops start at `0` and at each index in `hole_starts`.
pub fn earcut(points: &[Vec2], hole_starts: &[usize]) -> Vec<usize> {
    let outer_end = hole_starts.first().copied().unwrap_or(points.len());
    let mut nodes = Vec::with_capacity(points.len() + hole_starts.len() * 2 + 8);
    let Some(mut outer) = linked_list(&mut nodes, points, 0, outer_end, true) else {
        return Vec::new();
    };
    if nodes[outer].next == nodes[outer].prev {
        return Vec::new();
    }
    if !hole_starts.is_empty() {
        outer = eliminate_holes(&mut nodes, points, hole_starts, outer);
    }
    let mut triangles = Vec::new();
    earcut_linked(&mut nodes, Some(outer), &mut triangles, 0);
    triangles
}

fn create_node(nodes: &mut Vec<Node>, i: usize, x: f64, y: f64) -> usize {
    let idx = nodes.len();
    nodes.push(Node {
        i,
        x,
        y,
        prev: idx,
        next: idx,
        steiner: false,
    });
    idx
}

fn insert_node(nodes: &mut Vec<Node>, i: usize, x: f64, y: f64, last: Option<usize>) -> usize {
    let p = create_node(nodes, i, x, y);
    if let Some(l) = last {
        let l_next = nodes[l].next;
        nodes[p].next = l_next;
        nodes[p].prev = l;
        nodes[l_next].prev = p;
        nodes[l].next = p;
    }
    p
}

fn remove_node(nodes: &mut [Node], p: usize) {
    let next = nodes[p].next;
    let prev = nodes[p].prev;
    nodes[next].prev = prev;
    nodes[prev].next = next;
}

fn signed_area_range(pts: &[Vec2], start: usize, end: usize) -> f64 {
    if end <= start {
        return 0.0;
    }
    let mut sum = 0.0;
    let mut j = end - 1;
    for i in start..end {
        sum += (pts[j][0] - pts[i][0]) * (pts[i][1] + pts[j][1]);
        j = i;
    }
    sum
}

fn linked_list(
    nodes: &mut Vec<Node>,
    pts: &[Vec2],
    start: usize,
    end: usize,
    clockwise: bool,
) -> Option<usize> {
    if end <= start {
        return None;
    }
    let mut last: Option<usize> = None;
    if clockwise == (signed_area_range(pts, start, end) > 0.0) {
        for (i, pt) in pts.iter().enumerate().take(end).skip(start) {
            last = Some(insert_node(nodes, i, pt[0], pt[1], last));
        }
    } else {
        for i in (start..end).rev() {
            last = Some(insert_node(nodes, i, pts[i][0], pts[i][1], last));
        }
    }
    if let Some(l) = last {
        let l_next = nodes[l].next;
        if node_equals(nodes, l, l_next) {
            remove_node(nodes, l);
            last = Some(l_next);
        }
    }
    last
}

fn filter_points(nodes: &mut [Node], start: Option<usize>, end: Option<usize>) -> Option<usize> {
    let start = start?;
    let mut end = end.unwrap_or(start);
    let mut p = start;
    loop {
        let mut again = false;
        let p_next = nodes[p].next;
        let p_prev = nodes[p].prev;
        if !nodes[p].steiner
            && (node_equals(nodes, p, p_next) || node_area(nodes, p_prev, p, p_next) == 0.0)
        {
            remove_node(nodes, p);
            p = p_prev;
            end = p_prev;
            if p == nodes[p].next {
                break;
            }
            again = true;
        } else {
            p = p_next;
        }
        if !again && p == end {
            break;
        }
    }
    Some(end)
}

fn earcut_linked(
    nodes: &mut Vec<Node>,
    start: Option<usize>,
    triangles: &mut Vec<usize>,
    pass: u8,
) {
    let Some(start) = start else {
        return;
    };
    let mut ear = start;
    let mut stop = ear;
    while nodes[ear].prev != nodes[ear].next {
        let prev = nodes[ear].prev;
        let next = nodes[ear].next;
        if is_ear(nodes, ear) {
            triangles.push(nodes[prev].i);
            triangles.push(nodes[ear].i);
            triangles.push(nodes[next].i);
            remove_node(nodes, ear);
            let next_next = nodes[next].next;
            ear = next_next;
            stop = next_next;
            continue;
        }
        ear = next;
        if ear == stop {
            if pass == 0 {
                let f = filter_points(nodes, Some(ear), None);
                earcut_linked(nodes, f, triangles, 1);
            } else if pass == 1 {
                if let Some(f) = filter_points(nodes, Some(ear), None) {
                    let cured = cure_local_intersections(nodes, f, triangles);
                    earcut_linked(nodes, cured, triangles, 2);
                }
            } else if pass == 2 {
                split_earcut(nodes, ear, triangles);
            }
            break;
        }
    }
}

fn is_ear(nodes: &[Node], ear: usize) -> bool {
    let a = nodes[ear].prev;
    let b = ear;
    let c = nodes[ear].next;
    if node_area(nodes, a, b, c) >= 0.0 {
        return false;
    }
    let (ax, ay) = (nodes[a].x, nodes[a].y);
    let (bx, by) = (nodes[b].x, nodes[b].y);
    let (cx, cy) = (nodes[c].x, nodes[c].y);
    let x0 = ax.min(bx).min(cx);
    let y0 = ay.min(by).min(cy);
    let x1 = ax.max(bx).max(cx);
    let y1 = ay.max(by).max(cy);

    let mut p = nodes[c].next;
    while p != a {
        let (px, py) = (nodes[p].x, nodes[p].y);
        if px >= x0
            && px <= x1
            && py >= y0
            && py <= y1
            && point_in_triangle_except_first(ax, ay, bx, by, cx, cy, px, py)
            && node_area(nodes, nodes[p].prev, p, nodes[p].next) >= 0.0
        {
            return false;
        }
        p = nodes[p].next;
    }
    true
}

fn cure_local_intersections(
    nodes: &mut [Node],
    mut start: usize,
    triangles: &mut Vec<usize>,
) -> Option<usize> {
    let mut p = start;
    loop {
        let a = nodes[p].prev;
        let p_next = nodes[p].next;
        let b = nodes[p_next].next;
        if !node_equals(nodes, a, b)
            && node_intersects(nodes, a, p, p_next, b)
            && locally_inside(nodes, a, b)
            && locally_inside(nodes, b, a)
        {
            triangles.push(nodes[a].i);
            triangles.push(nodes[p].i);
            triangles.push(nodes[b].i);
            remove_node(nodes, p);
            remove_node(nodes, p_next);
            p = b;
            start = b;
        }
        p = nodes[p].next;
        if p == start {
            break;
        }
    }
    filter_points(nodes, Some(p), None)
}

fn split_earcut(nodes: &mut Vec<Node>, start: usize, triangles: &mut Vec<usize>) {
    let mut a = start;
    loop {
        let mut b = nodes[nodes[a].next].next;
        while b != nodes[a].prev {
            if nodes[a].i != nodes[b].i && is_valid_diagonal(nodes, a, b) {
                let c = split_polygon(nodes, a, b);
                let a_next = nodes[a].next;
                let a2 = filter_points(nodes, Some(a), Some(a_next));
                let c_next = nodes[c].next;
                let c2 = filter_points(nodes, Some(c), Some(c_next));
                earcut_linked(nodes, a2, triangles, 0);
                earcut_linked(nodes, c2, triangles, 0);
                return;
            }
            b = nodes[b].next;
        }
        a = nodes[a].next;
        if a == start {
            break;
        }
    }
}

fn eliminate_holes(
    nodes: &mut Vec<Node>,
    pts: &[Vec2],
    hole_starts: &[usize],
    mut outer: usize,
) -> usize {
    let mut queue: Vec<usize> = Vec::with_capacity(hole_starts.len());
    for (i, &start) in hole_starts.iter().enumerate() {
        let end = if i + 1 < hole_starts.len() {
            hole_starts[i + 1]
        } else {
            pts.len()
        };
        let Some(list) = linked_list(nodes, pts, start, end, false) else {
            continue;
        };
        if list == nodes[list].next {
            nodes[list].steiner = true;
        }
        queue.push(get_leftmost(nodes, list));
    }
    queue.sort_by(|&a, &b| {
        nodes[a]
            .x
            .partial_cmp(&nodes[b].x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                nodes[a]
                    .y
                    .partial_cmp(&nodes[b].y)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    for h in queue {
        outer = eliminate_hole(nodes, h, outer);
    }
    outer
}

fn eliminate_hole(nodes: &mut Vec<Node>, hole: usize, outer: usize) -> usize {
    let Some(bridge) = find_hole_bridge(nodes, hole, outer) else {
        return outer;
    };
    let bridge_reverse = split_polygon(nodes, bridge, hole);
    let br_next = nodes[bridge_reverse].next;
    filter_points(nodes, Some(bridge_reverse), Some(br_next));
    let b_next = nodes[bridge].next;
    filter_points(nodes, Some(bridge), Some(b_next)).unwrap_or(bridge)
}

fn find_hole_bridge(nodes: &[Node], hole: usize, outer: usize) -> Option<usize> {
    let mut p = outer;
    let hx = nodes[hole].x;
    let hy = nodes[hole].y;
    let mut qx = f64::NEG_INFINITY;
    let mut m_opt: Option<usize> = None;

    loop {
        let pn = nodes[p].next;
        if hy <= nodes[p].y && hy >= nodes[pn].y && nodes[pn].y != nodes[p].y {
            let x = nodes[p].x + ((hy - nodes[p].y) * (nodes[pn].x - nodes[p].x)) / (nodes[pn].y - nodes[p].y);
            if x <= hx && x > qx {
                qx = x;
                let cand = if nodes[p].x < nodes[pn].x { p } else { pn };
                m_opt = Some(cand);
                if x == hx {
                    return Some(cand);
                }
            }
        }
        p = pn;
        if p == outer {
            break;
        }
    }

    let mut m = m_opt?;
    let stop = m;
    let mx = nodes[m].x;
    let my = nodes[m].y;
    let mut tan_min = f64::INFINITY;
    p = m;
    loop {
        let px = nodes[p].x;
        let py = nodes[p].y;
        if hx >= px
            && px >= mx
            && hx != px
            && point_in_triangle(
                if hy < my { hx } else { qx },
                hy,
                mx,
                my,
                if hy < my { qx } else { hx },
                hy,
                px,
                py,
            )
        {
            let tan = (hy - py).abs() / (hx - px);
            if locally_inside(nodes, p, hole)
                && (tan < tan_min
                    || (tan == tan_min
                        && (px > nodes[m].x
                            || (px == nodes[m].x && sector_contains_sector(nodes, m, p)))))
            {
                m = p;
                tan_min = tan;
            }
        }
        p = nodes[p].next;
        if p == stop {
            break;
        }
    }
    Some(m)
}

fn sector_contains_sector(nodes: &[Node], m: usize, p: usize) -> bool {
    node_area(nodes, nodes[m].prev, m, nodes[p].prev) < 0.0
        && node_area(nodes, nodes[p].next, m, nodes[m].next) < 0.0
}

fn get_leftmost(nodes: &[Node], start: usize) -> usize {
    let mut p = start;
    let mut leftmost = start;
    loop {
        if nodes[p].x < nodes[leftmost].x
            || (nodes[p].x == nodes[leftmost].x && nodes[p].y < nodes[leftmost].y)
        {
            leftmost = p;
        }
        p = nodes[p].next;
        if p == start {
            break;
        }
    }
    leftmost
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn point_in_triangle(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    px: f64,
    py: f64,
) -> bool {
    (cx - px) * (ay - py) >= (ax - px) * (cy - py)
        && (ax - px) * (by - py) >= (bx - px) * (ay - py)
        && (bx - px) * (cy - py) >= (cx - px) * (by - py)
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn point_in_triangle_except_first(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    px: f64,
    py: f64,
) -> bool {
    !(ax == px && ay == py) && point_in_triangle(ax, ay, bx, by, cx, cy, px, py)
}

fn is_valid_diagonal(nodes: &[Node], a: usize, b: usize) -> bool {
    nodes[nodes[a].next].i != nodes[b].i
        && nodes[nodes[a].prev].i != nodes[b].i
        && !intersects_polygon(nodes, a, b)
        && ((locally_inside(nodes, a, b)
            && locally_inside(nodes, b, a)
            && middle_inside(nodes, a, b)
            && (node_area(nodes, nodes[a].prev, a, nodes[b].prev) != 0.0
                || node_area(nodes, a, nodes[b].prev, b) != 0.0))
            || (node_equals(nodes, a, b)
                && node_area(nodes, nodes[a].prev, a, nodes[a].next) > 0.0
                && node_area(nodes, nodes[b].prev, b, nodes[b].next) > 0.0))
}

#[inline]
fn node_area(nodes: &[Node], p: usize, q: usize, r: usize) -> f64 {
    (nodes[q].y - nodes[p].y) * (nodes[r].x - nodes[q].x)
        - (nodes[q].x - nodes[p].x) * (nodes[r].y - nodes[q].y)
}

#[inline]
fn node_equals(nodes: &[Node], p1: usize, p2: usize) -> bool {
    nodes[p1].x == nodes[p2].x && nodes[p1].y == nodes[p2].y
}

#[inline]
fn js_sign(x: f64) -> i32 {
    if x > 0.0 {
        1
    } else if x < 0.0 {
        -1
    } else {
        0
    }
}

fn node_intersects(nodes: &[Node], p1: usize, q1: usize, p2: usize, q2: usize) -> bool {
    let o1 = js_sign(node_area(nodes, p1, q1, p2));
    let o2 = js_sign(node_area(nodes, p1, q1, q2));
    let o3 = js_sign(node_area(nodes, p2, q2, p1));
    let o4 = js_sign(node_area(nodes, p2, q2, q1));
    if o1 != o2 && o3 != o4 {
        return true;
    }
    if o1 == 0 && on_segment(nodes, p1, p2, q1) {
        return true;
    }
    if o2 == 0 && on_segment(nodes, p1, q2, q1) {
        return true;
    }
    if o3 == 0 && on_segment(nodes, p2, p1, q2) {
        return true;
    }
    if o4 == 0 && on_segment(nodes, p2, q1, q2) {
        return true;
    }
    false
}

#[inline]
fn on_segment(nodes: &[Node], p: usize, q: usize, r: usize) -> bool {
    nodes[q].x <= nodes[p].x.max(nodes[r].x)
        && nodes[q].x >= nodes[p].x.min(nodes[r].x)
        && nodes[q].y <= nodes[p].y.max(nodes[r].y)
        && nodes[q].y >= nodes[p].y.min(nodes[r].y)
}

fn intersects_polygon(nodes: &[Node], a: usize, b: usize) -> bool {
    let mut p = a;
    loop {
        let pn = nodes[p].next;
        if nodes[p].i != nodes[a].i
            && nodes[pn].i != nodes[a].i
            && nodes[p].i != nodes[b].i
            && nodes[pn].i != nodes[b].i
            && node_intersects(nodes, p, pn, a, b)
        {
            return true;
        }
        p = pn;
        if p == a {
            break;
        }
    }
    false
}

fn locally_inside(nodes: &[Node], a: usize, b: usize) -> bool {
    let ap = nodes[a].prev;
    let an = nodes[a].next;
    if node_area(nodes, ap, a, an) < 0.0 {
        node_area(nodes, a, b, an) >= 0.0 && node_area(nodes, a, ap, b) >= 0.0
    } else {
        node_area(nodes, a, b, ap) < 0.0 || node_area(nodes, a, an, b) < 0.0
    }
}

fn middle_inside(nodes: &[Node], a: usize, b: usize) -> bool {
    let mut p = a;
    let mut inside = false;
    let px = (nodes[a].x + nodes[b].x) * 0.5;
    let py = (nodes[a].y + nodes[b].y) * 0.5;
    loop {
        let pn = nodes[p].next;
        if ((nodes[p].y > py) != (nodes[pn].y > py))
            && nodes[pn].y != nodes[p].y
            && px < ((nodes[pn].x - nodes[p].x) * (py - nodes[p].y)) / (nodes[pn].y - nodes[p].y)
                + nodes[p].x
        {
            inside = !inside;
        }
        p = pn;
        if p == a {
            break;
        }
    }
    inside
}

fn split_polygon(nodes: &mut Vec<Node>, a: usize, b: usize) -> usize {
    let (ai, ax, ay) = (nodes[a].i, nodes[a].x, nodes[a].y);
    let (bi, bx, by) = (nodes[b].i, nodes[b].x, nodes[b].y);
    let a2 = create_node(nodes, ai, ax, ay);
    let b2 = create_node(nodes, bi, bx, by);
    let an = nodes[a].next;
    let bp = nodes[b].prev;
    nodes[a].next = b;
    nodes[b].prev = a;
    nodes[a2].next = an;
    nodes[an].prev = a2;
    nodes[b2].next = a2;
    nodes[a2].prev = b2;
    nodes[bp].next = b2;
    nodes[b2].prev = bp;
    b2
}

// ---------------------------------------------------------------- Steiner refinement

#[inline]
fn orient2(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[inline]
fn in_circle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let adx = a[0] - d[0];
    let ady = a[1] - d[1];
    let bdx = b[0] - d[0];
    let bdy = b[1] - d[1];
    let cdx = c[0] - d[0];
    let cdy = c[1] - d[1];
    let det = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
        - (bdx * bdx + bdy * bdy) * (adx * cdy - cdx * ady)
        + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
    det > 1e-18
}

#[inline]
fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Triangulate a 2D [`Region`] (`outer` + `holes`) and refine with `interior` Steiner points.
#[inline]
pub fn triangulate_region(region: &Region, interior: &[Vec2]) -> Triangulation {
    triangulate_loops(&region.outer, &region.holes, interior)
}

/// Triangulate `outer` + `holes` (any orientation) and insert `interior` Steiner points,
/// returning CCW triangles over `points` (`outer` + `holes` + inserted `interior` points).
pub fn triangulate_loops(outer: &[Vec2], holes: &[Vec<Vec2>], interior: &[Vec2]) -> Triangulation {
    let mut points: Vec<Vec2> = Vec::with_capacity(
        outer.len() + holes.iter().map(|h| h.len()).sum::<usize>() + interior.len(),
    );
    points.extend_from_slice(outer);
    let mut hole_starts: Vec<usize> = Vec::with_capacity(holes.len());
    for h in holes {
        hole_starts.push(points.len());
        points.extend_from_slice(h);
    }

    let flat = earcut(&points, &hole_starts);
    let mut tris: Vec<Option<[usize; 3]>> = Vec::with_capacity(flat.len() / 3 + 2 * interior.len());
    let mut edges: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    let mut constrained: BTreeSet<(usize, usize)> = BTreeSet::new();

    let add_loop_constraints = |constrained: &mut BTreeSet<(usize, usize)>, start: usize, n: usize| {
        for i in 0..n {
            constrained.insert(edge_key(start + i, start + ((i + 1) % n)));
        }
    };
    add_loop_constraints(&mut constrained, 0, outer.len());
    for (k, h) in holes.iter().enumerate() {
        add_loop_constraints(&mut constrained, hole_starts[k], h.len());
    }

    let add_tri = |tris: &mut Vec<Option<[usize; 3]>>,
                   edges: &mut BTreeMap<(usize, usize), Vec<usize>>,
                   pts: &[Vec2],
                   a: usize,
                   mut b: usize,
                   mut c: usize|
     -> usize {
        if orient2(pts[a], pts[b], pts[c]) < 0.0 {
            std::mem::swap(&mut b, &mut c);
        }
        let id = tris.len();
        tris.push(Some([a, b, c]));
        for (p, q) in [(a, b), (b, c), (c, a)] {
            edges.entry(edge_key(p, q)).or_default().push(id);
        }
        id
    };

    let remove_tri = |tris: &mut [Option<[usize; 3]>],
                      edges: &mut BTreeMap<(usize, usize), Vec<usize>>,
                      id: usize| {
        let Some(t) = tris[id] else {
            return;
        };
        for (p, q) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let k = edge_key(p, q);
            if let Some(list) = edges.get_mut(&k) {
                if let Some(pos) = list.iter().position(|&x| x == id) {
                    list.remove(pos);
                }
                if list.is_empty() {
                    edges.remove(&k);
                }
            }
        }
        tris[id] = None;
    };

    for chunk in flat.chunks_exact(3) {
        let (a, b, c) = (chunk[0], chunk[1], chunk[2]);
        if orient2(points[a], points[b], points[c]).abs() > 0.0 {
            add_tri(&mut tris, &mut edges, &points, a, b, c);
        }
    }

    let legalize = |tris: &mut Vec<Option<[usize; 3]>>,
                    edges: &mut BTreeMap<(usize, usize), Vec<usize>>,
                    constrained: &BTreeSet<(usize, usize)>,
                    pts: &[Vec2],
                    u: usize,
                    v: usize,
                    p: usize| {
        let mut stack = vec![[u, v, p]];
        while let Some([a, b, c]) = stack.pop() {
            let k = edge_key(a, b);
            if constrained.contains(&k) {
                continue;
            }
            let (t1, t2) = match edges.get(&k) {
                Some(list) if list.len() == 2 => (list[0], list[1]),
                _ => continue,
            };
            let (Some(tri1), Some(tri2)) = (tris[t1], tris[t2]) else {
                continue;
            };
            if !tri1.contains(&c) && !tri2.contains(&c) {
                continue;
            }
            let other = if tri1.contains(&c) { tri2 } else { tri1 };
            let Some(&q) = other.iter().find(|&&x| x != a && x != b) else {
                continue;
            };
            let ccw = orient2(pts[a], pts[b], pts[c]) > 0.0;
            let inside = if ccw {
                in_circle(pts[a], pts[b], pts[c], pts[q])
            } else {
                in_circle(pts[b], pts[a], pts[c], pts[q])
            };
            if !inside {
                continue;
            }
            if orient2(pts[c], pts[q], pts[a]) * orient2(pts[c], pts[q], pts[b]) >= 0.0 {
                continue;
            }
            remove_tri(tris, edges, t1);
            remove_tri(tris, edges, t2);
            add_tri(tris, edges, pts, a, q, c);
            add_tri(tris, edges, pts, q, b, c);
            stack.push([a, q, c]);
            stack.push([q, b, c]);
        }
    };

    // Make the initial ear-clipped triangulation constrained Delaunay.
    for _pass in 0..50 {
        let mut flipped = 0usize;
        let snapshot: Vec<((usize, usize), Vec<usize>)> =
            edges.iter().map(|(&k, v)| (k, v.clone())).collect();
        for (k, list) in snapshot {
            if constrained.contains(&k) || list.len() != 2 || !edges.contains_key(&k) {
                continue;
            }
            let (t1, t2) = (list[0], list[1]);
            let (Some(tri1), Some(tri2)) = (tris[t1], tris[t2]) else {
                continue;
            };
            let shared: Vec<usize> = tri1.iter().copied().filter(|x| tri2.contains(x)).collect();
            if shared.len() != 2 {
                continue;
            }
            let (a, b) = (shared[0], shared[1]);
            let Some(&c) = tri1.iter().find(|&&x| x != a && x != b) else {
                continue;
            };
            let Some(&q) = tri2.iter().find(|&&x| x != a && x != b) else {
                continue;
            };
            let ccw = orient2(points[a], points[b], points[c]) > 0.0;
            let inside = if ccw {
                in_circle(points[a], points[b], points[c], points[q])
            } else {
                in_circle(points[b], points[a], points[c], points[q])
            };
            if !inside {
                continue;
            }
            if orient2(points[c], points[q], points[a]) * orient2(points[c], points[q], points[b])
                >= 0.0
            {
                continue;
            }
            remove_tri(&mut tris, &mut edges, t1);
            remove_tri(&mut tris, &mut edges, t2);
            add_tri(&mut tris, &mut edges, &points, a, q, c);
            add_tri(&mut tris, &mut edges, &points, q, b, c);
            flipped += 1;
        }
        if flipped == 0 {
            break;
        }
    }

    let mut last: Option<usize> = tris.len().checked_sub(1);
    let locate = |tris: &[Option<[usize; 3]>],
                  edges: &BTreeMap<(usize, usize), Vec<usize>>,
                  pts: &[Vec2],
                  start_hint: Option<usize>,
                  p: Vec2|
     -> Option<usize> {
        if let Some(mut t) = start_hint {
            let max_steps = 4 * tris.len() + 10;
            'walk: for _ in 0..max_steps {
                let Some(Some(tri)) = tris.get(t).copied() else {
                    break;
                };
                for e in 0..3 {
                    let a = tri[e];
                    let b = tri[(e + 1) % 3];
                    if orient2(pts[a], pts[b], p) < 0.0 {
                        let next_opt = edges
                            .get(&edge_key(a, b))
                            .and_then(|list| list.iter().copied().find(|&x| x != t));
                        let Some(next) = next_opt else {
                            break 'walk;
                        };
                        t = next;
                        continue 'walk;
                    }
                }
                return Some(t);
            }
        }
        for (i, tri_opt) in tris.iter().enumerate() {
            if let Some(tri) = tri_opt {
                if orient2(pts[tri[0]], pts[tri[1]], p) >= 0.0
                    && orient2(pts[tri[1]], pts[tri[2]], p) >= 0.0
                    && orient2(pts[tri[2]], pts[tri[0]], p) >= 0.0
                {
                    return Some(i);
                }
            }
        }
        None
    };

    for &p in interior {
        let Some(t) = locate(&tris, &edges, &points, last, p) else {
            continue;
        };
        let [a, b, c] = tris[t].unwrap();
        let area_2 = orient2(points[a], points[b], points[c]).abs();
        let parts = [
            orient2(points[a], points[b], p),
            orient2(points[b], points[c], p),
            orient2(points[c], points[a], p),
        ];
        let near = [
            parts[0] <= 1e-9 * area_2,
            parts[1] <= 1e-9 * area_2,
            parts[2] <= 1e-9 * area_2,
        ];
        let near_count = near.iter().filter(|&&x| x).count();
        if near_count > 1 {
            continue; // On an existing vertex.
        }
        if near_count == 1 {
            let e = near.iter().position(|&x| x).unwrap();
            let u = [a, b, c][e];
            let v = [a, b, c][(e + 1) % 3];
            let w = [a, b, c][(e + 2) % 3];
            let k = edge_key(u, v);
            let other_opt = edges
                .get(&k)
                .and_then(|list| list.iter().copied().find(|&x| x != t));
            if constrained.contains(&k) {
                continue;
            }
            let Some(other) = other_opt else {
                continue;
            };
            let Some(&z) = tris[other].unwrap().iter().find(|&&x| x != u && x != v) else {
                continue;
            };
            let id = points.len();
            points.push(p);
            remove_tri(&mut tris, &mut edges, t);
            remove_tri(&mut tris, &mut edges, other);
            add_tri(&mut tris, &mut edges, &points, u, id, w);
            add_tri(&mut tris, &mut edges, &points, id, v, w);
            add_tri(&mut tris, &mut edges, &points, v, id, z);
            let new_last = add_tri(&mut tris, &mut edges, &points, id, u, z);
            legalize(&mut tris, &mut edges, &constrained, &points, v, w, id);
            legalize(&mut tris, &mut edges, &constrained, &points, w, u, id);
            legalize(&mut tris, &mut edges, &constrained, &points, u, z, id);
            legalize(&mut tris, &mut edges, &constrained, &points, z, v, id);
            last = if tris.get(new_last).and_then(|x| *x).is_some() {
                Some(new_last)
            } else {
                tris.len().checked_sub(1)
            };
            continue;
        }
        let id = points.len();
        points.push(p);
        remove_tri(&mut tris, &mut edges, t);
        add_tri(&mut tris, &mut edges, &points, a, b, id);
        add_tri(&mut tris, &mut edges, &points, b, c, id);
        let new_last = add_tri(&mut tris, &mut edges, &points, c, a, id);
        legalize(&mut tris, &mut edges, &constrained, &points, a, b, id);
        legalize(&mut tris, &mut edges, &constrained, &points, b, c, id);
        legalize(&mut tris, &mut edges, &constrained, &points, c, a, id);
        last = if tris.get(new_last).and_then(|x| *x).is_some() {
            Some(new_last)
        } else {
            tris.len().checked_sub(1)
        };
    }

    let mut triangles = Vec::with_capacity(tris.len() * 3);
    for t in tris.into_iter().flatten() {
        triangles.extend_from_slice(&t);
    }
    Triangulation { points, triangles }
}
