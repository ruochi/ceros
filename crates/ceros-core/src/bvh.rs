//! Flat contiguous AABB Bounding Volume Hierarchy (`TriBvh`) over triangle soups (`9 * n_tris` `f64`s).
//!
//! Accelerates ray-parity inside/outside queries (`ray_crossings`) and exact Euclidean clearance
//! queries (`within_distance`, `closest_distance_sq`) from $O(N)$ to $O(\log N)$ with zero external
//! dependencies and zero heap allocations during traversal.

use crate::vec::{add, cross, dot, scale, sub, Vec3};

const MAX_LEAF_TRIS: usize = 4;

/// Single node in a flat contiguous [`TriBvh`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BvhNode {
    pub lo: Vec3,
    pub hi: Vec3,
    /// For internal nodes (`!is_leaf`): left child index in `nodes`.
    /// For leaf nodes (`is_leaf`): start offset in `indices`.
    left_or_first: u32,
    /// For internal nodes (`!is_leaf`): right child index in `nodes`.
    /// For leaf nodes (`is_leaf`): triangle count (`1..=MAX_LEAF_TRIS`).
    right_or_count: u32,
    is_leaf: bool,
}

/// Flat contiguous AABB Bounding Volume Hierarchy over a flat triangle array `&[f64]`
/// (`[ax, ay, az, bx, by, bz, cx, cy, cz, ...]`, 9 `f64`s per triangle).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TriBvh {
    nodes: Vec<BvhNode>,
    indices: Vec<u32>,
}

/// Exact squared Euclidean distance from point `p` to 3D triangle `(a, b, c)`
/// (Ericson Voronoi-region method; immune to degenerate triangle aspect ratios).
#[inline]
pub fn point_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denom = d1 - d3;
        let v = if denom.abs() > 1e-30 { d1 / denom } else { 0.0 };
        let d = sub(p, add(a, scale(ab, v)));
        return dot(d, d);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denom = d2 - d6;
        let w = if denom.abs() > 1e-30 { d2 / denom } else { 0.0 };
        let d = sub(p, add(a, scale(ac, w)));
        return dot(d, d);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let bc = sub(c, b);
        let denom = (d4 - d3) + (d5 - d6);
        let w = if denom.abs() > 1e-30 {
            (d4 - d3) / denom
        } else {
            0.0
        };
        let d = sub(p, add(b, scale(bc, w)));
        return dot(d, d);
    }
    let sum = va + vb + vc;
    if sum.abs() <= 1e-30 {
        // Collinear/degenerate triangle: fall back to minimum of the 3 edge segments.
        let seg_d2 = |u0: Vec3, u1: Vec3| -> f64 {
            let e = sub(u1, u0);
            let l2 = dot(e, e);
            let t = if l2 > 1e-30 {
                (dot(sub(p, u0), e) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = sub(p, add(u0, scale(e, t)));
            dot(d, d)
        };
        return seg_d2(a, b).min(seg_d2(b, c)).min(seg_d2(c, a));
    }
    let denom = 1.0 / sum;
    let v = vb * denom;
    let w = vc * denom;
    let proj = add(a, add(scale(ab, v), scale(ac, w)));
    let d = sub(p, proj);
    dot(d, d)
}

#[inline]
fn aabb_point_dist_sq(lo: Vec3, hi: Vec3, p: Vec3) -> f64 {
    let dx = if p[0] < lo[0] {
        lo[0] - p[0]
    } else if p[0] > hi[0] {
        p[0] - hi[0]
    } else {
        0.0
    };
    let dy = if p[1] < lo[1] {
        lo[1] - p[1]
    } else if p[1] > hi[1] {
        p[1] - hi[1]
    } else {
        0.0
    };
    let dz = if p[2] < lo[2] {
        lo[2] - p[2]
    } else if p[2] > hi[2] {
        p[2] - hi[2]
    } else {
        0.0
    };
    dx * dx + dy * dy + dz * dz
}

/// Conservative ray-AABB slab intersection for `origin + t * dir` (`t >= min_t.max(0.0)`),
/// padded slightly so zero-thickness axis-aligned planar faces never lose grazing hits.
#[inline]
fn ray_hits_aabb(lo: Vec3, hi: Vec3, origin: Vec3, dir: Vec3, min_t: f64) -> bool {
    let mut tmin = min_t.max(0.0);
    let mut tmax = f64::INFINITY;
    for k in 0..3 {
        let pad = 1e-11 * (1.0 + lo[k].abs().max(hi[k].abs()));
        let b_lo = lo[k] - pad;
        let b_hi = hi[k] + pad;
        if dir[k].abs() < 1e-30 {
            if origin[k] < b_lo || origin[k] > b_hi {
                return false;
            }
        } else {
            let inv_d = 1.0 / dir[k];
            let mut t1 = (b_lo - origin[k]) * inv_d;
            let mut t2 = (b_hi - origin[k]) * inv_d;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            if t1 > tmin {
                tmin = t1;
            }
            if t2 < tmax {
                tmax = t2;
            }
            if tmin > tmax {
                return false;
            }
        }
    }
    tmax >= min_t
}

#[derive(Clone, Copy)]
struct TriPrim {
    lo: Vec3,
    hi: Vec3,
    centroid: Vec3,
}

impl TriBvh {
    /// Build a balanced median-split BVH over `tri` (`9 * n_tris` floats).
    pub fn build(tri: &[f64]) -> Self {
        let n_tris = tri.len() / 9;
        if n_tris == 0 {
            return Self::default();
        }

        let mut prims = Vec::with_capacity(n_tris);
        for ti in 0..n_tris {
            let base = ti * 9;
            let ax = tri[base];
            let ay = tri[base + 1];
            let az = tri[base + 2];
            let bx = tri[base + 3];
            let by = tri[base + 4];
            let bz = tri[base + 5];
            let cx = tri[base + 6];
            let cy = tri[base + 7];
            let cz = tri[base + 8];
            let lo = [ax.min(bx).min(cx), ay.min(by).min(cy), az.min(bz).min(cz)];
            let hi = [ax.max(bx).max(cx), ay.max(by).max(cy), az.max(bz).max(cz)];
            let centroid = [
                (ax + bx + cx) * (1.0 / 3.0),
                (ay + by + cy) * (1.0 / 3.0),
                (az + bz + cz) * (1.0 / 3.0),
            ];
            prims.push(TriPrim { lo, hi, centroid });
        }

        let mut indices: Vec<u32> = (0..(n_tris as u32)).collect();
        let mut nodes = Vec::with_capacity(2 * n_tris);

        fn build_rec(
            prims: &[TriPrim],
            indices: &mut [u32],
            start: usize,
            end: usize,
            nodes: &mut Vec<BvhNode>,
        ) -> u32 {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            let mut clo = [f64::INFINITY; 3];
            let mut chi = [f64::NEG_INFINITY; 3];
            for &idx in &indices[start..end] {
                let p = &prims[idx as usize];
                for k in 0..3 {
                    lo[k] = lo[k].min(p.lo[k]);
                    hi[k] = hi[k].max(p.hi[k]);
                    clo[k] = clo[k].min(p.centroid[k]);
                    chi[k] = chi[k].max(p.centroid[k]);
                }
            }

            let count = end - start;
            let node_idx = nodes.len() as u32;
            if count <= MAX_LEAF_TRIS {
                nodes.push(BvhNode {
                    lo,
                    hi,
                    left_or_first: start as u32,
                    right_or_count: count as u32,
                    is_leaf: true,
                });
                return node_idx;
            }

            let sx = chi[0] - clo[0];
            let sy = chi[1] - clo[1];
            let sz = chi[2] - clo[2];
            let axis = if sx >= sy && sx >= sz {
                0
            } else if sy >= sz {
                1
            } else {
                2
            };

            let mid_rel = count / 2;
            if chi[axis] - clo[axis] > 1e-18 {
                indices[start..end].select_nth_unstable_by(mid_rel, |&a, &b| {
                    prims[a as usize].centroid[axis]
                        .partial_cmp(&prims[b as usize].centroid[axis])
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
            }
            let mid = start + mid_rel;

            // Reserve parent slot in pre-order for cache locality.
            nodes.push(BvhNode {
                lo,
                hi,
                left_or_first: 0,
                right_or_count: 0,
                is_leaf: false,
            });
            let left = build_rec(prims, indices, start, mid, nodes);
            let right = build_rec(prims, indices, mid, end, nodes);
            nodes[node_idx as usize].left_or_first = left;
            nodes[node_idx as usize].right_or_count = right;
            node_idx
        }

        build_rec(&prims, &mut indices, 0, n_tris, &mut nodes);
        Self { nodes, indices }
    }

    #[inline]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.indices.len()
    }

    /// Count ray-triangle intersections along `origin + t * dir` with `t > min_t`,
    /// matching the exact Möller–Trumbore leaf semantics used by `ceros-brep`.
    pub fn ray_crossings(&self, tri: &[f64], origin: Vec3, dir: Vec3, min_t: f64) -> usize {
        if self.nodes.is_empty() {
            return 0;
        }
        let mut count = 0usize;
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if !ray_hits_aabb(node.lo, node.hi, origin, dir, min_t) {
                continue;
            }
            if node.is_leaf {
                let first = node.left_or_first as usize;
                let n = node.right_or_count as usize;
                for &ti in &self.indices[first..(first + n)] {
                    let i = (ti as usize) * 9;
                    let e1 = [
                        tri[i + 3] - tri[i],
                        tri[i + 4] - tri[i + 1],
                        tri[i + 5] - tri[i + 2],
                    ];
                    let e2 = [
                        tri[i + 6] - tri[i],
                        tri[i + 7] - tri[i + 1],
                        tri[i + 8] - tri[i + 2],
                    ];
                    let p = cross(dir, e2);
                    let det = dot(e1, p);
                    if det.abs() >= 1e-18 {
                        let inv = 1.0 / det;
                        let s = [origin[0] - tri[i], origin[1] - tri[i + 1], origin[2] - tri[i + 2]];
                        let u = dot(s, p) * inv;
                        if (0.0..=1.0).contains(&u) {
                            let q = cross(s, e1);
                            let v = dot(dir, q) * inv;
                            if v >= 0.0 && u + v <= 1.0 && dot(e2, q) * inv > min_t {
                                count += 1;
                            }
                        }
                    }
                }
            } else {
                stack[sp] = node.right_or_count;
                stack[sp + 1] = node.left_or_first;
                sp += 2;
            }
        }
        count
    }

    /// Return `true` immediately if any triangle in `tri` lies within Euclidean distance `<= max_dist` of `p`.
    pub fn within_distance(&self, tri: &[f64], p: Vec3, max_dist: f64) -> bool {
        if self.nodes.is_empty() || !(max_dist >= 0.0) {
            return false;
        }
        let thr2 = max_dist * max_dist;
        if aabb_point_dist_sq(self.nodes[0].lo, self.nodes[0].hi, p) > thr2 {
            return false;
        }

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if node.is_leaf {
                let first = node.left_or_first as usize;
                let n = node.right_or_count as usize;
                for &ti in &self.indices[first..(first + n)] {
                    let i = (ti as usize) * 9;
                    let a = [tri[i], tri[i + 1], tri[i + 2]];
                    let b = [tri[i + 3], tri[i + 4], tri[i + 5]];
                    let c = [tri[i + 6], tri[i + 7], tri[i + 8]];
                    if point_triangle_dist_sq(p, a, b, c) <= thr2 {
                        return true;
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right_or_count;
                let dl = aabb_point_dist_sq(
                    self.nodes[left_idx as usize].lo,
                    self.nodes[left_idx as usize].hi,
                    p,
                );
                let dr = aabb_point_dist_sq(
                    self.nodes[right_idx as usize].lo,
                    self.nodes[right_idx as usize].hi,
                    p,
                );
                // Push farther qualifying child first so nearer child is popped next for early exit.
                if dl <= dr {
                    if dr <= thr2 {
                        stack[sp] = right_idx;
                        sp += 1;
                    }
                    if dl <= thr2 {
                        stack[sp] = left_idx;
                        sp += 1;
                    }
                } else {
                    if dl <= thr2 {
                        stack[sp] = left_idx;
                        sp += 1;
                    }
                    if dr <= thr2 {
                        stack[sp] = right_idx;
                        sp += 1;
                    }
                }
            }
        }
        false
    }

    /// Exact minimum squared Euclidean distance from `p` to any triangle in `tri` ($O(\log N)$ best-first pruning).
    pub fn closest_distance_sq(&self, tri: &[f64], p: Vec3) -> f64 {
        if self.nodes.is_empty() {
            return f64::INFINITY;
        }
        let mut best = f64::INFINITY;
        let root_d2 = aabb_point_dist_sq(self.nodes[0].lo, self.nodes[0].hi, p);
        let mut stack = [(0u32, 0.0_f64); 64];
        let mut sp = 1usize;
        stack[0] = (0, root_d2);

        while sp > 0 {
            sp -= 1;
            let (ni, box_d2) = stack[sp];
            if box_d2 >= best {
                continue;
            }
            let node = &self.nodes[ni as usize];
            if node.is_leaf {
                let first = node.left_or_first as usize;
                let n = node.right_or_count as usize;
                for &ti in &self.indices[first..(first + n)] {
                    let i = (ti as usize) * 9;
                    let a = [tri[i], tri[i + 1], tri[i + 2]];
                    let b = [tri[i + 3], tri[i + 4], tri[i + 5]];
                    let c = [tri[i + 6], tri[i + 7], tri[i + 8]];
                    let d2 = point_triangle_dist_sq(p, a, b, c);
                    if d2 < best {
                        best = d2;
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right_or_count;
                let dl = aabb_point_dist_sq(
                    self.nodes[left_idx as usize].lo,
                    self.nodes[left_idx as usize].hi,
                    p,
                );
                let dr = aabb_point_dist_sq(
                    self.nodes[right_idx as usize].lo,
                    self.nodes[right_idx as usize].hi,
                    p,
                );
                if dl <= dr {
                    if dr < best {
                        stack[sp] = (right_idx, dr);
                        sp += 1;
                    }
                    if dl < best {
                        stack[sp] = (left_idx, dl);
                        sp += 1;
                    }
                } else {
                    if dl < best {
                        stack[sp] = (left_idx, dl);
                        sp += 1;
                    }
                    if dr < best {
                        stack[sp] = (right_idx, dr);
                        sp += 1;
                    }
                }
            }
        }
        best
    }
}
