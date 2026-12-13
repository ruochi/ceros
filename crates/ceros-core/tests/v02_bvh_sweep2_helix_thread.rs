//! Core unit & integration tests for `TriBvh`, `sweep2`, `helix_curve`, and `thread_surfaces`.

use std::f64::consts::PI;

use ceros_core::{
    curve_domain, curve_point, helix_curve, interp_curve, line_curve, make_circular_arc,
    point_triangle_dist_sq, sphere_surface, surface_area, surface_domain_u, surface_domain_v,
    surface_point, sweep2, tessellate_surface, thread_surfaces, Plane, TessellateOptions, TriBvh,
};
use ceros_core::vec::{cross, distance, dot, length, normalize, sub};

#[test]
fn tri_bvh_matches_bruteforce_rays_and_distances() {
    let srf = sphere_surface(&Plane::world_xy(), 4.0).unwrap();
    let mesh = tessellate_surface(
        &srf,
        None,
        TessellateOptions {
            tolerance: Some(0.01),
            max_divisions: None,
        },
    );
    let mut tri = Vec::with_capacity(mesh.indices.len() * 3);
    for &idx in &mesh.indices {
        let k = (idx as usize) * 3;
        tri.push(mesh.positions[k] as f64);
        tri.push(mesh.positions[k + 1] as f64);
        tri.push(mesh.positions[k + 2] as f64);
    }
    let bvh = TriBvh::build(&tri);
    assert_eq!(bvh.triangle_count(), tri.len() / 9);
    assert!(bvh.triangle_count() > 200);

    let brute_rays = |o: [f64; 3], d: [f64; 3], min_t: f64| -> usize {
        let mut c = 0usize;
        for ch in tri.chunks_exact(9) {
            let e1 = [ch[3] - ch[0], ch[4] - ch[1], ch[5] - ch[2]];
            let e2 = [ch[6] - ch[0], ch[7] - ch[1], ch[8] - ch[2]];
            let p = cross(d, e2);
            let det = dot(e1, p);
            if det.abs() >= 1e-18 {
                let inv = 1.0 / det;
                let s = [o[0] - ch[0], o[1] - ch[1], o[2] - ch[2]];
                let u = dot(s, p) * inv;
                if (0.0..=1.0).contains(&u) {
                    let q = cross(s, e1);
                    let v = dot(d, q) * inv;
                    if v >= 0.0 && u + v <= 1.0 && dot(e2, q) * inv > min_t {
                        c += 1;
                    }
                }
            }
        }
        c
    };

    for i in 0..60 {
        let f = i as f64 * 0.17;
        let o = [(f.sin() * 6.0), ((f * 1.3).cos() * 6.0), ((f * 0.7).sin() * 5.0)];
        let d = normalize([0.37 + (f * 0.5).cos(), -0.61 + f.sin(), 0.53]);
        assert_eq!(bvh.ray_crossings(&tri, o, d, 1e-9), brute_rays(o, d, 1e-9));

        let brute_d2 = tri
            .chunks_exact(9)
            .map(|ch| {
                point_triangle_dist_sq(
                    o,
                    [ch[0], ch[1], ch[2]],
                    [ch[3], ch[4], ch[5]],
                    [ch[6], ch[7], ch[8]],
                )
            })
            .fold(f64::INFINITY, f64::min);
        let got_d2 = bvh.closest_distance_sq(&tri, o);
        assert!((got_d2 - brute_d2).abs() < 1e-10);
        assert_eq!(bvh.within_distance(&tri, o, 1.5), brute_d2 <= 2.25);
    }
}

#[test]
fn helix_sweep2_and_thread_surfaces_core_accuracy() {
    // 1. Cylindrical helix radial accuracy < 1e-4 * R
    let h = helix_curve([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 12.0, 3.0, 5.0, 5.0).unwrap();
    let [t0, t1] = curve_domain(&h);
    for i in 0..=80 {
        let t = t0 + (t1 - t0) * (i as f64 / 80.0);
        let p = curve_point(&h, t);
        let r = p[0].hypot(p[1]);
        assert!((r - 5.0).abs() < 5.0 * 1e-4, "helix radial error at {i}: r={r}");
    }

    // 2. Sweep2 across diverging rails
    let rail1 = line_curve([0.0, 0.0, 0.0], [20.0, 0.0, 0.0]).unwrap();
    let rail2 = interp_curve(&[[0.0, 4.0, 0.0], [10.0, 6.0, 0.0], [20.0, 10.0, 0.0]], 2, 1).unwrap();
    let arch = make_circular_arc([0.0, 2.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], 2.0, PI).unwrap();
    let swept = sweep2(&rail1, &rail2, &[arch], false).unwrap();
    let [u0, u1] = surface_domain_u(&swept);
    let [_v0, v1] = surface_domain_v(&swept);
    assert!(distance(surface_point(&swept, u0, v1), [20.0, 0.0, 0.0]) < 1e-6);
    assert!(distance(surface_point(&swept, u1, v1), [20.0, 10.0, 0.0]) < 1e-6);
    assert!(surface_area(&swept, None).value > 150.0);

    // 3. Thread surfaces produce 3 valid untrimmed surfaces with matching seam CVs
    let th = thread_surfaces([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 4.0, 1.5, 6.0, false).unwrap();
    assert_eq!(th.len(), 3);
    let side = &th[0];
    let nu = side.cv.len();
    for j in 0..side.cv[0].len() {
        assert!(length(sub([side.cv[0][j][0], side.cv[0][j][1], side.cv[0][j][2]], [side.cv[nu - 1][j][0], side.cv[nu - 1][j][1], side.cv[nu - 1][j][2]])) < 1e-12);
    }
}
