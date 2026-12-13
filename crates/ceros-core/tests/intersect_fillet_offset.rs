use std::f64::consts::PI;

use ceros_core::arc::{make_circle, make_ellipse};
use ceros_core::construct::{
    cylinder_surfaces, line_curve, plane_surface, polyline_curve, rectangle_curve, sphere_surface,
    srf_4pt, torus_surface, Plane,
};
use ceros_core::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use ceros_core::fillet::{curve_fillet_points, fillet_curves, fillet_surfaces};
use ceros_core::interp::interp_curve;
use ceros_core::intersect::{
    curve_curve_intersection, curve_plane_intersection, curve_surface_intersection,
    intersect_surfaces,
};
use ceros_core::knot_ops::flip_surface;
use ceros_core::massprops::{closed_volume, planar_curve_area};
use ceros_core::measure::{
    curve_closest_param, curve_length, divide_by_count, is_curve_closed,
};
use ceros_core::offset::{offset_curve, offset_surface, offset_surface_walls};
use ceros_core::surface::{surface_domain_u, surface_domain_v, surface_point, SurfaceData};
use ceros_core::tessellate::safe_normal;
use ceros_core::vec::{distance, dot, length, normalize, sub, Vec3};

const TOL: f64 = 1e-3;

fn to_line(p: Vec3, a: Vec3, d: Vec3) -> f64 {
    let v = sub(p, a);
    let u = dot(v, d) / dot(d, d);
    length(sub(v, [d[0] * u, d[1] * u, d[2] * u]))
}

fn surface_grid_pts(s: &SurfaceData, n: usize) -> Vec<Vec3> {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let mut out = Vec::with_capacity((n + 1) * (n + 1));
    for i in 0..=n {
        let u = u0 + ((u1 - u0) * i as f64) / n as f64;
        for j in 0..=n {
            let v = v0 + ((v1 - v0) * j as f64) / n as f64;
            out.push(surface_point(s, u, v));
        }
    }
    out
}

fn expect_offset_distance(out: &CurveData, base: &CurveData, d: f64) {
    let [a, b] = curve_domain(out);
    for i in 0..=200 {
        let p = curve_point(out, a + ((b - a) * i as f64) / 200.0);
        let q = curve_point(base, curve_closest_param(base, p));
        assert!(
            (distance(p, q) - d).abs() < TOL * 1.5,
            "offset point {:?} distance {} != {d}",
            p,
            distance(p, q)
        );
    }
}

// ================================================================ INTERSECTIONS

#[test]
fn ssi_sphere_and_plane_meet_in_exact_circle_with_fitted_cubic() {
    let xy = Plane::world_xy();
    let sphere = sphere_surface(&xy, 2.0).unwrap();
    let plane_frame = Plane::from_normal([-3.0, -3.0, 0.8], [0.0, 0.0, 1.0]).unwrap();
    let plane = plane_surface(&plane_frame, 6.0, 6.0).unwrap();

    let branches = intersect_surfaces(&sphere, &plane, TOL).unwrap();
    let r = (4.0 - 0.64_f64).sqrt();
    let pts: Vec<Vec3> = branches.iter().flat_map(|b| b.points.iter().copied()).collect();
    assert!(pts.len() > 20);
    for p in &pts {
        assert!((p[2] - 0.8).abs() < 1e-6);
        assert!((p[0].hypot(p[1]) - r).abs() < 1e-6);
    }

    let mut total_poly_len = 0.0;
    let mut total_curve_len = 0.0;
    for b in &branches {
        for w in b.points.windows(2) {
            total_poly_len += distance(w[0], w[1]);
        }
        total_curve_len += curve_length(&b.curve);
        // Verify fitted cubic curve stays on both surfaces and matches parameter polylines
        let [t0, t1] = curve_domain(&b.curve);
        for k in 0..=10 {
            let cp = curve_point(&b.curve, t0 + (t1 - t0) * (k as f64 / 10.0));
            assert!((cp[2] - 0.8).abs() < TOL);
            assert!((cp[0].hypot(cp[1]) - r).abs() < TOL);
        }
        assert_eq!(b.uv_a.len(), b.points.len());
        assert_eq!(b.uv_b.len(), b.points.len());
    }
    assert!(total_poly_len > 2.0 * PI * r * 0.999);
    assert!(total_poly_len < 2.0 * PI * r * 1.001);
    assert!((total_curve_len - 2.0 * PI * r).abs() < 1e-2);
}

#[test]
fn ssi_two_crossing_cylinders() {
    let pl_a = Plane::from_normal([0.0, 0.0, -3.0], [0.0, 0.0, 1.0]).unwrap();
    let pl_b = Plane::from_normal([-3.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
    let cyl_a = &cylinder_surfaces(&pl_a, 6.0, 1.0, false).unwrap()[0];
    let cyl_b = &cylinder_surfaces(&pl_b, 6.0, 0.6, false).unwrap()[0];

    let branches = intersect_surfaces(cyl_a, cyl_b, TOL).unwrap();
    let pts: Vec<Vec3> = branches.iter().flat_map(|b| b.points.iter().copied()).collect();
    assert!(!pts.is_empty());
    for p in &pts {
        assert!((p[0].hypot(p[1]) - 1.0).abs() < 1e-6);
        assert!((p[1].hypot(p[2]) - 0.6).abs() < 1e-6);
    }
    assert!(pts.iter().any(|p| p[0] > 0.7));
    assert!(pts.iter().any(|p| p[0] < -0.7));
}

#[test]
fn curve_surface_curve_plane_and_curve_curve_intersections() {
    let xy = Plane::world_xy();
    let sphere = sphere_surface(&xy, 2.0).unwrap();
    let line = line_curve([-5.0, 0.3, 0.2], [5.0, 0.3, 0.2]).unwrap();
    let hits = curve_surface_intersection(&line, &sphere, None, TOL).unwrap();
    assert_eq!(hits.len(), 2);
    for h in &hits {
        assert!((length(h.point) - 2.0).abs() < 1e-9);
    }

    let c1 = make_circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    let c2 = make_circle([1.5, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0).unwrap();
    let cc = curve_curve_intersection(&c1, &c2, TOL).unwrap();
    assert_eq!(cc.len(), 2);
    for x in &cc {
        assert!((x.point[0].hypot(x.point[1]) - 2.0).abs() < 1e-9);
        assert!(((x.point[0] - 1.5).hypot(x.point[1]) - 1.0).abs() < 1e-9);
    }

    let yz_circle_pl = Plane::from_normal([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
    let yz_circle = make_circle(yz_circle_pl.origin, yz_circle_pl.x_axis, yz_circle_pl.y_axis, 1.0).unwrap();
    let pc = curve_plane_intersection(&yz_circle, &xy, TOL).unwrap();
    assert_eq!(pc.len(), 2);
    for h in &pc {
        assert!(h.point[2].abs() < 1e-9);
    }
}

// ================================================================ FILLETS

#[test]
fn coplanar_curve_fillets_and_base_points() {
    let c0 = line_curve([0.0; 3], [5.0, 1.0, 0.0]).unwrap();
    let c1 = line_curve([0.0; 3], [1.0, 5.0, 0.0]).unwrap();
    let info = curve_fillet_points(&c0, &c1, 1.0, None, None, TOL).unwrap();
    assert!((to_line(info.center, [0.0; 3], [5.0, 1.0, 0.0]) - 1.0).abs() < 1e-9);
    assert!((to_line(info.center, [0.0; 3], [1.0, 5.0, 0.0]) - 1.0).abs() < 1e-9);
    assert!(to_line(info.p0, [0.0; 3], [5.0, 1.0, 0.0]) < 1e-9);
    assert!(to_line(info.p1, [0.0; 3], [1.0, 5.0, 0.0]) < 1e-9);
    assert!(info.center[0] > 0.0 && info.center[1] > 0.0);
    assert!((distance(info.p0, info.center) - 1.0).abs() < 1e-9);
    assert!(dot(info.x_axis, info.y_axis).abs() < 1e-12);
    assert!((info.z_axis[2].abs() - 1.0).abs() < 1e-12);

    let arc = fillet_curves(&c0, &c1, 1.0, None, None, TOL).unwrap();
    assert!(distance(curve_point(&arc, 0.0), info.p0) < 1e-9);
    assert!(distance(curve_point(&arc, curve_domain(&arc)[1]), info.p1) < 1e-9);
    let tan0 = normalize(curve_derivs(&arc, 0.0, 1)[1]);
    assert!((dot(tan0, [5.0, 1.0, 0.0]).abs() / length([5.0, 1.0, 0.0]) - 1.0).abs() < 1e-9);
    for t in divide_by_count(&arc, 8).unwrap() {
        assert!((distance(curve_point(&arc, t), info.center) - 1.0).abs() < 1e-9);
    }
    let corner = (5.0_f64).atan2(1.0) - (1.0_f64).atan2(5.0);
    assert!((curve_length(&arc) - (PI - corner)).abs() < 1e-6);

    // Curved circle + diameter on tilted 3D plane, disambiguated by base points
    let pl = Plane::from_normal([0.0, 0.0, 2.0], [1.0, 1.0, 1.0]).unwrap();
    let circle = make_circle(pl.origin, pl.x_axis, pl.y_axis, 3.0).unwrap();
    let diam = line_curve(pl.point_at(-5.0, 0.0, 0.0), pl.point_at(5.0, 0.0, 0.0)).unwrap();
    let qa = pl.point_at(2.5, 1.0, 0.0);
    let qb = pl.point_at(-2.5, -1.0, 0.0);
    let fa = curve_fillet_points(&circle, &diam, 0.5, Some(qa), Some(qa), TOL).unwrap();
    let fb = curve_fillet_points(&circle, &diam, 0.5, Some(qb), Some(qb), TOL).unwrap();
    for f in [fa, fb] {
        assert!((distance(f.center, pl.origin) - 2.5).abs() < 1e-6);
        assert!((to_line(f.center, pl.origin, pl.x_axis) - 0.5).abs() < 1e-6);
        assert!((distance(f.p0, pl.origin) - 3.0).abs() < 1e-6);
        assert!(to_line(f.p1, pl.origin, pl.x_axis) < 1e-9);
    }
    assert!(dot(sub(fa.center, pl.origin), pl.x_axis) > 0.0);
    assert!(dot(sub(fb.center, pl.origin), pl.x_axis) < 0.0);

    // Error cases
    let skew0 = line_curve([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
    let skew1 = line_curve([0.0, 0.0, 1.0], [0.0, 1.0, 2.0]).unwrap();
    assert_eq!(
        fillet_curves(&skew0, &skew1, 0.2, None, None, TOL).unwrap_err().code,
        "NOT_PLANAR"
    );
    let short_y = line_curve([0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    assert_eq!(
        fillet_curves(&skew0, &short_y, 5.0, None, None, TOL).unwrap_err().code,
        "NO_FILLET"
    );
}

#[test]
fn rolling_ball_surface_fillets() {
    let floor = srf_4pt(&[
        [-3.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
        [4.0, 4.0, 0.0],
        [-3.0, 4.0, 0.0],
    ])
    .unwrap();
    let wall = srf_4pt(&[
        [0.0, 0.0, -3.0],
        [0.0, 4.0, -3.0],
        [0.0, 4.0, 4.0],
        [0.0, 0.0, 4.0],
    ])
    .unwrap();

    let out = fillet_surfaces(&floor, &wall, 1.0, None, None, TOL).unwrap();
    assert_eq!(out.len(), 1);
    let s = &out[0];
    for p in surface_grid_pts(s, 6) {
        assert!((to_line(p, [1.0, 0.0, 1.0], [0.0, 1.0, 0.0]) - 1.0).abs() < 1e-6);
        assert!(p[0] <= 1.0 + 1e-9 && p[2] <= 1.0 + 1e-9);
    }
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let mid_p = surface_point(s, (u0 + u1) * 0.5, (v0 + v1) * 0.5);
    let mid_n = safe_normal(s, (u0 + u1) * 0.5, (v0 + v1) * 0.5);
    assert!(dot(mid_n, sub([1.0, mid_p[1], 1.0], mid_p)) > 0.0);

    // Quadrant selection via uv_param0 / uv_param1
    let other_q = fillet_surfaces(
        &floor,
        &wall,
        1.0,
        Some([1.5 / 7.0, 0.5]),
        Some([0.5, 4.5 / 7.0]),
        TOL,
    )
    .unwrap();
    assert_eq!(other_q.len(), 1);
    for p in surface_grid_pts(&other_q[0], 6) {
        assert!((to_line(p, [-1.0, 0.0, 1.0], [0.0, 1.0, 0.0]) - 1.0).abs() < 1e-6);
    }

    // Cylinder standing on a plane -> closed torus-like ring
    let base = srf_4pt(&[
        [-3.0, -3.0, 0.0],
        [3.0, -3.0, 0.0],
        [3.0, 3.0, 0.0],
        [-3.0, 3.0, 0.0],
    ])
    .unwrap();
    let cyl_pl = Plane::from_normal([0.0, 0.0, -1.0], [0.0, 0.0, 1.0]).unwrap();
    let mut cyl = cylinder_surfaces(&cyl_pl, 4.0, 1.0, false).unwrap().remove(0);
    let [cu0, cu1] = surface_domain_u(&cyl);
    let [cv0, cv1] = surface_domain_v(&cyl);
    let q = surface_point(&cyl, (cu0 + cu1) * 0.5, (cv0 + cv1) * 0.5);
    let cn = safe_normal(&cyl, (cu0 + cu1) * 0.5, (cv0 + cv1) * 0.5);
    if dot(cn, [q[0], q[1], 0.0]) < 0.0 {
        cyl = flip_surface(&cyl);
    }
    let ring = fillet_surfaces(&base, &cyl, 0.3, None, None, TOL).unwrap();
    assert_eq!(ring.len(), 1);
    for p in surface_grid_pts(&ring[0], 12) {
        let d = (p[0].hypot(p[1]) - 1.3).hypot(p[2] - 0.3);
        assert!((d - 0.3).abs() < 1e-3);
    }
    let [a0, a1] = surface_domain_u(&ring[0]);
    let [b0, b1] = surface_domain_v(&ring[0]);
    for u in [a0, (a0 + a1) * 0.5, a1] {
        assert!(distance(surface_point(&ring[0], u, b0), surface_point(&ring[0], u, b1)) < 1e-6);
    }
}

// ================================================================ OFFSETS

#[test]
fn planar_curve_offsets_styles_and_self_intersection_pruning() {
    let xy = Plane::world_xy();
    let rect = rectangle_curve(&xy, 4.0, 2.0).unwrap();

    // Outward sharp (1), round (2), chamfer (4)
    let sharp = &offset_curve(&rect, [10.0, 10.0, 0.0], 0.5, None, 1, TOL).unwrap()[0];
    assert_eq!(sharp.degree, 1);
    assert_eq!(sharp.cv.len(), 5);
    assert!((planar_curve_area(sharp, TOL).unwrap().value - 15.0).abs() < 1e-9);

    let round = &offset_curve(&rect, [10.0, 10.0, 0.0], 0.5, None, 2, TOL).unwrap()[0];
    assert!((planar_curve_area(round, TOL).unwrap().value - (8.0 + 12.0 * 0.5 + PI * 0.25)).abs() < 1e-9);
    assert!((curve_length(round) - (12.0 + PI)).abs() < 1e-9);
    expect_offset_distance(round, &rect, 0.5);

    let chamfer = &offset_curve(&rect, [10.0, 10.0, 0.0], 0.5, None, 4, TOL).unwrap()[0];
    assert!((planar_curve_area(chamfer, TOL).unwrap().value - (15.0 - 4.0 * 0.125)).abs() < 1e-9);

    // Inward offset, L-shape, dumbbell splitting into 2 closed loops, and collapse error
    let inner = &offset_curve(&rect, [2.0, 1.0, 0.0], 0.5, None, 1, TOL).unwrap()[0];
    assert!(is_curve_closed(inner));
    assert!((planar_curve_area(inner, TOL).unwrap().value - 3.0).abs() < 1e-9);

    let l_shape = polyline_curve(&[
        [0.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
        [4.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
        [1.0, 3.0, 0.0],
        [0.0, 3.0, 0.0],
        [0.0, 0.0, 0.0],
    ])
    .unwrap();
    let l_in = &offset_curve(&l_shape, [0.5, 0.5, 0.0], 0.25, None, 1, TOL).unwrap()[0];
    assert!((planar_curve_area(l_in, TOL).unwrap().value - (3.5 * 0.5 + 0.5 * 2.0)).abs() < 1e-9);
    let l_out_round = &offset_curve(&l_shape, [-5.0, -5.0, 0.0], 0.5, None, 2, TOL).unwrap()[0];
    assert!(
        (planar_curve_area(l_out_round, TOL).unwrap().value
            - (6.0 + 14.0 * 0.5 + 5.0 * (PI / 16.0) - 0.25))
            .abs()
            < 1e-9
    );

    let dumbbell = polyline_curve(&[
        [0.0, 0.0, 0.0],
        [3.0, 0.0, 0.0],
        [3.0, 1.4, 0.0],
        [4.0, 1.4, 0.0],
        [4.0, 0.0, 0.0],
        [7.0, 0.0, 0.0],
        [7.0, 3.0, 0.0],
        [4.0, 3.0, 0.0],
        [4.0, 1.6, 0.0],
        [3.0, 1.6, 0.0],
        [3.0, 3.0, 0.0],
        [0.0, 3.0, 0.0],
        [0.0, 0.0, 0.0],
    ])
    .unwrap();
    let parts = offset_curve(&dumbbell, [1.0, 1.0, 0.0], 0.5, None, 1, TOL).unwrap();
    assert_eq!(parts.len(), 2);
    for p in &parts {
        assert!((planar_curve_area(p, TOL).unwrap().value - 4.0).abs() < 1e-9);
    }
    assert_eq!(
        offset_curve(&rect, [2.0, 1.0, 0.0], 1.5, None, 1, TOL).unwrap_err().code,
        "OFFSET_FAILED"
    );

    // Exact circle scaling & tilted plane
    let c = make_circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    let c_out = &offset_curve(&c, [5.0, 0.0, 0.0], 0.5, None, 1, TOL).unwrap()[0];
    let c_in = &offset_curve(&c, [0.0; 3], 0.5, None, 1, TOL).unwrap()[0];
    assert_eq!(c_out.degree, 2);
    let mut t = 0.0;
    while t < 6.2 {
        assert!((length(curve_point(c_out, t)) - 2.5).abs() < 1e-12);
        assert!((length(curve_point(c_in, t)) - 1.5).abs() < 1e-12);
        t += 0.37;
    }

    let tilted = Plane::from_normal([1.0, 2.0, 3.0], [1.0, 1.0, 1.0]).unwrap();
    let tc = make_circle(tilted.origin, tilted.x_axis, tilted.y_axis, 1.0).unwrap();
    let tc_off = &offset_curve(&tc, [5.0, 5.0, 5.0], 0.25, None, 1, TOL).unwrap()[0];
    assert!((planar_curve_area(tc_off, TOL).unwrap().value - PI * 1.25 * 1.25).abs() < 1e-9);

    // Ellipse swallowtail pruning & freeform S-curve
    let ell = make_ellipse([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 3.0, 1.0).unwrap();
    let ell_out = &offset_curve(&ell, [5.0, 0.0, 0.0], 0.3, None, 1, TOL).unwrap()[0];
    expect_offset_distance(ell_out, &ell, 0.3);
    let ell_in = &offset_curve(&ell, [0.0; 3], 0.5, None, 1, TOL).unwrap()[0];
    assert!(is_curve_closed(ell_in));
    expect_offset_distance(ell_in, &ell, 0.5);

    let scurve = interp_curve(
        &[[0.0, 0.0, 0.0], [2.0, 2.0, 0.0], [4.0, 0.0, 0.0], [6.0, 2.0, 0.0]],
        3,
        0,
    )
    .unwrap();
    let scurve_off = &offset_curve(&scurve, [3.0, 3.0, 0.0], 0.3, None, 1, TOL).unwrap()[0];
    assert!(!is_curve_closed(scurve_off));
    expect_offset_distance(scurve_off, &scurve, 0.3);

    // Straight lines & non-planar helix rejection
    let line = line_curve([0.0; 3], [4.0, 0.0, 0.0]).unwrap();
    let line_xy = &offset_curve(&line, [0.0, 1.0, 0.0], 1.0, None, 1, TOL).unwrap()[0];
    assert!(distance(curve_point(line_xy, 0.0), [0.0, 1.0, 0.0]) < 1e-12);
    let line_xz = &offset_curve(&line, [0.0, 0.0, 1.0], 1.0, Some([0.0, 1.0, 0.0]), 1, TOL).unwrap()[0];
    assert!(distance(curve_point(line_xz, 0.0), [0.0, 0.0, 1.0]) < 1e-12);

    let helix = interp_curve(
        &[[1.0, 0.0, 0.0], [0.0, 1.0, 0.5], [-1.0, 0.0, 1.0], [0.0, -1.0, 1.5]],
        3,
        0,
    )
    .unwrap();
    assert_eq!(
        offset_curve(&helix, [0.0; 3], 0.1, None, 1, TOL).unwrap_err().code,
        "NOT_PLANAR"
    );
}

#[test]
fn surface_offsets_exact_and_freeform_bicubic() {
    let xy = Plane::world_xy();

    // Exact plane
    let pl = plane_surface(&xy, 4.0, 2.0).unwrap();
    let pl_off = offset_surface(&pl, 1.0, TOL).unwrap();
    assert!((surface_point(&pl_off, 0.5, 0.5)[2] - safe_normal(&pl, 0.5, 0.5)[2]).abs() < 1e-12);

    // Exact sphere
    let sphere = sphere_surface(&xy.with_origin([1.0, 2.0, 3.0]), 2.0).unwrap();
    let sph_off = offset_surface(&sphere, 0.5, TOL).unwrap();
    let r = distance(surface_point(&sph_off, 0.3, 0.7), [1.0, 2.0, 3.0]);
    assert!((r - 2.5).abs() < 1e-12);

    // Exact cylinder
    let cyl = &cylinder_surfaces(&xy, 2.0, 1.0, false).unwrap()[0];
    let cyl_off = offset_surface(cyl, 0.25, TOL).unwrap();
    let p = surface_point(&cyl_off, 0.4, 0.6);
    assert!((p[0].hypot(p[1]) - 1.25).abs() < 1e-12);

    // Freeform torus bicubic refit across knot spans within TOL
    let torus = torus_surface(&xy, 3.0, 1.0).unwrap();
    let tor_off = offset_surface(&torus, 0.2, TOL).unwrap();
    let [u0, u1] = surface_domain_u(&tor_off);
    let [v0, v1] = surface_domain_v(&tor_off);
    for f in [0.0, 0.2, 0.45, 0.7] {
        let q = surface_point(&tor_off, u0 + (u1 - u0) * (f + 0.13), v0 + (v1 - v0) * (0.9 - f));
        let minor = (q[0].hypot(q[1]) - 3.0).hypot(q[2]);
        assert!((minor - 1.2).abs() < TOL, "torus minor radius {minor} != 1.2");
    }

    // Offset side walls for thickened plane slab and sphere shell
    let walls = offset_surface_walls(&pl, &pl_off, None, TOL).unwrap();
    assert_eq!(walls.len(), 4);
    let sph_in = offset_surface(&sphere, -0.5, TOL).unwrap();
    assert!(offset_surface_walls(&sphere, &sph_in, None, TOL).unwrap().is_empty());
    let shell_vol = closed_volume(&[(&sphere, None, 1.0), (&sph_in, None, -1.0)]);
    assert!((shell_vol.value - (4.0 / 3.0) * PI * (8.0 - 1.5_f64.powi(3))).abs() < 1e-5);
}
