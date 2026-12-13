use std::f64::consts::PI;

use ceros_core::arc::{make_circle, make_ellipse};
use ceros_core::construct::{
    box_from_bounds, cylinder_surfaces, line_curve, plane_surface, rectangle_curve, sphere_surface,
    torus_surface, Plane,
};
use ceros_core::geom2d::Region;
use ceros_core::massprops::{
    closed_volume_outward, planar_curve_area, surface_area, surfaces_area, MassProps,
};
use ceros_core::measure::{curve_curvature, surface_curvature};
use ceros_core::surface::{surface_domain_u, surface_domain_v, surface_point, SurfaceData};
use ceros_core::vec::{cross, distance, dot, length, Vec3};

fn assert_exact(mp: &MassProps, want: f64, rel: f64) {
    assert!(
        (mp.value - want).abs() < (mp.error * 2.0).max(want * rel) + 1e-12,
        "value {} vs want {} (err {})",
        mp.value,
        want,
        mp.error
    );
    assert!(mp.error < want * 1e-4, "error bound too large: {}", mp.error);
}

fn assert_near(a: Vec3, b: Vec3, tol: f64) {
    assert!(
        distance(a, b) < tol,
        "point {:?} not within {tol} of {:?}",
        a,
        b
    );
}

#[test]
fn area_volume_and_centroids_of_primitives_and_trimmed_faces() {
    let xy = Plane::world_xy();

    // Sphere
    let sphere = sphere_surface(&xy.with_origin([1.0, 2.0, 3.0]), 2.0).unwrap();
    let sph_area = surface_area(&sphere, None);
    assert_exact(&sph_area, 16.0 * PI, 1e-7);
    assert_near(sph_area.centroid, [1.0, 2.0, 3.0], 1e-6);

    let sph_vol = closed_volume_outward(&[(&sphere, None)]);
    assert_exact(&sph_vol, (32.0 * PI) / 3.0, 1e-7);
    assert_near(sph_vol.centroid, [1.0, 2.0, 3.0], 1e-6);

    // Box
    let bx = box_from_bounds([0.0, 0.0, 0.0], [2.0, 3.0, 4.0]).unwrap();
    let bx_refs: Vec<(&SurfaceData, Option<&Region>)> = bx.iter().map(|f| (f, None)).collect();
    assert_exact(&surfaces_area(&bx_refs), 52.0, 1e-7);
    let bx_vol = closed_volume_outward(&bx_refs);
    assert_exact(&bx_vol, 24.0, 1e-7);
    assert_near(bx_vol.centroid, [1.0, 1.5, 2.0], 1e-6);

    // Capped and open cylinder
    let can = cylinder_surfaces(&xy, 2.0, 1.0, true).unwrap();
    let can_refs: Vec<(&SurfaceData, Option<&Region>)> = can.iter().map(|f| (f, None)).collect();
    assert_exact(&surfaces_area(&can_refs), 6.0 * PI, 1e-7);
    let can_vol = closed_volume_outward(&can_refs);
    assert_exact(&can_vol, 2.0 * PI, 1e-7);
    assert_near(can_vol.centroid, [0.0, 0.0, 1.0], 1e-6);

    let open_cyl = cylinder_surfaces(&xy, 2.0, 1.0, false).unwrap();
    assert_exact(&surface_area(&open_cyl[0], None), 4.0 * PI, 1e-7);

    // Torus
    let torus = torus_surface(&xy, 2.0, 0.5).unwrap();
    assert_exact(&surface_area(&torus, None), 4.0 * PI * PI, 1e-7);
    assert_exact(&closed_volume_outward(&[(&torus, None)]), PI * PI, 1e-7);

    // Trimmed plane with square hole
    let pl = plane_surface(&xy, 4.0, 3.0).unwrap();
    let trim = Region {
        outer: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        holes: vec![vec![[0.25, 0.25], [0.25, 0.75], [0.75, 0.75], [0.75, 0.25]]],
    };
    let trimmed_area = surface_area(&pl, Some(&trim));
    // Total = 12, hole = (0.5 * 4) * (0.5 * 3) = 3 => kept = 9
    assert_exact(&trimmed_area, 9.0, 1e-7);
    assert_near(trimmed_area.centroid, [2.0, 1.5, 0.0], 1e-7);
}

#[test]
fn planar_curve_area_and_centroids() {
    let c = make_circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    assert_exact(&planar_curve_area(&c, 1e-3).unwrap(), 4.0 * PI, 1e-7);

    let ell = make_ellipse([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 3.0, 1.0).unwrap();
    assert_exact(&planar_curve_area(&ell, 1e-3).unwrap(), 3.0 * PI, 1e-6);

    let pl = Plane::from_normal([1.0, 2.0, 3.0], [1.0, 1.0, 1.0]).unwrap();
    let rect = rectangle_curve(&pl, 4.0, 2.0).unwrap();
    let rect_mp = planar_curve_area(&rect, 1e-3).unwrap();
    assert_exact(&rect_mp, 8.0, 1e-7);
    assert_near(rect_mp.centroid, pl.point_at(2.0, 1.0, 0.0), 1e-9);

    let open_line = line_curve([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
    assert_eq!(planar_curve_area(&open_line, 1e-3).unwrap_err().code, "NOT_CLOSED");
}

#[test]
fn curve_and_surface_curvature_opennurbs_conventions() {
    let pl = Plane::from_normal([1.0, 1.0, 0.0], [0.0, 0.0, 1.0]).unwrap();
    let circle = make_circle(pl.origin, pl.x_axis, pl.y_axis, 2.0).unwrap();
    for t in [0.3, 1.0, 2.5] {
        let cur = curve_curvature(&circle, t).unwrap();
        assert!((cur.radius - 2.0).abs() < 1e-9);
        assert_near(cur.center, [1.0, 1.0, 0.0], 1e-9);
        assert!((length(cur.kappa) - 0.5).abs() < 1e-9);
        assert!(
            (cur.tangent[0] * (cur.point[0] - 1.0) + cur.tangent[1] * (cur.point[1] - 1.0)).abs()
                < 1e-9
        );
    }
    let straight = line_curve([0.0; 3], [1.0, 2.0, 3.0]).unwrap();
    assert!(curve_curvature(&straight, 0.5).is_none());

    // Sphere curvature: outward normal => k1 = k2 = -1/r = -0.5, K = 0.25, H = -0.5
    let xy = Plane::world_xy();
    let sphere = sphere_surface(&xy, 2.0).unwrap();
    let sc = surface_curvature(&sphere, 1.0, 1.0).unwrap();
    let p = surface_point(&sphere, 1.0, 1.0);
    let outward = dot(sc.normal, p) > 0.0;
    let expected_k = if outward { -0.5 } else { 0.5 };
    assert!((sc.k1 - expected_k).abs() < 1e-9);
    assert!((sc.k2 - sc.k1).abs() < 1e-9);
    assert!((sc.gaussian - 0.25).abs() < 1e-9);
    assert!((sc.mean - sc.k1).abs() < 1e-9);

    // Cylinder curvature: |k1| = 1, k2 = 0, K = 0, H = k1/2, right-handed (d1, d2, normal)
    let cyl = &cylinder_surfaces(&xy, 3.0, 1.0, false).unwrap()[0];
    let [u0, u1] = surface_domain_u(cyl);
    let [v0, v1] = surface_domain_v(cyl);
    let cc = surface_curvature(cyl, (u0 + u1) * 0.5, (v0 + v1) * 0.5).unwrap();
    assert!((cc.k1.abs() - 1.0).abs() < 1e-9);
    assert!(cc.k2.abs() < 1e-9);
    assert!(cc.gaussian.abs() < 1e-9);
    assert!((cc.mean - cc.k1 * 0.5).abs() < 1e-9);
    assert!(cc.d1[2].abs() < 1e-9);
    assert!((cc.d2[2].abs() - 1.0).abs() < 1e-9);
    assert!((dot(cross(cc.d1, cc.d2), cc.normal) - 1.0).abs() < 1e-9);
}
