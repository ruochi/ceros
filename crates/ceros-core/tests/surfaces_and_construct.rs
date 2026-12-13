use std::f64::consts::PI;

use ceros_core::arc::{make_arc, make_circle};
use ceros_core::construct::{
    bilinear_surface, box_from_bounds, cone_surfaces, cone_surfaces_between_points,
    cylinder_surfaces, extrude_along, extrude_straight, extrude_to_point, line_curve, loft, pipe,
    pipe_data, plane_surface, polyline_curve, revolve, ruled_surface, sphere_surface, srf_4pt,
    sweep1, torus_surface, LoftOptions, LoftStyle, Plane,
};
use ceros_core::curve::{curve_derivs, curve_point, CurveData};
use ceros_core::geom2d::Region;
use ceros_core::knot_ops::{
    elevate_surface_degree_u, elevate_surface_degree_v, insert_surface_knot_u,
    insert_surface_knot_v,
};
use ceros_core::knots::{clamped_uniform_knots, distinct_knots};
use ceros_core::measure::{curve_closest_param, surface_closest_param};
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_point, SurfaceData,
};
use ceros_core::tessellate::{safe_normal, tessellate_curve, tessellate_surface};
use ceros_core::vec::{distance, dot, normalize, scale, sub, to_homogeneous, Vec3};

fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| a + ((b - a) * i as f64) / (n - 1) as f64)
        .collect()
}

fn grid(s: &SurfaceData, n: usize) -> Vec<[f64; 2]> {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let mut out = Vec::with_capacity(n * n);
    for u in linspace(u0, u1, n) {
        for v in linspace(v0, v1, n) {
            out.push([u, v]);
        }
    }
    out
}

fn assert_vec_close(actual: Vec3, expected: Vec3, tol: f64) {
    for i in 0..3 {
        assert!(
            (actual[i] - expected[i]).abs() <= tol,
            "component {i}: actual {:?} vs expected {:?}",
            actual,
            expected
        );
    }
}

fn dist_to_axis(p: Vec3, a: Vec3, d: Vec3) -> f64 {
    let u = normalize(d);
    let r = sub(p, a);
    let t = dot(r, u);
    distance(r, scale(u, t))
}

fn expect_outward(faces: &[SurfaceData], center: Vec3) {
    for s in faces {
        for [u, v] in grid(s, 7) {
            let p = surface_point(s, u, v);
            if distance(p, center) < 1e-9 {
                continue;
            }
            assert!(
                dot(safe_normal(s, u, v), sub(p, center)) > 0.0,
                "normal not outward at ({u}, {v}): p={:?}, n={:?}",
                p,
                safe_normal(s, u, v)
            );
        }
    }
}

#[test]
fn surface_evaluation_and_rational_derivatives() {
    let s = bilinear_surface([0.0; 3], [2.0, 0.0, 0.0], [2.0, 3.0, 1.0], [0.0, 3.0, 0.0]);
    assert_vec_close(surface_point(&s, 1.0, 1.0), [2.0, 3.0, 1.0], 1e-12);
    assert_vec_close(surface_point(&s, 0.5, 0.5), [1.0, 1.5, 0.25], 1e-12);

    let s3 = srf_4pt(&[[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).unwrap();
    assert_vec_close(surface_point(&s3, 0.0, 1.0), [0.0; 3], 1e-12);

    let profile = make_arc([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], 2.0, 2.0, 0.0, PI);
    let sph = revolve(&profile, [0.0; 3], [0.0, 0.0, 1.0], 0.0, 2.0 * PI).unwrap();
    let h = 1e-6;
    for [u, v] in [[0.4, 0.7], [1.6, 2.2], [2.7, 5.1]] {
        let d = surface_derivs(&sph, u, v, 2);
        assert_vec_close(d[0][0], surface_point(&sph, u, v), 1e-12);
        let du = scale(sub(surface_point(&sph, u + h, v), surface_point(&sph, u - h, v)), 0.5 / h);
        let dv = scale(sub(surface_point(&sph, u, v + h), surface_point(&sph, u, v - h)), 0.5 / h);
        assert_vec_close(d[1][0], du, 1e-5);
        assert_vec_close(d[0][1], dv, 1e-5);
        let duv = scale(
            sub(
                surface_derivs(&sph, u, v + h, 1)[1][0],
                surface_derivs(&sph, u, v - h, 1)[1][0],
            ),
            0.5 / h,
        );
        assert_vec_close(d[1][1], duv, 1e-4);
    }

    // Surface knot insertion & degree elevation preserve shape
    let refined = elevate_surface_degree_v(
        &elevate_surface_degree_u(
            &insert_surface_knot_v(&insert_surface_knot_u(&sph, 1.1, 1), 2.3, 1),
            1,
        ),
        1,
    );
    for [u, v] in grid(&sph, 7) {
        assert_vec_close(surface_point(&sph, u, v), surface_point(&refined, u, v), 1e-10);
    }
}

#[test]
fn revolve_extrude_loft_sweep_and_pipe() {
    let profile = CurveData {
        degree: 2,
        knots: clamped_uniform_knots(4, 2, 0.0, None),
        cv: [
            [1.0, 0.0, 0.0],
            [2.5, 0.0, 1.0],
            [0.8, 0.0, 2.5],
            [1.4, 0.0, 4.0],
        ]
        .iter()
        .map(|&p| to_homogeneous(p, 1.0))
        .collect(),
    };
    let rev = revolve(&profile, [0.0; 3], [0.0, 0.0, 1.0], 0.0, 2.0 * PI).unwrap();
    assert_eq!(surface_domain_v(&rev), [0.0, 2.0 * PI]);
    for [u, v] in grid(&rev, 9) {
        let p = surface_point(&rev, u, v);
        let q = curve_point(&profile, u);
        assert!((p[0].hypot(p[1]) - q[0].hypot(q[1])).abs() < 1e-10);
        assert!((p[2] - q[2]).abs() < 1e-10);
    }

    // Partial revolve with non-zero start angle
    let partial = revolve(
        &line_curve([1.0, 0.0, 0.0], [1.0, 0.0, 1.0]).unwrap(),
        [0.0; 3],
        [0.0, 0.0, 1.0],
        PI / 2.0,
        PI,
    )
    .unwrap();
    assert_eq!(surface_domain_v(&partial), [PI / 2.0, PI]);
    assert_vec_close(surface_point(&partial, 0.0, PI / 2.0), [0.0, 1.0, 0.0], 1e-12);
    assert_vec_close(surface_point(&partial, 0.0, PI), [-1.0, 0.0, 0.0], 1e-12);

    // Extrusions
    let arc = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, 0.0, PI);
    let ext = extrude_straight(&arc, [0.0, 0.0, 3.0]).unwrap();
    for t in linspace(0.0, PI, 9) {
        let q = curve_point(&arc, t);
        assert_vec_close(surface_point(&ext, t, 1.0), [q[0], q[1], q[2] + 3.0], 1e-12);
    }
    let cone_like = extrude_to_point(&arc, [0.0, 0.0, 4.0]);
    assert_vec_close(surface_point(&cone_like, 1.2, 1.0), [0.0, 0.0, 4.0], 1e-12);
    let path = line_curve([0.0; 3], [0.0, 3.0, 3.0]).unwrap();
    let trans = extrude_along(&arc, &path);
    assert_vec_close(
        surface_point(&trans, 0.0, surface_domain_v(&trans)[1]),
        [1.0, 3.0, 3.0],
        1e-12,
    );

    // Loft passes through every section
    let sections: Vec<CurveData> = [0.0, 2.0, 3.5, 6.0]
        .iter()
        .enumerate()
        .map(|(i, &z)| {
            make_arc(
                [0.0, 0.0, z],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                1.0 + 0.4 * i as f64,
                1.0 + 0.2 * i as f64,
                0.0,
                2.0 * PI,
            )
        })
        .collect();
    for style in [LoftStyle::Chord, LoftStyle::Centripetal, LoftStyle::Uniform] {
        let s = loft(
            &sections,
            LoftOptions {
                style,
                ..LoftOptions::default()
            },
        )
        .unwrap();
        for c in &sections {
            for t in linspace(0.0, 2.0 * PI, 13) {
                let p = curve_point(c, t);
                let [u, v] = surface_closest_param(&s, p);
                assert!(distance(surface_point(&s, u, v), p) < 1e-7);
            }
        }
    }

    let ruled = ruled_surface(&sections[0], &sections[1]).unwrap();
    assert_eq!(ruled.degree_v, 1);

    // Sweep1 along curved rail with RMF
    let sweep_rail = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0, 10.0, 0.0, 2.0 * PI / 3.0);
    let start_pt = curve_point(&sweep_rail, 0.0);
    let start_tan = normalize(curve_derivs(&sweep_rail, 0.0, 1)[1]);
    let shape_pl = Plane::from_normal(start_pt, start_tan).unwrap();
    let shape = make_circle(shape_pl.origin, shape_pl.x_axis, shape_pl.y_axis, 1.0).unwrap();
    let swept = sweep1(&sweep_rail, &[shape]).unwrap();
    for [u, v] in grid(&swept, 9) {
        let p = surface_point(&swept, u, v);
        let tc = curve_closest_param(&sweep_rail, p);
        assert!((distance(p, curve_point(&sweep_rail, tc)) - 1.0).abs() < 1e-2);
    }

    // Pipe: straight rail, mitered 90-degree polyline rail, curved rail, and capped solid
    let straight_pipe = pipe_data(&line_curve([0.0; 3], [0.0, 0.0, 5.0]).unwrap(), &[0.0], &[0.75]).unwrap();
    for [u, v] in grid(&straight_pipe.surface, 9) {
        assert!(
            (dist_to_axis(
                surface_point(&straight_pipe.surface, u, v),
                [0.0; 3],
                [0.0, 0.0, 1.0]
            ) - 0.75)
                .abs()
                < 1e-10
        );
    }

    let elbow = polyline_curve(&[[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 3.0, 0.0]]).unwrap();
    let r = 0.5;
    let elbow_out = pipe_data(&elbow, &[0.0], &[r]).unwrap();
    for t in linspace(0.0, 2.0 * PI, 17) {
        let p = curve_point(&elbow_out.sections[1], t);
        assert!((dist_to_axis(p, [0.0; 3], [1.0, 0.0, 0.0]) - r).abs() < 1e-10);
        assert!((dist_to_axis(p, [4.0, 0.0, 0.0], [0.0, 1.0, 0.0]) - r).abs() < 1e-10);
    }
    let vs = distinct_knots(&elbow_out.surface.knots_v);
    let [u0, u1] = surface_domain_u(&elbow_out.surface);
    for u in linspace(u0, u1, 13) {
        assert!(
            (dist_to_axis(
                surface_point(&elbow_out.surface, u, (vs[0] + vs[1]) * 0.5),
                [0.0; 3],
                [1.0, 0.0, 0.0]
            ) - r)
                .abs()
                < 1e-9
        );
        assert!(
            (dist_to_axis(
                surface_point(&elbow_out.surface, u, (vs[1] + vs[2]) * 0.5),
                [4.0, 0.0, 0.0],
                [0.0, 1.0, 0.0]
            ) - r)
                .abs()
                < 1e-9
        );
    }

    let capped_pipe = pipe(&line_curve([0.0; 3], [0.0, 0.0, 6.0]).unwrap(), &[0.0], &[1.0], true).unwrap();
    assert_eq!(capped_pipe.len(), 3);
    expect_outward(&capped_pipe, [0.0, 0.0, 3.0]);
}

#[test]
fn solid_primitives_and_tessellation() {
    let xy = Plane::world_xy();
    let sph = sphere_surface(&xy.with_origin([1.0, 1.0, 1.0]), 2.0).unwrap();
    expect_outward(std::slice::from_ref(&sph), [1.0, 1.0, 1.0]);
    assert_vec_close(safe_normal(&sph, 0.0, 1.0), [0.0, 0.0, 1.0], 1e-3);
    assert_vec_close(safe_normal(&sph, PI, 1.0), [0.0, 0.0, -1.0], 1e-3);

    let cyl = cylinder_surfaces(&xy, 5.0, 1.0, true).unwrap();
    assert_eq!(cyl.len(), 3);
    expect_outward(&cyl, [0.0, 0.0, 2.5]);

    let cone = cone_surfaces(&xy, 4.0, 2.0, true).unwrap();
    assert_eq!(cone.len(), 2);
    expect_outward(&cone, [0.0, 0.0, 3.0]);
    let cone2 = cone_surfaces_between_points([0.0; 3], [0.0, 0.0, 5.0], 1.0, false).unwrap();
    assert_vec_close(
        surface_point(&cone2[0], surface_domain_u(&cone2[0])[1], 0.0),
        [0.0, 0.0, 5.0],
        1e-12,
    );

    let torus = torus_surface(&xy, 3.0, 1.0).unwrap();
    for [u, v] in grid(&torus, 7) {
        let p = surface_point(&torus, u, v);
        let ring = scale([p[0], p[1], 0.0], 3.0 / p[0].hypot(p[1]));
        assert!((distance(p, ring) - 1.0).abs() < 1e-9);
        assert!(dot(safe_normal(&torus, u, v), sub(p, ring)) > 0.0);
    }

    let bx = box_from_bounds([0.0, 0.0, 0.0], [2.0, 1.0, 3.0]).unwrap();
    assert_eq!(bx.len(), 6);
    expect_outward(&bx, [1.0, 0.5, 1.5]);

    // Curve and surface tessellation (untrimmed and trimmed)
    let c = make_circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    let poly = tessellate_curve(&c, TessellateOptions::default());
    assert!(poly.positions.len() >= 3 * 16);

    let untrimmed_mesh = tessellate_surface(&sph, None, TessellateOptions::default());
    assert!(untrimmed_mesh.triangle_count() > 50);
    assert_eq!(untrimmed_mesh.positions.len(), untrimmed_mesh.normals.len());

    let pl_srf = plane_surface(&xy, 4.0, 4.0).unwrap();
    let trim_reg = Region {
        outer: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        holes: vec![vec![[0.3, 0.3], [0.3, 0.7], [0.7, 0.7], [0.7, 0.3]]],
    };
    let trimmed_mesh = tessellate_surface(&pl_srf, Some(&trim_reg), TessellateOptions::default());
    assert!(trimmed_mesh.triangle_count() >= 8);
}
