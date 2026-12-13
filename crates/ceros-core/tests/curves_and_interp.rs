use std::f64::consts::PI;

use ceros_core::arc::{arc_3pt, circle_3pt, make_arc, make_circle, make_ellipse};
use ceros_core::construct::{control_point_curve, line_curve, nurbs_curve_from_points, polyline_curve};
use ceros_core::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use ceros_core::interp::{
    averaged_knots, fit_polyline_cubic, interp_curve, interpolate_points, section_params,
    ParamStyle,
};
use ceros_core::knot_ops::{
    clamp_curve, elevate_curve_degree, insert_curve_knot, make_curves_compatible,
    refine_curve_knots, reverse_curve, split_curve, split_curve_many, sub_curve, transform_curve,
    trim_curve,
};
use ceros_core::knots::{clamped_uniform_knots, is_clamped, validate_knots};
use ceros_core::measure::{
    curve_closest_param, curve_length, curve_length_sub, divide_by_count, divide_by_length,
    is_curve_closed, param_at_length,
};
use ceros_core::vec::{distance, sub, to_homogeneous, Vec3};
use ceros_core::xform::{multiply, rotation, translation};

fn assert_vec_close(actual: Vec3, expected: Vec3, tol: f64) {
    for i in 0..3 {
        assert!(
            (actual[i] - expected[i]).abs() <= tol,
            "component {i}: actual {:?} vs expected {:?} (tol {tol})",
            actual,
            expected
        );
    }
}

fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| a + ((b - a) * i as f64) / (n - 1) as f64)
        .collect()
}

fn bspline(points: &[Vec3], degree: usize, knots: Option<Vec<f64>>) -> CurveData {
    CurveData {
        degree,
        knots: knots.unwrap_or_else(|| clamped_uniform_knots(points.len(), degree, 0.0, None)),
        cv: points.iter().map(|&p| to_homogeneous(p, 1.0)).collect(),
    }
}

fn wavy() -> CurveData {
    bspline(
        &[
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 0.0],
            [3.0, -1.0, 1.0],
            [4.0, 3.0, 0.0],
            [6.0, 0.0, 2.0],
            [7.0, 1.0, 0.0],
        ],
        3,
        None,
    )
}

fn assert_same_shape(a: &CurveData, b: &CurveData) {
    let [t0, t1] = curve_domain(a);
    for t in linspace(t0, t1, 37) {
        assert_vec_close(curve_point(a, t), curve_point(b, t), 1e-10);
    }
}

#[test]
fn clamped_curve_interpolates_endpoints() {
    let w = wavy();
    assert_vec_close(curve_point(&w, 0.0), [0.0, 0.0, 0.0], 1e-12);
    assert_vec_close(curve_point(&w, curve_domain(&w)[1]), [7.0, 1.0, 0.0], 1e-12);
}

#[test]
fn rational_arcs_circles_and_ellipses() {
    for sweep in [PI / 3.0, PI, 1.5 * PI, 2.0 * PI] {
        let c = make_arc([1.0, 2.0, 3.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.5, 2.5, 0.0, sweep);
        assert_eq!(curve_domain(&c), [0.0, sweep]);
        for t in linspace(0.0, sweep, 50) {
            assert!((distance(curve_point(&c, t), [1.0, 2.0, 3.0]) - 2.5).abs() < 1e-12);
        }
    }

    let circle = make_circle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    assert!(is_curve_closed(&circle));
    assert!((curve_length(&circle) - 4.0 * PI).abs() < 1e-8);

    // 3-point circle and 3-point arc
    let a = [1.0, 0.0, 0.0];
    let b = [0.0, 2.0, 1.0];
    let c = [-1.0, 0.5, 2.0];
    let c3 = circle_3pt(a, b, c).unwrap();
    for p in [a, b, c] {
        let tc = curve_closest_param(&c3, p);
        assert!(distance(curve_point(&c3, tc), p) < 1e-9);
    }

    let arc = arc_3pt([2.0, 0.0, 0.0], [-2.0, 0.0, 0.0], [0.0, 2.0, 0.0]).unwrap();
    assert_vec_close(curve_point(&arc, 0.0), [2.0, 0.0, 0.0], 1e-12);
    assert_vec_close(curve_point(&arc, curve_domain(&arc)[1]), [-2.0, 0.0, 0.0], 1e-12);
    let mid_t = divide_by_count(&arc, 2).unwrap()[1];
    assert_vec_close(curve_point(&arc, mid_t), [0.0, 2.0, 0.0], 1e-8);
    assert!((curve_length(&arc) - 2.0 * PI).abs() < 1e-8);

    // Rational ellipse derivatives match central finite differences
    let ell = make_ellipse([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 3.0, 1.5).unwrap();
    let h = 1e-6;
    for t in [0.2, 1.3, 2.9, 4.4, 5.8] {
        let derivs = curve_derivs(&ell, t, 2);
        let fd1 = sub(curve_point(&ell, t + h), curve_point(&ell, t - h));
        let fd1 = [fd1[0] / (2.0 * h), fd1[1] / (2.0 * h), fd1[2] / (2.0 * h)];
        assert_vec_close(derivs[1], fd1, 1e-5);
        let dp = curve_derivs(&ell, t + h, 1)[1];
        let dm = curve_derivs(&ell, t - h, 1)[1];
        let fd2 = [(dp[0] - dm[0]) / (2.0 * h), (dp[1] - dm[1]) / (2.0 * h), (dp[2] - dm[2]) / (2.0 * h)];
        assert_vec_close(derivs[2], fd2, 1e-4);
    }
}

#[test]
fn knot_operations_preserve_curve_geometry() {
    let w = wavy();
    assert_same_shape(&w, &insert_curve_knot(&w, 1.3, 1));
    assert_same_shape(&w, &insert_curve_knot(&w, 1.3, 3));
    let twice = insert_curve_knot(&w, 1.0, 2);
    assert_same_shape(&w, &twice);
    assert_eq!(twice.cv.len(), w.cv.len() + 2);
    assert_same_shape(&w, &refine_curve_knots(&w, &[0.5, 1.5, 1.5, 2.4]));

    let circle = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, 0.0, 2.0 * PI);
    assert_same_shape(&circle, &insert_curve_knot(&circle, 0.77, 2));

    for add_deg in [1, 2] {
        let e = elevate_curve_degree(&w, add_deg);
        assert_eq!(e.degree, 3 + add_deg);
        assert_same_shape(&w, &e);
    }
    let half_arc = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, 0.0, PI);
    assert_same_shape(&half_arc, &elevate_curve_degree(&half_arc, 1));

    // Unclamped uniform B-spline -> clamp_curve
    let uniform = bspline(
        &[
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 1.0, 0.0],
            [4.0, 0.0, 0.0],
        ],
        2,
        Some(vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]),
    );
    let clamped = clamp_curve(&uniform);
    assert!(is_clamped(&clamped.knots, 2));
    for t in linspace(2.0, 5.0, 25) {
        assert_vec_close(curve_point(&clamped, t), curve_point(&uniform, t), 1e-10);
    }

    // sub_curve, trim_curve, split_curve
    let [a, b] = curve_domain(&w);
    for [t0, t1] in [[0.4, 2.1], [1.0, 2.0], [a, 1.3], [0.7, b], [a, b]] {
        let s = sub_curve(&w, t0, t1);
        assert_eq!(curve_domain(&s), [t0, t1]);
        assert!(is_clamped(&s.knots, s.degree));
        validate_knots(&s.knots, s.degree, s.cv.len(), "sub_curve").unwrap();
        for t in linspace(t0, t1, 21) {
            assert_vec_close(curve_point(&s, t), curve_point(&w, t), 1e-10);
        }
    }

    let (left, right) = split_curve(&w, 1.4).unwrap();
    assert!((curve_length(&left) + curve_length(&right) - curve_length(&w)).abs() < 1e-9);
    let pieces = split_curve_many(&w, &[0.8, 1.9]);
    assert_eq!(pieces.len(), 3);

    let trimmed = trim_curve(&circle, 0.4, 2.9).unwrap();
    assert!((curve_length(&trimmed) - curve_length_sub(&circle, 0.4, 2.9)).abs() < 1e-9);

    // reverse_curve and transform_curve
    let rev = reverse_curve(&w);
    assert_vec_close(curve_point(&rev, a), curve_point(&w, b), 1e-12);
    let xf = multiply(
        &translation([5.0, 0.0, 0.0]),
        &rotation(0.64, [1.0, 1.0, 0.0], [0.0; 3]),
    );
    let moved_circle = transform_curve(&circle, &xf);
    for t in linspace(0.0, 2.0 * PI, 13) {
        assert!((distance(curve_point(&moved_circle, t), [5.0, 0.0, 0.0]) - 1.0).abs() < 1e-12);
    }

    // make_curves_compatible
    let line = line_curve([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
    let compat = make_curves_compatible(&[line, half_arc.clone(), w]);
    assert_eq!(compat[0].degree, 3);
    assert_eq!(compat[0].knots, compat[1].knots);
    assert_eq!(compat[1].knots, compat[2].knots);
    assert_eq!(compat[0].cv.len(), compat[2].cv.len());
    for t in linspace(0.0, 1.0, 11) {
        assert_vec_close(curve_point(&compat[1], t), curve_point(&half_arc, t * PI), 1e-9);
    }
}

#[test]
fn global_interpolation_and_measure() {
    let pts = [
        [0.0, 0.0, 0.0],
        [2.0, 3.0, 1.0],
        [5.0, 1.0, 0.0],
        [7.0, 4.0, -1.0],
        [9.0, 0.0, 0.0],
    ];
    for style in [ParamStyle::Uniform, ParamStyle::Chord, ParamStyle::Centripetal] {
        let sections: Vec<Vec<Vec3>> = pts.iter().map(|&p| vec![p]).collect();
        let params = section_params(&sections, style).unwrap();
        let u_vec = averaged_knots(&params, 3);
        let cv = interpolate_points(&pts, 3, &params, &u_vec).unwrap();
        let c = bspline(&cv, 3, Some(u_vec));
        for (i, &t) in params.iter().enumerate() {
            assert_vec_close(curve_point(&c, t), pts[i], 1e-9);
        }
    }

    for knot_style in [0u8, 1, 2] {
        let c = interp_curve(&pts, 3, knot_style).unwrap();
        for &p in &pts {
            let tc = curve_closest_param(&c, p);
            assert!(distance(curve_point(&c, tc), p) < 1e-8);
        }
    }

    // fit_polyline_cubic on dense circle polyline
    let dense: Vec<Vec3> = (0..=400)
        .map(|i| {
            let ang = (i as f64 / 400.0) * PI;
            [2.0 * ang.cos(), 2.0 * ang.sin(), 0.0]
        })
        .collect();
    let fitted = fit_polyline_cubic(&dense).unwrap();
    assert!((curve_length(&fitted) - 2.0 * PI).abs() < 1e-4);

    // Closest point, param_at_length, divide_by_count, divide_by_length
    let c = make_circle([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    assert!((curve_closest_param(&c, [0.0, 5.0, 0.0]) - PI / 2.0).abs() < 1e-8);

    let w = wavy();
    let total = curve_length(&w);
    let ts = divide_by_count(&w, 6).unwrap();
    assert_eq!(ts.len(), 7);
    for pair in ts.windows(2) {
        assert!((curve_length_sub(&w, pair[0], pair[1]) - total / 6.0).abs() < 1e-6);
    }

    let step = 2.0;
    let by_len = divide_by_length(&w, step).unwrap();
    assert!(by_len.len() >= 3);
    for pair in by_len.windows(2) {
        assert!((curve_length_sub(&w, pair[0], pair[1]) - step).abs() < 1e-6);
    }

    let t_half = param_at_length(&w, total * 0.5);
    assert!((curve_length_sub(&w, curve_domain(&w)[0], t_half) - total * 0.5).abs() < 1e-8);

    // Basic constructors
    let poly = polyline_curve(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]]).unwrap();
    assert_eq!(curve_domain(&poly), [0.0, 2.0]);
    let cp = control_point_curve(&[[0.0; 3], [1.0, 1.0, 0.0], [2.0, 0.0, 0.0]], 3).unwrap();
    assert_eq!(cp.degree, 2);
    let nc = nurbs_curve_from_points(
        &[[0.0; 3], [1.0, 1.0, 0.0], [2.0, 1.0, 0.0], [3.0, 0.0, 0.0]],
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        3,
        Some(&[1.0, 2.0, 2.0, 1.0]),
    )
    .unwrap();
    assert_eq!(nc.degree, 3);
}
