use ceros_core::basis::{basis_funs, binomial, ders_basis_funs, find_span};
use ceros_core::knots::{normalize_knot_input, rhino_knots, validate_knots};
use ceros_core::xform::{apply_to_point, det3, mirror, multiply, rotation, scaling, translation};

fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| a + ((b - a) * i as f64) / (n - 1) as f64)
        .collect()
}

// The NURBS Book, Ex. 2.3: U = {0,0,0,1,2,3,4,4,5,5,5}, p = 2
const U: [f64; 11] = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0];
const P: usize = 2;
const N: usize = 11 - P - 2; // 7

#[test]
fn find_span_matches_nurbs_book_and_clamps_ends() {
    assert_eq!(find_span(N, P, 2.5, &U), 4);
    assert_eq!(find_span(N, P, 0.0, &U), 2);
    assert_eq!(find_span(N, P, 5.0, &U), N);
    assert_eq!(find_span(N, P, 4.0, &U), 7);
}

#[test]
fn basis_funs_at_two_point_five() {
    let n_vals = basis_funs(4, 2.5, P, &U);
    assert!((n_vals[0] - 0.125).abs() < 1e-14);
    assert!((n_vals[1] - 0.75).abs() < 1e-14);
    assert!((n_vals[2] - 0.125).abs() < 1e-14);
}

#[test]
fn partition_of_unity_across_domain() {
    for u in linspace(0.0, 5.0, 41) {
        let span = find_span(N, P, u, &U);
        let n_vals = basis_funs(span, u, P, &U);
        let sum: f64 = n_vals.iter().sum();
        assert!((sum - 1.0).abs() < 1e-13);
        for &x in &n_vals {
            assert!(x >= -1e-15);
        }
    }
}

#[test]
fn ders_basis_funs_matches_finite_differences() {
    let h = 1e-6;
    for u in [0.3, 1.7, 2.5, 3.2, 4.6] {
        let span = find_span(N, P, u, &U);
        let d = ders_basis_funs(span, u, P, 2, &U);
        let n_vals = basis_funs(span, u, P, &U);
        for j in 0..=P {
            assert!((d[0][j] - n_vals[j]).abs() < 1e-13);
        }
        let d1_sum: f64 = d[1].iter().sum();
        assert!(d1_sum.abs() < 1e-10);
        let np = basis_funs(span, u + h, P, &U);
        let nm = basis_funs(span, u - h, P, &U);
        for j in 0..=P {
            let fd = (np[j] - nm[j]) / (2.0 * h);
            assert!((d[1][j] - fd).abs() < 1e-6);
        }
    }
}

#[test]
fn binomial_coefficients() {
    assert_eq!(binomial(5, 2), 10.0);
    assert_eq!(binomial(6, 0), 1.0);
    assert_eq!(binomial(6, 7), 0.0);
}

#[test]
fn knot_validation_and_rhino_style_normalization() {
    let full = normalize_knot_input(&[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], 3, 4, "knots").unwrap();
    assert_eq!(full, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    assert_eq!(rhino_knots(&full), vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);

    let err = normalize_knot_input(&[0.0, 1.0], 3, 4, "knots").unwrap_err();
    assert_eq!(err.code, "BAD_KNOT_COUNT");
    assert!(err.message.contains("expected 6 knots (Rhino style) or 8"));

    let dec_err = validate_knots(&[0.0, 0.0, 2.0, 1.0, 3.0, 3.0], 2, 3, "knots").unwrap_err();
    assert_eq!(dec_err.code, "BAD_KNOT");
    assert!(dec_err.message.contains("non-decreasing"));
}

#[test]
fn transforms_compose_correctly() {
    let t = translation([1.0, 2.0, 3.0]);
    let r = rotation(std::f64::consts::FRAC_PI_2, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0]);
    let s = scaling([2.0, 2.0, 2.0], [0.0, 0.0, 0.0]);
    let m = mirror([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    assert!(det3(&m) < 0.0);
    assert!(det3(&r) > 0.0);
    let tr = multiply(&s, &multiply(&r, &t));
    let p = apply_to_point(&tr, [1.0, 0.0, 0.0]);
    // [1,0,0] + [1,2,3] = [2,2,3] -> rot90Z -> [-2,2,3] -> scale2 -> [-4,4,6]
    assert!((p[0] - (-4.0)).abs() < 1e-12);
    assert!((p[1] - 4.0).abs() < 1e-12);
    assert!((p[2] - 6.0).abs() < 1e-12);
}
