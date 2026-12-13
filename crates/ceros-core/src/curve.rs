use crate::basis::{basis_funs, binomial, ders_basis_funs, find_span};
use crate::vec::{from_homogeneous, Vec3, Vec4};

/// Raw NURBS curve data. Control points are homogeneous `[w*x, w*y, w*z, w]`.
#[derive(Debug, Clone, PartialEq)]
pub struct CurveData {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub cv: Vec<Vec4>,
}

/// A3.1 / A4.1 — point on the rational NURBS curve at `u`.
pub fn curve_point(c: &CurveData, u: f64) -> Vec3 {
    let n = c.cv.len() - 1;
    let p = c.degree;
    let span = find_span(n, p, u, &c.knots);
    let n_vals = basis_funs(span, u, p, &c.knots);
    let mut h = [0.0; 4];
    for j in 0..=p {
        let pt = c.cv[span - p + j];
        let b = n_vals[j];
        h[0] += b * pt[0];
        h[1] += b * pt[1];
        h[2] += b * pt[2];
        h[3] += b * pt[3];
    }
    from_homogeneous(h)
}

fn homogeneous_derivs(c: &CurveData, u: f64, d: usize) -> Vec<Vec4> {
    let n = c.cv.len() - 1;
    let p = c.degree;
    let du = d.min(p);
    let mut ck = vec![[0.0; 4]; d + 1];
    let span = find_span(n, p, u, &c.knots);
    let nders = ders_basis_funs(span, u, p, du, &c.knots);
    for k in 0..=du {
        for j in 0..=p {
            let pt = c.cv[span - p + j];
            let b = nders[k][j];
            ck[k][0] += b * pt[0];
            ck[k][1] += b * pt[1];
            ck[k][2] += b * pt[2];
            ck[k][3] += b * pt[3];
        }
    }
    ck
}

/// A4.2 — derivatives of the rational curve: `result[k]` is the k-th derivative (`result[0]` is point).
pub fn curve_derivs(c: &CurveData, u: f64, d: usize) -> Vec<Vec3> {
    let aw = homogeneous_derivs(c, u, d);
    let mut ck: Vec<Vec3> = Vec::with_capacity(d + 1);
    let w0 = aw[0][3];
    for k in 0..=d {
        let mut v = [aw[k][0], aw[k][1], aw[k][2]];
        for i in 1..=k {
            let b = binomial(k, i) * aw[i][3];
            let prev = ck[k - i];
            v[0] -= b * prev[0];
            v[1] -= b * prev[1];
            v[2] -= b * prev[2];
        }
        ck.push([v[0] / w0, v[1] / w0, v[2] / w0]);
    }
    ck
}

#[inline]
pub fn curve_domain(c: &CurveData) -> [f64; 2] {
    [c.knots[c.degree], c.knots[c.cv.len()]]
}
