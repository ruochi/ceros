use crate::basis::{basis_funs, binomial, ders_basis_funs, find_span};
use crate::vec::{cross, from_homogeneous, length, normalize, Vec3, Vec4};

/// Raw NURBS surface data. `cv[i][j]` is row `i` (u direction) and column `j` (v direction).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceData {
    pub degree_u: usize,
    pub degree_v: usize,
    pub knots_u: Vec<f64>,
    pub knots_v: Vec<f64>,
    pub cv: Vec<Vec<Vec4>>,
}

/// A3.5 / A4.3 — point on the rational surface at `(u, v)`.
pub fn surface_point(s: &SurfaceData, u: f64, v: f64) -> Vec3 {
    let n = s.cv.len() - 1;
    let m = s.cv[0].len() - 1;
    let p = s.degree_u;
    let q = s.degree_v;
    let uspan = find_span(n, p, u, &s.knots_u);
    let vspan = find_span(m, q, v, &s.knots_v);
    let nu = basis_funs(uspan, u, p, &s.knots_u);
    let nv = basis_funs(vspan, v, q, &s.knots_v);
    let mut h = [0.0; 4];
    for l in 0..=q {
        let mut t = [0.0; 4];
        for k in 0..=p {
            let pt = s.cv[uspan - p + k][vspan - q + l];
            let b = nu[k];
            t[0] += b * pt[0];
            t[1] += b * pt[1];
            t[2] += b * pt[2];
            t[3] += b * pt[3];
        }
        let bv = nv[l];
        h[0] += bv * t[0];
        h[1] += bv * t[1];
        h[2] += bv * t[2];
        h[3] += bv * t[3];
    }
    from_homogeneous(h)
}

fn homogeneous_derivs(s: &SurfaceData, u: f64, v: f64, d: usize) -> Vec<Vec<Vec4>> {
    let n = s.cv.len() - 1;
    let m = s.cv[0].len() - 1;
    let p = s.degree_u;
    let q = s.degree_v;
    let du = d.min(p);
    let dv = d.min(q);
    let mut skl = vec![vec![[0.0; 4]; d + 1]; d + 1];
    let uspan = find_span(n, p, u, &s.knots_u);
    let vspan = find_span(m, q, v, &s.knots_v);
    let nu = ders_basis_funs(uspan, u, p, du, &s.knots_u);
    let nv = ders_basis_funs(vspan, v, q, dv, &s.knots_v);
    for k in 0..=du {
        let mut temp = vec![[0.0; 4]; q + 1];
        for l in 0..=q {
            for r in 0..=p {
                let pt = s.cv[uspan - p + r][vspan - q + l];
                let b = nu[k][r];
                temp[l][0] += b * pt[0];
                temp[l][1] += b * pt[1];
                temp[l][2] += b * pt[2];
                temp[l][3] += b * pt[3];
            }
        }
        let dd = (d - k).min(dv);
        for l in 0..=dd {
            for r in 0..=q {
                let b = nv[l][r];
                skl[k][l][0] += b * temp[r][0];
                skl[k][l][1] += b * temp[r][1];
                skl[k][l][2] += b * temp[r][2];
                skl[k][l][3] += b * temp[r][3];
            }
        }
    }
    skl
}

/// A4.4 — rational surface derivatives `skl[k][l]` for `k + l <= d` (`skl[0][0]` is point).
pub fn surface_derivs(s: &SurfaceData, u: f64, v: f64, d: usize) -> Vec<Vec<Vec3>> {
    let aw = homogeneous_derivs(s, u, v, d);
    let mut skl = vec![vec![[0.0; 3]; d + 1]; d + 1];
    let w0 = aw[0][0][3];
    for k in 0..=d {
        for l in 0..=(d - k) {
            let mut v3 = [aw[k][l][0], aw[k][l][1], aw[k][l][2]];
            for j in 1..=l {
                let b = binomial(l, j) * aw[0][j][3];
                let prev = skl[k][l - j];
                v3[0] -= b * prev[0];
                v3[1] -= b * prev[1];
                v3[2] -= b * prev[2];
            }
            for i in 1..=k {
                let b = binomial(k, i) * aw[i][0][3];
                let prev = skl[k - i][l];
                v3[0] -= b * prev[0];
                v3[1] -= b * prev[1];
                v3[2] -= b * prev[2];
                let mut v2 = [0.0; 3];
                for j in 1..=l {
                    let b2 = binomial(l, j) * aw[i][j][3];
                    let s2 = skl[k - i][l - j];
                    v2[0] += b2 * s2[0];
                    v2[1] += b2 * s2[1];
                    v2[2] += b2 * s2[2];
                }
                let bk = binomial(k, i);
                v3[0] -= bk * v2[0];
                v3[1] -= bk * v2[1];
                v3[2] -= bk * v2[2];
            }
            skl[k][l] = [v3[0] / w0, v3[1] / w0, v3[2] / w0];
        }
    }
    skl
}

/// Raw unit normal `Su × Sv` at `(u, v)`; `[0, 0, 0]` when degenerate (e.g. at a pole where one partial vanishes to floating-point noise).
pub fn surface_normal_raw(s: &SurfaceData, u: f64, v: f64) -> Vec3 {
    let d = surface_derivs(s, u, v, 1);
    let su = d[1][0];
    let sv = d[0][1];
    let c = cross(su, sv);
    let scale_ref = (length(su) + length(sv)).max(1e-12);
    if length(c) <= 1e-10 * scale_ref * scale_ref {
        return [0.0, 0.0, 0.0];
    }
    normalize(c)
}

#[inline]
pub fn surface_domain_u(s: &SurfaceData) -> [f64; 2] {
    [s.knots_u[s.degree_u], s.knots_u[s.cv.len()]]
}

#[inline]
pub fn surface_domain_v(s: &SurfaceData) -> [f64; 2] {
    [s.knots_v[s.degree_v], s.knots_v[s.cv[0].len()]]
}
