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

/// Exact analytical Mean curvature `H = (k1 + k2) / 2` and Gaussian curvature `K = k1 * k2`
/// at `(u, v)` using the First & Second Fundamental Forms `(E, F, G)` and `(L, M, N)`.
/// `sign` (`+1.0` or `-1.0`) accounts for outward face orientation in a B-Rep solid.
pub fn surface_curvatures(s: &SurfaceData, u: f64, v: f64, sign: f64) -> [f32; 2] {
    let d = surface_derivs(s, u, v, 2);
    let su = d[1][0];
    let sv = d[0][1];
    let suu = d[2][0];
    let suv = d[1][1];
    let svv = d[0][2];

    let c = cross(su, sv);
    let c_len = length(c);
    let scale_ref = (length(su) + length(sv)).max(1e-12);
    if c_len <= 1e-10 * scale_ref * scale_ref {
        return [0.0, 0.0];
    }
    let sg = if sign < 0.0 { -1.0 } else { 1.0 };
    let n = [sg * c[0] / c_len, sg * c[1] / c_len, sg * c[2] / c_len];

    let e_ff = su[0] * su[0] + su[1] * su[1] + su[2] * su[2];
    let f_ff = su[0] * sv[0] + su[1] * sv[1] + su[2] * sv[2];
    let g_ff = sv[0] * sv[0] + sv[1] * sv[1] + sv[2] * sv[2];
    let denom = e_ff * g_ff - f_ff * f_ff;
    if denom <= 1e-16 {
        return [0.0, 0.0];
    }

    let l_sf = suu[0] * n[0] + suu[1] * n[1] + suu[2] * n[2];
    let m_sf = suv[0] * n[0] + suv[1] * n[1] + suv[2] * n[2];
    let n_sf = svv[0] * n[0] + svv[1] * n[1] + svv[2] * n[2];

    let gauss_k = (l_sf * n_sf - m_sf * m_sf) / denom;
    let mean_h = (e_ff * n_sf - 2.0 * f_ff * m_sf + g_ff * l_sf) / (2.0 * denom);
    let h32 = if mean_h.is_finite() { mean_h as f32 } else { 0.0 };
    let k32 = if gauss_k.is_finite() { gauss_k as f32 } else { 0.0 };
    [h32, k32]
}

#[inline]
pub fn surface_domain_u(s: &SurfaceData) -> [f64; 2] {
    [s.knots_u[s.degree_u], s.knots_u[s.cv.len()]]
}

#[inline]
pub fn surface_domain_v(s: &SurfaceData) -> [f64; 2] {
    [s.knots_v[s.degree_v], s.knots_v[s.cv[0].len()]]
}
