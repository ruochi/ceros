//! B-spline basis functions following *The NURBS Book* (Piegl & Tiller), Chapter 2.

/// A2.1 — index of the knot span containing `u`, clamped to `[p, n]`.
pub fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    if u >= knots[n + 1] {
        return n;
    }
    if u <= knots[p] {
        return p;
    }
    let mut low = p;
    let mut high = n + 1;
    let mut mid = (low + high) >> 1;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) >> 1;
    }
    mid
}

/// A2.2 — the `p + 1` non-zero basis functions `N[i-p..=i]` at `u`.
pub fn basis_funs(i: usize, u: f64, p: usize, knots: &[f64]) -> Vec<f64> {
    let mut n_vals = vec![0.0; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    n_vals[0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[i + 1 - j];
        right[j] = knots[i + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = n_vals[r] / (right[r + 1] + left[j - r]);
            n_vals[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n_vals[j] = saved;
    }
    n_vals
}

/// A2.3 — basis functions and derivatives up to order `nd`: `ders[k][j] = N^(k)_{i-p+j}(u)`.
pub fn ders_basis_funs(i: usize, u: f64, p: usize, nd: usize, knots: &[f64]) -> Vec<Vec<f64>> {
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[i + 1 - j];
        right[j] = knots[i + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = vec![vec![0.0; p + 1]; nd + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = [vec![0.0; p + 1], vec![0.0; p + 1]];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=nd {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p as isize - k as isize;
            if r >= k {
                let rk_u = rk as usize;
                let pk_u = pk as usize;
                a[s2][0] = a[s1][0] / ndu[pk_u + 1][rk_u];
                d = a[s2][0] * ndu[rk_u][pk_u];
            }
            let j1 = if rk >= -1 { 1usize } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk { k - 1 } else { p - r };
            if j1 <= j2 {
                for j in j1..=j2 {
                    let rkj = (rk + j as isize) as usize;
                    let pk_u = pk as usize;
                    a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk_u + 1][rkj];
                    d += a[s2][j] * ndu[rkj][pk_u];
                }
            }
            if (r as isize) <= pk {
                let pk_u = pk as usize;
                a[s2][k] = -a[s1][k - 1] / ndu[pk_u + 1][r];
                d += a[s2][k] * ndu[r][pk_u];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut r_mult = p as isize;
    for k in 1..=nd {
        for j in 0..=p {
            ders[k][j] *= r_mult as f64;
        }
        r_mult *= p as isize - k as isize;
    }
    ders
}

/// Binomial coefficient `C(n, k)` as `f64`.
pub fn binomial(n: usize, k: usize) -> f64 {
    if k > n {
        return 0.0;
    }
    let k = k.min(n - k);
    let mut c = 1.0;
    for i in 0..k {
        c = c * (n - i) as f64 / (i + 1) as f64;
    }
    c
}
