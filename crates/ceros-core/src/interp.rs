//! Global NURBS curve & section interpolation (Piegl & Tiller, Chapter 9).

use crate::basis::{basis_funs, find_span};
use crate::curve::CurveData;
use crate::errors::{fail, fail_hint, NurbsResult};
use crate::vec::{distance, to_homogeneous, Vec3};

/// Parameterization style for interpolation points (Rhino knot styles `0`, `1`, `2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamStyle {
    /// Knot style `0`: uniform spacing.
    Uniform,
    /// Knot style `1`: chord-length spacing.
    Chord,
    /// Knot style `2`: square-root chord-length (centripetal) spacing.
    Centripetal,
}

impl ParamStyle {
    pub fn from_knot_style(knot_style: u8) -> NurbsResult<Self> {
        match knot_style {
            0 => Ok(Self::Uniform),
            1 => Ok(Self::Chord),
            2 => Ok(Self::Centripetal),
            _ => fail_hint(
                "UNSUPPORTED",
                format!("interp_curve: knotStyle {knot_style} is not supported."),
                "Use 0 (uniform), 1 (chord), or 2 (centripetal).",
            ),
        }
    }
}

/// Parameters in `[0, 1]` for a sequence of sections. Each section is a slice of 3D points
/// (a single point for curve interpolation, or a row of control points for loft);
/// distances between consecutive sections are averaged over their points.
pub fn section_params(sections: &[Vec<Vec3>], style: ParamStyle) -> NurbsResult<Vec<f64>> {
    let n = sections.len();
    if style == ParamStyle::Uniform || n < 2 {
        return Ok((0..n)
            .map(|i| if n < 2 { 0.0 } else { i as f64 / (n - 1) as f64 })
            .collect());
    }
    let mut steps = Vec::with_capacity(n - 1);
    for k in 1..n {
        let a = &sections[k - 1];
        let b = &sections[k];
        let mut d = 0.0;
        for i in 0..a.len() {
            d += distance(a[i], b[i]);
        }
        d /= a.len() as f64;
        if d < 1e-12 {
            return fail_hint(
                "COINCIDENT_POINTS",
                format!("Sections {} and {k} are at the same location.", k - 1),
                "Remove duplicate points or curves before interpolating / lofting.",
            );
        }
        steps.push(if style == ParamStyle::Centripetal {
            d.sqrt()
        } else {
            d
        });
    }
    let total: f64 = steps.iter().sum();
    let mut params = Vec::with_capacity(n);
    params.push(0.0);
    let mut acc = 0.0;
    for s in steps {
        acc += s;
        params.push(acc / total);
    }
    params[n - 1] = 1.0;
    Ok(params)
}

/// Eq. (9.8) — knot vector by averaging interior parameters on `[0, 1]`.
pub fn averaged_knots(params: &[f64], degree: usize) -> Vec<f64> {
    let n = params.len() - 1;
    let mut u_vec = vec![0.0; degree + 1];
    if n > degree {
        for j in 1..=(n - degree) {
            let s: f64 = params[j..j + degree].iter().sum();
            u_vec.push(s / degree as f64);
        }
    }
    u_vec.resize(u_vec.len() + degree + 1, 1.0);
    u_vec
}

/// Solve `A X = B` (`A` square `n × n`, `B` `n × m` with arbitrary column count)
/// by Gaussian elimination with partial pivoting.
pub fn solve_linear_system(a: &[Vec<f64>], b: &[Vec<f64>]) -> NurbsResult<Vec<Vec<f64>>> {
    let n = a.len();
    if n == 0 {
        return Ok(Vec::new());
    }
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let mut x: Vec<Vec<f64>> = b.to_vec();
    let cols = x[0].len();

    for col in 0..n {
        let mut piv = col;
        for r in (col + 1)..n {
            if m[r][col].abs() > m[piv][col].abs() {
                piv = r;
            }
        }
        if m[piv][col].abs() < 1e-14 {
            return fail("SINGULAR", "Interpolation system is singular.");
        }
        m.swap(col, piv);
        x.swap(col, piv);

        let diag = m[col][col];
        for r in (col + 1)..n {
            let f = m[r][col] / diag;
            if f == 0.0 {
                continue;
            }
            for c in col..n {
                m[r][c] -= f * m[col][c];
            }
            for c in 0..cols {
                x[r][c] -= f * x[col][c];
            }
        }
    }

    for r in (0..n).rev() {
        let diag = m[r][r];
        for c in 0..cols {
            let mut s = x[r][c];
            for k in (r + 1)..n {
                s -= m[r][k] * x[k][c];
            }
            x[r][c] = s / diag;
        }
    }
    Ok(x)
}

/// A9.1 — global interpolation. `points` may have any dimension (`3` for 3D curves,
/// `4` for homogeneous coordinates, or `4 * width` for flattened loft rows).
pub fn interpolate(
    points: &[Vec<f64>],
    degree: usize,
    params: &[f64],
    knots: &[f64],
) -> NurbsResult<Vec<Vec<f64>>> {
    if points.is_empty() {
        return Ok(Vec::new());
    }
    let n = points.len() - 1;
    let mut a = vec![vec![0.0; n + 1]; n + 1];
    for k in 0..=n {
        let span = find_span(n, degree, params[k], knots);
        let n_vals = basis_funs(span, params[k], degree, knots);
        for j in 0..=degree {
            a[k][span - degree + j] = n_vals[j];
        }
    }
    solve_linear_system(&a, points)
}

/// Convenience wrapper for 3D point global interpolation given explicit `params` and `knots`.
pub fn interpolate_points(
    points: &[Vec3],
    degree: usize,
    params: &[f64],
    knots: &[f64],
) -> NurbsResult<Vec<Vec3>> {
    let rows: Vec<Vec<f64>> = points.iter().map(|p| vec![p[0], p[1], p[2]]).collect();
    let solved = interpolate(&rows, degree, params, knots)?;
    Ok(solved.into_iter().map(|r| [r[0], r[1], r[2]]).collect())
}

/// Global NURBS curve interpolation through `points`.
/// `knot_style`: `0` uniform, `1` chord-length, `2` centripetal (sqrt chord-length).
/// Domain follows Rhino convention: `[0, n - 1]` for uniform, or total (sqrt) chord length otherwise.
pub fn interp_curve(points: &[Vec3], degree: usize, knot_style: u8) -> NurbsResult<CurveData> {
    let style = ParamStyle::from_knot_style(knot_style)?;
    interp_curve_styled(points, degree, style)
}

/// Global NURBS curve interpolation through `points` using [`ParamStyle`].
pub fn interp_curve_styled(points: &[Vec3], degree: usize, style: ParamStyle) -> NurbsResult<CurveData> {
    if points.len() < 2 {
        return fail(
            "TOO_FEW_POINTS",
            format!("interp_curve: expected at least 2 points, got {}.", points.len()),
        );
    }
    let p = degree.max(1).min(points.len() - 1);
    let sections: Vec<Vec<Vec3>> = points.iter().map(|&q| vec![q]).collect();
    let params = section_params(&sections, style)?;
    let knots = averaged_knots(&params, p);
    let cv_pts = interpolate_points(points, p, &params, &knots)?;

    let mut span = (points.len() - 1) as f64;
    if style != ParamStyle::Uniform {
        span = 0.0;
        for i in 1..points.len() {
            let d = distance(points[i - 1], points[i]);
            span += if style == ParamStyle::Chord { d } else { d.sqrt() };
        }
    }

    Ok(CurveData {
        degree: p,
        knots: knots.into_iter().map(|k| k * span).collect(),
        cv: cv_pts.into_iter().map(|pt| to_homogeneous(pt, 1.0)).collect(),
    })
}

/// Fit a smooth cubic (or linear for 2 points) NURBS curve through a dense 3D polyline
/// (such as a surface-surface intersection branch). Subsamples to at most 300 points and
/// removes near-duplicate consecutive vertices so chord-length parameterization stays nonsingular.
pub fn fit_polyline_cubic(points: &[Vec3]) -> NurbsResult<CurveData> {
    if points.len() < 2 {
        return fail("TOO_FEW_POINTS", "fit_polyline_cubic: need at least 2 points.");
    }
    // Deduplicate consecutive points closer than 1e-11 while preserving exact start and end.
    let mut dedup: Vec<Vec3> = Vec::with_capacity(points.len());
    dedup.push(points[0]);
    for &pt in &points[1..points.len() - 1] {
        if distance(*dedup.last().unwrap(), pt) >= 1e-11 {
            dedup.push(pt);
        }
    }
    let last = *points.last().unwrap();
    if distance(*dedup.last().unwrap(), last) >= 1e-11 {
        dedup.push(last);
    } else if dedup.len() >= 2 {
        let len = dedup.len();
        dedup[len - 1] = last;
    } else {
        // Whole polyline collapsed to a single point; return tiny degenerate line or error.
        return fail("COINCIDENT_POINTS", "fit_polyline_cubic: all points coincide.");
    }

    let pts: Vec<Vec3> = if dedup.len() > 300 {
        let step = (dedup.len() - 1) as f64 / 299.0;
        (0..300)
            .map(|i| dedup[(i as f64 * step).round() as usize])
            .collect()
    } else {
        dedup
    };

    if pts.len() == 2 {
        return Ok(CurveData {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            cv: vec![to_homogeneous(pts[0], 1.0), to_homogeneous(pts[1], 1.0)],
        });
    }

    let p = 3.min(pts.len() - 1);
    let sections: Vec<Vec<Vec3>> = pts.iter().map(|&q| vec![q]).collect();
    let params = section_params(&sections, ParamStyle::Chord)?;
    let knots = averaged_knots(&params, p);
    let mut span = 0.0;
    for i in 1..pts.len() {
        span += distance(pts[i], pts[i - 1]);
    }
    let cv_pts = interpolate_points(&pts, p, &params, &knots)?;
    Ok(CurveData {
        degree: p,
        knots: knots.into_iter().map(|k| k * span).collect(),
        cv: cv_pts.into_iter().map(|pt| to_homogeneous(pt, 1.0)).collect(),
    })
}
