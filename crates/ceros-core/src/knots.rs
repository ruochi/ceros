use crate::errors::{fail, fail_hint, NurbsResult};

pub const KNOT_TOL: f64 = 1e-10;

pub fn clamped_uniform_knots(count: usize, degree: usize, t0: f64, t1: Option<f64>) -> Vec<f64> {
    let spans = count.saturating_sub(degree).max(1);
    let end = t1.unwrap_or(t0 + spans as f64);
    let mut knots = Vec::with_capacity(count + degree + 1);
    for _ in 0..=degree {
        knots.push(t0);
    }
    for i in 1..spans {
        knots.push(t0 + ((end - t0) * i as f64) / spans as f64);
    }
    for _ in 0..=degree {
        knots.push(end);
    }
    knots
}

pub fn clamped_knots_from_interior(interior: &[f64], degree: usize, t0: f64, t1: f64) -> Vec<f64> {
    let mut out = Vec::with_capacity(interior.len() + 2 * (degree + 1));
    out.resize(degree + 1, t0);
    out.extend_from_slice(interior);
    out.resize(out.len() + degree + 1, t1);
    out
}

pub fn multiplicity(u_vec: &[f64], u: f64) -> usize {
    u_vec.iter().filter(|&&k| (k - u).abs() <= KNOT_TOL).count()
}

pub fn is_clamped(u_vec: &[f64], degree: usize) -> bool {
    if u_vec.len() < 2 * (degree + 1) {
        return false;
    }
    let last = u_vec.len() - 1;
    for i in 1..=degree {
        if (u_vec[i] - u_vec[0]).abs() > KNOT_TOL {
            return false;
        }
        if (u_vec[last - i] - u_vec[last]).abs() > KNOT_TOL {
            return false;
        }
    }
    true
}

pub fn distinct_knots(u_vec: &[f64]) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::new();
    for &k in u_vec {
        if out.last().map_or(true, |&prev| k - prev > KNOT_TOL) {
            out.push(k);
        }
    }
    out
}

pub fn knot_spans(u_vec: &[f64], degree: usize) -> Vec<[f64; 2]> {
    let lo = u_vec[degree];
    let hi = u_vec[u_vec.len() - degree - 1];
    let values: Vec<f64> = distinct_knots(u_vec)
        .into_iter()
        .filter(|&k| k >= lo - KNOT_TOL && k <= hi + KNOT_TOL)
        .collect();
    values.windows(2).map(|w| [w[0], w[1]]).collect()
}

pub fn reparam_knots(u_vec: &[f64], a: f64, b: f64) -> Vec<f64> {
    let u0 = u_vec[0];
    let u1 = u_vec[u_vec.len() - 1];
    let s = (b - a) / (u1 - u0);
    let last = u_vec.len() - 1;
    u_vec
        .iter()
        .enumerate()
        .map(|(i, &k)| {
            if i == 0 {
                a
            } else if i == last {
                b
            } else {
                a + (k - u0) * s
            }
        })
        .collect()
}

pub fn merge_knot_vectors(vectors: &[Vec<f64>]) -> Vec<f64> {
    let mut flat: Vec<f64> = vectors.iter().flat_map(|v| v.iter().copied()).collect();
    flat.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    let values = distinct_knots(&flat);
    let mut out = Vec::new();
    for v in values {
        let m = vectors.iter().map(|u| multiplicity(u, v)).max().unwrap_or(0);
        for _ in 0..m {
            out.push(v);
        }
    }
    out
}

pub fn missing_knots(source: &[f64], target: &[f64]) -> Vec<f64> {
    let mut out = Vec::new();
    for v in distinct_knots(target) {
        let ms = multiplicity(source, v);
        let mt = multiplicity(target, v);
        if mt > ms {
            for _ in 0..(mt - ms) {
                out.push(v);
            }
        }
    }
    out
}

/// Rhino / openNURBS knot list (omits the two superfluous end knots).
pub fn rhino_knots(u_vec: &[f64]) -> Vec<f64> {
    if u_vec.len() <= 2 {
        return Vec::new();
    }
    u_vec[1..u_vec.len() - 1].to_vec()
}

/// Restore full NURBS Book knot vector from Rhino knot list.
pub fn full_knots(rhino: &[f64]) -> Vec<f64> {
    if rhino.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(rhino.len() + 2);
    out.push(rhino[0]);
    out.extend_from_slice(rhino);
    out.push(rhino[rhino.len() - 1]);
    out
}

pub fn normalize_knot_input(knots: &[f64], degree: usize, count: usize, what: &str) -> NurbsResult<Vec<f64>> {
    if knots.len() == count + degree + 1 {
        return Ok(knots.to_vec());
    }
    if knots.len() + 1 == count + degree && !knots.is_empty() {
        return Ok(full_knots(knots));
    }
    fail_hint(
        "BAD_KNOT_COUNT",
        format!(
            "{what}: expected {} knots (Rhino style) or {} (full style) for {count} control points of degree {degree}, got {}.",
            (count + degree).saturating_sub(1),
            count + degree + 1,
            knots.len()
        ),
        "Knot count must be points + degree - 1 (Rhino) or points + degree + 1 (NURBS Book).",
    )
}

pub fn validate_knots(u_vec: &[f64], degree: usize, count: usize, what: &str) -> NurbsResult<()> {
    if u_vec.len() != count + degree + 1 {
        return fail(
            "BAD_KNOT_COUNT",
            format!("{what}: expected {} knots, got {}.", count + degree + 1, u_vec.len()),
        );
    }
    for (i, &k) in u_vec.iter().enumerate() {
        if !k.is_finite() {
            return fail("BAD_KNOT", format!("{what}[{i}] is not a finite number."));
        }
        if i > 0 && k < u_vec[i - 1] {
            return fail(
                "BAD_KNOT",
                format!("{what} must be non-decreasing; {what}[{i}] = {k} < {}.", u_vec[i - 1]),
            );
        }
    }
    let lo = u_vec[degree];
    let hi = u_vec[count];
    if !(hi - lo > KNOT_TOL) {
        return fail_hint(
            "BAD_KNOT",
            format!("{what}: the domain [{lo}, {hi}] is empty."),
            "Interior knots must span a non-zero range.",
        );
    }
    for v in distinct_knots(u_vec) {
        if v > lo + KNOT_TOL && v < hi - KNOT_TOL {
            let m = multiplicity(u_vec, v);
            if m > degree {
                return fail(
                    "BAD_KNOT",
                    format!(
                        "{what}: interior knot {v} has multiplicity {m}, the maximum for degree {degree} is {degree}."
                    ),
                );
            }
        }
    }
    Ok(())
}
