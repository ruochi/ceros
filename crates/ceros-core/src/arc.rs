//! Exact rational quadratic NURBS circular arcs, full circles, and ellipses (Piegl & Tiller A7.1).

use std::f64::consts::PI;

use crate::curve::CurveData;
use crate::errors::{fail, NurbsResult};
use crate::vec::{add, cross, distance, dot, normalize, scale, sub, to_homogeneous, Vec3, Vec4};

/// A7.1 — exact rational quadratic arc (or elliptical arc) in the plane spanned by
/// `x_axis` and `y_axis` around `center`. Angles in radians; `sweep` in `(0, 2π]`.
/// Knot domain is `[0, sweep]`, matching Rhino arcs and circles.
pub fn make_arc(
    center: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
    rx: f64,
    ry: f64,
    start: f64,
    sweep: f64,
) -> CurveData {
    let eps = 1e-9;
    let narcs: usize = if sweep <= PI / 2.0 + eps {
        1
    } else if sweep <= PI + eps {
        2
    } else if sweep <= (3.0 * PI) / 2.0 + eps {
        3
    } else {
        4
    };
    let dtheta = sweep / narcs as f64;
    let w1 = (dtheta / 2.0).cos();

    let at = |angle: f64, r: f64| -> Vec3 {
        let (s, c) = angle.sin_cos();
        let cx = c * rx * r;
        let cy = s * ry * r;
        [
            center[0] + x_axis[0] * cx + y_axis[0] * cy,
            center[1] + x_axis[1] * cx + y_axis[1] * cy,
            center[2] + x_axis[2] * cx + y_axis[2] * cy,
        ]
    };

    // Middle control point of each segment is the tangent intersection: radius 1 / cos(dtheta / 2).
    let mut cv: Vec<Vec4> = Vec::with_capacity(2 * narcs + 1);
    cv.push(to_homogeneous(at(start, 1.0), 1.0));
    for i in 0..narcs {
        let a0 = start + (i as f64) * dtheta;
        cv.push(to_homogeneous(at(a0 + dtheta / 2.0, 1.0 / w1), w1));
        cv.push(to_homogeneous(at(a0 + dtheta, 1.0), 1.0));
    }

    let mut knots = Vec::with_capacity(2 * narcs + 4);
    knots.extend_from_slice(&[0.0, 0.0, 0.0]);
    for i in 1..narcs {
        let k = (sweep * i as f64) / narcs as f64;
        knots.push(k);
        knots.push(k);
    }
    knots.extend_from_slice(&[sweep, sweep, sweep]);

    CurveData {
        degree: 2,
        knots,
        cv,
    }
}

/// Validated circular arc starting on `x_axis` and sweeping `sweep_radians` in `(0, 2π]`.
pub fn make_circular_arc(
    center: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
    radius: f64,
    sweep_radians: f64,
) -> NurbsResult<CurveData> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("make_circular_arc: radius must be > 0, got {radius}."));
    }
    if !(sweep_radians > 0.0 && sweep_radians <= 2.0 * PI + 1e-12) {
        return fail(
            "BAD_ANGLE",
            format!("make_circular_arc: sweep angle must be in (0, 2π], got {sweep_radians}."),
        );
    }
    Ok(make_arc(
        center,
        x_axis,
        y_axis,
        radius,
        radius,
        0.0,
        sweep_radians.min(2.0 * PI),
    ))
}

/// Exact full circle of `radius` around `center` in the plane spanned by `x_axis` and `y_axis`.
/// Knot domain is `[0, 2π]`.
pub fn make_circle(center: Vec3, x_axis: Vec3, y_axis: Vec3, radius: f64) -> NurbsResult<CurveData> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("make_circle: radius must be > 0, got {radius}."));
    }
    Ok(make_arc(center, x_axis, y_axis, radius, radius, 0.0, 2.0 * PI))
}

/// Exact full ellipse with semi-axes `rx` along `x_axis` and `ry` along `y_axis`.
/// Knot domain is `[0, 2π]`.
pub fn make_ellipse(center: Vec3, x_axis: Vec3, y_axis: Vec3, rx: f64, ry: f64) -> NurbsResult<CurveData> {
    if !(rx > 0.0 && rx.is_finite() && ry > 0.0 && ry.is_finite()) {
        return fail(
            "BAD_RADIUS",
            format!("make_ellipse: radii must be > 0, got ({rx}, {ry})."),
        );
    }
    Ok(make_arc(center, x_axis, y_axis, rx, ry, 0.0, 2.0 * PI))
}

/// Circumcircle `(center, unit_normal, radius)` of three non-collinear 3D points.
pub fn circumcircle(a: Vec3, b: Vec3, c: Vec3) -> NurbsResult<(Vec3, Vec3, f64)> {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let n = cross(ab, ac);
    let n2 = dot(n, n);
    if n2 < 1e-20 * (dot(ab, ab) * dot(ac, ac)).max(1e-30) {
        return fail("COLLINEAR", "circumcircle: the three points are collinear.");
    }
    let center = add(
        a,
        scale(
            add(scale(cross(n, ab), dot(ac, ac)), scale(cross(ac, n), dot(ab, ab))),
            1.0 / (2.0 * n2),
        ),
    );
    Ok((center, normalize(n), distance(center, a)))
}

/// Exact full circle passing through `first`, `second`, and `third`, starting at `first`.
pub fn circle_3pt(first: Vec3, second: Vec3, third: Vec3) -> NurbsResult<CurveData> {
    let (center, normal, radius) = circumcircle(first, second, third)?;
    let x = normalize(sub(first, center));
    let y = cross(normal, x);
    Ok(make_arc(center, x, y, radius, radius, 0.0, 2.0 * PI))
}

/// Exact circular arc from `start` to `end` passing through `point_on_arc`.
pub fn arc_3pt(start: Vec3, end: Vec3, point_on_arc: Vec3) -> NurbsResult<CurveData> {
    // Orient the normal so that start -> point_on_arc -> end runs counter-clockwise.
    let (center, normal, radius) = circumcircle(start, point_on_arc, end)?;
    let x = normalize(sub(start, center));
    let y = cross(normal, x);
    let e = sub(end, center);
    let mut sweep = dot(e, y).atan2(dot(e, x));
    if sweep <= 0.0 {
        sweep += 2.0 * PI;
    }
    Ok(make_arc(center, x, y, radius, radius, 0.0, sweep))
}
