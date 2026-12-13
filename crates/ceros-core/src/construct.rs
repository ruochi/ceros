//! Geometric curve, surface, and primitive solid-face NURBS constructors:
//! lines, polylines, rectangles, lofts, surfaces of revolution, extrusions, sweeps with
//! rotation-minimizing frames (Wang et al. 2008), mitered pipes, planes, spheres, cylinders,
//! cones, tori, and boxes.

use std::f64::consts::PI;

use crate::arc::make_arc;
use crate::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use crate::errors::{fail, fail_hint, NurbsResult};
use crate::interp::{averaged_knots, interp_curve_styled, interpolate, section_params, ParamStyle};
use crate::knot_ops::{clamp_curve, clamp_surface, make_curves_compatible};
use crate::knots::{
    clamped_uniform_knots, distinct_knots, knot_spans, normalize_knot_input, validate_knots,
};
use crate::measure::curve_closest_param;
use crate::surface::SurfaceData;
use crate::vec::{
    add, cross, distance, dot, from_homogeneous, is_finite_vec3, length, normalize, perpendicular,
    scale, sub, to_homogeneous, Vec3, Vec4, EPS,
};

// ---------------------------------------------------------------- Orthonormal Plane Frame

/// Orthonormal 3D frame (`origin` + right-handed unit axes `x_axis`, `y_axis`, `z_axis`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub origin: Vec3,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub z_axis: Vec3,
}

impl Plane {
    /// Construct an orthonormal plane by normalizing `x_axis` and Gram-Schmidt orthogonalizing `y_axis`.
    pub fn new(origin: Vec3, x_axis: Vec3, y_axis: Vec3) -> NurbsResult<Self> {
        let x = normalize(x_axis);
        let y = normalize(sub(y_axis, scale(x, dot(y_axis, x))));
        if length(x) < 0.5 || length(y) < 0.5 {
            return fail("BAD_PLANE", "Plane x and y axes must be non-zero and not parallel.");
        }
        Ok(Self {
            origin,
            x_axis: x,
            y_axis: y,
            z_axis: cross(x, y),
        })
    }

    #[inline]
    pub fn world_xy() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            z_axis: [0.0, 0.0, 1.0],
        }
    }

    #[inline]
    pub fn world_yz() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            x_axis: [0.0, 1.0, 0.0],
            y_axis: [0.0, 0.0, 1.0],
            z_axis: [1.0, 0.0, 0.0],
        }
    }

    #[inline]
    pub fn world_zx() -> Self {
        Self {
            origin: [0.0, 0.0, 0.0],
            x_axis: [0.0, 0.0, 1.0],
            y_axis: [1.0, 0.0, 0.0],
            z_axis: [0.0, 1.0, 0.0],
        }
    }

    /// Plane through `origin` with given `normal` (`+Z` normal aligns `x_axis` with `+X`).
    pub fn from_normal(origin: Vec3, normal: Vec3) -> NurbsResult<Self> {
        let z = normalize(normal);
        if length(z) < 0.5 {
            return fail("BAD_PLANE", "Plane::from_normal: normal must not be zero.");
        }
        let x = perpendicular(z);
        Ok(Self {
            origin,
            x_axis: x,
            y_axis: cross(z, x),
            z_axis: z,
        })
    }

    /// Plane through `origin` with given `normal` and preferred `x_axis` hint.
    pub fn from_normal_and_xaxis(origin: Vec3, normal: Vec3, x_axis: Vec3) -> NurbsResult<Self> {
        let z = normalize(normal);
        if length(z) < 0.5 {
            return fail("BAD_PLANE", "Plane::from_normal_and_xaxis: normal must not be zero.");
        }
        let mut x = normalize(sub(x_axis, scale(z, dot(x_axis, z))));
        if length(x) < 0.5 {
            x = perpendicular(z);
        }
        Ok(Self {
            origin,
            x_axis: x,
            y_axis: cross(z, x),
            z_axis: z,
        })
    }

    /// Plane from `origin`, a point along `+X`, and a point in the `+Y` half-plane.
    pub fn from_points(origin: Vec3, x_point: Vec3, y_point: Vec3) -> NurbsResult<Self> {
        Self::new(origin, sub(x_point, origin), sub(y_point, origin))
    }

    /// Evaluate `origin + x * x_axis + y * y_axis + z * z_axis`.
    #[inline]
    pub fn point_at(&self, x: f64, y: f64, z: f64) -> Vec3 {
        add(
            self.origin,
            add(
                add(scale(self.x_axis, x), scale(self.y_axis, y)),
                scale(self.z_axis, z),
            ),
        )
    }

    #[inline]
    pub fn with_origin(&self, origin: Vec3) -> Self {
        Self { origin, ..*self }
    }
}

// ---------------------------------------------------------------- Curve Constructors

/// Straight degree-1 NURBS line from `start` to `end` with arc-length domain `[0, length]`.
pub fn line_curve(start: Vec3, end: Vec3) -> NurbsResult<CurveData> {
    let len = distance(start, end);
    if !(len >= 1e-12 && len.is_finite()) {
        return fail("DEGENERATE", "line_curve: start and end are the same point.");
    }
    Ok(CurveData {
        degree: 1,
        knots: vec![0.0, 0.0, len, len],
        cv: vec![to_homogeneous(start, 1.0), to_homogeneous(end, 1.0)],
    })
}

/// Degree-1 NURBS polyline through `points` (domain `[0, points.len() - 1]`).
pub fn polyline_curve(points: &[Vec3]) -> NurbsResult<CurveData> {
    if points.len() < 2 {
        return fail(
            "TOO_FEW_POINTS",
            format!("polyline_curve: need at least 2 points, got {}.", points.len()),
        );
    }
    if points.iter().any(|&p| !is_finite_vec3(p)) {
        return fail("BAD_POINT", "polyline_curve: points must be finite.");
    }
    Ok(CurveData {
        degree: 1,
        knots: clamped_uniform_knots(points.len(), 1, 0.0, None),
        cv: points.iter().map(|&p| to_homogeneous(p, 1.0)).collect(),
    })
}

/// Control-point B-spline curve (`degree` lowered automatically if `points.len() <= degree`).
pub fn control_point_curve(points: &[Vec3], degree: usize) -> NurbsResult<CurveData> {
    if points.len() < 2 {
        return fail(
            "TOO_FEW_POINTS",
            format!("control_point_curve: need at least 2 points, got {}.", points.len()),
        );
    }
    if points.iter().any(|&p| !is_finite_vec3(p)) {
        return fail("BAD_POINT", "control_point_curve: points must be finite.");
    }
    let p = degree.max(1).min(points.len() - 1);
    Ok(CurveData {
        degree: p,
        knots: clamped_uniform_knots(points.len(), p, 0.0, None),
        cv: points.iter().map(|&p| to_homogeneous(p, 1.0)).collect(),
    })
}

/// Closed degree-1 rectangle curve on `plane` with corners `(0, 0)`, `(width, 0)`, `(width, height)`, `(0, height)`.
pub fn rectangle_curve(plane: &Plane, width: f64, height: f64) -> NurbsResult<CurveData> {
    if width == 0.0 || height == 0.0 || !width.is_finite() || !height.is_finite() {
        return fail("DEGENERATE", "rectangle_curve: width and height must be finite and non-zero.");
    }
    let pts = [
        plane.point_at(0.0, 0.0, 0.0),
        plane.point_at(width, 0.0, 0.0),
        plane.point_at(width, height, 0.0),
        plane.point_at(0.0, height, 0.0),
        plane.point_at(0.0, 0.0, 0.0),
    ];
    polyline_curve(&pts)
}

/// Validated clamped NURBS curve from Cartesian control `points`, Rhino- or full-style `knots`, `degree`, and optional `weights`.
pub fn nurbs_curve_from_points(
    points: &[Vec3],
    knots: &[f64],
    degree: usize,
    weights: Option<&[f64]>,
) -> NurbsResult<CurveData> {
    if degree < 1 {
        return fail("BAD_DEGREE", format!("nurbs_curve_from_points: degree must be >= 1, got {degree}."));
    }
    if points.len() < degree + 1 {
        return fail_hint(
            "TOO_FEW_POINTS",
            format!(
                "nurbs_curve_from_points: degree {degree} needs at least {} control points, got {}.",
                degree + 1,
                points.len()
            ),
            "Lower the degree or add points.",
        );
    }
    if let Some(ws) = weights {
        if ws.len() != points.len() {
            return fail(
                "BAD_WEIGHTS",
                format!("nurbs_curve_from_points: {} points but {} weights.", points.len(), ws.len()),
            );
        }
        if ws.iter().any(|&w| !(w > 0.0 && w.is_finite())) {
            return fail("BAD_WEIGHT", "nurbs_curve_from_points: weights must be finite and > 0.");
        }
    }
    let full = normalize_knot_input(knots, degree, points.len(), "curve knots")?;
    validate_knots(&full, degree, points.len(), "curve knots")?;
    let cv: Vec<Vec4> = points
        .iter()
        .enumerate()
        .map(|(i, &p)| to_homogeneous(p, weights.map_or(1.0, |ws| ws[i])))
        .collect();
    Ok(clamp_curve(&CurveData {
        degree,
        knots: full,
        cv,
    }))
}

// ---------------------------------------------------------------- Loft, Revolve, Extrude

/// Parameterization / control-point mode for [`loft`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoftStyle {
    Chord,
    Centripetal,
    Uniform,
    /// Use the compatible section control points directly without solving an interpolation system.
    Loose,
}

#[derive(Debug, Clone, Copy)]
pub struct LoftOptions {
    pub style: LoftStyle,
    pub degree: usize,
    pub closed: bool,
}

impl Default for LoftOptions {
    fn default() -> Self {
        Self {
            style: LoftStyle::Chord,
            degree: 3,
            closed: false,
        }
    }
}

impl LoftOptions {
    /// Construct [`LoftOptions`] from Rhino loft type (`0` Normal, `1` Loose, `2` Straight, `3` Tight, `5` Uniform).
    pub fn from_loft_type(loft_type: u8, closed: bool) -> NurbsResult<Self> {
        match loft_type {
            0 => Ok(Self {
                style: LoftStyle::Chord,
                degree: 3,
                closed,
            }),
            1 => Ok(Self {
                style: LoftStyle::Loose,
                degree: 3,
                closed,
            }),
            2 => Ok(Self {
                style: LoftStyle::Chord,
                degree: 1,
                closed,
            }),
            3 => Ok(Self {
                style: LoftStyle::Centripetal,
                degree: 3,
                closed,
            }),
            4 => fail("UNSUPPORTED", "loft: developable loft (type 4) is not supported."),
            5 => Ok(Self {
                style: LoftStyle::Uniform,
                degree: 3,
                closed,
            }),
            _ => fail_hint(
                "BAD_LOFT_TYPE",
                format!("loft: unknown loft_type {loft_type}."),
                "Use 0 (normal), 1 (loose), 2 (straight), 3 (tight), or 5 (uniform).",
            ),
        }
    }
}

/// Surface lofted through `sections` (`u` runs along each section, `v` runs from section to section).
pub fn loft(sections: &[CurveData], opts: LoftOptions) -> NurbsResult<SurfaceData> {
    if sections.len() < 2 {
        return fail(
            "TOO_FEW_CURVES",
            format!("loft: expected at least 2 curves, got {}.", sections.len()),
        );
    }
    let mut input = sections.to_vec();
    if opts.closed {
        input.push(sections[0].clone());
    }
    let curves = make_curves_compatible(&input);
    let n = curves.len();
    let q = opts.degree.max(1).min(n - 1);
    let width = curves[0].cv.len();

    let (rows, knots_v): (Vec<Vec<Vec4>>, Vec<f64>) = match opts.style {
        LoftStyle::Loose => {
            let r = curves.iter().map(|c| c.cv.clone()).collect();
            let kv = clamped_uniform_knots(n, q, 0.0, Some(1.0));
            (r, kv)
        }
        style => {
            let param_style = match style {
                LoftStyle::Chord => ParamStyle::Chord,
                LoftStyle::Centripetal => ParamStyle::Centripetal,
                LoftStyle::Uniform | LoftStyle::Loose => ParamStyle::Uniform,
            };
            let cart_sections: Vec<Vec<Vec3>> = curves
                .iter()
                .map(|c| c.cv.iter().map(|&h| from_homogeneous(h)).collect())
                .collect();
            let params = section_params(&cart_sections, param_style)?;
            let kv = averaged_knots(&params, q);
            let flat_inputs: Vec<Vec<f64>> = curves
                .iter()
                .map(|c| c.cv.iter().flat_map(|h| h.iter().copied()).collect())
                .collect();
            let flat_solved = interpolate(&flat_inputs, q, &params, &kv)?;
            let r = flat_solved
                .into_iter()
                .map(|row| {
                    (0..width)
                        .map(|i| [row[i * 4], row[i * 4 + 1], row[i * 4 + 2], row[i * 4 + 3]])
                        .collect()
                })
                .collect();
            (r, kv)
        }
    };

    // rows[k][i] is section k, point i -> cv[i][k]
    let mut cv = Vec::with_capacity(width);
    for i in 0..width {
        cv.push(rows.iter().map(|r| r[i]).collect());
    }

    Ok(SurfaceData {
        degree_u: curves[0].degree,
        degree_v: q,
        knots_u: curves[0].knots.clone(),
        knots_v,
        cv,
    })
}

/// Alias for [`loft`].
#[inline]
pub fn loft_data(sections: &[CurveData], opts: LoftOptions) -> NurbsResult<SurfaceData> {
    loft(sections, opts)
}

/// Ruled surface linearly lofted between `c0` and `c1` (`degree_v = 1`).
pub fn ruled_surface(c0: &CurveData, c1: &CurveData) -> NurbsResult<SurfaceData> {
    loft(
        &[c0.clone(), c1.clone()],
        LoftOptions {
            style: LoftStyle::Chord,
            degree: 1,
            closed: false,
        },
    )
}

/// A8.1 — surface of revolution (`u` follows `profile`, `v` spans angle `[start, start + sweep]` in radians).
pub fn revolve(
    profile: &CurveData,
    axis_start: Vec3,
    axis_end: Vec3,
    start: f64,
    end: f64,
) -> NurbsResult<SurfaceData> {
    let mut sweep = end - start;
    while sweep <= EPS {
        sweep += 2.0 * PI;
    }
    if sweep > 2.0 * PI {
        sweep = 2.0 * PI;
    }
    let axis = normalize(sub(axis_end, axis_start));
    if length(axis) < 0.5 {
        return fail("BAD_AXIS", "revolve: axis start and end are the same point.");
    }

    let arc = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, start, sweep);
    let cv: Vec<Vec<Vec4>> = profile
        .cv
        .iter()
        .map(|&h| {
            let p = from_homogeneous(h);
            let w = h[3];
            let rel = sub(p, axis_start);
            let o = add(axis_start, scale(axis, dot(rel, axis)));
            let radial = sub(p, o);
            let r = length(radial);
            let x = if r > EPS {
                scale(radial, 1.0 / r)
            } else {
                perpendicular(axis)
            };
            let y = cross(axis, x);
            arc.cv
                .iter()
                .map(|&a| {
                    let q = add(
                        o,
                        add(scale(x, (a[0] / a[3]) * r), scale(y, (a[1] / a[3]) * r)),
                    );
                    to_homogeneous(q, w * a[3])
                })
                .collect()
        })
        .collect();

    Ok(SurfaceData {
        degree_u: profile.degree,
        degree_v: 2,
        knots_u: profile.knots.clone(),
        knots_v: arc.knots.into_iter().map(|k| k + start).collect(),
        cv,
    })
}

/// Alias for [`revolve`].
#[inline]
pub fn revolve_data(
    profile: &CurveData,
    axis_start: Vec3,
    axis_end: Vec3,
    start: f64,
    end: f64,
) -> NurbsResult<SurfaceData> {
    revolve(profile, axis_start, axis_end, start, end)
}

/// Raw extrusion of `c` translated along `direction` (`u` follows `c`, `v` is linear on `[0, 1]`).
pub fn extrude_data(c: &CurveData, direction: Vec3) -> SurfaceData {
    let cv: Vec<Vec<Vec4>> = c
        .cv
        .iter()
        .map(|&h| {
            vec![
                h,
                [
                    h[0] + direction[0] * h[3],
                    h[1] + direction[1] * h[3],
                    h[2] + direction[2] * h[3],
                    h[3],
                ],
            ]
        })
        .collect();
    SurfaceData {
        degree_u: c.degree,
        degree_v: 1,
        knots_u: c.knots.clone(),
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
        cv,
    }
}

/// Validated straight extrusion of `c` along `direction` (fails if `|direction| < 1e-12`).
pub fn extrude_straight(c: &CurveData, direction: Vec3) -> NurbsResult<SurfaceData> {
    if length(direction) < 1e-12 {
        return fail("DEGENERATE", "extrude_straight: direction vector has zero length.");
    }
    Ok(extrude_data(c, direction))
}

/// Cone-like ruled surface from `c` (`v = 0`) to `apex` (`v = 1`).
pub fn extrude_to_point(c: &CurveData, apex: Vec3) -> SurfaceData {
    let cv: Vec<Vec<Vec4>> = c
        .cv
        .iter()
        .map(|&h| vec![h, to_homogeneous(apex, h[3])])
        .collect();
    SurfaceData {
        degree_u: c.degree,
        degree_v: 1,
        knots_u: c.knots.clone(),
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
        cv,
    }
}

/// Alias for [`extrude_to_point`].
#[inline]
pub fn extrude_to_point_data(c: &CurveData, apex: Vec3) -> SurfaceData {
    extrude_to_point(c, apex)
}

/// Exact translational surface `C(u) + P(v) - P(v0)` for rational or non-rational `c` and `path`.
pub fn extrude_along(c: &CurveData, path: &CurveData) -> SurfaceData {
    let p0 = curve_point(path, curve_domain(path)[0]);
    let cv: Vec<Vec<Vec4>> = c
        .cv
        .iter()
        .map(|&h| {
            let c_pt = from_homogeneous(h);
            path.cv
                .iter()
                .map(|&g| {
                    let p_pt = from_homogeneous(g);
                    to_homogeneous(add(c_pt, sub(p_pt, p0)), h[3] * g[3])
                })
                .collect()
        })
        .collect();
    SurfaceData {
        degree_u: c.degree,
        degree_v: path.degree,
        knots_u: c.knots.clone(),
        knots_v: path.knots.clone(),
        cv,
    }
}

/// Alias for [`extrude_along`].
#[inline]
pub fn translational_data(c: &CurveData, path: &CurveData) -> SurfaceData {
    extrude_along(c, path)
}

/// Bilinear NURBS patch with corners `a (0, 0)`, `b (1, 0)`, `c (1, 1)`, `d (0, 1)`.
pub fn bilinear_surface(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> SurfaceData {
    SurfaceData {
        degree_u: 1,
        degree_v: 1,
        knots_u: vec![0.0, 0.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
        cv: vec![
            vec![to_homogeneous(a, 1.0), to_homogeneous(d, 1.0)],
            vec![to_homogeneous(b, 1.0), to_homogeneous(c, 1.0)],
        ],
    }
}

/// Alias for [`bilinear_surface`].
#[inline]
pub fn bilinear_data(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> SurfaceData {
    bilinear_surface(a, b, c, d)
}

/// Surface from 3 or 4 corner points (3 points produce a triangular patch with one collapsed edge).
pub fn srf_4pt(points: &[Vec3]) -> NurbsResult<SurfaceData> {
    if points.len() < 3 || points.len() > 4 {
        return fail(
            "BAD_POINT_COUNT",
            format!("srf_4pt: expected 3 or 4 points, got {}.", points.len()),
        );
    }
    let a = points[0];
    let b = points[1];
    let c = points[2];
    let d = if points.len() == 4 { points[3] } else { points[0] };
    Ok(bilinear_surface(a, b, c, d))
}

/// Rectangular planar NURBS surface on `plane` spanning `[0, u_dir] × [0, v_dir]`.
pub fn plane_surface(plane: &Plane, u_dir: f64, v_dir: f64) -> NurbsResult<SurfaceData> {
    if u_dir == 0.0 || v_dir == 0.0 || !u_dir.is_finite() || !v_dir.is_finite() {
        return fail("DEGENERATE", "plane_surface: u_dir and v_dir must be finite and non-zero.");
    }
    Ok(bilinear_surface(
        plane.point_at(0.0, 0.0, 0.0),
        plane.point_at(u_dir, 0.0, 0.0),
        plane.point_at(u_dir, v_dir, 0.0),
        plane.point_at(0.0, v_dir, 0.0),
    ))
}

/// Validated clamped NURBS surface from `u`-major Cartesian control points (`index = i * count_v + j`).
#[allow(clippy::too_many_arguments)]
pub fn nurbs_surface_from_points(
    count_u: usize,
    count_v: usize,
    points: &[Vec3],
    knots_u: &[f64],
    knots_v: &[f64],
    degree_u: usize,
    degree_v: usize,
    weights: Option<&[f64]>,
) -> NurbsResult<SurfaceData> {
    if degree_u < 1 || degree_v < 1 {
        return fail("BAD_DEGREE", "nurbs_surface_from_points: degrees must be >= 1.");
    }
    if count_u < degree_u + 1 || count_v < degree_v + 1 {
        return fail("TOO_FEW_POINTS", "nurbs_surface_from_points: point count must be >= degree + 1.");
    }
    if points.len() != count_u * count_v {
        return fail(
            "BAD_POINT_COUNT",
            format!(
                "nurbs_surface_from_points: {count_u} x {count_v} needs {} points, got {}.",
                count_u * count_v,
                points.len()
            ),
        );
    }
    if let Some(ws) = weights {
        if ws.len() != points.len() {
            return fail(
                "BAD_WEIGHTS",
                format!("nurbs_surface_from_points: {} points but {} weights.", points.len(), ws.len()),
            );
        }
        if ws.iter().any(|&w| !(w > 0.0 && w.is_finite())) {
            return fail("BAD_WEIGHT", "nurbs_surface_from_points: weights must be finite and > 0.");
        }
    }
    let full_u = normalize_knot_input(knots_u, degree_u, count_u, "surface knotsU")?;
    let full_v = normalize_knot_input(knots_v, degree_v, count_v, "surface knotsV")?;
    validate_knots(&full_u, degree_u, count_u, "surface knotsU")?;
    validate_knots(&full_v, degree_v, count_v, "surface knotsV")?;

    let mut cv = Vec::with_capacity(count_u);
    for i in 0..count_u {
        let mut row = Vec::with_capacity(count_v);
        for j in 0..count_v {
            let idx = i * count_v + j;
            row.push(to_homogeneous(points[idx], weights.map_or(1.0, |ws| ws[idx])));
        }
        cv.push(row);
    }

    Ok(clamp_surface(&SurfaceData {
        degree_u,
        degree_v,
        knots_u: full_u,
        knots_v: full_v,
        cv,
    }))
}

// ---------------------------------------------------------------- RMF, Sweep1, Pipe

/// Moving frame on a rail curve. At polyline corners the tangent is the bisector and cross-sections
/// are stretched by `stretch` along `bend` (exact mitre joint) so the swept tube width is preserved.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub t: f64,
    pub origin: Vec3,
    pub tangent: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub stretch: f64,
    pub bend: Vec3,
}

struct RailSamples {
    t: Vec<f64>,
    p: Vec<Vec3>,
    tan: Vec<Vec3>,
    stretch: Vec<f64>,
    bend: Vec<Vec3>,
}

fn rail_samples(rail: &CurveData) -> RailSamples {
    let mut t = Vec::new();
    let mut p = Vec::new();
    let mut tan = Vec::new();
    let mut stretch = Vec::new();
    let mut bend = Vec::new();

    if rail.degree == 1 {
        let lo = rail.knots[1];
        let hi = rail.knots[rail.knots.len() - 2];
        let ks: Vec<f64> = distinct_knots(&rail.knots)
            .into_iter()
            .filter(|&k| k >= lo && k <= hi)
            .collect();
        let pts: Vec<Vec3> = ks.iter().map(|&k| curve_point(rail, k)).collect();
        for i in 0..ks.len() {
            let d_in = if i > 0 {
                Some(normalize(sub(pts[i], pts[i - 1])))
            } else {
                None
            };
            let d_out = if i + 1 < ks.len() {
                Some(normalize(sub(pts[i + 1], pts[i])))
            } else {
                None
            };
            let mut d = normalize(add(d_in.unwrap_or([0.0; 3]), d_out.unwrap_or([0.0; 3])));
            if length(d) < 0.5 {
                d = d_out.or(d_in).unwrap_or([0.0, 0.0, 1.0]);
            }
            let half = match (d_in, d_out) {
                (Some(_), Some(dout)) => dot(d, dout),
                _ => 1.0,
            };
            t.push(ks[i]);
            p.push(pts[i]);
            tan.push(d);
            stretch.push(if half > 0.1 { 1.0 / half } else { 10.0 });
            bend.push(match (d_in, d_out) {
                (Some(din), Some(dout)) => normalize(sub(dout, din)),
                _ => [0.0; 3],
            });
        }
        return RailSamples {
            t,
            p,
            tan,
            stretch,
            bend,
        };
    }

    let spans = knot_spans(&rail.knots, rail.degree);
    let per = ((96.0 / spans.len().max(1) as f64).ceil() as usize).clamp(4, 16);
    for (s_idx, &[a, b]) in spans.iter().enumerate() {
        let start_i = if s_idx == 0 { 0 } else { 1 };
        for i in start_i..=per {
            t.push(a + ((b - a) * i as f64) / per as f64);
        }
    }
    let [dom0, dom1] = curve_domain(rail);
    for &ti in &t {
        let derivs = curve_derivs(rail, ti, 1);
        let pt = derivs[0];
        let mut d = normalize(derivs[1]);
        if length(d) < 0.5 {
            let h = (dom1 - dom0) * 1e-5;
            d = normalize(sub(
                curve_point(rail, (ti + h).min(dom1)),
                curve_point(rail, (ti - h).max(dom0)),
            ));
        }
        p.push(pt);
        tan.push(d);
        stretch.push(1.0);
        bend.push([0.0; 3]);
    }
    RailSamples {
        t,
        p,
        tan,
        stretch,
        bend,
    }
}

/// Rotation-minimizing frames along `rail` by double reflection (Wang et al. 2008).
pub fn rail_frames(rail: &CurveData, first_x: Option<Vec3>) -> Vec<Frame> {
    let RailSamples {
        t,
        p,
        tan,
        stretch,
        bend,
    } = rail_samples(rail);
    if t.is_empty() {
        return Vec::new();
    }
    let mut x = match first_x {
        Some(fx) => normalize(sub(fx, scale(tan[0], dot(fx, tan[0])))),
        None => perpendicular(tan[0]),
    };
    if length(x) < 0.5 {
        x = perpendicular(tan[0]);
    }

    let mut frames = Vec::with_capacity(t.len());
    frames.push(Frame {
        t: t[0],
        origin: p[0],
        tangent: tan[0],
        x,
        y: cross(tan[0], x),
        stretch: stretch[0],
        bend: bend[0],
    });

    for i in 1..t.len() {
        let prev = frames[i - 1];
        let v1 = sub(p[i], p[i - 1]);
        let c1 = dot(v1, v1);
        let mut x_l = prev.x;
        let mut t_l = prev.tangent;
        if c1 > EPS {
            x_l = sub(prev.x, scale(v1, (2.0 / c1) * dot(v1, prev.x)));
            t_l = sub(prev.tangent, scale(v1, (2.0 / c1) * dot(v1, prev.tangent)));
        }
        let v2 = sub(tan[i], t_l);
        let c2 = dot(v2, v2);
        let mut xi = if c2 > EPS {
            sub(x_l, scale(v2, (2.0 / c2) * dot(v2, x_l)))
        } else {
            x_l
        };
        xi = normalize(sub(xi, scale(tan[i], dot(xi, tan[i]))));
        if length(xi) < 0.5 {
            xi = perpendicular(tan[i]);
        }
        frames.push(Frame {
            t: t[i],
            origin: p[i],
            tangent: tan[i],
            x: xi,
            y: cross(tan[i], xi),
            stretch: stretch[i],
            bend: bend[i],
        });
    }
    frames
}

/// Map local `[x, y, tangent]` coordinates to world space, applying the mitre stretch.
pub fn to_world(f: &Frame, local: Vec3) -> Vec3 {
    let mut rel = add(scale(f.x, local[0]), scale(f.y, local[1]));
    if f.stretch != 1.0 {
        rel = add(rel, scale(f.bend, dot(rel, f.bend) * (f.stretch - 1.0)));
    }
    add(f.origin, add(rel, scale(f.tangent, local[2])))
}

/// Map world-space point `p` into local `[x, y, tangent]` coordinates of frame `f` (inverse of [`to_world`]).
pub fn to_local(f: &Frame, p: Vec3) -> Vec3 {
    let mut r = sub(p, f.origin);
    let along = dot(r, f.tangent);
    r = sub(r, scale(f.tangent, along));
    if f.stretch != 1.0 {
        r = sub(r, scale(f.bend, dot(r, f.bend) * (1.0 - 1.0 / f.stretch)));
    }
    [dot(r, f.x), dot(r, f.y), along]
}

/// Sweep one or more cross-section `shapes` along `rail` using rotation-minimizing frames.
pub fn sweep1(rail: &CurveData, shapes: &[CurveData]) -> NurbsResult<SurfaceData> {
    if shapes.is_empty() {
        return fail("TOO_FEW_CURVES", "sweep1: at least 1 shape curve is required.");
    }
    let frames = rail_frames(rail, None);
    let compat = make_curves_compatible(shapes);

    struct Placed {
        idx: usize,
        local: Vec<Vec3>,
        w: Vec<f64>,
    }

    let mut placed: Vec<Placed> = compat
        .iter()
        .map(|c| {
            let pts: Vec<Vec3> = c.cv.iter().map(|&h| from_homogeneous(h)).collect();
            let sum = pts.iter().fold([0.0; 3], |acc, &b| add(acc, b));
            let centroid = scale(sum, 1.0 / pts.len() as f64);
            let tc = curve_closest_param(rail, centroid);
            let mut idx = 0usize;
            for i in 1..frames.len() {
                if (frames[i].t - tc).abs() < (frames[idx].t - tc).abs() {
                    idx = i;
                }
            }
            let f = &frames[idx];
            Placed {
                idx,
                local: c.cv.iter().map(|&h| to_local(f, from_homogeneous(h))).collect(),
                w: c.cv.iter().map(|&h| h[3]).collect(),
            }
        })
        .collect();
    placed.sort_by_key(|s| s.idx);

    for i in 1..placed.len() {
        if placed[i].idx == placed[i - 1].idx {
            return fail_hint(
                "SHAPES_TOO_CLOSE",
                "Two sweep shapes sit at the same place on the rail.",
                "Space the shapes apart along the rail.",
            );
        }
    }

    let sections: Vec<CurveData> = frames
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let after = placed.iter().position(|s| s.idx >= i);
            let (local, w): (Vec<Vec3>, Vec<f64>) = match after {
                Some(0) => (placed[0].local.clone(), placed[0].w.clone()),
                None => {
                    let last = placed.last().unwrap();
                    (last.local.clone(), last.w.clone())
                }
                Some(af) => {
                    let a = &placed[af - 1];
                    let b = &placed[af];
                    let k = (i - a.idx) as f64 / (b.idx - a.idx) as f64;
                    let loc = a
                        .local
                        .iter()
                        .zip(&b.local)
                        .map(|(&pa, &pb)| add(scale(pa, 1.0 - k), scale(pb, k)))
                        .collect();
                    let ws = a
                        .w
                        .iter()
                        .zip(&b.w)
                        .map(|(&wa, &wb)| wa * (1.0 - k) + wb * k)
                        .collect();
                    (loc, ws)
                }
            };
            CurveData {
                degree: compat[0].degree,
                knots: compat[0].knots.clone(),
                cv: local
                    .into_iter()
                    .zip(w)
                    .map(|(p, wj)| to_homogeneous(to_world(f, p), wj))
                    .collect(),
            }
        })
        .collect();

    loft(
        &sections,
        LoftOptions {
            degree: if rail.degree == 1 { 1 } else { 3 },
            style: LoftStyle::Chord,
            closed: false,
        },
    )
}

/// Alias for [`sweep1`].
#[inline]
pub fn sweep_data(rail: &CurveData, shapes: &[CurveData]) -> NurbsResult<SurfaceData> {
    sweep1(rail, shapes)
}

#[derive(Debug, Clone)]
pub struct PipeOutput {
    pub surface: SurfaceData,
    pub frames: Vec<Frame>,
    pub sections: Vec<CurveData>,
}

/// Swept circular pipe data (`surface`, RMF `frames`, and placed circle `sections`) with piecewise-linear radii.
pub fn pipe_data(rail: &CurveData, params: &[f64], radii: &[f64]) -> NurbsResult<PipeOutput> {
    if params.is_empty() || params.len() != radii.len() {
        return fail(
            "BAD_ARGS",
            format!(
                "pipe: parameters ({}) and radii ({}) must be non-empty and the same length.",
                params.len(),
                radii.len()
            ),
        );
    }
    let frames = rail_frames(rail, None);
    let mut pairs: Vec<(f64, f64)> = params.iter().copied().zip(radii.iter().copied()).collect();
    pairs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let radius_at = |t: f64| -> f64 {
        if pairs.len() == 1 || t <= pairs[0].0 {
            return pairs[0].1;
        }
        for i in 1..pairs.len() {
            if t <= pairs[i].0 {
                let (t0, r0) = pairs[i - 1];
                let (t1, r1) = pairs[i];
                if (t1 - t0).abs() <= EPS {
                    return r1;
                }
                return r0 + ((r1 - r0) * (t - t0)) / (t1 - t0);
            }
        }
        pairs.last().unwrap().1
    };

    let mut sections = Vec::with_capacity(frames.len());
    for f in &frames {
        let r = radius_at(f.t);
        if !(r > 0.0 && r.is_finite()) {
            return fail(
                "BAD_RADIUS",
                format!("Pipe radius must be > 0, got {r} at parameter {}.", f.t),
            );
        }
        let circle = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, r, 0.0, 2.0 * PI);
        let cv = circle
            .cv
            .iter()
            .map(|&h| to_homogeneous(to_world(f, from_homogeneous(h)), h[3]))
            .collect();
        sections.push(CurveData {
            degree: circle.degree,
            knots: circle.knots,
            cv,
        });
    }

    let surface = loft(
        &sections,
        LoftOptions {
            degree: if rail.degree == 1 { 1 } else { 3 },
            style: LoftStyle::Chord,
            closed: false,
        },
    )?;

    Ok(PipeOutput {
        surface,
        frames,
        sections,
    })
}

/// Construct a pipe around `rail` with mitered corners on polyline rails and optional flat end caps.
/// Returns `[body]` when `cap == false`, or `[body, start_cap, end_cap]` with outward normals when `cap == true`.
pub fn pipe(
    rail: &CurveData,
    params: &[f64],
    radii: &[f64],
    cap: bool,
) -> NurbsResult<Vec<SurfaceData>> {
    let out = pipe_data(rail, params, radii)?;
    if !cap {
        return Ok(vec![out.surface]);
    }
    let first = &out.sections[0];
    let last = out.sections.last().unwrap();
    let raw_start = extrude_to_point(first, out.frames[0].origin);
    let start_cap = SurfaceData {
        cv: raw_start.cv.into_iter().map(|row| vec![row[1], row[0]]).collect(),
        ..raw_start
    };
    let end_cap = extrude_to_point(last, out.frames.last().unwrap().origin);
    Ok(vec![out.surface, start_cap, end_cap])
}

// ---------------------------------------------------------------- Solid Primitive Surfaces

fn line_segment_raw(a: Vec3, b: Vec3) -> CurveData {
    CurveData {
        degree: 1,
        knots: vec![0.0, 0.0, 1.0, 1.0],
        cv: vec![to_homogeneous(a, 1.0), to_homogeneous(b, 1.0)],
    }
}

/// Exact rational NURBS sphere centered at `plane.origin` with outward normals.
pub fn sphere_surface(plane: &Plane, radius: f64) -> NurbsResult<SurfaceData> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("sphere_surface: radius must be > 0, got {radius}."));
    }
    let profile = make_arc(
        plane.origin,
        plane.z_axis,
        plane.x_axis,
        radius,
        radius,
        0.0,
        PI,
    );
    revolve(
        &profile,
        plane.origin,
        add(plane.origin, plane.z_axis),
        0.0,
        2.0 * PI,
    )
}

/// Exact rational NURBS cylinder on `plane` of `height` along `plane.z_axis` and `radius`.
/// Returns `[side]` when `cap == false`, or `[side, bottom_cap, top_cap]` with outward normals when `cap == true`.
pub fn cylinder_surfaces(
    plane: &Plane,
    height: f64,
    radius: f64,
    cap: bool,
) -> NurbsResult<Vec<SurfaceData>> {
    if height == 0.0 || !height.is_finite() {
        return fail("DEGENERATE", "cylinder_surfaces: height must be finite and non-zero.");
    }
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("cylinder_surfaces: radius must be > 0, got {radius}."));
    }
    let o = plane.origin;
    let top = plane.point_at(0.0, 0.0, height);
    let axis_end = add(o, plane.z_axis);
    let side = revolve(
        &line_segment_raw(plane.point_at(radius, 0.0, height), plane.point_at(radius, 0.0, 0.0)),
        o,
        axis_end,
        0.0,
        2.0 * PI,
    )?;
    if !cap {
        return Ok(vec![side]);
    }
    let bottom = revolve(
        &line_segment_raw(plane.point_at(radius, 0.0, 0.0), o),
        o,
        axis_end,
        0.0,
        2.0 * PI,
    )?;
    let top_cap = revolve(
        &line_segment_raw(top, plane.point_at(radius, 0.0, height)),
        o,
        axis_end,
        0.0,
        2.0 * PI,
    )?;
    Ok(vec![side, bottom, top_cap])
}

/// Exact rational NURBS cone (Rhino convention: apex at `plane.origin`, circular base at `origin + height * z_axis`).
/// Returns `[side]` when `cap == false`, or `[side, base_cap]` with outward normals when `cap == true`.
pub fn cone_surfaces(
    plane: &Plane,
    height: f64,
    radius: f64,
    cap: bool,
) -> NurbsResult<Vec<SurfaceData>> {
    if height == 0.0 || !height.is_finite() {
        return fail("DEGENERATE", "cone_surfaces: height must be finite and non-zero.");
    }
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("cone_surfaces: radius must be > 0, got {radius}."));
    }
    let o = plane.origin;
    let axis_end = add(o, plane.z_axis);
    let side = revolve(
        &line_segment_raw(plane.point_at(radius, 0.0, height), o),
        o,
        axis_end,
        0.0,
        2.0 * PI,
    )?;
    if !cap {
        return Ok(vec![side]);
    }
    let base_cap = revolve(
        &line_segment_raw(plane.point_at(0.0, 0.0, height), plane.point_at(radius, 0.0, height)),
        o,
        axis_end,
        0.0,
        2.0 * PI,
    )?;
    Ok(vec![side, base_cap])
}

/// Exact rational NURBS cone given `base_center` and `apex` points.
pub fn cone_surfaces_between_points(
    base_center: Vec3,
    apex: Vec3,
    radius: f64,
    cap: bool,
) -> NurbsResult<Vec<SurfaceData>> {
    let axis = sub(base_center, apex);
    let h = length(axis);
    if h < 1e-12 {
        return fail("DEGENERATE", "cone_surfaces_between_points: base_center and apex coincide.");
    }
    let pl = Plane::from_normal(apex, axis)?;
    cone_surfaces(&pl, h, radius, cap)
}

/// Exact rational NURBS torus on `plane` with `major_radius` and `minor_radius` (`minor_radius < major_radius`).
pub fn torus_surface(
    plane: &Plane,
    major_radius: f64,
    minor_radius: f64,
) -> NurbsResult<SurfaceData> {
    if !(major_radius > 0.0 && major_radius.is_finite() && minor_radius > 0.0 && minor_radius.is_finite()) {
        return fail("BAD_RADIUS", "torus_surface: radii must be finite and > 0.");
    }
    if minor_radius >= major_radius {
        return fail(
            "BAD_RADIUS",
            format!(
                "torus_surface: minor_radius ({minor_radius}) must be smaller than major_radius ({major_radius})."
            ),
        );
    }
    let profile = make_arc(
        plane.point_at(major_radius, 0.0, 0.0),
        plane.x_axis,
        scale(plane.z_axis, -1.0),
        minor_radius,
        minor_radius,
        0.0,
        2.0 * PI,
    );
    revolve(
        &profile,
        plane.origin,
        add(plane.origin, plane.z_axis),
        0.0,
        2.0 * PI,
    )
}

/// Six outward-facing bilinear NURBS faces of a box from 8 corners:
/// bottom face counter-clockwise (`0..=3`), then top face (`4..=7`) above them.
pub fn box_surfaces(corners: &[Vec3; 8]) -> Vec<SurfaceData> {
    let faces: [[usize; 4]; 6] = [
        [0, 3, 2, 1], // bottom
        [4, 5, 6, 7], // top
        [0, 1, 5, 4], // front
        [1, 2, 6, 5], // right
        [2, 3, 7, 6], // back
        [3, 0, 4, 7], // left
    ];
    faces
        .iter()
        .map(|&[a, b, c, d]| bilinear_surface(corners[a], corners[b], corners[c], corners[d]))
        .collect()
}

/// Axis-aligned box faces from `min` and `max` corners.
pub fn box_from_bounds(min: Vec3, max: Vec3) -> NurbsResult<Vec<SurfaceData>> {
    if (max[0] - min[0]).abs() < 1e-12
        || (max[1] - min[1]).abs() < 1e-12
        || (max[2] - min[2]).abs() < 1e-12
    {
        return fail("DEGENERATE", "box_from_bounds: box dimensions must be non-zero.");
    }
    let lo = [min[0].min(max[0]), min[1].min(max[1]), min[2].min(max[2])];
    let hi = [min[0].max(max[0]), min[1].max(max[1]), min[2].max(max[2])];
    let corners = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
        [lo[0], lo[1], hi[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    Ok(box_surfaces(&corners))
}

// ---------------------------------------------------------------- Sweep2, Helix, and ISO Metric Thread

/// Two-rail NURBS sweep (`sweep2`): sweeps one or more cross-section `shapes` synchronously
/// along `rail1` and `rail2`, scaling local chord width proportionally to `|P2(s) - P1(s)|`
/// while maintaining smooth orthogonal height frames along the sweep.
pub fn sweep2(
    rail1: &CurveData,
    rail2: &CurveData,
    shapes: &[CurveData],
    closed: bool,
) -> NurbsResult<SurfaceData> {
    if shapes.is_empty() {
        return fail("TOO_FEW_CURVES", "sweep2: at least one cross-section shape curve is required.");
    }

    let compat = make_curves_compatible(shapes);
    let [r1_a, r1_b] = curve_domain(rail1);
    let [r2_a, r2_b] = curve_domain(rail2);
    if (r1_b - r1_a).abs() < 1e-14 || (r2_b - r2_a).abs() < 1e-14 {
        return fail("DEGENERATE", "sweep2: rail curves must have non-zero parameter domain.");
    }

    #[derive(Clone, Copy)]
    struct TwoRailFrame {
        s: f64,
        o: Vec3,
        x: Vec3,
        y: Vec3,
        z: Vec3,
        width: f64,
    }

    let spans1 = knot_spans(&rail1.knots, rail1.degree).len();
    let spans2 = knot_spans(&rail2.knots, rail2.degree).len();
    let n_stations = (spans1.max(spans2) * 8)
        .clamp(24, 96)
        .max(compat.len() * 6);

    // If `closed` is true, loft appends section[0] automatically, so sample [0, 1) in `n_stations` steps;
    // otherwise sample [0, 1] inclusive in `n_stations` steps.
    let denom = if closed {
        n_stations as f64
    } else {
        (n_stations - 1) as f64
    };

    let build_raw_at = |s: f64, prev_x: Option<Vec3>, prev_z: Option<Vec3>| -> TwoRailFrame {
        let t1 = r1_a + s * (r1_b - r1_a);
        let t2 = r2_a + s * (r2_b - r2_a);
        let d1 = curve_derivs(rail1, t1, 1);
        let d2 = curve_derivs(rail2, t2, 1);
        let p1 = d1[0];
        let p2 = d2[0];
        let chord = sub(p2, p1);
        let w = length(chord);

        let mut tan = normalize(add(normalize(d1[1]), normalize(d2[1])));
        if length(tan) < 0.5 {
            tan = normalize(d1[1]);
        }
        if length(tan) < 0.5 {
            tan = [0.0, 0.0, 1.0];
        }

        let x = if w > 1e-10 {
            scale(chord, 1.0 / w)
        } else if let Some(px) = prev_x {
            let proj = sub(px, scale(tan, dot(px, tan)));
            if length(proj) > 0.5 {
                normalize(proj)
            } else {
                perpendicular(tan)
            }
        } else {
            perpendicular(tan)
        };

        // Forward sweep axis `y` orthogonalized to chord `x`; height normal `z = x × y` orthogonal to both!
        let mut y_raw = sub(tan, scale(x, dot(tan, x)));
        if length(y_raw) < 1e-9 {
            y_raw = if let Some(pz) = prev_z {
                cross(pz, x)
            } else {
                perpendicular(x)
            };
        }
        let mut y = normalize(y_raw);
        let mut z = normalize(cross(x, y));
        if let Some(pz) = prev_z {
            if dot(z, pz) < 0.0 {
                z = scale(z, -1.0);
                y = scale(y, -1.0);
            }
        }

        TwoRailFrame {
            s,
            o: p1,
            x,
            y,
            z,
            width: w,
        }
    };

    let mut frames = Vec::with_capacity(n_stations);
    let mut prev_x: Option<Vec3> = None;
    let mut prev_z: Option<Vec3> = None;
    for idx in 0..n_stations {
        let s = (idx as f64) / denom;
        let fr = build_raw_at(s, prev_x, prev_z);
        prev_x = Some(fr.x);
        prev_z = Some(fr.z);
        frames.push(fr);
    }

    let ref_width = frames
        .iter()
        .map(|f| f.width)
        .fold(0.0_f64, f64::max);
    if ref_width < 1e-10 {
        return fail("DEGENERATE", "sweep2: rail1 and rail2 coincide everywhere.");
    }

    // Determine reference station `s_k` along rail1 for each input shape curve.
    let m = compat.len();
    let mut shape_s: Vec<f64> = compat
        .iter()
        .map(|c| {
            let p_start = from_homogeneous(c.cv[0]);
            let t_near = curve_closest_param(rail1, p_start);
            ((t_near - r1_a) / (r1_b - r1_a)).clamp(0.0, 1.0)
        })
        .collect();

    if m > 1 {
        let strictly_increasing = shape_s.windows(2).all(|w| w[1] > w[0] + 1e-4);
        if !strictly_increasing {
            shape_s = (0..m)
                .map(|k| {
                    if closed {
                        (k as f64) / (m as f64)
                    } else {
                        (k as f64) / ((m - 1) as f64)
                    }
                })
                .collect();
        }
    }

    // Interpolate frame at an arbitrary `s` to express each shape in its own local coordinates.
    let frame_at_s = |s_target: f64| -> TwoRailFrame {
        let mut best_idx = 0usize;
        let mut best_d = f64::INFINITY;
        for (i, fr) in frames.iter().enumerate() {
            let d = (fr.s - s_target).abs();
            if d < best_d {
                best_d = d;
                best_idx = i;
            }
        }
        let near = frames[best_idx];
        build_raw_at(s_target, Some(near.x), Some(near.z))
    };

    // Local coordinates `(x_norm, y_local, z_local, weight)` for each control point of each shape.
    let local_shapes: Vec<Vec<[f64; 4]>> = compat
        .iter()
        .enumerate()
        .map(|(k, c)| {
            let fr = frame_at_s(shape_s[k]);
            let w_denom = if fr.width > 1e-10 {
                fr.width
            } else {
                ref_width
            };
            c.cv.iter()
                .map(|&h| {
                    let pt = from_homogeneous(h);
                    let rel = sub(pt, fr.o);
                    let xn = dot(rel, fr.x) / w_denom;
                    let yl = dot(rel, fr.y);
                    let zl = dot(rel, fr.z);
                    [xn, yl, zl, h[3]]
                })
                .collect()
        })
        .collect();

    let n_cv = compat[0].cv.len();
    let blend_local = |s: f64| -> Vec<[f64; 4]> {
        if m == 1 {
            return local_shapes[0].clone();
        }
        if closed {
            // Wrap around `[s_0, ..., s_{m-1}, s_0 + 1.0]`
            let mut ext_s = shape_s.clone();
            ext_s.push(shape_s[0] + 1.0);
            let mut s_adj = s;
            if s_adj < ext_s[0] {
                s_adj += 1.0;
            }
            let mut seg = 0usize;
            while seg + 2 < ext_s.len() && ext_s[seg + 1] < s_adj {
                seg += 1;
            }
            let span = (ext_s[seg + 1] - ext_s[seg]).max(1e-12);
            let f = ((s_adj - ext_s[seg]) / span).clamp(0.0, 1.0);
            let a = &local_shapes[seg % m];
            let b = &local_shapes[(seg + 1) % m];
            return (0..n_cv)
                .map(|i| {
                    [
                        a[i][0] + (b[i][0] - a[i][0]) * f,
                        a[i][1] + (b[i][1] - a[i][1]) * f,
                        a[i][2] + (b[i][2] - a[i][2]) * f,
                        a[i][3] + (b[i][3] - a[i][3]) * f,
                    ]
                })
                .collect();
        }

        if s <= shape_s[0] {
            return local_shapes[0].clone();
        }
        if s >= shape_s[m - 1] {
            return local_shapes[m - 1].clone();
        }
        let mut seg = 0usize;
        while seg + 2 < m && shape_s[seg + 1] < s {
            seg += 1;
        }
        let span = (shape_s[seg + 1] - shape_s[seg]).max(1e-12);
        let f = ((s - shape_s[seg]) / span).clamp(0.0, 1.0);
        let a = &local_shapes[seg];
        let b = &local_shapes[seg + 1];
        (0..n_cv)
            .map(|i| {
                [
                    a[i][0] + (b[i][0] - a[i][0]) * f,
                    a[i][1] + (b[i][1] - a[i][1]) * f,
                    a[i][2] + (b[i][2] - a[i][2]) * f,
                    a[i][3] + (b[i][3] - a[i][3]) * f,
                ]
            })
            .collect()
    };

    let sections: Vec<CurveData> = frames
        .iter()
        .map(|fr| {
            let loc = blend_local(fr.s);
            let cv = loc
                .into_iter()
                .map(|[xn, yl, zl, w]| {
                    let pt = add(
                        fr.o,
                        add(
                            scale(fr.x, xn * fr.width),
                            add(scale(fr.y, yl), scale(fr.z, zl)),
                        ),
                    );
                    to_homogeneous(pt, w)
                })
                .collect();
            CurveData {
                degree: compat[0].degree,
                knots: compat[0].knots.clone(),
                cv,
            }
        })
        .collect();

    loft(
        &sections,
        LoftOptions {
            style: LoftStyle::Chord,
            degree: 3,
            closed,
        },
    )
}

/// Smooth cubic interpolated NURBS helix or tapered spiral along `axis_dir` from `axis_start`.
///
/// Uses `>= 24 * |turns|` sample points so radial deviation from an ideal cylindrical/conical
/// helix is well below `1e-4 * radius`.
pub fn helix_curve(
    axis_start: Vec3,
    axis_dir: Vec3,
    height: f64,
    turns: f64,
    radius0: f64,
    radius1: f64,
) -> NurbsResult<CurveData> {
    if !is_finite_vec3(axis_start) || !is_finite_vec3(axis_dir) {
        return fail("NON_FINITE", "helix_curve: axis_start and axis_dir must be finite.");
    }
    let pl = Plane::from_normal(axis_start, axis_dir)?;
    if !height.is_finite() || !turns.is_finite() || turns.abs() < 1e-9 {
        return fail(
            "BAD_TURNS",
            format!("helix_curve: turns must be finite and non-zero, got {turns}."),
        );
    }
    if !radius0.is_finite()
        || !radius1.is_finite()
        || radius0 < 0.0
        || radius1 < 0.0
        || (radius0 == 0.0 && radius1 == 0.0)
    {
        return fail(
            "BAD_RADIUS",
            format!("helix_curve: radii must be finite, >= 0, and not both 0 (got {radius0}, {radius1})."),
        );
    }
    if height.abs() < 1e-12 && (radius1 - radius0).abs() < 1e-12 && turns.abs() > 1.0 {
        return fail(
            "COINCIDENT_TURNS",
            "helix_curve: zero height with equal start/end radii and > 1 turn overlaps itself.",
        );
    }

    let n_samples = ((24.0 * turns.abs()).ceil() as usize + 1).max(17);
    let mut pts = Vec::with_capacity(n_samples);
    let denom = (n_samples - 1) as f64;
    for i in 0..n_samples {
        let u = (i as f64) / denom;
        let theta = 2.0 * PI * turns * u;
        let r = radius0 + (radius1 - radius0) * u;
        let z = height * u;
        let (s, c) = theta.sin_cos();
        pts.push(pl.point_at(r * c, r * s, z));
    }

    interp_curve_styled(&pts, 3, ParamStyle::Chord)
}

/// Evaluate smoothed ISO metric 60° trapezoidal thread radius at normalized helical phase `phi in [0, 1)`.
fn iso_thread_radius(phi_raw: f64, r_min: f64, r_maj: f64) -> f64 {
    let phi = phi_raw.rem_euclid(1.0);
    let depth = r_maj - r_min;
    // ISO 68-1 profile fractions across one pitch period:
    //   [0.0000, 0.1250]: crest truncation (H/8 -> p/8 wide at major diameter)
    //   [0.1250, 0.4375]: 60° flank descending to minor diameter (5/16 p)
    //   [0.4375, 0.6875]: root truncation (H/4 -> p/4 wide at minor diameter)
    //   [0.6875, 1.0000]: 60° flank ascending to major diameter (5/16 p)
    // Smooth cosine transitions over `blend` eliminate slope discontinuities / spline ringing.
    let smooth_ramp = |t: f64| -> f64 {
        let x = t.clamp(0.0, 1.0);
        // Blend outer 12% of ramp into flat with C1 Hermite fillet, linear 60° flank across middle 76%.
        let b = 0.12;
        if x < b {
            0.5 * (x * x) / (b * (1.0 - b))
        } else if x > 1.0 - b {
            1.0 - 0.5 * ((1.0 - x) * (1.0 - x)) / (b * (1.0 - b))
        } else {
            (x - 0.5 * b) / (1.0 - b)
        }
    };

    let f = if phi < 0.125 {
        1.0
    } else if phi < 0.4375 {
        1.0 - smooth_ramp((phi - 0.125) / 0.3125)
    } else if phi < 0.6875 {
        0.0
    } else {
        smooth_ramp((phi - 0.6875) / 0.3125)
    };
    r_min + depth * f
}

/// Watertight closed solid ISO-metric 60° helical V-thread (`[helical_side, bottom_cap, top_cap]`).
///
/// Every horizontal cross-section is parameterized in rotating helical phase coordinates so the
/// bottom (`z = 0`) and top (`z = height`) boundaries lie strictly in flat planes and share exact
/// NURBS knot vectors and control points with their planar polar end caps (`0` naked edges, outward normals).
/// When `internal == true`, enlarges the outer major radius by `+0.05 * pitch` for clean tap boolean subtraction.
pub fn thread_surfaces(
    origin: Vec3,
    axis_dir: Vec3,
    major_radius: f64,
    pitch: f64,
    height: f64,
    internal: bool,
) -> NurbsResult<Vec<SurfaceData>> {
    if !is_finite_vec3(origin) || !is_finite_vec3(axis_dir) {
        return fail("NON_FINITE", "thread_surfaces: origin and axis_dir must be finite.");
    }
    let pl = Plane::from_normal(origin, axis_dir)?;
    if !(major_radius > 0.0 && major_radius.is_finite()) {
        return fail(
            "BAD_RADIUS",
            format!("thread_surfaces: major_radius must be > 0, got {major_radius}."),
        );
    }
    if !(pitch > 0.0 && pitch.is_finite()) {
        return fail(
            "BAD_PITCH",
            format!("thread_surfaces: pitch must be > 0, got {pitch}."),
        );
    }
    if !(height > 0.0 && height.is_finite()) {
        return fail(
            "BAD_HEIGHT",
            format!("thread_surfaces: height must be > 0, got {height}."),
        );
    }

    let h_fund = (3.0_f64.sqrt() * 0.5) * pitch; // 0.8660254 * pitch
    let thread_depth = (5.0 / 8.0) * h_fund; // 0.5412659 * pitch
    if major_radius <= thread_depth * 1.15 {
        return fail_hint(
            "PITCH_TOO_LARGE",
            format!(
                "thread_surfaces: pitch {pitch} is too coarse for major_radius {major_radius} (thread depth {thread_depth:.4})."
            ),
            "Use a smaller pitch or larger major_radius (e.g. major_radius >= 0.75 * pitch).",
        );
    }

    let r_maj = if internal {
        major_radius + 0.05 * pitch
    } else {
        major_radius
    };
    let r_min = major_radius - thread_depth;

    // 1. Fit the closed planar `z = 0` cross-section in rotating helical angle `psi in [0, 2π]`.
    let n_u = 57usize; // 56 intervals around 2π -> exact endpoints & smooth flanks
    let mut base_pts_2d = Vec::with_capacity(n_u);
    for i in 0..n_u {
        let u = if i + 1 == n_u {
            1.0
        } else {
            (i as f64) / ((n_u - 1) as f64)
        };
        let psi = 2.0 * PI * u;
        let phi = (-u).rem_euclid(1.0);
        let r = iso_thread_radius(phi, r_min, r_maj);
        let (s, c) = psi.sin_cos();
        base_pts_2d.push([r * c, r * s]);
    }
    // Enforce exact closure at `i = n_u - 1`.
    base_pts_2d[n_u - 1] = base_pts_2d[0];

    let u_params: Vec<f64> = (0..n_u).map(|i| (i as f64) / ((n_u - 1) as f64)).collect();
    let knots_u = averaged_knots(&u_params, 3);
    // Solve 2D control points `(cx_i, cy_i)` in the local XY plane so rigid rotation by `alpha(z)` is exact!
    let rows_2d: Vec<Vec<f64>> = base_pts_2d.iter().map(|p| vec![p[0], p[1]]).collect();
    let mut cv_2d = interpolate(&rows_2d, 3, &u_params, &knots_u)?;
    cv_2d[n_u - 1] = cv_2d[0].clone();

    // 2. Rotate & translate `cv_2d` along `z in [0, height]` and loft along `v`.
    let turns = height / pitch;
    let n_v = ((20.0 * turns).ceil() as usize + 1).max(9);
    let mut sections = Vec::with_capacity(n_v);
    for j in 0..n_v {
        let vf = (j as f64) / ((n_v - 1) as f64);
        let z = height * vf;
        let alpha = 2.0 * PI * (z / pitch);
        let (sa, ca) = alpha.sin_cos();
        let mut cv = Vec::with_capacity(n_u);
        for item in &cv_2d {
            let x_loc = item[0] * ca - item[1] * sa;
            let y_loc = item[0] * sa + item[1] * ca;
            cv.push(to_homogeneous(pl.point_at(x_loc, y_loc, z), 1.0));
        }
        cv[n_u - 1] = cv[0];
        sections.push(CurveData {
            degree: 3,
            knots: knots_u.clone(),
            cv,
        });
    }

    let mut side = loft(
        &sections,
        LoftOptions {
            style: LoftStyle::Uniform,
            degree: 3,
            closed: false,
        },
    )?;
    // Guarantee bit-for-bit seam closure across every `v` column.
    let v_count = side.cv[0].len();
    for j in 0..v_count {
        side.cv[n_u - 1][j] = side.cv[0][j];
    }

    // 3. Build exact matching planar polar end caps at `v = 0` (`z = 0`, normal `-z_axis`)
    //    and `v = last` (`z = height`, normal `+z_axis`).
    let bottom_rim = CurveData {
        degree: side.degree_u,
        knots: side.knots_u.clone(),
        cv: (0..n_u).map(|i| side.cv[i][0]).collect(),
    };
    let bottom_center = CurveData {
        degree: side.degree_u,
        knots: side.knots_u.clone(),
        cv: vec![to_homogeneous(origin, 1.0); n_u],
    };
    // `u` = +e_theta, `v` = center -> rim (+e_r) => Su × Sv = +e_theta × +e_r = -z_axis (outward bottom).
    let bottom_cap = ruled_surface(&bottom_center, &bottom_rim)?;

    let top_origin = pl.point_at(0.0, 0.0, height);
    let top_rim = CurveData {
        degree: side.degree_u,
        knots: side.knots_u.clone(),
        cv: (0..n_u).map(|i| side.cv[i][v_count - 1]).collect(),
    };
    let top_center = CurveData {
        degree: side.degree_u,
        knots: side.knots_u.clone(),
        cv: vec![to_homogeneous(top_origin, 1.0); n_u],
    };
    // `u` = +e_theta, `v` = rim -> center (-e_r) => Su × Sv = +e_theta × -e_r = +z_axis (outward top).
    let top_cap = ruled_surface(&top_rim, &top_center)?;

    Ok(vec![side, bottom_cap, top_cap])
}
