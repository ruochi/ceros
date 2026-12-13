//! Surface area, enclosed volume, planar curve area, and centroids by adaptive Gaussian quadrature
//! with coarse-vs-fine absolute error bounds.

use crate::arrange::split_region_default;
use crate::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use crate::errors::{fail, fail_hint, NurbsResult};
use crate::fillet::common_plane;
use crate::geom2d::{
    clean_loop, densify_loop, dist_to_region_boundary, map_region, orient, point_in_region, Region,
};
use crate::knots::distinct_knots;
use crate::measure::is_curve_closed;
pub use crate::measure::{
    curve_curvature, curve_curvature_raw, surface_curvature, surface_curvature_with_normal,
    CurveCurvature, SurfaceCurvature,
};
use crate::surface::{surface_derivs, surface_domain_u, surface_domain_v, SurfaceData};
use crate::triangulate::triangulate_loops;
use crate::vec::{add, cross, distance, dot, length, normalize, scale, sub, Vec2, Vec3};

/// Dunavant degree-5 symmetric 7-point triangle quadrature rule: `[l0, l1, l2, weight]` (weights sum to `1`).
const TRI_RULE: [[f64; 4]; 7] = [
    [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, 0.225],
    [0.059_715_871_789_77, 0.470_142_064_105_115, 0.470_142_064_105_115, 0.132_394_152_788_506],
    [0.470_142_064_105_115, 0.059_715_871_789_77, 0.470_142_064_105_115, 0.132_394_152_788_506],
    [0.470_142_064_105_115, 0.470_142_064_105_115, 0.059_715_871_789_77, 0.132_394_152_788_506],
    [0.797_426_985_353_087, 0.101_286_507_323_456, 0.101_286_507_323_456, 0.125_939_180_544_827],
    [0.101_286_507_323_456, 0.797_426_985_353_087, 0.101_286_507_323_456, 0.125_939_180_544_827],
    [0.101_286_507_323_456, 0.101_286_507_323_456, 0.797_426_985_353_087, 0.125_939_180_544_827],
];

/// 5-point Gauss-Legendre rule on `[0, 1]`: `[node, weight]`.
const GL5: [[f64; 2]; 5] = [
    [0.046_910_077_030_668, 0.118_463_442_528_095],
    [0.230_765_344_947_158, 0.239_314_335_249_683],
    [0.5, 0.284_444_444_444_444],
    [0.769_234_655_052_842, 0.239_314_335_249_683],
    [0.953_089_922_969_332, 0.118_463_442_528_095],
];

/// Raw area and divergence-theorem volume integrals over one (trimmed) NURBS surface face.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FaceIntegrals {
    /// `∫ dA`
    pub area: f64,
    /// `∫ P dA`
    pub first_area: Vec3,
    /// `∫ (P · n) dA / 3` (enclosed volume contribution assuming outward normal)
    pub volume: f64,
    /// `∫ (x² nx, y² ny, z² nz) dA / 2 = ∫ P dV` contribution
    pub first_volume: Vec3,
}

/// Scalar mass property (area or volume) and centroid, both paired with absolute error bounds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProps {
    pub value: f64,
    pub error: f64,
    pub centroid: Vec3,
    pub centroid_error: Vec3,
}

impl MassProps {
    #[inline]
    pub fn value_error(&self) -> [f64; 2] {
        [self.value, self.error]
    }
}

fn add_into(a: &mut FaceIntegrals, b: &FaceIntegrals, s: f64) {
    a.area += b.area * s;
    a.volume += b.volume * s;
    for k in 0..3 {
        a.first_area[k] += b.first_area[k] * s;
        a.first_volume[k] += b.first_volume[k] * s;
    }
}

/// Full untrimmed parameter domain rectangle of `s` as a CCW [`Region`].
pub fn default_surface_region(s: &SurfaceData) -> Region {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    Region {
        outer: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
        holes: Vec::new(),
    }
}

/// Partition `region` along interior knot lines of `s` and triangulate each smooth knot cell.
pub fn param_triangles(s: &SurfaceData, region: &Region) -> Vec<[Vec2; 3]> {
    let [u0, u1] = surface_domain_u(s);
    let [v0, v1] = surface_domain_v(s);
    let ku: Vec<f64> = distinct_knots(&s.knots_u)
        .into_iter()
        .filter(|&k| k >= u0 && k <= u1)
        .collect();
    let kv: Vec<f64> = distinct_knots(&s.knots_v)
        .into_iter()
        .filter(|&k| k >= v0 && k <= v1)
        .collect();

    let lines = |ks: &[f64]| -> Vec<f64> {
        let spans = ks.len().saturating_sub(1).max(1);
        let per = (8.0 / spans as f64).ceil() as usize;
        let per = per.max(1);
        let mut out = Vec::new();
        for w in ks.windows(2) {
            for j in 0..per {
                out.push(w[0] + ((w[1] - w[0]) * j as f64) / per as f64);
            }
        }
        if let Some(&last) = ks.last() {
            out.push(last);
        }
        out
    };
    let us = lines(&ku);
    let vs = lines(&kv);
    if us.len() < 2 || vs.len() < 2 {
        return Vec::new();
    }

    let nz = |p: Vec2| -> Vec2 { [(p[0] - u0) / (u1 - u0), (p[1] - v0) / (v1 - v0)] };
    let dz = |p: Vec2| -> Vec2 { [u0 + p[0] * (u1 - u0), v0 + p[1] * (v1 - v0)] };

    let mut cuts: Vec<Vec<Vec2>> = Vec::new();
    if ku.len() > 2 {
        for &k in &ku[1..ku.len() - 1] {
            cuts.push(vec![
                nz([k, v0 - (v1 - v0) * 0.01]),
                nz([k, v1 + (v1 - v0) * 0.01]),
            ]);
        }
    }
    if kv.len() > 2 {
        for &k in &kv[1..kv.len() - 1] {
            cuts.push(vec![
                nz([u0 - (u1 - u0) * 0.01, k]),
                nz([u1 + (u1 - u0) * 0.01, k]),
            ]);
        }
    }

    let pieces: Vec<Region> = if !cuts.is_empty() {
        let split = split_region_default(&map_region(region, nz), &cuts);
        if split.is_empty() {
            vec![region.clone()]
        } else {
            split.into_iter().map(|r| map_region(&r, dz)).collect()
        }
    } else {
        vec![region.clone()]
    };

    let mut su = 0.0;
    let mut sv = 0.0;
    for a in [0.2, 0.5, 0.8] {
        for b in [0.2, 0.5, 0.8] {
            let d = surface_derivs(s, u0 + (u1 - u0) * a, v0 + (v1 - v0) * b, 1);
            su += length(d[1][0]);
            sv += length(d[0][1]);
        }
    }
    su = (su / 9.0).max(1e-12 * (u1 - u0).abs().max(1.0));
    sv = (sv / 9.0).max(1e-12 * (v1 - v0).abs().max(1.0));

    let fwd = |p: Vec2| -> Vec2 { [(p[0] - u0) * su, (p[1] - v0) * sv] };
    let back = |p: Vec2| -> Vec2 { [u0 + p[0] / su, v0 + p[1] / sv] };

    let min_u = us
        .windows(2)
        .map(|w| (w[1] - w[0]) * su)
        .fold(f64::INFINITY, f64::min);
    let min_v = vs
        .windows(2)
        .map(|w| (w[1] - w[0]) * sv)
        .fold(f64::INFINITY, f64::min);
    let cell = min_u.min(min_v).max(1e-15);
    let eps = cell * 1e-9;

    let prep = |loop_pts: &[Vec2], ccw: bool| -> Vec<Vec2> {
        orient(&clean_loop(&densify_loop(loop_pts, cell * 1.5), eps), ccw)
    };

    let mut grid = Vec::with_capacity(us.len() * vs.len());
    for &u in &us {
        for &v in &vs {
            grid.push(fwd([u, v]));
        }
    }

    let mut out = Vec::new();
    for piece in &pieces {
        let scaled = map_region(piece, fwd);
        let outer = prep(&scaled.outer, true);
        if outer.len() < 3 {
            continue;
        }
        let holes: Vec<Vec<Vec2>> = scaled
            .holes
            .iter()
            .map(|h| prep(h, false))
            .filter(|h| h.len() >= 3)
            .collect();
        let reg = Region {
            outer: outer.clone(),
            holes: holes.clone(),
        };
        let interior: Vec<Vec2> = grid
            .iter()
            .copied()
            .filter(|&p| point_in_region(p, &reg) && dist_to_region_boundary(p, &reg) > cell * 0.3)
            .collect();
        let tri = triangulate_loops(&outer, &holes, &interior);
        for chunk in tri.triangles.chunks_exact(3) {
            out.push([
                back(tri.points[chunk[0]]),
                back(tri.points[chunk[1]]),
                back(tri.points[chunk[2]]),
            ]);
        }
    }
    out
}

fn tri_integrals(s: &SurfaceData, t: &[Vec2; 3], acc: &mut FaceIntegrals) {
    let [a, b, c] = *t;
    let jac = ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs() * 0.5;
    for &[la, lb, lc, w] in &TRI_RULE {
        let u = la * a[0] + lb * b[0] + lc * c[0];
        let v = la * a[1] + lb * b[1] + lc * c[1];
        let d = surface_derivs(s, u, v, 1);
        let p = d[0][0];
        let nrm = cross(d[1][0], d[0][1]);
        let wj = w * jac;
        let da = length(nrm) * wj;
        acc.area += da;
        for k in 0..3 {
            acc.first_area[k] += p[k] * da;
            acc.first_volume[k] += (p[k] * p[k] * nrm[k] * wj) * 0.5;
        }
        acc.volume += (dot(p, nrm) * wj) / 3.0;
    }
}

fn split4(t: &[Vec2; 3]) -> [[Vec2; 3]; 4] {
    let mid = |p: Vec2, q: Vec2| -> Vec2 { [(p[0] + q[0]) * 0.5, (p[1] + q[1]) * 0.5] };
    let [a, b, c] = *t;
    let ab = mid(a, b);
    let bc = mid(b, c);
    let ca = mid(c, a);
    [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
}

/// Area and divergence-theorem volume contribution `(value, error_bound)` over `s` (restricted to `trim` if given).
/// `sign < 0.0` flips the normal direction for volume terms.
pub fn surface_volume_contribution(
    s: &SurfaceData,
    trim: Option<&Region>,
    sign: f64,
) -> (FaceIntegrals, FaceIntegrals) {
    let default_reg;
    let reg = match trim {
        Some(r) => r,
        None => {
            default_reg = default_surface_region(s);
            &default_reg
        }
    };
    let tris = param_triangles(s, reg);
    let mut coarse = FaceIntegrals::default();
    let mut fine = FaceIntegrals::default();
    for t in &tris {
        tri_integrals(s, t, &mut coarse);
        for q in &split4(t) {
            tri_integrals(s, q, &mut fine);
        }
    }
    if sign < 0.0 {
        fine.volume = -fine.volume;
        coarse.volume = -coarse.volume;
        for k in 0..3 {
            fine.first_volume[k] = -fine.first_volume[k];
            coarse.first_volume[k] = -coarse.first_volume[k];
        }
    }
    let mut error = FaceIntegrals::default();
    add_into(&mut error, &fine, 1.0);
    add_into(&mut error, &coarse, -1.0);
    error.area = error.area.abs();
    error.volume = error.volume.abs();
    error.first_area = [
        error.first_area[0].abs(),
        error.first_area[1].abs(),
        error.first_area[2].abs(),
    ];
    error.first_volume = [
        error.first_volume[0].abs(),
        error.first_volume[1].abs(),
        error.first_volume[2].abs(),
    ];
    (fine, error)
}

/// Alias for [`surface_volume_contribution`] matching `ts-nurbs`'s `faceIntegrals`.
#[inline]
pub fn face_integrals(
    s: &SurfaceData,
    region: &Region,
    sign: f64,
) -> (FaceIntegrals, FaceIntegrals) {
    surface_volume_contribution(s, Some(region), sign)
}

/// Sum `(value, error)` pairs across multiple faces.
pub fn sum_integrals(parts: &[(FaceIntegrals, FaceIntegrals)]) -> (FaceIntegrals, FaceIntegrals) {
    let mut val = FaceIntegrals::default();
    let mut err = FaceIntegrals::default();
    for (v, e) in parts {
        add_into(&mut val, v, 1.0);
        add_into(&mut err, e, 1.0);
    }
    (val, err)
}

/// Centroid `m / q` and propagated error bound from `(m, em)` and `(q, eq)`.
pub fn centroid_ratio(m: Vec3, em: Vec3, q: f64, eq: f64) -> (Vec3, Vec3) {
    if q.abs() < 1e-300 {
        return ([0.0; 3], [0.0; 3]);
    }
    let point = [m[0] / q, m[1] / q, m[2] / q];
    let error = [
        (em[0] / q).abs() + ((m[0] * eq) / (q * q)).abs(),
        (em[1] / q).abs() + ((m[1] * eq) / (q * q)).abs(),
        (em[2] / q).abs() + ((m[2] * eq) / (q * q)).abs(),
    ];
    (point, error)
}

/// Area, area error bound, area centroid, and centroid error bound of a single (possibly trimmed) surface.
pub fn surface_area(s: &SurfaceData, trim: Option<&Region>) -> MassProps {
    let (val, err) = surface_volume_contribution(s, trim, 1.0);
    let (centroid, centroid_error) = centroid_ratio(val.first_area, err.first_area, val.area, err.area);
    MassProps {
        value: val.area,
        error: err.area,
        centroid,
        centroid_error,
    }
}

/// Combined area and area centroid across multiple `(surface, trim)` faces.
pub fn surfaces_area(faces: &[(&SurfaceData, Option<&Region>)]) -> MassProps {
    let parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
        .iter()
        .map(|&(s, t)| surface_volume_contribution(s, t, 1.0))
        .collect();
    let (val, err) = sum_integrals(&parts);
    let (centroid, centroid_error) = centroid_ratio(val.first_area, err.first_area, val.area, err.area);
    MassProps {
        value: val.area,
        error: err.area,
        centroid,
        centroid_error,
    }
}

/// Enclosed volume, volume error bound, volume centroid, and centroid error bound of a closed shell
/// given as `(surface, trim, normal_sign)` triples (`normal_sign = 1.0` when `Su × Sv` points outward, `-1.0` inward).
pub fn closed_volume(faces: &[(&SurfaceData, Option<&Region>, f64)]) -> MassProps {
    let parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
        .iter()
        .map(|&(s, t, sign)| surface_volume_contribution(s, t, sign))
        .collect();
    let (val, err) = sum_integrals(&parts);
    let (centroid, centroid_error) =
        centroid_ratio(val.first_volume, err.first_volume, val.volume, err.volume);
    MassProps {
        value: val.volume.abs(),
        error: err.volume,
        centroid,
        centroid_error,
    }
}

/// Enclosed volume and volume centroid of outward-oriented faces (`sign = 1.0` for all faces).
pub fn closed_volume_outward(faces: &[(&SurfaceData, Option<&Region>)]) -> MassProps {
    let signed: Vec<(&SurfaceData, Option<&Region>, f64)> =
        faces.iter().map(|&(s, t)| (s, t, 1.0)).collect();
    closed_volume(&signed)
}

/// Area and centroid of a closed planar curve `c` in the given plane `(origin, x_axis, y_axis)`
/// by Green's theorem with 5-point Gauss-Legendre quadrature on each subdivided knot span.
pub fn planar_curve_area_in_plane(
    c: &CurveData,
    origin: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
) -> MassProps {
    let integrate = |pieces: usize| -> (f64, f64, f64) {
        let [a, b] = curve_domain(c);
        let ks: Vec<f64> = distinct_knots(&c.knots)
            .into_iter()
            .filter(|&k| k >= a && k <= b)
            .collect();
        let mut area_acc = 0.0;
        let mut mx = 0.0;
        let mut my = 0.0;
        for w in ks.windows(2) {
            for j in 0..pieces {
                let t0 = w[0] + ((w[1] - w[0]) * j as f64) / pieces as f64;
                let t1 = w[0] + ((w[1] - w[0]) * (j + 1) as f64) / pieces as f64;
                for &[g, gw] in &GL5 {
                    let t = t0 + (t1 - t0) * g;
                    let derivs = curve_derivs(c, t, 1);
                    let p = derivs[0];
                    let d1 = derivs[1];
                    let rel = sub(p, origin);
                    let px = dot(rel, x_axis);
                    let py = dot(rel, y_axis);
                    let dx = dot(d1, x_axis) * (t1 - t0) * gw;
                    let dy = dot(d1, y_axis) * (t1 - t0) * gw;
                    area_acc += (px * dy - py * dx) * 0.5;
                    mx += (px * px * dy) * 0.5;
                    my -= (py * py * dx) * 0.5;
                }
            }
        }
        (area_acc, mx, my)
    };

    let (fa, fmx, fmy) = integrate(8);
    let (ga, gmx, gmy) = integrate(4);
    let area = fa.abs();
    if area < 1e-300 {
        return MassProps {
            value: 0.0,
            error: (fa - ga).abs(),
            centroid: origin,
            centroid_error: [0.0; 3],
        };
    }
    let cx = fmx / fa;
    let cy = fmy / fa;
    let centroid = add(origin, add(scale(x_axis, cx), scale(y_axis, cy)));
    let ex = if ga.abs() > 1e-300 {
        (cx - gmx / ga).abs()
    } else {
        0.0
    };
    let ey = if ga.abs() > 1e-300 {
        (cy - gmy / ga).abs()
    } else {
        0.0
    };
    let abs_x = [x_axis[0].abs(), x_axis[1].abs(), x_axis[2].abs()];
    let abs_y = [y_axis[0].abs(), y_axis[1].abs(), y_axis[2].abs()];
    let centroid_error = add(scale(abs_x, ex), scale(abs_y, ey));

    MassProps {
        value: area,
        error: (fa - ga).abs(),
        centroid,
        centroid_error,
    }
}

/// Area and centroid of a closed planar 3D curve `c`, automatically detecting its plane within `tol`.
pub fn planar_curve_area(c: &CurveData, tol: f64) -> NurbsResult<MassProps> {
    let [a, b] = curve_domain(c);
    if !is_curve_closed(c) && distance(curve_point(c, a), curve_point(c, b)) > tol {
        return fail_hint(
            "NOT_CLOSED",
            "planar_curve_area: the curve is not closed.",
            "Area requires a closed planar curve.",
        );
    }
    let Some((origin, normal)) = common_plane(&[c], tol) else {
        return fail(
            "NOT_PLANAR",
            format!("planar_curve_area: the curve is not planar within tolerance {tol}."),
        );
    };
    let x_axis = normalize(if normal[0].abs() < 0.9 {
        cross(normal, [1.0, 0.0, 0.0])
    } else {
        cross(normal, [0.0, 1.0, 0.0])
    });
    let y_axis = cross(normal, x_axis);
    Ok(planar_curve_area_in_plane(c, origin, x_axis, y_axis))
}
