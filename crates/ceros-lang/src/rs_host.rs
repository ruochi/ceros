//! Complete `rhinoscriptsyntax` (`rs.*`) host implementation on [`Document`].
//!
//! Supports PascalCase (`rs.AddLoftSrf`), camelCase (`rs.addLoftSrf`), and snake_case
//! (`rs.add_loft_srf`) method and keyword-argument spellings seamlessly across Python and JS/TS.

use std::f64::consts::PI;

use ceros_brep::{
    add_boss_with_fit, add_rib, add_snap_fit_to_solid, boolean_faces, brep_closest_point,
    build_mount, build_snap_fit_solid, cap_planar_holes_faces, chamfer_solid_edges,
    connected_components, curve_probe, curve_through, cut_holes_with_options, cut_pocket_with_fit,
    cut_slot_with_fit, duplicate_edge_curves, extrude_closed_curve_solid, face_intersections,
    face_region, face_sample, face_workplane, fillet_solid_edges, group_shells, is_closed_solid,
    iso_fastener_spec, join_polylines, minimum_distance, naked_edges, object_distance,
    object_probe, offset_surface_solid, outward_signs, parse_color_str, planar_faces,
    project_curve_to_faces, regular_polygon_curve, require_closed, rounded_rect_curve,
    section_faces_with_plane, shell_solid, slot_curve_2d, slot_curve_3d, split_brep_faces,
    trim_brep_faces, trim_brep_with_plane, BooleanOp, CutDepth, EdgeSelector, FaceCoord,
    FaceSelector, FitClass, HoleDiameterSpec, HoleKind, HoleOptions, ModelObject, MountSpec,
    NurbsCurve, NurbsSurface, ObjectAttributes, ObjectProbe, PolySurface, ProcessKind, ProfileSpec,
    SnapFitParams,
};
use ceros_core::arc::{arc_3pt, circle_3pt, make_arc};
use ceros_core::construct::{
    box_from_bounds, box_surfaces, cone_surfaces, cone_surfaces_between_points,
    control_point_curve, cylinder_surfaces, extrude_along, extrude_straight, extrude_to_point,
    helix_curve, line_curve, loft, nurbs_surface_from_points, pipe, plane_surface, polyline_curve,
    rectangle_curve, revolve, sphere_surface, srf_4pt, sweep1, sweep2, thread_surfaces,
    torus_surface, LoftOptions, LoftStyle, Plane,
};
use ceros_core::errors::{fail, fail_hint, NurbsError, NurbsResult};
use ceros_core::fillet::{common_plane, curve_fillet_points, fillet_curves, fillet_surfaces};
use ceros_core::interp::interp_curve;
use ceros_core::intersect::{
    curve_curve_intersection, curve_plane_intersection, curve_surface_intersection,
};
use ceros_core::knot_ops::{
    reverse_curve, split_curve_at_creases, split_surface_at_creases, sub_curve,
};
use ceros_core::knots::rhino_knots;
use ceros_core::massprops::{
    centroid_ratio, face_integrals, planar_curve_area, sum_integrals, FaceIntegrals,
};
use ceros_core::measure::{
    curve_closest_param, curve_curvature, curve_length, curve_length_sub, divide_by_count,
    surface_closest_param, surface_curvature_with_normal,
};
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::offset::{join_curves, offset_curve};
use ceros_core::tessellate::{curve_params, iso_curve_u, iso_curve_v};
use ceros_core::vec::{
    add, cross, distance, dot, length, lerp, normalize, rotate_around, scale, sub, Vec2, Vec3,
};
use ceros_core::xform::{self, Xform};

use crate::document::Document;
use crate::eval::RsHost;
use crate::value::Value;

// ---------------------------------------------------------------- Name & Argument Normalization

#[inline]
fn norm_key(s: &str) -> String {
    s.chars()
        .filter(|&c| c != '_')
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

struct CallArgs<'a> {
    args: &'a [Value],
    kwargs: &'a [(String, Value)],
}

impl<'a> CallArgs<'a> {
    #[inline]
    fn new(args: &'a [Value], kwargs: &'a [(String, Value)]) -> Self {
        Self { args, kwargs }
    }

    fn kw(&self, aliases: &[&str]) -> Option<&'a Value> {
        for &(ref k, ref v) in self.kwargs.iter().rev() {
            let nk = norm_key(k);
            if aliases.iter().any(|&a| nk == norm_key(a)) {
                return Some(v);
            }
        }
        // Also support JS trailing options object `{ union_to: disk, diameter: 22, ... }`
        if let Some(last_arg) = self.args.last() {
            if !is_plane_map(last_arg) {
                if let Value::Map(entries) = last_arg {
                    for &(ref k, ref v) in entries.iter().rev() {
                        let nk = norm_key(k);
                        if aliases.iter().any(|&a| nk == norm_key(a)) {
                            return Some(v);
                        }
                    }
                }
            }
        }
        None
    }

    fn raw(&self, index: usize, aliases: &[&str]) -> Option<&'a Value> {
        self.kw(aliases).or_else(|| self.args.get(index))
    }

    fn opt(&self, index: usize, aliases: &[&str]) -> Option<&'a Value> {
        match self.raw(index, aliases) {
            Some(Value::Null) | None => None,
            Some(v) => Some(v),
        }
    }

    fn req(
        &self,
        index: usize,
        aliases: &[&str],
        fn_name: &str,
        what: &str,
    ) -> NurbsResult<&'a Value> {
        self.raw(index, aliases).ok_or_else(|| {
            NurbsError::new(
                "MISSING_ARG",
                format!("{fn_name}: missing required argument `{what}`."),
            )
        })
    }
}

// ---------------------------------------------------------------- Coercion Helpers

fn to_number(v: &Value, what: &str) -> NurbsResult<f64> {
    match v.as_f64() {
        Some(n) if n.is_finite() => Ok(n),
        _ => fail(
            "BAD_NUMBER",
            format!("{what}: expected a finite number, got {v}."),
        ),
    }
}

fn to_positive(v: &Value, what: &str) -> NurbsResult<f64> {
    let n = to_number(v, what)?;
    if !(n > 0.0) {
        return fail("BAD_NUMBER", format!("{what}: must be > 0, got {n}."));
    }
    Ok(n)
}

fn to_bool(v: &Value, what: &str) -> NurbsResult<bool> {
    v.coerce_bool().ok_or_else(|| {
        NurbsError::new(
            "BAD_BOOL",
            format!("{what}: expected a boolean, got {v}."),
        )
    })
}

fn to_point(v: &Value, what: &str) -> NurbsResult<Vec3> {
    v.as_vec3().ok_or_else(|| {
        NurbsError::with_hint(
            "BAD_POINT",
            format!("{what}: expected a point like [x, y, z], got {v}."),
            "Use [x, y, z] number arrays.",
        )
    })
}

fn to_points(v: &Value, what: &str, min_len: usize) -> NurbsResult<Vec<Vec3>> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::new(
            "BAD_POINTS",
            format!("{what}: expected an array of points, got {}.", v.type_name()),
        )
    })?;
    if items.len() < min_len {
        return fail(
            "TOO_FEW_POINTS",
            format!(
                "{what}: need at least {min_len} points, got {}.",
                items.len()
            ),
        );
    }
    let mut out = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        out.push(to_point(item, &format!("{what}[{i}]"))?);
    }
    Ok(out)
}

fn to_uv(v: &Value, what: &str) -> NurbsResult<Vec2> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::new(
            "BAD_PARAMETER",
            format!("{what}: expected [u, v], got {v}."),
        )
    })?;
    if items.len() < 2 {
        return fail(
            "BAD_PARAMETER",
            format!("{what}: expected [u, v], got {v}."),
        );
    }
    Ok([to_number(&items[0], "u")?, to_number(&items[1], "v")?])
}

fn to_f64_vec(v: &Value, what: &str) -> NurbsResult<Vec<f64>> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::new(
            "BAD_NUMBERS",
            format!("{what}: expected an array of numbers, got {}.", v.type_name()),
        )
    })?;
    items
        .iter()
        .enumerate()
        .map(|(i, x)| to_number(x, &format!("{what}[{i}]")))
        .collect()
}

fn to_number_or_vec(v: &Value, what: &str) -> NurbsResult<Vec<f64>> {
    if let Some(n) = v.as_f64() {
        if !n.is_finite() {
            return fail("BAD_NUMBER", format!("{what}: expected finite number."));
        }
        Ok(vec![n])
    } else {
        to_f64_vec(v, what)
    }
}

fn vec3_val(p: Vec3) -> Value {
    Value::List(vec![
        Value::Number(p[0]),
        Value::Number(p[1]),
        Value::Number(p[2]),
    ])
}

fn vec2_val(p: Vec2) -> Value {
    Value::List(vec![Value::Number(p[0]), Value::Number(p[1])])
}

fn plane_to_val(pl: &Plane) -> Value {
    Value::Map(vec![
        ("origin".to_string(), vec3_val(pl.origin)),
        ("xAxis".to_string(), vec3_val(pl.x_axis)),
        ("yAxis".to_string(), vec3_val(pl.y_axis)),
        ("zAxis".to_string(), vec3_val(pl.z_axis)),
        ("Origin".to_string(), vec3_val(pl.origin)),
        ("XAxis".to_string(), vec3_val(pl.x_axis)),
        ("YAxis".to_string(), vec3_val(pl.y_axis)),
        ("ZAxis".to_string(), vec3_val(pl.z_axis)),
    ])
}

fn is_plane_map(v: &Value) -> bool {
    matches!(v, Value::Map(_))
        && ((v.get("origin").is_some() && v.get("xAxis").is_some() && v.get("yAxis").is_some())
            || (v.get("Origin").is_some() && v.get("XAxis").is_some() && v.get("YAxis").is_some())
            || (v.get("origin").is_some()
                && v.get("x_axis").is_some()
                && v.get("y_axis").is_some()))
}

fn to_plane(v: Option<&Value>, what: &str) -> NurbsResult<Plane> {
    let Some(val) = v else {
        return Ok(Plane::world_xy());
    };
    if val.is_null() {
        return Ok(Plane::world_xy());
    }
    if is_plane_map(val) {
        let o = val
            .get("origin")
            .or_else(|| val.get("Origin"))
            .unwrap();
        let x = val
            .get("xAxis")
            .or_else(|| val.get("XAxis"))
            .or_else(|| val.get("x_axis"))
            .unwrap();
        let y = val
            .get("yAxis")
            .or_else(|| val.get("YAxis"))
            .or_else(|| val.get("y_axis"))
            .unwrap();
        return Plane::new(
            to_point(o, "plane origin")?,
            to_point(x, "plane xAxis")?,
            to_point(y, "plane yAxis")?,
        );
    }
    let origin = to_point(val, what)?;
    Ok(Plane {
        origin,
        ..Plane::world_xy()
    })
}

/// Resolve a single object reference (`Str`, `ObjectRef`, or 1-element `List`), matching ID or name.
fn resolve_object_id(doc: &Document, v: &Value, what: &str) -> NurbsResult<String> {
    match v {
        Value::List(items) => {
            if items.len() != 1 {
                return fail_hint(
                    "BAD_OBJECT",
                    format!(
                        "{what}: expected one object, got a list of {}.",
                        items.len()
                    ),
                    "Pass a single element, e.g. list[0].",
                );
            }
            resolve_object_id(doc, &items[0], what)
        }
        Value::Str(s) | Value::ObjectRef(s) => {
            let obj = doc.lookup(s).ok_or_else(|| {
                NurbsError::with_hint(
                    "NOT_FOUND",
                    format!("{what}: no object with id \"{s}\" in the document."),
                    "It may have been deleted.",
                )
            })?;
            Ok(obj.id().to_string())
        }
        _ => fail(
            "BAD_OBJECT",
            format!("{what}: expected a curve, surface, polysurface or object id."),
        ),
    }
}

/// Try to resolve `v` gently without failing (for `isObject` / `isCurve` / `isSurface` / `isPolysurface`).
fn try_resolve_obj<'a>(doc: &'a Document, v: &Value) -> Option<&'a ModelObject> {
    match v {
        Value::List(items) if items.len() == 1 => try_resolve_obj(doc, &items[0]),
        Value::Str(s) | Value::ObjectRef(s) => doc.lookup(s),
        _ => None,
    }
}

/// True if `v` looks like an object reference (or list of object references) rather than a plane/point/bool.
fn looks_like_object_ref(v: &Value) -> bool {
    match v {
        Value::Str(_) | Value::ObjectRef(_) => true,
        Value::List(items) => {
            !items.is_empty() && items.iter().all(looks_like_object_ref)
        }
        _ => false,
    }
}

/// Resolve either a single object ref or a list of object refs into canonical document IDs.
fn resolve_object_id_list(doc: &Document, v: &Value, what: &str) -> NurbsResult<Vec<String>> {
    match v {
        Value::List(items) => {
            let mut out = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                out.push(resolve_object_id(doc, item, &format!("{what}[{i}]"))?);
            }
            Ok(out)
        }
        _ => Ok(vec![resolve_object_id(doc, v, what)?]),
    }
}

fn get_curve(doc: &Document, v: &Value, what: &str) -> NurbsResult<NurbsCurve> {
    let id = resolve_object_id(doc, v, what)?;
    match doc.lookup(&id).unwrap() {
        ModelObject::Curve(c) => Ok(c.clone()),
        other => fail(
            "NOT_A_CURVE",
            format!("{what}: expected a curve, got a {}.", other.kind()),
        ),
    }
}

fn get_curves(
    doc: &Document,
    v: &Value,
    what: &str,
    min_len: usize,
) -> NurbsResult<Vec<NurbsCurve>> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::new("BAD_CURVES", format!("{what}: expected an array of curves."))
    })?;
    if items.len() < min_len {
        return fail(
            "TOO_FEW_CURVES",
            format!("{what}: need at least {min_len} curves, got {}.", items.len()),
        );
    }
    items
        .iter()
        .enumerate()
        .map(|(i, r)| get_curve(doc, r, &format!("{what}[{i}]")))
        .collect()
}

fn get_single_surface(doc: &Document, v: &Value, what: &str) -> NurbsResult<(String, NurbsSurface)> {
    let id = resolve_object_id(doc, v, what)?;
    match doc.lookup(&id).unwrap() {
        ModelObject::Surface(s) => Ok((id, s.clone())),
        ModelObject::PolySurface(p) if p.surfaces.len() == 1 => Ok((id, p.surfaces[0].clone())),
        other => fail_hint(
            "NOT_A_SURFACE",
            format!("{what}: expected a surface, got a {}.", other.kind()),
            "Pass a single surface or explode the polysurface first.",
        ),
    }
}

fn get_faces(doc: &Document, v: &Value, what: &str) -> NurbsResult<(String, Vec<NurbsSurface>, ObjectAttributes)> {
    let id = resolve_object_id(doc, v, what)?;
    let obj = doc.lookup(&id).unwrap();
    let faces = match obj {
        ModelObject::Surface(s) => vec![s.clone()],
        ModelObject::PolySurface(p) => p.surfaces.clone(),
        ModelObject::Curve(_) => {
            return fail(
                "NOT_A_SURFACE",
                format!("{what}: expected a surface or polysurface, got a curve."),
            );
        }
    };
    Ok((id, faces, obj.attributes().clone()))
}

fn register_surface_data(
    doc: &mut Document,
    data: ceros_core::SurfaceData,
) -> NurbsResult<String> {
    let pieces = split_surface_at_creases(&data);
    register_surfaces_as_obj(doc, pieces)
}

fn register_surfaces_as_obj(
    doc: &mut Document,
    surfaces: Vec<ceros_core::SurfaceData>,
) -> NurbsResult<String> {
    let mut faces = Vec::with_capacity(surfaces.len());
    for (i, sd) in surfaces.into_iter().enumerate() {
        faces.push(NurbsSurface::new(format!("face-{i}"), sd)?);
    }
    let obj = ModelObject::from_faces(String::new(), faces, ObjectAttributes::default())?;
    Ok(doc.register(obj))
}

fn parse_color_arg(v: &Value, what: &str) -> NurbsResult<[u8; 3]> {
    if let Some(s) = v.as_str() {
        return parse_color_str(s).ok_or_else(|| {
            NurbsError::with_hint(
                "BAD_COLOR",
                format!("{what}: unknown color string \"{s}\"."),
                "Use #RRGGBB hex or a color/material name like \"steel\", \"copper\", \"blue\", or [r, g, b].",
            )
        });
    }
    if let Some(items) = v.as_list() {
        if items.len() >= 3 {
            let r = to_number(&items[0], "color r")?.round().clamp(0.0, 255.0) as u8;
            let g = to_number(&items[1], "color g")?.round().clamp(0.0, 255.0) as u8;
            let b = to_number(&items[2], "color b")?.round().clamp(0.0, 255.0) as u8;
            return Ok([r, g, b]);
        }
    }
    fail(
        "BAD_COLOR",
        format!("{what}: expected [r, g, b] or color name/hex string, got {v}."),
    )
}

fn parse_edge_selectors(v: Option<&Value>, what: &str) -> NurbsResult<Vec<EdgeSelector>> {
    let Some(val) = v else {
        return Ok(vec![EdgeSelector::All]);
    };
    match val {
        Value::Null => Ok(vec![EdgeSelector::All]),
        Value::Number(_) => {
            let i = val.as_usize().ok_or_else(|| {
                NurbsError::new(
                    "BAD_EDGE",
                    format!("{what}: edge index must be a non-negative integer, got {val}."),
                )
            })?;
            Ok(vec![EdgeSelector::Index(i)])
        }
        Value::Str(s) | Value::ObjectRef(s) => Ok(vec![EdgeSelector::Semantic(s.clone())]),
        Value::Map(_) => Ok(vec![EdgeSelector::Point(to_point(val, what)?)]),
        Value::List(items) => {
            if items.is_empty() {
                return Ok(vec![EdgeSelector::All]);
            }
            // Note: following `ts-nurbs`, a flat integer list `[0, 1, 2]` selects edge indices 0, 1, 2,
            // whereas points are passed as `[[x, y, z], ...]`. However, if a 3-number list has fractional
            // or negative floats (cannot be edge indices), treat it as a single 3D point `[x, y, z]`!
            if (items.len() == 2 || items.len() == 3)
                && items.iter().all(|x| x.as_f64().is_some())
                && items.iter().any(|x| x.as_usize().is_none())
            {
                return Ok(vec![EdgeSelector::Point(to_point(val, what)?)]);
            }

            let mut out = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                match item {
                    Value::Number(_) => {
                        let idx = item.as_usize().ok_or_else(|| {
                            NurbsError::new(
                                "BAD_EDGE",
                                format!("{what}[{i}]: edge index must be a non-negative integer, got {item}."),
                            )
                        })?;
                        out.push(EdgeSelector::Index(idx));
                    }
                    Value::Str(s) | Value::ObjectRef(s) => {
                        out.push(EdgeSelector::Semantic(s.clone()));
                    }
                    Value::List(_) | Value::Map(_) => {
                        out.push(EdgeSelector::Point(to_point(
                            item,
                            &format!("{what}[{i}]"),
                        )?));
                    }
                    _ => {
                        return fail(
                            "BAD_EDGE",
                            format!(
                                "{what}[{i}]: expected edge index, [x, y, z] point, or semantic selector string."
                            ),
                        );
                    }
                }
            }
            Ok(out)
        }
        _ => fail(
            "BAD_EDGE",
            format!("{what}: expected edge index, point, semantic string, or null."),
        ),
    }
}

fn parse_face_selectors(v: Option<&Value>, what: &str) -> NurbsResult<Vec<FaceSelector>> {
    let Some(val) = v else {
        return Ok(Vec::new());
    };
    match val {
        Value::Null => Ok(Vec::new()),
        Value::Number(_) => {
            let i = val.as_usize().ok_or_else(|| {
                NurbsError::new(
                    "BAD_FACE",
                    format!("{what}: face index must be a non-negative integer, got {val}."),
                )
            })?;
            Ok(vec![FaceSelector::Index(i)])
        }
        Value::Str(s) | Value::ObjectRef(s) => Ok(vec![FaceSelector::Semantic(s.clone())]),
        Value::Map(_) => Ok(vec![FaceSelector::Point(to_point(val, what)?)]),
        Value::List(items) => {
            if items.is_empty() {
                return Ok(Vec::new());
            }
            if (items.len() == 2 || items.len() == 3)
                && items.iter().all(|x| x.as_f64().is_some())
                && items.iter().any(|x| x.as_usize().is_none())
            {
                return Ok(vec![FaceSelector::Point(to_point(val, what)?)]);
            }
            let mut out = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                match item {
                    Value::Number(_) => {
                        let idx = item.as_usize().ok_or_else(|| {
                            NurbsError::new(
                                "BAD_FACE",
                                format!(
                                    "{what}[{i}]: face index must be a non-negative integer, got {item}."
                                ),
                            )
                        })?;
                        out.push(FaceSelector::Index(idx));
                    }
                    Value::Str(s) | Value::ObjectRef(s) => {
                        out.push(FaceSelector::Semantic(s.clone()));
                    }
                    Value::List(_) | Value::Map(_) => {
                        out.push(FaceSelector::Point(to_point(
                            item,
                            &format!("{what}[{i}]"),
                        )?));
                    }
                    _ => {
                        return fail(
                            "BAD_FACE",
                            format!(
                                "{what}[{i}]: expected face index, [x, y, z] point, or semantic selector string."
                            ),
                        );
                    }
                }
            }
            Ok(out)
        }
        _ => fail(
            "BAD_FACE",
            format!("{what}: expected face index, [x, y, z] point, semantic string, None, or list."),
        ),
    }
}

fn tol_or_doc(doc: &Document, v: Option<&Value>) -> NurbsResult<f64> {
    match v {
        None | Some(Value::Null) => Ok(doc.tolerance()),
        Some(val) => {
            let t = to_number(val, "tolerance")?;
            Ok(if t > 0.0 { t } else { doc.tolerance() })
        }
    }
}

// ---------------------------------------------------------------- RsHost Dispatch on Document

impl RsHost for Document {
    fn call(&mut self, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> NurbsResult<Value> {
        let ca = CallArgs::new(args, kwargs);
        let key = norm_key(name);

        match key.as_str() {
            // ================================================================ 1. Curves
            "addline" => {
                let a = to_point(ca.req(0, &["start", "p0"], name, "start")?, "addLine start")?;
                let b = to_point(ca.req(1, &["end", "p1"], name, "end")?, "addLine end")?;
                let crv = NurbsCurve::new(String::new(), line_curve(a, b)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addpolyline" => {
                let pts = to_points(
                    ca.req(0, &["points"], name, "points")?,
                    "addPolyline points",
                    2,
                )?;
                let closed = ca
                    .opt(1, &["closed"])
                    .map(|v| to_bool(v, "closed"))
                    .transpose()?
                    .unwrap_or(false);
                let mut pts_vec = pts;
                if closed && pts_vec.len() >= 2 && distance(pts_vec[0], *pts_vec.last().unwrap()) > 1e-12 {
                    let first = pts_vec[0];
                    pts_vec.push(first);
                }
                let crv = NurbsCurve::new(String::new(), polyline_curve(&pts_vec)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addcurve" => {
                let pts = to_points(
                    ca.req(0, &["points"], name, "points")?,
                    "addCurve points",
                    2,
                )?;
                let deg = ca
                    .opt(1, &["degree"])
                    .map(|v| to_number(v, "addCurve degree"))
                    .transpose()?
                    .map(|d| d.round().max(1.0) as usize)
                    .unwrap_or(3)
                    .min(pts.len() - 1);
                let crv = NurbsCurve::new(String::new(), control_point_curve(&pts, deg)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addinterpcurve" => {
                let pts = to_points(
                    ca.req(0, &["points"], name, "points")?,
                    "addInterpCurve points",
                    2,
                )?;
                let deg = ca
                    .opt(1, &["degree"])
                    .map(|v| to_number(v, "degree"))
                    .transpose()?
                    .map(|d| d.round().max(1.0) as usize)
                    .unwrap_or(3);
                let ks = ca
                    .opt(2, &["knotstyle"])
                    .map(|v| to_number(v, "knotStyle"))
                    .transpose()?
                    .map(|k| k.round() as i64)
                    .unwrap_or(0);
                if ca.opt(3, &["starttangent"]).is_some() || ca.opt(4, &["endtangent"]).is_some() {
                    return fail_hint(
                        "UNSUPPORTED",
                        "addInterpCurve: start/end tangents are not supported yet.",
                        "Omit the tangent arguments.",
                    );
                }
                if !(0..=2).contains(&ks) {
                    return fail_hint(
                        "UNSUPPORTED",
                        format!("addInterpCurve: knotStyle {ks} is not supported."),
                        "Use 0, 1 or 2.",
                    );
                }
                let data = interp_curve(&pts, deg, ks as u8)?;
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addcircle" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane", "center", "planeorcenter"], name, "plane")?),
                    "addCircle plane",
                )?;
                let r = to_positive(ca.req(1, &["radius"], name, "radius")?, "addCircle radius")?;
                let data = make_arc(pl.origin, pl.x_axis, pl.y_axis, r, r, 0.0, 2.0 * PI);
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addcircle3pt" => {
                let a = to_point(ca.req(0, &["first"], name, "first")?, "first")?;
                let b = to_point(ca.req(1, &["second"], name, "second")?, "second")?;
                let c = to_point(ca.req(2, &["third"], name, "third")?, "third")?;
                let crv = NurbsCurve::new(String::new(), circle_3pt(a, b, c)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addarc" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "addArc plane",
                )?;
                let r = to_positive(ca.req(1, &["radius"], name, "radius")?, "addArc radius")?;
                let angle_deg = to_number(
                    ca.req(2, &["angledegrees", "angle"], name, "angleDegrees")?,
                    "addArc angleDegrees",
                )?;
                let sweep = angle_deg.to_radians();
                if !(sweep > 0.0 && sweep <= 2.0 * PI + 1e-12) {
                    return fail(
                        "BAD_ANGLE",
                        format!("addArc: angle must be in (0, 360], got {angle_deg}."),
                    );
                }
                let data = make_arc(
                    pl.origin,
                    pl.x_axis,
                    pl.y_axis,
                    r,
                    r,
                    0.0,
                    sweep.min(2.0 * PI),
                );
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addarc3pt" => {
                let a = to_point(ca.req(0, &["start"], name, "start")?, "start")?;
                let b = to_point(ca.req(1, &["end"], name, "end")?, "end")?;
                let m = to_point(ca.req(2, &["pointonarc", "mid"], name, "pointOnArc")?, "pointOnArc")?;
                let crv = NurbsCurve::new(String::new(), arc_3pt(a, b, m)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addellipse" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "addEllipse plane",
                )?;
                let rx = to_positive(ca.req(1, &["radiusx", "rx"], name, "radiusX")?, "addEllipse radiusX")?;
                let ry = to_positive(ca.req(2, &["radiusy", "ry"], name, "radiusY")?, "addEllipse radiusY")?;
                let data = make_arc(pl.origin, pl.x_axis, pl.y_axis, rx, ry, 0.0, 2.0 * PI);
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addrectangle" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "addRectangle plane",
                )?;
                let w = to_number(ca.req(1, &["width"], name, "width")?, "addRectangle width")?;
                let h = to_number(ca.req(2, &["height"], name, "height")?, "addRectangle height")?;
                let crv = NurbsCurve::new(String::new(), rectangle_curve(&pl, w, h)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addnurbscurve" => {
                let pts = to_points(
                    ca.req(0, &["points"], name, "points")?,
                    "addNurbsCurve points",
                    2,
                )?;
                let knots = to_f64_vec(
                    ca.req(1, &["knots"], name, "knots")?,
                    "addNurbsCurve knots",
                )?;
                let deg = to_number(ca.req(2, &["degree"], name, "degree")?, "degree")?.round() as usize;
                let weights = ca
                    .opt(3, &["weights"])
                    .map(|v| to_f64_vec(v, "addNurbsCurve weights"))
                    .transpose()?;
                let crv = NurbsCurve::from_points(
                    String::new(),
                    &pts,
                    deg,
                    &knots,
                    weights.as_deref(),
                )?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "trimcurve" => {
                let c = get_curve(self, ca.req(0, &["curve", "curveid"], name, "curve")?, "trimCurve curve")?;
                let interval = to_f64_vec(
                    ca.req(1, &["interval"], name, "interval")?,
                    "trimCurve interval",
                )?;
                if interval.len() < 2 {
                    return fail("BAD_INTERVAL", "trimCurve: interval must have [t0, t1].");
                }
                let delete_input = ca
                    .opt(2, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(true);
                let [d0, d1] = c.domain();
                let t0 = d0.max(interval[0]);
                let t1 = d1.min(interval[1]);
                if !(t1 - t0 > 1e-12 * (d1 - d0).max(1.0)) {
                    return fail_hint(
                        "BAD_INTERVAL",
                        format!(
                            "trimCurve: interval [{}, {}] leaves nothing of the domain [{d0}, {d1}].",
                            interval[0], interval[1]
                        ),
                        "Pass [t0, t1] with t0 < t1; wrapping across a closed curve's seam is not supported.",
                    );
                }
                let mut out = NurbsCurve::new(String::new(), sub_curve(&c.data, t0, t1))?;
                out.attributes = c.attributes.clone();
                let id = self.register(ModelObject::Curve(out));
                if delete_input {
                    self.unregister(&c.id);
                }
                Ok(Value::ObjectRef(id))
            }
            "reversecurve" => {
                let cid = resolve_object_id(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "reverseCurve curve",
                )?;
                match self.lookup_mut(&cid).unwrap() {
                    ModelObject::Curve(c) => {
                        c.reverse();
                        Ok(Value::Bool(true))
                    }
                    other => fail(
                        "NOT_A_CURVE",
                        format!("reverseCurve: expected a curve, got a {}.", other.kind()),
                    ),
                }
            }
            "addcontrolpolygon" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "addControlPolygon",
                )?;
                let pts = c.points();
                let poly = NurbsCurve::new(String::new(), polyline_curve(&pts)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(poly))))
            }

            // ================================================================ 2. Surfaces & Primitives
            "addsrfpt" => {
                let pts = to_points(
                    ca.req(0, &["points"], name, "points")?,
                    "addSrfPt points",
                    3,
                )?;
                let id = register_surface_data(self, srf_4pt(&pts)?)?;
                Ok(Value::ObjectRef(id))
            }
            "addplanesurface" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "addPlaneSurface plane",
                )?;
                let u = to_number(ca.req(1, &["udir", "u"], name, "uDir")?, "addPlaneSurface uDir")?;
                let v = to_number(ca.req(2, &["vdir", "v"], name, "vDir")?, "addPlaneSurface vDir")?;
                let id = register_surface_data(self, plane_surface(&pl, u, v)?)?;
                Ok(Value::ObjectRef(id))
            }
            "addnurbssurface" => {
                let pc = to_f64_vec(
                    ca.req(0, &["pointcount"], name, "pointCount")?,
                    "pointCount",
                )?;
                if pc.len() < 2 {
                    return fail("BAD_POINT_COUNT", "addNurbsSurface: pointCount must be [nu, nv].");
                }
                let (nu, nv) = (pc[0].round() as usize, pc[1].round() as usize);
                let pts = to_points(
                    ca.req(1, &["points"], name, "points")?,
                    "addNurbsSurface points",
                    1,
                )?;
                let ku = to_f64_vec(ca.req(2, &["knotsu"], name, "knotsU")?, "knotsU")?;
                let kv = to_f64_vec(ca.req(3, &["knotsv"], name, "knotsV")?, "knotsV")?;
                let deg = to_f64_vec(ca.req(4, &["degree"], name, "degree")?, "degree")?;
                if deg.len() < 2 {
                    return fail("BAD_DEGREE", "addNurbsSurface: degree must be [du, dv].");
                }
                let (du, dv) = (deg[0].round() as usize, deg[1].round() as usize);
                let weights = ca
                    .opt(5, &["weights"])
                    .map(|v| to_f64_vec(v, "weights"))
                    .transpose()?;
                let data = nurbs_surface_from_points(
                    nu,
                    nv,
                    &pts,
                    &ku,
                    &kv,
                    du,
                    dv,
                    weights.as_deref(),
                )?;
                let id = register_surface_data(self, data)?;
                Ok(Value::ObjectRef(id))
            }
            "addloftsrf" => {
                let crvs = get_curves(
                    self,
                    ca.req(0, &["objectids", "curves"], name, "objectIds")?,
                    "addLoftSrf objectIds",
                    2,
                )?;
                if ca.opt(1, &["start"]).is_some() || ca.opt(2, &["end"]).is_some() {
                    return fail_hint(
                        "UNSUPPORTED",
                        "addLoftSrf: start / end points are not supported yet.",
                        "Pass None/undefined for start and end.",
                    );
                }
                let loft_type_val = ca.opt(3, &["lofttype", "type"]);
                let closed = ca
                    .opt(6, &["closed"])
                    .map(|v| to_bool(v, "closed"))
                    .transpose()?
                    .unwrap_or(false);

                let (style, degree) = match loft_type_val {
                    None => (LoftStyle::Chord, 3usize),
                    Some(v) => {
                        let type_name = if let Some(n) = v.as_i64() {
                            match n {
                                0 => "normal",
                                1 => "loose",
                                2 => "straight",
                                3 => "tight",
                                4 => "developable",
                                5 => "uniform",
                                _ => {
                                    return fail_hint(
                                        "BAD_LOFT_TYPE",
                                        format!("addLoftSrf: unknown loftType {n}."),
                                        "Use 0-5 or a name such as \"normal\".",
                                    );
                                }
                            }
                        } else if let Some(s) = v.as_str() {
                            s
                        } else {
                            return fail("BAD_LOFT_TYPE", "addLoftSrf: invalid loftType.");
                        };
                        match type_name.to_ascii_lowercase().as_str() {
                            "normal" => (LoftStyle::Chord, 3),
                            "loose" => (LoftStyle::Loose, 3),
                            "straight" => (LoftStyle::Chord, 1),
                            "tight" => (LoftStyle::Centripetal, 3),
                            "uniform" => (LoftStyle::Uniform, 3),
                            "developable" => {
                                return fail(
                                    "UNSUPPORTED",
                                    "addLoftSrf: developable loft is not supported yet.",
                                );
                            }
                            other => {
                                return fail_hint(
                                    "BAD_LOFT_TYPE",
                                    format!("addLoftSrf: unknown loftType \"{other}\"."),
                                    "Use 0-5 or a name such as \"normal\".",
                                );
                            }
                        }
                    }
                };

                let sections: Vec<ceros_core::CurveData> =
                    crvs.into_iter().map(|c| c.data).collect();
                let data = loft(
                    &sections,
                    LoftOptions {
                        degree,
                        style,
                        closed,
                    },
                )?;
                let id = register_surface_data(self, data)?;
                Ok(Value::List(vec![Value::ObjectRef(id)]))
            }
            "addrevsrf" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid", "profile"], name, "curve")?,
                    "addRevSrf curve",
                )?;
                let axis_pts = to_points(
                    ca.req(1, &["axis"], name, "axis")?,
                    "addRevSrf axis",
                    2,
                )?;
                let start_deg = ca
                    .opt(2, &["startangle"])
                    .map(|v| to_number(v, "startAngle"))
                    .transpose()?
                    .unwrap_or(0.0);
                let end_deg = ca
                    .opt(3, &["endangle"])
                    .map(|v| to_number(v, "endAngle"))
                    .transpose()?
                    .unwrap_or(360.0);
                let data = revolve(
                    &c.data,
                    axis_pts[0],
                    axis_pts[1],
                    start_deg.to_radians(),
                    end_deg.to_radians(),
                )?;
                let id = register_surface_data(self, data)?;
                Ok(Value::ObjectRef(id))
            }
            "extrudecurvestraight" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "extrudeCurveStraight curve",
                )?;
                let p0 = to_point(
                    ca.req(1, &["startpoint", "start"], name, "startPoint")?,
                    "startPoint",
                )?;
                let p1 = to_point(
                    ca.req(2, &["endpoint", "end"], name, "endPoint")?,
                    "endPoint",
                )?;
                let dir = sub(p1, p0);
                let id = register_surface_data(self, extrude_straight(&c.data, dir)?)?;
                Ok(Value::ObjectRef(id))
            }
            "extrudecurvepoint" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "extrudeCurvePoint curve",
                )?;
                let apex = to_point(
                    ca.req(1, &["point", "apex"], name, "point")?,
                    "extrudeCurvePoint point",
                )?;
                let id = register_surface_data(self, extrude_to_point(&c.data, apex))?;
                Ok(Value::ObjectRef(id))
            }
            "extrudecurve" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "extrudeCurve curve",
                )?;
                let p = get_curve(
                    self,
                    ca.req(1, &["path", "pathid"], name, "path")?,
                    "extrudeCurve path",
                )?;
                let id = register_surface_data(self, extrude_along(&c.data, &p.data))?;
                Ok(Value::ObjectRef(id))
            }
            "addsweep1" => {
                let rail = get_curve(
                    self,
                    ca.req(0, &["rail"], name, "rail")?,
                    "addSweep1 rail",
                )?;
                let shapes_val = ca.req(1, &["shapes"], name, "shapes")?;
                let shape_ids = resolve_object_id_list(self, shapes_val, "addSweep1 shapes")?;
                if shape_ids.is_empty() {
                    return fail("TOO_FEW_CURVES", "addSweep1: need at least 1 shape curve.");
                }
                let mut shapes = Vec::with_capacity(shape_ids.len());
                for sid in shape_ids {
                    match self.lookup(&sid).unwrap() {
                        ModelObject::Curve(c) => shapes.push(c.data.clone()),
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!("addSweep1: expected curve shape, got {}.", other.kind()),
                            );
                        }
                    }
                }
                let closed = ca
                    .opt(2, &["closed"])
                    .map(|v| to_bool(v, "closed"))
                    .transpose()?
                    .unwrap_or(false);
                if closed {
                    return fail("UNSUPPORTED", "addSweep1: closed sweeps are not supported yet.");
                }
                let id = register_surface_data(self, sweep1(&rail.data, &shapes)?)?;
                Ok(Value::List(vec![Value::ObjectRef(id)]))
            }
            "addsweep2" => {
                // Support both `rs.AddSweep2([rail1, rail2], shapes, closed=False)`
                // and `rs.AddSweep2(rail1, rail2, shapes, closed=False)`.
                let first = ca.req(0, &["rails", "rail1"], name, "rails")?;
                let (r1, r2, shapes_val, closed_opt) = if let Some(list) = first.as_list() {
                    if list.len() == 2 {
                        let c1 = get_curve(self, &list[0], "addSweep2 rails[0]")?;
                        let c2 = get_curve(self, &list[1], "addSweep2 rails[1]")?;
                        let sv = ca.req(1, &["shapes"], name, "shapes")?;
                        let cl = ca.opt(2, &["closed"]);
                        (c1, c2, sv, cl)
                    } else if list.len() == 1 {
                        let c1 = get_curve(self, &list[0], "addSweep2 rail1")?;
                        let c2 = get_curve(
                            self,
                            ca.req(1, &["rail2"], name, "rail2")?,
                            "addSweep2 rail2",
                        )?;
                        let sv = ca.req(2, &["shapes"], name, "shapes")?;
                        let cl = ca.opt(3, &["closed"]);
                        (c1, c2, sv, cl)
                    } else {
                        return fail(
                            "BAD_RAILS",
                            format!("addSweep2: expected exactly 2 rail curves, got {}.", list.len()),
                        );
                    }
                } else {
                    let c1 = get_curve(self, first, "addSweep2 rail1")?;
                    let c2 = get_curve(
                        self,
                        ca.req(1, &["rail2"], name, "rail2")?,
                        "addSweep2 rail2",
                    )?;
                    let sv = ca.req(2, &["shapes"], name, "shapes")?;
                    let cl = ca.opt(3, &["closed"]);
                    (c1, c2, sv, cl)
                };

                let shape_ids = resolve_object_id_list(self, shapes_val, "addSweep2 shapes")?;
                if shape_ids.is_empty() {
                    return fail("TOO_FEW_CURVES", "addSweep2: need at least 1 shape curve.");
                }
                let mut shapes = Vec::with_capacity(shape_ids.len());
                for sid in shape_ids {
                    match self.lookup(&sid).unwrap() {
                        ModelObject::Curve(c) => shapes.push(c.data.clone()),
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!("addSweep2: expected curve shape, got {}.", other.kind()),
                            );
                        }
                    }
                }
                let closed = closed_opt
                    .map(|v| to_bool(v, "closed"))
                    .transpose()?
                    .unwrap_or(false);
                let id = register_surface_data(self, sweep2(&r1.data, &r2.data, &shapes, closed)?)?;
                Ok(Value::List(vec![Value::ObjectRef(id)]))
            }
            "addhelix" | "addspiral" => {
                let start = to_point(
                    ca.req(0, &["start", "axisstart", "origin"], name, "axisStart")?,
                    "addHelix axisStart",
                )?;
                let dir = to_point(
                    ca.req(1, &["axis", "direction", "axisdir"], name, "axisDir")?,
                    "addHelix axisDir",
                )?;
                let height = to_number(
                    ca.req(2, &["height", "length"], name, "height")?,
                    "addHelix height",
                )?;
                let turns = to_number(
                    ca.req(3, &["turns"], name, "turns")?,
                    "addHelix turns",
                )?;
                let r0 = to_number(
                    ca.req(4, &["radius", "radius0"], name, "radius0")?,
                    "addHelix radius0",
                )?;
                let r1 = ca
                    .opt(5, &["radius1"])
                    .map(|v| to_number(v, "addHelix radius1"))
                    .transpose()?
                    .unwrap_or(r0);
                let data = helix_curve(start, dir, height, turns, r0, r1)?;
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addthread" => {
                let pl = to_plane(
                    Some(ca.req(0, &["origin", "plane", "base"], name, "origin")?),
                    "addThread origin",
                )?;
                let major_r = to_positive(
                    ca.req(1, &["majorradius", "radius"], name, "majorRadius")?,
                    "addThread majorRadius",
                )?;
                let pitch = to_positive(
                    ca.req(2, &["pitch"], name, "pitch")?,
                    "addThread pitch",
                )?;
                let height = to_positive(
                    ca.req(3, &["height", "length"], name, "height")?,
                    "addThread height",
                )?;
                let internal = ca
                    .opt(4, &["internal"])
                    .map(|v| to_bool(v, "internal"))
                    .transpose()?
                    .unwrap_or(false);
                let srfs = thread_surfaces(pl.origin, pl.z_axis, major_r, pitch, height, internal)?;
                let id = register_surfaces_as_obj(self, srfs)?;
                Ok(Value::ObjectRef(id))
            }
            "addpipe" => {
                let rail = get_curve(
                    self,
                    ca.req(0, &["curve", "rail"], name, "curve")?,
                    "addPipe curve",
                )?;
                let ps = to_number_or_vec(
                    ca.req(1, &["parameters", "params"], name, "parameters")?,
                    "addPipe parameters",
                )?;
                let rs = to_number_or_vec(
                    ca.req(2, &["radii", "radius"], name, "radii")?,
                    "addPipe radii",
                )?;
                if ps.len() != rs.len() || ps.is_empty() {
                    return fail(
                        "BAD_ARGS",
                        format!(
                            "addPipe: parameters ({}) and radii ({}) must be non-empty and the same length.",
                            ps.len(),
                            rs.len()
                        ),
                    );
                }
                for (i, &r) in rs.iter().enumerate() {
                    if !(r > 0.0 && r.is_finite()) {
                        return fail("BAD_NUMBER", format!("addPipe radii[{i}]: must be > 0, got {r}."));
                    }
                }
                let cap_code = match ca.opt(4, &["cap"]) {
                    None => 0i64,
                    Some(Value::Bool(b)) => {
                        if *b {
                            1
                        } else {
                            0
                        }
                    }
                    Some(v) => to_number(v, "cap")?.round() as i64,
                };
                if cap_code == 2 {
                    return fail_hint(
                        "UNSUPPORTED",
                        "addPipe: round caps are not supported yet.",
                        "Use cap = 1 (flat) or 0.",
                    );
                }
                let srfs = pipe(&rail.data, &ps, &rs, cap_code == 1)?;
                let id = register_surfaces_as_obj(self, srfs)?;
                Ok(Value::List(vec![Value::ObjectRef(id)]))
            }
            "addsphere" => {
                let pl = to_plane(
                    Some(ca.req(0, &["center", "plane", "centerorplane"], name, "center")?),
                    "addSphere center",
                )?;
                let r = to_positive(ca.req(1, &["radius"], name, "radius")?, "addSphere radius")?;
                let id = register_surface_data(self, sphere_surface(&pl, r)?)?;
                Ok(Value::ObjectRef(id))
            }
            "addcylinder" => {
                let mut pl = to_plane(
                    Some(ca.req(0, &["base", "center"], name, "base")?),
                    "addCylinder base",
                )?;
                let h_val = ca.req(1, &["height"], name, "height")?;
                let h = if let Some(num) = h_val.as_f64() {
                    if !num.is_finite() || num == 0.0 {
                        return fail("DEGENERATE", "addCylinder: height must be non-zero.");
                    }
                    num
                } else {
                    let top = to_point(h_val, "addCylinder height")?;
                    let axis = sub(top, pl.origin);
                    let len = length(axis);
                    if len == 0.0 {
                        return fail("DEGENERATE", "addCylinder: height must be non-zero.");
                    }
                    pl = Plane::from_normal(pl.origin, axis)?;
                    len
                };
                let r = to_positive(ca.req(2, &["radius"], name, "radius")?, "addCylinder radius")?;
                let cap = ca
                    .opt(3, &["cap"])
                    .map(|v| to_bool(v, "cap"))
                    .transpose()?
                    .unwrap_or(true);
                let srfs = cylinder_surfaces(&pl, h, r, cap)?;
                let id = register_surfaces_as_obj(self, srfs)?;
                Ok(Value::ObjectRef(id))
            }
            "addcone" => {
                let pl = to_plane(
                    Some(ca.req(0, &["base"], name, "base")?),
                    "addCone base",
                )?;
                let h_val = ca.req(1, &["height", "apex"], name, "height")?;
                let r = to_positive(ca.req(2, &["radius"], name, "radius")?, "addCone radius")?;
                let cap = ca
                    .opt(3, &["cap"])
                    .map(|v| to_bool(v, "cap"))
                    .transpose()?
                    .unwrap_or(true);
                let srfs = if let Some(h) = h_val.as_f64() {
                    if !h.is_finite() || h == 0.0 {
                        return fail("DEGENERATE", "addCone: height must be non-zero.");
                    }
                    cone_surfaces(&pl, h, r, cap)?
                } else {
                    let apex = to_point(h_val, "addCone height")?;
                    cone_surfaces_between_points(pl.origin, apex, r, cap)?
                };
                let id = register_surfaces_as_obj(self, srfs)?;
                Ok(Value::ObjectRef(id))
            }
            "addtorus" => {
                let mut pl = to_plane(
                    Some(ca.req(0, &["base", "center"], name, "base")?),
                    "addTorus base",
                )?;
                let major = to_positive(
                    ca.req(1, &["majorradius", "major"], name, "majorRadius")?,
                    "addTorus majorRadius",
                )?;
                let minor = to_positive(
                    ca.req(2, &["minorradius", "minor"], name, "minorRadius")?,
                    "addTorus minorRadius",
                )?;
                if let Some(dir_val) = ca.opt(3, &["direction"]) {
                    let dir_pt = to_point(dir_val, "addTorus direction")?;
                    pl = Plane::from_normal(pl.origin, sub(dir_pt, pl.origin))?;
                }
                let id = register_surface_data(self, torus_surface(&pl, major, minor)?)?;
                Ok(Value::ObjectRef(id))
            }
            "addbox" => {
                // Overloads:
                // 1) (origin_or_plane, dx, dy, dz)
                // 2) (min_pt, max_pt)
                // 3) ([p0..p7]) or ([min_pt, max_pt])
                let srfs = if ca.opt(3, &["dz", "height"]).is_some()
                    || (args.len() >= 4 && args[1].as_f64().is_some())
                {
                    let dx = to_number(ca.req(1, &["dx", "width"], name, "dx")?, "addBox dx")?;
                    let dy = to_number(ca.req(2, &["dy", "depth", "length"], name, "dy")?, "addBox dy")?;
                    let dz = to_number(ca.req(3, &["dz", "height"], name, "dz")?, "addBox dz")?;
                    if dx.abs() < 1e-12 || dy.abs() < 1e-12 || dz.abs() < 1e-12 {
                        return fail("DEGENERATE", "addBox: dimensions must be non-zero.");
                    }
                    let first = ca.req(0, &["origin", "base", "plane"], name, "origin")?;
                    if is_plane_map(first) {
                        let pl = to_plane(Some(first), "addBox plane")?;
                        let (x0, x1) = (0.0_f64.min(dx), 0.0_f64.max(dx));
                        let (y0, y1) = (0.0_f64.min(dy), 0.0_f64.max(dy));
                        let (z0, z1) = (0.0_f64.min(dz), 0.0_f64.max(dz));
                        let corners = [
                            pl.point_at(x0, y0, z0),
                            pl.point_at(x1, y0, z0),
                            pl.point_at(x1, y1, z0),
                            pl.point_at(x0, y1, z0),
                            pl.point_at(x0, y0, z1),
                            pl.point_at(x1, y0, z1),
                            pl.point_at(x1, y1, z1),
                            pl.point_at(x0, y1, z1),
                        ];
                        box_surfaces(&corners)
                    } else {
                        let o = to_point(first, "addBox origin")?;
                        box_from_bounds(o, [o[0] + dx, o[1] + dy, o[2] + dz])?
                    }
                } else if ca.opt(1, &["max", "maxpt"]).is_some() || args.len() == 2 {
                    let min_pt = to_point(ca.req(0, &["min", "minpt"], name, "min")?, "addBox min")?;
                    let max_pt = to_point(ca.req(1, &["max", "maxpt"], name, "max")?, "addBox max")?;
                    box_from_bounds(min_pt, max_pt)?
                } else {
                    let corners_val = ca.req(0, &["corners", "points"], name, "corners")?;
                    let pts = to_points(corners_val, "addBox corners", 2)?;
                    if pts.len() == 2 {
                        box_from_bounds(pts[0], pts[1])?
                    } else if pts.len() == 8 {
                        let arr: [Vec3; 8] = pts.try_into().unwrap();
                        box_surfaces(&arr)
                    } else {
                        return fail(
                            "BAD_POINT_COUNT",
                            format!("addBox: expected 8 corners (or 2 min/max points), got {}.", pts.len()),
                        );
                    }
                };
                let id = register_surfaces_as_obj(self, srfs)?;
                Ok(Value::ObjectRef(id))
            }

            // ================================================================ 3. Solids & Booleans
            "curvecurveintersection" => {
                let a = get_curve(
                    self,
                    ca.req(0, &["curvea"], name, "curveA")?,
                    "curveCurveIntersection curveA",
                )?;
                let Some(b_val) = ca.opt(1, &["curveb"]) else {
                    return fail_hint(
                        "UNSUPPORTED",
                        "curveCurveIntersection: self-intersection (no curveB) is not supported yet.",
                        "Pass a second curve.",
                    );
                };
                let b = get_curve(self, b_val, "curveCurveIntersection curveB")?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let hits = curve_curve_intersection(&a.data, &b.data, tol)?;
                let events = hits
                    .into_iter()
                    .map(|h| {
                        Value::List(vec![
                            Value::Number(1.0),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            vec3_val(h.point_b),
                            vec3_val(h.point_b),
                            Value::Number(h.ta),
                            Value::Number(h.ta),
                            Value::Number(h.tb),
                            Value::Number(h.tb),
                        ])
                    })
                    .collect();
                Ok(Value::List(events))
            }
            "curvesurfaceintersection" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve"], name, "curve")?,
                    "curveSurfaceIntersection curve",
                )?;
                let (_, s) = get_single_surface(
                    self,
                    ca.req(1, &["surface"], name, "surface")?,
                    "curveSurfaceIntersection surface",
                )?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let hits = curve_surface_intersection(&c.data, &s.data, s.trim.as_ref(), tol)?;
                let events = hits
                    .into_iter()
                    .map(|h| {
                        Value::List(vec![
                            Value::Number(1.0),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            Value::Number(h.t),
                            Value::Number(h.t),
                            Value::Number(h.uv[0]),
                            Value::Number(h.uv[0]),
                            Value::Number(h.uv[1]),
                            Value::Number(h.uv[1]),
                        ])
                    })
                    .collect();
                Ok(Value::List(events))
            }
            "curvebrepintersect" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve"], name, "curve")?,
                    "curveBrepIntersect curve",
                )?;
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(1, &["brep"], name, "brep")?,
                    "curveBrepIntersect brep",
                )?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let mut pts: Vec<Vec3> = Vec::new();
                for f in &faces {
                    for h in curve_surface_intersection(&c.data, &f.data, f.trim.as_ref(), tol)? {
                        if !pts.iter().any(|&p| length(sub(p, h.point)) < tol * 10.0) {
                            pts.push(h.point);
                        }
                    }
                }
                Ok(Value::List(vec![
                    Value::List(Vec::new()),
                    Value::List(pts.into_iter().map(vec3_val).collect()),
                ]))
            }
            "intersectbreps" => {
                let (_, f1, _) = get_faces(
                    self,
                    ca.req(0, &["brep1"], name, "brep1")?,
                    "intersectBreps brep1",
                )?;
                let (_, f2, _) = get_faces(
                    self,
                    ca.req(1, &["brep2"], name, "brep2")?,
                    "intersectBreps brep2",
                )?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let fi = face_intersections(&f1, &f2, tol)?;
                let mut ids = Vec::new();
                for poly in join_polylines(&fi.curves, tol) {
                    let crv = curve_through(String::new(), &poly)?;
                    ids.push(Value::ObjectRef(self.register(ModelObject::Curve(crv))));
                }
                Ok(Value::List(ids))
            }
            "planecurveintersection" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "planeCurveIntersection plane",
                )?;
                let c = get_curve(
                    self,
                    ca.req(1, &["curve"], name, "curve")?,
                    "planeCurveIntersection curve",
                )?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let hits = curve_plane_intersection(&c.data, &pl, tol)?;
                let events = hits
                    .into_iter()
                    .map(|h| {
                        Value::List(vec![
                            Value::Number(1.0),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            vec3_val(h.point),
                            Value::Number(h.t),
                            Value::Number(h.t),
                            Value::Number(h.plane_uv[0]),
                            Value::Number(h.plane_uv[0]),
                            Value::Number(h.plane_uv[1]),
                            Value::Number(h.plane_uv[1]),
                        ])
                    })
                    .collect();
                Ok(Value::List(events))
            }
            "booleanunion" => {
                let first = ca.req(0, &["input", "objects"], name, "input")?;
                // Support both `booleanUnion([a, b, ...], delete_input=True)` and 2-arg `booleanUnion(a, b, delete_input=True)`
                let (ids, delete_input) = if let Some(second) = args.get(1) {
                    if looks_like_object_ref(second) {
                        let mut list = resolve_object_id_list(self, first, "booleanUnion")?;
                        list.extend(resolve_object_id_list(self, second, "booleanUnion")?);
                        let del = ca
                            .opt(2, &["deleteinput"])
                            .map(|v| to_bool(v, "deleteInput"))
                            .transpose()?
                            .unwrap_or(true);
                        (list, del)
                    } else {
                        let list = resolve_object_id_list(self, first, "booleanUnion")?;
                        let del = ca
                            .opt(1, &["deleteinput"])
                            .map(|v| to_bool(v, "deleteInput"))
                            .transpose()?
                            .unwrap_or(true);
                        (list, del)
                    }
                } else {
                    let list = resolve_object_id_list(self, first, "booleanUnion")?;
                    let del = ca
                        .kw(&["deleteinput"])
                        .map(|v| to_bool(v, "deleteInput"))
                        .transpose()?
                        .unwrap_or(true);
                    (list, del)
                };
                if ids.len() < 2 {
                    return fail("TOO_FEW_OBJECTS", "booleanUnion: needs at least two objects.");
                }
                self.run_boolean(BooleanOp::Union, &[ids[0].clone()], &ids[1..], delete_input, "booleanUnion")
            }
            "booleandifference" => {
                let ids0 = resolve_object_id_list(
                    self,
                    ca.req(0, &["input0", "a"], name, "input0")?,
                    "booleanDifference",
                )?;
                let ids1 = resolve_object_id_list(
                    self,
                    ca.req(1, &["input1", "b"], name, "input1")?,
                    "booleanDifference",
                )?;
                let delete_input = ca
                    .opt(2, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(true);
                self.run_boolean(BooleanOp::Difference, &ids0, &ids1, delete_input, "booleanDifference")
            }
            "booleanintersection" => {
                let ids0 = resolve_object_id_list(
                    self,
                    ca.req(0, &["input0", "a"], name, "input0")?,
                    "booleanIntersection",
                )?;
                let ids1 = resolve_object_id_list(
                    self,
                    ca.req(1, &["input1", "b"], name, "input1")?,
                    "booleanIntersection",
                )?;
                let delete_input = ca
                    .opt(2, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(true);
                self.run_boolean(BooleanOp::Intersection, &ids0, &ids1, delete_input, "booleanIntersection")
            }
            "splitbrep" => {
                let (brep_id, target_faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["brep"], name, "brep")?,
                    "splitBrep brep",
                )?;
                let (_, cutter_faces, _) = get_faces(
                    self,
                    ca.req(1, &["cutter"], name, "cutter")?,
                    "splitBrep cutter",
                )?;
                let delete_input = ca
                    .opt(2, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(false);
                let groups = split_brep_faces(&target_faces, &cutter_faces, self.tolerance())?;
                if groups.is_empty() {
                    return Ok(Value::List(Vec::new()));
                }
                let mut out = Vec::with_capacity(groups.len());
                for g in groups {
                    let obj = ModelObject::from_faces(String::new(), g, attrs.clone())?;
                    out.push(Value::ObjectRef(self.register(obj)));
                }
                if delete_input {
                    self.unregister(&brep_id);
                }
                Ok(Value::List(out))
            }
            "trimbrep" => {
                let (obj_id, target_faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["object", "brep"], name, "object")?,
                    "trimBrep object",
                )?;
                let cutter_val = ca.req(1, &["cutter"], name, "cutter")?;
                let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                let groups = if looks_like_object_ref(cutter_val) {
                    let (_, cutter_faces, _) = get_faces(self, cutter_val, "trimBrep cutter")?;
                    trim_brep_faces(&target_faces, &cutter_faces, tol)?
                } else {
                    let pl = to_plane(Some(cutter_val), "trimBrep cutter")?;
                    trim_brep_with_plane(&target_faces, &pl, tol)?
                };
                if groups.is_empty() {
                    self.unregister(&obj_id);
                    return Ok(Value::List(Vec::new()));
                }
                let mut out = Vec::with_capacity(groups.len());
                for (i, g) in groups.into_iter().enumerate() {
                    let piece = ModelObject::from_faces(String::new(), g, attrs.clone())?;
                    let id = if i == 0 {
                        self.replace(&obj_id, piece)?
                    } else {
                        self.register(piece)
                    };
                    out.push(Value::ObjectRef(id));
                }
                Ok(Value::List(out))
            }
            "addplanarsrf" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectids", "curves"], name, "objectIds")?,
                    "addPlanarSrf objectIds",
                )?;
                if ids.is_empty() {
                    return fail("TOO_FEW_CURVES", "addPlanarSrf: expected at least one closed curve.");
                }
                let tol = self.tolerance();
                let mut loops = Vec::with_capacity(ids.len());
                for (i, cid) in ids.iter().enumerate() {
                    let c = match self.lookup(cid).unwrap() {
                        ModelObject::Curve(c) => c,
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!("addPlanarSrf: objectIds[{i}] expected curve, got {}.", other.kind()),
                            );
                        }
                    };
                    if !c.is_closed() {
                        return fail_hint(
                            "NOT_CLOSED",
                            format!("addPlanarSrf: objectIds[{i}] is not a closed curve."),
                            "Close it, e.g. with addPolyline ending at its start point.",
                        );
                    }
                    let ts = curve_params(
                        &c.data,
                        TessellateOptions {
                            tolerance: Some(tol),
                            max_divisions: None,
                        },
                    );
                    let mut pts: Vec<Vec3> = ts.into_iter().map(|t| c.point_at(t)).collect();
                    if pts.len() >= 2 && length(sub(pts[0], *pts.last().unwrap())) <= tol * 10.0 {
                        pts.pop();
                    }
                    loops.push(pts);
                }
                let (faces, skipped) = planar_faces(&loops, tol);
                if skipped > 0 {
                    return fail(
                        "NOT_PLANAR",
                        format!("addPlanarSrf: {skipped} curve(s) are not planar within tolerance {tol}."),
                    );
                }
                let mut out = Vec::with_capacity(faces.len());
                for mut f in faces {
                    f.id.clear();
                    out.push(Value::ObjectRef(self.register(ModelObject::Surface(f))));
                }
                Ok(Value::List(out))
            }
            "capplanarholes" => {
                let (obj_id, faces, _) = get_faces(
                    self,
                    ca.req(0, &["surfaceid", "objectid", "brep"], name, "surfaceId")?,
                    "capPlanarHoles",
                )?;
                let (capped, did_cap) = cap_planar_holes_faces(&faces, self.tolerance());
                if !did_cap {
                    return Ok(Value::Bool(false));
                }
                let ps = PolySurface::new(String::new(), capped)?;
                self.replace(&obj_id, ModelObject::PolySurface(ps))?;
                Ok(Value::Bool(true))
            }
            "joinsurfaces" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectids", "surfaces"], name, "objectIds")?,
                    "joinSurfaces",
                )?;
                if ids.is_empty() {
                    return fail("TOO_FEW_OBJECTS", "joinSurfaces: need at least one surface.");
                }
                let delete_input = ca
                    .opt(1, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(false);
                let return_all = ca
                    .opt(2, &["returnall"])
                    .map(|v| to_bool(v, "returnAll"))
                    .transpose()?
                    .unwrap_or(false);
                let mut all_faces = Vec::new();
                for id in &ids {
                    all_faces.extend(self.lookup(id).unwrap().faces()?);
                }
                let comps = connected_components(&all_faces, self.tolerance(), &[]);
                let mut joined_ids = Vec::new();
                for g in if return_all { &comps[..] } else { &comps[..1] } {
                    let ps = PolySurface::new(String::new(), g.clone())?;
                    joined_ids.push(Value::ObjectRef(
                        self.register(ModelObject::PolySurface(ps)),
                    ));
                }
                if delete_input {
                    for id in &ids {
                        self.unregister(id);
                    }
                }
                if return_all {
                    Ok(Value::List(joined_ids))
                } else {
                    Ok(joined_ids.into_iter().next().unwrap_or(Value::Null))
                }
            }
            "explodepolysurfaces" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectids", "objectid"], name, "objectIds")?,
                    "explodePolysurfaces",
                )?;
                let delete_input = ca
                    .opt(1, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(false);
                let mut out = Vec::new();
                for id in &ids {
                    let obj = self.lookup(id).unwrap();
                    let attrs = obj.attributes().clone();
                    let faces = obj.faces()?;
                    for mut f in faces {
                        f.id.clear();
                        f.attributes = attrs.clone();
                        out.push(Value::ObjectRef(self.register(ModelObject::Surface(f))));
                    }
                }
                if delete_input {
                    for id in &ids {
                        self.unregister(id);
                    }
                }
                Ok(Value::List(out))
            }
            "ispolysurfaceclosed" | "isobjectsolid" => {
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(0, &["objectid"], name, "objectId")?,
                    name,
                )?;
                Ok(Value::Bool(is_closed_solid(&faces, self.tolerance())))
            }
            "issurfacetrimmed" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surfaceid"], name, "surfaceId")?,
                    "isSurfaceTrimmed",
                )?;
                Ok(Value::Bool(s.is_trimmed()))
            }
            "flipsurface" => {
                let sid = resolve_object_id(
                    self,
                    ca.req(0, &["surfaceid"], name, "surfaceId")?,
                    "flipSurface",
                )?;
                let do_flip = ca
                    .opt(1, &["flip"])
                    .map(|v| to_bool(v, "flip"))
                    .transpose()?
                    .unwrap_or(false);
                match self.lookup_mut(&sid).unwrap() {
                    ModelObject::Surface(s) => {
                        if do_flip {
                            s.flip();
                        }
                        Ok(Value::Bool(false))
                    }
                    ModelObject::PolySurface(p) if p.surfaces.len() == 1 => {
                        if do_flip {
                            p.surfaces[0].flip();
                        }
                        Ok(Value::Bool(false))
                    }
                    other => fail(
                        "NOT_A_SURFACE",
                        format!("flipSurface: expected a surface, got a {}.", other.kind()),
                    ),
                }
            }
            "surfaceinteriorpoint" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surfaceid"], name, "surfaceId")?,
                    "surfaceInteriorPoint",
                )?;
                let (p, n, uv) = face_sample(&s);
                Ok(Value::Map(vec![
                    ("point".to_string(), vec3_val(p)),
                    ("normal".to_string(), vec3_val(n)),
                    ("uv".to_string(), vec2_val(uv)),
                ]))
            }

            // ================================================================ 4. Fillets
            "addfilletcurve" => {
                let c0 = get_curve(
                    self,
                    ca.req(0, &["curve0id", "curve0"], name, "curve0id")?,
                    "addFilletCurve curve0",
                )?;
                let c1 = get_curve(
                    self,
                    ca.req(1, &["curve1id", "curve1"], name, "curve1id")?,
                    "addFilletCurve curve1",
                )?;
                let r = ca
                    .opt(2, &["radius"])
                    .map(|v| to_positive(v, "addFilletCurve radius"))
                    .transpose()?
                    .unwrap_or(1.0);
                let b0 = ca
                    .opt(3, &["basepoint0"])
                    .map(|v| to_point(v, "addFilletCurve basePoint0"))
                    .transpose()?;
                let b1 = ca
                    .opt(4, &["basepoint1"])
                    .map(|v| to_point(v, "addFilletCurve basePoint1"))
                    .transpose()?;
                let data = fillet_curves(&c0.data, &c1.data, r, b0, b1, self.tolerance())?;
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "curvefilletpoints" => {
                let c0 = get_curve(
                    self,
                    ca.req(0, &["curveid0", "curve0"], name, "curveId0")?,
                    "curveFilletPoints curve0",
                )?;
                let c1 = get_curve(
                    self,
                    ca.req(1, &["curveid1", "curve1"], name, "curveId1")?,
                    "curveFilletPoints curve1",
                )?;
                let raw_r = ca
                    .opt(2, &["radius"])
                    .map(|v| to_number(v, "radius"))
                    .transpose()?
                    .unwrap_or(1.0);
                let r = if raw_r > 0.0 { raw_r } else { 1.0 };
                let b0 = ca
                    .opt(3, &["basepoint0"])
                    .map(|v| to_point(v, "basePoint0"))
                    .transpose()?;
                let b1 = ca
                    .opt(4, &["basepoint1"])
                    .map(|v| to_point(v, "basePoint1"))
                    .transpose()?;
                let return_points = ca
                    .opt(5, &["returnpoints"])
                    .map(|v| to_bool(v, "returnPoints"))
                    .transpose()?
                    .unwrap_or(true);
                if !return_points {
                    let data =
                        fillet_curves(&c0.data, &c1.data, to_positive(&Value::Number(raw_r), "radius")?, b0, b1, self.tolerance())?;
                    let crv = NurbsCurve::new(String::new(), data)?;
                    return Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))));
                }
                let info = curve_fillet_points(&c0.data, &c1.data, r, b0, b1, self.tolerance())?;
                Ok(Value::List(vec![
                    vec3_val(info.p0),
                    vec3_val(info.p1),
                    vec3_val(info.center),
                    vec3_val(info.x_axis),
                    vec3_val(info.y_axis),
                    vec3_val(info.z_axis),
                ]))
            }
            "filletsurfaces" => {
                let (_, s0) = get_single_surface(
                    self,
                    ca.req(0, &["surface0"], name, "surface0")?,
                    "filletSurfaces surface0",
                )?;
                let (_, s1) = get_single_surface(
                    self,
                    ca.req(1, &["surface1"], name, "surface1")?,
                    "filletSurfaces surface1",
                )?;
                let r = to_positive(
                    ca.req(2, &["radius"], name, "radius")?,
                    "filletSurfaces radius",
                )?;
                let uv0 = ca
                    .opt(3, &["uvparam0", "uv0"])
                    .map(|v| to_uv(v, "filletSurfaces uvParam0"))
                    .transpose()?;
                let uv1 = ca
                    .opt(4, &["uvparam1", "uv1"])
                    .map(|v| to_uv(v, "filletSurfaces uvParam1"))
                    .transpose()?;
                let srfs = fillet_surfaces(&s0.data, &s1.data, r, uv0, uv1, self.tolerance())?;
                let mut out = Vec::with_capacity(srfs.len());
                for sd in srfs {
                    out.push(Value::ObjectRef(register_surface_data(self, sd)?));
                }
                Ok(Value::List(out))
            }
            "duplicateedgecurves" => {
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "duplicateEdgeCurves",
                )?;
                let crvs = duplicate_edge_curves(&faces, self.tolerance())?;
                let mut out = Vec::with_capacity(crvs.len());
                for mut c in crvs {
                    c.id.clear();
                    out.push(Value::ObjectRef(self.register(ModelObject::Curve(c))));
                }
                Ok(Value::List(out))
            }
            "filletedges" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["objectid", "brep", "solid"], name, "objectId")?,
                    "filletEdges",
                )?;
                // Support both 3-arg `filletEdges(obj, edges, radius)` and 2-arg `filletEdges(obj, radius)`
                let (selectors, radius) = if args.len() == 2 && ca.kw(&["radius"]).is_none() && ca.kw(&["edges"]).is_none() {
                    let r = to_positive(&args[1], "filletEdges radius")?;
                    (vec![EdgeSelector::All], r)
                } else {
                    let sels = parse_edge_selectors(ca.opt(1, &["edges", "selector"]), "filletEdges edges")?;
                    let r = to_positive(
                        ca.req(2, &["radius"], name, "radius")?,
                        "filletEdges radius",
                    )?;
                    (sels, r)
                };
                let filleted_faces =
                    fillet_solid_edges(&faces, &selectors, radius, self.tolerance())?;
                let new_obj = ModelObject::from_faces(String::new(), filleted_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "chamferedges" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["objectid", "brep", "solid"], name, "objectId")?,
                    "chamferEdges",
                )?;
                // Support both 3-arg `chamferEdges(obj, edges, distance)` and 2-arg `chamferEdges(obj, distance)`
                let (selectors, dist) = if args.len() == 2
                    && ca.kw(&["distance", "radius"]).is_none()
                    && ca.kw(&["edges", "selector"]).is_none()
                {
                    let d = to_positive(&args[1], "chamferEdges distance")?;
                    (vec![EdgeSelector::All], d)
                } else {
                    let sels =
                        parse_edge_selectors(ca.opt(1, &["edges", "selector"]), "chamferEdges edges")?;
                    let d = to_positive(
                        ca.req(2, &["distance", "radius"], name, "distance")?,
                        "chamferEdges distance",
                    )?;
                    (sels, d)
                };
                let chamfered_faces =
                    chamfer_solid_edges(&faces, &selectors, dist, self.tolerance())?;
                let new_obj = ModelObject::from_faces(String::new(), chamfered_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "shell" | "shellpolysurface" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["objectid", "brep", "solid"], name, "objectId")?,
                    "shell",
                )?;
                // Support both 3-arg `rs.Shell(solid, open_faces, thickness)` and 2-arg `rs.Shell(solid, thickness)` (defaults open_faces to "top")
                let (selectors, thickness) = if args.len() == 2
                    && ca.kw(&["thickness", "distance"]).is_none()
                    && ca.kw(&["faces", "openfaces", "face"]).is_none()
                {
                    let t = to_positive(&args[1], "shell thickness")?;
                    (vec![FaceSelector::Semantic("top".to_string())], t)
                } else {
                    let sels = parse_face_selectors(
                        ca.raw(1, &["faces", "openfaces", "face"]),
                        "shell faces",
                    )?;
                    let t = to_positive(
                        ca.req(2, &["thickness", "distance"], name, "thickness")?,
                        "shell thickness",
                    )?;
                    (sels, t)
                };
                let shelled_faces = shell_solid(&faces, &selectors, thickness, self.tolerance())?;
                let new_obj = ModelObject::from_faces(String::new(), shelled_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "projectcurvetosurface" => {
                let crv_ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["curveids", "curves", "curve"], name, "curveIds")?,
                    "projectCurveToSurface curveIds",
                )?;
                let srf_ids = resolve_object_id_list(
                    self,
                    ca.req(1, &["surfaceids", "surfaces", "surface", "brep"], name, "surfaceIds")?,
                    "projectCurveToSurface surfaceIds",
                )?;
                let dir = to_point(
                    ca.req(2, &["direction", "projectiondirection", "dir"], name, "direction")?,
                    "projectCurveToSurface direction",
                )?;
                let tol = self.tolerance();
                let mut target_faces = Vec::new();
                for sid in &srf_ids {
                    target_faces.extend(self.lookup(sid).unwrap().faces()?);
                }
                let mut out_ids = Vec::new();
                for cid in &crv_ids {
                    let c = match self.lookup(cid).unwrap() {
                        ModelObject::Curve(c) => c.clone(),
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!(
                                    "projectCurveToSurface: expected curve, got {}.",
                                    other.kind()
                                ),
                            );
                        }
                    };
                    for mut proj_crv in project_curve_to_faces(&c.data, &target_faces, dir, tol)? {
                        proj_crv.id.clear();
                        out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(proj_crv))));
                    }
                }
                Ok(Value::List(out_ids))
            }
            "sectionbrep" | "addsrfsectioncrvs" => {
                let srf_ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectid", "objectids", "brep", "surfaces"], name, "objectId")?,
                    "sectionBrep objectId",
                )?;
                let pl = to_plane(
                    Some(ca.req(1, &["plane"], name, "plane")?),
                    "sectionBrep plane",
                )?;
                let tol = self.tolerance();
                let mut target_faces = Vec::new();
                for sid in &srf_ids {
                    target_faces.extend(self.lookup(sid).unwrap().faces()?);
                }
                let mut out_ids = Vec::new();
                for mut sec_crv in section_faces_with_plane(&target_faces, &pl, tol)? {
                    sec_crv.id.clear();
                    out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(sec_crv))));
                }
                Ok(Value::List(out_ids))
            }

            // ================================================================ 5. Offsets
            "offsetcurve" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["objectid", "curve"], name, "objectId")?,
                    "offsetCurve",
                )?;
                let dir_pt = to_point(
                    ca.req(1, &["direction"], name, "direction")?,
                    "offsetCurve direction",
                )?;
                let dist = to_number(
                    ca.req(2, &["distance"], name, "distance")?,
                    "offsetCurve distance",
                )?;
                let normal = ca
                    .opt(3, &["normal"])
                    .map(|v| to_point(v, "offsetCurve normal"))
                    .transpose()?;
                let style = ca
                    .opt(4, &["style"])
                    .map(|v| to_number(v, "style"))
                    .transpose()?
                    .map(|s| s.round() as i64)
                    .unwrap_or(1);
                if !(0..=4).contains(&style) {
                    return fail(
                        "BAD_STYLE",
                        format!("offsetCurve: style must be 0..4 (1 sharp, 2 round, 4 chamfer), got {style}."),
                    );
                }
                let curves =
                    offset_curve(&c.data, dir_pt, dist, normal, style as u8, self.tolerance())?;
                let mut out = Vec::with_capacity(curves.len());
                for cd in curves {
                    let mut nc = NurbsCurve::new(String::new(), cd)?;
                    nc.attributes = c.attributes.clone();
                    out.push(Value::ObjectRef(self.register(ModelObject::Curve(nc))));
                }
                Ok(Value::List(out))
            }
            "offsetsurface" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surfaceid", "surface"], name, "surfaceId")?,
                    "offsetSurface",
                )?;
                let dist = to_number(
                    ca.req(1, &["distance"], name, "distance")?,
                    "offsetSurface distance",
                )?;
                // 3-arg `(srf, dist, True)` shorthand when `args[2]` is `Value::Bool`!
                let (tol, both_sides, create_solid) =
                    if let Some(Value::Bool(b)) = args.get(2) {
                        let tol = tol_or_doc(self, ca.kw(&["tolerance"]))?;
                        let both = ca
                            .kw(&["bothsides"])
                            .map(|v| to_bool(v, "bothSides"))
                            .transpose()?
                            .unwrap_or(false);
                        let solid = ca
                            .kw(&["createsolid", "solid"])
                            .map(|v| to_bool(v, "createSolid"))
                            .transpose()?
                            .unwrap_or(*b);
                        (tol, both, solid)
                    } else {
                        let tol = tol_or_doc(self, ca.opt(2, &["tolerance"]))?;
                        let both = ca
                            .opt(3, &["bothsides"])
                            .map(|v| to_bool(v, "bothSides"))
                            .transpose()?
                            .unwrap_or(false);
                        let solid = ca
                            .opt(4, &["createsolid", "solid"])
                            .map(|v| to_bool(v, "createSolid"))
                            .transpose()?
                            .unwrap_or(false);
                        (tol, both, solid)
                    };

                let attrs = s.attributes.clone();
                let (primary_faces, second_face) =
                    offset_surface_solid(&s, dist, tol, both_sides, create_solid)?;
                if let Some(mut minus) = second_face {
                    minus.id.clear();
                    minus.attributes = attrs.clone();
                    self.register(ModelObject::Surface(minus));
                }
                let obj = ModelObject::from_faces(String::new(), primary_faces, attrs)?;
                Ok(Value::ObjectRef(self.register(obj)))
            }

            // ================================================================ 6. Analysis
            "surfacearea" => {
                let (val, err) = self.compute_area_integrals(
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "surfaceArea",
                )?;
                Ok(Value::List(vec![
                    Value::Number(val.area),
                    Value::Number(err.area),
                ]))
            }
            "surfaceareacentroid" => {
                let (val, err) = self.compute_area_integrals(
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "surfaceAreaCentroid",
                )?;
                let (pt, ept) = centroid_ratio(val.first_area, err.first_area, val.area, err.area);
                Ok(Value::List(vec![vec3_val(pt), vec3_val(ept)]))
            }
            "surfacevolume" => {
                let (val, err) = self.compute_volume_integrals(
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "surfaceVolume",
                )?;
                Ok(Value::List(vec![
                    Value::Number(val.volume.abs()),
                    Value::Number(err.volume),
                ]))
            }
            "surfacevolumecentroid" => {
                let (val, err) = self.compute_volume_integrals(
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "surfaceVolumeCentroid",
                )?;
                let (pt, ept) = centroid_ratio(
                    val.first_volume,
                    err.first_volume,
                    val.volume,
                    err.volume,
                );
                Ok(Value::List(vec![vec3_val(pt), vec3_val(ept)]))
            }
            "curvearea" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curveid", "curve"], name, "curveId")?,
                    "curveArea",
                )?;
                let mp = planar_curve_area(&c.data, self.tolerance())?;
                Ok(Value::List(vec![
                    Value::Number(mp.value),
                    Value::Number(mp.error),
                ]))
            }
            "curveareacentroid" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curveid", "curve"], name, "curveId")?,
                    "curveAreaCentroid",
                )?;
                let mp = planar_curve_area(&c.data, self.tolerance())?;
                Ok(Value::List(vec![
                    vec3_val(mp.centroid),
                    vec3_val(mp.centroid_error),
                ]))
            }
            "curvecurvature" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curveid", "curve"], name, "curveId")?,
                    "curveCurvature",
                )?;
                let t = to_number(
                    ca.req(1, &["parameter", "t"], name, "parameter")?,
                    "curveCurvature parameter",
                )?;
                match curve_curvature(&c.data, t) {
                    None => Ok(Value::Null),
                    Some(cc) => Ok(Value::List(vec![
                        vec3_val(cc.point),
                        vec3_val(cc.tangent),
                        vec3_val(cc.center),
                        Value::Number(cc.radius),
                        vec3_val(cc.kappa),
                    ])),
                }
            }
            "surfacecurvature" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surfaceid", "surface"], name, "surfaceId")?,
                    "surfaceCurvature",
                )?;
                let [u, v] = to_uv(
                    ca.req(1, &["parameter", "uv"], name, "parameter")?,
                    "surfaceCurvature parameter",
                )?;
                match surface_curvature_with_normal(&s.data, u, v, s.normal_at(u, v)) {
                    None => Ok(Value::Null),
                    Some(sc) => Ok(Value::List(vec![
                        vec3_val(sc.point),
                        vec3_val(sc.normal),
                        Value::Number(sc.k1),
                        vec3_val(sc.d1),
                        Value::Number(sc.k2),
                        vec3_val(sc.d2),
                        Value::Number(sc.gaussian),
                        Value::Number(sc.mean),
                    ])),
                }
            }
            "brepclosestpoint" => {
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(0, &["objectid"], name, "objectId")?,
                    "brepClosestPoint",
                )?;
                let pt = to_point(
                    ca.req(1, &["point"], name, "point")?,
                    "brepClosestPoint point",
                )?;
                let (q, uv, fi, nrm) = brep_closest_point(&faces, pt, self.tolerance())?;
                Ok(Value::List(vec![
                    vec3_val(q),
                    vec2_val(uv),
                    Value::List(vec![Value::Number(3.0), Value::Number(fi as f64)]),
                    vec3_val(nrm),
                ]))
            }
            "curveclosestobject" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curveid", "curve"], name, "curveId")?,
                    "curveClosestObject",
                )?;
                let ids = resolve_object_id_list(
                    self,
                    ca.req(1, &["objectids"], name, "objectIds")?,
                    "curveClosestObject objectIds",
                )?;
                if ids.is_empty() {
                    return fail(
                        "TOO_FEW_OBJECTS",
                        "curveClosestObject: objectIds must contain at least one object.",
                    );
                }
                let tol = self.tolerance();
                let cp = ObjectProbe::Curve(curve_probe(&c, tol));
                let mut best: Option<(String, f64, Vec3, Vec3)> = None;
                for oid in ids {
                    let obj = self.lookup(&oid).unwrap();
                    let op = object_probe(obj, tol);
                    let (d, ha, hb) = minimum_distance(&cp, &op);
                    if best.as_ref().map_or(true, |(_, bd, _, _)| d < *bd) {
                        best = Some((oid, d, hb.point, ha.point));
                    }
                }
                let (id, _, on_obj, on_crv) = best.unwrap();
                Ok(Value::List(vec![
                    Value::ObjectRef(id),
                    vec3_val(on_obj),
                    vec3_val(on_crv),
                ]))
            }
            "objectdistance" => {
                let id_a = resolve_object_id(
                    self,
                    ca.req(0, &["objecta", "a"], name, "objectA")?,
                    "objectDistance objectA",
                )?;
                let id_b = resolve_object_id(
                    self,
                    ca.req(1, &["objectb", "b"], name, "objectB")?,
                    "objectDistance objectB",
                )?;
                let oa = self.lookup(&id_a).unwrap();
                let ob = self.lookup(&id_b).unwrap();
                let (d, pa, pb) = object_distance(oa, ob, self.tolerance());
                Ok(Value::List(vec![
                    Value::Number(d),
                    vec3_val(pa),
                    vec3_val(pb),
                ]))
            }

            // ================================================================ 7. Query
            "curvedomain" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveDomain")?;
                let [d0, d1] = c.domain();
                Ok(Value::List(vec![Value::Number(d0), Value::Number(d1)]))
            }
            "evaluatecurve" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "evaluateCurve")?;
                let t = to_number(ca.req(1, &["t", "parameter"], name, "t")?, "t")?;
                Ok(vec3_val(c.point_at(t)))
            }
            "curvetangent" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveTangent")?;
                let t = to_number(ca.req(1, &["t", "parameter"], name, "t")?, "t")?;
                Ok(vec3_val(c.tangent_at(t)))
            }
            "curvelength" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveLength")?;
                if let Some(sub_val) = ca.opt(2, &["subdomain"]) {
                    let dom = to_f64_vec(sub_val, "subDomain")?;
                    if dom.len() < 2 {
                        return fail("BAD_INTERVAL", "curveLength: subDomain must have [t0, t1].");
                    }
                    Ok(Value::Number(curve_length_sub(&c.data, dom[0], dom[1])))
                } else {
                    Ok(Value::Number(curve_length(&c.data)))
                }
            }
            "curvestartpoint" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveStartPoint")?;
                Ok(vec3_val(c.point_at(c.domain()[0])))
            }
            "curveendpoint" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveEndPoint")?;
                Ok(vec3_val(c.point_at(c.domain()[1])))
            }
            "curvemidpoint" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveMidPoint")?;
                let ts = divide_by_count(&c.data, 2)?;
                Ok(vec3_val(c.point_at(ts[1])))
            }
            "dividecurve" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "divideCurve")?;
                let seg_f = to_number(ca.req(1, &["segments"], name, "segments")?, "segments")?;
                let n = seg_f.round() as i64;
                if n < 1 {
                    return fail(
                        "BAD_NUMBER",
                        format!("divideCurve: segments must be >= 1, got {seg_f}."),
                    );
                }
                let return_points = ca
                    .opt(3, &["returnpoints"])
                    .map(|v| to_bool(v, "returnPoints"))
                    .transpose()?
                    .unwrap_or(true);
                let mut ts = divide_by_count(&c.data, n as usize)?;
                if c.is_closed() && !ts.is_empty() {
                    ts.pop();
                }
                if return_points {
                    Ok(Value::List(
                        ts.into_iter().map(|t| vec3_val(c.point_at(t))).collect(),
                    ))
                } else {
                    Ok(Value::List(ts.into_iter().map(Value::Number).collect()))
                }
            }
            "curveclosestpoint" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveClosestPoint")?;
                let pt = to_point(ca.req(1, &["testpoint", "point"], name, "testPoint")?, "testPoint")?;
                Ok(Value::Number(curve_closest_param(&c.data, pt)))
            }
            "iscurveclosed" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "isCurveClosed")?;
                Ok(Value::Bool(c.is_closed()))
            }
            "curvepoints" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curvePoints")?;
                Ok(Value::List(c.points().into_iter().map(vec3_val).collect()))
            }
            "curvepointcount" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curvePointCount")?;
                Ok(Value::Number(c.data.cv.len() as f64))
            }
            "curvedegree" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveDegree")?;
                Ok(Value::Number(c.data.degree as f64))
            }
            "curveknots" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveKnots")?;
                Ok(Value::List(
                    rhino_knots(&c.data.knots)
                        .into_iter()
                        .map(Value::Number)
                        .collect(),
                ))
            }
            "curveweights" => {
                let c = get_curve(self, ca.req(0, &["curve"], name, "curve")?, "curveWeights")?;
                Ok(Value::List(
                    c.weights().into_iter().map(Value::Number).collect(),
                ))
            }
            "surfacedomain" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceDomain",
                )?;
                let dir = to_number(ca.req(1, &["direction"], name, "direction")?, "direction")?.round() as i64;
                let [a, b] = if dir == 0 { s.domain_u() } else { s.domain_v() };
                Ok(Value::List(vec![Value::Number(a), Value::Number(b)]))
            }
            "evaluatesurface" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "evaluateSurface",
                )?;
                let u = to_number(ca.req(1, &["u"], name, "u")?, "u")?;
                let v = to_number(ca.req(2, &["v"], name, "v")?, "v")?;
                Ok(vec3_val(s.point_at(u, v)))
            }
            "surfacenormal" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceNormal",
                )?;
                let [u, v] = to_uv(
                    ca.req(1, &["uvparameter", "uv"], name, "uvParameter")?,
                    "uvParameter",
                )?;
                Ok(vec3_val(s.normal_at(u, v)))
            }
            "surfaceclosestpoint" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceClosestPoint",
                )?;
                let pt = to_point(ca.req(1, &["testpoint", "point"], name, "testPoint")?, "testPoint")?;
                Ok(vec2_val(surface_closest_param(&s.data, pt)))
            }
            "surfacepoints" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfacePoints",
                )?;
                Ok(Value::List(s.points().into_iter().map(vec3_val).collect()))
            }
            "surfacepointcount" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfacePointCount",
                )?;
                Ok(Value::List(vec![
                    Value::Number(s.count_u() as f64),
                    Value::Number(s.count_v() as f64),
                ]))
            }
            "surfacedegree" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceDegree",
                )?;
                let dir = ca
                    .opt(1, &["direction"])
                    .map(|v| to_number(v, "direction"))
                    .transpose()?
                    .map(|d| d.round() as i64)
                    .unwrap_or(2);
                match dir {
                    0 => Ok(Value::Number(s.data.degree_u as f64)),
                    1 => Ok(Value::Number(s.data.degree_v as f64)),
                    _ => Ok(Value::List(vec![
                        Value::Number(s.data.degree_u as f64),
                        Value::Number(s.data.degree_v as f64),
                    ])),
                }
            }
            "surfaceknots" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceKnots",
                )?;
                let ku = rhino_knots(&s.data.knots_u)
                    .into_iter()
                    .map(Value::Number)
                    .collect();
                let kv = rhino_knots(&s.data.knots_v)
                    .into_iter()
                    .map(Value::Number)
                    .collect();
                Ok(Value::List(vec![Value::List(ku), Value::List(kv)]))
            }
            "surfaceweights" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface"], name, "surface")?,
                    "surfaceWeights",
                )?;
                Ok(Value::List(
                    s.weights().into_iter().map(Value::Number).collect(),
                ))
            }
            "boundingbox" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objects", "object"], name, "objects")?,
                    "boundingBox",
                )?;
                if ids.is_empty() {
                    return fail("EMPTY", "boundingBox: no objects given.");
                }
                let (lo, hi) = self.combined_bbox(&ids);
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
                Ok(Value::List(corners.into_iter().map(vec3_val).collect()))
            }

            // ================================================================ 8. Transforms & Placement
            "moveobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "moveObject")?;
                let tr = to_point(ca.req(1, &["translation"], name, "translation")?, "translation")?;
                Ok(Value::ObjectRef(self.apply_xform(&id, &xform::translation(tr), false)))
            }
            "moveobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "moveObjects")?;
                let tr = to_point(ca.req(1, &["translation"], name, "translation")?, "translation")?;
                let m = xform::translation(tr);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, false)))
                    .collect();
                Ok(Value::List(out))
            }
            "copyobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "copyObject")?;
                let tr = ca
                    .opt(1, &["translation"])
                    .map(|v| to_point(v, "translation"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 0.0]);
                Ok(Value::ObjectRef(self.apply_xform(&id, &xform::translation(tr), true)))
            }
            "copyobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "copyObjects")?;
                let tr = ca
                    .opt(1, &["translation"])
                    .map(|v| to_point(v, "translation"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 0.0]);
                let m = xform::translation(tr);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, true)))
                    .collect();
                Ok(Value::List(out))
            }
            "rotateobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "rotateObject")?;
                let center = to_point(ca.req(1, &["centerpoint", "center"], name, "centerPoint")?, "centerPoint")?;
                let deg = to_number(ca.req(2, &["rotationangle", "angle"], name, "rotationAngle")?, "rotationAngle")?;
                let axis = ca
                    .opt(3, &["axis"])
                    .map(|v| to_point(v, "axis"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 1.0]);
                let copy = ca
                    .opt(4, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let m = xform::rotation(deg.to_radians(), axis, center);
                Ok(Value::ObjectRef(self.apply_xform(&id, &m, copy)))
            }
            "rotateobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "rotateObjects")?;
                let center = to_point(ca.req(1, &["centerpoint", "center"], name, "centerPoint")?, "centerPoint")?;
                let deg = to_number(ca.req(2, &["rotationangle", "angle"], name, "rotationAngle")?, "rotationAngle")?;
                let axis = ca
                    .opt(3, &["axis"])
                    .map(|v| to_point(v, "axis"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 1.0]);
                let copy = ca
                    .opt(4, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let m = xform::rotation(deg.to_radians(), axis, center);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, copy)))
                    .collect();
                Ok(Value::List(out))
            }
            "scaleobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "scaleObject")?;
                let origin = to_point(ca.req(1, &["origin"], name, "origin")?, "origin")?;
                let s_val = ca.req(2, &["scale"], name, "scale")?;
                let factors = if let Some(s) = s_val.as_f64() {
                    if !s.is_finite() {
                        return fail("BAD_NUMBER", "scaleObject: scale must be finite.");
                    }
                    [s, s, s]
                } else {
                    to_point(s_val, "scale")?
                };
                let copy = ca
                    .opt(3, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let m = xform::scaling(factors, origin);
                Ok(Value::ObjectRef(self.apply_xform(&id, &m, copy)))
            }
            "scaleobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "scaleObjects")?;
                let origin = to_point(ca.req(1, &["origin"], name, "origin")?, "origin")?;
                let s_val = ca.req(2, &["scale"], name, "scale")?;
                let factors = if let Some(s) = s_val.as_f64() {
                    if !s.is_finite() {
                        return fail("BAD_NUMBER", "scaleObjects: scale must be finite.");
                    }
                    [s, s, s]
                } else {
                    to_point(s_val, "scale")?
                };
                let copy = ca
                    .opt(3, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let m = xform::scaling(factors, origin);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, copy)))
                    .collect();
                Ok(Value::List(out))
            }
            "mirrorobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "mirrorObject")?;
                let a = to_point(ca.req(1, &["startpoint", "start"], name, "startPoint")?, "startPoint")?;
                let b = to_point(ca.req(2, &["endpoint", "end"], name, "endPoint")?, "endPoint")?;
                let copy = ca
                    .opt(3, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let n = cross(sub(b, a), [0.0, 0.0, 1.0]);
                if length(n) < 1e-12 {
                    return fail_hint(
                        "BAD_MIRROR",
                        "mirrorObject: the mirror line is vertical or has zero length.",
                        "Use transformObject with a mirror matrix.",
                    );
                }
                let m = xform::mirror(a, n);
                Ok(Value::ObjectRef(self.apply_xform(&id, &m, copy)))
            }
            "mirrorobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "mirrorObjects")?;
                let a = to_point(ca.req(1, &["startpoint", "start"], name, "startPoint")?, "startPoint")?;
                let b = to_point(ca.req(2, &["endpoint", "end"], name, "endPoint")?, "endPoint")?;
                let copy = ca
                    .opt(3, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let n = cross(sub(b, a), [0.0, 0.0, 1.0]);
                if length(n) < 1e-12 {
                    return fail_hint(
                        "BAD_MIRROR",
                        "mirrorObjects: the mirror line is vertical or has zero length.",
                        "Use transformObjects with a mirror matrix.",
                    );
                }
                let m = xform::mirror(a, n);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, copy)))
                    .collect();
                Ok(Value::List(out))
            }
            "transformobject" => {
                let id = resolve_object_id(self, ca.req(0, &["obj", "object"], name, "obj")?, "transformObject")?;
                let m = parse_xform_matrix(ca.req(1, &["matrix"], name, "matrix")?)?;
                let copy = ca
                    .opt(2, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                Ok(Value::ObjectRef(self.apply_xform(&id, &m, copy)))
            }
            "transformobjects" => {
                let ids = resolve_object_id_list(self, ca.req(0, &["objs", "objects"], name, "objs")?, "transformObjects")?;
                let m = parse_xform_matrix(ca.req(1, &["matrix"], name, "matrix")?)?;
                let copy = ca
                    .opt(2, &["copy"])
                    .map(|v| to_bool(v, "copy"))
                    .transpose()?
                    .unwrap_or(false);
                let out = ids
                    .iter()
                    .map(|id| Value::ObjectRef(self.apply_xform(id, &m, copy)))
                    .collect();
                Ok(Value::List(out))
            }
            "placeon" => {
                let moving_id = resolve_object_id(
                    self,
                    ca.req(0, &["moving"], name, "moving")?,
                    "placeOn moving",
                )?;
                let target_id = resolve_object_id(
                    self,
                    ca.req(1, &["target"], name, "target")?,
                    "placeOn target",
                )?;
                let side = ca
                    .opt(2, &["side"])
                    .and_then(Value::as_str)
                    .unwrap_or("top");
                let offset = ca
                    .opt(3, &["offset"])
                    .map(|v| to_number(v, "placeOn offset"))
                    .transpose()?
                    .unwrap_or(0.0);
                let align = ca
                    .opt(4, &["align"])
                    .map(|v| to_bool(v, "placeOn align"))
                    .transpose()?
                    .unwrap_or(true);

                let (axis, positive) = match side.trim().to_ascii_lowercase().as_str() {
                    "top" | "+z" | "z+" | "above" => (2usize, true),
                    "bottom" | "-z" | "z-" | "below" | "under" => (2usize, false),
                    "right" | "+x" | "x+" => (0usize, true),
                    "left" | "-x" | "x-" => (0usize, false),
                    "back" | "+y" | "y+" => (1usize, true),
                    "front" | "-y" | "y-" => (1usize, false),
                    other => {
                        return fail_hint(
                            "BAD_SIDE",
                            format!("placeOn: unknown side \"{other}\"."),
                            "Use \"top\" (\"+z\"), \"bottom\" (\"-z\"), \"right\" (\"+x\"), \"left\" (\"-x\"), \"back\" (\"+y\"), or \"front\" (\"-y\").",
                        );
                    }
                };

                let tol = self.tolerance();
                let (_, m_min, m_max) = self.lookup(&moving_id).unwrap().bounding_box(tol);
                let (_, t_min, t_max) = self.lookup(&target_id).unwrap().bounding_box(tol);
                // Apply a sub-tolerance (0.05 * tol) contact micro-cushion for non-negative offsets
                // so f32 mesh-bound quantization and grazing coplanar ray-casts never false-trigger
                // volumetric penetration while remaining 200x inside the assembly Contact threshold.
                let eff_offset = if offset >= 0.0 {
                    offset + tol * 0.05
                } else {
                    offset
                };

                let mut delta = [0.0; 3];
                for k in 0..3 {
                    if k == axis {
                        delta[k] = if positive {
                            (t_max[k] + eff_offset) - m_min[k]
                        } else {
                            (t_min[k] - eff_offset) - m_max[k]
                        };
                    } else if align {
                        let t_mid = 0.5 * (t_min[k] + t_max[k]);
                        let m_mid = 0.5 * (m_min[k] + m_max[k]);
                        delta[k] = t_mid - m_mid;
                    }
                }
                Ok(Value::ObjectRef(self.apply_xform(
                    &moving_id,
                    &xform::translation(delta),
                    false,
                )))
            }
            "alignobjects" => {
                let moving_val = ca.req(0, &["moving"], name, "moving")?;
                let is_multi = matches!(moving_val, Value::List(l) if l.len() != 1);
                let moving_ids = resolve_object_id_list(self, moving_val, "alignObjects moving")?;
                let target_id = resolve_object_id(
                    self,
                    ca.req(1, &["target"], name, "target")?,
                    "alignObjects target",
                )?;
                let axes = ca
                    .opt(2, &["axes"])
                    .and_then(Value::as_str)
                    .unwrap_or("xy")
                    .to_ascii_lowercase();

                let tol = self.tolerance();
                let (_, t_min, t_max) = self.lookup(&target_id).unwrap().bounding_box(tol);

                let mut out_ids = Vec::with_capacity(moving_ids.len());
                for mid in moving_ids {
                    let (_, m_min, m_max) = self.lookup(&mid).unwrap().bounding_box(tol);
                    let mut delta = [0.0; 3];
                    for ch in axes.chars() {
                        let axis = match ch {
                            'x' => Some(0usize),
                            'y' => Some(1usize),
                            'z' => Some(2usize),
                            _ => None,
                        };
                        if let Some(k) = axis {
                            delta[k] = 0.5 * (t_min[k] + t_max[k]) - 0.5 * (m_min[k] + m_max[k]);
                        }
                    }
                    out_ids.push(Value::ObjectRef(self.apply_xform(
                        &mid,
                        &xform::translation(delta),
                        false,
                    )));
                }
                if is_multi {
                    Ok(Value::List(out_ids))
                } else {
                    Ok(out_ids.into_iter().next().unwrap_or(Value::Null))
                }
            }

            // ================================================================ 9. Vectors & Planes
            "vectorcreate" => {
                let to = to_point(ca.req(0, &["to"], name, "to")?, "to")?;
                let from = to_point(ca.req(1, &["from"], name, "from")?, "from")?;
                Ok(vec3_val(sub(to, from)))
            }
            "vectoradd" | "pointadd" => {
                let a = to_point(ca.req(0, &["a", "point"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b", "vector"], name, "b")?, "b")?;
                Ok(vec3_val(add(a, b)))
            }
            "vectorsubtract" | "pointsubtract" => {
                let a = to_point(ca.req(0, &["a"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b"], name, "b")?, "b")?;
                Ok(vec3_val(sub(a, b)))
            }
            "vectorscale" | "pointscale" => {
                let v = to_point(ca.req(0, &["v", "point"], name, "v")?, "v")?;
                let s = to_number(ca.req(1, &["scale"], name, "scale")?, "scale")?;
                Ok(vec3_val(scale(v, s)))
            }
            "vectorunitize" => {
                let v = to_point(ca.req(0, &["v"], name, "v")?, "v")?;
                Ok(vec3_val(normalize(v)))
            }
            "vectorlength" => {
                let v = to_point(ca.req(0, &["v"], name, "v")?, "v")?;
                Ok(Value::Number(length(v)))
            }
            "vectorreverse" => {
                let v = to_point(ca.req(0, &["v"], name, "v")?, "v")?;
                Ok(vec3_val(scale(v, -1.0)))
            }
            "vectorcrossproduct" => {
                let a = to_point(ca.req(0, &["a"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b"], name, "b")?, "b")?;
                Ok(vec3_val(cross(a, b)))
            }
            "vectordotproduct" => {
                let a = to_point(ca.req(0, &["a"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b"], name, "b")?, "b")?;
                Ok(Value::Number(dot(a, b)))
            }
            "vectorrotate" => {
                let v = to_point(ca.req(0, &["v"], name, "v")?, "v")?;
                let deg = to_number(ca.req(1, &["angledegrees", "angle"], name, "angleDegrees")?, "angleDegrees")?;
                let axis = to_point(ca.req(2, &["axis"], name, "axis")?, "axis")?;
                Ok(vec3_val(rotate_around(v, [0.0; 3], axis, deg.to_radians())))
            }
            "distance" => {
                let a = to_point(ca.req(0, &["a"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b"], name, "b")?, "b")?;
                Ok(Value::Number(distance(a, b)))
            }
            "pointinterpolate" => {
                let a = to_point(ca.req(0, &["a"], name, "a")?, "a")?;
                let b = to_point(ca.req(1, &["b"], name, "b")?, "b")?;
                let t = to_number(ca.req(2, &["t"], name, "t")?, "t")?;
                Ok(vec3_val(lerp(a, b, t)))
            }
            "worldxyplane" => Ok(plane_to_val(&Plane::world_xy())),
            "worldyzplane" => Ok(plane_to_val(&Plane::world_yz())),
            "worldzxplane" => Ok(plane_to_val(&Plane::world_zx())),
            "planefromnormal" => {
                let origin = to_point(ca.req(0, &["origin"], name, "origin")?, "origin")?;
                let normal = to_point(ca.req(1, &["normal"], name, "normal")?, "normal")?;
                let pl = if let Some(xv) = ca.opt(2, &["xaxis"]) {
                    Plane::from_normal_and_xaxis(origin, normal, to_point(xv, "xAxis")?)?
                } else {
                    Plane::from_normal(origin, normal)?
                };
                Ok(plane_to_val(&pl))
            }
            "planefrompoints" => {
                let o = to_point(ca.req(0, &["origin"], name, "origin")?, "origin")?;
                let x = to_point(ca.req(1, &["x"], name, "x")?, "x")?;
                let y = to_point(ca.req(2, &["y"], name, "y")?, "y")?;
                Ok(plane_to_val(&Plane::from_points(o, x, y)?))
            }
            "planefromframe" => {
                let o = to_point(ca.req(0, &["origin"], name, "origin")?, "origin")?;
                let x = to_point(ca.req(1, &["xaxis"], name, "xAxis")?, "xAxis")?;
                let y = to_point(ca.req(2, &["yaxis"], name, "yAxis")?, "yAxis")?;
                Ok(plane_to_val(&Plane::new(o, x, y)?))
            }

            // ================================================================ 10. Document & Attributes
            "allobjects" => Ok(Value::List(
                self.all_objects()
                    .iter()
                    .map(|o| Value::ObjectRef(o.id().to_string()))
                    .collect(),
            )),
            "deleteobject" => {
                let id = resolve_object_id(self, ca.req(0, &["ref", "objectid"], name, "ref")?, "deleteObject")?;
                Ok(Value::Bool(self.unregister(&id)))
            }
            "deleteobjects" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["refs", "objectids"], name, "refs")?,
                    "deleteObjects",
                )?;
                let mut count = 0usize;
                for id in ids {
                    if self.unregister(&id) {
                        count += 1;
                    }
                }
                Ok(Value::Number(count as f64))
            }
            "unitabsolutetolerance" => {
                if let Some(tol_val) = ca.opt(0, &["tolerance"]) {
                    let prev = self.set_tolerance(to_number(tol_val, "tolerance")?)?;
                    Ok(Value::Number(prev))
                } else {
                    Ok(Value::Number(self.tolerance()))
                }
            }
            "cleardocument" => {
                self.clear();
                Ok(Value::Null)
            }
            "objectcolor" => {
                let ref_val = ca.req(0, &["ref", "objectid", "objectids"], name, "ref")?;
                let color_opt = ca
                    .opt(1, &["color"])
                    .map(|v| parse_color_arg(v, "objectColor"))
                    .transpose()?;
                if let Value::List(list) = ref_val {
                    if list.len() != 1 {
                        let Some(c) = color_opt else {
                            return fail("BAD_ARGS", "objectColor: pass one object to read its color.");
                        };
                        let ids = resolve_object_id_list(self, ref_val, "objectColor")?;
                        for id in &ids {
                            self.lookup_mut(id).unwrap().attributes_mut().color = Some(c);
                        }
                        return Ok(Value::Number(ids.len() as f64));
                    }
                }
                let id = resolve_object_id(self, ref_val, "objectColor")?;
                let obj = self.lookup_mut(&id).unwrap();
                let prev = obj.attributes().color.unwrap_or([0, 0, 0]);
                if let Some(c) = color_opt {
                    obj.attributes_mut().color = Some(c);
                }
                Ok(Value::List(vec![
                    Value::Number(prev[0] as f64),
                    Value::Number(prev[1] as f64),
                    Value::Number(prev[2] as f64),
                ]))
            }
            "objectname" => {
                let id = resolve_object_id(
                    self,
                    ca.req(0, &["ref", "objectid"], name, "ref")?,
                    "objectName",
                )?;
                let new_name = ca.opt(1, &["name"]).map(|v| {
                    v.as_str()
                        .map(str::to_string)
                        .unwrap_or_else(|| v.to_string())
                });
                let obj = self.lookup_mut(&id).unwrap();
                let prev = obj
                    .attributes()
                    .name
                    .clone()
                    .map(Value::Str)
                    .unwrap_or(Value::Null);
                if let Some(nm) = new_name {
                    obj.attributes_mut().name = Some(nm);
                }
                Ok(prev)
            }
            "objectlayer" => {
                let ref_val = ca.req(0, &["ref", "objectid", "objectids"], name, "ref")?;
                let new_layer = ca.opt(1, &["layer"]).map(|v| {
                    v.as_str()
                        .map(str::to_string)
                        .unwrap_or_else(|| v.to_string())
                });
                if let Value::List(list) = ref_val {
                    if list.len() != 1 {
                        let Some(lyr) = new_layer else {
                            return fail("BAD_ARGS", "objectLayer: pass one object to read its layer.");
                        };
                        let ids = resolve_object_id_list(self, ref_val, "objectLayer")?;
                        for id in &ids {
                            self.lookup_mut(id).unwrap().attributes_mut().layer = Some(lyr.clone());
                        }
                        return Ok(Value::Number(ids.len() as f64));
                    }
                }
                let id = resolve_object_id(self, ref_val, "objectLayer")?;
                let obj = self.lookup_mut(&id).unwrap();
                let prev = obj
                    .attributes()
                    .layer
                    .clone()
                    .map(Value::Str)
                    .unwrap_or(Value::Null);
                if let Some(lyr) = new_layer {
                    obj.attributes_mut().layer = Some(lyr);
                }
                Ok(prev)
            }
            "objectmaterial" => {
                let ref_val = ca.req(0, &["ref", "objectid", "objectids"], name, "ref")?;
                let met_opt = ca
                    .opt(1, &["metallic"])
                    .map(|v| to_number(v, "metallic"))
                    .transpose()?;
                let rough_opt = ca
                    .opt(2, &["roughness"])
                    .map(|v| to_number(v, "roughness"))
                    .transpose()?;

                if let Value::List(list) = ref_val {
                    if list.len() != 1 {
                        let ids = resolve_object_id_list(self, ref_val, "objectMaterial")?;
                        let met = met_opt.unwrap_or(0.12).clamp(0.0, 1.0) as f32;
                        let rough = rough_opt.unwrap_or(0.45).clamp(0.0, 1.0) as f32;
                        for id in &ids {
                            let attrs = self.lookup_mut(id).unwrap().attributes_mut();
                            attrs.metallic = met;
                            attrs.roughness = rough;
                        }
                        return Ok(Value::Number(ids.len() as f64));
                    }
                }

                let id = resolve_object_id(self, ref_val, "objectMaterial")?;
                let attrs = self.lookup_mut(&id).unwrap().attributes_mut();
                let prev = [attrs.metallic as f64, attrs.roughness as f64];
                if met_opt.is_some() || rough_opt.is_some() {
                    if let Some(m) = met_opt {
                        attrs.metallic = m.clamp(0.0, 1.0) as f32;
                    }
                    if let Some(r) = rough_opt {
                        attrs.roughness = r.clamp(0.0, 1.0) as f32;
                    }
                }
                Ok(Value::List(vec![
                    Value::Number(prev[0]),
                    Value::Number(prev[1]),
                ]))
            }
            "addanchor" | "setanchor" => {
                let anc_name = ca
                    .req(0, &["name", "id"], name, "name")?
                    .as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| "anchor".to_string());
                let pt = to_point(ca.req(1, &["point", "pt", "at"], name, "point")?, "point")?;
                let label = ca.opt(2, &["label", "text"]).and_then(|v| {
                    if matches!(v, Value::Null) {
                        None
                    } else {
                        Some(v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()))
                    }
                });
                let normal = ca
                    .opt(3, &["normal", "dir"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| to_point(v, "normal"))
                    .transpose()?;
                let point_b = ca
                    .opt(4, &["pointb", "to", "end"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| to_point(v, "point_b"))
                    .transpose()?;
                let value = ca
                    .opt(5, &["value", "val"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| to_number(v, "value"))
                    .transpose()?;
                let owner_id = ca
                    .kw(&["owner", "ownerid", "object", "objectid", "solid"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| resolve_object_id(self, v, "addAnchor owner"))
                    .transpose()?;
                let kind = if point_b.is_some() {
                    "dimension".to_string()
                } else {
                    "custom".to_string()
                };
                self.set_anchor(ceros_brep::SceneAnchor3D {
                    name: anc_name.clone(),
                    label,
                    kind,
                    point: pt,
                    point_b,
                    normal,
                    value,
                    owner_id,
                });
                Ok(Value::Str(anc_name))
            }
            "clearanchors" => {
                self.clear_anchors();
                Ok(Value::Bool(true))
            }
            "isobject" => {
                let v = ca.req(0, &["ref", "objectid"], name, "ref")?;
                Ok(Value::Bool(try_resolve_obj(self, v).is_some()))
            }
            "iscurve" => {
                let v = ca.req(0, &["ref", "objectid"], name, "ref")?;
                Ok(Value::Bool(matches!(
                    try_resolve_obj(self, v),
                    Some(ModelObject::Curve(_))
                )))
            }
            "issurface" => {
                let v = ca.req(0, &["ref", "objectid"], name, "ref")?;
                Ok(Value::Bool(matches!(
                    try_resolve_obj(self, v),
                    Some(ModelObject::Surface(_))
                )))
            }
            "ispolysurface" => {
                let v = ca.req(0, &["ref", "objectid"], name, "ref")?;
                Ok(Value::Bool(matches!(
                    try_resolve_obj(self, v),
                    Some(ModelObject::PolySurface(_))
                )))
            }
            "objecttype" => {
                let id = resolve_object_id(
                    self,
                    ca.req(0, &["ref", "objectid"], name, "ref")?,
                    "objectType",
                )?;
                let code = self.lookup(&id).unwrap().rhino_type_code();
                Ok(Value::Number(code as f64))
            }

            // ================================================================ 11. Extended Rhino Curve, Point & Plane Helpers
            "addpoint" | "coerce3dpoint" | "pointcoordinates" => {
                let first = ca.req(0, &["point", "x"], name, "point")?;
                let pt = if first.as_f64().is_some() && ca.opt(1, &["y"]).is_some() {
                    let x = to_number(first, "x")?;
                    let y = to_number(ca.req(1, &["y"], name, "y")?, "y")?;
                    let z = ca
                        .opt(2, &["z"])
                        .map(|v| to_number(v, "z"))
                        .transpose()?
                        .unwrap_or(0.0);
                    [x, y, z]
                } else {
                    to_point(first, name)?
                };
                Ok(vec3_val(pt))
            }
            "ispoint" => {
                let v = ca.req(0, &["point", "ref"], name, "point")?;
                Ok(Value::Bool(v.as_vec3().is_some()))
            }
            "joincurves" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectids", "curves"], name, "objectIds")?,
                    "joinCurves objectIds",
                )?;
                let delete_input = ca
                    .opt(1, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(false);
                if ids.is_empty() {
                    return Ok(Value::List(Vec::new()));
                }
                let snap = self.tolerance() * 10.0;
                let mut pool: Vec<(String, NurbsCurve)> = Vec::with_capacity(ids.len());
                for id in &ids {
                    match self.lookup(id).unwrap() {
                        ModelObject::Curve(c) => pool.push((id.clone(), c.clone())),
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!("joinCurves: expected curve, got {}.", other.kind()),
                            );
                        }
                    }
                }

                let mut chains: Vec<(Vec<ceros_core::CurveData>, ObjectAttributes)> = Vec::new();
                let mut used = vec![false; pool.len()];
                for start_idx in 0..pool.len() {
                    if used[start_idx] {
                        continue;
                    }
                    used[start_idx] = true;
                    let attrs = pool[start_idx].1.attributes.clone();
                    let mut chain = vec![pool[start_idx].1.data.clone()];
                    let mut grew = true;
                    while grew {
                        grew = false;
                        let c_first = &chain[0];
                        let c_last = chain.last().unwrap();
                        let s_pt = ceros_core::curve_point(c_first, ceros_core::curve_domain(c_first)[0]);
                        let e_pt = ceros_core::curve_point(c_last, ceros_core::curve_domain(c_last)[1]);
                        if chain.len() > 1 && distance(s_pt, e_pt) <= snap {
                            break;
                        }
                        for j in 0..pool.len() {
                            if used[j] {
                                continue;
                            }
                            let cand = &pool[j].1.data;
                            let [d0, d1] = ceros_core::curve_domain(cand);
                            let cs = ceros_core::curve_point(cand, d0);
                            let ce = ceros_core::curve_point(cand, d1);
                            if distance(e_pt, cs) <= snap {
                                chain.push(cand.clone());
                            } else if distance(e_pt, ce) <= snap {
                                chain.push(reverse_curve(cand));
                            } else if distance(ce, s_pt) <= snap {
                                chain.insert(0, cand.clone());
                            } else if distance(cs, s_pt) <= snap {
                                chain.insert(0, reverse_curve(cand));
                            } else {
                                continue;
                            }
                            used[j] = true;
                            grew = true;
                            break;
                        }
                    }
                    chains.push((chain, attrs));
                }

                let mut out_ids = Vec::with_capacity(chains.len());
                for (pieces, attrs) in chains {
                    let joined_data = if pieces.len() == 1 {
                        pieces.into_iter().next().unwrap()
                    } else {
                        join_curves(&pieces)?
                    };
                    let mut crv = NurbsCurve::new(String::new(), joined_data)?;
                    crv.attributes = attrs;
                    out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(crv))));
                }
                if delete_input {
                    for id in &ids {
                        self.unregister(id);
                    }
                }
                Ok(Value::List(out_ids))
            }
            "explodecurves" => {
                let ids = resolve_object_id_list(
                    self,
                    ca.req(0, &["objectids", "curves"], name, "objectIds")?,
                    "explodeCurves objectIds",
                )?;
                let delete_input = ca
                    .opt(1, &["deleteinput"])
                    .map(|v| to_bool(v, "deleteInput"))
                    .transpose()?
                    .unwrap_or(false);
                let mut out_ids = Vec::new();
                for id in &ids {
                    let c = match self.lookup(id).unwrap() {
                        ModelObject::Curve(c) => c.clone(),
                        other => {
                            return fail(
                                "NOT_A_CURVE",
                                format!("explodeCurves: expected curve, got {}.", other.kind()),
                            );
                        }
                    };
                    for seg in split_curve_at_creases(&c.data) {
                        let mut sc = NurbsCurve::new(String::new(), seg)?;
                        sc.attributes = c.attributes.clone();
                        out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(sc))));
                    }
                }
                if delete_input {
                    for id in &ids {
                        self.unregister(id);
                    }
                }
                Ok(Value::List(out_ids))
            }
            "closecurve" => {
                let cid = resolve_object_id(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "closeCurve",
                )?;
                let tol = tol_or_doc(self, ca.opt(1, &["tolerance"]))?;
                let c = match self.lookup(&cid).unwrap() {
                    ModelObject::Curve(c) => c.clone(),
                    other => {
                        return fail(
                            "NOT_A_CURVE",
                            format!("closeCurve: expected curve, got {}.", other.kind()),
                        );
                    }
                };
                if c.is_closed() {
                    return Ok(Value::ObjectRef(cid));
                }
                let [d0, d1] = c.domain();
                let start = c.point_at(d0);
                let end = c.point_at(d1);
                if distance(start, end) <= tol {
                    return Ok(Value::ObjectRef(cid));
                }
                let closing = line_curve(end, start)?;
                let closed_data = join_curves(&[c.data, closing])?;
                let mut out = NurbsCurve::new(cid.clone(), closed_data)?;
                out.attributes = c.attributes;
                self.replace(&cid, ModelObject::Curve(out))?;
                Ok(Value::ObjectRef(cid))
            }
            "iscurveplanar" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "isCurvePlanar",
                )?;
                let tol = tol_or_doc(self, ca.opt(1, &["tolerance"]))?;
                if common_plane(&[&c.data], tol).is_some() {
                    return Ok(Value::Bool(true));
                }
                // Collinear/straight curves also lie in a plane!
                let [d0, d1] = c.domain();
                let a = c.point_at(d0);
                let axis = normalize(sub(c.point_at(d1), a));
                let straight = length(axis) > 0.5
                    && [0.25, 0.5, 0.75].into_iter().all(|f| {
                        let q = sub(c.point_at(d0 + (d1 - d0) * f), a);
                        length(sub(q, scale(axis, dot(q, axis)))) <= tol
                    });
                Ok(Value::Bool(straight))
            }
            "iscurvelinear" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "curveid"], name, "curve")?,
                    "isCurveLinear",
                )?;
                let tol = tol_or_doc(self, ca.opt(1, &["tolerance"]))?;
                let [d0, d1] = c.domain();
                let a = c.point_at(d0);
                let axis = normalize(sub(c.point_at(d1), a));
                let linear = length(axis) > 0.5
                    && [0.2, 0.4, 0.6, 0.8].into_iter().all(|f| {
                        let q = sub(c.point_at(d0 + (d1 - d0) * f), a);
                        length(sub(q, scale(axis, dot(q, axis)))) <= tol
                    });
                Ok(Value::Bool(linear))
            }
            "moveplane" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "movePlane plane",
                )?;
                let origin = to_point(ca.req(1, &["origin"], name, "origin")?, "movePlane origin")?;
                Ok(plane_to_val(&pl.with_origin(origin)))
            }
            "rotateplane" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "rotatePlane plane",
                )?;
                let deg = to_number(
                    ca.req(1, &["angledegrees", "angle"], name, "angleDegrees")?,
                    "rotatePlane angleDegrees",
                )?;
                let axis = to_point(
                    ca.req(2, &["axis"], name, "axis")?,
                    "rotatePlane axis",
                )?;
                let rad = deg.to_radians();
                let nx = rotate_around(pl.x_axis, [0.0; 3], axis, rad);
                let ny = rotate_around(pl.y_axis, [0.0; 3], axis, rad);
                Ok(plane_to_val(&Plane::new(pl.origin, nx, ny)?))
            }
            "planetransform" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane"], name, "plane")?),
                    "planeTransform plane",
                )?;
                let m = parse_xform_matrix(ca.req(1, &["xform", "matrix"], name, "xform")?)?;
                let o2 = xform::apply_to_point(&m, pl.origin);
                let x2 = sub(xform::apply_to_point(&m, add(pl.origin, pl.x_axis)), o2);
                let y2 = sub(xform::apply_to_point(&m, add(pl.origin, pl.y_axis)), o2);
                Ok(plane_to_val(&Plane::new(o2, x2, y2)?))
            }
            "duplicatesurfaceborder" => {
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(0, &["surface", "surfaceid"], name, "surface")?,
                    "duplicateSurfaceBorder",
                )?;
                let tol = self.tolerance();
                let mut out_ids = Vec::new();
                for chain in naked_edges(&faces, tol) {
                    if chain.len() >= 2 {
                        let crv = curve_through(String::new(), &chain)?;
                        out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(crv))));
                    }
                }
                Ok(Value::List(out_ids))
            }
            "extractisocurve" => {
                let (_, s) = get_single_surface(
                    self,
                    ca.req(0, &["surface", "surfaceid"], name, "surface")?,
                    "extractIsoCurve surface",
                )?;
                let uv = to_uv(
                    ca.req(1, &["parameter", "uv"], name, "parameter")?,
                    "extractIsoCurve parameter",
                )?;
                let dir = ca
                    .opt(2, &["direction", "dir"])
                    .map(|v| to_number(v, "direction"))
                    .transpose()?
                    .unwrap_or(2.0)
                    .round() as i64;
                let mut out_ids = Vec::new();
                if dir == 0 || dir == 2 {
                    let cu = NurbsCurve::new(String::new(), iso_curve_u(&s.data, uv[1]))?;
                    out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(cu))));
                }
                if dir == 1 || dir == 2 {
                    let cv = NurbsCurve::new(String::new(), iso_curve_v(&s.data, uv[0]))?;
                    out_ids.push(Value::ObjectRef(self.register(ModelObject::Curve(cv))));
                }
                Ok(Value::List(out_ids))
            }

            // ================================================================ 12. SolidWorks-Grade Mechanical Engineering Features
            "faceplane" => {
                let (_, faces, _) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "facePlane solid",
                )?;
                let sel = parse_single_face_selector(ca.opt(1, &["face", "selector"]), "top", "facePlane face")?;
                let wp = face_workplane(&faces, &sel, self.tolerance())?;
                Ok(plane_to_val(&wp.plane))
            }
            "fastenerspec" => {
                let s = ca
                    .req(0, &["spec", "name"], name, "spec")?
                    .as_str()
                    .ok_or_else(|| NurbsError::new("BAD_SPEC", "fastenerSpec: expected ISO string like 'M4'."))?;
                let iso = iso_fastener_spec(s)?;
                Ok(Value::Map(vec![
                    ("name".to_string(), Value::Str(iso.name.to_string())),
                    ("nominal".to_string(), Value::Number(iso.nominal)),
                    ("pitch".to_string(), Value::Number(iso.pitch)),
                    ("clearance".to_string(), Value::Number(iso.clearance)),
                    ("tap_drill".to_string(), Value::Number(iso.tap_drill)),
                    ("cbore_diam".to_string(), Value::Number(iso.cbore_diam)),
                    ("cbore_depth".to_string(), Value::Number(iso.cbore_depth)),
                    ("csink_diam".to_string(), Value::Number(iso.csink_diam)),
                    ("hex_flats".to_string(), Value::Number(iso.hex_flats)),
                    ("hex_depth".to_string(), Value::Number(iso.hex_depth)),
                ]))
            }
            "addroundedrect" | "addroundedrectangle" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane", "center", "origin"], name, "plane")?),
                    "addRoundedRect plane",
                )?;
                let w = to_positive(ca.req(1, &["width", "w"], name, "width")?, "addRoundedRect width")?;
                let h = to_positive(ca.req(2, &["height", "h"], name, "height")?, "addRoundedRect height")?;
                let r = ca
                    .opt(3, &["radius", "r", "cornerradius"])
                    .map(|v| to_number(v, "addRoundedRect radius"))
                    .transpose()?
                    .unwrap_or(0.0);
                let centered = ca
                    .opt(4, &["centered"])
                    .map(|v| to_bool(v, "centered"))
                    .transpose()?
                    .unwrap_or(true);
                let crv = NurbsCurve::new(String::new(), rounded_rect_curve(&pl, w, h, r, centered)?)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addslotcurve" => {
                let first = ca.req(0, &["plane", "start", "p0"], name, "plane_or_start")?;
                let second = ca.req(1, &["length", "end", "p1"], name, "length_or_end")?;
                let w_val = ca.req(2, &["width", "diameter", "spec"], name, "width")?;
                let width = parse_width_or_iso_clearance(w_val, "addSlotCurve width")?;

                let data = if second.as_f64().is_some() {
                    // `(plane_or_origin, length, width, center_to_center=False)`
                    let pl = to_plane(Some(first), "addSlotCurve plane")?;
                    let len_val = to_positive(second, "addSlotCurve length")?;
                    let c2c = ca
                        .opt(3, &["centertocenter", "c2c"])
                        .map(|v| to_bool(v, "centerToCenter"))
                        .transpose()?
                        .unwrap_or(false);
                    let half_span = if c2c {
                        0.5 * len_val
                    } else {
                        if len_val < width - 1e-9 {
                            return fail_hint(
                                "BAD_SLOT_LENGTH",
                                format!("addSlotCurve: overall slot length ({len_val}) must be >= width ({width})."),
                                "Pass length >= width, or set center_to_center=True.",
                            );
                        }
                        0.5 * (len_val - width).max(0.0)
                    };
                    slot_curve_2d(&pl, [-half_span, 0.0], [half_span, 0.0], width)?
                } else {
                    // `(p0, p1, width, normal=[0,0,1])`
                    let p0 = to_point(first, "addSlotCurve start")?;
                    let p1 = to_point(second, "addSlotCurve end")?;
                    let normal = ca
                        .opt(3, &["normal", "axis"])
                        .map(|v| to_point(v, "addSlotCurve normal"))
                        .transpose()?
                        .unwrap_or([0.0, 0.0, 1.0]);
                    slot_curve_3d(p0, p1, width, normal)?
                };
                let crv = NurbsCurve::new(String::new(), data)?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "addpolygon" => {
                let pl = to_plane(
                    Some(ca.req(0, &["plane", "center", "origin"], name, "plane")?),
                    "addPolygon plane",
                )?;
                let size = to_positive(
                    ca.req(1, &["radius", "size", "acrossflats"], name, "radius")?,
                    "addPolygon radius",
                )?;
                let sides = ca
                    .opt(2, &["sides", "count", "n"])
                    .map(|v| to_number(v, "addPolygon sides"))
                    .transpose()?
                    .unwrap_or(6.0)
                    .round() as usize;
                let across_flats = ca
                    .opt(3, &["acrossflats", "flats"])
                    .map(|v| to_bool(v, "acrossFlats"))
                    .transpose()?
                    .unwrap_or(false);
                let crv = NurbsCurve::new(
                    String::new(),
                    regular_polygon_curve(&pl, size, sides, across_flats)?,
                )?;
                Ok(Value::ObjectRef(self.register(ModelObject::Curve(crv))))
            }
            "extrudesolid" => {
                let c = get_curve(
                    self,
                    ca.req(0, &["curve", "profile", "curveid"], name, "curve")?,
                    "extrudeSolid curve",
                )?;
                let dir_val = ca.req(1, &["height", "direction", "distance", "vector"], name, "height")?;
                let tol = self.tolerance();
                let extrude_vec = if let Some(h) = dir_val.as_f64() {
                    if !h.is_finite() || h.abs() <= tol {
                        return fail("BAD_HEIGHT", format!("extrudeSolid: height must be non-zero, got {h}."));
                    }
                    let pts = c.points();
                    let (_, mut n, _) = ceros_brep::fit_plane(&pts);
                    if length(n) < 0.5 {
                        n = [0.0, 0.0, 1.0];
                    } else if n[2] < -0.5 || (n[2].abs() <= 0.5 && (n[0] + n[1]) < 0.0) {
                        // Default positive scalar extrusion along canonical +Z / positive half-space!
                        n = scale(n, -1.0);
                    }
                    scale(n, h)
                } else {
                    to_point(dir_val, "extrudeSolid direction")?
                };
                let faces = extrude_closed_curve_solid(&c.data, extrude_vec, tol)?;
                let obj = ModelObject::from_faces(String::new(), faces, ObjectAttributes::default())?;
                Ok(Value::ObjectRef(self.register(obj)))
            }
            "addhole"
            | "addcounterborehole"
            | "addcborehole"
            | "addcountersinkhole"
            | "addcsinkhole"
            | "addtappedhole"
            | "addhexnuthole"
            | "addcaptivenuthole"
            | "addheatsethole" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "addHole solid",
                )?;
                let face_sel = parse_single_face_selector(
                    ca.opt(1, &["face", "faceselector"]),
                    "top",
                    "addHole face",
                )?;
                let positions = match ca.opt(2, &["at", "point", "points", "position", "positions"]) {
                    Some(v) => parse_face_coords(v, "addHole at")?,
                    None => vec![FaceCoord::Local2D([0.0, 0.0])],
                };
                let spec_val = ca.opt(3, &["spec", "diameter", "size"]);
                let spec = parse_hole_spec(spec_val, "M4", "addHole spec")?;
                let depth = parse_cut_depth(ca.opt(4, &["depth"]), "addHole depth")?;

                let default_kind = match key.as_str() {
                    "addcounterborehole" | "addcborehole" => HoleKind::Counterbore,
                    "addcountersinkhole" | "addcsinkhole" => HoleKind::Countersink,
                    "addtappedhole" => {
                        let helical = ca
                            .opt(5, &["helical", "threaded"])
                            .map(|v| to_bool(v, "helical"))
                            .transpose()?
                            .unwrap_or(false);
                        if helical {
                            HoleKind::Threaded
                        } else {
                            HoleKind::TapDrill
                        }
                    }
                    "addhexnuthole" => HoleKind::HexNut,
                    "addcaptivenuthole" => HoleKind::CaptiveNut,
                    "addheatsethole" => HoleKind::HeatSet,
                    _ => HoleKind::Clearance,
                };
                let kind = match ca.kw(&["kind", "type", "holestyle", "style"]) {
                    Some(v) => {
                        let ks = v.as_str().ok_or_else(|| {
                            NurbsError::new("BAD_HOLE_KIND", "addHole kind must be a string.")
                        })?;
                        HoleKind::parse(ks)?
                    }
                    None => {
                        if key == "addhole" {
                            if let Some(v5) = args.get(5).filter(|v| v.as_str().is_some()) {
                                HoleKind::parse(v5.as_str().unwrap())?
                            } else {
                                default_kind
                            }
                        } else {
                            default_kind
                        }
                    }
                };
                let cb_diam = ca
                    .kw(&["cborediam", "cborediameter", "csinkdiam", "headdiameter"])
                    .map(|v| to_positive(v, "addHole head diameter"))
                    .transpose()?;
                let cb_depth = ca
                    .kw(&["cboredepth", "headdepth", "nutdepth"])
                    .map(|v| to_positive(v, "addHole head depth"))
                    .transpose()?;
                let fit = parse_fit_opt(&ca)?;
                let teardrop = ca
                    .kw(&["teardrop"])
                    .map(|v| to_bool(v, "teardrop"))
                    .transpose()?
                    .unwrap_or(false);
                let sacrificial_bridge = match ca.kw(&["sacrificialbridge", "bridge", "bridgelayer"]) {
                    None | Some(Value::Null) | Some(Value::Bool(false)) => None,
                    Some(Value::Bool(true)) => Some(self.print_profile().layer_height_mm),
                    Some(v) => {
                        let t = to_number(v, "sacrificial_bridge")?;
                        if t > 0.0 {
                            Some(t)
                        } else {
                            None
                        }
                    }
                };
                let side_slot = ca
                    .kw(&["sideslot", "chute", "nutslot"])
                    .map(|v| to_bool(v, "side_slot"))
                    .transpose()?
                    .unwrap_or(false);
                let slot_dir = ca
                    .kw(&["slotdir", "chutedir"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| to_uv(v, "slot_dir"))
                    .transpose()?;
                let heat_set_relief = ca
                    .kw(&["relief", "threadrelief"])
                    .filter(|v| !matches!(v, Value::Null))
                    .map(|v| to_bool(v, "relief"))
                    .transpose()?;

                let new_faces = cut_holes_with_options(
                    &faces,
                    &face_sel,
                    &positions,
                    &spec,
                    kind,
                    depth,
                    &HoleOptions {
                        cbore_diameter_override: cb_diam,
                        cbore_depth_override: cb_depth,
                        fit,
                        profile: self.print_profile(),
                        teardrop,
                        sacrificial_bridge,
                        side_slot,
                        slot_dir,
                        heat_set_relief,
                    },
                    self.tolerance(),
                )?;
                let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "addslot" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "addSlot solid",
                )?;
                let face_sel = parse_single_face_selector(
                    ca.opt(1, &["face", "faceselector"]),
                    "top",
                    "addSlot face",
                )?;
                let start = parse_face_coord(
                    ca.req(2, &["start", "p0", "a"], name, "start")?,
                    "addSlot start",
                )?;
                let end = parse_face_coord(
                    ca.req(3, &["end", "p1", "b"], name, "end")?,
                    "addSlot end",
                )?;
                let w_val = ca.req(4, &["width", "diameter", "spec"], name, "width")?;
                let width = parse_width_or_iso_clearance(w_val, "addSlot width")?;
                let depth = parse_cut_depth(ca.opt(5, &["depth"]), "addSlot depth")?;
                let fit = parse_fit_opt(&ca)?;

                let new_faces = cut_slot_with_fit(
                    &faces,
                    &face_sel,
                    start,
                    end,
                    width,
                    depth,
                    fit,
                    self.print_profile(),
                    self.tolerance(),
                )?;
                let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "addpocket" | "pocket" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "addPocket solid",
                )?;
                let face_sel = parse_single_face_selector(
                    ca.opt(1, &["face", "faceselector"]),
                    "top",
                    "addPocket face",
                )?;
                let profile = parse_profile_spec(self, &ca, 2, "addPocket")?;
                let depth_val = if ca.kw(&["profile", "curve"]).is_some()
                    || args.get(2).is_some_and(|v| try_resolve_obj(self, v).is_some())
                {
                    ca.opt(3, &["depth"])
                } else {
                    ca.kw(&["depth"])
                };
                let depth = parse_cut_depth(depth_val, "addPocket depth")?;
                let fit = parse_fit_opt(&ca)?;

                let new_faces = cut_pocket_with_fit(
                    &faces,
                    &face_sel,
                    &profile,
                    depth,
                    fit,
                    self.print_profile(),
                    self.tolerance(),
                )?;
                let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "addboss" | "boss" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "addBoss solid",
                )?;
                let face_sel = parse_single_face_selector(
                    ca.opt(1, &["face", "faceselector"]),
                    "top",
                    "addBoss face",
                )?;
                let profile = parse_profile_spec(self, &ca, 2, "addBoss")?;
                let h_val = if ca.kw(&["height", "extrude", "h"]).is_some() {
                    ca.kw(&["height", "extrude", "h"]).unwrap()
                } else if args.get(2).is_some_and(|v| try_resolve_obj(self, v).is_some()) {
                    ca.req(3, &["height", "extrude", "h"], name, "height")?
                } else {
                    ca.req(2, &["height", "extrude", "h"], name, "height")?
                };
                let height = to_positive(h_val, "addBoss height")?;
                let fit = parse_fit_opt(&ca)?;

                let new_faces = add_boss_with_fit(
                    &faces,
                    &face_sel,
                    &profile,
                    height,
                    fit,
                    self.print_profile(),
                    self.tolerance(),
                )?;
                let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "printprofile" | "setprintprofile" => {
                let mut prof = self.print_profile();
                if let Some(p_val) = ca.opt(0, &["process", "kind", "mode"]) {
                    let s = p_val.as_str().ok_or_else(|| {
                        NurbsError::new("BAD_PROCESS", "PrintProfile: process must be 'fdm', 'sla', or 'cnc'.")
                    })?;
                    prof.process = ProcessKind::parse(s)?;
                }
                if let Some(n_val) = ca.opt(1, &["nozzle", "nozzlemm", "nozzlediameter"]) {
                    prof.nozzle_mm = to_positive(n_val, "PrintProfile nozzle")?;
                }
                if let Some(l_val) = ca.opt(2, &["layer", "layerheight", "layerheightmm", "lh"]) {
                    prof.layer_height_mm = to_positive(l_val, "PrintProfile layer")?;
                }
                self.set_print_profile(prof);
                Ok(Value::Map(vec![
                    ("process".to_string(), Value::Str(prof.process.as_str().to_string())),
                    ("nozzle".to_string(), Value::Number(prof.nozzle_mm)),
                    ("layer".to_string(), Value::Number(prof.layer_height_mm)),
                    ("nozzle_mm".to_string(), Value::Number(prof.nozzle_mm)),
                    ("layer_height_mm".to_string(), Value::Number(prof.layer_height_mm)),
                ]))
            }
            "addsnapfit" | "snapfit" => {
                let solid_opt = ca.opt(0, &["solid", "objectid", "brep"]);
                let at = match ca.opt(2, &["at", "point", "center", "position"]) {
                    Some(v) => parse_face_coord(v, "addSnapFit at")?,
                    None => FaceCoord::Local2D([0.0, 0.0]),
                };
                let width = ca
                    .opt(3, &["width", "w"])
                    .map(|v| to_positive(v, "addSnapFit width"))
                    .transpose()?
                    .unwrap_or(8.0);
                let height = ca
                    .opt(4, &["height", "h"])
                    .map(|v| to_positive(v, "addSnapFit height"))
                    .transpose()?
                    .unwrap_or(12.0);
                let thickness = ca
                    .opt(5, &["thickness", "t"])
                    .map(|v| to_positive(v, "addSnapFit thickness"))
                    .transpose()?
                    .unwrap_or(1.8);
                let overhang = ca
                    .opt(6, &["overhang", "catch", "lip"])
                    .map(|v| to_positive(v, "addSnapFit overhang"))
                    .transpose()?
                    .unwrap_or(1.2);
                let dir = ca
                    .opt(7, &["dir", "direction"])
                    .map(|v| to_uv(v, "addSnapFit dir"))
                    .transpose()?
                    .unwrap_or([1.0, 0.0]);

                let params = SnapFitParams {
                    at,
                    width,
                    height,
                    thickness,
                    overhang,
                    dir,
                };

                if let Some(s_val) = solid_opt {
                    let (obj_id, faces, attrs) = get_faces(self, s_val, "addSnapFit solid")?;
                    let face_sel = parse_single_face_selector(
                        ca.opt(1, &["face", "faceselector"]),
                        "top",
                        "addSnapFit face",
                    )?;
                    let new_faces =
                        add_snap_fit_to_solid(&faces, &face_sel, &params, self.tolerance())?;
                    let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                    let id = self.replace(&obj_id, new_obj)?;
                    Ok(Value::ObjectRef(id))
                } else {
                    let pl = to_plane(ca.kw(&["plane"]), "addSnapFit plane")?;
                    let faces = build_snap_fit_solid(&pl, &params, 0.0, self.tolerance())?;
                    let attrs = ObjectAttributes {
                        name: Some("snap_fit".to_string()),
                        layer: Some("mounts".to_string()),
                        color: Some([226, 132, 46]),
                        ..ObjectAttributes::default()
                    };
                    let obj = ModelObject::from_faces(String::new(), faces, attrs)?;
                    Ok(Value::ObjectRef(self.register(obj)))
                }
            }
            "addmount" => {
                let kind_raw = ca
                    .req(0, &["kind", "type", "mount"], name, "kind")?
                    .as_str()
                    .ok_or_else(|| NurbsError::new("BAD_MOUNT_KIND", "AddMount: kind must be a string."))?;
                let mk = kind_raw
                    .trim()
                    .to_ascii_lowercase()
                    .replace(['-', '_', ' '], "");

                let mount_spec = match mk.as_str() {
                    "gridfinity" => {
                        let ux = ca
                            .opt(1, &["ux", "nx", "unitsx"])
                            .map(|v| to_number(v, "ux"))
                            .transpose()?
                            .unwrap_or(1.0)
                            .round() as usize;
                        let uy = ca
                            .opt(2, &["uy", "ny", "unitsy"])
                            .map(|v| to_number(v, "uy"))
                            .transpose()?
                            .unwrap_or(1.0)
                            .round() as usize;
                        let magnet_holes = ca
                            .opt(3, &["magnetholes", "magnets"])
                            .map(|v| to_bool(v, "magnet_holes"))
                            .transpose()?
                            .unwrap_or(true);
                        let screw_holes = ca
                            .opt(4, &["screwholes", "screws"])
                            .map(|v| to_bool(v, "screw_holes"))
                            .transpose()?
                            .unwrap_or(false);
                        MountSpec::Gridfinity {
                            ux,
                            uy,
                            magnet_holes,
                            screw_holes,
                        }
                    }
                    "skadis" | "ikeaskadis" => {
                        let hooks = ca
                            .opt(1, &["hooks", "count", "n"])
                            .map(|v| to_number(v, "hooks"))
                            .transpose()?
                            .unwrap_or(2.0)
                            .round() as usize;
                        let spacing = ca
                            .opt(2, &["spacing", "pitch"])
                            .map(|v| to_positive(v, "spacing"))
                            .transpose()?
                            .unwrap_or(40.0);
                        let backplate = ca
                            .opt(3, &["backplate", "plate"])
                            .map(|v| to_bool(v, "backplate"))
                            .transpose()?
                            .unwrap_or(true);
                        MountSpec::Skadis {
                            hooks,
                            spacing,
                            backplate,
                        }
                    }
                    "gopro" | "actioncam" => {
                        let prongs = ca
                            .opt(1, &["prongs", "fins", "tabs"])
                            .map(|v| to_number(v, "prongs"))
                            .transpose()?
                            .unwrap_or(2.0)
                            .round() as usize;
                        let height = ca
                            .opt(2, &["height", "h"])
                            .map(|v| to_positive(v, "height"))
                            .transpose()?
                            .unwrap_or(16.0);
                        let teardrop = ca
                            .opt(3, &["teardrop"])
                            .map(|v| to_bool(v, "teardrop"))
                            .transpose()?
                            .unwrap_or(true);
                        MountSpec::GoPro {
                            prongs,
                            height,
                            teardrop,
                        }
                    }
                    "vesa" => {
                        let size = ca
                            .opt(1, &["size", "pitch", "pattern"])
                            .map(|v| to_positive(v, "size"))
                            .transpose()?
                            .unwrap_or(75.0);
                        let thickness = ca
                            .opt(2, &["thickness", "t"])
                            .map(|v| to_positive(v, "thickness"))
                            .transpose()?
                            .unwrap_or(4.0);
                        let countersunk = ca
                            .opt(3, &["countersunk", "csink"])
                            .map(|v| to_bool(v, "countersunk"))
                            .transpose()?
                            .unwrap_or(false);
                        MountSpec::Vesa {
                            size,
                            thickness,
                            countersunk,
                        }
                    }
                    "extrusion2020" | "2020" | "vslot2020" | "tslot2020" => {
                        let length = ca
                            .opt(1, &["length", "span", "l"])
                            .map(|v| to_positive(v, "length"))
                            .transpose()?
                            .unwrap_or(24.0);
                        MountSpec::Extrusion2020 { length }
                    }
                    "din35" | "din" | "dinrail" => {
                        let width = ca
                            .opt(1, &["width", "w"])
                            .map(|v| to_positive(v, "width"))
                            .transpose()?
                            .unwrap_or(16.0);
                        MountSpec::Din35 { width }
                    }
                    other => {
                        return fail_hint(
                            "BAD_MOUNT_KIND",
                            format!("Unknown mount kind '{other}'."),
                            "Supported mounts: 'gridfinity', 'skadis', 'gopro', 'vesa', 'extrusion2020', 'din35'.",
                        );
                    }
                };

                let mut res = build_mount(&mount_spec, self.print_profile(), self.tolerance())?;
                if let Some(custom_name) = ca.kw(&["name"]).and_then(Value::as_str) {
                    res.name = custom_name.to_string();
                }
                if let Some(custom_layer) = ca.kw(&["layer"]).and_then(Value::as_str) {
                    res.layer = custom_layer.to_string();
                }
                if let Some(col_val) = ca.kw(&["color"]) {
                    res.color = parse_color_arg(col_val, "AddMount color")?;
                }

                let attrs = ObjectAttributes {
                    name: Some(res.name),
                    layer: Some(res.layer),
                    color: Some(res.color),
                    ..ObjectAttributes::default()
                };
                let obj = ModelObject::from_faces(String::new(), res.faces, attrs)?;
                let id = self.register(obj);
                for mut anc in res.anchors {
                    anc.owner_id = Some(id.clone());
                    self.set_anchor(anc);
                }
                Ok(Value::ObjectRef(id))
            }
            "orientforprint" | "autoorient" => {
                let first_opt = ca.opt(0, &["objids", "objectids", "objects", "object", "solid"]);
                let (ids, overhang_deg) = if let Some(v0) = first_opt {
                    if v0.as_f64().is_some() && ca.kw(&["overhangdeg", "overhang"]).is_none() {
                        (None, to_positive(v0, "overhang_deg")?)
                    } else {
                        let resolved = resolve_object_id_list(self, v0, "OrientForPrint obj_ids")?;
                        let ov = ca
                            .opt(1, &["overhangdeg", "overhang"])
                            .map(|v| to_positive(v, "overhang_deg"))
                            .transpose()?
                            .unwrap_or(45.0);
                        (Some(resolved), ov)
                    }
                } else {
                    let ov = ca
                        .opt(1, &["overhangdeg", "overhang"])
                        .map(|v| to_positive(v, "overhang_deg"))
                        .transpose()?
                        .unwrap_or(45.0);
                    (None, ov)
                };

                let res = self.orient_for_print(ids.as_deref(), overhang_deg)?;
                Ok(Value::Map(vec![
                    ("rotation_deg".to_string(), Value::Number(res.rotation_deg)),
                    ("rotation_axis".to_string(), vec3_val(res.rotation_axis)),
                    ("bed_contact_mm2".to_string(), Value::Number(res.bed_contact_mm2)),
                    ("overhang_ratio".to_string(), Value::Number(res.overhang_ratio)),
                ]))
            }
            "checkprintability" | "dfmlint" => {
                let overhang_deg = ca
                    .opt(0, &["overhangdeg", "overhang", "angle"])
                    .map(|v| to_positive(v, "overhang_deg"))
                    .transpose()?
                    .unwrap_or(45.0);
                let rep = self.check_printability(overhang_deg);
                let json_val = serde_json::to_value(&rep)
                    .map_err(|e| NurbsError::new("JSON_ERROR", e.to_string()))?;
                Ok(json_to_runtime_val(&json_val))
            }
            "addrib" | "rib" => {
                let (obj_id, faces, attrs) = get_faces(
                    self,
                    ca.req(0, &["solid", "objectid", "brep"], name, "solid")?,
                    "addRib solid",
                )?;
                let new_faces = if let Some(pts_val) = ca.kw(&["points", "polygon"]) {
                    let pts = to_points(pts_val, "addRib points", 3)?;
                    let thick = ca
                        .opt(1, &["thickness", "width"])
                        .map(|v| to_positive(v, "addRib thickness"))
                        .transpose()?
                        .unwrap_or(3.0);
                    add_rib(
                        &faces,
                        [0.0; 3],
                        [0.0; 3],
                        thick,
                        [0.0, 0.0, 1.0],
                        Some(&pts),
                        self.tolerance(),
                    )?
                } else {
                    let p0 = to_point(ca.req(1, &["p0", "start", "top"], name, "p0")?, "addRib p0")?;
                    let p1 = to_point(ca.req(2, &["p1", "end", "foot"], name, "p1")?, "addRib p1")?;
                    let thick = ca
                        .opt(3, &["thickness", "width"])
                        .map(|v| to_positive(v, "addRib thickness"))
                        .transpose()?
                        .unwrap_or(3.0);
                    let up = ca
                        .opt(4, &["up", "upaxis", "axis"])
                        .map(|v| to_point(v, "addRib up"))
                        .transpose()?
                        .unwrap_or([0.0, 0.0, 1.0]);
                    add_rib(&faces, p0, p1, thick, up, None, self.tolerance())?
                };
                let new_obj = ModelObject::from_faces(String::new(), new_faces, attrs)?;
                let id = self.replace(&obj_id, new_obj)?;
                Ok(Value::ObjectRef(id))
            }
            "polarpattern" | "polararray" => {
                let src_id = resolve_object_id(
                    self,
                    ca.req(0, &["objectid", "object", "ref"], name, "objectId")?,
                    "polarPattern objectId",
                )?;
                let count = to_number(ca.req(1, &["count", "n"], name, "count")?, "polarPattern count")?
                    .round() as isize;
                if count < 1 {
                    return fail("BAD_COUNT", format!("polarPattern: count must be >= 1, got {count}."));
                }
                let angle_deg = ca
                    .opt(2, &["angle", "angledegrees", "fillangle"])
                    .map(|v| to_number(v, "polarPattern angle"))
                    .transpose()?
                    .unwrap_or(360.0);
                let center = ca
                    .opt(3, &["center", "origin"])
                    .map(|v| to_point(v, "polarPattern center"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 0.0]);
                let axis = ca
                    .opt(4, &["axis", "normal"])
                    .map(|v| to_point(v, "polarPattern axis"))
                    .transpose()?
                    .unwrap_or([0.0, 0.0, 1.0]);
                if length(axis) < 1e-9 {
                    return fail("BAD_AXIS", "polarPattern: axis must be non-zero.");
                }

                let step_deg = if count == 1 {
                    0.0
                } else if (angle_deg.abs() - 360.0).abs() <= 1e-6 {
                    angle_deg / (count as f64)
                } else {
                    angle_deg / ((count - 1) as f64)
                };

                let mut ids = Vec::with_capacity(count as usize);
                ids.push(src_id.clone());
                for i in 1..(count as usize) {
                    let rad = (step_deg * (i as f64)).to_radians();
                    let m = xform::rotation(rad, axis, center);
                    ids.push(self.apply_xform(&src_id, &m, true));
                }
                finish_pattern_op(self, &ca, ids, name)
            }
            "linearpattern" | "lineararray" => {
                let src_id = resolve_object_id(
                    self,
                    ca.req(0, &["objectid", "object", "ref"], name, "objectId")?,
                    "linearPattern objectId",
                )?;
                let dir_raw = to_point(
                    ca.req(1, &["direction", "step", "vector"], name, "direction")?,
                    "linearPattern direction",
                )?;
                let count = to_number(ca.req(2, &["count", "n"], name, "count")?, "linearPattern count")?
                    .round() as isize;
                if count < 1 {
                    return fail("BAD_COUNT", format!("linearPattern: count must be >= 1, got {count}."));
                }
                let step_vec = if let Some(sp_val) = ca.opt(3, &["spacing", "distance"]) {
                    let sp = to_number(sp_val, "linearPattern spacing")?;
                    let u = normalize(dir_raw);
                    if length(u) < 0.5 {
                        return fail("BAD_DIRECTION", "linearPattern: direction must be non-zero.");
                    }
                    scale(u, sp)
                } else {
                    dir_raw
                };

                let mut ids = Vec::with_capacity(count as usize);
                ids.push(src_id.clone());
                for i in 1..(count as usize) {
                    let m = xform::translation(scale(step_vec, i as f64));
                    ids.push(self.apply_xform(&src_id, &m, true));
                }
                finish_pattern_op(self, &ca, ids, name)
            }
            "gridpattern" | "rectangularpattern" | "rectarray" => {
                let src_id = resolve_object_id(
                    self,
                    ca.req(0, &["objectid", "object", "ref"], name, "objectId")?,
                    "gridPattern objectId",
                )?;
                let nx = to_number(ca.req(1, &["countx", "nx"], name, "countX")?, "gridPattern countX")?
                    .round() as isize;
                let ny = to_number(ca.req(2, &["county", "ny"], name, "countY")?, "gridPattern countY")?
                    .round() as isize;
                if nx < 1 || ny < 1 {
                    return fail("BAD_COUNT", format!("gridPattern: countX ({nx}) and countY ({ny}) must be >= 1."));
                }
                let sx = to_number(
                    ca.req(3, &["spacingx", "dx", "stepx"], name, "spacingX")?,
                    "gridPattern spacingX",
                )?;
                let sy = to_number(
                    ca.req(4, &["spacingy", "dy", "stepy"], name, "spacingY")?,
                    "gridPattern spacingY",
                )?;
                let pl = to_plane(ca.opt(5, &["plane"]), "gridPattern plane")?;
                let centered = ca
                    .opt(6, &["centered"])
                    .map(|v| to_bool(v, "centered"))
                    .transpose()?
                    .unwrap_or(false);

                let u0 = if centered {
                    -0.5 * ((nx - 1) as f64) * sx
                } else {
                    0.0
                };
                let v0 = if centered {
                    -0.5 * ((ny - 1) as f64) * sy
                } else {
                    0.0
                };

                // Move original `src_id` to `(0, 0)` grid slot (`(u0, v0)`) and clone remaining `nx * ny - 1` slots!
                let base_delta = add(scale(pl.x_axis, u0), scale(pl.y_axis, v0));
                if length(base_delta) > 1e-12 {
                    self.apply_xform(&src_id, &xform::translation(base_delta), false);
                }
                let mut ids = Vec::with_capacity((nx * ny) as usize);
                ids.push(src_id.clone());
                for iy in 0..(ny as usize) {
                    for ix in 0..(nx as usize) {
                        if ix == 0 && iy == 0 {
                            continue;
                        }
                        let delta = add(
                            scale(pl.x_axis, (ix as f64) * sx),
                            scale(pl.y_axis, (iy as f64) * sy),
                        );
                        ids.push(self.apply_xform(&src_id, &xform::translation(delta), true));
                    }
                }
                finish_pattern_op(self, &ca, ids, name)
            }

            _ => fail_hint(
                "UNKNOWN_RS_METHOD",
                format!("Unknown rhinoscriptsyntax function `rs.{name}`."),
                "Check method spelling (e.g. AddCircle, AddLoftSrf, BooleanUnion, BooleanDifference, FilletEdges, PlaceOn).",
            ),
        }
    }
}

// ---------------------------------------------------------------- Document Internal Helpers

impl Document {
    fn apply_xform(&mut self, id: &str, m: &Xform, copy: bool) -> String {
        if copy {
            let mut cloned = self.lookup(id).unwrap().clone();
            cloned.set_id(String::new());
            cloned.transform(m);
            self.register(cloned)
        } else {
            let obj = self.lookup_mut(id).unwrap();
            obj.transform(m);
            obj.id().to_string()
        }
    }

    fn combined_bbox(&self, ids: &[String]) -> (Vec3, Vec3) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let tol = self.tolerance();
        for id in ids {
            let (_, olo, ohi) = self.lookup(id).unwrap().bounding_box(tol);
            for k in 0..3 {
                lo[k] = lo[k].min(olo[k]);
                hi[k] = hi[k].max(ohi[k]);
            }
        }
        if !lo[0].is_finite() {
            ([0.0; 3], [0.0; 3])
        } else {
            (lo, hi)
        }
    }

    fn compute_area_integrals(
        &self,
        v: &Value,
        what: &str,
    ) -> NurbsResult<(FaceIntegrals, FaceIntegrals)> {
        let (_, faces, _) = get_faces(self, v, what)?;
        let parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
            .iter()
            .map(|f| face_integrals(&f.data, &face_region(f), 1.0))
            .collect();
        Ok(sum_integrals(&parts))
    }

    fn compute_volume_integrals(
        &self,
        v: &Value,
        what: &str,
    ) -> NurbsResult<(FaceIntegrals, FaceIntegrals)> {
        let (_, faces, _) = get_faces(self, v, what)?;
        if !is_closed_solid(&faces, self.tolerance()) {
            return fail_hint(
                "NOT_CLOSED",
                format!("{what}: the object is not closed, so it has no volume."),
                "Close it first, e.g. with capPlanarHoles; check with isPolysurfaceClosed.",
            );
        }
        let signs = outward_signs(&faces, &faces);
        let parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
            .iter()
            .zip(signs.iter())
            .map(|(f, &sg)| face_integrals(&f.data, &face_region(f), sg))
            .collect();
        Ok(sum_integrals(&parts))
    }

    fn run_boolean(
        &mut self,
        op: BooleanOp,
        ids0: &[String],
        ids1: &[String],
        delete_input: bool,
        what: &str,
    ) -> NurbsResult<Value> {
        if ids0.is_empty() || ids1.is_empty() {
            return fail("TOO_FEW_OBJECTS", format!("{what}: requires non-empty input sets."));
        }
        let tol = self.tolerance();
        let mut faces0 = Vec::with_capacity(ids0.len());
        let mut attrs0 = ObjectAttributes::default();
        for (i, id) in ids0.iter().enumerate() {
            let obj = self.lookup(id).unwrap();
            if i == 0 {
                attrs0 = obj.attributes().clone();
            }
            let fs = obj.faces()?;
            require_closed(&fs, tol, what)?;
            faces0.push(fs);
        }
        let mut faces1 = Vec::with_capacity(ids1.len());
        for id in ids1 {
            let fs = self.lookup(id).unwrap().faces()?;
            require_closed(&fs, tol, what)?;
            faces1.push(fs);
        }

        let mut results: Vec<Vec<NurbsSurface>> = Vec::new();
        if op == BooleanOp::Union {
            let mut acc = faces0[0].clone();
            for other in faces0[1..].iter().chain(faces1.iter()) {
                acc = boolean_faces(&acc, other, BooleanOp::Union, tol)?;
            }
            results.push(acc);
        } else {
            for a in &faces0 {
                let mut acc = a.clone();
                for b in &faces1 {
                    if acc.is_empty() {
                        break;
                    }
                    acc = boolean_faces(&acc, b, op, tol)?;
                }
                results.push(acc);
            }
        }

        let mut out_ids = Vec::new();
        for faces in results {
            if faces.is_empty() {
                continue;
            }
            for solid in group_shells(connected_components(&faces, tol, &[])) {
                let obj = ModelObject::from_faces(String::new(), solid, attrs0.clone())?;
                out_ids.push(Value::ObjectRef(self.register(obj)));
            }
        }

        if delete_input {
            for id in ids0.iter().chain(ids1.iter()) {
                self.unregister(id);
            }
        }

        Ok(Value::List(out_ids))
    }
}

fn parse_xform_matrix(v: &Value) -> NurbsResult<Xform> {
    let rows = v.as_list().ok_or_else(|| {
        NurbsError::new("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.")
    })?;
    if rows.len() != 4 {
        return fail("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.");
    }
    let mut m = [[0.0; 4]; 4];
    for (r, row_val) in rows.iter().enumerate() {
        let cols = row_val.as_list().ok_or_else(|| {
            NurbsError::new("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.")
        })?;
        if cols.len() != 4 {
            return fail("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.");
        }
        for (c, cell) in cols.iter().enumerate() {
            let n = cell.as_f64().ok_or_else(|| {
                NurbsError::new("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.")
            })?;
            if !n.is_finite() {
                return fail("BAD_MATRIX", "transformObject: matrix must be 4x4 finite numbers.");
            }
            m[r][c] = n;
        }
    }
    Ok(m)
}

// ---------------------------------------------------------------- Mechanical Engineering Feature Parsers

fn parse_fit_opt(ca: &CallArgs<'_>) -> NurbsResult<Option<FitClass>> {
    match ca.kw(&["fit", "fitclass", "allowance"]) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => {
            let s = v
                .as_str()
                .ok_or_else(|| NurbsError::new("BAD_FIT_CLASS", "fit must be a string (e.g. 'clearance', 'press', 'free', 'print_in_place', 'exact')."))?;
            Ok(Some(FitClass::parse(s)?))
        }
    }
}

fn json_to_runtime_val(v: &serde_json::Value) -> Value {
    match v {
        serde_json::Value::Null => Value::Null,
        serde_json::Value::Bool(b) => Value::Bool(*b),
        serde_json::Value::Number(n) => Value::Number(n.as_f64().unwrap_or(0.0)),
        serde_json::Value::String(s) => Value::Str(s.clone()),
        serde_json::Value::Array(arr) => Value::List(arr.iter().map(json_to_runtime_val).collect()),
        serde_json::Value::Object(map) => Value::Map(
            map.iter()
                .map(|(k, val)| (k.clone(), json_to_runtime_val(val)))
                .collect(),
        ),
    }
}

fn parse_single_face_selector(
    v: Option<&Value>,
    default_tok: &str,
    what: &str,
) -> NurbsResult<FaceSelector> {
    let sels = parse_face_selectors(v, what)?;
    Ok(sels
        .into_iter()
        .next()
        .unwrap_or_else(|| FaceSelector::Semantic(default_tok.to_string())))
}

fn parse_face_coord(v: &Value, what: &str) -> NurbsResult<FaceCoord> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::with_hint(
            "BAD_COORD",
            format!("{what}: expected [u, v] face-local offset or [x, y, z] 3D point, got {v}."),
            "Pass [u, v] (mm offset from face center) or [x, y, z] (world 3D point).",
        )
    })?;
    match items.len() {
        2 => Ok(FaceCoord::Local2D([
            to_number(&items[0], "u")?,
            to_number(&items[1], "v")?,
        ])),
        3 => Ok(FaceCoord::World3D([
            to_number(&items[0], "x")?,
            to_number(&items[1], "y")?,
            to_number(&items[2], "z")?,
        ])),
        _ => fail(
            "BAD_COORD",
            format!("{what}: expected 2D [u, v] or 3D [x, y, z] point, got length {}.", items.len()),
        ),
    }
}

fn parse_face_coords(v: &Value, what: &str) -> NurbsResult<Vec<FaceCoord>> {
    let items = v.as_list().ok_or_else(|| {
        NurbsError::new(
            "BAD_COORDS",
            format!("{what}: expected [u, v], [x, y, z], or a list of coordinates, got {v}."),
        )
    })?;
    if items.is_empty() {
        return fail("EMPTY_POSITIONS", format!("{what}: coordinate list cannot be empty."));
    }
    if (items.len() == 2 || items.len() == 3) && items.iter().all(|x| x.as_f64().is_some()) {
        return Ok(vec![parse_face_coord(v, what)?]);
    }
    let mut out = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        out.push(parse_face_coord(item, &format!("{what}[{i}]"))?);
    }
    Ok(out)
}

fn parse_cut_depth(v: Option<&Value>, what: &str) -> NurbsResult<CutDepth> {
    match v {
        None | Some(Value::Null) => Ok(CutDepth::ThroughAll),
        Some(Value::Str(s)) => {
            let low = s.trim().to_ascii_lowercase().replace(['-', '_'], "");
            if low == "through" || low == "throughall" || low == "all" || low == "thru" {
                Ok(CutDepth::ThroughAll)
            } else if let Ok(d) = s.trim().parse::<f64>() {
                Ok(CutDepth::Blind(d))
            } else {
                fail_hint(
                    "BAD_DEPTH",
                    format!("{what}: unknown depth string '{s}'."),
                    "Use 'through' (or None) for through-all, or a positive number in mm for blind depth.",
                )
            }
        }
        Some(val) => Ok(CutDepth::Blind(to_positive(val, what)?)),
    }
}

fn parse_hole_spec(
    v: Option<&Value>,
    default_iso: &str,
    what: &str,
) -> NurbsResult<HoleDiameterSpec> {
    match v {
        None | Some(Value::Null) => HoleDiameterSpec::parse_str(default_iso),
        Some(Value::Str(s)) => HoleDiameterSpec::parse_str(s),
        Some(val) => Ok(HoleDiameterSpec::Diameter(to_positive(val, what)?)),
    }
}

fn parse_width_or_iso_clearance(v: &Value, what: &str) -> NurbsResult<f64> {
    if let Some(s) = v.as_str() {
        if let Ok(d) = s.trim().parse::<f64>() {
            if !(d > 0.0 && d.is_finite()) {
                return fail("BAD_WIDTH", format!("{what}: width must be > 0, got {d}."));
            }
            return Ok(d);
        }
        return Ok(iso_fastener_spec(s)?.clearance);
    }
    to_positive(v, what)
}

fn parse_profile_spec(
    doc: &Document,
    ca: &CallArgs<'_>,
    pos_idx: usize,
    fn_name: &str,
) -> NurbsResult<ProfileSpec> {
    if let Some(prof_val) = ca.kw(&["profile", "curve", "curveid"]) {
        let c = get_curve(doc, prof_val, &format!("{fn_name} profile"))?;
        return Ok(ProfileSpec::Curve(c.data));
    }
    if let Some(pos_val) = ca.args.get(pos_idx) {
        if matches!(try_resolve_obj(doc, pos_val), Some(ModelObject::Curve(_))) {
            let c = get_curve(doc, pos_val, &format!("{fn_name} profile"))?;
            return Ok(ProfileSpec::Curve(c.data));
        }
    }

    let center = match ca.kw(&["at", "center", "point", "position"]) {
        Some(v) => parse_face_coord(v, &format!("{fn_name} at"))?,
        None => FaceCoord::Local2D([0.0, 0.0]),
    };

    if let Some(sides_val) = ca.kw(&["sides"]) {
        let sides = to_number(sides_val, "sides")?.round() as usize;
        let size = if let Some(af) = ca.kw(&["acrossflats", "flats"]) {
            let s = to_positive(af, "acrossFlats")?;
            return Ok(ProfileSpec::Polygon {
                center,
                size: s,
                sides,
                across_flats: true,
            });
        } else {
            to_positive(
                ca.kw(&["size", "radius"])
                    .ok_or_else(|| NurbsError::new("MISSING_ARG", format!("{fn_name}: polygon needs `size` or `across_flats`.")))?,
                "size",
            )?
        };
        return Ok(ProfileSpec::Polygon {
            center,
            size,
            sides,
            across_flats: false,
        });
    }

    if let Some(d_val) = ca.kw(&["diameter", "diam"]) {
        return Ok(ProfileSpec::Circle {
            center,
            diameter: parse_width_or_iso_clearance(d_val, &format!("{fn_name} diameter"))?,
        });
    }
    if let Some(r_val) = ca.kw(&["circleradius"]) {
        return Ok(ProfileSpec::Circle {
            center,
            diameter: 2.0 * to_positive(r_val, &format!("{fn_name} circleRadius"))?,
        });
    }

    if let (Some(w_val), Some(h_val)) = (
        ca.kw(&["width", "w", "dx"]),
        ca.kw(&["length", "depth2d", "span", "dy"]).or_else(|| {
            if fn_name == "addPocket" {
                ca.kw(&["height", "h"])
            } else {
                ca.kw(&["widthy", "ly"])
            }
        }),
    ) {
        let corner_radius = ca
            .kw(&["radius", "cornerradius", "r"])
            .map(|v| to_number(v, "cornerRadius"))
            .transpose()?
            .unwrap_or(0.0);
        return Ok(ProfileSpec::Rect {
            center,
            width: to_positive(w_val, "width")?,
            height: to_positive(h_val, "length/height")?,
            corner_radius,
        });
    }

    fail_hint(
        "MISSING_PROFILE",
        format!("{fn_name}: specify `profile=curve_id`, `diameter=...`, or `width=...` & `length=...` (/`height=...`)."),
        "Example: rs.AddPocket(part, 'top', diameter=22.0, depth=7.0) or rs.AddBoss(part, 'top', width=20, length=16, radius=3, height=6).",
    )
}

fn finish_pattern_op(
    doc: &mut Document,
    ca: &CallArgs<'_>,
    pattern_ids: Vec<String>,
    fn_name: &str,
) -> NurbsResult<Value> {
    let tol = doc.tolerance();
    if let Some(target_val) = ca.kw(&["unionto", "mergeto"]) {
        let (target_id, mut acc, attrs) = get_faces(doc, target_val, &format!("{fn_name} union_to"))?;
        require_closed(&acc, tol, fn_name)?;
        for pid in &pattern_ids {
            if pid == &target_id {
                continue;
            }
            let tool_faces = doc.lookup(pid).unwrap().faces()?;
            require_closed(&tool_faces, tol, fn_name)?;
            acc = boolean_faces(&acc, &tool_faces, BooleanOp::Union, tol)?;
        }
        for pid in &pattern_ids {
            if pid != &target_id {
                doc.unregister(pid);
            }
        }
        let new_obj = ModelObject::from_faces(String::new(), acc, attrs)?;
        let out_id = doc.replace(&target_id, new_obj)?;
        return Ok(Value::ObjectRef(out_id));
    }

    if let Some(target_val) = ca.kw(&["subtractfrom", "cutfrom"]) {
        let (target_id, mut acc, attrs) =
            get_faces(doc, target_val, &format!("{fn_name} subtract_from"))?;
        require_closed(&acc, tol, fn_name)?;
        for pid in &pattern_ids {
            if pid == &target_id {
                continue;
            }
            let tool_faces = doc.lookup(pid).unwrap().faces()?;
            require_closed(&tool_faces, tol, fn_name)?;
            acc = boolean_faces(&acc, &tool_faces, BooleanOp::Difference, tol)?;
        }
        for pid in &pattern_ids {
            if pid != &target_id {
                doc.unregister(pid);
            }
        }
        let new_obj = ModelObject::from_faces(String::new(), acc, attrs)?;
        let out_id = doc.replace(&target_id, new_obj)?;
        return Ok(Value::ObjectRef(out_id));
    }

    Ok(Value::List(
        pattern_ids.into_iter().map(Value::ObjectRef).collect(),
    ))
}
