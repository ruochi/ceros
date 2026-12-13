//! Pure-Rust CAD & mesh importers:
//! - [`import_stl`]: Binary & ASCII `.stl` with coplanar connected-triangle merging into trimmed planar B-Rep faces.
//! - [`import_obj`]: Wavefront `.obj` supporting named objects (`o`/`g`), 3D curves (`l`), and tri/quad/n-gon faces (`f`).
//! - [`import_step`]: ISO 10303-21 Part-21 `.step` B-Rep & wireframe parser supporting polynomial/rational B-splines,
//!   analytic surfaces (`PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`),
//!   analytic curves (`LINE`, `CIRCLE`, `ELLIPSE`, `TRIMMED_CURVE`), 2D `PCURVE` trims, 3D loop projection fallback,
//!   `MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `SHELL_BASED_SURFACE_MODEL`, and `GEOMETRIC_CURVE_SET`.

use std::collections::{HashMap, HashSet, VecDeque};
use std::f64::consts::PI;

use ceros_core::massprops::{sum_integrals, surface_volume_contribution};

use ceros_core::arc::{make_arc, make_circle, make_ellipse};
use ceros_core::construct::{
    bilinear_surface, line_curve, polyline_curve, srf_4pt, Plane,
};
use ceros_core::curve::{curve_domain, curve_point, CurveData};
use ceros_core::errors::{fail, NurbsResult};
use ceros_core::geom2d::{orient, region_area, signed_area, Region};
use ceros_core::knot_ops::{clamp_curve, clamp_surface, reverse_curve, sub_curve};
use ceros_core::knots::normalize_knot_input;
use ceros_core::measure::{curve_closest_param, surface_closest_param};
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::surface::{surface_domain_u, surface_domain_v, surface_point, SurfaceData};
use ceros_core::tessellate::tessellate_curve;
use ceros_core::vec::{
    add, cross, distance, dot, is_finite_vec3, length, normalize, perpendicular, scale, sub,
    to_homogeneous, Vec2, Vec3, Vec4,
};

use crate::brep::{face_sample, is_closed_solid, orient_outward, planar_faces};
use crate::objects::{ModelObject, NurbsCurve, NurbsSurface, ObjectAttributes};

/// Result of importing a CAD or mesh file into Ceros [`ModelObject`]s.
#[derive(Debug, Clone)]
pub struct ImportReport {
    pub objects: Vec<ModelObject>,
    pub warnings: Vec<String>,
}

// ============================================================================
// 1. STL Importer (Auto-detected Binary & ASCII + Coplanar Planar Face Merging)
// ============================================================================

/// Import a binary or ASCII `.stl` file into a [`ModelObject`] (`Surface` or `PolySurface`).
///
/// Connected coplanar triangles sharing edges and normal (within `1e-4`) are merged into clean
/// trimmed planar [`NurbsSurface`]s via [`planar_faces`], falling back to individual triangular
/// patches for curved freeform facets.
pub fn import_stl(bytes: &[u8], name_hint: Option<&str>, tol: f64) -> NurbsResult<ImportReport> {
    let tol = sanitize_tol(tol);
    let mut warnings = Vec::new();
    let raw_tris = parse_stl_triangles(bytes)?;

    if raw_tris.is_empty() {
        warnings.push("STL file contains zero valid triangles.".to_string());
        return Ok(ImportReport {
            objects: Vec::new(),
            warnings,
        });
    }

    let mut tris: Vec<([Vec3; 3], Vec3, f64)> = Vec::with_capacity(raw_tris.len());
    for tri in raw_tris {
        if !tri.iter().all(|&p| is_finite_vec3(p)) {
            continue;
        }
        let raw_n = cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]));
        let area2 = length(raw_n);
        if area2 <= 1e-12 || !area2.is_finite() {
            continue;
        }
        tris.push((tri, scale(raw_n, 1.0 / area2), 0.5 * area2));
    }

    if tris.is_empty() {
        warnings.push("All STL triangles were degenerate.".to_string());
        return Ok(ImportReport {
            objects: Vec::new(),
            warnings,
        });
    }

    // Weld vertices within `weld_tol` to build triangle adjacency.
    let weld_tol = (tol * 0.05).max(1e-6);
    let inv_weld = 1.0 / weld_tol;
    let mut weld_pts: Vec<Vec3> = Vec::new();
    let mut weld_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(tris.len() * 2);
    let mut tri_vids: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(tris.len() * 2);

    let mut valid_tris: Vec<([Vec3; 3], Vec3, f64)> = Vec::with_capacity(tris.len());
    for (pts, nrm, area) in tris {
        let mut vids = [0u32; 3];
        for k in 0..3 {
            let p = pts[k];
            let key = [
                (p[0] * inv_weld).round() as i64,
                (p[1] * inv_weld).round() as i64,
                (p[2] * inv_weld).round() as i64,
            ];
            let id = *weld_map.entry(key).or_insert_with(|| {
                let idx = weld_pts.len() as u32;
                weld_pts.push(p);
                idx
            });
            vids[k] = id;
        }
        if vids[0] == vids[1] || vids[1] == vids[2] || vids[2] == vids[0] {
            continue;
        }
        let tidx = valid_tris.len();
        valid_tris.push((pts, nrm, area));
        tri_vids.push(vids);
        for &(a, b) in &[(vids[0], vids[1]), (vids[1], vids[2]), (vids[2], vids[0])] {
            let ukey = if a < b { (a, b) } else { (b, a) };
            edge_to_tris.entry(ukey).or_default().push(tidx);
        }
    }

    // Group connected coplanar triangles via BFS (`dot(n_a, n_b) >= 1.0 - 1e-4`).
    let mut visited = vec![false; valid_tris.len()];
    let mut surfaces: Vec<NurbsSurface> = Vec::new();
    let mut face_counter = 0usize;

    for start in 0..valid_tris.len() {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let seed_n = valid_tris[start].1;
        let mut group = vec![start];
        let mut queue = VecDeque::from([start]);

        while let Some(cur) = queue.pop_front() {
            let vids = tri_vids[cur];
            let cur_n = valid_tris[cur].1;
            for &(a, b) in &[(vids[0], vids[1]), (vids[1], vids[2]), (vids[2], vids[0])] {
                let ukey = if a < b { (a, b) } else { (b, a) };
                if let Some(nbrs) = edge_to_tris.get(&ukey) {
                    for &nb in nbrs {
                        if !visited[nb]
                            && dot(cur_n, valid_tris[nb].1) >= 1.0 - 1e-4
                            && dot(seed_n, valid_tris[nb].1) >= 1.0 - 1e-4
                        {
                            visited[nb] = true;
                            group.push(nb);
                            queue.push_back(nb);
                        }
                    }
                }
            }
        }

        if group.len() >= 2 {
            if let Some(merged) =
                try_merge_coplanar_group(&group, &valid_tris, &tri_vids, &weld_pts, seed_n, tol)
            {
                for mut srf in merged {
                    srf.id = format!("stl_face_{face_counter}");
                    face_counter += 1;
                    surfaces.push(srf);
                }
                continue;
            }
        }

        // Single triangle or curved/non-manifold fallback: individual 3-point bilinear patch.
        for &ti in &group {
            let pts = valid_tris[ti].0;
            if let Ok(data) = srf_4pt(&pts) {
                if let Ok(srf) = NurbsSurface::new(format!("stl_face_{face_counter}"), data) {
                    face_counter += 1;
                    surfaces.push(srf);
                }
            }
        }
    }

    if surfaces.is_empty() {
        return fail("EMPTY_STL", "import_stl: could not construct any valid NURBS faces.");
    }

    if surfaces.len() > 1 && is_closed_solid(&surfaces, tol) {
        orient_outward(&mut surfaces);
    }

    let base_name = name_hint
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("stl_part");
    let attrs = ObjectAttributes {
        name: Some(base_name.to_string()),
        ..ObjectAttributes::default()
    };
    let obj = ModelObject::from_faces(base_name.to_string(), surfaces, attrs)?;
    Ok(ImportReport {
        objects: vec![obj],
        warnings,
    })
}

fn try_merge_coplanar_group(
    group: &[usize],
    tris: &[([Vec3; 3], Vec3, f64)],
    tri_vids: &[[u32; 3]],
    weld_pts: &[Vec3],
    group_normal: Vec3,
    tol: f64,
) -> Option<Vec<NurbsSurface>> {
    // Count directed half-edges inside `group`; boundary half-edges have no cancelling twin `(v -> u)`.
    let mut half_counts: HashMap<(u32, u32), i32> = HashMap::with_capacity(group.len() * 3);
    let mut group_area = 0.0f64;

    for &ti in group {
        group_area += tris[ti].2;
        let v = tri_vids[ti];
        for &(a, b) in &[(v[0], v[1]), (v[1], v[2]), (v[2], v[0])] {
            if let Some(opp) = half_counts.get_mut(&(b, a)) {
                if *opp > 0 {
                    *opp -= 1;
                    continue;
                }
            }
            *half_counts.entry((a, b)).or_insert(0) += 1;
        }
    }

    // Build outgoing boundary adjacency; require clean manifold 1-in / 1-out degree at every boundary vertex.
    let mut next_of: HashMap<u32, u32> = HashMap::new();
    let mut in_deg: HashMap<u32, usize> = HashMap::new();
    for (&(a, b), &cnt) in &half_counts {
        if cnt == 0 {
            continue;
        }
        if cnt != 1 || next_of.insert(a, b).is_some() {
            return None; // Non-manifold pinch vertex on boundary
        }
        *in_deg.entry(b).or_insert(0) += 1;
    }
    if next_of.is_empty() || next_of.keys().any(|k| in_deg.get(k).copied().unwrap_or(0) != 1) {
        return None;
    }

    let mut visited_v: HashSet<u32> = HashSet::with_capacity(next_of.len());
    let mut loops_3d: Vec<Vec<Vec3>> = Vec::new();
    let mut keys: Vec<u32> = next_of.keys().copied().collect();
    keys.sort_unstable();

    for start_v in keys {
        if visited_v.contains(&start_v) {
            continue;
        }
        let mut ring = Vec::new();
        let mut cur = start_v;
        while visited_v.insert(cur) {
            ring.push(weld_pts[cur as usize]);
            cur = *next_of.get(&cur)?;
        }
        if cur != start_v || ring.len() < 3 {
            return None;
        }
        let simplified = simplify_collinear_3d_loop(&ring, tol * 0.25);
        if simplified.len() < 3 {
            return None;
        }
        loops_3d.push(simplified);
    }

    let (mut faces, skipped) = planar_faces(&loops_3d, tol);
    if skipped > 0 || faces.is_empty() {
        return None;
    }

    // Verify area consistency against source triangles and align outward normal with triangle winding.
    let mut merged_area = 0.0f64;
    for f in &mut faces {
        let [u0, u1] = f.domain_u();
        let [v0, v1] = f.domain_v();
        let du_vec = sub(f.point_at(u1, v0), f.point_at(u0, v0));
        let dv_vec = sub(f.point_at(u0, v1), f.point_at(u0, v0));
        let patch_area = length(cross(du_vec, dv_vec)) / ((u1 - u0) * (v1 - v0)).max(1e-12);
        let reg_area = f
            .trim
            .as_ref()
            .map(region_area)
            .unwrap_or((u1 - u0) * (v1 - v0));
        merged_area += patch_area * reg_area;

        let (_, fnrm, _) = face_sample(f);
        if dot(fnrm, group_normal) < 0.0 {
            f.flip();
        }
    }

    if (merged_area - group_area).abs() > group_area * 0.02 + tol * tol * 10.0 {
        return None;
    }

    // Untrim exact axis-aligned/planar rectangles when outer loop has 4 corners filling the bilinear patch.
    for f in &mut faces {
        try_simplify_rectangular_planar_face(f, tol);
    }

    Some(faces)
}

/// Remove collinear intermediate vertices along straight sides of a closed 3D polygon loop.
fn simplify_collinear_3d_loop(ring: &[Vec3], tol: f64) -> Vec<Vec3> {
    let mut pts = ring.to_vec();
    let mut changed = true;
    while changed && pts.len() > 3 {
        changed = false;
        let mut next = Vec::with_capacity(pts.len());
        let n = pts.len();
        for i in 0..n {
            let prev = pts[(i + n - 1) % n];
            let curr = pts[i];
            let after = pts[(i + 1) % n];
            let seg = sub(after, prev);
            let seg_len = length(seg);
            if seg_len > 1e-12 {
                let dir = scale(seg, 1.0 / seg_len);
                let rel = sub(curr, prev);
                let along = dot(rel, dir);
                if along > 0.0 && along < seg_len {
                    let perp = length(sub(rel, scale(dir, along)));
                    if perp <= tol {
                        changed = true;
                        continue;
                    }
                }
            }
            next.push(curr);
        }
        if next.len() >= 3 {
            pts = next;
        } else {
            break;
        }
    }
    pts
}

/// When a trimmed planar face is simply a convex 4-corner quad with zero holes, replace it with an
/// untrimmed `bilinear_surface(c0, c1, c2, c3)` so imported STL boxes have clean untrimmed faces!
fn try_simplify_rectangular_planar_face(f: &mut NurbsSurface, tol: f64) {
    let Some(ref trim) = f.trim else {
        return;
    };
    if !trim.holes.is_empty() || trim.outer.len() != 4 {
        return;
    }
    let corners: Vec<Vec3> = trim.outer.iter().map(|&uv| f.point_at(uv[0], uv[1])).collect();
    // Check parallelogram/rectangle condition `(c1 - c0) == (c2 - c3)` so bilinear interior has zero twist.
    let diag_err = length(sub(sub(corners[1], corners[0]), sub(corners[2], corners[3])));
    if diag_err > tol * 2.0 {
        return;
    }
    let (_, old_n, _) = face_sample(f);
    let mut cand = match NurbsSurface::new(
        f.id.clone(),
        bilinear_surface(corners[0], corners[1], corners[2], corners[3]),
    ) {
        Ok(s) => s,
        Err(_) => return,
    };
    cand.attributes = f.attributes.clone();
    let (_, new_n, _) = face_sample(&cand);
    if dot(old_n, new_n) < 0.0 {
        cand.flip();
    }
    *f = cand;
}

fn parse_stl_triangles(bytes: &[u8]) -> NurbsResult<Vec<[Vec3; 3]>> {
    let trimmed_ascii = skip_ascii_ws(bytes);
    let starts_solid = trimmed_ascii.len() >= 5
        && trimmed_ascii[..5].eq_ignore_ascii_case(b"solid");

    if bytes.len() >= 84 {
        let tri_count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        let expected_len = 84usize.saturating_add(tri_count.saturating_mul(50));
        let looks_ascii = starts_solid
            && std::str::from_utf8(bytes)
                .map(|s| s.contains("facet") && s.contains("vertex"))
                .unwrap_or(false);
        if expected_len == bytes.len() && !looks_ascii {
            return parse_binary_stl(bytes, tri_count);
        }
    }

    if let Ok(text) = std::str::from_utf8(bytes) {
        if text.contains("solid") || text.contains("facet") || text.contains("vertex") {
            return parse_ascii_stl(text);
        }
    }

    if bytes.len() >= 84 {
        let tri_count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        if 84usize.saturating_add(tri_count.saturating_mul(50)) <= bytes.len() {
            return parse_binary_stl(bytes, tri_count);
        }
    }

    fail("BAD_STL", "import_stl: input is neither a valid binary STL nor an ASCII STL.")
}

fn skip_ascii_ws(bytes: &[u8]) -> &[u8] {
    let idx = bytes
        .iter()
        .position(|b| !b.is_ascii_whitespace() && *b != 0xEF && *b != 0xBB && *b != 0xBF)
        .unwrap_or(bytes.len());
    &bytes[idx..]
}

fn parse_binary_stl(bytes: &[u8], tri_count: usize) -> NurbsResult<Vec<[Vec3; 3]>> {
    let mut out = Vec::with_capacity(tri_count);
    let mut off = 84usize;
    for _ in 0..tri_count {
        if off + 50 > bytes.len() {
            break;
        }
        // Skip 12-byte facet normal (we recompute exact double-precision normal from vertices)
        let mut tri = [[0.0f64; 3]; 3];
        for v in 0..3 {
            let base = off + 12 + v * 12;
            let x = f32::from_le_bytes(bytes[base..base + 4].try_into().unwrap()) as f64;
            let y = f32::from_le_bytes(bytes[base + 4..base + 8].try_into().unwrap()) as f64;
            let z = f32::from_le_bytes(bytes[base + 8..base + 12].try_into().unwrap()) as f64;
            tri[v] = [x, y, z];
        }
        out.push(tri);
        off += 50;
    }
    Ok(out)
}

fn parse_ascii_stl(text: &str) -> NurbsResult<Vec<[Vec3; 3]>> {
    let mut tris = Vec::new();
    let mut cur_verts: Vec<Vec3> = Vec::with_capacity(3);

    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("vertex").or_else(|| trimmed.strip_prefix("VERTEX")) {
            let mut it = rest.split_whitespace();
            if let (Some(sx), Some(sy), Some(sz)) = (it.next(), it.next(), it.next()) {
                if let (Ok(x), Ok(y), Ok(z)) = (sx.parse::<f64>(), sy.parse::<f64>(), sz.parse::<f64>()) {
                    cur_verts.push([x, y, z]);
                    if cur_verts.len() == 3 {
                        tris.push([cur_verts[0], cur_verts[1], cur_verts[2]]);
                        cur_verts.clear();
                    }
                }
            }
        }
    }
    Ok(tris)
}

// ============================================================================
// 2. Wavefront .obj Importer (Named Objects, 3D Curves `l`, Faces `f`)
// ============================================================================

/// Import Wavefront `.obj` text into named [`ModelObject`] curves, surfaces, and polysurfaces.
pub fn import_obj(text: &str, tol: f64) -> NurbsResult<ImportReport> {
    let tol = sanitize_tol(tol);
    let mut warnings = Vec::new();
    let mut objects = Vec::new();

    let mut vertices: Vec<Vec3> = Vec::new();
    let mut current_name: Option<String> = None;
    let mut current_faces: Vec<NurbsSurface> = Vec::new();
    let mut current_curves: Vec<NurbsCurve> = Vec::new();
    let mut obj_counter = 0usize;
    let mut face_counter = 0usize;

    let flush_group = |name: &Option<String>,
                       faces: &mut Vec<NurbsSurface>,
                       curves: &mut Vec<NurbsCurve>,
                       objects: &mut Vec<ModelObject>,
                       obj_counter: &mut usize|
     -> NurbsResult<()> {
        if !faces.is_empty() {
            let id = name
                .clone()
                .unwrap_or_else(|| format!("obj_part_{}", *obj_counter));
            *obj_counter += 1;
            let mut taken = std::mem::take(faces);
            if taken.len() > 1 && is_closed_solid(&taken, tol) {
                orient_outward(&mut taken);
            }
            let attrs = ObjectAttributes {
                name: Some(id.clone()),
                ..ObjectAttributes::default()
            };
            objects.push(ModelObject::from_faces(id, taken, attrs)?);
        }
        for mut crv in curves.drain(..) {
            let cid = if objects.iter().any(|o| o.id() == crv.id) {
                let s = format!("{}_crv_{}", crv.id, *obj_counter);
                *obj_counter += 1;
                s
            } else {
                *obj_counter += 1;
                crv.id.clone()
            };
            crv.id = cid;
            objects.push(ModelObject::Curve(crv));
        }
        Ok(())
    };

    // Join `\` line continuations cleanly
    let mut logical_lines: Vec<String> = Vec::new();
    let mut pending = String::new();
    for raw_line in text.lines() {
        let no_comment = raw_line.split('#').next().unwrap_or("").trim();
        if no_comment.is_empty() {
            if !pending.is_empty() {
                logical_lines.push(std::mem::take(&mut pending));
            }
            continue;
        }
        if let Some(stripped) = no_comment.strip_suffix('\\') {
            pending.push_str(stripped.trim_end());
            pending.push(' ');
        } else if pending.is_empty() {
            logical_lines.push(no_comment.to_string());
        } else {
            pending.push_str(no_comment);
            logical_lines.push(std::mem::take(&mut pending));
        }
    }
    if !pending.is_empty() {
        logical_lines.push(pending);
    }

    for line in &logical_lines {
        let mut parts = line.split_whitespace();
        let Some(cmd) = parts.next() else {
            continue;
        };

        match cmd {
            "v" => {
                let coords: Vec<f64> = parts.filter_map(|t| t.parse::<f64>().ok()).collect();
                if coords.len() >= 3 {
                    let w = if coords.len() >= 4 && coords[3].abs() > 1e-12 {
                        coords[3]
                    } else {
                        1.0
                    };
                    vertices.push([coords[0] / w, coords[1] / w, coords[2] / w]);
                }
            }
            "o" | "g" => {
                let raw_name = parts.collect::<Vec<_>>().join("_");
                if cmd == "g" && current_name.is_some() && current_faces.is_empty() && current_curves.is_empty() {
                    // Keep `o` name when immediately followed by `g` before geometry.
                    continue;
                }
                flush_group(
                    &current_name,
                    &mut current_faces,
                    &mut current_curves,
                    &mut objects,
                    &mut obj_counter,
                )?;
                current_name = if raw_name.is_empty() {
                    None
                } else {
                    Some(raw_name)
                };
            }
            "l" => {
                let mut pts: Vec<Vec3> = Vec::new();
                for tok in parts {
                    if let Some(p) = resolve_obj_vertex(tok, &vertices) {
                        if pts.last().map_or(true, |&last| distance(last, p) > 1e-12) {
                            pts.push(p);
                        }
                    }
                }
                if pts.len() >= 2 {
                    let cdata = if pts.len() == 2 {
                        line_curve(pts[0], pts[1])
                    } else {
                        polyline_curve(&pts)
                    };
                    match cdata.and_then(|d| {
                        let cname = current_name
                            .clone()
                            .unwrap_or_else(|| format!("obj_curve_{obj_counter}"));
                        NurbsCurve::new(cname.clone(), d).map(|mut c| {
                            c.attributes.name = Some(cname);
                            c
                        })
                    }) {
                        Ok(c) => current_curves.push(c),
                        Err(e) => warnings.push(format!("OBJ polyline skipped: {e}")),
                    }
                }
            }
            "f" => {
                let mut pts: Vec<Vec3> = Vec::new();
                for tok in parts {
                    if let Some(p) = resolve_obj_vertex(tok, &vertices) {
                        if pts.last().map_or(true, |&last| distance(last, p) > 1e-12) {
                            pts.push(p);
                        }
                    }
                }
                if pts.len() > 2 && distance(pts[0], *pts.last().unwrap()) <= 1e-12 {
                    pts.pop();
                }
                if pts.len() < 3 {
                    continue;
                }

                match pts.len() {
                    3 => {
                        if let Ok(data) = srf_4pt(&pts) {
                            if let Ok(s) = NurbsSurface::new(format!("obj_face_{face_counter}"), data) {
                                face_counter += 1;
                                current_faces.push(s);
                            }
                        }
                    }
                    4 => {
                        let data = bilinear_surface(pts[0], pts[1], pts[2], pts[3]);
                        if let Ok(s) = NurbsSurface::new(format!("obj_face_{face_counter}"), data) {
                            face_counter += 1;
                            current_faces.push(s);
                        }
                    }
                    _ => {
                        let (_, poly_n, _) = crate::brep::fit_plane(&pts);
                        let (mut pfaces, skipped) = planar_faces(std::slice::from_ref(&pts), tol);
                        if skipped == 0 && !pfaces.is_empty() {
                            for mut pf in pfaces.drain(..) {
                                if length(poly_n) > 0.5 && dot(face_sample(&pf).1, poly_n) < 0.0 {
                                    pf.flip();
                                }
                                pf.id = format!("obj_face_{face_counter}");
                                face_counter += 1;
                                current_faces.push(pf);
                            }
                        } else {
                            warnings.push(format!(
                                "OBJ: non-planar {}-gon fan-triangulated.",
                                pts.len()
                            ));
                            for k in 1..(pts.len() - 1) {
                                if let Ok(data) = srf_4pt(&[pts[0], pts[k], pts[k + 1]]) {
                                    if let Ok(s) =
                                        NurbsSurface::new(format!("obj_face_{face_counter}"), data)
                                    {
                                        face_counter += 1;
                                        current_faces.push(s);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    flush_group(
        &current_name,
        &mut current_faces,
        &mut current_curves,
        &mut objects,
        &mut obj_counter,
    )?;

    Ok(ImportReport { objects, warnings })
}

fn resolve_obj_vertex(token: &str, vertices: &[Vec3]) -> Option<Vec3> {
    let v_str = token.split('/').next()?;
    let idx: isize = v_str.parse().ok()?;
    let resolved = if idx > 0 {
        (idx as usize).checked_sub(1)?
    } else if idx < 0 {
        vertices.len().checked_sub((-idx) as usize)?
    } else {
        return None;
    };
    vertices.get(resolved).copied()
}

// ============================================================================
// 3. ISO 10303-21 Part-21 STEP Importer (Exact NURBS + Analytic Surfaces & Trims)
// ============================================================================

/// Import an ISO 10303-21 STEP (`.step` / `.stp`) document into [`ModelObject`]s.
pub fn import_step(text: &str, tol: f64) -> NurbsResult<ImportReport> {
    let tol = sanitize_tol(tol);
    let entities = parse_part21_data_section(text)?;
    if entities.is_empty() {
        return fail("BAD_STEP", "import_step: no STEP DATA entities found.");
    }

    let mut ctx = StepContext::new(entities, tol);
    let objects = ctx.extract_all_models()?;
    Ok(ImportReport {
        objects,
        warnings: ctx.warnings,
    })
}

#[inline]
fn sanitize_tol(tol: f64) -> f64 {
    if tol.is_finite() && tol > 0.0 {
        tol
    } else {
        1e-3
    }
}

// ---------------------------------------------------------------- Part-21 Lexer & Parser

#[derive(Debug, Clone)]
enum StepVal {
    Ref(u64),
    Int(i64),
    Real(f64),
    Str(String),
    Enum(String),
    List(Vec<StepVal>),
    Typed(String, Box<StepVal>),
    Null,
    Derived,
}

impl StepVal {
    fn as_ref_id(&self) -> Option<u64> {
        match self {
            Self::Ref(id) => Some(*id),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Real(x) => Some(*x),
            Self::Int(i) => Some(*i as f64),
            Self::Typed(_, inner) => inner.as_f64(),
            _ => None,
        }
    }

    fn as_usize(&self) -> Option<usize> {
        match self {
            Self::Int(i) if *i >= 0 => Some(*i as usize),
            Self::Real(x) if *x >= 0.0 => Some(*x as usize),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Enum(s) => match s.as_str() {
                "T" | "TRUE" => Some(true),
                "F" | "FALSE" => Some(false),
                _ => None,
            },
            _ => None,
        }
    }

    fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            Self::List(xs) => Some(xs.as_slice()),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
struct EntityCall {
    name: String,
    args: Vec<StepVal>,
}

#[derive(Debug, Clone)]
enum StepRecord {
    Single(EntityCall),
    Complex(Vec<EntityCall>),
}

impl StepRecord {
    fn find(&self, name: &str) -> Option<&EntityCall> {
        match self {
            Self::Single(c) => (c.name == name).then_some(c),
            Self::Complex(cs) => cs.iter().find(|c| c.name == name),
        }
    }
}

fn strip_step_comments(src: &str) -> String {
    let bytes = src.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    let mut in_str = false;
    let mut comment_depth = 0usize;

    while i < bytes.len() {
        if comment_depth > 0 {
            if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
                comment_depth += 1;
                i += 2;
            } else if i + 1 < bytes.len() && bytes[i] == b'*' && bytes[i + 1] == b'/' {
                comment_depth -= 1;
                i += 2;
            } else {
                i += 1;
            }
            continue;
        }
        if in_str {
            out.push(bytes[i]);
            if bytes[i] == b'\'' {
                if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    out.push(b'\'');
                    i += 2;
                    continue;
                }
                in_str = false;
            }
            i += 1;
            continue;
        }
        if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
            comment_depth += 1;
            out.push(b' ');
            i += 2;
            continue;
        }
        if bytes[i] == b'\'' {
            in_str = true;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

struct StepCursor<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> StepCursor<'a> {
    fn new(s: &'a str) -> Self {
        Self {
            b: s.as_bytes(),
            i: 0,
        }
    }

    #[inline]
    fn skip_ws(&mut self) {
        while self.i < self.b.len() && self.b[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }

    #[inline]
    fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.b.get(self.i).copied()
    }

    fn eat(&mut self, ch: u8) -> bool {
        self.skip_ws();
        if self.b.get(self.i) == Some(&ch) {
            self.i += 1;
            true
        } else {
            false
        }
    }

    fn read_ident(&mut self) -> Option<String> {
        self.skip_ws();
        let start = self.i;
        while self.i < self.b.len() {
            let c = self.b[self.i];
            if c.is_ascii_alphanumeric() || c == b'_' || c == b'-' {
                self.i += 1;
            } else {
                break;
            }
        }
        if self.i > start {
            Some(
                std::str::from_utf8(&self.b[start..self.i])
                    .unwrap_or("")
                    .to_ascii_uppercase(),
            )
        } else {
            None
        }
    }

    fn read_u64(&mut self) -> Option<u64> {
        self.skip_ws();
        let start = self.i;
        while self.i < self.b.len() && self.b[self.i].is_ascii_digit() {
            self.i += 1;
        }
        if self.i > start {
            std::str::from_utf8(&self.b[start..self.i])
                .ok()?
                .parse::<u64>()
                .ok()
        } else {
            None
        }
    }

    fn read_string(&mut self) -> Option<String> {
        self.skip_ws();
        if self.b.get(self.i) != Some(&b'\'') {
            return None;
        }
        self.i += 1;
        let mut raw = Vec::new();
        while self.i < self.b.len() {
            let c = self.b[self.i];
            if c == b'\'' {
                if self.b.get(self.i + 1) == Some(&b'\'') {
                    raw.push(b'\'');
                    self.i += 2;
                    continue;
                }
                self.i += 1;
                break;
            }
            raw.push(c);
            self.i += 1;
        }
        Some(unescape_step_string(&String::from_utf8_lossy(&raw)))
    }

    fn read_val(&mut self) -> Option<StepVal> {
        let c = self.peek()?;
        match c {
            b'$' => {
                self.i += 1;
                Some(StepVal::Null)
            }
            b'*' => {
                self.i += 1;
                Some(StepVal::Derived)
            }
            b'#' => {
                self.i += 1;
                Some(StepVal::Ref(self.read_u64()?))
            }
            b'\'' => Some(StepVal::Str(self.read_string()?)),
            b'.' => {
                self.i += 1;
                let start = self.i;
                while self.i < self.b.len() && self.b[self.i] != b'.' {
                    self.i += 1;
                }
                let val = std::str::from_utf8(&self.b[start..self.i])
                    .unwrap_or("")
                    .trim()
                    .to_ascii_uppercase();
                if self.i < self.b.len() {
                    self.i += 1;
                }
                Some(StepVal::Enum(val))
            }
            b'(' => {
                self.i += 1;
                let mut items = Vec::new();
                loop {
                    if self.eat(b')') {
                        break;
                    }
                    let item = self.read_val()?;
                    items.push(item);
                    if !self.eat(b',') {
                        let _ = self.eat(b')');
                        break;
                    }
                }
                Some(StepVal::List(items))
            }
            b'+' | b'-' | b'0'..=b'9' => {
                let start = self.i;
                if self.b[self.i] == b'+' || self.b[self.i] == b'-' {
                    self.i += 1;
                }
                let mut is_real = false;
                while self.i < self.b.len() {
                    let ch = self.b[self.i];
                    if ch.is_ascii_digit() {
                        self.i += 1;
                    } else if ch == b'.' {
                        is_real = true;
                        self.i += 1;
                    } else if ch == b'e' || ch == b'E' {
                        is_real = true;
                        self.i += 1;
                        if self.i < self.b.len()
                            && (self.b[self.i] == b'+' || self.b[self.i] == b'-')
                        {
                            self.i += 1;
                        }
                    } else {
                        break;
                    }
                }
                let num_str = std::str::from_utf8(&self.b[start..self.i]).ok()?;
                if is_real {
                    Some(StepVal::Real(num_str.parse::<f64>().ok()?))
                } else if let Ok(iv) = num_str.parse::<i64>() {
                    Some(StepVal::Int(iv))
                } else {
                    Some(StepVal::Real(num_str.parse::<f64>().ok()?))
                }
            }
            _ => {
                let ident = self.read_ident()?;
                if self.eat(b'(') {
                    if self.eat(b')') {
                        Some(StepVal::Typed(ident, Box::new(StepVal::Null)))
                    } else {
                        let inner = self.read_val()?;
                        let _ = self.eat(b')');
                        Some(StepVal::Typed(ident, Box::new(inner)))
                    }
                } else {
                    Some(StepVal::Enum(ident))
                }
            }
        }
    }

    fn read_entity_call(&mut self) -> Option<EntityCall> {
        let name = self.read_ident()?;
        if !self.eat(b'(') {
            return None;
        }
        let mut args = Vec::new();
        if !self.eat(b')') {
            loop {
                args.push(self.read_val()?);
                if !self.eat(b',') {
                    let _ = self.eat(b')');
                    break;
                }
            }
        }
        Some(EntityCall { name, args })
    }
}

fn unescape_step_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i..].starts_with(b"\\\\") {
            out.push('\\');
            i += 2;
        } else if bytes[i..].starts_with(b"\\X2\\") {
            i += 4;
            let end = bytes[i..]
                .windows(4)
                .position(|w| w == b"\\X0\\")
                .map(|p| i + p)
                .unwrap_or(bytes.len());
            let hex = std::str::from_utf8(&bytes[i..end]).unwrap_or("");
            let mut u16s = Vec::with_capacity(hex.len() / 4);
            let mut h = 0usize;
            while h + 4 <= hex.len() {
                if let Ok(code) = u16::from_str_radix(&hex[h..h + 4], 16) {
                    u16s.push(code);
                }
                h += 4;
            }
            out.push_str(&String::from_utf16_lossy(&u16s));
            i = (end + 4).min(bytes.len());
        } else {
            let ch = s[i..].chars().next().unwrap();
            out.push(ch);
            i += ch.len_utf8();
        }
    }
    out
}

fn parse_part21_data_section(src: &str) -> NurbsResult<HashMap<u64, StepRecord>> {
    let clean = strip_step_comments(src);
    if !clean.contains("ISO-10303-21") && !clean.contains("DATA;") {
        return fail("BAD_STEP", "import_step: missing ISO-10303-21 / DATA header.");
    }

    // Extract everything inside `DATA; ... ENDSEC;` block(s).
    let mut map = HashMap::new();
    let mut search_from = 0usize;
    while let Some(rel_data) = clean[search_from..].find("DATA") {
        let data_pos = search_from + rel_data;
        let Some(semi) = clean[data_pos..].find(';') else {
            break;
        };
        let body_start = data_pos + semi + 1;
        let body_end = clean[body_start..]
            .find("ENDSEC;")
            .map(|p| body_start + p)
            .unwrap_or(clean.len());
        parse_data_statements(&clean[body_start..body_end], &mut map);
        search_from = (body_end + 7).min(clean.len());
    }

    Ok(map)
}

fn parse_data_statements(section: &str, map: &mut HashMap<u64, StepRecord>) {
    let mut cur = StepCursor::new(section);
    while let Some(ch) = cur.peek() {
        if ch != b'#' {
            cur.i += 1;
            continue;
        }
        cur.i += 1;
        let Some(id) = cur.read_u64() else {
            continue;
        };
        if !cur.eat(b'=') {
            continue;
        }
        if cur.peek() == Some(b'(') {
            cur.i += 1;
            let mut calls = Vec::new();
            while cur.peek().is_some() && !cur.eat(b')') {
                if let Some(call) = cur.read_entity_call() {
                    calls.push(call);
                } else {
                    cur.i += 1;
                }
            }
            let _ = cur.eat(b';');
            if !calls.is_empty() {
                map.insert(id, StepRecord::Complex(calls));
            }
        } else if let Some(call) = cur.read_entity_call() {
            let _ = cur.eat(b';');
            map.insert(id, StepRecord::Single(call));
        }
    }
}

// ---------------------------------------------------------------- STEP Geometry & Topology Reconstruction

#[derive(Clone, Copy, PartialEq, Eq)]
enum AnalyticSurfaceKind {
    BSpline,
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
}

struct BuiltStepSurface {
    data: SurfaceData,
    kind: AnalyticSurfaceKind,
    closed_u: bool,
}

struct StepContext {
    entities: HashMap<u64, StepRecord>,
    tol: f64,
    warnings: Vec<String>,
    face_cache: HashMap<u64, Option<NurbsSurface>>,
    face_counter: usize,
    obj_counter: usize,
}

impl StepContext {
    fn new(entities: HashMap<u64, StepRecord>, tol: f64) -> Self {
        Self {
            entities,
            tol,
            warnings: Vec::new(),
            face_cache: HashMap::new(),
            face_counter: 0,
            obj_counter: 0,
        }
    }

    fn extract_all_models(&mut self) -> NurbsResult<Vec<ModelObject>> {
        let mut objects: Vec<ModelObject> = Vec::new();
        let mut consumed_shells: HashSet<u64> = HashSet::new();
        let mut consumed_faces: HashSet<u64> = HashSet::new();

        let mut ids: Vec<u64> = self.entities.keys().copied().collect();
        ids.sort_unstable();

        // 1. Solids (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `FACETED_BREP`)
        for &id in &ids {
            let Some(rec) = self.entities.get(&id).cloned() else {
                continue;
            };
            if let Some(call) = rec.find("MANIFOLD_SOLID_BREP").or_else(|| rec.find("FACETED_BREP")) {
                let name = call.args.first().and_then(StepVal::as_str).unwrap_or("");
                if let Some(shell_id) = call.args.get(1).and_then(StepVal::as_ref_id) {
                    consumed_shells.insert(shell_id);
                    let faces = self.extract_shell_faces(shell_id, false, &mut consumed_faces);
                    self.push_surface_object(&mut objects, name, faces);
                }
            } else if let Some(call) = rec.find("BREP_WITH_VOIDS") {
                let name = call.args.first().and_then(StepVal::as_str).unwrap_or("");
                let mut all_faces = Vec::new();
                if let Some(outer_id) = call.args.get(1).and_then(StepVal::as_ref_id) {
                    consumed_shells.insert(outer_id);
                    all_faces.extend(self.extract_shell_faces(outer_id, false, &mut consumed_faces));
                }
                if let Some(voids) = call.args.get(2).and_then(StepVal::as_list) {
                    for vref in voids {
                        if let Some(vid) = vref.as_ref_id() {
                            consumed_shells.insert(vid);
                            let inner_shell = self
                                .entities
                                .get(&vid)
                                .and_then(|r| r.find("ORIENTED_CLOSED_SHELL"))
                                .and_then(|ocs| ocs.args.get(2))
                                .and_then(StepVal::as_ref_id)
                                .unwrap_or(vid);
                            consumed_shells.insert(inner_shell);
                            let mut void_faces =
                                self.extract_shell_faces(inner_shell, false, &mut consumed_faces);
                            // Void shells enclose an internal cavity, so their signed volume must be negative (inward normals).
                            if !void_faces.is_empty() {
                                let parts: Vec<_> = void_faces
                                    .iter()
                                    .map(|s| surface_volume_contribution(&s.data, s.trim.as_ref(), 1.0))
                                    .collect();
                                let (val, _) = sum_integrals(&parts);
                                if val.volume > 0.0 {
                                    for f in &mut void_faces {
                                        f.flip();
                                    }
                                }
                            }
                            all_faces.extend(void_faces);
                        }
                    }
                }
                self.push_surface_object(&mut objects, name, all_faces);
            }
        }

        // 2. Open surface models (`SHELL_BASED_SURFACE_MODEL`)
        for &id in &ids {
            let Some(rec) = self.entities.get(&id).cloned() else {
                continue;
            };
            if let Some(call) = rec.find("SHELL_BASED_SURFACE_MODEL") {
                let name = call.args.first().and_then(StepVal::as_str).unwrap_or("");
                let mut faces = Vec::new();
                if let Some(shells) = call.args.get(1).and_then(StepVal::as_list) {
                    for sref in shells {
                        if let Some(sid) = sref.as_ref_id() {
                            consumed_shells.insert(sid);
                            faces.extend(self.extract_shell_faces(sid, false, &mut consumed_faces));
                        }
                    }
                }
                self.push_surface_object(&mut objects, name, faces);
            }
        }

        // 3. Wireframe curve sets (`GEOMETRIC_CURVE_SET`, `GEOMETRIC_SET`)
        for &id in &ids {
            let Some(rec) = self.entities.get(&id).cloned() else {
                continue;
            };
            if let Some(call) = rec
                .find("GEOMETRIC_CURVE_SET")
                .or_else(|| rec.find("GEOMETRIC_SET"))
            {
                let set_name = call.args.first().and_then(StepVal::as_str).unwrap_or("");
                if let Some(elems) = call.args.get(1).and_then(StepVal::as_list) {
                    for elem in elems {
                        if let Some(cid) = elem.as_ref_id() {
                            if let Some((cdata, cname)) = self.eval_curve_3d(cid, None) {
                                let label = if !cname.is_empty() {
                                    cname
                                } else if !set_name.is_empty() && set_name != "curves" {
                                    set_name.to_string()
                                } else {
                                    format!("step_curve_{}", self.obj_counter)
                                };
                                let obj_id = format!("step_crv_{}", self.obj_counter);
                                self.obj_counter += 1;
                                if let Ok(mut nc) = NurbsCurve::new(obj_id, cdata) {
                                    if !label.is_empty() {
                                        nc.attributes.name = Some(label);
                                    }
                                    objects.push(ModelObject::Curve(nc));
                                }
                            }
                        }
                    }
                }
            }
        }

        // 4. Fallback: standalone shells (`CLOSED_SHELL` / `OPEN_SHELL`) not wrapped in a solid/model
        for &id in &ids {
            if consumed_shells.contains(&id) {
                continue;
            }
            let Some(rec) = self.entities.get(&id).cloned() else {
                continue;
            };
            if let Some(call) = rec.find("CLOSED_SHELL").or_else(|| rec.find("OPEN_SHELL")) {
                let name = call.args.first().and_then(StepVal::as_str).unwrap_or("");
                let faces = self.extract_shell_faces(id, false, &mut consumed_faces);
                self.push_surface_object(&mut objects, name, faces);
            }
        }

        Ok(objects)
    }

    fn push_surface_object(
        &mut self,
        objects: &mut Vec<ModelObject>,
        raw_name: &str,
        faces: Vec<NurbsSurface>,
    ) {
        if faces.is_empty() {
            return;
        }
        let id = format!("step_obj_{}", self.obj_counter);
        self.obj_counter += 1;
        let name = if raw_name.trim().is_empty() {
            None
        } else {
            Some(raw_name.trim().to_string())
        };
        let attrs = ObjectAttributes {
            name: name.clone(),
            ..ObjectAttributes::default()
        };
        let obj_id = name.unwrap_or(id);
        match ModelObject::from_faces(obj_id, faces, attrs) {
            Ok(obj) => objects.push(obj),
            Err(e) => self.warnings.push(format!("STEP object skipped: {e}")),
        }
    }

    fn extract_shell_faces(
        &mut self,
        shell_id: u64,
        flip_all: bool,
        consumed_faces: &mut HashSet<u64>,
    ) -> Vec<NurbsSurface> {
        let Some(rec) = self.entities.get(&shell_id).cloned() else {
            return Vec::new();
        };
        let Some(call) = rec.find("CLOSED_SHELL").or_else(|| rec.find("OPEN_SHELL")) else {
            return Vec::new();
        };
        let Some(face_refs) = call.args.get(1).and_then(StepVal::as_list) else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(face_refs.len());
        for fref in face_refs {
            if let Some(fid) = fref.as_ref_id() {
                consumed_faces.insert(fid);
                if let Some(mut face) = self.extract_face(fid) {
                    if flip_all {
                        face.flip();
                    }
                    out.push(face);
                }
            }
        }
        out
    }

    // ---------------------------------------------------------------- Primitives

    fn point_coords(&self, id: u64) -> Option<Vec<f64>> {
        let rec = self.entities.get(&id)?;
        if let Some(vp) = rec.find("VERTEX_POINT") {
            let pid = vp.args.get(1)?.as_ref_id()?;
            return self.point_coords(pid);
        }
        let cp = rec.find("CARTESIAN_POINT")?;
        let list = cp.args.get(1)?.as_list()?;
        list.iter().map(StepVal::as_f64).collect()
    }

    fn point3(&self, id: u64) -> Option<Vec3> {
        let c = self.point_coords(id)?;
        Some([
            *c.first()?,
            c.get(1).copied().unwrap_or(0.0),
            c.get(2).copied().unwrap_or(0.0),
        ])
    }

    fn point2(&self, id: u64) -> Option<Vec2> {
        let c = self.point_coords(id)?;
        Some([*c.first()?, *c.get(1)?])
    }

    fn direction3(&self, id: u64) -> Option<Vec3> {
        let rec = self.entities.get(&id)?;
        let dir = rec.find("DIRECTION")?;
        let list = dir.args.get(1)?.as_list()?;
        let v = [
            list.first()?.as_f64()?,
            list.get(1).and_then(StepVal::as_f64).unwrap_or(0.0),
            list.get(2).and_then(StepVal::as_f64).unwrap_or(0.0),
        ];
        let n = normalize(v);
        (length(n) > 0.5).then_some(n)
    }

    fn direction2(&self, id: u64) -> Option<Vec2> {
        let rec = self.entities.get(&id)?;
        let dir = rec.find("DIRECTION")?;
        let list = dir.args.get(1)?.as_list()?;
        let x = list.first()?.as_f64()?;
        let y = list.get(1)?.as_f64()?;
        let l = x.hypot(y);
        (l > 1e-12).then_some([x / l, y / l])
    }

    fn vector3(&self, id: u64) -> Option<Vec3> {
        let rec = self.entities.get(&id)?;
        let vec_ent = rec.find("VECTOR")?;
        let dir = self.direction3(vec_ent.args.get(1)?.as_ref_id()?)?;
        let mag = vec_ent.args.get(2)?.as_f64()?;
        Some(scale(dir, mag))
    }

    fn vector2(&self, id: u64) -> Option<Vec2> {
        let rec = self.entities.get(&id)?;
        let vec_ent = rec.find("VECTOR")?;
        let dir = self.direction2(vec_ent.args.get(1)?.as_ref_id()?)?;
        let mag = vec_ent.args.get(2)?.as_f64()?;
        Some([dir[0] * mag, dir[1] * mag])
    }

    fn placement3d(&self, id: u64) -> Option<Plane> {
        let rec = self.entities.get(&id)?;
        let ax = rec.find("AXIS2_PLACEMENT_3D")?;
        let origin = self.point3(ax.args.get(1)?.as_ref_id()?)?;
        let z_axis = ax
            .args
            .get(2)
            .and_then(StepVal::as_ref_id)
            .and_then(|zid| self.direction3(zid))
            .unwrap_or([0.0, 0.0, 1.0]);
        if let Some(xid) = ax.args.get(3).and_then(StepVal::as_ref_id) {
            if let Some(ref_x) = self.direction3(xid) {
                if let Ok(pl) = Plane::from_normal_and_xaxis(origin, z_axis, ref_x) {
                    return Some(pl);
                }
            }
        }
        Plane::from_normal(origin, z_axis).ok()
    }

    fn placement2d(&self, id: u64) -> Option<(Vec2, Vec2, Vec2)> {
        let rec = self.entities.get(&id)?;
        let ax = rec.find("AXIS2_PLACEMENT_2D")?;
        let origin = self.point2(ax.args.get(1)?.as_ref_id()?)?;
        let x_dir = ax
            .args
            .get(2)
            .and_then(StepVal::as_ref_id)
            .and_then(|xid| self.direction2(xid))
            .unwrap_or([1.0, 0.0]);
        let y_dir = [-x_dir[1], x_dir[0]];
        Some((origin, x_dir, y_dir))
    }

    // ---------------------------------------------------------------- 3D & 2D Curves

    /// Reconstruct a 3D `CurveData` and optional entity name from a STEP curve entity ID.
    /// `end_pts_hint` (`Some((v_start, v_end, same_sense))`) bounds infinite `LINE`s and trims arcs.
    fn eval_curve_3d(
        &self,
        id: u64,
        end_pts_hint: Option<(Vec3, Vec3, bool)>,
    ) -> Option<(CurveData, String)> {
        let rec = self.entities.get(&id)?;

        // Unwrap SURFACE_CURVE / SEAM_CURVE -> underlying 3D curve
        if let Some(sc) = rec.find("SURFACE_CURVE").or_else(|| rec.find("SEAM_CURVE")) {
            let c3_id = sc.args.get(1)?.as_ref_id()?;
            return self.eval_curve_3d(c3_id, end_pts_hint);
        }

        // B-Spline curve (simple `B_SPLINE_CURVE_WITH_KNOTS` or complex rational `RATIONAL_B_SPLINE_CURVE`)
        if rec.find("B_SPLINE_CURVE_WITH_KNOTS").is_some() {
            let (mut cdata, name) = self.parse_bspline_curve(rec, false)?;
            if let Some((p0, p1, same_sense)) = end_pts_hint {
                cdata = trim_bspline_to_endpoints(&cdata, p0, p1, same_sense);
            }
            return Some((cdata, name));
        }

        if let Some(line) = rec.find("LINE") {
            let name = line.args.first().and_then(StepVal::as_str).unwrap_or("").to_string();
            let pnt = self.point3(line.args.get(1)?.as_ref_id()?)?;
            let vec_v = self.vector3(line.args.get(2)?.as_ref_id()?)?;
            let (a, b) = match end_pts_hint {
                Some((p0, p1, _)) if distance(p0, p1) > 1e-12 => (p0, p1),
                _ => (pnt, add(pnt, vec_v)),
            };
            let c = line_curve(a, b).ok()?;
            return Some((c, name));
        }

        if let Some(circ) = rec.find("CIRCLE") {
            let name = circ.args.first().and_then(StepVal::as_str).unwrap_or("").to_string();
            let pl = self.placement3d(circ.args.get(1)?.as_ref_id()?)?;
            let r = circ.args.get(2)?.as_f64()?;
            let c = build_conic_3d(&pl, r, r, end_pts_hint)?;
            return Some((c, name));
        }

        if let Some(ell) = rec.find("ELLIPSE") {
            let name = ell.args.first().and_then(StepVal::as_str).unwrap_or("").to_string();
            let pl = self.placement3d(ell.args.get(1)?.as_ref_id()?)?;
            let r1 = ell.args.get(2)?.as_f64()?;
            let r2 = ell.args.get(3)?.as_f64()?;
            let c = build_conic_3d(&pl, r1, r2, end_pts_hint)?;
            return Some((c, name));
        }

        if let Some(tc) = rec.find("TRIMMED_CURVE") {
            let name = tc.args.first().and_then(StepVal::as_str).unwrap_or("").to_string();
            let basis_id = tc.args.get(1)?.as_ref_id()?;
            let trim1 = tc.args.get(2)?.as_list()?;
            let trim2 = tc.args.get(3)?.as_list()?;
            let sense = tc.args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let c = self.eval_trimmed_curve_3d(basis_id, trim1, trim2, sense)?;
            return Some((c, name));
        }

        if let Some(pl) = rec.find("POLYLINE") {
            let name = pl.args.first().and_then(StepVal::as_str).unwrap_or("").to_string();
            let pt_refs = pl.args.get(1)?.as_list()?;
            let pts: Vec<Vec3> = pt_refs
                .iter()
                .filter_map(|v| self.point3(v.as_ref_id()?))
                .collect();
            let c = polyline_curve(&pts).ok()?;
            return Some((c, name));
        }

        None
    }

    fn eval_trimmed_curve_3d(
        &self,
        basis_id: u64,
        trim1: &[StepVal],
        trim2: &[StepVal],
        sense: bool,
    ) -> Option<CurveData> {
        let extract_param = |items: &[StepVal]| -> Option<f64> {
            items.iter().find_map(|v| match v {
                StepVal::Typed(tname, inner) if tname == "PARAMETER_VALUE" => inner.as_f64(),
                StepVal::Real(x) => Some(*x),
                StepVal::Int(i) => Some(*i as f64),
                _ => None,
            })
        };
        let extract_pt = |items: &[StepVal]| -> Option<Vec3> {
            items
                .iter()
                .find_map(|v| self.point3(v.as_ref_id()?))
        };

        let basis_rec = self.entities.get(&basis_id)?;
        let t1 = extract_param(trim1);
        let t2 = extract_param(trim2);
        let p1 = extract_pt(trim1);
        let p2 = extract_pt(trim2);

        if let Some(line) = basis_rec.find("LINE") {
            let pnt = self.point3(line.args.get(1)?.as_ref_id()?)?;
            let vec_v = self.vector3(line.args.get(2)?.as_ref_id()?)?;
            let a = p1.or_else(|| Some(add(pnt, scale(vec_v, t1?))))?;
            let b = p2.or_else(|| Some(add(pnt, scale(vec_v, t2?))))?;
            let (s, e) = if sense { (a, b) } else { (b, a) };
            return line_curve(s, e).ok();
        }

        if let Some(circ) = basis_rec.find("CIRCLE") {
            let pl = self.placement3d(circ.args.get(1)?.as_ref_id()?)?;
            let r = circ.args.get(2)?.as_f64()?;
            if let (Some(a1), Some(a2)) = (t1, t2) {
                return Some(arc_from_angles(&pl, r, r, a1, a2, sense));
            }
            if let (Some(pa), Some(pb)) = (p1, p2) {
                return build_conic_3d(&pl, r, r, Some((pa, pb, sense)));
            }
        }

        if let Some(ell) = basis_rec.find("ELLIPSE") {
            let pl = self.placement3d(ell.args.get(1)?.as_ref_id()?)?;
            let r1 = ell.args.get(2)?.as_f64()?;
            let r2 = ell.args.get(3)?.as_f64()?;
            if let (Some(a1), Some(a2)) = (t1, t2) {
                return Some(arc_from_angles(&pl, r1, r2, a1, a2, sense));
            }
            if let (Some(pa), Some(pb)) = (p1, p2) {
                return build_conic_3d(&pl, r1, r2, Some((pa, pb, sense)));
            }
        }

        let (base, _) = self.eval_curve_3d(basis_id, None)?;
        let [d0, d1] = curve_domain(&base);
        let u1 = t1
            .or_else(|| p1.map(|p| curve_closest_param(&base, p)))
            .unwrap_or(d0);
        let u2 = t2
            .or_else(|| p2.map(|p| curve_closest_param(&base, p)))
            .unwrap_or(d1);
        let (lo, hi) = if u1 <= u2 { (u1, u2) } else { (u2, u1) };
        let mut sub_c = if (hi - lo) > 1e-12 {
            sub_curve(&base, lo.clamp(d0, d1), hi.clamp(d0, d1))
        } else {
            base
        };
        if (sense && u1 > u2) || (!sense && u1 <= u2) {
            sub_c = reverse_curve(&sub_c);
        }
        Some(sub_c)
    }

    /// Parse a 2D (`is_2d = true`, lifted to `z = 0`) or 3D B-spline curve entity.
    fn parse_bspline_curve(&self, rec: &StepRecord, is_2d: bool) -> Option<(CurveData, String)> {
        let (name, deg, cp_list, mult_list, knot_list, weights_opt) = match rec {
            StepRecord::Single(call) if call.name == "B_SPLINE_CURVE_WITH_KNOTS" => (
                call.args.first().and_then(StepVal::as_str).unwrap_or("").to_string(),
                call.args.get(1)?.as_usize()?,
                call.args.get(2)?.as_list()?,
                call.args.get(6)?.as_list()?,
                call.args.get(7)?.as_list()?,
                None,
            ),
            StepRecord::Complex(_) => {
                let bsc = rec.find("B_SPLINE_CURVE")?;
                let bsk = rec.find("B_SPLINE_CURVE_WITH_KNOTS")?;
                let name = rec
                    .find("REPRESENTATION_ITEM")
                    .and_then(|ri| ri.args.first())
                    .and_then(StepVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let ws = rec
                    .find("RATIONAL_B_SPLINE_CURVE")
                    .and_then(|r| r.args.first())
                    .and_then(StepVal::as_list);
                (
                    name,
                    bsc.args.first()?.as_usize()?,
                    bsc.args.get(1)?.as_list()?,
                    bsk.args.first()?.as_list()?,
                    bsk.args.get(1)?.as_list()?,
                    ws,
                )
            }
            _ => return None,
        };

        let mut pts: Vec<Vec3> = Vec::with_capacity(cp_list.len());
        for cref in cp_list {
            let pid = cref.as_ref_id()?;
            if is_2d {
                let p2 = self.point2(pid)?;
                pts.push([p2[0], p2[1], 0.0]);
            } else {
                pts.push(self.point3(pid)?);
            }
        }

        let weights: Option<Vec<f64>> = match weights_opt {
            Some(wlist) => {
                let ws: Option<Vec<f64>> = wlist.iter().map(StepVal::as_f64).collect();
                ws.filter(|v| v.len() == pts.len())
            }
            None => None,
        };

        let raw_knots = expand_knots(knot_list, mult_list)?;
        let knots = normalize_knot_input(&raw_knots, deg, pts.len(), "STEP curve knots").ok()?;
        let cv: Vec<Vec4> = pts
            .iter()
            .enumerate()
            .map(|(i, &p)| to_homogeneous(p, weights.as_ref().map_or(1.0, |ws| ws[i])))
            .collect();

        Some((
            clamp_curve(&CurveData {
                degree: deg,
                knots,
                cv,
            }),
            name,
        ))
    }

    /// Evaluate a 2D `PCURVE` entity into a sequence of `(u, v)` coordinates along `EDGE_CURVE` direction.
    fn eval_pcurve_uv(&self, pcurve_id: u64) -> Option<(u64, Vec<Vec2>)> {
        let rec = self.entities.get(&pcurve_id)?;
        let pc = rec.find("PCURVE")?;
        let srf_id = pc.args.get(1)?.as_ref_id()?;
        let rep_id = pc.args.get(2)?.as_ref_id()?;
        let rep_rec = self.entities.get(&rep_id)?;
        let def_rep = rep_rec.find("DEFINITIONAL_REPRESENTATION")?;
        let items = def_rep.args.get(1)?.as_list()?;
        let c2_id = items.first()?.as_ref_id()?;
        let pts = self.eval_curve_2d_polyline(c2_id)?;
        Some((srf_id, pts))
    }

    fn eval_curve_2d_polyline(&self, c2_id: u64) -> Option<Vec<Vec2>> {
        let rec = self.entities.get(&c2_id)?;
        if rec.find("B_SPLINE_CURVE_WITH_KNOTS").is_some() {
            let (c, _) = self.parse_bspline_curve(rec, true)?;
            if c.degree == 1 {
                return Some(
                    c.cv.iter()
                        .map(|h| [h[0] / h[3], h[1] / h[3]])
                        .collect(),
                );
            }
            let poly = tessellate_curve(
                &c,
                TessellateOptions {
                    tolerance: Some(1e-4),
                    max_divisions: None,
                },
            );
            return Some(
                poly.positions
                    .chunks_exact(3)
                    .map(|p| [p[0] as f64, p[1] as f64])
                    .collect(),
            );
        }

        if let Some(pl) = rec.find("POLYLINE") {
            let refs = pl.args.get(1)?.as_list()?;
            let pts: Vec<Vec2> = refs
                .iter()
                .filter_map(|v| self.point2(v.as_ref_id()?))
                .collect();
            return (pts.len() >= 2).then_some(pts);
        }

        if let Some(tc) = rec.find("TRIMMED_CURVE") {
            let basis_id = tc.args.get(1)?.as_ref_id()?;
            let t1 = tc.args.get(2)?.as_list()?.iter().find_map(StepVal::as_f64)?;
            let t2 = tc.args.get(3)?.as_list()?.iter().find_map(StepVal::as_f64)?;
            let sense = tc.args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let brec = self.entities.get(&basis_id)?;
            if let Some(line) = brec.find("LINE") {
                let p0 = self.point2(line.args.get(1)?.as_ref_id()?)?;
                let v = self.vector2(line.args.get(2)?.as_ref_id()?)?;
                let a = [p0[0] + v[0] * t1, p0[1] + v[1] * t1];
                let b = [p0[0] + v[0] * t2, p0[1] + v[1] * t2];
                return Some(if sense { vec![a, b] } else { vec![b, a] });
            }
            if let Some(circ) = brec.find("CIRCLE") {
                let (o, xd, yd) = self.placement2d(circ.args.get(1)?.as_ref_id()?)?;
                let r = circ.args.get(2)?.as_f64()?;
                return Some(sample_2d_conic(o, xd, yd, r, r, t1, t2, sense));
            }
        }

        if let Some(circ) = rec.find("CIRCLE") {
            let (o, xd, yd) = self.placement2d(circ.args.get(1)?.as_ref_id()?)?;
            let r = circ.args.get(2)?.as_f64()?;
            return Some(sample_2d_conic(o, xd, yd, r, r, 0.0, 2.0 * PI, true));
        }

        None
    }

    // ---------------------------------------------------------------- Surfaces & ADVANCED_FACE

    fn extract_face(&mut self, face_id: u64) -> Option<NurbsSurface> {
        if let Some(cached) = self.face_cache.get(&face_id) {
            return cached.clone();
        }
        let built = self.build_face_uncached(face_id);
        self.face_cache.insert(face_id, built.clone());
        built
    }

    fn build_face_uncached(&mut self, face_id: u64) -> Option<NurbsSurface> {
        let rec = self.entities.get(&face_id)?.clone();
        let call = rec
            .find("ADVANCED_FACE")
            .or_else(|| rec.find("FACE_SURFACE"))?;
        let bound_refs = call.args.get(1)?.as_list()?;
        let srf_id = call.args.get(2)?.as_ref_id()?;
        let face_same_sense = call.args.get(3).and_then(StepVal::as_bool).unwrap_or(true);

        // Extract every bound's 3D loop points and (optional) 2D pcurve segments on `srf_id`.
        let mut parsed_bounds: Vec<ParsedFaceBound> = Vec::new();
        let mut all_3d_pts: Vec<Vec3> = Vec::new();

        for bref in bound_refs {
            let Some(bid) = bref.as_ref_id() else {
                continue;
            };
            if let Some(pb) = self.extract_face_bound(bid, srf_id) {
                all_3d_pts.extend_from_slice(&pb.pts_3d);
                parsed_bounds.push(pb);
            }
        }

        let built_srf = self.build_surface(srf_id, &all_3d_pts, &parsed_bounds)?;
        let fid = format!("step_face_{}", self.face_counter);
        self.face_counter += 1;
        let mut srf = match NurbsSurface::new(fid, built_srf.data) {
            Ok(s) => s,
            Err(e) => {
                self.warnings.push(format!("STEP surface #{srf_id} skipped: {e}"));
                return None;
            }
        };

        // Reconstruct `(u, v)` trim loops (except when an analytic cylinder/cone is already exact-bounded!).
        let skip_trim_for_exact_band = matches!(
            built_srf.kind,
            AnalyticSurfaceKind::Cylinder | AnalyticSurfaceKind::Cone
        ) && is_full_axial_band(&parsed_bounds, &srf, self.tol);

        if !skip_trim_for_exact_band && !parsed_bounds.is_empty() {
            let mut outer_uv: Option<Vec<Vec2>> = None;
            let mut holes_uv: Vec<Vec<Vec2>> = Vec::new();

            for pb in &parsed_bounds {
                let uv_loop = if let Some(uv) = assemble_pcurve_loop(&pb.pcurve_options, pb.bound_sense) {
                    uv
                } else {
                    project_3d_loop_to_uv(&srf.data, &pb.pts_3d, built_srf.closed_u)
                };
                let cleaned = clean_uv_loop(&uv_loop);
                if cleaned.len() < 3 {
                    continue;
                }
                if pb.is_outer && outer_uv.is_none() {
                    outer_uv = Some(orient(&cleaned, true));
                } else {
                    holes_uv.push(orient(&cleaned, false));
                }
            }

            // If no bound was explicitly tagged `FACE_OUTER_BOUND`, promote the largest-area `(u, v)` loop.
            if outer_uv.is_none() && !holes_uv.is_empty() {
                let mut best_idx = 0usize;
                let mut best_area = -1.0f64;
                for (i, h) in holes_uv.iter().enumerate() {
                    let a = signed_area(h).abs();
                    if a > best_area {
                        best_area = a;
                        best_idx = i;
                    }
                }
                let promoted = holes_uv.remove(best_idx);
                outer_uv = Some(orient(&promoted, true));
            }

            if let Some(outer) = outer_uv {
                let region = Region {
                    outer,
                    holes: holes_uv,
                };
                if !is_full_domain_region(&region, srf.domain_u(), srf.domain_v()) {
                    srf.trim = Some(region);
                }
            }
        }

        if !face_same_sense {
            srf.flip();
        }

        Some(srf)
    }

    fn extract_face_bound(&self, bound_id: u64, srf_id: u64) -> Option<ParsedFaceBound> {
        let rec = self.entities.get(&bound_id)?;
        let (call, is_outer) = if let Some(c) = rec.find("FACE_OUTER_BOUND") {
            (c, true)
        } else if let Some(c) = rec.find("FACE_BOUND") {
            (c, false)
        } else {
            return None;
        };

        let loop_id = call.args.get(1)?.as_ref_id()?;
        let bound_sense = call.args.get(2).and_then(StepVal::as_bool).unwrap_or(true);
        let loop_rec = self.entities.get(&loop_id)?;

        if let Some(pl) = loop_rec.find("POLY_LOOP") {
            let refs = pl.args.get(1)?.as_list()?;
            let mut pts: Vec<Vec3> = refs
                .iter()
                .filter_map(|v| self.point3(v.as_ref_id()?))
                .collect();
            if !bound_sense {
                pts.reverse();
            }
            return Some(ParsedFaceBound {
                is_outer,
                bound_sense: true,
                pts_3d: pts,
                pcurve_options: Vec::new(),
            });
        }

        let el = loop_rec.find("EDGE_LOOP")?;
        let mut edge_refs: Vec<u64> = el
            .args
            .get(1)?
            .as_list()?
            .iter()
            .filter_map(StepVal::as_ref_id)
            .collect();
        if !bound_sense {
            edge_refs.reverse();
        }

        let mut pts_3d: Vec<Vec3> = Vec::new();
        let mut pcurve_options: Vec<Vec<Vec<Vec2>>> = Vec::with_capacity(edge_refs.len());
        let mut all_have_pcurve = !edge_refs.is_empty();

        for oe_id in edge_refs {
            let Some(oe_rec) = self.entities.get(&oe_id) else {
                all_have_pcurve = false;
                continue;
            };
            let Some(oe) = oe_rec.find("ORIENTED_EDGE") else {
                all_have_pcurve = false;
                continue;
            };
            let edge_id = match oe.args.get(3).and_then(StepVal::as_ref_id) {
                Some(id) => id,
                None => continue,
            };
            let oe_orient = oe.args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let traverse_forward = if bound_sense { oe_orient } else { !oe_orient };

            if let Some((seg_3d, pcurves_on_srf)) =
                self.eval_edge_curve(edge_id, srf_id, traverse_forward)
            {
                for (k, &pt) in seg_3d.iter().enumerate() {
                    if k == 0 && pts_3d.last().is_some_and(|&last| distance(last, pt) < 1e-9) {
                        continue;
                    }
                    pts_3d.push(pt);
                }
                if pcurves_on_srf.is_empty() {
                    all_have_pcurve = false;
                } else {
                    pcurve_options.push(pcurves_on_srf);
                }
            } else {
                all_have_pcurve = false;
            }
        }

        if pts_3d.len() > 2 && distance(pts_3d[0], *pts_3d.last().unwrap()) < 1e-9 {
            pts_3d.pop();
        }
        if !all_have_pcurve {
            pcurve_options.clear();
        }

        Some(ParsedFaceBound {
            is_outer,
            bound_sense: true,
            pts_3d,
            pcurve_options,
        })
    }

    /// Evaluate an `EDGE_CURVE` into `(oriented_3d_points, matching_2d_pcurves_on_srf_id)`.
    fn eval_edge_curve(
        &self,
        edge_id: u64,
        target_srf_id: u64,
        traverse_forward: bool,
    ) -> Option<(Vec<Vec3>, Vec<Vec<Vec2>>)> {
        let rec = self.entities.get(&edge_id)?;
        let ec = rec.find("EDGE_CURVE")?;
        let v_start = self.point3(ec.args.get(1)?.as_ref_id()?)?;
        let v_end = self.point3(ec.args.get(2)?.as_ref_id()?)?;
        let geom_id = ec.args.get(3)?.as_ref_id()?;
        let edge_same_sense = ec.args.get(4).and_then(StepVal::as_bool).unwrap_or(true);

        // Evaluate 3D curve along EDGE_CURVE's v_start -> v_end
        let (c3, _) = self.eval_curve_3d(geom_id, Some((v_start, v_end, edge_same_sense)))?;
        let mut pts_3d: Vec<Vec3> = if c3.degree == 1 {
            c3.cv
                .iter()
                .map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3]])
                .collect()
        } else {
            let poly = tessellate_curve(
                &c3,
                TessellateOptions {
                    tolerance: Some(self.tol * 0.5),
                    max_divisions: None,
                },
            );
            poly.positions
                .chunks_exact(3)
                .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
                .collect()
        };

        // Ensure `pts_3d` runs from `v_start` to `v_end`, then flip if `!traverse_forward`.
        if pts_3d.len() >= 2 && distance(v_start, v_end) > 1e-9 {
            let d_fwd = distance(pts_3d[0], v_start) + distance(*pts_3d.last().unwrap(), v_end);
            let d_rev = distance(pts_3d[0], v_end) + distance(*pts_3d.last().unwrap(), v_start);
            if d_rev + 1e-9 < d_fwd {
                pts_3d.reverse();
            }
        }
        if !traverse_forward {
            pts_3d.reverse();
        }

        // Extract any PCURVEs referencing `target_srf_id` if `geom_id` is a `SURFACE_CURVE` / `SEAM_CURVE`.
        let mut matching_pcurves: Vec<Vec<Vec2>> = Vec::new();
        if let Some(grec) = self.entities.get(&geom_id) {
            if let Some(sc) = grec
                .find("SURFACE_CURVE")
                .or_else(|| grec.find("SEAM_CURVE"))
            {
                if let Some(assoc) = sc.args.get(2).and_then(StepVal::as_list) {
                    for aref in assoc {
                        if let Some(aid) = aref.as_ref_id() {
                            if let Some((sid, mut uv_pts)) = self.eval_pcurve_uv(aid) {
                                if sid == target_srf_id && uv_pts.len() >= 2 {
                                    // PCURVE in STEP is parameterized in the direction of `#curve_3d`.
                                    // If `edge_same_sense` differs from `traverse_forward`, reverse `uv_pts`!
                                    if edge_same_sense != traverse_forward {
                                        uv_pts.reverse();
                                    }
                                    matching_pcurves.push(uv_pts);
                                }
                            }
                        }
                    }
                }
            }
        }

        Some((pts_3d, matching_pcurves))
    }

    fn build_surface(
        &self,
        srf_id: u64,
        bound_pts_3d: &[Vec3],
        bounds: &[ParsedFaceBound],
    ) -> Option<BuiltStepSurface> {
        let rec = self.entities.get(&srf_id)?;

        // 1. Exact B-spline / Rational B-spline surface
        if rec.find("B_SPLINE_SURFACE_WITH_KNOTS").is_some() {
            let data = self.parse_bspline_surface(rec)?;
            let [u0, u1] = surface_domain_u(&data);
            let [v0, v1] = surface_domain_v(&data);
            let closed_u = [0.15, 0.5, 0.85].iter().all(|&f| {
                let v = v0 + (v1 - v0) * f;
                distance(surface_point(&data, u0, v), surface_point(&data, u1, v)) < self.tol * 5.0
            });
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::BSpline,
                closed_u,
            });
        }

        // 2. Analytic PLANE: S(u, v) = origin + u * x_axis + v * y_axis
        if let Some(pl_ent) = rec.find("PLANE") {
            let pl = self.placement3d(pl_ent.args.get(1)?.as_ref_id()?)?;
            let (mut u_lo, mut u_hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let (mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &p in bound_pts_3d {
                let rel = sub(p, pl.origin);
                let u = dot(rel, pl.x_axis);
                let v = dot(rel, pl.y_axis);
                u_lo = u_lo.min(u);
                u_hi = u_hi.max(u);
                v_lo = v_lo.min(v);
                v_hi = v_hi.max(v);
            }
            for pb in bounds {
                for opts in &pb.pcurve_options {
                    for uv_poly in opts {
                        for &uv in uv_poly {
                            u_lo = u_lo.min(uv[0]);
                            u_hi = u_hi.max(uv[0]);
                            v_lo = v_lo.min(uv[1]);
                            v_hi = v_hi.max(uv[1]);
                        }
                    }
                }
            }
            if !u_lo.is_finite() {
                (u_lo, u_hi, v_lo, v_hi) = (-10.0, 10.0, -10.0, 10.0);
            }
            let span = (u_hi - u_lo).max(v_hi - v_lo).max(1.0);
            let pad = span * 0.05;
            u_lo -= pad;
            u_hi += pad;
            v_lo -= pad;
            v_hi += pad;

            let data = SurfaceData {
                degree_u: 1,
                degree_v: 1,
                knots_u: vec![u_lo, u_lo, u_hi, u_hi],
                knots_v: vec![v_lo, v_lo, v_hi, v_hi],
                cv: vec![
                    vec![
                        to_homogeneous(pl.point_at(u_lo, v_lo, 0.0), 1.0),
                        to_homogeneous(pl.point_at(u_lo, v_hi, 0.0), 1.0),
                    ],
                    vec![
                        to_homogeneous(pl.point_at(u_hi, v_lo, 0.0), 1.0),
                        to_homogeneous(pl.point_at(u_hi, v_hi, 0.0), 1.0),
                    ],
                ],
            };
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::Plane,
                closed_u: false,
            });
        }

        // 3. Analytic CYLINDRICAL_SURFACE: S(u, v) = origin + R(cos u x + sin u y) + v z
        if let Some(cyl) = rec.find("CYLINDRICAL_SURFACE") {
            let pl = self.placement3d(cyl.args.get(1)?.as_ref_id()?)?;
            let r = cyl.args.get(2)?.as_f64()?;
            if !(r > 0.0 && r.is_finite()) {
                return None;
            }
            let (mut v_lo, mut v_hi) = axial_v_bounds(&pl, bound_pts_3d, bounds);
            // Only add margin when the face has non-circular/interior trims; keep exact [v_lo, v_hi] for pure bands!
            if !bounds_are_two_axial_circles(&pl, r, bounds, v_lo, v_hi, self.tol) {
                let pad = (v_hi - v_lo).max(r) * 0.05;
                v_lo -= pad;
                v_hi += pad;
            }
            let c0 = make_arc(
                pl.point_at(0.0, 0.0, v_lo),
                pl.x_axis,
                pl.y_axis,
                r,
                r,
                0.0,
                2.0 * PI,
            );
            let dz = scale(pl.z_axis, v_hi - v_lo);
            let cv: Vec<Vec<Vec4>> = c0
                .cv
                .iter()
                .map(|&h| {
                    vec![
                        h,
                        [
                            h[0] + dz[0] * h[3],
                            h[1] + dz[1] * h[3],
                            h[2] + dz[2] * h[3],
                            h[3],
                        ],
                    ]
                })
                .collect();
            let data = SurfaceData {
                degree_u: 2,
                degree_v: 1,
                knots_u: c0.knots,
                knots_v: vec![v_lo, v_lo, v_hi, v_hi],
                cv,
            };
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::Cylinder,
                closed_u: true,
            });
        }

        // 4. Analytic CONICAL_SURFACE: S(u, v) = origin + (R + v tan(alpha))(cos u x + sin u y) + v z
        if let Some(cone) = rec.find("CONICAL_SURFACE") {
            let pl = self.placement3d(cone.args.get(1)?.as_ref_id()?)?;
            let r_base = cone.args.get(2)?.as_f64()?;
            let alpha = cone.args.get(3)?.as_f64()?;
            let tan_a = alpha.tan();
            let (v_lo, v_hi) = axial_v_bounds(&pl, bound_pts_3d, bounds);
            let r0 = (r_base + v_lo * tan_a).max(1e-9);
            let r1 = (r_base + v_hi * tan_a).max(1e-9);
            let c0 = make_arc(
                pl.point_at(0.0, 0.0, v_lo),
                pl.x_axis,
                pl.y_axis,
                r0,
                r0,
                0.0,
                2.0 * PI,
            );
            let c1 = make_arc(
                pl.point_at(0.0, 0.0, v_hi),
                pl.x_axis,
                pl.y_axis,
                r1,
                r1,
                0.0,
                2.0 * PI,
            );
            let cv: Vec<Vec<Vec4>> = c0
                .cv
                .iter()
                .zip(&c1.cv)
                .map(|(&h0, &h1)| vec![h0, h1])
                .collect();
            let data = SurfaceData {
                degree_u: 2,
                degree_v: 1,
                knots_u: c0.knots,
                knots_v: vec![v_lo, v_lo, v_hi, v_hi],
                cv,
            };
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::Cone,
                closed_u: true,
            });
        }

        // 5. Analytic SPHERICAL_SURFACE: u in [0, 2pi], v in [-pi/2, pi/2]
        if let Some(sph) = rec.find("SPHERICAL_SURFACE") {
            let pl = self.placement3d(sph.args.get(1)?.as_ref_id()?)?;
            let r = sph.args.get(2)?.as_f64()?;
            if !(r > 0.0 && r.is_finite()) {
                return None;
            }
            let u_circ = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, 0.0, 2.0 * PI);
            let v_arc = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, r, -0.5 * PI, PI);
            let knots_v: Vec<f64> = v_arc.knots.iter().map(|&k| k - 0.5 * PI).collect();
            let cv: Vec<Vec<Vec4>> = u_circ
                .cv
                .iter()
                .map(|&hu| {
                    let (cu, su, wu) = (hu[0] / hu[3], hu[1] / hu[3], hu[3]);
                    v_arc
                        .cv
                        .iter()
                        .map(|&hv| {
                            let (rad, zv, wv) = (hv[0] / hv[3], hv[1] / hv[3], hv[3]);
                            let p = pl.point_at(rad * cu, rad * su, zv);
                            to_homogeneous(p, wu * wv)
                        })
                        .collect()
                })
                .collect();
            let data = SurfaceData {
                degree_u: 2,
                degree_v: 2,
                knots_u: u_circ.knots,
                knots_v,
                cv,
            };
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::Sphere,
                closed_u: true,
            });
        }

        // 6. Analytic TOROIDAL_SURFACE: u in [0, 2pi], v in [0, 2pi]
        if let Some(tor) = rec.find("TOROIDAL_SURFACE") {
            let pl = self.placement3d(tor.args.get(1)?.as_ref_id()?)?;
            let r_maj = tor.args.get(2)?.as_f64()?;
            let r_min = tor.args.get(3)?.as_f64()?;
            if !(r_maj > 0.0 && r_min > 0.0 && r_maj.is_finite() && r_min.is_finite()) {
                return None;
            }
            let u_circ = make_arc([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0, 1.0, 0.0, 2.0 * PI);
            let v_circ = make_arc(
                [r_maj, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                r_min,
                r_min,
                0.0,
                2.0 * PI,
            );
            let cv: Vec<Vec<Vec4>> = u_circ
                .cv
                .iter()
                .map(|&hu| {
                    let (cu, su, wu) = (hu[0] / hu[3], hu[1] / hu[3], hu[3]);
                    v_circ
                        .cv
                        .iter()
                        .map(|&hv| {
                            let (rad, zv, wv) = (hv[0] / hv[3], hv[1] / hv[3], hv[3]);
                            let p = pl.point_at(rad * cu, rad * su, zv);
                            to_homogeneous(p, wu * wv)
                        })
                        .collect()
                })
                .collect();
            let data = SurfaceData {
                degree_u: 2,
                degree_v: 2,
                knots_u: u_circ.knots,
                knots_v: v_circ.knots,
                cv,
            };
            return Some(BuiltStepSurface {
                data,
                kind: AnalyticSurfaceKind::Torus,
                closed_u: true,
            });
        }

        None
    }

    fn parse_bspline_surface(&self, rec: &StepRecord) -> Option<SurfaceData> {
        let (deg_u, deg_v, grid, um, vm, uk, vk, weights_opt) = match rec {
            StepRecord::Single(call) if call.name == "B_SPLINE_SURFACE_WITH_KNOTS" => (
                call.args.get(1)?.as_usize()?,
                call.args.get(2)?.as_usize()?,
                call.args.get(3)?.as_list()?,
                call.args.get(8)?.as_list()?,
                call.args.get(9)?.as_list()?,
                call.args.get(10)?.as_list()?,
                call.args.get(11)?.as_list()?,
                None,
            ),
            StepRecord::Complex(_) => {
                let bss = rec.find("B_SPLINE_SURFACE")?;
                let bsk = rec.find("B_SPLINE_SURFACE_WITH_KNOTS")?;
                let ws = rec
                    .find("RATIONAL_B_SPLINE_SURFACE")
                    .and_then(|r| r.args.first())
                    .and_then(StepVal::as_list);
                (
                    bss.args.first()?.as_usize()?,
                    bss.args.get(1)?.as_usize()?,
                    bss.args.get(2)?.as_list()?,
                    bsk.args.first()?.as_list()?,
                    bsk.args.get(1)?.as_list()?,
                    bsk.args.get(2)?.as_list()?,
                    bsk.args.get(3)?.as_list()?,
                    ws,
                )
            }
            _ => return None,
        };

        let nu = grid.len();
        let nv = grid.first()?.as_list()?.len();
        if nu == 0 || nv == 0 {
            return None;
        }

        let mut cv: Vec<Vec<Vec4>> = Vec::with_capacity(nu);
        for (i, row_val) in grid.iter().enumerate() {
            let row_list = row_val.as_list()?;
            if row_list.len() != nv {
                return None;
            }
            let w_row = weights_opt
                .and_then(|ws| ws.get(i))
                .and_then(StepVal::as_list);
            let mut row = Vec::with_capacity(nv);
            for (j, pt_val) in row_list.iter().enumerate() {
                let p = self.point3(pt_val.as_ref_id()?)?;
                let w = w_row
                    .and_then(|wr| wr.get(j))
                    .and_then(StepVal::as_f64)
                    .unwrap_or(1.0);
                row.push(to_homogeneous(p, w));
            }
            cv.push(row);
        }

        let raw_ku = expand_knots(uk, um)?;
        let raw_kv = expand_knots(vk, vm)?;
        let knots_u = normalize_knot_input(&raw_ku, deg_u, nu, "STEP surface knots_u").ok()?;
        let knots_v = normalize_knot_input(&raw_kv, deg_v, nv, "STEP surface knots_v").ok()?;

        Some(clamp_surface(&SurfaceData {
            degree_u: deg_u,
            degree_v: deg_v,
            knots_u,
            knots_v,
            cv,
        }))
    }
}

struct ParsedFaceBound {
    is_outer: bool,
    bound_sense: bool,
    pts_3d: Vec<Vec3>,
    /// Per edge in loop: 1 (or 2 for seam edges) candidate 2D `(u, v)` polylines on the face's surface.
    pcurve_options: Vec<Vec<Vec<Vec2>>>,
}

fn expand_knots(knots: &[StepVal], mults: &[StepVal]) -> Option<Vec<f64>> {
    if knots.len() != mults.len() || knots.is_empty() {
        return None;
    }
    let mut out = Vec::new();
    for (kv, mv) in knots.iter().zip(mults.iter()) {
        let k = kv.as_f64()?;
        let m = mv.as_usize()?;
        for _ in 0..m {
            out.push(k);
        }
    }
    Some(out)
}

fn build_conic_3d(
    pl: &Plane,
    rx: f64,
    ry: f64,
    end_pts_hint: Option<(Vec3, Vec3, bool)>,
) -> Option<CurveData> {
    if !(rx > 0.0 && ry > 0.0 && rx.is_finite() && ry.is_finite()) {
        return None;
    }
    if let Some((p0, p1, same_sense)) = end_pts_hint {
        if distance(p0, p1) > 1e-8 * rx.max(ry) {
            let rel0 = sub(p0, pl.origin);
            let rel1 = sub(p1, pl.origin);
            let a0 = (dot(rel0, pl.y_axis) / ry).atan2(dot(rel0, pl.x_axis) / rx);
            let a1 = (dot(rel1, pl.y_axis) / ry).atan2(dot(rel1, pl.x_axis) / rx);
            return Some(arc_from_angles(pl, rx, ry, a0, a1, same_sense));
        }
        // Closed full circle starting at p0
        let rel0 = sub(p0, pl.origin);
        let a0 = (dot(rel0, pl.y_axis) / ry).atan2(dot(rel0, pl.x_axis) / rx);
        let c = make_arc(pl.origin, pl.x_axis, pl.y_axis, rx, ry, a0, 2.0 * PI);
        return Some(if same_sense { c } else { reverse_curve(&c) });
    }
    if (rx - ry).abs() < 1e-12 {
        make_circle(pl.origin, pl.x_axis, pl.y_axis, rx).ok()
    } else {
        make_ellipse(pl.origin, pl.x_axis, pl.y_axis, rx, ry).ok()
    }
}

fn arc_from_angles(
    pl: &Plane,
    rx: f64,
    ry: f64,
    a1: f64,
    a2: f64,
    sense: bool,
) -> CurveData {
    let mut sweep = if sense { a2 - a1 } else { a1 - a2 };
    while sweep <= 1e-9 {
        sweep += 2.0 * PI;
    }
    while sweep > 2.0 * PI + 1e-9 {
        sweep -= 2.0 * PI;
    }
    sweep = sweep.min(2.0 * PI);
    if sense {
        make_arc(pl.origin, pl.x_axis, pl.y_axis, rx, ry, a1, sweep)
    } else {
        let fwd = make_arc(pl.origin, pl.x_axis, pl.y_axis, rx, ry, a2, sweep);
        reverse_curve(&fwd)
    }
}

fn trim_bspline_to_endpoints(
    c: &CurveData,
    p0: Vec3,
    p1: Vec3,
    same_sense: bool,
) -> CurveData {
    let [d0, d1] = curve_domain(c);
    let c_start = curve_point(c, d0);
    let c_end = curve_point(c, d1);
    if distance(p0, p1) < 1e-9 {
        return if same_sense {
            c.clone()
        } else {
            reverse_curve(c)
        };
    }
    if distance(c_start, p0) < 1e-5 && distance(c_end, p1) < 1e-5 {
        return c.clone();
    }
    if distance(c_start, p1) < 1e-5 && distance(c_end, p0) < 1e-5 {
        return reverse_curve(c);
    }
    let t0 = curve_closest_param(c, p0);
    let t1 = curve_closest_param(c, p1);
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    if hi - lo <= 1e-12 {
        return c.clone();
    }
    let sub_c = sub_curve(c, lo, hi);
    if t0 <= t1 {
        sub_c
    } else {
        reverse_curve(&sub_c)
    }
}

#[allow(clippy::too_many_arguments)]
fn sample_2d_conic(
    origin: Vec2,
    xd: Vec2,
    yd: Vec2,
    rx: f64,
    ry: f64,
    a1: f64,
    a2: f64,
    sense: bool,
) -> Vec<Vec2> {
    let mut sweep = if sense { a2 - a1 } else { a1 - a2 };
    while sweep <= 1e-9 {
        sweep += 2.0 * PI;
    }
    if sweep > 2.0 * PI {
        sweep = 2.0 * PI;
    }
    let n = 64usize;
    (0..=n)
        .map(|i| {
            let frac = (i as f64) / (n as f64);
            let ang = if sense {
                a1 + sweep * frac
            } else {
                a1 - sweep * frac
            };
            let (s, c) = ang.sin_cos();
            let lx = rx * c;
            let ly = ry * s;
            [
                origin[0] + xd[0] * lx + yd[0] * ly,
                origin[1] + xd[1] * lx + yd[1] * ly,
            ]
        })
        .collect()
}

/// Assemble a closed 2D `(u, v)` loop from per-edge `PCURVE` candidates, disambiguating seam edges
/// (which carry 2 `PCURVE`s on the same closed surface) by 2D endpoint continuity.
fn assemble_pcurve_loop(options: &[Vec<Vec<Vec2>>], forward: bool) -> Option<Vec<Vec2>> {
    if options.is_empty() {
        return None;
    }
    let n = options.len();
    let mut chosen: Vec<Vec<Vec2>> = Vec::with_capacity(n);

    for i in 0..n {
        let cands = &options[i];
        if cands.is_empty() {
            return None;
        }
        if cands.len() == 1 {
            chosen.push(cands[0].clone());
            continue;
        }
        // Multiple PCURVE candidates on the same surface (seam edge): pick best match with neighbor edge!
        let prev_end = if i > 0 {
            chosen[i - 1].last().copied()
        } else {
            options
                .last()
                .and_then(|last_opts| (last_opts.len() == 1).then(|| *last_opts[0].last().unwrap()))
        };
        let next_start = options
            .get((i + 1) % n)
            .and_then(|next_opts| (next_opts.len() == 1).then(|| next_opts[0][0]));

        let mut best_idx = 0usize;
        let mut best_cost = f64::INFINITY;
        for (ci, poly) in cands.iter().enumerate() {
            let mut cost = 0.0;
            if let Some(pe) = prev_end {
                cost += (poly[0][0] - pe[0]).hypot(poly[0][1] - pe[1]);
            }
            if let Some(ns) = next_start {
                let last = *poly.last().unwrap();
                cost += (last[0] - ns[0]).hypot(last[1] - ns[1]);
            }
            if cost < best_cost {
                best_cost = cost;
                best_idx = ci;
            }
        }
        chosen.push(cands[best_idx].clone());
    }

    let mut out: Vec<Vec2> = Vec::new();
    for seg in &chosen {
        for (k, &uv) in seg.iter().enumerate() {
            if k == 0 && out.last().is_some_and(|&last| (last[0] - uv[0]).hypot(last[1] - uv[1]) < 1e-10) {
                continue;
            }
            out.push(uv);
        }
    }
    if !forward {
        out.reverse();
    }
    Some(out)
}

/// Project a closed 3D boundary polyline onto `srf`'s `(u, v)` domain, unwrapping `u`-seams when `closed_u`.
fn project_3d_loop_to_uv(srf: &SurfaceData, pts_3d: &[Vec3], closed_u: bool) -> Vec<Vec2> {
    if pts_3d.is_empty() {
        return Vec::new();
    }
    let [u0, u1] = surface_domain_u(srf);
    let period_u = u1 - u0;

    let mut uvs: Vec<Vec2> = pts_3d
        .iter()
        .map(|&p| surface_closest_param(srf, p))
        .collect();

    if closed_u && period_u > 1e-9 && uvs.len() >= 2 {
        // Unwrap consecutive jumps > 0.5 * period_u so seam-crossing loops stay contiguous.
        for i in 1..uvs.len() {
            let du = uvs[i][0] - uvs[i - 1][0];
            if du > 0.5 * period_u {
                uvs[i][0] -= period_u;
            } else if du < -0.5 * period_u {
                uvs[i][0] += period_u;
            }
        }
        // Shift whole loop back into `[u0, u1]` when centered outside.
        let avg_u = uvs.iter().map(|q| q[0]).sum::<f64>() / (uvs.len() as f64);
        if avg_u < u0 {
            for q in &mut uvs {
                q[0] += period_u;
            }
        } else if avg_u > u1 {
            for q in &mut uvs {
                q[0] -= period_u;
            }
        }
        for q in &mut uvs {
            q[0] = q[0].clamp(u0, u1);
        }
    }

    let _ = perpendicular([0.0, 0.0, 1.0]);
    uvs
}

fn clean_uv_loop(raw: &[Vec2]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &q in raw {
        if !q[0].is_finite() || !q[1].is_finite() {
            continue;
        }
        if out.last().is_some_and(|&prev| (q[0] - prev[0]).hypot(q[1] - prev[1]) < 1e-11) {
            continue;
        }
        out.push(q);
    }
    if out.len() > 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-11 {
            out.pop();
        }
    }
    out
}

fn is_full_domain_region(r: &Region, dom_u: [f64; 2], dom_v: [f64; 2]) -> bool {
    if !r.holes.is_empty() || r.outer.len() < 4 {
        return false;
    }
    let du = dom_u[1] - dom_u[0];
    let dv = dom_v[1] - dom_v[0];
    let full_area = du * dv;
    if full_area <= 1e-15 {
        return false;
    }
    if (region_area(r) - full_area).abs() > full_area * 1e-4 {
        return false;
    }
    let eu = du * 1e-4;
    let ev = dv * 1e-4;
    r.outer.iter().all(|&p| {
        (p[0] - dom_u[0]).abs() <= eu
            || (p[0] - dom_u[1]).abs() <= eu
            || (p[1] - dom_v[0]).abs() <= ev
            || (p[1] - dom_v[1]).abs() <= ev
    })
}

fn axial_v_bounds(pl: &Plane, pts_3d: &[Vec3], bounds: &[ParsedFaceBound]) -> (f64, f64) {
    let mut v_lo = f64::INFINITY;
    let mut v_hi = f64::NEG_INFINITY;
    for &p in pts_3d {
        let v = dot(sub(p, pl.origin), pl.z_axis);
        v_lo = v_lo.min(v);
        v_hi = v_hi.max(v);
    }
    for pb in bounds {
        for opts in &pb.pcurve_options {
            for uv_poly in opts {
                for &uv in uv_poly {
                    v_lo = v_lo.min(uv[1]);
                    v_hi = v_hi.max(uv[1]);
                }
            }
        }
    }
    if !v_lo.is_finite() || (v_hi - v_lo).abs() < 1e-9 {
        let c = if v_lo.is_finite() { v_lo } else { 0.0 };
        (c - 1.0, c + 1.0)
    } else {
        (v_lo, v_hi)
    }
}

fn bounds_are_two_axial_circles(
    pl: &Plane,
    radius: f64,
    bounds: &[ParsedFaceBound],
    v_lo: f64,
    v_hi: f64,
    tol: f64,
) -> bool {
    if bounds.len() != 2 || bounds.iter().any(|b| !b.pcurve_options.is_empty() || b.pts_3d.len() < 8) {
        return false;
    }
    let thr = (tol * 10.0).max(radius * 1e-3);
    let mut saw_lo = false;
    let mut saw_hi = false;
    for b in bounds {
        let all_lo = b.pts_3d.iter().all(|&p| {
            let rel = sub(p, pl.origin);
            let v = dot(rel, pl.z_axis);
            let rad = dot(rel, pl.x_axis).hypot(dot(rel, pl.y_axis));
            (v - v_lo).abs() <= thr && (rad - radius).abs() <= thr
        });
        let all_hi = b.pts_3d.iter().all(|&p| {
            let rel = sub(p, pl.origin);
            let v = dot(rel, pl.z_axis);
            let rad = dot(rel, pl.x_axis).hypot(dot(rel, pl.y_axis));
            (v - v_hi).abs() <= thr && (rad - radius).abs() <= thr
        });
        if all_lo {
            saw_lo = true;
        } else if all_hi {
            saw_hi = true;
        } else {
            return false;
        }
    }
    saw_lo && saw_hi
}

fn is_full_axial_band(bounds: &[ParsedFaceBound], srf: &NurbsSurface, tol: f64) -> bool {
    if bounds.len() != 2 || bounds.iter().any(|b| !b.pcurve_options.is_empty() || b.pts_3d.len() < 8) {
        return false;
    }
    let [_, v_hi_dom] = srf.domain_v();
    let [_, v_lo_dom] = [0.0, srf.domain_v()[0]];
    let thr = (tol * 10.0).max((v_hi_dom - v_lo_dom).abs() * 1e-3);
    let mut saw_lo = false;
    let mut saw_hi = false;
    for b in bounds {
        let on_lo = b.pts_3d.iter().all(|&p| {
            let uv = surface_closest_param(&srf.data, p);
            distance(srf.point_at(uv[0], uv[1]), p) <= thr && (uv[1] - v_lo_dom).abs() <= thr
        });
        let on_hi = b.pts_3d.iter().all(|&p| {
            let uv = surface_closest_param(&srf.data, p);
            distance(srf.point_at(uv[0], uv[1]), p) <= thr && (uv[1] - v_hi_dom).abs() <= thr
        });
        if on_lo {
            saw_lo = true;
        } else if on_hi {
            saw_hi = true;
        } else {
            return false;
        }
    }
    saw_lo && saw_hi
}
