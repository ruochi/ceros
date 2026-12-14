//! Multi-face B-Rep solid shelling (`FaceSelector`, `pick_brep_faces`, `shell_solid`).
//!
//! Hollows closed manifold B-Rep solids (boxes, cylinders, cones, spheres, extruded prismatic
//! polylines including non-convex L-brackets/housings, and 1-kept-face vessels) to uniform wall
//! `thickness`, opening any user-selected faces (or creating an internal void shell when
//! `open_faces` is empty).

use std::collections::HashSet;

use ceros_core::construct::bilinear_surface;
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::offset::offset_surface;
use ceros_core::surface::SurfaceData;
use ceros_core::vec::{
    add, cross, dot, from_homogeneous, length, normalize, perpendicular, scale, sub,
    to_homogeneous, Vec3,
};
use serde::{Deserialize, Serialize};

use crate::brep::{
    boolean_faces, clip_branch, face_region, face_sample, is_closed_solid, orient_outward,
    outward_signs, point_in_solid, require_closed, solid_mesh, split_face, BooleanOp, Cut,
};
use crate::closest::{faces_probe, FacesProbe};
use crate::fillet_edge::{brep_edges, edge_dihedral_convex, EdgeKind};
use crate::objects::NurbsSurface;
use crate::offset_solid::{offset_face, offset_surface_solid};

/// Selector identifying one or more B-Rep faces (e.g. faces to open during [`shell_solid`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FaceSelector {
    /// Zero-based face index into `faces`.
    Index(usize),
    /// Face closest to a 3D world point.
    Point(Vec3),
    /// Case-insensitive semantic face query (`"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`).
    Semantic(String),
}

fn parse_face_badge_token(tok: &str) -> Option<usize> {
    let s = tok.trim().to_ascii_lowercase();
    if let Some(rest) = s.strip_prefix("face_").or_else(|| s.strip_prefix("face")) {
        return rest.parse::<usize>().ok();
    }
    if let Some(rest) = s.strip_prefix('f') {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            return rest.parse::<usize>().ok();
        }
    }
    // Support multi-part badge token like `P1F2`
    if let Some(rest) = s.strip_prefix('p') {
        if let Some((_, f_part)) = rest.split_once('f') {
            if !f_part.is_empty() && f_part.chars().all(|c| c.is_ascii_digit()) {
                return f_part.parse::<usize>().ok();
            }
        }
    }
    None
}

fn semantic_direction(token: &str) -> NurbsResult<Vec3> {
    match token {
        "top" | "+z" | "up" => Ok([0.0, 0.0, 1.0]),
        "bottom" | "-z" | "down" => Ok([0.0, 0.0, -1.0]),
        "right" | "+x" | "east" => Ok([1.0, 0.0, 0.0]),
        "left" | "-x" | "west" => Ok([-1.0, 0.0, 0.0]),
        "back" | "+y" | "north" => Ok([0.0, 1.0, 0.0]),
        "front" | "-y" | "south" => Ok([0.0, -1.0, 0.0]),
        other => fail_hint(
            "BAD_FACE_SELECTOR",
            format!("pick_brep_faces: unknown semantic face selector '{other}'."),
            "Supported tokens: top, bottom, front, back, left, right.",
        ),
    }
}

/// Resolve [`FaceSelector`]s to unique zero-based face indices in `faces`.
pub fn pick_brep_faces(
    faces: &[NurbsSurface],
    selectors: &[FaceSelector],
    tol: f64,
) -> NurbsResult<Vec<usize>> {
    if faces.is_empty() {
        return fail("EMPTY", "pick_brep_faces: faces slice is empty.");
    }
    if selectors.is_empty() {
        return Ok(Vec::new());
    }

    let signs = outward_signs(faces, faces);
    let mut samples: Vec<(Vec3, Vec3)> = Vec::with_capacity(faces.len());
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for (i, f) in faces.iter().enumerate() {
        let (p, n, _) = face_sample(f);
        let out_n = normalize(scale(n, signs[i]));
        samples.push((p, out_n));
        for q in f.points() {
            for k in 0..3 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
    }
    let diag = length(sub(hi, lo)).max(tol);
    let mut probe_cache: Option<FacesProbe> = None;

    let mut picked: Vec<usize> = Vec::new();
    let mut push_unique = |idx: usize| {
        if !picked.contains(&idx) {
            picked.push(idx);
        }
    };

    for sel in selectors {
        match sel {
            FaceSelector::Index(idx) => {
                if *idx >= faces.len() {
                    return fail_hint(
                        "BAD_FACE_INDEX",
                        format!(
                            "pick_brep_faces: face index {idx} is out of range (0..{}).",
                            faces.len() - 1
                        ),
                        "Check the solid's face count before indexing.",
                    );
                }
                push_unique(*idx);
            }
            FaceSelector::Point(pt) => {
                let probe = probe_cache.get_or_insert_with(|| faces_probe(faces, tol));
                let hit = probe.closest(*pt);
                let Some(fi) = hit.face else {
                    return fail("NO_MATCHING_FACES", "pick_brep_faces: could not project point onto faces.");
                };
                push_unique(fi);
            }
            FaceSelector::Semantic(raw) => {
                for part in raw.split([',', '|']) {
                    let tok = part.trim().to_ascii_lowercase();
                    if tok.is_empty() {
                        continue;
                    }
                    if let Some(badge_idx) = parse_face_badge_token(&tok) {
                        if badge_idx >= faces.len() {
                            return fail_hint(
                                "BAD_FACE_INDEX",
                                format!(
                                    "pick_brep_faces: face badge '{tok}' (index {badge_idx}) is out of range (0..{}).",
                                    faces.len() - 1
                                ),
                                "Use a face badge visible in `--style selectors` (`F0..Fn`).",
                            );
                        }
                        push_unique(badge_idx);
                        continue;
                    }
                    let dir = semantic_direction(&tok)?;
                    let aligned: Vec<(usize, f64)> = samples
                        .iter()
                        .enumerate()
                        .filter(|(_, (_, out_n))| dot(*out_n, dir) >= 0.65)
                        .map(|(i, (p, _))| (i, dot(*p, dir)))
                        .collect();

                    if !aligned.is_empty() {
                        let max_proj = aligned
                            .iter()
                            .map(|&(_, pr)| pr)
                            .fold(f64::NEG_INFINITY, f64::max);
                        let band = (diag * 0.08).max(tol * 50.0);
                        for (i, pr) in aligned {
                            if pr >= max_proj - band {
                                push_unique(i);
                            }
                        }
                    } else {
                        // Fallback for curved/slanted faces: pick face with strongest normal + position alignment.
                        let best = samples
                            .iter()
                            .enumerate()
                            .filter(|(_, (_, out_n))| dot(*out_n, dir) > 0.2)
                            .max_by(|(_, (pa, na)), (_, (pb, nb))| {
                                let sa = dot(*na, dir) + dot(*pa, dir) / diag;
                                let sb = dot(*nb, dir) + dot(*pb, dir) / diag;
                                sa.partial_cmp(&sb).unwrap_or(std::cmp::Ordering::Equal)
                            });
                        if let Some((bi, _)) = best {
                            push_unique(bi);
                        } else {
                            return fail_hint(
                                "NO_MATCHING_FACES",
                                format!("pick_brep_faces: semantic selector '{tok}' matched 0 faces."),
                                "Try another face selector such as 'top', 'bottom', 'front', 'back', 'left', or 'right'.",
                            );
                        }
                    }
                }
            }
        }
    }

    Ok(picked)
}

// ---------------------------------------------------------------- Shelling Geometry Helpers

fn is_face_planar(f: &NurbsSurface, origin: Vec3, normal: Vec3, tol: f64) -> bool {
    f.points()
        .into_iter()
        .all(|q| dot(sub(q, origin), normal).abs() <= tol * 2.0)
}

/// Extend any open linear (`degree == 1`, `2` CVs) non-pole boundary of an offset surface by `ext_dist`
/// so shifted curved side walls (such as cylinder, cone, or extruded arch walls) cleanly reach past
/// outward-shifted opening caps.
fn extend_open_linear_rulings(s: &SurfaceData, ext_dist: f64, tol: f64) -> SurfaceData {
    let mut out = s.clone();

    // Case 1: linear along `u` (`cv.len() == 2`), e.g. `revolve` of a line segment (cylinder / cone).
    if out.degree_u == 1 && out.cv.len() == 2 {
        let nv = out.cv[0].len();
        let p0s: Vec<Vec3> = (0..nv).map(|j| from_homogeneous(out.cv[0][j])).collect();
        let p1s: Vec<Vec3> = (0..nv).map(|j| from_homogeneous(out.cv[1][j])).collect();
        let pole0 = p0s.iter().all(|&p| length(sub(p, p0s[0])) <= tol * 10.0);
        let pole1 = p1s.iter().all(|&p| length(sub(p, p1s[0])) <= tol * 10.0);

        // Check whether rulings converge when moving past row 0 or row 1 so we don't invert a cone apex.
        let spread0 = p0s
            .iter()
            .map(|&p| length(sub(p, p0s[0])))
            .fold(0.0_f64, f64::max);
        let spread1 = p1s
            .iter()
            .map(|&p| length(sub(p, p1s[0])))
            .fold(0.0_f64, f64::max);

        for j in 0..nv {
            let a = p0s[j];
            let b = p1s[j];
            let d = sub(b, a);
            let seg = length(d);
            if seg <= tol {
                continue;
            }
            let dir = scale(d, 1.0 / seg);
            if !pole0 && spread0 >= spread1 - tol * 10.0 {
                let na = sub(a, scale(dir, ext_dist));
                out.cv[0][j] = to_homogeneous(na, out.cv[0][j][3]);
            }
            if !pole1 && spread1 >= spread0 - tol * 10.0 {
                let nb = add(b, scale(dir, ext_dist));
                out.cv[1][j] = to_homogeneous(nb, out.cv[1][j][3]);
            }
        }
    }

    // Case 2: linear along `v` (`cv[i].len() == 2`), e.g. `extrude_straight` of a curved profile.
    if out.degree_v == 1 && !out.cv.is_empty() && out.cv[0].len() == 2 {
        let nu = out.cv.len();
        let p0s: Vec<Vec3> = (0..nu).map(|i| from_homogeneous(out.cv[i][0])).collect();
        let p1s: Vec<Vec3> = (0..nu).map(|i| from_homogeneous(out.cv[i][1])).collect();
        let pole0 = p0s.iter().all(|&p| length(sub(p, p0s[0])) <= tol * 10.0);
        let pole1 = p1s.iter().all(|&p| length(sub(p, p1s[0])) <= tol * 10.0);

        for i in 0..nu {
            let a = p0s[i];
            let b = p1s[i];
            let d = sub(b, a);
            let seg = length(d);
            if seg <= tol {
                continue;
            }
            let dir = scale(d, 1.0 / seg);
            if !pole0 {
                let na = sub(a, scale(dir, ext_dist));
                out.cv[i][0] = to_homogeneous(na, out.cv[i][0][3]);
            }
            if !pole1 {
                let nb = add(b, scale(dir, ext_dist));
                out.cv[i][1] = to_homogeneous(nb, out.cv[i][1][3]);
            }
        }
    }

    out
}

struct ConcaveKeptEdge {
    points: Vec<Vec3>,
    ia: usize,
    ib: usize,
}

fn closest_on_polyline_with_tangent(pts: &[Vec3], q: Vec3) -> (Vec3, Vec3) {
    if pts.len() < 2 {
        return (pts.first().copied().unwrap_or(q), [0.0, 0.0, 1.0]);
    }
    let mut best_p = pts[0];
    let mut best_t = normalize(sub(pts[1], pts[0]));
    let mut best_d = f64::INFINITY;
    for w in pts.windows(2) {
        let ab = sub(w[1], w[0]);
        let l2 = dot(ab, ab);
        let f = if l2 > 0.0 {
            (dot(sub(q, w[0]), ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let foot = add(w[0], scale(ab, f));
        let d = length(sub(q, foot));
        if d < best_d {
            best_d = d;
            best_p = foot;
            if l2 > 1e-24 {
                best_t = scale(ab, 1.0 / l2.sqrt());
            }
        }
    }
    (best_p, best_t)
}

fn point_inside_face_uv(s: &NurbsSurface, uv: [f64; 2]) -> bool {
    use ceros_core::geom2d::{dist_to_region_boundary, map_region, point_in_region};
    let [u0, u1] = s.domain_u();
    let [v0, v1] = s.domain_v();
    let nz = |q: [f64; 2]| -> [f64; 2] { [(q[0] - u0) / (u1 - u0), (q[1] - v0) / (v1 - v0)] };
    let r = map_region(&face_region(s), nz);
    let q = nz(uv);
    point_in_region(q, &r) || dist_to_region_boundary(q, &r) < 1e-9
}

/// Hollow a closed solid `faces` to uniform wall `thickness`, removing the faces matched by
/// `open_faces` (or creating an internal void shell when `open_faces` is empty).
pub fn shell_solid(
    faces: &[NurbsSurface],
    open_faces: &[FaceSelector],
    thickness: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "shell_solid")?;
    if !(thickness > tol && thickness.is_finite()) {
        return fail(
            "BAD_THICKNESS",
            format!("shell_solid: thickness ({thickness}) must be finite and > tolerance ({tol})."),
        );
    }

    let mut outer = faces.to_vec();
    orient_outward(&mut outer);

    let removed_indices = if open_faces.is_empty() {
        Vec::new()
    } else {
        pick_brep_faces(&outer, open_faces, tol)?
    };
    let removed_set: HashSet<usize> = removed_indices.iter().copied().collect();
    if removed_set.len() >= outer.len() {
        return fail(
            "ALL_FACES_OPENED",
            "shell_solid: cannot open every face of the solid; at least one wall face must remain.",
        );
    }

    let kept_indices: Vec<usize> = (0..outer.len())
        .filter(|i| !removed_set.contains(i))
        .collect();

    // Direct 1-kept-face vessel shortcut (e.g. hemisphere or open cone with cap removed).
    if kept_indices.len() == 1 && !removed_set.is_empty() {
        let (solid_faces, _) =
            offset_surface_solid(&outer[kept_indices[0]], -thickness, tol, false, true)?;
        return Ok(solid_faces);
    }

    // Direct 1-face closed hollow void shortcut (e.g. hollow sphere or torus).
    if outer.len() == 1 && removed_set.is_empty() {
        let inner = offset_face(&outer[0], -thickness, tol)?;
        if !is_closed_solid(std::slice::from_ref(&inner), tol) {
            return fail_hint(
                "SHELL_FAILED",
                "shell_solid: inward offset collapsed or self-intersected.",
                "Use a smaller wall thickness.",
            );
        }
        let outer_mesh = solid_mesh(&outer, Some(tol));
        let (ip, _, _) = face_sample(&inner);
        if !point_in_solid(ip, &outer_mesh) {
            return fail_hint(
                "SHELL_FAILED",
                "shell_solid: wall thickness exceeds solid radius.",
                "Use a smaller wall thickness.",
            );
        }
        return boolean_faces(&outer, &[inner], BooleanOp::Difference, tol);
    }

    // General Multi-Face B-Rep Shelling:
    // 1. Shift kept faces inward by `-thickness` and opened faces outward by `+out_shift`,
    //    extending open rulings / planar bounds so adjacent shifted walls intersect cleanly.
    let out_shift = thickness;
    let outer_mesh = solid_mesh(&outer, Some(tol));
    let (lo, hi) = if outer_mesh.lo[0].is_finite() && outer_mesh.hi[0].is_finite() {
        (outer_mesh.lo, outer_mesh.hi)
    } else {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for f in &outer {
            for p in f.points() {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        (lo, hi)
    };
    let center = scale(add(lo, hi), 0.5);
    let diag = length(sub(hi, lo)).max(thickness * 2.0);
    let reach = diag * 0.8 + thickness * 4.0;

    let mut shifted_surfaces: Vec<NurbsSurface> = Vec::new();
    let mut planar_dedup: Vec<(Vec3, Vec3)> = Vec::new();

    struct OpenFaceCollar {
        face: NurbsSurface,
        is_planar: bool,
        origin: Vec3,
        normal: Vec3,
        probe: FacesProbe,
    }
    let mut open_collars: Vec<OpenFaceCollar> = Vec::new();

    for (i, f) in outer.iter().enumerate() {
        let (p0, raw_n, _) = face_sample(f);
        let n0 = normalize(raw_n);
        let is_open = removed_set.contains(&i);
        let shift = if is_open { out_shift } else { -thickness };
        let planar = is_face_planar(f, p0, n0, tol);

        if is_open {
            open_collars.push(OpenFaceCollar {
                face: f.clone(),
                is_planar: planar,
                origin: p0,
                normal: n0,
                probe: faces_probe(std::slice::from_ref(f), tol),
            });
        }

        if planar {
            let shifted_origin = add(p0, scale(n0, shift));
            // Deduplicate coplanar shifted planes with identical normal direction.
            let dup = planar_dedup.iter().any(|&(po, pn)| {
                dot(pn, n0) > 1.0 - 1e-6 && dot(sub(shifted_origin, po), pn).abs() <= tol * 2.0
            });
            if dup {
                continue;
            }
            planar_dedup.push((shifted_origin, n0));

            let proj_center = sub(center, scale(n0, dot(sub(center, shifted_origin), n0)));
            let ax_x = perpendicular(n0);
            let ax_y = cross(n0, ax_x); // ax_x × ax_y == +n0
            let at = |u: f64, v: f64| -> Vec3 {
                add(proj_center, add(scale(ax_x, u * reach), scale(ax_y, v * reach)))
            };
            let srf_data =
                bilinear_surface(at(-1.0, -1.0), at(1.0, -1.0), at(1.0, 1.0), at(-1.0, 1.0));
            shifted_surfaces.push(NurbsSurface::new(format!("shell-pl-{i}"), srf_data)?);
        } else {
            let raw_off = offset_surface(&f.data, shift, tol)?;
            let ext_off = extend_open_linear_rulings(&raw_off, thickness * 3.0, tol);
            shifted_surfaces.push(NurbsSurface::new(format!("shell-crv-{i}"), ext_off)?);
        }
    }

    // 2. Build cavity membership oracle `in_cavity(X)` supporting non-convex concave corners.
    let kept_faces: Vec<NurbsSurface> = kept_indices.iter().map(|&i| outer[i].clone()).collect();
    let kept_probe = faces_probe(&kept_faces, tol);

    let all_edges = brep_edges(&outer, tol);
    let unit_signs = vec![1.0; outer.len()];
    let mut concave_edges: Vec<ConcaveKeptEdge> = Vec::new();
    for e in &all_edges {
        if e.kind == EdgeKind::Mated
            && e.faces.len() == 2
            && !removed_set.contains(&e.faces[0])
            && !removed_set.contains(&e.faces[1])
            && edge_dihedral_convex(&outer, &unit_signs, &all_edges, e, tol) == Some(false)
        {
            concave_edges.push(ConcaveKeptEdge {
                points: e.points.clone(),
                ia: e.faces[0],
                ib: e.faces[1],
            });
        }
    }

    let wall_thr = thickness - tol * 2.0;
    let collar_thr = out_shift - tol * 2.0;

    // Project `x` back onto the open face when `x` sits in an outward open-face collar (`h > 0`),
    // returning `Some(clamped_x)` when `x` is inside `outer` or an open collar, or `None` outside.
    let project_in_ext_domain = |x: Vec3| -> Option<Vec3> {
        if point_in_solid(x, &outer_mesh) {
            return Some(x);
        }
        for oc in &open_collars {
            if oc.is_planar {
                let h = dot(sub(x, oc.origin), oc.normal);
                if h >= -tol * 5.0 && h <= collar_thr {
                    let foot = sub(x, scale(oc.normal, h));
                    if oc.probe.closest(foot).d <= tol * 20.0 {
                        let back = sub(foot, scale(oc.normal, tol * 20.0));
                        if point_in_solid(back, &outer_mesh) {
                            return Some(if h > 0.0 { foot } else { x });
                        }
                    }
                }
            } else {
                let hit = oc.probe.closest(x);
                let uv = hit.uv.unwrap_or([0.0, 0.0]);
                let fnrm = normalize(oc.face.normal_at(uv[0], uv[1]));
                let rel = sub(x, hit.point);
                let h = dot(rel, fnrm);
                let lateral = length(sub(rel, scale(fnrm, h)));
                if h >= -tol * 5.0 && h <= collar_thr && lateral <= tol * 20.0 {
                    let back = sub(hit.point, scale(fnrm, tol * 20.0));
                    if point_in_solid(back, &outer_mesh) {
                        return Some(if h > 0.0 {
                            sub(x, scale(fnrm, h))
                        } else {
                            x
                        });
                    }
                }
            }
        }
        None
    };

    let in_concave_mitre_wall = |x: Vec3| -> bool {
        use ceros_core::measure::surface_closest_param;
        for ce in &concave_edges {
            let (pe, te) = closest_on_polyline_with_tangent(&ce.points, x);
            let rel = sub(x, pe);
            if length(rel) > thickness * 3.0 {
                continue;
            }
            if dot(rel, te).abs() > out_shift + tol * 20.0 {
                continue;
            }
            let fa = &outer[ce.ia];
            let fb = &outer[ce.ib];
            let uva = surface_closest_param(&fa.data, pe);
            let uvb = surface_closest_param(&fb.data, pe);
            let na = normalize(fa.normal_at(uva[0], uva[1]));
            let nb = normalize(fb.normal_at(uvb[0], uvb[1]));

            let span = (tol * 20.0).max(thickness * 0.05);
            let mut into_a = normalize(cross(na, te));
            if !point_inside_face_uv(fa, surface_closest_param(&fa.data, add(pe, scale(into_a, span))))
            {
                into_a = scale(into_a, -1.0);
            }
            let mut into_b = normalize(cross(nb, te));
            if !point_inside_face_uv(fb, surface_closest_param(&fb.data, add(pe, scale(into_b, span))))
            {
                into_b = scale(into_b, -1.0);
            }

            if dot(rel, into_a) <= tol * 5.0
                && dot(rel, into_b) <= tol * 5.0
                && dot(rel, na) > -wall_thr
                && dot(rel, nb) > -wall_thr
            {
                return true;
            }
        }
        false
    };

    let in_cavity = |x: Vec3| -> bool {
        let Some(qx) = project_in_ext_domain(x) else {
            return false;
        };
        if kept_probe.closest(qx).d < wall_thr {
            return false;
        }
        if in_concave_mitre_wall(qx) {
            return false;
        }
        true
    };

    // 3. Intersect all shifted surfaces pairwise, split into cell boundary fragments, and keep
    //    exactly the fragments separating `in_cavity == true` (inside) from `in_cavity == false` (outside).
    let m = shifted_surfaces.len();
    let mut cuts: Vec<Vec<Cut>> = vec![Vec::new(); m];
    for a in 0..m {
        for b in (a + 1)..m {
            for br in ceros_core::intersect::intersect_surfaces(
                &shifted_surfaces[a].data,
                &shifted_surfaces[b].data,
                tol,
            )? {
                for piece in clip_branch(&br, &shifted_surfaces[a], &shifted_surfaces[b]) {
                    cuts[a].push(Cut {
                        uv: piece.uv_a,
                        pts: piece.pts.clone(),
                    });
                    cuts[b].push(Cut {
                        uv: piece.uv_b,
                        pts: piece.pts,
                    });
                }
            }
        }
    }

    let eps_step = (thickness * 0.15).min(tol * 25.0).max(tol * 10.0);
    let mut inner_core: Vec<NurbsSurface> = Vec::new();
    for (idx, srf) in shifted_surfaces.iter().enumerate() {
        for frag in split_face(srf, &cuts[idx], tol) {
            let (ps, raw_ns, _) = face_sample(&frag);
            let ns = normalize(raw_ns);
            let p_in = sub(ps, scale(ns, eps_step));
            let p_out = add(ps, scale(ns, eps_step));
            if in_cavity(p_in) && !in_cavity(p_out) {
                inner_core.push(frag);
            } else if in_cavity(p_out) && !in_cavity(p_in) {
                let mut flipped = frag;
                flipped.flip();
                inner_core.push(flipped);
            }
        }
    }

    if inner_core.is_empty() || !is_closed_solid(&inner_core, tol) {
        return fail_hint(
            "SHELL_FAILED",
            format!("shell_solid: inner cavity of thickness {thickness} did not form a closed solid."),
            "Try a smaller wall thickness so offset walls do not collapse or self-intersect.",
        );
    }
    orient_outward(&mut inner_core);

    let mut shelled = boolean_faces(&outer, &inner_core, BooleanOp::Difference, tol)?;
    if shelled.is_empty() || !is_closed_solid(&shelled, tol) {
        return fail_hint(
            "SHELL_FAILED",
            format!("shell_solid: boolean cavity subtraction did not produce a closed solid at thickness {thickness}."),
            "Try a smaller wall thickness.",
        );
    }
    orient_outward(&mut shelled);
    Ok(shelled)
}
