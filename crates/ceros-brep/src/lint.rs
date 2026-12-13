//! Deterministic Craftsmanship & Assembly Contact-Graph Linter (`lint_objects`).
//!
//! Audits individual [`ModelObject`]s for geometric validity (closed manifold solids vs. open shells
//! with naked edges vs. degenerate zero-area/zero-length geometry, computing exact Gaussian-quadrature
//! area and enclosed volume) and constructs a pairwise assembly contact graph (`Contact`,
//! `Intersecting`, `NearGap`, `Disjoint`) across all surface and polysurface parts.

use ceros_core::massprops::{closed_volume, surface_area};
use ceros_core::measure::curve_length;
use ceros_core::surface::SurfaceData;
use ceros_core::vec::{length, scale, sub, Vec3};
use serde::{Deserialize, Serialize};

use crate::brep::{
    face_intersections, face_samples, naked_edges, outward_signs, point_in_solid, solid_mesh,
    split_face, SolidMesh,
};
use crate::closest::{faces_probe, minimum_distance, FacesProbe, ObjectProbe};
use crate::objects::{ModelObject, NurbsSurface};

/// Per-object craftsmanship & manifold audit record.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObjectLint {
    pub id: String,
    pub name: Option<String>,
    pub kind: String,
    /// `"CURVE"` | `"CLOSED_SOLID"` | `"OPEN_SHELL"` | `"DEGENERATE"`
    pub status: String,
    pub closed: bool,
    pub naked_edges: usize,
    pub faces: usize,
    pub area: Option<f64>,
    pub volume: Option<f64>,
    pub bbox_min: Vec3,
    pub bbox_max: Vec3,
    pub issues: Vec<String>,
}

/// Pairwise spatial & assembly relationship between two surface/polysurface objects.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RelationKind {
    /// Clean assembly contact within `tol * 10` without volumetric penetration.
    Contact,
    /// Volumetric interference / penetration between closed solids (error).
    Intersecting,
    /// Small unintended clearance gap `<= max(scene_diag * 0.02, tol * 50)` (warning).
    NearGap,
    /// Separated beyond the near-gap threshold.
    Disjoint,
}

/// Pairwise relation entry in [`LintReport::relations`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PairRelation {
    pub a: String,
    pub b: String,
    pub relation: RelationKind,
    pub distance: f64,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub note: Option<String>,
}

/// Complete deterministic craftsmanship & assembly lint report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LintReport {
    pub ok: bool,
    pub error_count: usize,
    pub warning_count: usize,
    pub objects: Vec<ObjectLint>,
    pub relations: Vec<PairRelation>,
    pub summary: String,
}

struct SolidAuditEntry<'a> {
    id: String,
    faces: Vec<NurbsSurface>,
    closed: bool,
    signs: Vec<f64>,
    bbox_min: Vec3,
    bbox_max: Vec3,
    probe: Option<ObjectProbe>,
    mesh: Option<SolidMesh>,
    _marker: std::marker::PhantomData<&'a ()>,
}

impl<'a> SolidAuditEntry<'a> {
    fn ensure_probe(&mut self, tol: f64) -> &ObjectProbe {
        self.probe
            .get_or_insert_with(|| ObjectProbe::Faces(faces_probe(&self.faces, tol)))
    }

    fn faces_probe(&mut self, tol: f64) -> &FacesProbe {
        match self.ensure_probe(tol) {
            ObjectProbe::Faces(fp) => fp,
            ObjectProbe::Curve(_) => unreachable!(),
        }
    }

    fn ensure_mesh(&mut self) -> &SolidMesh {
        let faces = &self.faces;
        self.mesh.get_or_insert_with(|| solid_mesh(faces, None))
    }
}

/// Lower-bound Euclidean distance and closest witness points between two 3D AABBs.
fn aabb_distance(min_a: Vec3, max_a: Vec3, min_b: Vec3, max_b: Vec3) -> (f64, Vec3, Vec3) {
    let mut pa = [0.0; 3];
    let mut pb = [0.0; 3];
    let mut d2 = 0.0;
    for k in 0..3 {
        if max_a[k] < min_b[k] {
            pa[k] = max_a[k];
            pb[k] = min_b[k];
            let g = min_b[k] - max_a[k];
            d2 += g * g;
        } else if max_b[k] < min_a[k] {
            pa[k] = min_a[k];
            pb[k] = max_b[k];
            let g = min_a[k] - max_b[k];
            d2 += g * g;
        } else {
            let mid = 0.5 * (min_a[k].max(min_b[k]) + max_a[k].min(max_b[k]));
            pa[k] = mid;
            pb[k] = mid;
        }
    }
    (d2.sqrt(), pa, pb)
}

#[inline]
fn aabbs_strictly_overlap(min_a: Vec3, max_a: Vec3, min_b: Vec3, max_b: Vec3, min_depth: f64) -> bool {
    (0..3).all(|k| max_a[k].min(max_b[k]) - min_a[k].max(min_b[k]) > min_depth)
}

/// Exact point-to-triangle Euclidean distance squared, immune to NURBS pole Jacobian singularities.
fn point_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    use ceros_core::vec::{add, dot};
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let proj = add(a, scale(ab, v));
        let d = sub(p, proj);
        return dot(d, d);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let proj = add(a, scale(ac, w));
        let d = sub(p, proj);
        return dot(d, d);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let bc = sub(c, b);
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let proj = add(b, scale(bc, w));
        let d = sub(p, proj);
        return dot(d, d);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let proj = add(a, add(scale(ab, v), scale(ac, w)));
    let d = sub(p, proj);
    dot(d, d)
}

fn point_further_than_from_mesh(p: Vec3, m: &SolidMesh, thr: f64) -> bool {
    let thr2 = thr * thr;
    for tri in m.tri.chunks_exact(9) {
        let a = [tri[0], tri[1], tri[2]];
        let b = [tri[3], tri[4], tri[5]];
        let c = [tri[6], tri[7], tri[8]];
        if point_triangle_dist_sq(p, a, b, c) <= thr2 {
            return false;
        }
    }
    true
}

/// Test whether two closed solids `a` and `b` volumetrically penetrate one another.
/// Uses strictly interior points nudged inward along `-out_n` and verified against both boundary
/// triangle meshes so flush coplanar/tangent contacts (`penetration == 0`) never false-trigger.
fn detect_volumetric_penetration(
    a_faces: &[NurbsSurface],
    a_signs: &[f64],
    a_probe: &FacesProbe,
    a_mesh: &SolidMesh,
    b_faces: &[NurbsSurface],
    b_signs: &[f64],
    b_probe: &FacesProbe,
    b_mesh: &SolidMesh,
    tol: f64,
) -> Option<(Vec3, Vec3, bool)> {
    let strict_inside = tol * 5.0;
    let steps = [tol * 15.0, tol * 45.0];

    let strictly_in_both = |q: Vec3| -> bool {
        point_in_solid(q, a_mesh)
            && point_in_solid(q, b_mesh)
            && point_further_than_from_mesh(q, a_mesh, strict_inside)
            && point_further_than_from_mesh(q, b_mesh, strict_inside)
    };

    // 1. Inward-nudged interior points from A's face samples strictly inside both A and B.
    for (fi, fa) in a_faces.iter().enumerate() {
        let sign = a_signs.get(fi).copied().unwrap_or(1.0);
        for (p, n) in face_samples(fa, 9) {
            let out_n = scale(n, sign);
            for &step in &steps {
                let p_in = sub(p, scale(out_n, step));
                if strictly_in_both(p_in) {
                    return Some((p, b_probe.closest(p).point, false));
                }
            }
        }
    }

    // 2. Inward-nudged interior points from B's face samples strictly inside both B and A.
    for (fj, fb) in b_faces.iter().enumerate() {
        let sign = b_signs.get(fj).copied().unwrap_or(1.0);
        for (p, n) in face_samples(fb, 9) {
            let out_n = scale(n, sign);
            for &step in &steps {
                let p_in = sub(p, scale(out_n, step));
                if strictly_in_both(p_in) {
                    return Some((a_probe.closest(p).point, p, false));
                }
            }
        }
    }

    // 3. SSI crossing check: split faces along intersection curves and test inward-nudged interior points
    //    of each fragment (catches crossing bars / narrow through-penetrations).
    if let Ok(fi) = face_intersections(a_faces, b_faces, tol) {
        if !fi.curves.is_empty() {
            let cross_pt = fi.curves[0][0];
            for (i, cuts) in fi.cuts_a.iter().enumerate() {
                if cuts.is_empty() {
                    continue;
                }
                let sign = a_signs.get(i).copied().unwrap_or(1.0);
                for frag in split_face(&a_faces[i], cuts, tol) {
                    for (p, n) in face_samples(&frag, 5) {
                        let out_n = scale(n, sign);
                        for &step in &steps {
                            if strictly_in_both(sub(p, scale(out_n, step))) {
                                return Some((cross_pt, cross_pt, true));
                            }
                        }
                    }
                }
            }
            for (j, cuts) in fi.cuts_b.iter().enumerate() {
                if cuts.is_empty() {
                    continue;
                }
                let sign = b_signs.get(j).copied().unwrap_or(1.0);
                for frag in split_face(&b_faces[j], cuts, tol) {
                    for (p, n) in face_samples(&frag, 5) {
                        let out_n = scale(n, sign);
                        for &step in &steps {
                            if strictly_in_both(sub(p, scale(out_n, step))) {
                                return Some((cross_pt, cross_pt, true));
                            }
                        }
                    }
                }
            }
        }
    }

    None
}

/// Run deterministic craftsmanship & assembly contact-graph linting over `objects`.
pub fn lint_objects(objects: &[ModelObject], tol: f64) -> LintReport {
    let tol = if tol.is_finite() && tol > 0.0 {
        tol
    } else {
        1e-3
    };

    let mut error_count = 0usize;
    let mut warning_count = 0usize;
    let mut object_lints = Vec::with_capacity(objects.len());
    let mut solid_entries: Vec<SolidAuditEntry<'_>> = Vec::new();

    let mut scene_min = [f64::INFINITY; 3];
    let mut scene_max = [f64::NEG_INFINITY; 3];

    for obj in objects {
        let id = obj.id().to_string();
        let name = obj.attributes().name.clone();
        let label = obj.attributes().name.as_deref().unwrap_or(&id);
        let kind = obj.kind().to_string();
        let (_, bbox_min, bbox_max) = obj.bounding_box(tol);

        for k in 0..3 {
            if bbox_min[k].is_finite() && bbox_max[k].is_finite() {
                scene_min[k] = scene_min[k].min(bbox_min[k]);
                scene_max[k] = scene_max[k].max(bbox_max[k]);
            }
        }

        match obj {
            ModelObject::Curve(c) => {
                let mut issues = Vec::new();
                let len = curve_length(&c.data);
                let closed = c.is_closed();
                let status = if !len.is_finite() || len <= tol {
                    error_count += 1;
                    issues.push(format!(
                        "ERROR: Curve '{label}' is degenerate with length {len:.3e} <= tolerance {tol:.3e}."
                    ));
                    "DEGENERATE".to_string()
                } else {
                    "CURVE".to_string()
                };
                object_lints.push(ObjectLint {
                    id,
                    name,
                    kind,
                    status,
                    closed,
                    naked_edges: 0,
                    faces: 0,
                    area: None,
                    volume: None,
                    bbox_min,
                    bbox_max,
                    issues,
                });
            }
            ModelObject::Surface(s) => {
                let faces_slice = std::slice::from_ref(s);
                let (lint, signs, is_valid_solid) =
                    audit_face_object(&id, name, kind, label, faces_slice, false, bbox_min, bbox_max, tol, &mut error_count, &mut warning_count);
                let closed = lint.closed && is_valid_solid;
                object_lints.push(lint);
                solid_entries.push(SolidAuditEntry {
                    id,
                    faces: faces_slice.to_vec(),
                    closed,
                    signs,
                    bbox_min,
                    bbox_max,
                    probe: None,
                    mesh: None,
                    _marker: std::marker::PhantomData,
                });
            }
            ModelObject::PolySurface(p) => {
                let is_multi_polysurface = p.surfaces.len() > 1;
                let (lint, signs, is_valid_solid) = audit_face_object(
                    &id,
                    name,
                    kind,
                    label,
                    &p.surfaces,
                    is_multi_polysurface,
                    bbox_min,
                    bbox_max,
                    tol,
                    &mut error_count,
                    &mut warning_count,
                );
                let closed = lint.closed && is_valid_solid;
                object_lints.push(lint);
                if !p.surfaces.is_empty() {
                    solid_entries.push(SolidAuditEntry {
                        id,
                        faces: p.surfaces.clone(),
                        closed,
                        signs,
                        bbox_min,
                        bbox_max,
                        probe: None,
                        mesh: None,
                        _marker: std::marker::PhantomData,
                    });
                }
            }
        }
    }

    let scene_diag = if scene_min[0].is_finite() && scene_max[0].is_finite() {
        length(sub(scene_max, scene_min))
    } else {
        0.0
    };
    let near_gap_threshold = (scene_diag * 0.02).max(tol * 50.0);
    let exact_all_disjoint = solid_entries.len() <= 25;

    if exact_all_disjoint {
        for entry in &mut solid_entries {
            entry.ensure_probe(tol);
        }
    }

    let mut relations = Vec::new();
    let n_solids = solid_entries.len();

    for i in 0..n_solids {
        for j in (i + 1)..n_solids {
            let (left, right) = solid_entries.split_at_mut(j);
            let a = &mut left[i];
            let b = &mut right[0];

            let (bbox_gap, bbox_pa, bbox_pb) =
                aabb_distance(a.bbox_min, a.bbox_max, b.bbox_min, b.bbox_max);

            if bbox_gap > near_gap_threshold {
                let (distance, point_a, point_b) = if exact_all_disjoint {
                    let pa = a.ensure_probe(tol);
                    let pb = b.ensure_probe(tol);
                    let (d, ha, hb) = minimum_distance(pa, pb);
                    (d, ha.point, hb.point)
                } else {
                    (bbox_gap, bbox_pa, bbox_pb)
                };
                relations.push(PairRelation {
                    a: a.id.clone(),
                    b: b.id.clone(),
                    relation: RelationKind::Disjoint,
                    distance,
                    point_a,
                    point_b,
                    note: None,
                });
                continue;
            }

            // Ensure probes are built for nearby / overlapping pairs.
            a.ensure_probe(tol);
            b.ensure_probe(tol);

            let bboxes_overlap =
                aabbs_strictly_overlap(a.bbox_min, a.bbox_max, b.bbox_min, b.bbox_max, tol * 2.0);

            if a.closed && b.closed && bboxes_overlap {
                a.ensure_mesh();
                b.ensure_mesh();
                let pen = {
                    let a_fp = match a.probe.as_ref().unwrap() {
                        ObjectProbe::Faces(fp) => fp,
                        ObjectProbe::Curve(_) => unreachable!(),
                    };
                    let b_fp = match b.probe.as_ref().unwrap() {
                        ObjectProbe::Faces(fp) => fp,
                        ObjectProbe::Curve(_) => unreachable!(),
                    };
                    detect_volumetric_penetration(
                        &a.faces,
                        &a.signs,
                        a_fp,
                        a.mesh.as_ref().unwrap(),
                        &b.faces,
                        &b.signs,
                        b_fp,
                        b.mesh.as_ref().unwrap(),
                        tol,
                    )
                };

                if let Some((wa, wb, crossed)) = pen {
                    let (mut d, ha, hb) =
                        minimum_distance(a.probe.as_ref().unwrap(), b.probe.as_ref().unwrap());
                    let (pa, pb) = if crossed && d > tol {
                        d = 0.0;
                        (wa, wb)
                    } else {
                        (ha.point, hb.point)
                    };
                    error_count += 1;
                    relations.push(PairRelation {
                        a: a.id.clone(),
                        b: b.id.clone(),
                        relation: RelationKind::Intersecting,
                        distance: d,
                        point_a: pa,
                        point_b: pb,
                        note: Some(format!(
                            "ERROR: Closed solids '{}' and '{}' volumetrically penetrate each other.",
                            a.id, b.id
                        )),
                    });
                    continue;
                }
            }

            let (d, ha, hb) =
                minimum_distance(a.probe.as_ref().unwrap(), b.probe.as_ref().unwrap());

            if d <= tol * 10.0 {
                relations.push(PairRelation {
                    a: a.id.clone(),
                    b: b.id.clone(),
                    relation: RelationKind::Contact,
                    distance: d,
                    point_a: ha.point,
                    point_b: hb.point,
                    note: Some("Clean assembly contact within tolerance.".to_string()),
                });
            } else if d <= near_gap_threshold {
                warning_count += 1;
                relations.push(PairRelation {
                    a: a.id.clone(),
                    b: b.id.clone(),
                    relation: RelationKind::NearGap,
                    distance: d,
                    point_a: ha.point,
                    point_b: hb.point,
                    note: Some(format!(
                        "WARNING: Small clearance gap ({d:.4}) between '{}' and '{}' (threshold {near_gap_threshold:.4}); check for floating part.",
                        a.id, b.id
                    )),
                });
            } else {
                relations.push(PairRelation {
                    a: a.id.clone(),
                    b: b.id.clone(),
                    relation: RelationKind::Disjoint,
                    distance: d,
                    point_a: ha.point,
                    point_b: hb.point,
                    note: None,
                });
            }

            // Touch faces_probe helper so method is exercised without dead_code warning.
            let _ = (a.faces_probe(tol), b.faces_probe(tol));
        }
    }

    let ok = error_count == 0;
    let n_closed = object_lints
        .iter()
        .filter(|o| o.status == "CLOSED_SOLID")
        .count();
    let n_open = object_lints
        .iter()
        .filter(|o| o.status == "OPEN_SHELL")
        .count();
    let n_curves = object_lints.iter().filter(|o| o.status == "CURVE").count();
    let n_degen = object_lints
        .iter()
        .filter(|o| o.status == "DEGENERATE")
        .count();

    let n_contact = relations
        .iter()
        .filter(|r| r.relation == RelationKind::Contact)
        .count();
    let n_intersect = relations
        .iter()
        .filter(|r| r.relation == RelationKind::Intersecting)
        .count();
    let n_neargap = relations
        .iter()
        .filter(|r| r.relation == RelationKind::NearGap)
        .count();
    let n_disjoint = relations
        .iter()
        .filter(|r| r.relation == RelationKind::Disjoint)
        .count();

    let verdict = if ok { "PASS" } else { "FAIL" };
    let summary = format!(
        "{verdict}: {} object(s) ({n_closed} closed solid, {n_open} open shell, {n_curves} curve, {n_degen} degenerate); \
         {} pair(s) ({n_contact} contact, {n_intersect} intersecting, {n_neargap} near-gap, {n_disjoint} disjoint); \
         {error_count} error(s), {warning_count} warning(s).",
        object_lints.len(),
        relations.len()
    );

    LintReport {
        ok,
        error_count,
        warning_count,
        objects: object_lints,
        relations,
        summary,
    }
}

#[allow(clippy::too_many_arguments)]
fn audit_face_object(
    id: &str,
    name: Option<String>,
    kind: String,
    label: &str,
    faces: &[NurbsSurface],
    warn_on_open_shell: bool,
    bbox_min: Vec3,
    bbox_max: Vec3,
    tol: f64,
    error_count: &mut usize,
    warning_count: &mut usize,
) -> (ObjectLint, Vec<f64>, bool) {
    let mut issues = Vec::new();
    let area_eps = tol * tol;

    if faces.is_empty() {
        *error_count += 1;
        issues.push(format!("ERROR: Object '{label}' contains 0 faces."));
        return (
            ObjectLint {
                id: id.to_string(),
                name,
                kind,
                status: "DEGENERATE".to_string(),
                closed: false,
                naked_edges: 0,
                faces: 0,
                area: Some(0.0),
                volume: None,
                bbox_min,
                bbox_max,
                issues,
            },
            Vec::new(),
            false,
        );
    }

    let mut total_area = 0.0;
    let mut degen_face_indices = Vec::new();
    for (fi, f) in faces.iter().enumerate() {
        let a = surface_area(&f.data, f.trim.as_ref()).value;
        if !a.is_finite() || a <= area_eps {
            degen_face_indices.push(fi);
        } else {
            total_area += a;
        }
    }

    let naked = naked_edges(faces, tol);
    let naked_count = naked.len();
    let is_closed = naked_count == 0;

    if !degen_face_indices.is_empty() || total_area <= area_eps {
        *error_count += 1;
        issues.push(format!(
            "ERROR: Object '{label}' has {} degenerate zero-area face(s) (total area {total_area:.3e}).",
            degen_face_indices.len().max(1)
        ));
        return (
            ObjectLint {
                id: id.to_string(),
                name,
                kind,
                status: "DEGENERATE".to_string(),
                closed: false,
                naked_edges: naked_count,
                faces: faces.len(),
                area: Some(total_area),
                volume: None,
                bbox_min,
                bbox_max,
                issues,
            },
            Vec::new(),
            false,
        );
    }

    if is_closed {
        let signs = outward_signs(faces, faces);
        let signed: Vec<(&SurfaceData, Option<&ceros_core::Region>, f64)> = faces
            .iter()
            .zip(signs.iter())
            .map(|(f, &sg)| (&f.data, f.trim.as_ref(), sg))
            .collect();
        let vol = closed_volume(&signed).value;
        if !vol.is_finite() || vol <= area_eps * tol {
            *error_count += 1;
            issues.push(format!(
                "ERROR: Closed shell '{label}' encloses near-zero volume ({vol:.3e})."
            ));
            return (
                ObjectLint {
                    id: id.to_string(),
                    name,
                    kind,
                    status: "DEGENERATE".to_string(),
                    closed: true,
                    naked_edges: 0,
                    faces: faces.len(),
                    area: Some(total_area),
                    volume: Some(vol),
                    bbox_min,
                    bbox_max,
                    issues,
                },
                signs,
                false,
            );
        }

        (
            ObjectLint {
                id: id.to_string(),
                name,
                kind,
                status: "CLOSED_SOLID".to_string(),
                closed: true,
                naked_edges: 0,
                faces: faces.len(),
                area: Some(total_area),
                volume: Some(vol),
                bbox_min,
                bbox_max,
                issues,
            },
            signs,
            true,
        )
    } else {
        if warn_on_open_shell {
            *warning_count += 1;
            issues.push(format!(
                "WARNING: PolySurface '{label}' is an open shell with {naked_count} naked edge chain(s)."
            ));
        }
        (
            ObjectLint {
                id: id.to_string(),
                name,
                kind,
                status: "OPEN_SHELL".to_string(),
                closed: false,
                naked_edges: naked_count,
                faces: faces.len(),
                area: Some(total_area),
                volume: None,
                bbox_min,
                bbox_max,
                issues,
            },
            vec![1.0; faces.len()],
            false,
        )
    }
}
