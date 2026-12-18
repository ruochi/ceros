//! Deterministic Craftsmanship & Assembly Contact-Graph Linter (`lint_objects`).
//!
//! Audits individual [`ModelObject`]s for geometric validity (closed manifold solids vs. open shells
//! with naked edges vs. degenerate zero-area/zero-length geometry, computing exact Gaussian-quadrature
//! area and enclosed volume) and constructs a pairwise assembly contact graph (`Contact`,
//! `Intersecting`, `NearGap`, `Disjoint`) across all surface and polysurface parts.

use ceros_core::massprops::{closed_volume, surface_area};
use ceros_core::measure::curve_length;
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::surface::SurfaceData;
use ceros_core::tessellate::tessellate_surface;
use ceros_core::vec::{add, cross, dot, length, normalize, scale, sub, Vec3};
use serde::{Deserialize, Serialize};

use crate::brep::{
    face_intersections, face_samples, fit_plane, is_closed_solid, naked_edges, outward_signs,
    point_in_solid, solid_mesh, split_face, SolidMesh,
};
use crate::closest::{faces_probe, minimum_distance, FacesProbe, ObjectProbe};
use crate::objects::{ModelObject, NurbsSurface};
use crate::render::RenderItem;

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
    /// Estimated minimum opposing-wall thickness in mm for closed solids (DFM manufacturability check).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall: Option<f64>,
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

#[inline]
fn point_further_than_from_mesh(p: Vec3, m: &SolidMesh, thr: f64) -> bool {
    !m.bvh.within_distance(&m.tri, p, thr)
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
                    min_wall: None,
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
                min_wall: None,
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
                min_wall: None,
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
                    min_wall: None,
                    bbox_min,
                    bbox_max,
                    issues,
                },
                signs,
                false,
            );
        }

        let sm_for_wall = solid_mesh(faces, Some(tol));
        let min_wall =
            estimate_min_wall_thickness(faces, &signs, &sm_for_wall, bbox_min, bbox_max, tol);
        if let Some(mw) = min_wall {
            if mw < 0.60 {
                *warning_count += 1;
                issues.push(format!(
                    "WARNING: DFM thin wall ({mw:.2} mm < 0.60 mm) detected on '{label}' — fragile for CNC / FDM 3D printing."
                ));
            }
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
                min_wall,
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
                min_wall: None,
                bbox_min,
                bbox_max,
                issues,
            },
            vec![1.0; faces.len()],
            false,
        )
    }
}

/// Estimate minimum opposing-wall thickness across a closed solid via inward normal raycasts.
fn estimate_min_wall_thickness(
    faces: &[NurbsSurface],
    signs: &[f64],
    sm: &SolidMesh,
    bbox_min: Vec3,
    bbox_max: Vec3,
    tol: f64,
) -> Option<f64> {
    let diag = length(sub(bbox_max, bbox_min));
    if !diag.is_finite() || diag <= tol * 10.0 {
        return None;
    }

    let opts = TessellateOptions {
        tolerance: Some((diag * 0.001).max(tol * 2.0)),
        max_divisions: Some(32),
    };
    let mut tris: Vec<(Vec3, Vec3, Vec3, Vec3, usize)> = Vec::new();
    let mut face_areas: Vec<f64> = Vec::with_capacity(faces.len());

    for (fi, f) in faces.iter().enumerate() {
        let sign = signs.get(fi).copied().unwrap_or(1.0);
        let m = tessellate_surface(&f.data, f.trim.as_ref(), opts);
        let mut fa = 0.0;
        for tri in m.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize * 3, tri[1] as usize * 3, tri[2] as usize * 3);
            let a = [m.positions[i0] as f64, m.positions[i0 + 1] as f64, m.positions[i0 + 2] as f64];
            let b = [m.positions[i1] as f64, m.positions[i1 + 1] as f64, m.positions[i1 + 2] as f64];
            let c = [m.positions[i2] as f64, m.positions[i2 + 1] as f64, m.positions[i2 + 2] as f64];
            let cr = cross(sub(b, a), sub(c, a));
            let len_cr = length(cr);
            if len_cr <= 1e-12 {
                continue;
            }
            fa += 0.5 * len_cr;
            let n_tri = scale(cr, 1.0 / len_cr);
            let n0 = [
                m.normals.get(i0).copied().unwrap_or(0.0) as f64,
                m.normals.get(i0 + 1).copied().unwrap_or(0.0) as f64,
                m.normals.get(i0 + 2).copied().unwrap_or(0.0) as f64,
            ];
            let out_n = if length(n0) > 0.5 {
                normalize(scale(n0, sign))
            } else {
                scale(n_tri, sign)
            };
            tris.push((a, b, c, out_n, fi));
        }
        face_areas.push(fa);
    }

    if tris.is_empty() {
        return None;
    }

    let min_significant_area = (diag * 0.03).powi(2);
    let ray_eps = (tol * 25.0).max(2e-4);
    let mut min_wall = f64::INFINITY;
    let stride = (faces.len() / 32).max(1);

    for (fi, f) in faces.iter().enumerate().step_by(stride) {
        if face_areas[fi] < min_significant_area {
            continue;
        }
        let sign = signs.get(fi).copied().unwrap_or(1.0);
        let (p, raw_n, _) = crate::brep::face_sample(f);
        let out_n = normalize(scale(raw_n, sign));
        if length(out_n) < 0.5 {
            continue;
        }
        let dir = scale(out_n, -1.0);
        let orig = add(p, scale(dir, ray_eps));
        let mut nearest_t = f64::INFINITY;
        let mut nearest_out_n = [0.0; 3];
        let mut nearest_fi = fi;

        for &(a, b, c, t_out_n, tri_fi) in &tris {
            if tri_fi == fi {
                continue;
            }
            if let Some(t) = ray_triangle_hit(orig, dir, a, b, c) {
                if t > ray_eps && t < nearest_t {
                    nearest_t = t;
                    nearest_out_n = t_out_n;
                    nearest_fi = tri_fi;
                }
            }
        }

        if nearest_t.is_finite()
            && face_areas[nearest_fi] >= min_significant_area * 0.25
            && dot(out_n, nearest_out_n) < -0.75
        {
            let mid = add(orig, scale(dir, 0.5 * nearest_t));
            if point_in_solid(mid, sm) {
                min_wall = min_wall.min(nearest_t + ray_eps);
            }
        }
    }

    if min_wall.is_finite() {
        Some((min_wall * 1000.0).round() / 1000.0)
    } else {
        None
    }
}

#[inline]
fn ray_triangle_hit(orig: Vec3, dir: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f64> {
    let e1 = sub(b, a);
    let e2 = sub(c, a);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(orig, a);
    let u = dot(tvec, pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = dot(e2, qvec) * inv_det;
    if t > 0.0 {
        Some(t)
    } else {
        None
    }
}

// ============================================================================
// 3D-Printing (FDM) Printability DFM Lint & Auto-Orientation Solver
// ============================================================================

/// Per-part FDM printability audit metrics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartDfmReport {
    pub id: String,
    pub name: String,
    pub total_area_mm2: f64,
    pub bed_contact_area_mm2: f64,
    pub overhang_area_mm2: f64,
    pub overhang_ratio: f64,
    pub max_overhang_deg: f64,
    pub center_of_mass: Vec3,
    pub com_stable: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall_mm: Option<f64>,
    pub warnings: Vec<String>,
}

/// Complete scene/assembly FDM 3D-printing DFM report (`check_printability_fdm`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DfmReport {
    pub pass: bool,
    pub process: String,
    pub nozzle_mm: f64,
    pub overhang_threshold_deg: f64,
    pub global_min_z: f64,
    pub total_area_mm2: f64,
    pub total_bed_contact_mm2: f64,
    pub total_overhang_area_mm2: f64,
    pub total_overhang_ratio: f64,
    pub max_overhang_deg: f64,
    pub com_stable: bool,
    pub parts: Vec<PartDfmReport>,
    pub warnings: Vec<String>,
}

/// Result of [`orient_object_for_print`] (`rs.OrientForPrint`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OrientPrintResult {
    pub rotation_deg: f64,
    pub rotation_axis: Vec3,
    pub bed_contact_mm2: f64,
    pub overhang_ratio: f64,
}

#[inline]
fn round3(v: f64) -> f64 {
    if v.is_finite() {
        (v * 1000.0).round() / 1000.0
    } else {
        0.0
    }
}

#[inline]
fn round4(v: f64) -> f64 {
    if v.is_finite() {
        (v * 10000.0).round() / 10000.0
    } else {
        0.0
    }
}

/// 2D cross product `(b - a) x (c - a)` for convex hull & point-in-hull stability check.
#[inline]
fn cross_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn convex_hull_2d(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut sorted = pts.to_vec();
    sorted.sort_by(|a, b| {
        a[0].partial_cmp(&b[0])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal))
    });
    sorted.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6);
    if sorted.len() <= 2 {
        return sorted;
    }

    let mut lower: Vec<[f64; 2]> = Vec::new();
    for &p in &sorted {
        while lower.len() >= 2 && cross_2d(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<[f64; 2]> = Vec::new();
    for &p in sorted.iter().rev() {
        while upper.len() >= 2 && cross_2d(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Check if 2D point `p` lies inside (or within `margin` mm of) a CCW convex polygon `hull`.
fn point_in_convex_hull_2d(p: [f64; 2], hull: &[[f64; 2]], margin: f64) -> bool {
    if hull.is_empty() {
        return false;
    }
    if hull.len() == 1 {
        let dx = p[0] - hull[0][0];
        let dy = p[1] - hull[0][1];
        return (dx * dx + dy * dy).sqrt() <= margin;
    }
    if hull.len() == 2 {
        let a = hull[0];
        let b = hull[1];
        let ab = [b[0] - a[0], b[1] - a[1]];
        let len2 = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if len2 > 1e-12 {
            (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let proj = [a[0] + ab[0] * t, a[1] + ab[1] * t];
        let dx = p[0] - proj[0];
        let dy = p[1] - proj[1];
        return (dx * dx + dy * dy).sqrt() <= margin;
    }
    for i in 0..hull.len() {
        let a = hull[i];
        let b = hull[(i + 1) % hull.len()];
        let edge_len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt().max(1e-9);
        let signed_dist = cross_2d(a, b, p) / edge_len;
        if signed_dist < -margin {
            return false;
        }
    }
    true
}

/// Analyze `items` for FDM 3D-printing manufacturability (`bed_contact`, COM stability, unsupported overhangs, wall thickness).
pub fn check_printability_fdm(
    items: &[RenderItem],
    nozzle_mm: f64,
    overhang_deg: f64,
) -> DfmReport {
    check_printability_fdm_with_lint(items, nozzle_mm, overhang_deg, None)
}

/// Analyze `items` for FDM 3D-printing manufacturability, incorporating `min_wall` from `lint` when available.
pub fn check_printability_fdm_with_lint(
    items: &[RenderItem],
    nozzle_mm: f64,
    overhang_deg: f64,
    lint: Option<&LintReport>,
) -> DfmReport {
    let nozzle = if nozzle_mm.is_finite() && nozzle_mm > 0.05 {
        nozzle_mm
    } else {
        0.4
    };
    let ov_deg = if overhang_deg.is_finite() && overhang_deg > 1.0 {
        overhang_deg.clamp(5.0, 89.0)
    } else {
        45.0
    };
    // Small 0.005 cosine cushion (~0.4°) so exact 45.0° self-supporting chamfers/teardrops pass cleanly.
    let nz_thresh = -(ov_deg.to_radians().cos()) - 0.005;
    let min_wall_limit = 2.0 * nozzle;

    let mut global_min_z = f64::INFINITY;
    for item in items {
        if let Some(mesh) = &item.mesh {
            for c in mesh.positions.chunks_exact(3) {
                let z = c[2] as f64;
                if z.is_finite() {
                    global_min_z = global_min_z.min(z);
                }
            }
        }
    }
    if !global_min_z.is_finite() {
        return DfmReport {
            pass: true,
            process: "fdm".to_string(),
            nozzle_mm: nozzle,
            overhang_threshold_deg: ov_deg,
            global_min_z: 0.0,
            total_area_mm2: 0.0,
            total_bed_contact_mm2: 0.0,
            total_overhang_area_mm2: 0.0,
            total_overhang_ratio: 0.0,
            max_overhang_deg: 0.0,
            com_stable: true,
            parts: Vec::new(),
            warnings: Vec::new(),
        };
    }

    let bed_z_band = global_min_z + 0.08;
    let ov_z_floor = global_min_z + 0.25;

    let mut parts_out = Vec::new();
    let mut warnings = Vec::new();
    let mut total_area = 0.0_f64;
    let mut total_bed_contact = 0.0_f64;
    let mut total_overhang = 0.0_f64;
    let mut scene_max_ov_deg = 0.0_f64;
    let mut global_bed_pts: Vec<[f64; 2]> = Vec::new();
    let mut global_vol_sum = 0.0_f64;
    let mut global_com_weighted = [0.0_f64; 3];
    let mut global_area_com_weighted = [0.0_f64; 3];
    let mut thin_wall_fail = false;

    for (idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }
        let part_name = if item.name.trim().is_empty() {
            format!("part_{idx}")
        } else {
            item.name.trim().to_string()
        };
        let part_id = if item.id.is_empty() {
            part_name.clone()
        } else {
            item.id.clone()
        };

        let mut p_area = 0.0_f64;
        let mut p_bed = 0.0_f64;
        let mut p_ov = 0.0_f64;
        let mut p_max_ov_deg = 0.0_f64;
        let mut p_min_z = f64::INFINITY;
        let mut p_bed_pts: Vec<[f64; 2]> = Vec::new();
        let mut p_vol = 0.0_f64;
        let mut p_vol_com = [0.0_f64; 3];
        let mut p_area_com = [0.0_f64; 3];

        let has_vnorms = mesh.normals.len() == mesh.positions.len();

        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let a = [
                mesh.positions[i0 * 3] as f64,
                mesh.positions[i0 * 3 + 1] as f64,
                mesh.positions[i0 * 3 + 2] as f64,
            ];
            let mut b = [
                mesh.positions[i1 * 3] as f64,
                mesh.positions[i1 * 3 + 1] as f64,
                mesh.positions[i1 * 3 + 2] as f64,
            ];
            let mut c = [
                mesh.positions[i2 * 3] as f64,
                mesh.positions[i2 * 3 + 1] as f64,
                mesh.positions[i2 * 3 + 2] as f64,
            ];
            p_min_z = p_min_z.min(a[2]).min(b[2]).min(c[2]);

            let cr = cross(sub(b, a), sub(c, a));
            let len_cr = length(cr);
            if !(len_cr > 1e-12 && len_cr.is_finite()) {
                continue;
            }
            let tri_area = 0.5 * len_cr;
            let mut out_n = scale(cr, 1.0 / len_cr);

            if has_vnorms {
                let vn = [
                    (mesh.normals[i0 * 3] + mesh.normals[i1 * 3] + mesh.normals[i2 * 3]) as f64,
                    (mesh.normals[i0 * 3 + 1] + mesh.normals[i1 * 3 + 1] + mesh.normals[i2 * 3 + 1]) as f64,
                    (mesh.normals[i0 * 3 + 2] + mesh.normals[i1 * 3 + 2] + mesh.normals[i2 * 3 + 2]) as f64,
                ];
                if dot(out_n, vn) < 0.0 {
                    out_n = scale(out_n, -1.0);
                    std::mem::swap(&mut b, &mut c);
                }
            }

            p_area += tri_area;
            let tri_cent = [
                (a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0,
            ];
            p_area_com = add(p_area_com, scale(tri_cent, tri_area));

            let tet_vol = dot(a, cross(b, c)) / 6.0;
            p_vol += tet_vol;
            let tet_cent = [
                0.25 * (a[0] + b[0] + c[0]),
                0.25 * (a[1] + b[1] + c[1]),
                0.25 * (a[2] + b[2] + c[2]),
            ];
            p_vol_com = add(p_vol_com, scale(tet_cent, tet_vol));

            if a[2] <= bed_z_band && b[2] <= bed_z_band && c[2] <= bed_z_band && out_n[2] < -0.85 {
                p_bed += tri_area;
                p_bed_pts.push([a[0], a[1]]);
                p_bed_pts.push([b[0], b[1]]);
                p_bed_pts.push([c[0], c[1]]);
            } else if a[2].max(b[2]).max(c[2]) > ov_z_floor && out_n[2] < -1e-4 {
                let deg = (-out_n[2]).clamp(0.0, 1.0).asin().to_degrees();
                p_max_ov_deg = p_max_ov_deg.max(deg);
                if out_n[2] < nz_thresh {
                    p_ov += tri_area;
                }
            }
        }

        let com = if p_vol.abs() > 1e-6 {
            scale(p_vol_com, 1.0 / p_vol)
        } else if p_area > 1e-9 {
            scale(p_area_com, 1.0 / p_area)
        } else {
            [0.0; 3]
        };

        global_vol_sum += p_vol.abs();
        global_com_weighted = add(global_com_weighted, scale(com, p_vol.abs()));
        global_area_com_weighted = add(global_area_com_weighted, p_area_com);
        global_bed_pts.extend_from_slice(&p_bed_pts);

        let p_hull = convex_hull_2d(&p_bed_pts);
        let is_elevated_in_assembly = items.len() > 1 && p_min_z > global_min_z + 0.25;
        let p_stable = if is_elevated_in_assembly {
            true
        } else {
            p_bed > 0.5 && point_in_convex_hull_2d([com[0], com[1]], &p_hull, 1.0)
        };

        let ov_ratio = if p_area > 1e-9 { p_ov / p_area } else { 0.0 };
        let min_wall_mm = lint
            .and_then(|rep| rep.objects.iter().find(|o| o.id == part_id))
            .and_then(|o| o.min_wall);

        let mut p_warns = Vec::new();
        if !is_elevated_in_assembly && p_bed < 1.0 {
            let msg = format!(
                "Low build-plate contact area ({p_bed:.2} mm²) on '{part_name}' — risk of bed detachment (consider rs.OrientForPrint or brim)."
            );
            p_warns.push(msg.clone());
            warnings.push(msg);
        } else if !p_stable {
            let msg = format!(
                "Center of mass XY [{:.1}, {:.1}] of '{part_name}' projects outside its build-plate footprint — tipping risk.",
                com[0], com[1]
            );
            p_warns.push(msg.clone());
            warnings.push(msg);
        }
        if ov_ratio > 0.05 {
            let msg = format!(
                "Unsupported overhang on '{part_name}': {:.1}% of surface ({p_ov:.1} mm²) exceeds {ov_deg:.0}° (max {p_max_ov_deg:.1}°).",
                ov_ratio * 100.0
            );
            p_warns.push(msg.clone());
            warnings.push(msg);
        }
        if let Some(mw) = min_wall_mm {
            if mw < min_wall_limit {
                thin_wall_fail = true;
                let msg = format!(
                    "Thin wall ({mw:.2} mm < {min_wall_limit:.2} mm = 2×nozzle) on '{part_name}' — under-extrusion / fragile perimeter risk."
                );
                p_warns.push(msg.clone());
                warnings.push(msg);
            }
        }

        total_area += p_area;
        total_bed_contact += p_bed;
        total_overhang += p_ov;
        scene_max_ov_deg = scene_max_ov_deg.max(p_max_ov_deg);

        parts_out.push(PartDfmReport {
            id: part_id,
            name: part_name,
            total_area_mm2: round3(p_area),
            bed_contact_area_mm2: round3(p_bed),
            overhang_area_mm2: round3(p_ov),
            overhang_ratio: round4(ov_ratio),
            max_overhang_deg: round3(p_max_ov_deg),
            center_of_mass: [round3(com[0]), round3(com[1]), round3(com[2])],
            com_stable: p_stable,
            min_wall_mm,
            warnings: p_warns,
        });
    }

    let scene_com = if global_vol_sum > 1e-6 {
        scale(global_com_weighted, 1.0 / global_vol_sum)
    } else if total_area > 1e-9 {
        scale(global_area_com_weighted, 1.0 / total_area)
    } else {
        [0.0; 3]
    };
    let global_hull = convex_hull_2d(&global_bed_pts);
    let com_stable = parts_out.is_empty()
        || (total_bed_contact > 0.5
            && point_in_convex_hull_2d([scene_com[0], scene_com[1]], &global_hull, 1.0)
            && parts_out.iter().all(|p| p.com_stable));

    let total_ov_ratio = if total_area > 1e-9 {
        total_overhang / total_area
    } else {
        0.0
    };
    let pass = parts_out.is_empty()
        || (total_bed_contact >= 1.0
            && total_ov_ratio <= 0.05
            && com_stable
            && !thin_wall_fail);

    DfmReport {
        pass,
        process: "fdm".to_string(),
        nozzle_mm: nozzle,
        overhang_threshold_deg: ov_deg,
        global_min_z: round3(global_min_z),
        total_area_mm2: round3(total_area),
        total_bed_contact_mm2: round3(total_bed_contact),
        total_overhang_area_mm2: round3(total_overhang),
        total_overhang_ratio: round4(total_ov_ratio),
        max_overhang_deg: round3(scene_max_ov_deg),
        com_stable,
        parts: parts_out,
        warnings,
    }
}

/// Evaluate candidate build orientations (`±X, ±Y, ±Z` + normals of largest planar faces),
/// apply the optimal rigid rotation + `Z` translation so `min_z = 0.0`, and return [`OrientPrintResult`].
pub fn orient_object_for_print(
    obj: &mut ModelObject,
    overhang_deg: f64,
    tol: f64,
) -> OrientPrintResult {
    let tol = if tol.is_finite() && tol > 0.0 { tol } else { 1e-3 };
    let ov_deg = if overhang_deg.is_finite() && overhang_deg > 1.0 {
        overhang_deg.clamp(5.0, 89.0)
    } else {
        45.0
    };
    let nz_thresh = -(ov_deg.to_radians().cos()) - 0.005;

    let Ok(faces) = obj.faces() else {
        let (_, lo, _) = obj.bounding_box(tol);
        if lo[2].is_finite() && lo[2].abs() > 1e-12 {
            obj.transform(&ceros_core::xform::translation([0.0, 0.0, -lo[2]]));
        }
        return OrientPrintResult {
            rotation_deg: 0.0,
            rotation_axis: [0.0, 0.0, 1.0],
            bed_contact_mm2: 0.0,
            overhang_ratio: 0.0,
        };
    };

    let signs = if is_closed_solid(&faces, tol) {
        outward_signs(&faces, &faces)
    } else {
        vec![1.0; faces.len()]
    };

    let (_, bb_min, bb_max) = obj.bounding_box(tol);
    let diag = length(sub(bb_max, bb_min)).max(1.0);
    let opts = TessellateOptions {
        tolerance: Some((diag * 0.002).max(tol * 2.0)),
        max_divisions: Some(32),
    };

    let mut tris: Vec<(Vec3, Vec3, Vec3, Vec3, f64)> = Vec::new();
    let mut total_area = 0.0_f64;
    let mut vol_sum = 0.0_f64;
    let mut vol_com = [0.0_f64; 3];
    let mut area_com = [0.0_f64; 3];
    let mut planar_candidates: Vec<(f64, Vec3)> = Vec::new();

    for (fi, f) in faces.iter().enumerate() {
        let sign = signs.get(fi).copied().unwrap_or(1.0);
        let m = tessellate_surface(&f.data, f.trim.as_ref(), opts);
        let nv = m.vertex_count();
        let mut f_area = 0.0_f64;

        for tri in m.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let a = [
                m.positions[i0 * 3] as f64,
                m.positions[i0 * 3 + 1] as f64,
                m.positions[i0 * 3 + 2] as f64,
            ];
            let mut b = [
                m.positions[i1 * 3] as f64,
                m.positions[i1 * 3 + 1] as f64,
                m.positions[i1 * 3 + 2] as f64,
            ];
            let mut c = [
                m.positions[i2 * 3] as f64,
                m.positions[i2 * 3 + 1] as f64,
                m.positions[i2 * 3 + 2] as f64,
            ];
            let cr = cross(sub(b, a), sub(c, a));
            let len_cr = length(cr);
            if !(len_cr > 1e-12 && len_cr.is_finite()) {
                continue;
            }
            let area = 0.5 * len_cr;
            f_area += area;
            total_area += area;

            let n0 = [
                m.normals.get(i0 * 3).copied().unwrap_or(0.0) as f64,
                m.normals.get(i0 * 3 + 1).copied().unwrap_or(0.0) as f64,
                m.normals.get(i0 * 3 + 2).copied().unwrap_or(0.0) as f64,
            ];
            let mut out_n = scale(cr, sign / len_cr);
            if length(n0) > 0.5 {
                let signed_n0 = scale(n0, sign);
                if dot(out_n, signed_n0) < 0.0 {
                    out_n = scale(out_n, -1.0);
                }
            }
            if dot(cross(sub(b, a), sub(c, a)), out_n) < 0.0 {
                std::mem::swap(&mut b, &mut c);
            }

            let cent = [
                (a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0,
            ];
            area_com = add(area_com, scale(cent, area));
            let tet = dot(a, cross(b, c)) / 6.0;
            vol_sum += tet;
            vol_com = add(
                vol_com,
                scale(
                    [
                        0.25 * (a[0] + b[0] + c[0]),
                        0.25 * (a[1] + b[1] + c[1]),
                        0.25 * (a[2] + b[2] + c[2]),
                    ],
                    tet,
                ),
            );
            tris.push((a, b, c, out_n, area));
        }

        if f_area > tol * tol * 100.0 {
            let samples: Vec<Vec3> = face_samples(f, 9).into_iter().map(|(p, _)| p).collect();
            if samples.len() >= 3 {
                let (_, _, dev) = fit_plane(&samples);
                if dev <= tol * 30.0 {
                    let (_, raw_n, _) = crate::brep::face_sample(f);
                    let out_n = normalize(scale(raw_n, sign));
                    if length(out_n) > 0.5 {
                        planar_candidates.push((f_area, out_n));
                    }
                }
            }
        }
    }

    if tris.is_empty() {
        return OrientPrintResult {
            rotation_deg: 0.0,
            rotation_axis: [0.0, 0.0, 1.0],
            bed_contact_mm2: 0.0,
            overhang_ratio: 0.0,
        };
    }

    let com = if vol_sum.abs() > 1e-6 {
        scale(vol_com, 1.0 / vol_sum)
    } else {
        scale(area_com, 1.0 / total_area.max(1e-9))
    };

    let mut down_dirs: Vec<Vec3> = vec![
        [0.0, 0.0, -1.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
    ];
    planar_candidates.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    for (_, n) in planar_candidates.into_iter().take(12) {
        if !down_dirs.iter().any(|&d| dot(d, n) > 0.9995) {
            down_dirs.push(n);
        }
    }

    let mut best_score = f64::INFINITY;
    let mut best_axis = [0.0, 0.0, 1.0];
    let mut best_angle_rad = 0.0_f64;
    let mut best_bed_mm2 = 0.0_f64;
    let mut best_ov_ratio = 0.0_f64;

    for n_down in down_dirs {
        let target = [0.0, 0.0, -1.0];
        let d = dot(n_down, target).clamp(-1.0, 1.0);
        let (axis, angle_rad) = if d >= 0.999999 {
            ([0.0, 0.0, 1.0], 0.0)
        } else if d <= -0.999999 {
            ([1.0, 0.0, 0.0], std::f64::consts::PI)
        } else {
            (normalize(cross(n_down, target)), d.acos())
        };

        let rot = ceros_core::xform::rotation(angle_rad, axis, com);
        let rot_pt = |p: Vec3| -> Vec3 { ceros_core::xform::apply_to_point(&rot, p) };
        let rot_dir = |v: Vec3| -> Vec3 {
            [
                rot[0][0] * v[0] + rot[0][1] * v[1] + rot[0][2] * v[2],
                rot[1][0] * v[0] + rot[1][1] * v[1] + rot[1][2] * v[2],
                rot[2][0] * v[0] + rot[2][1] * v[1] + rot[2][2] * v[2],
            ]
        };

        let mut min_z = f64::INFINITY;
        for &(a, b, c, _, _) in &tris {
            min_z = min_z.min(rot_pt(a)[2]).min(rot_pt(b)[2]).min(rot_pt(c)[2]);
        }

        let mut bed_area = 0.0_f64;
        let mut ov_area = 0.0_f64;
        for &(a, b, c, out_n, area) in &tris {
            let za = rot_pt(a)[2];
            let zb = rot_pt(b)[2];
            let zc = rot_pt(c)[2];
            let rn_z = rot_dir(out_n)[2];
            if za <= min_z + 0.08 && zb <= min_z + 0.08 && zc <= min_z + 0.08 && rn_z < -0.85 {
                bed_area += area;
            } else if za.max(zb).max(zc) > min_z + 0.25 && rn_z < nz_thresh {
                ov_area += area;
            }
        }

        let com_h = (rot_pt(com)[2] - min_z).max(0.0) / diag;
        let ov_ratio = ov_area / total_area.max(1e-9);
        let bed_ratio = bed_area / total_area.max(1e-9);
        let identity_tiebreak = if angle_rad < 1e-6 { 1e-4 } else { 0.0 };
        let score = ov_ratio * 10.0 - bed_ratio * 2.5 + com_h * 0.35 - identity_tiebreak;

        if score < best_score {
            best_score = score;
            best_axis = axis;
            best_angle_rad = angle_rad;
            best_bed_mm2 = bed_area;
            best_ov_ratio = ov_ratio;
        }
    }

    if best_angle_rad > 1e-7 {
        obj.transform(&ceros_core::xform::rotation(best_angle_rad, best_axis, com));
    }
    let (_, lo, _) = obj.bounding_box(tol);
    if lo[2].is_finite() && lo[2].abs() > 1e-12 {
        obj.transform(&ceros_core::xform::translation([0.0, 0.0, -lo[2]]));
    }

    OrientPrintResult {
        rotation_deg: round3(best_angle_rad.to_degrees()),
        rotation_axis: [
            round4(best_axis[0]),
            round4(best_axis[1]),
            round4(best_axis[2]),
        ],
        bed_contact_mm2: round3(best_bed_mm2),
        overhang_ratio: round4(best_ov_ratio),
    }
}
