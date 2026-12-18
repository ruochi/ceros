//! Pure-Rust binary glTF 2.0 (`.glb`), binary `.stl`, and Wavefront `.obj` mesh/curve exporters.

use crate::lint::{check_printability_fdm_with_lint, DfmReport, LintReport, RelationKind};
use crate::render::{
    compute_or_validate_normals, srgb_u8_to_linear, v3_cross, v3_normalize, v3_sub, EdgeRole,
    RenderItem, SceneAnchor3D,
};
use ceros_core::vec::{add, cross, dot, length, normalize, scale, sub, Vec3};
use serde_json::{json, Value};
use std::fmt::Write as _;

const GLB_MAGIC: u32 = 0x4654_6C67; // "glTF"
const GLB_VERSION: u32 = 2;
const GLB_CHUNK_JSON: u32 = 0x4E4F_534A; // "JSON"
const GLB_CHUNK_BIN: u32 = 0x004E_4942; // "BIN\0"

const GLTF_ARRAY_BUFFER: u32 = 34962;
const GLTF_ELEMENT_ARRAY_BUFFER: u32 = 34963;
const GLTF_FLOAT: u32 = 5126;
const GLTF_UNSIGNED_INT: u32 = 5125;

#[inline]
fn to_gltf_pt(p: [f64; 3], scale: f64) -> [f32; 3] {
    let gx = (p[0] * scale) as f32;
    let gy = (p[2] * scale) as f32;
    let gz = (-p[1] * scale) as f32;
    [
        if gx.is_finite() && gx != 0.0 { gx } else { 0.0 },
        if gy.is_finite() && gy != 0.0 { gy } else { 0.0 },
        if gz.is_finite() && gz != 0.0 { gz } else { 0.0 },
    ]
}

#[inline]
fn to_gltf_dir(n: [f64; 3]) -> [f32; 3] {
    let gx = n[0] as f32;
    let gy = n[2] as f32;
    let gz = (-n[1]) as f32;
    let len = (gx * gx + gy * gy + gz * gz).sqrt();
    if len > 1e-6 && len.is_finite() {
        [gx / len, gy / len, gz / len]
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn flat_gltf_poly(pts: &[[f64; 3]], scale: f64) -> Vec<f32> {
    let mut out = Vec::with_capacity(pts.len() * 3);
    for &p in pts {
        let g = to_gltf_pt(p, scale);
        out.extend_from_slice(&g);
    }
    out
}

fn edge_role_str(role: EdgeRole) -> &'static str {
    match role {
        EdgeRole::Sharp => "sharp",
        EdgeRole::Tangent => "tangent",
        EdgeRole::Seam => "seam",
        EdgeRole::Naked => "naked",
        EdgeRole::NonManifold => "non_manifold",
    }
}

/// Export `items` into a valid binary glTF 2.0 (`.glb`) buffer.
pub fn export_glb(items: &[RenderItem], unit_to_meters: f64) -> Vec<u8> {
    export_glb_rich(items, unit_to_meters, &[], None)
}

#[derive(Debug, Clone)]
struct SolidExplodeEntry {
    item_idx: usize,
    object_id: String,
    name: String,
    layer: Option<String>,
    role: String,
    bbox_min: Vec3,
    bbox_max: Vec3,
    bbox_mm: Vec3,
    center: Vec3,
    volume_est: f64,
    explode_order: usize,
    explode_vec_mm: Vec3,
    overhang_ratio: f64,
    max_overhang_deg: f64,
    bed_contact_mm2: f64,
}

fn infer_part_role(name: &str, layer: Option<&str>, is_base: bool) -> String {
    let low = format!("{} {}", name, layer.unwrap_or("")).to_ascii_lowercase();
    let has_any = |words: &[&str]| words.iter().any(|w| low.contains(w));

    if has_any(&["fastener", "bolt", "screw", "nut", "washer", "pin", "stud", "insert", "rivet"]) {
        "fastener".to_string()
    } else if has_any(&["impeller", "blade", "propeller", "fan", "turbine"]) {
        "impeller".to_string()
    } else if has_any(&["rotor", "shaft", "spindle", "gear", "pulley", "armature"]) {
        "rotor".to_string()
    } else if has_any(&["cover", "lid", "cap", "top", "hood", "door", "bezel"]) {
        "cover".to_string()
    } else if has_any(&["housing", "enclosure", "case", "shell", "body", "casing"]) {
        "housing".to_string()
    } else if has_any(&[
        "mount", "bracket", "flange", "gridfinity", "skadis", "gopro", "vesa", "din", "extrusion",
        "clip", "holder",
    ]) {
        "mount".to_string()
    } else if is_base || has_any(&["base", "chassis", "frame", "bed", "stand", "coaster", "foot"]) {
        "base".to_string()
    } else {
        "part".to_string()
    }
}

fn role_explode_tier(role: &str) -> usize {
    match role {
        "base" => 0,
        "housing" => 1,
        "rotor" | "impeller" => 2,
        "part" | "mount" => 3,
        "cover" => 4,
        "fastener" => 5,
        _ => 3,
    }
}

#[inline]
fn round_mm(v: f64) -> f64 {
    if v.is_finite() {
        (v * 1000.0).round() / 1000.0
    } else {
        0.0
    }
}

#[inline]
fn bias_to_principal_axis(dir: Vec3) -> Vec3 {
    let u = normalize(dir);
    if length(u) < 0.5 {
        return [0.0, 0.0, 1.0];
    }
    if u[0].abs() >= 0.72 {
        [u[0].signum(), 0.0, 0.0]
    } else if u[1].abs() >= 0.72 {
        [0.0, u[1].signum(), 0.0]
    } else if u[2].abs() >= 0.72 {
        [0.0, 0.0, u[2].signum()]
    } else {
        u
    }
}

#[inline]
fn aabbs_overlap_with_margin(min_a: Vec3, max_a: Vec3, min_b: Vec3, max_b: Vec3, margin: f64) -> bool {
    (0..3).all(|k| max_a[k] + margin > min_b[k] && max_b[k] + margin > min_a[k])
}

/// Detect a shared coaxial circular hole/shaft axis between `item_a` and `item_b`.
fn shared_coaxial_axis(item_a: &RenderItem, item_b: &RenderItem) -> Option<Vec3> {
    for ca in &item_a.centerlines {
        let va = sub(ca.b, ca.a);
        if length(va) <= 1e-4 {
            continue;
        }
        let ua = normalize(va);
        for cb in &item_b.centerlines {
            let vb = sub(cb.b, cb.a);
            if length(vb) <= 1e-4 {
                continue;
            }
            let ub = normalize(vb);
            if dot(ua, ub).abs() < 0.96 {
                continue;
            }
            let diff = sub(cb.a, ca.a);
            let perp = sub(diff, scale(ua, dot(diff, ua)));
            if length(perp) <= 1.5 {
                return Some(ua);
            }
        }
    }
    None
}

/// Infer planar contact separation normal pointing from `other` toward `part`.
fn infer_contact_separation_dir(
    part: &SolidExplodeEntry,
    other: &SolidExplodeEntry,
    lint: Option<&LintReport>,
) -> Option<Vec3> {
    if let Some(rep) = lint {
        for rel in &rep.relations {
            if !matches!(rel.relation, RelationKind::Contact | RelationKind::NearGap) {
                continue;
            }
            let (pt_part, pt_other) = if rel.a == part.object_id && rel.b == other.object_id {
                (rel.point_a, rel.point_b)
            } else if rel.b == part.object_id && rel.a == other.object_id {
                (rel.point_b, rel.point_a)
            } else {
                continue;
            };
            let sep = sub(pt_part, pt_other);
            if length(sep) > 1e-3 {
                return Some(bias_to_principal_axis(sep));
            }
            // Flush contact (`d ~ 0`): check touching AABB faces first!
            let face_gaps = [
                ((part.bbox_min[2] - other.bbox_max[2]).abs(), [0.0, 0.0, 1.0]),
                ((part.bbox_max[2] - other.bbox_min[2]).abs(), [0.0, 0.0, -1.0]),
                ((part.bbox_min[0] - other.bbox_max[0]).abs(), [1.0, 0.0, 0.0]),
                ((part.bbox_max[0] - other.bbox_min[0]).abs(), [-1.0, 0.0, 0.0]),
                ((part.bbox_min[1] - other.bbox_max[1]).abs(), [0.0, 1.0, 0.0]),
                ((part.bbox_max[1] - other.bbox_min[1]).abs(), [0.0, -1.0, 0.0]),
            ];
            if let Some(&(gap, nrm)) = face_gaps
                .iter()
                .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))
            {
                if gap <= 0.5 {
                    return Some(nrm);
                }
            }
            let c_diff = sub(part.center, other.center);
            if length(c_diff) > 1e-3 {
                return Some(bias_to_principal_axis(c_diff));
            }
        }
    }
    None
}

fn solve_explode_plan(
    items: &[RenderItem],
    lint: Option<&LintReport>,
    dfm: &DfmReport,
) -> Vec<SolidExplodeEntry> {
    let mut entries: Vec<SolidExplodeEntry> = Vec::new();
    let mut global_min = [f64::INFINITY; 3];
    let mut global_max = [f64::NEG_INFINITY; 3];

    for (idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }
        let has_valid_tri = mesh
            .indices
            .chunks_exact(3)
            .any(|t| (t[0] as usize) < nv && (t[1] as usize) < nv && (t[2] as usize) < nv);
        if !has_valid_tri {
            continue;
        }

        let name = if item.name.trim().is_empty() {
            format!("part_{idx}")
        } else {
            item.name.trim().to_string()
        };
        let object_id = if item.id.trim().is_empty() {
            name.clone()
        } else {
            item.id.trim().to_string()
        };

        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for c in mesh.positions.chunks_exact(3) {
            for k in 0..3 {
                let v = c[k] as f64;
                if v.is_finite() {
                    lo[k] = lo[k].min(v);
                    hi[k] = hi[k].max(v);
                    global_min[k] = global_min[k].min(v);
                    global_max[k] = global_max[k].max(v);
                }
            }
        }
        if !lo[0].is_finite() {
            lo = [0.0; 3];
            hi = [0.0; 3];
        }

        let mut tet_vol = 0.0_f64;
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
            let b = [
                mesh.positions[i1 * 3] as f64,
                mesh.positions[i1 * 3 + 1] as f64,
                mesh.positions[i1 * 3 + 2] as f64,
            ];
            let c = [
                mesh.positions[i2 * 3] as f64,
                mesh.positions[i2 * 3 + 1] as f64,
                mesh.positions[i2 * 3 + 2] as f64,
            ];
            tet_vol += dot(a, cross(b, c)) / 6.0;
        }
        let bbox_mm = [
            round_mm((hi[0] - lo[0]).max(0.0)),
            round_mm((hi[1] - lo[1]).max(0.0)),
            round_mm((hi[2] - lo[2]).max(0.0)),
        ];
        let vol_est = if tet_vol.abs() > 1e-6 {
            tet_vol.abs()
        } else {
            (bbox_mm[0] * bbox_mm[1] * bbox_mm[2]).max(1e-3)
        };
        let center = [
            0.5 * (lo[0] + hi[0]),
            0.5 * (lo[1] + hi[1]),
            0.5 * (lo[2] + hi[2]),
        ];

        let dfm_part = dfm
            .parts
            .iter()
            .find(|p| p.id == object_id || p.name == name);
        let overhang_ratio = dfm_part.map_or(0.0, |p| p.overhang_ratio);
        let max_overhang_deg = dfm_part.map_or(0.0, |p| p.max_overhang_deg);
        let bed_contact_mm2 = dfm_part.map_or(0.0, |p| p.bed_contact_area_mm2);

        entries.push(SolidExplodeEntry {
            item_idx: idx,
            object_id,
            name,
            layer: item.layer.clone(),
            role: "part".to_string(),
            bbox_min: lo,
            bbox_max: hi,
            bbox_mm,
            center,
            volume_est: vol_est,
            explode_order: 0,
            explode_vec_mm: [0.0, 0.0, 0.0],
            overhang_ratio,
            max_overhang_deg,
            bed_contact_mm2,
        });
    }

    if entries.is_empty() {
        return entries;
    }

    if entries.len() == 1 {
        entries[0].role = infer_part_role(&entries[0].name, entries[0].layer.as_deref(), true);
        entries[0].explode_order = 0;
        entries[0].explode_vec_mm = [0.0, 0.0, 0.0];
        return entries;
    }

    // Select base/core part: largest volume + resting on bed + most assembly contacts + role affinity
    let max_vol = entries
        .iter()
        .map(|e| e.volume_est)
        .fold(1e-6_f64, f64::max);
    let mut base_pos = 0usize;
    let mut best_base_score = f64::NEG_INFINITY;

    for (i, e) in entries.iter().enumerate() {
        let prelim_role = infer_part_role(&e.name, e.layer.as_deref(), false);
        let role_bonus = match prelim_role.as_str() {
            "base" | "housing" => 1.6,
            "mount" => 0.4,
            "cover" => -0.8,
            "fastener" => -2.5,
            _ => 0.0,
        };
        let contacts = lint.map_or(0usize, |rep| {
            rep.relations
                .iter()
                .filter(|r| {
                    matches!(r.relation, RelationKind::Contact)
                        && (r.a == e.object_id || r.b == e.object_id)
                })
                .count()
        });
        let on_bed = if e.bbox_min[2] <= global_min[2] + 0.5 {
            0.9
        } else {
            0.0
        };
        let score = (e.volume_est / max_vol) * 3.0 + (contacts as f64) * 0.55 + on_bed + role_bonus;
        if score > best_base_score {
            best_base_score = score;
            base_pos = i;
        }
    }

    for (i, e) in entries.iter_mut().enumerate() {
        e.role = infer_part_role(&e.name, e.layer.as_deref(), i == base_pos);
    }

    let base_center = entries[base_pos].center;
    let base_min_z = entries[base_pos].bbox_min[2];
    let assembly_diag = length(sub(global_max, global_min)).max(10.0);
    let assembly_radius = 0.5 * assembly_diag;
    let base_stride = (0.55 * assembly_radius).max(10.0);
    let clearance_margin = (0.08 * assembly_radius).max(2.0);

    // Determine extraction unit vector for each non-base part
    let mut dirs = vec![[0.0, 0.0, 0.0]; entries.len()];
    for i in 0..entries.len() {
        if i == base_pos {
            continue;
        }
        // 1. Shared coaxial hole/shaft centerline with base or a larger neighbor
        let mut chosen_dir: Option<Vec3> = shared_coaxial_axis(
            &items[entries[i].item_idx],
            &items[entries[base_pos].item_idx],
        );
        if chosen_dir.is_none() {
            for j in 0..entries.len() {
                if j != i && entries[j].volume_est > entries[i].volume_est {
                    if let Some(ax) = shared_coaxial_axis(
                        &items[entries[i].item_idx],
                        &items[entries[j].item_idx],
                    ) {
                        chosen_dir = Some(ax);
                        break;
                    }
                }
            }
        }
        if let Some(ax) = chosen_dir {
            let rel = sub(entries[i].center, base_center);
            let proj = dot(rel, ax);
            let oriented = if proj < -1e-3 {
                scale(ax, -1.0)
            } else if proj > 1e-3 {
                ax
            } else if ax[2].abs() > 0.4 {
                if ax[2] >= 0.0 { ax } else { scale(ax, -1.0) }
            } else {
                ax
            };
            dirs[i] = bias_to_principal_axis(oriented);
            continue;
        }

        // 2. Planar contact separation normal from LintReport
        if let Some(c_dir) = infer_contact_separation_dir(&entries[i], &entries[base_pos], lint) {
            dirs[i] = c_dir;
            continue;
        }
        let mut neighbor_contact: Option<Vec3> = None;
        for j in 0..entries.len() {
            if j != i && entries[j].volume_est >= entries[i].volume_est {
                if let Some(c_dir) = infer_contact_separation_dir(&entries[i], &entries[j], lint) {
                    neighbor_contact = Some(c_dir);
                    break;
                }
            }
        }
        if let Some(c_dir) = neighbor_contact {
            dirs[i] = c_dir;
            continue;
        }

        // 3. Outward vector from base centroid biased along principal axes (±X, ±Y, +Z)
        let mut raw = sub(entries[i].center, base_center);
        if raw[2] < 0.0 && entries[i].bbox_min[2] >= base_min_z - 0.5 {
            raw[2] = 0.0;
        }
        if length(raw) < 1e-3 {
            dirs[i] = [0.0, 0.0, 1.0];
        } else {
            dirs[i] = bias_to_principal_axis(raw);
        }
    }

    // Order non-base parts from inner to outer (e.g. rotor -> cover -> fasteners) and solve collision-free distances
    let mut non_base: Vec<usize> = (0..entries.len()).filter(|&i| i != base_pos).collect();
    non_base.sort_by(|&a, &b| {
        let ta = role_explode_tier(&entries[a].role);
        let tb = role_explode_tier(&entries[b].role);
        let pa = dot(sub(entries[a].center, base_center), dirs[a]);
        let pb = dot(sub(entries[b].center, base_center), dirs[b]);
        ta.cmp(&tb)
            .then_with(|| pa.partial_cmp(&pb).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.cmp(&b))
    });

    let mut placed_indices: Vec<usize> = vec![base_pos];
    entries[base_pos].explode_order = 0;
    entries[base_pos].explode_vec_mm = [0.0, 0.0, 0.0];

    for (ord_idx, &pi) in non_base.iter().enumerate() {
        let order = ord_idx + 1;
        let dir = dirs[pi];

        // Count how many already-placed non-base parts share this extraction direction ray
        let same_axis_prior = placed_indices
            .iter()
            .filter(|&&pj| pj != base_pos && dot(dirs[pj], dir) > 0.85)
            .count();

        let mut dist = ((same_axis_prior + 1) as f64) * base_stride;
        let step_inc = (0.22 * assembly_radius).max(4.0);

        // Advance `dist` if exploded AABB overlaps any already-placed part's exploded AABB
        for _ in 0..32 {
            let cand_vec = scale(dir, dist);
            let cand_min = add(entries[pi].bbox_min, cand_vec);
            let cand_max = add(entries[pi].bbox_max, cand_vec);
            let collides = placed_indices.iter().any(|&pj| {
                let o_min = add(entries[pj].bbox_min, entries[pj].explode_vec_mm);
                let o_max = add(entries[pj].bbox_max, entries[pj].explode_vec_mm);
                aabbs_overlap_with_margin(cand_min, cand_max, o_min, o_max, clearance_margin)
            });
            if !collides {
                break;
            }
            dist += step_inc;
        }

        let v = scale(dir, dist);
        entries[pi].explode_order = order;
        entries[pi].explode_vec_mm = [round_mm(v[0]), round_mm(v[1]), round_mm(v[2])];
        placed_indices.push(pi);
    }

    entries
}

/// Exact squared Euclidean distance from 3D point `p` to triangle `(a, b, c)`.
fn point_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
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
        let q = sub(p, add(a, scale(ab, v)));
        return dot(q, q);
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
        let q = sub(p, add(a, scale(ac, w)));
        return dot(q, q);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let q = sub(p, add(b, scale(sub(c, b), w)));
        return dot(q, q);
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = sub(p, add(a, add(scale(ab, v), scale(ac, w))));
    dot(q, q)
}

/// Match a 3D CAD point to the owning solid (by explicit `owner_id` or closest surface triangle + enclosing AABB).
fn resolve_anchor_owner<'a>(
    pt: Vec3,
    explicit_owner: Option<&str>,
    items: &[RenderItem],
    solids: &'a [SolidExplodeEntry],
) -> Option<(&'a str, &'a str)> {
    if solids.is_empty() {
        return None;
    }
    if let Some(oid) = explicit_owner {
        if let Some(found) = solids
            .iter()
            .find(|s| s.object_id == oid || s.name == oid)
        {
            return Some((&found.object_id, &found.name));
        }
    }

    let max_vol = solids
        .iter()
        .map(|s| s.volume_est)
        .fold(1e-6_f64, f64::max);
    let mut best: Option<(f64, &'a SolidExplodeEntry)> = None;

    for s in solids {
        let Some(mesh) = &items[s.item_idx].mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        let mut min_d2 = f64::INFINITY;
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
            let b = [
                mesh.positions[i1 * 3] as f64,
                mesh.positions[i1 * 3 + 1] as f64,
                mesh.positions[i1 * 3 + 2] as f64,
            ];
            let c = [
                mesh.positions[i2 * 3] as f64,
                mesh.positions[i2 * 3 + 1] as f64,
                mesh.positions[i2 * 3 + 2] as f64,
            ];
            let d2 = point_triangle_dist_sq(pt, a, b, c);
            if d2 < min_d2 {
                min_d2 = d2;
            }
        }
        if !min_d2.is_finite() {
            continue;
        }
        let inside_aabb =
            (0..3).all(|k| pt[k] >= s.bbox_min[k] - 1.0 && pt[k] <= s.bbox_max[k] + 1.0);
        // Prefer exact surface proximity first, then enclosing AABB, with tiny tiebreak toward smaller nested parts!
        let score = min_d2.sqrt() - (if inside_aabb { 0.25 } else { 0.0 })
            + 0.02 * (s.volume_est / max_vol);
        if best.is_none_or(|(b_score, _)| score < b_score) {
            best = Some((score, s));
        }
    }
    best.map(|(_, s)| (s.object_id.as_str(), s.name.as_str()))
}

/// Compute the structured `teardown` JSON summary (`parts` + `dfmSummary`) shared by `.glb` `root.extras.ceros.teardown`
/// and `ceros inspect --teardown`.
pub fn build_teardown_json(
    items: &[RenderItem],
    unit_to_meters: f64,
    custom_anchors: &[SceneAnchor3D],
    lint: Option<&LintReport>,
    nozzle_mm: f64,
) -> Value {
    let scale_m = if unit_to_meters.is_finite() && unit_to_meters > 0.0 {
        unit_to_meters
    } else {
        0.001
    };
    let dfm = check_printability_fdm_with_lint(items, nozzle_mm, 45.0, lint);
    let solids = solve_explode_plan(items, lint, &dfm);
    let (_, teardown) = build_anchors_and_teardown(items, scale_m, custom_anchors, lint, &solids, &dfm);
    teardown
}

fn build_anchors_and_teardown(
    items: &[RenderItem],
    scale: f64,
    custom_anchors: &[SceneAnchor3D],
    lint: Option<&LintReport>,
    solids: &[SolidExplodeEntry],
    dfm: &DfmReport,
) -> (Vec<Value>, Value) {
    let mut all_anchors_json: Vec<Value> = Vec::new();
    let mut cad_bb_min = [f64::INFINITY; 3];
    let mut cad_bb_max = [f64::NEG_INFINITY; 3];
    let mut has_cad_pts = false;

    let mut observe_cad_pt = |p: [f64; 3]| {
        if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
            for k in 0..3 {
                cad_bb_min[k] = cad_bb_min[k].min(p[k]);
                cad_bb_max[k] = cad_bb_max[k].max(p[k]);
            }
            has_cad_pts = true;
        }
    };

    for (idx, item) in items.iter().enumerate() {
        let name = if item.name.trim().is_empty() {
            format!("item_{idx}")
        } else {
            item.name.trim().to_string()
        };
        let obj_id = if item.id.trim().is_empty() {
            name.clone()
        } else {
            item.id.trim().to_string()
        };

        if let Some(mesh) = &item.mesh {
            let nv = mesh.vertex_count();
            if nv > 0 {
                let mut p_min = [f64::INFINITY; 3];
                let mut p_max = [f64::NEG_INFINITY; 3];
                for c in mesh.positions.chunks_exact(3) {
                    let p = [c[0] as f64, c[1] as f64, c[2] as f64];
                    observe_cad_pt(p);
                    for k in 0..3 {
                        p_min[k] = p_min[k].min(p[k]);
                        p_max[k] = p_max[k].max(p[k]);
                    }
                }
                let center = [
                    0.5 * (p_min[0] + p_max[0]),
                    0.5 * (p_min[1] + p_max[1]),
                    0.5 * (p_min[2] + p_max[2]),
                ];
                all_anchors_json.push(json!({
                    "name": name,
                    "label": name,
                    "kind": "part",
                    "point": to_gltf_pt(center, scale),
                    "cadPoint": center,
                    "ownerObjectId": obj_id,
                    "ownerName": name
                }));
            }
            for (hi, cl) in item.centerlines.iter().enumerate() {
                let mid = [
                    0.5 * (cl.a[0] + cl.b[0]),
                    0.5 * (cl.a[1] + cl.b[1]),
                    0.5 * (cl.a[2] + cl.b[2]),
                ];
                all_anchors_json.push(json!({
                    "name": format!("{name}.hole_{hi}"),
                    "label": format!("Ø{:.1}", cl.radius * 2.0),
                    "kind": "hole",
                    "point": to_gltf_pt(mid, scale),
                    "pointB": to_gltf_pt(cl.b, scale),
                    "cadPoint": mid,
                    "value": cl.radius * 2.0,
                    "ownerObjectId": obj_id,
                    "ownerName": name
                }));
            }
        } else if let Some(crv) = &item.curve {
            if crv.positions.len() >= 6 {
                let mut cad_len = 0.0_f64;
                let mut prev: Option<[f64; 3]> = None;
                for c in crv.positions.chunks_exact(3) {
                    let p = [c[0] as f64, c[1] as f64, c[2] as f64];
                    observe_cad_pt(p);
                    if let Some(q) = prev {
                        let dx = p[0] - q[0];
                        let dy = p[1] - q[1];
                        let dz = p[2] - q[2];
                        cad_len += (dx * dx + dy * dy + dz * dz).sqrt();
                    }
                    prev = Some(p);
                }
                let mid_idx = (crv.positions.len() / 3) / 2;
                let mid_cad = [
                    crv.positions[mid_idx * 3] as f64,
                    crv.positions[mid_idx * 3 + 1] as f64,
                    crv.positions[mid_idx * 3 + 2] as f64,
                ];
                all_anchors_json.push(json!({
                    "name": name,
                    "label": format!("L={cad_len:.2}"),
                    "kind": "curve",
                    "point": to_gltf_pt(mid_cad, scale),
                    "cadPoint": mid_cad,
                    "value": cad_len,
                    "ownerObjectId": obj_id,
                    "ownerName": name
                }));
            }
        }
    }

    // Custom `rs.AddAnchor(...)` & auto-mount anchors matched to their owning solid
    for anc in custom_anchors {
        let mut obj = serde_json::Map::new();
        obj.insert("name".to_string(), json!(anc.name));
        if let Some(lbl) = &anc.label {
            obj.insert("label".to_string(), json!(lbl));
        }
        obj.insert("kind".to_string(), json!(anc.kind));
        obj.insert("point".to_string(), json!(to_gltf_pt(anc.point, scale)));
        obj.insert("cadPoint".to_string(), json!(anc.point));
        if let Some(pb) = anc.point_b {
            obj.insert("pointB".to_string(), json!(to_gltf_pt(pb, scale)));
            obj.insert("cadPointB".to_string(), json!(pb));
        }
        if let Some(nrm) = anc.normal {
            obj.insert("normal".to_string(), json!(to_gltf_dir(nrm)));
        }
        if let Some(val) = anc.value {
            obj.insert("value".to_string(), json!(val));
        }
        if let Some((owner_id, owner_name)) =
            resolve_anchor_owner(anc.point, anc.owner_id.as_deref(), items, solids)
        {
            obj.insert("ownerObjectId".to_string(), json!(owner_id));
            obj.insert("ownerName".to_string(), json!(owner_name));
        }
        all_anchors_json.push(Value::Object(obj));
    }

    // Automatic Bounding-Box Overall Dimension Anchors (`bbox_dx`, `bbox_dy`, `bbox_dz`)
    if has_cad_pts {
        let dx = cad_bb_max[0] - cad_bb_min[0];
        let dy = cad_bb_max[1] - cad_bb_min[1];
        let dz = cad_bb_max[2] - cad_bb_min[2];
        if dx > 1e-4 {
            let a = [cad_bb_min[0], cad_bb_min[1], cad_bb_min[2]];
            let b = [cad_bb_max[0], cad_bb_min[1], cad_bb_min[2]];
            all_anchors_json.push(json!({
                "name": "bbox_dx",
                "label": format!("{dx:.2} mm"),
                "kind": "dimension",
                "point": to_gltf_pt(a, scale),
                "pointB": to_gltf_pt(b, scale),
                "cadPoint": a,
                "cadPointB": b,
                "value": dx
            }));
        }
        if dy > 1e-4 {
            let a = [cad_bb_max[0], cad_bb_min[1], cad_bb_min[2]];
            let b = [cad_bb_max[0], cad_bb_max[1], cad_bb_min[2]];
            all_anchors_json.push(json!({
                "name": "bbox_dy",
                "label": format!("{dy:.2} mm"),
                "kind": "dimension",
                "point": to_gltf_pt(a, scale),
                "pointB": to_gltf_pt(b, scale),
                "cadPoint": a,
                "cadPointB": b,
                "value": dy
            }));
        }
        if dz > 1e-4 {
            let a = [cad_bb_max[0], cad_bb_min[1], cad_bb_min[2]];
            let b = [cad_bb_max[0], cad_bb_min[1], cad_bb_max[2]];
            all_anchors_json.push(json!({
                "name": "bbox_dz",
                "label": format!("{dz:.2} mm"),
                "kind": "dimension",
                "point": to_gltf_pt(a, scale),
                "pointB": to_gltf_pt(b, scale),
                "cadPoint": a,
                "cadPointB": b,
                "value": dz
            }));
        }
    }

    // Live `LintReport` Collision & Minimum-Gap Witness Anchors
    if let Some(rep) = lint {
        let mut col_idx = 0usize;
        let mut gap_idx = 0usize;
        for rel in &rep.relations {
            match rel.relation {
                RelationKind::Intersecting => {
                    col_idx += 1;
                    let mid = [
                        0.5 * (rel.point_a[0] + rel.point_b[0]),
                        0.5 * (rel.point_a[1] + rel.point_b[1]),
                        0.5 * (rel.point_a[2] + rel.point_b[2]),
                    ];
                    all_anchors_json.push(json!({
                        "name": format!("collide_{col_idx}"),
                        "label": format!("[!{col_idx}] COLLIDE"),
                        "kind": "collide",
                        "point": to_gltf_pt(mid, scale),
                        "pointB": to_gltf_pt(rel.point_b, scale),
                        "cadPoint": mid,
                        "value": rel.distance
                    }));
                }
                RelationKind::NearGap => {
                    gap_idx += 1;
                    all_anchors_json.push(json!({
                        "name": format!("gap_{gap_idx}"),
                        "label": format!("GAP {:.2}mm", rel.distance),
                        "kind": "gap",
                        "point": to_gltf_pt(rel.point_a, scale),
                        "pointB": to_gltf_pt(rel.point_b, scale),
                        "cadPoint": rel.point_a,
                        "cadPointB": rel.point_b,
                        "value": rel.distance
                    }));
                }
                _ => {}
            }
        }
    }

    // Build `teardown` contract JSON
    let parts_json: Vec<Value> = solids
        .iter()
        .map(|s| {
            let owned_anchors: Vec<Value> = all_anchors_json
                .iter()
                .filter(|a| a.get("ownerObjectId").and_then(Value::as_str) == Some(&s.object_id))
                .cloned()
                .collect();
            json!({
                "objectId": s.object_id,
                "name": s.name,
                "layer": s.layer,
                "role": s.role,
                "bboxMm": s.bbox_mm,
                "explodeOrder": s.explode_order,
                "explodeVecMm": s.explode_vec_mm,
                "overhangRatio": s.overhang_ratio,
                "bedContactAreaMm2": s.bed_contact_mm2,
                "anchors": owned_anchors
            })
        })
        .collect();

    let teardown_json = json!({
        "parts": parts_json,
        "dfmSummary": {
            "pass": dfm.pass,
            "totalOverhangRatio": dfm.total_overhang_ratio,
            "totalBedContactMm2": dfm.total_bed_contact_mm2,
            "warnings": dfm.warnings
        }
    });

    (all_anchors_json, teardown_json)
}

/// Export `items` into a NURBS-enriched binary glTF 2.0 (`.glb`) buffer carrying:
/// - Standard glTF `POSITION`, `NORMAL`, `TEXCOORD_0`, `INDICES`, and PBR materials
/// - Custom `_CEROS_CURVATURE` (`VEC2`: `[mean_H, gauss_K]`) vertex attribute
/// - Per-mesh & root `extras.ceros` topology (`edges`, `uvCurves`, `controlCages`,
///   `controlPoints`, `centerlines`, `freeCurves`, and `anchors` including custom
///   `rs.AddAnchor`, part centroids, circular features, bbox dimensions, and `LintReport` witnesses).
pub fn export_glb_rich(
    items: &[RenderItem],
    unit_to_meters: f64,
    custom_anchors: &[SceneAnchor3D],
    lint: Option<&LintReport>,
) -> Vec<u8> {
    export_glb_rich_with_nozzle(items, unit_to_meters, custom_anchors, lint, 0.4)
}

/// Export `items` into a NURBS-, DFM-, and Explode-Teardown-enriched binary glTF 2.0 (`.glb`) buffer.
pub fn export_glb_rich_with_nozzle(
    items: &[RenderItem],
    unit_to_meters: f64,
    custom_anchors: &[SceneAnchor3D],
    lint: Option<&LintReport>,
    nozzle_mm: f64,
) -> Vec<u8> {
    let scale = if unit_to_meters.is_finite() && unit_to_meters > 0.0 {
        unit_to_meters
    } else {
        1.0
    };

    let dfm = check_printability_fdm_with_lint(items, nozzle_mm, 45.0, lint);
    let solids = solve_explode_plan(items, lint, &dfm);

    let mut bin: Vec<u8> = Vec::new();
    let mut buffer_views: Vec<Value> = Vec::new();
    let mut accessors: Vec<Value> = Vec::new();
    let mut materials: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut scene_node_indices: Vec<usize> = Vec::new();

    for (idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }

        // Collect valid triangles so INDICES never exceed vertex bounds.
        let mut valid_indices: Vec<u32> = Vec::with_capacity(mesh.indices.len());
        let mut min_idx = u32::MAX;
        let mut max_idx = 0u32;
        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
            if (i0 as usize) < nv && (i1 as usize) < nv && (i2 as usize) < nv {
                for &v_i in &[i0, i1, i2] {
                    min_idx = min_idx.min(v_i);
                    max_idx = max_idx.max(v_i);
                    valid_indices.push(v_i);
                }
            }
        }
        if valid_indices.is_empty() {
            continue;
        }

        let name = if item.name.trim().is_empty() {
            format!("part_{idx}")
        } else {
            item.name.trim().to_string()
        };

        // 1. POSITION bufferView + accessor (Z-up `(x, y, z)` -> glTF Y-up `(x, z, -y)` * scale)
        align4(&mut bin, 0x00);
        let pos_offset = bin.len();
        let mut pos_min = [f32::INFINITY; 3];
        let mut pos_max = [f32::NEG_INFINITY; 3];

        for c in mesh.positions.chunks_exact(3) {
            let gx = ((c[0] as f64) * scale) as f32;
            let gy = ((c[2] as f64) * scale) as f32;
            let gz = (-(c[1] as f64) * scale) as f32;
            let p = [
                if gx.is_finite() { gx } else { 0.0 },
                if gy.is_finite() { gy } else { 0.0 },
                if gz.is_finite() { gz } else { 0.0 },
            ];
            for k in 0..3 {
                pos_min[k] = pos_min[k].min(p[k]);
                pos_max[k] = pos_max[k].max(p[k]);
                bin.extend_from_slice(&p[k].to_le_bytes());
            }
        }
        let pos_len = bin.len() - pos_offset;
        let pos_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": pos_offset,
            "byteLength": pos_len,
            "target": GLTF_ARRAY_BUFFER
        }));
        let pos_acc = accessors.len();
        accessors.push(json!({
            "bufferView": pos_bv,
            "byteOffset": 0,
            "componentType": GLTF_FLOAT,
            "count": nv,
            "type": "VEC3",
            "min": [pos_min[0], pos_min[1], pos_min[2]],
            "max": [pos_max[0], pos_max[1], pos_max[2]]
        }));

        // 2. NORMAL bufferView + accessor (`(nx, ny, nz)` -> `normalize(nx, nz, -ny)`)
        let src_normals = compute_or_validate_normals(mesh);
        align4(&mut bin, 0x00);
        let norm_offset = bin.len();
        let mut norm_min = [f32::INFINITY; 3];
        let mut norm_max = [f32::NEG_INFINITY; 3];

        for n in &src_normals {
            let gx = n[0];
            let gy = n[2];
            let gz = -n[1];
            let len = (gx * gx + gy * gy + gz * gz).sqrt();
            let gn = if len > 1e-6 && len.is_finite() {
                [gx / len, gy / len, gz / len]
            } else {
                [0.0, 1.0, 0.0]
            };
            for k in 0..3 {
                norm_min[k] = norm_min[k].min(gn[k]);
                norm_max[k] = norm_max[k].max(gn[k]);
                bin.extend_from_slice(&gn[k].to_le_bytes());
            }
        }
        let norm_len = bin.len() - norm_offset;
        let norm_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": norm_offset,
            "byteLength": norm_len,
            "target": GLTF_ARRAY_BUFFER
        }));
        let norm_acc = accessors.len();
        accessors.push(json!({
            "bufferView": norm_bv,
            "byteOffset": 0,
            "componentType": GLTF_FLOAT,
            "count": nv,
            "type": "VEC3",
            "min": [norm_min[0], norm_min[1], norm_min[2]],
            "max": [norm_max[0], norm_max[1], norm_max[2]]
        }));

        // 3. Optional TEXCOORD_0 when per-vertex UVs exist
        let uv_acc = if mesh.uvs.len() == nv * 2 {
            align4(&mut bin, 0x00);
            let uv_offset = bin.len();
            let mut uv_min = [f32::INFINITY; 2];
            let mut uv_max = [f32::NEG_INFINITY; 2];
            for c in mesh.uvs.chunks_exact(2) {
                let u = if c[0].is_finite() { c[0] } else { 0.0 };
                let v = if c[1].is_finite() { 1.0 - c[1] } else { 0.0 };
                uv_min[0] = uv_min[0].min(u);
                uv_min[1] = uv_min[1].min(v);
                uv_max[0] = uv_max[0].max(u);
                uv_max[1] = uv_max[1].max(v);
                bin.extend_from_slice(&u.to_le_bytes());
                bin.extend_from_slice(&v.to_le_bytes());
            }
            let uv_len = bin.len() - uv_offset;
            let uv_bv = buffer_views.len();
            buffer_views.push(json!({
                "buffer": 0,
                "byteOffset": uv_offset,
                "byteLength": uv_len,
                "target": GLTF_ARRAY_BUFFER
            }));
            let acc_idx = accessors.len();
            accessors.push(json!({
                "bufferView": uv_bv,
                "byteOffset": 0,
                "componentType": GLTF_FLOAT,
                "count": nv,
                "type": "VEC2",
                "min": [uv_min[0], uv_min[1]],
                "max": [uv_max[0], uv_max[1]]
            }));
            Some(acc_idx)
        } else {
            None
        };

        // 3b. Optional _CEROS_CURVATURE (`VEC2`: `[mean_H, gauss_K]`) per-vertex analytical NURBS curvature
        let curv_acc = if item.curvatures.len() == nv * 2 {
            align4(&mut bin, 0x00);
            let c_offset = bin.len();
            let mut c_min = [f32::INFINITY; 2];
            let mut c_max = [f32::NEG_INFINITY; 2];
            for c in item.curvatures.chunks_exact(2) {
                let h = if c[0].is_finite() { c[0] } else { 0.0 };
                let k = if c[1].is_finite() { c[1] } else { 0.0 };
                c_min[0] = c_min[0].min(h);
                c_min[1] = c_min[1].min(k);
                c_max[0] = c_max[0].max(h);
                c_max[1] = c_max[1].max(k);
                bin.extend_from_slice(&h.to_le_bytes());
                bin.extend_from_slice(&k.to_le_bytes());
            }
            let c_len = bin.len() - c_offset;
            let c_bv = buffer_views.len();
            buffer_views.push(json!({
                "buffer": 0,
                "byteOffset": c_offset,
                "byteLength": c_len,
                "target": GLTF_ARRAY_BUFFER
            }));
            let acc_idx = accessors.len();
            accessors.push(json!({
                "bufferView": c_bv,
                "byteOffset": 0,
                "componentType": GLTF_FLOAT,
                "count": nv,
                "type": "VEC2",
                "min": [c_min[0], c_min[1]],
                "max": [c_max[0], c_max[1]]
            }));
            Some(acc_idx)
        } else {
            None
        };

        // 4. INDICES bufferView + accessor
        align4(&mut bin, 0x00);
        let idx_offset = bin.len();
        for &v_i in &valid_indices {
            bin.extend_from_slice(&v_i.to_le_bytes());
        }
        let idx_len = bin.len() - idx_offset;
        let idx_bv = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": idx_offset,
            "byteLength": idx_len,
            "target": GLTF_ELEMENT_ARRAY_BUFFER
        }));
        let idx_acc = accessors.len();
        accessors.push(json!({
            "bufferView": idx_bv,
            "byteOffset": 0,
            "componentType": GLTF_UNSIGNED_INT,
            "count": valid_indices.len(),
            "type": "SCALAR",
            "min": [min_idx],
            "max": [max_idx]
        }));

        // 5. PBR Material
        let mat_idx = materials.len();
        materials.push(json!({
            "name": format!("{name}_material"),
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [
                    srgb_u8_to_linear(item.color[0]),
                    srgb_u8_to_linear(item.color[1]),
                    srgb_u8_to_linear(item.color[2]),
                    1.0
                ],
                "metallicFactor": item.metallic.clamp(0.0, 1.0),
                "roughnessFactor": item.roughness.clamp(0.0, 1.0)
            }
        }));

        // 6. Mesh & Scene Node (+ NURBS/B-Rep `extras.ceros` topology channels!)
        let mut attrs = serde_json::Map::new();
        attrs.insert("POSITION".to_string(), json!(pos_acc));
        attrs.insert("NORMAL".to_string(), json!(norm_acc));
        if let Some(tc_acc) = uv_acc {
            attrs.insert("TEXCOORD_0".to_string(), json!(tc_acc));
        }
        if let Some(cv_acc) = curv_acc {
            attrs.insert("_CEROS_CURVATURE".to_string(), json!(cv_acc));
        }

        let edges_json: Vec<Value> = if !item.typed_edges.is_empty() {
            item.typed_edges
                .iter()
                .filter(|te| te.points.len() >= 2)
                .map(|te| {
                    json!({
                        "index": te.edge_index,
                        "role": edge_role_str(te.role),
                        "points": flat_gltf_poly(&te.points, scale)
                    })
                })
                .collect()
        } else {
            item.edge_polylines
                .iter()
                .filter(|pl| pl.len() >= 2)
                .enumerate()
                .map(|(ei, pl)| {
                    json!({
                        "index": ei,
                        "role": "sharp",
                        "points": flat_gltf_poly(pl, scale)
                    })
                })
                .collect()
        };

        let uv_json: Vec<Value> = item
            .uv_polylines
            .iter()
            .filter(|pl| pl.len() >= 2)
            .map(|pl| json!(flat_gltf_poly(pl, scale)))
            .collect();

        let cages_json: Vec<Value> = item
            .control_cages
            .iter()
            .filter(|pl| pl.len() >= 2)
            .map(|pl| json!(flat_gltf_poly(pl, scale)))
            .collect();

        let cpts_json: Vec<Value> = item
            .control_points
            .iter()
            .map(|cp| {
                let g = to_gltf_pt([cp[0], cp[1], cp[2]], scale);
                json!([g[0], g[1], g[2], cp[3] as f32])
            })
            .collect();

        let cl_json: Vec<Value> = item
            .centerlines
            .iter()
            .map(|cl| {
                json!({
                    "a": to_gltf_pt(cl.a, scale),
                    "b": to_gltf_pt(cl.b, scale),
                    "radius": (cl.radius * scale) as f32,
                    "diameterCad": (cl.radius * 2.0) as f32
                })
            })
            .collect();

        let solid_meta = solids.iter().find(|s| s.item_idx == idx);
        let cad_explode_mm = solid_meta.map_or([0.0, 0.0, 0.0], |s| s.explode_vec_mm);
        let explode_order = solid_meta.map_or(0usize, |s| s.explode_order);
        let part_role = solid_meta
            .map(|s| s.role.clone())
            .unwrap_or_else(|| infer_part_role(&name, item.layer.as_deref(), true));
        let ov_ratio = solid_meta.map_or(0.0_f32, |s| s.overhang_ratio as f32);
        let max_ov_deg = solid_meta.map_or(0.0_f32, |s| s.max_overhang_deg as f32);
        let bed_mm2 = solid_meta.map_or(0.0_f32, |s| s.bed_contact_mm2 as f32);

        let mesh_ceros_extras = json!({
            "id": item.id,
            "name": name,
            "layer": item.layer,
            "closedSolid": item.closed_solid,
            "srgb": item.color,
            "explodeOffset": to_gltf_pt(cad_explode_mm, scale),
            "explodeOrder": explode_order,
            "partRole": part_role,
            "dfm": {
                "overhangRatio": ov_ratio,
                "maxOverhangDeg": max_ov_deg,
                "bedContactAreaMm2": bed_mm2
            },
            "edges": edges_json,
            "uvCurves": uv_json,
            "controlCages": cages_json,
            "controlPoints": cpts_json,
            "centerlines": cl_json
        });

        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": name,
            "primitives": [{
                "attributes": Value::Object(attrs),
                "indices": idx_acc,
                "material": mat_idx,
                "mode": 4
            }],
            "extras": {
                "ceros": mesh_ceros_extras
            }
        }));

        let node_idx = nodes.len();
        nodes.push(json!({
            "name": name,
            "mesh": mesh_idx
        }));
        scene_node_indices.push(node_idx);
    }

    // Collect standalone 3D NURBS curves (`item.curve` when `item.mesh.is_none()`) & overall CAD bbox
    let mut free_curves_json: Vec<Value> = Vec::new();
    let mut cad_bb_min = [f64::INFINITY; 3];
    let mut cad_bb_max = [f64::NEG_INFINITY; 3];
    let mut has_cad_pts = false;

    let mut observe_cad_pt = |p: [f64; 3]| {
        if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
            for k in 0..3 {
                cad_bb_min[k] = cad_bb_min[k].min(p[k]);
                cad_bb_max[k] = cad_bb_max[k].max(p[k]);
            }
            has_cad_pts = true;
        }
    };

    for (idx, item) in items.iter().enumerate() {
        let name = if item.name.trim().is_empty() {
            format!("item_{idx}")
        } else {
            item.name.trim().to_string()
        };

        if let Some(mesh) = &item.mesh {
            for c in mesh.positions.chunks_exact(3) {
                observe_cad_pt([c[0] as f64, c[1] as f64, c[2] as f64]);
            }
        } else if let Some(crv) = &item.curve {
            if crv.positions.len() >= 6 {
                let mut g_pts = Vec::with_capacity(crv.positions.len());
                let mut cad_len = 0.0_f64;
                let mut prev: Option<[f64; 3]> = None;
                for c in crv.positions.chunks_exact(3) {
                    let p = [c[0] as f64, c[1] as f64, c[2] as f64];
                    observe_cad_pt(p);
                    if let Some(q) = prev {
                        let dx = p[0] - q[0];
                        let dy = p[1] - q[1];
                        let dz = p[2] - q[2];
                        cad_len += (dx * dx + dy * dy + dz * dz).sqrt();
                    }
                    prev = Some(p);
                    g_pts.extend_from_slice(&to_gltf_pt(p, scale));
                }
                let cages: Vec<Value> = item
                    .control_cages
                    .iter()
                    .filter(|pl| pl.len() >= 2)
                    .map(|pl| json!(flat_gltf_poly(pl, scale)))
                    .collect();
                let cpts: Vec<Value> = item
                    .control_points
                    .iter()
                    .map(|cp| {
                        let g = to_gltf_pt([cp[0], cp[1], cp[2]], scale);
                        json!([g[0], g[1], g[2], cp[3] as f32])
                    })
                    .collect();
                free_curves_json.push(json!({
                    "id": item.id,
                    "name": name,
                    "srgb": item.color,
                    "points": g_pts,
                    "controlCages": cages,
                    "controlPoints": cpts,
                    "lengthCad": cad_len
                }));
            }
        }
    }

    let (all_anchors_json, teardown_json) =
        build_anchors_and_teardown(items, scale, custom_anchors, lint, &solids, &dfm);

    // Pad BIN chunk with 0x00 to 4-byte alignment.
    align4(&mut bin, 0x00);

    let mut root = serde_json::Map::new();
    root.insert(
        "asset".to_string(),
        json!({
            "version": "2.0",
            "generator": "Ceros NURBS / B-Rep"
        }),
    );
    root.insert("scene".to_string(), json!(0));
    root.insert(
        "scenes".to_string(),
        json!([{
            "name": "Scene",
            "nodes": scene_node_indices
        }]),
    );

    if !nodes.is_empty() {
        root.insert("nodes".to_string(), Value::Array(nodes));
        root.insert("meshes".to_string(), Value::Array(meshes));
        root.insert("materials".to_string(), Value::Array(materials));
        root.insert("accessors".to_string(), Value::Array(accessors));
        root.insert("bufferViews".to_string(), Value::Array(buffer_views));
        root.insert(
            "buffers".to_string(),
            json!([{ "byteLength": bin.len() }]),
        );
    }

    root.insert(
        "extras".to_string(),
        json!({
            "ceros": {
                "version": 1,
                "unitToMeters": scale,
                "bboxCad": if has_cad_pts {
                    json!({ "min": cad_bb_min, "max": cad_bb_max })
                } else {
                    Value::Null
                },
                "freeCurves": free_curves_json,
                "anchors": all_anchors_json,
                "teardown": teardown_json
            }
        }),
    );

    let mut json_bytes =
        serde_json::to_vec(&Value::Object(root)).expect("glTF JSON serialization must succeed");
    // Pad JSON chunk with ASCII space (0x20) to 4-byte boundary.
    align4(&mut json_bytes, 0x20);

    let bin_chunk_total = if bin.is_empty() { 0 } else { 8 + bin.len() };
    let total_len = 12 + 8 + json_bytes.len() + bin_chunk_total;

    let mut out = Vec::with_capacity(total_len);
    out.extend_from_slice(&GLB_MAGIC.to_le_bytes());
    out.extend_from_slice(&GLB_VERSION.to_le_bytes());
    out.extend_from_slice(&(total_len as u32).to_le_bytes());

    // Chunk 0: JSON
    out.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&GLB_CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json_bytes);

    // Chunk 1: BIN (when geometry buffers are present)
    if !bin.is_empty() {
        out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
        out.extend_from_slice(&GLB_CHUNK_BIN.to_le_bytes());
        out.extend_from_slice(&bin);
    }

    out
}

#[inline]
fn align4(buf: &mut Vec<u8>, pad_byte: u8) {
    while buf.len() % 4 != 0 {
        buf.push(pad_byte);
    }
}

/// Export `items` into a standard Binary STL buffer (80-byte header + `u32` triangle count + 50-byte records).
pub fn export_stl(items: &[RenderItem]) -> Vec<u8> {
    let mut tri_count: u32 = 0;
    for item in items {
        if let Some(mesh) = &item.mesh {
            let nv = mesh.vertex_count();
            for tri in mesh.indices.chunks_exact(3) {
                if (tri[0] as usize) < nv && (tri[1] as usize) < nv && (tri[2] as usize) < nv {
                    tri_count = tri_count.saturating_add(1);
                }
            }
        }
    }

    let mut out = Vec::with_capacity(84 + (tri_count as usize) * 50);

    // 80-byte header (intentionally does NOT begin with "solid" so slicers always parse as binary STL).
    let mut header = [0u8; 80];
    let title = b"CEROS Binary STL Export (Z-up)";
    header[..title.len()].copy_from_slice(title);
    out.extend_from_slice(&header);
    out.extend_from_slice(&tri_count.to_le_bytes());

    for item in items {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let p0 = [
                mesh.positions[i0 * 3],
                mesh.positions[i0 * 3 + 1],
                mesh.positions[i0 * 3 + 2],
            ];
            let p1 = [
                mesh.positions[i1 * 3],
                mesh.positions[i1 * 3 + 1],
                mesh.positions[i1 * 3 + 2],
            ];
            let p2 = [
                mesh.positions[i2 * 3],
                mesh.positions[i2 * 3 + 1],
                mesh.positions[i2 * 3 + 2],
            ];

            let p0d = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
            let p1d = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
            let p2d = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
            let n = v3_normalize(v3_cross(v3_sub(p1d, p0d), v3_sub(p2d, p0d)));

            for &nf in &[n[0] as f32, n[1] as f32, n[2] as f32] {
                out.extend_from_slice(&nf.to_le_bytes());
            }
            for v in [p0, p1, p2] {
                for c in v {
                    out.extend_from_slice(&c.to_le_bytes());
                }
            }
            out.extend_from_slice(&0u16.to_le_bytes());
        }
    }

    out
}

/// Export `items` into Wavefront `.obj` format supporting named objects (`o <name>`),
/// mesh vertices/normals/UVs/faces (`v`, `vn`, `vt`, `f`), and 3D polyline curves (`l`).
pub fn export_obj(items: &[RenderItem]) -> String {
    let mut out = String::from("# CEROS Wavefront OBJ Export\n");
    let mut v_offset = 0usize;
    let mut vt_offset = 0usize;
    let mut vn_offset = 0usize;

    for (idx, item) in items.iter().enumerate() {
        let has_mesh = item
            .mesh
            .as_ref()
            .map(|m| m.vertex_count() > 0)
            .unwrap_or(false);
        let has_curve = item
            .curve
            .as_ref()
            .map(|c| c.positions.len() >= 6)
            .unwrap_or(false);

        if !has_mesh && !has_curve {
            continue;
        }

        let obj_name = sanitize_obj_name(&item.name, idx);
        let _ = writeln!(out, "o {obj_name}");

        if let Some(mesh) = &item.mesh {
            let nv = mesh.vertex_count();
            if nv > 0 {
                let has_uvs = mesh.uvs.len() == nv * 2;
                let has_normals = mesh.normals.len() == nv * 3;

                for c in mesh.positions.chunks_exact(3) {
                    let _ = writeln!(
                        out,
                        "v {} {} {}",
                        fmt_obj_f32(c[0]),
                        fmt_obj_f32(c[1]),
                        fmt_obj_f32(c[2])
                    );
                }

                if has_uvs {
                    for c in mesh.uvs.chunks_exact(2) {
                        let _ = writeln!(out, "vt {} {}", fmt_obj_f32(c[0]), fmt_obj_f32(c[1]));
                    }
                }

                if has_normals {
                    for c in mesh.normals.chunks_exact(3) {
                        let _ = writeln!(
                            out,
                            "vn {} {} {}",
                            fmt_obj_f32(c[0]),
                            fmt_obj_f32(c[1]),
                            fmt_obj_f32(c[2])
                        );
                    }
                }

                for tri in mesh.indices.chunks_exact(3) {
                    let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                    if i0 >= nv || i1 >= nv || i2 >= nv {
                        continue;
                    }
                    let (v0, v1, v2) = (v_offset + i0 + 1, v_offset + i1 + 1, v_offset + i2 + 1);
                    match (has_uvs, has_normals) {
                        (true, true) => {
                            let (t0, t1, t2) =
                                (vt_offset + i0 + 1, vt_offset + i1 + 1, vt_offset + i2 + 1);
                            let (n0, n1, n2) =
                                (vn_offset + i0 + 1, vn_offset + i1 + 1, vn_offset + i2 + 1);
                            let _ = writeln!(out, "f {v0}/{t0}/{n0} {v1}/{t1}/{n1} {v2}/{t2}/{n2}");
                        }
                        (false, true) => {
                            let (n0, n1, n2) =
                                (vn_offset + i0 + 1, vn_offset + i1 + 1, vn_offset + i2 + 1);
                            let _ = writeln!(out, "f {v0}//{n0} {v1}//{n1} {v2}//{n2}");
                        }
                        (true, false) => {
                            let (t0, t1, t2) =
                                (vt_offset + i0 + 1, vt_offset + i1 + 1, vt_offset + i2 + 1);
                            let _ = writeln!(out, "f {v0}/{t0} {v1}/{t1} {v2}/{t2}");
                        }
                        (false, false) => {
                            let _ = writeln!(out, "f {v0} {v1} {v2}");
                        }
                    }
                }

                v_offset += nv;
                if has_uvs {
                    vt_offset += nv;
                }
                if has_normals {
                    vn_offset += nv;
                }
            }
        }

        if let Some(curve) = &item.curve {
            let nc = curve.positions.len() / 3;
            if nc >= 2 {
                for c in curve.positions.chunks_exact(3) {
                    let _ = writeln!(
                        out,
                        "v {} {} {}",
                        fmt_obj_f32(c[0]),
                        fmt_obj_f32(c[1]),
                        fmt_obj_f32(c[2])
                    );
                }
                out.push('l');
                for k in 0..nc {
                    let _ = write!(out, " {}", v_offset + k + 1);
                }
                out.push('\n');
                v_offset += nc;
            }
        }
    }

    out
}

fn sanitize_obj_name(raw: &str, fallback_idx: usize) -> String {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return format!("object_{fallback_idx}");
    }
    trimmed
        .chars()
        .map(|c| {
            if c.is_whitespace() || c.is_control() {
                '_'
            } else {
                c
            }
        })
        .collect()
}

#[inline]
fn fmt_obj_f32(v: f32) -> String {
    let v = if !v.is_finite() || v.abs() < 1e-12 {
        0.0
    } else {
        v
    };
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-0" {
        "0".to_string()
    } else {
        s.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ceros_core::{MeshData, PolylineData};

    fn sample_quad_prism() -> MeshData {
        // Simple 4-vertex tetrahedron in Z-up:
        // v0=(0,0,0), v1=(10,0,0), v2=(0,20,0), v3=(0,0,30)
        MeshData {
            positions: vec![
                0.0, 0.0, 0.0, // v0
                10.0, 0.0, 0.0, // v1
                0.0, 20.0, 0.0, // v2
                0.0, 0.0, 30.0, // v3
            ],
            normals: vec![
                -0.57735026, -0.57735026, -0.57735026,
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0,
            ],
            uvs: vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            indices: vec![
                0, 2, 1, // bottom (-Z)
                0, 1, 3, // front (-Y)
                1, 2, 3, // slanted (+X,+Y,+Z)
                2, 0, 3, // left (-X)
            ],
        }
    }

    #[test]
    fn glb_export_has_valid_headers_alignment_json_and_z_up_to_y_up_conversion() {
        let item = RenderItem::from_mesh("TetraPart", sample_quad_prism(), [255, 128, 0])
            .with_material(0.35, 0.6);

        // Scale millimeters to meters (`0.001`)
        let glb = export_glb(&[item], 0.001);
        assert!(glb.len() >= 28);
        assert_eq!(glb.len() % 4, 0, "GLB total length must be 4-byte aligned");

        let magic = u32::from_le_bytes(glb[0..4].try_into().unwrap());
        let version = u32::from_le_bytes(glb[4..8].try_into().unwrap());
        let total_len = u32::from_le_bytes(glb[8..12].try_into().unwrap()) as usize;
        assert_eq!(magic, 0x4654_6C67);
        assert_eq!(version, 2);
        assert_eq!(total_len, glb.len());

        // Chunk 0: JSON
        let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let json_type = u32::from_le_bytes(glb[16..20].try_into().unwrap());
        assert_eq!(json_len % 4, 0, "JSON chunk must be 4-byte aligned");
        assert_eq!(json_type, 0x4E4F_534A);
        let json_slice = &glb[20..20 + json_len];
        // Any trailing padding bytes after `}` must be `0x20` (ASCII space)
        for &b in json_slice.iter().rev().take_while(|&&b| b != b'}') {
            assert_eq!(b, 0x20, "JSON chunk padding must be 0x20");
        }

        let parsed: Value = serde_json::from_slice(json_slice).expect("valid glTF 2.0 JSON");
        assert_eq!(parsed["asset"]["version"], "2.0");
        assert_eq!(parsed["nodes"][0]["name"], "TetraPart");
        assert_eq!(parsed["meshes"][0]["name"], "TetraPart");

        // Verify PBR material factors
        let pbr = &parsed["materials"][0]["pbrMetallicRoughness"];
        assert!((pbr["metallicFactor"].as_f64().unwrap() - 0.35).abs() < 1e-5);
        assert!((pbr["roughnessFactor"].as_f64().unwrap() - 0.6).abs() < 1e-5);
        let base_col = pbr["baseColorFactor"].as_array().unwrap();
        assert!((base_col[0].as_f64().unwrap() - 1.0).abs() < 1e-5);
        assert!((base_col[1].as_f64().unwrap() - 0.21586).abs() < 1e-3); // linear sRGB of 128/255
        assert_eq!(base_col[2].as_f64().unwrap(), 0.0);

        // Verify Z-up `(x, y, z)` -> glTF Y-up `(x, z, -y)` * `0.001`:
        // Input X in `[0, 10]`, Y in `[0, 20]`, Z in `[0, 30]`
        // => glTF X in `[0, 0.01]`, Y in `[0, 0.03]`, Z in `[-0.02, 0.0]`
        let pos_acc = &parsed["accessors"][0];
        let pos_min = pos_acc["min"].as_array().unwrap();
        let pos_max = pos_acc["max"].as_array().unwrap();
        assert!((pos_min[0].as_f64().unwrap() - 0.0).abs() < 1e-6);
        assert!((pos_max[0].as_f64().unwrap() - 0.01).abs() < 1e-6);
        assert!((pos_min[1].as_f64().unwrap() - 0.0).abs() < 1e-6);
        assert!((pos_max[1].as_f64().unwrap() - 0.03).abs() < 1e-6);
        assert!((pos_min[2].as_f64().unwrap() - (-0.02)).abs() < 1e-6);
        assert!((pos_max[2].as_f64().unwrap() - 0.0).abs() < 1e-6);

        // Chunk 1: BIN
        let bin_header = 20 + json_len;
        let bin_len = u32::from_le_bytes(glb[bin_header..bin_header + 4].try_into().unwrap()) as usize;
        let bin_type = u32::from_le_bytes(glb[bin_header + 4..bin_header + 8].try_into().unwrap());
        assert_eq!(bin_len % 4, 0, "BIN chunk must be 4-byte aligned");
        assert_eq!(bin_type, 0x004E_4942);
        assert_eq!(bin_header + 8 + bin_len, glb.len());
        assert_eq!(parsed["buffers"][0]["byteLength"].as_u64().unwrap() as usize, bin_len);

        // Empty scene GLB should also be valid and 4-byte aligned
        let empty_glb = export_glb(&[], 1.0);
        assert_eq!(empty_glb.len() % 4, 0);
        assert_eq!(
            u32::from_le_bytes(empty_glb[0..4].try_into().unwrap()),
            0x4654_6C67
        );
    }

    #[test]
    fn stl_export_matches_binary_layout_and_triangle_count() {
        let a = RenderItem::from_mesh("PartA", sample_quad_prism(), [180, 180, 180]);
        let b = RenderItem::from_mesh("PartB", sample_quad_prism(), [120, 160, 200]);

        let stl = export_stl(&[a, b]);
        // 2 tetrahedra x 4 triangles = 8 triangles -> 84 + 8 * 50 = 484 bytes
        assert_eq!(stl.len(), 84 + 8 * 50);
        assert!(!stl[0..5].eq_ignore_ascii_case(b"solid"));
        let tri_count = u32::from_le_bytes(stl[80..84].try_into().unwrap());
        assert_eq!(tri_count, 8);

        // Verify first facet normal is unit length (0, 0, -1) for bottom face `(0,0,0),(0,20,0),(10,0,0)`
        let nx = f32::from_le_bytes(stl[84..88].try_into().unwrap());
        let ny = f32::from_le_bytes(stl[88..92].try_into().unwrap());
        let nz = f32::from_le_bytes(stl[92..96].try_into().unwrap());
        assert!((nx.abs() + ny.abs()) < 1e-6);
        assert!((nz - (-1.0)).abs() < 1e-6);
    }

    #[test]
    fn obj_export_supports_multiple_named_meshes_and_3d_curves() {
        let part1 = RenderItem::from_mesh("Vase Body", sample_quad_prism(), [100, 140, 180]);
        let bare_tri = MeshData {
            positions: vec![0.0, 0.0, 5.0, 2.0, 0.0, 5.0, 0.0, 2.0, 5.0],
            normals: Vec::new(),
            uvs: Vec::new(),
            indices: vec![0, 1, 2],
        };
        let part2 = RenderItem::from_mesh("CapPlate", bare_tri, [200, 200, 200]);
        let curve = RenderItem::from_curve(
            "ProfileCurve",
            PolylineData {
                positions: vec![1.5, 0.0, 0.0, 2.25, 0.0, 2.5, 1.8, 0.0, 5.0],
            },
            [40, 40, 40],
        );

        let obj = export_obj(&[part1, part2, curve]);
        assert!(obj.contains("o Vase_Body\n"));
        assert!(obj.contains("f 1/1/1 3/3/3 2/2/2\n"));
        assert!(obj.contains("o CapPlate\n"));
        // CapPlate vertices start after Vase_Body's 4 vertices -> 1-based indices 5, 6, 7 (no vt/vn)
        assert!(obj.contains("f 5 6 7\n"));
        assert!(obj.contains("o ProfileCurve\n"));
        // ProfileCurve vertices start after 4 + 3 = 7 mesh vertices -> `l 8 9 10`
        assert!(obj.contains("l 8 9 10\n"));
    }

    #[test]
    fn glb_export_computes_unit_normals_when_mesh_normals_are_empty() {
        let mut mesh = sample_quad_prism();
        mesh.normals.clear();
        mesh.uvs.clear();
        let item = RenderItem::from_mesh("NoNormalsMesh", mesh, [100, 150, 200]);
        let glb = export_glb(&[item], 1.0);
        let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let parsed: Value = serde_json::from_slice(&glb[20..20 + json_len]).unwrap();
        let norm_bv = &parsed["bufferViews"][1];
        let offset = norm_bv["byteOffset"].as_u64().unwrap() as usize;
        let length = norm_bv["byteLength"].as_u64().unwrap() as usize;
        assert_eq!(length, 4 * 12);
        let bin_start = 20 + json_len + 8;
        let norm_bytes = &glb[bin_start + offset..bin_start + offset + length];
        for c in norm_bytes.chunks_exact(12) {
            let nx = f32::from_le_bytes(c[0..4].try_into().unwrap());
            let ny = f32::from_le_bytes(c[4..8].try_into().unwrap());
            let nz = f32::from_le_bytes(c[8..12].try_into().unwrap());
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            assert!((len - 1.0).abs() < 1e-4, "expected unit glTF normal, got len={len}");
        }
    }
}
