//! Integration tests for STEP AP214 export (`export_step`), openNURBS topology & binary
//! serialization (`brep_topology`, `encode_on_brep`, `crc32`), closest-point & minimum distance,
//! `ModelObject::to_render_item` -> PNG/SVG/mesh export, and the deterministic craftsmanship &
//! assembly linter (`lint_objects`).

use std::str::FromStr;

use ceros_brep::{
    boolean_solids, brep_closest_point, brep_topology, crc32, curve_through, draw_blueprint_svg,
    encode_on_brep, export_glb, export_obj, export_step, export_stl, lint_objects,
    minimum_distance, object_distance, object_probe, parse_color_str, render_png, BooleanOp,
    ExportStepOptions, ModelObject, NurbsCurve, NurbsSurface, ObjectAttributes, PolySurface,
    RelationKind, StepUnit, ViewKind,
};
use ceros_core::arc::make_circular_arc;
use ceros_core::construct::{box_from_bounds, line_curve, plane_surface, sphere_surface, Plane};
use ceros_core::geom2d::Region;
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::vec::{distance, Vec3};

const TOL: f64 = 1e-3;

fn make_box_obj(id: &str, name: &str, min: Vec3, max: Vec3) -> ModelObject {
    let faces: Vec<NurbsSurface> = box_from_bounds(min, max)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("{id}-f{i}"), s).unwrap())
        .collect();
    let mut ps = PolySurface::new(id, faces).unwrap();
    ps.attributes = ObjectAttributes {
        name: Some(name.to_string()),
        color: parse_color_str("steel"),
        metallic: 0.35,
        roughness: 0.30,
        ..ObjectAttributes::default()
    };
    ModelObject::PolySurface(ps)
}

fn is_valid_step_real_token(tok: &str) -> bool {
    let s = tok.trim();
    let s = s.strip_prefix('-').unwrap_or(s);
    let (mantissa, exp_ok) = if let Some((m, e)) = s.split_once('E') {
        let e = e.strip_prefix('-').unwrap_or(e);
        (m, !e.is_empty() && e.chars().all(|c| c.is_ascii_digit()))
    } else {
        (s, true)
    };
    if !exp_ok {
        return false;
    }
    let Some((int_part, frac_part)) = mantissa.split_once('.') else {
        return false;
    };
    !int_part.is_empty()
        && int_part.chars().all(|c| c.is_ascii_digit())
        && frac_part.chars().all(|c| c.is_ascii_digit())
}

#[test]
fn step_export_covers_solids_voids_open_shells_curves_units_and_part21_reals() {
    assert_eq!(StepUnit::from_str("mm").unwrap(), StepUnit::Mm);
    assert_eq!(StepUnit::from_str("INCH").unwrap(), StepUnit::Inch);
    assert!((StepUnit::Inch.as_meters() - 0.0254).abs() < 1e-12);

    // 1. Closed solid box + open planar sheet + rational circle curve
    let box_obj = make_box_obj("box1", "Main Housing", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let mut sheet =
        NurbsSurface::new("sheet1", plane_surface(&Plane::world_xy(), 5.0, 5.0).unwrap()).unwrap();
    sheet.attributes.name = Some(" Plate 'α' ".to_string());

    let circ_data = make_circular_arc(
        [0.0, 0.0, 12.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        3.0,
        std::f64::consts::TAU,
    )
    .unwrap();
    let mut circ = NurbsCurve::new("circ1", circ_data).unwrap();
    circ.attributes.name = Some("TopRing".to_string());

    let opts = ExportStepOptions {
        tolerance: 1e-4,
        unit: StepUnit::Inch,
        name: "ceros_assy".to_string(),
    };
    let (step_text, warnings) = export_step(
        &[box_obj.clone(), ModelObject::Surface(sheet), ModelObject::Curve(circ)],
        &opts,
    );
    assert!(warnings.is_empty(), "unexpected STEP warnings: {warnings:?}");
    assert!(step_text.starts_with("ISO-10303-21;\nHEADER;\n"));
    assert!(step_text.contains("FILE_DESCRIPTION(('CEROS model'),'2;1');"));
    assert!(step_text.contains("'CEROS','CEROS'"));
    assert!(step_text.contains("AUTOMOTIVE_DESIGN"));
    assert!(step_text.contains("CONVERSION_BASED_UNIT('INCH'"));
    assert!(step_text.contains("MANIFOLD_SOLID_BREP('Main Housing'"));
    assert!(step_text.contains("SHELL_BASED_SURFACE_MODEL(' Plate ''\\X2\\03B1\\X0\\'' '"));
    assert!(step_text.contains("GEOMETRIC_CURVE_SET"));
    assert!(step_text.contains("RATIONAL_B_SPLINE_CURVE"));
    assert!(step_text.contains("SHAPE_REPRESENTATION_RELATIONSHIP"));

    // Verify every CARTESIAN_POINT real literal follows ISO 10303-21 lexical rules.
    let mut checked_pts = 0usize;
    for line in step_text.lines() {
        if let Some(pos) = line.find("CARTESIAN_POINT('',(") {
            let rest = &line[(pos + "CARTESIAN_POINT('',(".len())..];
            let coords = rest.split("))").next().unwrap();
            for tok in coords.split(',') {
                assert!(
                    is_valid_step_real_token(tok),
                    "invalid STEP REAL token '{tok}' in line: {line}"
                );
                checked_pts += 1;
            }
        }
    }
    assert!(checked_pts >= 24);

    // 2. Hollow sphere -> BREP_WITH_VOIDS
    let mut pl = Plane::world_xy();
    let outer = vec![NurbsSurface::new("o", sphere_surface(&pl, 5.0).unwrap()).unwrap()];
    pl.origin = [0.0, 0.0, 0.0];
    let inner = vec![NurbsSurface::new("i", sphere_surface(&pl, 2.5).unwrap()).unwrap()];
    let hollow_faces = boolean_solids(&outer, &inner, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);
    let hollow_obj =
        ModelObject::PolySurface(PolySurface::new("hollow", hollow_faces).unwrap());
    let (void_step, void_warn) = export_step(&[hollow_obj], &ExportStepOptions::default());
    assert!(void_warn.is_empty());
    assert!(void_step.contains("BREP_WITH_VOIDS("));
    assert!(void_step.contains("ORIENTED_CLOSED_SHELL('',*,#"));
}

#[test]
fn opennurbs_brep_topology_and_binary_archive_encoding() {
    let box_faces: Vec<NurbsSurface> = box_from_bounds([0.0, 0.0, 0.0], [4.0, 5.0, 6.0])
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("f{i}"), s).unwrap())
        .collect();

    let topo = brep_topology(&box_faces, TOL, true);
    assert_eq!(topo.faces.len(), 6);
    assert_eq!(topo.loops.len(), 6);
    assert_eq!(topo.vertices.len(), 8);
    assert_eq!(topo.edges.len(), 12);
    assert_eq!(topo.trims.len(), 24);

    let bin = encode_on_brep(&topo);
    assert!(bin.len() > 256);
    let c1 = crc32(&bin, 0);
    let c2 = crc32(&encode_on_brep(&topo), 0);
    assert_eq!(c1, c2);
    assert_ne!(c1, 0);
}

#[test]
fn minimum_distance_and_trimmed_brep_closest_point() {
    let mut pl1 = Plane::world_xy();
    pl1.origin = [0.0, 0.0, 0.0];
    let s1 = ModelObject::Surface(
        NurbsSurface::new("s1", sphere_surface(&pl1, 2.0).unwrap()).unwrap(),
    );
    let mut pl2 = Plane::world_xy();
    pl2.origin = [10.0, 0.0, 0.0];
    let s2 = ModelObject::Surface(
        NurbsSurface::new("s2", sphere_surface(&pl2, 3.0).unwrap()).unwrap(),
    );

    let (d, p1, p2) = object_distance(&s1, &s2, TOL);
    assert!((d - 5.0).abs() < 1e-3, "expected gap 5.0, got {d}");
    assert!(distance(p1, [2.0, 0.0, 0.0]) < 1e-2);
    assert!(distance(p2, [7.0, 0.0, 0.0]) < 1e-2);

    // Probe API directly with a curve
    let crv = ModelObject::Curve(
        curve_through("c1", &[[0.0, 8.0, 0.0], [10.0, 8.0, 0.0], [20.0, 8.0, 0.0]]).unwrap(),
    );
    let (dc, ha, hb) = minimum_distance(&object_probe(&s1, TOL), &object_probe(&crv, TOL));
    assert!((dc - 6.0).abs() < 1e-3);
    assert!(distance(ha.point, [0.0, 2.0, 0.0]) < 1e-2);
    assert!(distance(hb.point, [0.0, 8.0, 0.0]) < 1e-2);

    // Trimmed planar surface [0, 10] x [0, 10] with central hole [3, 7] x [3, 7]:
    // closest point to [5, 5, 0] (inside the trimmed-out hole!) must snap to the hole boundary (d = 2.0).
    let mut plate =
        NurbsSurface::new("plate", plane_surface(&Plane::world_xy(), 10.0, 10.0).unwrap()).unwrap();
    let [u0, u1] = plate.domain_u();
    let [v0, v1] = plate.domain_v();
    let u = |f: f64| u0 + (u1 - u0) * f;
    let v = |f: f64| v0 + (v1 - v0) * f;
    plate.trim = Some(Region {
        outer: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
        holes: vec![vec![
            [u(0.3), v(0.3)],
            [u(0.3), v(0.7)],
            [u(0.7), v(0.7)],
            [u(0.7), v(0.3)],
        ]],
    });
    let (cp, _uv, fi, nrm) = brep_closest_point(&[plate], [5.0, 5.0, 0.0], TOL).unwrap();
    assert_eq!(fi, 0);
    assert!((distance(cp, [5.0, 5.0, 0.0]) - 2.0).abs() < 1e-3);
    assert!((nrm[2].abs() - 1.0).abs() < 1e-6);
}

#[test]
fn model_object_serde_render_png_blueprint_svg_and_mesh_exports() {
    let box_obj = make_box_obj("housing", "Housing", [0.0, 0.0, 0.0], [12.0, 8.0, 6.0]);
    let crv_obj = ModelObject::Curve(
        NurbsCurve::new("guide", line_curve([0.0, 0.0, 8.0], [12.0, 8.0, 8.0]).unwrap()).unwrap(),
    );

    // JSON serde round-trip
    let json = serde_json::to_string(&box_obj).unwrap();
    let decoded: ModelObject = serde_json::from_str(&json).unwrap();
    assert_eq!(decoded.id(), "housing");
    assert_eq!(decoded.kind(), "polysurface");
    assert_eq!(decoded.rhino_type_code(), 16);

    // RenderItem conversion -> PNG + Blueprint SVG + Mesh exports
    let item_box = box_obj.to_render_item(TOL);
    let item_crv = crv_obj.to_render_item(TOL);
    assert_eq!(
        item_box.edge_polylines.len(),
        12,
        "12 deduplicated non-seam B-Rep box edges"
    );
    let mesh = item_box.mesh.as_ref().unwrap();
    assert!(mesh.triangle_count() >= 12);
    assert_eq!(
        box_obj.mesh_surface(TessellateOptions::default()).unwrap().triangle_count(),
        mesh.triangle_count()
    );

    let png = render_png(&[item_box.clone(), item_crv.clone()], ViewKind::Perspective, 240, 180);
    assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
    assert!(png.len() > 500);

    let svg = draw_blueprint_svg(&[item_box.clone(), item_crv.clone()]);
    assert!(svg.contains("<svg"));
    assert!(svg.contains("</svg>"));

    // Mesh exports directly from RenderItem!
    let stl = export_stl(&[item_box.clone()]);
    assert_eq!(stl.len(), 84 + 50 * mesh.triangle_count());
    let obj_txt = export_obj(&[item_box.clone(), item_crv]);
    assert!(obj_txt.contains("o Housing"));
    let glb = export_glb(&[item_box], 0.001);
    assert_eq!(&glb[..4], b"glTF");
}

#[test]
fn lint_objects_detects_contact_intersecting_neargap_disjoint_open_shell_and_degenerate() {
    // 1. Clean Contact assembly: two flush 10x10x10 boxes at x = 10 -> ok = true, 0 errors, 0 warnings.
    let a = make_box_obj("part_a", "Base", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b_contact = make_box_obj("part_b", "Cap", [10.0, 0.0, 0.0], [20.0, 10.0, 10.0]);
    let rep_contact = lint_objects(&[a.clone(), b_contact], TOL);
    assert!(rep_contact.ok, "flush contact should pass: {}", rep_contact.summary);
    assert_eq!(rep_contact.error_count, 0);
    assert_eq!(rep_contact.warning_count, 0);
    assert_eq!(rep_contact.objects[0].status, "CLOSED_SOLID");
    assert!((rep_contact.objects[0].area.unwrap() - 600.0).abs() < 1e-2);
    assert!((rep_contact.objects[0].volume.unwrap() - 1000.0).abs() < 1e-2);
    assert_eq!(rep_contact.relations.len(), 1);
    assert_eq!(rep_contact.relations[0].relation, RelationKind::Contact);
    assert!(rep_contact.relations[0].distance <= TOL * 10.0);

    // 2. Volumetric penetration (overlapping boxes) -> Intersecting, ok = false, error_count = 1.
    let b_overlap = make_box_obj("part_overlap", "Overlap", [6.0, 2.0, 2.0], [16.0, 8.0, 8.0]);
    let rep_inter = lint_objects(&[a.clone(), b_overlap], TOL);
    assert!(!rep_inter.ok);
    assert_eq!(rep_inter.error_count, 1);
    assert_eq!(rep_inter.relations[0].relation, RelationKind::Intersecting);

    // 3. Orthogonal crossing beams (all beam endpoints protrude outside the other beam!) -> Intersecting!
    let beam_x = make_box_obj("beam_x", "BeamX", [-10.0, -1.0, -1.0], [10.0, 1.0, 1.0]);
    let beam_y = make_box_obj("beam_y", "BeamY", [-1.0, -10.0, -1.0], [1.0, 10.0, 1.0]);
    let rep_cross = lint_objects(&[beam_x, beam_y], TOL);
    assert!(!rep_cross.ok);
    assert_eq!(rep_cross.relations[0].relation, RelationKind::Intersecting);

    // 4. NearGap (0.15 mm floating gap on ~26 mm scene diagonal -> threshold ~0.52 mm) + Disjoint far part.
    let b_float = make_box_obj("part_float", "Floating", [10.15, 0.0, 0.0], [20.15, 10.0, 10.0]);
    let c_far = make_box_obj("part_far", "Far", [60.0, 0.0, 0.0], [70.0, 10.0, 10.0]);
    let rep_gap = lint_objects(&[a.clone(), b_float, c_far], TOL);
    assert!(rep_gap.ok, "NearGap is a warning, not an error");
    assert_eq!(rep_gap.error_count, 0);
    assert_eq!(rep_gap.warning_count, 1);
    let rel_ab = rep_gap
        .relations
        .iter()
        .find(|r| r.a == "part_a" && r.b == "part_float")
        .unwrap();
    assert_eq!(rel_ab.relation, RelationKind::NearGap);
    assert!((rel_ab.distance - 0.15).abs() < 1e-3);
    let rel_ac = rep_gap
        .relations
        .iter()
        .find(|r| r.a == "part_a" && r.b == "part_far")
        .unwrap();
    assert_eq!(rel_ac.relation, RelationKind::Disjoint);
    assert!((rel_ac.distance - 50.0).abs() < 1e-2);

    // 5. OPEN_SHELL warning on a 5-face uncapped box + DEGENERATE error on a tiny collapsed curve.
    let mut five_faces: Vec<NurbsSurface> = box_from_bounds([0.0, 0.0, 0.0], [5.0, 5.0, 5.0])
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("u{i}"), s).unwrap())
        .collect();
    five_faces.pop(); // remove one face -> open 5-face polysurface!
    let open_box = ModelObject::PolySurface(PolySurface::new("open_box", five_faces).unwrap());

    let tiny_curve = ModelObject::Curve(
        NurbsCurve::new("tiny", line_curve([0.0, 0.0, 0.0], [1e-7, 0.0, 0.0]).unwrap()).unwrap(),
    );
    let rep_mixed = lint_objects(&[open_box, tiny_curve], TOL);
    assert!(!rep_mixed.ok);
    assert_eq!(rep_mixed.error_count, 1);
    assert_eq!(rep_mixed.warning_count, 1);
    assert_eq!(rep_mixed.objects[0].status, "OPEN_SHELL");
    assert!(!rep_mixed.objects[0].closed);
    assert!(rep_mixed.objects[0].naked_edges > 0);
    assert_eq!(rep_mixed.objects[1].status, "DEGENERATE");
}
