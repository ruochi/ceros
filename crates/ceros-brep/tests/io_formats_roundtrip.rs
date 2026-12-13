use std::f64::consts::PI;
use std::process::Command;

use ceros_brep::ceros_core::{
    box_from_bounds, closed_volume_outward, curve_length, cylinder_surfaces, make_circle,
    plane_surface, polyline_curve, sphere_surface, surface_area, surfaces_area, Plane, Region,
};
use ceros_brep::export_3mf::export_3mf;
use ceros_brep::import_cad::{import_obj, import_step, import_stl};
use ceros_brep::threedm::{export_3dm, import_3dm};
use ceros_brep::{
    boolean_solids, draw_blueprint_svg, export_obj, export_step, export_stl, is_closed_solid,
    BooleanOp, ExportStepOptions, ModelObject, NurbsCurve, NurbsSurface, ObjectAttributes,
    PolySurface, StepUnit,
};
use miniz_oxide::inflate::decompress_to_vec;

const TOL: f64 = 1e-3;

fn make_box_faces(min: [f64; 3], max: [f64; 3]) -> Vec<NurbsSurface> {
    box_from_bounds(min, max)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, d)| NurbsSurface::new(format!("box_f_{i}"), d).unwrap())
        .collect()
}

fn make_cyl_faces(origin: [f64; 3], radius: f64, height: f64) -> Vec<NurbsSurface> {
    let pl = Plane::world_xy().with_origin(origin);
    cylinder_surfaces(&pl, height, radius, true)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, d)| NurbsSurface::new(format!("cyl_f_{i}"), d).unwrap())
        .collect()
}

fn solid_volume(obj: &ModelObject) -> f64 {
    let faces = obj.faces().unwrap();
    let pairs: Vec<_> = faces
        .iter()
        .map(|s| (&s.data, s.trim.as_ref()))
        .collect();
    closed_volume_outward(&pairs).value.abs()
}

fn object_area(obj: &ModelObject) -> f64 {
    let faces = obj.faces().unwrap();
    let pairs: Vec<_> = faces
        .iter()
        .map(|s| (&s.data, s.trim.as_ref()))
        .collect();
    surfaces_area(&pairs).value
}

// ============================================================================
// 1. SVG Blueprint Acceleration & Path Chaining Size Test
// ============================================================================

#[test]
fn svg_flange_blueprint_uses_compact_chained_paths_under_150kb() {
    // Build a realistic multi-hole circular flange: outer disk (R=30, H=8) minus center bore (R=12)
    // minus 6 bolt holes (R=3.2 at bolt circle R=21).
    let mut flange = make_cyl_faces([0.0, 0.0, 0.0], 30.0, 8.0);
    let bore = make_cyl_faces([0.0, 0.0, -1.0], 12.0, 10.0);
    flange = boolean_solids(&flange, &bore, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);

    for k in 0..6 {
        let ang = (k as f64) * PI / 3.0;
        let hole = make_cyl_faces([21.0 * ang.cos(), 21.0 * ang.sin(), -1.0], 3.2, 10.0);
        flange = boolean_solids(&flange, &hole, BooleanOp::Difference, TOL)
            .unwrap()
            .remove(0);
    }

    let mut poly = PolySurface::new("flange", flange).unwrap();
    poly.attributes.name = Some("6-Bolt Flange".to_string());
    let obj = ModelObject::PolySurface(poly);
    let item = obj.to_render_item(TOL);

    let svg = draw_blueprint_svg(&[item]);
    assert!(svg.contains(r#"<path class="vis" d="M "#));
    assert!(svg.contains(r#"<path class="hid" d="M "#));
    assert!(svg.contains("6-Bolt Flange"));
    assert!(
        svg.len() < 150_000,
        "expected flange blueprint SVG under 150 KB, got {} bytes",
        svg.len()
    );
}

// ============================================================================
// 2. Pure-Rust .3mf PKZIP + XML Exporter Verification
// ============================================================================

#[test]
fn export_3mf_writes_valid_pkzip_deflate_archive_and_welded_3mf_xml() {
    let mut b1 = PolySurface::new("b1", make_box_faces([0.0, 0.0, 0.0], [10.0, 20.0, 30.0])).unwrap();
    b1.attributes.name = Some("BaseBlock".to_string());
    b1.attributes.color = Some([0x48, 0x7E, 0xB0]);

    let mut b2 = PolySurface::new("b2", make_box_faces([15.0, 0.0, 0.0], [25.0, 10.0, 10.0])).unwrap();
    b2.attributes.name = Some("SideCube".to_string());
    b2.attributes.color = Some([0xD6, 0x3A, 0x2F]);

    let items = vec![
        ModelObject::PolySurface(b1).to_render_item(TOL),
        ModelObject::PolySurface(b2).to_render_item(TOL),
    ];

    let zip_bytes = export_3mf(&items, StepUnit::Mm);
    assert!(zip_bytes.starts_with(&0x0403_4B50u32.to_le_bytes()));

    // Verify EOCD at end of buffer and walk all local headers + raw Deflate streams + CRCs in Rust.
    let eocd_pos = zip_bytes.len() - 22;
    assert_eq!(
        u32::from_le_bytes(zip_bytes[eocd_pos..eocd_pos + 4].try_into().unwrap()),
        0x0605_4B50
    );
    let entry_count =
        u16::from_le_bytes(zip_bytes[eocd_pos + 8..eocd_pos + 10].try_into().unwrap()) as usize;
    assert_eq!(entry_count, 3);
    let cd_offset =
        u32::from_le_bytes(zip_bytes[eocd_pos + 16..eocd_pos + 20].try_into().unwrap()) as usize;
    assert_eq!(
        u32::from_le_bytes(zip_bytes[cd_offset..cd_offset + 4].try_into().unwrap()),
        0x0201_4B50
    );

    let mut pos = 0usize;
    let mut files = std::collections::HashMap::new();
    for _ in 0..entry_count {
        assert_eq!(
            u32::from_le_bytes(zip_bytes[pos..pos + 4].try_into().unwrap()),
            0x0403_4B50
        );
        let method = u16::from_le_bytes(zip_bytes[pos + 8..pos + 10].try_into().unwrap());
        assert_eq!(method, 8, "expected raw Deflate method 8");
        let expected_crc = u32::from_le_bytes(zip_bytes[pos + 14..pos + 18].try_into().unwrap());
        let comp_size =
            u32::from_le_bytes(zip_bytes[pos + 18..pos + 22].try_into().unwrap()) as usize;
        let uncomp_size =
            u32::from_le_bytes(zip_bytes[pos + 22..pos + 26].try_into().unwrap()) as usize;
        let name_len =
            u16::from_le_bytes(zip_bytes[pos + 26..pos + 28].try_into().unwrap()) as usize;
        let extra_len =
            u16::from_le_bytes(zip_bytes[pos + 28..pos + 30].try_into().unwrap()) as usize;

        let name =
            std::str::from_utf8(&zip_bytes[pos + 30..pos + 30 + name_len]).unwrap().to_string();
        let data_start = pos + 30 + name_len + extra_len;
        let raw = decompress_to_vec(&zip_bytes[data_start..data_start + comp_size])
            .expect("valid raw deflate stream");
        assert_eq!(raw.len(), uncomp_size);
        assert_eq!(ceros_brep::crc32(&raw, 0), expected_crc, "ZIP CRC32 mismatch for {name}");
        files.insert(name, String::from_utf8(raw).unwrap());
        pos = data_start + comp_size;
    }
    assert_eq!(pos, cd_offset);

    assert!(files.contains_key("[Content_Types].xml"));
    assert!(files.contains_key("_rels/.rels"));
    let model = &files["3D/3dmodel.model"];
    assert!(model.contains(r#"unit="millimeter""#));
    assert!(model.contains(r##"displaycolor="#487EB0FF""##));
    assert!(model.contains(r##"displaycolor="#D63A2FFF""##));
    assert!(model.contains(r#"<object id="2" name="BaseBlock" type="model" pid="1" pindex="0">"#));
    assert!(model.contains(r#"<object id="3" name="SideCube" type="model" pid="1" pindex="1">"#));
    // Two welded boxes -> 8 + 8 = 16 unique `<vertex ` elements and 12 + 12 = 24 `<triangle ` elements!
    assert_eq!(model.matches("<vertex ").count(), 16);
    assert_eq!(model.matches("<triangle ").count(), 24);
    assert_eq!(model.matches("<item objectid=").count(), 2);

    // Verify with Python's `zipfile` + `xml.etree.ElementTree` as an independent third-party check.
    let tmp_path = std::env::temp_dir().join(format!("ceros_test_{}.3mf", std::process::id()));
    std::fs::write(&tmp_path, &zip_bytes).unwrap();
    let py = Command::new("python3")
        .arg("-c")
        .arg(
            r#"
import sys, zipfile, xml.etree.ElementTree as ET
with zipfile.ZipFile(sys.argv[1], 'r') as z:
    assert z.testzip() is None
    for p in ['[Content_Types].xml', '_rels/.rels', '3D/3dmodel.model']:
        ET.fromstring(z.read(p))
"#,
        )
        .arg(&tmp_path)
        .output();
    let _ = std::fs::remove_file(&tmp_path);
    if let Ok(out) = py {
        assert!(
            out.status.success(),
            "python3 zipfile validation failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
}

// ============================================================================
// 3. Binary & ASCII .stl and Wavefront .obj Importer Round-Trips
// ============================================================================

#[test]
fn stl_importer_merges_coplanar_triangles_into_clean_brep_faces_for_binary_and_ascii() {
    // 1. Binary STL box (12 triangles -> merged into clean 6-face closed PolySurface!)
    let box_obj = ModelObject::PolySurface(
        PolySurface::new("box", make_box_faces([0.0, 0.0, 0.0], [10.0, 20.0, 30.0])).unwrap(),
    );
    let stl_bytes = export_stl(&[box_obj.to_render_item(TOL)]);
    let rep = import_stl(&stl_bytes, Some("RecoveredBox"), TOL).unwrap();
    assert_eq!(rep.objects.len(), 1);
    let rec = &rep.objects[0];
    assert_eq!(rec.attributes().name.as_deref(), Some("RecoveredBox"));
    let rec_faces = rec.faces().unwrap();
    assert_eq!(
        rec_faces.len(),
        6,
        "12 coplanar STL box triangles should merge into 6 planar NURBS faces"
    );
    assert!(is_closed_solid(&rec_faces, TOL));
    assert!((solid_volume(rec) - 6000.0).abs() < 1.0);
    assert!((object_area(rec) - 2200.0).abs() < 1.0);

    // 2. Binary STL L-bracket (boolean difference of two boxes -> 8 planar faces!)
    let outer = make_box_faces([0.0, 0.0, 0.0], [20.0, 10.0, 20.0]);
    let notch = make_box_faces([8.0, -1.0, 8.0], [22.0, 11.0, 22.0]);
    let bracket_faces = boolean_solids(&outer, &notch, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);
    let bracket_obj = ModelObject::PolySurface(PolySurface::new("bracket", bracket_faces).unwrap());
    let expected_vol = solid_volume(&bracket_obj);
    let bracket_stl = export_stl(&[bracket_obj.to_render_item(TOL)]);
    let bracket_rep = import_stl(&bracket_stl, Some("Bracket"), TOL).unwrap();
    let rec_bracket_faces = bracket_rep.objects[0].faces().unwrap();
    assert_eq!(
        rec_bracket_faces.len(),
        8,
        "STL L-bracket should merge into 8 planar B-Rep faces"
    );
    assert!(is_closed_solid(&rec_bracket_faces, TOL));
    assert!((solid_volume(&bracket_rep.objects[0]) - expected_vol).abs() < 2.0);

    // 3. ASCII STL auto-detection (hand-crafted ASCII tetrahedron with volume 10*10*10 / 6 = 166.6667)
    let ascii_stl = "\
solid tetra
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 0 10 0
      vertex 10 0 0
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 10 0 0
      vertex 0 0 10
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 0 10
      vertex 0 10 0
    endloop
  endfacet
  facet normal 0.57735 0.57735 0.57735
    outer loop
      vertex 10 0 0
      vertex 0 10 0
      vertex 0 0 10
    endloop
  endfacet
endsolid tetra
";
    let ascii_rep = import_stl(ascii_stl.as_bytes(), Some("Tetra"), TOL).unwrap();
    assert_eq!(ascii_rep.objects.len(), 1);
    let tfaces = ascii_rep.objects[0].faces().unwrap();
    assert_eq!(tfaces.len(), 4);
    assert!(is_closed_solid(&tfaces, TOL));
    assert!((solid_volume(&ascii_rep.objects[0]) - (1000.0 / 6.0)).abs() < 0.5);
}

#[test]
fn obj_importer_parses_quads_triangles_ngons_and_3d_polyline_curves() {
    // Hand-crafted OBJ with a 6-quad closed box, a planar pentagon face, and a 3D polyline curve.
    let custom_obj = "\
# Test OBJ
o QuadBox
v 0 0 0
v 10 0 0
v 10 20 0
v 0 20 0
v 0 0 5
v 10 0 5
v 10 20 5
v 0 20 5
f 1 4 3 2
f 5 6 7 8
f 1 2 6 5
f 2 3 7 6
f 3 4 8 7
f 4 1 5 8

o PentaPlate
v 0 0 10
v 4 0 10
v 5 3 10
v 2 5 10
v -1 3 10
f 9 10 11 12 13

o RailCurve
v 0 0 0
v 0 0 10
v 10 0 10
l 14 15 16
";
    let rep = import_obj(custom_obj, TOL).unwrap();
    assert_eq!(rep.objects.len(), 3);

    assert_eq!(rep.objects[0].attributes().name.as_deref(), Some("QuadBox"));
    let box_faces = rep.objects[0].faces().unwrap();
    assert_eq!(box_faces.len(), 6);
    assert!(is_closed_solid(&box_faces, TOL));
    assert!((solid_volume(&rep.objects[0]) - 1000.0).abs() < 0.5);

    assert_eq!(rep.objects[1].attributes().name.as_deref(), Some("PentaPlate"));
    assert_eq!(rep.objects[1].faces().unwrap().len(), 1);

    match &rep.objects[2] {
        ModelObject::Curve(c) => {
            assert_eq!(c.attributes.name.as_deref(), Some("RailCurve"));
            assert!((curve_length(&c.data) - 20.0).abs() < 1e-6);
        }
        other => panic!("expected Curve, got {}", other.kind()),
    }

    // Also verify export_obj -> import_obj round-trip!
    let exported = export_obj(&[
        rep.objects[0].to_render_item(TOL),
        rep.objects[2].to_render_item(TOL),
    ]);
    let rt = import_obj(&exported, TOL).unwrap();
    assert_eq!(rt.objects.len(), 2);
    assert!((solid_volume(&rt.objects[0]) - 1000.0).abs() < 0.5);
}

// ============================================================================
// 4. STEP Importer: Full Ceros B-Rep Round-Trip + Analytic AP214 Primitives
// ============================================================================

#[test]
fn step_roundtrip_preserves_trimmed_boolean_solids_voids_spheres_and_curves() {
    // 1. Boolean block minus cylindrical through-hole (trimmed planar caps with circular holes + rational wall)
    let block = make_box_faces([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
    let hole = make_cyl_faces([10.0, 10.0, -1.0], 5.0, 12.0);
    let drilled_faces = boolean_solids(&block, &hole, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);
    let mut drilled = PolySurface::new("drilled", drilled_faces).unwrap();
    drilled.attributes.name = Some("DrilledBlock".to_string());
    let drilled_obj = ModelObject::PolySurface(drilled);
    let expected_drilled_vol = 20.0 * 20.0 * 10.0 - PI * 25.0 * 10.0;

    // 2. Hollow solid with internal void (`BREP_WITH_VOIDS`)
    let outer_box = make_box_faces([30.0, 0.0, 0.0], [50.0, 20.0, 20.0]);
    let inner_void = make_box_faces([35.0, 5.0, 5.0], [45.0, 15.0, 15.0]);
    let hollow_faces = boolean_solids(&outer_box, &inner_void, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);
    let mut hollow = PolySurface::new("hollow", hollow_faces).unwrap();
    hollow.attributes.name = Some("HollowCube".to_string());
    let hollow_obj = ModelObject::PolySurface(hollow);
    let expected_hollow_vol = 8000.0 - 1000.0;

    // 3. Exact rational NURBS sphere solid
    let sph_data = sphere_surface(&Plane::world_xy().with_origin([70.0, 10.0, 10.0]), 6.0).unwrap();
    let mut sph = NurbsSurface::new("sphere", sph_data).unwrap();
    sph.attributes.name = Some("RationalSphere".to_string());
    let sph_obj = ModelObject::Surface(sph);
    let expected_sph_vol = (4.0 / 3.0) * PI * 216.0;

    // 4. Exact rational circle curve (`GEOMETRIC_CURVE_SET`)
    let circ_data = make_circle([0.0, 0.0, 25.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 8.0).unwrap();
    let mut circ = NurbsCurve::new("circle", circ_data).unwrap();
    circ.attributes.name = Some("TopRing".to_string());
    let circ_obj = ModelObject::Curve(circ);

    let scene = vec![drilled_obj, hollow_obj, sph_obj, circ_obj];
    let (step_text, export_warns) = export_step(&scene, &ExportStepOptions::default());
    assert!(export_warns.is_empty(), "unexpected STEP export warnings: {export_warns:?}");
    assert!(step_text.contains("BREP_WITH_VOIDS"));
    assert!(step_text.contains("RATIONAL_B_SPLINE_SURFACE"));

    let imported = import_step(&step_text, TOL).unwrap();
    assert_eq!(imported.objects.len(), 4);

    let imp_drilled = imported
        .objects
        .iter()
        .find(|o| o.attributes().name.as_deref() == Some("DrilledBlock"))
        .unwrap();
    assert!(is_closed_solid(&imp_drilled.faces().unwrap(), TOL));
    assert!(
        (solid_volume(imp_drilled) - expected_drilled_vol).abs() < expected_drilled_vol * 0.005,
        "drilled volume mismatch: got {}, expected {expected_drilled_vol}",
        solid_volume(imp_drilled)
    );

    let imp_hollow = imported
        .objects
        .iter()
        .find(|o| o.attributes().name.as_deref() == Some("HollowCube"))
        .unwrap();
    assert!(
        (object_area(imp_hollow) - (2400.0 + 600.0)).abs() < 1.0,
        "hollow surface area mismatch: {}",
        object_area(imp_hollow)
    );
    // Compute signed volume preserving void orientation
    let hfaces = imp_hollow.faces().unwrap();
    let hpairs: Vec<_> = hfaces
        .iter()
        .map(|s| (&s.data, s.trim.as_ref(), 1.0))
        .collect();
    let hvol = ceros_brep::ceros_core::closed_volume(&hpairs).value.abs();
    assert!(
        (hvol - expected_hollow_vol).abs() < 5.0,
        "hollow solid volume mismatch: got {hvol}, expected {expected_hollow_vol}"
    );

    let imp_sph = imported
        .objects
        .iter()
        .find(|o| o.attributes().name.as_deref() == Some("RationalSphere"))
        .unwrap();
    assert!((solid_volume(imp_sph) - expected_sph_vol).abs() < expected_sph_vol * 0.005);

    let imp_crv = imported
        .objects
        .iter()
        .find(|o| o.kind() == "curve")
        .unwrap();
    if let ModelObject::Curve(c) = imp_crv {
        assert!((curve_length(&c.data) - 16.0 * PI).abs() < 1e-3);
    } else {
        panic!("expected imported curve");
    }
}

#[test]
fn step_importer_parses_analytic_ap214_plane_and_cylindrical_surface_without_pcurves() {
    // Hand-crafted pure analytic AP214 STEP cylinder (R = 5, H = 12):
    // - Bottom face: infinite PLANE at z = 0 (normal +Z, same_sense = .F.) bounded by CIRCLE
    // - Top face: infinite PLANE at z = 12 (normal +Z, same_sense = .T.) bounded by CIRCLE
    // - Wall face: infinite CYLINDRICAL_SURFACE (R = 5) bounded by bottom & top CIRCLEs (no PCURVEs!)
    let analytic_step = "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Analytic Cylinder'),'2;1');
FILE_NAME('cyl.step','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,0.,12.));
#3=CARTESIAN_POINT('',(5.,0.,0.));
#4=CARTESIAN_POINT('',(5.,0.,12.));
#5=DIRECTION('',(0.,0.,1.));
#6=DIRECTION('',(1.,0.,0.));
#7=AXIS2_PLACEMENT_3D('',#1,#5,#6);
#8=AXIS2_PLACEMENT_3D('',#2,#5,#6);
#9=PLANE('',#7);
#10=PLANE('',#8);
#11=CYLINDRICAL_SURFACE('',#7,5.);
#12=CIRCLE('',#7,5.);
#13=CIRCLE('',#8,5.);
#14=VERTEX_POINT('',#3);
#15=VERTEX_POINT('',#4);
#16=EDGE_CURVE('',#14,#14,#12,.T.);
#17=EDGE_CURVE('',#15,#15,#13,.T.);
#18=ORIENTED_EDGE('',*,*,#16,.F.);
#19=ORIENTED_EDGE('',*,*,#16,.T.);
#20=ORIENTED_EDGE('',*,*,#17,.T.);
#21=ORIENTED_EDGE('',*,*,#17,.F.);
#22=EDGE_LOOP('',(#18));
#23=EDGE_LOOP('',(#20));
#24=EDGE_LOOP('',(#19));
#25=EDGE_LOOP('',(#21));
#26=FACE_OUTER_BOUND('',#22,.T.);
#27=FACE_OUTER_BOUND('',#23,.T.);
#28=FACE_OUTER_BOUND('',#24,.T.);
#29=FACE_BOUND('',#25,.T.);
#30=ADVANCED_FACE('',(#26),#9,.F.);
#31=ADVANCED_FACE('',(#27),#10,.T.);
#32=ADVANCED_FACE('',(#28,#29),#11,.T.);
#33=CLOSED_SHELL('',(#30,#31,#32));
#34=MANIFOLD_SOLID_BREP('AnalyticCyl',#33);
ENDSEC;
END-ISO-10303-21;
";

    let rep = import_step(analytic_step, TOL).unwrap();
    assert_eq!(rep.objects.len(), 1);
    let cyl = &rep.objects[0];
    assert_eq!(cyl.attributes().name.as_deref(), Some("AnalyticCyl"));
    let faces = cyl.faces().unwrap();
    assert_eq!(faces.len(), 3);

    let expected_area = 2.0 * PI * 5.0 * 12.0 + 2.0 * PI * 25.0; // 534.07075
    let expected_vol = PI * 25.0 * 12.0; // 942.4778
    assert!(
        (object_area(cyl) - expected_area).abs() < 1.5,
        "analytic cylinder area mismatch: got {}, expected {expected_area}",
        object_area(cyl)
    );
    assert!(
        (solid_volume(cyl) - expected_vol).abs() < 3.0,
        "analytic cylinder volume mismatch: got {}, expected {expected_vol}",
        solid_volume(cyl)
    );
}

// ============================================================================
// 5. Rhino .3dm (openNURBS v60) Round-Trip & Official McNeel `rhino3dm` Interop
// ============================================================================

#[test]
fn threedm_roundtrip_and_official_rhino3dm_bidirectional_verification() {
    // Build all 4 object varieties with distinct names & RGB colors:
    // 1) Rational NURBS curve
    let mut crv = NurbsCurve::new(
        "c1",
        make_circle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 7.5).unwrap(),
    )
    .unwrap();
    crv.attributes.name = Some("GuideCircle".to_string());
    crv.attributes.color = Some([210, 80, 45]);

    // 2) Untrimmed NURBS surface
    let mut untrimmed = NurbsSurface::new(
        "s1",
        plane_surface(&Plane::world_xy().with_origin([20.0, 0.0, 0.0]), 12.0, 8.0).unwrap(),
    )
    .unwrap();
    untrimmed.attributes.name = Some("FlatSheet".to_string());
    untrimmed.attributes.color = Some([52, 114, 198]);

    // 3) Trimmed single NURBS surface (20x20 sheet with 6x6 inner square cutout)
    let mut trimmed = NurbsSurface::new(
        "s2",
        plane_surface(&Plane::world_xy().with_origin([40.0, 0.0, 0.0]), 20.0, 20.0).unwrap(),
    )
    .unwrap();
    trimmed.trim = Some(Region {
        outer: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        holes: vec![vec![[0.35, 0.35], [0.35, 0.65], [0.65, 0.65], [0.65, 0.35]]],
    });
    trimmed.attributes.name = Some("TrimmedPlate".to_string());
    trimmed.attributes.color = Some([56, 158, 84]);
    let expected_trimmed_area = 400.0 - 36.0;

    // 4) Joined boolean solid B-Rep (`box - cylinder`)
    let blk = make_box_faces([0.0, 30.0, 0.0], [16.0, 46.0, 10.0]);
    let pin = make_cyl_faces([8.0, 38.0, -1.0], 4.0, 12.0);
    let solid_faces = boolean_solids(&blk, &pin, BooleanOp::Difference, TOL)
        .unwrap()
        .remove(0);
    let mut solid = PolySurface::new("p1", solid_faces).unwrap();
    solid.attributes.name = Some("MachinedBlock".to_string());
    solid.attributes.color = Some([218, 174, 58]);
    let expected_solid_vol = 16.0 * 16.0 * 10.0 - PI * 16.0 * 10.0;

    let objects = vec![
        ModelObject::Curve(crv),
        ModelObject::Surface(untrimmed),
        ModelObject::Surface(trimmed),
        ModelObject::PolySurface(solid),
    ];

    let (bytes_3dm, warns) = export_3dm(&objects, StepUnit::Mm, TOL);
    assert!(warns.is_empty(), "unexpected 3DM export warnings: {warns:?}");
    assert_eq!(&bytes_3dm[..32], b"3D Geometry File Format       60");

    // A. Pure-Rust round-trip (`export_3dm` -> `import_3dm`)
    let rep = import_3dm(&bytes_3dm, TOL).unwrap();
    assert!(rep.warnings.is_empty(), "unexpected 3DM import warnings: {:?}", rep.warnings);
    assert_eq!(rep.objects.len(), 4);

    match &rep.objects[0] {
        ModelObject::Curve(c) => {
            assert_eq!(c.attributes.name.as_deref(), Some("GuideCircle"));
            assert_eq!(c.attributes.color, Some([210, 80, 45]));
            assert!((curve_length(&c.data) - 15.0 * PI).abs() < 1e-4);
        }
        other => panic!("expected Curve, got {}", other.kind()),
    }

    match &rep.objects[1] {
        ModelObject::Surface(s) => {
            assert_eq!(s.attributes.name.as_deref(), Some("FlatSheet"));
            assert_eq!(s.attributes.color, Some([52, 114, 198]));
            assert!(!s.is_trimmed());
            assert!((surface_area(&s.data, None).value - 96.0).abs() < 1e-4);
        }
        other => panic!("expected untrimmed Surface, got {}", other.kind()),
    }

    match &rep.objects[2] {
        ModelObject::Surface(s) => {
            assert_eq!(s.attributes.name.as_deref(), Some("TrimmedPlate"));
            assert_eq!(s.attributes.color, Some([56, 158, 84]));
            assert!(s.is_trimmed());
            let s_area = surface_area(&s.data, s.trim.as_ref()).value;
            assert!(
                (s_area - expected_trimmed_area).abs() < 0.2,
                "trimmed surface area mismatch: {s_area}"
            );
        }
        other => panic!("expected trimmed Surface, got {}", other.kind()),
    }

    assert_eq!(rep.objects[3].attributes().name.as_deref(), Some("MachinedBlock"));
    assert_eq!(rep.objects[3].attributes().color, Some([218, 174, 58]));
    assert!(is_closed_solid(&rep.objects[3].faces().unwrap(), TOL));
    assert!(
        (solid_volume(&rep.objects[3]) - expected_solid_vol).abs() < expected_solid_vol * 0.005,
        "3DM solid volume mismatch: got {}, expected {expected_solid_vol}",
        solid_volume(&rep.objects[3])
    );

    // B. Bidirectional official McNeel `rhino3dm` verification when local rhino3dm WASM is present!
    let rhino_mod = std::path::Path::new(
        "/Users/ruochi/Downloads/ts-nurbs/node_modules/rhino3dm/rhino3dm.module.js",
    );
    let node_bin = [
        "/Users/ruochi/.nvm/versions/node/v22.23.2/bin/node",
        "node",
    ]
    .into_iter()
    .find(|bin| Command::new(bin).arg("--version").output().is_ok());

    if rhino_mod.exists() {
        if let Some(node) = node_bin {
            let pid = std::process::id();
            let rust_3dm_path = std::env::temp_dir().join(format!("ceros_rust_out_{pid}.3dm"));
            let rhino_3dm_path = std::env::temp_dir().join(format!("ceros_rhino_out_{pid}.3dm"));
            std::fs::write(&rust_3dm_path, &bytes_3dm).unwrap();

            let js_script = r#"
import fs from "node:fs";
import initRhino from "/Users/ruochi/Downloads/ts-nurbs/node_modules/rhino3dm/rhino3dm.module.js";

const [rustInPath, rhinoOutPath] = process.argv.slice(1);
const rh = await initRhino();

// 1. Validate pure-Rust .3dm v60 bytes inside official McNeel rhino3dm!
const raw = new Uint8Array(fs.readFileSync(rustInPath));
const doc = rh.File3dm.fromByteArray(raw);
if (!doc) throw new Error("rhino3dm.File3dm.fromByteArray returned null!");
if (doc.settings().modelUnitSystem.value !== rh.UnitSystem.Millimeters.value) {
  throw new Error("Expected Millimeters unit system");
}
const tbl = doc.objects();
if (tbl.count !== 4) throw new Error("Expected 4 objects, got " + tbl.count);

const names = [];
for (let i = 0; i < tbl.count; i++) {
  const item = tbl.get(i);
  const geo = item.geometry();
  const a = item.attributes();
  names.push(a.name);
  if (!geo.isValid) {
    throw new Error(`Object ${i} (${a.name}) failed rhino3dm geo.isValid!`);
  }
}
if (JSON.stringify(names) !== JSON.stringify(["GuideCircle","FlatSheet","TrimmedPlate","MachinedBlock"])) {
  throw new Error("Unexpected object names: " + JSON.stringify(names));
}
const col3 = tbl.get(3).attributes().objectColor;
if (col3.r !== 218 || col3.g !== 174 || col3.b !== 58) {
  throw new Error("Unexpected MachinedBlock color: " + JSON.stringify(col3));
}

// 2. Write a native rhino3dm .3dm file (Box Brep, TrimmedPlane Brep, Sphere Brep, ArcCurve, PolylineCurve)
//    for pure-Rust `import_3dm` to decode!
const outDoc = new rh.File3dm();
const aBox = new rh.ObjectAttributes();
aBox.name = "RhinoBox";
aBox.colorSource = rh.ObjectColorSource.ColorFromObject;
aBox.objectColor = { r: 100, g: 150, b: 200, a: 255 };
outDoc.objects().addBrep(rh.Brep.createFromBox(new rh.Box(new rh.BoundingBox([0,0,0],[10,20,30]))), aBox);

const aDisk = new rh.ObjectAttributes();
aDisk.name = "RhinoDisk";
aDisk.colorSource = rh.ObjectColorSource.ColorFromObject;
aDisk.objectColor = { r: 220, g: 90, b: 60, a: 255 };
outDoc.objects().addBrep(rh.Brep.createTrimmedPlane(rh.Plane.worldXY(), new rh.Circle(5).toNurbsCurve()), aDisk);

const aSph = new rh.ObjectAttributes();
aSph.name = "RhinoSphere";
outDoc.objects().addBrep(rh.Brep.createFromSphere(new rh.Sphere([0,0,0], 4)), aSph);

const aArc = new rh.ObjectAttributes();
aArc.name = "RhinoCircle";
outDoc.objects().addCurve(rh.ArcCurve.createFromCircle(new rh.Circle(6)), aArc);

const pts = new rh.Point3dList(3);
pts.add(0,0,0); pts.add(3,4,0); pts.add(3,4,12);
const aPl = new rh.ObjectAttributes();
aPl.name = "RhinoPoly";
outDoc.objects().addCurve(new rh.PolylineCurve(pts), aPl);

fs.writeFileSync(rhinoOutPath, Buffer.from(outDoc.toByteArray()));
"#;

            let status = Command::new(node)
                .arg("--input-type=module")
                .arg("-e")
                .arg(js_script)
                .arg(&rust_3dm_path)
                .arg(&rhino_3dm_path)
                .output()
                .expect("failed to execute node rhino3dm test");
            let _ = std::fs::remove_file(&rust_3dm_path);

            assert!(
                status.status.success(),
                "McNeel rhino3dm verification failed!\nstdout: {}\nstderr: {}",
                String::from_utf8_lossy(&status.stdout),
                String::from_utf8_lossy(&status.stderr)
            );

            // Now read the native rhino3dm-generated .3dm file into Ceros via pure-Rust `import_3dm`!
            let rhino_bytes = std::fs::read(&rhino_3dm_path).unwrap();
            let _ = std::fs::remove_file(&rhino_3dm_path);

            let from_rhino = import_3dm(&rhino_bytes, TOL).unwrap();
            assert_eq!(from_rhino.objects.len(), 5, "warnings: {:?}", from_rhino.warnings);

            assert_eq!(from_rhino.objects[0].attributes().name.as_deref(), Some("RhinoBox"));
            assert_eq!(from_rhino.objects[0].attributes().color, Some([100, 150, 200]));
            assert!(is_closed_solid(&from_rhino.objects[0].faces().unwrap(), TOL));
            assert!((solid_volume(&from_rhino.objects[0]) - 6000.0).abs() < 1.0);

            assert_eq!(from_rhino.objects[1].attributes().name.as_deref(), Some("RhinoDisk"));
            assert_eq!(from_rhino.objects[1].attributes().color, Some([220, 90, 60]));
            assert!((object_area(&from_rhino.objects[1]) - (PI * 25.0)).abs() < 0.2);

            assert_eq!(from_rhino.objects[2].attributes().name.as_deref(), Some("RhinoSphere"));
            let expected_rh_sph = (4.0 / 3.0) * PI * 64.0;
            assert!((solid_volume(&from_rhino.objects[2]) - expected_rh_sph).abs() < 1.0);

            if let ModelObject::Curve(c) = &from_rhino.objects[3] {
                assert_eq!(c.attributes.name.as_deref(), Some("RhinoCircle"));
                assert!((curve_length(&c.data) - 12.0 * PI).abs() < 1e-3);
            } else {
                panic!("expected RhinoCircle Curve");
            }

            if let ModelObject::Curve(c) = &from_rhino.objects[4] {
                assert_eq!(c.attributes.name.as_deref(), Some("RhinoPoly"));
                assert!((curve_length(&c.data) - 17.0).abs() < 1e-6);
            } else {
                panic!("expected RhinoPoly Curve");
            }

            let _ = polyline_curve(&[[0.0; 3], [1.0; 3]]);
            let _ = ObjectAttributes::default();
        }
    }
}
