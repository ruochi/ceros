//! Integration tests for all AI visual diagnostic render styles (`Diag`, `Topo`, `Zebra`,
//! `Ruler`, `Xray`, `Section`, `Selectors`, `Studio`) and semantic B-Rep edge / UV extraction.

use ceros_brep::{
    fillet_solid_edges, lint_objects, render_styled_png, EdgeRole, EdgeSelector, ModelObject,
    NurbsSurface, PolySurface, RenderStyle, ViewKind,
};
use ceros_core::construct::{box_from_bounds, cylinder_surfaces, sphere_surface, Plane};

const TOL: f64 = 1e-3;

fn png_dimensions(png: &[u8]) -> (u32, u32) {
    assert!(png.len() > 32, "PNG buffer too small");
    assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10], "bad PNG magic");
    assert_eq!(&png[12..16], b"IHDR");
    let w = u32::from_be_bytes([png[16], png[17], png[18], png[19]]);
    let h = u32::from_be_bytes([png[20], png[21], png[22], png[23]]);
    (w, h)
}

#[test]
fn semantic_edges_uv_isocurves_and_all_diagnostic_styles_render_cleanly() {
    // 1. Filleted closed box -> must have both Sharp edges and Tangent fillet seam edges + UV lines + face labels
    let raw_box: Vec<NurbsSurface> = box_from_bounds([0.0, 0.0, 0.0], [30.0, 24.0, 16.0])
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, d)| NurbsSurface::new(format!("bf-{i}"), d).unwrap())
        .collect();
    let filleted = fillet_solid_edges(
        &raw_box,
        &[EdgeSelector::Semantic("top".into())],
        3.0,
        TOL,
    )
    .expect("fillet top edges");
    let solid_obj =
        ModelObject::PolySurface(PolySurface::new("part-1", filleted).expect("polysurface"));
    let item_solid = solid_obj.to_render_item(TOL);

    assert!(item_solid.closed_solid);
    assert!(
        !item_solid.uv_polylines.is_empty(),
        "expected trimmed NURBS UV isocurves"
    );
    assert!(
        item_solid.face_labels.len() >= 10,
        "expected canonical [F0..Fn] face selector labels"
    );
    assert!(
        item_solid
            .typed_edges
            .iter()
            .any(|e| e.role == EdgeRole::Tangent),
        "filleted solid should classify fillet rails as EdgeRole::Tangent"
    );
    assert!(
        item_solid
            .typed_edges
            .iter()
            .any(|e| e.role == EdgeRole::Sharp),
        "unfilleted bottom edges should remain EdgeRole::Sharp"
    );
    assert!(
        item_solid
            .typed_edges
            .iter()
            .all(|e| e.role != EdgeRole::Naked),
        "closed filleted solid must have zero naked edges"
    );

    // 2. Open cylinder wall (`cap = false`) -> must extract EdgeRole::Naked boundary loops
    let cyl_plane = Plane::from_normal([45.0, 12.0, 0.0], [0.0, 0.0, 1.0]).unwrap();
    let open_cyl_data = cylinder_surfaces(&cyl_plane, 14.0, 8.0, false)
        .unwrap()
        .into_iter()
        .next()
        .unwrap();
    let open_wall = NurbsSurface::new("open-cyl", open_cyl_data).unwrap();
    let open_obj = ModelObject::Surface(open_wall);
    let item_open = open_obj.to_render_item(TOL);
    assert!(!item_open.closed_solid);
    assert!(
        item_open
            .typed_edges
            .iter()
            .any(|e| e.role == EdgeRole::Naked),
        "open cylinder must expose EdgeRole::Naked boundary loops"
    );

    // 3. Penetrating solid -> triggers Intersecting relation in lint + red overlap in Section & Xray zoom crop
    let penet_faces: Vec<NurbsSurface> = box_from_bounds([18.0, 8.0, 6.0], [36.0, 20.0, 22.0])
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, d)| NurbsSurface::new(format!("pf-{i}"), d).unwrap())
        .collect();
    let penet_obj =
        ModelObject::PolySurface(PolySurface::new("part-2", penet_faces).expect("polysurface"));
    let item_penet = penet_obj.to_render_item(TOL);

    // 4. Smooth rational NURBS sphere for Zebra curvature analysis
    let sph_plane = Plane::from_normal([15.0, -18.0, 10.0], [0.0, 0.0, 1.0]).unwrap();
    let sph = NurbsSurface::new("sph", sphere_surface(&sph_plane, 9.0).unwrap()).unwrap();
    let sph_obj = ModelObject::Surface(sph);
    let item_sph = sph_obj.to_render_item(TOL);

    let objs = vec![solid_obj, open_obj, penet_obj, sph_obj];
    let items = vec![item_solid, item_open, item_penet, item_sph];
    let lint = lint_objects(&objs, TOL);
    assert!(!lint.ok, "open shell + penetration must fail lint");

    // Verify default 2x2 Diag master sheet dimensions and valid PNG encoding
    let (dw, dh) = RenderStyle::Diag.default_dimensions(ViewKind::Quad);
    assert_eq!((dw, dh), (1920, 1440));
    let diag_png = render_styled_png(
        &items,
        ViewKind::Perspective,
        RenderStyle::Diag,
        960,
        720,
        Some(&lint),
    );
    assert_eq!(png_dimensions(&diag_png), (960, 720));
    assert!(diag_png.len() > 8_000);

    // Verify all 7 single-style modes across both single and Quad views
    for style in [
        RenderStyle::Studio,
        RenderStyle::Topo,
        RenderStyle::Zebra,
        RenderStyle::Ruler,
        RenderStyle::Xray,
        RenderStyle::Section,
        RenderStyle::Selectors,
    ] {
        let p_single = render_styled_png(&items, ViewKind::Iso, style, 360, 270, Some(&lint));
        assert_eq!(png_dimensions(&p_single), (360, 270));
        assert!(
            p_single.len() > 1_500,
            "style {style} single view too small"
        );

        let p_quad = render_styled_png(&items, ViewKind::Quad, style, 480, 360, Some(&lint));
        assert_eq!(png_dimensions(&p_quad), (480, 360));
        assert!(p_quad.len() > 2_000, "style {style} quad view too small");
    }
}
