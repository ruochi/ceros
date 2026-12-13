//! Integration tests for B-Rep edge fillets (`EdgeSelector::Index`, `Point`, `All`, and semantic
//! selectors `"top"`, `"vertical"`, `"convex"`, `"concave"`, `"vertical+concave"`, `"top+convex"`)
//! and surface thickening (`offset_surface_solid`).

use std::f64::consts::PI;

use ceros_brep::{
    boolean_faces, brep_edges, fillet_solid_edges, is_closed_solid, offset_surface_solid,
    outward_signs, pick_brep_edges, BooleanOp, EdgeSelector, NurbsSurface,
};
use ceros_core::construct::{box_from_bounds, cylinder_surfaces, plane_surface, Plane};
use ceros_core::geom2d::Region;
use ceros_core::massprops::closed_volume;
use ceros_core::vec::Vec3;

const TOL: f64 = 1e-3;

fn make_box(prefix: &str, min: Vec3, max: Vec3) -> Vec<NurbsSurface> {
    box_from_bounds(min, max)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("{prefix}-{i}"), s).unwrap())
        .collect()
}

fn solid_volume(faces: &[NurbsSurface]) -> f64 {
    let signs = outward_signs(faces, faces);
    let signed: Vec<_> = faces
        .iter()
        .zip(signs.iter())
        .map(|(f, &sg)| (&f.data, f.trim.as_ref(), sg))
        .collect();
    closed_volume(&signed).value
}

#[test]
fn fillet_solid_edges_by_index_point_and_all_12_box_edges() {
    let bx = make_box("bx", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let r = 1.5;
    let trim_loss = (1.0 - PI / 4.0) * r * r * 10.0;

    // 1. Index(0)
    let by_idx = fillet_solid_edges(&bx, &[EdgeSelector::Index(0)], r, TOL).unwrap();
    assert!(is_closed_solid(&by_idx, TOL));
    assert!((solid_volume(&by_idx) - (1000.0 - trim_loss)).abs() < 0.8);

    // 2. Point([10.0, 5.0, 10.0]) -> top-right edge along Y
    let by_pt =
        fillet_solid_edges(&bx, &[EdgeSelector::Point([10.0, 5.0, 10.0])], r, TOL).unwrap();
    assert!(is_closed_solid(&by_pt, TOL));
    assert!((solid_volume(&by_pt) - (1000.0 - trim_loss)).abs() < 0.8);

    // 3. All 12 edges of a 6x6x6 cube with radius 0.8 (6 planar faces + 12 mitred fillets = 18 faces)
    let cube = make_box("cube", [0.0, 0.0, 0.0], [6.0, 6.0, 6.0]);
    let all_filleted = fillet_solid_edges(&cube, &[EdgeSelector::All], 0.8, TOL).unwrap();
    assert_eq!(all_filleted.len(), 18);
    assert!(is_closed_solid(&all_filleted, TOL));
    let r_c = 0.8_f64;
    let q_c = r_c * r_c - (PI * r_c * r_c) / 4.0;
    let want_vol =
        216.0 - 12.0 * 6.0 * q_c + 24.0 * r_c.powi(3) * (5.0 / 3.0 - PI / 2.0) - 8.0 * 0.0580347 * r_c.powi(3);
    assert!(
        (solid_volume(&all_filleted) - want_vol).abs() < 0.15,
        "got {}, expected {want_vol}",
        solid_volume(&all_filleted)
    );
}

#[test]
fn fillet_solid_edges_semantic_top_vertical_convex_and_concave() {
    let bx = make_box("bx", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    // 1. Semantic "vertical": 4 vertical edges of 10x10x10 box with r = 1.5
    let r_vert = 1.5;
    let vert_filleted = fillet_solid_edges(
        &bx,
        &[EdgeSelector::Semantic("vertical".to_string())],
        r_vert,
        TOL,
    )
    .unwrap();
    assert_eq!(vert_filleted.len(), 10); // 6 box faces + 4 vertical fillet strips
    assert!(is_closed_solid(&vert_filleted, TOL));
    let expected_vert_vol = 1000.0 - 4.0 * (1.0 - PI / 4.0) * r_vert * r_vert * 10.0;
    assert!((solid_volume(&vert_filleted) - expected_vert_vol).abs() < 1.0);

    // 2. Semantic "top": 4 top horizontal edges of 10x10x10 box with r = 1.0
    let top_filleted = fillet_solid_edges(
        &bx,
        &[EdgeSelector::Semantic("top".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&top_filleted, TOL));
    assert!(solid_volume(&top_filleted) < 1000.0 && solid_volume(&top_filleted) > 985.0);

    // 3. L-shaped block with 1 interior concave vertical corner at (4, 4, z) and convex outer edges
    let base = make_box("base", [0.0, 0.0, 0.0], [10.0, 10.0, 6.0]);
    let cut = make_box("cut", [4.0, 4.0, -1.0], [11.0, 11.0, 7.0]);
    let l_block = boolean_faces(&base, &cut, BooleanOp::Difference, TOL).unwrap();
    assert!(is_closed_solid(&l_block, TOL));
    let base_l_vol = solid_volume(&l_block); // (100 - 36) * 6 = 384

    let edges = brep_edges(&l_block, TOL);
    let concave_picked = pick_brep_edges(
        &l_block,
        &edges,
        &[EdgeSelector::Semantic("concave".to_string())],
        TOL,
    )
    .unwrap();
    assert_eq!(concave_picked.len(), 1, "L-block has exactly 1 concave edge");

    let convex_top_picked = pick_brep_edges(
        &l_block,
        &edges,
        &[EdgeSelector::Semantic("top+convex".to_string())],
        TOL,
    )
    .unwrap();
    assert_eq!(convex_top_picked.len(), 6, "L-block top rim has 6 convex edges");

    // Fillet the concave vertical edge (r = 1.0): concave fillet ADDS material!
    let r_conc = 1.0;
    let l_filleted = fillet_solid_edges(
        &l_block,
        &[EdgeSelector::Semantic("vertical+concave".to_string())],
        r_conc,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&l_filleted, TOL));
    let added = (1.0 - PI / 4.0) * r_conc * r_conc * 6.0;
    let new_vol = solid_volume(&l_filleted);
    assert!(
        (new_vol - (base_l_vol + added)).abs() < 0.8,
        "concave fillet should add {added}, got before={base_l_vol}, after={new_vol}"
    );
}

#[test]
fn offset_surface_solid_thickens_planar_trimmed_and_cylindrical_surfaces() {
    // 1. Planar 10x8 sheet thickened by d = 2.0 -> closed 10x8x2 slab (vol = 160).
    let pl = Plane::world_xy();
    let sheet = NurbsSurface::new("sheet", plane_surface(&pl, 10.0, 8.0).unwrap()).unwrap();
    let (slab, second) = offset_surface_solid(&sheet, 2.0, TOL, false, true).unwrap();
    assert!(second.is_none());
    assert_eq!(slab.len(), 6);
    assert!(is_closed_solid(&slab, TOL));
    assert!((solid_volume(&slab) - 160.0).abs() < 0.2);

    // 2. Both-sides thickening d = 1.5 -> closed 10x8x3 slab (vol = 240).
    let (slab_both, _) = offset_surface_solid(&sheet, 1.5, TOL, true, true).unwrap();
    assert!(is_closed_solid(&slab_both, TOL));
    assert!((solid_volume(&slab_both) - 240.0).abs() < 0.2);

    // 3. Trimmed planar face with an interior rectangular hole thickened by d = 2.0
    //    (domain of 10x8 plane_surface is [0,10] x [0,8]; hole is [3,7] x [2,6] -> area = 80 - 16 = 64, vol = 128).
    let mut holed = sheet.clone();
    let [u0, u1] = holed.domain_u();
    let [v0, v1] = holed.domain_v();
    let u = |f: f64| u0 + (u1 - u0) * f;
    let v = |f: f64| v0 + (v1 - v0) * f;
    holed.trim = Some(Region {
        outer: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
        holes: vec![vec![
            [u(0.3), v(0.25)],
            [u(0.3), v(0.75)],
            [u(0.7), v(0.75)],
            [u(0.7), v(0.25)],
        ]],
    });
    let (holed_solid, _) = offset_surface_solid(&holed, 2.0, TOL, false, true).unwrap();
    assert!(is_closed_solid(&holed_solid, TOL));
    assert!((solid_volume(&holed_solid) - 128.0).abs() < 0.5);

    // 4. Open cylinder wall (R = 4, H = 10) thickened outward/inward into closed hollow pipe.
    let cyl_wall = NurbsSurface::new(
        "cyl-wall",
        cylinder_surfaces(&pl, 10.0, 4.0, false).unwrap().remove(0),
    )
    .unwrap();
    let (tube, _) = offset_surface_solid(&cyl_wall, 1.0, TOL, false, true).unwrap();
    assert!(is_closed_solid(&tube, TOL));
    // Cylinder side normal points outward, so R_in = 4, R_out = 5 (or R_in = 3, R_out = 4 if inward).
    let v_tube = solid_volume(&tube);
    let exp_out = PI * (25.0 - 16.0) * 10.0;
    let exp_in = PI * (16.0 - 9.0) * 10.0;
    assert!(
        (v_tube - exp_out).abs() < 1.0 || (v_tube - exp_in).abs() < 1.0,
        "unexpected tube volume {v_tube}"
    );
}

#[test]
fn fillet_closed_cylinder_rims_and_remaining_semantic_tokens_and_error_guards() {
    let mut pl = Plane::world_xy();
    pl.origin = [0.0, 0.0, 0.0];
    let can: Vec<NurbsSurface> = cylinder_surfaces(&pl, 2.0, 1.0, true)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("can-{i}"), s).unwrap())
        .collect();

    let r = 0.2;
    let q = r * r - (PI * r * r) / 4.0;
    let xb = (r.powi(3) / 2.0 - ((PI * r * r) / 4.0) * (r - (4.0 * r) / (3.0 * PI))) / q;

    // Fillet both top_rim and bottom_rim closed circular edges via semantic selectors!
    let filleted_can = fillet_solid_edges(
        &can,
        &[
            EdgeSelector::Semantic("top_rim".to_string()),
            EdgeSelector::Semantic("bottom_rim".to_string()),
        ],
        r,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&filleted_can, TOL));
    let expected_pappus = 2.0 * PI - 2.0 * q * 2.0 * PI * (1.0 - xb);
    assert!(
        (solid_volume(&filleted_can) - expected_pappus).abs() < 5e-3,
        "got {}, expected {expected_pappus}",
        solid_volume(&filleted_can)
    );

    // Verify "bottom" and "horizontal" and "all" semantic tokens on a box
    let bx = make_box("bx2", [0.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
    let edges = brep_edges(&bx, TOL);
    assert_eq!(
        pick_brep_edges(&bx, &edges, &[EdgeSelector::Semantic("bottom".to_string())], TOL)
            .unwrap()
            .len(),
        4
    );
    assert_eq!(
        pick_brep_edges(&bx, &edges, &[EdgeSelector::Semantic("horizontal".to_string())], TOL)
            .unwrap()
            .len(),
        8
    );
    assert_eq!(
        pick_brep_edges(&bx, &edges, &[EdgeSelector::Semantic("all".to_string())], TOL)
            .unwrap()
            .len(),
        12
    );

    // Error guards: out-of-range index & unknown semantic token
    assert!(fillet_solid_edges(&bx, &[EdgeSelector::Index(99)], 0.2, TOL).is_err());
    assert!(
        fillet_solid_edges(&bx, &[EdgeSelector::Semantic("diagonal_magic".to_string())], 0.2, TOL)
            .is_err()
    );
}

