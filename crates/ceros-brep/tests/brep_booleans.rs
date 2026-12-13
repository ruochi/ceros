//! Integration tests for `ceros-brep` B-Rep booleans (union, difference, intersection,
//! coplanar faces, hollow void shells), planar hole capping, and B-Rep splitting/trimming.

use std::f64::consts::PI;

use ceros_brep::{
    boolean_faces, boolean_solids, cap_planar_holes_faces, is_closed_solid, naked_edges,
    orient_outward, outward_signs, point_in_solid, solid_mesh, split_brep_faces, trim_brep_faces,
    trim_brep_with_plane, BooleanOp, NurbsSurface,
};
use ceros_core::construct::{box_from_bounds, cylinder_surfaces, plane_surface, sphere_surface, Plane};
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

fn make_sphere(id: &str, center: Vec3, radius: f64) -> Vec<NurbsSurface> {
    let mut pl = Plane::world_xy();
    pl.origin = center;
    vec![NurbsSurface::new(id, sphere_surface(&pl, radius).unwrap()).unwrap()]
}

fn make_cylinder(prefix: &str, base: Vec3, height: f64, radius: f64, cap: bool) -> Vec<NurbsSurface> {
    let mut pl = Plane::world_xy();
    pl.origin = base;
    cylinder_surfaces(&pl, height, radius, cap)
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
fn boolean_union_difference_intersection_on_overlapping_boxes() {
    let a = make_box("a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = make_box("b", [5.0, 0.0, 0.0], [15.0, 10.0, 10.0]);

    assert!(is_closed_solid(&a, TOL));
    assert!(is_closed_solid(&b, TOL));

    let inter = boolean_faces(&a, &b, BooleanOp::Intersection, TOL).unwrap();
    assert!(is_closed_solid(&inter, TOL));
    assert!((solid_volume(&inter) - 500.0).abs() < 0.5);

    let uni = boolean_faces(&a, &b, BooleanOp::Union, TOL).unwrap();
    assert!(is_closed_solid(&uni, TOL));
    assert!((solid_volume(&uni) - 1500.0).abs() < 0.5);

    let diff = boolean_faces(&a, &b, BooleanOp::Difference, TOL).unwrap();
    assert!(is_closed_solid(&diff, TOL));
    assert!((solid_volume(&diff) - 500.0).abs() < 0.5);
}

#[test]
fn boolean_coplanar_flush_boxes_corner_notch_and_drilled_hole() {
    // 1. Two flush touching 10x10x10 boxes unioned along x = 10 -> closed 20x10x10 solid (vol = 2000).
    let a = make_box("a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = make_box("b", [10.0, 0.0, 0.0], [20.0, 10.0, 10.0]);
    let joined = boolean_faces(&a, &b, BooleanOp::Union, TOL).unwrap();
    assert!(is_closed_solid(&joined, TOL));
    assert!((solid_volume(&joined) - 2000.0).abs() < 1.0);

    // 2. Corner notch sharing 3 coplanar faces ([0,10]^3 minus [5,10]^3 -> vol = 875).
    let corner = make_box("c", [5.0, 5.0, 5.0], [10.0, 10.0, 10.0]);
    let notched = boolean_faces(&a, &corner, BooleanOp::Difference, TOL).unwrap();
    assert!(is_closed_solid(&notched, TOL));
    assert!((solid_volume(&notched) - 875.0).abs() < 1.0);

    // 3. Drilled cylindrical through-hole (r = 2, h = 14) subtracted from [0,10]^3.
    let drill = make_cylinder("drill", [5.0, 5.0, -2.0], 14.0, 2.0, true);
    let drilled = boolean_faces(&a, &drill, BooleanOp::Difference, TOL).unwrap();
    assert!(is_closed_solid(&drilled, TOL));
    let expected = 1000.0 - PI * 4.0 * 10.0;
    assert!(
        (solid_volume(&drilled) - expected).abs() < 1.0,
        "got {}, expected {expected}",
        solid_volume(&drilled)
    );
}

#[test]
fn boolean_hollow_sphere_void_shell_and_point_in_solid() {
    let outer = make_sphere("outer", [0.0, 0.0, 0.0], 5.0);
    let inner = make_sphere("inner", [0.0, 0.0, 0.0], 3.0);

    let groups = boolean_solids(&outer, &inner, BooleanOp::Difference, TOL).unwrap();
    assert_eq!(groups.len(), 1, "void shell must be grouped with its outer host solid");
    let hollow = &groups[0];
    assert_eq!(hollow.len(), 2);
    assert!(is_closed_solid(hollow, TOL));

    let mesh = solid_mesh(hollow, Some(TOL));
    assert!(!point_in_solid([0.0, 0.0, 0.0], &mesh), "cavity center must be outside material");
    assert!(point_in_solid([4.0, 0.0, 0.0], &mesh), "shell wall must be inside material");
    assert!(!point_in_solid([6.0, 0.0, 0.0], &mesh), "exterior must be outside material");

    let expected_vol = (4.0 / 3.0) * PI * (125.0 - 27.0);
    let got_vol = solid_volume(hollow);
    assert!(
        (got_vol - expected_vol).abs() < 2.0,
        "hollow sphere volume got {got_vol}, expected {expected_vol}"
    );
}

#[test]
fn cap_planar_holes_split_and_trim_brep_faces() {
    // 1. Open cylinder capped into closed solid.
    let open_cyl = make_cylinder("cyl", [0.0, 0.0, 0.0], 12.0, 3.0, false);
    assert!(!is_closed_solid(&open_cyl, TOL));
    assert!(!naked_edges(&open_cyl, TOL).is_empty());

    let (mut capped, did_cap) = cap_planar_holes_faces(&open_cyl, TOL);
    assert!(did_cap);
    assert_eq!(capped.len(), 3);
    assert!(is_closed_solid(&capped, TOL));
    orient_outward(&mut capped);
    let expected_cyl_vol = PI * 9.0 * 12.0;
    assert!((solid_volume(&capped) - expected_cyl_vol).abs() < 0.5);

    // 2. Split closed box with a horizontal cutter plane at z = 4 -> 2 open half-shells.
    let bx = make_box("bx", [0.0, 0.0, 0.0], [8.0, 8.0, 10.0]);
    let mut cut_pl = Plane::world_xy();
    cut_pl.origin = [-4.0, -4.0, 4.0];
    let cutter = vec![NurbsSurface::new("cut", plane_surface(&cut_pl, 20.0, 20.0).unwrap()).unwrap()];

    let pieces = split_brep_faces(&bx, &cutter, TOL).unwrap();
    assert_eq!(pieces.len(), 2);

    // 3. Trim closed box with oriented cutter (+Z normal removes z > 4) and cap back into closed 8x8x4 box.
    let trimmed = trim_brep_faces(&bx, &cutter, TOL).unwrap();
    assert_eq!(trimmed.len(), 1);
    let (capped_bottom, _) = cap_planar_holes_faces(&trimmed[0], TOL);
    assert!(is_closed_solid(&capped_bottom, TOL));
    assert!((solid_volume(&capped_bottom) - 256.0).abs() < 0.5);

    // 4. Trim sphere with plane at z = 0 (`trim_brep_with_plane`) and cap into hemisphere.
    let sph = make_sphere("sph", [0.0, 0.0, 0.0], 4.0);
    let hemi_open = trim_brep_with_plane(&sph, &Plane::world_xy(), TOL).unwrap();
    assert_eq!(hemi_open.len(), 1);
    let (hemi_closed, _) = cap_planar_holes_faces(&hemi_open[0], TOL);
    assert!(is_closed_solid(&hemi_closed, TOL));
    let expected_hemi = (2.0 / 3.0) * PI * 64.0;
    assert!((solid_volume(&hemi_closed) - expected_hemi).abs() < 1.0);
}
