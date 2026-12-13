//! Comprehensive `Ceros v0.2` integration tests:
//! 1. `TriBvh` ray-crossing & distance parity + speedup over brute-force triangle scans
//! 2. Compact STEP AP214 export (`< 300 KB` on multi-hole filleted flange, `0` dangling `#id`s)
//! 3. `sweep2`, `helix_curve`, and `thread_surfaces` (closed solid + boolean bolt & tapped nut)
//! 4. `chamfer_solid_edges` (box, cylinder, semantic selectors, all-12-edges cube, analytical volumes)
//! 5. `shell_solid` (open-top box, open-top cylinder cup, non-convex L-bracket housing, closed hollow void)
//! 6. `project_curve_to_faces` and `section_faces_with_plane`

use std::collections::HashSet;
use std::f64::consts::PI;
use std::time::Instant;

use ceros_brep::brep::{project_curve_to_faces, section_faces_with_plane};
use ceros_brep::fillet_edge::chamfer_solid_edges;
use ceros_brep::shell::{pick_brep_faces, shell_solid, FaceSelector};
use ceros_brep::{
    boolean_faces, export_step, fillet_solid_edges, is_closed_solid, naked_edges, outward_signs,
    point_in_solid, solid_mesh, BooleanOp, EdgeSelector, ExportStepOptions, ModelObject,
    NurbsSurface, PolySurface,
};
use ceros_core::arc::{make_circle, make_circular_arc};
use ceros_core::bvh::{point_triangle_dist_sq, TriBvh};
use ceros_core::construct::{
    box_from_bounds, cylinder_surfaces, helix_curve, line_curve, sphere_surface, sweep2,
    thread_surfaces, torus_surface, Plane,
};
use ceros_core::curve::{curve_domain, curve_point};
use ceros_core::interp::interp_curve;
use ceros_core::massprops::{closed_volume, surface_area};
use ceros_core::measure::curve_length;
use ceros_core::surface::{surface_domain_u, surface_domain_v, surface_point};
use ceros_core::vec::{cross, distance, dot, length, normalize, Vec3};

const TOL: f64 = 1e-3;

fn make_box(prefix: &str, min: Vec3, max: Vec3) -> Vec<NurbsSurface> {
    box_from_bounds(min, max)
        .unwrap()
        .into_iter()
        .enumerate()
        .map(|(i, s)| NurbsSurface::new(format!("{prefix}-{i}"), s).unwrap())
        .collect()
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

fn make_sphere(id: &str, center: Vec3, radius: f64) -> Vec<NurbsSurface> {
    let mut pl = Plane::world_xy();
    pl.origin = center;
    vec![NurbsSurface::new(id, sphere_surface(&pl, radius).unwrap()).unwrap()]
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
fn tri_bvh_parity_and_speedup_on_dense_solid_mesh() {
    let tor = NurbsSurface::new(
        "tor",
        torus_surface(&Plane::world_xy(), 12.0, 3.5).unwrap(),
    )
    .unwrap();
    let sm = solid_mesh(&[tor], Some(0.015));
    let n_tris = sm.tri.len() / 9;
    assert!(n_tris >= 1500, "expected dense mesh, got {n_tris} triangles");
    assert_eq!(sm.bvh.triangle_count(), n_tris);

    let brute_ray = |tri: &[f64], o: Vec3, d: Vec3, min_t: f64| -> usize {
        let mut count = 0usize;
        for ch in tri.chunks_exact(9) {
            let e1 = [ch[3] - ch[0], ch[4] - ch[1], ch[5] - ch[2]];
            let e2 = [ch[6] - ch[0], ch[7] - ch[1], ch[8] - ch[2]];
            let p = cross(d, e2);
            let det = dot(e1, p);
            if det.abs() >= 1e-18 {
                let inv = 1.0 / det;
                let s = [o[0] - ch[0], o[1] - ch[1], o[2] - ch[2]];
                let u = dot(s, p) * inv;
                if (0.0..=1.0).contains(&u) {
                    let q = cross(s, e1);
                    let v = dot(d, q) * inv;
                    if v >= 0.0 && u + v <= 1.0 && dot(e2, q) * inv > min_t {
                        count += 1;
                    }
                }
            }
        }
        count
    };

    let brute_dist_sq = |tri: &[f64], p: Vec3| -> f64 {
        tri.chunks_exact(9)
            .map(|ch| {
                point_triangle_dist_sq(
                    p,
                    [ch[0], ch[1], ch[2]],
                    [ch[3], ch[4], ch[5]],
                    [ch[6], ch[7], ch[8]],
                )
            })
            .fold(f64::INFINITY, f64::min)
    };

    let mut queries = Vec::with_capacity(200);
    for i in 0..200 {
        let a = (i as f64) * 0.23;
        let r = 8.0 + ((i % 9) as f64) * 1.1;
        let pt = [r * a.cos(), r * a.sin(), ((a * 1.7).sin()) * 4.5];
        let dir = normalize([0.41 + a.sin(), -0.57 + (a * 0.6).cos(), 0.39]);
        queries.push((pt, dir));
    }

    // 1. Exact bit-for-bit parity on rays, within_distance, and closest_distance_sq
    for &(pt, dir) in &queries {
        let got_rc = sm.bvh.ray_crossings(&sm.tri, pt, dir, 1e-12);
        let exp_rc = brute_ray(&sm.tri, pt, dir, 1e-12);
        assert_eq!(got_rc, exp_rc, "ray_crossings mismatch at {pt:?}");

        let exp_d2 = brute_dist_sq(&sm.tri, pt);
        let got_d2 = sm.bvh.closest_distance_sq(&sm.tri, pt);
        assert!((got_d2 - exp_d2).abs() < 1e-10);
        for thr in [0.05, 0.5, 2.0] {
            assert_eq!(
                sm.bvh.within_distance(&sm.tri, pt, thr),
                exp_d2 <= thr * thr
            );
        }
    }

    // 2. Benchmark BVH vs brute-force scan across 400 queries
    let t_bvh_start = Instant::now();
    let mut acc_bvh = 0usize;
    for _ in 0..2 {
        for &(pt, dir) in &queries {
            acc_bvh += sm.bvh.ray_crossings(&sm.tri, pt, dir, 1e-12);
            acc_bvh += usize::from(sm.bvh.within_distance(&sm.tri, pt, 0.2));
        }
    }
    let dt_bvh = t_bvh_start.elapsed();

    let t_bf_start = Instant::now();
    let mut acc_bf = 0usize;
    for _ in 0..2 {
        for &(pt, dir) in &queries {
            acc_bf += brute_ray(&sm.tri, pt, dir, 1e-12);
            acc_bf += usize::from(brute_dist_sq(&sm.tri, pt) <= 0.04);
        }
    }
    let dt_bf = t_bf_start.elapsed();

    assert_eq!(acc_bvh, acc_bf);
    assert!(
        dt_bvh < dt_bf,
        "expected TriBvh ({dt_bvh:?}) to outperform brute-force ({dt_bf:?})"
    );
    let _ = TriBvh::default();
}

fn validate_step_entity_references(step_text: &str) {
    let (_, after_data) = step_text
        .split_once("\nDATA;\n")
        .expect("missing DATA section");
    let (data_body, _) = after_data
        .split_once("\nENDSEC;\n")
        .expect("missing DATA ENDSEC");

    let mut defined: HashSet<u64> = HashSet::new();
    for line in data_body.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Some(rest) = trimmed.strip_prefix('#') else {
            panic!("STEP DATA line missing '#' prefix: {trimmed}");
        };
        let Some((id_str, _)) = rest.split_once('=') else {
            panic!("STEP DATA line missing '=': {trimmed}");
        };
        let id: u64 = id_str.trim().parse().expect("invalid entity id");
        assert!(defined.insert(id), "duplicate STEP entity #{id}");
    }

    // Scan every `#<digits>` outside single-quoted STEP strings and verify it is defined.
    for line in data_body.lines() {
        let Some((_, rhs)) = line.split_once('=') else {
            continue;
        };
        let bytes = rhs.as_bytes();
        let mut i = 0usize;
        let mut in_str = false;
        while i < bytes.len() {
            if bytes[i] == b'\'' {
                in_str = !in_str;
                i += 1;
                continue;
            }
            if !in_str && bytes[i] == b'#' {
                i += 1;
                let start = i;
                while i < bytes.len() && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                assert!(i > start, "malformed '#' reference in STEP line: {line}");
                let ref_id: u64 = rhs[start..i].parse().unwrap();
                assert!(
                    defined.contains(&ref_id),
                    "dangling STEP entity reference #{ref_id} in line: {line}"
                );
                continue;
            }
            i += 1;
        }
    }
}

#[test]
fn compact_step_export_on_drilled_filleted_flange_under_300kb_with_zero_dangling_ids() {
    // Build a multi-feature mechanical flange:
    //   Base flange disc (R = 30, H = 6) + central hub (R = 14, H = 18)
    //   - central bore (R = 8) - 4 bolt holes (R = 3 on bolt circle R = 22)
    //   + filleted top hub rim (r = 1.2)
    let disc = make_cylinder("disc", [0.0, 0.0, 0.0], 6.0, 30.0, true);
    let hub = make_cylinder("hub", [0.0, 0.0, 0.0], 18.0, 14.0, true);
    let mut flange = boolean_faces(&disc, &hub, BooleanOp::Union, TOL).unwrap();

    let bore = make_cylinder("bore", [0.0, 0.0, -2.0], 24.0, 8.0, true);
    flange = boolean_faces(&flange, &bore, BooleanOp::Difference, TOL).unwrap();

    for k in 0..4 {
        let ang = (k as f64) * (PI * 0.5);
        let hole = make_cylinder(
            &format!("bolt-{k}"),
            [22.0 * ang.cos(), 22.0 * ang.sin(), -2.0],
            10.0,
            3.0,
            true,
        );
        flange = boolean_faces(&flange, &hole, BooleanOp::Difference, TOL).unwrap();
    }

    flange = fillet_solid_edges(
        &flange,
        &[EdgeSelector::Point([14.0, 0.0, 18.0])],
        1.2,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&flange, TOL));

    let obj = ModelObject::PolySurface(PolySurface::new("flange", flange).unwrap());
    let (step_text, warnings) = export_step(&[obj], &ExportStepOptions::default());
    assert!(warnings.is_empty(), "unexpected STEP warnings: {warnings:?}");
    assert!(
        step_text.len() < 300_000,
        "expected compact STEP < 300 KB, got {} bytes",
        step_text.len()
    );
    assert!(step_text.contains("MANIFOLD_SOLID_BREP("));
    assert!(
        step_text.contains("B_SPLINE_CURVE_WITH_KNOTS('',3,"),
        "expected smooth cubic B-spline edge/pcurve compression"
    );
    validate_step_entity_references(&step_text);
}

#[test]
fn sweep2_helix_and_watertight_iso_threads_with_boolean_bolt_and_nut() {
    // 1. sweep2 with two profiles (height 2 -> height 4) across widening curved rails
    let rail1 = interp_curve(&[[0.0, 0.0, 0.0], [10.0, -1.0, 0.5], [20.0, 0.0, 0.0]], 2, 1).unwrap();
    let rail2 = interp_curve(&[[0.0, 4.0, 0.0], [10.0, 7.0, 0.5], [20.0, 10.0, 0.0]], 2, 1).unwrap();
    let prof0 = make_circular_arc([0.0, 2.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], 2.0, PI).unwrap();
    let prof1 = interp_curve(&[[20.0, 0.0, 0.0], [20.0, 5.0, 4.0], [20.0, 10.0, 0.0]], 2, 1).unwrap();
    let canopy = sweep2(&rail1, &rail2, &[prof0, prof1], false).unwrap();
    let [u0, u1] = surface_domain_u(&canopy);
    let [v0, v1] = surface_domain_v(&canopy);
    assert!(distance(surface_point(&canopy, u0, v0), [0.0, 0.0, 0.0]) < 1e-3);
    assert!(distance(surface_point(&canopy, u1, v0), [0.0, 4.0, 0.0]) < 1e-3);
    assert!(distance(surface_point(&canopy, 0.5 * (u0 + u1), v1), [20.0, 5.0, 4.0]) < 0.25);
    assert!(surface_area(&canopy, None).value > 120.0);

    // 2. Tapered helix_curve accuracy
    let spiral = helix_curve([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 15.0, 3.0, 3.0, 6.0).unwrap();
    let [ht0, ht1] = curve_domain(&spiral);
    assert!(distance(curve_point(&spiral, ht0), [3.0, 0.0, 0.0]) < 1e-9);
    assert!(distance(curve_point(&spiral, ht1), [6.0, 0.0, 15.0]) < 1e-9);

    // 3. External thread_surfaces -> closed solid + boolean union with bolt head
    let ext_thread: Vec<NurbsSurface> =
        thread_surfaces([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], 4.0, 2.0, 6.0, false)
            .unwrap()
            .into_iter()
            .enumerate()
            .map(|(i, s)| NurbsSurface::new(format!("th-ext-{i}"), s).unwrap())
            .collect();
    assert!(
        is_closed_solid(&ext_thread, TOL),
        "external thread naked edges: {:?}",
        naked_edges(&ext_thread, TOL).len()
    );
    let v_ext = solid_volume(&ext_thread);
    let r_min = 4.0 - (5.0 / 8.0) * (3.0_f64.sqrt() * 0.5) * 2.0;
    assert!(v_ext > PI * r_min * r_min * 6.0 && v_ext < PI * 16.0 * 6.0);

    let bolt_head = make_box("head", [-6.0, -6.0, 0.0], [6.0, 6.0, 2.5]);
    let bolt = boolean_faces(&bolt_head, &ext_thread, BooleanOp::Union, TOL).unwrap();
    assert!(is_closed_solid(&bolt, TOL));
    assert!(solid_volume(&bolt) > 12.0 * 12.0 * 2.5 + PI * r_min * r_min * 5.5);

    // 4. Internal tap thread_surfaces -> closed solid + boolean difference from nut block
    let tap_thread: Vec<NurbsSurface> =
        thread_surfaces([0.0, 0.0, -1.0], [0.0, 0.0, 1.0], 4.0, 2.0, 6.0, true)
            .unwrap()
            .into_iter()
            .enumerate()
            .map(|(i, s)| NurbsSurface::new(format!("th-tap-{i}"), s).unwrap())
            .collect();
    assert!(is_closed_solid(&tap_thread, TOL));
    let nut_blank = make_box("nut", [-7.0, -7.0, 0.0], [7.0, 7.0, 4.0]);
    let tapped_nut = boolean_faces(&nut_blank, &tap_thread, BooleanOp::Difference, TOL).unwrap();
    assert!(is_closed_solid(&tapped_nut, TOL));
    let nut_vol = solid_volume(&tapped_nut);
    assert!(nut_vol < 14.0 * 14.0 * 4.0 - PI * r_min * r_min * 4.0);
    assert!(nut_vol > 14.0 * 14.0 * 4.0 - PI * 4.2 * 4.2 * 4.0);
}

#[test]
fn chamfer_solid_edges_box_cylinder_semantic_and_all_12_edges() {
    let bx = make_box("bx", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    // 1. 4 vertical edges of 10x10x10 box with symmetric setback d = 1.5
    //    Each 90° chamfer removes right triangle of area 0.5 * d^2 over height 10 -> 4 * 0.5 * 2.25 * 10 = 45.0
    let vert_chamfer = chamfer_solid_edges(
        &bx,
        &[EdgeSelector::Semantic("vertical".to_string())],
        1.5,
        TOL,
    )
    .unwrap();
    assert_eq!(vert_chamfer.len(), 10);
    assert!(is_closed_solid(&vert_chamfer, TOL));
    assert!((solid_volume(&vert_chamfer) - 955.0).abs() < 0.2);

    // 2. Top rim (4 horizontal top edges with 4 mitred corners) on 10x10x10 box, d = 1.0
    let top_chamfer = chamfer_solid_edges(
        &bx,
        &[EdgeSelector::Semantic("top_rim".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&top_chamfer, TOL));
    // Analytical volume: top slice [z=9..10] becomes a square frustum from 10x10 to 8x8 of height 1:
    // V = 10*10*9 + (1/3)*(100 + 80 + 64) = 900 + 81.333333 = 981.333333!
    assert!(
        (solid_volume(&top_chamfer) - (900.0 + 244.0 / 3.0)).abs() < 0.2,
        "got {}, expected {}",
        solid_volume(&top_chamfer),
        900.0 + 244.0 / 3.0
    );

    // 3. All 12 edges of a 6x6x6 cube with d = 0.8 (18 faces meeting at 3-way corners)
    let cube = make_box("cube", [0.0, 0.0, 0.0], [6.0, 6.0, 6.0]);
    let all_chamfer = chamfer_solid_edges(&cube, &[EdgeSelector::All], 0.8, TOL).unwrap();
    assert_eq!(all_chamfer.len(), 18);
    assert!(is_closed_solid(&all_chamfer, TOL));

    // 4. Closed circular top_rim of a cylinder (R = 4, H = 10, d = 0.8)
    let cyl = make_cylinder("cyl", [0.0, 0.0, 0.0], 10.0, 4.0, true);
    let cyl_chamfer = chamfer_solid_edges(
        &cyl,
        &[EdgeSelector::Semantic("top_rim".to_string())],
        0.8,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&cyl_chamfer, TOL));
    let d = 0.8_f64;
    let r = 4.0_f64;
    let exp_cyl_vol = PI * r * r * 10.0 - PI * d * d * (r - d / 3.0);
    assert!(
        (solid_volume(&cyl_chamfer) - exp_cyl_vol).abs() < 0.15,
        "got {}, expected {exp_cyl_vol}",
        solid_volume(&cyl_chamfer)
    );
}

#[test]
fn shell_solid_open_box_cylinder_cup_nonconvex_l_bracket_and_closed_void() {
    // 1. Open-top 10x10x10 box with wall thickness t = 1.0 -> exact volume 1000 - 8*8*9 = 424.0
    let bx = make_box("bx", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let top_idx = pick_brep_faces(&bx, &[FaceSelector::Semantic("top".to_string())], TOL).unwrap();
    assert_eq!(top_idx.len(), 1);
    let shelled_box = shell_solid(
        &bx,
        &[FaceSelector::Semantic("top".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&shelled_box, TOL));
    assert!(
        (solid_volume(&shelled_box) - 424.0).abs() < 0.5,
        "shelled box volume got {}, expected 424.0",
        solid_volume(&shelled_box)
    );

    // 2. Open-top cylinder cup (R = 4, H = 10, t = 1.0) -> exact volume pi*(16*10 - 9*9) = 79*pi
    let cyl = make_cylinder("cyl", [0.0, 0.0, 0.0], 10.0, 4.0, true);
    let cup = shell_solid(
        &cyl,
        &[FaceSelector::Semantic("top".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&cup, TOL));
    let exp_cup = 79.0 * PI;
    assert!(
        (solid_volume(&cup) - exp_cup).abs() < 0.5,
        "cup volume got {}, expected {exp_cup}",
        solid_volume(&cup)
    );

    // 3. Non-convex L-bracket housing ([0,10]x[0,10]x[0,6] \ [4,10]x[4,10]x[-1,7]), open "top", t = 1.0
    //    Outer vol = (100 - 36) * 6 = 384; inner L-cavity = ([1,9]x[1,9] \ [3,9]x[3,9]) x [1,6] = (64 - 36) * 5 = 140
    //    Expected shelled housing vol = 384 - 140 = 244.0!
    let l_base = make_box("lb", [0.0, 0.0, 0.0], [10.0, 10.0, 6.0]);
    let l_cut = make_box("lc", [4.0, 4.0, -1.0], [11.0, 11.0, 7.0]);
    let l_solid = boolean_faces(&l_base, &l_cut, BooleanOp::Difference, TOL).unwrap();
    let l_housing = shell_solid(
        &l_solid,
        &[FaceSelector::Semantic("top".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    assert!(is_closed_solid(&l_housing, TOL));
    assert!(
        (solid_volume(&l_housing) - 244.0).abs() < 0.8,
        "L-bracket housing volume got {}, expected 244.0",
        solid_volume(&l_housing)
    );

    // 4. Closed hollow void shell (open_faces = &[]) on sphere R = 5, t = 1.0 -> BREP_WITH_VOIDS
    let sph = make_sphere("sph", [0.0, 0.0, 0.0], 5.0);
    let hollow_sph = shell_solid(&sph, &[], 1.0, TOL).unwrap();
    assert!(is_closed_solid(&hollow_sph, TOL));
    let h_mesh = solid_mesh(&hollow_sph, Some(TOL));
    assert!(!point_in_solid([0.0, 0.0, 0.0], &h_mesh));
    assert!(point_in_solid([4.5, 0.0, 0.0], &h_mesh));
    let exp_hollow = (4.0 / 3.0) * PI * (125.0 - 64.0);
    assert!((solid_volume(&hollow_sph) - exp_hollow).abs() < 1.5);
    let (void_step, void_warn) = export_step(
        &[ModelObject::PolySurface(
            PolySurface::new("hollow_sph", hollow_sph).unwrap(),
        )],
        &ExportStepOptions::default(),
    );
    assert!(void_warn.is_empty());
    assert!(void_step.contains("BREP_WITH_VOIDS("));
}

#[test]
fn project_curve_to_faces_and_section_faces_with_plane_accuracy() {
    // 1. Section shelled open-top cylinder cup (R_out = 4, R_in = 3, H = 10) at z = 5
    //    -> 2 closed concentric curves of lengths 8*pi and 6*pi
    let cyl = make_cylinder("cyl", [0.0, 0.0, 0.0], 10.0, 4.0, true);
    let cup = shell_solid(
        &cyl,
        &[FaceSelector::Semantic("top".to_string())],
        1.0,
        TOL,
    )
    .unwrap();
    let mut sec_plane = Plane::world_xy();
    sec_plane.origin = [0.0, 0.0, 5.0];
    let sections = section_faces_with_plane(&cup, &sec_plane, TOL).unwrap();
    assert_eq!(sections.len(), 2, "expected inner and outer concentric rings");
    assert!(sections.iter().all(|c| c.is_closed()));
    let mut lens: Vec<f64> = sections.iter().map(|c| curve_length(&c.data)).collect();
    lens.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert!((lens[0] - 6.0 * PI).abs() < 0.05, "inner ring len {}", lens[0]);
    assert!((lens[1] - 8.0 * PI).abs() < 0.05, "outer ring len {}", lens[1]);

    // 2. Project a circle of radius 2.0 at z = 10 along -Z onto a sphere of radius 5.0
    //    -> 2 projected rings (upper z = +sqrt(21) and lower z = -sqrt(21)) lying on sphere R = 5
    let sph = make_sphere("sph", [0.0, 0.0, 0.0], 5.0);
    let circ = make_circle([0.0, 0.0, 10.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2.0).unwrap();
    let projected = project_curve_to_faces(&circ, &sph, [0.0, 0.0, -1.0], TOL).unwrap();
    assert_eq!(projected.len(), 2);
    for pc in &projected {
        assert!(pc.is_closed());
        let [t0, t1] = pc.domain();
        for k in 0..=16 {
            let p = pc.point_at(t0 + (t1 - t0) * (k as f64 / 16.0));
            assert!((length(p) - 5.0).abs() < 5e-3, "point off sphere: {p:?}");
            assert!((p[0].hypot(p[1]) - 2.0).abs() < 5e-3, "point off cylinder r=2: {p:?}");
        }
    }

    // 3. Project a diagonal line across multiple faces of a box
    let bx = make_box("bx", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let diag_line = line_curve([2.0, 2.0, 20.0], [8.0, 8.0, 20.0]).unwrap();
    let proj_box = project_curve_to_faces(&diag_line, &bx, [0.0, 0.0, -1.0], TOL).unwrap();
    assert_eq!(proj_box.len(), 2, "top and bottom face projections");
}
