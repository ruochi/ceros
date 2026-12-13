use std::f64::consts::PI;

use ceros_core::arrange::{
    arrange_regions, classify_nested_loops, split_region_default,
};
use ceros_core::geom2d::{region_area, signed_area, Region};
use ceros_core::triangulate::{triangulate_loops, triangulate_region};
use ceros_core::vec::Vec2;

fn square_region() -> Region {
    Region {
        outer: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
        holes: Vec::new(),
    }
}

fn circle_poly(cx: f64, cy: f64, r: f64, n: usize, close: bool) -> Vec<Vec2> {
    let count = if close { n + 1 } else { n };
    (0..count)
        .map(|i| {
            let ang = (i as f64 / n as f64) * 2.0 * PI;
            [cx + r * ang.cos(), cy + r * ang.sin()]
        })
        .collect()
}

fn total_area(regions: &[Region]) -> f64 {
    regions.iter().map(region_area).sum()
}

#[test]
fn arrange_line_across_splits_square_in_two() {
    let sq = square_region();
    let parts = split_region_default(&sq, &[vec![[0.0, 0.3], [0.5, 0.4], [1.0, 0.3]]]);
    assert_eq!(parts.len(), 2);
    assert!((total_area(&parts) - 1.0).abs() < 1e-12);
}

#[test]
fn arrange_closed_loop_inside_gives_disk_and_holed_square() {
    let sq = square_region();
    let parts = split_region_default(&sq, &[circle_poly(0.5, 0.5, 0.25, 48, true)]);
    assert_eq!(parts.len(), 2);
    assert!(parts.iter().any(|p| p.holes.len() == 1));
    assert!((total_area(&parts) - 1.0).abs() < 1e-12);
}

#[test]
fn arrange_dangling_pieces_and_outside_segments_ignored() {
    let sq = square_region();
    let parts = split_region_default(
        &sq,
        &[
            vec![[0.2, 0.2], [0.6, 0.6]],
            vec![[1.5, 0.5], [2.0, 0.5]],
        ],
    );
    assert_eq!(parts.len(), 1);
    assert!((total_area(&parts) - 1.0).abs() < 1e-12);
}

#[test]
fn arrange_crossing_cuts_over_holed_region() {
    let mut hole = circle_poly(0.5, 0.5, 0.1, 48, false);
    hole.reverse();
    let holed = Region {
        outer: square_region().outer,
        holes: vec![hole],
    };
    let parts = split_region_default(
        &holed,
        &[
            vec![[0.5, 0.0], [0.5, 1.0]],
            vec![[0.0, 0.5], [1.0, 0.5]],
        ],
    );
    assert_eq!(parts.len(), 4);
    assert!((total_area(&parts) - region_area(&holed)).abs() < 1e-12);
}

#[test]
fn arrange_cuts_ending_within_boundary_touch_tolerance() {
    let sq = square_region();
    let parts = split_region_default(&sq, &[vec![[0.4, -3e-8], [0.6, 1.0 + 2e-8]]]);
    assert_eq!(parts.len(), 2);
    assert!((total_area(&parts) - 1.0).abs() < 1e-6);
}

#[test]
fn arrange_regions_and_nested_outer_hole_island_classification() {
    let outer = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
    let hole = circle_poly(5.0, 5.0, 3.0, 32, false);
    let island = circle_poly(5.0, 5.0, 1.0, 24, false);

    let nested = classify_nested_loops(&[outer.clone(), hole.clone(), island.clone()]);
    assert_eq!(nested.len(), 2);
    let holed = nested.iter().find(|r| r.holes.len() == 1).unwrap();
    assert!(signed_area(&holed.outer) > 0.0);
    assert!(signed_area(&holed.holes[0]) < 0.0);

    let arranged = arrange_regions(&[outer, hole, island]);
    assert_eq!(arranged.len(), 2);
    assert!(arranged.iter().any(|r| r.holes.len() == 1));
    assert!(arranged.iter().any(|r| r.holes.is_empty()));
}

#[test]
fn triangulates_square_with_round_hole_and_interior_points() {
    let outer: Vec<Vec2> = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let hole: Vec<Vec2> = (0..24)
        .map(|i| {
            let ang = -(i as f64) * PI / 12.0;
            [0.5 + 0.2 * ang.cos(), 0.5 + 0.2 * ang.sin()]
        })
        .collect();
    let mut interior: Vec<Vec2> = Vec::new();
    for i in 1..10 {
        for j in 1..10 {
            let p = [i as f64 / 10.0, j as f64 / 10.0];
            if (p[0] - 0.5).hypot(p[1] - 0.5) > 0.25 {
                interior.push(p);
            }
        }
    }

    let reg = Region {
        outer: outer.clone(),
        holes: vec![hole.clone()],
    };
    let tri = triangulate_region(&reg, &interior);
    let tri2 = triangulate_loops(&outer, &[hole], &interior);
    assert_eq!(tri, tri2);

    let mut area = 0.0;
    let mut neg = 0usize;
    for chunk in tri.triangles.chunks_exact(3) {
        let a = tri.points[chunk[0]];
        let b = tri.points[chunk[1]];
        let c = tri.points[chunk[2]];
        let tri_area = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) * 0.5;
        area += tri_area;
        if tri_area <= 0.0 {
            neg += 1;
        }
    }
    let hole_area = 24.0 * 0.5 * 0.04 * (PI / 12.0).sin();
    assert_eq!(neg, 0);
    assert!((area - (1.0 - hole_area)).abs() < 1e-9);
    assert_eq!(tri.points.len(), 28 + interior.len());
}
