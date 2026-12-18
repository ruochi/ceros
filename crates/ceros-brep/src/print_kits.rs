//! Native pure-Rust 3D-printing snap-fit connectors and standard maker hardware mounts:
//! - `add_snap_fit` / `build_snap_fit_solid` (`rs.AddSnapFit`): $45^\circ$ self-supporting cantilever hook with root gusset
//! - `build_mount` (`rs.AddMount`):
//!   - `"gridfinity"` (Zack Freedman 42mm pitch stepped foot + corner magnet/screw pockets)
//!   - `"skadis"` (IKEA Skådis 40mm / 20mm staggered pegboard L-hooks with $45^\circ$ print bevels)
//!   - `"gopro"` (2- or 3-prong Ø15mm action-camera clevis mount with horizontal M5 teardrop/round bore)
//!   - `"vesa"` (75mm / 100mm rounded VESA plate with 4×M4 clearance or countersunk holes)
//!   - `"extrusion2020"` (2020 V-slot / T-slot aluminum extrusion bracket with 5.8mm alignment tongues + M5 counterbore)
//!   - `"din35"` (EN 50022 35×7.5mm DIN-rail clip block with fixed top lip and compliant bottom catch latch)

use std::f64::consts::PI;

use ceros_core::arc::make_arc;
use ceros_core::construct::{box_from_bounds, cylinder_surfaces, line_curve, polyline_curve, Plane};
use ceros_core::curve::CurveData;
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::knot_ops::split_surface_at_creases;
use ceros_core::offset::join_curves;
use ceros_core::surface::SurfaceData;
use ceros_core::vec::{add, cross, normalize, scale, sub, Vec2, Vec3};

use crate::brep::{
    boolean_faces, cap_planar_holes_faces, is_closed_solid, orient_outward, point_in_solid,
    require_closed, solid_mesh, BooleanOp,
};
use crate::mech::{
    bore_cutter_solid, cut_holes_with_options, extrude_closed_curve_solid, face_workplane,
    rounded_rect_curve, CutDepth, FaceCoord, FitClass, HoleDiameterSpec, HoleKind, HoleOptions,
    PrintProfile,
};
use crate::objects::NurbsSurface;
use crate::render::SceneAnchor3D;
use crate::shell::FaceSelector;

// ============================================================================
// 1. Cantilever Snap-Fit Hook (`rs.AddSnapFit`)
// ============================================================================

/// Parameters for a $45^\circ$ self-supporting cantilever snap-fit latch.
#[derive(Debug, Clone, Copy)]
pub struct SnapFitParams {
    pub at: FaceCoord,
    pub width: f64,
    pub height: f64,
    pub thickness: f64,
    pub overhang: f64,
    pub dir: Vec2,
}

impl Default for SnapFitParams {
    fn default() -> Self {
        Self {
            at: FaceCoord::Local2D([0.0, 0.0]),
            width: 8.0,
            height: 12.0,
            thickness: 1.8,
            overhang: 1.2,
            dir: [1.0, 0.0],
        }
    }
}

/// Construct a standalone closed B-Rep cantilever snap-fit solid anchored on `plane`
/// (extending `-embed` below `plane` when boolean-unioning onto a parent solid).
pub fn build_snap_fit_solid(
    plane: &Plane,
    params: &SnapFitParams,
    embed: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    if !(params.width > tol * 20.0 && params.width.is_finite()) {
        return fail("BAD_WIDTH", format!("AddSnapFit: width must be > 0, got {}.", params.width));
    }
    if !(params.thickness > tol * 20.0 && params.thickness.is_finite()) {
        return fail(
            "BAD_THICKNESS",
            format!("AddSnapFit: thickness must be > 0, got {}.", params.thickness),
        );
    }
    if !(params.overhang > tol * 10.0 && params.overhang.is_finite()) {
        return fail(
            "BAD_OVERHANG",
            format!("AddSnapFit: overhang must be > 0, got {}.", params.overhang),
        );
    }
    let min_h = params.overhang + 0.5 * params.thickness + 1.2;
    if !(params.height >= min_h && params.height.is_finite()) {
        return fail_hint(
            "BAD_HEIGHT",
            format!(
                "AddSnapFit: height ({}) is too short for thickness ({}) and overhang ({}).",
                params.height, params.thickness, params.overhang
            ),
            format!("Use height >= {min_h:.2}."),
        );
    }
    let dir_len = (params.dir[0] * params.dir[0] + params.dir[1] * params.dir[1]).sqrt();
    if !(dir_len > 1e-9 && dir_len.is_finite()) {
        return fail("BAD_DIRECTION", "AddSnapFit: dir must be a non-zero [dx, dy] vector.");
    }
    let d2 = [params.dir[0] / dir_len, params.dir[1] / dir_len];

    let up = plane.z_axis;
    let hook_dir = normalize(add(scale(plane.x_axis, d2[0]), scale(plane.y_axis, d2[1])));
    let lat_dir = normalize(cross(up, hook_dir));
    let base_center = params.at.to_world_on_plane(plane);

    let t = params.thickness;
    let h = params.height;
    let ov = params.overhang;
    let x_back = -0.5 * t;
    let x_front = 0.5 * t;
    let gusset = (0.45 * t).min(0.18 * h);
    let x_tip_front = x_front - 0.30 * t;
    let x_nose = x_front + ov;
    let ramp_drop = x_nose - x_tip_front; // exact 45° self-supporting entry wedge
    let z_nose = (h - ramp_drop).max(gusset + 0.8);
    let z_ledge = (z_nose - 0.35).max(gusset + 0.45);

    // Build profile on the `-0.5 * width` lateral side and extrude `+width` along `lat_dir`.
    let side_origin = sub(base_center, scale(lat_dir, 0.5 * params.width));
    let pt = |x: f64, z: f64| -> Vec3 { add(side_origin, add(scale(hook_dir, x), scale(up, z))) };

    let mut poly = Vec::with_capacity(12);
    if embed > tol * 5.0 {
        poly.push(pt(x_back - gusset, -embed));
        poly.push(pt(x_front + gusset, -embed));
        poly.push(pt(x_front + gusset, 0.0));
    } else {
        poly.push(pt(x_back - gusset, 0.0));
        poly.push(pt(x_front + gusset, 0.0));
    }
    poly.push(pt(x_front, gusset));
    poly.push(pt(x_front, z_ledge));
    poly.push(pt(x_nose, z_ledge));
    poly.push(pt(x_nose, z_nose));
    poly.push(pt(x_tip_front, h));
    poly.push(pt(x_back, h));
    poly.push(pt(x_back, gusset));
    if embed > tol * 5.0 {
        poly.push(pt(x_back - gusset, 0.0));
    }
    let first = poly[0];
    poly.push(first);

    let crv = polyline_curve(&poly)?;
    extrude_closed_curve_solid(&crv, scale(lat_dir, params.width), tol)
}

/// Anchor and boolean-union a cantilever snap-fit onto `faces` at `(face_selector, params.at)`.
pub fn add_snap_fit_to_solid(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    params: &SnapFitParams,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddSnapFit")?;
    let wp = face_workplane(faces, face_selector, tol)?;
    let sm = solid_mesh(faces, Some(tol));
    let probe_pt = params.at.to_world_on_plane(&wp.plane);

    let mut embed = (wp.solid_span * 0.15).clamp(tol * 40.0, 0.5);
    for _ in 0..5 {
        let test_pt = sub(probe_pt, scale(wp.plane.z_axis, embed * 1.25));
        if point_in_solid(test_pt, &sm) {
            break;
        }
        embed *= 0.5;
    }
    embed = embed.max(tol * 20.0);

    let snap_solid = build_snap_fit_solid(&wp.plane, params, embed, tol)?;
    boolean_faces(faces, &snap_solid, BooleanOp::Union, tol)
}

// ============================================================================
// 2. Standard Maker & Industrial Mounts (`rs.AddMount`)
// ============================================================================

/// Specification for [`build_mount`].
#[derive(Debug, Clone)]
pub enum MountSpec {
    /// Zack Freedman `42 mm` pitch Gridfinity stepped baseplate foot (`ux × uy` units).
    Gridfinity {
        ux: usize,
        uy: usize,
        magnet_holes: bool,
        screw_holes: bool,
    },
    /// IKEA Skådis pegboard hook / mounting backplate (`40 mm` horizontal or `20 mm` staggered centres).
    Skadis {
        hooks: usize,
        spacing: f64,
        backplate: bool,
    },
    /// Standard GoPro action-camera `2`- or `3`-prong clevis mount (`Ø15 mm` knuckle, `M5` horizontal bore).
    GoPro {
        prongs: usize,
        height: f64,
        teardrop: bool,
    },
    /// VESA MIS-D monitor/arm mounting plate (`75×75` or `100×100 mm`, `4 × M4` holes).
    Vesa {
        size: f64,
        thickness: f64,
        countersunk: bool,
    },
    /// `2020` V-slot / T-slot aluminum extrusion mounting bracket (`5.8 mm` slot tongues + central `M5` hole).
    Extrusion2020 { length: f64 },
    /// Standard `35 × 7.5 mm` EN 50022 DIN-rail clip block with fixed top hook and compliant bottom latch.
    Din35 { width: f64 },
}

/// Generated closed solid mount with canonical name, layer, color, and datum anchors.
#[derive(Debug, Clone)]
pub struct MountResult {
    pub name: String,
    pub layer: String,
    pub color: [u8; 3],
    pub faces: Vec<NurbsSurface>,
    pub anchors: Vec<SceneAnchor3D>,
}

pub fn build_mount(
    spec: &MountSpec,
    profile: PrintProfile,
    tol: f64,
) -> NurbsResult<MountResult> {
    match spec {
        MountSpec::Gridfinity {
            ux,
            uy,
            magnet_holes,
            screw_holes,
        } => build_gridfinity_mount(*ux, *uy, *magnet_holes, *screw_holes, tol),
        MountSpec::Skadis {
            hooks,
            spacing,
            backplate,
        } => build_skadis_mount(*hooks, *spacing, *backplate, tol),
        MountSpec::GoPro {
            prongs,
            height,
            teardrop,
        } => build_gopro_mount(*prongs, *height, *teardrop, tol),
        MountSpec::Vesa {
            size,
            thickness,
            countersunk,
        } => build_vesa_mount(*size, *thickness, *countersunk, profile, tol),
        MountSpec::Extrusion2020 { length } => build_extrusion2020_mount(*length, profile, tol),
        MountSpec::Din35 { width } => build_din35_mount(*width, tol),
    }
}

fn box_solid(prefix: &str, min: Vec3, max: Vec3) -> NurbsResult<Vec<NurbsSurface>> {
    let mut out = Vec::with_capacity(6);
    for (i, sd) in box_from_bounds(min, max)?.into_iter().enumerate() {
        out.push(NurbsSurface::new(format!("{prefix}-{i}"), sd)?);
    }
    orient_outward(&mut out);
    Ok(out)
}

fn cyl_solid(prefix: &str, plane: &Plane, height: f64, radius: f64, tol: f64) -> NurbsResult<Vec<NurbsSurface>> {
    let mut side = Vec::with_capacity(1);
    for (i, sd) in cylinder_surfaces(plane, height, radius, false)?
        .into_iter()
        .enumerate()
    {
        side.push(NurbsSurface::new(format!("{prefix}-s-{i}"), sd)?);
    }
    let (mut capped, ok) = cap_planar_holes_faces(&side, tol);
    if !ok || !is_closed_solid(&capped, tol) {
        let mut fallback = Vec::with_capacity(3);
        for (i, sd) in cylinder_surfaces(plane, height, radius, true)?
            .into_iter()
            .enumerate()
        {
            fallback.push(NurbsSurface::new(format!("{prefix}-f-{i}"), sd)?);
        }
        orient_outward(&mut fallback);
        return Ok(fallback);
    }
    orient_outward(&mut capped);
    Ok(capped)
}

/// Stack compatible closed planar [`CurveData`] loops with degree-1 ruled bands and planar end caps.
fn ruled_stack_solid(prefix: &str, levels: &[CurveData], tol: f64) -> NurbsResult<Vec<NurbsSurface>> {
    if levels.len() < 2 {
        return fail("TOO_FEW_CURVES", "ruled_stack_solid requires >= 2 curves.");
    }
    let ref_knots = &levels[0].knots;
    let ref_deg = levels[0].degree;
    let ref_len = levels[0].cv.len();
    let mut walls = Vec::new();

    for (bi, pair) in levels.windows(2).enumerate() {
        let (c0, c1) = (&pair[0], &pair[1]);
        if c0.degree != ref_deg || c1.degree != ref_deg || c0.cv.len() != ref_len || c1.cv.len() != ref_len {
            return fail("INCOMPATIBLE", "ruled_stack_solid: curve CV counts differ.");
        }
        let srf = SurfaceData {
            degree_u: ref_deg,
            degree_v: 1,
            knots_u: ref_knots.clone(),
            knots_v: vec![0.0, 0.0, 1.0, 1.0],
            cv: c0
                .cv
                .iter()
                .zip(c1.cv.iter())
                .map(|(&a, &b)| vec![a, b])
                .collect(),
        };
        for (pi, piece) in split_surface_at_creases(&srf).into_iter().enumerate() {
            walls.push(NurbsSurface::new(format!("{prefix}-b{bi}-{pi}"), piece)?);
        }
    }

    let (mut capped, did_cap) = cap_planar_holes_faces(&walls, tol);
    if !did_cap || !is_closed_solid(&capped, tol) {
        return fail("CAP_FAILED", "ruled_stack_solid: failed to cap stepped solid.");
    }
    orient_outward(&mut capped);
    Ok(capped)
}

fn build_gridfinity_mount(
    ux: usize,
    uy: usize,
    magnet_holes: bool,
    screw_holes: bool,
    tol: f64,
) -> NurbsResult<MountResult> {
    if ux == 0 || uy == 0 || ux > 16 || uy > 16 {
        return fail(
            "BAD_GRIDFINITY_UNITS",
            format!("AddMount('gridfinity'): ux ({ux}) and uy ({uy}) must be in 1..=16."),
        );
    }
    let pitch = 42.0;
    let outer_w = (ux as f64) * pitch - 0.5;
    let outer_d = (uy as f64) * pitch - 0.5;
    let deck_top_z = 7.0;

    let mut body = if ux == 1 && uy == 1 {
        // Exact 1-piece ruled NURBS loft for 1x1 cell (`0.8mm / 1.8mm / 2.15mm` 45° stepped base + 7mm deck)
        let mk = |z: f64, span: f64, r: f64| -> NurbsResult<CurveData> {
            let pl = Plane::world_xy().with_origin([0.0, 0.0, z]);
            rounded_rect_curve(&pl, span, span, r, true)
        };
        let levels = vec![
            mk(0.0, 35.6, 0.8)?,
            mk(0.8, 37.2, 1.6)?,
            mk(2.6, 37.2, 1.6)?,
            mk(4.75, 41.5, 3.75)?,
            mk(deck_top_z, 41.5, 3.75)?,
        ];
        ruled_stack_solid("gf1x1", &levels, tol)?
    } else {
        // Top uniting platform deck (`z = 4.75 .. 7.0`) + individual stepped feet penetrating cleanly to `z = 5.35`
        let deck_pl = Plane::world_xy().with_origin([0.0, 0.0, 4.75]);
        let deck_crv = rounded_rect_curve(&deck_pl, outer_w, outer_d, 3.75, true)?;
        let mut acc = extrude_closed_curve_solid(&deck_crv, [0.0, 0.0, deck_top_z - 4.75], tol)?;

        for iy in 0..uy {
            for ix in 0..ux {
                let cx = ((ix as f64) - 0.5 * ((ux - 1) as f64)) * pitch;
                let cy = ((iy as f64) - 0.5 * ((uy - 1) as f64)) * pitch;
                let mk = |z: f64, span: f64, r: f64| -> NurbsResult<CurveData> {
                    let pl = Plane::world_xy().with_origin([cx, cy, z]);
                    rounded_rect_curve(&pl, span, span, r, true)
                };
                let foot_levels = vec![
                    mk(0.0, 35.6, 0.8)?,
                    mk(0.8, 37.2, 1.6)?,
                    mk(2.6, 37.2, 1.6)?,
                    mk(4.55, 41.1, 3.55)?,
                    mk(5.35, 41.1, 3.55)?,
                ];
                let foot = ruled_stack_solid(&format!("gf-{ix}-{iy}"), &foot_levels, tol)?;
                acc = boolean_faces(&acc, &foot, BooleanOp::Union, tol)?;
            }
        }
        acc
    };

    // Optional Ø6.2 × 2.2mm press-fit corner magnet pockets & coaxial Ø3.2mm M3 screw holes per 1x1 cell
    if magnet_holes || screw_holes {
        let overshoot = 0.6;
        let up_dir = [0.0, 0.0, 1.0];
        for iy in 0..uy {
            for ix in 0..ux {
                let cx = ((ix as f64) - 0.5 * ((ux - 1) as f64)) * pitch;
                let cy = ((iy as f64) - 0.5 * ((uy - 1) as f64)) * pitch;
                for sx in [-13.0, 13.0] {
                    for sy in [-13.0, 13.0] {
                        let hx = cx + sx;
                        let hy = cy + sy;
                        if screw_holes {
                            let pl = Plane::from_normal([hx, hy, -overshoot], up_dir)?;
                            let screw_cyl =
                                cyl_solid("gf-screw", &pl, overshoot + 5.6, 1.6, tol)?;
                            body = boolean_faces(&body, &screw_cyl, BooleanOp::Difference, tol)?;
                        }
                        if magnet_holes {
                            let pl = Plane::from_normal([hx, hy, -(overshoot + 0.1)], up_dir)?;
                            let mag_cyl =
                                cyl_solid("gf-mag", &pl, (overshoot + 0.1) + 2.2, 3.1, tol)?;
                            body = boolean_faces(&body, &mag_cyl, BooleanOp::Difference, tol)?;
                        }
                    }
                }
            }
        }
    }

    let name = format!("gridfinity_{ux}x{uy}");
    let anchors = vec![SceneAnchor3D {
        name: format!("{name}.deck_top"),
        label: Some(format!("Gridfinity {ux}x{uy} ({outer_w:.1}×{outer_d:.1}mm)")),
        kind: "mount_datum".to_string(),
        point: [0.0, 0.0, deck_top_z],
        point_b: None,
        normal: Some([0.0, 0.0, 1.0]),
        value: Some(pitch),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [68, 122, 196],
        faces: body,
        anchors,
    })
}

fn build_skadis_mount(
    hooks: usize,
    spacing: f64,
    backplate: bool,
    tol: f64,
) -> NurbsResult<MountResult> {
    if hooks == 0 || hooks > 16 {
        return fail("BAD_HOOKS", format!("AddMount('skadis'): hooks must be in 1..=16, got {hooks}."));
    }
    if !(spacing > 6.0 && spacing.is_finite()) {
        return fail("BAD_SPACING", format!("AddMount('skadis'): spacing must be > 6.0, got {spacing}."));
    }

    let hook_w = 4.6;
    let staggered = (spacing - 20.0).abs() < 1.0;
    let max_z_shift = if staggered && hooks > 1 { 20.0 } else { 0.0 };
    let span_x = ((hooks - 1) as f64) * spacing;

    // Build front mounting plate (or compact tie bar if `backplate == false` and `hooks > 1`)
    let mut acc: Option<Vec<NurbsSurface>> = if backplate {
        let pw = (span_x + 16.0).max(16.0);
        let ph = 25.0 + max_z_shift;
        Some(box_solid(
            "skadis-plate",
            [-0.5 * pw, 0.0, 0.0],
            [0.5 * pw, 4.0, ph],
        )?)
    } else if hooks > 1 {
        let pw = span_x + hook_w + 4.0;
        let ph = 18.0 + max_z_shift;
        Some(box_solid(
            "skadis-bar",
            [-0.5 * pw, 0.0, 5.0],
            [0.5 * pw, 3.2, 5.0 + ph],
        )?)
    } else {
        None
    };

    let y_embed = if acc.is_some() { 0.8 } else { 3.0 };
    let z_base_offset = if acc.is_some() { 9.0 } else { 0.0 };

    for i in 0..hooks {
        let hx = ((i as f64) - 0.5 * ((hooks - 1) as f64)) * spacing;
        let hz = z_base_offset + if staggered && (i % 2 == 1) { 20.0 } else { 0.0 };
        // Side profile `(y, z)` of a 13mm-drop IKEA Skådis L-hook with 45° print-friendly bottom bevel
        // (`y ∈ [-9.2, y_embed]`, `z ∈ [hz, hz + 13.0]`, board gap `5.2 mm` across `y ∈ [-5.2, 0.0]`)
        let x0 = hx - 0.5 * hook_w;
        let poly = if acc.is_some() {
            vec![
                [x0, y_embed, hz + 13.0],
                [x0, -9.2, hz + 13.0],
                [x0, -9.2, hz + 3.0],
                [x0, -6.2, hz],
                [x0, -5.2, hz],
                [x0, -5.2, hz + 8.2],
                [x0, y_embed, hz + 8.2],
                [x0, y_embed, hz + 13.0],
            ]
        } else {
            // Standalone single hook with self-contained front mounting pad (`z = 0 .. 13.0`)
            vec![
                [x0, y_embed, 0.0],
                [x0, y_embed, 13.0],
                [x0, -9.2, 13.0],
                [x0, -9.2, 3.0],
                [x0, -6.2, 0.0],
                [x0, -5.2, 0.0],
                [x0, -5.2, 8.2],
                [x0, 0.0, 8.2],
                [x0, 0.0, 0.0],
                [x0, y_embed, 0.0],
            ]
        };
        let crv = polyline_curve(&poly)?;
        let hook_solid = extrude_closed_curve_solid(&crv, [hook_w, 0.0, 0.0], tol)?;
        acc = Some(match acc {
            Some(prev) => boolean_faces(&prev, &hook_solid, BooleanOp::Union, tol)?,
            None => hook_solid,
        });
    }

    let faces = acc.unwrap();
    let front_y = if backplate { 4.0 } else if hooks > 1 { 3.2 } else { 3.0 };
    let name = format!("skadis_{hooks}hook");
    let anchors = vec![SceneAnchor3D {
        name: format!("{name}.front_mount"),
        label: Some(format!("Skadis {hooks}×Hook ({spacing:.0}mm)")),
        kind: "mount_datum".to_string(),
        point: [0.0, front_y, 12.0],
        point_b: None,
        normal: Some([0.0, 1.0, 0.0]),
        value: Some(spacing),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [232, 184, 56],
        faces,
        anchors,
    })
}

fn build_gopro_mount(
    prongs: usize,
    height: f64,
    teardrop: bool,
    tol: f64,
) -> NurbsResult<MountResult> {
    if prongs != 2 && prongs != 3 {
        return fail_hint(
            "BAD_PRONGS",
            format!("AddMount('gopro'): prongs must be 2 or 3, got {prongs}."),
            "Use prongs=2 (male camera tab) or prongs=3 (female clevis base).",
        );
    }
    if !(height >= 14.0 && height.is_finite()) {
        return fail_hint(
            "BAD_HEIGHT",
            format!("AddMount('gopro'): height must be >= 14.0 mm (for Ø15mm knuckle), got {height}."),
            "Use height=16.0 (standard GoPro clevis height).",
        );
    }

    let fin_t = 3.0;
    let slot_gap = 3.2;
    let pitch = fin_t + slot_gap; // 6.2 mm
    let r_knuckle = 7.5; // Ø15.0 mm
    let base_h = 3.5;
    let z_axis = height - r_knuckle; // 8.5 mm for height = 16.0 mm
    let total_fin_span = (prongs as f64) * fin_t + ((prongs - 1) as f64) * slot_gap;
    let base_w = total_fin_span + 5.6;

    // Base mounting foot (`y ∈ [-10.0, +10.0]` strictly wider than `±7.5` knuckle so union is 100% transverse!)
    let mut acc = box_solid(
        "gopro-base",
        [-0.5 * base_w, -10.0, 0.0],
        [0.5 * base_w, 10.0, base_h],
    )?;

    // Build each fin from a single exact rational arch profile (`z = base_h - 0.6` up to `R=7.5` top arc)
    let z_root = (base_h - 0.6).min(z_axis - 0.5);
    for i in 0..prongs {
        let x0 = -0.5 * total_fin_span + (i as f64) * pitch;
        let p_bl = [x0, -r_knuckle, z_root];
        let p_br = [x0, r_knuckle, z_root];
        let p_tr = [x0, r_knuckle, z_axis];
        let p_tl = [x0, -r_knuckle, z_axis];
        let top_arc = make_arc(
            [x0, 0.0, z_axis],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            r_knuckle,
            r_knuckle,
            0.0,
            PI,
        );
        let fin_crv = join_curves(&[
            line_curve(p_bl, p_br)?,
            line_curve(p_br, p_tr)?,
            top_arc,
            line_curve(p_tl, p_bl)?,
        ])?;
        let fin_solid = extrude_closed_curve_solid(&fin_crv, [fin_t, 0.0, 0.0], tol)?;
        acc = boolean_faces(&acc, &fin_solid, BooleanOp::Union, tol)?;
    }

    // Horizontal Ø5.2mm M5 pivot bolt bore along +X (`teardrop` or circular)
    let bore_start = [-0.5 * base_w - 1.0, 0.0, z_axis];
    let bore = bore_cutter_solid(
        "gopro-m5",
        bore_start,
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        base_w + 2.0,
        2.6, // Ø5.2 mm
        teardrop,
        tol,
    )?;
    acc = boolean_faces(&acc, &bore, BooleanOp::Difference, tol)?;

    let name = format!("gopro_{prongs}prong");
    let anchors = vec![SceneAnchor3D {
        name: format!("{name}.pivot_axis"),
        label: Some(format!("GoPro {prongs}-Prong M5 Pivot")),
        kind: "mount_datum".to_string(),
        point: [0.0, 0.0, z_axis],
        point_b: None,
        normal: Some([1.0, 0.0, 0.0]),
        value: Some(5.2),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [54, 62, 72],
        faces: acc,
        anchors,
    })
}

fn build_vesa_mount(
    size: f64,
    thickness: f64,
    countersunk: bool,
    profile: PrintProfile,
    tol: f64,
) -> NurbsResult<MountResult> {
    if !(size >= 35.0 && size <= 400.0 && size.is_finite()) {
        return fail("BAD_SIZE", format!("AddMount('vesa'): size must be in 35..=400 mm, got {size}."));
    }
    if !(thickness >= 2.0 && thickness.is_finite()) {
        return fail(
            "BAD_THICKNESS",
            format!("AddMount('vesa'): thickness must be >= 2.0 mm, got {thickness}."),
        );
    }

    let outer = size + 20.0;
    let crv = rounded_rect_curve(&Plane::world_xy(), outer, outer, 10.0, true)?;
    let plate = extrude_closed_curve_solid(&crv, [0.0, 0.0, thickness], tol)?;

    let h = 0.5 * size;
    let coords = [
        FaceCoord::Local2D([-h, -h]),
        FaceCoord::Local2D([h, -h]),
        FaceCoord::Local2D([h, h]),
        FaceCoord::Local2D([-h, h]),
    ];
    let hole_kind = if countersunk && thickness >= 3.0 {
        HoleKind::Countersink
    } else {
        HoleKind::Clearance
    };
    let faces = cut_holes_with_options(
        &plate,
        &FaceSelector::Semantic("top".to_string()),
        &coords,
        &HoleDiameterSpec::parse_str("M4")?,
        hole_kind,
        CutDepth::ThroughAll,
        &HoleOptions {
            profile,
            fit: Some(FitClass::Clearance),
            ..HoleOptions::default()
        },
        tol,
    )?;

    let size_tag = size.round() as usize;
    let name = format!("vesa_{size_tag}");
    let anchors = vec![SceneAnchor3D {
        name: format!("{name}.center"),
        label: Some(format!("VESA {size_tag}×{size_tag} (4×M4)")),
        kind: "mount_datum".to_string(),
        point: [0.0, 0.0, thickness],
        point_b: None,
        normal: Some([0.0, 0.0, 1.0]),
        value: Some(size),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [110, 124, 140],
        faces,
        anchors,
    })
}

fn build_extrusion2020_mount(
    length_mm: f64,
    profile: PrintProfile,
    tol: f64,
) -> NurbsResult<MountResult> {
    if !(length_mm >= 14.0 && length_mm.is_finite()) {
        return fail_hint(
            "BAD_LENGTH",
            format!("AddMount('extrusion2020'): length must be >= 14.0 mm, got {length_mm}."),
            "Use length=24.0 (standard 2020 extrusion M5 bracket).",
        );
    }

    let half_l = 0.5 * length_mm;
    let tongue_h = 1.8;
    let flange_h = 5.5;
    let z_top = tongue_h + flange_h;

    // 20mm-wide flange plate (`z ∈ [1.8, 7.3]`)
    let mut acc = box_solid(
        "ext2020-flange",
        [-half_l, -10.0, tongue_h],
        [half_l, 10.0, z_top],
    )?;

    // Two 5.8mm-wide V-slot / T-slot anti-rotation alignment boss tongues flanking the central M5 T-nut zone
    let inner_clear = 4.6_f64.min(half_l - 2.2);
    if half_l - 0.8 > inner_clear + 1.2 {
        for sign in [-1.0, 1.0] {
            let xa = sign * inner_clear;
            let xb = sign * (half_l - 0.8);
            let (x_min, x_max) = (xa.min(xb), xa.max(xb));
            let tongue = box_solid(
                "ext2020-tongue",
                [x_min, -2.9, 0.0],
                [x_max, 2.9, tongue_h + 0.6],
            )?;
            acc = boolean_faces(&acc, &tongue, BooleanOp::Union, tol)?;
        }
    }

    // Central M5 socket-head counterbore (cbore_depth = 2.6mm leaves 2.9mm solid flange clamping thickness)
    acc = cut_holes_with_options(
        &acc,
        &FaceSelector::Semantic("top".to_string()),
        &[FaceCoord::Local2D([0.0, 0.0])],
        &HoleDiameterSpec::parse_str("M5")?,
        HoleKind::Counterbore,
        CutDepth::ThroughAll,
        &HoleOptions {
            cbore_depth_override: Some(2.6),
            profile,
            fit: Some(FitClass::Clearance),
            ..HoleOptions::default()
        },
        tol,
    )?;

    let name = "extrusion2020_mount".to_string();
    let anchors = vec![SceneAnchor3D {
        name: "extrusion2020_mount.slot_datum".to_string(),
        label: Some("2020 V-Slot / T-Slot M5 Mount".to_string()),
        kind: "mount_datum".to_string(),
        point: [0.0, 0.0, z_top],
        point_b: None,
        normal: Some([0.0, 0.0, 1.0]),
        value: Some(20.0),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [184, 62, 54],
        faces: acc,
        anchors,
    })
}

fn build_din35_mount(width: f64, tol: f64) -> NurbsResult<MountResult> {
    if !(width >= 4.0 && width.is_finite()) {
        return fail("BAD_WIDTH", format!("AddMount('din35'): width must be >= 4.0 mm, got {width}."));
    }

    // Standard EN 50022 35×7.5mm top-hat DIN rail clip laid flat in XY (`z = 0 .. width`)
    // for 0%-overhang support-free printing and continuous perimeter strength along the compliant latch arm.
    // Rail flanges span `y ∈ [-17.5, +17.5]` (`35.0 mm`); pocket span is `[-17.6, +17.7]` (`35.3 mm`).
    let poly = vec![
        [8.0, -20.8, 0.0],
        [8.0, 21.5, 0.0],
        [-4.5, 21.5, 0.0],
        [-4.5, 14.8, 0.0],
        [-1.6, 14.8, 0.0],
        [-1.6, 17.7, 0.0],
        [0.0, 17.7, 0.0],
        [0.0, -14.8, 0.0],
        [5.0, -14.8, 0.0],
        [5.0, -17.6, 0.0],
        [-1.6, -17.6, 0.0],
        [-1.6, -15.8, 0.0],
        [-4.2, -18.4, 0.0],
        [-4.2, -20.8, 0.0],
        [8.0, -20.8, 0.0],
    ];
    let crv = polyline_curve(&poly)?;
    let faces = extrude_closed_curve_solid(&crv, [0.0, 0.0, width], tol)?;

    let name = "din35_clip".to_string();
    let anchors = vec![SceneAnchor3D {
        name: "din35_clip.device_face".to_string(),
        label: Some(format!("DIN-35 EN 50022 Clip ({width:.1}mm)")),
        kind: "mount_datum".to_string(),
        point: [8.0, 0.0, 0.5 * width],
        point_b: None,
        normal: Some([1.0, 0.0, 0.0]),
        value: Some(35.0),
        owner_id: None,
    }];

    Ok(MountResult {
        name,
        layer: "mounts".to_string(),
        color: [56, 152, 92],
        faces,
        anchors,
    })
}
