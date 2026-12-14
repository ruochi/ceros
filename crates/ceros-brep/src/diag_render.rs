//! Multi-channel AI visual diagnostic renderer (`RenderStyle::{Diag, Topo, Zebra, Ruler, Xray, Section, Selectors}`).
//!
//! Designed specifically for Vision-Language Models (VLMs) and CAD engineers to spot geometric,
//! topological, parametric, and assembly defects that smooth human-oriented PBR studio renders hide:
//! - `Topo`: Trimmed NURBS `(u, v)` isocurves, triangle mesh + sliver detection, semantic edge colors
//!   (`3.4px` magenta naked edges, `3.2px` red-orange non-manifold edges, `1.2px` steel-blue G1/G2
//!   tangent seams, `1.8px` black G0 creases), and brick-red hazard stripes on flipped backfaces.
//! - `Zebra`: True Rhino `_Zebra` analytical NURBS reflection stripe curvature continuity map.
//! - `Ruler`: Calibrated millimeter border rulers, metric grid, `Z = 0` datum, RGB world origin triad,
//!   glare-free flat part colors, and `[P1..Pn]` part callout badges.
//! - `Xray`: Semi-transparent X-ray accumulation, dashed cyan occluded internal edges, live
//!   `LintReport` collision/gap/contact/naked markers, and automatic `4x` defect zoom-in inset crops.
//! - `Section`: Exact plane-mesh cross-section tomography with `45°/135°` part-colored mechanical
//!   hatching, bold cut contours, internal red collision cross-hatch, and 3D half-cutaway view.
//! - `Selectors`: Set-of-Mark B-Rep `[F0..Fn]` face & `[E0..En]` canonical edge index badges.
//! - `Diag`: Default `1920x1440` `2x2` 4-in-1 AI Diagnostic Master Sheet combining `[A] Ortho Rulers`,
//!   `[B] Topo + UV + Normals`, `[C] NURBS Zebra`, and `[D] X-Ray Lint + Defect Zoom` + legend bar.

use crate::lint::{LintReport, RelationKind};
use crate::render::{
    blend_rgb, camera_basis_for_view, clip_triangle_near, collect_scene_points,
    compute_or_validate_normals, dot_f32, downsample_2x2, draw_3d_segment_aa, edge_fn,
    encode_png_rgb, format_dim_value, glyph_5x7, normalize_f32, set_rgb, v3_add, v3_cross, v3_dot,
    v3_len, v3_scale, v3_sub, Camera, ClipVertex, EdgeRole, GBuffer, RenderItem,
    RenderOptions, RenderStyle, SceneBounds, ViewportRect, ViewKind,
};
use ceros_core::Vec3;

// Palette constants (sRGB)
const BG_TOPO: [u8; 3] = [0xEE, 0xF1, 0xF5];
const BG_ZEBRA: [u8; 3] = [0x1A, 0x20, 0x29];
const BG_RULER: [u8; 3] = [0xF7, 0xF8, 0xFA];
const BG_XRAY: [u8; 3] = [0x0F, 0x16, 0x22];
const BG_SECTION: [u8; 3] = [0xF5, 0xF4, 0xEF];
const BG_SELECTORS: [u8; 3] = [0xF2, 0xF4, 0xF7];

const INK_DARK: [u8; 3] = [0x14, 0x18, 0x1F];
const INK_LIGHT: [u8; 3] = [0xF4, 0xF6, 0xF9];
const COL_NAKED: [u8; 3] = [0xFF, 0x00, 0xAA];
const COL_NONMANIFOLD: [u8; 3] = [0xFF, 0x2A, 0x00];
const COL_TANGENT: [u8; 3] = [0x25, 0x63, 0xEB];
const COL_SEAM: [u8; 3] = [0x5A, 0x8C, 0xB8];
const COL_UV: [u8; 3] = [0xB4, 0x53, 0x09];
const COL_WIRE: [u8; 3] = [0x8A, 0x99, 0xAD];
const COL_SLIVER: [u8; 3] = [0xF5, 0x9E, 0x0B];
const COL_COLLIDE: [u8; 3] = [0xFF, 0x24, 0x24];
const COL_GAP: [u8; 3] = [0xF5, 0x9E, 0x0B];
const COL_CONTACT: [u8; 3] = [0x10, 0xB9, 0x81];
const COL_AXIS_X: [u8; 3] = [0xDC, 0x26, 0x26];
const COL_AXIS_Y: [u8; 3] = [0x16, 0xA3, 0x4A];
const COL_AXIS_Z: [u8; 3] = [0x25, 0x63, 0xEB];

#[derive(Clone, Copy, PartialEq, Eq)]
enum PassShader {
    TopoClay,
    Zebra,
    FlatPart,
    SelectorClay,
    CutawayClipY(i32), // clips world y < cut_y_micros * 1e-3
}

struct DefectFocus {
    priority: u8,
    center: Vec3,
    radius: f64,
    label: String,
    border: [u8; 3],
}

/// Top-level entry point for all non-Studio [`RenderStyle`]s.
pub(crate) fn render_diagnostic_png(
    items: &[RenderItem],
    options: &RenderOptions,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    match options.style {
        RenderStyle::Studio => unreachable!(),
        RenderStyle::Diag => render_master_diag_2x2(items, options, lint),
        style => render_single_style_sheet(items, options, style, lint),
    }
}

// ============================================================================
// 1. Default 2x2 4-in-1 AI Diagnostic Master Sheet (`RenderStyle::Diag`)
// ============================================================================

fn render_master_diag_2x2(
    items: &[RenderItem],
    options: &RenderOptions,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    let out_w = options.width.max(320) as usize;
    let out_h = options.height.max(240) as usize;
    let footer_h = if out_h >= 600 { 36usize } else { 22usize };
    let body_h = out_h.saturating_sub(footer_h).max(64);

    let ss_w = out_w * 2;
    let ss_body_h = body_h * 2;
    let mid_x = ss_w / 2;
    let mid_y = ss_body_h / 2;

    let mut gbuf = GBuffer::new(ss_w, ss_body_h, BG_RULER);
    let bounds = SceneBounds::from_items(items);
    let points = collect_scene_points(items);

    let view_3d = match options.view {
        ViewKind::Iso => ViewKind::Iso,
        _ => ViewKind::Perspective,
    };

    // Quadrant A (Top-Left): Split TOP (XY) + FRONT (XZ) Orthographic Rulers & Part IDs
    let vp_a_top = ViewportRect {
        x0: 0,
        y0: 0,
        w: mid_x / 2,
        h: mid_y,
    };
    let vp_a_front = ViewportRect {
        x0: mid_x / 2,
        y0: 0,
        w: mid_x - mid_x / 2,
        h: mid_y,
    };
    fill_ssaa_rect(&mut gbuf, ViewportRect { x0: 0, y0: 0, w: mid_x, h: mid_y }, BG_RULER);
    let mut ruler_opts = options.clone();
    ruler_opts.padding = 0.19;
    let cam_a_top = render_ruler_viewport(
        items,
        &points,
        bounds.as_ref(),
        ViewKind::Top,
        vp_a_top,
        &ruler_opts,
        &mut gbuf,
    );
    let cam_a_front = render_ruler_viewport(
        items,
        &points,
        bounds.as_ref(),
        ViewKind::Front,
        vp_a_front,
        &ruler_opts,
        &mut gbuf,
    );

    // Quadrant B (Top-Right): Topology + Trimmed NURBS UV Isocurves + Wireframe + Backfaces
    let vp_b = ViewportRect {
        x0: mid_x,
        y0: 0,
        w: ss_w - mid_x,
        h: mid_y,
    };
    fill_ssaa_rect(&mut gbuf, vp_b, BG_TOPO);
    render_topo_viewport(items, &points, bounds.as_ref(), view_3d, vp_b, options, &mut gbuf);

    // Quadrant C (Bottom-Left): Rhino `_Zebra` NURBS Reflection Curvature Stripes
    let vp_c = ViewportRect {
        x0: 0,
        y0: mid_y,
        w: mid_x,
        h: ss_body_h - mid_y,
    };
    fill_ssaa_rect(&mut gbuf, vp_c, BG_ZEBRA);
    render_zebra_viewport(items, &points, bounds.as_ref(), view_3d, vp_c, options, &mut gbuf);

    // Quadrant D (Bottom-Right): X-Ray + Internal Hidden Dashed Edges + Section Contour + Lint
    let vp_d = ViewportRect {
        x0: mid_x,
        y0: mid_y,
        w: ss_w - mid_x,
        h: ss_body_h - mid_y,
    };
    fill_ssaa_rect(&mut gbuf, vp_d, BG_XRAY);
    let cam_d = render_xray_viewport(
        items,
        &points,
        bounds.as_ref(),
        view_3d,
        vp_d,
        options,
        &mut gbuf,
    );

    // Resolve 2x2 SSAA body into output RGB image (out_w x out_h)
    let body_rgb = downsample_2x2(&gbuf.color, ss_w, ss_body_h, out_w, body_h);
    let mut rgb = vec![0x14u8; out_w * out_h * 3];
    rgb[..body_rgb.len()].copy_from_slice(&body_rgb);

    // Fill footer background (#141922)
    for y in body_h..out_h {
        for x in 0..out_w {
            set_rgb(&mut rgb, out_w, out_h, x, y, [0x14, 0x19, 0x22]);
        }
    }

    let out_mid_x = out_w / 2;
    let out_mid_y = body_h / 2;
    let out_quarter_x = out_mid_x / 2;

    // Post-SSAA 1x crisp overlays: Ortho Rulers + Part IDs (Panel A), Lint Markers & Auto-Zoom Crops (Panel D)
    let rect_a_top = (0, 0, out_quarter_x, out_mid_y);
    let rect_a_front = (out_quarter_x, 0, out_mid_x - out_quarter_x, out_mid_y);
    draw_ortho_rulers_1x(
        &mut rgb,
        out_w,
        out_h,
        rect_a_top,
        ViewKind::Top,
        &cam_a_top,
        bounds.as_ref(),
    );
    draw_ortho_rulers_1x(
        &mut rgb,
        out_w,
        out_h,
        rect_a_front,
        ViewKind::Front,
        &cam_a_front,
        bounds.as_ref(),
    );
    stamp_part_badges_1x(&mut rgb, out_w, out_h, rect_a_top, &cam_a_top, items);
    stamp_part_badges_1x(&mut rgb, out_w, out_h, rect_a_front, &cam_a_front, items);

    let rect_d = (out_mid_x, out_mid_y, out_w - out_mid_x, body_h - out_mid_y);
    draw_lint_overlays_and_zoom_crops_1x(
        &mut rgb,
        out_w,
        out_h,
        rect_d,
        &cam_d,
        items,
        bounds.as_ref(),
        lint,
        options,
    );

    // Panel dividers
    draw_vline(&mut rgb, out_w, out_h, out_mid_x, 0, body_h, [0x64, 0x74, 0x8B]);
    draw_vline(
        &mut rgb,
        out_w,
        out_h,
        out_quarter_x,
        0,
        out_mid_y,
        [0xCB, 0xD5, 0xE1],
    );
    draw_hline(&mut rgb, out_w, out_h, 0, out_w, out_mid_y, [0x64, 0x74, 0x8B]);
    draw_hline(&mut rgb, out_w, out_h, 0, out_w, body_h, [0x38, 0xBD, 0xF8]);

    // Panel HUD headers
    if options.show_labels {
        let scale = if out_w >= 1200 { 2 } else { 1 };
        draw_badge_1x(
            &mut rgb,
            out_w,
            out_h,
            10,
            8,
            "[A] TOP(XY)",
            [0x1E, 0x29, 0x3B],
            INK_LIGHT,
            scale.min(2),
        );
        draw_badge_1x(
            &mut rgb,
            out_w,
            out_h,
            out_quarter_x + 10,
            8,
            "FRONT(XZ) mm",
            [0x1E, 0x29, 0x3B],
            INK_LIGHT,
            scale.min(2),
        );
        let naked_total: usize = items
            .iter()
            .map(|it| {
                it.typed_edges
                    .iter()
                    .filter(|e| e.role == EdgeRole::Naked)
                    .count()
            })
            .sum();
        let b_hdr = format!(
            "[B] TOPO+UV+NORMALS  NAKED={naked_total}"
        );
        draw_badge_1x(
            &mut rgb,
            out_w,
            out_h,
            out_mid_x + 10,
            8,
            &b_hdr,
            if naked_total > 0 {
                COL_NAKED
            } else {
                [0x1E, 0x29, 0x3B]
            },
            INK_LIGHT,
            scale,
        );
        draw_badge_1x(
            &mut rgb,
            out_w,
            out_h,
            10,
            out_mid_y + 8,
            "[C] NURBS ZEBRA CURVATURE (G0/G1/G2)",
            [0x0F, 0x17, 0x2A],
            [0xF8, 0xFA, 0xFC],
            scale,
        );
        let d_hdr = match lint {
            Some(rep) if !rep.ok => format!("[D] XRAY+LINT  ! {} ERR / {} WARN", rep.error_count, rep.warning_count),
            Some(rep) if rep.warning_count > 0 => format!("[D] XRAY+LINT  ? {} WARN", rep.warning_count),
            _ => "[D] XRAY+SECTION+LINT  OK".to_string(),
        };
        let d_bg = match lint {
            Some(rep) if !rep.ok => [0xB9, 0x1C, 0x1C],
            Some(rep) if rep.warning_count > 0 => [0xB4, 0x53, 0x09],
            _ => [0x06, 0x5F, 0x46],
        };
        draw_badge_1x(
            &mut rgb,
            out_w,
            out_h,
            out_mid_x + 10,
            out_mid_y + 8,
            &d_hdr,
            d_bg,
            INK_LIGHT,
            scale,
        );
    }

    // Footer status & color legend bar
    draw_diag_footer_1x(&mut rgb, out_w, out_h, body_h, items, bounds.as_ref(), lint);

    encode_png_rgb(out_w as u32, out_h as u32, &rgb)
}

// ============================================================================
// 2. Single-Style Diagnostic Sheet (`Topo`, `Zebra`, `Ruler`, `Xray`, `Section`, `Selectors`)
// ============================================================================

fn render_single_style_sheet(
    items: &[RenderItem],
    options: &RenderOptions,
    style: RenderStyle,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    let out_w = options.width.max(32) as usize;
    let out_h = options.height.max(32) as usize;
    let ss_w = out_w * 2;
    let ss_h = out_h * 2;

    let bg = match style {
        RenderStyle::Topo => BG_TOPO,
        RenderStyle::Zebra => BG_ZEBRA,
        RenderStyle::Ruler => BG_RULER,
        RenderStyle::Xray => BG_XRAY,
        RenderStyle::Section => BG_SECTION,
        RenderStyle::Selectors => BG_SELECTORS,
        RenderStyle::Studio | RenderStyle::Diag => BG_RULER,
    };

    let mut gbuf = GBuffer::new(ss_w, ss_h, bg);
    let bounds = SceneBounds::from_items(items);
    let points = collect_scene_points(items);

    let mut ruler_opts = options.clone();
    if style == RenderStyle::Ruler || style == RenderStyle::Section {
        ruler_opts.padding = options.padding.max(0.18);
    }

    let panels: Vec<(ViewKind, ViewportRect, (usize, usize, usize, usize))> =
        if options.view == ViewKind::Quad {
            let mx = ss_w / 2;
            let my = ss_h / 2;
            let omx = out_w / 2;
            let omy = out_h / 2;
            vec![
                (
                    ViewKind::Top,
                    ViewportRect { x0: 0, y0: 0, w: mx, h: my },
                    (0, 0, omx, omy),
                ),
                (
                    if style == RenderStyle::Section {
                        ViewKind::Iso
                    } else {
                        ViewKind::Perspective
                    },
                    ViewportRect { x0: mx, y0: 0, w: ss_w - mx, h: my },
                    (omx, 0, out_w - omx, omy),
                ),
                (
                    ViewKind::Front,
                    ViewportRect { x0: 0, y0: my, w: mx, h: ss_h - my },
                    (0, omy, omx, out_h - omy),
                ),
                (
                    ViewKind::Right,
                    ViewportRect { x0: mx, y0: my, w: ss_w - mx, h: ss_h - my },
                    (omx, omy, out_w - omx, out_h - omy),
                ),
            ]
        } else {
            vec![(
                options.view,
                ViewportRect { x0: 0, y0: 0, w: ss_w, h: ss_h },
                (0, 0, out_w, out_h),
            )]
        };

    let mut cams = Vec::with_capacity(panels.len());
    for &(p_view, vp, _) in &panels {
        let cam = match style {
            RenderStyle::Topo => {
                render_topo_viewport(items, &points, bounds.as_ref(), p_view, vp, options, &mut gbuf)
            }
            RenderStyle::Zebra => {
                render_zebra_viewport(items, &points, bounds.as_ref(), p_view, vp, options, &mut gbuf)
            }
            RenderStyle::Ruler => render_ruler_viewport(
                items,
                &points,
                bounds.as_ref(),
                p_view,
                vp,
                &ruler_opts,
                &mut gbuf,
            ),
            RenderStyle::Xray => {
                render_xray_viewport(items, &points, bounds.as_ref(), p_view, vp, options, &mut gbuf)
            }
            RenderStyle::Section => render_section_viewport(
                items,
                &points,
                bounds.as_ref(),
                p_view,
                vp,
                &ruler_opts,
                &mut gbuf,
            ),
            RenderStyle::Selectors => render_selectors_viewport(
                items,
                &points,
                bounds.as_ref(),
                p_view,
                vp,
                options,
                &mut gbuf,
            ),
            RenderStyle::Studio | RenderStyle::Diag => unreachable!(),
        };
        cams.push(cam);
    }

    let mut rgb = downsample_2x2(&gbuf.color, ss_w, ss_h, out_w, out_h);

    // Post-SSAA 1x crisp overlays per panel
    for (idx, &(p_view, vp_ss, rect_1x)) in panels.iter().enumerate() {
        let cam = &cams[idx];
        match style {
            RenderStyle::Ruler => {
                draw_ortho_rulers_1x(&mut rgb, out_w, out_h, rect_1x, p_view, cam, bounds.as_ref());
                stamp_part_badges_1x(&mut rgb, out_w, out_h, rect_1x, cam, items);
            }
            RenderStyle::Xray => {
                draw_lint_overlays_and_zoom_crops_1x(
                    &mut rgb,
                    out_w,
                    out_h,
                    rect_1x,
                    cam,
                    items,
                    bounds.as_ref(),
                    lint,
                    options,
                );
            }
            RenderStyle::Section => {
                if matches!(p_view, ViewKind::Top | ViewKind::Front | ViewKind::Right) {
                    draw_ortho_rulers_1x(
                        &mut rgb,
                        out_w,
                        out_h,
                        rect_1x,
                        p_view,
                        cam,
                        bounds.as_ref(),
                    );
                }
            }
            RenderStyle::Selectors => {
                stamp_face_and_edge_selectors_1x(
                    &mut rgb,
                    out_w,
                    out_h,
                    rect_1x,
                    vp_ss,
                    cam,
                    &gbuf,
                    items,
                );
            }
            _ => {}
        }

        if options.show_labels {
            let scale = if rect_1x.2 >= 620 { 2 } else { 1 };
            let title = if style == RenderStyle::Section {
                match p_view {
                    ViewKind::Top => "SECTION Z=MID (XY)",
                    ViewKind::Front => "SECTION Y=MID (XZ)",
                    ViewKind::Right => "SECTION X=MID (YZ)",
                    _ => "SECTION 3D CUTAWAY (Y>=MID)",
                }
                .to_string()
            } else {
                format!("{}  [{}]", style.label(), p_view.label())
            };
            let (bg_pill, fg_pill) = if matches!(style, RenderStyle::Zebra | RenderStyle::Xray) {
                ([0x1E, 0x29, 0x3B], INK_LIGHT)
            } else {
                ([0x18, 0x1D, 0x24], INK_LIGHT)
            };
            draw_badge_1x(
                &mut rgb,
                out_w,
                out_h,
                rect_1x.0 + 10,
                rect_1x.1 + 8,
                &title,
                bg_pill,
                fg_pill,
                scale,
            );
        }
    }

    if options.view == ViewKind::Quad {
        let div_col = if matches!(style, RenderStyle::Zebra | RenderStyle::Xray) {
            [0x33, 0x41, 0x55]
        } else {
            [0xC5, 0xCB, 0xD4]
        };
        draw_vline(&mut rgb, out_w, out_h, out_w / 2, 0, out_h, div_col);
        draw_hline(&mut rgb, out_w, out_h, 0, out_w, out_h / 2, div_col);
    }

    encode_png_rgb(out_w as u32, out_h as u32, &rgb)
}

// ============================================================================
// 3. Individual Diagnostic Viewport Renderers (2x2 SSAA)
// ============================================================================

/// `[B] Topo`: Clay + front/backface normal orientation + sliver-checked wireframe + trimmed NURBS UV + semantic edges.
fn render_topo_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);
    rasterize_meshes(items, &cam, vp, PassShader::TopoClay, gbuf);

    let diag = bounds.map(|b| b.diagonal().max(1e-2)).unwrap_or(1.0);
    let wire_bias = (0.0020 * diag) as f32;
    let uv_bias = (0.0032 * diag) as f32;
    let edge_bias = (0.0048 * diag) as f32;

    // 1) Faint triangle wireframe + amber sliver-triangle highlight (aspect > 28)
    for item in items {
        let Some(mesh) = &item.mesh else { continue };
        let nv = mesh.vertex_count();
        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let p0 = mesh_pt(mesh, i0);
            let p1 = mesh_pt(mesh, i1);
            let p2 = mesh_pt(mesh, i2);
            let l01 = v3_len(v3_sub(p1, p0));
            let l12 = v3_len(v3_sub(p2, p1));
            let l20 = v3_len(v3_sub(p0, p2));
            let max_e = l01.max(l12).max(l20);
            let area2 = v3_len(v3_cross(v3_sub(p1, p0), v3_sub(p2, p0)));
            let is_sliver = area2 > 1e-14 && (max_e * max_e) / area2 > 28.0;

            let (col, w_px, alpha) = if is_sliver {
                (COL_SLIVER, 2.4, 0.90)
            } else {
                (COL_WIRE, 1.0, 0.24)
            };
            for &(a, b) in &[(p0, p1), (p1, p2), (p2, p0)] {
                draw_3d_segment_aa(a, b, &cam, vp, col, w_px, wire_bias, alpha, gbuf);
            }
        }
    }

    // 2) Trimmed NURBS (u, v) isoparametric curves
    for item in items {
        for poly in &item.uv_polylines {
            for seg in poly.windows(2) {
                draw_3d_segment_aa(seg[0], seg[1], &cam, vp, COL_UV, 1.7, uv_bias, 0.72, gbuf);
            }
        }
    }

    // 3) Semantic B-Rep edges in priority order (Seam -> Tangent -> Sharp -> NonManifold -> Naked)
    draw_semantic_edges(items, &cam, vp, edge_bias, true, gbuf);

    draw_origin_triad_ssaa(&cam, vp, bounds, gbuf);
    cam
}

/// `[C] Zebra`: Rhino `_Zebra` analytical reflection stripe curvature continuity map.
fn render_zebra_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);
    rasterize_meshes(items, &cam, vp, PassShader::Zebra, gbuf);

    let diag = bounds.map(|b| b.diagonal().max(1e-2)).unwrap_or(1.0);
    let edge_bias = (0.0040 * diag) as f32;

    // Subtle B-Rep seam overlay so stripe kinks/breaks can be inspected right at face boundaries
    for item in items {
        if !item.typed_edges.is_empty() {
            for te in &item.typed_edges {
                let (col, w_px, alpha) = match te.role {
                    EdgeRole::Naked => (COL_NAKED, 6.2, 1.0),
                    EdgeRole::NonManifold => (COL_NONMANIFOLD, 5.8, 1.0),
                    EdgeRole::Tangent => ([0x38, 0xBD, 0xF8], 2.0, 0.78),
                    EdgeRole::Sharp => ([0xF9, 0x73, 0x16], 2.4, 0.85),
                    EdgeRole::Seam => ([0x38, 0xBD, 0xF8], 1.4, 0.45),
                };
                for seg in te.points.windows(2) {
                    draw_3d_segment_aa(seg[0], seg[1], &cam, vp, col, w_px, edge_bias, alpha, gbuf);
                }
            }
        } else {
            for poly in &item.edge_polylines {
                for seg in poly.windows(2) {
                    draw_3d_segment_aa(
                        seg[0],
                        seg[1],
                        &cam,
                        vp,
                        [0x38, 0xBD, 0xF8],
                        2.0,
                        edge_bias,
                        0.75,
                        gbuf,
                    );
                }
            }
        }
    }
    cam
}

/// `[A] Ruler`: Glare-free categorical flat part colors + world grid + RGB triad (rulers stamped at 1x).
fn render_ruler_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);

    // Background metric grid for orthographic views before geometry
    if !cam.is_perspective && matches!(view, ViewKind::Top | ViewKind::Front | ViewKind::Right) {
        draw_ortho_grid_ssaa(&cam, vp, view, bounds, gbuf);
    }

    rasterize_meshes(items, &cam, vp, PassShader::FlatPart, gbuf);

    let diag = bounds.map(|b| b.diagonal().max(1e-2)).unwrap_or(1.0);
    let edge_bias = (0.0040 * diag) as f32;
    draw_semantic_edges(items, &cam, vp, edge_bias, false, gbuf);
    draw_free_curves(items, &cam, vp, edge_bias, BG_RULER, gbuf);
    draw_origin_triad_ssaa(&cam, vp, bounds, gbuf);
    cam
}

/// `[D] Xray`: Semi-transparent X-ray + cyan dashed occluded internal edges + mid-plane section contour.
fn render_xray_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);
    rasterize_meshes_xray(items, &cam, vp, gbuf);

    let diag = bounds.map(|b| b.diagonal().max(1e-2)).unwrap_or(1.0);
    let edge_bias = (0.0042 * diag) as f32;

    // Draw visible edges solid & occluded internal edges as crisp cyan dashed lines (ignoring Z test!)
    for item in items {
        if !item.typed_edges.is_empty() {
            for te in &item.typed_edges {
                match te.role {
                    EdgeRole::Naked => {
                        for seg in te.points.windows(2) {
                            draw_3d_segment_xray(
                                seg[0], seg[1], &cam, vp, COL_NAKED, 6.4, 0.98, false, gbuf,
                            );
                        }
                        if let (Some(&a), Some(&b)) = (te.points.first(), te.points.last()) {
                            draw_3d_dot_ssaa(a, &cam, vp, 6.0, COL_NAKED, gbuf);
                            draw_3d_dot_ssaa(b, &cam, vp, 6.0, COL_NAKED, gbuf);
                        }
                    }
                    EdgeRole::NonManifold => {
                        for seg in te.points.windows(2) {
                            draw_3d_segment_xray(
                                seg[0],
                                seg[1],
                                &cam,
                                vp,
                                COL_NONMANIFOLD,
                                5.8,
                                0.96,
                                false,
                                gbuf,
                            );
                        }
                    }
                    EdgeRole::Seam => {}
                    EdgeRole::Tangent | EdgeRole::Sharp => {
                        let vis_col = if te.role == EdgeRole::Tangent {
                            [0x7D, 0xD3, 0xFC]
                        } else {
                            [0xE2, 0xE8, 0xF0]
                        };
                        for seg in te.points.windows(2) {
                            // Visible portion
                            draw_3d_segment_aa(
                                seg[0], seg[1], &cam, vp, vis_col, 2.5, edge_bias, 0.88, gbuf,
                            );
                            // Occluded internal portion (dashed cyan)
                            draw_3d_segment_occluded_dashed(
                                seg[0],
                                seg[1],
                                &cam,
                                vp,
                                [0x38, 0xBD, 0xF8],
                                1.9,
                                edge_bias,
                                0.62,
                                gbuf,
                            );
                        }
                    }
                }
            }
        } else {
            for poly in &item.edge_polylines {
                for seg in poly.windows(2) {
                    draw_3d_segment_aa(
                        seg[0],
                        seg[1],
                        &cam,
                        vp,
                        [0xE2, 0xE8, 0xF0],
                        2.5,
                        edge_bias,
                        0.85,
                        gbuf,
                    );
                    draw_3d_segment_occluded_dashed(
                        seg[0],
                        seg[1],
                        &cam,
                        vp,
                        [0x38, 0xBD, 0xF8],
                        1.9,
                        edge_bias,
                        0.60,
                        gbuf,
                    );
                }
            }
        }
    }

    // Bright gold Y = center.y cross-section contour ring so internal wall thickness is immediately readable
    if let Some(b) = bounds {
        let y_mid = b.center()[1];
        for item in items {
            if let Some(mesh) = &item.mesh {
                for (a, c) in slice_mesh_plane(mesh, 1, y_mid) {
                    draw_3d_segment_xray(
                        a,
                        c,
                        &cam,
                        vp,
                        [0xFB, 0xBF, 0x24],
                        3.0,
                        0.85,
                        false,
                        gbuf,
                    );
                }
            }
        }
    }

    draw_free_curves(items, &cam, vp, edge_bias, BG_XRAY, gbuf);
    draw_origin_triad_ssaa(&cam, vp, bounds, gbuf);
    cam
}

/// `Section`: Mechanical cross-section hatch tomography (2D hatched planar cuts + 3D half-cutaway).
fn render_section_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);
    let Some(b) = bounds else {
        return cam;
    };
    let center = b.center();
    let diag = b.diagonal().max(1e-2);
    let edge_bias = (0.0040 * diag) as f32;

    match view {
        ViewKind::Top | ViewKind::Front | ViewKind::Right => {
            draw_ortho_grid_ssaa(&cam, vp, view, Some(b), gbuf);

            // Faint ghosted rear outlines for spatial context
            for item in items {
                for poly in &item.edge_polylines {
                    for seg in poly.windows(2) {
                        draw_3d_segment_xray(
                            seg[0],
                            seg[1],
                            &cam,
                            vp,
                            [0xB6, 0xBE, 0xCA],
                            1.6,
                            0.42,
                            false,
                            gbuf,
                        );
                    }
                }
            }

            // Determine cut plane normal axis: Top -> Z=center.z (2), Front -> Y=center.y (1), Right -> X=center.x (0)
            let axis = match view {
                ViewKind::Top => 2,
                ViewKind::Front => 1,
                ViewKind::Right => 0,
                _ => 1,
            };
            let cut_val = center[axis];

            // Scanline-fill each part's 2D cross-section with 45°/135° mechanical hatching & red overlap detection!
            let mut owner_buf = vec![0u16; vp.w * vp.h];
            let mut all_cut_segs: Vec<Vec<(Vec3, Vec3)>> = Vec::with_capacity(items.len());

            for (part_idx, item) in items.iter().enumerate() {
                let segs = item
                    .mesh
                    .as_ref()
                    .map(|m| slice_mesh_plane(m, axis, cut_val))
                    .unwrap_or_default();
                fill_section_hatch_ssaa(
                    &segs,
                    part_idx,
                    item.color,
                    &cam,
                    vp,
                    &mut owner_buf,
                    gbuf,
                );
                all_cut_segs.push(segs);
            }

            // Bold 2.2px output (4.4px SSAA) cut-contour outlines on top
            for segs in &all_cut_segs {
                for &(p0, p1) in segs {
                    draw_3d_segment_xray(p0, p1, &cam, vp, INK_DARK, 4.4, 0.98, false, gbuf);
                }
            }
        }
        _ => {
            // 3D Half-Cutaway (`Y >= center.y` kept, front `-Y` sliced away + bright hatched cut cap!)
            let cut_y = center[1];
            let cut_y_micros = (cut_y * 1000.0).round() as i32;
            rasterize_meshes(
                items,
                &cam,
                vp,
                PassShader::CutawayClipY(cut_y_micros),
                gbuf,
            );

            // Clip & draw B-Rep edges behind the cut plane (`y >= cut_y`)
            for item in items {
                for poly in &item.edge_polylines {
                    for seg in poly.windows(2) {
                        if let Some((a, c)) = clip_seg_y_min(seg[0], seg[1], cut_y) {
                            draw_3d_segment_aa(
                                a, c, &cam, vp, INK_DARK, 2.4, edge_bias, 0.88, gbuf,
                            );
                        }
                    }
                }
            }

            // Bold vermilion cut-plane contour rings at `Y = cut_y`
            for item in items {
                if let Some(mesh) = &item.mesh {
                    for (a, c) in slice_mesh_plane(mesh, 1, cut_y) {
                        draw_3d_segment_aa(
                            a,
                            c,
                            &cam,
                            vp,
                            [0xD9, 0x4E, 0x38],
                            4.6,
                            edge_bias * 2.0,
                            0.98,
                            gbuf,
                        );
                    }
                }
            }
            draw_origin_triad_ssaa(&cam, vp, Some(b), gbuf);
        }
    }

    cam
}

/// `Selectors`: Soft neutral clay + visible edges (F0..Fn and E0..En badges stamped crisply at 1x).
fn render_selectors_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) -> Camera {
    let cam = Camera::auto_frame(view, points, bounds, vp, options);
    rasterize_meshes(items, &cam, vp, PassShader::SelectorClay, gbuf);
    let diag = bounds.map(|b| b.diagonal().max(1e-2)).unwrap_or(1.0);
    let edge_bias = (0.0045 * diag) as f32;
    draw_semantic_edges(items, &cam, vp, edge_bias, false, gbuf);
    draw_origin_triad_ssaa(&cam, vp, bounds, gbuf);
    cam
}

// ============================================================================
// 4. Diagnostic Shaders & Triangle Rasterizers
// ============================================================================

fn rasterize_meshes(
    items: &[RenderItem],
    cam: &Camera,
    vp: ViewportRect,
    shader: PassShader,
    gbuf: &mut GBuffer,
) {
    for (item_idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else { continue };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }
        let normals = compute_or_validate_normals(mesh);
        let part_col = categorical_part_color(item_idx, item.color);
        let obj_id = (item_idx + 1) as u32;

        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let p_world = [i0, i1, i2].map(|idx| mesh_pt(mesh, idx));
            if let PassShader::CutawayClipY(cut_micros) = shader {
                let cut_y = (cut_micros as f64) * 1e-3;
                if p_world[0][1] < cut_y && p_world[1][1] < cut_y && p_world[2][1] < cut_y {
                    continue;
                }
            }

            let raw = [0, 1, 2].map(|k| {
                let idx = [i0, i1, i2][k];
                let nw = normals[idx];
                let nw64 = [nw[0] as f64, nw[1] as f64, nw[2] as f64];
                ClipVertex {
                    cam: cam.world_to_cam(p_world[k]),
                    norm_cam: cam.world_normal_to_cam(nw64),
                    norm_world: [p_world[k][0] as f32, p_world[k][1] as f32, p_world[k][2] as f32],
                }
            });

            if cam.is_perspective {
                let (clipped, n_verts) = clip_triangle_near(raw, cam.z_near);
                if n_verts >= 3 {
                    rasterize_diag_tri(
                        cam,
                        vp,
                        [clipped[0], clipped[1], clipped[2]],
                        part_col,
                        item.closed_solid,
                        obj_id,
                        shader,
                        gbuf,
                    );
                }
                if n_verts == 4 {
                    rasterize_diag_tri(
                        cam,
                        vp,
                        [clipped[0], clipped[2], clipped[3]],
                        part_col,
                        item.closed_solid,
                        obj_id,
                        shader,
                        gbuf,
                    );
                }
            } else {
                rasterize_diag_tri(
                    cam,
                    vp,
                    raw,
                    part_col,
                    item.closed_solid,
                    obj_id,
                    shader,
                    gbuf,
                );
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_diag_tri(
    cam: &Camera,
    vp: ViewportRect,
    mut v: [ClipVertex; 3],
    part_col: [u8; 3],
    closed_solid: bool,
    obj_id: u32,
    shader: PassShader,
    gbuf: &mut GBuffer,
) {
    let mut s = [
        cam.cam_to_screen(v[0].cam, vp),
        cam.cam_to_screen(v[1].cam, vp),
        cam.cam_to_screen(v[2].cam, vp),
    ];
    let mut area = edge_fn(s[0], s[1], s[2]);
    if area.abs() < 1e-8 || !area.is_finite() {
        return;
    }
    if area < 0.0 {
        v.swap(1, 2);
        s.swap(1, 2);
        area = -area;
    }
    let inv_area = 1.0 / area;

    let (min_x, max_x, min_y, max_y) = tri_bbox_clamped(&s, vp);
    if min_x >= max_x || min_y >= max_y {
        return;
    }

    let inv_z = if cam.is_perspective {
        [1.0 / v[0].cam[2], 1.0 / v[1].cam[2], 1.0 / v[2].cam[2]]
    } else {
        [1.0, 1.0, 1.0]
    };

    for iy in min_y..max_y {
        let py = (iy as f64) + 0.5;
        for ix in min_x..max_x {
            let px = (ix as f64) + 0.5;
            let p = [px, py];
            let w0 = edge_fn(s[1], s[2], p);
            let w1 = edge_fn(s[2], s[0], p);
            let w2 = edge_fn(s[0], s[1], p);
            if w0 < -1e-7 || w1 < -1e-7 || w2 < -1e-7 {
                continue;
            }
            let b0 = w0 * inv_area;
            let b1 = w1 * inv_area;
            let b2 = w2 * inv_area;

            let (z_cam, pw0, pw1, pw2) = if cam.is_perspective {
                let iz = b0 * inv_z[0] + b1 * inv_z[1] + b2 * inv_z[2];
                if iz <= 1e-12 {
                    continue;
                }
                let z = 1.0 / iz;
                (
                    z as f32,
                    (b0 * inv_z[0] * z) as f32,
                    (b1 * inv_z[1] * z) as f32,
                    (b2 * inv_z[2] * z) as f32,
                )
            } else {
                let z = b0 * v[0].cam[2] + b1 * v[1].cam[2] + b2 * v[2].cam[2];
                (z as f32, b0 as f32, b1 as f32, b2 as f32)
            };

            if let PassShader::CutawayClipY(cut_micros) = shader {
                let wy = pw0 * v[0].norm_world[1]
                    + pw1 * v[1].norm_world[1]
                    + pw2 * v[2].norm_world[1];
                if (wy as f64) < (cut_micros as f64) * 1e-3 {
                    continue;
                }
            }

            let idx = iy * gbuf.w + ix;
            if z_cam >= gbuf.depth[idx] {
                continue;
            }

            let raw_n = normalize_f32([
                pw0 * v[0].norm_cam[0] + pw1 * v[1].norm_cam[0] + pw2 * v[2].norm_cam[0],
                pw0 * v[0].norm_cam[1] + pw1 * v[1].norm_cam[1] + pw2 * v[2].norm_cam[1],
                pw0 * v[0].norm_cam[2] + pw1 * v[1].norm_cam[2] + pw2 * v[2].norm_cam[2],
            ]);

            let view_dir = if cam.is_perspective {
                let cx =
                    pw0 * (v[0].cam[0] as f32) + pw1 * (v[1].cam[0] as f32) + pw2 * (v[2].cam[0] as f32);
                let cy =
                    pw0 * (v[0].cam[1] as f32) + pw1 * (v[1].cam[1] as f32) + pw2 * (v[2].cam[1] as f32);
                normalize_f32([-cx, -cy, z_cam])
            } else {
                [0.0, 0.0, 1.0]
            };

            let raw_ndotv = dot_f32(raw_n, view_dir);
            let is_backface = raw_ndotv < -0.02;
            let n = if raw_ndotv < 0.0 {
                [-raw_n[0], -raw_n[1], -raw_n[2]]
            } else {
                raw_n
            };

            let light = normalize_f32([-0.48, 0.62, 0.62]);
            let ndotl = dot_f32(n, light).max(0.0);
            let ndotv = dot_f32(n, view_dir).max(0.0);

            let shaded = match shader {
                PassShader::TopoClay => {
                    if is_backface && !closed_solid {
                        // Brick-red diagonal hazard stripes on flipped / inward open faces!
                        let stripe = ((ix + iy) / 7) % 2 == 0;
                        let base_r = if stripe {
                            [0xE5, 0x39, 0x35]
                        } else {
                            [0x99, 0x1B, 0x1B]
                        };
                        let k = 0.65 + 0.35 * ndotl;
                        scale_rgb(base_r, k)
                    } else {
                        let clay = [
                            (0xD8 as f32 * 0.80 + part_col[0] as f32 * 0.20) as u8,
                            (0xE0 as f32 * 0.80 + part_col[1] as f32 * 0.20) as u8,
                            (0xEA as f32 * 0.80 + part_col[2] as f32 * 0.20) as u8,
                        ];
                        let k = 0.56 + 0.36 * ndotl + 0.08 * ndotv;
                        scale_rgb(clay, k)
                    }
                }
                PassShader::Zebra => shade_zebra_stripes(n, view_dir, part_col),
                PassShader::FlatPart | PassShader::CutawayClipY(_) => {
                    let k = if is_backface {
                        0.52 + 0.24 * ndotl
                    } else {
                        0.72 + 0.28 * ndotl
                    };
                    scale_rgb(part_col, k)
                }
                PassShader::SelectorClay => {
                    let soft = [
                        (0xDC as f32 * 0.72 + part_col[0] as f32 * 0.28) as u8,
                        (0xE3 as f32 * 0.72 + part_col[1] as f32 * 0.28) as u8,
                        (0xEC as f32 * 0.72 + part_col[2] as f32 * 0.28) as u8,
                    ];
                    scale_rgb(soft, 0.62 + 0.32 * ndotl)
                }
            };

            gbuf.depth[idx] = z_cam;
            gbuf.normal[idx] = n;
            gbuf.obj_id[idx] = obj_id;
            gbuf.color[idx] = shaded;
        }
    }
}

/// Rhino `_Zebra` analytical reflection stripe shader (tilted cylindrical environment bands).
fn shade_zebra_stripes(n: [f32; 3], v: [f32; 3], part_col: [u8; 3]) -> [u8; 3] {
    let ndotv = dot_f32(n, v).max(0.0);
    let r = normalize_f32([
        2.0 * ndotv * n[0] - v[0],
        2.0 * ndotv * n[1] - v[1],
        2.0 * ndotv * n[2] - v[2],
    ]);
    // 28-deg tilted cylinder axis so horizontal, vertical, and freeform surfaces all receive crisp bands
    let axis = r[1] * 0.883 + r[0] * 0.469;
    let perp = ((r[0] * 0.883 - r[1] * 0.469).powi(2) + r[2] * r[2])
        .sqrt()
        .max(1e-5);
    let theta = axis.atan2(perp);
    let wave = (theta * 20.0).sin();
    // Anti-aliased smoothstep across stripe transition
    let t = ((wave + 0.18) / 0.36).clamp(0.0, 1.0);
    let band = t * t * (3.0 - 2.0 * t);

    let fresnel = 0.80 + 0.20 * ndotv;
    let dark = [18.0f32, 23.0, 31.0];
    let light = [
        236.0 + (part_col[0] as f32 - 128.0) * 0.14,
        240.0 + (part_col[1] as f32 - 128.0) * 0.14,
        245.0 + (part_col[2] as f32 - 128.0) * 0.14,
    ];
    [
        ((dark[0] + (light[0] - dark[0]) * band) * fresnel).clamp(0.0, 255.0) as u8,
        ((dark[1] + (light[1] - dark[1]) * band) * fresnel).clamp(0.0, 255.0) as u8,
        ((dark[2] + (light[2] - dark[2]) * band) * fresnel).clamp(0.0, 255.0) as u8,
    ]
}

/// X-Ray semi-transparent ghost pass: accumulates front & inner walls while keeping nearest Z in `gbuf.depth`.
fn rasterize_meshes_xray(
    items: &[RenderItem],
    cam: &Camera,
    vp: ViewportRect,
    gbuf: &mut GBuffer,
) {
    for (item_idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else { continue };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }
        let normals = compute_or_validate_normals(mesh);
        let part_col = categorical_part_color(item_idx, item.color);
        let obj_id = (item_idx + 1) as u32;

        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let raw = [i0, i1, i2].map(|idx| {
                let p = mesh_pt(mesh, idx);
                let nw = normals[idx];
                ClipVertex {
                    cam: cam.world_to_cam(p),
                    norm_cam: cam.world_normal_to_cam([nw[0] as f64, nw[1] as f64, nw[2] as f64]),
                    norm_world: nw,
                }
            });

            if cam.is_perspective {
                let (clipped, n_verts) = clip_triangle_near(raw, cam.z_near);
                if n_verts >= 3 {
                    rasterize_xray_tri(
                        cam,
                        vp,
                        [clipped[0], clipped[1], clipped[2]],
                        part_col,
                        obj_id,
                        gbuf,
                    );
                }
                if n_verts == 4 {
                    rasterize_xray_tri(
                        cam,
                        vp,
                        [clipped[0], clipped[2], clipped[3]],
                        part_col,
                        obj_id,
                        gbuf,
                    );
                }
            } else {
                rasterize_xray_tri(cam, vp, raw, part_col, obj_id, gbuf);
            }
        }
    }
}

fn rasterize_xray_tri(
    cam: &Camera,
    vp: ViewportRect,
    mut v: [ClipVertex; 3],
    part_col: [u8; 3],
    obj_id: u32,
    gbuf: &mut GBuffer,
) {
    let mut s = [
        cam.cam_to_screen(v[0].cam, vp),
        cam.cam_to_screen(v[1].cam, vp),
        cam.cam_to_screen(v[2].cam, vp),
    ];
    let mut area = edge_fn(s[0], s[1], s[2]);
    if area.abs() < 1e-8 || !area.is_finite() {
        return;
    }
    if area < 0.0 {
        v.swap(1, 2);
        s.swap(1, 2);
        area = -area;
    }
    let inv_area = 1.0 / area;
    let (min_x, max_x, min_y, max_y) = tri_bbox_clamped(&s, vp);
    if min_x >= max_x || min_y >= max_y {
        return;
    }
    let inv_z = if cam.is_perspective {
        [1.0 / v[0].cam[2], 1.0 / v[1].cam[2], 1.0 / v[2].cam[2]]
    } else {
        [1.0, 1.0, 1.0]
    };

    for iy in min_y..max_y {
        let py = (iy as f64) + 0.5;
        for ix in min_x..max_x {
            let px = (ix as f64) + 0.5;
            let p = [px, py];
            let w0 = edge_fn(s[1], s[2], p);
            let w1 = edge_fn(s[2], s[0], p);
            let w2 = edge_fn(s[0], s[1], p);
            if w0 < -1e-7 || w1 < -1e-7 || w2 < -1e-7 {
                continue;
            }
            let b0 = w0 * inv_area;
            let b1 = w1 * inv_area;
            let b2 = w2 * inv_area;
            let (z_cam, pw0, pw1, pw2) = if cam.is_perspective {
                let iz = b0 * inv_z[0] + b1 * inv_z[1] + b2 * inv_z[2];
                if iz <= 1e-12 {
                    continue;
                }
                let z = 1.0 / iz;
                (
                    z as f32,
                    (b0 * inv_z[0] * z) as f32,
                    (b1 * inv_z[1] * z) as f32,
                    (b2 * inv_z[2] * z) as f32,
                )
            } else {
                let z = b0 * v[0].cam[2] + b1 * v[1].cam[2] + b2 * v[2].cam[2];
                (z as f32, b0 as f32, b1 as f32, b2 as f32)
            };

            let n = normalize_f32([
                pw0 * v[0].norm_cam[0] + pw1 * v[1].norm_cam[0] + pw2 * v[2].norm_cam[0],
                pw0 * v[0].norm_cam[1] + pw1 * v[1].norm_cam[1] + pw2 * v[2].norm_cam[1],
                pw0 * v[0].norm_cam[2] + pw1 * v[1].norm_cam[2] + pw2 * v[2].norm_cam[2],
            ]);
            // Fresnel rim glow so X-ray walls & internal bores read like an industrial CT scan
            let rim = 1.0 - n[2].abs().clamp(0.0, 1.0);
            let alpha = 0.13 + 0.24 * rim * rim;
            let idx = iy * gbuf.w + ix;
            if z_cam < gbuf.depth[idx] {
                gbuf.depth[idx] = z_cam;
                gbuf.normal[idx] = n;
                gbuf.obj_id[idx] = obj_id;
            }
            let c = gbuf.color[idx];
            let glow = [
                (part_col[0] as f32 * 0.75 + 90.0).min(255.0),
                (part_col[1] as f32 * 0.75 + 110.0).min(255.0),
                (part_col[2] as f32 * 0.75 + 135.0).min(255.0),
            ];
            gbuf.color[idx] = [
                (c[0] as f32 * (1.0 - alpha) + glow[0] * alpha + 0.5) as u8,
                (c[1] as f32 * (1.0 - alpha) + glow[1] * alpha + 0.5) as u8,
                (c[2] as f32 * (1.0 - alpha) + glow[2] * alpha + 0.5) as u8,
            ];
        }
    }
}

// ============================================================================
// 5. Semantic Edge, Section Tomography, Rulers, Lint Crops & Selector Overlays
// ============================================================================

fn draw_semantic_edges(
    items: &[RenderItem],
    cam: &Camera,
    vp: ViewportRect,
    edge_bias: f32,
    show_seams: bool,
    gbuf: &mut GBuffer,
) {
    let roles_order = [
        EdgeRole::Seam,
        EdgeRole::Tangent,
        EdgeRole::Sharp,
        EdgeRole::NonManifold,
        EdgeRole::Naked,
    ];

    for &target_role in &roles_order {
        if target_role == EdgeRole::Seam && !show_seams {
            continue;
        }
        for item in items {
            if item.typed_edges.is_empty() {
                if target_role == EdgeRole::Sharp {
                    for poly in &item.edge_polylines {
                        for seg in poly.windows(2) {
                            draw_3d_segment_aa(
                                seg[0], seg[1], cam, vp, INK_DARK, 3.0, edge_bias, 0.90, gbuf,
                            );
                        }
                    }
                }
                continue;
            }
            for te in &item.typed_edges {
                if te.role != target_role {
                    continue;
                }
                let (col, w_px, alpha, bias_mul) = match te.role {
                    EdgeRole::Seam => (COL_SEAM, 1.5, 0.62, 1.0),
                    EdgeRole::Tangent => (COL_TANGENT, 2.5, 0.92, 1.1),
                    EdgeRole::Sharp => (INK_DARK, 3.6, 0.95, 1.2),
                    EdgeRole::NonManifold => (COL_NONMANIFOLD, 6.4, 1.0, 2.2),
                    EdgeRole::Naked => (COL_NAKED, 6.8, 1.0, 2.5),
                };
                for seg in te.points.windows(2) {
                    draw_3d_segment_aa(
                        seg[0],
                        seg[1],
                        cam,
                        vp,
                        col,
                        w_px,
                        edge_bias * bias_mul,
                        alpha,
                        gbuf,
                    );
                }
                if te.role == EdgeRole::Naked {
                    if let (Some(&a), Some(&b)) = (te.points.first(), te.points.last()) {
                        draw_3d_dot_ssaa(a, cam, vp, 5.5, COL_NAKED, gbuf);
                        draw_3d_dot_ssaa(b, cam, vp, 5.5, COL_NAKED, gbuf);
                    }
                }
            }
        }
    }
}

fn draw_free_curves(
    items: &[RenderItem],
    cam: &Camera,
    vp: ViewportRect,
    bias: f32,
    bg: [u8; 3],
    gbuf: &mut GBuffer,
) {
    let dark_bg = (bg[0] as u16 + bg[1] as u16 + bg[2] as u16) < 380;
    for (idx, item) in items.iter().enumerate() {
        let Some(curve) = &item.curve else { continue };
        let col = if dark_bg {
            [0x38, 0xBD, 0xF8]
        } else {
            categorical_part_color(idx, item.color)
        };
        let n_pts = curve.positions.len() / 3;
        for k in 0..n_pts.saturating_sub(1) {
            let p0 = [
                curve.positions[k * 3] as f64,
                curve.positions[k * 3 + 1] as f64,
                curve.positions[k * 3 + 2] as f64,
            ];
            let p1 = [
                curve.positions[(k + 1) * 3] as f64,
                curve.positions[(k + 1) * 3 + 1] as f64,
                curve.positions[(k + 1) * 3 + 2] as f64,
            ];
            draw_3d_segment_aa(p0, p1, cam, vp, col, 3.6, bias, 0.96, gbuf);
        }
    }
}

/// Draw RGB world origin `(0,0,0)` coordinate triad (`+X` Red, `+Y` Green, `+Z` Blue).
fn draw_origin_triad_ssaa(
    cam: &Camera,
    vp: ViewportRect,
    bounds: Option<&SceneBounds>,
    gbuf: &mut GBuffer,
) {
    let len = bounds
        .map(|b| (b.diagonal() * 0.16).max(2.0))
        .unwrap_or(10.0);
    let o = [0.0, 0.0, 0.0];
    let axes = [
        ([len, 0.0, 0.0], COL_AXIS_X),
        ([0.0, len, 0.0], COL_AXIS_Y),
        ([0.0, 0.0, len], COL_AXIS_Z),
    ];
    for (tip, col) in axes {
        draw_3d_segment_xray(o, tip, cam, vp, col, 3.6, 0.92, false, gbuf);
        draw_3d_dot_ssaa(tip, cam, vp, 4.5, col, gbuf);
    }
}

/// Choose a clean engineering grid step (`1, 2, 5 × 10^k`) yielding ~6–10 major divisions across `span`.
fn nice_grid_step(span: f64) -> f64 {
    let raw = (span.abs().max(1e-4)) / 7.0;
    let exp = raw.log10().floor();
    let base = 10.0_f64.powf(exp);
    let frac = raw / base;
    let nice = if frac < 1.5 {
        1.0
    } else if frac < 3.5 {
        2.0
    } else if frac < 7.5 {
        5.0
    } else {
        10.0
    };
    (nice * base).max(1e-4)
}

fn draw_ortho_grid_ssaa(
    cam: &Camera,
    vp: ViewportRect,
    view: ViewKind,
    _bounds: Option<&SceneBounds>,
    gbuf: &mut GBuffer,
) {
    let u_center = v3_dot(cam.target, cam.u);
    let v_center = v3_dot(cam.target, cam.v);
    let u_min = u_center - cam.ortho_half_w;
    let u_max = u_center + cam.ortho_half_w;
    let v_min = v_center - cam.ortho_half_h;
    let v_max = v_center + cam.ortho_half_h;

    let step = nice_grid_step((u_max - u_min).max(v_max - v_min));
    let minor = step * 0.2;

    let (u_zero_col, v_zero_col) = match view {
        ViewKind::Top => (COL_AXIS_Y, COL_AXIS_X),   // u=X (X=0 is Y axis), v=Y (Y=0 is X axis)
        ViewKind::Front => (COL_AXIS_Z, COL_AXIS_X), // u=X (X=0 is Z axis), v=Z (Z=0 is X datum)
        ViewKind::Right => (COL_AXIS_Z, COL_AXIS_Y), // u=Y (Y=0 is Z axis), v=Z (Z=0 is Y datum)
        _ => (COL_AXIS_Z, COL_AXIS_X),
    };

    // Minor grid lines
    let k0_u = (u_min / minor).ceil() as i64;
    let k1_u = (u_max / minor).floor() as i64;
    if k1_u - k0_u <= 180 {
        for k in k0_u..=k1_u {
            let u_val = k as f64 * minor;
            let sx = vp.x0 as f64 + ((u_val - u_min) / (u_max - u_min)) * vp.w as f64;
            let ix = sx.round() as isize;
            if ix >= vp.x0 as isize && ix < (vp.x0 + vp.w) as isize {
                let ix = ix as usize;
                for iy in vp.y0..(vp.y0 + vp.h) {
                    gbuf.color[iy * gbuf.w + ix] = [0xEC, 0xEF, 0xF3];
                }
            }
        }
    }
    let k0_v = (v_min / minor).ceil() as i64;
    let k1_v = (v_max / minor).floor() as i64;
    if k1_v - k0_v <= 180 {
        for k in k0_v..=k1_v {
            let v_val = k as f64 * minor;
            let sy = vp.y0 as f64 + (1.0 - (v_val - v_min) / (v_max - v_min)) * vp.h as f64;
            let iy = sy.round() as isize;
            if iy >= vp.y0 as isize && iy < (vp.y0 + vp.h) as isize {
                let iy = iy as usize;
                for ix in vp.x0..(vp.x0 + vp.w) {
                    gbuf.color[iy * gbuf.w + ix] = [0xEC, 0xEF, 0xF3];
                }
            }
        }
    }

    // Major grid lines + highlighted zero datum axes
    let m0_u = (u_min / step).ceil() as i64;
    let m1_u = (u_max / step).floor() as i64;
    for k in m0_u..=m1_u {
        let u_val = k as f64 * step;
        let is_zero = k == 0;
        let col = if is_zero { u_zero_col } else { [0xD6, 0xDC, 0xE5] };
        let sx = vp.x0 as f64 + ((u_val - u_min) / (u_max - u_min)) * vp.w as f64;
        let ix = sx.round() as isize;
        for dx in 0..(if is_zero { 2 } else { 1 }) {
            let x = ix + dx;
            if x >= vp.x0 as isize && x < (vp.x0 + vp.w) as isize {
                for iy in vp.y0..(vp.y0 + vp.h) {
                    gbuf.color[iy * gbuf.w + x as usize] = col;
                }
            }
        }
    }
    let m0_v = (v_min / step).ceil() as i64;
    let m1_v = (v_max / step).floor() as i64;
    for k in m0_v..=m1_v {
        let v_val = k as f64 * step;
        let is_zero = k == 0;
        let col = if is_zero { v_zero_col } else { [0xD6, 0xDC, 0xE5] };
        let sy = vp.y0 as f64 + (1.0 - (v_val - v_min) / (v_max - v_min)) * vp.h as f64;
        let iy = sy.round() as isize;
        for dy in 0..(if is_zero { 2 } else { 1 }) {
            let y = iy + dy;
            if y >= vp.y0 as isize && y < (vp.y0 + vp.h) as isize {
                for ix in vp.x0..(vp.x0 + vp.w) {
                    gbuf.color[(y as usize) * gbuf.w + ix] = col;
                }
            }
        }
    }
}

/// Draw calibrated millimeter border rulers & axis names at native 1x output resolution.
fn draw_ortho_rulers_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    rect: (usize, usize, usize, usize),
    view: ViewKind,
    cam: &Camera,
    _bounds: Option<&SceneBounds>,
) {
    if cam.is_perspective || !matches!(view, ViewKind::Top | ViewKind::Front | ViewKind::Right) {
        return;
    }
    let (px, py, pw, ph) = rect;
    if pw < 80 || ph < 80 {
        return;
    }

    let u_center = v3_dot(cam.target, cam.u);
    let v_center = v3_dot(cam.target, cam.v);
    let u_min = u_center - cam.ortho_half_w;
    let u_max = u_center + cam.ortho_half_w;
    let v_min = v_center - cam.ortho_half_h;
    let v_max = v_center + cam.ortho_half_h;
    let step = nice_grid_step((u_max - u_min).max(v_max - v_min));

    let (u_name, v_name) = match view {
        ViewKind::Top => ("+X", "+Y"),
        ViewKind::Front => ("+X", "+Z"),
        ViewKind::Right => ("+Y", "+Z"),
        _ => ("+U", "+V"),
    };

    // Frosted ruler strips along bottom (height 18px) & left (width 36px)
    let ruler_bg = [0xEC, 0xF0, 0xF5];
    for y in (py + ph - 18)..(py + ph) {
        for x in px..(px + pw) {
            blend_rgb(rgb, img_w, img_h, x, y, ruler_bg, 0.86);
        }
    }
    for y in (py + 26)..(py + ph - 18) {
        for x in px..(px + 36).min(px + pw) {
            blend_rgb(rgb, img_w, img_h, x, y, ruler_bg, 0.80);
        }
    }

    // Bottom horizontal ruler ticks & numbers
    let m0_u = (u_min / step).ceil() as i64;
    let m1_u = (u_max / step).floor() as i64;
    for k in m0_u..=m1_u {
        let val = k as f64 * step;
        let sx = px as f64 + ((val - u_min) / (u_max - u_min)) * pw as f64;
        let ix = sx.round() as usize;
        if ix < px + 36 || ix + 24 >= px + pw {
            continue;
        }
        let tick_col = if k == 0 { COL_AXIS_X } else { [0x33, 0x41, 0x55] };
        draw_vline(rgb, img_w, img_h, ix, py + ph - 18, py + ph - 12, tick_col);
        let lbl = format_ruler_num(val);
        draw_text_1x(
            rgb,
            img_w,
            img_h,
            ix.saturating_sub(lbl.len() * 3),
            py + ph - 10,
            &lbl,
            tick_col,
            1,
        );
    }
    draw_text_1x(
        rgb,
        img_w,
        img_h,
        (px + pw).saturating_sub(18),
        py + ph - 11,
        u_name,
        COL_AXIS_X,
        1,
    );

    // Left vertical ruler ticks & numbers
    let m0_v = (v_min / step).ceil() as i64;
    let m1_v = (v_max / step).floor() as i64;
    for k in m0_v..=m1_v {
        let val = k as f64 * step;
        let sy = py as f64 + (1.0 - (val - v_min) / (v_max - v_min)) * ph as f64;
        let iy = sy.round() as usize;
        if iy < py + 32 || iy + 22 >= py + ph {
            continue;
        }
        let tick_col = if k == 0 { COL_AXIS_Z } else { [0x33, 0x41, 0x55] };
        draw_hline(rgb, img_w, img_h, px, px + 5, iy, tick_col);
        let lbl = format_ruler_num(val);
        draw_text_1x(rgb, img_w, img_h, px + 7, iy.saturating_sub(3), &lbl, tick_col, 1);
    }
    draw_text_1x(
        rgb,
        img_w,
        img_h,
        px + 6,
        py + 28,
        v_name,
        if v_name == "+Z" { COL_AXIS_Z } else { COL_AXIS_Y },
        1,
    );
}

fn format_ruler_num(v: f64) -> String {
    if v.abs() < 1e-8 {
        "0".to_string()
    } else if (v - v.round()).abs() < 1e-5 {
        format!("{:.0}", v)
    } else {
        format!("{:.1}", v)
    }
}

/// Stamp `[P1]`, `[P2]`... badges at each part's projected centroid.
fn stamp_part_badges_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    rect: (usize, usize, usize, usize),
    cam: &Camera,
    items: &[RenderItem],
) {
    let (px, py, pw, ph) = rect;
    let vp_1x = ViewportRect { x0: px, y0: py, w: pw, h: ph };
    let mut placed: Vec<(i32, i32)> = Vec::new();

    for (idx, item) in items.iter().enumerate() {
        let Some(center) = item_centroid(item) else { continue };
        let c_cam = cam.world_to_cam(center);
        if cam.is_perspective && c_cam[2] <= cam.z_near {
            continue;
        }
        let s = cam.cam_to_screen(c_cam, vp_1x);
        let mut sx = s[0].round() as i32;
        let mut sy = s[1].round() as i32;
        if sx < (px + 20) as i32
            || sx >= (px + pw - 24) as i32
            || sy < (py + 24) as i32
            || sy >= (py + ph - 22) as i32
        {
            continue;
        }
        // Nudge vertically if two parts share the same axis (e.g. coaxial stator/hub/shaft!)
        for _ in 0..5 {
            if placed
                .iter()
                .any(|&(ox, oy)| (ox - sx).abs() < 26 && (oy - sy).abs() < 13)
            {
                sy += 13;
                sx += 8;
            } else {
                break;
            }
        }
        placed.push((sx, sy));
        let col = categorical_part_color(idx, item.color);
        let dark_pill = [
            (col[0] as u16 / 3) as u8,
            (col[1] as u16 / 3) as u8,
            (col[2] as u16 / 3) as u8,
        ];
        let tag = format!("P{}", idx + 1);
        draw_badge_1x(
            rgb,
            img_w,
            img_h,
            (sx - 8).max(px as i32) as usize,
            (sy - 5).max(py as i32) as usize,
            &tag,
            dark_pill,
            INK_LIGHT,
            1,
        );
    }
}

/// Stamp `[F0..Fn]` face badges & `[E0..En]` canonical edge badges on visible geometry (`Selectors` mode).
#[allow(clippy::too_many_arguments)]
fn stamp_face_and_edge_selectors_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    rect: (usize, usize, usize, usize),
    vp_ss: ViewportRect,
    cam: &Camera,
    gbuf_ss: &GBuffer,
    items: &[RenderItem],
) {
    let (px, py, pw, ph) = rect;
    let vp_1x = ViewportRect { x0: px, y0: py, w: pw, h: ph };
    let multi_part = items.len() > 1;
    let mut placed: Vec<(i32, i32)> = Vec::new();

    // 1) Visible B-Rep faces: F0, F1, ... (evaluate multi-azimuth candidates to label revolved & trimmed faces cleanly)
    for (p_idx, item) in items.iter().enumerate() {
        let bias = 0.035 * item_bbox_diag(item).max(1.0);
        for fl in &item.face_labels {
            let fallback = [(fl.point, fl.normal)];
            let pool: &[(Vec3, Vec3)] = if fl.candidates.is_empty() {
                &fallback
            } else {
                &fl.candidates
            };
            let mut best: Option<(f32, i32, i32)> = None;
            for &(cand_pt, cand_n) in pool {
                let c_cam = cam.world_to_cam(cand_pt);
                if cam.is_perspective && c_cam[2] <= cam.z_near {
                    continue;
                }
                let n_cam = cam.world_normal_to_cam(cand_n);
                let facing = if cam.is_perspective {
                    let vd = normalize_f32([-(c_cam[0] as f32), -(c_cam[1] as f32), c_cam[2] as f32]);
                    dot_f32(n_cam, vd)
                } else {
                    n_cam[2]
                };
                if item.closed_solid && facing < 0.06 {
                    continue;
                }
                let s_ss = cam.cam_to_screen(c_cam, vp_ss);
                let ssx = s_ss[0].round() as isize;
                let ssy = s_ss[1].round() as isize;
                if ssx < vp_ss.x0 as isize
                    || ssx >= (vp_ss.x0 + vp_ss.w) as isize
                    || ssy < vp_ss.y0 as isize
                    || ssy >= (vp_ss.y0 + vp_ss.h) as isize
                {
                    continue;
                }
                let z_buf = gbuf_ss.depth[(ssy as usize) * gbuf_ss.w + (ssx as usize)];
                if (c_cam[2] as f32) - (bias as f32) > z_buf {
                    continue; // Occluded behind front faces
                }
                let s1 = cam.cam_to_screen(c_cam, vp_1x);
                let sx = s1[0].round() as i32;
                let sy = s1[1].round() as i32;
                if sx < (px + 12) as i32
                    || sx >= (px + pw - 28) as i32
                    || sy < (py + 24) as i32
                    || sy >= (py + ph - 14) as i32
                {
                    continue;
                }
                if placed
                    .iter()
                    .any(|&(ox, oy)| (ox - sx).abs() < 22 && (oy - sy).abs() < 12)
                {
                    continue;
                }
                let score = facing.abs() - (c_cam[2] as f32) * 1e-4;
                if best.is_none_or(|(b_score, _, _)| score > b_score) {
                    best = Some((score, sx, sy));
                }
            }
            let Some((_, sx, sy)) = best else {
                continue;
            };
            placed.push((sx, sy));
            let lbl = if multi_part {
                format!("P{}F{}", p_idx + 1, fl.face_index)
            } else {
                format!("F{}", fl.face_index)
            };
            draw_badge_1x(
                rgb,
                img_w,
                img_h,
                (sx - 6).max(0) as usize,
                (sy - 4).max(0) as usize,
                &lbl,
                [0x1E, 0x3A, 0x8A],
                [0xFF, 0xFF, 0xFF],
                1,
            );
        }
    }

    // 2) Visible B-Rep edges: E0, E1, ... (probe multiple stations along closed/curved edges for unoccluded front arc)
    for (p_idx, item) in items.iter().enumerate() {
        let bias = 0.035 * item_bbox_diag(item).max(1.0);
        for te in &item.typed_edges {
            if te.role == EdgeRole::Seam || te.points.is_empty() {
                continue;
            }
            let n_pts = te.points.len();
            let stations = [
                n_pts / 2,
                n_pts / 4,
                (n_pts * 3) / 4,
                n_pts / 8,
                (n_pts * 3) / 8,
                (n_pts * 5) / 8,
                (n_pts * 7) / 8,
                0,
            ];
            let mut best_edge_pt: Option<(f64, i32, i32)> = None;
            for &idx_pt in &stations {
                let sample = te.points[idx_pt.min(n_pts - 1)];
                let c_cam = cam.world_to_cam(sample);
                if cam.is_perspective && c_cam[2] <= cam.z_near {
                    continue;
                }
                let s_ss = cam.cam_to_screen(c_cam, vp_ss);
                let ssx = s_ss[0].round() as isize;
                let ssy = s_ss[1].round() as isize;
                if ssx < vp_ss.x0 as isize
                    || ssx >= (vp_ss.x0 + vp_ss.w) as isize
                    || ssy < vp_ss.y0 as isize
                    || ssy >= (vp_ss.y0 + vp_ss.h) as isize
                {
                    continue;
                }
                let z_buf = gbuf_ss.depth[(ssy as usize) * gbuf_ss.w + (ssx as usize)];
                if (c_cam[2] as f32) - (bias as f32) > z_buf {
                    continue;
                }
                let s1 = cam.cam_to_screen(c_cam, vp_1x);
                let sx = s1[0].round() as i32;
                let sy = s1[1].round() as i32;
                if sx < (px + 12) as i32
                    || sx >= (px + pw - 28) as i32
                    || sy < (py + 24) as i32
                    || sy >= (py + ph - 14) as i32
                {
                    continue;
                }
                if placed
                    .iter()
                    .any(|&(ox, oy)| (ox - sx).abs() < 22 && (oy - sy).abs() < 12)
                {
                    continue;
                }
                if best_edge_pt.is_none_or(|(best_z, _, _)| c_cam[2] < best_z) {
                    best_edge_pt = Some((c_cam[2], sx, sy));
                }
            }
            let Some((_, sx, sy)) = best_edge_pt else {
                continue;
            };
            placed.push((sx, sy));
            let lbl = if multi_part {
                format!("P{}E{}", p_idx + 1, te.edge_index)
            } else {
                format!("E{}", te.edge_index)
            };
            let bg = if te.role == EdgeRole::Naked {
                COL_NAKED
            } else {
                [0x78, 0x35, 0x0F]
            };
            draw_badge_1x(
                rgb,
                img_w,
                img_h,
                (sx - 6).max(0) as usize,
                (sy - 4).max(0) as usize,
                &lbl,
                bg,
                [0xFE, 0xF3, 0xC7],
                1,
            );
        }
    }
}

/// Draw `LintReport` spatial markers (`COLLIDE`, `GAP`, `CONTACT`, `NAKED`) + automatic `4x` zoom-in inset crops!
#[allow(clippy::too_many_arguments)]
fn draw_lint_overlays_and_zoom_crops_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    rect: (usize, usize, usize, usize),
    cam: &Camera,
    items: &[RenderItem],
    bounds: Option<&SceneBounds>,
    lint: Option<&LintReport>,
    options: &RenderOptions,
) {
    let (px, py, pw, ph) = rect;
    let vp_1x = ViewportRect { x0: px, y0: py, w: pw, h: ph };
    let scene_diag = bounds.map(|b| b.diagonal().max(1.0)).unwrap_or(20.0);
    let mut defects: Vec<DefectFocus> = Vec::new();

    // 1) Naked edge loop reticles directly from typed_edges
    for (p_idx, item) in items.iter().enumerate() {
        let mut naked_pts: Vec<Vec3> = Vec::new();
        for te in &item.typed_edges {
            if te.role == EdgeRole::Naked {
                naked_pts.extend_from_slice(&te.points);
            }
        }
        if !naked_pts.is_empty() {
            let mut sum = [0.0; 3];
            for &q in &naked_pts {
                sum = v3_add(sum, q);
            }
            let center = v3_scale(sum, 1.0 / (naked_pts.len() as f64));
            let mut rad = 0.0f64;
            for &q in &naked_pts {
                rad = rad.max(v3_len(v3_sub(q, center)));
            }
            let c_cam = cam.world_to_cam(center);
            if !cam.is_perspective || c_cam[2] > cam.z_near {
                let s = cam.cam_to_screen(c_cam, vp_1x);
                let sx = s[0].round() as i32;
                let sy = s[1].round() as i32;
                draw_reticle_1x(rgb, img_w, img_h, rect, sx, sy, 11, COL_NAKED);
                let lbl = format!("!P{} NAKED", p_idx + 1);
                if sx >= px as i32 && sy >= (py + 16) as i32 {
                    draw_badge_1x(
                        rgb,
                        img_w,
                        img_h,
                        (sx + 10).min((px + pw).saturating_sub(68) as i32).max(px as i32) as usize,
                        (sy - 6).max(py as i32) as usize,
                        &lbl,
                        COL_NAKED,
                        INK_LIGHT,
                        1,
                    );
                }
            }
            defects.push(DefectFocus {
                priority: 2,
                center,
                radius: (rad * 1.8).clamp(scene_diag * 0.06, scene_diag * 0.25),
                label: format!("ZOOM !P{} NAKED", p_idx + 1),
                border: COL_NAKED,
            });
        }
    }

    // 2) Pairwise relations from LintReport (`Intersecting`, `NearGap`, `Contact`)
    if let Some(rep) = lint {
        let mut err_idx = 1usize;
        for rel in &rep.relations {
            let mid = v3_scale(v3_add(rel.point_a, rel.point_b), 0.5);
            let ca = cam.world_to_cam(rel.point_a);
            let cb = cam.world_to_cam(rel.point_b);
            let cm = cam.world_to_cam(mid);
            if cam.is_perspective && (ca[2] <= cam.z_near || cb[2] <= cam.z_near) {
                continue;
            }
            let sa = cam.cam_to_screen(ca, vp_1x);
            let sb = cam.cam_to_screen(cb, vp_1x);
            let sm = cam.cam_to_screen(cm, vp_1x);

            match rel.relation {
                RelationKind::Intersecting => {
                    draw_line_2d_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sa[0] as i32,
                        sa[1] as i32,
                        sb[0] as i32,
                        sb[1] as i32,
                        COL_COLLIDE,
                    );
                    draw_reticle_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sm[0].round() as i32,
                        sm[1].round() as i32,
                        13,
                        COL_COLLIDE,
                    );
                    let tag = format!("[!{err_idx}] COLLIDE");
                    draw_badge_1x(
                        rgb,
                        img_w,
                        img_h,
                        (sm[0].round() as i32 + 12)
                            .clamp(px as i32, (px + pw).saturating_sub(80) as i32)
                            as usize,
                        (sm[1].round() as i32 - 6)
                            .clamp(py as i32, (py + ph).saturating_sub(14) as i32)
                            as usize,
                        &tag,
                        COL_COLLIDE,
                        INK_LIGHT,
                        1,
                    );
                    defects.push(DefectFocus {
                        priority: 0,
                        center: mid,
                        radius: (v3_len(v3_sub(rel.point_b, rel.point_a)) * 2.2)
                            .clamp(scene_diag * 0.08, scene_diag * 0.24),
                        label: format!("ZOOM [!{err_idx}] COLLIDE"),
                        border: COL_COLLIDE,
                    });
                    err_idx += 1;
                }
                RelationKind::NearGap => {
                    draw_line_2d_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sa[0] as i32,
                        sa[1] as i32,
                        sb[0] as i32,
                        sb[1] as i32,
                        COL_GAP,
                    );
                    draw_reticle_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sa[0].round() as i32,
                        sa[1].round() as i32,
                        5,
                        COL_GAP,
                    );
                    draw_reticle_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sb[0].round() as i32,
                        sb[1].round() as i32,
                        5,
                        COL_GAP,
                    );
                    let tag = format!("[?{err_idx}] GAP={}", format_dim_value(rel.distance));
                    draw_badge_1x(
                        rgb,
                        img_w,
                        img_h,
                        (sm[0].round() as i32 + 8)
                            .clamp(px as i32, (px + pw).saturating_sub(96) as i32)
                            as usize,
                        (sm[1].round() as i32 - 6)
                            .clamp(py as i32, (py + ph).saturating_sub(14) as i32)
                            as usize,
                        &tag,
                        [0x92, 0x40, 0x0E],
                        [0xFE, 0xF3, 0xC7],
                        1,
                    );
                    defects.push(DefectFocus {
                        priority: 1,
                        center: mid,
                        radius: (rel.distance * 3.8).clamp(scene_diag * 0.07, scene_diag * 0.22),
                        label: format!("ZOOM GAP={}", format_dim_value(rel.distance)),
                        border: COL_GAP,
                    });
                    err_idx += 1;
                }
                RelationKind::Contact => {
                    draw_reticle_1x(
                        rgb,
                        img_w,
                        img_h,
                        rect,
                        sm[0].round() as i32,
                        sm[1].round() as i32,
                        4,
                        COL_CONTACT,
                    );
                }
                RelationKind::Disjoint => {}
            }
        }
    }

    // 3) Automatic 4x Zoom-In Defect Crop Inset(s) in bottom-right of the X-Ray panel!
    //    Prioritize localized COLLIDE first, then GAP, then NAKED, while diversifying crop centers.
    if !defects.is_empty() && pw >= 320 && ph >= 220 {
        defects.sort_by_key(|d| d.priority);
        let max_crops = if pw >= 680 { 2 } else { 1 };
        let mut chosen: Vec<&DefectFocus> = Vec::with_capacity(max_crops);
        for d in &defects {
            if chosen.len() >= max_crops {
                break;
            }
            if chosen
                .iter()
                .all(|prev| v3_len(v3_sub(prev.center, d.center)) > scene_diag * 0.12)
            {
                chosen.push(d);
            }
        }
        if chosen.is_empty() {
            chosen.push(&defects[0]);
        }
        let crop_w = (pw / 3).clamp(120, 220);
        let crop_h = (ph / 3).clamp(96, 168);
        for (ci, def) in chosen.into_iter().enumerate() {
            let cx0 = (px + pw).saturating_sub((ci + 1) * (crop_w + 8));
            let cy0 = (py + ph).saturating_sub(crop_h + 8);
            render_defect_zoom_inset(
                rgb, img_w, img_h, cx0, cy0, crop_w, crop_h, def, items, options,
            );
        }
    }
}

/// Render a localized 2x SSAA X-Ray close-up tile zoomed directly onto `defect.center ± defect.radius`.
#[allow(clippy::too_many_arguments)]
fn render_defect_zoom_inset(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    x0: usize,
    y0: usize,
    w: usize,
    h: usize,
    defect: &DefectFocus,
    items: &[RenderItem],
    options: &RenderOptions,
) {
    let ss_w = w * 2;
    let ss_h = h * 2;
    let vp = ViewportRect {
        x0: 0,
        y0: 0,
        w: ss_w,
        h: ss_h,
    };
    let mut gbuf = GBuffer::new(ss_w, ss_h, [0x09, 0x0E, 0x17]);

    let (u, v, w_axis) = camera_basis_for_view(ViewKind::Iso, options.azimuth_deg, options.elevation_deg);
    let aspect = (w as f64) / (h.max(1) as f64);
    let half_h = defect.radius.max(0.5);
    let half_w = half_h * aspect;
    let dist = half_h * 16.0 + 10.0;
    let eye = v3_add(defect.center, v3_scale(w_axis, dist));
    let zoom_cam = Camera {
        u,
        v,
        w: w_axis,
        target: defect.center,
        eye,
        dist,
        is_perspective: false,
        tan_half_fov: 0.3,
        aspect,
        ortho_half_w: half_w,
        ortho_half_h: half_h,
        z_near: 0.01,
    };

    rasterize_meshes_xray(items, &zoom_cam, vp, &mut gbuf);
    let edge_bias = (0.01 * half_h) as f32;
    draw_semantic_edges(items, &zoom_cam, vp, edge_bias, false, &mut gbuf);

    let tile_rgb = downsample_2x2(&gbuf.color, ss_w, ss_h, w, h);
    for ty in 0..h {
        for tx in 0..w {
            let src = (ty * w + tx) * 3;
            set_rgb(
                rgb,
                img_w,
                img_h,
                x0 + tx,
                y0 + ty,
                [tile_rgb[src], tile_rgb[src + 1], tile_rgb[src + 2]],
            );
        }
    }

    // 2px colored alert border + label badge
    for tx in 0..w {
        set_rgb(rgb, img_w, img_h, x0 + tx, y0, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + tx, y0 + 1, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + tx, y0 + h - 1, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + tx, y0 + h - 2, defect.border);
    }
    for ty in 0..h {
        set_rgb(rgb, img_w, img_h, x0, y0 + ty, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + 1, y0 + ty, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + w - 1, y0 + ty, defect.border);
        set_rgb(rgb, img_w, img_h, x0 + w - 2, y0 + ty, defect.border);
    }
    draw_reticle_1x(
        rgb,
        img_w,
        img_h,
        (x0, y0, w, h),
        (x0 + w / 2) as i32,
        (y0 + h / 2) as i32,
        10,
        defect.border,
    );
    draw_badge_1x(
        rgb,
        img_w,
        img_h,
        x0 + 4,
        y0 + 4,
        &defect.label,
        defect.border,
        INK_LIGHT,
        1,
    );
}

fn draw_diag_footer_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    y0: usize,
    items: &[RenderItem],
    bounds: Option<&SceneBounds>,
    lint: Option<&LintReport>,
) {
    let fh = img_h.saturating_sub(y0);
    if fh < 16 {
        return;
    }
    let ty1 = y0 + 5;
    let ty2 = y0 + 19;

    // Line 1: Edge & surface color legend
    let legend = "KEY: [MAGENTA=NAKED EDGE]  [BLUE=G1/G2 TANGENT]  [BLACK=G0 SHARP]  [AMBER=UV/GAP]  [RED=BACKFACE/COLLIDE]";
    draw_text_1x(rgb, img_w, img_h, 12, ty1, legend, [0xCB, 0xD5, 0xE1], 1);

    // Line 2: Part roster + BBox + Lint verdict
    if fh >= 30 {
        let dims = match bounds {
            Some(b) => {
                let s = b.size();
                format!(
                    "BBOX={}x{}x{}mm",
                    format_dim_value(s[0]),
                    format_dim_value(s[1]),
                    format_dim_value(s[2])
                )
            }
            None => "BBOX=EMPTY".to_string(),
        };
        let parts_str: String = items
            .iter()
            .enumerate()
            .take(8)
            .map(|(i, it)| format!("P{}:{}", i + 1, truncate_ascii(&it.name, 14)))
            .collect::<Vec<_>>()
            .join("  ");
        let lint_str = match lint {
            Some(rep) => format!(
                "LINT={} ({}E/{}W)",
                if rep.ok { "PASS" } else { "FAIL" },
                rep.error_count,
                rep.warning_count
            ),
            None => format!("PARTS={}", items.len()),
        };
        let line2 = format!("{lint_str}  |  {dims}  |  {parts_str}");
        let col2 = match lint {
            Some(rep) if !rep.ok => [0xFC, 0xA5, 0xA5],
            _ => [0x7D, 0xD3, 0xFC],
        };
        draw_text_1x(rgb, img_w, img_h, 12, ty2, &line2, col2, 1);
    }
}

// ============================================================================
// 6. Plane Slicing, Scanline Cross-Section Hatching & Low-Level Drawing Primitives
// ============================================================================

fn slice_mesh_plane(mesh: &ceros_core::MeshData, axis: usize, val: f64) -> Vec<(Vec3, Vec3)> {
    let nv = mesh.vertex_count();
    let mut segs = Vec::new();
    for tri in mesh.indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= nv || i1 >= nv || i2 >= nv {
            continue;
        }
        let pts = [mesh_pt(mesh, i0), mesh_pt(mesh, i1), mesh_pt(mesh, i2)];
        let d = [
            pts[0][axis] - val,
            pts[1][axis] - val,
            pts[2][axis] - val,
        ];
        let mut hits: Vec<Vec3> = Vec::with_capacity(2);
        for e in 0..3 {
            let a = e;
            let b = (e + 1) % 3;
            // Offset slightly by 1e-9 so exact vertex hits don't double-count inconsistently
            let da = if d[a].abs() < 1e-9 { 1e-9 } else { d[a] };
            let db = if d[b].abs() < 1e-9 { 1e-9 } else { d[b] };
            if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
                let t = da / (da - db);
                hits.push([
                    pts[a][0] + (pts[b][0] - pts[a][0]) * t,
                    pts[a][1] + (pts[b][1] - pts[a][1]) * t,
                    pts[a][2] + (pts[b][2] - pts[a][2]) * t,
                ]);
            }
        }
        if hits.len() == 2 {
            segs.push((hits[0], hits[1]));
        }
    }
    segs
}

fn fill_section_hatch_ssaa(
    segs_3d: &[(Vec3, Vec3)],
    part_idx: usize,
    raw_col: [u8; 3],
    cam: &Camera,
    vp: ViewportRect,
    owner_buf: &mut [u16],
    gbuf: &mut GBuffer,
) {
    if segs_3d.is_empty() {
        return;
    }
    let part_col = categorical_part_color(part_idx, raw_col);
    let hatch_ink = scale_rgb(part_col, 0.70);
    let fill_tint = [
        (0xF5 as f32 * 0.74 + part_col[0] as f32 * 0.26) as u8,
        (0xF4 as f32 * 0.74 + part_col[1] as f32 * 0.26) as u8,
        (0xEF as f32 * 0.74 + part_col[2] as f32 * 0.26) as u8,
    ];
    let pid = (part_idx + 1) as u16;

    // Project cut segments to SSAA screen space
    let mut segs_2d: Vec<([f64; 2], [f64; 2])> = Vec::with_capacity(segs_3d.len());
    let mut min_y = vp.y0 + vp.h;
    let mut max_y = vp.y0;
    for &(a, b) in segs_3d {
        let sa = cam.cam_to_screen(cam.world_to_cam(a), vp);
        let sb = cam.cam_to_screen(cam.world_to_cam(b), vp);
        let y0 = (sa[1].min(sb[1]).floor() as isize).max(vp.y0 as isize) as usize;
        let y1 = (sa[1].max(sb[1]).ceil() as isize).min((vp.y0 + vp.h) as isize) as usize;
        min_y = min_y.min(y0);
        max_y = max_y.max(y1);
        segs_2d.push((sa, sb));
    }
    if min_y >= max_y {
        return;
    }

    let mut xs: Vec<f64> = Vec::new();
    for iy in min_y..max_y {
        let py = iy as f64 + 0.5;
        xs.clear();
        for &(a, b) in &segs_2d {
            if (a[1] <= py && b[1] > py) || (b[1] <= py && a[1] > py) {
                let t = (py - a[1]) / (b[1] - a[1]);
                xs.push(a[0] + (b[0] - a[0]) * t);
            }
        }
        if xs.len() < 2 {
            continue;
        }
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in xs.chunks_exact(2) {
            let x0 = (pair[0].ceil() as isize).max(vp.x0 as isize) as usize;
            let x1 = (pair[1].floor() as isize).min((vp.x0 + vp.w) as isize) as usize;
            for ix in x0..x1 {
                let local_idx = (iy - vp.y0) * vp.w + (ix - vp.x0);
                let prev = owner_buf[local_idx];
                let dst = iy * gbuf.w + ix;
                if prev != 0 && prev != pid {
                    // Internal multi-part volumetric overlap -> unmistakable bright red cross-hatch!
                    let cross_on = ((ix + iy) % 10 < 3) || ((ix + 10000 - iy) % 10 < 3);
                    gbuf.color[dst] = if cross_on {
                        [0xFF, 0x1A, 0x1A]
                    } else {
                        [0xFF, 0xB4, 0xB4]
                    };
                } else {
                    owner_buf[local_idx] = pid;
                    // Alternate 45° and 135° mechanical hatching per part!
                    let diag_coord = if part_idx % 2 == 0 {
                        ix + iy
                    } else {
                        ix + 32768 - (iy % 32768)
                    };
                    let on_hatch = diag_coord % 14 < 3;
                    gbuf.color[dst] = if on_hatch { hatch_ink } else { fill_tint };
                }
            }
        }
    }
}

fn clip_seg_y_min(a: Vec3, b: Vec3, y_min: f64) -> Option<(Vec3, Vec3)> {
    let a_in = a[1] >= y_min;
    let b_in = b[1] >= y_min;
    match (a_in, b_in) {
        (true, true) => Some((a, b)),
        (false, false) => None,
        (true, false) => {
            let t = (y_min - a[1]) / (b[1] - a[1]);
            Some((
                a,
                [
                    a[0] + (b[0] - a[0]) * t,
                    y_min,
                    a[2] + (b[2] - a[2]) * t,
                ],
            ))
        }
        (false, true) => {
            let t = (y_min - a[1]) / (b[1] - a[1]);
            Some((
                [
                    a[0] + (b[0] - a[0]) * t,
                    y_min,
                    a[2] + (b[2] - a[2]) * t,
                ],
                b,
            ))
        }
    }
}

/// Draw an anti-aliased 3D line segment ignoring depth buffer (or dashed when `dashed == true`).
#[allow(clippy::too_many_arguments)]
fn draw_3d_segment_xray(
    p0: Vec3,
    p1: Vec3,
    cam: &Camera,
    vp: ViewportRect,
    ink: [u8; 3],
    width_px: f64,
    max_alpha: f32,
    dashed: bool,
    gbuf: &mut GBuffer,
) {
    let Some((c0, c1)) = clip_seg_near_cam(p0, p1, cam) else { return };
    let s0 = cam.cam_to_screen(c0, vp);
    let s1 = cam.cam_to_screen(c1, vp);
    rasterize_screen_seg_ssaa(s0, s1, c0, c1, cam, vp, ink, width_px, max_alpha, dashed, None, gbuf);
}

/// Draw ONLY the occluded (`z_seg > gbuf.depth + bias`) portion of a 3D segment as dashed lines.
#[allow(clippy::too_many_arguments)]
fn draw_3d_segment_occluded_dashed(
    p0: Vec3,
    p1: Vec3,
    cam: &Camera,
    vp: ViewportRect,
    ink: [u8; 3],
    width_px: f64,
    depth_bias: f32,
    max_alpha: f32,
    gbuf: &mut GBuffer,
) {
    let Some((c0, c1)) = clip_seg_near_cam(p0, p1, cam) else { return };
    let s0 = cam.cam_to_screen(c0, vp);
    let s1 = cam.cam_to_screen(c1, vp);
    rasterize_screen_seg_ssaa(
        s0,
        s1,
        c0,
        c1,
        cam,
        vp,
        ink,
        width_px,
        max_alpha,
        true,
        Some(depth_bias),
        gbuf,
    );
}

fn clip_seg_near_cam(p0: Vec3, p1: Vec3, cam: &Camera) -> Option<([f64; 3], [f64; 3])> {
    let mut c0 = cam.world_to_cam(p0);
    let mut c1 = cam.world_to_cam(p1);
    if cam.is_perspective {
        if c0[2] < cam.z_near && c1[2] < cam.z_near {
            return None;
        }
        if c0[2] < cam.z_near {
            let t = (cam.z_near - c0[2]) / (c1[2] - c0[2]);
            c0 = [
                c0[0] + (c1[0] - c0[0]) * t,
                c0[1] + (c1[1] - c0[1]) * t,
                cam.z_near,
            ];
        } else if c1[2] < cam.z_near {
            let t = (cam.z_near - c1[2]) / (c0[2] - c1[2]);
            c1 = [
                c1[0] + (c0[0] - c1[0]) * t,
                c1[1] + (c0[1] - c1[1]) * t,
                cam.z_near,
            ];
        }
    }
    Some((c0, c1))
}

#[allow(clippy::too_many_arguments)]
fn rasterize_screen_seg_ssaa(
    s0: [f64; 2],
    s1: [f64; 2],
    c0: [f64; 3],
    c1: [f64; 3],
    cam: &Camera,
    vp: ViewportRect,
    ink: [u8; 3],
    width_px: f64,
    max_alpha: f32,
    dashed: bool,
    occluded_only_bias: Option<f32>,
    gbuf: &mut GBuffer,
) {
    let half_r = 0.5 * width_px + 0.75;
    let min_x = (s0[0].min(s1[0]) - half_r).floor().max(vp.x0 as f64) as usize;
    let max_x = (s0[0].max(s1[0]) + half_r)
        .ceil()
        .min((vp.x0 + vp.w) as f64) as usize;
    let min_y = (s0[1].min(s1[1]) - half_r).floor().max(vp.y0 as f64) as usize;
    let max_y = (s0[1].max(s1[1]) + half_r)
        .ceil()
        .min((vp.y0 + vp.h) as f64) as usize;
    if min_x >= max_x || min_y >= max_y {
        return;
    }

    let dx = s1[0] - s0[0];
    let dy = s1[1] - s0[1];
    let seg_len_sq = dx * dx + dy * dy;
    let seg_len = seg_len_sq.sqrt();
    let core_r = 0.5 * width_px;

    for iy in min_y..max_y {
        let py = iy as f64 + 0.5;
        for ix in min_x..max_x {
            let px = ix as f64 + 0.5;
            let t = if seg_len_sq > 1e-9 {
                (((px - s0[0]) * dx + (py - s0[1]) * dy) / seg_len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            if dashed && (((t * seg_len) as usize) / 10) % 2 == 1 {
                continue;
            }
            let proj_x = s0[0] + dx * t;
            let proj_y = s0[1] + dy * t;
            let dist = ((px - proj_x).powi(2) + (py - proj_y).powi(2)).sqrt();
            if dist >= core_r + 0.75 {
                continue;
            }
            let idx = iy * gbuf.w + ix;
            if let Some(bias) = occluded_only_bias {
                let z_seg = if cam.is_perspective {
                    let iz0 = 1.0 / c0[2];
                    let iz1 = 1.0 / c1[2];
                    (1.0 / (iz0 + (iz1 - iz0) * t)) as f32
                } else {
                    (c0[2] + (c1[2] - c0[2]) * t) as f32
                };
                if z_seg <= gbuf.depth[idx] + bias {
                    continue;
                }
            }
            let cov = ((core_r + 0.5 - dist).clamp(0.0, 1.0) as f32) * max_alpha;
            if cov <= 0.01 {
                continue;
            }
            let c = gbuf.color[idx];
            gbuf.color[idx] = [
                (c[0] as f32 * (1.0 - cov) + ink[0] as f32 * cov + 0.5) as u8,
                (c[1] as f32 * (1.0 - cov) + ink[1] as f32 * cov + 0.5) as u8,
                (c[2] as f32 * (1.0 - cov) + ink[2] as f32 * cov + 0.5) as u8,
            ];
        }
    }
}

fn draw_3d_dot_ssaa(
    pt: Vec3,
    cam: &Camera,
    vp: ViewportRect,
    radius_px: f64,
    col: [u8; 3],
    gbuf: &mut GBuffer,
) {
    let c = cam.world_to_cam(pt);
    if cam.is_perspective && c[2] < cam.z_near {
        return;
    }
    let s = cam.cam_to_screen(c, vp);
    let min_x = (s[0] - radius_px - 1.0).floor().max(vp.x0 as f64) as usize;
    let max_x = (s[0] + radius_px + 1.0)
        .ceil()
        .min((vp.x0 + vp.w) as f64) as usize;
    let min_y = (s[1] - radius_px - 1.0).floor().max(vp.y0 as f64) as usize;
    let max_y = (s[1] + radius_px + 1.0)
        .ceil()
        .min((vp.y0 + vp.h) as f64) as usize;
    for iy in min_y..max_y {
        for ix in min_x..max_x {
            let d = ((ix as f64 + 0.5 - s[0]).powi(2) + (iy as f64 + 0.5 - s[1]).powi(2)).sqrt();
            if d <= radius_px + 0.6 {
                let cov = (radius_px + 0.5 - d).clamp(0.0, 1.0) as f32;
                let idx = iy * gbuf.w + ix;
                let prev = gbuf.color[idx];
                gbuf.color[idx] = [
                    (prev[0] as f32 * (1.0 - cov) + col[0] as f32 * cov + 0.5) as u8,
                    (prev[1] as f32 * (1.0 - cov) + col[1] as f32 * cov + 0.5) as u8,
                    (prev[2] as f32 * (1.0 - cov) + col[2] as f32 * cov + 0.5) as u8,
                ];
            }
        }
    }
}

// 1x Output-space helpers

fn fill_ssaa_rect(gbuf: &mut GBuffer, vp: ViewportRect, col: [u8; 3]) {
    for iy in vp.y0..(vp.y0 + vp.h) {
        let row = iy * gbuf.w;
        for ix in vp.x0..(vp.x0 + vp.w) {
            gbuf.color[row + ix] = col;
        }
    }
}

fn draw_hline(rgb: &mut [u8], w: usize, h: usize, x0: usize, x1: usize, y: usize, col: [u8; 3]) {
    if y >= h {
        return;
    }
    for x in x0..x1.min(w) {
        set_rgb(rgb, w, h, x, y, col);
    }
}

fn draw_vline(rgb: &mut [u8], w: usize, h: usize, x: usize, y0: usize, y1: usize, col: [u8; 3]) {
    if x >= w {
        return;
    }
    for y in y0..y1.min(h) {
        set_rgb(rgb, w, h, x, y, col);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_line_2d_1x(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    clip: (usize, usize, usize, usize),
    mut x0: i32,
    mut y0: i32,
    x1: i32,
    y1: i32,
    col: [u8; 3],
) {
    let (cx, cy, cw, ch) = clip;
    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;
    let mut steps = 0;
    loop {
        if x0 >= cx as i32
            && x0 < (cx + cw) as i32
            && y0 >= cy as i32
            && y0 < (cy + ch) as i32
        {
            set_rgb(rgb, w, h, x0 as usize, y0 as usize, col);
            set_rgb(rgb, w, h, (x0 as usize + 1).min(w - 1), y0 as usize, col);
        }
        if x0 == x1 && y0 == y1 || steps > 4096 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x0 += sx;
        }
        if e2 <= dx {
            err += dx;
            y0 += sy;
        }
        steps += 1;
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_reticle_1x(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    clip: (usize, usize, usize, usize),
    cx: i32,
    cy: i32,
    r: i32,
    col: [u8; 3],
) {
    let (rx, ry, rw, rh) = clip;
    let put = |rgb: &mut [u8], px: i32, py: i32| {
        if px >= rx as i32
            && px < (rx + rw) as i32
            && py >= ry as i32
            && py < (ry + rh) as i32
        {
            set_rgb(rgb, w, h, px as usize, py as usize, col);
        }
    };
    for d in -r..=r {
        put(rgb, cx + d, cy - r);
        put(rgb, cx + d, cy + r);
        put(rgb, cx - r, cy + d);
        put(rgb, cx + r, cy + d);
    }
    for d in -(r + 3)..=(r + 3) {
        if d.abs() >= r - 2 {
            put(rgb, cx + d, cy);
            put(rgb, cx, cy + d);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_badge_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    x0: usize,
    y0: usize,
    text: &str,
    bg: [u8; 3],
    fg: [u8; 3],
    scale: usize,
) {
    if text.is_empty() || x0 >= img_w || y0 >= img_h {
        return;
    }
    let scale = scale.max(1);
    let pad_x = 3 * scale;
    let pad_y = 2 * scale;
    let tw = text.chars().count() * 6 * scale;
    let th = 7 * scale;
    let bx1 = (x0 + tw + pad_x * 2).min(img_w);
    let by1 = (y0 + th + pad_y * 2).min(img_h);
    for py in y0..by1 {
        for px in x0..bx1 {
            blend_rgb(rgb, img_w, img_h, px, py, bg, 0.90);
        }
    }
    draw_text_1x(rgb, img_w, img_h, x0 + pad_x, y0 + pad_y, text, fg, scale);
}

#[allow(clippy::too_many_arguments)]
fn draw_text_1x(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    x0: usize,
    y0: usize,
    text: &str,
    fg: [u8; 3],
    scale: usize,
) {
    let scale = scale.max(1);
    let adv = 6 * scale;
    for (ci, ch) in text.chars().enumerate() {
        let gx = x0 + ci * adv;
        if gx + 5 * scale > img_w {
            break;
        }
        let rows = glyph_5x7(ch);
        for (ry, &bits) in rows.iter().enumerate() {
            for rx in 0..5usize {
                if (bits >> (4 - rx)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            set_rgb(rgb, img_w, img_h, gx + rx * scale + sx, y0 + ry * scale + sy, fg);
                        }
                    }
                }
            }
        }
    }
}

#[inline]
fn mesh_pt(mesh: &ceros_core::MeshData, idx: usize) -> Vec3 {
    [
        mesh.positions[idx * 3] as f64,
        mesh.positions[idx * 3 + 1] as f64,
        mesh.positions[idx * 3 + 2] as f64,
    ]
}

#[inline]
fn tri_bbox_clamped(s: &[[f64; 2]; 3], vp: ViewportRect) -> (usize, usize, usize, usize) {
    let min_x = s[0][0]
        .min(s[1][0])
        .min(s[2][0])
        .floor()
        .max(vp.x0 as f64) as usize;
    let max_x = s[0][0]
        .max(s[1][0])
        .max(s[2][0])
        .ceil()
        .min((vp.x0 + vp.w) as f64) as usize;
    let min_y = s[0][1]
        .min(s[1][1])
        .min(s[2][1])
        .floor()
        .max(vp.y0 as f64) as usize;
    let max_y = s[0][1]
        .max(s[1][1])
        .max(s[2][1])
        .ceil()
        .min((vp.y0 + vp.h) as f64) as usize;
    (min_x, max_x, min_y, max_y)
}

#[inline]
fn scale_rgb(col: [u8; 3], k: f32) -> [u8; 3] {
    [
        (col[0] as f32 * k).clamp(0.0, 255.0) as u8,
        (col[1] as f32 * k).clamp(0.0, 255.0) as u8,
        (col[2] as f32 * k).clamp(0.0, 255.0) as u8,
    ]
}

/// High-contrast categorical part colors when user parts share default gray, while honoring explicit distinct colors.
fn categorical_part_color(idx: usize, raw: [u8; 3]) -> [u8; 3] {
    const PALETTE: [[u8; 3]; 8] = [
        [0x4A, 0x78, 0x9C], // steel blue
        [0xD8, 0xA2, 0x3A], // brass gold
        [0xC4, 0x6D, 0x45], // copper
        [0x3E, 0x8E, 0x6C], // emerald
        [0x7C, 0x6A, 0xA6], // slate violet
        [0xC9, 0x5B, 0x6D], // rose
        [0x4E, 0x9A, 0xA8], // teal
        [0x8D, 0x99, 0xA6], // titanium
    ];
    let is_default_gray = (raw[0] as i32 - 0x8C).abs() <= 16
        && (raw[1] as i32 - 0x9E).abs() <= 16
        && (raw[2] as i32 - 0xB2).abs() <= 16;
    if is_default_gray {
        PALETTE[idx % PALETTE.len()]
    } else {
        raw
    }
}

fn item_centroid(item: &RenderItem) -> Option<Vec3> {
    if let Some(mesh) = &item.mesh {
        let nv = mesh.vertex_count();
        if nv > 0 {
            let mut sum = [0.0; 3];
            for i in 0..nv {
                let p = mesh_pt(mesh, i);
                sum = v3_add(sum, p);
            }
            return Some(v3_scale(sum, 1.0 / (nv as f64)));
        }
    }
    if let Some(crv) = &item.curve {
        let n = crv.positions.len() / 3;
        if n > 0 {
            let k = n / 2;
            return Some([
                crv.positions[k * 3] as f64,
                crv.positions[k * 3 + 1] as f64,
                crv.positions[k * 3 + 2] as f64,
            ]);
        }
    }
    None
}

fn item_bbox_diag(item: &RenderItem) -> f64 {
    SceneBounds::from_items(std::slice::from_ref(item))
        .map(|b| b.diagonal())
        .unwrap_or(1.0)
}

fn truncate_ascii(s: &str, max_chars: usize) -> String {
    let mut out = String::new();
    for (i, ch) in s.chars().enumerate() {
        if i >= max_chars {
            break;
        }
        out.push(if ch.is_ascii() { ch } else { '_' });
    }
    out
}
