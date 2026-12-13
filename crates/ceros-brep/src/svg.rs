//! Standalone 1200x900 vector SVG technical engineering blueprint generator (`draw_blueprint_svg`)
//! with software z-buffer hidden-line removal (solid visible lines + dashed occluded lines),
//! 4-view orthographic/isometric projection (`TOP`, `ISO`, `FRONT`, `RIGHT`), red `#C94A38`
//! engineering dimension callouts (`dx`, `dy`, `dz`), and CAD title block.

use crate::render::{
    camera_basis_for_view, format_dim_value, v3_cross, v3_dot, v3_len, v3_sub, RenderItem,
    SceneBounds, ViewKind,
};
use ceros_core::{MeshData, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

/// Architectural / CAD blueprint styling & sheet configuration.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BlueprintOptions {
    pub width: u32,
    pub height: u32,
    pub title: String,
    pub show_hidden_lines: bool,
    pub show_dimensions: bool,
    /// Crease angle threshold in degrees for internal mesh feature edges (default `28.0`).
    pub crease_angle_deg: f64,
}

impl Default for BlueprintOptions {
    fn default() -> Self {
        Self {
            width: 1200,
            height: 900,
            title: String::new(),
            show_hidden_lines: true,
            show_dimensions: true,
            crease_angle_deg: 28.0,
        }
    }
}

/// Generate a crisp `1200x900` standalone vector `.svg` technical engineering drawing
/// (`TOP`, `ISO`, `FRONT`, `RIGHT`) with visible + hidden dashed lines and bounding-box dimensions.
pub fn draw_blueprint_svg(items: &[RenderItem]) -> String {
    draw_blueprint_svg_with_options(items, &BlueprintOptions::default())
}

/// Generate a standalone vector `.svg` technical engineering drawing with custom options.
pub fn draw_blueprint_svg_with_options(items: &[RenderItem], options: &BlueprintOptions) -> String {
    let sheet_w = options.width.max(600) as f64;
    let sheet_h = options.height.max(450) as f64;
    let margin = 18.0;
    let frame_w = sheet_w - 2.0 * margin;
    let frame_h = sheet_h - 2.0 * margin;
    let mid_x = sheet_w * 0.5;
    let mid_y = sheet_h * 0.5;

    let bounds = SceneBounds::from_items(items);
    let crease_cos = options.crease_angle_deg.clamp(5.0, 89.0).to_radians().cos();

    // Title block occupies bottom-right corner inside the sheet border.
    let tb_w = (frame_w * 0.36).clamp(340.0, 440.0);
    let tb_h = 86.0;
    let tb_x = sheet_w - margin - tb_w;
    let tb_y = sheet_h - margin - tb_h;

    // Define the 4 standard engineering panels and their inner geometry draw boxes.
    let top_panel = PanelSpec {
        view: ViewKind::Top,
        title: "TOP VIEW (XY)",
        panel_x: margin,
        panel_y: margin,
        panel_w: mid_x - margin,
        panel_h: mid_y - margin,
        draw_x: margin + 46.0,
        draw_y: margin + 42.0,
        draw_w: (mid_x - margin) - 118.0,
        draw_h: (mid_y - margin) - 102.0,
    };
    let iso_panel = PanelSpec {
        view: ViewKind::Iso,
        title: "ISOMETRIC VIEW",
        panel_x: mid_x,
        panel_y: margin,
        panel_w: sheet_w - margin - mid_x,
        panel_h: mid_y - margin,
        draw_x: mid_x + 44.0,
        draw_y: margin + 42.0,
        draw_w: (sheet_w - margin - mid_x) - 88.0,
        draw_h: (mid_y - margin) - 76.0,
    };
    let front_panel = PanelSpec {
        view: ViewKind::Front,
        title: "FRONT VIEW (XZ)",
        panel_x: margin,
        panel_y: mid_y,
        panel_w: mid_x - margin,
        panel_h: sheet_h - margin - mid_y,
        draw_x: margin + 46.0,
        draw_y: mid_y + 42.0,
        draw_w: (mid_x - margin) - 118.0,
        draw_h: (sheet_h - margin - mid_y) - 102.0,
    };
    let right_avail_h = (tb_y - mid_y - 10.0).max(160.0);
    let right_panel = PanelSpec {
        view: ViewKind::Right,
        title: "RIGHT VIEW (YZ)",
        panel_x: mid_x,
        panel_y: mid_y,
        panel_w: sheet_w - margin - mid_x,
        panel_h: sheet_h - margin - mid_y,
        draw_x: mid_x + 46.0,
        draw_y: mid_y + 40.0,
        draw_w: (sheet_w - margin - mid_x) - 118.0,
        draw_h: (right_avail_h - 92.0).max(110.0),
    };

    // Pre-extract view-independent mesh topology (triangles + edge adjacency) once for all 4 panels.
    let prepared = prepare_scene_geometry(items);

    let mut svg = String::with_capacity(64 * 1024);
    let _ = writeln!(
        svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">"##,
        options.width.max(600),
        options.height.max(450),
        options.width.max(600),
        options.height.max(450)
    );
    let _ = writeln!(
        svg,
        r##"  <style>
    .paper {{ fill: #FAF9F5; }}
    .sheet-border {{ fill: none; stroke: #1E242B; stroke-width: 1.5; }}
    .panel-divider {{ stroke: #C9C6BC; stroke-width: 1.0; }}
    .centerline {{ stroke: #D6D3C9; stroke-width: 0.75; stroke-dasharray: 8,4,2,4; }}
    .hidden-line {{ fill: none; stroke: #8C96A4; stroke-width: 0.95; stroke-dasharray: 5,4; stroke-linecap: round; stroke-linejoin: round; }}
    .visible-line {{ fill: none; stroke: #1E242B; stroke-width: 1.35; stroke-linecap: round; stroke-linejoin: round; }}
    .curve-line {{ fill: none; stroke: #1E242B; stroke-width: 1.5; stroke-linecap: round; stroke-linejoin: round; }}
    .dim-line {{ fill: none; stroke: #C94A38; stroke-width: 1.05; }}
    .dim-ext {{ fill: none; stroke: #C94A38; stroke-width: 0.8; opacity: 0.85; }}
    .dim-arrow {{ fill: #C94A38; stroke: none; }}
    .dim-text {{ fill: #C94A38; font-family: "SF Mono", "JetBrains Mono", "Consolas", monospace; font-size: 11px; font-weight: 600; }}
    .view-label {{ fill: #1E242B; font-family: "SF Mono", "JetBrains Mono", "Consolas", monospace; font-size: 11.5px; font-weight: 700; letter-spacing: 0.08em; }}
    .tb-box {{ fill: #F3F1EB; stroke: #1E242B; stroke-width: 1.2; }}
    .tb-rule {{ stroke: #1E242B; stroke-width: 0.8; }}
    .tb-brand {{ fill: #1E242B; font-family: "SF Mono", "JetBrains Mono", "Consolas", monospace; font-size: 12px; font-weight: 700; letter-spacing: 0.08em; }}
    .tb-meta {{ fill: #4A5462; font-family: "SF Mono", "JetBrains Mono", "Consolas", monospace; font-size: 10px; }}
    .tb-val {{ fill: #1E242B; font-family: "SF Mono", "JetBrains Mono", "Consolas", monospace; font-size: 10.5px; font-weight: 600; }}
  </style>"##
    );

    // Paper background & architectural border frame
    let _ = writeln!(
        svg,
        r#"  <rect class="paper" x="0" y="0" width="{sheet_w:.0}" height="{sheet_h:.0}"/>"#
    );
    let _ = writeln!(
        svg,
        r#"  <rect class="sheet-border" x="{margin:.1}" y="{margin:.1}" width="{frame_w:.1}" height="{frame_h:.1}"/>"#
    );
    let _ = writeln!(
        svg,
        r#"  <line class="panel-divider" x1="{mid_x:.1}" y1="{margin:.1}" x2="{mid_x:.1}" y2="{:.1}"/>"#,
        sheet_h - margin
    );
    let _ = writeln!(
        svg,
        r#"  <line class="panel-divider" x1="{margin:.1}" y1="{mid_y:.1}" x2="{:.1}" y2="{mid_y:.1}"/>"#,
        sheet_w - margin
    );

    if let Some(b) = bounds {
        let sz = b.size();
        // Compute a unified orthographic scale for TOP, FRONT, and RIGHT when aspect ratios allow.
        let unified_ortho_scale = compute_unified_ortho_scale(sz, &top_panel, &front_panel, &right_panel);

        let panels = [
            (&top_panel, unified_ortho_scale, Some(("dx", sz[0], "dy", sz[1]))),
            (&iso_panel, None, None),
            (&front_panel, unified_ortho_scale, Some(("dx", sz[0], "dz", sz[2]))),
            (&right_panel, unified_ortho_scale, Some(("dy", sz[1], "dz", sz[2]))),
        ];

        for (panel, forced_scale, dims) in panels {
            render_blueprint_panel(
                &mut svg,
                panel,
                &prepared,
                &b,
                forced_scale,
                crease_cos,
                options.show_hidden_lines,
                if options.show_dimensions { dims } else { None },
            );
        }
    } else {
        for panel in [&top_panel, &iso_panel, &front_panel, &right_panel] {
            let _ = writeln!(
                svg,
                r#"  <text class="view-label" x="{:.1}" y="{:.1}">{}</text>"#,
                panel.panel_x + 14.0,
                panel.panel_y + 22.0,
                panel.title
            );
            let _ = writeln!(
                svg,
                r#"  <text class="tb-meta" x="{:.1}" y="{:.1}" text-anchor="middle">NO GEOMETRY</text>"#,
                panel.panel_x + panel.panel_w * 0.5,
                panel.panel_y + panel.panel_h * 0.5
            );
        }
    }

    // Bottom-right Engineering Title Block
    write_title_block(&mut svg, items, bounds.as_ref(), options, tb_x, tb_y, tb_w, tb_h);

    svg.push_str("</svg>\n");
    svg
}

// ============================================================================
// Scene Topology Extraction & Mesh Feature Edge Classification
// ============================================================================

#[derive(Clone, Copy)]
struct WorldTri {
    p: [Vec3; 3],
}

struct MeshEdgeTopology {
    p0: Vec3,
    p1: Vec3,
    normals: Vec<Vec3>,
}

struct PreparedScene {
    triangles: Vec<WorldTri>,
    mesh_edges: Vec<MeshEdgeTopology>,
    brep_segments: Vec<(Vec3, Vec3)>,
    curve_segments: Vec<(Vec3, Vec3)>,
    all_points: Vec<Vec3>,
}

fn quantize_pt(p: Vec3, inv_tol: f64) -> [i64; 3] {
    [
        (p[0] * inv_tol).round() as i64,
        (p[1] * inv_tol).round() as i64,
        (p[2] * inv_tol).round() as i64,
    ]
}

fn canonical_edge_key(a: [i64; 3], b: [i64; 3]) -> ([i64; 3], [i64; 3]) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

fn prepare_scene_geometry(items: &[RenderItem]) -> PreparedScene {
    let bounds = SceneBounds::from_items(items);
    let diag = bounds.map(|b| b.diagonal()).unwrap_or(1.0).max(1e-3);
    let inv_tol = 1.0 / (diag * 1e-5).max(1e-8);

    let mut triangles = Vec::new();
    let mut mesh_edges = Vec::new();
    let mut brep_segments = Vec::new();
    let mut curve_segments = Vec::new();
    let mut all_points = Vec::new();
    let mut brep_keys: HashSet<([i64; 3], [i64; 3])> = HashSet::new();

    for item in items {
        for poly in &item.edge_polylines {
            for &pt in poly {
                if pt[0].is_finite() && pt[1].is_finite() && pt[2].is_finite() {
                    all_points.push(pt);
                }
            }
            for seg in poly.windows(2) {
                let (a, b) = (seg[0], seg[1]);
                if v3_len(v3_sub(b, a)) > 1e-9 {
                    let key = canonical_edge_key(quantize_pt(a, inv_tol), quantize_pt(b, inv_tol));
                    if brep_keys.insert(key) {
                        brep_segments.push((a, b));
                    }
                }
            }
        }

        if let Some(curve) = &item.curve {
            let n = curve.positions.len() / 3;
            for c in curve.positions.chunks_exact(3) {
                let pt = [c[0] as f64, c[1] as f64, c[2] as f64];
                if pt[0].is_finite() && pt[1].is_finite() && pt[2].is_finite() {
                    all_points.push(pt);
                }
            }
            for k in 0..n.saturating_sub(1) {
                let a = [
                    curve.positions[k * 3] as f64,
                    curve.positions[k * 3 + 1] as f64,
                    curve.positions[k * 3 + 2] as f64,
                ];
                let b = [
                    curve.positions[(k + 1) * 3] as f64,
                    curve.positions[(k + 1) * 3 + 1] as f64,
                    curve.positions[(k + 1) * 3 + 2] as f64,
                ];
                if v3_len(v3_sub(b, a)) > 1e-9 {
                    curve_segments.push((a, b));
                }
            }
        }

        if let Some(mesh) = &item.mesh {
            extract_mesh_topology(mesh, inv_tol, &brep_keys, &mut triangles, &mut mesh_edges, &mut all_points);
        }
    }

    PreparedScene {
        triangles,
        mesh_edges,
        brep_segments,
        curve_segments,
        all_points,
    }
}

fn extract_mesh_topology(
    mesh: &MeshData,
    inv_tol: f64,
    brep_keys: &HashSet<([i64; 3], [i64; 3])>,
    triangles: &mut Vec<WorldTri>,
    mesh_edges: &mut Vec<MeshEdgeTopology>,
    all_points: &mut Vec<Vec3>,
) {
    let nv = mesh.vertex_count();
    if nv == 0 {
        return;
    }
    for c in mesh.positions.chunks_exact(3) {
        let p = [c[0] as f64, c[1] as f64, c[2] as f64];
        if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
            all_points.push(p);
        }
    }

    let mut edge_map: HashMap<([i64; 3], [i64; 3]), usize> = HashMap::new();
    let base_edge_idx = mesh_edges.len();

    for tri in mesh.indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= nv || i1 >= nv || i2 >= nv {
            continue;
        }
        let p0 = [
            mesh.positions[i0 * 3] as f64,
            mesh.positions[i0 * 3 + 1] as f64,
            mesh.positions[i0 * 3 + 2] as f64,
        ];
        let p1 = [
            mesh.positions[i1 * 3] as f64,
            mesh.positions[i1 * 3 + 1] as f64,
            mesh.positions[i1 * 3 + 2] as f64,
        ];
        let p2 = [
            mesh.positions[i2 * 3] as f64,
            mesh.positions[i2 * 3 + 1] as f64,
            mesh.positions[i2 * 3 + 2] as f64,
        ];
        let raw_n = v3_cross(v3_sub(p1, p0), v3_sub(p2, p0));
        let area2 = v3_len(raw_n);
        if area2 < 1e-12 || !area2.is_finite() {
            continue;
        }
        let normal = [raw_n[0] / area2, raw_n[1] / area2, raw_n[2] / area2];
        triangles.push(WorldTri { p: [p0, p1, p2] });

        for &(a, b) in &[(p0, p1), (p1, p2), (p2, p0)] {
            let qa = quantize_pt(a, inv_tol);
            let qb = quantize_pt(b, inv_tol);
            if qa == qb {
                continue;
            }
            let key = canonical_edge_key(qa, qb);
            if brep_keys.contains(&key) {
                continue;
            }
            if let Some(&idx) = edge_map.get(&key) {
                mesh_edges[idx].normals.push(normal);
            } else {
                let idx = mesh_edges.len();
                edge_map.insert(key, idx);
                mesh_edges.push(MeshEdgeTopology {
                    p0: a,
                    p1: b,
                    normals: vec![normal],
                });
            }
        }
    }
    let _ = base_edge_idx;
}

// ============================================================================
// Orthographic Panel Projection, Software Z-Buffer HLR & Dimension Callouts
// ============================================================================

struct PanelSpec {
    view: ViewKind,
    title: &'static str,
    panel_x: f64,
    panel_y: f64,
    panel_w: f64,
    panel_h: f64,
    draw_x: f64,
    draw_y: f64,
    draw_w: f64,
    draw_h: f64,
}

#[derive(Clone, Copy)]
struct OrthoTransform {
    u: Vec3,
    v: Vec3,
    w: Vec3,
    center: Vec3,
    scale: f64,
    mid_cu: f64,
    mid_cv: f64,
    screen_cx: f64,
    screen_cy: f64,
    z_offset: f64,
    depth_span: f64,
    proj_min_x: f64,
    proj_max_x: f64,
    proj_min_y: f64,
    proj_max_y: f64,
}

impl OrthoTransform {
    fn build(
        panel: &PanelSpec,
        points: &[Vec3],
        bounds: &SceneBounds,
        forced_scale: Option<f64>,
    ) -> Self {
        let (u, v, w) = camera_basis_for_view(panel.view, 45.0, 35.26438968);
        let center = bounds.center();
        let mut min_cu = f64::INFINITY;
        let mut max_cu = f64::NEG_INFINITY;
        let mut min_cv = f64::INFINITY;
        let mut max_cv = f64::NEG_INFINITY;
        let mut min_cw = f64::INFINITY;
        let mut max_cw = f64::NEG_INFINITY;

        for &p in points {
            let rel = v3_sub(p, center);
            let cu = v3_dot(rel, u);
            let cv = v3_dot(rel, v);
            let cw = v3_dot(rel, w);
            min_cu = min_cu.min(cu);
            max_cu = max_cu.max(cu);
            min_cv = min_cv.min(cv);
            max_cv = max_cv.max(cv);
            min_cw = min_cw.min(cw);
            max_cw = max_cw.max(cw);
        }

        let min_span = (bounds.diagonal() * 0.05).max(1e-3);
        let span_u = (max_cu - min_cu).max(min_span);
        let span_v = (max_cv - min_cv).max(min_span);
        let fit_scale = (panel.draw_w / span_u).min(panel.draw_h / span_v) * 0.88;
        let scale = forced_scale
            .map(|s| s.min(fit_scale * 1.05))
            .unwrap_or(fit_scale)
            .max(1e-4);

        let mid_cu = 0.5 * (min_cu + max_cu);
        let mid_cv = 0.5 * (min_cv + max_cv);
        let screen_cx = panel.draw_x + panel.draw_w * 0.5;
        let screen_cy = panel.draw_y + panel.draw_h * 0.5;
        let depth_span = (max_cw - min_cw).max(min_span);
        let z_offset = max_cw + depth_span * 0.25 + 1.0;

        let half_pw = 0.5 * (max_cu - min_cu) * scale;
        let half_ph = 0.5 * (max_cv - min_cv) * scale;

        Self {
            u,
            v,
            w,
            center,
            scale,
            mid_cu,
            mid_cv,
            screen_cx,
            screen_cy,
            z_offset,
            depth_span,
            proj_min_x: screen_cx - half_pw,
            proj_max_x: screen_cx + half_pw,
            proj_min_y: screen_cy - half_ph,
            proj_max_y: screen_cy + half_ph,
        }
    }

    /// Project world point `p` into `(svg_x, svg_y, depth)` where smaller `depth` is closer to viewer.
    #[inline]
    fn project(&self, p: Vec3) -> [f64; 3] {
        let rel = v3_sub(p, self.center);
        let cu = v3_dot(rel, self.u) - self.mid_cu;
        let cv = v3_dot(rel, self.v) - self.mid_cv;
        let cw = v3_dot(rel, self.w);
        [
            self.screen_cx + cu * self.scale,
            self.screen_cy - cv * self.scale,
            self.z_offset - cw,
        ]
    }
}

fn compute_unified_ortho_scale(
    sz: Vec3,
    top: &PanelSpec,
    front: &PanelSpec,
    right: &PanelSpec,
) -> Option<f64> {
    let max_dim = sz[0].max(sz[1]).max(sz[2]);
    if max_dim < 1e-6 {
        return None;
    }
    let sx = sz[0].max(max_dim * 0.08);
    let sy = sz[1].max(max_dim * 0.08);
    let sz_h = sz[2].max(max_dim * 0.08);

    let s_top = (top.draw_w / sx).min(top.draw_h / sy);
    let s_front = (front.draw_w / sx).min(front.draw_h / sz_h);
    let s_right = (right.draw_w / sy).min(right.draw_h / sz_h);
    let unified = s_top.min(s_front).min(s_right) * 0.86;

    // Ensure none of the non-degenerate spans shrink too tiny under unified scale.
    if max_dim * unified < 36.0 {
        None
    } else {
        Some(unified)
    }
}

struct PanelZBuffer {
    origin_x: f64,
    origin_y: f64,
    sub_scale: f64,
    w: usize,
    h: usize,
    depth: Vec<f32>,
}

impl PanelZBuffer {
    fn new(panel: &PanelSpec) -> Self {
        let sub_scale = 2.0;
        let w = ((panel.panel_w * sub_scale).ceil() as usize).max(4);
        let h = ((panel.panel_h * sub_scale).ceil() as usize).max(4);
        Self {
            origin_x: panel.panel_x,
            origin_y: panel.panel_y,
            sub_scale,
            w,
            h,
            depth: vec![f32::INFINITY; w * h],
        }
    }

    fn rasterize_tri(&mut self, mut s: [[f64; 3]; 3], flat_eps: f64, max_slope_bias: f64) {
        // Convert SVG coordinates into sub-pixel buffer coordinates.
        for v in &mut s {
            v[0] = (v[0] - self.origin_x) * self.sub_scale;
            v[1] = (v[1] - self.origin_y) * self.sub_scale;
        }

        let mut area = (s[2][0] - s[0][0]) * (s[1][1] - s[0][1])
            - (s[2][1] - s[0][1]) * (s[1][0] - s[0][0]);
        if area.abs() < 1e-8 || !area.is_finite() {
            return;
        }
        if area < 0.0 {
            s.swap(1, 2);
            area = -area;
        }
        let inv_area = 1.0 / area;

        // Compute linear depth gradient across 1 sub-pixel for conservative grazing-silhouette tolerance.
        let dz_dx = ((s[1][2] - s[0][2]) * (s[2][1] - s[0][1])
            - (s[2][2] - s[0][2]) * (s[1][1] - s[0][1]))
            * inv_area;
        let dz_dy = ((s[2][2] - s[0][2]) * (s[1][0] - s[0][0])
            - (s[1][2] - s[0][2]) * (s[2][0] - s[0][0]))
            * inv_area;
        let slope_bias = (0.72 * (dz_dx.abs() + dz_dy.abs())).min(max_slope_bias) + flat_eps;

        let min_x = s[0][0].min(s[1][0]).min(s[2][0]).floor().max(0.0) as usize;
        let max_x = s[0][0]
            .max(s[1][0])
            .max(s[2][0])
            .ceil()
            .min(self.w as f64) as usize;
        let min_y = s[0][1].min(s[1][1]).min(s[2][1]).floor().max(0.0) as usize;
        let max_y = s[0][1]
            .max(s[1][1])
            .max(s[2][1])
            .ceil()
            .min(self.h as f64) as usize;

        if min_x >= max_x || min_y >= max_y {
            return;
        }

        for iy in min_y..max_y {
            let py = (iy as f64) + 0.5;
            for ix in min_x..max_x {
                let px = (ix as f64) + 0.5;
                let w0 = (px - s[1][0]) * (s[2][1] - s[1][1]) - (py - s[1][1]) * (s[2][0] - s[1][0]);
                let w1 = (px - s[2][0]) * (s[0][1] - s[2][1]) - (py - s[2][1]) * (s[0][0] - s[2][0]);
                let w2 = (px - s[0][0]) * (s[1][1] - s[0][1]) - (py - s[0][1]) * (s[1][0] - s[0][0]);
                if w0 < -1e-7 || w1 < -1e-7 || w2 < -1e-7 {
                    continue;
                }
                let b0 = w0 * inv_area;
                let b1 = w1 * inv_area;
                let b2 = w2 * inv_area;
                let z = (b0 * s[0][2] + b1 * s[1][2] + b2 * s[2][2] + slope_bias) as f32;
                let cell = &mut self.depth[iy * self.w + ix];
                if z < *cell {
                    *cell = z;
                }
            }
        }
    }

    /// Test whether a projected 3D point `(svg_x, svg_y, depth)` is visible (unoccluded).
    fn is_point_visible(&self, p_proj: [f64; 3]) -> bool {
        let fx = (p_proj[0] - self.origin_x) * self.sub_scale;
        let fy = (p_proj[1] - self.origin_y) * self.sub_scale;
        let ix = fx.floor() as i32;
        let iy = fy.floor() as i32;
        if ix < 0 || iy < 0 || ix >= self.w as i32 || iy >= self.h as i32 {
            return true;
        }

        let z_query = p_proj[2] as f32;
        let center_z = self.depth[(iy as usize) * self.w + (ix as usize)];
        if center_z.is_finite() {
            return z_query <= center_z;
        }

        // Sample landed just outside a polygon raster edge: inspect foreground pixels in 3x3 ring.
        let mut min_fg = f32::INFINITY;
        for dy in -1i32..=1 {
            let ny = iy + dy;
            if ny < 0 || ny >= self.h as i32 {
                continue;
            }
            for dx in -1i32..=1 {
                let nx = ix + dx;
                if nx < 0 || nx >= self.w as i32 {
                    continue;
                }
                let zn = self.depth[(ny as usize) * self.w + (nx as usize)];
                if zn.is_finite() && zn < min_fg {
                    min_fg = zn;
                }
            }
        }

        if !min_fg.is_finite() {
            // Free-standing 3D curve outside all meshes.
            true
        } else {
            z_query <= min_fg
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SegmentKind {
    Feature,
    Curve,
}

#[allow(clippy::too_many_arguments)]
fn render_blueprint_panel(
    svg: &mut String,
    panel: &PanelSpec,
    scene: &PreparedScene,
    bounds: &SceneBounds,
    forced_scale: Option<f64>,
    crease_cos: f64,
    show_hidden_lines: bool,
    dims: Option<(&str, f64, &str, f64)>,
) {
    let xform = OrthoTransform::build(panel, &scene.all_points, bounds, forced_scale);
    let mut zbuf = PanelZBuffer::new(panel);

    let flat_eps = (xform.depth_span * 0.0035).max(1e-4);
    let max_slope_bias = (xform.depth_span * 0.032).max(flat_eps * 2.0);

    for tri in &scene.triangles {
        let p0 = xform.project(tri.p[0]);
        let p1 = xform.project(tri.p[1]);
        let p2 = xform.project(tri.p[2]);
        zbuf.rasterize_tri([p0, p1, p2], flat_eps, max_slope_bias);
    }

    // Collect candidate 3D feature edges for this view:
    // 1) B-Rep explicit `edge_polylines`
    // 2) Mesh boundary edges, non-manifold edges, sharp crease edges (> 28 deg), and view silhouettes
    // 3) Free 3D `curve` segments
    let mut candidates: Vec<(Vec3, Vec3, SegmentKind)> =
        Vec::with_capacity(scene.brep_segments.len() + scene.mesh_edges.len() / 3 + scene.curve_segments.len());

    for &(a, b) in &scene.brep_segments {
        candidates.push((a, b, SegmentKind::Feature));
    }

    for edge in &scene.mesh_edges {
        let is_feature = match edge.normals.as_slice() {
            [] => false,
            [_] => true, // Open boundary edge
            [n0, n1] => {
                let is_crease = v3_dot(*n0, *n1) < crease_cos;
                let d0 = v3_dot(*n0, xform.w);
                let d1 = v3_dot(*n1, xform.w);
                let is_silhouette = (d0 >= 0.0 && d1 <= 0.0) || (d0 <= 0.0 && d1 >= 0.0);
                is_crease || is_silhouette
            }
            _ => true, // Non-manifold junction edge
        };
        if is_feature {
            candidates.push((edge.p0, edge.p1, SegmentKind::Feature));
        }
    }

    for &(a, b) in &scene.curve_segments {
        candidates.push((a, b, SegmentKind::Curve));
    }

    let mut visible_segs: Vec<([f64; 2], [f64; 2], SegmentKind)> = Vec::new();
    let mut hidden_segs: Vec<([f64; 2], [f64; 2])> = Vec::new();

    for (a3, b3, kind) in candidates {
        let pa = xform.project(a3);
        let pb = xform.project(b3);
        let dx = pb[0] - pa[0];
        let dy = pb[1] - pa[1];
        let len_2d = (dx * dx + dy * dy).sqrt();
        if len_2d < 0.25 {
            continue;
        }

        let n_samples = ((len_2d / 1.75).ceil() as usize).clamp(3, 72);
        let mut run_start = 0usize;
        let mut run_vis = sample_visibility(&zbuf, pa, pb, 0, n_samples);

        for s_idx in 1..n_samples {
            let vis = sample_visibility(&zbuf, pa, pb, s_idx, n_samples);
            if vis != run_vis {
                let t0 = (run_start as f64) / (n_samples as f64);
                let t1 = (s_idx as f64) / (n_samples as f64);
                let q0 = [pa[0] + dx * t0, pa[1] + dy * t0];
                let q1 = [pa[0] + dx * t1, pa[1] + dy * t1];
                if run_vis {
                    visible_segs.push((q0, q1, kind));
                } else if show_hidden_lines {
                    hidden_segs.push((q0, q1));
                }
                run_start = s_idx;
                run_vis = vis;
            }
        }

        let t0 = (run_start as f64) / (n_samples as f64);
        let q0 = [pa[0] + dx * t0, pa[1] + dy * t0];
        let q1 = [pb[0], pb[1]];
        if run_vis {
            visible_segs.push((q0, q1, kind));
        } else if show_hidden_lines {
            hidden_segs.push((q0, q1));
        }
    }

    let _ = writeln!(
        svg,
        r#"  <g id="panel-{}">"#,
        panel.view
    );
    let _ = writeln!(
        svg,
        r#"    <text class="view-label" x="{:.1}" y="{:.1}">{}</text>"#,
        panel.panel_x + 14.0,
        panel.panel_y + 22.0,
        panel.title
    );

    // Subtle drafting centerlines in principal orthographic views (`TOP`, `FRONT`, `RIGHT`).
    if panel.view != ViewKind::Iso {
        let cx = 0.5 * (xform.proj_min_x + xform.proj_max_x);
        let cy = 0.5 * (xform.proj_min_y + xform.proj_max_y);
        let ext = 10.0;
        let _ = writeln!(
            svg,
            r#"    <line class="centerline" x1="{:.2}" y1="{cy:.2}" x2="{:.2}" y2="{cy:.2}"/>"#,
            xform.proj_min_x - ext,
            xform.proj_max_x + ext
        );
        let _ = writeln!(
            svg,
            r#"    <line class="centerline" x1="{cx:.2}" y1="{:.2}" x2="{cx:.2}" y2="{:.2}"/>"#,
            xform.proj_min_y - ext,
            xform.proj_max_y + ext
        );
    }

    // Hidden dashed lines rendered first so visible solid lines layer cleanly on top.
    if show_hidden_lines && !hidden_segs.is_empty() {
        let _ = writeln!(svg, r#"    <g class="hidden-lines">"#);
        for (p0, p1) in merge_collinear_2d(&hidden_segs) {
            let _ = writeln!(
                svg,
                r#"      <line class="hidden-line" x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>"#,
                p0[0], p0[1], p1[0], p1[1]
            );
        }
        let _ = writeln!(svg, r#"    </g>"#);
    }

    if !visible_segs.is_empty() {
        let mut feat_raw = Vec::new();
        let mut curve_raw = Vec::new();
        for (p0, p1, kind) in visible_segs {
            match kind {
                SegmentKind::Feature => feat_raw.push((p0, p1)),
                SegmentKind::Curve => curve_raw.push((p0, p1)),
            }
        }
        let _ = writeln!(svg, r#"    <g class="visible-lines">"#);
        for (p0, p1) in merge_collinear_2d(&feat_raw) {
            let _ = writeln!(
                svg,
                r#"      <line class="visible-line" x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>"#,
                p0[0], p0[1], p1[0], p1[1]
            );
        }
        for (p0, p1) in merge_collinear_2d(&curve_raw) {
            let _ = writeln!(
                svg,
                r#"      <line class="curve-line" x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>"#,
                p0[0], p0[1], p1[0], p1[1]
            );
        }
        let _ = writeln!(svg, r#"    </g>"#);
    }

    // Red `#C94A38` dx / dy / dz bounding-box dimension callout arrows & labels.
    if let Some((h_name, h_val, v_name, v_val)) = dims {
        write_panel_dimensions(svg, &xform, h_name, h_val, v_name, v_val);
    }

    let _ = writeln!(svg, r#"  </g>"#);
}

#[inline]
fn sample_visibility(
    zbuf: &PanelZBuffer,
    pa: [f64; 3],
    pb: [f64; 3],
    idx: usize,
    total: usize,
) -> bool {
    let t = ((idx as f64) + 0.5) / (total as f64);
    let p = [
        pa[0] + (pb[0] - pa[0]) * t,
        pa[1] + (pb[1] - pa[1]) * t,
        pa[2] + (pb[2] - pa[2]) * t,
    ];
    zbuf.is_point_visible(p)
}

/// Merge connected, collinear 2D line segments to keep output SVG compact and crisp.
fn merge_collinear_2d(segs: &[([f64; 2], [f64; 2])]) -> Vec<([f64; 2], [f64; 2])> {
    if segs.len() <= 1 {
        return segs.to_vec();
    }
    let mut out: Vec<([f64; 2], [f64; 2])> = Vec::with_capacity(segs.len());
    for &(a, b) in segs {
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        if len < 0.15 {
            continue;
        }
        if let Some(last) = out.last_mut() {
            let end_dist_sq = (a[0] - last.1[0]).powi(2) + (a[1] - last.1[1]).powi(2);
            if end_dist_sq < 0.25 {
                let d0 = [last.1[0] - last.0[0], last.1[1] - last.0[1]];
                let d1 = [b[0] - a[0], b[1] - a[1]];
                let l0 = (d0[0] * d0[0] + d0[1] * d0[1]).sqrt();
                let l1 = (d1[0] * d1[0] + d1[1] * d1[1]).sqrt();
                if l0 > 1e-4 && l1 > 1e-4 {
                    let cos_a = (d0[0] * d1[0] + d0[1] * d1[1]) / (l0 * l1);
                    if cos_a > 0.9994 {
                        last.1 = b;
                        continue;
                    }
                }
            }
        }
        out.push((a, b));
    }
    out
}

fn write_panel_dimensions(
    svg: &mut String,
    xf: &OrthoTransform,
    h_name: &str,
    h_val: f64,
    v_name: &str,
    v_val: f64,
) {
    let _ = writeln!(svg, r#"    <g class="dimensions">"#);

    // Horizontal dimension callout below projected geometry
    let span_px_h = xf.proj_max_x - xf.proj_min_x;
    if h_val > 1e-7 && span_px_h >= 6.0 {
        let y_dim = xf.proj_max_y + 24.0;
        let x0 = xf.proj_min_x;
        let x1 = xf.proj_max_x;
        let label = format!("{h_name} = {}", format_dim_value(h_val));

        let _ = writeln!(
            svg,
            r#"      <line class="dim-ext" x1="{x0:.2}" y1="{:.2}" x2="{x0:.2}" y2="{:.2}"/>"#,
            xf.proj_max_y + 4.0,
            y_dim + 5.0
        );
        let _ = writeln!(
            svg,
            r#"      <line class="dim-ext" x1="{x1:.2}" y1="{:.2}" x2="{x1:.2}" y2="{:.2}"/>"#,
            xf.proj_max_y + 4.0,
            y_dim + 5.0
        );
        let _ = writeln!(
            svg,
            r#"      <line class="dim-line" x1="{x0:.2}" y1="{y_dim:.2}" x2="{x1:.2}" y2="{y_dim:.2}"/>"#
        );

        // Crisp vector arrowheads pointing outward to witness lines
        let aw = 6.5_f64.min(span_px_h * 0.35);
        let ah = 2.6;
        let _ = writeln!(
            svg,
            r#"      <polygon class="dim-arrow" points="{x0:.2},{y_dim:.2} {:.2},{:.2} {:.2},{:.2}"/>"#,
            x0 + aw,
            y_dim - ah,
            x0 + aw,
            y_dim + ah
        );
        let _ = writeln!(
            svg,
            r#"      <polygon class="dim-arrow" points="{x1:.2},{y_dim:.2} {:.2},{:.2} {:.2},{:.2}"/>"#,
            x1 - aw,
            y_dim - ah,
            x1 - aw,
            y_dim + ah
        );
        let _ = writeln!(
            svg,
            r#"      <text class="dim-text" x="{:.2}" y="{:.2}" text-anchor="middle">{}</text>"#,
            0.5 * (x0 + x1),
            y_dim + 14.0,
            xml_escape(&label)
        );
    }

    // Vertical dimension callout to the right of projected geometry
    let span_px_v = xf.proj_max_y - xf.proj_min_y;
    if v_val > 1e-7 && span_px_v >= 6.0 {
        let x_dim = xf.proj_max_x + 24.0;
        let y0 = xf.proj_min_y;
        let y1 = xf.proj_max_y;
        let label = format!("{v_name} = {}", format_dim_value(v_val));

        let _ = writeln!(
            svg,
            r#"      <line class="dim-ext" x1="{:.2}" y1="{y0:.2}" x2="{:.2}" y2="{y0:.2}"/>"#,
            xf.proj_max_x + 4.0,
            x_dim + 5.0
        );
        let _ = writeln!(
            svg,
            r#"      <line class="dim-ext" x1="{:.2}" y1="{y1:.2}" x2="{:.2}" y2="{y1:.2}"/>"#,
            xf.proj_max_x + 4.0,
            x_dim + 5.0
        );
        let _ = writeln!(
            svg,
            r#"      <line class="dim-line" x1="{x_dim:.2}" y1="{y0:.2}" x2="{x_dim:.2}" y2="{y1:.2}"/>"#
        );

        let aw = 6.5_f64.min(span_px_v * 0.35);
        let ah = 2.6;
        let _ = writeln!(
            svg,
            r#"      <polygon class="dim-arrow" points="{x_dim:.2},{y0:.2} {:.2},{:.2} {:.2},{:.2}"/>"#,
            x_dim - ah,
            y0 + aw,
            x_dim + ah,
            y0 + aw
        );
        let _ = writeln!(
            svg,
            r#"      <polygon class="dim-arrow" points="{x_dim:.2},{y1:.2} {:.2},{:.2} {:.2},{:.2}"/>"#,
            x_dim - ah,
            y1 - aw,
            x_dim + ah,
            y1 - aw
        );
        let mid_y = 0.5 * (y0 + y1);
        let tx = x_dim + 13.0;
        let _ = writeln!(
            svg,
            r#"      <text class="dim-text" x="{tx:.2}" y="{mid_y:.2}" text-anchor="middle" transform="rotate(-90 {tx:.2} {mid_y:.2})">{}</text>"#,
            xml_escape(&label)
        );
    }

    let _ = writeln!(svg, r#"    </g>"#);
}

#[allow(clippy::too_many_arguments)]
fn write_title_block(
    svg: &mut String,
    items: &[RenderItem],
    bounds: Option<&SceneBounds>,
    options: &BlueprintOptions,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
) {
    let part_count = items
        .iter()
        .filter(|it| it.mesh.is_some() || it.curve.is_some() || !it.edge_polylines.is_empty())
        .count();

    let title = if !options.title.trim().is_empty() {
        options.title.trim().to_string()
    } else {
        items
            .iter()
            .find(|it| !it.name.trim().is_empty())
            .map(|it| {
                if part_count > 1 {
                    format!("{} (+{})", it.name.trim(), part_count - 1)
                } else {
                    it.name.trim().to_string()
                }
            })
            .unwrap_or_else(|| "TECHNICAL BLUEPRINT".to_string())
    };

    let wdh = match bounds {
        Some(b) => {
            let s = b.size();
            format!(
                "{} x {} x {}",
                format_dim_value(s[0]),
                format_dim_value(s[1]),
                format_dim_value(s[2])
            )
        }
        None => "0.00 x 0.00 x 0.00".to_string(),
    };

    let row_y = y + 36.0;
    let col1_x = x + w * 0.28;
    let col2_x = x + w * 0.72;

    let _ = writeln!(svg, r#"  <g id="title-block">"#);
    let _ = writeln!(
        svg,
        r#"    <rect class="tb-box" x="{x:.1}" y="{y:.1}" width="{w:.1}" height="{h:.1}"/>"#
    );
    let _ = writeln!(
        svg,
        r#"    <line class="tb-rule" x1="{x:.1}" y1="{row_y:.1}" x2="{:.1}" y2="{row_y:.1}"/>"#,
        x + w
    );
    let _ = writeln!(
        svg,
        r#"    <line class="tb-rule" x1="{col1_x:.1}" y1="{row_y:.1}" x2="{col1_x:.1}" y2="{:.1}"/>"#,
        y + h
    );
    let _ = writeln!(
        svg,
        r#"    <line class="tb-rule" x1="{col2_x:.1}" y1="{row_y:.1}" x2="{col2_x:.1}" y2="{:.1}"/>"#,
        y + h
    );

    let _ = writeln!(
        svg,
        r#"    <text class="tb-brand" x="{:.1}" y="{:.1}">CEROS NURBS / B-REP</text>"#,
        x + 12.0,
        y + 23.0
    );
    let _ = writeln!(
        svg,
        r#"    <text class="tb-meta" x="{:.1}" y="{:.1}" text-anchor="end">{}</text>"#,
        x + w - 12.0,
        y + 22.0,
        xml_escape(&title)
    );

    // Cell 1: Part Count
    let _ = writeln!(
        svg,
        r#"    <text class="tb-meta" x="{:.1}" y="{:.1}">PARTS</text>"#,
        x + 12.0,
        row_y + 18.0
    );
    let _ = writeln!(
        svg,
        r#"    <text class="tb-val" x="{:.1}" y="{:.1}">{}</text>"#,
        x + 12.0,
        row_y + 36.0,
        part_count
    );

    // Cell 2: Overall W x D x H
    let _ = writeln!(
        svg,
        r#"    <text class="tb-meta" x="{:.1}" y="{:.1}">OVERALL W x D x H</text>"#,
        col1_x + 12.0,
        row_y + 18.0
    );
    let _ = writeln!(
        svg,
        r#"    <text class="tb-val" x="{:.1}" y="{:.1}">{}</text>"#,
        col1_x + 12.0,
        row_y + 36.0,
        xml_escape(&wdh)
    );

    // Cell 3: Projection standard
    let _ = writeln!(
        svg,
        r#"    <text class="tb-meta" x="{:.1}" y="{:.1}">FRAME</text>"#,
        col2_x + 12.0,
        row_y + 18.0
    );
    let _ = writeln!(
        svg,
        r#"    <text class="tb-val" x="{:.1}" y="{:.1}">RHINO Z-UP</text>"#,
        col2_x + 12.0,
        row_y + 36.0
    );

    let _ = writeln!(svg, r#"  </g>"#);
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ceros_core::PolylineData;

    fn make_box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        let faces: [([[f32; 3]; 4], [f32; 3]); 6] = [
            ([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], [0.0, 0.0, 1.0]),
            ([[x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]], [0.0, 0.0, -1.0]),
            ([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], [0.0, -1.0, 0.0]),
            ([[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]], [0.0, 1.0, 0.0]),
            ([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], [1.0, 0.0, 0.0]),
            ([[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]], [-1.0, 0.0, 0.0]),
        ];
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut uvs = Vec::new();
        let mut indices = Vec::new();
        for (fi, (quad, n)) in faces.iter().enumerate() {
            let base = (fi * 4) as u32;
            for p in quad {
                positions.extend_from_slice(p);
                normals.extend_from_slice(n);
                uvs.extend_from_slice(&[0.0, 0.0]);
            }
            indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        MeshData {
            positions,
            normals,
            uvs,
            indices,
        }
    }

    #[test]
    fn empty_scene_blueprint_svg_is_valid_and_clean() {
        let svg = draw_blueprint_svg(&[]);
        assert!(svg.starts_with(r#"<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="900""#));
        assert!(svg.ends_with("</svg>\n"));
        assert!(svg.contains("#FAF9F5"));
        assert!(svg.contains("CEROS NURBS / B-REP"));
        assert!(svg.contains("NO GEOMETRY"));
        assert!(!svg.contains("NaN"));
        assert!(!svg.contains("inf"));
    }

    #[test]
    fn blueprint_svg_renders_visible_and_hidden_dashed_lines_and_dimensions() {
        // Outer housing `[0..40] x [0..30] x [0..25]` enclosing an occluded inner core `[10..30] x [8..22] x [5..20]`
        // plus an explicit B-Rep seam polyline and a free 3D curve.
        let outer = RenderItem::from_mesh(
            "Housing <A&B>",
            make_box_mesh([0.0, 0.0, 0.0], [40.0, 30.0, 25.0]),
            [120, 150, 180],
        )
        .with_edges(vec![vec![[0.0, 0.0, 12.5], [40.0, 0.0, 12.5]]]);

        let inner_cavity = RenderItem::from_mesh(
            "InnerCore",
            make_box_mesh([10.0, 8.0, 5.0], [30.0, 22.0, 20.0]),
            [180, 140, 110],
        );

        let curve = RenderItem::from_curve(
            "RefAxis",
            PolylineData {
                positions: vec![0.0, 15.0, 0.0, 40.0, 15.0, 25.0],
            },
            [40, 40, 40],
        );

        let svg = draw_blueprint_svg(&[outer, inner_cavity, curve]);

        // Standalone 1200x900 SVG structure & CAD palette
        assert!(svg.contains(r#"width="1200" height="900" viewBox="0 0 1200 900""#));
        assert!(svg.contains("#FAF9F5"));
        assert!(svg.contains("#1E242B"));
        assert!(svg.contains("#8C96A4"));
        assert!(svg.contains("stroke-dasharray: 5,4"));
        assert!(svg.contains("#C94A38"));

        // 4 standard engineering panels
        assert!(svg.contains(r#"id="panel-top""#));
        assert!(svg.contains(r#"id="panel-iso""#));
        assert!(svg.contains(r#"id="panel-front""#));
        assert!(svg.contains(r#"id="panel-right""#));

        // Must contain both solid visible lines and occluded hidden dashed lines
        let visible_count = svg.matches(r#"<line class="visible-line""#).count();
        let hidden_count = svg.matches(r#"<line class="hidden-line""#).count();
        let curve_count = svg.matches(r#"<line class="curve-line""#).count();
        let arrow_count = svg.matches(r#"<polygon class="dim-arrow""#).count();

        assert!(
            visible_count >= 16,
            "expected solid visible feature lines across 4 panels, got {visible_count}"
        );
        assert!(
            hidden_count >= 12,
            "expected dashed occluded hidden lines from back edges & inner core, got {hidden_count}"
        );
        assert!(
            curve_count + hidden_count >= 13,
            "expected 3D curve segments rendered"
        );
        assert_eq!(
            arrow_count, 12,
            "expected 6 dimension callouts x 2 arrowheads = 12 red arrows"
        );

        // Dimension callouts (`dx`, `dy`, `dz`) and title block (`CEROS NURBS / B-REP`, part count, WxDxH)
        assert!(svg.contains("dx = 40.00"));
        assert!(svg.contains("dy = 30.00"));
        assert!(svg.contains("dz = 25.00"));
        assert!(svg.contains("40.00 x 30.00 x 25.00"));
        assert!(svg.contains("CEROS NURBS / B-REP"));
        assert!(svg.contains("Housing &lt;A&amp;B&gt; (+2)"));
        assert!(!svg.contains("NaN"));
    }

    #[test]
    fn smooth_cylinder_silhouettes_produce_visible_and_hidden_blueprint_lines() {
        // 32-sided smooth cylinder (adjacent side face normals differ by 11.25 deg < 28 deg crease threshold!),
        // verifying that view-dependent silhouette detection extracts smooth curved outlines.
        let slices = 32usize;
        let r = 5.0f32;
        let h = 12.0f32;
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for k in 0..slices {
            let a = (k as f32) * std::f32::consts::TAU / (slices as f32);
            let (s, c) = a.sin_cos();
            positions.extend_from_slice(&[r * c, r * s, 0.0]);
            positions.extend_from_slice(&[r * c, r * s, h]);
        }
        for k in 0..slices {
            let k1 = (k + 1) % slices;
            let b0 = (k * 2) as u32;
            let t0 = b0 + 1;
            let b1 = (k1 * 2) as u32;
            let t1 = b1 + 1;
            indices.extend_from_slice(&[b0, b1, t1, b0, t1, t0]);
        }
        let cyl = RenderItem::from_mesh(
            "SmoothTube",
            MeshData {
                positions,
                normals: Vec::new(),
                uvs: Vec::new(),
                indices,
            },
            [140, 165, 190],
        );

        let shield = RenderItem::from_mesh(
            "FrontWall",
            make_box_mesh([-6.0, -7.0, 0.0], [0.0, -5.5, 12.0]),
            [180, 180, 180],
        );

        let svg = draw_blueprint_svg(&[cyl, shield]);
        assert!(svg.matches(r#"<line class="visible-line""#).count() > 20);
        assert!(svg.matches(r#"<line class="hidden-line""#).count() > 4);
    }
}
