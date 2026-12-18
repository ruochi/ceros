//! Zero-GPU 2x supersampled studio PNG renderer with Rhino Z-up viewports,
//! 3-point PBR-lite shading, ground-plane grid & contact shadow, SSAO-lite,
//! depth-normal silhouette edges, 3D curves/B-Rep edges, and pure-Rust PNG encoding.

use crate::lint::LintReport;
use ceros_core::{MeshData, PolylineData, Vec3};
use miniz_oxide::deflate::compress_to_vec_zlib;
use serde::{Deserialize, Serialize};
use std::fmt;
use std::str::FromStr;

/// Canonical studio background color (`#F4F3EF`).
pub const STUDIO_BG_SRGB: [u8; 3] = [0xF4, 0xF3, 0xEF];

/// Topological & geometric role of a 3D B-Rep edge for AI diagnostic color/weight coding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeRole {
    /// Sewn crease edge where adjacent outward face normals differ by > ~12° (`2.0px` dark ink).
    Sharp,
    /// Sewn smooth G1/G2 tangent transition edge, e.g. fillet rail (`1.2px` steel blue).
    Tangent,
    /// Periodic closed-surface parameter seam (`0.9px` muted steel blue in topo mode).
    Seam,
    /// Unshared boundary edge of an open shell / hole (`3.5px` electric magenta + end dots).
    Naked,
    /// Non-manifold edge (>= 3 faces) or inconsistent adjacent normal orientation (`3.5px` red-orange).
    NonManifold,
}

/// 3D B-Rep edge polyline annotated with its canonical edge index (`E0..En`) and semantic [`EdgeRole`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TypedEdgePolyline {
    pub edge_index: usize,
    pub role: EdgeRole,
    pub points: Vec<Vec3>,
}

/// 3D B-Rep face interior sample point, outward normal, and multi-azimuth candidate samples for `[F0..Fn]` selector badges.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceLabel3D {
    pub face_index: usize,
    pub point: Vec3,
    pub normal: Vec3,
    #[serde(default)]
    pub candidates: Vec<(Vec3, Vec3)>,
}

/// Detected 3D circular hole, port, or cylinder axis centerline in CAD Z-up coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Centerline3D {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
}

/// Named 3D spatial anchor exported into `.glb` `extras.ceros.anchors` for live 3D-to-2D callouts & dimensions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneAnchor3D {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    pub kind: String,
    pub point: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub point_b: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub owner_id: Option<String>,
}

/// Visual rendering & AI diagnostic style mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum RenderStyle {
    /// Human presentation 3-point GGX PBR studio render on `#F4F3EF` (classic default).
    #[default]
    Studio,
    /// 2x2 4-in-1 AI Diagnostic Master Sheet (default `1920x1440`):
    /// `[A] Ortho Rulers & Part IDs` | `[B] Topo Semantic Edges + UV/Wire + Backfaces`
    /// `[C] NURBS Zebra Curvature`   | `[D] X-Ray Lint + Section + Defect Zoom Crops`
    Diag,
    /// Topology, NURBS UV isocurves / triangle mesh, semantic edge colors, & front/backface normal check.
    Topo,
    /// High-contrast Rhino `_Zebra` analytical reflection stripe curvature continuity analysis.
    Zebra,
    /// Calibrated millimeter border rulers, coordinate grid, `Z=0` datum, RGB triad, & `[P1..Pn]` IDs.
    Ruler,
    /// Semi-transparent X-ray + dashed hidden internal edges + `LintReport` markers & 4x defect zoom crops.
    Xray,
    /// Mechanical cross-section tomography (`45°/135°` part-colored hatching + red overlap interference).
    Section,
    /// Set-of-Mark B-Rep index map stamping visible `[F0..Fn]` face & `[E0..En]` canonical edge tags.
    Selectors,
}

impl RenderStyle {
    pub fn label(self) -> &'static str {
        match self {
            Self::Studio => "STUDIO",
            Self::Diag => "DIAG 2x2",
            Self::Topo => "TOPO+UV",
            Self::Zebra => "ZEBRA",
            Self::Ruler => "RULER",
            Self::Xray => "XRAY+LINT",
            Self::Section => "SECTION",
            Self::Selectors => "SELECTORS",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "studio" | "shaded" | "pbr" | "default" => Some(Self::Studio),
            "diag" | "diagnostic" | "debug" | "pack" | "2x2" | "auto_debug" => Some(Self::Diag),
            "topo" | "topology" | "uv" | "wire" | "wireframe" | "mesh" | "normals" => {
                Some(Self::Topo)
            }
            "zebra" | "stripes" | "curvature" => Some(Self::Zebra),
            "ruler" | "rulers" | "ortho" | "measure" | "grid" => Some(Self::Ruler),
            "xray" | "x-ray" | "lint" | "interference" | "ghost" => Some(Self::Xray),
            "section" | "cut" | "slice" | "hatch" | "tomography" => Some(Self::Section),
            "selectors" | "selector" | "ids" | "faces" | "edges" | "som" => Some(Self::Selectors),
            _ => None,
        }
    }

    /// Recommended default output dimensions `(width, height)` when caller leaves size unspecified.
    pub fn default_dimensions(self, view: ViewKind) -> (u32, u32) {
        match self {
            Self::Diag => (1920, 1440),
            _ if view == ViewKind::Quad => (1280, 960),
            _ => (1024, 768),
        }
    }
}

impl fmt::Display for RenderStyle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Studio => "studio",
            Self::Diag => "diag",
            Self::Topo => "topo",
            Self::Zebra => "zebra",
            Self::Ruler => "ruler",
            Self::Xray => "xray",
            Self::Section => "section",
            Self::Selectors => "selectors",
        })
    }
}

impl FromStr for RenderStyle {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s).ok_or_else(|| {
            format!(
                "unknown render style '{s}'; expected studio, diag, topo, zebra, ruler, xray, section, or selectors"
            )
        })
    }
}

/// Self-contained renderable & exportable scene item in Rhino's Z-up coordinate frame (`+Z` is up).
#[derive(Debug, Clone)]
pub struct RenderItem {
    pub id: String,
    pub name: String,
    pub layer: Option<String>,
    pub color: [u8; 3],
    pub metallic: f32,
    pub roughness: f32,
    pub closed_solid: bool,
    pub mesh: Option<MeshData>,
    pub curve: Option<PolylineData>,
    pub edge_polylines: Vec<Vec<Vec3>>,
    pub typed_edges: Vec<TypedEdgePolyline>,
    pub uv_polylines: Vec<Vec<Vec3>>,
    pub face_labels: Vec<FaceLabel3D>,
    /// Per-vertex `[mean_H, gauss_K]` analytical NURBS curvatures (`mesh.vertex_count() * 2`).
    pub curvatures: Vec<f32>,
    /// NURBS control polygon net polylines in CAD Z-up space.
    pub control_cages: Vec<Vec<Vec3>>,
    /// Weighted NURBS control points `[x, y, z, weight]` in CAD Z-up space.
    pub control_points: Vec<[f64; 4]>,
    /// Detected circular hole / port / pipe centerlines `(a, b, radius)`.
    pub centerlines: Vec<Centerline3D>,
}

impl Default for RenderItem {
    fn default() -> Self {
        Self {
            id: String::new(),
            name: String::new(),
            layer: None,
            color: [148, 168, 190],
            metallic: 0.12,
            roughness: 0.42,
            closed_solid: false,
            mesh: None,
            curve: None,
            edge_polylines: Vec::new(),
            typed_edges: Vec::new(),
            uv_polylines: Vec::new(),
            face_labels: Vec::new(),
            curvatures: Vec::new(),
            control_cages: Vec::new(),
            control_points: Vec::new(),
            centerlines: Vec::new(),
        }
    }
}

impl RenderItem {
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        Self {
            id: name.clone(),
            name,
            ..Self::default()
        }
    }

    pub fn from_mesh(name: impl Into<String>, mesh: MeshData, color: [u8; 3]) -> Self {
        let name = name.into();
        Self {
            id: name.clone(),
            name,
            color,
            mesh: Some(mesh),
            ..Self::default()
        }
    }

    pub fn from_curve(name: impl Into<String>, curve: PolylineData, color: [u8; 3]) -> Self {
        let name = name.into();
        Self {
            id: name.clone(),
            name,
            color,
            curve: Some(curve),
            ..Self::default()
        }
    }

    pub fn with_id(mut self, id: impl Into<String>) -> Self {
        self.id = id.into();
        self
    }

    pub fn with_layer(mut self, layer: Option<String>) -> Self {
        self.layer = layer;
        self
    }

    pub fn with_color(mut self, color: [u8; 3]) -> Self {
        self.color = color;
        self
    }

    pub fn with_material(mut self, metallic: f32, roughness: f32) -> Self {
        self.metallic = metallic;
        self.roughness = roughness;
        self
    }

    pub fn with_edges(mut self, edge_polylines: Vec<Vec<Vec3>>) -> Self {
        self.edge_polylines = edge_polylines;
        self
    }

    pub fn with_diagnostics(
        mut self,
        closed_solid: bool,
        typed_edges: Vec<TypedEdgePolyline>,
        uv_polylines: Vec<Vec<Vec3>>,
        face_labels: Vec<FaceLabel3D>,
    ) -> Self {
        self.closed_solid = closed_solid;
        self.typed_edges = typed_edges;
        self.uv_polylines = uv_polylines;
        self.face_labels = face_labels;
        self
    }
}

/// Rhino Z-up CAD viewport preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum ViewKind {
    /// Perspective camera (default orbit azimuth 35 deg, elevation 25 deg, vertical FOV 32 deg).
    Perspective,
    /// Plan view from `+Z` looking toward `-Z` (`XY` plane: `+X` right, `+Y` up).
    Top,
    /// Rhino Front elevation from `-Y` looking toward `+Y` (`XZ` plane: `+X` right, `+Z` up).
    Front,
    /// Rhino Right elevation from `+X` looking toward `-X` (`YZ` plane: `+Y` right, `+Z` up).
    Right,
    /// Orthographic front-right-top isometric projection.
    Iso,
    /// 2x2 contact sheet: Top-Left = `Top`, Top-Right = `Perspective`,
    /// Bottom-Left = `Front`, Bottom-Right = `Right`.
    #[default]
    Quad,
}

impl ViewKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Perspective => "PERSPECTIVE",
            Self::Top => "TOP",
            Self::Front => "FRONT",
            Self::Right => "RIGHT",
            Self::Iso => "ISO",
            Self::Quad => "QUAD",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "perspective" | "persp" => Some(Self::Perspective),
            "top" | "plan" => Some(Self::Top),
            "front" => Some(Self::Front),
            "right" | "side" => Some(Self::Right),
            "iso" | "isometric" => Some(Self::Iso),
            "quad" | "all" | "4view" | "four" => Some(Self::Quad),
            _ => None,
        }
    }
}

impl fmt::Display for ViewKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Perspective => "perspective",
            Self::Top => "top",
            Self::Front => "front",
            Self::Right => "right",
            Self::Iso => "iso",
            Self::Quad => "quad",
        })
    }
}

impl FromStr for ViewKind {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s).ok_or_else(|| {
            format!(
                "unknown view '{s}'; expected perspective, top, front, right, iso, or quad"
            )
        })
    }
}

/// Configuration for the studio & AI diagnostic PNG renderer.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub view: ViewKind,
    #[serde(default)]
    pub style: RenderStyle,
    pub background: [u8; 3],
    /// Per-side viewport margin fraction (default `0.14` = 14% padding).
    pub padding: f64,
    /// Orbit azimuth in degrees measured from `-Y` (Front) toward `+X` (Right); default `35.0`.
    pub azimuth_deg: f64,
    /// Orbit elevation above the XY plane in degrees; default `25.0`.
    pub elevation_deg: f64,
    /// Vertical field of view in degrees for `ViewKind::Perspective`; default `32.0`.
    pub fov_deg: f64,
    pub show_grid: bool,
    pub show_edges: bool,
    pub show_labels: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 1024,
            height: 768,
            view: ViewKind::Quad,
            style: RenderStyle::Studio,
            background: STUDIO_BG_SRGB,
            padding: 0.14,
            azimuth_deg: 35.0,
            elevation_deg: 25.0,
            fov_deg: 32.0,
            show_grid: true,
            show_edges: true,
            show_labels: true,
        }
    }
}

/// Render `items` into a studio-shaded PNG image with default framing options for `view`.
pub fn render_png(items: &[RenderItem], view: ViewKind, width: u32, height: u32) -> Vec<u8> {
    let options = RenderOptions {
        width,
        height,
        view,
        ..RenderOptions::default()
    };
    render_scene_png(items, &options)
}

/// Render `items` with an explicit [`RenderStyle`] and optional [`LintReport`] overlay.
pub fn render_styled_png(
    items: &[RenderItem],
    view: ViewKind,
    style: RenderStyle,
    width: u32,
    height: u32,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    let options = RenderOptions {
        width,
        height,
        view,
        style,
        ..RenderOptions::default()
    };
    render_scene_png_with_lint(items, &options, lint)
}

/// Render `items` into a 2x2 supersampled PNG byte vector (dispatching on `options.style`).
pub fn render_scene_png(items: &[RenderItem], options: &RenderOptions) -> Vec<u8> {
    render_scene_png_with_lint(items, options, None)
}

/// Render `items` into a 2x2 supersampled PNG byte vector with optional [`LintReport`] markers.
pub fn render_scene_png_with_lint(
    items: &[RenderItem],
    options: &RenderOptions,
    lint: Option<&LintReport>,
) -> Vec<u8> {
    if options.style != RenderStyle::Studio {
        return crate::diag_render::render_diagnostic_png(items, options, lint);
    }
    let out_w = options.width.max(16) as usize;
    let out_h = options.height.max(16) as usize;
    let ss_w = out_w * 2;
    let ss_h = out_h * 2;

    let mut gbuf = GBuffer::new(ss_w, ss_h, options.background);
    let bounds = SceneBounds::from_items(items);
    let points = collect_scene_points(items);

    match options.view {
        ViewKind::Quad => {
            let mid_x = ss_w / 2;
            let mid_y = ss_h / 2;
            let panels = [
                (
                    ViewKind::Top,
                    ViewportRect {
                        x0: 0,
                        y0: 0,
                        w: mid_x,
                        h: mid_y,
                    },
                ),
                (
                    ViewKind::Perspective,
                    ViewportRect {
                        x0: mid_x,
                        y0: 0,
                        w: ss_w - mid_x,
                        h: mid_y,
                    },
                ),
                (
                    ViewKind::Front,
                    ViewportRect {
                        x0: 0,
                        y0: mid_y,
                        w: mid_x,
                        h: ss_h - mid_y,
                    },
                ),
                (
                    ViewKind::Right,
                    ViewportRect {
                        x0: mid_x,
                        y0: mid_y,
                        w: ss_w - mid_x,
                        h: ss_h - mid_y,
                    },
                ),
            ];
            for (panel_view, vp) in panels {
                render_single_viewport(items, &points, bounds.as_ref(), panel_view, vp, options, &mut gbuf);
            }
        }
        single => {
            let vp = ViewportRect {
                x0: 0,
                y0: 0,
                w: ss_w,
                h: ss_h,
            };
            render_single_viewport(items, &points, bounds.as_ref(), single, vp, options, &mut gbuf);
        }
    }

    // 2x2 SSAA box-filter resolve into output RGB buffer.
    let mut rgb = downsample_2x2(&gbuf.color, ss_w, ss_h, out_w, out_h);

    // Draw crisp 1px panel dividers and bitmap HUD labels at native output resolution.
    if options.view == ViewKind::Quad {
        let div_x = out_w / 2;
        let div_y = out_h / 2;
        let div_color = [0xCF, 0xCC, 0xC4];
        for y in 0..out_h {
            set_rgb(&mut rgb, out_w, out_h, div_x, y, div_color);
        }
        for x in 0..out_w {
            set_rgb(&mut rgb, out_w, out_h, x, div_y, div_color);
        }

        if options.show_labels {
            let dim_str = format_bounds_dims(bounds.as_ref());
            let panels = [
                (ViewKind::Top, 0, 0, div_x, div_y),
                (ViewKind::Perspective, div_x + 1, 0, out_w - div_x - 1, div_y),
                (ViewKind::Front, 0, div_y + 1, div_x, out_h - div_y - 1),
                (
                    ViewKind::Right,
                    div_x + 1,
                    div_y + 1,
                    out_w - div_x - 1,
                    out_h - div_y - 1,
                ),
            ];
            for (vkind, px, py, pw, ph) in panels {
                let text = format!("{}  {}", vkind.label(), dim_str);
                stamp_hud_label(&mut rgb, out_w, out_h, px, py, pw, ph, &text);
            }
        }
    } else if options.show_labels {
        let dim_str = format_bounds_dims(bounds.as_ref());
        let text = format!("{}  {}", options.view.label(), dim_str);
        stamp_hud_label(&mut rgb, out_w, out_h, 0, 0, out_w, out_h, &text);
    }

    encode_png_rgb(out_w as u32, out_h as u32, &rgb)
}

// ============================================================================
// Shared Geometry / Bounds / Color Helpers (reused by svg.rs & export_mesh.rs)
// ============================================================================

#[derive(Debug, Clone, Copy)]
pub(crate) struct SceneBounds {
    pub min: Vec3,
    pub max: Vec3,
}

impl SceneBounds {
    pub(crate) fn from_items(items: &[RenderItem]) -> Option<Self> {
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut found = false;

        let mut include = |p: Vec3| {
            if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
                found = true;
            }
        };

        for item in items {
            if let Some(mesh) = &item.mesh {
                for chunk in mesh.positions.chunks_exact(3) {
                    include([chunk[0] as f64, chunk[1] as f64, chunk[2] as f64]);
                }
            }
            if let Some(curve) = &item.curve {
                for chunk in curve.positions.chunks_exact(3) {
                    include([chunk[0] as f64, chunk[1] as f64, chunk[2] as f64]);
                }
            }
            for poly in &item.edge_polylines {
                for &pt in poly {
                    include(pt);
                }
            }
        }

        if found {
            Some(Self { min, max })
        } else {
            None
        }
    }

    #[inline]
    pub(crate) fn center(&self) -> Vec3 {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    #[inline]
    pub(crate) fn size(&self) -> Vec3 {
        [
            (self.max[0] - self.min[0]).max(0.0),
            (self.max[1] - self.min[1]).max(0.0),
            (self.max[2] - self.min[2]).max(0.0),
        ]
    }

    #[inline]
    pub(crate) fn diagonal(&self) -> f64 {
        let s = self.size();
        (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt()
    }
}

pub(crate) fn collect_scene_points(items: &[RenderItem]) -> Vec<Vec3> {
    let mut pts = Vec::new();
    for item in items {
        if let Some(mesh) = &item.mesh {
            pts.reserve(mesh.positions.len() / 3);
            for c in mesh.positions.chunks_exact(3) {
                let p = [c[0] as f64, c[1] as f64, c[2] as f64];
                if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                    pts.push(p);
                }
            }
        }
        if let Some(curve) = &item.curve {
            for c in curve.positions.chunks_exact(3) {
                let p = [c[0] as f64, c[1] as f64, c[2] as f64];
                if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                    pts.push(p);
                }
            }
        }
        for poly in &item.edge_polylines {
            for &p in poly {
                if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
                    pts.push(p);
                }
            }
        }
    }
    pts
}

#[inline]
pub(crate) fn v3_add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub(crate) fn v3_sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub(crate) fn v3_scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub(crate) fn v3_dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub(crate) fn v3_cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub(crate) fn v3_len(a: Vec3) -> f64 {
    v3_dot(a, a).sqrt()
}

#[inline]
pub(crate) fn v3_normalize(a: Vec3) -> Vec3 {
    let l = v3_len(a);
    if l < 1e-12 {
        [0.0, 0.0, 0.0]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

#[inline]
pub(crate) fn srgb_u8_to_linear(c: u8) -> f32 {
    let s = (c as f32) / 255.0;
    if s <= 0.04045 {
        s / 12.92
    } else {
        ((s + 0.055) / 1.055).powf(2.4)
    }
}

#[inline]
pub(crate) fn linear_to_srgb_u8(v: f32) -> u8 {
    let c = v.clamp(0.0, 1.0);
    let s = if c <= 0.0031308 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    };
    (s.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
}

/// Ensure valid unit vertex normals exist for a `MeshData` (computing smooth area-weighted normals when absent).
pub(crate) fn compute_or_validate_normals(mesh: &MeshData) -> Vec<[f32; 3]> {
    let nv = mesh.vertex_count();
    if nv == 0 {
        return Vec::new();
    }
    if mesh.normals.len() == nv * 3 {
        let mut valid_any = false;
        let mut out = Vec::with_capacity(nv);
        for c in mesh.normals.chunks_exact(3) {
            let (nx, ny, nz) = (c[0], c[1], c[2]);
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            if len > 1e-6 && len.is_finite() {
                valid_any = true;
                out.push([nx / len, ny / len, nz / len]);
            } else {
                out.push([0.0, 0.0, 0.0]);
            }
        }
        if valid_any {
            // Fill any isolated zero normals with +Z fallback.
            for n in &mut out {
                if n[0] == 0.0 && n[1] == 0.0 && n[2] == 0.0 {
                    *n = [0.0, 0.0, 1.0];
                }
            }
            return out;
        }
    }

    let mut acc = vec![[0.0f64; 3]; nv];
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
        let fn_raw = v3_cross(v3_sub(p1, p0), v3_sub(p2, p0));
        for &idx in &[i0, i1, i2] {
            acc[idx][0] += fn_raw[0];
            acc[idx][1] += fn_raw[1];
            acc[idx][2] += fn_raw[2];
        }
    }

    acc.into_iter()
        .map(|n| {
            let u = v3_normalize(n);
            if u[0] == 0.0 && u[1] == 0.0 && u[2] == 0.0 {
                [0.0, 0.0, 1.0]
            } else {
                [u[0] as f32, u[1] as f32, u[2] as f32]
            }
        })
        .collect()
}

pub(crate) fn format_dim_value(v: f64) -> String {
    let v = if v.abs() < 1e-9 { 0.0 } else { v };
    if v > 0.0 && v < 0.01 {
        format!("{v:.4}")
    } else {
        format!("{v:.2}")
    }
}

fn format_bounds_dims(bounds: Option<&SceneBounds>) -> String {
    match bounds {
        Some(b) => {
            let s = b.size();
            format!(
                "{} x {} x {}",
                format_dim_value(s[0]),
                format_dim_value(s[1]),
                format_dim_value(s[2])
            )
        }
        None => "EMPTY".to_string(),
    }
}

// ============================================================================
// Camera Basis & Framing (Rhino Z-up)
// ============================================================================

#[derive(Debug, Clone, Copy)]
pub(crate) struct ViewportRect {
    pub x0: usize,
    pub y0: usize,
    pub w: usize,
    pub h: usize,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Camera {
    /// Right vector in world space (`+u` = screen right).
    pub u: Vec3,
    /// Up vector in world space (`+v` = screen up).
    pub v: Vec3,
    /// Backward vector in world space (`+w` points from target toward eye; view ray is `-w`).
    pub w: Vec3,
    pub target: Vec3,
    pub eye: Vec3,
    pub dist: f64,
    pub is_perspective: bool,
    pub tan_half_fov: f64,
    pub aspect: f64,
    pub ortho_half_w: f64,
    pub ortho_half_h: f64,
    pub z_near: f64,
}

pub(crate) fn camera_basis_for_view(
    view: ViewKind,
    azimuth_deg: f64,
    elevation_deg: f64,
) -> (Vec3, Vec3, Vec3) {
    match view {
        ViewKind::Top => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ViewKind::Front => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
        ViewKind::Right => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        ViewKind::Iso => {
            let inv_s3 = 1.0 / 3.0_f64.sqrt();
            let w = [inv_s3, -inv_s3, inv_s3];
            let u = v3_normalize(v3_cross([0.0, 0.0, 1.0], w));
            let v = v3_cross(w, u);
            (u, v, w)
        }
        ViewKind::Perspective | ViewKind::Quad => {
            let az = azimuth_deg.to_radians();
            let el = elevation_deg.clamp(-89.5, 89.5).to_radians();
            let (sin_az, cos_az) = az.sin_cos();
            let (sin_el, cos_el) = el.sin_cos();
            let w = v3_normalize([cos_el * sin_az, -cos_el * cos_az, sin_el]);
            let u = v3_normalize(v3_cross([0.0, 0.0, 1.0], w));
            let v = v3_normalize(v3_cross(w, u));
            (u, v, w)
        }
    }
}

impl Camera {
    pub(crate) fn auto_frame(
        view: ViewKind,
        points: &[Vec3],
        bounds: Option<&SceneBounds>,
        vp: ViewportRect,
        options: &RenderOptions,
    ) -> Self {
        let (u, v, w) = camera_basis_for_view(view, options.azimuth_deg, options.elevation_deg);
        let aspect = (vp.w.max(1) as f64) / (vp.h.max(1) as f64);
        let is_perspective = view == ViewKind::Perspective;
        let fov_rad = options.fov_deg.clamp(10.0, 110.0).to_radians();
        let tan_half_fov = (0.5 * fov_rad).tan();
        let pad = options.padding.clamp(0.02, 0.42);
        let usable = (1.0 - 2.0 * pad).max(0.16);

        let Some(b) = bounds else {
            let target = [0.0, 0.0, 0.0];
            let dist = 10.0;
            let eye = v3_add(target, v3_scale(w, dist));
            return Self {
                u,
                v,
                w,
                target,
                eye,
                dist,
                is_perspective,
                tan_half_fov,
                aspect,
                ortho_half_w: 5.0 * aspect,
                ortho_half_h: 5.0,
                z_near: 0.1,
            };
        };

        let mut target = b.center();
        let min_span = (b.diagonal() * 0.05).max(1e-2);

        if !is_perspective {
            let mut min_x = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            let mut min_z = f64::INFINITY;
            let mut max_z = f64::NEG_INFINITY;

            for &p in points {
                let rel = v3_sub(p, target);
                let cx = v3_dot(rel, u);
                let cy = v3_dot(rel, v);
                let cz = v3_dot(rel, w);
                min_x = min_x.min(cx);
                max_x = max_x.max(cx);
                min_y = min_y.min(cy);
                max_y = max_y.max(cy);
                min_z = min_z.min(cz);
                max_z = max_z.max(cz);
            }

            // Center projected 2D bounding box in viewport.
            let mid_x = 0.5 * (min_x + max_x);
            let mid_y = 0.5 * (min_y + max_y);
            target = v3_add(target, v3_add(v3_scale(u, mid_x), v3_scale(v, mid_y)));

            let span_x = (max_x - min_x).max(min_span);
            let span_y = (max_y - min_y).max(min_span);
            let req_half_h_from_y = (0.5 * span_y) / usable;
            let req_half_h_from_x = (0.5 * span_x) / (usable * aspect);
            let ortho_half_h = req_half_h_from_y.max(req_half_h_from_x);
            let ortho_half_w = ortho_half_h * aspect;

            let depth_span = (max_z - min_z).max(min_span);
            let dist = max_z + depth_span * 2.0 + 1.0;
            let eye = v3_add(target, v3_scale(w, dist));
            let z_near = ((dist - max_z) - depth_span * 0.5).max(1e-3);

            Self {
                u,
                v,
                w,
                target,
                eye,
                dist,
                is_perspective: false,
                tan_half_fov,
                aspect,
                ortho_half_w,
                ortho_half_h,
                z_near,
            }
        } else {
            // Two-pass perspective framing so projected NDC bbox is centered with exact 14% padding.
            let compute_dist = |tgt: Vec3| -> (f64, f64, f64) {
                let mut req_dist = min_span / (usable * tan_half_fov);
                let mut min_cz = f64::INFINITY;
                let mut max_cz = f64::NEG_INFINITY;
                for &p in points {
                    let rel = v3_sub(p, tgt);
                    let cx = v3_dot(rel, u);
                    let cy = v3_dot(rel, v);
                    let cz = v3_dot(rel, w);
                    min_cz = min_cz.min(cz);
                    max_cz = max_cz.max(cz);
                    let d_y = cz + cy.abs() / (usable * tan_half_fov);
                    let d_x = cz + cx.abs() / (usable * tan_half_fov * aspect);
                    req_dist = req_dist.max(d_y).max(d_x);
                }
                req_dist = req_dist.max(max_cz + min_span * 0.5);
                (req_dist, min_cz, max_cz)
            };

            let (dist0, _, _) = compute_dist(target);
            let eye0 = v3_add(target, v3_scale(w, dist0));
            let mut min_nx = f64::INFINITY;
            let mut max_nx = f64::NEG_INFINITY;
            let mut min_ny = f64::INFINITY;
            let mut max_ny = f64::NEG_INFINITY;
            for &p in points {
                let rel = v3_sub(p, eye0);
                let zc = (-v3_dot(rel, w)).max(1e-4);
                let nx = v3_dot(rel, u) / (zc * tan_half_fov * aspect);
                let ny = v3_dot(rel, v) / (zc * tan_half_fov);
                min_nx = min_nx.min(nx);
                max_nx = max_nx.max(nx);
                min_ny = min_ny.min(ny);
                max_ny = max_ny.max(ny);
            }
            if min_nx.is_finite() && min_ny.is_finite() {
                let shift_x = 0.5 * (min_nx + max_nx) * dist0 * tan_half_fov * aspect;
                let shift_y = 0.5 * (min_ny + max_ny) * dist0 * tan_half_fov;
                target = v3_add(target, v3_add(v3_scale(u, shift_x), v3_scale(v, shift_y)));
            }

            let (dist, _min_cz, max_cz) = compute_dist(target);
            let eye = v3_add(target, v3_scale(w, dist));
            let z_near = ((dist - max_cz) * 0.35).max(1e-4);

            Self {
                u,
                v,
                w,
                target,
                eye,
                dist,
                is_perspective: true,
                tan_half_fov,
                aspect,
                ortho_half_w: 1.0,
                ortho_half_h: 1.0,
                z_near,
            }
        }
    }

    /// Transform world point `p` into camera space `(cx, cy, z_cam)`, where `z_cam > 0` increases away from eye.
    #[inline]
    pub(crate) fn world_to_cam(&self, p: Vec3) -> [f64; 3] {
        if self.is_perspective {
            let rel = v3_sub(p, self.eye);
            [v3_dot(rel, self.u), v3_dot(rel, self.v), -v3_dot(rel, self.w)]
        } else {
            let rel = v3_sub(p, self.target);
            [
                v3_dot(rel, self.u),
                v3_dot(rel, self.v),
                self.dist - v3_dot(rel, self.w),
            ]
        }
    }

    #[inline]
    pub(crate) fn world_normal_to_cam(&self, n: Vec3) -> [f32; 3] {
        [
            v3_dot(n, self.u) as f32,
            v3_dot(n, self.v) as f32,
            v3_dot(n, self.w) as f32,
        ]
    }

    /// Project camera-space point `(cx, cy, z_cam)` to SSAA screen pixel coordinates `(sx, sy)`.
    #[inline]
    pub(crate) fn cam_to_screen(&self, cam: [f64; 3], vp: ViewportRect) -> [f64; 2] {
        let (ndc_x, ndc_y) = if self.is_perspective {
            let denom_y = cam[2] * self.tan_half_fov;
            (cam[0] / (denom_y * self.aspect), cam[1] / denom_y)
        } else {
            (cam[0] / self.ortho_half_w, cam[1] / self.ortho_half_h)
        };
        let sx = (vp.x0 as f64) + (ndc_x * 0.5 + 0.5) * (vp.w as f64);
        let sy = (vp.y0 as f64) + (0.5 - ndc_y * 0.5) * (vp.h as f64);
        [sx, sy]
    }

    /// Construct a world-space ray `(origin, unit_dir)` through pixel center `(px, py)`.
    #[inline]
    fn screen_ray(&self, px: f64, py: f64, vp: ViewportRect) -> (Vec3, Vec3) {
        let ndc_x = ((px - vp.x0 as f64) / (vp.w as f64)) * 2.0 - 1.0;
        let ndc_y = 1.0 - ((py - vp.y0 as f64) / (vp.h as f64)) * 2.0;
        if self.is_perspective {
            let rx = ndc_x * self.tan_half_fov * self.aspect;
            let ry = ndc_y * self.tan_half_fov;
            let dir = v3_normalize(v3_add(
                v3_add(v3_scale(self.u, rx), v3_scale(self.v, ry)),
                v3_scale(self.w, -1.0),
            ));
            (self.eye, dir)
        } else {
            let ox = ndc_x * self.ortho_half_w;
            let oy = ndc_y * self.ortho_half_h;
            let origin = v3_add(
                self.eye,
                v3_add(v3_scale(self.u, ox), v3_scale(self.v, oy)),
            );
            (origin, v3_scale(self.w, -1.0))
        }
    }
}

// ============================================================================
// Internal SSAA G-Buffer & Rasterization Pipeline
// ============================================================================

pub(crate) struct GBuffer {
    pub(crate) w: usize,
    pub(crate) color: Vec<[u8; 3]>,
    pub(crate) depth: Vec<f32>,
    pub(crate) normal: Vec<[f32; 3]>,
    pub(crate) obj_id: Vec<u32>,
}

impl GBuffer {
    pub(crate) fn new(w: usize, h: usize, bg: [u8; 3]) -> Self {
        let n = w * h;
        Self {
            w,
            color: vec![bg; n],
            depth: vec![f32::INFINITY; n],
            normal: vec![[0.0, 0.0, 1.0]; n],
            obj_id: vec![0; n],
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct ClipVertex {
    pub(crate) cam: [f64; 3],
    pub(crate) norm_cam: [f32; 3],
    pub(crate) norm_world: [f32; 3],
}

pub(crate) fn clip_triangle_near(verts: [ClipVertex; 3], z_near: f64) -> ([ClipVertex; 4], usize) {
    let mut out = [verts[0]; 4];
    let mut count = 0usize;

    for i in 0..3 {
        let curr = verts[i];
        let next = verts[(i + 1) % 3];
        let curr_in = curr.cam[2] >= z_near;
        let next_in = next.cam[2] >= z_near;

        if curr_in {
            out[count] = curr;
            count += 1;
        }
        if curr_in != next_in {
            let dz = next.cam[2] - curr.cam[2];
            let t = if dz.abs() > 1e-12 {
                ((z_near - curr.cam[2]) / dz).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let tf = t as f32;
            out[count] = ClipVertex {
                cam: [
                    curr.cam[0] + (next.cam[0] - curr.cam[0]) * t,
                    curr.cam[1] + (next.cam[1] - curr.cam[1]) * t,
                    z_near,
                ],
                norm_cam: [
                    curr.norm_cam[0] + (next.norm_cam[0] - curr.norm_cam[0]) * tf,
                    curr.norm_cam[1] + (next.norm_cam[1] - curr.norm_cam[1]) * tf,
                    curr.norm_cam[2] + (next.norm_cam[2] - curr.norm_cam[2]) * tf,
                ],
                norm_world: [
                    curr.norm_world[0] + (next.norm_world[0] - curr.norm_world[0]) * tf,
                    curr.norm_world[1] + (next.norm_world[1] - curr.norm_world[1]) * tf,
                    curr.norm_world[2] + (next.norm_world[2] - curr.norm_world[2]) * tf,
                ],
            };
            count += 1;
        }
    }

    (out, count)
}

#[derive(Clone, Copy)]
struct MaterialParams {
    base_linear: [f32; 3],
    metallic: f32,
    roughness: f32,
    obj_id: u32,
}

fn render_single_viewport(
    items: &[RenderItem],
    points: &[Vec3],
    bounds: Option<&SceneBounds>,
    view: ViewKind,
    vp: ViewportRect,
    options: &RenderOptions,
    gbuf: &mut GBuffer,
) {
    if vp.w == 0 || vp.h == 0 {
        return;
    }

    let cam = Camera::auto_frame(view, points, bounds, vp, options);

    // 1. Rasterize all meshes with studio 3-point PBR-lite + hemisphere ambient shading.
    for (item_idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }
        let normals = compute_or_validate_normals(mesh);
        let mat = MaterialParams {
            base_linear: [
                srgb_u8_to_linear(item.color[0]),
                srgb_u8_to_linear(item.color[1]),
                srgb_u8_to_linear(item.color[2]),
            ],
            metallic: item.metallic.clamp(0.0, 1.0),
            roughness: item.roughness.clamp(0.08, 1.0),
            obj_id: (item_idx + 1) as u32,
        };

        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let raw = [i0, i1, i2].map(|idx| {
                let p = [
                    mesh.positions[idx * 3] as f64,
                    mesh.positions[idx * 3 + 1] as f64,
                    mesh.positions[idx * 3 + 2] as f64,
                ];
                let nw = normals[idx];
                let nw64 = [nw[0] as f64, nw[1] as f64, nw[2] as f64];
                ClipVertex {
                    cam: cam.world_to_cam(p),
                    norm_cam: cam.world_normal_to_cam(nw64),
                    norm_world: nw,
                }
            });

            if cam.is_perspective {
                let (clipped, n_verts) = clip_triangle_near(raw, cam.z_near);
                if n_verts >= 3 {
                    rasterize_triangle(
                        &cam,
                        vp,
                        [clipped[0], clipped[1], clipped[2]],
                        mat,
                        gbuf,
                    );
                }
                if n_verts == 4 {
                    rasterize_triangle(
                        &cam,
                        vp,
                        [clipped[0], clipped[2], clipped[3]],
                        mat,
                        gbuf,
                    );
                }
            } else {
                rasterize_triangle(&cam, vp, raw, mat, gbuf);
            }
        }
    }

    // 2. Render subtle studio ground grid + soft contact shadow in 3D views (`Perspective` & `Iso`).
    if options.show_grid && matches!(view, ViewKind::Perspective | ViewKind::Iso) {
        if let Some(b) = bounds {
            render_ground_grid_and_shadow(items, b, &cam, vp, options.background, gbuf);
        }
    }

    // 3. Screen-space cavity / SSAO-lite pass over foreground mesh pixels.
    if let Some(b) = bounds {
        apply_ssao_lite(vp, &cam, b, gbuf);
    }

    // 4. Depth-normal & object-ID silhouette / crease contour ink pass.
    if options.show_edges {
        if let Some(b) = bounds {
            apply_silhouette_edges(vp, b, gbuf);
        }
    }

    // 5. Explicit B-Rep feature `edge_polylines` and free 3D `curve` polylines.
    let depth_span = bounds
        .map(|b| b.diagonal().max(1e-2))
        .unwrap_or(1.0);
    let edge_bias = (0.0025 * depth_span) as f32;
    let curve_bias = (0.004 * depth_span) as f32;

    for item in items {
        if options.show_edges {
            let edge_ink = [34, 40, 48];
            for poly in &item.edge_polylines {
                for seg in poly.windows(2) {
                    draw_3d_segment_aa(
                        seg[0],
                        seg[1],
                        &cam,
                        vp,
                        edge_ink,
                        2.1,
                        edge_bias,
                        0.82,
                        gbuf,
                    );
                }
            }
        }

        if let Some(curve) = &item.curve {
            let curve_ink = high_contrast_curve_color(item.color, options.background);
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
                draw_3d_segment_aa(
                    p0,
                    p1,
                    &cam,
                    vp,
                    curve_ink,
                    3.6, // 3.6px at 2x SSAA = 1.8px crisp anti-aliased output stroke
                    curve_bias,
                    0.96,
                    gbuf,
                );
            }
        }
    }
}

fn rasterize_triangle(
    cam: &Camera,
    vp: ViewportRect,
    mut v: [ClipVertex; 3],
    mat: MaterialParams,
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
    // Two-sided rasterization so open NURBS surfaces render from both sides.
    if area < 0.0 {
        v.swap(1, 2);
        s.swap(1, 2);
        area = -area;
    }
    let inv_area = 1.0 / area;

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

            let idx = iy * gbuf.w + ix;
            if z_cam >= gbuf.depth[idx] {
                continue;
            }

            let mut n_cam = normalize_f32([
                pw0 * v[0].norm_cam[0] + pw1 * v[1].norm_cam[0] + pw2 * v[2].norm_cam[0],
                pw0 * v[0].norm_cam[1] + pw1 * v[1].norm_cam[1] + pw2 * v[2].norm_cam[1],
                pw0 * v[0].norm_cam[2] + pw1 * v[1].norm_cam[2] + pw2 * v[2].norm_cam[2],
            ]);
            let mut n_world_z =
                pw0 * v[0].norm_world[2] + pw1 * v[1].norm_world[2] + pw2 * v[2].norm_world[2];

            let view_dir = if cam.is_perspective {
                let cx =
                    pw0 * (v[0].cam[0] as f32) + pw1 * (v[1].cam[0] as f32) + pw2 * (v[2].cam[0] as f32);
                let cy =
                    pw0 * (v[0].cam[1] as f32) + pw1 * (v[1].cam[1] as f32) + pw2 * (v[2].cam[1] as f32);
                normalize_f32([-cx, -cy, z_cam])
            } else {
                [0.0, 0.0, 1.0]
            };

            let mut backface_dim = 1.0f32;
            if dot_f32(n_cam, view_dir) < 0.0 {
                n_cam = [-n_cam[0], -n_cam[1], -n_cam[2]];
                n_world_z = -n_world_z;
                backface_dim = 0.94;
            }

            let shaded = shade_studio_pbr(n_cam, n_world_z, view_dir, mat, backface_dim);
            gbuf.depth[idx] = z_cam;
            gbuf.normal[idx] = n_cam;
            gbuf.obj_id[idx] = mat.obj_id;
            gbuf.color[idx] = shaded;
        }
    }
}

#[inline]
pub(crate) fn edge_fn(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> f64 {
    (p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0])
}

#[inline]
pub(crate) fn dot_f32(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub(crate) fn normalize_f32(v: [f32; 3]) -> [f32; 3] {
    let l = dot_f32(v, v).sqrt();
    if l < 1e-8 {
        [0.0, 0.0, 1.0]
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}

/// Studio 3-point GGX PBR-lite + Z-up hemisphere sky/ground ambient shader.
fn shade_studio_pbr(
    n: [f32; 3],
    n_world_z: f32,
    v: [f32; 3],
    mat: MaterialParams,
    backface_dim: f32,
) -> [u8; 3] {
    // Camera-space studio lights: Key (upper-left-front), Fill (right-soft), Rim (top-back).
    const LIGHTS: [([f32; 3], [f32; 3]); 3] = [
        ([-0.556, 0.657, 0.509], [1.18, 1.16, 1.13]),
        ([0.752, 0.160, 0.639], [0.46, 0.49, 0.53]),
        ([0.202, 0.808, -0.553], [0.34, 0.36, 0.39]),
    ];

    let base = mat.base_linear;
    let metallic = mat.metallic;
    let roughness = mat.roughness;
    let alpha = roughness * roughness;
    let alpha2 = (alpha * alpha).max(1e-4);
    let k_direct = ((roughness + 1.0) * (roughness + 1.0)) * 0.125;

    let f0 = [
        0.04 * (1.0 - metallic) + base[0] * metallic,
        0.04 * (1.0 - metallic) + base[1] * metallic,
        0.04 * (1.0 - metallic) + base[2] * metallic,
    ];
    let diffuse_color = [
        base[0] * (1.0 - metallic),
        base[1] * (1.0 - metallic),
        base[2] * (1.0 - metallic),
    ];

    let ndotv = dot_f32(n, v).max(1e-3);
    let mut lo = [0.0f32; 3];

    for &(l_dir, radiance) in &LIGHTS {
        let ndotl = dot_f32(n, l_dir).max(0.0);
        if ndotl <= 0.0 {
            continue;
        }
        let h = normalize_f32([v[0] + l_dir[0], v[1] + l_dir[1], v[2] + l_dir[2]]);
        let ndoth = dot_f32(n, h).max(0.0);
        let vdoth = dot_f32(v, h).max(0.0);

        // Trowbridge-Reitz GGX D
        let denom = ndoth * ndoth * (alpha2 - 1.0) + 1.0;
        let d = alpha2 / (std::f32::consts::PI * denom * denom);

        // Schlick-GGX G
        let g_v = ndotv / (ndotv * (1.0 - k_direct) + k_direct);
        let g_l = ndotl / (ndotl * (1.0 - k_direct) + k_direct);
        let g = g_v * g_l;

        // Fresnel-Schlick
        let f_pow = (1.0 - vdoth).clamp(0.0, 1.0).powi(5);
        let f = [
            f0[0] + (1.0 - f0[0]) * f_pow,
            f0[1] + (1.0 - f0[1]) * f_pow,
            f0[2] + (1.0 - f0[2]) * f_pow,
        ];

        let spec_scale = (d * g) / (4.0 * ndotv * ndotl + 1e-4);
        let inv_pi = std::f32::consts::FRAC_1_PI;

        for c in 0..3 {
            let kd = (1.0 - f[c]) * (1.0 - metallic);
            let brdf = kd * diffuse_color[c] * inv_pi + f[c] * spec_scale;
            lo[c] += brdf * radiance[c] * ndotl;
        }
    }

    // Hemisphere ambient (Z-up warm ground bounce + cool studio sky dome + soft studio env reflection).
    let hemi_t = (0.5 * (n_world_z.clamp(-1.0, 1.0) + 1.0)).clamp(0.0, 1.0);
    let ground_amb = [0.25f32, 0.24, 0.225];
    let sky_amb = [0.42f32, 0.44, 0.47];
    let env_f_pow = (1.0 - ndotv).clamp(0.0, 1.0).powi(5);
    let gloss = 1.0 - roughness;

    for c in 0..3 {
        let amb = ground_amb[c] + (sky_amb[c] - ground_amb[c]) * hemi_t;
        let f_env = f0[c] + (gloss.max(f0[c]) - f0[c]) * env_f_pow;
        let env_spec = amb * f_env * (0.35 + 0.65 * gloss);
        lo[c] = (lo[c] + diffuse_color[c] * amb + env_spec) * backface_dim;
        // Soft highlight shoulder compression so bright speculars never clip harshly.
        lo[c] = lo[c] / (1.0 + 0.18 * lo[c]);
    }

    [
        linear_to_srgb_u8(lo[0]),
        linear_to_srgb_u8(lo[1]),
        linear_to_srgb_u8(lo[2]),
    ]
}

// ============================================================================
// Ground-Plane Analytic AA Grid & Soft Contact Shadow
// ============================================================================

fn choose_nice_grid_step(span: f64) -> f64 {
    let raw = (span / 8.0).max(1e-4);
    let exp = 10.0_f64.powf(raw.log10().floor());
    let frac = raw / exp;
    let nice = if frac < 1.5 {
        1.0
    } else if frac < 3.5 {
        2.0
    } else if frac < 7.5 {
        5.0
    } else {
        10.0
    };
    nice * exp
}

fn render_ground_grid_and_shadow(
    items: &[RenderItem],
    bounds: &SceneBounds,
    cam: &Camera,
    vp: ViewportRect,
    bg_srgb: [u8; 3],
    gbuf: &mut GBuffer,
) {
    let z_ground = bounds.min[2];
    let size = bounds.size();
    let center = bounds.center();
    let horiz_span = size[0].max(size[1]).max(size[2] * 0.65).max(1.0);
    let radius = horiz_span * 0.95;
    let grid_step = choose_nice_grid_step(horiz_span * 1.4);

    // Build a fast 72x72 soft contact shadow map on `z = z_ground`.
    const SMAP: usize = 72;
    let map_half = radius * 1.15;
    let map_min_x = center[0] - map_half;
    let map_min_y = center[1] - map_half;
    let map_span = (2.0 * map_half).max(1e-4);
    let height_scale = size[2].max(horiz_span * 0.5).max(1e-3);
    let mut shadow = vec![0.0f32; SMAP * SMAP];

    for item in items {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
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

            let avg_h = (((p0[2] + p1[2] + p2[2]) / 3.0) - z_ground).max(0.0);
            let weight = (-1.15 * (avg_h / height_scale)).exp() as f32;
            if weight < 0.02 {
                continue;
            }

            // Project triangle bbox onto shadow grid.
            let x_lo = p0[0].min(p1[0]).min(p2[0]);
            let x_hi = p0[0].max(p1[0]).max(p2[0]);
            let y_lo = p0[1].min(p1[1]).min(p2[1]);
            let y_hi = p0[1].max(p1[1]).max(p2[1]);

            let gx0 = (((x_lo - map_min_x) / map_span) * (SMAP as f64))
                .floor()
                .clamp(0.0, (SMAP - 1) as f64) as usize;
            let gx1 = (((x_hi - map_min_x) / map_span) * (SMAP as f64))
                .ceil()
                .clamp(0.0, (SMAP - 1) as f64) as usize;
            let gy0 = (((y_lo - map_min_y) / map_span) * (SMAP as f64))
                .floor()
                .clamp(0.0, (SMAP - 1) as f64) as usize;
            let gy1 = (((y_hi - map_min_y) / map_span) * (SMAP as f64))
                .ceil()
                .clamp(0.0, (SMAP - 1) as f64) as usize;

            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    let cell = &mut shadow[gy * SMAP + gx];
                    *cell = cell.max(weight);
                }
            }
        }
    }

    // Two-pass separable box blur (radius 3) for soft studio contact shadow falloff.
    let mut temp = vec![0.0f32; SMAP * SMAP];
    for _ in 0..2 {
        for y in 0..SMAP {
            for x in 0..SMAP {
                let mut sum = 0.0f32;
                let mut cnt = 0.0f32;
                for dx in -3i32..=3 {
                    let nx = (x as i32 + dx).clamp(0, (SMAP - 1) as i32) as usize;
                    sum += shadow[y * SMAP + nx];
                    cnt += 1.0;
                }
                temp[y * SMAP + x] = sum / cnt;
            }
        }
        for y in 0..SMAP {
            for x in 0..SMAP {
                let mut sum = 0.0f32;
                let mut cnt = 0.0f32;
                for dy in -3i32..=3 {
                    let ny = (y as i32 + dy).clamp(0, (SMAP - 1) as i32) as usize;
                    sum += temp[ny * SMAP + x];
                    cnt += 1.0;
                }
                shadow[y * SMAP + x] = sum / cnt;
            }
        }
    }

    let bg = [bg_srgb[0] as f32, bg_srgb[1] as f32, bg_srgb[2] as f32];

    for iy in vp.y0..(vp.y0 + vp.h) {
        let py = (iy as f64) + 0.5;
        for ix in vp.x0..(vp.x0 + vp.w) {
            let idx = iy * gbuf.w + ix;
            let px = (ix as f64) + 0.5;
            let (orig, dir) = cam.screen_ray(px, py, vp);
            if dir[2].abs() < 1e-6 {
                continue;
            }
            let t = (z_ground - orig[2]) / dir[2];
            if t <= 0.0 {
                continue;
            }
            let hit = v3_add(orig, v3_scale(dir, t));
            let z_cam = cam.world_to_cam(hit)[2] as f32;
            if z_cam < (cam.z_near as f32) || z_cam >= gbuf.depth[idx] {
                continue;
            }

            let dx_c = hit[0] - center[0];
            let dy_c = hit[1] - center[1];
            let r_dist = (dx_c * dx_c + dy_c * dy_c).sqrt();
            if r_dist > map_half {
                continue;
            }

            // Bilinearly sample blurred contact shadow map.
            let u_s = (((hit[0] - map_min_x) / map_span) * ((SMAP - 1) as f64))
                .clamp(0.0, (SMAP - 1) as f64);
            let v_s = (((hit[1] - map_min_y) / map_span) * ((SMAP - 1) as f64))
                .clamp(0.0, (SMAP - 1) as f64);
            let x0 = u_s.floor() as usize;
            let y0 = v_s.floor() as usize;
            let x1 = (x0 + 1).min(SMAP - 1);
            let y1 = (y0 + 1).min(SMAP - 1);
            let tx = (u_s - x0 as f64) as f32;
            let ty = (v_s - y0 as f64) as f32;
            let s00 = shadow[y0 * SMAP + x0];
            let s10 = shadow[y0 * SMAP + x1];
            let s01 = shadow[y1 * SMAP + x0];
            let s11 = shadow[y1 * SMAP + x1];
            let sh = (s00 * (1.0 - tx) + s10 * tx) * (1.0 - ty)
                + (s01 * (1.0 - tx) + s11 * tx) * ty;

            // Analytic anti-aliased grid spacing & pixel footprint derivative.
            let (orig_r, dir_r) = cam.screen_ray(px + 1.0, py, vp);
            let (orig_d, dir_d) = cam.screen_ray(px, py + 1.0, vp);
            let hit_r = if dir_r[2].abs() > 1e-6 {
                v3_add(orig_r, v3_scale(dir_r, (z_ground - orig_r[2]) / dir_r[2]))
            } else {
                hit
            };
            let hit_d = if dir_d[2].abs() > 1e-6 {
                v3_add(orig_d, v3_scale(dir_d, (z_ground - orig_d[2]) / dir_d[2]))
            } else {
                hit
            };
            let fw_x = ((hit_r[0] - hit[0]).abs() + (hit_d[0] - hit[0]).abs()).max(1e-6);
            let fw_y = ((hit_r[1] - hit[1]).abs() + (hit_d[1] - hit[1]).abs()).max(1e-6);

            let dist_grid_x = ((hit[0] / grid_step) - (hit[0] / grid_step).round()).abs() * grid_step;
            let dist_grid_y = ((hit[1] / grid_step) - (hit[1] / grid_step).round()).abs() * grid_step;

            let line_x = (1.15 - (dist_grid_x / fw_x)).clamp(0.0, 1.0) as f32;
            let line_y = (1.15 - (dist_grid_y / fw_y)).clamp(0.0, 1.0) as f32;
            let radial_fade = (1.0 - (r_dist / radius).powi(2)).clamp(0.0, 1.0) as f32;
            let moire_fade = (1.0 - ((fw_x.max(fw_y)) / (grid_step * 0.45)))
                .clamp(0.0, 1.0) as f32;
            let grid_alpha = line_x.max(line_y) * radial_fade * moire_fade * 0.22;

            let shadow_darken = 1.0 - (sh * 0.13).clamp(0.0, 0.15);
            let mut col = [
                bg[0] * shadow_darken,
                bg[1] * shadow_darken,
                bg[2] * shadow_darken,
            ];

            if grid_alpha > 0.002 {
                // Subtle axis tint on X=0 / Y=0 lines, neutral studio slate elsewhere.
                let on_y_axis = hit[0].abs() < fw_x * 1.4;
                let on_x_axis = hit[1].abs() < fw_y * 1.4;
                let grid_rgb = if on_x_axis {
                    [188.0f32, 142.0, 138.0]
                } else if on_y_axis {
                    [138.0f32, 174.0, 146.0]
                } else {
                    [176.0f32, 175.0, 170.0]
                };
                for c in 0..3 {
                    col[c] = col[c] * (1.0 - grid_alpha) + grid_rgb[c] * grid_alpha;
                }
            }

            gbuf.color[idx] = [
                col[0].clamp(0.0, 255.0) as u8,
                col[1].clamp(0.0, 255.0) as u8,
                col[2].clamp(0.0, 255.0) as u8,
            ];
        }
    }
}

// ============================================================================
// Screen-Space Cavity / SSAO-Lite & Depth-Normal Silhouette Edges
// ============================================================================

fn apply_ssao_lite(vp: ViewportRect, cam: &Camera, bounds: &SceneBounds, gbuf: &mut GBuffer) {
    const OFFSETS: [(i32, i32); 8] = [
        (3, 0),
        (-3, 0),
        (0, 3),
        (0, -3),
        (5, 5),
        (-5, 5),
        (5, -5),
        (-5, -5),
    ];

    let diag = bounds.diagonal().max(1e-2) as f32;
    let range_max = diag * 0.085;
    let bias = diag * 0.0025;
    let px_world = if cam.is_perspective {
        (2.0 * cam.dist * cam.tan_half_fov / (vp.h.max(1) as f64)) as f32
    } else {
        (2.0 * cam.ortho_half_h / (vp.h.max(1) as f64)) as f32
    };

    let x_end = (vp.x0 + vp.w) as i32;
    let y_end = (vp.y0 + vp.h) as i32;
    let mut ao_buf = vec![1.0f32; vp.w * vp.h];

    for ly in 0..vp.h {
        let iy = vp.y0 + ly;
        for lx in 0..vp.w {
            let ix = vp.x0 + lx;
            let idx = iy * gbuf.w + ix;
            if gbuf.obj_id[idx] == 0 {
                continue;
            }
            let z0 = gbuf.depth[idx];
            let n0 = gbuf.normal[idx];
            // Tangent-plane depth slope compensation so flat tilted faces never self-occlude.
            let nz_safe = n0[2].abs().max(0.22);
            let dz_dx = (n0[0] / nz_safe) * px_world;
            let dz_dy = (-n0[1] / nz_safe) * px_world;

            let mut occ = 0.0f32;
            let mut valid = 0.0f32;

            for &(ox, oy) in &OFFSETS {
                let sx = ix as i32 + ox;
                let sy = iy as i32 + oy;
                if sx < vp.x0 as i32 || sx >= x_end || sy < vp.y0 as i32 || sy >= y_end {
                    continue;
                }
                let s_idx = (sy as usize) * gbuf.w + (sx as usize);
                if gbuf.obj_id[s_idx] == 0 {
                    continue;
                }
                let zs = gbuf.depth[s_idx];
                let expected_z = z0 + dz_dx * (ox as f32) + dz_dy * (oy as f32);
                let delta = expected_z - zs; // > 0 when neighbor sits closer to camera inside a concave crease
                if delta.abs() < range_max {
                    valid += 1.0;
                    if delta > bias {
                        let w_range = 1.0 - (delta / range_max).clamp(0.0, 1.0);
                        occ += (delta / (range_max * 0.35)).clamp(0.0, 1.0) * (0.4 + 0.6 * w_range);
                    }
                }
            }

            if valid > 0.0 {
                let ao = (1.0 - 0.36 * (occ / valid)).clamp(0.60, 1.0);
                ao_buf[ly * vp.w + lx] = ao;
            }
        }
    }

    for ly in 0..vp.h {
        let iy = vp.y0 + ly;
        for lx in 0..vp.w {
            let ao = ao_buf[ly * vp.w + lx];
            if ao < 0.999 {
                let idx = iy * gbuf.w + (vp.x0 + lx);
                let c = gbuf.color[idx];
                gbuf.color[idx] = [
                    (c[0] as f32 * ao + 0.5) as u8,
                    (c[1] as f32 * ao + 0.5) as u8,
                    (c[2] as f32 * ao + 0.5) as u8,
                ];
            }
        }
    }
}

fn apply_silhouette_edges(vp: ViewportRect, bounds: &SceneBounds, gbuf: &mut GBuffer) {
    if vp.w < 3 || vp.h < 3 {
        return;
    }
    let diag = bounds.diagonal().max(1e-2) as f32;
    let base_depth_thresh = diag * 0.032;
    let crease_cos = 38.0_f32.to_radians().cos();
    let ink = [32.0f32, 38.0, 46.0];

    let mut edge_alpha = vec![0.0f32; vp.w * vp.h];

    for ly in 1..(vp.h - 1) {
        let iy = vp.y0 + ly;
        for lx in 1..(vp.w - 1) {
            let ix = vp.x0 + lx;
            let idx = iy * gbuf.w + ix;
            let id0 = gbuf.obj_id[idx];
            if id0 == 0 {
                continue;
            }
            let z0 = gbuf.depth[idx];
            let n0 = gbuf.normal[idx];
            let slope_scale = 1.0 / n0[2].abs().max(0.18);
            let z_thresh = base_depth_thresh * slope_scale;

            let neighbors = [idx - 1, idx + 1, idx - gbuf.w, idx + gbuf.w];
            let mut strength = 0.0f32;
            for &n_idx in &neighbors {
                let id_n = gbuf.obj_id[n_idx];
                if id_n != id0 {
                    strength = strength.max(0.72);
                } else {
                    let dz = (gbuf.depth[n_idx] - z0).abs();
                    if dz > z_thresh {
                        strength = strength.max(0.64);
                    } else if dot_f32(n0, gbuf.normal[n_idx]) < crease_cos {
                        strength = strength.max(0.36);
                    }
                }
            }
            edge_alpha[ly * vp.w + lx] = strength;
        }
    }

    for ly in 1..(vp.h - 1) {
        let iy = vp.y0 + ly;
        for lx in 1..(vp.w - 1) {
            let a = edge_alpha[ly * vp.w + lx];
            if a > 0.01 {
                let idx = iy * gbuf.w + (vp.x0 + lx);
                let c = gbuf.color[idx];
                gbuf.color[idx] = [
                    ((c[0] as f32) * (1.0 - a) + ink[0] * a + 0.5) as u8,
                    ((c[1] as f32) * (1.0 - a) + ink[1] * a + 0.5) as u8,
                    ((c[2] as f32) * (1.0 - a) + ink[2] * a + 0.5) as u8,
                ];
            }
        }
    }
}

// ============================================================================
// Anti-Aliased 3D Polylines / B-Rep Feature Curves
// ============================================================================

fn high_contrast_curve_color(item_color: [u8; 3], bg: [u8; 3]) -> [u8; 3] {
    let dr = (item_color[0] as i32 - bg[0] as i32).abs();
    let dg = (item_color[1] as i32 - bg[1] as i32).abs();
    let db = (item_color[2] as i32 - bg[2] as i32).abs();
    if dr + dg + db < 140 {
        [28, 34, 42]
    } else {
        // Darken slightly so curve ink reads crisply over shaded surfaces and light paper.
        [
            ((item_color[0] as u16 * 3) / 4) as u8,
            ((item_color[1] as u16 * 3) / 4) as u8,
            ((item_color[2] as u16 * 3) / 4) as u8,
        ]
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn draw_3d_segment_aa(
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
    let mut c0 = cam.world_to_cam(p0);
    let mut c1 = cam.world_to_cam(p1);

    if cam.is_perspective {
        if c0[2] < cam.z_near && c1[2] < cam.z_near {
            return;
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

    let s0 = cam.cam_to_screen(c0, vp);
    let s1 = cam.cam_to_screen(c1, vp);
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
    let core_r = 0.5 * width_px;

    for iy in min_y..max_y {
        let py = (iy as f64) + 0.5;
        for ix in min_x..max_x {
            let px = (ix as f64) + 0.5;
            let t = if seg_len_sq > 1e-9 {
                (((px - s0[0]) * dx + (py - s0[1]) * dy) / seg_len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let proj_x = s0[0] + dx * t;
            let proj_y = s0[1] + dy * t;
            let dist = ((px - proj_x).powi(2) + (py - proj_y).powi(2)).sqrt();
            if dist >= core_r + 0.75 {
                continue;
            }

            let z_seg = if cam.is_perspective {
                let iz0 = 1.0 / c0[2];
                let iz1 = 1.0 / c1[2];
                (1.0 / (iz0 + (iz1 - iz0) * t)) as f32
            } else {
                (c0[2] + (c1[2] - c0[2]) * t) as f32
            };

            let idx = iy * gbuf.w + ix;
            if z_seg - depth_bias > gbuf.depth[idx] {
                continue;
            }

            let cov = ((core_r + 0.5 - dist).clamp(0.0, 1.0) as f32) * max_alpha;
            if cov <= 0.01 {
                continue;
            }
            let c = gbuf.color[idx];
            gbuf.color[idx] = [
                ((c[0] as f32) * (1.0 - cov) + (ink[0] as f32) * cov + 0.5) as u8,
                ((c[1] as f32) * (1.0 - cov) + (ink[1] as f32) * cov + 0.5) as u8,
                ((c[2] as f32) * (1.0 - cov) + (ink[2] as f32) * cov + 0.5) as u8,
            ];
        }
    }
}

// ============================================================================
// 2x2 SSAA Downsample & Embedded 5x7 ASCII Bitmap Font HUD
// ============================================================================

pub(crate) fn downsample_2x2(
    ss: &[[u8; 3]],
    ss_w: usize,
    _ss_h: usize,
    out_w: usize,
    out_h: usize,
) -> Vec<u8> {
    let mut rgb = vec![0u8; out_w * out_h * 3];
    for y in 0..out_h {
        let r0 = (y * 2) * ss_w;
        let r1 = (y * 2 + 1) * ss_w;
        for x in 0..out_w {
            let x2 = x * 2;
            let p00 = ss[r0 + x2];
            let p10 = ss[r0 + x2 + 1];
            let p01 = ss[r1 + x2];
            let p11 = ss[r1 + x2 + 1];
            let dst = (y * out_w + x) * 3;
            rgb[dst] = ((p00[0] as u16 + p10[0] as u16 + p01[0] as u16 + p11[0] as u16 + 2) >> 2) as u8;
            rgb[dst + 1] =
                ((p00[1] as u16 + p10[1] as u16 + p01[1] as u16 + p11[1] as u16 + 2) >> 2) as u8;
            rgb[dst + 2] =
                ((p00[2] as u16 + p10[2] as u16 + p01[2] as u16 + p11[2] as u16 + 2) >> 2) as u8;
        }
    }
    rgb
}

#[inline]
pub(crate) fn set_rgb(rgb: &mut [u8], w: usize, h: usize, x: usize, y: usize, col: [u8; 3]) {
    if x < w && y < h {
        let idx = (y * w + x) * 3;
        rgb[idx] = col[0];
        rgb[idx + 1] = col[1];
        rgb[idx + 2] = col[2];
    }
}

#[inline]
pub(crate) fn blend_rgb(rgb: &mut [u8], w: usize, h: usize, x: usize, y: usize, col: [u8; 3], alpha: f32) {
    if x < w && y < h {
        let idx = (y * w + x) * 3;
        let inv = 1.0 - alpha;
        rgb[idx] = (rgb[idx] as f32 * inv + col[0] as f32 * alpha + 0.5) as u8;
        rgb[idx + 1] = (rgb[idx + 1] as f32 * inv + col[1] as f32 * alpha + 0.5) as u8;
        rgb[idx + 2] = (rgb[idx + 2] as f32 * inv + col[2] as f32 * alpha + 0.5) as u8;
    }
}

#[allow(clippy::too_many_arguments)]
fn stamp_hud_label(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    panel_x: usize,
    panel_y: usize,
    panel_w: usize,
    panel_h: usize,
    text: &str,
) {
    if panel_w < 40 || panel_h < 20 || text.is_empty() {
        return;
    }
    let scale = if panel_w >= 640 && panel_h >= 420 { 2usize } else { 1usize };
    let pad_x = 8 * scale;
    let pad_y = 7 * scale;
    let char_adv = 6 * scale;
    let glyph_h = 7 * scale;
    let text_w = text.chars().count() * char_adv;

    let box_x0 = panel_x + pad_x;
    let box_y0 = panel_y + pad_y;
    let pill_pad = 3 * scale;
    let pill_x0 = box_x0.saturating_sub(pill_pad);
    let pill_y0 = box_y0.saturating_sub(pill_pad);
    let pill_x1 = (box_x0 + text_w + pill_pad).min(panel_x + panel_w);
    let pill_y1 = (box_y0 + glyph_h + pill_pad).min(panel_y + panel_h);

    // Subtle frosted studio pill behind text for high contrast against any geometry.
    for py in pill_y0..pill_y1 {
        for px in pill_x0..pill_x1 {
            blend_rgb(rgb, img_w, img_h, px, py, [0xFA, 0xF9, 0xF6], 0.78);
        }
    }

    let ink = [0x26, 0x2C, 0x34];
    for (ci, ch) in text.chars().enumerate() {
        let gx0 = box_x0 + ci * char_adv;
        if gx0 + 5 * scale > panel_x + panel_w {
            break;
        }
        let rows = glyph_5x7(ch);
        for (ry, &row_bits) in rows.iter().enumerate() {
            for rx in 0..5usize {
                if (row_bits >> (4 - rx)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            set_rgb(
                                rgb,
                                img_w,
                                img_h,
                                gx0 + rx * scale + sx,
                                box_y0 + ry * scale + sy,
                                ink,
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Embedded 5x7 ASCII pixel bitmap font (`A-Z`, `a-z`, `0-9`, punctuation & brackets).
pub(crate) fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        'C' => [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110],
        'D' => [0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100],
        'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'G' => [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'J' => [0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100],
        'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        'M' => [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001],
        'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        'Q' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101],
        'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'W' => [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001],
        'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],

        'a' => [0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111],
        'b' => [0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b11110],
        'c' => [0b00000, 0b00000, 0b01110, 0b10000, 0b10000, 0b10001, 0b01110],
        'd' => [0b00001, 0b00001, 0b01111, 0b10001, 0b10001, 0b10001, 0b01111],
        'e' => [0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01110],
        'f' => [0b00110, 0b01001, 0b01000, 0b11100, 0b01000, 0b01000, 0b01000],
        'g' => [0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110],
        'h' => [0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001],
        'i' => [0b00100, 0b00000, 0b01100, 0b00100, 0b00100, 0b00100, 0b01110],
        'j' => [0b00010, 0b00000, 0b00110, 0b00010, 0b00010, 0b10010, 0b01100],
        'k' => [0b10000, 0b10000, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010],
        'l' => [0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'm' => [0b00000, 0b00000, 0b11010, 0b10101, 0b10101, 0b10001, 0b10001],
        'n' => [0b00000, 0b00000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001],
        'o' => [0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110],
        'p' => [0b00000, 0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000],
        'q' => [0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001],
        'r' => [0b00000, 0b00000, 0b10110, 0b11001, 0b10000, 0b10000, 0b10000],
        's' => [0b00000, 0b00000, 0b01111, 0b10000, 0b01110, 0b00001, 0b11110],
        't' => [0b01000, 0b01000, 0b11100, 0b01000, 0b01000, 0b01001, 0b00110],
        'u' => [0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b10001, 0b01111],
        'v' => [0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'w' => [0b00000, 0b00000, 0b10001, 0b10001, 0b10101, 0b10101, 0b01010],
        'x' | '×' => [0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001],
        'y' => [0b00000, 0b10001, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110],
        'z' => [0b00000, 0b00000, 0b11111, 0b00010, 0b00100, 0b01000, 0b11111],

        '0' => [0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110],
        '1' => [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        '2' => [0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111],
        '3' => [0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110],
        '4' => [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010],
        '5' => [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110],
        '6' => [0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110],
        '7' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000],
        '8' => [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110],
        '9' => [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100],

        '.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100],
        ',' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000],
        '-' => [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000],
        '+' => [0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000],
        '_' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111],
        ':' => [0b00000, 0b00100, 0b00100, 0b00000, 0b00100, 0b00100, 0b00000],
        '/' => [0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000],
        '(' => [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010],
        ')' => [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000],
        '[' => [0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110],
        ']' => [0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110],
        '!' => [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100],
        '?' => [0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b00000, 0b00100],
        '=' => [0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000],
        '%' => [0b11001, 0b11010, 0b00010, 0b00100, 0b01000, 0b01011, 0b10011],
        '#' => [0b01010, 0b01010, 0b11111, 0b01010, 0b11111, 0b01010, 0b01010],
        '|' => [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        '*' => [0b00000, 0b00100, 0b10101, 0b01110, 0b10101, 0b00100, 0b00000],
        '<' => [0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010],
        '>' => [0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000],
        ' ' => [0b00000; 7],
        _ => [0b01110, 0b10001, 0b00010, 0b00100, 0b00100, 0b00000, 0b00100],
    }
}

// ============================================================================
// Pure-Rust PNG Encoder (IHDR + zlib IDAT + IEND with IEEE 802.3 CRC32)
// ============================================================================

/// Encode packed 8-bit `RGB` pixels (`width * height * 3` bytes) into a valid PNG image.
pub fn encode_png_rgb(width: u32, height: u32, rgb: &[u8]) -> Vec<u8> {
    encode_png_raw(width, height, 2, 3, rgb)
}

/// Encode packed 8-bit `RGBA` pixels (`width * height * 4` bytes) into a valid PNG image.
pub fn encode_png_rgba(width: u32, height: u32, rgba: &[u8]) -> Vec<u8> {
    encode_png_raw(width, height, 6, 4, rgba)
}

fn encode_png_raw(
    width: u32,
    height: u32,
    color_type: u8,
    channels: usize,
    pixels: &[u8],
) -> Vec<u8> {
    let w = width as usize;
    let h = height as usize;
    let row_bytes = w * channels;
    assert_eq!(
        pixels.len(),
        row_bytes * h,
        "PNG pixel buffer length mismatch"
    );

    // Filter type 1 (Sub) compresses flat studio backgrounds and smooth gradients tightly.
    let mut filtered = Vec::with_capacity((row_bytes + 1) * h);
    for y in 0..h {
        filtered.push(1u8); // Sub filter
        let row = &pixels[y * row_bytes..(y + 1) * row_bytes];
        for i in 0..row_bytes {
            let left = if i >= channels { row[i - channels] } else { 0 };
            filtered.push(row[i].wrapping_sub(left));
        }
    }

    let idat_payload = compress_to_vec_zlib(&filtered, 6);

    let mut out = Vec::with_capacity(64 + idat_payload.len());
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 8; // 8 bits per channel
    ihdr[9] = color_type;
    ihdr[10] = 0; // deflate
    ihdr[11] = 0; // adaptive filtering
    ihdr[12] = 0; // non-interlaced
    write_png_chunk(&mut out, *b"IHDR", &ihdr);
    write_png_chunk(&mut out, *b"IDAT", &idat_payload);
    write_png_chunk(&mut out, *b"IEND", &[]);
    out
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: [u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(&chunk_type);
    out.extend_from_slice(data);
    let crc = crc32_png(&chunk_type, data);
    out.extend_from_slice(&crc.to_be_bytes());
}

fn crc32_png(chunk_type: &[u8; 4], data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in chunk_type.iter().chain(data.iter()) {
        crc ^= b as u32;
        for _ in 0..8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use miniz_oxide::inflate::decompress_to_vec_zlib;

    /// Build a closed box mesh `[x0..x1] x [y0..y1] x [z0..z1]` with outward per-face normals.
    pub(crate) fn make_box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        // 6 faces x 4 vertices = 24 vertices
        let faces: [([[f32; 3]; 4], [f32; 3]); 6] = [
            // +Z top
            (
                [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
                [0.0, 0.0, 1.0],
            ),
            // -Z bottom
            (
                [[x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]],
                [0.0, 0.0, -1.0],
            ),
            // -Y front (Rhino Front)
            (
                [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
                [0.0, -1.0, 0.0],
            ),
            // +Y back
            (
                [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
                [0.0, 1.0, 0.0],
            ),
            // +X right (Rhino Right)
            (
                [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
                [1.0, 0.0, 0.0],
            ),
            // -X left
            (
                [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
                [-1.0, 0.0, 0.0],
            ),
        ];

        let mut positions = Vec::with_capacity(24 * 3);
        let mut normals = Vec::with_capacity(24 * 3);
        let mut uvs = Vec::with_capacity(24 * 2);
        let mut indices = Vec::with_capacity(12 * 3);

        for (fi, (quad, n)) in faces.iter().enumerate() {
            let base = (fi * 4) as u32;
            let quad_uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
            for (vi, p) in quad.iter().enumerate() {
                positions.extend_from_slice(p);
                normals.extend_from_slice(n);
                uvs.extend_from_slice(&quad_uvs[vi]);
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

    /// Build a smooth UV sphere mesh centered at `center` with radius `r` for curved PBR shading tests.
    fn make_sphere_mesh(center: [f32; 3], r: f32, stacks: usize, slices: usize) -> MeshData {
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut uvs = Vec::new();
        let mut indices = Vec::new();

        for i in 0..=stacks {
            let v = (i as f32) / (stacks as f32);
            let phi = v * std::f32::consts::PI;
            let (sin_p, cos_p) = phi.sin_cos();
            for j in 0..=slices {
                let u = (j as f32) / (slices as f32);
                let theta = u * std::f32::consts::TAU;
                let (sin_t, cos_t) = theta.sin_cos();
                let nx = sin_p * cos_t;
                let ny = sin_p * sin_t;
                let nz = cos_p;
                positions.extend_from_slice(&[
                    center[0] + r * nx,
                    center[1] + r * ny,
                    center[2] + r * nz,
                ]);
                normals.extend_from_slice(&[nx, ny, nz]);
                uvs.extend_from_slice(&[u, v]);
            }
        }

        let stride = (slices + 1) as u32;
        for i in 0..(stacks as u32) {
            for j in 0..(slices as u32) {
                let a = i * stride + j;
                let b = a + stride;
                indices.extend_from_slice(&[a, b, a + 1, a + 1, b, b + 1]);
            }
        }

        MeshData {
            positions,
            normals,
            uvs,
            indices,
        }
    }

    /// Decode our pure-Rust PNG output back into `(width, height, color_type, raw_pixels)` and verify CRCs.
    fn decode_png_for_test(png: &[u8]) -> (u32, u32, u8, Vec<u8>) {
        assert!(png.len() > 33, "PNG too short");
        assert_eq!(
            &png[0..8],
            &[137, 80, 78, 71, 13, 10, 26, 10],
            "invalid PNG signature"
        );

        let mut pos = 8usize;
        let mut width = 0u32;
        let mut height = 0u32;
        let mut color_type = 0u8;
        let mut idat = Vec::new();
        let mut saw_iend = false;

        while pos < png.len() {
            assert!(pos + 12 <= png.len(), "truncated PNG chunk");
            let len = u32::from_be_bytes(png[pos..pos + 4].try_into().unwrap()) as usize;
            let ctype: [u8; 4] = png[pos + 4..pos + 8].try_into().unwrap();
            let data = &png[pos + 8..pos + 8 + len];
            let stored_crc = u32::from_be_bytes(png[pos + 8 + len..pos + 12 + len].try_into().unwrap());
            assert_eq!(stored_crc, crc32_png(&ctype, data), "PNG chunk CRC32 mismatch");

            match &ctype {
                b"IHDR" => {
                    assert_eq!(len, 13);
                    width = u32::from_be_bytes(data[0..4].try_into().unwrap());
                    height = u32::from_be_bytes(data[4..8].try_into().unwrap());
                    assert_eq!(data[8], 8);
                    color_type = data[9];
                }
                b"IDAT" => idat.extend_from_slice(data),
                b"IEND" => {
                    saw_iend = true;
                    break;
                }
                _ => {}
            }
            pos += 12 + len;
        }

        assert!(saw_iend, "missing IEND chunk");
        let channels = match color_type {
            2 => 3usize,
            6 => 4usize,
            other => panic!("unexpected PNG color_type {other}"),
        };
        let decompressed = decompress_to_vec_zlib(&idat).expect("valid zlib IDAT stream");
        let row_bytes = (width as usize) * channels;
        assert_eq!(decompressed.len(), (row_bytes + 1) * (height as usize));

        let mut pixels = vec![0u8; row_bytes * (height as usize)];
        for y in 0..(height as usize) {
            let filter = decompressed[y * (row_bytes + 1)];
            let src = &decompressed[y * (row_bytes + 1) + 1..(y + 1) * (row_bytes + 1)];
            let dst = &mut pixels[y * row_bytes..(y + 1) * row_bytes];
            match filter {
                0 => dst.copy_from_slice(src),
                1 => {
                    for i in 0..row_bytes {
                        let left = if i >= channels { dst[i - channels] } else { 0 };
                        dst[i] = src[i].wrapping_add(left);
                    }
                }
                f => panic!("unexpected scanline filter {f}"),
            }
        }

        (width, height, color_type, pixels)
    }

    #[test]
    fn empty_scene_renders_clean_studio_background_and_valid_png() {
        let png = render_png(&[], ViewKind::Perspective, 320, 240);
        let (w, h, ct, rgb) = decode_png_for_test(&png);
        assert_eq!((w, h, ct), (320, 240, 2));

        // Bottom-right corner should be exact `#F4F3EF` studio background.
        let br_idx = ((239 * 320) + 319) * 3;
        assert_eq!(&rgb[br_idx..br_idx + 3], &STUDIO_BG_SRGB);

        // Top-left HUD area should include dark slate font ink pixels for "PERSPECTIVE  EMPTY".
        let dark_hud_pixels = rgb
            .chunks_exact(3)
            .filter(|px| px[0] < 80 && px[1] < 80 && px[2] < 80)
            .count();
        assert!(
            dark_hud_pixels >= 25,
            "expected stamped 5x7 HUD label pixels, got {dark_hud_pixels}"
        );
    }

    #[test]
    fn perspective_and_quad_render_nontrivial_shaded_geometry_and_curves() {
        let sphere = RenderItem::from_mesh(
            "vase_globe",
            make_sphere_mesh([0.0, 0.0, 1.6], 1.4, 20, 28),
            [72, 126, 176],
        )
        .with_material(0.2, 0.32)
        .with_edges(vec![vec![
            [-1.4, 0.0, 1.6],
            [0.0, -1.4, 1.6],
            [1.4, 0.0, 1.6],
            [0.0, 1.4, 1.6],
            [-1.4, 0.0, 1.6],
        ]]);

        let base = RenderItem::from_mesh(
            "plinth",
            make_box_mesh([-1.8, -1.8, 0.0], [1.8, 1.8, 0.35]),
            [196, 152, 102],
        );

        let guide_curve = RenderItem::from_curve(
            "guide_arc",
            PolylineData {
                positions: vec![
                    -2.1, -1.5, 0.4, -1.2, -2.0, 1.8, 0.8, -1.9, 2.9, 2.2, -1.0, 3.2,
                ],
            },
            [200, 64, 48],
        );

        let scene = vec![sphere, base, guide_curve];

        // 1. Perspective view
        let persp_png = render_png(&scene, ViewKind::Perspective, 360, 260);
        let (pw, ph, _, prgb) = decode_png_for_test(&persp_png);
        assert_eq!((pw, ph), (360, 260));

        let mut unique_lumas = std::collections::HashSet::new();
        let mut non_bg_count = 0usize;
        for px in prgb.chunks_exact(3) {
            if px != STUDIO_BG_SRGB {
                non_bg_count += 1;
                let luma = (px[0] as u16 * 3 + px[1] as u16 * 6 + px[2] as u16) / 10;
                unique_lumas.insert(luma);
            }
        }
        assert!(
            non_bg_count > 5_000,
            "expected substantial shaded foreground coverage, got {non_bg_count}"
        );
        assert!(
            unique_lumas.len() > 60,
            "expected smooth multi-tone PBR shading gradients, got {} unique luma buckets",
            unique_lumas.len()
        );

        // 2. Quad 2x2 contact sheet (`Top`, `Perspective`, `Front`, `Right`)
        let quad_png = render_png(&scene, ViewKind::Quad, 400, 300);
        let (qw, qh, _, qrgb) = decode_png_for_test(&quad_png);
        assert_eq!((qw, qh), (400, 300));

        // Verify crisp 1px divider lines at x = 200 and y = 150
        let div_px_idx = (150 * 400 + 200) * 3;
        assert_eq!(&qrgb[div_px_idx..div_px_idx + 3], &[0xCF, 0xCC, 0xC4]);

        // Verify every single quadrant of the 2x2 Quad sheet contains shaded geometry
        let quadrants = [
            (0..195, 25..145),   // Top-Left (Top)
            (205..395, 25..145), // Top-Right (Perspective)
            (0..195, 175..295),  // Bottom-Left (Front)
            (205..395, 175..295),// Bottom-Right (Right)
        ];
        for (qi, (xr, yr)) in quadrants.into_iter().enumerate() {
            let mut quad_fg = 0usize;
            for y in yr {
                for x in xr.clone() {
                    let idx = (y * 400 + x) * 3;
                    if qrgb[idx..idx + 3] != STUDIO_BG_SRGB {
                        quad_fg += 1;
                    }
                }
            }
            assert!(
                quad_fg > 800,
                "quadrant {qi} had too few rendered foreground pixels ({quad_fg})"
            );
        }

        // 3. Also smoke-test Iso and RGBA encoder
        let iso_png = render_png(&scene, ViewKind::Iso, 200, 160);
        let (iw, ih, _, _) = decode_png_for_test(&iso_png);
        assert_eq!((iw, ih), (200, 160));

        let rgba_png = encode_png_rgba(4, 4, &[120, 140, 180, 255].repeat(16));
        let (rw, rh, rct, rpx) = decode_png_for_test(&rgba_png);
        assert_eq!((rw, rh, rct, rpx.len()), (4, 4, 6, 64));
        assert_eq!("quad".parse::<ViewKind>().unwrap(), ViewKind::Quad);
        assert_eq!("persp".parse::<ViewKind>().unwrap(), ViewKind::Perspective);
    }

    #[test]
    fn rhino_z_up_viewport_orientations_place_axes_in_expected_screen_halves() {
        // Red cube at +X, Green cube at +Y, Blue cube at +Z relative to origin anchor.
        let origin = RenderItem::from_mesh(
            "origin",
            make_box_mesh([-0.3, -0.3, -0.3], [0.3, 0.3, 0.3]),
            [90, 90, 90],
        );
        let plus_x = RenderItem::from_mesh(
            "plus_x",
            make_box_mesh([2.4, -0.4, -0.4], [3.2, 0.4, 0.4]),
            [240, 30, 30],
        );
        let plus_y = RenderItem::from_mesh(
            "plus_y",
            make_box_mesh([-0.4, 2.4, -0.4], [0.4, 3.2, 0.4]),
            [30, 220, 40],
        );
        let plus_z = RenderItem::from_mesh(
            "plus_z",
            make_box_mesh([-0.4, -0.4, 2.4], [0.4, 0.4, 3.2]),
            [30, 80, 240],
        );
        let items = vec![origin, plus_x, plus_y, plus_z];

        let centroid_of_channel = |rgb: &[u8], w: u32, h: u32, dom_ch: usize| -> (f64, f64) {
            let (mut sx, mut sy, mut cnt) = (0.0, 0.0, 0.0);
            for y in 0..(h as usize) {
                for x in 0..(w as usize) {
                    let px = &rgb[(y * w as usize + x) * 3..(y * w as usize + x) * 3 + 3];
                    let c_dom = px[dom_ch] as i32;
                    let c_o1 = px[(dom_ch + 1) % 3] as i32;
                    let c_o2 = px[(dom_ch + 2) % 3] as i32;
                    if c_dom - c_o1 > 55 && c_dom - c_o2 > 55 {
                        sx += x as f64;
                        sy += y as f64;
                        cnt += 1.0;
                    }
                }
            }
            assert!(cnt > 10.0, "expected visible dominant color channel {dom_ch}");
            (sx / cnt, sy / cnt)
        };

        // Top view (+Z looking down XY): +X (Red) is right (cx > w/2), +Y (Green) is up (cy < h/2)
        let (_, _, _, top_rgb) = decode_png_for_test(&render_png(&items, ViewKind::Top, 200, 200));
        let (rx, _) = centroid_of_channel(&top_rgb, 200, 200, 0);
        let (_, gy) = centroid_of_channel(&top_rgb, 200, 200, 1);
        assert!(rx > 115.0, "Top view +X should be on right, got x={rx}");
        assert!(gy < 85.0, "Top view +Y should be on top, got y={gy}");

        // Front view (-Y looking toward +Y, XZ): +X (Red) is right, +Z (Blue) is up (cy < h/2)
        let (_, _, _, front_rgb) = decode_png_for_test(&render_png(&items, ViewKind::Front, 200, 200));
        let (rx_f, _) = centroid_of_channel(&front_rgb, 200, 200, 0);
        let (_, bz_f) = centroid_of_channel(&front_rgb, 200, 200, 2);
        assert!(rx_f > 115.0, "Front view +X should be on right, got x={rx_f}");
        assert!(bz_f < 85.0, "Front view +Z should be on top, got y={bz_f}");

        // Right view (+X looking toward -X, YZ): +Y (Green) is right, +Z (Blue) is up
        let (_, _, _, right_rgb) = decode_png_for_test(&render_png(&items, ViewKind::Right, 200, 200));
        let (gy_r, _) = centroid_of_channel(&right_rgb, 200, 200, 1);
        let (_, bz_r) = centroid_of_channel(&right_rgb, 200, 200, 2);
        assert!(gy_r > 115.0, "Right view +Y should be on right, got x={gy_r}");
        assert!(bz_r < 85.0, "Right view +Z should be on top, got y={bz_r}");
    }
}
