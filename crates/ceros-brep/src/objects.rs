//! High-level NURBS curve, (trimmed) NURBS surface, polysurface, and model object types
//! with validation, material/color attributes, serde support, and `RenderItem` conversion.

use ceros_core::curve::{curve_derivs, curve_domain, curve_point, CurveData};
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::geom2d::{point_in_region, Region};
use ceros_core::interp::fit_polyline_cubic;
use ceros_core::knot_ops::{
    clamp_curve, clamp_surface, flip_region_v, flip_surface, reverse_curve, transform_curve,
    transform_surface,
};
use ceros_core::knots::{normalize_knot_input, validate_knots};
use ceros_core::measure::{is_curve_closed, surface_closest_param};
use ceros_core::mesh_types::{MeshData, PolylineData, TessellateOptions};
use ceros_core::surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_point, SurfaceData,
};
use ceros_core::tessellate::{default_tolerance, safe_normal, tessellate_curve, tessellate_surface};
use ceros_core::vec::{
    add, distance, dot, from_homogeneous, normalize, scale, to_homogeneous, Vec2, Vec3, Vec4,
};
use ceros_core::xform::Xform;
use serde::{Deserialize, Serialize};

use crate::brep::{face_region, face_sample, is_closed_solid, outward_signs};
use crate::fillet_edge::{brep_edges, EdgeKind};
use crate::render::{EdgeRole, FaceLabel3D, RenderItem, TypedEdgePolyline};

const fn default_metallic() -> f32 {
    0.12
}

const fn default_roughness() -> f32 {
    0.45
}

/// Display & PBR material metadata attached to a [`ModelObject`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObjectAttributes {
    pub name: Option<String>,
    pub color: Option<[u8; 3]>,
    #[serde(default = "default_metallic")]
    pub metallic: f32,
    #[serde(default = "default_roughness")]
    pub roughness: f32,
}

impl Default for ObjectAttributes {
    fn default() -> Self {
        Self {
            name: None,
            color: None,
            metallic: default_metallic(),
            roughness: default_roughness(),
        }
    }
}

/// Parse a hex color (`#RRGGBB`, `#RGB`) or CSS / CAD material color name into sRGB `[u8; 3]`.
pub fn parse_color_str(s: &str) -> Option<[u8; 3]> {
    let raw = s.trim();
    if let Some(hex) = raw.strip_prefix('#') {
        if hex.len() == 6 {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
            return Some([r, g, b]);
        }
        if hex.len() == 3 {
            let r = u8::from_str_radix(&hex[0..1], 16).ok()? * 17;
            let g = u8::from_str_radix(&hex[1..2], 16).ok()? * 17;
            let b = u8::from_str_radix(&hex[2..3], 16).ok()? * 17;
            return Some([r, g, b]);
        }
        return None;
    }

    match raw.to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "red" => Some([214, 58, 47]),
        "blue" => Some([52, 114, 198]),
        "green" => Some([56, 158, 84]),
        "white" => Some([244, 244, 242]),
        "black" => Some([30, 34, 38]),
        "gray" | "grey" => Some([140, 150, 160]),
        "darkgray" | "darkgrey" | "dark_gray" | "dark_grey" | "charcoal" => Some([72, 78, 86]),
        "lightgray" | "lightgrey" | "light_gray" | "light_grey" | "silver" => Some([198, 204, 210]),
        "orange" => Some([230, 126, 34]),
        "yellow" => Some([238, 198, 48]),
        "cyan" | "aqua" => Some([42, 184, 204]),
        "magenta" | "fuchsia" => Some([198, 58, 164]),
        "purple" | "violet" => Some([134, 78, 186]),
        "pink" => Some([232, 126, 164]),
        "teal" => Some([38, 148, 142]),
        "navy" => Some([34, 62, 118]),
        "brown" | "walnut" => Some([122, 82, 52]),
        "wood" | "oak" => Some([184, 138, 88]),
        "olive" => Some([124, 136, 56]),
        "maroon" => Some([136, 38, 42]),
        "lime" => Some([132, 204, 48]),
        "coral" | "salmon" => Some([236, 112, 92]),
        "ivory" | "cream" | "beige" => Some([234, 226, 208]),
        "slate" => Some([104, 118, 134]),
        "steel" | "stainless" | "iron" => Some([154, 166, 178]),
        "chrome" => Some([212, 218, 224]),
        "titanium" => Some([138, 144, 150]),
        "aluminum" | "aluminium" => Some([192, 198, 206]),
        "gold" => Some([218, 174, 58]),
        "brass" => Some([196, 164, 76]),
        "bronze" => Some([168, 118, 68]),
        "copper" => Some([194, 112, 74]),
        "glass" => Some([196, 222, 236]),
        "ceramic" | "plastic" => Some([226, 228, 230]),
        _ => None,
    }
}

// ---------------------------------------------------------------- Serde Bridges for ceros-core Data

mod curve_data_serde {
    use ceros_core::{CurveData, Vec4};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    #[derive(Serialize, Deserialize)]
    struct Repr {
        degree: usize,
        knots: Vec<f64>,
        cv: Vec<Vec4>,
    }

    pub fn serialize<S: Serializer>(c: &CurveData, s: S) -> Result<S::Ok, S::Error> {
        Repr {
            degree: c.degree,
            knots: c.knots.clone(),
            cv: c.cv.clone(),
        }
        .serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<CurveData, D::Error> {
        let r = Repr::deserialize(d)?;
        Ok(CurveData {
            degree: r.degree,
            knots: r.knots,
            cv: r.cv,
        })
    }
}

mod surface_data_serde {
    use ceros_core::{SurfaceData, Vec4};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    #[derive(Serialize, Deserialize)]
    struct Repr {
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        cv: Vec<Vec<Vec4>>,
    }

    pub fn serialize<S: Serializer>(srf: &SurfaceData, s: S) -> Result<S::Ok, S::Error> {
        Repr {
            degree_u: srf.degree_u,
            degree_v: srf.degree_v,
            knots_u: srf.knots_u.clone(),
            knots_v: srf.knots_v.clone(),
            cv: srf.cv.clone(),
        }
        .serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<SurfaceData, D::Error> {
        let r = Repr::deserialize(d)?;
        Ok(SurfaceData {
            degree_u: r.degree_u,
            degree_v: r.degree_v,
            knots_u: r.knots_u,
            knots_v: r.knots_v,
            cv: r.cv,
        })
    }
}

mod opt_region_serde {
    use ceros_core::{Region, Vec2};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    #[derive(Serialize, Deserialize)]
    struct Repr {
        outer: Vec<Vec2>,
        holes: Vec<Vec<Vec2>>,
    }

    pub fn serialize<S: Serializer>(reg: &Option<Region>, s: S) -> Result<S::Ok, S::Error> {
        reg.as_ref()
            .map(|r| Repr {
                outer: r.outer.clone(),
                holes: r.holes.clone(),
            })
            .serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Region>, D::Error> {
        let opt = Option::<Repr>::deserialize(d)?;
        Ok(opt.map(|r| Region {
            outer: r.outer,
            holes: r.holes,
        }))
    }
}

// ---------------------------------------------------------------- Validation Helpers

fn check_cv(cv: &[Vec4], what: &str) -> NurbsResult<()> {
    for (i, h) in cv.iter().enumerate() {
        if !h.iter().all(|x| x.is_finite()) {
            return fail("BAD_POINT", format!("{what}[{i}] contains a non-finite number."));
        }
        if !(h[3] > 0.0) {
            return fail(
                "BAD_WEIGHT",
                format!("{what}[{i}] has weight {}; weights must be > 0.", h[3]),
            );
        }
    }
    Ok(())
}

fn check_degree(degree: usize, count: usize, what: &str) -> NurbsResult<()> {
    if degree < 1 {
        return fail(
            "BAD_DEGREE",
            format!("{what}: degree must be an integer >= 1, got {degree}."),
        );
    }
    if count < degree + 1 {
        return fail_hint(
            "TOO_FEW_POINTS",
            format!(
                "{what}: degree {degree} needs at least {} control points, got {count}.",
                degree + 1
            ),
            "Lower the degree or add points.",
        );
    }
    Ok(())
}

// ---------------------------------------------------------------- NurbsCurve

/// Validated, clamped NURBS curve object with ID and attributes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NurbsCurve {
    pub id: String,
    #[serde(with = "curve_data_serde")]
    pub data: CurveData,
    #[serde(default)]
    pub attributes: ObjectAttributes,
}

impl NurbsCurve {
    pub fn new(id: impl Into<String>, data: CurveData) -> NurbsResult<Self> {
        check_degree(data.degree, data.cv.len(), "curve")?;
        validate_knots(&data.knots, data.degree, data.cv.len(), "curve knots")?;
        check_cv(&data.cv, "curve control point")?;
        let clamped = clamp_curve(&data);
        Ok(Self {
            id: id.into(),
            data: clamped,
            attributes: ObjectAttributes::default(),
        })
    }

    /// Construct from Cartesian control `points`, Rhino- or full-style `knots`, `degree`, and optional `weights`.
    pub fn from_points(
        id: impl Into<String>,
        points: &[Vec3],
        degree: usize,
        knots: &[f64],
        weights: Option<&[f64]>,
    ) -> NurbsResult<Self> {
        if let Some(ws) = weights {
            if ws.len() != points.len() {
                return fail(
                    "BAD_WEIGHTS",
                    format!("NurbsCurve::from_points: {} points but {} weights.", points.len(), ws.len()),
                );
            }
        }
        let full = normalize_knot_input(knots, degree, points.len(), "curve knots")?;
        let cv: Vec<Vec4> = points
            .iter()
            .enumerate()
            .map(|(i, &p)| to_homogeneous(p, weights.map_or(1.0, |ws| ws[i])))
            .collect();
        Self::new(
            id,
            CurveData {
                degree,
                knots: full,
                cv,
            },
        )
    }

    /// Fit a smooth cubic (or linear for 2 points) NURBS curve through a dense 3D polyline.
    pub fn curve_through(id: impl Into<String>, points: &[Vec3]) -> NurbsResult<Self> {
        let data = fit_polyline_cubic(points)?;
        Self::new(id, data)
    }

    pub fn points(&self) -> Vec<Vec3> {
        self.data.cv.iter().map(|&h| from_homogeneous(h)).collect()
    }

    pub fn weights(&self) -> Vec<f64> {
        self.data.cv.iter().map(|h| h[3]).collect()
    }

    pub fn is_rational(&self) -> bool {
        let w0 = self.data.cv[0][3];
        self.data.cv.iter().any(|h| (h[3] - w0).abs() > 1e-12)
    }

    #[inline]
    pub fn domain(&self) -> [f64; 2] {
        curve_domain(&self.data)
    }

    #[inline]
    pub fn point_at(&self, t: f64) -> Vec3 {
        curve_point(&self.data, t)
    }

    #[inline]
    pub fn derivatives_at(&self, t: f64, order: usize) -> Vec<Vec3> {
        curve_derivs(&self.data, t, order)
    }

    #[inline]
    pub fn tangent_at(&self, t: f64) -> Vec3 {
        normalize(curve_derivs(&self.data, t, 1)[1])
    }

    #[inline]
    pub fn is_closed(&self) -> bool {
        is_curve_closed(&self.data)
    }

    pub fn transform(&mut self, m: &Xform) {
        self.data = transform_curve(&self.data, m);
    }

    pub fn reverse(&mut self) {
        self.data = reverse_curve(&self.data);
    }
}

/// Convenience constructor for [`NurbsCurve::curve_through`].
pub fn curve_through(id: impl Into<String>, points: &[Vec3]) -> NurbsResult<NurbsCurve> {
    NurbsCurve::curve_through(id, points)
}

// ---------------------------------------------------------------- NurbsSurface

/// Validated, clamped NURBS surface face with optional parameter-space `trim` [`Region`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NurbsSurface {
    pub id: String,
    #[serde(with = "surface_data_serde")]
    pub data: SurfaceData,
    #[serde(default, with = "opt_region_serde")]
    pub trim: Option<Region>,
    #[serde(default)]
    pub attributes: ObjectAttributes,
}

impl NurbsSurface {
    pub fn new(id: impl Into<String>, data: SurfaceData) -> NurbsResult<Self> {
        let nu = data.cv.len();
        let nv = data.cv.first().map_or(0, |r| r.len());
        if nu == 0 || nv == 0 || data.cv.iter().any(|r| r.len() != nv) {
            return fail("BAD_GRID", "surface control points must form a non-empty rectangular grid.");
        }
        check_degree(data.degree_u, nu, "surface u")?;
        check_degree(data.degree_v, nv, "surface v")?;
        validate_knots(&data.knots_u, data.degree_u, nu, "surface knotsU")?;
        validate_knots(&data.knots_v, data.degree_v, nv, "surface knotsV")?;
        for (i, row) in data.cv.iter().enumerate() {
            check_cv(row, &format!("surface control point [{i}]"))?;
        }
        let clamped = clamp_surface(&data);
        Ok(Self {
            id: id.into(),
            data: clamped,
            trim: None,
            attributes: ObjectAttributes::default(),
        })
    }

    pub fn with_trim(mut self, trim: Option<Region>) -> Self {
        self.trim = trim;
        self
    }

    #[inline]
    pub fn count_u(&self) -> usize {
        self.data.cv.len()
    }

    #[inline]
    pub fn count_v(&self) -> usize {
        self.data.cv[0].len()
    }

    /// Control points flattened `u`-major (`index = i * count_v + j`).
    pub fn points(&self) -> Vec<Vec3> {
        self.data
            .cv
            .iter()
            .flat_map(|row| row.iter().map(|&h| from_homogeneous(h)))
            .collect()
    }

    pub fn weights(&self) -> Vec<f64> {
        self.data
            .cv
            .iter()
            .flat_map(|row| row.iter().map(|h| h[3]))
            .collect()
    }

    pub fn is_rational(&self) -> bool {
        self.data
            .cv
            .iter()
            .any(|row| row.iter().any(|h| (h[3] - 1.0).abs() > 1e-14))
    }

    #[inline]
    pub fn domain_u(&self) -> [f64; 2] {
        surface_domain_u(&self.data)
    }

    #[inline]
    pub fn domain_v(&self) -> [f64; 2] {
        surface_domain_v(&self.data)
    }

    #[inline]
    pub fn point_at(&self, u: f64, v: f64) -> Vec3 {
        surface_point(&self.data, u, v)
    }

    /// Unit normal `Su × Sv`, robust at poles.
    #[inline]
    pub fn normal_at(&self, u: f64, v: f64) -> Vec3 {
        safe_normal(&self.data, u, v)
    }

    #[inline]
    pub fn derivatives_at(&self, u: f64, v: f64, order: usize) -> Vec<Vec<Vec3>> {
        surface_derivs(&self.data, u, v, order)
    }

    #[inline]
    pub fn is_trimmed(&self) -> bool {
        self.trim.is_some()
    }

    /// Reverse surface normal in place by reversing the `v` direction, mirroring and re-orienting
    /// `trim` loops so `outer` remains CCW and `holes` remain CW.
    pub fn flip(&mut self) {
        if let Some(ref r) = self.trim {
            self.trim = Some(flip_region_v(&self.data, r));
        }
        self.data = flip_surface(&self.data);
    }

    pub fn transform(&mut self, m: &Xform) {
        self.data = transform_surface(&self.data, m);
    }
}

pub fn copy_region(r: &Region) -> Region {
    Region {
        outer: r.outer.iter().map(|&p| [p[0], p[1]] as Vec2).collect(),
        holes: r
            .holes
            .iter()
            .map(|h| h.iter().map(|&p| [p[0], p[1]] as Vec2).collect())
            .collect(),
    }
}

// ---------------------------------------------------------------- PolySurface

/// Multi-face B-Rep shell or solid composed of (possibly trimmed) [`NurbsSurface`] faces.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PolySurface {
    pub id: String,
    pub surfaces: Vec<NurbsSurface>,
    #[serde(default)]
    pub attributes: ObjectAttributes,
}

impl PolySurface {
    pub fn new(id: impl Into<String>, surfaces: Vec<NurbsSurface>) -> NurbsResult<Self> {
        if surfaces.is_empty() {
            return fail("EMPTY", "PolySurface::new: polysurface needs at least one surface.");
        }
        Ok(Self {
            id: id.into(),
            surfaces,
            attributes: ObjectAttributes::default(),
        })
    }

    pub fn transform(&mut self, m: &Xform) {
        for s in &mut self.surfaces {
            s.transform(m);
        }
    }
}

// ---------------------------------------------------------------- ModelObject

/// Polymorphic CAD document object: curve, single face, or multi-face polysurface.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum ModelObject {
    Curve(NurbsCurve),
    Surface(NurbsSurface),
    PolySurface(PolySurface),
}

impl ModelObject {
    pub fn id(&self) -> &str {
        match self {
            Self::Curve(c) => &c.id,
            Self::Surface(s) => &s.id,
            Self::PolySurface(p) => &p.id,
        }
    }

    pub fn set_id(&mut self, id: String) {
        match self {
            Self::Curve(c) => c.id = id,
            Self::Surface(s) => s.id = id,
            Self::PolySurface(p) => p.id = id,
        }
    }

    pub fn kind(&self) -> &'static str {
        match self {
            Self::Curve(_) => "curve",
            Self::Surface(_) => "surface",
            Self::PolySurface(_) => "polysurface",
        }
    }

    /// Rhino `ObjectType` bitmask code (`4` Curve, `8` Surface, `16` Polysurface).
    pub fn rhino_type_code(&self) -> u32 {
        match self {
            Self::Curve(_) => 4,
            Self::Surface(_) => 8,
            Self::PolySurface(_) => 16,
        }
    }

    pub fn attributes(&self) -> &ObjectAttributes {
        match self {
            Self::Curve(c) => &c.attributes,
            Self::Surface(s) => &s.attributes,
            Self::PolySurface(p) => &p.attributes,
        }
    }

    pub fn attributes_mut(&mut self) -> &mut ObjectAttributes {
        match self {
            Self::Curve(c) => &mut c.attributes,
            Self::Surface(s) => &mut s.attributes,
            Self::PolySurface(p) => &mut p.attributes,
        }
    }

    pub fn transform(&mut self, m: &Xform) {
        match self {
            Self::Curve(c) => c.transform(m),
            Self::Surface(s) => s.transform(m),
            Self::PolySurface(p) => p.transform(m),
        }
    }

    pub fn faces(&self) -> NurbsResult<Vec<NurbsSurface>> {
        match self {
            Self::Surface(s) => Ok(vec![s.clone()]),
            Self::PolySurface(p) => Ok(p.surfaces.clone()),
            Self::Curve(_) => fail("NOT_A_SURFACE", "Expected a surface or polysurface, got a curve."),
        }
    }

    pub fn from_faces(
        id: String,
        mut faces: Vec<NurbsSurface>,
        attrs: ObjectAttributes,
    ) -> NurbsResult<Self> {
        if faces.is_empty() {
            return fail("EMPTY", "ModelObject::from_faces: faces list is empty.");
        }
        if faces.len() == 1 {
            let mut f = faces.remove(0);
            f.id = id;
            f.attributes = attrs;
            Ok(Self::Surface(f))
        } else {
            let mut p = PolySurface::new(id, faces)?;
            p.attributes = attrs;
            Ok(Self::PolySurface(p))
        }
    }

    pub fn mesh_surface(&self, opts: TessellateOptions) -> NurbsResult<MeshData> {
        match self {
            Self::Surface(s) => Ok(tessellate_surface(&s.data, s.trim.as_ref(), opts)),
            Self::PolySurface(p) => {
                let meshes: Vec<MeshData> = p
                    .surfaces
                    .iter()
                    .map(|s| tessellate_surface(&s.data, s.trim.as_ref(), opts))
                    .collect();
                Ok(MeshData::merge(&meshes))
            }
            Self::Curve(_) => fail("NOT_A_SURFACE", "mesh_surface: expected surface or polysurface, got curve."),
        }
    }

    pub fn mesh_curve(&self, opts: TessellateOptions) -> NurbsResult<PolylineData> {
        match self {
            Self::Curve(c) => Ok(tessellate_curve(&c.data, opts)),
            _ => fail("NOT_A_CURVE", "mesh_curve: expected curve, got surface or polysurface."),
        }
    }

    /// Axis-aligned bounding box computed from tessellation at `tol`:
    /// returns `(8_rhino_corners, min, max)`.
    pub fn bounding_box(&self, tol: f64) -> ([Vec3; 8], Vec3, Vec3) {
        let opts = TessellateOptions {
            tolerance: Some(tol),
            max_divisions: None,
        };
        let positions: Vec<f32> = match self {
            Self::Curve(c) => tessellate_curve(&c.data, opts).positions,
            Self::Surface(_) | Self::PolySurface(_) => {
                self.mesh_surface(opts).unwrap_or_default().positions
            }
        };
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for chunk in positions.chunks_exact(3) {
            for k in 0..3 {
                let v = chunk[k] as f64;
                if v.is_finite() {
                    lo[k] = lo[k].min(v);
                    hi[k] = hi[k].max(v);
                }
            }
        }
        if !lo[0].is_finite() {
            lo = [0.0; 3];
            hi = [0.0; 3];
        }
        let corners = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [lo[0], hi[1], lo[2]],
            [lo[0], lo[1], hi[2]],
            [hi[0], lo[1], hi[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        (corners, lo, hi)
    }

    /// Convert into a studio/blueprint/diagnostic [`RenderItem`] with scale-adaptive tessellated geometry,
    /// PBR material, outward-oriented normals, classified semantic B-Rep edges, trimmed NURBS UV isocurves,
    /// and canonical `[F0..Fn]` face selector sample labels.
    pub fn to_render_item(&self, tol: f64) -> RenderItem {
        let attrs = self.attributes();
        let obj_id = self.id().to_string();
        let display_name = attrs.name.clone().unwrap_or_else(|| obj_id.clone());

        match self {
            Self::Curve(c) => {
                let disp_tol = (default_tolerance(&c.points()) * 0.1).max(tol);
                let opts = TessellateOptions {
                    tolerance: Some(disp_tol),
                    max_divisions: None,
                };
                let color = attrs.color.unwrap_or([0x24, 0x30, 0x40]);
                let poly = tessellate_curve(&c.data, opts);
                RenderItem::from_curve(display_name, poly, color)
                    .with_id(obj_id)
                    .with_material(attrs.metallic, attrs.roughness)
            }
            Self::Surface(s) => {
                let faces = std::slice::from_ref(s);
                let disp_tol = if s.is_trimmed() {
                    tol
                } else {
                    (default_tolerance(&s.points()) * 0.1).max(tol)
                };
                let opts = TessellateOptions {
                    tolerance: Some(disp_tol),
                    max_divisions: None,
                };
                let color = attrs.color.unwrap_or([0x8C, 0x9E, 0xB2]);
                let mut mesh = tessellate_surface(&s.data, s.trim.as_ref(), opts);
                let (closed, signs, edge_polylines, typed_edges, uv_polylines, face_labels) =
                    extract_brep_diagnostics(faces, tol);
                if signs[0] < 0.0 {
                    flip_mesh_normals(&mut mesh);
                }
                RenderItem::from_mesh(display_name, mesh, color)
                    .with_id(obj_id)
                    .with_material(attrs.metallic, attrs.roughness)
                    .with_edges(edge_polylines)
                    .with_diagnostics(closed, typed_edges, uv_polylines, face_labels)
            }
            Self::PolySurface(p) => {
                let color = attrs.color.unwrap_or([0x8C, 0x9E, 0xB2]);
                let (closed, signs, edge_polylines, typed_edges, uv_polylines, face_labels) =
                    extract_brep_diagnostics(&p.surfaces, tol);
                let meshes: Vec<MeshData> = p
                    .surfaces
                    .iter()
                    .enumerate()
                    .map(|(fi, s)| {
                        let disp_tol = if s.is_trimmed() {
                            tol
                        } else {
                            (default_tolerance(&s.points()) * 0.1).max(tol)
                        };
                        let mut m = tessellate_surface(
                            &s.data,
                            s.trim.as_ref(),
                            TessellateOptions {
                                tolerance: Some(disp_tol),
                                max_divisions: None,
                            },
                        );
                        if signs.get(fi).copied().unwrap_or(1.0) < 0.0 {
                            flip_mesh_normals(&mut m);
                        }
                        m
                    })
                    .collect();
                let mesh = MeshData::merge(&meshes);
                RenderItem::from_mesh(display_name, mesh, color)
                    .with_id(obj_id)
                    .with_material(attrs.metallic, attrs.roughness)
                    .with_edges(edge_polylines)
                    .with_diagnostics(closed, typed_edges, uv_polylines, face_labels)
            }
        }
    }
}

fn flip_mesh_normals(mesh: &mut MeshData) {
    for n in &mut mesh.normals {
        *n = -*n;
    }
}

type BrepDiagTuple = (
    bool,
    Vec<f64>,
    Vec<Vec<Vec3>>,
    Vec<TypedEdgePolyline>,
    Vec<Vec<Vec3>>,
    Vec<FaceLabel3D>,
);

fn extract_brep_diagnostics(faces: &[NurbsSurface], tol: f64) -> BrepDiagTuple {
    let closed = is_closed_solid(faces, tol);
    let signs = if closed {
        outward_signs(faces, faces)
    } else {
        vec![1.0; faces.len()]
    };

    // 1. Canonical B-Rep edges classified into Sharp / Tangent / Seam / Naked / NonManifold.
    let raw_edges = brep_edges(faces, tol);
    let mut studio_edges = Vec::with_capacity(raw_edges.len());
    let mut typed_edges = Vec::with_capacity(raw_edges.len());

    for (edge_index, e) in raw_edges.into_iter().enumerate() {
        if e.points.len() < 2 {
            continue;
        }
        let mut pts = e.points;
        if e.closed && distance(pts[0], *pts.last().unwrap()) > 1e-9 {
            let first = pts[0];
            pts.push(first);
        }

        let role = match e.kind {
            EdgeKind::Naked => EdgeRole::Naked,
            EdgeKind::Seam => EdgeRole::Seam,
            EdgeKind::Mated => {
                if e.faces.len() > 2 {
                    EdgeRole::NonManifold
                } else if e.faces.len() == 2 && e.faces[0] < faces.len() && e.faces[1] < faces.len()
                {
                    let (f0, f1) = (e.faces[0], e.faces[1]);
                    let mid = polyline_midpoint(&pts);
                    let uv0 = surface_closest_param(&faces[f0].data, mid);
                    let uv1 = surface_closest_param(&faces[f1].data, mid);
                    let n0 = scale(faces[f0].normal_at(uv0[0], uv0[1]), signs[f0]);
                    let n1 = scale(faces[f1].normal_at(uv1[0], uv1[1]), signs[f1]);
                    let cos_ang = dot(n0, n1);
                    if !closed && f0 != f1 && cos_ang < -0.96 {
                        EdgeRole::NonManifold
                    } else if cos_ang >= 0.978 {
                        EdgeRole::Tangent
                    } else {
                        EdgeRole::Sharp
                    }
                } else {
                    EdgeRole::Sharp
                }
            }
        };

        if role != EdgeRole::Seam {
            studio_edges.push(pts.clone());
        }
        typed_edges.push(TypedEdgePolyline {
            edge_index,
            role,
            points: pts,
        });
    }

    // 2. Trimmed interior NURBS (u, v) isoparametric curves.
    let k_iso = if faces.len() > 36 {
        1usize
    } else if faces.len() > 16 {
        2usize
    } else {
        3usize
    };
    let steps = 36usize;
    let mut uv_polylines = Vec::new();

    for f in faces {
        let [u0, u1] = f.domain_u();
        let [v0, v1] = f.domain_v();
        if (u1 - u0).abs() <= 1e-12 || (v1 - v0).abs() <= 1e-12 {
            continue;
        }
        let reg = if f.is_trimmed() {
            Some(face_region(f))
        } else {
            None
        };

        // Constant-u isocurves
        for iu in 1..=k_iso {
            let u = u0 + (u1 - u0) * (iu as f64 / (k_iso + 1) as f64);
            collect_trimmed_isocurve(
                f,
                reg.as_ref(),
                steps,
                |t| [u, v0 + (v1 - v0) * t],
                &mut uv_polylines,
            );
        }
        // Constant-v isocurves
        for iv in 1..=k_iso {
            let v = v0 + (v1 - v0) * (iv as f64 / (k_iso + 1) as f64);
            collect_trimmed_isocurve(
                f,
                reg.as_ref(),
                steps,
                |t| [u0 + (u1 - u0) * t, v],
                &mut uv_polylines,
            );
        }
    }

    // 3. Canonical [F0..Fn] face interior sample labels (with multi-azimuth UV candidates so
    //    360° revolved cylinders/fillets and holed trimmed decks always expose a camera-facing sample).
    let face_labels: Vec<FaceLabel3D> = faces
        .iter()
        .enumerate()
        .map(|(fi, f)| {
            let sign = signs[fi];
            let (pt, raw_n, _uv) = face_sample(f);
            let primary_n = scale(raw_n, sign);
            let [u0, u1] = f.domain_u();
            let [v0, v1] = f.domain_v();
            let reg = if f.is_trimmed() {
                Some(face_region(f))
            } else {
                None
            };
            let mut candidates = Vec::with_capacity(13);
            for &uf in &[0.14, 0.38, 0.62, 0.86] {
                for &vf in &[0.26, 0.50, 0.74] {
                    let u = u0 + (u1 - u0) * uf;
                    let v = v0 + (v1 - v0) * vf;
                    if reg.as_ref().is_none_or(|r| point_in_region([u, v], r)) {
                        let c_pt = f.point_at(u, v);
                        let c_n = scale(f.normal_at(u, v), sign);
                        candidates.push((c_pt, c_n));
                    }
                }
            }
            candidates.push((pt, primary_n));
            FaceLabel3D {
                face_index: fi,
                point: pt,
                normal: primary_n,
                candidates,
            }
        })
        .collect();

    (
        closed,
        signs,
        studio_edges,
        typed_edges,
        uv_polylines,
        face_labels,
    )
}

fn polyline_midpoint(pts: &[Vec3]) -> Vec3 {
    if pts.is_empty() {
        return [0.0; 3];
    }
    if pts.len() == 2 {
        return scale(add(pts[0], pts[1]), 0.5);
    }
    pts[pts.len() / 2]
}

fn collect_trimmed_isocurve<F>(
    face: &NurbsSurface,
    reg: Option<&Region>,
    steps: usize,
    uv_at: F,
    out: &mut Vec<Vec<Vec3>>,
) where
    F: Fn(f64) -> Vec2,
{
    let inside = |uv: Vec2| -> bool {
        match reg {
            None => true,
            Some(r) => point_in_region(uv, r),
        }
    };

    let mut cur: Vec<Vec3> = Vec::new();
    let mut prev_t = 0.0;
    let prev_uv = uv_at(0.0);
    let mut prev_in = inside(prev_uv);
    if prev_in {
        cur.push(face.point_at(prev_uv[0], prev_uv[1]));
    }

    for k in 1..=steps {
        let t = k as f64 / steps as f64;
        let uv = uv_at(t);
        let is_in = inside(uv);

        if prev_in != is_in {
            // 6-step binary search for crisp trim boundary endpoint
            let (mut lo_t, mut hi_t) = if prev_in { (prev_t, t) } else { (t, prev_t) };
            for _ in 0..6 {
                let mid_t = 0.5 * (lo_t + hi_t);
                if inside(uv_at(mid_t)) {
                    lo_t = mid_t;
                } else {
                    hi_t = mid_t;
                }
            }
            let b_uv = uv_at(lo_t);
            let b_pt = face.point_at(b_uv[0], b_uv[1]);
            if prev_in {
                cur.push(b_pt);
                if cur.len() >= 2 {
                    out.push(std::mem::take(&mut cur));
                } else {
                    cur.clear();
                }
            } else {
                cur.clear();
                cur.push(b_pt);
            }
        }

        if is_in {
            cur.push(face.point_at(uv[0], uv[1]));
        }

        prev_t = t;
        prev_in = is_in;
    }

    if cur.len() >= 2 {
        out.push(cur);
    }
}
