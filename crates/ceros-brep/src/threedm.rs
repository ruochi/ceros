//! Pure-Rust Rhino `.3dm` (openNURBS archive version 60) binary writer & reader.
//!
//! - [`export_3dm`]: Serializes [`ModelObject`] curves (`ON_NurbsCurve`), untrimmed surfaces
//!   (`ON_NurbsSurface`), and trimmed surfaces / multi-face polysurfaces (`ON_Brep` via
//!   [`brep_topology`] + [`encode_on_brep`]) with unit metadata, object names, and RGB colors.
//! - [`import_3dm`]: Parses `.3dm` v60/v70/v80 binary archives (`ON_NurbsCurve`, `ON_LineCurve`,
//!   `ON_PolylineCurve`, `ON_ArcCurve`, `ON_NurbsSurface`, `ON_PlaneSurface`, `ON_RevSurface`,
//!   and `ON_Brep` with 2D `c2` parameter-space trim loops -> [`Region`]) back into [`ModelObject`]s.

use std::f64::consts::PI;

use ceros_core::arc::make_arc;
use ceros_core::construct::{line_curve, polyline_curve, revolve, Plane};
use ceros_core::curve::CurveData;
use ceros_core::errors::{fail, NurbsResult};
use ceros_core::geom2d::{orient, region_area, signed_area, Region};
use ceros_core::knot_ops::{clamp_curve, clamp_surface, reverse_curve, sub_curve};
use ceros_core::knots::{full_knots, reparam_knots, rhino_knots};
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::surface::SurfaceData;
use ceros_core::tessellate::tessellate_curve;
use ceros_core::vec::{add, distance, from_homogeneous, to_homogeneous, Vec2, Vec3};

use crate::brep::{is_closed_solid, orient_outward};
use crate::import_cad::ImportReport;
use crate::objects::{ModelObject, NurbsCurve, NurbsSurface, ObjectAttributes};
use crate::step::StepUnit;
use crate::topo::{brep_topology, crc32, encode_on_brep};

// ---------------------------------------------------------------- openNURBS Typecodes & Class UUIDs

const HEADER_V60: &[u8; 32] = b"3D Geometry File Format       60";

const TCODE_SHORT: u32 = 0x8000_0000;
const TCODE_CRC: u32 = 0x0000_8000;

const TCODE_COMMENTBLOCK: u32 = 0x0000_0001;
const TCODE_ENDOFFILE: u32 = 0x0000_7FFF;
const TCODE_ENDOFTABLE: u32 = 0xFFFF_FFFF;

const TCODE_PROPERTIES_TABLE: u32 = 0x1000_0014;
const TCODE_PROPERTIES_OPENNURBS_VERSION: u32 = 0xA000_0026;
const TCODE_PROPERTIES_REVISIONHISTORY: u32 = 0x2000_8021;
const TCODE_PROPERTIES_APPLICATION: u32 = 0x2000_8024;

const TCODE_SETTINGS_TABLE: u32 = 0x1000_0015;
const TCODE_SETTINGS_UNITSANDTOLERANCES: u32 = 0x2000_8031;

const TCODE_MATERIAL_TABLE: u32 = 0x1000_0010;
const TCODE_LAYER_TABLE: u32 = 0x1000_0011;
const TCODE_LAYER_RECORD: u32 = 0x2000_8050;
const TCODE_LIGHT_TABLE: u32 = 0x1000_0012;
const TCODE_OBJECT_TABLE: u32 = 0x1000_0013;
const TCODE_OBJECT_RECORD: u32 = 0x2000_8070;
const TCODE_OBJECT_RECORD_TYPE: u32 = 0x8200_0071;
const TCODE_OBJECT_RECORD_ATTRIBUTES: u32 = 0x0200_8072;
const TCODE_OBJECT_RECORD_END: u32 = 0x8200_007F;

const TCODE_BITMAP_TABLE: u32 = 0x1000_0016;
const TCODE_GROUP_TABLE: u32 = 0x1000_0018;
const TCODE_FONT_TABLE: u32 = 0x1000_0019;
const TCODE_DIMSTYLE_TABLE: u32 = 0x1000_0020;
const TCODE_INSTANCE_DEFINITION_TABLE: u32 = 0x1000_0021;
const TCODE_HATCHPATTERN_TABLE: u32 = 0x1000_0022;
const TCODE_LINETYPE_TABLE: u32 = 0x1000_0023;
const TCODE_TEXTURE_MAPPING_TABLE: u32 = 0x1000_0025;
const TCODE_HISTORYRECORD_TABLE: u32 = 0x1000_0026;

const TCODE_ANONYMOUS_CHUNK: u32 = 0x4000_0000 | TCODE_CRC;
const TCODE_OPENNURBS_CLASS: u32 = 0x0002_7FFA;
const TCODE_OPENNURBS_CLASS_UUID: u32 = 0x0002_FFFB;
const TCODE_OPENNURBS_CLASS_DATA: u32 = 0x0002_FFFC;
const TCODE_OPENNURBS_CLASS_END: u32 = 0x8002_7FFF;

const UUID_BREP: &str = "60B5DBC5-E660-11D3-BFE4-0010830122F0";
const UUID_NURBS_CURVE: &str = "4ED7D4DD-E947-11D3-BFE5-0010830122F0";
const UUID_LINE_CURVE: &str = "4ED7D4DB-E947-11D3-BFE5-0010830122F0";
const UUID_POLYLINE_CURVE: &str = "4ED7D4E6-E947-11D3-BFE5-0010830122F0";
const UUID_ARC_CURVE: &str = "CF33BE2A-09B4-11D4-BFFB-0010830122F0";
const UUID_NURBS_SURFACE: &str = "4ED7D4DE-E947-11D3-BFE5-0010830122F0";
const UUID_PLANE_SURFACE: &str = "4ED7D4DF-E947-11D3-BFE5-0010830122F0";
const UUID_REV_SURFACE: &str = "A16220D3-163B-11D4-8000-0010830122F0";
const UUID_LAYER: &str = "95809813-E985-11D3-BFE5-0010830122F0";

// ============================================================================
// Public Export API (`export_3dm`)
// ============================================================================

/// Export `objects` into a pure-Rust Rhino `.3dm` (openNURBS v60) binary file,
/// returning `(bytes, warnings)`.
pub fn export_3dm(
    objects: &[ModelObject],
    unit: StepUnit,
    tol: f64,
) -> (Vec<u8>, Vec<String>) {
    let tol = if tol.is_finite() && tol > 0.0 {
        tol
    } else {
        1e-3
    };
    let mut warnings = Vec::new();
    let mut w = Writer3dm::new();

    // 1. 32-byte 3DM file magic header
    w.raw(HEADER_V60);

    // 2. TCODE_COMMENTBLOCK
    w.begin(TCODE_COMMENTBLOCK);
    let comment = b" Ceros pure-Rust openNURBS v60 3DM exporter\n\x1a\0";
    w.raw(comment);
    w.end();

    // 3. TCODE_PROPERTIES_TABLE
    w.begin(TCODE_PROPERTIES_TABLE);
    w.short(TCODE_PROPERTIES_OPENNURBS_VERSION, 2_425_133_316);
    write_revision_history(&mut w);
    w.begin(TCODE_PROPERTIES_APPLICATION);
    w.version(1, 0);
    w.wstring("ceros");
    w.wstring("https://github.com/ruochi/ceros");
    w.wstring("Ceros NURBS / B-Rep CAD Engine");
    w.end();
    w.short(TCODE_ENDOFTABLE, 0);
    w.end();

    // 4. TCODE_SETTINGS_TABLE (Units & Tolerances)
    w.begin(TCODE_SETTINGS_TABLE);
    w.begin(TCODE_SETTINGS_UNITSANDTOLERANCES);
    w.i32(102); // version
    w.i32(rhino_unit_code(unit));
    w.f64(tol); // m_absolute_tolerance
    w.f64(1.0_f64.to_radians()); // m_angle_tolerance (1 deg)
    w.f64(0.01); // m_relative_tolerance (1%)
    w.i32(0); // decimal display mode
    w.i32(3); // display precision
    w.f64(tol); // page absolute tolerance
    w.i32(0);
    w.end();
    w.short(TCODE_ENDOFTABLE, 0);
    w.end();

    // 5. Empty prerequisite tables + 1 Default Layer in TCODE_LAYER_TABLE
    for &empty_table in &[
        TCODE_BITMAP_TABLE,
        TCODE_TEXTURE_MAPPING_TABLE,
        TCODE_MATERIAL_TABLE,
        TCODE_LINETYPE_TABLE,
    ] {
        write_empty_table(&mut w, empty_table);
    }

    w.begin(TCODE_LAYER_TABLE);
    write_default_layer_record(&mut w);
    w.short(TCODE_ENDOFTABLE, 0);
    w.end();

    for &empty_table in &[
        TCODE_GROUP_TABLE,
        TCODE_FONT_TABLE,
        TCODE_DIMSTYLE_TABLE,
        TCODE_LIGHT_TABLE,
        TCODE_HATCHPATTERN_TABLE,
        TCODE_INSTANCE_DEFINITION_TABLE,
    ] {
        write_empty_table(&mut w, empty_table);
    }

    // 6. TCODE_OBJECT_TABLE
    w.begin(TCODE_OBJECT_TABLE);
    for (idx, obj) in objects.iter().enumerate() {
        let attrs = obj.attributes();
        let name_opt = attrs
            .name
            .as_deref()
            .filter(|s| !s.is_empty());

        match obj {
            ModelObject::Curve(c) => {
                w.begin(TCODE_OBJECT_RECORD);
                w.short(TCODE_OBJECT_RECORD_TYPE, 4); // ON::curve_object
                write_nurbs_curve_class(&mut w, &c.data);
                write_object_attributes(&mut w, idx, obj.id(), name_opt, attrs.color);
                w.short(TCODE_OBJECT_RECORD_END, 0);
                w.end();
            }
            ModelObject::Surface(s) if !s.is_trimmed() => {
                w.begin(TCODE_OBJECT_RECORD);
                w.short(TCODE_OBJECT_RECORD_TYPE, 8); // ON::surface_object
                write_nurbs_surface_class(&mut w, &s.data);
                write_object_attributes(&mut w, idx, obj.id(), name_opt, attrs.color);
                w.short(TCODE_OBJECT_RECORD_END, 0);
                w.end();
            }
            ModelObject::Surface(s) => {
                let brep_bytes = encode_on_brep(&brep_topology(std::slice::from_ref(s), tol, false));
                w.begin(TCODE_OBJECT_RECORD);
                w.short(TCODE_OBJECT_RECORD_TYPE, 16); // ON::brep_object
                w.subchunk_bytes(&brep_bytes);
                write_object_attributes(&mut w, idx, obj.id(), name_opt, attrs.color);
                w.short(TCODE_OBJECT_RECORD_END, 0);
                w.end();
            }
            ModelObject::PolySurface(p) => {
                if p.surfaces.is_empty() {
                    warnings.push(format!("3DM: empty PolySurface '{}' skipped.", obj.id()));
                    continue;
                }
                let mut faces = p.surfaces.clone();
                if faces.len() > 1 && is_closed_solid(&faces, tol) {
                    orient_outward(&mut faces);
                }
                let brep_bytes = encode_on_brep(&brep_topology(&faces, tol, true));
                w.begin(TCODE_OBJECT_RECORD);
                w.short(TCODE_OBJECT_RECORD_TYPE, 16); // ON::brep_object
                w.subchunk_bytes(&brep_bytes);
                write_object_attributes(&mut w, idx, obj.id(), name_opt, attrs.color);
                w.short(TCODE_OBJECT_RECORD_END, 0);
                w.end();
            }
        }
    }
    w.short(TCODE_ENDOFTABLE, 0);
    w.end();

    write_empty_table(&mut w, TCODE_HISTORYRECORD_TABLE);

    // 7. TCODE_ENDOFFILE (8-byte total archive byte count including this 20-byte chunk)
    let total_len = (w.buf.len() + 20) as i64;
    w.begin(TCODE_ENDOFFILE);
    w.i64(total_len);
    w.end();

    (w.buf, warnings)
}

fn rhino_unit_code(unit: StepUnit) -> i32 {
    match unit {
        StepUnit::Mm => 2,
        StepUnit::Cm => 3,
        StepUnit::M => 4,
        StepUnit::Inch => 8,
    }
}

// ============================================================================
// Binary 3DM Archive Writer Helpers
// ============================================================================

struct OpenChunk {
    tcode: u32,
    start: usize,
    seg: usize,
    crc: u32,
}

struct Writer3dm {
    buf: Vec<u8>,
    stack: Vec<OpenChunk>,
}

impl Writer3dm {
    fn new() -> Self {
        Self {
            buf: Vec::with_capacity(16 * 1024),
            stack: Vec::new(),
        }
    }

    #[inline]
    fn raw(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    #[inline]
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    #[inline]
    fn u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn i64(&mut self, v: i64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn f64s(&mut self, vs: &[f64]) {
        for &v in vs {
            self.f64(v);
        }
    }

    #[inline]
    fn version(&mut self, major: u8, minor: u8) {
        self.u8(major * 16 + minor);
    }

    /// `ON_wString`: `i32` UTF-16 code-unit length (0 for empty, else `utf16.len() + 1` with NUL).
    fn wstring(&mut self, s: &str) {
        if s.is_empty() {
            self.i32(0);
            return;
        }
        let units: Vec<u16> = s.encode_utf16().collect();
        self.i32((units.len() + 1) as i32);
        for u in units {
            self.u16(u);
        }
        self.u16(0);
    }

    fn uuid_str(&mut self, s: &str) {
        let h: String = s.chars().filter(|&c| c != '-').collect();
        let d1 = u32::from_str_radix(&h[0..8], 16).unwrap_or(0);
        let d2 = u16::from_str_radix(&h[8..12], 16).unwrap_or(0);
        let d3 = u16::from_str_radix(&h[12..16], 16).unwrap_or(0);
        self.u32(d1);
        self.u16(d2);
        self.u16(d3);
        for i in (16..32).step_by(2) {
            self.u8(u8::from_str_radix(&h[i..i + 2], 16).unwrap_or(0));
        }
    }

    fn deterministic_uuid(&mut self, seed_idx: usize, tag: &str) {
        let h1 = crc32(tag.as_bytes(), (seed_idx as u32).wrapping_mul(0x9E37_79B9));
        let h2 = crc32(b"ceros-3dm-v60", h1 ^ (seed_idx as u32));
        let h3 = crc32(tag.as_bytes(), h2.rotate_left(13));
        let h4 = crc32(b"opennurbs-uuid", h3.rotate_right(7));
        self.u32(h1);
        self.u16((h2 & 0xFFFF) as u16);
        self.u16((((h2 >> 16) & 0x0FFF) as u16) | 0x4000); // RFC 4122 v4
        let mut tail = [0u8; 8];
        tail[0..4].copy_from_slice(&h3.to_le_bytes());
        tail[4..8].copy_from_slice(&h4.to_le_bytes());
        tail[0] = (tail[0] & 0x3F) | 0x80;
        self.raw(&tail);
    }

    fn pause_parent(&mut self) {
        if let Some(p) = self.stack.last_mut() {
            if (p.tcode & TCODE_CRC) != 0 && self.buf.len() > p.seg {
                p.crc = crc32(&self.buf[p.seg..], p.crc);
            }
        }
    }

    fn resume_parent(&mut self) {
        let len = self.buf.len();
        if let Some(p) = self.stack.last_mut() {
            p.seg = len;
        }
    }

    fn begin(&mut self, tcode: u32) {
        self.pause_parent();
        self.u32(tcode);
        self.i64(0);
        let pos = self.buf.len();
        self.stack.push(OpenChunk {
            tcode,
            start: pos,
            seg: pos,
            crc: 0,
        });
    }

    fn end(&mut self) {
        let c = self.stack.pop().expect("unbalanced 3dm chunk");
        if (c.tcode & TCODE_CRC) != 0 {
            let final_crc = crc32(&self.buf[c.seg..], c.crc);
            self.u32(final_crc);
        }
        let body_len = (self.buf.len() - c.start) as i64;
        self.buf[(c.start - 8)..c.start].copy_from_slice(&body_len.to_le_bytes());
        self.resume_parent();
    }

    fn short(&mut self, tcode: u32, val: i64) {
        self.pause_parent();
        self.u32(tcode);
        self.i64(val);
        self.resume_parent();
    }

    /// Splice a pre-encoded subchunk (such as `encode_on_brep`) without polluting parent CRC.
    fn subchunk_bytes(&mut self, encoded_chunk: &[u8]) {
        self.pause_parent();
        self.raw(encoded_chunk);
        self.resume_parent();
    }
}

fn write_empty_table(w: &mut Writer3dm, table_tcode: u32) {
    w.begin(table_tcode);
    w.short(TCODE_ENDOFTABLE, 0);
    w.end();
}

fn write_revision_history(w: &mut Writer3dm) {
    w.begin(TCODE_PROPERTIES_REVISIONHISTORY);
    w.version(1, 0);
    w.wstring(""); // created_by
    // create_time (8 x i32 struct tm: sec, min, hour, mday, mon, year_since_1900, wday, yday)
    for &v in &[0i32, 0, 12, 1, 0, 126, 4, 0] {
        w.i32(v);
    }
    w.wstring(""); // last_edited_by
    for &v in &[0i32, 0, 12, 1, 0, 126, 4, 0] {
        w.i32(v);
    }
    w.i32(1); // revision_count
    w.end();
}

fn write_default_layer_record(w: &mut Writer3dm) {
    w.begin(TCODE_LAYER_RECORD);
    w.begin(TCODE_OPENNURBS_CLASS);
    w.begin(TCODE_OPENNURBS_CLASS_UUID);
    w.uuid_str(UUID_LAYER);
    w.end();
    w.begin(TCODE_OPENNURBS_CLASS_DATA);
    w.version(1, 11);
    w.i32(0); // layer_index = 0
    w.i32(1); // visible = true
    w.i32(0); // locked = false
    w.i32(0); // color = black [0,0,0,0]
    w.i32(-1); // linetype_index = -1 (continuous)
    w.i32(-1); // render_material_index = -1
    w.i32(0); // mode = normal_layer
    w.u32(0); // plot_color
    w.f64(0.0); // plot_weight_mm
    w.wstring("Default");
    w.u8(1); // bExpanded = true
    w.i32(0); // m_extension_bits
    w.deterministic_uuid(0, "DefaultLayer");
    w.raw(&[0u8; 16]); // parent_layer_id = nil
    w.i32(0); // iges_level
    // Empty rendering attributes anonymous chunk
    w.begin(TCODE_ANONYMOUS_CHUNK);
    w.version(1, 0);
    w.end();
    w.raw(&[0u8; 16]); // display_material_id = nil
    w.end();
    w.short(TCODE_OPENNURBS_CLASS_END, 0);
    w.end();
    w.end();
}

fn write_object_attributes(
    w: &mut Writer3dm,
    seed_idx: usize,
    id: &str,
    name: Option<&str>,
    color: Option<[u8; 3]>,
) {
    w.begin(TCODE_OBJECT_RECORD_ATTRIBUTES);
    w.version(2, 13);
    w.deterministic_uuid(seed_idx + 1, id);
    w.i32(0); // m_layer_index = 0 ("Default")

    if let Some(n) = name {
        if !n.is_empty() {
            w.u8(0x01); // tag 1: m_name
            w.wstring(n);
        }
    }
    if let Some([r, g, b]) = color {
        w.u8(0x06); // tag 6: m_color (RGBA with inverted alpha: 0 = opaque)
        w.raw(&[r, g, b, 0]);
        w.u8(0x0D); // tag 13: m_color_source
        w.u8(1); // ON::color_from_object
    }
    w.u8(0x00); // end of ON_3dmObjectAttributes TLV stream
    w.end();
}

fn write_nurbs_curve_class(w: &mut Writer3dm, c: &CurveData) {
    let rational = c.cv.iter().any(|h| (h[3] - 1.0).abs() > 1e-14);
    w.begin(TCODE_OPENNURBS_CLASS);
    w.begin(TCODE_OPENNURBS_CLASS_UUID);
    w.uuid_str(UUID_NURBS_CURVE);
    w.end();
    w.begin(TCODE_OPENNURBS_CLASS_DATA);
    w.version(1, 1);
    w.i32(3); // dim = 3
    w.i32(i32::from(rational));
    w.i32((c.degree + 1) as i32);
    w.i32(c.cv.len() as i32);
    w.i32(0);
    w.i32(0);
    w.f64s(&[1.0, 0.0, 0.0, -1.0, 0.0, 0.0]);
    let rk = rhino_knots(&c.knots);
    w.i32(rk.len() as i32);
    w.f64s(&rk);
    w.i32(c.cv.len() as i32);
    for &h in &c.cv {
        if rational {
            w.f64s(&h);
        } else {
            let p = from_homogeneous(h);
            w.f64s(&p);
        }
    }
    w.u8(0); // SubD friendly flag = false
    w.end();
    w.short(TCODE_OPENNURBS_CLASS_END, 0);
    w.end();
}

fn write_nurbs_surface_class(w: &mut Writer3dm, s: &SurfaceData) {
    let rational = s
        .cv
        .iter()
        .any(|row| row.iter().any(|h| (h[3] - 1.0).abs() > 1e-14));
    let nu = s.cv.len();
    let nv = s.cv[0].len();
    w.begin(TCODE_OPENNURBS_CLASS);
    w.begin(TCODE_OPENNURBS_CLASS_UUID);
    w.uuid_str(UUID_NURBS_SURFACE);
    w.end();
    w.begin(TCODE_OPENNURBS_CLASS_DATA);
    w.version(1, 0);
    w.i32(3);
    w.i32(i32::from(rational));
    w.i32((s.degree_u + 1) as i32);
    w.i32((s.degree_v + 1) as i32);
    w.i32(nu as i32);
    w.i32(nv as i32);
    w.i32(0);
    w.i32(0);
    w.f64s(&[1.0, 0.0, 0.0, -1.0, 0.0, 0.0]);
    let rku = rhino_knots(&s.knots_u);
    let rkv = rhino_knots(&s.knots_v);
    w.i32(rku.len() as i32);
    w.f64s(&rku);
    w.i32(rkv.len() as i32);
    w.f64s(&rkv);
    w.i32((nu * nv) as i32);
    for row in &s.cv {
        for &h in row {
            if rational {
                w.f64s(&h);
            } else {
                let p = from_homogeneous(h);
                w.f64s(&p);
            }
        }
    }
    w.end();
    w.short(TCODE_OPENNURBS_CLASS_END, 0);
    w.end();
}

// ============================================================================
// Public Import API (`import_3dm`)
// ============================================================================

/// Parse a Rhino `.3dm` binary file into Ceros [`ModelObject`]s, preserving exact NURBS control
/// grids, `ON_Brep` 2D parameter-space trim regions, object names, and RGB colors.
pub fn import_3dm(bytes: &[u8], tol: f64) -> NurbsResult<ImportReport> {
    let tol = if tol.is_finite() && tol > 0.0 {
        tol
    } else {
        1e-3
    };
    if bytes.len() < 44 || !bytes.starts_with(b"3D Geometry File Format") {
        return fail(
            "BAD_3DM",
            "import_3dm: missing '3D Geometry File Format' 3DM magic header.",
        );
    }

    let ver_str = std::str::from_utf8(&bytes[24..32]).unwrap_or("").trim();
    let archive_ver: usize = ver_str.parse().unwrap_or(0);
    if archive_ver < 50 {
        return fail(
            "UNSUPPORTED_3DM_VERSION",
            format!("import_3dm: archive version '{ver_str}' (< 50) is not supported; save as Rhino 5/6/7/8."),
        );
    }

    let mut warnings = Vec::new();
    let mut objects = Vec::new();
    let mut obj_idx = 0usize;
    let mut face_idx = 0usize;

    let mut pos = 32usize;
    while let Some(ch) = read_chunk_header(bytes, pos) {
        if ch.tcode == TCODE_ENDOFFILE {
            break;
        }
        if ch.tcode == TCODE_OBJECT_TABLE {
            let mut p = ch.data_start;
            while p < ch.data_end {
                let Some(rec) = read_chunk_header(bytes, p) else {
                    break;
                };
                if rec.tcode == TCODE_ENDOFTABLE {
                    break;
                }
                if rec.tcode == TCODE_OBJECT_RECORD {
                    parse_object_record(
                        &bytes[rec.data_start..rec.data_end],
                        tol,
                        &mut obj_idx,
                        &mut face_idx,
                        &mut objects,
                        &mut warnings,
                    );
                }
                p = rec.next_pos;
            }
        }
        pos = ch.next_pos;
    }

    Ok(ImportReport { objects, warnings })
}

// ============================================================================
// Binary 3DM Chunk & OpenNURBS Geometry Readers
// ============================================================================

#[derive(Clone, Copy)]
struct ChunkView {
    tcode: u32,
    data_start: usize,
    data_end: usize,
    next_pos: usize,
}

fn read_chunk_header(buf: &[u8], pos: usize) -> Option<ChunkView> {
    if pos + 12 > buf.len() {
        return None;
    }
    let tcode = u32::from_le_bytes(buf[pos..pos + 4].try_into().ok()?);
    let val = i64::from_le_bytes(buf[pos + 4..pos + 12].try_into().ok()?);
    let is_short = (tcode & TCODE_SHORT) != 0;
    if is_short {
        Some(ChunkView {
            tcode,
            data_start: pos + 12,
            data_end: pos + 12,
            next_pos: pos + 12,
        })
    } else {
        if val < 0 {
            return None;
        }
        let body_len = val as usize;
        let next_pos = pos.checked_add(12)?.checked_add(body_len)?;
        if next_pos > buf.len() {
            return None;
        }
        let crc_bytes = if (tcode & TCODE_CRC) != 0 { 4usize } else { 0usize };
        if body_len < crc_bytes {
            return None;
        }
        let data_start = pos + 12;
        let data_end = next_pos - crc_bytes;
        Some(ChunkView {
            tcode,
            data_start,
            data_end,
            next_pos,
        })
    }
}

struct Reader<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Reader<'a> {
    fn new(b: &'a [u8]) -> Self {
        Self { b, i: 0 }
    }

    #[inline]
    fn rem(&self) -> usize {
        self.b.len().saturating_sub(self.i)
    }

    fn skip(&mut self, n: usize) -> Option<()> {
        if self.i + n <= self.b.len() {
            self.i += n;
            Some(())
        } else {
            None
        }
    }

    fn u8(&mut self) -> Option<u8> {
        let v = *self.b.get(self.i)?;
        self.i += 1;
        Some(v)
    }

    fn u16(&mut self) -> Option<u16> {
        if self.i + 2 > self.b.len() {
            return None;
        }
        let v = u16::from_le_bytes(self.b[self.i..self.i + 2].try_into().ok()?);
        self.i += 2;
        Some(v)
    }

    fn i32(&mut self) -> Option<i32> {
        if self.i + 4 > self.b.len() {
            return None;
        }
        let v = i32::from_le_bytes(self.b[self.i..self.i + 4].try_into().ok()?);
        self.i += 4;
        Some(v)
    }

    fn f64(&mut self) -> Option<f64> {
        if self.i + 8 > self.b.len() {
            return None;
        }
        let v = f64::from_le_bytes(self.b[self.i..self.i + 8].try_into().ok()?);
        self.i += 8;
        Some(v)
    }

    fn vec3(&mut self) -> Option<Vec3> {
        Some([self.f64()?, self.f64()?, self.f64()?])
    }

    fn version(&mut self) -> Option<(u8, u8)> {
        let b = self.u8()?;
        Some((b >> 4, b & 0x0F))
    }

    fn wstring(&mut self) -> Option<String> {
        let len = self.i32()?;
        if len <= 0 {
            return Some(String::new());
        }
        let n = len as usize;
        if self.i + n * 2 > self.b.len() {
            return None;
        }
        let mut units = Vec::with_capacity(n);
        for _ in 0..n {
            let u = self.u16()?;
            if u != 0 {
                units.push(u);
            }
        }
        Some(String::from_utf16_lossy(&units))
    }

    fn int_array(&mut self) -> Option<Vec<i32>> {
        let n = self.i32()?;
        if n < 0 {
            return None;
        }
        let cnt = n as usize;
        if self.i + cnt * 4 > self.b.len() {
            return None;
        }
        let mut out = Vec::with_capacity(cnt);
        for _ in 0..cnt {
            out.push(self.i32()?);
        }
        Some(out)
    }

    fn chunk(&mut self) -> Option<(u32, &'a [u8])> {
        let ch = read_chunk_header(self.b, self.i)?;
        self.i = ch.next_pos;
        Some((ch.tcode, &self.b[ch.data_start..ch.data_end]))
    }
}

fn format_uuid_bytes(b: &[u8]) -> Option<String> {
    if b.len() < 16 {
        return None;
    }
    let d1 = u32::from_le_bytes(b[0..4].try_into().ok()?);
    let d2 = u16::from_le_bytes(b[4..6].try_into().ok()?);
    let d3 = u16::from_le_bytes(b[6..8].try_into().ok()?);
    Some(format!(
        "{d1:08X}-{d2:04X}-{d3:04X}-{:02X}{:02X}-{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}",
        b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]
    ))
}

/// Unwrap a `TCODE_OPENNURBS_CLASS` (`0x00027FFA`) chunk into `(CLASS_UUID_UPPER, class_data_bytes)`.
fn unwrap_opennurbs_class(class_body: &[u8]) -> Option<(String, &[u8])> {
    let mut pos = 0usize;
    let mut uuid: Option<String> = None;
    let mut data: Option<&[u8]> = None;

    while let Some(ch) = read_chunk_header(class_body, pos) {
        if ch.tcode == TCODE_OPENNURBS_CLASS_END {
            break;
        }
        if ch.tcode == TCODE_OPENNURBS_CLASS_UUID {
            uuid = format_uuid_bytes(&class_body[ch.data_start..ch.data_end]);
        } else if ch.tcode == TCODE_OPENNURBS_CLASS_DATA {
            data = Some(&class_body[ch.data_start..ch.data_end]);
        }
        pos = ch.next_pos;
    }
    Some((uuid?, data?))
}

fn parse_object_record(
    rec_body: &[u8],
    tol: f64,
    obj_idx: &mut usize,
    face_idx: &mut usize,
    objects: &mut Vec<ModelObject>,
    warnings: &mut Vec<String>,
) {
    let mut pos = 0usize;
    let mut class_chunk: Option<&[u8]> = None;
    let mut attrs = ObjectAttributes::default();

    while let Some(ch) = read_chunk_header(rec_body, pos) {
        if ch.tcode == TCODE_OBJECT_RECORD_END {
            break;
        }
        if ch.tcode == TCODE_OPENNURBS_CLASS {
            class_chunk = Some(&rec_body[ch.data_start..ch.data_end]);
        } else if ch.tcode == TCODE_OBJECT_RECORD_ATTRIBUTES {
            if let Some(parsed_attrs) = parse_object_attributes(&rec_body[ch.data_start..ch.data_end]) {
                attrs = parsed_attrs;
            }
        }
        pos = ch.next_pos;
    }

    let Some(cbody) = class_chunk else {
        return;
    };
    let Some((uuid, data)) = unwrap_opennurbs_class(cbody) else {
        return;
    };

    let id = attrs
        .name
        .clone()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| format!("rhino_obj_{}", *obj_idx));
    *obj_idx += 1;

    match uuid.as_str() {
        UUID_NURBS_CURVE | UUID_LINE_CURVE | UUID_POLYLINE_CURVE | UUID_ARC_CURVE => {
            match decode_open_curve(&uuid, data, false)
                .and_then(|cd| NurbsCurve::new(id.clone(), cd).ok())
            {
                Some(mut crv) => {
                    crv.attributes = attrs;
                    objects.push(ModelObject::Curve(crv));
                }
                None => warnings.push(format!("3DM: failed to decode curve '{id}' ({uuid}).")),
            }
        }
        UUID_NURBS_SURFACE | UUID_PLANE_SURFACE | UUID_REV_SURFACE => {
            match decode_open_surface(&uuid, data)
                .and_then(|sd| NurbsSurface::new(id.clone(), sd).ok())
            {
                Some(mut srf) => {
                    srf.attributes = attrs;
                    objects.push(ModelObject::Surface(srf));
                }
                None => warnings.push(format!("3DM: failed to decode surface '{id}' ({uuid}).")),
            }
        }
        UUID_BREP => match decode_on_brep(data, tol, face_idx, warnings) {
            Some(faces) if !faces.is_empty() => match ModelObject::from_faces(id.clone(), faces, attrs) {
                Ok(obj) => objects.push(obj),
                Err(e) => warnings.push(format!("3DM: Brep '{id}' skipped: {e}")),
            },
            _ => warnings.push(format!("3DM: failed to decode ON_Brep '{id}'.")),
        },
        other => {
            warnings.push(format!(
                "3DM: unsupported openNURBS object class {other} ('{id}') skipped."
            ));
        }
    }
}

fn parse_object_attributes(data: &[u8]) -> Option<ObjectAttributes> {
    let mut r = Reader::new(data);
    let (major, _minor) = r.version()?;
    if major != 2 {
        return Some(ObjectAttributes::default());
    }
    r.skip(16)?; // m_uuid
    let _layer_idx = r.i32()?;

    let mut name: Option<String> = None;
    let mut raw_color: Option<[u8; 3]> = None;
    let mut color_source: u8 = 0;

    while r.rem() > 0 {
        let tag = r.u8()?;
        match tag {
            0x00 => break,
            0x01 => {
                let s = r.wstring()?;
                if !s.is_empty() {
                    name = Some(s);
                }
            }
            0x02 => {
                let _url = r.wstring()?;
            }
            0x03 | 0x04 | 0x0A | 0x16 => {
                let _ = r.i32()?;
            }
            0x05 => {
                // Embedded rendering attributes anonymous chunk
                let _ = r.chunk()?;
            }
            0x06 => {
                let cr = r.u8()?;
                let cg = r.u8()?;
                let cb = r.u8()?;
                let _ca = r.u8()?;
                raw_color = Some([cr, cg, cb]);
            }
            0x07 => {
                r.skip(4)?;
            }
            0x08 => {
                let _ = r.f64()?;
            }
            0x09 | 0x0B | 0x0C | 0x0E..=0x11 | 0x13 => {
                let _ = r.u8()?;
            }
            0x0D => {
                color_source = r.u8()?;
            }
            0x12 => {
                let _groups = r.int_array()?;
            }
            0x14 => {
                r.skip(16)?;
            }
            0x15 => {
                let cnt = r.i32()?;
                if cnt < 0 {
                    break;
                }
                r.skip((cnt as usize) * 32)?;
            }
            _ => {
                // Unknown future Rhino 8+ attribute item tag: stop cleanly preserving already-parsed name/color.
                break;
            }
        }
    }

    let color = if color_source == 1 {
        Some(raw_color.unwrap_or([0, 0, 0]))
    } else {
        None
    };

    Some(ObjectAttributes {
        name,
        color,
        ..ObjectAttributes::default()
    })
}

/// Decode `ON_NurbsCurve`, `ON_LineCurve`, `ON_PolylineCurve`, or `ON_ArcCurve` into `CurveData`
/// (2D curves when `expect_2d` or `dim == 2` are lifted into `z = 0`).
fn decode_open_curve(uuid: &str, data: &[u8], _expect_2d: bool) -> Option<CurveData> {
    let mut r = Reader::new(data);
    match uuid {
        UUID_NURBS_CURVE => {
            let (major, _) = r.version()?;
            if major != 1 {
                return None;
            }
            let dim = r.i32()? as usize;
            if dim != 2 && dim != 3 {
                return None;
            }
            let is_rat = r.i32()? != 0;
            let order = r.i32()? as usize;
            if order < 2 {
                return None;
            }
            let degree = order - 1;
            let cv_count = r.i32()? as usize;
            let _ = r.i32()?;
            let _ = r.i32()?;
            r.skip(48)?; // bbox
            let rk_count = r.i32()? as usize;
            let mut rk = Vec::with_capacity(rk_count);
            for _ in 0..rk_count {
                rk.push(r.f64()?);
            }
            let knots = full_knots(&rk);
            let cv_count2 = r.i32()? as usize;
            let n_cv = cv_count.min(cv_count2);
            let mut cv = Vec::with_capacity(n_cv);
            for _ in 0..n_cv {
                let x = r.f64()?;
                let y = r.f64()?;
                let z = if dim == 3 { r.f64()? } else { 0.0 };
                let w = if is_rat { r.f64()? } else { 1.0 };
                // In ON_NurbsCurve, rational CVs are already homogeneous `[w*x, w*y, (w*z,) w]`!
                if is_rat {
                    cv.push([x, y, z, w]);
                } else {
                    cv.push(to_homogeneous([x, y, z], 1.0));
                }
            }
            Some(clamp_curve(&CurveData { degree, knots, cv }))
        }
        UUID_LINE_CURVE => {
            let (major, _) = r.version()?;
            if major != 1 {
                return None;
            }
            let mut p0 = r.vec3()?;
            let mut p1 = r.vec3()?;
            let t0 = r.f64()?;
            let t1 = r.f64()?;
            let dim = r.i32().unwrap_or(3);
            if dim == 2 {
                p0[2] = 0.0;
                p1[2] = 0.0;
            }
            let (k0, k1) = if (t1 - t0).abs() > 1e-12 {
                (t0, t1)
            } else {
                (0.0, 1.0)
            };
            if distance(p0, p1) <= 1e-14 {
                return Some(CurveData {
                    degree: 1,
                    knots: vec![k0, k0, k1, k1],
                    cv: vec![to_homogeneous(p0, 1.0), to_homogeneous(p1, 1.0)],
                });
            }
            let mut c = line_curve(p0, p1).ok()?;
            c.knots = vec![k0, k0, k1, k1];
            Some(c)
        }
        UUID_POLYLINE_CURVE => {
            let (major, _) = r.version()?;
            if major != 1 {
                return None;
            }
            let n = r.i32()? as usize;
            let mut pts = Vec::with_capacity(n);
            for _ in 0..n {
                pts.push(r.vec3()?);
            }
            let nt = r.i32()? as usize;
            let mut ts = Vec::with_capacity(nt);
            for _ in 0..nt {
                ts.push(r.f64()?);
            }
            let dim = r.i32().unwrap_or(3);
            if dim == 2 {
                for p in &mut pts {
                    p[2] = 0.0;
                }
            }
            let mut c = polyline_curve(&pts).ok()?;
            if ts.len() == pts.len() && ts.windows(2).all(|w| w[1] > w[0]) {
                c.knots = full_knots(&ts);
            }
            Some(c)
        }
        UUID_ARC_CURVE => {
            let (major, _) = r.version()?;
            if major != 1 {
                return None;
            }
            let origin = r.vec3()?;
            let xaxis = r.vec3()?;
            let yaxis = r.vec3()?;
            let _zaxis = r.vec3()?;
            r.skip(32)?; // plane equation
            let radius = r.f64()?;
            r.skip(72)?; // cached start/mid/end 3D points
            let a0 = r.f64()?;
            let a1 = r.f64()?;
            let t0 = r.f64()?;
            let t1 = r.f64()?;
            let dim = r.i32().unwrap_or(3);
            let sweep = (a1 - a0).abs().clamp(1e-9, 2.0 * PI);
            let mut arc = make_arc(origin, xaxis, yaxis, radius, radius, a0.min(a1), sweep);
            if a1 < a0 {
                arc = reverse_curve(&arc);
            }
            if dim == 2 {
                for h in &mut arc.cv {
                    h[2] = 0.0;
                }
            }
            if (t1 - t0).abs() > 1e-12 {
                arc.knots = reparam_knots(&arc.knots, t0, t1);
            }
            Some(arc)
        }
        _ => None,
    }
}

fn decode_open_surface(uuid: &str, data: &[u8]) -> Option<SurfaceData> {
    let mut r = Reader::new(data);
    match uuid {
        UUID_NURBS_SURFACE => {
            let (major, _) = r.version()?;
            if major != 1 {
                return None;
            }
            let _dim = r.i32()?;
            let is_rat = r.i32()? != 0;
            let order_u = r.i32()? as usize;
            let order_v = r.i32()? as usize;
            if order_u < 2 || order_v < 2 {
                return None;
            }
            let degree_u = order_u - 1;
            let degree_v = order_v - 1;
            let nu = r.i32()? as usize;
            let nv = r.i32()? as usize;
            let _ = r.i32()?;
            let _ = r.i32()?;
            r.skip(48)?; // bbox
            let ku_cnt = r.i32()? as usize;
            let mut rku = Vec::with_capacity(ku_cnt);
            for _ in 0..ku_cnt {
                rku.push(r.f64()?);
            }
            let kv_cnt = r.i32()? as usize;
            let mut rkv = Vec::with_capacity(kv_cnt);
            for _ in 0..kv_cnt {
                rkv.push(r.f64()?);
            }
            let _total = r.i32()?;
            let mut cv = Vec::with_capacity(nu);
            for _ in 0..nu {
                let mut row = Vec::with_capacity(nv);
                for _ in 0..nv {
                    let x = r.f64()?;
                    let y = r.f64()?;
                    let z = r.f64()?;
                    let w = if is_rat { r.f64()? } else { 1.0 };
                    if is_rat {
                        row.push([x, y, z, w]);
                    } else {
                        row.push(to_homogeneous([x, y, z], 1.0));
                    }
                }
                cv.push(row);
            }
            Some(clamp_surface(&SurfaceData {
                degree_u,
                degree_v,
                knots_u: full_knots(&rku),
                knots_v: full_knots(&rkv),
                cv,
            }))
        }
        UUID_PLANE_SURFACE => {
            let (major, minor) = r.version()?;
            if major != 1 {
                return None;
            }
            let origin = r.vec3()?;
            let xaxis = r.vec3()?;
            let yaxis = r.vec3()?;
            let _zaxis = r.vec3()?;
            r.skip(32)?; // plane_equation
            let ext0 = [r.f64()?, r.f64()?];
            let ext1 = [r.f64()?, r.f64()?];
            let (dom0, dom1) = if minor >= 1 && r.rem() >= 32 {
                ([r.f64()?, r.f64()?], [r.f64()?, r.f64()?])
            } else {
                (ext0, ext1)
            };
            let pl = Plane::new(origin, xaxis, yaxis).ok()?;
            Some(SurfaceData {
                degree_u: 1,
                degree_v: 1,
                knots_u: vec![dom0[0], dom0[0], dom0[1], dom0[1]],
                knots_v: vec![dom1[0], dom1[0], dom1[1], dom1[1]],
                cv: vec![
                    vec![
                        to_homogeneous(pl.point_at(ext0[0], ext1[0], 0.0), 1.0),
                        to_homogeneous(pl.point_at(ext0[0], ext1[1], 0.0), 1.0),
                    ],
                    vec![
                        to_homogeneous(pl.point_at(ext0[1], ext1[0], 0.0), 1.0),
                        to_homogeneous(pl.point_at(ext0[1], ext1[1], 0.0), 1.0),
                    ],
                ],
            })
        }
        UUID_REV_SURFACE => {
            let (major, _) = r.version()?;
            if major != 2 {
                return None;
            }
            let axis_from = r.vec3()?;
            let axis_to = r.vec3()?;
            let ang0 = r.f64()?;
            let ang1 = r.f64()?;
            let t0 = r.f64()?;
            let t1 = r.f64()?;
            r.skip(48)?; // bbox
            let transposed = r.i32()? != 0;
            let have_curve = r.u8()? != 0;
            if !have_curve {
                return None;
            }
            let (ct, cbody) = r.chunk()?;
            if ct != TCODE_OPENNURBS_CLASS {
                return None;
            }
            let (cuuid, cdata) = unwrap_opennurbs_class(cbody)?;
            let profile = decode_open_curve(&cuuid, cdata, false)?;
            // `revolve` puts `u` along `profile` and `v` along revolution angle `[ang0, ang1]`.
            let mut srf = revolve(&profile, axis_from, axis_to, ang0, ang1).ok()?;
            if (t1 - t0).abs() > 1e-12 {
                srf.knots_v = reparam_knots(&srf.knots_v, t0, t1);
            }
            // In ON_RevSurface, `m_bTransposed == false` means `u` is angle and `v` is profile!
            if !transposed {
                srf = transpose_surface_uv(&srf);
            }
            Some(srf)
        }
        _ => None,
    }
}

fn transpose_surface_uv(s: &SurfaceData) -> SurfaceData {
    let nu = s.cv.len();
    let nv = s.cv[0].len();
    let mut cv = Vec::with_capacity(nv);
    for j in 0..nv {
        let mut row = Vec::with_capacity(nu);
        for i in 0..nu {
            row.push(s.cv[i][j]);
        }
        cv.push(row);
    }
    SurfaceData {
        degree_u: s.degree_v,
        degree_v: s.degree_u,
        knots_u: s.knots_v.clone(),
        knots_v: s.knots_u.clone(),
        cv,
    }
}

struct ParsedTrim {
    c2: i32,
    proxy_dom: [f64; 2],
    proxy_rev: bool,
    trim_type: i32,
}

struct ParsedLoop {
    trims: Vec<i32>,
    loop_type: i32,
}

struct ParsedFace {
    loops: Vec<i32>,
    surface: i32,
    reversed: bool,
}

fn decode_on_brep(
    data: &[u8],
    tol: f64,
    face_idx: &mut usize,
    warnings: &mut Vec<String>,
) -> Option<Vec<NurbsSurface>> {
    let mut r = Reader::new(data);
    let (major, _) = r.version()?;
    if major != 3 {
        return None;
    }

    // 0: m_C2 (2D parameter-space trim curves)
    let (_, c2_chunk) = r.chunk()?;
    let c2_curves = decode_curve_array(c2_chunk, true)?;

    // 1: m_C3 (3D edge curves — skip body via chunk framing)
    let _ = r.chunk()?;

    // 2: m_S (underlying surfaces)
    let (_, s_chunk) = r.chunk()?;
    let surfaces = decode_surface_array(s_chunk)?;

    // 3: m_V (vertices) & 4: m_E (edges) — skipped cleanly via chunk framing
    let _ = r.chunk()?;
    let _ = r.chunk()?;

    // 5: m_T (trims)
    let (_, t_chunk) = r.chunk()?;
    let trims = decode_trim_array(t_chunk)?;

    // 6: m_L (loops)
    let (_, l_chunk) = r.chunk()?;
    let loops = decode_loop_array(l_chunk)?;

    // 7: m_F (faces)
    let (_, f_chunk) = r.chunk()?;
    let faces = decode_face_array(f_chunk)?;

    let mut out_faces: Vec<NurbsSurface> = Vec::with_capacity(faces.len());
    for pf in faces {
        let Some(Some(sdata)) = surfaces.get(pf.surface.max(0) as usize) else {
            warnings.push("3DM: ON_Brep face missing underlying surface.".to_string());
            continue;
        };
        let fid = format!("brep_face_{}", *face_idx);
        *face_idx += 1;
        let mut srf = match NurbsSurface::new(fid, sdata.clone()) {
            Ok(s) => s,
            Err(e) => {
                warnings.push(format!("3DM: ON_Brep surface invalid: {e}"));
                continue;
            }
        };

        let mut outer_uv: Option<Vec<Vec2>> = None;
        let mut holes_uv: Vec<Vec<Vec2>> = Vec::new();

        for &li in &pf.loops {
            let Some(pl) = loops.get(li.max(0) as usize) else {
                continue;
            };
            let mut loop_pts: Vec<Vec2> = Vec::new();
            for &ti in &pl.trims {
                let Some(pt) = trims.get(ti.max(0) as usize) else {
                    continue;
                };
                if pt.c2 < 0 {
                    continue;
                }
                let Some(Some(c2)) = c2_curves.get(pt.c2 as usize) else {
                    continue;
                };
                let seg_uv = sample_c2_trim(c2, pt.proxy_dom, pt.proxy_rev, pt.trim_type == 4);
                for (k, &uv) in seg_uv.iter().enumerate() {
                    if k == 0
                        && loop_pts
                            .last()
                            .is_some_and(|&prev| (prev[0] - uv[0]).hypot(prev[1] - uv[1]) < 1e-11)
                    {
                        continue;
                    }
                    loop_pts.push(uv);
                }
            }
            if loop_pts.len() > 2 {
                let first = loop_pts[0];
                let last = *loop_pts.last().unwrap();
                if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-11 {
                    loop_pts.pop();
                }
            }
            if loop_pts.len() < 3 {
                continue;
            }
            if pl.loop_type == 1 && outer_uv.is_none() {
                outer_uv = Some(orient(&loop_pts, true));
            } else {
                holes_uv.push(orient(&loop_pts, false));
            }
        }

        if outer_uv.is_none() && !holes_uv.is_empty() {
            let mut best = 0usize;
            let mut best_a = -1.0;
            for (i, h) in holes_uv.iter().enumerate() {
                let a = signed_area(h).abs();
                if a > best_a {
                    best_a = a;
                    best = i;
                }
            }
            let p = holes_uv.remove(best);
            outer_uv = Some(orient(&p, true));
        }

        if let Some(outer) = outer_uv {
            let reg = Region {
                outer,
                holes: holes_uv,
            };
            if !is_full_domain(&reg, srf.domain_u(), srf.domain_v()) {
                srf.trim = Some(reg);
            }
        }

        if pf.reversed {
            srf.flip();
        }
        out_faces.push(srf);
    }

    let _ = add([0.0; 3], [0.0; 3]);
    let _ = tol;
    Some(out_faces)
}

fn decode_curve_array(chunk: &[u8], expect_2d: bool) -> Option<Vec<Option<CurveData>>> {
    let mut r = Reader::new(chunk);
    let _ = r.version()?;
    let count = r.i32()? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let present = r.i32()? != 0;
        if !present {
            out.push(None);
            continue;
        }
        let (tcode, body) = r.chunk()?;
        if tcode != TCODE_OPENNURBS_CLASS {
            out.push(None);
            continue;
        }
        let parsed = unwrap_opennurbs_class(body)
            .and_then(|(uuid, cdata)| decode_open_curve(&uuid, cdata, expect_2d));
        out.push(parsed);
    }
    Some(out)
}

fn decode_surface_array(chunk: &[u8]) -> Option<Vec<Option<SurfaceData>>> {
    let mut r = Reader::new(chunk);
    let _ = r.version()?;
    let count = r.i32()? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let present = r.i32()? != 0;
        if !present {
            out.push(None);
            continue;
        }
        let (tcode, body) = r.chunk()?;
        if tcode != TCODE_OPENNURBS_CLASS {
            out.push(None);
            continue;
        }
        let parsed = unwrap_opennurbs_class(body)
            .and_then(|(uuid, sdata)| decode_open_surface(&uuid, sdata));
        out.push(parsed);
    }
    Some(out)
}

fn decode_trim_array(chunk: &[u8]) -> Option<Vec<ParsedTrim>> {
    let mut r = Reader::new(chunk);
    let _ = r.version()?;
    let count = r.i32()? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let _idx = r.i32()?;
        let c2 = r.i32()?;
        let proxy_dom = [r.f64()?, r.f64()?];
        let _edge = r.i32()?;
        let _v0 = r.i32()?;
        let _v1 = r.i32()?;
        let _rev3d = r.i32()?;
        let trim_type = r.i32()?;
        let _iso = r.i32()?;
        let _loop_idx = r.i32()?;
        r.skip(16)?; // tolerance [f64; 2]
        r.skip(16)?; // domain [f64; 2]
        let proxy_rev = r.i32()? != 0;
        r.skip(28)?; // remaining 28 reserved bytes
        r.skip(16)?; // 2 x ON_UNSET_VALUE
        out.push(ParsedTrim {
            c2,
            proxy_dom,
            proxy_rev,
            trim_type,
        });
    }
    Some(out)
}

fn decode_loop_array(chunk: &[u8]) -> Option<Vec<ParsedLoop>> {
    let mut r = Reader::new(chunk);
    let (_, minor) = r.version()?;
    let count = r.i32()? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let _idx = r.i32()?;
        let trims = r.int_array()?;
        let loop_type = r.i32()?;
        let _face = r.i32()?;
        if minor >= 1 && r.rem() >= 48 {
            r.skip(48)?;
        }
        out.push(ParsedLoop { trims, loop_type });
    }
    Some(out)
}

fn decode_face_array(chunk: &[u8]) -> Option<Vec<ParsedFace>> {
    let mut r = Reader::new(chunk);
    let (_, minor) = r.version()?;
    let count = r.i32()? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let _idx = r.i32()?;
        let loops = r.int_array()?;
        let surface = r.i32()?;
        let reversed = r.i32()? != 0;
        if minor >= 1 {
            let _mat_channel = r.i32()?;
        }
        out.push(ParsedFace {
            loops,
            surface,
            reversed,
        });
    }
    Some(out)
}

fn sample_c2_trim(c2: &CurveData, proxy_dom: [f64; 2], proxy_rev: bool, is_singular: bool) -> Vec<Vec2> {
    let [d0, d1] = [c2.knots[c2.degree], c2.knots[c2.cv.len()]];
    let lo = proxy_dom[0].clamp(d0, d1);
    let hi = proxy_dom[1].clamp(d0, d1);
    let sub_c = if (lo - d0).abs() > 1e-10 || (hi - d1).abs() > 1e-10 {
        if hi - lo > 1e-12 {
            sub_curve(c2, lo, hi)
        } else {
            c2.clone()
        }
    } else {
        c2.clone()
    };

    let mut pts: Vec<Vec2> = if sub_c.degree == 1 || is_singular {
        sub_c
            .cv
            .iter()
            .map(|h| [h[0] / h[3], h[1] / h[3]])
            .collect()
    } else {
        let poly = tessellate_curve(
            &sub_c,
            TessellateOptions {
                tolerance: Some(1e-4),
                max_divisions: None,
            },
        );
        poly.positions
            .chunks_exact(3)
            .map(|p| [p[0] as f64, p[1] as f64])
            .collect()
    };

    if proxy_rev {
        pts.reverse();
    }
    pts
}

fn is_full_domain(r: &Region, dom_u: [f64; 2], dom_v: [f64; 2]) -> bool {
    if !r.holes.is_empty() || r.outer.len() < 4 {
        return false;
    }
    let du = dom_u[1] - dom_u[0];
    let dv = dom_v[1] - dom_v[0];
    let full = du * dv;
    if full <= 1e-15 {
        return false;
    }
    if (region_area(r) - full).abs() > full * 1e-4 {
        return false;
    }
    let eu = du * 1e-4;
    let ev = dv * 1e-4;
    r.outer.iter().all(|&p| {
        (p[0] - dom_u[0]).abs() <= eu
            || (p[0] - dom_u[1]).abs() <= eu
            || (p[1] - dom_v[0]).abs() <= ev
            || (p[1] - dom_v[1]).abs() <= ev
    })
}
