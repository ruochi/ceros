//! Pure-Rust `.3mf` (3D Manufacturing Format Core Spec v1.2) ZIP/XML exporter.
//!
//! Zero external crate dependencies beyond `miniz_oxide::deflate::compress_to_vec` (raw Deflate)
//! and `crate::topo::crc32`. Preserves Z-up coordinates, unit metadata, per-part `#RRGGBBFF`
//! sRGB base materials, welded `<vertices>` + `<triangles>`, and OPC package relationships.

use std::collections::HashMap;
use std::fmt::Write as _;

use miniz_oxide::deflate::compress_to_vec;

use crate::render::RenderItem;
use crate::step::StepUnit;
use crate::topo::crc32;

const CONTENT_TYPES_XML: &[u8] = br#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#;

const RELS_XML: &[u8] = br#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#;

/// Export `items` into a valid `.3mf` 3D Manufacturing Format OPC ZIP archive.
pub fn export_3mf(items: &[RenderItem], unit: StepUnit) -> Vec<u8> {
    let model_xml = build_3mf_model_xml(items, unit);
    write_pkzip(&[
        ("[Content_Types].xml", CONTENT_TYPES_XML),
        ("_rels/.rels", RELS_XML),
        ("3D/3dmodel.model", model_xml.as_bytes()),
    ])
}

fn step_unit_to_3mf(unit: StepUnit) -> &'static str {
    match unit {
        StepUnit::Mm => "millimeter",
        StepUnit::Cm => "centimeter",
        StepUnit::M => "meter",
        StepUnit::Inch => "inch",
    }
}

struct Prepared3mfPart {
    obj_id: usize,
    name: String,
    color_hex: String,
    vertices: Vec<[f32; 3]>,
    triangles: Vec<[u32; 3]>,
}

fn build_3mf_model_xml(items: &[RenderItem], unit: StepUnit) -> String {
    let mut parts: Vec<Prepared3mfPart> = Vec::new();

    for (idx, item) in items.iter().enumerate() {
        let Some(mesh) = &item.mesh else {
            continue;
        };
        let nv = mesh.vertex_count();
        if nv == 0 || mesh.indices.len() < 3 {
            continue;
        }

        // Weld coincident vertices (1e-6 quantization) and drop degenerate triangles.
        let mut vertices: Vec<[f32; 3]> = Vec::with_capacity(nv);
        let mut weld_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(nv);
        let mut remap: Vec<u32> = Vec::with_capacity(nv);

        for c in mesh.positions.chunks_exact(3) {
            let x = if c[0].is_finite() { c[0] } else { 0.0 };
            let y = if c[1].is_finite() { c[1] } else { 0.0 };
            let z = if c[2].is_finite() { c[2] } else { 0.0 };
            let key = [
                (x as f64 * 1e6).round() as i64,
                (y as f64 * 1e6).round() as i64,
                (z as f64 * 1e6).round() as i64,
            ];
            let wid = *weld_map.entry(key).or_insert_with(|| {
                let id = vertices.len() as u32;
                vertices.push([x, y, z]);
                id
            });
            remap.push(wid);
        }

        let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(mesh.indices.len() / 3);
        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if i0 >= nv || i1 >= nv || i2 >= nv {
                continue;
            }
            let (v0, v1, v2) = (remap[i0], remap[i1], remap[i2]);
            if v0 == v1 || v1 == v2 || v2 == v0 {
                continue;
            }
            triangles.push([v0, v1, v2]);
        }

        if triangles.is_empty() {
            continue;
        }

        let name = if item.name.trim().is_empty() {
            format!("part_{idx}")
        } else {
            item.name.trim().to_string()
        };
        let [r, g, b] = item.color;
        let color_hex = format!("#{r:02X}{g:02X}{b:02X}FF");
        let obj_id = parts.len() + 2; // id="1" is reserved for <basematerials id="1">

        parts.push(Prepared3mfPart {
            obj_id,
            name,
            color_hex,
            vertices,
            triangles,
        });
    }

    let mut xml = String::with_capacity(4096 + parts.len() * 1024);
    let _ = writeln!(xml, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    let _ = writeln!(
        xml,
        r#"<model unit="{}" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">"#,
        step_unit_to_3mf(unit)
    );
    let _ = writeln!(xml, r#"  <metadata name="Application">Ceros NURBS / B-Rep</metadata>"#);
    let _ = writeln!(xml, r#"  <resources>"#);

    if !parts.is_empty() {
        let _ = writeln!(xml, r#"    <basematerials id="1">"#);
        for p in &parts {
            let _ = writeln!(
                xml,
                r#"      <base name="{}" displaycolor="{}"/>"#,
                xml_escape(&p.name),
                p.color_hex
            );
        }
        let _ = writeln!(xml, r#"    </basematerials>"#);

        for (pindex, p) in parts.iter().enumerate() {
            let escaped_name = xml_escape(&p.name);
            let _ = writeln!(
                xml,
                r#"    <object id="{}" name="{}" type="model" pid="1" pindex="{pindex}">"#,
                p.obj_id,
                escaped_name
            );
            let _ = writeln!(xml, r#"      <metadatagroup>"#);
            let _ = writeln!(
                xml,
                r#"        <metadata name="name">{}</metadata>"#,
                escaped_name
            );
            let _ = writeln!(xml, r#"      </metadatagroup>"#);
            let _ = writeln!(xml, r#"      <mesh>"#);
            let _ = writeln!(xml, r#"        <vertices>"#);
            for &[x, y, z] in &p.vertices {
                let _ = writeln!(
                    xml,
                    r#"          <vertex x="{}" y="{}" z="{}"/>"#,
                    fmt_f32(x),
                    fmt_f32(y),
                    fmt_f32(z)
                );
            }
            let _ = writeln!(xml, r#"        </vertices>"#);
            let _ = writeln!(xml, r#"        <triangles>"#);
            for &[v1, v2, v3] in &p.triangles {
                let _ = writeln!(
                    xml,
                    r#"          <triangle v1="{v1}" v2="{v2}" v3="{v3}"/>"#
                );
            }
            let _ = writeln!(xml, r#"        </triangles>"#);
            let _ = writeln!(xml, r#"      </mesh>"#);
            let _ = writeln!(xml, r#"    </object>"#);
        }
    }

    let _ = writeln!(xml, r#"  </resources>"#);
    let _ = writeln!(xml, r#"  <build>"#);
    if parts.len() > 1 {
        for p in &parts {
            let _ = writeln!(xml, r#"    <item objectid="{}">"#, p.obj_id);
            let _ = writeln!(xml, r#"      <metadatagroup>"#);
            let _ = writeln!(
                xml,
                r#"        <metadata name="name">{}</metadata>"#,
                xml_escape(&p.name)
            );
            let _ = writeln!(xml, r#"      </metadatagroup>"#);
            let _ = writeln!(xml, r#"    </item>"#);
        }
    } else {
        for p in &parts {
            let _ = writeln!(xml, r#"    <item objectid="{}"/>"#, p.obj_id);
        }
    }
    let _ = writeln!(xml, r#"  </build>"#);
    let _ = writeln!(xml, r#"</model>"#);
    xml
}

#[inline]
fn fmt_f32(v: f32) -> String {
    let v = if !v.is_finite() || v.abs() < 1e-12 {
        0.0
    } else {
        v
    };
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-0" {
        "0".to_string()
    } else {
        s.to_string()
    }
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

// ============================================================================
// Pure-Rust PKZIP Deflate Archive Writer
// ============================================================================

struct ZipDirEntry<'a> {
    name: &'a [u8],
    crc: u32,
    comp_size: u32,
    uncomp_size: u32,
    local_offset: u32,
}

fn write_pkzip(files: &[(&str, &[u8])]) -> Vec<u8> {
    const LOCAL_SIG: u32 = 0x0403_4B50;
    const CENTRAL_SIG: u32 = 0x0201_4B50;
    const EOCD_SIG: u32 = 0x0605_4B50;
    const VERSION_20: u16 = 20;
    const UTF8_FLAG: u16 = 0x0800;
    const METHOD_DEFLATE: u16 = 8;
    const DOS_TIME: u16 = 0x0000;
    const DOS_DATE: u16 = 0x5821; // 2024-01-01 (valid MS-DOS date >= 1980-01-01)

    let mut out = Vec::with_capacity(1024);
    let mut dir: Vec<ZipDirEntry<'_>> = Vec::with_capacity(files.len());

    for &(name_str, raw) in files {
        let name = name_str.as_bytes();
        let local_offset = out.len() as u32;
        let crc = crc32(raw, 0);
        let compressed = compress_to_vec(raw, 6);
        let comp_size = compressed.len() as u32;
        let uncomp_size = raw.len() as u32;

        // Local file header (30 bytes + filename + compressed payload)
        out.extend_from_slice(&LOCAL_SIG.to_le_bytes());
        out.extend_from_slice(&VERSION_20.to_le_bytes());
        out.extend_from_slice(&UTF8_FLAG.to_le_bytes());
        out.extend_from_slice(&METHOD_DEFLATE.to_le_bytes());
        out.extend_from_slice(&DOS_TIME.to_le_bytes());
        out.extend_from_slice(&DOS_DATE.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra field length
        out.extend_from_slice(name);
        out.extend_from_slice(&compressed);

        dir.push(ZipDirEntry {
            name,
            crc,
            comp_size,
            uncomp_size,
            local_offset,
        });
    }

    let cd_start = out.len() as u32;
    for entry in &dir {
        out.extend_from_slice(&CENTRAL_SIG.to_le_bytes());
        out.extend_from_slice(&VERSION_20.to_le_bytes()); // version made by
        out.extend_from_slice(&VERSION_20.to_le_bytes()); // version needed
        out.extend_from_slice(&UTF8_FLAG.to_le_bytes());
        out.extend_from_slice(&METHOD_DEFLATE.to_le_bytes());
        out.extend_from_slice(&DOS_TIME.to_le_bytes());
        out.extend_from_slice(&DOS_DATE.to_le_bytes());
        out.extend_from_slice(&entry.crc.to_le_bytes());
        out.extend_from_slice(&entry.comp_size.to_le_bytes());
        out.extend_from_slice(&entry.uncomp_size.to_le_bytes());
        out.extend_from_slice(&(entry.name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(&0u16.to_le_bytes()); // comment len
        out.extend_from_slice(&0u16.to_le_bytes()); // disk number start
        out.extend_from_slice(&0u16.to_le_bytes()); // internal file attrs
        out.extend_from_slice(&0u32.to_le_bytes()); // external file attrs
        out.extend_from_slice(&entry.local_offset.to_le_bytes());
        out.extend_from_slice(entry.name);
    }
    let cd_size = (out.len() as u32) - cd_start;

    // End of Central Directory Record (22 bytes)
    let count = dir.len() as u16;
    out.extend_from_slice(&EOCD_SIG.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // disk number
    out.extend_from_slice(&0u16.to_le_bytes()); // disk with central directory
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_start.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment length

    out
}
