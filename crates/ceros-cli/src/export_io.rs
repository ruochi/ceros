//! Shared file export dispatch (`.step`/`.stp`, `.glb`, `.stl`, `.obj`, `.svg`, `.png`, `.brep.json`).

use std::fs;
use std::path::{Path, PathBuf};

use ceros_brep::{BlueprintOptions, StepUnit, ViewKind};
use ceros_core::errors::{fail_hint, NurbsError, NurbsResult};
use ceros_lang::Document;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExportSummary {
    pub path: String,
    pub format: String,
    pub bytes: usize,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct ExportRequest<'a> {
    pub path: &'a Path,
    pub format_override: Option<&'a str>,
    pub unit: StepUnit,
    pub view: ViewKind,
    pub width: u32,
    pub height: u32,
    pub title: Option<&'a str>,
    pub ids: Option<&'a [String]>,
}

pub fn infer_format(path: &Path, format_override: Option<&str>) -> NurbsResult<&'static str> {
    if let Some(fmt) = format_override {
        return match fmt.trim().to_ascii_lowercase().as_str() {
            "step" | "stp" => Ok("step"),
            "glb" | "gltf" => Ok("glb"),
            "stl" => Ok("stl"),
            "obj" => Ok("obj"),
            "svg" | "blueprint" => Ok("svg"),
            "png" | "render" => Ok("png"),
            "onbrep" | "brep" | "3dm-json" | "json" => Ok("onbrep"),
            other => fail_hint(
                "BAD_FORMAT",
                format!("Unsupported export format \"{other}\"."),
                "Supported formats: step, glb, stl, obj, svg, png, onbrep.",
            ),
        };
    }

    let lower = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    if lower.ends_with(".brep.json") || lower.ends_with(".onbrep.json") {
        return Ok("onbrep");
    }

    match path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
        .as_str()
    {
        "step" | "stp" => Ok("step"),
        "glb" => Ok("glb"),
        "stl" => Ok("stl"),
        "obj" => Ok("obj"),
        "svg" => Ok("svg"),
        "png" => Ok("png"),
        "json" => Ok("onbrep"),
        ext => fail_hint(
            "BAD_EXTENSION",
            format!(
                "Cannot infer CAD/render format from path \"{}\" (extension \"{ext}\").",
                path.display()
            ),
            "Use an extension of .step, .stp, .glb, .stl, .obj, .svg, .png, or .brep.json.",
        ),
    }
}

pub fn resolve_output_path(raw: &str) -> PathBuf {
    let p = PathBuf::from(raw);
    if p.is_absolute() {
        p
    } else {
        std::env::current_dir()
            .unwrap_or_else(|_| PathBuf::from("."))
            .join(p)
    }
}

pub fn write_export(doc: &Document, req: &ExportRequest<'_>) -> NurbsResult<ExportSummary> {
    let format = infer_format(req.path, req.format_override)?;
    if let Some(parent) = req.path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| {
                NurbsError::new(
                    "IO_ERROR",
                    format!("Failed to create directory \"{}\": {e}", parent.display()),
                )
            })?;
        }
    }

    let mut warnings = Vec::new();
    let bytes: Vec<u8> = match format {
        "step" => {
            let stem = req
                .title
                .or_else(|| req.path.file_stem().and_then(|s| s.to_str()));
            let (text, w) = doc.export_step(req.unit, stem, req.ids)?;
            warnings = w;
            text.into_bytes()
        }
        "glb" => doc.export_glb(req.unit, req.ids)?,
        "stl" => doc.export_stl(req.ids)?,
        "obj" => doc.export_obj(req.ids)?.into_bytes(),
        "svg" => {
            let mut opts = BlueprintOptions::default();
            if let Some(t) = req
                .title
                .or_else(|| req.path.file_stem().and_then(|s| s.to_str()))
            {
                opts.title = t.to_string();
            }
            doc.draw_svg(Some(&opts), req.ids)?.into_bytes()
        }
        "png" => doc.render_png(req.view, req.width, req.height, req.ids)?,
        "onbrep" => {
            let val = doc.export_on_brep_json(req.ids)?;
            serde_json::to_vec_pretty(&val)
                .map_err(|e| NurbsError::new("JSON_ERROR", e.to_string()))?
        }
        _ => unreachable!(),
    };

    let len = bytes.len();
    fs::write(req.path, &bytes).map_err(|e| {
        NurbsError::new(
            "IO_ERROR",
            format!("Failed to write \"{}\": {e}", req.path.display()),
        )
    })?;

    Ok(ExportSummary {
        path: req.path.display().to_string(),
        format: format.to_string(),
        bytes: len,
        warnings,
    })
}
