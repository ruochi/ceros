//! WebAssembly bindings (`wasm-bindgen`) for the Ceros NURBS & Trimmed B-Rep CAD engine.

pub use ceros_lang;

use ceros_brep::{StepUnit, ViewKind};
use ceros_lang::Session;
use wasm_bindgen::prelude::*;

/// Stateful transactional Ceros modeling session for browser and Node.js WebAssembly hosts.
#[wasm_bindgen]
pub struct CerosSession {
    inner: Session,
}

impl Default for CerosSession {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl CerosSession {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self {
            inner: Session::new(),
        }
    }

    /// Execute Rhino Python or JavaScript/TypeScript `rs.*` code and return JSON `RunResult`.
    /// Automatically rolls back `(document, variables)` if an error occurs.
    pub fn run_script(&mut self, code: &str, reset_first: bool) -> String {
        let res = self.inner.run_script(code, reset_first);
        serde_json::to_string(&res).unwrap_or_else(|_| "{\"ok\":false}".to_string())
    }

    /// Return concise JSON array describing all active objects in creation order.
    pub fn list_objects(&self) -> String {
        serde_json::to_string(&self.inner.doc.list_objects()).unwrap_or_else(|_| "[]".to_string())
    }

    /// Return full JSON NURBS / B-Rep inspection + Gaussian mass properties for one object.
    pub fn inspect_object(&self, id_or_name: &str) -> Result<String, JsValue> {
        let info = self
            .inner
            .doc
            .inspect_object(id_or_name)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&info).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Return JSON `{ distance, pointA, pointB }` between two objects.
    pub fn measure_distance(&self, a: &str, b: &str) -> Result<String, JsValue> {
        let res = self
            .inner
            .doc
            .measure_distance(a, b)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Run manifold & pairwise assembly contact-graph lint and return JSON `LintReport`.
    pub fn lint(&self) -> String {
        serde_json::to_string(&self.inner.doc.lint()).unwrap_or_else(|_| "{}".to_string())
    }

    /// Save a named copy-on-write checkpoint of `(document, script_env)`.
    pub fn checkpoint(&mut self, tag: &str) {
        self.inner.checkpoint(tag);
    }

    /// Roll back `(document, script_env)` to a saved checkpoint `tag`.
    pub fn rollback(&mut self, tag: &str) -> Result<(), JsValue> {
        self.inner
            .rollback(tag)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Undo the most recent successful `run_script` turn.
    pub fn undo(&mut self) -> bool {
        self.inner.undo()
    }

    /// Clear document, script environment, undo stack, and checkpoints.
    pub fn reset(&mut self) {
        self.inner.reset();
    }

    /// Render a zero-GPU 2x SSAA Studio PNG (`"quad"`, `"perspective"`, `"top"`, `"front"`, `"right"`, `"iso"`).
    pub fn render_png(&self, view: &str, width: u32, height: u32) -> Result<Vec<u8>, JsValue> {
        let vk = ViewKind::parse(view).ok_or_else(|| {
            JsValue::from_str(&format!(
                "Unknown view \"{view}\" (expected quad, perspective, top, front, right, iso)."
            ))
        })?;
        self.inner
            .doc
            .render_png(vk, width.clamp(64, 4096), height.clamp(64, 4096), None)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Generate a 4-view hidden-line vector `.svg` technical blueprint.
    pub fn draw_svg(&self) -> Result<String, JsValue> {
        self.inner
            .doc
            .draw_svg(None, None)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Export ISO 10303-21 AP214 `.step` text (`unit`: `"mm"`, `"cm"`, `"m"`, `"inch"`).
    pub fn export_step(&self, unit: &str) -> Result<String, JsValue> {
        let u: StepUnit = if unit.trim().is_empty() {
            StepUnit::Mm
        } else {
            unit.parse().map_err(|e: String| JsValue::from_str(&e))?
        };
        let (step, _) = self
            .inner
            .doc
            .export_step(u, Some("ceros"), None)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        Ok(step)
    }

    /// Export binary PBR glTF 2.0 (`.glb`) bytes.
    pub fn export_glb(&self, unit: &str) -> Result<Vec<u8>, JsValue> {
        let u: StepUnit = if unit.trim().is_empty() {
            StepUnit::Mm
        } else {
            unit.parse().map_err(|e: String| JsValue::from_str(&e))?
        };
        self.inner
            .doc
            .export_glb(u, None)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Export binary `.stl` bytes.
    pub fn export_stl(&self) -> Result<Vec<u8>, JsValue> {
        self.inner
            .doc
            .export_stl(None)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Export Wavefront `.obj` text.
    pub fn export_obj(&self) -> Result<String, JsValue> {
        self.inner
            .doc
            .export_obj(None)
            .map_err(|e| JsValue::from_str(&e.to_string()))
    }
}
