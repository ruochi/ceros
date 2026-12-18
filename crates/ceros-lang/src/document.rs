//! Self-contained, cloneable CAD [`Document`] storing [`ModelObject`]s, tolerance,
//! geometric inspection, craftsmanship linting, studio/blueprint rendering, and CAD exporters.

use ceros_brep::{
    brep_topology, build_teardown_json, check_printability_fdm_with_lint, draw_blueprint_svg,
    draw_blueprint_svg_with_options, export_3dm, export_3mf, export_glb_rich_with_nozzle,
    export_obj, export_step, export_stl, face_region, import_3dm, import_obj, import_step,
    import_stl, is_closed_solid, lint_objects, object_distance, orient_object_for_print,
    outward_signs, render_png, render_scene_png, render_scene_png_with_lint, render_styled_png,
    BlueprintOptions, DfmReport, ExportStepOptions, ImportReport, LintReport, ModelObject,
    NurbsCurve, NurbsSurface, OrientPrintResult, PrintProfile, RenderItem, RenderOptions,
    RenderStyle, SceneAnchor3D, StepUnit, ViewKind,
};
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::knots::rhino_knots;
use ceros_core::massprops::{
    centroid_ratio, face_integrals, planar_curve_area, sum_integrals, FaceIntegrals,
};
use ceros_core::measure::curve_length;
use ceros_core::{Vec3, DEFAULT_TOLERANCE};
use serde::{Deserialize, Serialize};
use serde_json::json;

/// Round scalar to 6 significant digits (snapping sub-`1e-10` noise to `0.0`), matching `ts-nurbs` inspection output.
fn round6(n: f64) -> f64 {
    if !n.is_finite() {
        return 0.0;
    }
    if n.abs() < 1e-10 {
        return 0.0;
    }
    let exp = n.abs().log10().floor() as i32;
    let scale = 10_f64.powi(5 - exp);
    if scale.is_finite() && scale > 0.0 {
        (n * scale).round() / scale
    } else {
        n
    }
}

#[inline]
fn num_json(n: f64) -> serde_json::Value {
    crate::value::Value::Number(round6(n)).to_json()
}

#[inline]
fn round_pt(p: Vec3) -> serde_json::Value {
    serde_json::Value::Array(vec![num_json(p[0]), num_json(p[1]), num_json(p[2])])
}

#[inline]
fn round_pair(p: [f64; 2]) -> serde_json::Value {
    serde_json::Value::Array(vec![num_json(p[0]), num_json(p[1])])
}

fn default_next_id() -> usize {
    1
}

fn default_tolerance() -> f64 {
    DEFAULT_TOLERANCE
}

/// Transactional CAD document holding curves, trimmed surfaces, and B-Rep polysurfaces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Document {
    objects: Vec<ModelObject>,
    #[serde(default)]
    anchors: Vec<SceneAnchor3D>,
    #[serde(default = "default_next_id")]
    next_id: usize,
    #[serde(default = "default_tolerance")]
    tolerance: f64,
    #[serde(default)]
    print_profile: PrintProfile,
}

impl Default for Document {
    fn default() -> Self {
        Self::new()
    }
}

impl Document {
    pub fn new() -> Self {
        Self {
            objects: Vec::new(),
            anchors: Vec::new(),
            next_id: 1,
            tolerance: DEFAULT_TOLERANCE,
            print_profile: PrintProfile::default(),
        }
    }

    /// Allocate the next sequential object ID (`"obj-1"`, `"obj-2"`, ...).
    pub fn next_object_id(&mut self) -> String {
        loop {
            let candidate = format!("obj-{}", self.next_id);
            self.next_id += 1;
            if !self.objects.iter().any(|o| o.id() == candidate) {
                return candidate;
            }
        }
    }

    /// Register `obj` into the document (assigning `next_object_id()` if its ID is empty) and return its ID.
    pub fn register(&mut self, mut obj: ModelObject) -> String {
        if obj.id().is_empty() {
            let id = self.next_object_id();
            obj.set_id(id);
        } else if let Some(num_str) = obj.id().strip_prefix("obj-") {
            if let Ok(n) = num_str.parse::<usize>() {
                if n >= self.next_id {
                    self.next_id = n + 1;
                }
            }
        }
        let id = obj.id().to_string();
        self.objects.push(obj);
        id
    }

    /// Replace an existing object in-place, keeping its `id`, `attributes`, and document index.
    pub fn replace(&mut self, old_id: &str, mut new_obj: ModelObject) -> NurbsResult<String> {
        let idx = self
            .find_index(old_id)
            .ok_or_else(|| not_found_err(old_id))?;
        let preserved_id = self.objects[idx].id().to_string();
        let preserved_attrs = self.objects[idx].attributes().clone();
        new_obj.set_id(preserved_id.clone());
        *new_obj.attributes_mut() = preserved_attrs;
        self.objects[idx] = new_obj;
        Ok(preserved_id)
    }

    /// Remove an object by `id` or `attributes.name`. Returns `true` if removed.
    pub fn unregister(&mut self, id_or_name: &str) -> bool {
        if let Some(idx) = self.find_index(id_or_name) {
            self.objects.remove(idx);
            true
        } else {
            false
        }
    }

    /// Look up an object by `id` first, then by `attributes.name`.
    pub fn lookup(&self, id_or_name: &str) -> Option<&ModelObject> {
        self.find_index(id_or_name).map(|idx| &self.objects[idx])
    }

    /// Look up a mutable object reference by `id` first, then by `attributes.name`.
    pub fn lookup_mut(&mut self, id_or_name: &str) -> Option<&mut ModelObject> {
        self.find_index(id_or_name)
            .map(move |idx| &mut self.objects[idx])
    }

    fn find_index(&self, id_or_name: &str) -> Option<usize> {
        self.objects
            .iter()
            .position(|o| o.id() == id_or_name)
            .or_else(|| {
                self.objects
                    .iter()
                    .position(|o| o.attributes().name.as_deref() == Some(id_or_name))
            })
    }

    /// Resolve an optional list of IDs/names to cloned [`ModelObject`]s (`None` or empty slice returns all objects).
    pub fn resolve_objects(&self, ids: Option<&[String]>) -> NurbsResult<Vec<ModelObject>> {
        match ids {
            None => Ok(self.objects.clone()),
            Some(list) if list.is_empty() => Ok(self.objects.clone()),
            Some(list) => {
                let mut out = Vec::with_capacity(list.len());
                for id_or_name in list {
                    let obj = self
                        .lookup(id_or_name)
                        .ok_or_else(|| not_found_err(id_or_name))?;
                    out.push(obj.clone());
                }
                Ok(out)
            }
        }
    }

    #[inline]
    pub fn all_objects(&self) -> &[ModelObject] {
        &self.objects
    }

    pub fn clear(&mut self) {
        self.objects.clear();
        self.anchors.clear();
        self.next_id = 1;
        self.print_profile = PrintProfile::default();
    }

    #[inline]
    pub fn print_profile(&self) -> PrintProfile {
        self.print_profile
    }

    #[inline]
    pub fn set_print_profile(&mut self, profile: PrintProfile) {
        self.print_profile = profile;
    }

    /// Add or overwrite a named 3D spatial anchor (`rs.AddAnchor`) exported into `.glb` `extras.ceros.anchors`.
    pub fn set_anchor(&mut self, anchor: SceneAnchor3D) {
        if let Some(pos) = self.anchors.iter().position(|a| a.name == anchor.name) {
            self.anchors[pos] = anchor;
        } else {
            self.anchors.push(anchor);
        }
    }

    pub fn anchors(&self) -> &[SceneAnchor3D] {
        &self.anchors
    }

    pub fn clear_anchors(&mut self) {
        self.anchors.clear();
    }

    #[inline]
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// Set absolute modeling tolerance (`> 0.0`), returning the previous tolerance.
    pub fn set_tolerance(&mut self, tol: f64) -> NurbsResult<f64> {
        if !(tol.is_finite() && tol > 0.0) {
            return fail(
                "BAD_TOLERANCE",
                format!("unitAbsoluteTolerance: expected a positive number, got {tol}."),
            );
        }
        let prev = self.tolerance;
        self.tolerance = tol;
        Ok(prev)
    }

    // ---------------------------------------------------------------- Inspection & Linting

    /// Concise summary per object in creation order.
    pub fn list_objects(&self) -> Vec<serde_json::Value> {
        self.objects
            .iter()
            .map(|obj| {
                let attrs = obj.attributes();
                let (_, lo, hi) = obj.bounding_box(self.tolerance);
                let bbox = json!({
                    "min": round_pt(lo),
                    "max": round_pt(hi),
                });
                match obj {
                    ModelObject::Curve(c) => json!({
                        "id": c.id,
                        "type": "curve",
                        "name": attrs.name,
                        "layer": attrs.layer,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "bbox": bbox,
                        "degree": c.data.degree,
                        "points": c.data.cv.len(),
                        "closed": c.is_closed(),
                        "length": num_json(curve_length(&c.data)),
                    }),
                    ModelObject::Surface(s) => json!({
                        "id": s.id,
                        "type": "surface",
                        "name": attrs.name,
                        "layer": attrs.layer,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "bbox": bbox,
                        "degree": [s.data.degree_u, s.data.degree_v],
                        "points": [s.count_u(), s.count_v()],
                        "trimmed": s.is_trimmed(),
                    }),
                    ModelObject::PolySurface(p) => json!({
                        "id": p.id,
                        "type": "polysurface",
                        "name": attrs.name,
                        "layer": attrs.layer,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "bbox": bbox,
                        "faces": p.surfaces.len(),
                        "closed": is_closed_solid(&p.surfaces, self.tolerance),
                    }),
                }
            })
            .collect()
    }

    /// Full geometric & mass-property definition of a single object by ID or name.
    pub fn inspect_object(&self, id_or_name: &str) -> NurbsResult<serde_json::Value> {
        let obj = self
            .lookup(id_or_name)
            .ok_or_else(|| not_found_err(id_or_name))?;
        let mut desc = self.describe_object(obj);
        let measure = self.measure_object(obj);
        if let Some(map) = desc.as_object_mut() {
            map.insert("measure".to_string(), measure);
        }
        Ok(desc)
    }

    fn describe_object(&self, obj: &ModelObject) -> serde_json::Value {
        let attrs = obj.attributes();
        let (_, lo, hi) = obj.bounding_box(self.tolerance);
        let bbox = json!({
            "min": round_pt(lo),
            "max": round_pt(hi),
        });

        match obj {
            ModelObject::Curve(c) => self.describe_curve(c, bbox),
            ModelObject::Surface(s) => self.describe_surface(s, bbox),
            ModelObject::PolySurface(p) => {
                let faces: Vec<serde_json::Value> = p
                    .surfaces
                    .iter()
                    .map(|f| {
                        let (_, flo, fhi) =
                            ModelObject::Surface(f.clone()).bounding_box(self.tolerance);
                        self.describe_surface(
                            f,
                            json!({ "min": round_pt(flo), "max": round_pt(fhi) }),
                        )
                    })
                    .collect();
                json!({
                    "id": p.id,
                    "type": "polysurface",
                    "name": attrs.name,
                    "color": attrs.color,
                    "metallic": attrs.metallic,
                    "roughness": attrs.roughness,
                    "bbox": bbox,
                    "faces": faces,
                })
            }
        }
    }

    fn describe_curve(&self, c: &NurbsCurve, bbox: serde_json::Value) -> serde_json::Value {
        let dom = c.domain();
        let pts: Vec<serde_json::Value> = c.points().into_iter().map(round_pt).collect();
        let weights: Vec<serde_json::Value> = c.weights().into_iter().map(num_json).collect();
        let knots: Vec<serde_json::Value> =
            rhino_knots(&c.data.knots).into_iter().map(num_json).collect();
        json!({
            "id": c.id,
            "type": "curve",
            "name": c.attributes.name,
            "color": c.attributes.color,
            "metallic": c.attributes.metallic,
            "roughness": c.attributes.roughness,
            "bbox": bbox,
            "degree": c.data.degree,
            "domain": round_pair(dom),
            "closed": c.is_closed(),
            "length": num_json(curve_length(&c.data)),
            "start": round_pt(c.point_at(dom[0])),
            "end": round_pt(c.point_at(dom[1])),
            "points": pts,
            "weights": weights,
            "knots": knots,
        })
    }

    fn describe_surface(&self, s: &NurbsSurface, bbox: serde_json::Value) -> serde_json::Value {
        let pts: Vec<serde_json::Value> = s.points().into_iter().map(round_pt).collect();
        let weights: Vec<serde_json::Value> = s.weights().into_iter().map(num_json).collect();
        let ku: Vec<serde_json::Value> =
            rhino_knots(&s.data.knots_u).into_iter().map(num_json).collect();
        let kv: Vec<serde_json::Value> =
            rhino_knots(&s.data.knots_v).into_iter().map(num_json).collect();
        json!({
            "id": s.id,
            "type": "surface",
            "name": s.attributes.name,
            "color": s.attributes.color,
            "metallic": s.attributes.metallic,
            "roughness": s.attributes.roughness,
            "bbox": bbox,
            "degree": [s.data.degree_u, s.data.degree_v],
            "domainU": round_pair(s.domain_u()),
            "domainV": round_pair(s.domain_v()),
            "pointCount": [s.count_u(), s.count_v()],
            "trimmed": s.is_trimmed(),
            "points": pts,
            "weights": weights,
            "knots": [ku, kv],
        })
    }

    fn measure_object(&self, obj: &ModelObject) -> serde_json::Value {
        match obj {
            ModelObject::Curve(c) => {
                let closed = c.is_closed();
                let mut m = serde_json::Map::new();
                m.insert("length".to_string(), num_json(curve_length(&c.data)));
                m.insert("closed".to_string(), json!(closed));
                if closed {
                    match planar_curve_area(&c.data, self.tolerance) {
                        Ok(mp) => {
                            m.insert("area".to_string(), num_json(mp.value));
                            m.insert("centroid".to_string(), round_pt(mp.centroid));
                        }
                        Err(_) => {
                            m.insert("planar".to_string(), json!(false));
                        }
                    }
                }
                serde_json::Value::Object(m)
            }
            ModelObject::Surface(s) => {
                let faces = std::slice::from_ref(s);
                self.measure_faces(faces, None, Some(s.is_trimmed()))
            }
            ModelObject::PolySurface(p) => {
                self.measure_faces(&p.surfaces, Some(p.surfaces.len()), None)
            }
        }
    }

    fn measure_faces(
        &self,
        faces: &[NurbsSurface],
        face_count: Option<usize>,
        trimmed: Option<bool>,
    ) -> serde_json::Value {
        let closed = is_closed_solid(faces, self.tolerance);
        let area_parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
            .iter()
            .map(|f| face_integrals(&f.data, &face_region(f), 1.0))
            .collect();
        let (area_val, area_err) = sum_integrals(&area_parts);

        let mut m = serde_json::Map::new();
        m.insert("area".to_string(), num_json(area_val.area));
        m.insert("closed".to_string(), json!(closed));

        if closed {
            let signs = outward_signs(faces, faces);
            let vol_parts: Vec<(FaceIntegrals, FaceIntegrals)> = faces
                .iter()
                .zip(signs.iter())
                .map(|(f, &sg)| face_integrals(&f.data, &face_region(f), sg))
                .collect();
            let (vol_val, vol_err) = sum_integrals(&vol_parts);
            let (vc, _) = centroid_ratio(
                vol_val.first_volume,
                vol_err.first_volume,
                vol_val.volume,
                vol_err.volume,
            );
            m.insert("volume".to_string(), num_json(vol_val.volume.abs()));
            m.insert("centroid".to_string(), round_pt(vc));
        } else {
            let (ac, _) = centroid_ratio(
                area_val.first_area,
                area_err.first_area,
                area_val.area,
                area_err.area,
            );
            m.insert("centroid".to_string(), round_pt(ac));
        }

        if let Some(fc) = face_count {
            m.insert("faceCount".to_string(), json!(fc));
        }
        if let Some(tr) = trimmed {
            m.insert("trimmed".to_string(), json!(tr));
        }
        serde_json::Value::Object(m)
    }

    /// Shortest 3D distance and closest witness points between two objects `a` and `b`.
    pub fn measure_distance(&self, a: &str, b: &str) -> NurbsResult<serde_json::Value> {
        let oa = self.lookup(a).ok_or_else(|| not_found_err(a))?;
        let ob = self.lookup(b).ok_or_else(|| not_found_err(b))?;
        let (d, pa, pb) = object_distance(oa, ob, self.tolerance);
        Ok(json!({
            "distance": num_json(d),
            "pointA": round_pt(pa),
            "pointB": round_pt(pb),
        }))
    }

    /// Run deterministic craftsmanship & assembly contact-graph lint over the document.
    pub fn lint(&self) -> LintReport {
        lint_objects(&self.objects, self.tolerance)
    }

    /// Run FDM 3D-printing manufacturability DFM lint (`bed_contact`, COM stability, overhangs, `min_wall < 2×nozzle`).
    pub fn check_printability(&self, overhang_deg: f64) -> DfmReport {
        let items = self.render_items(None).unwrap_or_default();
        let lint = lint_objects(&self.objects, self.tolerance);
        check_printability_fdm_with_lint(
            &items,
            self.print_profile.nozzle_mm,
            overhang_deg,
            Some(&lint),
        )
    }

    /// Auto-orient selected (or all) document solids onto the `Z = 0` build plate to minimize overhangs
    /// and maximize bed contact area.
    pub fn orient_for_print(
        &mut self,
        ids: Option<&[String]>,
        overhang_deg: f64,
    ) -> NurbsResult<OrientPrintResult> {
        let target_indices: Vec<usize> = match ids {
            None => (0..self.objects.len()).collect(),
            Some(list) if list.is_empty() => (0..self.objects.len()).collect(),
            Some(list) => {
                let mut idxs = Vec::with_capacity(list.len());
                for id_or_name in list {
                    let idx = self
                        .find_index(id_or_name)
                        .ok_or_else(|| not_found_err(id_or_name))?;
                    idxs.push(idx);
                }
                idxs
            }
        };

        if target_indices.is_empty() {
            return Ok(OrientPrintResult {
                rotation_deg: 0.0,
                rotation_axis: [0.0, 0.0, 1.0],
                bed_contact_mm2: 0.0,
                overhang_ratio: 0.0,
            });
        }

        let tol = self.tolerance;
        let mut max_rot = 0.0_f64;
        let mut primary_axis = [0.0, 0.0, 1.0];
        let mut total_bed = 0.0_f64;
        let mut max_ov = 0.0_f64;

        for idx in target_indices {
            let res = orient_object_for_print(&mut self.objects[idx], overhang_deg, tol);
            if res.rotation_deg >= max_rot {
                max_rot = res.rotation_deg;
                primary_axis = res.rotation_axis;
            }
            total_bed += res.bed_contact_mm2;
            max_ov = max_ov.max(res.overhang_ratio);
        }

        Ok(OrientPrintResult {
            rotation_deg: max_rot,
            rotation_axis: primary_axis,
            bed_contact_mm2: (total_bed * 1000.0).round() / 1000.0,
            overhang_ratio: (max_ov * 10000.0).round() / 10000.0,
        })
    }

    /// Compute the multi-part assembly explode-vector & DFM teardown contract JSON.
    pub fn teardown(&self, unit: StepUnit) -> NurbsResult<serde_json::Value> {
        let items = self.render_items(None)?;
        let lint = if self.objects.len() <= 24 {
            Some(lint_objects(&self.objects, self.tolerance))
        } else {
            None
        };
        Ok(build_teardown_json(
            &items,
            unit.as_meters(),
            &self.anchors,
            lint.as_ref(),
            self.print_profile.nozzle_mm,
        ))
    }

    // ---------------------------------------------------------------- Rendering & CAD Exporters

    /// Convert selected (or all) document objects into [`RenderItem`]s.
    pub fn render_items(&self, ids: Option<&[String]>) -> NurbsResult<Vec<RenderItem>> {
        let objs = self.resolve_objects(ids)?;
        Ok(objs
            .iter()
            .map(|o| o.to_render_item(self.tolerance))
            .collect())
    }

    /// Render a studio shaded PNG for `view` at `(width, height)`.
    pub fn render_png(
        &self,
        view: ViewKind,
        width: u32,
        height: u32,
        ids: Option<&[String]>,
    ) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        Ok(render_png(&items, view, width, height))
    }

    /// Render a studio or AI diagnostic PNG (`Studio`, `Diag`, `Topo`, `Zebra`, `Ruler`, `Xray`, `Section`, `Selectors`).
    /// Automatically attaches a live [`LintReport`] overlay for `Diag` and `Xray` styles.
    pub fn render_png_styled(
        &self,
        view: ViewKind,
        style: RenderStyle,
        width: u32,
        height: u32,
        ids: Option<&[String]>,
    ) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        let lint = if matches!(style, RenderStyle::Diag | RenderStyle::Xray) {
            let objs = self.resolve_objects(ids)?;
            Some(lint_objects(&objs, self.tolerance))
        } else {
            None
        };
        Ok(render_styled_png(
            &items,
            view,
            style,
            width,
            height,
            lint.as_ref(),
        ))
    }

    /// Render a PNG with full [`RenderOptions`] (attaching live [`LintReport`] when `opts.style` is `Diag` or `Xray`).
    pub fn render_scene_png(
        &self,
        opts: &RenderOptions,
        ids: Option<&[String]>,
    ) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        if matches!(opts.style, RenderStyle::Diag | RenderStyle::Xray) {
            let objs = self.resolve_objects(ids)?;
            let lint = lint_objects(&objs, self.tolerance);
            Ok(render_scene_png_with_lint(&items, opts, Some(&lint)))
        } else {
            Ok(render_scene_png(&items, opts))
        }
    }

    /// Generate a 4-view hidden-line engineering blueprint `.svg`.
    pub fn draw_svg(
        &self,
        opts: Option<&BlueprintOptions>,
        ids: Option<&[String]>,
    ) -> NurbsResult<String> {
        let items = self.render_items(ids)?;
        match opts {
            Some(o) => Ok(draw_blueprint_svg_with_options(&items, o)),
            None => Ok(draw_blueprint_svg(&items)),
        }
    }

    /// Export selected (or all) document objects to ISO 10303-21 STEP AP214, returning `(step_text, warnings)`.
    pub fn export_step(
        &self,
        unit: StepUnit,
        name: Option<&str>,
        ids: Option<&[String]>,
    ) -> NurbsResult<(String, Vec<String>)> {
        let objs = self.resolve_objects(ids)?;
        let opts = ExportStepOptions {
            tolerance: self.tolerance,
            unit,
            name: name.unwrap_or("ceros").to_string(),
        };
        Ok(export_step(&objs, &opts))
    }

    /// Export selected (or all) document objects to NURBS-enriched binary glTF 2.0 (`.glb`).
    pub fn export_glb(&self, unit: StepUnit, ids: Option<&[String]>) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        let objs = self.resolve_objects(ids)?;
        let lint = if objs.len() <= 24 {
            Some(lint_objects(&objs, self.tolerance))
        } else {
            None
        };
        Ok(export_glb_rich_with_nozzle(
            &items,
            unit.as_meters(),
            &self.anchors,
            lint.as_ref(),
            self.print_profile.nozzle_mm,
        ))
    }

    /// Export selected (or all) document objects to binary `.stl`.
    pub fn export_stl(&self, ids: Option<&[String]>) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        Ok(export_stl(&items))
    }

    /// Export selected (or all) document objects to Wavefront `.obj`.
    pub fn export_obj(&self, ids: Option<&[String]>) -> NurbsResult<String> {
        let items = self.render_items(ids)?;
        Ok(export_obj(&items))
    }

    /// Export selected (or all) document objects to 3D Manufacturing Format `.3mf` (PKZIP + Deflate + multi-color XML).
    pub fn export_3mf(&self, unit: StepUnit, ids: Option<&[String]>) -> NurbsResult<Vec<u8>> {
        let items = self.render_items(ids)?;
        Ok(export_3mf(&items, unit))
    }

    /// Export selected (or all) document objects to pure-Rust Rhino `.3dm` (openNURBS v60), returning `(bytes, warnings)`.
    pub fn export_3dm(
        &self,
        unit: StepUnit,
        ids: Option<&[String]>,
    ) -> NurbsResult<(Vec<u8>, Vec<String>)> {
        let objs = self.resolve_objects(ids)?;
        Ok(export_3dm(&objs, unit, self.tolerance))
    }

    // ---------------------------------------------------------------- CAD & Mesh Importers

    fn register_import_report(&mut self, report: ImportReport) -> (Vec<String>, Vec<String>) {
        let mut ids = Vec::with_capacity(report.objects.len());
        for mut obj in report.objects {
            // Allocate fresh sequential document IDs (`obj-1`, `obj-2`, ...) to avoid collisions.
            obj.set_id(String::new());
            ids.push(self.register(obj));
        }
        (ids, report.warnings)
    }

    /// Import an ISO 10303-21 `.step`/`.stp` text buffer into the document, returning `(imported_ids, warnings)`.
    pub fn import_step(&mut self, text: &str) -> NurbsResult<(Vec<String>, Vec<String>)> {
        let report = import_step(text, self.tolerance)?;
        Ok(self.register_import_report(report))
    }

    /// Import a Rhino `.3dm` binary archive into the document, returning `(imported_ids, warnings)`.
    pub fn import_3dm(&mut self, bytes: &[u8]) -> NurbsResult<(Vec<String>, Vec<String>)> {
        let report = import_3dm(bytes, self.tolerance)?;
        Ok(self.register_import_report(report))
    }

    /// Import a binary or ASCII `.stl` file into the document (merging coplanar faces), returning `(imported_ids, warnings)`.
    pub fn import_stl(
        &mut self,
        bytes: &[u8],
        name_hint: Option<&str>,
    ) -> NurbsResult<(Vec<String>, Vec<String>)> {
        let report = import_stl(bytes, name_hint, self.tolerance)?;
        Ok(self.register_import_report(report))
    }

    /// Import a Wavefront `.obj` text buffer into the document, returning `(imported_ids, warnings)`.
    pub fn import_obj(&mut self, text: &str) -> NurbsResult<(Vec<String>, Vec<String>)> {
        let report = import_obj(text, self.tolerance)?;
        Ok(self.register_import_report(report))
    }

    /// Import a CAD/mesh byte buffer by format (`"step" | "stp" | "3dm" | "stl" | "obj"`).
    pub fn import_bytes(
        &mut self,
        format: &str,
        bytes: &[u8],
        name_hint: Option<&str>,
    ) -> NurbsResult<(Vec<String>, Vec<String>)> {
        match format.trim().to_ascii_lowercase().as_str() {
            "step" | "stp" => {
                let text = std::str::from_utf8(bytes).map_err(|e| {
                    ceros_core::NurbsError::new(
                        "BAD_UTF8",
                        format!("STEP file is not valid UTF-8: {e}"),
                    )
                })?;
                self.import_step(text)
            }
            "3dm" => self.import_3dm(bytes),
            "stl" => self.import_stl(bytes, name_hint),
            "obj" => {
                let text = std::str::from_utf8(bytes).map_err(|e| {
                    ceros_core::NurbsError::new(
                        "BAD_UTF8",
                        format!("OBJ file is not valid UTF-8: {e}"),
                    )
                })?;
                self.import_obj(text)
            }
            other => fail_hint(
                "BAD_IMPORT_FORMAT",
                format!("Unsupported import format \"{other}\"."),
                "Supported CAD/mesh import formats: step, stp, 3dm, stl, obj.",
            ),
        }
    }

    /// Export openNURBS `ON_Brep` topological & geometric tables (and curves) as structured JSON.
    pub fn export_on_brep_json(&self, ids: Option<&[String]>) -> NurbsResult<serde_json::Value> {
        let objs = self.resolve_objects(ids)?;
        let mut entries = Vec::with_capacity(objs.len());
        for obj in &objs {
            let attrs = obj.attributes();
            match obj {
                ModelObject::Curve(c) => {
                    entries.push(json!({
                        "id": c.id,
                        "kind": "curve",
                        "name": attrs.name,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "curve": {
                            "degree": c.data.degree,
                            "knots": c.data.knots,
                            "points": c.points(),
                            "weights": c.weights(),
                        },
                    }));
                }
                ModelObject::Surface(s) => {
                    let brep = brep_topology(std::slice::from_ref(s), self.tolerance, true);
                    entries.push(json!({
                        "id": s.id,
                        "kind": "surface",
                        "name": attrs.name,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "brep": brep,
                    }));
                }
                ModelObject::PolySurface(p) => {
                    let brep = brep_topology(&p.surfaces, self.tolerance, true);
                    entries.push(json!({
                        "id": p.id,
                        "kind": "polysurface",
                        "name": attrs.name,
                        "color": attrs.color,
                        "metallic": attrs.metallic,
                        "roughness": attrs.roughness,
                        "brep": brep,
                    }));
                }
            }
        }
        Ok(json!({
            "tolerance": self.tolerance,
            "objects": entries,
        }))
    }
}

fn not_found_err(id_or_name: &str) -> ceros_core::NurbsError {
    fail_hint::<()>(
        "NOT_FOUND",
        format!("No object with id or name \"{id_or_name}\"."),
        "Call list_objects to see what exists.",
    )
    .unwrap_err()
}
