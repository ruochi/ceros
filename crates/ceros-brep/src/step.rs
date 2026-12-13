//! ISO 10303-21 STEP AP214 (`automotive_design`) exact NURBS B-Rep & wireframe exporter.
//!
//! Exports [`ModelObject`] curves, trimmed/untrimmed surfaces, open polysurfaces, closed manifold
//! solids (`MANIFOLD_SOLID_BREP`), and hollow solids with internal cavities (`BREP_WITH_VOIDS`),
//! preserving exact rational/polynomial B-spline control grids and 2D parameter-space `PCURVE`s.

use std::collections::{HashMap, HashSet};
use std::fmt;
use std::str::FromStr;
use std::time::{SystemTime, UNIX_EPOCH};

use ceros_core::curve::CurveData;
use ceros_core::vec::Vec3;
use serde::{Deserialize, Serialize};

use crate::brep::{connected_component_indices, is_closed_solid, outward_signs};
use crate::objects::{ModelObject, NurbsSurface};
use crate::topo::{brep_topology, LoopType, OnBrep, OnCurve, OnSurface, TrimType};

/// Length unit written into the STEP `GLOBAL_UNIT_ASSIGNED_CONTEXT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum StepUnit {
    #[default]
    Mm,
    Cm,
    M,
    Inch,
}

impl StepUnit {
    /// Conversion factor from this unit into SI metres.
    pub const fn as_meters(&self) -> f64 {
        match self {
            Self::Mm => 0.001,
            Self::Cm => 0.01,
            Self::M => 1.0,
            Self::Inch => 0.0254,
        }
    }

    pub const fn as_str(&self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::Cm => "cm",
            Self::M => "m",
            Self::Inch => "inch",
        }
    }
}

impl fmt::Display for StepUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for StepUnit {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => Ok(Self::Mm),
            "cm" | "centimeter" | "centimeters" | "centimetre" | "centimetres" => Ok(Self::Cm),
            "m" | "meter" | "meters" | "metre" | "metres" => Ok(Self::M),
            "in" | "inch" | "inches" => Ok(Self::Inch),
            other => Err(format!(
                "unknown STEP unit '{other}' (expected mm, cm, m, or inch)"
            )),
        }
    }
}

/// Configuration options for [`export_step`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExportStepOptions {
    /// Model uncertainty & 3D edge-polyline refinement tolerance (default `0.001`).
    pub tolerance: f64,
    /// Coordinate length unit (default [`StepUnit::Mm`]).
    pub unit: StepUnit,
    /// STEP `PRODUCT` and `FILE_NAME` identifier (default `"ceros"`).
    pub name: String,
}

impl Default for ExportStepOptions {
    fn default() -> Self {
        Self {
            tolerance: 0.001,
            unit: StepUnit::Mm,
            name: "ceros".to_string(),
        }
    }
}

// ---------------------------------------------------------------- Part 21 Lexical Encoding

/// Format an ISO 10303-21 `REAL` token: always includes `.` and uses uppercase `E` with optional `-`.
fn step_real(x: f64) -> Result<String, String> {
    if !x.is_finite() {
        return Err(format!("STEP: non-finite number {x}"));
    }
    if x == 0.0 {
        return Ok("0.".to_string());
    }
    let abs = x.abs();
    if !(1e-6..1e16).contains(&abs) {
        let s = format!("{x:E}");
        if let Some(e_pos) = s.find('E') {
            let mut mantissa = s[..e_pos].to_string();
            let exp_raw = s[(e_pos + 1)..].trim_start_matches('+');
            if !mantissa.contains('.') {
                mantissa.push('.');
            }
            return Ok(format!("{mantissa}E{exp_raw}"));
        }
    }
    let mut s = x.to_string();
    if !s.contains('.') {
        s.push('.');
    }
    Ok(s)
}

/// Format an ISO 10303-21 `STRING` literal: `'...'` with `''`, `\\`, and `\X2\<UTF-16BE-HEX>\X0\`.
fn step_str(s: &str) -> String {
    let mut out = String::new();
    let mut wide = String::new();
    let flush = |out: &mut String, wide: &mut String| {
        if !wide.is_empty() {
            out.push_str("\\X2\\");
            out.push_str(wide);
            out.push_str("\\X0\\");
            wide.clear();
        }
    };
    for code in s.encode_utf16() {
        if (32..127).contains(&code) {
            flush(&mut out, &mut wide);
            let ch = code as u8 as char;
            match ch {
                '\'' => out.push_str("''"),
                '\\' => out.push_str("\\\\"),
                _ => out.push(ch),
            }
        } else if code >= 127 {
            wide.push_str(&format!("{code:04X}"));
        }
    }
    flush(&mut out, &mut wide);
    format!("'{out}'")
}

#[inline]
const fn step_bool(b: bool) -> &'static str {
    if b {
        ".T."
    } else {
        ".F."
    }
}

fn step_list<T: fmt::Display>(xs: &[T]) -> String {
    let mut s = String::from("(");
    for (i, x) in xs.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        s.push_str(&x.to_string());
    }
    s.push(')');
    s
}

struct Part21 {
    lines: Vec<String>,
    n: usize,
}

impl Part21 {
    fn new() -> Self {
        Self {
            lines: Vec::new(),
            n: 0,
        }
    }

    fn add(&mut self, entity: impl AsRef<str>) -> String {
        self.n += 1;
        let id = format!("#{}", self.n);
        self.lines.push(format!("{id}={};", entity.as_ref()));
        id
    }

    fn finish(&self, header: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\n{header}ENDSEC;\nDATA;\n{}\nENDSEC;\nEND-ISO-10303-21;\n",
            self.lines.join("\n")
        )
    }
}

/// Format current UTC wall clock as `'YYYY-MM-DDTHH:MM:SS'` using pure `std` civil-from-days math.
fn iso8601_utc_now() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(1_767_225_600);
    let days = secs.div_euclid(86_400);
    let sod = secs.rem_euclid(86_400);
    let hour = sod / 3600;
    let minute = (sod % 3600) / 60;
    let second = sod % 60;

    // Howard Hinnant's civil_from_days algorithm.
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };

    format!("{year:04}-{m:02}-{d:02}T{hour:02}:{minute:02}:{second:02}")
}

// ---------------------------------------------------------------- STEP Geometry Entities

fn knots_and_mults(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut k: Vec<f64> = Vec::new();
    let mut m: Vec<usize> = Vec::new();
    for &x in knots {
        if let Some(&last) = k.last() {
            if (x - last).abs() <= 1e-14 * x.abs().max(1.0) {
                *m.last_mut().unwrap() += 1;
                continue;
            }
        }
        k.push(x);
        m.push(1);
    }
    (k, m)
}

struct Geometry {
    points: HashMap<String, String>,
    ctx2d: String,
}

impl Geometry {
    fn new(w: &mut Part21) -> Self {
        let ctx2d = w.add(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE',''))",
        );
        Self {
            points: HashMap::new(),
            ctx2d,
        }
    }

    fn point(&mut self, w: &mut Part21, coords: &[f64]) -> Result<String, String> {
        let reals: Result<Vec<String>, String> = coords.iter().map(|&x| step_real(x)).collect();
        let key = reals?.join(",");
        if let Some(id) = self.points.get(&key) {
            return Ok(id.clone());
        }
        let id = w.add(format!("CARTESIAN_POINT('',({key}))"));
        self.points.insert(key, id.clone());
        Ok(id)
    }

    fn direction(&mut self, w: &mut Part21, d: Vec3) -> Result<String, String> {
        let reals = [step_real(d[0])?, step_real(d[1])?, step_real(d[2])?];
        Ok(w.add(format!("DIRECTION('',{})", step_list(&reals))))
    }

    fn curve(
        &mut self,
        w: &mut Part21,
        degree: usize,
        knots: &[f64],
        points: &[Vec<f64>],
        weights: Option<&[f64]>,
        name: &str,
    ) -> Result<String, String> {
        let (k, m) = knots_and_mults(knots);
        let mut cp_ids = Vec::with_capacity(points.len());
        for p in points {
            cp_ids.push(self.point(w, p)?);
        }
        let k_reals: Result<Vec<String>, String> = k.iter().map(|&x| step_real(x)).collect();
        let knot_part = format!("{},{},.UNSPECIFIED.", step_list(&m), step_list(&k_reals?));
        let cps = step_list(&cp_ids);

        if let Some(ws) = weights {
            let w_reals: Result<Vec<String>, String> = ws.iter().map(|&x| step_real(x)).collect();
            Ok(w.add(format!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({degree},{cps},.UNSPECIFIED.,.F.,.F.) \
                 B_SPLINE_CURVE_WITH_KNOTS({knot_part}) CURVE() GEOMETRIC_REPRESENTATION_ITEM() \
                 RATIONAL_B_SPLINE_CURVE({}) REPRESENTATION_ITEM({}))",
                step_list(&w_reals?),
                step_str(name)
            )))
        } else {
            Ok(w.add(format!(
                "B_SPLINE_CURVE_WITH_KNOTS({},{degree},{cps},.UNSPECIFIED.,.F.,.F.,{knot_part})",
                step_str(name)
            )))
        }
    }

    fn nurbs_curve(
        &mut self,
        w: &mut Part21,
        c: &CurveData,
        name: &str,
    ) -> Result<String, String> {
        let rational = c.cv.iter().any(|h| (h[3] - 1.0).abs() > 1e-14);
        let pts: Vec<Vec<f64>> = c
            .cv
            .iter()
            .map(|h| vec![h[0] / h[3], h[1] / h[3], h[2] / h[3]])
            .collect();
        let weights: Option<Vec<f64>> = if rational {
            Some(c.cv.iter().map(|h| h[3]).collect())
        } else {
            None
        };
        self.curve(w, c.degree, &c.knots, &pts, weights.as_deref(), name)
    }

    fn on_curve(&mut self, w: &mut Part21, c: &OnCurve) -> Result<String, String> {
        let dim = c.dim as usize;
        let pts: Vec<Vec<f64>> = if c.rational {
            c.cv.iter()
                .map(|h| h[..dim].iter().map(|&x| x / h[dim]).collect())
                .collect()
        } else {
            c.cv.clone()
        };
        let weights: Option<Vec<f64>> = if c.rational {
            Some(c.cv.iter().map(|h| h[dim]).collect())
        } else {
            None
        };
        self.curve(w, c.degree, &c.knots, &pts, weights.as_deref(), "")
    }

    fn surface(&mut self, w: &mut Part21, s: &OnSurface) -> Result<String, String> {
        let mut row_lists = Vec::with_capacity(s.cv.len());
        for row in &s.cv {
            let mut row_ids = Vec::with_capacity(row.len());
            for h in row {
                let pt = if s.rational {
                    [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
                } else {
                    [h[0], h[1], h[2]]
                };
                row_ids.push(self.point(w, &pt)?);
            }
            row_lists.push(step_list(&row_ids));
        }
        let grid = step_list(&row_lists);
        let (uk, um) = knots_and_mults(&s.knots_u);
        let (vk, vm) = knots_and_mults(&s.knots_v);
        let uk_reals: Result<Vec<String>, String> = uk.iter().map(|&x| step_real(x)).collect();
        let vk_reals: Result<Vec<String>, String> = vk.iter().map(|&x| step_real(x)).collect();
        let knot_part = format!(
            "{},{},{},{},.UNSPECIFIED.",
            step_list(&um),
            step_list(&vm),
            step_list(&uk_reals?),
            step_list(&vk_reals?)
        );

        if !s.rational {
            return Ok(w.add(format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},{grid},.UNSPECIFIED.,.F.,.F.,.F.,{knot_part})",
                s.degree_u, s.degree_v
            )));
        }

        let mut weight_rows = Vec::with_capacity(s.cv.len());
        for row in &s.cv {
            let wr: Result<Vec<String>, String> = row.iter().map(|h| step_real(h[3])).collect();
            weight_rows.push(step_list(&wr?));
        }
        let weights = step_list(&weight_rows);
        Ok(w.add(format!(
            "(BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},{grid},.UNSPECIFIED.,.F.,.F.,.F.) \
             B_SPLINE_SURFACE_WITH_KNOTS({knot_part}) GEOMETRIC_REPRESENTATION_ITEM() \
             RATIONAL_B_SPLINE_SURFACE({weights}) REPRESENTATION_ITEM('') SURFACE())",
            s.degree_u, s.degree_v
        )))
    }

    fn pcurve(
        &mut self,
        w: &mut Part21,
        surface_id: &str,
        c: &OnCurve,
        reversed: bool,
    ) -> Result<String, String> {
        let owned;
        let curve_ref = if reversed {
            let a = c.knots[0];
            let b = *c.knots.last().unwrap();
            let mut knots: Vec<f64> = c.knots.iter().map(|&t| a + b - t).collect();
            knots.reverse();
            let mut cv = c.cv.clone();
            cv.reverse();
            owned = OnCurve {
                dim: c.dim,
                rational: c.rational,
                degree: c.degree,
                knots,
                cv,
            };
            &owned
        } else {
            c
        };
        let c2_id = self.on_curve(w, curve_ref)?;
        let rep = w.add(format!(
            "DEFINITIONAL_REPRESENTATION('',({c2_id}),{})",
            self.ctx2d
        ));
        Ok(w.add(format!("PCURVE('',{surface_id},{rep})")))
    }
}

// ---------------------------------------------------------------- STEP Topology Entities

#[derive(Default)]
struct Shells {
    solids: Vec<String>,
    surface_models: Vec<String>,
}

fn write_faces(
    g: &mut Geometry,
    w: &mut Part21,
    faces: &[NurbsSurface],
    name: &str,
    tol: f64,
    out: &mut Shells,
    warnings: &mut Vec<String>,
) -> Result<(), String> {
    let brep: OnBrep = brep_topology(faces, tol, true);
    let closed = is_closed_solid(faces, tol);

    let mut sign: Vec<f64> = vec![1.0; faces.len()];
    let mut components: Vec<Vec<usize>> = vec![(0..faces.len()).collect()];
    let mut outer: HashSet<usize> = HashSet::from([0]);

    if closed {
        components = connected_component_indices(faces, tol, &[]);
        let overall = outward_signs(faces, faces);
        outer.clear();
        for (ci, c) in components.iter().enumerate() {
            let cf: Vec<NurbsSurface> = c.iter().map(|&i| faces[i].clone()).collect();
            let own = outward_signs(&cf, &cf);
            let agree = c
                .iter()
                .enumerate()
                .filter(|&(k, &i)| (own[k] > 0.0) == (overall[i] > 0.0))
                .count();
            if agree * 2 >= c.len() {
                outer.insert(ci);
            }
            for (k, &i) in c.iter().enumerate() {
                sign[i] = if outer.contains(&ci) {
                    overall[i]
                } else {
                    -own[k]
                };
            }
        }
    }

    let mut surface_ids = Vec::with_capacity(brep.surfaces.len());
    for s in &brep.surfaces {
        surface_ids.push(g.surface(w, s)?);
    }

    let mut vertex_ids = Vec::with_capacity(brep.vertices.len());
    for v in &brep.vertices {
        let pt_id = g.point(w, &v.point)?;
        vertex_ids.push(w.add(format!("VERTEX_POINT('',{pt_id})")));
    }

    let mut edge_ids = Vec::with_capacity(brep.edges.len());
    for e in &brep.edges {
        let c3 = g.on_curve(w, &brep.c3[e.c3])?;
        let mut pcurves = Vec::with_capacity(e.trims.len());
        let mut all_seam = e.trims.len() == 2;
        for &ti in &e.trims {
            let t = &brep.trims[ti];
            if t.trim_type != TrimType::Seam {
                all_seam = false;
            }
            let srf_id = &surface_ids[brep.loops[t.loop_idx].face];
            pcurves.push(g.pcurve(w, srf_id, &brep.c2[t.c2], t.rev3d)?);
        }
        let geom = if !pcurves.is_empty() {
            let kind = if all_seam {
                "SEAM_CURVE"
            } else {
                "SURFACE_CURVE"
            };
            w.add(format!("{kind}('',{c3},{},.PCURVE_S1.)", step_list(&pcurves)))
        } else {
            c3
        };
        edge_ids.push(w.add(format!(
            "EDGE_CURVE('',{},{},{geom},.T.)",
            vertex_ids[e.vertices[0]], vertex_ids[e.vertices[1]]
        )));
    }

    let mut face_ids: Vec<Option<String>> = Vec::with_capacity(brep.faces.len());
    for (fi, f) in brep.faces.iter().enumerate() {
        let same_sense = sign[fi] > 0.0;
        let mut bounds = Vec::new();
        for &li in &f.loops {
            let lp = &brep.loops[li];
            let mut oriented = Vec::new();
            for &ti in &lp.trims {
                let t = &brep.trims[ti];
                if t.trim_type == TrimType::Singular || t.edge < 0 {
                    continue;
                }
                let eid = &edge_ids[t.edge as usize];
                oriented.push(w.add(format!(
                    "ORIENTED_EDGE('',*,*,{eid},{})",
                    step_bool(!t.rev3d)
                )));
            }
            if oriented.is_empty() {
                continue;
            }
            let el = w.add(format!("EDGE_LOOP('',{})", step_list(&oriented)));
            let bound_kind = if lp.loop_type == LoopType::Outer {
                "FACE_OUTER_BOUND"
            } else {
                "FACE_BOUND"
            };
            bounds.push(w.add(format!(
                "{bound_kind}('',{el},{})",
                step_bool(same_sense)
            )));
        }
        if bounds.is_empty() {
            warnings.push(format!(
                "STEP: a face of \"{name}\" has no boundary and was skipped."
            ));
            face_ids.push(None);
        } else {
            face_ids.push(Some(w.add(format!(
                "ADVANCED_FACE('',{},{},{})",
                step_list(&bounds),
                surface_ids[f.surface],
                step_bool(same_sense)
            ))));
        }
    }

    if !closed {
        let ids: Vec<String> = face_ids.into_iter().flatten().collect();
        if ids.is_empty() {
            return Ok(());
        }
        let shell = w.add(format!("OPEN_SHELL('',{})", step_list(&ids)));
        out.surface_models
            .push(w.add(format!("SHELL_BASED_SURFACE_MODEL({},({shell}))", step_str(name))));
        return Ok(());
    }

    #[derive(Clone, Copy)]
    struct ShellBox {
        lo: Vec3,
        hi: Vec3,
        size: f64,
    }

    let comp_box = |c: &[usize]| -> ShellBox {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for &i in c {
            for p in faces[i].points() {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        ShellBox {
            lo,
            hi,
            size: (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]),
        }
    };

    struct SolidEntry {
        c: Vec<usize>,
        b: ShellBox,
        voids: Vec<Vec<usize>>,
    }

    let mut solids: Vec<SolidEntry> = components
        .iter()
        .enumerate()
        .filter(|(ci, _)| outer.contains(ci))
        .map(|(_, c)| SolidEntry {
            c: c.clone(),
            b: comp_box(c),
            voids: Vec::new(),
        })
        .collect();

    for (ci, c) in components.iter().enumerate() {
        if outer.contains(&ci) {
            continue;
        }
        let b = comp_box(c);
        let host_idx = solids
            .iter()
            .enumerate()
            .filter(|(_, s)| {
                (0..3).all(|k| s.b.lo[k] <= b.lo[k] + tol && s.b.hi[k] >= b.hi[k] - tol)
            })
            .min_by(|(_, x), (_, y)| {
                x.b.size
                    .partial_cmp(&y.b.size)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(idx, _)| idx);

        if let Some(hi) = host_idx {
            solids[hi].voids.push(c.clone());
        } else {
            warnings.push(format!(
                "STEP: an inner shell of \"{name}\" lies in no outer shell; written as its own solid."
            ));
            solids.push(SolidEntry {
                c: c.clone(),
                b,
                voids: Vec::new(),
            });
        }
    }

    let shell_of = |w: &mut Part21, c: &[usize]| -> String {
        let ids: Vec<String> = c.iter().filter_map(|&i| face_ids[i].clone()).collect();
        w.add(format!("CLOSED_SHELL('',{})", step_list(&ids)))
    };

    for s in solids {
        let shell = shell_of(w, &s.c);
        if s.voids.is_empty() {
            out.solids
                .push(w.add(format!("MANIFOLD_SOLID_BREP({},{shell})", step_str(name))));
        } else {
            let void_ids: Vec<String> = s
                .voids
                .iter()
                .map(|v| {
                    let vs = shell_of(w, v);
                    w.add(format!("ORIENTED_CLOSED_SHELL('',*,{vs},.F.)"))
                })
                .collect();
            out.solids.push(w.add(format!(
                "BREP_WITH_VOIDS({},{shell},{})",
                step_str(name),
                step_list(&void_ids)
            )));
        }
    }

    Ok(())
}

fn add_units(w: &mut Part21, unit: StepUnit) -> String {
    if unit == StepUnit::Inch {
        let mm = w.add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
        let factor = w.add(format!(
            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),{mm})"
        ));
        let dims = w.add("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)");
        return w.add(format!(
            "(CONVERSION_BASED_UNIT('INCH',{factor}) LENGTH_UNIT() NAMED_UNIT({dims}))"
        ));
    }
    let prefix = match unit {
        StepUnit::Mm => ".MILLI.",
        StepUnit::Cm => ".CENTI.",
        StepUnit::M => "$",
        StepUnit::Inch => unreachable!(),
    };
    w.add(format!("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({prefix},.METRE.))"))
}

/// Export [`ModelObject`]s to an ISO 10303-21 STEP AP214 (`automotive_design`) document,
/// returning `(step_content, warnings)`.
pub fn export_step(objects: &[ModelObject], opts: &ExportStepOptions) -> (String, Vec<String>) {
    let tol = if opts.tolerance.is_finite() && opts.tolerance > 0.0 {
        opts.tolerance
    } else {
        0.001
    };
    let unit = opts.unit;
    let product_name = if opts.name.is_empty() {
        "ceros"
    } else {
        opts.name.as_str()
    };

    let mut warnings = Vec::new();
    let mut w = Part21::new();

    let app = w.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')");
    w.add(format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{app})"
    ));
    let pc = w.add(format!("PRODUCT_CONTEXT('',{app},'mechanical')"));
    let pdc = w.add(format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')"
    ));
    let p_str = step_str(product_name);
    let product = w.add(format!("PRODUCT({p_str},{p_str},'',({pc}))"));
    w.add(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,({product}))"));
    let pdf = w.add(format!("PRODUCT_DEFINITION_FORMATION('','',{product})"));
    let pd = w.add(format!("PRODUCT_DEFINITION('design','',{pdf},{pdc})"));
    let pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',{pd})"));

    let len = add_units(&mut w, unit);
    let angle = w.add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
    let solid_angle = w.add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
    let tol_str = step_real(tol).unwrap_or_else(|_| "0.001".to_string());
    let uncertainty = w.add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({tol_str}),{len},'distance_accuracy_value','confusion accuracy')"
    ));
    let ctx = w.add(format!(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({uncertainty})) \
         GLOBAL_UNIT_ASSIGNED_CONTEXT(({len},{angle},{solid_angle})) \
         REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))"
    ));

    let mut g = Geometry::new(&mut w);
    let origin = g.point(&mut w, &[0.0, 0.0, 0.0]).unwrap();
    let dir_z = g.direction(&mut w, [0.0, 0.0, 1.0]).unwrap();
    let dir_x = g.direction(&mut w, [1.0, 0.0, 0.0]).unwrap();
    let axis = w.add(format!("AXIS2_PLACEMENT_3D('',{origin},{dir_z},{dir_x})"));

    let mut shells = Shells::default();
    let mut curves: Vec<String> = Vec::new();

    for obj in objects {
        let attr_name = obj.attributes().name.as_deref().unwrap_or("");
        let display_name = if attr_name.is_empty() {
            obj.id()
        } else {
            attr_name
        };
        let res: Result<(), String> = match obj {
            ModelObject::Curve(c) => match g.nurbs_curve(&mut w, &c.data, attr_name) {
                Ok(cid) => {
                    curves.push(cid);
                    Ok(())
                }
                Err(e) => Err(e),
            },
            ModelObject::Surface(s) => write_faces(
                &mut g,
                &mut w,
                std::slice::from_ref(s),
                display_name,
                tol,
                &mut shells,
                &mut warnings,
            ),
            ModelObject::PolySurface(p) => write_faces(
                &mut g,
                &mut w,
                &p.surfaces,
                display_name,
                tol,
                &mut shells,
                &mut warnings,
            ),
        };
        if let Err(err) = res {
            warnings.push(format!(
                "STEP: {} {} could not be written: {err}",
                obj.kind(),
                display_name
            ));
        }
    }

    let mut reps: Vec<String> = Vec::new();
    if !shells.solids.is_empty() {
        let mut items = shells.solids;
        items.push(axis.clone());
        reps.push(w.add(format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('',{},{ctx})",
            step_list(&items)
        )));
    }
    if !shells.surface_models.is_empty() {
        let mut items = shells.surface_models;
        items.push(axis.clone());
        reps.push(w.add(format!(
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',{},{ctx})",
            step_list(&items)
        )));
    }
    if !curves.is_empty() {
        let set = w.add(format!("GEOMETRIC_CURVE_SET('',{})", step_list(&curves)));
        reps.push(w.add(format!(
            "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION('',({set},{axis}),{ctx})"
        )));
    }

    if reps.len() == 1 {
        w.add(format!("SHAPE_DEFINITION_REPRESENTATION({pds},{})", reps[0]));
    } else {
        let main = w.add(format!("SHAPE_REPRESENTATION('',({axis}),{ctx})"));
        w.add(format!("SHAPE_DEFINITION_REPRESENTATION({pds},{main})"));
        for r in &reps {
            w.add(format!("SHAPE_REPRESENTATION_RELATIONSHIP('','',{r},{main})"));
        }
    }

    let stamp = iso8601_utc_now();
    let header = format!(
        "FILE_DESCRIPTION(('CEROS model'),'2;1');\n\
         FILE_NAME({},'{stamp}',(''),(''),'CEROS','CEROS','');\n\
         FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\n",
        step_str(product_name)
    );
    (w.finish(&header), warnings)
}
