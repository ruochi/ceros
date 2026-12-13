//! ISO 10303-21 STEP AP214 (`automotive_design`) exact NURBS B-Rep & wireframe exporter.
//!
//! Exports [`ModelObject`] curves, trimmed/untrimmed surfaces, open polysurfaces, closed manifold
//! solids (`MANIFOLD_SOLID_BREP`), and hollow solids with internal cavities (`BREP_WITH_VOIDS`),
//! preserving exact rational/polynomial B-spline control grids and 2D parameter-space `PCURVE`s.

use std::collections::{HashMap, HashSet};
use std::fmt;
use std::str::FromStr;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{SystemTime, UNIX_EPOCH};

use ceros_core::basis::{basis_funs, find_span};
use ceros_core::curve::{curve_derivs, curve_point, CurveData};
use ceros_core::interp::{averaged_knots, interpolate_points, solve_linear_system};
use ceros_core::vec::{add, dot, from_homogeneous, length, normalize, scale, sub, to_homogeneous, Vec3};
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
#[cfg(target_arch = "wasm32")]
fn iso8601_utc_now() -> String {
    "2026-01-01T00:00:00".to_string()
}

/// Format current UTC wall clock as `'YYYY-MM-DDTHH:MM:SS'` using pure `std` civil-from-days math.
#[cfg(not(target_arch = "wasm32"))]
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

/// Piegl & Tiller A9.2 — clamped cubic B-spline global interpolation through `q_pts` at `u_params`
/// (`0 = u_0 < ... < u_{k-1} = 1`) with prescribed end derivative vectors `d0` and `d1`.
fn interpolate_cubic_with_end_derivs(
    q_pts: &[Vec3],
    u_params: &[f64],
    d0: Vec3,
    d1: Vec3,
) -> Option<CurveData> {
    let k = q_pts.len();
    if k < 3 {
        return None;
    }
    // `k + 2` control points, knot vector `[0,0,0,0, u_1, ..., u_{k-2}, 1,1,1,1]` of length `k + 6`.
    let n_ctrl = k + 2;
    let mut knots = Vec::with_capacity(n_ctrl + 4);
    knots.extend_from_slice(&[0.0, 0.0, 0.0, 0.0]);
    knots.extend_from_slice(&u_params[1..(k - 1)]);
    knots.extend_from_slice(&[1.0, 1.0, 1.0, 1.0]);

    let p0 = q_pts[0];
    let p1 = add(p0, scale(d0, knots[4] / 3.0));
    let pk1 = q_pts[k - 1];
    let pk = sub(pk1, scale(d1, (1.0 - knots[k + 1]) / 3.0));

    let m = k - 2;
    if m == 0 {
        return Some(CurveData {
            degree: 3,
            knots,
            cv: vec![
                to_homogeneous(p0, 1.0),
                to_homogeneous(p1, 1.0),
                to_homogeneous(pk, 1.0),
                to_homogeneous(pk1, 1.0),
            ],
        });
    }

    let mut mat = vec![vec![0.0; m]; m];
    let mut rhs = vec![vec![0.0; 3]; m];
    for row in 0..m {
        let u = u_params[row + 1];
        let span = find_span(n_ctrl - 1, 3, u, &knots);
        let bf = basis_funs(span, u, 3, &knots);
        let mut r = [q_pts[row + 1][0], q_pts[row + 1][1], q_pts[row + 1][2]];
        for local in 0..=3 {
            let ctrl_idx = span - 3 + local;
            let w = bf[local];
            if ctrl_idx == 0 {
                for c in 0..3 {
                    r[c] -= w * p0[c];
                }
            } else if ctrl_idx == 1 {
                for c in 0..3 {
                    r[c] -= w * p1[c];
                }
            } else if ctrl_idx == k {
                for c in 0..3 {
                    r[c] -= w * pk[c];
                }
            } else if ctrl_idx == k + 1 {
                for c in 0..3 {
                    r[c] -= w * pk1[c];
                }
            } else {
                mat[row][ctrl_idx - 2] = w;
            }
        }
        rhs[row] = vec![r[0], r[1], r[2]];
    }

    let solved = solve_linear_system(&mat, &rhs).ok()?;
    let mut cv = Vec::with_capacity(n_ctrl);
    cv.push(to_homogeneous(p0, 1.0));
    cv.push(to_homogeneous(p1, 1.0));
    for s in solved {
        cv.push(to_homogeneous([s[0], s[1], s[2]], 1.0));
    }
    cv.push(to_homogeneous(pk, 1.0));
    cv.push(to_homogeneous(pk1, 1.0));

    Some(CurveData {
        degree: 3,
        knots,
        cv,
    })
}

/// Ramer–Douglas–Peucker simplification of `pts` within perpendicular tolerance `eps`,
/// always preserving exact first and last points.
fn rdp_simplify_indices(pts: &[Vec3], eps: f64) -> Vec<usize> {
    let n = pts.len();
    if n <= 2 {
        return (0..n).collect();
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let eps2 = eps * eps;
    let mut stack = vec![(0usize, n - 1)];

    while let Some((a_idx, b_idx)) = stack.pop() {
        if b_idx <= a_idx + 1 {
            continue;
        }
        let a = pts[a_idx];
        let b = pts[b_idx];
        let ab = sub(b, a);
        let ab2 = dot(ab, ab);
        let mut max_d2 = -1.0_f64;
        let mut split = a_idx;
        for (i, &p) in pts.iter().enumerate().take(b_idx).skip(a_idx + 1) {
            let t = if ab2 > 1e-30 {
                (dot(sub(p, a), ab) / ab2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let foot = add(a, scale(ab, t));
            let d = sub(p, foot);
            let d2 = dot(d, d);
            if d2 > max_d2 {
                max_d2 = d2;
                split = i;
            }
        }
        if max_d2 > eps2 && split > a_idx && split < b_idx {
            keep[split] = true;
            stack.push((a_idx, split));
            stack.push((split, b_idx));
        }
    }

    keep.into_iter()
        .enumerate()
        .filter_map(|(i, k)| if k { Some(i) } else { None })
        .collect()
}

/// Compress a dense non-rational degree-1 [`OnCurve`] (`dim == 2` or `3`) into either:
/// 1. A 2-point degree-1 line segment when all intermediate vertices lie within `collinear_tol`,
/// 2. A clamped degree-3 B-spline (`k` in `8, 16, 32, 64` with `k + 4 < cv.len()`) within `cubic_tol`
///    at every original vertex and segment midpoint, preserving bit-exact start/end CVs, or
/// 3. A Ramer–Douglas–Peucker decimated degree-1 polyline within `collinear_tol` when creases prevent
///    single-span $C^2$ cubic fitting.
fn compress_on_curve(c: &OnCurve, collinear_tol: f64, cubic_tol: f64) -> OnCurve {
    if c.rational || c.degree != 1 || c.cv.len() <= 2 || (c.dim != 2 && c.dim != 3) {
        return c.clone();
    }
    let n = c.cv.len();
    let t0 = *c.knots.first().unwrap_or(&0.0);
    let t1 = *c.knots.last().unwrap_or(&1.0);
    if !(t1 > t0 + 1e-14) {
        return c.clone();
    }

    let pts3: Vec<Vec3> = if c.dim == 2 {
        c.cv.iter().map(|v| [v[0], v[1], 0.0]).collect()
    } else {
        c.cv.iter().map(|v| [v[0], v[1], v[2]]).collect()
    };

    // 1. Collinear segment compression -> 2-point degree-1 B-spline.
    let a = pts3[0];
    let b = pts3[n - 1];
    let ab = sub(b, a);
    let ab2 = dot(ab, ab);
    if ab2 > collinear_tol * collinear_tol {
        let ab_len = ab2.sqrt();
        let mut prev_proj = 0.0_f64;
        let mut all_collinear = true;
        for &p in &pts3[1..(n - 1)] {
            let ap = sub(p, a);
            let proj = dot(ap, ab) / ab_len;
            if proj + collinear_tol < prev_proj
                || proj < -collinear_tol
                || proj > ab_len + collinear_tol
            {
                all_collinear = false;
                break;
            }
            prev_proj = prev_proj.max(proj);
            let t_seg = (proj / ab_len).clamp(0.0, 1.0);
            let foot = add(a, scale(ab, t_seg));
            if length(sub(p, foot)) > collinear_tol {
                all_collinear = false;
                break;
            }
        }
        if all_collinear {
            return OnCurve {
                dim: c.dim,
                rational: false,
                degree: 1,
                knots: vec![t0, t0, t1, t1],
                cv: vec![c.cv[0].clone(), c.cv[n - 1].clone()],
            };
        }
    }

    let mut acc = Vec::with_capacity(n);
    acc.push(0.0);
    for i in 1..n {
        acc.push(acc[i - 1] + length(sub(pts3[i], pts3[i - 1])));
    }
    let total_len = acc[n - 1];
    if !(total_len > 1e-12) {
        return c.clone();
    }

    // 2. Adaptive clamped cubic B-spline fit (`k = 8, 16, 32, 64` while `k + 4 < n`).
    if n >= 6 {
        let sample_at_arc = |s: f64| -> Vec3 {
            if s <= 0.0 {
                return pts3[0];
            }
            if s >= total_len {
                return pts3[n - 1];
            }
            let hi = acc.partition_point(|&x| x < s).clamp(1, n - 1);
            let lo = hi - 1;
            let seg = acc[hi] - acc[lo];
            let f = if seg > 1e-18 {
                ((s - acc[lo]) / seg).clamp(0.0, 1.0)
            } else {
                0.0
            };
            add(pts3[lo], scale(sub(pts3[hi], pts3[lo]), f))
        };

        let is_closed_loop = length(sub(pts3[0], pts3[n - 1])) <= cubic_tol * 0.5 && n >= 8;

        // Estimate end derivative vectors `d0` (at u = 0) and `d1` (at u = 1) using actual
        // polyline vertices separated by at least `h_tan` (avoiding both micro-duplicates and chord sagitta).
        let h_tan = (total_len * 0.01).max(1e-9);
        let i_fwd1 = (1..n)
            .find(|&i| acc[i] >= h_tan)
            .unwrap_or(1)
            .min(n - 1);
        let i_fwd2 = ((i_fwd1 + 1)..n)
            .find(|&i| acc[i] >= acc[i_fwd1] + h_tan)
            .unwrap_or((i_fwd1 + 1).min(n - 1));
        let i_bwd1 = (0..(n - 1))
            .rev()
            .find(|&i| total_len - acc[i] >= h_tan)
            .unwrap_or(n - 2);
        let i_bwd2 = (0..i_bwd1)
            .rev()
            .find(|&i| acc[i_bwd1] - acc[i] >= h_tan)
            .unwrap_or(0);

        let three_pt_tan_at_0 = |p0: Vec3, p1: Vec3, s1: f64, p2: Vec3, s2: f64| -> Vec3 {
            if s1 > 1e-12 && s2 > s1 + 1e-12 {
                let w1 = s2 / (s1 * (s2 - s1));
                let w2 = -s1 / (s2 * (s2 - s1));
                let raw = add(scale(sub(p1, p0), w1), scale(sub(p2, p0), w2));
                let d = normalize(raw);
                if length(d) > 0.5 {
                    return scale(d, total_len);
                }
            }
            scale(normalize(sub(p1, p0)), total_len)
        };

        let (end_tan_start, end_tan_end) = if is_closed_loop {
            let s_f = acc[i_fwd1].max(1e-12);
            let s_b = (total_len - acc[i_bwd1]).max(1e-12);
            // Weighted centered difference across the closed seam `pts3[0] == pts3[n - 1]`.
            let raw = add(
                scale(sub(pts3[i_fwd1], pts3[0]), s_b / (s_f * (s_f + s_b))),
                scale(sub(pts3[n - 1], pts3[i_bwd1]), s_f / (s_b * (s_f + s_b))),
            );
            let dir = normalize(raw);
            let v = if length(dir) > 0.5 {
                scale(dir, total_len)
            } else {
                scale(normalize(sub(pts3[i_fwd1], pts3[i_bwd1])), total_len)
            };
            (v, v)
        } else {
            let v_start = three_pt_tan_at_0(
                pts3[0],
                pts3[i_fwd1],
                acc[i_fwd1],
                pts3[i_fwd2],
                acc[i_fwd2],
            );
            let neg_end = three_pt_tan_at_0(
                pts3[n - 1],
                pts3[i_bwd1],
                total_len - acc[i_bwd1],
                pts3[i_bwd2],
                total_len - acc[i_bwd2],
            );
            (v_start, scale(neg_end, -1.0))
        };

        for k in [5usize, 8, 12, 16, 24, 32, 48, 64] {
            if k + 4 >= n {
                break;
            }
            if is_closed_loop && k < 8 {
                continue;
            }

            // Pick `k` strictly increasing vertex indices closest to uniform arc-length stations
            // so all interpolation nodes lie on exact surface points (never inset on chord midpoints!).
            let denom = (k - 1) as f64;
            let mut chosen_idx = Vec::with_capacity(k);
            chosen_idx.push(0usize);
            for j in 1..(k - 1) {
                let target_s = total_len * ((j as f64) / denom);
                let hi = acc.partition_point(|&x| x < target_s).clamp(1, n - 2);
                let lo = hi - 1;
                let mut pick = if (acc[hi] - target_s) < (target_s - acc[lo]) {
                    hi
                } else {
                    lo
                };
                let min_allowed = *chosen_idx.last().unwrap() + 1;
                let max_allowed = n - 1 - (k - 1 - j);
                if min_allowed > max_allowed {
                    break;
                }
                pick = pick.clamp(min_allowed, max_allowed);
                chosen_idx.push(pick);
            }
            chosen_idx.push(n - 1);
            if chosen_idx.len() != k {
                continue;
            }
            if chosen_idx
                .windows(2)
                .any(|w| acc[w[1]] - acc[w[0]] <= 1e-12 * total_len)
            {
                continue;
            }

            let sample_pts: Vec<Vec3> = chosen_idx.iter().map(|&idx| pts3[idx]).collect();
            let mut u_params: Vec<f64> =
                chosen_idx.iter().map(|&idx| acc[idx] / total_len).collect();
            u_params[0] = 0.0;
            u_params[k - 1] = 1.0;

            let cand_opt: Option<CurveData> = if let Some(clamped_end) =
                interpolate_cubic_with_end_derivs(&sample_pts, &u_params, end_tan_start, end_tan_end)
            {
                if clamped_end.cv.len() + 4 < n {
                    Some(clamped_end)
                } else {
                    None
                }
            } else {
                let unit_knots = averaged_knots(&u_params, 3);
                if let Ok(mut cv_pts) = interpolate_points(&sample_pts, 3, &u_params, &unit_knots) {
                    cv_pts[0] = pts3[0];
                    cv_pts[k - 1] = pts3[n - 1];
                    Some(CurveData {
                        degree: 3,
                        knots: unit_knots,
                        cv: cv_pts.iter().map(|&p| to_homogeneous(p, 1.0)).collect(),
                    })
                } else {
                    None
                }
            };

            let Some(cand) = cand_opt else {
                continue;
            };

            let within_tol = |q: Vec3, u_init: f64| -> bool {
                let mut u = u_init.clamp(0.0, 1.0);
                if length(sub(q, curve_point(&cand, u))) <= cubic_tol {
                    return true;
                }
                for _ in 0..4 {
                    let d = curve_derivs(&cand, u, 2);
                    let diff = sub(d[0], q);
                    if length(diff) <= cubic_tol {
                        return true;
                    }
                    let num = dot(diff, d[1]);
                    let den = dot(d[1], d[1]) + dot(diff, d[2]);
                    if den <= 1e-24 {
                        break;
                    }
                    let next_u = u - num / den;
                    u = if is_closed_loop {
                        next_u.rem_euclid(1.0)
                    } else {
                        next_u.clamp(0.0, 1.0)
                    };
                }
                length(sub(q, curve_point(&cand, u))) <= cubic_tol
            };

            let mut ok = true;
            for i in 0..n {
                if !within_tol(pts3[i], acc[i] / total_len) {
                    ok = false;
                    break;
                }
            }
            if ok {
                // Guard against spline oscillation between sample points (allowing up to input chord sagitta).
                let mid_guard = cubic_tol * 2.5;
                for j in 0..(k - 1) {
                    let u_mid = (j as f64 + 0.5) / denom;
                    let c_pt = curve_point(&cand, u_mid);
                    let poly_pt = sample_at_arc(total_len * u_mid);
                    if length(sub(c_pt, poly_pt)) > mid_guard {
                        ok = false;
                        break;
                    }
                }
            }

            if ok {
                let span_t = t1 - t0;
                let mapped_knots: Vec<f64> =
                    cand.knots.into_iter().map(|u| t0 + span_t * u).collect();
                let mut out_cv: Vec<Vec<f64>> = if c.dim == 2 {
                    cand.cv
                        .into_iter()
                        .map(|h| {
                            let p = from_homogeneous(h);
                            vec![p[0], p[1]]
                        })
                        .collect()
                } else {
                    cand.cv
                        .into_iter()
                        .map(|h| {
                            let p = from_homogeneous(h);
                            vec![p[0], p[1], p[2]]
                        })
                        .collect()
                };
                out_cv[0] = c.cv[0].clone();
                let last_out = out_cv.len() - 1;
                out_cv[last_out] = c.cv[n - 1].clone();
                return OnCurve {
                    dim: c.dim,
                    rational: false,
                    degree: 3,
                    knots: mapped_knots,
                    cv: out_cv,
                };
            }
        }
    }

    // 3. Fallback: Ramer–Douglas–Peucker polyline decimation within `cubic_tol * 0.5`
    //    (collapses straight+curved mixed runs that cannot be fit by a single C2 spline).
    let rdp_eps = collinear_tol.max(cubic_tol * 0.5);
    let kept = rdp_simplify_indices(&pts3, rdp_eps);
    if kept.len() >= 2 && kept.len() + 2 < n {
        let span_t = t1 - t0;
        let mut knots = Vec::with_capacity(kept.len() + 2);
        knots.push(t0);
        for (idx_pos, &orig_i) in kept.iter().enumerate() {
            let tk = if idx_pos == 0 {
                t0
            } else if idx_pos + 1 == kept.len() {
                t1
            } else {
                t0 + span_t * (acc[orig_i] / total_len)
            };
            knots.push(tk);
        }
        knots.push(t1);
        let cv: Vec<Vec<f64>> = kept.into_iter().map(|i| c.cv[i].clone()).collect();
        return OnCurve {
            dim: c.dim,
            rational: false,
            degree: 1,
            knots,
            cv,
        };
    }

    c.clone()
}

struct Geometry {
    points: HashMap<String, String>,
    ctx2d: String,
    tol: f64,
}

impl Geometry {
    fn new(w: &mut Part21, tol: f64) -> Self {
        let ctx2d = w.add(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE',''))",
        );
        Self {
            points: HashMap::new(),
            ctx2d,
            tol,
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
        let compact = if c.dim == 3 {
            compress_on_curve(c, self.tol * 0.25, self.tol * 0.5)
        } else {
            compress_on_curve(c, 1e-7, 1e-4)
        };
        self.emit_on_curve_raw(w, &compact)
    }

    fn emit_on_curve_raw(&mut self, w: &mut Part21, c: &OnCurve) -> Result<String, String> {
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
        on_srf: &OnSurface,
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
        let du = (on_srf.knots_u.last().copied().unwrap_or(1.0)
            - on_srf.knots_u.first().copied().unwrap_or(0.0))
        .abs();
        let dv = (on_srf.knots_v.last().copied().unwrap_or(1.0)
            - on_srf.knots_v.first().copied().unwrap_or(0.0))
        .abs();
        let domain_span = du.hypot(dv).max(1e-6);
        let compact = compress_on_curve(
            curve_ref,
            1e-7 * domain_span,
            1e-4 * domain_span.max(1.0),
        );
        let c2_id = self.emit_on_curve_raw(w, &compact)?;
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
            let face_idx = brep.loops[t.loop_idx].face;
            let srf_id = &surface_ids[face_idx];
            let on_srf = &brep.surfaces[brep.faces[face_idx].surface];
            pcurves.push(g.pcurve(w, srf_id, on_srf, &brep.c2[t.c2], t.rev3d)?);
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

    let mut g = Geometry::new(&mut w, tol);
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
