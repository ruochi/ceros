//! SolidWorks-grade mechanical engineering features built on top of Ceros's rational NURBS & Trimmed B-Rep kernel:
//! - Face-anchored workplanes (`face_workplane`) aligned with canonical outward normals & envelope centroids
//! - 2D mechanical sketch profiles (`rounded_rect_curve`, `slot_curve_2d`, `slot_curve_3d`, `regular_polygon_curve`)
//! - ISO 273 / ISO 4762 / ISO 10642 / ISO 261 / ISO 4032 Metric Fastener & Hole Wizard (`cut_holes`)
//! - Mechanical adjustment slots (`cut_slot`)
//! - Face-anchored pockets & bosses (`cut_pocket`, `add_boss`)
//! - Structural gusset ribs (`add_rib`)

use std::f64::consts::PI;

use ceros_core::arc::make_arc;
use ceros_core::construct::{
    cone_surfaces_between_points, cylinder_surfaces, extrude_straight, line_curve, polyline_curve,
    rectangle_curve, revolve, thread_surfaces, Plane,
};
use ceros_core::curve::{curve_domain, curve_point, CurveData};
use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::knot_ops::split_surface_at_creases;
use ceros_core::offset::join_curves;
use ceros_core::tessellate::curve_params;
use ceros_core::mesh_types::TessellateOptions;
use ceros_core::vec::{
    add, cross, distance, dot, from_homogeneous, is_finite_vec3, length, normalize, perpendicular,
    scale, sub, to_homogeneous, Vec2, Vec3,
};
use serde::{Deserialize, Serialize};

use crate::brep::{
    boolean_faces, cap_planar_holes_faces, face_boundary_3d, face_sample, is_closed_solid,
    orient_outward, outward_signs, point_in_solid, require_closed, solid_mesh, BooleanOp,
};
use crate::objects::NurbsSurface;
use crate::shell::{pick_brep_faces, FaceSelector};

// ============================================================================
// 0. Manufacturing Process Profile & Fit Allowance System
// ============================================================================

/// Manufacturing process family controlling dimensional fit compensation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum ProcessKind {
    /// Machined / exact nominal CAD geometry (`0.0 mm` default offset).
    #[default]
    Cnc,
    /// Fused Deposition Modeling filament 3D printing (`nozzle_mm`, `layer_height_mm`).
    Fdm,
    /// Stereolithography / MSLA resin 3D printing (half FDM fit allowances).
    Sla,
}

impl ProcessKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cnc => "cnc",
            Self::Fdm => "fdm",
            Self::Sla => "sla",
        }
    }

    pub fn parse(raw: &str) -> NurbsResult<Self> {
        match raw.trim().to_ascii_lowercase().replace(['-', '_'], "").as_str() {
            "cnc" | "exact" | "machined" | "nominal" => Ok(Self::Cnc),
            "fdm" | "fff" | "filament" | "3dprint" => Ok(Self::Fdm),
            "sla" | "msla" | "dlp" | "resin" => Ok(Self::Sla),
            other => fail_hint(
                "BAD_PROCESS",
                format!("Unknown manufacturing process '{other}'."),
                "Supported processes: 'fdm', 'sla', 'cnc'.",
            ),
        }
    }
}

/// Engineering mating fit class for holes, pockets, slots, and bosses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FitClass {
    /// Zero allowance (`0.0 mm`).
    Exact,
    /// Interference / snug friction press fit (`+0.10 mm` FDM, `+0.05 mm` SLA, `-0.02 mm` CNC).
    Press,
    /// Standard sliding assembly clearance (`+0.20 mm` FDM, `+0.10 mm` SLA, `+0.05 mm` CNC).
    Clearance,
    /// Free-running / easy drop-in fit (`+0.30 mm` FDM, `+0.15 mm` SLA, `+0.10 mm` CNC).
    Free,
    /// Captive print-in-place mechanism / hinge gap (`+0.35 mm` FDM, `+0.175 mm` SLA, `+0.12 mm` CNC).
    PrintInPlace,
}

impl FitClass {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Exact => "exact",
            Self::Press => "press",
            Self::Clearance => "clearance",
            Self::Free => "free",
            Self::PrintInPlace => "print_in_place",
        }
    }

    pub fn parse(raw: &str) -> NurbsResult<Self> {
        match raw.trim().to_ascii_lowercase().replace(['-', '_'], "").as_str() {
            "exact" | "nominal" | "none" | "zero" => Ok(Self::Exact),
            "press" | "pressfit" | "interference" | "snug" | "tight" => Ok(Self::Press),
            "clearance" | "slip" | "close" | "medium" | "standard" => Ok(Self::Clearance),
            "free" | "loose" | "running" | "wide" => Ok(Self::Free),
            "printinplace" | "pip" | "captive" | "hinge" => Ok(Self::PrintInPlace),
            other => fail_hint(
                "BAD_FIT_CLASS",
                format!("Unknown fit class '{other}'."),
                "Supported fit classes: 'exact', 'press', 'clearance', 'free', 'print_in_place'.",
            ),
        }
    }
}

/// Active document manufacturing profile (`rs.PrintProfile`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PrintProfile {
    pub process: ProcessKind,
    pub nozzle_mm: f64,
    pub layer_height_mm: f64,
}

impl Default for PrintProfile {
    fn default() -> Self {
        Self {
            process: ProcessKind::Cnc,
            nozzle_mm: 0.4,
            layer_height_mm: 0.2,
        }
    }
}

impl PrintProfile {
    /// Gentle nozzle diameter scaling factor for FDM (`1.0` at `0.4 mm` nozzle).
    #[inline]
    pub fn fdm_nozzle_scale(self) -> f64 {
        let n = if self.nozzle_mm.is_finite() && self.nozzle_mm > 0.05 {
            self.nozzle_mm
        } else {
            0.4
        };
        (0.5 + 0.5 * (n / 0.4)).clamp(0.6, 1.75)
    }

    /// Raw diametral/width allowance in mm for an explicit [`FitClass`] under this process.
    pub fn allowance_for_fit(self, fit: FitClass) -> f64 {
        match self.process {
            ProcessKind::Fdm => {
                let s = self.fdm_nozzle_scale();
                match fit {
                    FitClass::Exact => 0.0,
                    FitClass::Press => 0.10 * s,
                    FitClass::Clearance => 0.20 * s,
                    FitClass::Free => 0.30 * s,
                    FitClass::PrintInPlace => 0.35 * s,
                }
            }
            ProcessKind::Sla => match fit {
                FitClass::Exact => 0.0,
                FitClass::Press => 0.05,
                FitClass::Clearance => 0.10,
                FitClass::Free => 0.15,
                FitClass::PrintInPlace => 0.175,
            },
            ProcessKind::Cnc => match fit {
                FitClass::Exact => 0.0,
                FitClass::Press => -0.02,
                FitClass::Clearance => 0.05,
                FitClass::Free => 0.10,
                FitClass::PrintInPlace => 0.12,
            },
        }
    }

    /// Diametral/width expansion (`+mm`) for internal bores, pockets, and slots.
    /// When `fit` is `None`:
    /// - `Cnc` -> `0.0`
    /// - `Fdm` / `Sla` -> `Clearance` allowance if `default_clearance_when_printed`, else `0.0`.
    pub fn internal_allowance(
        self,
        fit: Option<FitClass>,
        default_clearance_when_printed: bool,
    ) -> f64 {
        match fit {
            Some(fc) => self.allowance_for_fit(fc),
            None => match self.process {
                ProcessKind::Cnc => 0.0,
                ProcessKind::Fdm | ProcessKind::Sla => {
                    if default_clearance_when_printed {
                        self.allowance_for_fit(FitClass::Clearance)
                    } else {
                        0.0
                    }
                }
            },
        }
    }

    /// Signed diametral/width delta (`-allowance`) applied to external bosses when `fit` is specified.
    pub fn boss_delta(self, fit: Option<FitClass>) -> f64 {
        match fit {
            Some(fc) => -self.allowance_for_fit(fc),
            None => 0.0,
        }
    }
}

// ============================================================================
// 1. ISO Metric Fastener Standards Table (M1.6 .. M20)
// ============================================================================

/// Standard ISO metric fastener dimensions (in millimeters):
/// - ISO 273 medium clearance hole
/// - ISO 261 coarse thread pitch & tap pilot drill
/// - ISO 4762 / DIN 912 socket-head cap screw counterbore
/// - ISO 10642 90° flat-head countersink
/// - ISO 4032 hex nut across-flats width & pocket depth
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsoFastenerSpec {
    pub name: &'static str,
    pub nominal: f64,
    pub pitch: f64,
    pub clearance: f64,
    pub tap_drill: f64,
    pub cbore_diam: f64,
    pub cbore_depth: f64,
    pub csink_diam: f64,
    pub hex_flats: f64,
    pub hex_depth: f64,
}

const ISO_FASTENERS: &[IsoFastenerSpec] = &[
    IsoFastenerSpec { name: "M1.6", nominal: 1.6, pitch: 0.35, clearance: 1.8,  tap_drill: 1.25,  cbore_diam: 3.3,  cbore_depth: 1.7,  csink_diam: 3.4,  hex_flats: 3.2,  hex_depth: 1.3 },
    IsoFastenerSpec { name: "M2",   nominal: 2.0, pitch: 0.40, clearance: 2.4,  tap_drill: 1.60,  cbore_diam: 4.3,  cbore_depth: 2.2,  csink_diam: 4.4,  hex_flats: 4.0,  hex_depth: 1.6 },
    IsoFastenerSpec { name: "M2.5", nominal: 2.5, pitch: 0.45, clearance: 2.9,  tap_drill: 2.05,  cbore_diam: 5.0,  cbore_depth: 2.7,  csink_diam: 5.5,  hex_flats: 5.0,  hex_depth: 2.0 },
    IsoFastenerSpec { name: "M3",   nominal: 3.0, pitch: 0.50, clearance: 3.4,  tap_drill: 2.50,  cbore_diam: 6.0,  cbore_depth: 3.3,  csink_diam: 6.6,  hex_flats: 5.5,  hex_depth: 2.4 },
    IsoFastenerSpec { name: "M4",   nominal: 4.0, pitch: 0.70, clearance: 4.5,  tap_drill: 3.30,  cbore_diam: 8.0,  cbore_depth: 4.4,  csink_diam: 9.0,  hex_flats: 7.0,  hex_depth: 3.2 },
    IsoFastenerSpec { name: "M5",   nominal: 5.0, pitch: 0.80, clearance: 5.5,  tap_drill: 4.20,  cbore_diam: 9.5,  cbore_depth: 5.4,  csink_diam: 11.0, hex_flats: 8.0,  hex_depth: 4.7 },
    IsoFastenerSpec { name: "M6",   nominal: 6.0, pitch: 1.00, clearance: 6.6,  tap_drill: 5.00,  cbore_diam: 11.0, cbore_depth: 6.4,  csink_diam: 13.2, hex_flats: 10.0, hex_depth: 5.2 },
    IsoFastenerSpec { name: "M8",   nominal: 8.0, pitch: 1.25, clearance: 9.0,  tap_drill: 6.80,  cbore_diam: 14.5, cbore_depth: 8.4,  csink_diam: 17.6, hex_flats: 13.0, hex_depth: 6.8 },
    IsoFastenerSpec { name: "M10",  nominal: 10.0, pitch: 1.50, clearance: 11.0, tap_drill: 8.50, cbore_diam: 17.5, cbore_depth: 10.5, csink_diam: 22.0, hex_flats: 16.0, hex_depth: 8.4 },
    IsoFastenerSpec { name: "M12",  nominal: 12.0, pitch: 1.75, clearance: 13.5, tap_drill: 10.20, cbore_diam: 20.0, cbore_depth: 12.5, csink_diam: 26.4, hex_flats: 18.0, hex_depth: 10.8 },
    IsoFastenerSpec { name: "M14",  nominal: 14.0, pitch: 2.00, clearance: 15.5, tap_drill: 12.00, cbore_diam: 23.0, cbore_depth: 14.5, csink_diam: 30.0, hex_flats: 21.0, hex_depth: 12.8 },
    IsoFastenerSpec { name: "M16",  nominal: 16.0, pitch: 2.00, clearance: 17.5, tap_drill: 14.00, cbore_diam: 26.0, cbore_depth: 16.5, csink_diam: 34.0, hex_flats: 24.0, hex_depth: 14.8 },
    IsoFastenerSpec { name: "M20",  nominal: 20.0, pitch: 2.50, clearance: 22.0, tap_drill: 17.50, cbore_diam: 33.0, cbore_depth: 20.5, csink_diam: 42.0, hex_flats: 30.0, hex_depth: 18.0 },
];

/// Look up an ISO metric fastener spec such as `"M3"`, `"M4"`, `"m5"`, or fine-pitch `"M6x0.75"`.
pub fn iso_fastener_spec(raw: &str) -> NurbsResult<IsoFastenerSpec> {
    let trimmed = raw.trim().to_ascii_uppercase();
    let (base, custom_pitch) = match trimmed.split_once('X') {
        Some((b, p_str)) => {
            let p: f64 = p_str.trim().parse().map_err(|_| {
                ceros_core::NurbsError::with_hint(
                    "BAD_FASTENER_SPEC",
                    format!("Invalid thread pitch in fastener spec '{raw}'."),
                    "Use ISO specs like 'M3', 'M4', 'M5', 'M6', 'M8', or 'M6x0.75'.",
                )
            })?;
            if !(p > 0.0 && p.is_finite()) {
                return fail("BAD_FASTENER_SPEC", format!("Pitch must be > 0 in '{raw}'."));
            }
            (b.trim(), Some(p))
        }
        None => (trimmed.as_str(), None),
    };

    if let Some(mut found) = ISO_FASTENERS.iter().copied().find(|s| s.name == base) {
        if let Some(p) = custom_pitch {
            found.pitch = p;
            found.tap_drill = (found.nominal - p).max(found.nominal * 0.5);
        }
        return Ok(found);
    }

    fail_hint(
        "BAD_FASTENER_SPEC",
        format!("Unknown ISO metric fastener spec '{raw}'."),
        "Supported specs: M1.6, M2, M2.5, M3, M4, M5, M6, M8, M10, M12, M14, M16, M20 (or pass a numeric diameter in mm).",
    )
}

/// Voron / CNC-Kitchen standard stepped brass heat-set insert pocket geometry (in millimeters).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatSetSpec {
    pub name: &'static str,
    pub nominal: f64,
    /// Entry pilot alignment step diameter (`Ø4.2 mm` for M3).
    pub pilot_diam: f64,
    /// Entry pilot alignment step depth (`1.2 mm` for M3).
    pub pilot_depth: f64,
    /// Main knurled melt-engagement bore diameter (`Ø4.0 mm` for M3).
    pub bore_diam: f64,
    /// Main melt-engagement bore depth below pilot (`4.5 mm` for M3).
    pub bore_depth: f64,
    /// Coaxial bottom screw thread-overflow relief diameter (`Ø3.2 mm` for M3).
    pub relief_diam: f64,
    /// 45° top entry lead-in chamfer width (`0.5 mm` for M3).
    pub chamfer: f64,
}

const HEAT_SET_INSERTS: &[HeatSetSpec] = &[
    HeatSetSpec { name: "M2",   nominal: 2.0, pilot_diam: 3.4,  pilot_depth: 0.8, bore_diam: 3.2, bore_depth: 3.2,  relief_diam: 2.2, chamfer: 0.35 },
    HeatSetSpec { name: "M2.5", nominal: 2.5, pilot_diam: 3.8,  pilot_depth: 1.0, bore_diam: 3.5, bore_depth: 3.8,  relief_diam: 2.7, chamfer: 0.40 },
    HeatSetSpec { name: "M3",   nominal: 3.0, pilot_diam: 4.2,  pilot_depth: 1.2, bore_diam: 4.0, bore_depth: 4.5,  relief_diam: 3.2, chamfer: 0.50 },
    HeatSetSpec { name: "M4",   nominal: 4.0, pilot_diam: 5.8,  pilot_depth: 1.4, bore_diam: 5.6, bore_depth: 6.0,  relief_diam: 4.3, chamfer: 0.55 },
    HeatSetSpec { name: "M5",   nominal: 5.0, pilot_diam: 6.7,  pilot_depth: 1.6, bore_diam: 6.4, bore_depth: 7.0,  relief_diam: 5.3, chamfer: 0.60 },
    HeatSetSpec { name: "M6",   nominal: 6.0, pilot_diam: 8.3,  pilot_depth: 1.8, bore_diam: 8.0, bore_depth: 8.5,  relief_diam: 6.4, chamfer: 0.70 },
    HeatSetSpec { name: "M8",   nominal: 8.0, pilot_diam: 10.0, pilot_depth: 2.0, bore_diam: 9.6, bore_depth: 10.5, relief_diam: 8.4, chamfer: 0.80 },
];

/// Look up a Voron / CNC-Kitchen stepped brass heat-set insert spec (`"M2"`, `"M2.5"`, `"M3"`, `"M4"`, `"M5"`, `"M6"`, `"M8"`).
pub fn heat_set_spec(raw: &str) -> NurbsResult<HeatSetSpec> {
    let trimmed = raw.trim().to_ascii_uppercase();
    let base = trimmed.split_once('X').map_or(trimmed.as_str(), |(b, _)| b.trim());
    if let Some(found) = HEAT_SET_INSERTS.iter().copied().find(|s| s.name == base) {
        return Ok(found);
    }
    fail_hint(
        "BAD_HEAT_SET_SPEC",
        format!("Unsupported heat-set insert size '{raw}'."),
        "Supported brass heat-set insert sizes: M2, M2.5, M3, M4, M5, M6, M8.",
    )
}

// ============================================================================
// 2. Face-Anchored Workplane Resolution
// ============================================================================

/// Local workplane anchored at the outer-envelope center of a selected B-Rep face,
/// with `+z_axis` pointing strictly along the outward normal of the solid.
#[derive(Debug, Clone, Copy)]
pub struct FaceWorkplane {
    pub face_index: usize,
    pub plane: Plane,
    /// Span of the entire solid along `-plane.z_axis` from `plane.origin` plus clearance margin.
    pub max_through_depth: f64,
    /// Span of the entire solid along `-plane.z_axis` without margin.
    pub solid_span: f64,
}

/// Position specification on a face workplane: either 2D local `[u, v]` offset from the face center
/// or a 3D world `[x, y, z]` point projected orthogonally onto the face plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FaceCoord {
    Local2D(Vec2),
    World3D(Vec3),
}

impl FaceCoord {
    #[inline]
    pub fn to_local_2d(self, pl: &Plane) -> Vec2 {
        match self {
            Self::Local2D(uv) => uv,
            Self::World3D(p) => {
                let rel = sub(p, pl.origin);
                [dot(rel, pl.x_axis), dot(rel, pl.y_axis)]
            }
        }
    }

    #[inline]
    pub fn to_world_on_plane(self, pl: &Plane) -> Vec3 {
        let [u, v] = self.to_local_2d(pl);
        pl.point_at(u, v, 0.0)
    }
}

/// Depth specification for subtractive mechanical features (`Hole`, `Slot`, `Pocket`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CutDepth {
    /// Cut completely through the entire solid (`"through"` / `"through_all"` / `None`).
    ThroughAll,
    /// Blind cut of exact `mm` depth measured inward from the selected entry face.
    Blind(f64),
}

impl CutDepth {
    pub fn resolve(self, wp: &FaceWorkplane, what: &str) -> NurbsResult<f64> {
        match self {
            Self::ThroughAll => Ok(wp.max_through_depth),
            Self::Blind(d) => {
                if !(d > 0.0 && d.is_finite()) {
                    return fail("BAD_DEPTH", format!("{what}: blind depth must be > 0, got {d}."));
                }
                Ok(d)
            }
        }
    }
}

/// Compute a canonical, hole-invariant [`FaceWorkplane`] on `faces` for `selector`.
pub fn face_workplane(
    faces: &[NurbsSurface],
    selector: &FaceSelector,
    tol: f64,
) -> NurbsResult<FaceWorkplane> {
    if faces.is_empty() {
        return fail("EMPTY", "face_workplane: object has no faces.");
    }
    let picked = pick_brep_faces(faces, std::slice::from_ref(selector), tol)?;
    let signs = if is_closed_solid(faces, tol) {
        outward_signs(faces, faces)
    } else {
        vec![1.0; faces.len()]
    };
    // When a semantic selector like `"top"` or `"front"` matches multiple stepped levels within the band,
    // anchor the workplane on the outermost face along its outward normal!
    let Some(&fi) = picked.iter().max_by(|&&a, &&b| {
        let (pa, na_raw, _) = face_sample(&faces[a]);
        let (pb, nb_raw, _) = face_sample(&faces[b]);
        let na = normalize(scale(na_raw, signs[a]));
        let nb = normalize(scale(nb_raw, signs[b]));
        let da = dot(pa, na);
        let db = dot(pb, nb);
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    }) else {
        return fail_hint(
            "NO_MATCHING_FACES",
            "face_workplane: face selector matched 0 faces.",
            "Use 'top', 'bottom', 'front', 'back', 'left', 'right', 'F0'..'Fn', an integer face index, or [x, y, z].",
        );
    };
    let (sample_pt, raw_n, _) = face_sample(&faces[fi]);
    let mut out_n = normalize(scale(raw_n, signs[fi]));
    if length(out_n) < 0.5 {
        out_n = [0.0, 0.0, 1.0];
    }

    // Build canonical right-handed `(x_axis, y_axis, out_n)` frame:
    // - Top (+Z): x = +X, y = +Y
    // - Bottom (-Z): x = +X, y = -Y
    // - Vertical / tilted walls: y points upward (+Z projected onto face), x points horizontal right
    let (x_axis, y_axis) = if out_n[2] > 0.92 {
        let x = normalize(sub([1.0, 0.0, 0.0], scale(out_n, out_n[0])));
        let y = cross(out_n, x);
        (x, y)
    } else if out_n[2] < -0.92 {
        let x = normalize(sub([1.0, 0.0, 0.0], scale(out_n, out_n[0])));
        let y = cross(out_n, x);
        (x, y)
    } else {
        let up_proj = sub([0.0, 0.0, 1.0], scale(out_n, out_n[2]));
        let y = if length(up_proj) > 1e-4 {
            normalize(up_proj)
        } else {
            perpendicular(out_n)
        };
        let x = normalize(cross(y, out_n));
        (x, y)
    };

    // Anchor origin at the outer boundary envelope midpoint projected onto the face plane,
    // so drilling off-center or central holes never shifts the face coordinate origin!
    let loops = face_boundary_3d(&faces[fi], tol);
    let origin = if let Some(outer) = loops.first().filter(|l| !l.is_empty()) {
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        for &p in outer {
            let rel = sub(p, sample_pt);
            let u = dot(rel, x_axis);
            let v = dot(rel, y_axis);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
        let cu = 0.5 * (u_min + u_max);
        let cv = 0.5 * (v_min + v_max);
        add(sample_pt, add(scale(x_axis, cu), scale(y_axis, cv)))
    } else {
        sample_pt
    };

    let plane = Plane {
        origin,
        x_axis,
        y_axis,
        z_axis: out_n,
    };

    // Compute solid span along `-out_n` across all faces
    let mut min_proj = 0.0_f64;
    let mut max_proj = 0.0_f64;
    for f in faces {
        for p in f.points() {
            let d = dot(sub(origin, p), out_n);
            min_proj = min_proj.min(d);
            max_proj = max_proj.max(d);
        }
    }
    let solid_span = (max_proj - min_proj.min(0.0)).max(tol * 100.0);
    let margin = (solid_span * 0.08).clamp(1.0, 5.0);

    Ok(FaceWorkplane {
        face_index: fi,
        plane,
        max_through_depth: solid_span + margin,
        solid_span,
    })
}

// ============================================================================
// 3. 2D Mechanical Profile Curve Constructors
// ============================================================================

/// Closed rational NURBS rounded-rectangle curve on `plane` (`0 <= radius <= min(width, height)/2`).
/// When `centered == true`, `plane.origin` is the rectangle center; otherwise it is the min-XY corner.
pub fn rounded_rect_curve(
    plane: &Plane,
    width: f64,
    height: f64,
    radius: f64,
    centered: bool,
) -> NurbsResult<CurveData> {
    if !(width > 0.0 && width.is_finite() && height > 0.0 && height.is_finite()) {
        return fail(
            "BAD_DIMENSIONS",
            format!("rounded_rect_curve: width ({width}) and height ({height}) must be > 0."),
        );
    }
    if !(radius >= 0.0 && radius.is_finite()) {
        return fail(
            "BAD_RADIUS",
            format!("rounded_rect_curve: corner radius must be >= 0, got {radius}."),
        );
    }
    let max_r = 0.5 * width.min(height);
    if radius > max_r + 1e-6 {
        return fail_hint(
            "RADIUS_TOO_LARGE",
            format!(
                "rounded_rect_curve: corner radius {radius} exceeds half of min(width, height) = {max_r}."
            ),
            format!("Use radius <= {max_r:.4}."),
        );
    }
    let r = radius.min(max_r);

    let (x0, y0) = if centered {
        (-0.5 * width, -0.5 * height)
    } else {
        (0.0, 0.0)
    };
    let (x1, y1) = (x0 + width, y0 + height);

    if r <= 1e-9 {
        let mut rect_pl = *plane;
        rect_pl.origin = plane.point_at(x0, y0, 0.0);
        return rectangle_curve(&rect_pl, width, height);
    }

    if (width - 2.0 * r).abs() <= 1e-9 && (height - 2.0 * r).abs() <= 1e-9 {
        let center = plane.point_at(x0 + r, y0 + r, 0.0);
        return Ok(make_arc(
            center,
            plane.x_axis,
            plane.y_axis,
            r,
            r,
            0.0,
            2.0 * PI,
        ));
    }

    let pt = |u: f64, v: f64| plane.point_at(u, v, 0.0);
    let nx = scale(plane.x_axis, -1.0);
    let ny = scale(plane.y_axis, -1.0);
    let mut segs: Vec<CurveData> = Vec::with_capacity(8);

    // Bottom straight edge: (x0 + r, y0) -> (x1 - r, y0)
    if (x1 - x0 - 2.0 * r) > 1e-9 {
        segs.push(line_curve(pt(x0 + r, y0), pt(x1 - r, y0))?);
    }
    // Bottom-right 90° arc centered at (x1 - r, y0 + r): -Y -> +X
    segs.push(make_arc(
        pt(x1 - r, y0 + r),
        ny,
        plane.x_axis,
        r,
        r,
        0.0,
        0.5 * PI,
    ));
    // Right straight edge: (x1, y0 + r) -> (x1, y1 - r)
    if (y1 - y0 - 2.0 * r) > 1e-9 {
        segs.push(line_curve(pt(x1, y0 + r), pt(x1, y1 - r))?);
    }
    // Top-right 90° arc centered at (x1 - r, y1 - r): +X -> +Y
    segs.push(make_arc(
        pt(x1 - r, y1 - r),
        plane.x_axis,
        plane.y_axis,
        r,
        r,
        0.0,
        0.5 * PI,
    ));
    // Top straight edge: (x1 - r, y1) -> (x0 + r, y1)
    if (x1 - x0 - 2.0 * r) > 1e-9 {
        segs.push(line_curve(pt(x1 - r, y1), pt(x0 + r, y1))?);
    }
    // Top-left 90° arc centered at (x0 + r, y1 - r): +Y -> -X
    segs.push(make_arc(
        pt(x0 + r, y1 - r),
        plane.y_axis,
        nx,
        r,
        r,
        0.0,
        0.5 * PI,
    ));
    // Left straight edge: (x0, y1 - r) -> (x0, y0 + r)
    if (y1 - y0 - 2.0 * r) > 1e-9 {
        segs.push(line_curve(pt(x0, y1 - r), pt(x0, y0 + r))?);
    }
    // Bottom-left 90° arc centered at (x0 + r, y0 + r): -X -> -Y
    segs.push(make_arc(pt(x0 + r, y0 + r), nx, ny, r, r, 0.0, 0.5 * PI));

    join_curves(&segs)
}

/// Closed rational NURBS stadium / obround slot curve on `plane` between 2D arc centers `p0` and `p1`
/// with slot diameter `width` (overall slot length = `|p1 - p0| + width`).
pub fn slot_curve_2d(plane: &Plane, p0: Vec2, p1: Vec2, width: f64) -> NurbsResult<CurveData> {
    if !(width > 0.0 && width.is_finite()) {
        return fail("BAD_WIDTH", format!("slot_curve: width must be > 0, got {width}."));
    }
    let r = 0.5 * width;
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let span = (dx * dx + dy * dy).sqrt();
    let c0 = plane.point_at(p0[0], p0[1], 0.0);
    if span <= 1e-9 {
        return Ok(make_arc(
            c0,
            plane.x_axis,
            plane.y_axis,
            r,
            r,
            0.0,
            2.0 * PI,
        ));
    }
    let c1 = plane.point_at(p1[0], p1[1], 0.0);
    let u_axis = normalize(sub(c1, c0));
    let v_axis = normalize(cross(plane.z_axis, u_axis));
    let nv_axis = scale(v_axis, -1.0);
    let nu_axis = scale(u_axis, -1.0);

    let a0 = add(c0, scale(nv_axis, r));
    let b0 = add(c1, scale(nv_axis, r));
    let b1 = add(c1, scale(v_axis, r));
    let a1 = add(c0, scale(v_axis, r));

    let segs = vec![
        line_curve(a0, b0)?,
        make_arc(c1, nv_axis, u_axis, r, r, 0.0, PI),
        line_curve(b1, a1)?,
        make_arc(c0, v_axis, nu_axis, r, r, 0.0, PI),
    ];
    join_curves(&segs)
}

/// Closed rational NURBS stadium / obround slot curve between 3D arc centers `a` and `b` in the plane perpendicular to `normal`.
pub fn slot_curve_3d(a: Vec3, b: Vec3, width: f64, normal: Vec3) -> NurbsResult<CurveData> {
    if !is_finite_vec3(a) || !is_finite_vec3(b) || !is_finite_vec3(normal) {
        return fail("NON_FINITE", "slot_curve_3d: points and normal must be finite.");
    }
    let pl = Plane::from_normal(a, normal)?;
    let rel = sub(b, a);
    let p1 = [dot(rel, pl.x_axis), dot(rel, pl.y_axis)];
    slot_curve_2d(&pl, [0.0, 0.0], p1, width)
}

/// Closed regular `sides`-gon curve on `plane`.
/// - When `across_flats == false`, `size` is the circumradius (center to vertex).
/// - When `across_flats == true`, `size` is the across-flats wrench width `s` (e.g. `7.0 mm` for an M4 hex nut).
pub fn regular_polygon_curve(
    plane: &Plane,
    size: f64,
    sides: usize,
    across_flats: bool,
) -> NurbsResult<CurveData> {
    if sides < 3 || sides > 256 {
        return fail(
            "BAD_SIDES",
            format!("regular_polygon_curve: sides must be in 3..=256, got {sides}."),
        );
    }
    if !(size > 0.0 && size.is_finite()) {
        return fail(
            "BAD_SIZE",
            format!("regular_polygon_curve: size must be > 0, got {size}."),
        );
    }
    let half_angle = PI / (sides as f64);
    let r_circ = if across_flats {
        (0.5 * size) / half_angle.cos()
    } else {
        size
    };
    let mut pts = Vec::with_capacity(sides + 1);
    for i in 0..sides {
        let theta = 2.0 * PI * (i as f64) / (sides as f64);
        let (s, c) = theta.sin_cos();
        pts.push(plane.point_at(r_circ * c, r_circ * s, 0.0));
    }
    pts.push(pts[0]);
    polyline_curve(&pts)
}

// ============================================================================
// 4. Closed Solid Prism Extrusion Helper
// ============================================================================

fn translate_curve_data(c: &CurveData, delta: Vec3) -> CurveData {
    CurveData {
        degree: c.degree,
        knots: c.knots.clone(),
        cv: c
            .cv
            .iter()
            .map(|&h| {
                let p = add(from_homogeneous(h), delta);
                to_homogeneous(p, h[3])
            })
            .collect(),
    }
}

/// Project a closed 3D curve onto `plane` (at local `z = z_offset`) while preserving rational NURBS weights!
fn project_curve_onto_plane(c: &CurveData, plane: &Plane, z_offset: f64) -> CurveData {
    CurveData {
        degree: c.degree,
        knots: c.knots.clone(),
        cv: c
            .cv
            .iter()
            .map(|&h| {
                let p = from_homogeneous(h);
                let rel = sub(p, plane.origin);
                let u = dot(rel, plane.x_axis);
                let v = dot(rel, plane.y_axis);
                to_homogeneous(plane.point_at(u, v, z_offset), h[3])
            })
            .collect(),
    }
}

/// Extrude a closed planar [`CurveData`] along `extrude_vec` into a watertight outward-oriented closed B-Rep solid.
pub fn extrude_closed_curve_solid(
    profile: &CurveData,
    extrude_vec: Vec3,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    let [t0, t1] = curve_domain(profile);
    if distance(curve_point(profile, t0), curve_point(profile, t1)) > tol * 20.0 {
        return fail_hint(
            "NOT_CLOSED",
            "Profile curve for solid extrusion/pocket/boss must be closed.",
            "Close the profile curve first (e.g. rs.CloseCurve or rs.AddRoundedRect / rs.AddSlotCurve / rs.AddCircle).",
        );
    }
    if length(extrude_vec) <= tol {
        return fail("DEGENERATE", "Extrusion distance must be greater than tolerance.");
    }

    let raw_srf = extrude_straight(profile, extrude_vec)?;
    let wall_pieces = split_surface_at_creases(&raw_srf);
    let mut walls = Vec::with_capacity(wall_pieces.len());
    for (i, sd) in wall_pieces.into_iter().enumerate() {
        walls.push(NurbsSurface::new(format!("wall-{i}"), sd)?);
    }
    let (mut capped, did_cap) = cap_planar_holes_faces(&walls, tol);
    if !did_cap || !is_closed_solid(&capped, tol) {
        // Fallback: build explicit planar end caps from curve tessellation if profile had subtle parameterization
        let ts = curve_params(
            profile,
            TessellateOptions {
                tolerance: Some(tol * 0.5),
                max_divisions: None,
            },
        );
        let mut loop0: Vec<Vec3> = ts.into_iter().map(|t| curve_point(profile, t)).collect();
        if loop0.len() >= 2 && distance(loop0[0], *loop0.last().unwrap()) <= tol * 10.0 {
            loop0.pop();
        }
        let loop1: Vec<Vec3> = loop0.iter().map(|&p| add(p, extrude_vec)).collect();
        let (cap0, _) = crate::brep::planar_faces(&[loop0], tol);
        let (cap1, _) = crate::brep::planar_faces(&[loop1], tol);
        capped = walls;
        capped.extend(cap0);
        capped.extend(cap1);
    }
    if !is_closed_solid(&capped, tol) {
        return fail(
            "CAP_FAILED",
            "extrude_closed_curve_solid: failed to form a closed planar-capped solid prism.",
        );
    }
    orient_outward(&mut capped);
    Ok(capped)
}

// ============================================================================
// 5. Mechanical Hole Wizard (`cut_holes`)
// ============================================================================

/// Diameter or ISO metric fastener specification for [`cut_holes`].
#[derive(Debug, Clone, PartialEq)]
pub enum HoleDiameterSpec {
    /// Explicit shaft diameter in mm.
    Diameter(f64),
    /// Standard ISO metric fastener name (`"M3"`, `"M4"`, `"M5"`, `"M6"`, `"M8"`, ...).
    Iso(IsoFastenerSpec),
}

impl HoleDiameterSpec {
    pub fn parse_str(s: &str) -> NurbsResult<Self> {
        let t = s.trim();
        if let Ok(d) = t.parse::<f64>() {
            if !(d > 0.0 && d.is_finite()) {
                return fail("BAD_DIAMETER", format!("Hole diameter must be > 0, got {d}."));
            }
            return Ok(Self::Diameter(d));
        }
        Ok(Self::Iso(iso_fastener_spec(t)?))
    }
}

/// Mechanical hole profile style.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoleKind {
    /// Simple cylindrical through/blind hole (uses ISO 273 clearance diameter for `"M*"` specs).
    Clearance,
    /// ISO 261 pilot drill hole prior to tapping (`nominal - pitch`).
    TapDrill,
    /// ISO 4762 / DIN 912 socket-head cap screw stepped counterbore hole.
    Counterbore,
    /// ISO 10642 90° flat-head countersunk screw hole.
    Countersink,
    /// True helical ISO 60° internal tapped thread cut (`thread_surfaces(..., internal=true)`).
    Threaded,
    /// Clearance hole paired with an ISO 4032 recessed hexagonal nut pocket.
    HexNut,
    /// 3D-printed captive hex nut trap (`hex_flats + fit_allowance`, `hex_depth + 0.2`) with optional lateral side insertion chute.
    CaptiveNut,
    /// Voron / CNC-Kitchen stepped brass heat-set insert hole (`M2..M8`).
    HeatSet,
}

impl HoleKind {
    pub fn parse(s: &str) -> NurbsResult<Self> {
        match s.trim().to_ascii_lowercase().replace(['-', '_'], "").as_str() {
            "clearance" | "simple" | "plain" | "through" | "drill" | "hole" => Ok(Self::Clearance),
            "tapdrill" | "pilot" | "tap" => Ok(Self::TapDrill),
            "counterbore" | "cbore" | "shcs" | "socket" => Ok(Self::Counterbore),
            "countersink" | "csink" | "flathead" | "fhcs" => Ok(Self::Countersink),
            "threaded" | "thread" | "helical" | "internalthread" => Ok(Self::Threaded),
            "hexnut" | "nut" | "hex" => Ok(Self::HexNut),
            "captivenut" | "nuttrap" | "captive" => Ok(Self::CaptiveNut),
            "heatset" | "insert" | "heatsetinsert" | "brassinsert" => Ok(Self::HeatSet),
            other => fail_hint(
                "BAD_HOLE_KIND",
                format!("Unknown hole kind '{other}'."),
                "Supported kinds: 'clearance', 'counterbore', 'countersink', 'tap_drill', 'threaded', 'hex_nut', 'captive_nut', 'heat_set'.",
            ),
        }
    }
}

/// Extended manufacturing & 3D-printing options for [`cut_holes_with_options`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct HoleOptions {
    pub cbore_diameter_override: Option<f64>,
    pub cbore_depth_override: Option<f64>,
    pub fit: Option<FitClass>,
    pub profile: PrintProfile,
    /// Cut a 45°-apex teardrop bore when horizontal/tilted (`|axis.z| < 0.65`) for support-free FDM printing.
    pub teardrop: bool,
    /// Leave a solid single-layer sacrificial bridge membrane (thickness in mm) between outer pocket and shaft bore.
    pub sacrificial_bridge: Option<f64>,
    /// Cut a lateral nut-insertion chute out to the nearest (or `slot_dir`) side of the part for `captive_nut`/`hex_nut`.
    pub side_slot: bool,
    /// Explicit 2D direction `[dx, dy]` in the face workplane for the lateral nut-insertion chute.
    pub slot_dir: Option<Vec2>,
    /// Cut coaxial bottom thread-overflow relief bore on `heat_set` holes (default `true` when `None`).
    pub heat_set_relief: Option<bool>,
}

/// Build an exact closed rational NURBS $45^\circ$-apex teardrop cross-section curve centered at `center`
/// in the plane perpendicular to unit drilling vector `axis` (`|axis[2]| < 0.65`), with circular bottom 270° arc
/// of `radius` and two tangent roof lines meeting at `+Z` build-plate vertical (`r * √2`).
pub fn teardrop_curve(center: Vec3, axis: Vec3, radius: f64) -> NurbsResult<CurveData> {
    if !(radius > 0.0 && radius.is_finite()) {
        return fail("BAD_RADIUS", format!("teardrop_curve: radius must be > 0, got {radius}."));
    }
    let dir = normalize(axis);
    let up_proj = sub([0.0, 0.0, 1.0], scale(dir, dir[2]));
    if length(up_proj) <= 1e-4 {
        let pl = Plane::from_normal(center, dir)?;
        return Ok(make_arc(center, pl.x_axis, pl.y_axis, radius, radius, 0.0, 2.0 * PI));
    }
    let v_up = normalize(up_proj);
    let u_right = normalize(cross(v_up, dir));
    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;

    let arc_270 = make_arc(center, u_right, v_up, radius, radius, 0.75 * PI, 1.5 * PI);
    let p_right = add(
        center,
        add(scale(u_right, radius * inv_sqrt2), scale(v_up, radius * inv_sqrt2)),
    );
    let p_left = add(
        center,
        add(scale(u_right, -radius * inv_sqrt2), scale(v_up, radius * inv_sqrt2)),
    );
    let p_apex = add(center, scale(v_up, radius * std::f64::consts::SQRT_2));

    let seg1 = line_curve(p_right, p_apex)?;
    let seg2 = line_curve(p_apex, p_left)?;
    join_curves(&[arc_270, seg1, seg2])
}

/// Build a closed cylinder or $45^\circ$-apex teardrop bore cutter solid along `in_n` (falling back cleanly
/// to a standard circular cylinder whenever `!teardrop` or `|in_n.z| >= 0.65`).
pub fn bore_cutter_solid(
    prefix: &str,
    start_pt: Vec3,
    in_n: Vec3,
    x_hint: Vec3,
    height: f64,
    radius: f64,
    teardrop: bool,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    let dir = normalize(in_n);
    if teardrop && dir[2].abs() < 0.65 {
        let crv = teardrop_curve(start_pt, dir, radius)?;
        return extrude_closed_curve_solid(&crv, scale(dir, height), tol);
    }
    let pl = Plane::from_normal_and_xaxis(start_pt, dir, x_hint)?;
    capped_cylinder_solid(prefix, &pl, height, radius, tol)
}

fn wrap_surfaces(prefix: &str, srfs: Vec<ceros_core::SurfaceData>) -> NurbsResult<Vec<NurbsSurface>> {
    let mut out = Vec::with_capacity(srfs.len());
    for (i, sd) in srfs.into_iter().enumerate() {
        out.push(NurbsSurface::new(format!("{prefix}-{i}"), sd)?);
    }
    orient_outward(&mut out);
    Ok(out)
}

/// Build a single watertight revolved stepped cutter solid (with Cartesian planar end caps and zero `r=0` poles)
/// for Voron / CNC-Kitchen brass heat-set inserts (`45° chamfer + pilot step + main engagement bore + optional relief`).
#[allow(clippy::too_many_arguments)]
fn stepped_heat_set_solid(
    prefix: &str,
    center_on_face: Vec3,
    out_n: Vec3,
    in_n: Vec3,
    x_axis: Vec3,
    overshoot: f64,
    chamfer: f64,
    pilot_r: f64,
    pilot_depth: f64,
    bore_r: f64,
    bore_end: f64,
    relief_r_and_depth: Option<(f64, f64)>,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    let mut rz: Vec<(f64, f64)> = Vec::with_capacity(10);
    let has_pilot = bore_end > pilot_depth + tol * 25.0 && pilot_r > bore_r + tol * 10.0;
    let top_bore_r = if has_pilot { pilot_r } else { bore_r };
    let has_chamfer = chamfer > tol * 10.0 && bore_end > chamfer + 0.25;

    if has_chamfer {
        let entry_r_at_overshoot = top_bore_r + chamfer + overshoot;
        rz.push((entry_r_at_overshoot, -overshoot));
        rz.push((top_bore_r, chamfer));
    } else {
        rz.push((top_bore_r, -overshoot));
    }

    if has_pilot {
        rz.push((pilot_r, pilot_depth));
        rz.push((bore_r, pilot_depth));
    }
    rz.push((bore_r, bore_end));

    if let Some((rel_r, rel_end)) = relief_r_and_depth {
        if rel_end > bore_end + tol * 25.0 && (rel_r - bore_r).abs() > tol * 10.0 {
            rz.push((rel_r, bore_end));
            rz.push((rel_r, rel_end));
        }
    }

    let _ = out_n;
    let pts_3d: Vec<Vec3> = rz
        .iter()
        .map(|&(r, z)| add(center_on_face, add(scale(x_axis, r), scale(in_n, z))))
        .collect();
    let prof = polyline_curve(&pts_3d)?;
    let rev_srf = revolve(&prof, center_on_face, add(center_on_face, in_n), 0.0, 2.0 * PI)?;

    let pieces = split_surface_at_creases(&rev_srf);
    let mut walls = Vec::with_capacity(pieces.len());
    for (i, sd) in pieces.into_iter().enumerate() {
        walls.push(NurbsSurface::new(format!("{prefix}-w-{i}"), sd)?);
    }

    let (mut capped, did_cap) = cap_planar_holes_faces(&walls, tol);
    if !did_cap || !is_closed_solid(&capped, tol) {
        let &(r_top, z_top) = rz.first().unwrap();
        let &(r_bot, z_bot) = rz.last().unwrap();
        let top_pl =
            Plane::from_normal_and_xaxis(add(center_on_face, scale(in_n, z_top)), in_n, x_axis)?;
        let bot_pl =
            Plane::from_normal_and_xaxis(add(center_on_face, scale(in_n, z_bot)), in_n, x_axis)?;
        let c_top = make_arc(
            top_pl.origin,
            top_pl.x_axis,
            top_pl.y_axis,
            r_top,
            r_top,
            0.0,
            2.0 * PI,
        );
        let c_bot = make_arc(
            bot_pl.origin,
            bot_pl.x_axis,
            bot_pl.y_axis,
            r_bot,
            r_bot,
            0.0,
            2.0 * PI,
        );
        let sample_circle = |c: &CurveData| -> Vec<Vec3> {
            (0..48)
                .map(|k| curve_point(c, (2.0 * PI * k as f64) / 48.0))
                .collect()
        };
        let (cap_t, _) = crate::brep::planar_faces(&[sample_circle(&c_top)], tol);
        let (cap_b, _) = crate::brep::planar_faces(&[sample_circle(&c_bot)], tol);
        capped = walls;
        capped.extend(cap_t);
        capped.extend(cap_b);
    }
    if !is_closed_solid(&capped, tol) {
        return fail(
            "CAP_FAILED",
            "stepped_heat_set_solid: failed to build closed heat-set cutter.",
        );
    }
    orient_outward(&mut capped);
    Ok(capped)
}

/// Build a closed cylinder solid with an exact rational NURBS side wall and Cartesian planar end caps
/// (avoiding polar-revolve apex singularities at `r = 0` so coaxial pockets/holes boolean cleanly in any order).
fn capped_cylinder_solid(
    prefix: &str,
    plane: &Plane,
    height: f64,
    radius: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    let mut side_vec = Vec::with_capacity(1);
    for (i, sd) in cylinder_surfaces(plane, height, radius, false)?
        .into_iter()
        .enumerate()
    {
        side_vec.push(NurbsSurface::new(format!("{prefix}-side-{i}"), sd)?);
    }
    let (mut capped, did_cap) = cap_planar_holes_faces(&side_vec, tol);
    if !did_cap || !is_closed_solid(&capped, tol) {
        return wrap_surfaces(prefix, cylinder_surfaces(plane, height, radius, true)?);
    }
    orient_outward(&mut capped);
    Ok(capped)
}

/// Touch down a point on `wp.plane` onto the actual local surface height of `sm` along `-wp.plane.z_axis`
/// when a semantic selector (e.g. `"top"`) spans a stepped solid (such as a raised central boss + lower flange).
fn snap_entry_point_to_solid(
    wp: &FaceWorkplane,
    coord: FaceCoord,
    selector: &FaceSelector,
    sm: &crate::brep::SolidMesh,
) -> Vec3 {
    let nominal = coord.to_world_on_plane(&wp.plane);
    if !matches!(selector, FaceSelector::Semantic(_)) {
        return nominal;
    }
    let out_n = wp.plane.z_axis;
    let in_n = scale(out_n, -1.0);
    let lift = wp.solid_span + 2.0;
    let ray_orig = add(nominal, scale(out_n, lift));
    let mut best_t = f64::INFINITY;
    for tri in sm.tri.chunks_exact(9) {
        let a = [tri[0], tri[1], tri[2]];
        let b = [tri[3], tri[4], tri[5]];
        let c = [tri[6], tri[7], tri[8]];
        let e1 = sub(b, a);
        let e2 = sub(c, a);
        let pvec = cross(in_n, e2);
        let det = dot(e1, pvec);
        if det.abs() < 1e-12 {
            continue;
        }
        let inv_det = 1.0 / det;
        let tvec = sub(ray_orig, a);
        let u = dot(tvec, pvec) * inv_det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let qvec = cross(tvec, e1);
        let v = dot(in_n, qvec) * inv_det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = dot(e2, qvec) * inv_det;
        if t > 0.0 && t < best_t {
            best_t = t;
        }
    }
    if best_t.is_finite() {
        add(ray_orig, scale(in_n, best_t))
    } else {
        nominal
    }
}

/// Drill one or more standard ISO or custom cylindrical / counterbore / countersink / tapped / hex-nut holes
/// into `faces` anchored on `face_selector`.
#[allow(clippy::too_many_arguments)]
pub fn cut_holes(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    positions: &[FaceCoord],
    spec: &HoleDiameterSpec,
    kind: HoleKind,
    depth: CutDepth,
    cbore_diameter_override: Option<f64>,
    cbore_depth_override: Option<f64>,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    cut_holes_with_options(
        faces,
        face_selector,
        positions,
        spec,
        kind,
        depth,
        &HoleOptions {
            cbore_diameter_override,
            cbore_depth_override,
            ..HoleOptions::default()
        },
        tol,
    )
}

/// Pick the nearest lateral exit direction `[dx, dy]` in `wp_plane` from `center_on_face` out of `faces`.
fn infer_nearest_side_dir_2d(faces: &[NurbsSurface], wp_plane: &Plane, center_on_face: Vec3) -> Vec2 {
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for f in faces {
        for p in f.points() {
            let rel = sub(p, center_on_face);
            let u = dot(rel, wp_plane.x_axis);
            let v = dot(rel, wp_plane.y_axis);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
    }
    if !u_min.is_finite() {
        return [1.0, 0.0];
    }
    let cands = [
        (u_max.abs(), [1.0, 0.0]),
        (u_min.abs(), [-1.0, 0.0]),
        (v_max.abs(), [0.0, 1.0]),
        (v_min.abs(), [0.0, -1.0]),
    ];
    cands
        .into_iter()
        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))
        .map_or([1.0, 0.0], |(_, dir)| dir)
}

/// Drill one or more mechanical or 3D-printing holes (`heat_set`, `captive_nut`, `teardrop`, `sacrificial_bridge`,
/// process `fit` compensation, and lateral `side_slot` nut traps) into `faces`.
#[allow(clippy::too_many_arguments)]
pub fn cut_holes_with_options(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    positions: &[FaceCoord],
    spec: &HoleDiameterSpec,
    kind: HoleKind,
    depth: CutDepth,
    opts: &HoleOptions,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddHole")?;
    if positions.is_empty() {
        return fail("EMPTY_POSITIONS", "AddHole: at least one hole position is required.");
    }

    let wp = face_workplane(faces, face_selector, tol)?;
    let cut_depth = depth.resolve(&wp, "AddHole")?;
    let overshoot = (tol * 200.0).max(0.6);
    let out_n = wp.plane.z_axis;
    let in_n = scale(out_n, -1.0);

    let default_print_fit = matches!(
        kind,
        HoleKind::Clearance
            | HoleKind::Counterbore
            | HoleKind::Countersink
            | HoleKind::HexNut
            | HoleKind::CaptiveNut
    );
    let fit_delta = opts.profile.internal_allowance(opts.fit, default_print_fit);

    // Resolve dimensions from `HoleDiameterSpec` + `HoleKind` + `fit_delta`
    let (base_shaft_d, base_cb_d, cb_h, base_cs_d, pitch, base_hex_flats, hex_h) = match spec {
        HoleDiameterSpec::Iso(iso) => {
            let sd = match kind {
                HoleKind::TapDrill => iso.tap_drill,
                HoleKind::Threaded => iso.nominal,
                _ => iso.clearance,
            };
            (
                sd,
                opts.cbore_diameter_override.unwrap_or(iso.cbore_diam),
                opts.cbore_depth_override.unwrap_or(iso.cbore_depth),
                opts.cbore_diameter_override.unwrap_or(iso.csink_diam),
                iso.pitch,
                opts.cbore_diameter_override.unwrap_or(iso.hex_flats),
                opts.cbore_depth_override.unwrap_or(iso.hex_depth),
            )
        }
        HoleDiameterSpec::Diameter(d) => {
            if !(*d > 0.0 && d.is_finite()) {
                return fail("BAD_DIAMETER", format!("AddHole: diameter must be > 0, got {d}."));
            }
            (
                *d,
                opts.cbore_diameter_override.unwrap_or(d * 1.85),
                opts.cbore_depth_override.unwrap_or(*d),
                opts.cbore_diameter_override.unwrap_or(d * 2.0),
                (*d * 0.175).clamp(0.35, 2.5),
                opts.cbore_diameter_override.unwrap_or(d * 1.75),
                opts.cbore_depth_override.unwrap_or(d * 0.8),
            )
        }
    };

    let shaft_d = (base_shaft_d + fit_delta).max(tol * 20.0);
    let cb_d = (base_cb_d + fit_delta).max(tol * 20.0);
    let cs_d = (base_cs_d + fit_delta).max(tol * 20.0);
    let hex_flats = (base_hex_flats + fit_delta).max(tol * 20.0);

    let mut acc = faces.to_vec();
    let entry_sm = solid_mesh(faces, Some(tol));

    for (hi, &coord) in positions.iter().enumerate() {
        let center_on_face = snap_entry_point_to_solid(&wp, coord, face_selector, &entry_sm);
        let top_pt = add(center_on_face, scale(out_n, overshoot));

        match kind {
            HoleKind::Threaded => {
                let tool = wrap_surfaces(
                    &format!("tap-{hi}"),
                    thread_surfaces(top_pt, in_n, 0.5 * shaft_d, pitch, overshoot + cut_depth, true)?,
                )?;
                acc = boolean_faces(&acc, &tool, BooleanOp::Difference, tol)?;
            }
            HoleKind::Clearance | HoleKind::TapDrill => {
                let tool = bore_cutter_solid(
                    &format!("hole-{hi}"),
                    top_pt,
                    in_n,
                    wp.plane.x_axis,
                    overshoot + cut_depth,
                    0.5 * shaft_d,
                    opts.teardrop,
                    tol,
                )?;
                acc = boolean_faces(&acc, &tool, BooleanOp::Difference, tol)?;
            }
            HoleKind::Counterbore => {
                if cb_d <= shaft_d + tol * 10.0 {
                    return fail(
                        "BAD_COUNTERBORE",
                        format!("AddHole: counterbore diameter ({cb_d}) must exceed shaft diameter ({shaft_d})."),
                    );
                }
                if let Some(bridge_t) = opts.sacrificial_bridge {
                    if !(bridge_t > tol * 5.0 && bridge_t.is_finite()) {
                        return fail("BAD_BRIDGE", format!("AddHole: sacrificial_bridge must be > 0, got {bridge_t}."));
                    }
                    if cut_depth <= cb_h + bridge_t + tol * 20.0 {
                        return fail(
                            "BAD_DEPTH",
                            format!(
                                "AddHole: hole depth ({cut_depth:.2}) must exceed counterbore depth ({cb_h:.2}) + sacrificial_bridge ({bridge_t:.2})."
                            ),
                        );
                    }
                    let cb_tool = bore_cutter_solid(
                        &format!("cb-head-{hi}"),
                        top_pt,
                        in_n,
                        wp.plane.x_axis,
                        overshoot + cb_h,
                        0.5 * cb_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &cb_tool, BooleanOp::Difference, tol)?;

                    let shaft_start = add(center_on_face, scale(in_n, cb_h + bridge_t));
                    let extra_exit = if matches!(depth, CutDepth::ThroughAll) { overshoot } else { 0.0 };
                    let shaft_len = (cut_depth - (cb_h + bridge_t)) + extra_exit;
                    let shaft_tool = bore_cutter_solid(
                        &format!("cb-shaft-{hi}"),
                        shaft_start,
                        in_n,
                        wp.plane.x_axis,
                        shaft_len,
                        0.5 * shaft_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &shaft_tool, BooleanOp::Difference, tol)?;
                } else {
                    let shaft_tool = bore_cutter_solid(
                        &format!("cb-shaft-{hi}"),
                        top_pt,
                        in_n,
                        wp.plane.x_axis,
                        overshoot + cut_depth,
                        0.5 * shaft_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &shaft_tool, BooleanOp::Difference, tol)?;

                    let top_cb = add(center_on_face, scale(out_n, overshoot + 0.12));
                    let cb_tool = bore_cutter_solid(
                        &format!("cb-head-{hi}"),
                        top_cb,
                        in_n,
                        wp.plane.x_axis,
                        (overshoot + 0.12) + cb_h,
                        0.5 * cb_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &cb_tool, BooleanOp::Difference, tol)?;
                }
            }
            HoleKind::Countersink => {
                if cs_d <= shaft_d + tol * 10.0 {
                    return fail(
                        "BAD_COUNTERSINK",
                        format!("AddHole: countersink diameter ({cs_d}) must exceed shaft diameter ({shaft_d})."),
                    );
                }
                let shaft_tool = bore_cutter_solid(
                    &format!("cs-shaft-{hi}"),
                    top_pt,
                    in_n,
                    wp.plane.x_axis,
                    overshoot + cut_depth,
                    0.5 * shaft_d,
                    opts.teardrop,
                    tol,
                )?;
                acc = boolean_faces(&acc, &shaft_tool, BooleanOp::Difference, tol)?;

                let r_entry = 0.5 * cs_d;
                let r_base = r_entry + overshoot;
                let apex = add(center_on_face, scale(in_n, r_entry));
                let cs_tool = wrap_surfaces(
                    &format!("cs-cone-{hi}"),
                    cone_surfaces_between_points(top_pt, apex, r_base, true)?,
                )?;
                acc = boolean_faces(&acc, &cs_tool, BooleanOp::Difference, tol)?;
            }
            HoleKind::HexNut | HoleKind::CaptiveNut => {
                let eff_hex_h = if kind == HoleKind::CaptiveNut && opts.cbore_depth_override.is_none() {
                    hex_h + 0.2
                } else {
                    hex_h
                };

                // Build hex nut pocket (with optional unified lateral insertion chute!)
                let top_hex = add(center_on_face, scale(out_n, overshoot + 0.12));
                let hex_tool = if opts.side_slot || opts.slot_dir.is_some() {
                    let raw_d2 = opts
                        .slot_dir
                        .unwrap_or_else(|| infer_nearest_side_dir_2d(faces, &wp.plane, center_on_face));
                    let d2_len = (raw_d2[0] * raw_d2[0] + raw_d2[1] * raw_d2[1]).sqrt();
                    if !(d2_len > 1e-9 && d2_len.is_finite()) {
                        return fail("BAD_SLOT_DIR", "AddHole: slot_dir must be a non-zero [dx, dy] vector.");
                    }
                    let d2 = [raw_d2[0] / d2_len, raw_d2[1] / d2_len];
                    let chute_dir = normalize(add(
                        scale(wp.plane.x_axis, d2[0]),
                        scale(wp.plane.y_axis, d2[1]),
                    ));
                    let chute_perp = normalize(cross(wp.plane.z_axis, chute_dir));

                    let mut max_proj = hex_flats;
                    for f in faces {
                        for p in f.points() {
                            max_proj = max_proj.max(dot(sub(p, center_on_face), chute_dir));
                        }
                    }
                    let chute_len = max_proj + overshoot * 2.0 + 1.0;
                    let half_s = 0.5 * hex_flats;
                    let r_c = half_s / (PI / 6.0).cos();
                    let pt = |u: f64, v: f64| -> Vec3 {
                        add(top_hex, add(scale(chute_dir, u), scale(chute_perp, v)))
                    };
                    let poly = vec![
                        pt(chute_len, half_s),
                        pt(-0.5 * r_c, half_s),
                        pt(-r_c, 0.0),
                        pt(-0.5 * r_c, -half_s),
                        pt(chute_len, -half_s),
                        pt(chute_len, half_s),
                    ];
                    let crv = polyline_curve(&poly)?;
                    extrude_closed_curve_solid(&crv, scale(in_n, (overshoot + 0.12) + eff_hex_h), tol)?
                } else {
                    let mut hex_pl = wp.plane;
                    hex_pl.origin = top_hex;
                    let hex_crv = regular_polygon_curve(&hex_pl, hex_flats, 6, true)?;
                    extrude_closed_curve_solid(
                        &hex_crv,
                        scale(in_n, (overshoot + 0.12) + eff_hex_h),
                        tol,
                    )?
                };

                if let Some(bridge_t) = opts.sacrificial_bridge {
                    if !(bridge_t > tol * 5.0 && bridge_t.is_finite()) {
                        return fail("BAD_BRIDGE", format!("AddHole: sacrificial_bridge must be > 0, got {bridge_t}."));
                    }
                    if cut_depth <= eff_hex_h + bridge_t + tol * 20.0 {
                        return fail(
                            "BAD_DEPTH",
                            format!(
                                "AddHole: hole depth ({cut_depth:.2}) must exceed nut depth ({eff_hex_h:.2}) + sacrificial_bridge ({bridge_t:.2})."
                            ),
                        );
                    }
                    acc = boolean_faces(&acc, &hex_tool, BooleanOp::Difference, tol)?;

                    let shaft_start = add(center_on_face, scale(in_n, eff_hex_h + bridge_t));
                    let extra_exit = if matches!(depth, CutDepth::ThroughAll) { overshoot } else { 0.0 };
                    let shaft_len = (cut_depth - (eff_hex_h + bridge_t)) + extra_exit;
                    let shaft_tool = bore_cutter_solid(
                        &format!("hn-shaft-{hi}"),
                        shaft_start,
                        in_n,
                        wp.plane.x_axis,
                        shaft_len,
                        0.5 * shaft_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &shaft_tool, BooleanOp::Difference, tol)?;
                } else {
                    let shaft_tool = bore_cutter_solid(
                        &format!("hn-shaft-{hi}"),
                        top_pt,
                        in_n,
                        wp.plane.x_axis,
                        overshoot + cut_depth,
                        0.5 * shaft_d,
                        opts.teardrop,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &shaft_tool, BooleanOp::Difference, tol)?;
                    acc = boolean_faces(&acc, &hex_tool, BooleanOp::Difference, tol)?;
                }
            }
            HoleKind::HeatSet => {
                let hs = match spec {
                    HoleDiameterSpec::Iso(iso) => heat_set_spec(iso.name)?,
                    HoleDiameterSpec::Diameter(d) => HeatSetSpec {
                        name: "CUSTOM",
                        nominal: *d,
                        pilot_diam: d * 1.40,
                        pilot_depth: (d * 0.40).clamp(0.6, 2.2),
                        bore_diam: d * 1.33,
                        bore_depth: (d * 1.50).clamp(2.5, 12.0),
                        relief_diam: d * 1.07,
                        chamfer: (d * 0.16).clamp(0.3, 0.8),
                    },
                };
                let pilot_d = (hs.pilot_diam + fit_delta).max(tol * 20.0);
                let bore_d = (hs.bore_diam + fit_delta).max(tol * 20.0);
                let relief_d = (hs.relief_diam + fit_delta).max(tol * 20.0);
                let std_bore_end = opts
                    .cbore_depth_override
                    .unwrap_or(hs.pilot_depth + hs.bore_depth);
                let eff_bore_end = match depth {
                    CutDepth::Blind(d) => d.min(std_bore_end),
                    CutDepth::ThroughAll => {
                        std_bore_end.min((wp.solid_span - 0.4).max(hs.pilot_depth + 0.5))
                    }
                };
                let want_relief = opts.heat_set_relief.unwrap_or(true);
                let use_teardrop = opts.teardrop && in_n[2].abs() < 0.65;

                if use_teardrop {
                    if want_relief
                        && cut_depth > eff_bore_end + tol * 25.0
                        && relief_d < bore_d - tol * 10.0
                    {
                        let relief_tool = bore_cutter_solid(
                            &format!("hs-relief-{hi}"),
                            top_pt,
                            in_n,
                            wp.plane.x_axis,
                            overshoot + cut_depth,
                            0.5 * relief_d,
                            true,
                            tol,
                        )?;
                        acc = boolean_faces(&acc, &relief_tool, BooleanOp::Difference, tol)?;
                    }
                    let top_bore = add(center_on_face, scale(out_n, overshoot + 0.10));
                    let bore_tool = bore_cutter_solid(
                        &format!("hs-bore-{hi}"),
                        top_bore,
                        in_n,
                        wp.plane.x_axis,
                        (overshoot + 0.10) + eff_bore_end,
                        0.5 * bore_d,
                        true,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &bore_tool, BooleanOp::Difference, tol)?;

                    if eff_bore_end > hs.pilot_depth + tol * 25.0 && pilot_d > bore_d + tol * 10.0
                    {
                        let top_pilot = add(center_on_face, scale(out_n, overshoot + 0.20));
                        let pilot_tool = bore_cutter_solid(
                            &format!("hs-pilot-{hi}"),
                            top_pilot,
                            in_n,
                            wp.plane.x_axis,
                            (overshoot + 0.20) + hs.pilot_depth,
                            0.5 * pilot_d,
                            true,
                            tol,
                        )?;
                        acc = boolean_faces(&acc, &pilot_tool, BooleanOp::Difference, tol)?;
                    }
                } else {
                    let relief_opt = if want_relief
                        && cut_depth > eff_bore_end + tol * 25.0
                        && relief_d < bore_d - tol * 10.0
                    {
                        Some((0.5 * relief_d, overshoot + cut_depth))
                    } else {
                        None
                    };
                    let hs_tool = stepped_heat_set_solid(
                        &format!("hs-{hi}"),
                        center_on_face,
                        out_n,
                        in_n,
                        wp.plane.x_axis,
                        overshoot,
                        hs.chamfer,
                        0.5 * pilot_d,
                        hs.pilot_depth,
                        0.5 * bore_d,
                        eff_bore_end,
                        relief_opt,
                        tol,
                    )?;
                    acc = boolean_faces(&acc, &hs_tool, BooleanOp::Difference, tol)?;
                }
            }
        }
    }

    Ok(acc)
}

// ============================================================================
// 6. Mechanical Slot Cutter (`cut_slot`)
// ============================================================================

/// Cut a through or blind stadium / obround mechanical adjustment slot into `faces` on `face_selector`.
pub fn cut_slot(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    start: FaceCoord,
    end: FaceCoord,
    width: f64,
    depth: CutDepth,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    cut_slot_with_fit(
        faces,
        face_selector,
        start,
        end,
        width,
        depth,
        None,
        PrintProfile::default(),
        tol,
    )
}

/// Cut a through or blind stadium / obround mechanical adjustment slot with manufacturing `fit` compensation.
#[allow(clippy::too_many_arguments)]
pub fn cut_slot_with_fit(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    start: FaceCoord,
    end: FaceCoord,
    width: f64,
    depth: CutDepth,
    fit: Option<FitClass>,
    profile_cfg: PrintProfile,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddSlot")?;
    if !(width > 0.0 && width.is_finite()) {
        return fail("BAD_WIDTH", format!("AddSlot: slot width must be > 0, got {width}."));
    }
    let eff_width = width + profile_cfg.internal_allowance(fit, true);
    if !(eff_width > tol * 20.0) {
        return fail("BAD_WIDTH", format!("AddSlot: compensated slot width must be > 0, got {eff_width}."));
    }
    let wp = face_workplane(faces, face_selector, tol)?;
    let cut_depth = depth.resolve(&wp, "AddSlot")?;
    let overshoot = (tol * 200.0).max(0.6);

    let p0 = start.to_local_2d(&wp.plane);
    let p1 = end.to_local_2d(&wp.plane);
    let mut top_plane = wp.plane;
    top_plane.origin = add(wp.plane.origin, scale(wp.plane.z_axis, overshoot));

    let slot_crv = slot_curve_2d(&top_plane, p0, p1, eff_width)?;
    let cutter = extrude_closed_curve_solid(
        &slot_crv,
        scale(wp.plane.z_axis, -(overshoot + cut_depth)),
        tol,
    )?;
    boolean_faces(faces, &cutter, BooleanOp::Difference, tol)
}

// ============================================================================
// 7. Face-Anchored Pocket & Boss (`cut_pocket`, `add_boss`)
// ============================================================================

/// Shape specification for [`cut_pocket`] and [`add_boss`].
#[derive(Debug, Clone)]
pub enum ProfileSpec {
    /// Arbitrary closed curve (automatically projected onto the target face workplane).
    Curve(CurveData),
    /// Circular bore pocket or cylindrical boss pad.
    Circle { center: FaceCoord, diameter: f64 },
    /// Rectangular or rounded-rectangular pocket / boss pad.
    Rect {
        center: FaceCoord,
        width: f64,
        height: f64,
        corner_radius: f64,
    },
    /// Regular polygonal pocket / boss (e.g. hex nut recess or hex standoff).
    Polygon {
        center: FaceCoord,
        size: f64,
        sides: usize,
        across_flats: bool,
    },
}

fn build_profile_on_plane(spec: &ProfileSpec, wp_plane: &Plane, z_offset: f64) -> NurbsResult<CurveData> {
    match spec {
        ProfileSpec::Curve(c) => Ok(project_curve_onto_plane(c, wp_plane, z_offset)),
        ProfileSpec::Circle { center, diameter } => {
            if !(*diameter > 0.0 && diameter.is_finite()) {
                return fail("BAD_DIAMETER", format!("Diameter must be > 0, got {diameter}."));
            }
            let [u, v] = center.to_local_2d(wp_plane);
            let c_pt = wp_plane.point_at(u, v, z_offset);
            let r = 0.5 * diameter;
            Ok(make_arc(
                c_pt,
                wp_plane.x_axis,
                wp_plane.y_axis,
                r,
                r,
                0.0,
                2.0 * PI,
            ))
        }
        ProfileSpec::Rect {
            center,
            width,
            height,
            corner_radius,
        } => {
            let [u, v] = center.to_local_2d(wp_plane);
            let mut local_pl = *wp_plane;
            local_pl.origin = wp_plane.point_at(u, v, z_offset);
            rounded_rect_curve(&local_pl, *width, *height, *corner_radius, true)
        }
        ProfileSpec::Polygon {
            center,
            size,
            sides,
            across_flats,
        } => {
            let [u, v] = center.to_local_2d(wp_plane);
            let mut local_pl = *wp_plane;
            local_pl.origin = wp_plane.point_at(u, v, z_offset);
            regular_polygon_curve(&local_pl, *size, *sides, *across_flats)
        }
    }
}

impl ProfileSpec {
    /// Apply a signed diametral/width fit offset (`+mm` expands pockets, `-mm` shrinks bosses).
    pub fn with_fit_delta(&self, signed_delta: f64, tol: f64) -> NurbsResult<Self> {
        if signed_delta.abs() <= 1e-12 {
            return Ok(self.clone());
        }
        let min_dim = tol * 20.0;
        match self {
            Self::Circle { center, diameter } => {
                let d = diameter + signed_delta;
                if !(d > min_dim && d.is_finite()) {
                    return fail("BAD_FIT", format!("Compensated diameter ({d:.4}) is <= 0."));
                }
                Ok(Self::Circle {
                    center: *center,
                    diameter: d,
                })
            }
            Self::Rect {
                center,
                width,
                height,
                corner_radius,
            } => {
                let w = width + signed_delta;
                let h = height + signed_delta;
                if !(w > min_dim && h > min_dim && w.is_finite() && h.is_finite()) {
                    return fail("BAD_FIT", format!("Compensated rect ({w:.4} x {h:.4}) is <= 0."));
                }
                let r = if *corner_radius > 0.0 {
                    (*corner_radius + 0.5 * signed_delta).clamp(0.0, 0.5 * w.min(h))
                } else {
                    0.0
                };
                Ok(Self::Rect {
                    center: *center,
                    width: w,
                    height: h,
                    corner_radius: r,
                })
            }
            Self::Polygon {
                center,
                size,
                sides,
                across_flats,
            } => {
                let s = if *across_flats {
                    size + signed_delta
                } else {
                    size + 0.5 * signed_delta
                };
                if !(s > min_dim && s.is_finite()) {
                    return fail("BAD_FIT", format!("Compensated polygon size ({s:.4}) is <= 0."));
                }
                Ok(Self::Polygon {
                    center: *center,
                    size: s,
                    sides: *sides,
                    across_flats: *across_flats,
                })
            }
            Self::Curve(c) => {
                if c.cv.is_empty() {
                    return Ok(self.clone());
                }
                let pts: Vec<Vec3> = c.cv.iter().map(|&h| from_homogeneous(h)).collect();
                let inv_n = 1.0 / (pts.len() as f64);
                let mut cent = [0.0; 3];
                for &p in &pts {
                    cent = add(cent, scale(p, inv_n));
                }
                let avg_r: f64 = pts.iter().map(|&p| distance(p, cent)).sum::<f64>() * inv_n;
                if avg_r <= min_dim {
                    return Ok(self.clone());
                }
                let factor = (avg_r + 0.5 * signed_delta) / avg_r;
                if !(factor > 0.05 && factor.is_finite()) {
                    return fail("BAD_FIT", "Compensated curve profile collapsed.");
                }
                let cv = c
                    .cv
                    .iter()
                    .map(|&h| {
                        let p = from_homogeneous(h);
                        let p2 = add(cent, scale(sub(p, cent), factor));
                        to_homogeneous(p2, h[3])
                    })
                    .collect();
                Ok(Self::Curve(CurveData {
                    degree: c.degree,
                    knots: c.knots.clone(),
                    cv,
                }))
            }
        }
    }
}

/// Cut a planar-bottom blind or through pocket into `faces` anchored on `face_selector`.
pub fn cut_pocket(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    profile: &ProfileSpec,
    depth: CutDepth,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    cut_pocket_with_fit(
        faces,
        face_selector,
        profile,
        depth,
        None,
        PrintProfile::default(),
        tol,
    )
}

/// Cut a planar-bottom blind or through pocket with manufacturing `fit` compensation.
pub fn cut_pocket_with_fit(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    profile: &ProfileSpec,
    depth: CutDepth,
    fit: Option<FitClass>,
    profile_cfg: PrintProfile,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddPocket")?;
    let adj = profile.with_fit_delta(profile_cfg.internal_allowance(fit, true), tol)?;
    let wp = face_workplane(faces, face_selector, tol)?;
    let cut_depth = depth.resolve(&wp, "AddPocket")?;
    let overshoot = (tol * 200.0).max(0.6);

    let tool = match &adj {
        ProfileSpec::Circle { center, diameter } => {
            let center_on_face =
                snap_entry_point_to_solid(&wp, *center, face_selector, &solid_mesh(faces, Some(tol)));
            let top_pt = add(center_on_face, scale(wp.plane.z_axis, overshoot));
            let drill_pl =
                Plane::from_normal_and_xaxis(top_pt, scale(wp.plane.z_axis, -1.0), wp.plane.x_axis)?;
            capped_cylinder_solid(
                "pocket-cyl",
                &drill_pl,
                overshoot + cut_depth,
                0.5 * diameter,
                tol,
            )?
        }
        other => {
            let crv = build_profile_on_plane(other, &wp.plane, overshoot)?;
            extrude_closed_curve_solid(&crv, scale(wp.plane.z_axis, -(overshoot + cut_depth)), tol)?
        }
    };

    boolean_faces(faces, &tool, BooleanOp::Difference, tol)
}

/// Extrude and union a solid boss / pad / standoff outward from `face_selector` by `height`,
/// automatically embedding a shallow anchor root inside the parent wall for rock-solid transverse B-Rep union.
pub fn add_boss(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    profile: &ProfileSpec,
    height: f64,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    add_boss_with_fit(
        faces,
        face_selector,
        profile,
        height,
        None,
        PrintProfile::default(),
        tol,
    )
}

/// Extrude and union a solid boss / pad / standoff with manufacturing `fit` compensation.
pub fn add_boss_with_fit(
    faces: &[NurbsSurface],
    face_selector: &FaceSelector,
    profile: &ProfileSpec,
    height: f64,
    fit: Option<FitClass>,
    profile_cfg: PrintProfile,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddBoss")?;
    if !(height > 0.0 && height.is_finite()) {
        return fail("BAD_HEIGHT", format!("AddBoss: height must be > 0, got {height}."));
    }
    let adj = profile.with_fit_delta(profile_cfg.boss_delta(fit), tol)?;
    let wp = face_workplane(faces, face_selector, tol)?;
    let sm = solid_mesh(faces, Some(tol));

    // Probe inward along `-wp.plane.z_axis` from the boss center to choose a safe embed root depth
    // that stays strictly inside the parent wall without poking through thin walls!
    let probe_center = match &adj {
        ProfileSpec::Circle { center, .. }
        | ProfileSpec::Rect { center, .. }
        | ProfileSpec::Polygon { center, .. } => center.to_world_on_plane(&wp.plane),
        ProfileSpec::Curve(c) => {
            let [t0, t1] = curve_domain(c);
            let p = curve_point(c, 0.5 * (t0 + t1));
            FaceCoord::World3D(p).to_world_on_plane(&wp.plane)
        }
    };

    let mut embed = (wp.solid_span * 0.15).clamp(tol * 40.0, 0.6);
    for _ in 0..5 {
        let test_pt = sub(probe_center, scale(wp.plane.z_axis, embed * 1.25));
        if point_in_solid(test_pt, &sm) {
            break;
        }
        embed *= 0.5;
    }
    embed = embed.max(tol * 20.0);

    let boss_solid = match &adj {
        ProfileSpec::Circle { center, diameter } => {
            let [u, v] = center.to_local_2d(&wp.plane);
            let base_pt = wp.plane.point_at(u, v, -embed);
            let boss_pl = Plane::from_normal_and_xaxis(base_pt, wp.plane.z_axis, wp.plane.x_axis)?;
            capped_cylinder_solid("boss-cyl", &boss_pl, embed + height, 0.5 * diameter, tol)?
        }
        other => {
            let crv = build_profile_on_plane(other, &wp.plane, -embed)?;
            extrude_closed_curve_solid(&crv, scale(wp.plane.z_axis, embed + height), tol)?
        }
    };

    boolean_faces(faces, &boss_solid, BooleanOp::Union, tol)
}

// ============================================================================
// 8. Structural Gusset Rib (`add_rib`)
// ============================================================================

/// Weld a triangular (or custom polygonal) structural gusset rib of `thickness` onto `faces`
/// spanning `p0` and `p1` in the vertical plane aligned with `up_axis`.
pub fn add_rib(
    faces: &[NurbsSurface],
    p0: Vec3,
    p1: Vec3,
    thickness: f64,
    up_axis: Vec3,
    custom_polygon: Option<&[Vec3]>,
    tol: f64,
) -> NurbsResult<Vec<NurbsSurface>> {
    require_closed(faces, tol, "AddRib")?;
    if !(thickness > 0.0 && thickness.is_finite()) {
        return fail(
            "BAD_THICKNESS",
            format!("AddRib: thickness must be > 0, got {thickness}."),
        );
    }

    if let Some(pts) = custom_polygon {
        if pts.len() < 3 {
            return fail("TOO_FEW_POINTS", "AddRib: custom polygon profile needs >= 3 points.");
        }
        let (c_orig, rib_n, dev) = crate::brep::fit_plane(pts);
        if length(rib_n) < 0.5 || dev > tol * 50.0 {
            return fail("NOT_PLANAR", "AddRib: custom rib polygon points must be coplanar.");
        }
        let _ = c_orig;
        let mut loop_pts: Vec<Vec3> = pts
            .iter()
            .map(|&q| sub(q, scale(rib_n, 0.5 * thickness)))
            .collect();
        if distance(loop_pts[0], *loop_pts.last().unwrap()) > tol * 5.0 {
            let first = loop_pts[0];
            loop_pts.push(first);
        }
        let crv = polyline_curve(&loop_pts)?;
        let rib_solid = extrude_closed_curve_solid(&crv, scale(rib_n, thickness), tol)?;
        return boolean_faces(faces, &rib_solid, BooleanOp::Union, tol);
    }

    if !is_finite_vec3(p0) || !is_finite_vec3(p1) || !is_finite_vec3(up_axis) {
        return fail("NON_FINITE", "AddRib: p0, p1, and up_axis must be finite.");
    }
    let up = normalize(up_axis);
    if length(up) < 0.5 {
        return fail("BAD_AXIS", "AddRib: up_axis must be non-zero.");
    }
    let span = sub(p1, p0);
    let v_comp = dot(span, up);
    let h_vec = sub(span, scale(up, v_comp));
    let h_len = length(h_vec);
    if h_len <= tol * 10.0 || v_comp.abs() <= tol * 10.0 {
        return fail_hint(
            "DEGENERATE_RIB",
            "AddRib: p0 and p1 must span both horizontal and vertical offsets along up_axis to form a gusset triangle.",
            "Pass one point on the vertical wall (e.g. [5, 20, 30]) and one point on the base plate (e.g. [28, 20, 5]).",
        );
    }
    let h_dir = scale(h_vec, 1.0 / h_len);
    let rib_n = normalize(cross(h_dir, up));

    // Candidate right-angle corners of the gusset triangle:
    // cand_a = (p0_horiz, p1_vert), cand_b = (p1_horiz, p0_vert).
    // Pick whichever lies closer to / tucked against the parent solid's interior junction!
    let cand_a = add(p0, scale(up, v_comp));
    let cand_b = add(p0, h_vec);
    let probe = crate::closest::faces_probe(faces, tol);
    let sm = solid_mesh(faces, Some(tol));

    let score_corner = |c: Vec3| -> f64 {
        let d = probe.closest(c).d;
        if point_in_solid(c, &sm) {
            -1.0 - d
        } else {
            d
        }
    };
    let corner = if score_corner(cand_a) <= score_corner(cand_b) {
        cand_a
    } else {
        cand_b
    };

    // Outward leg directions from `corner` toward `p0` and `p1`
    let leg0 = sub(p0, corner);
    let leg1 = sub(p1, corner);
    let dir0 = normalize(leg0);
    let dir1 = normalize(leg1);

    // Tuck the two wall-mating faces slightly into the parent walls (`-dir1` and `-dir0`)
    // while verifying with `point_in_solid` that we never poke out the far side of a thin wall!
    let mut embed0 = (thickness * 0.25).clamp(tol * 25.0, 0.5);
    let mut embed1 = embed0;

    for _ in 0..5 {
        let mid_leg0 = add(
            add(corner, scale(leg0, 0.5)),
            scale(dir1, -embed1 * 1.2),
        );
        if point_in_solid(mid_leg0, &sm) {
            break;
        }
        embed1 *= 0.5;
    }
    for _ in 0..5 {
        let mid_leg1 = add(
            add(corner, scale(leg1, 0.5)),
            scale(dir0, -embed0 * 1.2),
        );
        if point_in_solid(mid_leg1, &sm) {
            break;
        }
        embed0 *= 0.5;
    }
    embed0 = embed0.max(tol * 15.0);
    embed1 = embed1.max(tol * 15.0);

    let c_tucked = add(corner, add(scale(dir0, -embed0), scale(dir1, -embed1)));
    let p0_tucked = add(p0, scale(dir1, -embed1));
    let p1_tucked = add(p1, scale(dir0, -embed0));

    let half_n = scale(rib_n, -0.5 * thickness);
    let tri_pts = vec![
        add(c_tucked, half_n),
        add(p0_tucked, half_n),
        add(p1_tucked, half_n),
        add(c_tucked, half_n),
    ];
    let rib_crv = translate_curve_data(&polyline_curve(&tri_pts)?, [0.0, 0.0, 0.0]);
    let rib_solid = extrude_closed_curve_solid(&rib_crv, scale(rib_n, thickness), tol)?;
    boolean_faces(faces, &rib_solid, BooleanOp::Union, tol)
}
