//! Universal zero-dependency WebAssembly C-ABI bindings for the Ceros NURBS & Trimmed B-Rep CAD engine.
//!
//! Compiles directly via `cargo build -p ceros-wasm --target wasm32-unknown-unknown --release` into a
//! single self-contained `ceros_wasm.wasm` binary usable with `WebAssembly.instantiate(bytes, {})` in
//! both Node.js 18+ and modern web browsers without `wasm-bindgen` or external glue tooling.

#![allow(clippy::missing_safety_doc)]

pub use ceros_lang;

use std::alloc::{alloc, dealloc, Layout};
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::path::Path;
use std::ptr::NonNull;

use base64::engine::general_purpose::STANDARD as BASE64_STD;
use base64::Engine;
use ceros_brep::{BlueprintOptions, RenderStyle, StepUnit, ViewKind};
use ceros_core::errors::{fail_hint, NurbsError, NurbsResult};
use ceros_lang::Session;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

const DEFAULT_PROTOCOL_VERSION: &str = "2024-11-05";

/// Compact (~520-token) LLM-optimized `rhinoscriptsyntax` (`rs.*`) specification for `ceros spec`.
pub const CEROS_SPEC: &str = r##"# CEROS — Zero-GPU NURBS & Trimmed B-Rep CAD Spec (`rhinoscriptsyntax`)
Coords: Right-handed Z-up `[x, y, z]` (`+X` right, `+Y` back, `+Z` up). Angles: degrees. Default tol: `0.001`.
Syntax: Rhino Python (`import rhinoscriptsyntax as rs`, `rs.AddLoftSrf`, kwargs) OR JS (`const s = rs.addLoftSrf(...)`).
Case: `rs.AddLoftSrf` == `rs.addLoftSrf` == `rs.add_loft_srf`. Single-item return lists auto-unwrap as object args.

## Curves & 2D Mechanical Profiles
- `rs.AddLine(a, b)` | `rs.AddPolyline(pts, closed=False)` | `rs.AddCurve(pts, deg=3)` | `rs.AddInterpCurve(pts, deg=3)`
- `rs.AddCircle(plane_or_pt, r)` | `rs.AddCircle3Pt(a, b, c)` | `rs.AddArc(plane, r, deg)` | `rs.AddArc3Pt(start, end, mid)`
- `rs.AddEllipse(plane, rx, ry)` | `rs.AddRectangle(plane, w, h)` | `rs.AddNurbsCurve(pts, knots, deg, weights?)`
- `rs.AddRoundedRect(plane, w, h, r=0, centered=True)` | `rs.AddSlotCurve(p0_or_plane, p1_or_len, width)` | `rs.AddPolygon(plane, size, sides=6, across_flats=False)`
- `rs.AddHelix(start, axis_dir, height, turns, r0, r1=r0)` | `rs.ProjectCurveToSurface(crvs, srfs, dir)` | `rs.SectionBrep(brep, plane)`
- `rs.DuplicateSurfaceBorder(srf)` | `rs.TrimCurve(crv, [t0, t1])` | `rs.ReverseCurve(crv)` | `rs.OffsetCurve(crv, dir_pt, dist, normal?, style=1)`
- `rs.JoinCurves(crvs)` | `rs.ExplodeCurves(crvs)` | `rs.CloseCurve(crv)` | `rs.AddFilletCurve(c0, c1, r)` | `rs.DivideCurve(crv, n)`

## Freeform Surfaces, Sweeps & Solid Primitives
- `rs.AddLoftSrf(crvs, start?, end?, loft_type=0, simplify=0, val=0, closed=False)` (`0`:normal `1`:loose `2`:straight `3`:tight `5`:uniform)
- `rs.AddRevSrf(crv, [axis0, axis1], start_deg=0, end_deg=360)` | `rs.AddSweep1(rail, shapes)` | `rs.AddSweep2([rail1, rail2], shapes, closed=False)`
- `rs.ExtrudeSolid(closed_crv, height_or_vec)` | `rs.ExtrudeCurveStraight(crv, p0, p1)` | `rs.ExtrudeCurvePoint(crv, apex)` | `rs.ExtrudeCurve(crv, path)`
- `rs.AddPipe(rail, params, radii, blend=0, cap=1)` | `rs.AddPlanarSrf(closed_crvs)` | `rs.AddSrfPt([p0,p1,p2,p3?])` | `rs.AddPlaneSurface(plane, u, v)`
- `rs.AddSphere(pt, r)` | `rs.AddCylinder(base, h_or_top, r, cap=True)` | `rs.AddCone(base, h_or_apex, r, cap=True)`
- `rs.AddTorus(base, major_r, minor_r)` | `rs.AddBox(corners8)` or `rs.AddBox(origin, dx, dy, dz)`
- `rs.AddThread(origin_or_plane, major_r, pitch, height, internal=False)` — closed ISO-metric 60° helical thread solid

## Mechanical Features, Booleans, Fillets & Shelling
- `face`: `"top"|"bottom"|"front"|"back"|"left"|"right"|"F0".."Fn"|0|[x,y,z]`; `at`: `[u,v]` or `[x,y,z]` (or list)
- `rs.FacePlane(solid, face="top")` | `rs.FastenerSpec("M4")` (`M1.6..M20`)
- `rs.PrintProfile(process="fdm"|"sla"|"cnc", nozzle=0.4, layer=0.2)` (`fit="exact"|"press"|"clearance"|"free"|"print_in_place"`)
- `rs.AddHole(solid, face="top", at=[0,0], spec="M4"|d, depth="through"|mm, kind="clearance"|"counterbore"|"countersink"|"tap_drill"|"threaded"|"hex_nut"|"captive_nut"|"heat_set", fit=?, teardrop=False, sacrificial_bridge=False, side_slot=False, slot_dir=?)`
- `rs.AddSlot(solid, face="top", start=[-10,0], end=[10,0], width="M4"|mm, depth="through"|mm, fit=?)`
- `rs.AddPocket(solid, face="top", profile=crv?, diameter=?, width=?, height=?, radius=0, at=[0,0], depth="through"|mm, fit=?)`
- `rs.AddBoss(solid, face="top", profile=crv?, diameter=?, width=?, length=?, radius=0, at=[0,0], height=mm, fit=?)`
- `rs.AddRib(solid, p0, p1, thickness=3.0, up=[0,0,1])` | `rs.AddSnapFit(solid=None, face="top", at=[0,0], width=8, height=12, thickness=1.8, overhang=1.2, dir=[1,0])`
- `rs.AddMount(kind, **kw)` — `"gridfinity"`(`ux,uy,magnet_holes,screw_holes`), `"skadis"`(`hooks,spacing,backplate`), `"gopro"`(`prongs,height`), `"vesa"`(`size,thickness`), `"extrusion2020"`(`length`), `"din35"`(`width`)
- `rs.OrientForPrint(obj_ids=None, overhang_deg=45.0)` | `rs.CheckPrintability(overhang_deg=45.0)`
- `rs.PolarPattern(obj, count, angle=360, center=[0,0,0], axis=[0,0,1], union_to=?, subtract_from=?)` | `rs.LinearPattern(obj, dir, count, spacing?)` | `rs.GridPattern(obj, nx, ny, sx, sy, plane?, centered=False)`
- `rs.CapPlanarHoles(srf)` | `rs.BooleanUnion([a, b, ...])` | `rs.BooleanDifference(a, b)` | `rs.BooleanIntersection(a, b)` | `rs.SplitBrep(brep, cutter)` | `rs.TrimBrep(obj, cutter_or_plane)` | `rs.JoinSurfaces(objs)`
- `rs.FilletEdges(solid, edges, r)` & `rs.ChamferEdges(solid, edges, dist)` — `edges`: `"top"|"bottom"|"vertical"|"horizontal"|"top_rim"|"bottom_rim"|"convex"|"concave"|"E0".."En"|None|0|[[x,y,z]]`
- `rs.Shell(solid, open_faces, thickness)` | `rs.OffsetSurface(srf, dist, create_solid=True)`

## Transforms, Placement, Measure & Styling
- `rs.MoveObject(o, [dx,dy,dz])` | `rs.CopyObject(o, [dx,dy,dz])` | `rs.RotateObject(o, center, deg, axis=[0,0,1], copy=False)`
- `rs.ScaleObject(o, origin, [sx,sy,sz])` | `rs.MirrorObject(o, p0, p1, copy=False)` | `rs.PlaceOn(moving, target, "top", offset=0)`
- `rs.SurfaceArea(o)` | `rs.SurfaceVolume(o)` | `rs.SurfaceVolumeCentroid(o)` | `rs.ObjectDistance(a, b)` | `rs.BoundingBox(o)`
- `rs.ObjectName(o, "part")` | `rs.ObjectLayer(o, "mounts")` | `rs.ObjectColor(o, "steel" | "#4E7FA8" | [r,g,b])` | `rs.ObjectMaterial(o, metallic=0.8, roughness=0.25)` | `rs.AddAnchor(name, pt, label?)`
- `rs.DeleteObject(o)` | `rs.AllObjects()` | `rs.WorldXYPlane()` / `WorldYZPlane()` / `WorldZXPlane()` / `PlaneFromNormal(o, n)`

## AI Visual Diagnostics (`ceros debug`, `--style`, MCP `views`/`style`)
- Styles: `"diag"` (1920x1440 2x2: Ortho mm Rulers | Topo+UV+Naked/Backface | NURBS `_Zebra` | X-Ray+Lint+4x Zoom), `"topo"`, `"zebra"`, `"ruler"`, `"xray"`, `"section"` (hatched cuts + red collision), `"selectors"` (`F0..Fn`/`E0..En` badges), `"studio"`, or `"selectors:iso"`
"##;

const MCP_INSTRUCTIONS: &str = "\
NURBS & Trimmed B-Rep CAD modeling with Ceros. Speaks Rhino's rhinoscriptsyntax (`rs.*`) natively \
in BOTH Python (`rs.AddLoftSrf`, kwargs, `for i in range(n):`) and JavaScript (`rs.addLoftSrf`, `const`). \
Coordinates: right-handed Z-up `[x, y, z]`; angles are degrees; default tolerance is `0.001`.\n\
- Curves & Freeform Surfaces: `rs.AddInterpCurve`, `rs.AddCircle`, `rs.AddArc`, `rs.AddHelix`, `rs.AddLoftSrf`, \
`rs.AddRevSrf`, `rs.AddSweep1`, `rs.AddSweep2`, `rs.AddPipe(rail, params, radii, cap=1)`, `rs.ExtrudeCurveStraight`, \
`rs.AddPlanarSrf`, `rs.ProjectCurveToSurface`, `rs.SectionBrep`.\n\
- Solids & Booleans: `rs.AddCylinder`, `rs.AddBox`, `rs.AddSphere`, `rs.AddCone`, `rs.AddTorus`, `rs.AddThread`, \
`rs.CapPlanarHoles`, `rs.BooleanUnion`, `rs.BooleanDifference`, `rs.BooleanIntersection`, `rs.TrimBrep`, `rs.SplitBrep`.\n\
- Semantic Fillets, Chamfers & Shelling: `rs.FilletEdges` & `rs.ChamferEdges(solid, \"top\" | \"bottom\" | \"vertical\" | \
\"horizontal\" | \"top_rim\" | \"bottom_rim\" | \"convex\" | \"concave\" | None | index | [[x,y,z]], radius_or_dist)`, \
`rs.Shell(solid, \"top\" | [\"top\", \"front\"] | None, thickness)`, `rs.OffsetSurface(srf, dist, create_solid=True)`.\n\
- Import / Export & Assembly: `import_cad` reads `.step`/`.3dm`/`.stl`/`.obj`; `export_cad` writes `.step`/`.3dm`/`.3mf`/`.glb`/`.stl`/`.obj`/`.svg`/`.png`; \
`rs.PlaceOn(moving, target, \"top\")`, `rs.ObjectDistance(a, b)`, `rs.ObjectName`, `rs.ObjectColor`, `rs.ObjectMaterial`.\n\
- Fast 1-Turn Agent Loop: Pass `views: [\"quad\"]`, `lint: true`, and `out: \"part.step\"` directly to `run_script` \
to execute, audit manifold/contact status, visually inspect 4 studio views, and export CAD in a single turn. \
Failed scripts automatically roll back `(document, variables)` to the pre-turn state.";

thread_local! {
    static NEXT_HANDLE: Cell<u32> = const { Cell::new(1) };
    static SESSIONS: RefCell<BTreeMap<u32, Session>> = const { RefCell::new(BTreeMap::new()) };
    static RESULT_BUF: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

fn set_json_output(val: &Value) -> i32 {
    let bytes = serde_json::to_vec(val).unwrap_or_else(|e| {
        format!(
            "{{\"error\":{{\"code\":\"JSON_ERROR\",\"message\":{:?}}}}}",
            e.to_string()
        )
        .into_bytes()
    });
    RESULT_BUF.with(|b| {
        *b.borrow_mut() = bytes;
    });
    0
}

fn set_binary_output(bytes: Vec<u8>) -> i32 {
    RESULT_BUF.with(|b| {
        *b.borrow_mut() = bytes;
    });
    1
}

fn set_error_output(code: &str, message: impl Into<String>, hint: Option<String>) -> i32 {
    let payload = json!({
        "error": {
            "code": code,
            "message": message.into(),
            "hint": hint,
        }
    });
    let _ = set_json_output(&payload);
    -1
}

fn set_nurbs_error(err: NurbsError) -> i32 {
    set_error_output(err.code, err.message, err.hint)
}

// ============================================================================
// Universal C-ABI Exports
// ============================================================================

/// Allocate `len` bytes in linear memory for host-to-guest transfers.
#[no_mangle]
pub extern "C" fn ceros_alloc(len: usize) -> *mut u8 {
    if len == 0 {
        return NonNull::<u8>::dangling().as_ptr();
    }
    let Ok(layout) = Layout::from_size_align(len, 1) else {
        return std::ptr::null_mut();
    };
    unsafe { alloc(layout) }
}

/// Free a buffer previously allocated by [`ceros_alloc`].
#[no_mangle]
pub unsafe extern "C" fn ceros_free(ptr: *mut u8, len: usize) {
    if len == 0 || ptr.is_null() {
        return;
    }
    if let Ok(layout) = Layout::from_size_align(len, 1) {
        unsafe { dealloc(ptr, layout) };
    }
}

/// Pointer to the most recent result payload written by [`ceros_session_call`].
#[no_mangle]
pub extern "C" fn ceros_result_ptr() -> *const u8 {
    RESULT_BUF.with(|b| b.borrow().as_ptr())
}

/// Byte length of the most recent result payload written by [`ceros_session_call`].
#[no_mangle]
pub extern "C" fn ceros_result_len() -> usize {
    RESULT_BUF.with(|b| b.borrow().len())
}

/// Create a new stateful transactional [`Session`] and return its non-zero handle ID.
#[no_mangle]
pub extern "C" fn ceros_session_new() -> u32 {
    let handle = NEXT_HANDLE.with(|c| {
        let mut id = c.get();
        if id == 0 {
            id = 1;
        }
        c.set(id.wrapping_add(1).max(1));
        id
    });
    SESSIONS.with(|s| {
        s.borrow_mut().insert(handle, Session::new());
    });
    handle
}

/// Destroy a session handle created by [`ceros_session_new`].
#[no_mangle]
pub extern "C" fn ceros_session_free(handle: u32) {
    SESSIONS.with(|s| {
        s.borrow_mut().remove(&handle);
    });
}

/// Execute a JSON command `{ "op": "...", ... }` against `handle`.
///
/// Return codes:
/// - `0`: Success — UTF-8 JSON written to [`ceros_result_ptr`] / [`ceros_result_len`].
/// - `1`: Success — Raw binary bytes (e.g. PNG, GLB, 3DM, 3MF, STL, STEP, OBJ, SVG) written to result buffer.
/// - `-1`: Error — UTF-8 JSON `{ "error": { "code", "message", "hint" } }` written to result buffer.
#[no_mangle]
pub unsafe extern "C" fn ceros_session_call(
    handle: u32,
    req_ptr: *const u8,
    req_len: usize,
) -> i32 {
    if req_len > 0 && req_ptr.is_null() {
        return set_error_output(
            "BAD_POINTER",
            "Null request pointer with non-zero length.",
            None,
        );
    }
    let slice = if req_len == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(req_ptr, req_len) }
    };
    let req: Value = match serde_json::from_slice(slice) {
        Ok(v) => v,
        Err(e) => {
            return set_error_output(
                "BAD_JSON",
                format!("Invalid JSON command payload: {e}"),
                None,
            );
        }
    };

    let Some(op) = req.get("op").and_then(Value::as_str) else {
        return set_error_output(
            "MISSING_OP",
            "Request JSON must include string field `op`.",
            None,
        );
    };

    if op == "spec" {
        return set_json_output(&json!({
            "version": env!("CARGO_PKG_VERSION"),
            "spec": CEROS_SPEC,
        }));
    }

    SESSIONS.with(|sessions| {
        let mut map = sessions.borrow_mut();
        let Some(session) = map.get_mut(&handle) else {
            return set_error_output(
                "INVALID_SESSION",
                format!("No active Ceros session with handle {handle}."),
                Some("Create a session with ceros_session_new().".to_string()),
            );
        };
        dispatch_op(session, op, &req)
    })
}

// ============================================================================
// Session RPC Dispatch
// ============================================================================

fn dispatch_op(session: &mut Session, op: &str, req: &Value) -> i32 {
    match op {
        "run_script" => {
            let Some(code) = req.get("code").and_then(Value::as_str) else {
                return set_error_output(
                    "MISSING_ARG",
                    "`run_script` requires string field `code`.",
                    None,
                );
            };
            let reset = req.get("reset").and_then(Value::as_bool).unwrap_or(false);
            let want_lint = req.get("lint").and_then(Value::as_bool).unwrap_or(false);
            let run = session.run_script(code, reset);
            let active_objects = session.doc.all_objects().len();
            let objects = session.doc.list_objects();
            let lint = if want_lint {
                Some(session.doc.lint())
            } else {
                None
            };
            let mut out = json!({
                "run": run,
                "active_objects": active_objects,
                "objects": objects,
            });
            if let Some(rep) = lint {
                out["lint"] = json!(rep);
            }
            set_json_output(&out)
        }

        "list_objects" => set_json_output(&json!(session.doc.list_objects())),

        "inspect_object" => {
            if let Some(id) = req
                .get("id")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                match session.doc.inspect_object(id) {
                    Ok(info) => set_json_output(&info),
                    Err(e) => set_nurbs_error(e),
                }
            } else if req.get("teardown").and_then(Value::as_bool).unwrap_or(false) {
                match session.doc.teardown(StepUnit::Mm) {
                    Ok(teardown) => set_json_output(&json!({
                        "tolerance": session.doc.tolerance(),
                        "objects": session.doc.list_objects(),
                        "teardown": teardown,
                    })),
                    Err(e) => set_nurbs_error(e),
                }
            } else {
                set_json_output(&json!({
                    "tolerance": session.doc.tolerance(),
                    "objects": session.doc.list_objects(),
                }))
            }
        }

        "measure_distance" => {
            let (Some(a), Some(b)) = (
                req.get("a").and_then(Value::as_str),
                req.get("b").and_then(Value::as_str),
            ) else {
                return set_error_output(
                    "MISSING_ARG",
                    "`measure_distance` requires string fields `a` and `b`.",
                    None,
                );
            };
            match session.doc.measure_distance(a, b) {
                Ok(res) => set_json_output(&res),
                Err(e) => set_nurbs_error(e),
            }
        }

        "lint" => {
            let mut out = json!(session.doc.lint());
            if let Some(dfm_mode) = req.get("dfm").and_then(Value::as_str) {
                if dfm_mode.trim().eq_ignore_ascii_case("fdm") {
                    let ov = req
                        .get("overhang_deg")
                        .and_then(Value::as_f64)
                        .unwrap_or(45.0);
                    out["dfm"] = json!(session.doc.check_printability(ov));
                } else {
                    return set_error_output(
                        "BAD_DFM_MODE",
                        format!("Unsupported dfm mode \"{dfm_mode}\". Expected \"fdm\"."),
                        None,
                    );
                }
            }
            set_json_output(&out)
        }

        "tx" => {
            let Some(action) = req.get("action").and_then(Value::as_str) else {
                return set_error_output(
                    "MISSING_ARG",
                    "`tx` requires string field `action` (checkpoint, rollback, undo, reset, list).",
                    None,
                );
            };
            match exec_tx(session, action, req.get("tag").and_then(Value::as_str)) {
                Ok(val) => set_json_output(&val),
                Err(e) => set_nurbs_error(e),
            }
        }

        "delete_objects" => {
            let Some(ids) = parse_string_array(req.get("ids")) else {
                return set_error_output(
                    "MISSING_ARG",
                    "`delete_objects` requires string array field `ids`.",
                    None,
                );
            };
            let mut deleted = 0usize;
            for id in &ids {
                if session.doc.unregister(id) {
                    deleted += 1;
                }
            }
            set_json_output(&json!({ "deleted": deleted }))
        }

        "clear_document" => {
            session.doc.clear();
            set_json_output(&json!({ "cleared": true }))
        }

        "render_png" => {
            let view_str = req.get("view").and_then(Value::as_str).unwrap_or("quad");
            let style_str = req.get("style").and_then(Value::as_str).unwrap_or("studio");
            let Some(style) = RenderStyle::parse(style_str) else {
                return set_error_output(
                    "BAD_STYLE",
                    format!(
                        "Unknown style \"{style_str}\". Expected studio, diag, topo, zebra, ruler, xray, section, or selectors."
                    ),
                    None,
                );
            };
            let Some(vk) = ViewKind::parse(view_str) else {
                return set_error_output(
                    "BAD_VIEW",
                    format!(
                        "Unknown view \"{view_str}\". Expected quad, perspective, top, front, right, or iso."
                    ),
                    None,
                );
            };
            let (def_w, def_h) = style.default_dimensions(vk);
            let width = clamp_dim(req.get("width"), def_w, 64, 4096);
            let height = clamp_dim(req.get("height"), def_h, 64, 4096);
            let ids = parse_string_array(req.get("ids"));
            match session
                .doc
                .render_png_styled(vk, style, width, height, ids.as_deref())
            {
                Ok(png) => set_binary_output(png),
                Err(e) => set_nurbs_error(e),
            }
        }

        "draw_svg" => {
            let ids = parse_string_array(req.get("ids"));
            let mut opts = BlueprintOptions::default();
            if let Some(title) = req
                .get("title")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                opts.title = title.to_string();
            }
            let raw = req.get("raw").and_then(Value::as_bool).unwrap_or(false);
            match session.doc.draw_svg(Some(&opts), ids.as_deref()) {
                Ok(svg) => {
                    if raw {
                        set_binary_output(svg.into_bytes())
                    } else {
                        set_json_output(&json!({ "svg": svg }))
                    }
                }
                Err(e) => set_nurbs_error(e),
            }
        }

        "import" => {
            let Some(b64) = req.get("data_b64").and_then(Value::as_str) else {
                return set_error_output(
                    "MISSING_ARG",
                    "`import` requires base64 payload field `data_b64`.",
                    None,
                );
            };
            let bytes = match BASE64_STD.decode(b64) {
                Ok(b) => b,
                Err(e) => {
                    return set_error_output(
                        "BAD_BASE64",
                        format!("Invalid base64 in `data_b64`: {e}"),
                        None,
                    );
                }
            };
            let fmt_override = req.get("format").and_then(Value::as_str);
            let path_hint = req.get("path").and_then(Value::as_str).unwrap_or("");
            let fmt = match infer_import_format(path_hint, fmt_override) {
                Ok(f) => f,
                Err(e) => return set_nurbs_error(e),
            };
            if req.get("reset").and_then(Value::as_bool).unwrap_or(false) {
                session.reset();
            }
            let stem = Path::new(path_hint)
                .file_stem()
                .and_then(|s| s.to_str())
                .filter(|s| !s.is_empty());
            match session.doc.import_bytes(fmt, &bytes, stem) {
                Ok((imported, warnings)) => set_json_output(&json!({
                    "format": fmt,
                    "imported": imported,
                    "active_objects": session.doc.all_objects().len(),
                    "warnings": warnings,
                })),
                Err(e) => set_nurbs_error(e),
            }
        }

        "export" => {
            let fmt_override = req.get("format").and_then(Value::as_str);
            let path_hint = req.get("path").and_then(Value::as_str).unwrap_or("");
            let format = match infer_format(path_hint, fmt_override) {
                Ok(f) => f,
                Err(e) => return set_nurbs_error(e),
            };
            let unit = match parse_step_unit(req.get("unit")) {
                Ok(u) => u,
                Err(msg) => return set_error_output("BAD_UNIT", msg, None),
            };
            let view_str = req.get("view").and_then(Value::as_str).unwrap_or("quad");
            let Some(view) = ViewKind::parse(view_str) else {
                return set_error_output(
                    "BAD_VIEW",
                    format!(
                        "Unknown view \"{view_str}\". Expected quad, perspective, top, front, right, or iso."
                    ),
                    None,
                );
            };
            let style_str = req.get("style").and_then(Value::as_str).unwrap_or("studio");
            let Some(style) = RenderStyle::parse(style_str) else {
                return set_error_output(
                    "BAD_STYLE",
                    format!(
                        "Unknown style \"{style_str}\". Expected studio, diag, topo, zebra, ruler, xray, section, or selectors."
                    ),
                    None,
                );
            };
            let (def_w, def_h) = style.default_dimensions(view);
            let width = clamp_dim(req.get("width"), def_w, 64, 4096);
            let height = clamp_dim(req.get("height"), def_h, 64, 4096);
            let title = req
                .get("title")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| {
                    Path::new(path_hint)
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .filter(|s| !s.is_empty())
                });
            let ids = parse_string_array(req.get("ids"));
            let want_meta = req.get("meta").and_then(Value::as_bool).unwrap_or(false);

            match build_export_bytes(
                &session.doc,
                format,
                unit,
                view,
                style,
                width,
                height,
                title,
                ids.as_deref(),
            ) {
                Ok((bytes, warnings)) => {
                    if want_meta {
                        set_json_output(&json!({
                            "format": format,
                            "bytes": bytes.len(),
                            "warnings": warnings,
                            "data_b64": BASE64_STD.encode(&bytes),
                        }))
                    } else {
                        set_binary_output(bytes)
                    }
                }
                Err(e) => set_nurbs_error(e),
            }
        }

        "mcp_rpc" => {
            let Some(message) = req.get("message") else {
                return set_error_output(
                    "MISSING_ARG",
                    "`mcp_rpc` requires field `message` containing a JSON-RPC 2.0 object or batch array.",
                    None,
                );
            };
            let mut files: Vec<PendingFileWrite> = Vec::new();
            let reply = mcp_handle_value(session, message, &mut files);
            set_json_output(&json!({
                "reply": reply,
                "files": files,
            }))
        }

        other => set_error_output(
            "UNKNOWN_OP",
            format!("Unknown session op \"{other}\"."),
            None,
        ),
    }
}

fn exec_tx(session: &mut Session, action: &str, tag: Option<&str>) -> NurbsResult<Value> {
    match action {
        "checkpoint" => {
            let Some(t) = tag.filter(|s| !s.is_empty()) else {
                return fail_hint(
                    "MISSING_TAG",
                    "`checkpoint` requires string argument `tag`.",
                    "Pass e.g. `tag: \"v1\"`.",
                );
            };
            session.checkpoint(t);
            Ok(json!({
                "action": "checkpoint",
                "tag": t,
                "checkpoints": session.checkpoints(),
            }))
        }
        "rollback" => {
            let Some(t) = tag.filter(|s| !s.is_empty()) else {
                return fail_hint(
                    "MISSING_TAG",
                    "`rollback` requires string argument `tag`.",
                    "Pass a previously saved checkpoint tag.",
                );
            };
            session.rollback(t)?;
            Ok(json!({
                "action": "rollback",
                "tag": t,
                "active_objects": session.doc.all_objects().len(),
            }))
        }
        "undo" => {
            let undone = session.undo();
            Ok(json!({
                "action": "undo",
                "undone": undone,
                "undo_depth": session.undo_depth(),
                "active_objects": session.doc.all_objects().len(),
            }))
        }
        "reset" => {
            session.reset();
            Ok(json!({ "action": "reset", "cleared": true }))
        }
        "list" => Ok(json!({
            "checkpoints": session.checkpoints(),
            "undo_depth": session.undo_depth(),
            "active_objects": session.doc.all_objects().len(),
        })),
        other => fail_hint(
            "BAD_TX_ACTION",
            format!("Unknown tx action \"{other}\"."),
            "Expected checkpoint, rollback, undo, reset, or list.",
        ),
    }
}

// ============================================================================
// In-Memory Export & Import Dispatch (Shared by RPC & MCP)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
struct ExportSummary {
    path: String,
    format: String,
    bytes: usize,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct PendingFileWrite {
    path: String,
    format: String,
    bytes: usize,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    warnings: Vec<String>,
    data_b64: String,
}

fn infer_import_format(path_str: &str, format_override: Option<&str>) -> NurbsResult<&'static str> {
    if let Some(fmt) = format_override.filter(|s| !s.trim().is_empty()) {
        return match fmt.trim().to_ascii_lowercase().as_str() {
            "step" | "stp" => Ok("step"),
            "3dm" | "rhino" => Ok("3dm"),
            "stl" => Ok("stl"),
            "obj" => Ok("obj"),
            other => fail_hint(
                "BAD_IMPORT_FORMAT",
                format!("Unsupported import format \"{other}\"."),
                "Supported CAD/mesh import formats: step, 3dm, stl, obj.",
            ),
        };
    }
    match Path::new(path_str)
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
        .as_str()
    {
        "step" | "stp" => Ok("step"),
        "3dm" => Ok("3dm"),
        "stl" => Ok("stl"),
        "obj" => Ok("obj"),
        ext => fail_hint(
            "BAD_EXTENSION",
            format!("Cannot infer import format from path \"{path_str}\" (extension \"{ext}\")."),
            "Pass `format` or use .step, .stp, .3dm, .stl, or .obj.",
        ),
    }
}

fn infer_format(path_str: &str, format_override: Option<&str>) -> NurbsResult<&'static str> {
    if let Some(fmt) = format_override.filter(|s| !s.trim().is_empty()) {
        return match fmt.trim().to_ascii_lowercase().as_str() {
            "step" | "stp" => Ok("step"),
            "3dm" | "rhino" => Ok("3dm"),
            "3mf" => Ok("3mf"),
            "glb" | "gltf" => Ok("glb"),
            "stl" => Ok("stl"),
            "obj" => Ok("obj"),
            "svg" | "blueprint" => Ok("svg"),
            "png" | "render" => Ok("png"),
            "onbrep" | "brep" | "3dm-json" | "json" => Ok("onbrep"),
            other => fail_hint(
                "BAD_FORMAT",
                format!("Unsupported export format \"{other}\"."),
                "Supported formats: step, 3dm, 3mf, glb, stl, obj, svg, png, onbrep.",
            ),
        };
    }

    let path = Path::new(path_str);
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
        "3dm" => Ok("3dm"),
        "3mf" => Ok("3mf"),
        "glb" => Ok("glb"),
        "stl" => Ok("stl"),
        "obj" => Ok("obj"),
        "svg" => Ok("svg"),
        "png" => Ok("png"),
        "json" => Ok("onbrep"),
        ext => fail_hint(
            "BAD_EXTENSION",
            format!("Cannot infer CAD/render format from path \"{path_str}\" (extension \"{ext}\")."),
            "Pass `format` or use an extension of .step, .stp, .3dm, .3mf, .glb, .stl, .obj, .svg, .png, or .brep.json.",
        ),
    }
}

#[allow(clippy::too_many_arguments)]
fn build_export_bytes(
    doc: &ceros_lang::Document,
    format: &str,
    unit: StepUnit,
    view: ViewKind,
    style: RenderStyle,
    width: u32,
    height: u32,
    title: Option<&str>,
    ids: Option<&[String]>,
) -> NurbsResult<(Vec<u8>, Vec<String>)> {
    let mut warnings = Vec::new();
    let bytes = match format {
        "step" => {
            let (text, w) = doc.export_step(unit, title, ids)?;
            warnings = w;
            text.into_bytes()
        }
        "3dm" => {
            let (b, w) = doc.export_3dm(unit, ids)?;
            warnings = w;
            b
        }
        "3mf" => doc.export_3mf(unit, ids)?,
        "glb" => doc.export_glb(unit, ids)?,
        "stl" => doc.export_stl(ids)?,
        "obj" => doc.export_obj(ids)?.into_bytes(),
        "svg" => {
            let mut opts = BlueprintOptions::default();
            if let Some(t) = title {
                opts.title = t.to_string();
            }
            doc.draw_svg(Some(&opts), ids)?.into_bytes()
        }
        "png" => doc.render_png_styled(view, style, width, height, ids)?,
        "onbrep" => {
            let val = doc.export_on_brep_json(ids)?;
            serde_json::to_vec_pretty(&val)
                .map_err(|e| NurbsError::new("JSON_ERROR", e.to_string()))?
        }
        other => {
            return fail_hint(
                "BAD_FORMAT",
                format!("Unsupported export format \"{other}\"."),
                "Supported formats: step, 3dm, 3mf, glb, stl, obj, svg, png, onbrep.",
            );
        }
    };
    Ok((bytes, warnings))
}

#[allow(clippy::too_many_arguments)]
fn stage_file_export(
    doc: &ceros_lang::Document,
    raw_path: &str,
    format_override: Option<&str>,
    unit: StepUnit,
    view: ViewKind,
    style: RenderStyle,
    width: u32,
    height: u32,
    title: Option<&str>,
    ids: Option<&[String]>,
    files: &mut Vec<PendingFileWrite>,
) -> NurbsResult<ExportSummary> {
    let format = infer_format(raw_path, format_override)?;
    let derived_title = title.or_else(|| {
        Path::new(raw_path)
            .file_stem()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
    });
    let (bytes, warnings) = build_export_bytes(
        doc,
        format,
        unit,
        view,
        style,
        width,
        height,
        derived_title,
        ids,
    )?;
    let len = bytes.len();
    files.push(PendingFileWrite {
        path: raw_path.to_string(),
        format: format.to_string(),
        bytes: len,
        warnings: warnings.clone(),
        data_b64: BASE64_STD.encode(&bytes),
    });
    Ok(ExportSummary {
        path: raw_path.to_string(),
        format: format.to_string(),
        bytes: len,
        warnings,
    })
}

// ============================================================================
// JSON-RPC 2.0 MCP Engine (Host-Agnostic, Returns Staged File Writes to Host)
// ============================================================================

fn mcp_handle_value(
    session: &mut Session,
    msg: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Option<Value> {
    if let Some(batch) = msg.as_array() {
        let replies: Vec<Value> = batch
            .iter()
            .filter_map(|item| mcp_handle_single(session, item, files))
            .collect();
        return if replies.is_empty() {
            None
        } else {
            Some(Value::Array(replies))
        };
    }
    mcp_handle_single(session, msg, files)
}

fn mcp_handle_single(
    session: &mut Session,
    req: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Option<Value> {
    let id = req.get("id").cloned()?;
    let method = req.get("method").and_then(Value::as_str).unwrap_or("");
    let params = req.get("params").cloned().unwrap_or_else(|| json!({}));

    match method {
        "initialize" => {
            let client_proto = params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or(DEFAULT_PROTOCOL_VERSION);
            Some(ok_rpc(
                id,
                json!({
                    "protocolVersion": client_proto,
                    "capabilities": {
                        "tools": { "listChanged": false }
                    },
                    "serverInfo": {
                        "name": "ceros",
                        "version": env!("CARGO_PKG_VERSION")
                    },
                    "instructions": MCP_INSTRUCTIONS
                }),
            ))
        }
        "ping" => Some(ok_rpc(id, json!({}))),
        "tools/list" => Some(ok_rpc(id, json!({ "tools": mcp_tool_definitions() }))),
        "tools/call" => {
            let name = params.get("name").and_then(Value::as_str).unwrap_or("");
            let args = params
                .get("arguments")
                .cloned()
                .unwrap_or_else(|| json!({}));
            Some(ok_rpc(id, mcp_call_tool(session, name, &args, files)))
        }
        _ => Some(err_rpc(id, -32601, format!("Method not found: {method}"))),
    }
}

fn mcp_call_tool(
    session: &mut Session,
    name: &str,
    args: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Value {
    match name {
        "run_script" => mcp_tool_run_script(session, args, files),
        "list_objects" => tool_json(&json!(session.doc.list_objects()), false),
        "inspect_object" => {
            let Some(obj_id) = args.get("id").and_then(Value::as_str) else {
                return tool_error("Missing required string argument `id`.");
            };
            match session.doc.inspect_object(obj_id) {
                Ok(info) => tool_json(&info, false),
                Err(e) => tool_error(e.to_string()),
            }
        }
        "measure_distance" => {
            let (Some(a), Some(b)) = (
                args.get("a").and_then(Value::as_str),
                args.get("b").and_then(Value::as_str),
            ) else {
                return tool_error("Missing required string arguments `a` and `b`.");
            };
            match session.doc.measure_distance(a, b) {
                Ok(res) => tool_json(&res, false),
                Err(e) => tool_error(e.to_string()),
            }
        }
        "lint_scene" | "ceros_lint" => {
            let mut payload = json!(session.doc.lint());
            if let Some(dfm_mode) = args.get("dfm").and_then(Value::as_str) {
                if dfm_mode.trim().eq_ignore_ascii_case("fdm") {
                    let ov = args
                        .get("overhang_deg")
                        .and_then(Value::as_f64)
                        .unwrap_or(45.0);
                    payload["dfm"] = json!(session.doc.check_printability(ov));
                } else {
                    return tool_error(format!(
                        "Unsupported dfm mode \"{dfm_mode}\". Expected \"fdm\"."
                    ));
                }
            }
            tool_json(&payload, false)
        }
        "render_views" => mcp_tool_render_views(session, args),
        "draw_blueprint" => mcp_tool_draw_blueprint(session, args, files),
        "export_cad" => mcp_tool_export_cad(session, args, files),
        "import_cad" => mcp_tool_import_cad(session, args),
        "tx" => {
            let Some(action) = args.get("action").and_then(Value::as_str) else {
                return tool_error(
                    "Missing required string argument `action` (checkpoint, rollback, undo, reset, list).",
                );
            };
            match exec_tx(session, action, args.get("tag").and_then(Value::as_str)) {
                Ok(v) => tool_json(&v, false),
                Err(e) => tool_error(e.to_string()),
            }
        }
        "delete_objects" => {
            let Some(ids) = parse_string_array(args.get("ids")) else {
                return tool_error("Missing required string array `ids`.");
            };
            let mut deleted = 0usize;
            for id in &ids {
                if session.doc.unregister(id) {
                    deleted += 1;
                }
            }
            tool_json(&json!({ "deleted": deleted }), false)
        }
        "clear_document" => {
            session.doc.clear();
            tool_json(&json!({ "cleared": true }), false)
        }
        _ => tool_error(format!("Unknown tool: \"{name}\"")),
    }
}

fn mcp_tool_import_cad(session: &mut Session, args: &Value) -> Value {
    let raw_path = args.get("path").and_then(Value::as_str).unwrap_or("");
    let fmt_override = args.get("format").and_then(Value::as_str);
    let Some(b64) = args.get("data_b64").and_then(Value::as_str) else {
        return tool_error(
            "`import_cad` in WebAssembly mode requires host-injected `data_b64` (automatically supplied by `ceros-mcp`).",
        );
    };
    let bytes = match BASE64_STD.decode(b64) {
        Ok(b) => b,
        Err(e) => return tool_error(format!("Invalid base64 in `data_b64`: {e}")),
    };
    let fmt = match infer_import_format(raw_path, fmt_override) {
        Ok(f) => f,
        Err(e) => return tool_error(e.to_string()),
    };
    if args.get("reset").and_then(Value::as_bool).unwrap_or(false) {
        session.reset();
    }
    let stem = Path::new(raw_path)
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty());
    match session.doc.import_bytes(fmt, &bytes, stem) {
        Ok((imported, warnings)) => tool_json(
            &json!({
                "path": raw_path,
                "format": fmt,
                "imported": imported,
                "active_objects": session.doc.all_objects().len(),
                "warnings": warnings,
            }),
            false,
        ),
        Err(e) => tool_error(e.to_string()),
    }
}

fn mcp_tool_run_script(
    session: &mut Session,
    args: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Value {
    let Some(code) = args.get("code").and_then(Value::as_str) else {
        return tool_error("Missing required string argument `code`.");
    };
    let reset = args.get("reset").and_then(Value::as_bool).unwrap_or(false);
    let run_lint = args.get("lint").and_then(Value::as_bool).unwrap_or(false);
    let views = parse_string_array(args.get("views")).unwrap_or_default();
    let default_style = args
        .get("style")
        .and_then(Value::as_str)
        .and_then(RenderStyle::parse)
        .unwrap_or(RenderStyle::Studio);
    let size_explicit = args.get("width").is_some() || args.get("height").is_some();
    let width = clamp_dim(args.get("width"), 960, 64, 4096);
    let height = clamp_dim(args.get("height"), 720, 64, 4096);
    let unit = match parse_step_unit(args.get("unit")) {
        Ok(u) => u,
        Err(msg) => return tool_error(msg),
    };

    let run = session.run_script(code, reset);
    let mut payload = json!(run);

    if run.ok {
        if let Some(map) = payload.as_object_mut() {
            map.insert(
                "active_objects".to_string(),
                json!(session.doc.all_objects().len()),
            );
            let dfm_mode = args.get("dfm").and_then(Value::as_str);
            if run_lint || dfm_mode.is_some() {
                map.insert("lint".to_string(), json!(session.doc.lint()));
            }
            if dfm_mode.is_some_and(|m| m.trim().eq_ignore_ascii_case("fdm")) {
                map.insert(
                    "dfm".to_string(),
                    json!(session.doc.check_printability(45.0)),
                );
            }
            if let Some(out_raw) = args.get("out").and_then(Value::as_str) {
                let (ew, eh) = if size_explicit {
                    (width, height)
                } else {
                    default_style.default_dimensions(ViewKind::Quad)
                };
                match stage_file_export(
                    &session.doc,
                    out_raw,
                    None,
                    unit,
                    ViewKind::Quad,
                    default_style,
                    ew,
                    eh,
                    None,
                    None,
                    files,
                ) {
                    Ok(summary) => {
                        map.insert("exported".to_string(), json!(summary));
                    }
                    Err(e) => {
                        return tool_error(format!("Script succeeded, but export failed: {e}"));
                    }
                }
            }
        }
    }

    let mut content = vec![json!({
        "type": "text",
        "text": serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string())
    })];

    if run.ok && !views.is_empty() {
        for v_name in &views {
            match parse_view_and_style(v_name, default_style) {
                Some((vk, st)) => {
                    let (rw, rh) = if size_explicit {
                        (width, height)
                    } else if st == RenderStyle::Diag {
                        (1920, 1440)
                    } else {
                        (width, height)
                    };
                    match session.doc.render_png_styled(vk, st, rw, rh, None) {
                        Ok(png) => {
                            content.push(json!({
                                "type": "text",
                                "text": format!("view: {} [{}]", vk.label(), st.label())
                            }));
                            content.push(json!({
                                "type": "image",
                                "data": BASE64_STD.encode(&png),
                                "mimeType": "image/png"
                            }));
                        }
                        Err(e) => content.push(json!({
                            "type": "text",
                            "text": format!("render error ({v_name}): {e}")
                        })),
                    }
                }
                None => content.push(json!({
                    "type": "text",
                    "text": format!("unknown view/style \"{v_name}\" (expected diag, quad, perspective, top, front, right, iso, zebra, topo, ruler, xray, section, selectors, or style:view)")
                })),
            }
        }
    }

    json!({
        "content": content,
        "isError": !run.ok
    })
}

fn mcp_tool_render_views(session: &Session, args: &Value) -> Value {
    let default_style = match args.get("style").and_then(Value::as_str) {
        Some(s) => match RenderStyle::parse(s) {
            Some(st) => st,
            None => {
                return tool_error(format!(
                    "Unknown style \"{s}\". Supported styles: studio, diag, topo, zebra, ruler, xray, section, selectors."
                ))
            }
        },
        None => RenderStyle::Studio,
    };
    let views = parse_string_array(args.get("views")).unwrap_or_else(|| {
        if default_style == RenderStyle::Diag {
            vec!["diag".to_string()]
        } else {
            vec!["quad".to_string()]
        }
    });
    let ids = parse_string_array(args.get("ids"));
    let size_explicit = args.get("width").is_some() || args.get("height").is_some();
    let width = clamp_dim(args.get("width"), 960, 64, 4096);
    let height = clamp_dim(args.get("height"), 720, 64, 4096);

    let mut content = Vec::new();
    for v_name in &views {
        let Some((vk, st)) = parse_view_and_style(v_name, default_style) else {
            return tool_error(format!(
                "Unknown view/style \"{v_name}\". Supported: diag, quad, perspective, top, front, right, iso, zebra, topo, ruler, xray, section, selectors, or style:view."
            ));
        };
        let (rw, rh) = if size_explicit {
            (width, height)
        } else if st == RenderStyle::Diag {
            (1920, 1440)
        } else {
            (width, height)
        };
        match session.doc.render_png_styled(vk, st, rw, rh, ids.as_deref()) {
            Ok(png) => {
                content.push(json!({
                    "type": "text",
                    "text": format!("{} [{}]", vk.label(), st.label())
                }));
                content.push(json!({
                    "type": "image",
                    "data": BASE64_STD.encode(&png),
                    "mimeType": "image/png"
                }));
            }
            Err(e) => return tool_error(e.to_string()),
        }
    }
    json!({ "content": content })
}

fn parse_view_and_style(token: &str, default_style: RenderStyle) -> Option<(ViewKind, RenderStyle)> {
    let trimmed = token.trim();
    if let Some((lhs, rhs)) = trimmed.split_once(':') {
        if let (Some(st), Some(vk)) = (RenderStyle::parse(lhs), ViewKind::parse(rhs)) {
            return Some((vk, st));
        }
        if let (Some(vk), Some(st)) = (ViewKind::parse(lhs), RenderStyle::parse(rhs)) {
            return Some((vk, st));
        }
        return None;
    }
    if let Some(vk) = ViewKind::parse(trimmed) {
        return Some((vk, default_style));
    }
    if let Some(st) = RenderStyle::parse(trimmed) {
        let vk = match st {
            RenderStyle::Ruler | RenderStyle::Section => ViewKind::Quad,
            _ => ViewKind::Perspective,
        };
        return Some((vk, st));
    }
    None
}

fn mcp_tool_draw_blueprint(
    session: &Session,
    args: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Value {
    let ids = parse_string_array(args.get("ids"));
    let title = args.get("title").and_then(Value::as_str);
    if let Some(raw_path) = args.get("path").and_then(Value::as_str) {
        match stage_file_export(
            &session.doc,
            raw_path,
            Some("svg"),
            StepUnit::Mm,
            ViewKind::Quad,
            RenderStyle::Studio,
            1200,
            900,
            title,
            ids.as_deref(),
            files,
        ) {
            Ok(summary) => tool_json(&json!(summary), false),
            Err(e) => tool_error(e.to_string()),
        }
    } else {
        let mut opts = BlueprintOptions::default();
        if let Some(t) = title {
            opts.title = t.to_string();
        }
        match session.doc.draw_svg(Some(&opts), ids.as_deref()) {
            Ok(svg) => json!({
                "content": [{ "type": "text", "text": svg }]
            }),
            Err(e) => tool_error(e.to_string()),
        }
    }
}

fn mcp_tool_export_cad(
    session: &Session,
    args: &Value,
    files: &mut Vec<PendingFileWrite>,
) -> Value {
    let Some(raw_path) = args.get("path").and_then(Value::as_str) else {
        return tool_error("Missing required string argument `path`.");
    };
    let format_override = args.get("format").and_then(Value::as_str);
    let ids = parse_string_array(args.get("ids"));
    let unit = match parse_step_unit(args.get("unit")) {
        Ok(u) => u,
        Err(msg) => return tool_error(msg),
    };
    let export_style = args
        .get("style")
        .and_then(Value::as_str)
        .and_then(RenderStyle::parse)
        .unwrap_or(RenderStyle::Studio);
    let (ew, eh) = export_style.default_dimensions(ViewKind::Quad);
    match stage_file_export(
        &session.doc,
        raw_path,
        format_override,
        unit,
        ViewKind::Quad,
        export_style,
        ew,
        eh,
        args.get("title").and_then(Value::as_str),
        ids.as_deref(),
        files,
    ) {
        Ok(summary) => tool_json(&json!(summary), false),
        Err(e) => tool_error(e.to_string()),
    }
}

fn ok_rpc(id: Value, result: Value) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result
    })
}

fn err_rpc(id: Value, code: i32, message: String) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message
        }
    })
}

fn tool_json(data: &Value, is_error: bool) -> Value {
    json!({
        "content": [{
            "type": "text",
            "text": serde_json::to_string_pretty(data).unwrap_or_else(|_| data.to_string())
        }],
        "isError": is_error
    })
}

fn tool_error(msg: impl Into<String>) -> Value {
    json!({
        "content": [{
            "type": "text",
            "text": msg.into()
        }],
        "isError": true
    })
}

fn parse_string_array(v: Option<&Value>) -> Option<Vec<String>> {
    let arr = v?.as_array()?;
    Some(
        arr.iter()
            .filter_map(|x| x.as_str().map(ToString::to_string))
            .collect(),
    )
}

fn clamp_dim(v: Option<&Value>, default: u32, min: u32, max: u32) -> u32 {
    v.and_then(Value::as_u64)
        .map(|n| (n as u32).clamp(min, max))
        .unwrap_or(default)
}

fn parse_step_unit(v: Option<&Value>) -> Result<StepUnit, String> {
    let Some(s) = v.and_then(Value::as_str).filter(|s| !s.trim().is_empty()) else {
        return Ok(StepUnit::Mm);
    };
    s.parse::<StepUnit>()
}

fn mcp_tool_definitions() -> Value {
    json!([
        {
            "name": "run_script",
            "title": "Run Rhino Python / JS modeling script",
            "description": "Execute Rhino Python or JavaScript with `rs.*` (rhinoscriptsyntax) in a transactional persistent session. Failed scripts automatically roll back `(document, variables)`. Pass `views: [\"quad\"]`, `lint: true`, and `out: \"part.step\"` to build, lint, render, and export in one turn.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "code": { "type": "string", "description": "Python or JS script body using `rs.*`." },
                    "reset": { "type": "boolean", "description": "Clear document & script variables before running." },
                    "lint": { "type": "boolean", "description": "Include manifold & pairwise assembly contact-graph lint report." },
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\", also implies `lint: true`)." },
                    "views": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Views or AI diagnostic sheets: \"diag\" (1920x1440 2x2 4-in-1 AI diagnostic sheet), \"quad\", \"perspective\", \"top\", \"front\", \"right\", \"iso\", \"zebra\", \"topo\", \"ruler\", \"xray\", \"section\", \"selectors\", or \"style:view\"."
                    },
                    "style": {
                        "type": "string",
                        "enum": ["studio", "diag", "topo", "zebra", "ruler", "xray", "section", "selectors"],
                        "description": "Render style for views/PNG export (default \"studio\"; use \"diag\" for 2x2 AI diagnostic master sheet)."
                    },
                    "width": { "type": "integer", "minimum": 64, "maximum": 4096, "description": "Render width in px (default 1920 for diag, 960 otherwise)." },
                    "height": { "type": "integer", "minimum": 64, "maximum": 4096, "description": "Render height in px (default 1440 for diag, 720 otherwise)." },
                    "out": { "type": "string", "description": "Optional output file path (.step, .3dm, .3mf, .glb, .stl, .obj, .svg, .png, .brep.json)." },
                    "unit": { "type": "string", "enum": ["mm", "cm", "m", "inch"], "description": "Length unit for STEP/3DM/3MF/GLB export (default mm)." }
                },
                "required": ["code"]
            }
        },
        {
            "name": "list_objects",
            "title": "List CAD objects",
            "description": "Concise summary of every object in the document: id, type, name, color, material, bounding box, degree/face count, closed status.",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "inspect_object",
            "title": "Inspect NURBS / B-Rep object",
            "description": "Full NURBS definition (control points, weights, Rhino knots, domain, faces) plus exact Gauss-integrated area, volume, centroid, and closedness.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "id": { "type": "string", "description": "Object ID (e.g. \"obj-1\") or assigned object name." }
                },
                "required": ["id"]
            }
        },
        {
            "name": "measure_distance",
            "title": "Measure clearance / distance",
            "description": "Exact minimum distance and closest 3D points between two objects (`0` when touching or intersecting).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "a": { "type": "string", "description": "First object ID or name." },
                    "b": { "type": "string", "description": "Second object ID or name." }
                },
                "required": ["a", "b"]
            }
        },
        {
            "name": "lint_scene",
            "title": "Lint manifold, assembly contact graph & 3D-print DFM",
            "description": "Deterministic craftsmanship & printability audit: checks CLOSED_SOLID vs OPEN_SHELL / DEGENERATE per object, classifies pairwise assembly relations into CONTACT, INTERSECTING, NEAR_GAP, or DISJOINT, and optionally runs FDM 3D-print DFM (`dfm: \"fdm\"`).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\")." },
                    "overhang_deg": { "type": "number", "description": "Max self-supporting overhang angle in degrees (default 45)." }
                }
            }
        },
        {
            "name": "ceros_lint",
            "title": "Lint manifold, assembly contact graph & 3D-print DFM",
            "description": "Alias for `lint_scene` supporting optional `dfm: \"fdm\"` 3D-printability audit.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\")." },
                    "overhang_deg": { "type": "number", "description": "Max self-supporting overhang angle in degrees (default 45)." }
                }
            }
        },
        {
            "name": "render_views",
            "title": "Render zero-GPU Studio & AI Diagnostic PNG views",
            "description": "Render 2x supersampled PNG views in `studio` mode or AI diagnostic modes (`diag` 2x2 master sheet, `zebra` NURBS stripes, `topo` UV+edges+normals, `ruler` mm rulers, `xray` internal+lint+zoom, `section` hatched cut, `selectors` F0/E0 tags).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "views": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Views or diagnostic modes (e.g. [\"diag\"], [\"quad\"], [\"zebra\"], [\"selectors:iso\"])."
                    },
                    "style": {
                        "type": "string",
                        "enum": ["studio", "diag", "topo", "zebra", "ruler", "xray", "section", "selectors"],
                        "description": "Default style applied to camera views (default \"studio\")."
                    },
                    "ids": { "type": "array", "items": { "type": "string" }, "description": "Optional subset of object IDs/names." },
                    "width": { "type": "integer", "minimum": 64, "maximum": 4096 },
                    "height": { "type": "integer", "minimum": 64, "maximum": 4096 }
                }
            }
        },
        {
            "name": "draw_blueprint",
            "title": "Generate 4-view SVG technical blueprint",
            "description": "Generate a dimensioned 4-view (`TOP`, `ISO`, `FRONT`, `RIGHT`) vector SVG engineering drawing with hidden-line removal (solid visible lines + dashed occluded lines).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Optional .svg file path to save on disk; omit to return SVG markup inline." },
                    "title": { "type": "string", "description": "Optional title block label." },
                    "ids": { "type": "array", "items": { "type": "string" } }
                }
            }
        },
        {
            "name": "export_cad",
            "title": "Export STEP / 3DM / 3MF / GLB / STL / OBJ / SVG / PNG",
            "description": "Export the current CAD document (or selected objects) to AP214 `.step`, Rhino `.3dm`, multi-color `.3mf`, PBR `.glb`, binary `.stl`, Wavefront `.obj`, blueprint `.svg`, Studio `.png`, or openNURBS `.brep.json`.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Output file path, e.g. \"part.step\", \"part.3dm\", \"part.3mf\", or \"part.glb\"." },
                    "format": { "type": "string", "enum": ["step", "3dm", "3mf", "glb", "stl", "obj", "svg", "png", "onbrep"] },
                    "unit": { "type": "string", "enum": ["mm", "cm", "m", "inch"], "description": "Default mm." },
                    "title": { "type": "string" },
                    "ids": { "type": "array", "items": { "type": "string" } }
                },
                "required": ["path"]
            }
        },
        {
            "name": "import_cad",
            "title": "Import STEP / 3DM / STL / OBJ into scene",
            "description": "Import an existing ISO 10303-21 `.step`/`.stp`, Rhino `.3dm`, `.stl`, or `.obj` file into the active CAD session.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Input file path (.step, .stp, .3dm, .stl, .obj)." },
                    "format": { "type": "string", "enum": ["step", "3dm", "stl", "obj"] },
                    "reset": { "type": "boolean", "description": "Clear document before importing (default false)." }
                },
                "required": ["path"]
            }
        },
        {
            "name": "tx",
            "title": "Manage modeling transactions",
            "description": "Save named `checkpoint`s, `rollback` to a checkpoint, `undo` the last turn, `reset` the session, or `list` checkpoints.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": { "type": "string", "enum": ["checkpoint", "rollback", "undo", "reset", "list"] },
                    "tag": { "type": "string", "description": "Checkpoint tag name (for `checkpoint` and `rollback`)." }
                },
                "required": ["action"]
            }
        },
        {
            "name": "delete_objects",
            "title": "Delete objects",
            "description": "Remove objects by ID or name.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "ids": { "type": "array", "items": { "type": "string" } }
                },
                "required": ["ids"]
            }
        },
        {
            "name": "clear_document",
            "title": "Clear document",
            "description": "Remove all objects from the CAD document.",
            "inputSchema": { "type": "object", "properties": {} }
        }
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    unsafe fn call_abi(handle: u32, payload: &Value) -> (i32, Vec<u8>) {
        let req = serde_json::to_vec(payload).unwrap();
        let ptr = ceros_alloc(req.len());
        unsafe {
            std::ptr::copy_nonoverlapping(req.as_ptr(), ptr, req.len());
            let rc = ceros_session_call(handle, ptr, req.len());
            ceros_free(ptr, req.len());
            let out_ptr = ceros_result_ptr();
            let out_len = ceros_result_len();
            let out = std::slice::from_raw_parts(out_ptr, out_len).to_vec();
            (rc, out)
        }
    }

    #[test]
    fn c_abi_roundtrip_json_binary_import_and_mcp() {
        let h = ceros_session_new();
        assert!(h >= 1);

        unsafe {
            let (rc, bytes) = call_abi(
                h,
                &json!({
                    "op": "run_script",
                    "code": "b = rs.AddBox([0,0,0], 24, 18, 12)\nrs.ChamferEdges(b, 'vertical', 2.0)\nrs.Shell(b, 'top', 2.0)\nrs.ObjectName(b, 'tray')",
                    "lint": true
                }),
            );
            assert_eq!(rc, 0);
            let res: Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(res["run"]["ok"], true);
            assert_eq!(res["active_objects"], 1);
            assert_eq!(res["lint"]["ok"], true);

            let (rc_png, png) = call_abi(
                h,
                &json!({
                    "op": "render_png",
                    "view": "iso",
                    "width": 160,
                    "height": 120
                }),
            );
            assert_eq!(rc_png, 1);
            assert_eq!(&png[0..8], b"\x89PNG\r\n\x1a\n");

            let (rc_glb, glb) = call_abi(h, &json!({ "op": "export", "format": "glb" }));
            assert_eq!(rc_glb, 1);
            assert_eq!(&glb[0..4], b"glTF");

            let (rc_3dm, tdm) = call_abi(h, &json!({ "op": "export", "format": "3dm" }));
            assert_eq!(rc_3dm, 1);
            assert!(tdm.starts_with(b"3D Geometry File Format"));

            let (rc_3mf, tmf) = call_abi(h, &json!({ "op": "export", "format": "3mf" }));
            assert_eq!(rc_3mf, 1);
            assert_eq!(&tmf[0..2], b"PK");

            // Round-trip import of the exported .3dm archive!
            let (rc_imp, imp_bytes) = call_abi(
                h,
                &json!({
                    "op": "import",
                    "format": "3dm",
                    "reset": true,
                    "data_b64": BASE64_STD.encode(&tdm),
                }),
            );
            assert_eq!(rc_imp, 0);
            let imp_res: Value = serde_json::from_slice(&imp_bytes).unwrap();
            assert_eq!(imp_res["active_objects"], 1);

            let (rc_mcp, mcp_bytes) = call_abi(
                h,
                &json!({
                    "op": "mcp_rpc",
                    "message": {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "tools/call",
                        "params": {
                            "name": "export_cad",
                            "arguments": { "path": "tray.step" }
                        }
                    }
                }),
            );
            assert_eq!(rc_mcp, 0);
            let mcp_out: Value = serde_json::from_slice(&mcp_bytes).unwrap();
            assert_eq!(mcp_out["reply"]["result"]["isError"], false);
            assert_eq!(mcp_out["files"][0]["path"], "tray.step");
        }

        ceros_session_free(h);
    }
}
