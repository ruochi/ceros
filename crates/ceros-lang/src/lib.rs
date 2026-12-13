//! Transactional modeling session and bilingual Python/JS `rhinoscriptsyntax` (`rs.*`) evaluator.

pub use ceros_brep;
pub use ceros_core;

pub mod document;
pub mod eval;
pub mod lexer;
pub mod parser;
pub mod rs_host;
pub mod session;
pub mod value;

pub use document::Document;
pub use eval::{eval_script, EvalOutcome, NullHost, RsHost, ScriptError, ScriptResult};
pub use lexer::{Lexer, Span, Token, TokenKind};
pub use parser::{Expr, ExprKind, Parser, Stmt, StmtKind};
pub use session::{RunErrorInfo, RunResult, Session};
pub use value::{ClosureKind, ClosureStyle, ClosureVal, ScriptEnv, UserFn, Value};

#[cfg(test)]
mod tests {
    use super::*;
    use ceros_core::{NurbsError, NurbsResult};

    #[derive(Debug, Clone)]
    struct RecordedCall {
        name: String,
        args: Vec<Value>,
        kwargs: Vec<(String, Value)>,
    }

    #[derive(Debug, Clone, Default)]
    struct MockRhinoHost {
        next_id: usize,
        calls: Vec<RecordedCall>,
    }

    impl RsHost for MockRhinoHost {
        fn call(
            &mut self,
            name: &str,
            args: &[Value],
            kwargs: &[(String, Value)],
        ) -> NurbsResult<Value> {
            self.calls.push(RecordedCall {
                name: name.to_owned(),
                args: args.to_vec(),
                kwargs: kwargs.to_vec(),
            });

            match name {
                "AddCircle" => {
                    let _center = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "AddCircle requires center"))?
                        .try_vec3("center")?;
                    let radius = args
                        .get(1)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "AddCircle requires radius"))?
                        .try_f64("radius")?;
                    if radius <= 0.0 {
                        return Err(NurbsError::with_hint(
                            "INVALID_RADIUS",
                            format!("Circle radius must be > 0, got {radius}"),
                            "Pass a positive radius to `rs.AddCircle(plane, radius)`.",
                        ));
                    }
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "AddPolyline" | "AddInterpCurve" => {
                    let pts = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing points list"))?
                        .try_vec3_list("points")?;
                    if pts.len() < 2 {
                        return Err(NurbsError::new(
                            "TOO_FEW_POINTS",
                            "Curve requires at least 2 points",
                        ));
                    }
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "AddLoftSrf" => {
                    let crvs = args
                        .first()
                        .and_then(Value::as_string_list)
                        .ok_or_else(|| {
                            NurbsError::new("INVALID_CURVES", "AddLoftSrf requires curve IDs")
                        })?;
                    if crvs.len() < 2 {
                        return Err(NurbsError::new(
                            "TOO_FEW_CURVES",
                            "AddLoftSrf requires at least 2 curves",
                        ));
                    }
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "AddCylinder" => {
                    let _base = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing base"))?
                        .try_vec3("base")?;
                    let height = args
                        .get(1)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing height"))?
                        .try_f64("height")?;
                    let radius = args
                        .get(2)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing radius"))?
                        .try_f64("radius")?;
                    if height == 0.0 || radius <= 0.0 {
                        return Err(NurbsError::new("INVALID_DIM", "Invalid cylinder dimensions"));
                    }
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "ExtrudeCurveStraight" => {
                    let _crv = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing curve"))?
                        .try_str("curve_id")?;
                    let _start = args
                        .get(1)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing start"))?
                        .try_vec3("start_point")?;
                    let _end = args
                        .get(2)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing end"))?
                        .try_vec3("end_point")?;
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "CapPlanarHoles" => {
                    let id = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing brep"))?
                        .try_str("object_id")?;
                    Ok(Value::Bool(!id.is_empty()))
                }
                "AddPoint" => {
                    let _pt = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing point"))?
                        .try_vec3("point")?;
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                "AddLine" => {
                    let _a = args
                        .first()
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing start"))?
                        .try_vec3("start")?;
                    let _b = args
                        .get(1)
                        .ok_or_else(|| NurbsError::new("MISSING_ARG", "Missing end"))?
                        .try_vec3("end")?;
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
                _ => {
                    self.next_id += 1;
                    Ok(Value::ObjectRef(format!("obj-{}", self.next_id)))
                }
            }
        }
    }

    #[test]
    fn test_01_python_procedural_vase_loft_with_def_kwargs_and_fstrings() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
"""Procedural ribbed vase in Rhino Python."""
import rhinoscriptsyntax as rs
import math

def ring_radius(t, base=12.0, amp=2.5):
    return base + amp * math.sin(t * math.pi)

sections = []
num_rings = 5
height = 40.0
for i in range(num_rings):
    t = i / (num_rings - 1)
    z = t * height
    r = ring_radius(t, amp=3.0)
    crv = rs.AddCircle([0, 0, z], r)
    sections.append(crv)
    print(f"ring {i:02d}: z={z:.1f}, r={r:.2f}")

vase = rs.AddLoftSrf(sections, loft_type=0, closed=False)
rs.CapPlanarHoles(vase)
{"vase": vase, "rings": len(sections)}
"#;
        let out = eval_script(script, &mut env, &mut host).expect("python script should succeed");
        assert_eq!(out.logs.len(), 5);
        assert_eq!(out.logs[0], "ring 00: z=0.0, r=12.00");
        assert_eq!(out.logs[2], "ring 02: z=20.0, r=15.00");
        assert_eq!(out.value.get("vase").and_then(Value::as_str), Some("obj-6"));
        assert_eq!(out.value.get("rings").and_then(Value::as_usize), Some(5));

        let loft_call = host
            .calls
            .iter()
            .find(|c| c.name == "AddLoftSrf")
            .expect("AddLoftSrf called");
        assert_eq!(
            loft_call.kwargs,
            vec![
                ("loft_type".to_owned(), Value::Number(0.0)),
                ("closed".to_owned(), Value::Bool(false)),
            ]
        );
    }

    #[test]
    fn test_02_python_list_comprehensions_and_enumerate_unpacking() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
import rhinoscriptsyntax as rs
from math import cos, sin, pi

n = 8
pts = [[10 * cos(2 * pi * i / n), 10 * sin(2 * pi * i / n), 0] for i in range(n)]
pts.append(pts[0])
poly = rs.AddPolyline(pts)

evens = [i * 10 for i, p in enumerate(pts) if i % 2 == 0 and i < 6]
grid = [[x, y, 0] for x in range(2) for y in range(3) if x != y]
{"poly": poly, "evens": evens, "grid_count": len(grid)}
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(out.value.get("poly").and_then(Value::as_str), Some("obj-1"));
        assert_eq!(
            out.value.get("evens").and_then(Value::as_f64_list),
            Some(vec![0.0, 20.0, 40.0])
        );
        assert_eq!(
            out.value.get("grid_count").and_then(Value::as_usize),
            Some(4)
        );
    }

    #[test]
    fn test_03_python_tuple_unpacking_negative_indexing_and_slicing() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
def endpoints(pts):
    return pts[0], pts[-1]

pts = [(0, 0, 0), (5, 0, 2), (10, 0, 5), (15, 0, 10)]
start, end = endpoints(pts)
x, y, z = end

a, b = 10, 20
a, b = b, a

mid = pts[1:-1]
rev = pts[::-1]
[x, y, z, a, b, len(mid), rev[0][0]]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.as_f64_list(),
            Some(vec![15.0, 0.0, 10.0, 20.0, 10.0, 2.0, 15.0])
        );
    }

    #[test]
    fn test_04_python_wildcard_from_rhinoscriptsyntax_import_star() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
from rhinoscriptsyntax import *

c1 = AddCircle([0, 0, 0], 10)
c2 = AddCircle([0, 0, 25], 6)
srf = AddLoftSrf([c1, c2])
srf
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(out.value, Value::Str("obj-3".to_owned()));
        assert_eq!(host.calls.len(), 3);
        assert_eq!(host.calls[0].name, "AddCircle");
        assert_eq!(host.calls[2].name, "AddLoftSrf");
    }

    #[test]
    fn test_05_python_floor_div_power_precedence_and_chained_comparisons() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
# Test Python math subtleties
p1 = -2 ** 2
p2 = 2 ** 3 ** 2
p3 = 2 ** -2
fd = 17 // 5
neg_mod = (-1) % 8
in_range = 0 <= fd < 5 and not (fd == 99)
label = "ok" if in_range and fd is not None else "bad"
[p1, p2, p3, fd, neg_mod, label]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        let items = out.value.as_list().unwrap();
        assert_eq!(items[0], Value::Number(-4.0));
        assert_eq!(items[1], Value::Number(512.0));
        assert_eq!(items[2], Value::Number(0.25));
        assert_eq!(items[3], Value::Number(3.0));
        assert_eq!(items[4], Value::Number(7.0));
        assert_eq!(items[5], Value::Str("ok".to_owned()));
    }

    #[test]
    fn test_06_python_def_local_scoping_and_list_param_mutation() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
r = 100

def append_local_ring(out_pts, z):
    r = 15  # local variable must NOT overwrite top-level `r = 100`
    out_pts.append([r, 0, z])

pts = []
append_local_ring(pts, 0)
append_local_ring(pts, 10)
[r, len(pts), pts[0][0], pts[1][2]]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.as_f64_list(),
            Some(vec![100.0, 2.0, 15.0, 10.0])
        );
    }

    #[test]
    fn test_07_js_procedural_twisted_tower_c_for_shorthand_and_top_level_return() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
// Procedural twisted polygon tower in Rhino JavaScript
const floors = 6;
const floorHeight = 4.0;
const profiles = [];

for (let f = 0; f < floors; f++) {
  const z = f * floorHeight;
  const twist = (f * Math.PI) / 18;
  const sides = 4;
  const pts = [];
  for (let s = 0; s <= sides; s++) {
    const a = twist + (s * 2 * Math.PI) / sides;
    const rad = 10 - f * 0.5;
    pts.push([rad * Math.cos(a), rad * Math.sin(a), z]);
  }
  const crv = rs.AddPolyline(pts);
  profiles.push(crv);
  console.log(`floor_${f}: ${crv}`);
}

const tower = rs.AddLoftSrf(profiles);
const totalHeight = (floors - 1) * floorHeight;
return { tower, floors, totalHeight };
"#;
        let out = eval_script(script, &mut env, &mut host).expect("JS script should succeed");
        assert_eq!(out.logs.len(), 6);
        assert_eq!(out.logs[0], "floor_0: obj-1");
        assert_eq!(out.logs[5], "floor_5: obj-6");
        assert_eq!(out.value.get("tower").and_then(Value::as_str), Some("obj-7"));
        assert_eq!(out.value.get("floors").and_then(Value::as_usize), Some(6));
        assert_eq!(
            out.value.get("totalHeight").and_then(Value::as_f64),
            Some(20.0)
        );
    }

    #[test]
    fn test_08_js_array_from_arrow_chains_map_filter_reduce() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
const count = 8;
const pts = Array.from({ length: count }, (_, i) => {
  const angle = (i / count) * Math.PI * 2;
  return [Math.cos(angle) * 20, Math.sin(angle) * 20, i * 2];
})
  .filter((pt, idx) => idx % 2 === 0)
  .map(([x, y, z]) => [Math.round(x), Math.round(y), z]);

const zSum = pts.reduce((acc, p) => acc + p[2], 0);
const spline = rs.AddInterpCurve(pts);
return { spline, count: pts.length, zSum };
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(out.value.get("spline").and_then(Value::as_str), Some("obj-1"));
        assert_eq!(out.value.get("count").and_then(Value::as_usize), Some(4));
        // indices 0, 2, 4, 6 -> z = 0 + 4 + 8 + 12 = 24
        assert_eq!(out.value.get("zSum").and_then(Value::as_f64), Some(24.0));
    }

    #[test]
    fn test_09_js_for_of_destructuring_and_contextual_from_ident() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
const segments = [
  [[0, 0, 0], [10, 0, 0]],
  [[10, 0, 0], [10, 10, 0]],
  [[10, 10, 0], [0, 10, 0]],
];

const ids = [];
for (const [from, to] of segments) {
  ids.push(rs.AddLine(from, to));
}

const cfg = { closed: true };
const { closed, cap = 1 } = cfg;
return { ids, closed, cap };
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.get("ids").and_then(Value::as_string_list),
            Some(vec![
                "obj-1".to_owned(),
                "obj-2".to_owned(),
                "obj-3".to_owned()
            ])
        );
        assert_eq!(out.value.get("closed").and_then(Value::as_bool), Some(true));
        assert_eq!(out.value.get("cap").and_then(Value::as_f64), Some(1.0));
    }

    #[test]
    fn test_10_typescript_type_annotations_and_async_await() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        let script = r#"
type Point3D = [number, number, number];
interface PillarOpts {
  radius: number;
  height?: number;
}

async function makePillar(base: Point3D, opts: PillarOpts): Promise<string> {
  const r: number = opts.radius;
  const h: number = opts.height ?? 30;
  const profile = await rs.AddCircle(base, r);
  const endPt: Point3D = [base[0], base[1], base[2] + h];
  return await rs.ExtrudeCurveStraight(profile, base, endPt);
}

const pts: number[][] = [[0, 0, 0], [25, 0, 0]];
const pillars: string[] = [];
for (const pt of pts) {
  pillars.push(await makePillar(pt as Point3D, { radius: 4 }));
}
return pillars;
"#;
        let out = eval_script(script, &mut env, &mut host).expect("TypeScript should succeed");
        assert_eq!(
            out.value.as_string_list(),
            Some(vec!["obj-2".to_owned(), "obj-4".to_owned()])
        );
    }

    #[test]
    fn test_11_js_c_for_continue_executes_update_and_while_break() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
let sum = 0;
for (let i = 0; i < 10; i++) {
  if (i % 2 === 1) continue;
  if (i > 6) break;
  sum += i;
}
let w = 1;
while (w < 100) {
  w *= 2;
  if (w === 32) break;
}
return [sum, w];
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        // 0 + 2 + 4 + 6 = 12, w = 32
        assert_eq!(out.value.as_f64_list(), Some(vec![12.0, 32.0]));
    }

    #[test]
    fn test_12_mixed_comments_and_spread_operators() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
// Leading JS comment
# Leading Python comment
/* Multi-line
   block comment */
const low = [2, 4]; // trailing JS comment with semicolon
const high = [8, 16] // trailing JS comment without semicolon
const allVals = [1, ...low, 6, ...high];
const peak = Math.max(...allVals);
const baseCfg = { units: "mm", tol: 0.001 };
const fullCfg = { ...baseCfg, tol: 0.01, solid: true };
return { peak, count: allVals.length, tol: fullCfg.tol };
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(out.value.get("peak").and_then(Value::as_f64), Some(16.0));
        assert_eq!(out.value.get("count").and_then(Value::as_usize), Some(6));
        assert_eq!(out.value.get("tol").and_then(Value::as_f64), Some(0.01));
    }

    #[test]
    fn test_13_stdlib_object_json_string_and_list_methods() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
const meta = { part: "flange", bolts: 6 };
const keys = Object.keys(meta);
const vals = Object.values(meta);
const jsonText = JSON.stringify({ keys, isArr: Array.isArray(vals) });
const parsed = JSON.parse(jsonText);
const csv = ["x", "y", "z"].join(",");
const pyJoin = "-".join(["a", "b", "c"]);
return { jsonText, parsedIsArr: parsed.isArr, csv, pyJoin };
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.get("jsonText").and_then(Value::as_str),
            Some(r#"{"isArr":true,"keys":["part","bolts"]}"#)
        );
        assert_eq!(
            out.value.get("parsedIsArr").and_then(Value::as_bool),
            Some(true)
        );
        assert_eq!(out.value.get("csv").and_then(Value::as_str), Some("x,y,z"));
        assert_eq!(
            out.value.get("pyJoin").and_then(Value::as_str),
            Some("a-b-c")
        );
    }

    #[test]
    fn test_14_value_coercions_vec3_and_json_roundtrip() {
        let p3 = Value::from([1.5, -2.0, 4.25]);
        assert_eq!(p3.as_vec3(), Some([1.5, -2.0, 4.25]));

        let p2 = Value::List(vec![Value::from(3), Value::from(4)]);
        assert_eq!(p2.as_vec3(), Some([3.0, 4.0, 0.0]));

        let lower_obj = Value::Map(vec![
            ("x".into(), Value::from(10.0)),
            ("y".into(), Value::from(20.0)),
            ("z".into(), Value::from(30.0)),
        ]);
        assert_eq!(lower_obj.as_vec3(), Some([10.0, 20.0, 30.0]));

        let upper_obj = Value::Map(vec![
            ("X".into(), Value::from(7.0)),
            ("Y".into(), Value::from(8.0)),
            ("Z".into(), Value::from(9.0)),
        ]);
        assert_eq!(upper_obj.as_vec3(), Some([7.0, 8.0, 9.0]));

        let obj_2d = Value::Map(vec![
            ("x".into(), Value::from(5.0)),
            ("y".into(), Value::from(6.0)),
        ]);
        assert_eq!(obj_2d.as_vec3(), Some([5.0, 6.0, 0.0]));

        // ObjectRef <-> Str seamless equality & JSON serialization
        let oref = Value::ObjectRef("obj-42".into());
        let sref = Value::Str("obj-42".into());
        assert_eq!(oref, sref);
        assert_eq!(oref.as_str(), Some("obj-42"));
        let j = oref.to_json();
        assert_eq!(j, serde_json::json!("obj-42"));
        assert_eq!(Value::from_json(&j), sref);

        // Coerce booleans for kwargs `cap=1` and `closed=True`
        assert_eq!(Value::from(1).try_bool("cap").unwrap(), true);
        assert_eq!(Value::from(0).try_bool("cap").unwrap(), false);
        assert_eq!(Value::from(true).try_bool("closed").unwrap(), true);
    }

    #[test]
    fn test_15_persistent_script_env_across_bilingual_turns() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();

        // Turn 1: Python defines helper function & base curve
        let turn1_py = r#"
import rhinoscriptsyntax as rs

base_radius = 14.0
def scaled_radius(factor):
    return base_radius * factor

base_crv = rs.AddCircle([0, 0, 0], base_radius)
"#;
        eval_script(turn1_py, &mut env, &mut host).unwrap();
        assert_eq!(env.get("base_crv").and_then(Value::as_str), Some("obj-1"));

        // Turn 2: JavaScript reuses Python's `base_crv`, `base_radius`, and `scaled_radius`!
        let turn2_js = r#"
const topRadius = scaled_radius(0.5);
const topCrv = rs.AddCircle([0, 0, 30], topRadius);
const body = rs.AddLoftSrf([base_crv, topCrv]);
return { body, topRadius };
"#;
        let out2 = eval_script(turn2_js, &mut env, &mut host).unwrap();
        assert_eq!(out2.value.get("body").and_then(Value::as_str), Some("obj-3"));
        assert_eq!(
            out2.value.get("topRadius").and_then(Value::as_f64),
            Some(7.0)
        );

        // Turn 3: Python reads `body` defined by JS `const` in Turn 2!
        let turn3_py = r#"
rs.CapPlanarHoles(body)
"#;
        let out3 = eval_script(turn3_py, &mut env, &mut host).unwrap();
        assert_eq!(out3.value, Value::Bool(true));
    }

    #[test]
    fn test_16_transactional_checkpoint_and_rollback_via_cloned_env() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();

        eval_script("radius = 12\nc1 = rs.AddCircle([0, 0, 0], radius)", &mut env, &mut host)
            .unwrap();

        // Take transactional snapshot before risky turn
        let env_checkpoint = env.clone();
        let host_checkpoint = host.clone();

        let bad_turn = r#"
radius = 999
c2 = rs.AddCircle([0, 0, 10], -5)
"#;
        let err = eval_script(bad_turn, &mut env, &mut host).unwrap_err();
        assert_eq!(err.code, "INVALID_RADIUS");
        assert_eq!(err.line, 3);

        // Rollback cleanly restores exact pre-turn environment & host state
        env = env_checkpoint;
        host = host_checkpoint;

        assert_eq!(env.get("radius").and_then(Value::as_f64), Some(12.0));
        assert!(env.get("c2").is_none());
        assert_eq!(host.calls.len(), 1);
    }

    #[test]
    fn test_17_accurate_line_numbers_on_host_and_runtime_errors() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();

        // Line 1: blank
        // Line 2: comment
        // Line 3: valid circle
        // Line 4: valid variable
        // Line 5: failing host call (`radius = 0`)
        let script = "\n# Build circles\nc1 = rs.AddCircle([0, 0, 0], 10)\nz = 20\nc2 = rs.AddCircle([0, 0, z], 0)\n";
        let err = eval_script(script, &mut env, &mut host).unwrap_err();
        assert_eq!(err.code, "INVALID_RADIUS");
        assert_eq!(err.line, 5);
        assert!(err.hint.as_deref().unwrap_or("").contains("positive radius"));

        // Undefined variable on line 4
        let script2 = "const a = 1;\nconst b = 2;\n// comment\nconst c = a + missingVar;\n";
        let err2 = eval_script(script2, &mut env, &mut host).unwrap_err();
        assert_eq!(err2.code, "UNDEFINED_VARIABLE");
        assert_eq!(err2.line, 4);

        // Division by zero inside multiline block on line 6
        let script3 = "def calc(x):\n    y = x + 1\n    \n    # comment\n    denom = 0\n    return y / denom\ncalc(5)\n";
        let err3 = eval_script(script3, &mut env, &mut host).unwrap_err();
        assert_eq!(err3.code, "ZERO_DIVISION");
        assert_eq!(err3.line, 6);
    }

    #[test]
    fn test_18_accurate_line_number_inside_template_and_fstring() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;

        let py_script = "a = 10\nb = 20\nmsg = f\"sum is {a + unknown_py_var}\"\n";
        let err = eval_script(py_script, &mut env, &mut host).unwrap_err();
        assert_eq!(err.code, "UNDEFINED_VARIABLE");
        assert_eq!(err.line, 3);

        let js_script = "const x = 1;\nconst y = 2;\nconst z = 3;\nconst s = `bad ${x / 0}`;\n";
        let err2 = eval_script(js_script, &mut env, &mut host).unwrap_err();
        assert_eq!(err2.code, "ZERO_DIVISION");
        assert_eq!(err2.line, 4);
    }

    #[test]
    fn test_19_nested_indexing_mutation_and_dict_operations() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
grid = [[1, 2], [3, 4]]
grid[1][0] = 30
grid[0].append(99)

state = {"counts": [10, 20], "meta": {"ok": False}}
state["counts"][1] += 5
state.meta.ok = True

items_flat = []
for k, v in {"a": 1, "b": 2}.items():
    items_flat.append(f"{k}={v}")

[grid[1][0], grid[0][2], state["counts"][1], state.meta.ok, ",".join(items_flat)]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value,
            Value::List(vec![
                Value::Number(30.0),
                Value::Number(99.0),
                Value::Number(25.0),
                Value::Bool(true),
                Value::Str("a=1,b=2".into()),
            ])
        );
    }

    #[test]
    fn test_20_closures_recursion_and_higher_order_functions() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
function makeScaler(factor) {
  let calls = 0;
  return (pt) => {
    calls += 1;
    return [pt[0] * factor, pt[1] * factor, calls];
  };
}

function fib(n) {
  if (n <= 1) return n;
  return fib(n - 1) + fib(n - 2);
}

const scale3 = makeScaler(3);
const p1 = scale3([2, 4]);
const p2 = scale3([5, 1]);
return { p1, p2, fib7: fib(7) };
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.get("p1").and_then(Value::as_f64_list),
            Some(vec![6.0, 12.0, 1.0])
        );
        // Note: `scale3` was returned out of `makeScaler`, so `calls` starts from captured `0`
        assert_eq!(out.value.get("fib7").and_then(Value::as_f64), Some(13.0));
    }

    #[test]
    fn test_21_python_single_line_suites_zip_reversed_and_math_library() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
import math

xs = [1, 2, 3]
ys = [10, 20, 30]
paired = []
for x, y in zip(xs, reversed(ys)):
    if x == 2: paired.append(x * 100 + y); continue
    paired.append(x + y)

deg = round(math.degrees(math.pi / 2))
rad_check = math.isclose(math.hypot(3, 4), 5.0)
sign_neg = math.sign(-42)
[paired, deg, rad_check, sign_neg]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value,
            Value::List(vec![
                Value::List(vec![
                    Value::Number(31.0),
                    Value::Number(220.0),
                    Value::Number(13.0),
                ]),
                Value::Number(90.0),
                Value::Bool(true),
                Value::Number(-1.0),
            ])
        );
    }

    #[test]
    fn test_22_bilingual_mixed_llm_habits_in_single_script() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();
        // LLMs occasionally mix `const` or `Math.PI` or `//` comments into Python-ish code or kwargs into JS calls!
        let script = r#"
import rhinoscriptsyntax as rs
// LLM mixed JS comment and Math.PI with Python range and kwargs!
const count = 4
pts = []
for i in range(count):
    angle = i * Math.PI / 2
    pts.push([Math.round(10 * Math.cos(angle)), Math.round(10 * Math.sin(angle)), 0])

pts.append(pts[0])
crv = rs.AddPolyline(pts, closed=True)
return crv
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(out.value.as_str(), Some("obj-1"));
        assert_eq!(host.calls[0].args.len(), 1);
        assert_eq!(
            host.calls[0].kwargs,
            vec![("closed".to_owned(), Value::Bool(true))]
        );
    }

    #[test]
    fn test_23_python_generator_expressions_and_dict_comprehensions() {
        let mut env = ScriptEnv::new();
        let mut host = NullHost;
        let script = r#"
pts = [[0, 0, 5], [10, 0, 25], [20, 0, 15]]
max_z = max(p[2] for p in pts)
sum_sq = sum(x * x for x in range(1, 5))
ring_map = {f"r_{i}": p[2] * 2 for i, p in enumerate(pts) if p[2] >= 10}
pair_map = {k: v + 1 for k, v in [["a", 10], ["b", 20]]}
[max_z, sum_sq, ring_map["r_1"], ring_map["r_2"], pair_map["b"]]
"#;
        let out = eval_script(script, &mut env, &mut host).unwrap();
        assert_eq!(
            out.value.as_f64_list(),
            Some(vec![25.0, 30.0, 50.0, 30.0, 21.0])
        );
    }

    #[test]
    fn test_24_try_except_try_catch_typeof_and_isinstance() {
        let mut env = ScriptEnv::new();
        let mut host = MockRhinoHost::default();

        let py_script = r#"
import rhinoscriptsyntax as rs

try:
    bad = rs.AddCircle([0, 0, 0], -3)
except Exception as err:
    fallback = rs.AddCircle([0, 0, 0], 8)

[fallback, isinstance(fallback, str), isinstance([1, 2], (list, tuple))]
"#;
        let py_out = eval_script(py_script, &mut env, &mut host).unwrap();
        assert_eq!(
            py_out.value,
            Value::List(vec![
                Value::ObjectRef("obj-1".into()),
                Value::Bool(true),
                Value::Bool(true),
            ])
        );

        let js_script = r#"
let recovered = null;
try {
  throw new Error("fillet radius too large");
} catch (e) {
  recovered = typeof e === "string" && typeof undeclaredThing === "undefined";
}
return recovered;
"#;
        let js_out = eval_script(js_script, &mut env, &mut host).unwrap();
        assert_eq!(js_out.value, Value::Bool(true));
    }
}
