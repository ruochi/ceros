use std::f64::consts::PI;

use ceros_brep::{RelationKind, StepUnit, ViewKind};
use ceros_lang::{Document, Session};
use serde_json::json;

#[test]
fn test_curves_full_suite() {
    let mut s = Session::new();
    let res = s.run_script(
        r#"
const l = rs.addLine([0, 0, 0], [3, 4, 0]);
const dom = rs.curveDomain(l);
const len = rs.curveLength(l);
const mid = rs.evaluateCurve(l, 2.5);

const poly = rs.addPolyline([[0, 0], [1, 0], [1, 1], [0, 1]]);
const c3 = rs.addCurve([[0, 0, 0], [1, 1, 0], [2, -1, 0], [3, 0, 0], [4, 1, 0]]);
const c_low = rs.addCurve([[0, 0, 0], [1, 1, 0], [2, 0, 0]]);

const circ = rs.addCircle([1, 2, 3], 2);
const circ3 = rs.addCircle3Pt([1, 0, 0], [0, 2, 1], [-1, 0.5, 2]);
const arc = rs.addArc(rs.worldXYPlane(), 3, 90);
const arc3 = rs.addArc3Pt([2, 0, 0], [-2, 0, 0], [0, 2, 0]);
const ell = rs.addEllipse(rs.worldXYPlane(), 4, 2);
const rect = rs.addRectangle([0, 0, 0], 10, 5);

const interp_chord = rs.addInterpCurve([[0, 0, 0], [3, 4, 0], [6, 0, 0], [9, 4, 2]], 3, 1);
const nurbs_c = rs.addNurbsCurve([[0, 0, 0], [1, 1, 0], [2, 1, 0], [3, 0, 0]], [0, 0, 0, 1, 1, 1], 3, [1, 2, 2, 1]);
const cpoly = rs.addControlPolygon(nurbs_c);

const divLine = rs.divideCurve(rs.addLine([0, 0, 0], [10, 0, 0]), 5);
const divCirc = rs.divideCurve(rs.addCircle([0, 0, 0], 1), 8);

const rev = rs.addCurve([[0, 0, 0], [1, 2, 0], [3, 2, 0], [4, 0, 0]]);
rs.reverseCurve(rev);

const trimSrc = rs.addCircle([0, 0, 0], 2);
const trimmed = rs.trimCurve(trimSrc, [0.4, 2.9]);

return {
  dom,
  len,
  mid,
  polyDom: rs.curveDomain(poly),
  c3Deg: rs.curveDegree(c3),
  cLowDeg: rs.curveDegree(c_low),
  circLen: rs.curveLength(circ),
  circClosed: rs.isCurveClosed(circ),
  circStart: rs.curveStartPoint(circ),
  circ3Close: rs.distance(rs.evaluateCurve(circ3, rs.curveClosestPoint(circ3, [0, 2, 1])), [0, 2, 1]),
  arcEnd: rs.curveEndPoint(arc),
  arc3Mid: rs.curveMidPoint(arc3),
  ellClosed: rs.isCurveClosed(ell),
  rectClosed: rs.isCurveClosed(rect),
  interpEndDom: rs.curveDomain(interp_chord)[1],
  nurbsKnots: rs.curveKnots(nurbs_c),
  nurbsWeights: rs.curveWeights(nurbs_c),
  cpolyCount: rs.curvePointCount(cpoly),
  divLineCount: divLine.length,
  divCircCount: divCirc.length,
  revStart: rs.curveStartPoint(rev),
  trimSrcDeleted: !rs.isObject(trimSrc),
  trimmedExists: rs.isCurve(trimmed),
};
"#,
        false,
    );
    assert!(res.ok, "curve suite failed: {:?}", res.error);
    let v = res.value.unwrap();
    assert_eq!(v["dom"], json!([0, 5]));
    assert!((v["len"].as_f64().unwrap() - 5.0).abs() < 1e-10);
    assert_eq!(v["mid"], json!([1.5, 2, 0]));
    assert_eq!(v["polyDom"], json!([0, 3]));
    assert_eq!(v["c3Deg"], json!(3));
    assert_eq!(v["cLowDeg"], json!(2));
    assert!((v["circLen"].as_f64().unwrap() - 4.0 * PI).abs() < 1e-6);
    assert_eq!(v["circClosed"], json!(true));
    assert_eq!(v["circStart"], json!([3, 2, 3]));
    assert!(v["circ3Close"].as_f64().unwrap() < 1e-8);
    assert!((v["arcEnd"][1].as_f64().unwrap() - 3.0).abs() < 1e-9);
    assert!((v["arc3Mid"][1].as_f64().unwrap() - 2.0).abs() < 1e-7);
    assert_eq!(v["ellClosed"], json!(true));
    assert_eq!(v["rectClosed"], json!(true));
    assert_eq!(v["nurbsKnots"], json!([0, 0, 0, 1, 1, 1]));
    assert_eq!(v["nurbsWeights"], json!([1, 2, 2, 1]));
    assert_eq!(v["cpolyCount"], json!(4));
    assert_eq!(v["divLineCount"], json!(6));
    assert_eq!(v["divCircCount"], json!(8));
    assert_eq!(v["revStart"], json!([4, 0, 0]));
    assert_eq!(v["trimSrcDeleted"], json!(true));
    assert_eq!(v["trimmedExists"], json!(true));
}

#[test]
fn test_surfaces_and_primitives_suite() {
    let mut s = Session::new();
    let res = s.run_script(
        r#"
import rhinoscriptsyntax as rs
import math

# Loft & Revolve
rings = [rs.AddCircle([0, 0, z], 4.0 - 0.5 * i) for i, z in enumerate([0, 3, 6])]
loft_srf = rs.AddLoftSrf(rings)[0]
straight_loft = rs.AddLoftSrf(rings, loft_type=2)[0]

profile = rs.AddInterpCurve([[1, 0, 0], [2, 0, 1.5], [1.2, 0, 3], [1.6, 0, 4.5]])
rev_srf = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]], 0, 90)

# Extrusions, Sweep1, Pipe
c = rs.AddCircle([0, 0, 0], 1.0)
ext_s = rs.ExtrudeCurveStraight(c, [0, 0, 0], [0, 0, 4])
ext_p = rs.ExtrudeCurvePoint(c, [0, 0, 2])
path = rs.AddLine([0, 0, 0], [0, 3, 3])
ext_c = rs.ExtrudeCurve(c, path)

rail = rs.AddArc(rs.WorldXYPlane(), 10, 90)
start_pt = rs.CurveStartPoint(rail)
shape = rs.AddCircle(rs.PlaneFromNormal(start_pt, rs.CurveTangent(rail, 0)), 1.0)
swept = rs.AddSweep1(rail, shape)[0]

pipe_rail = rs.AddLine([0, 0, 0], [0, 0, 6])
capped_pipe = rs.AddPipe(pipe_rail, 0, 1.0, 0, 1)[0]

# Primitives & NURBS surface
sph = rs.AddSphere([1, 1, 1], 2.0)
cyl = rs.AddCylinder([0, 0, 0], 5.0, 1.0)
cone_h = rs.AddCone(rs.WorldXYPlane(), 4.0, 2.0)
cone_pts = rs.AddCone([0, 0, 0], [0, 0, 5], 1.0, False)
tor = rs.AddTorus([0, 0, 0], 3.0, 1.0)
box_shorthand = rs.AddBox([0, 0, 0], 2.0, 3.0, 4.0)
box_bounds = rs.AddBox([-1, -1, 0], [1, 1, 2])
srf4 = rs.AddSrfPt([[0, 0, 0], [2, 0, 0], [2, 2, 0], [0, 2, 0]])
pl_srf = rs.AddPlaneSurface(rs.WorldXYPlane(), 5.0, 3.0)

pts_grid = []
for i in range(4):
    for j in range(3):
        pts_grid.append([i, j, (i - 1.5) * (j - 1)])
nurbs_srf = rs.AddNurbsSurface([4, 3], pts_grid, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [3, 2])

{
    "straight_deg_v": rs.SurfaceDegree(straight_loft, 1),
    "rev_dom_v": rs.SurfaceDomain(rev_srf, 1)[1],
    "pipe_solid": rs.IsObjectSolid(capped_pipe),
    "cyl_solid": rs.IsPolysurfaceClosed(cyl),
    "cone_solid": rs.IsObjectSolid(cone_h),
    "cone_pts_is_srf": rs.IsSurface(cone_pts),
    "box_vol": rs.SurfaceVolume(box_shorthand)[0],
    "box_bounds_vol": rs.SurfaceVolume(box_bounds)[0],
    "sph_vol": rs.SurfaceVolume(sph)[0],
    "tor_vol": rs.SurfaceVolume(tor)[0],
    "srf4_area": rs.SurfaceArea(srf4)[0],
    "pl_area": rs.SurfaceArea(pl_srf)[0],
    "nurbs_pc": rs.SurfacePointCount(nurbs_srf),
    "loft_exists": rs.IsSurface(loft_srf),
    "swept_exists": rs.IsSurface(swept),
    "ext_s_pt": rs.EvaluateSurface(ext_s, 0, 1),
    "ext_p_pt": rs.EvaluateSurface(ext_p, 0.5, 1),
    "ext_c_exists": rs.IsSurface(ext_c),
}
"#,
        false,
    );
    assert!(res.ok, "surfaces suite failed: {:?}", res.error);
    let v = res.value.unwrap();
    assert_eq!(v["straight_deg_v"], json!(1));
    assert!((v["rev_dom_v"].as_f64().unwrap() - PI / 2.0).abs() < 1e-9);
    assert_eq!(v["pipe_solid"], json!(true));
    assert_eq!(v["cyl_solid"], json!(true));
    assert_eq!(v["cone_solid"], json!(true));
    assert_eq!(v["cone_pts_is_srf"], json!(true));
    assert!((v["box_vol"].as_f64().unwrap() - 24.0).abs() < 1e-6);
    assert!((v["box_bounds_vol"].as_f64().unwrap() - 8.0).abs() < 1e-6);
    assert!((v["sph_vol"].as_f64().unwrap() - (4.0 / 3.0) * PI * 8.0).abs() < 1e-2);
    assert!((v["tor_vol"].as_f64().unwrap() - 2.0 * PI * PI * 3.0 * 1.0).abs() < 1e-2);
    assert!((v["srf4_area"].as_f64().unwrap() - 4.0).abs() < 1e-6);
    assert!((v["pl_area"].as_f64().unwrap() - 15.0).abs() < 1e-6);
    assert_eq!(v["nurbs_pc"], json!([4, 3]));
    assert_eq!(v["ext_s_pt"], json!([1, 0, 4]));
    assert_eq!(v["ext_p_pt"], json!([0, 0, 2]));
}

#[test]
fn test_booleans_caps_planar_split_trim_and_offsets() {
    let mut s = Session::new();
    let res = s.run_script(
        r#"
// 1. Extrude + CapPlanarHoles preserves ID
const c = rs.addCircle([0, 0, 0], 5);
const tube = rs.extrudeCurveStraight(c, [0, 0, 0], [0, 0, 10]);
rs.objectName(tube, "capped_cyl");
const cappedOk = rs.capPlanarHoles(tube);

// 2. 2-arg BooleanUnion shorthand + BooleanDifference + BooleanIntersection
const b1 = rs.addBox([0, 0, 0], 10, 10, 10);
const b2 = rs.addBox([5, 0, 0], 10, 10, 10);
const united = rs.booleanUnion(b1, b2)[0];
const cutter = rs.addBox([2, 2, -1], 4, 6, 12);
const drilled = rs.booleanDifference(united, cutter)[0];

const i1 = rs.addBox([0, 0, 0], 6, 6, 6);
const i2 = rs.addBox([3, 3, 3], 6, 6, 6);
const common = rs.booleanIntersection(i1, i2)[0];

// 3. AddPlanarSrf with inner circular hole
const outerRect = rs.addRectangle([-10, -10, 0], 20, 20);
const innerHole = rs.addCircle([0, 0, 0], 3);
const planarRing = rs.addPlanarSrf([outerRect, innerHole])[0];

// 4. TrimBrep with plane + SplitBrep + Explode + Join
const tallBox = rs.addBox([0, 0, 0], 4, 4, 10);
const cutPlane = rs.planeFromNormal([0, 0, 6], [0, 0, 1]);
rs.trimBrep(tallBox, cutPlane);

const exploded = rs.explodePolysurfaces(tallBox, false);
const rejoined = rs.joinSurfaces(exploded, true);

// 5. OffsetCurve & 3-arg OffsetSurface shorthand
const sq = rs.addRectangle([0, 0, 0], 10, 10);
const sqOut = rs.offsetCurve(sq, [-5, -5, 0], 2.0)[0];
const patch = rs.addPlaneSurface([0, 0, 0], 8, 8);
const slab = rs.offsetSurface(patch, 2.5, true);

return {
  cappedOk,
  tubeIsPoly: rs.isPolysurface(tube),
  tubeSolid: rs.isObjectSolid("capped_cyl"),
  unitedMinusHoleVol: rs.surfaceVolume(drilled)[0],
  commonVol: rs.surfaceVolume(common)[0],
  ringTrimmed: rs.isSurfaceTrimmed(planarRing),
  ringArea: rs.surfaceArea(planarRing)[0],
  trimmedBoxTopZ: rs.boundingBox(tallBox)[6][2],
  rejoinedFaces: exploded.length,
  rejoinedExists: rs.isPolysurface(rejoined),
  sqOutArea: rs.curveArea(sqOut)[0],
  slabVol: rs.surfaceVolume(slab)[0],
};
"#,
        false,
    );
    assert!(res.ok, "boolean/offset suite failed: {:?}", res.error);
    let v = res.value.unwrap();
    assert_eq!(v["cappedOk"], json!(true));
    assert_eq!(v["tubeIsPoly"], json!(true));
    assert_eq!(v["tubeSolid"], json!(true));
    // 15*10*10 - 4*6*10 = 1500 - 240 = 1260
    assert!((v["unitedMinusHoleVol"].as_f64().unwrap() - 1260.0).abs() < 1e-3);
    // 3*3*3 = 27
    assert!((v["commonVol"].as_f64().unwrap() - 27.0).abs() < 1e-4);
    assert_eq!(v["ringTrimmed"], json!(true));
    assert!((v["ringArea"].as_f64().unwrap() - (400.0 - PI * 9.0)).abs() < 0.2);
    assert!((v["trimmedBoxTopZ"].as_f64().unwrap() - 6.0).abs() < 1e-3);
    assert_eq!(v["rejoinedFaces"], json!(5));
    assert_eq!(v["rejoinedExists"], json!(true));
    // 10x10 offset outward by 2 -> 14x14 = 196
    assert!((v["sqOutArea"].as_f64().unwrap() - 196.0).abs() < 1e-3);
    // 8x8 thickened by 2.5 -> 160
    assert!((v["slabVol"].as_f64().unwrap() - 160.0).abs() < 1e-3);
}

#[test]
fn test_fillets_transforms_placement_vectors_and_analysis() {
    let mut s = Session::new();
    let res = s.run_script(
        r#"
import rhinoscriptsyntax as rs

# 2D curve fillet
l1 = rs.AddLine([10, 0, 0], [0, 0, 0])
l2 = rs.AddLine([0, 0, 0], [0, 10, 0])
f_arc = rs.AddFilletCurve(l1, l2, 2.0)
f_pts = rs.CurveFilletPoints(l1, l2, 2.0)

# 3D solid edge fillets (by point list AND semantic selector)
b_pt = rs.AddBox([0, 0, 0], 4, 4, 4)
edges_dup = rs.DuplicateEdgeCurves(b_pt)
rs.FilletEdges(b_pt, [[2, 0, 4], [4, 2, 4]], 0.5)

cyl = rs.AddCylinder([20, 0, 0], 6, 3)
rs.FilletEdges(cyl, "top_rim", 0.6)

# Transforms & Relational Placement (`PlaceOn`, `AlignObjects`)
pedestal = rs.AddBox([0, 0, 0], 20, 20, 5)
statue = rs.AddCylinder([50, -30, 12], 10, 4)
rs.PlaceOn(statue, pedestal, "top")

side_block = rs.AddBox([100, 100, 100], 4, 4, 4)
rs.PlaceOn(side_block, pedestal, "right", offset=2.0)

marker = rs.AddSphere([99, 88, 50], 1.5)
rs.AlignObjects(marker, pedestal, "xy")

# Move / Rotate / Scale / Mirror / Copy / Matrix Transform
seg = rs.AddLine([1, 0, 0], [2, 0, 0])
rs.MoveObject(seg, [0, 0, 1])
rs.RotateObject(seg, [0, 0, 0], 90)
rs.ScaleObject(seg, [0, 0, 0], 2.0)
rs.MirrorObject(seg, [0, 0, 0], [1, 0, 0])
seg_copy = rs.CopyObject(seg, [10, 0, 0])
rs.TransformObject(seg_copy, [
    [1, 0, 0, 5],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
])

# Analysis & Vectors
vc = rs.VectorCreate([5, 0, 0], [2, 0, 0])
vr = rs.VectorRotate([1, 0, 0], 90, [0, 0, 1])
p_lerp = rs.PointInterpolate([0, 0, 0], [10, 20, 30], 0.25)
curv = rs.CurveCurvature(f_arc, rs.CurveDomain(f_arc)[0])
s_curv = rs.SurfaceCurvature(marker, [0.5, 0.5])
bcp = rs.BrepClosestPoint(pedestal, [10, 10, 9])
dist_statue_ped = rs.ObjectDistance(statue, pedestal)[0]
dist_side_ped = rs.ObjectDistance(side_block, pedestal)[0]

{
    "fillet_r": curv[3],
    "f_center": f_pts[2],
    "dup_count": len(edges_dup),
    "b_pt_solid": rs.IsObjectSolid(b_pt),
    "cyl_solid": rs.IsObjectSolid(cyl),
    "statue_min_z": rs.BoundingBox(statue)[0][2],
    "statue_center_xy": rs.SurfaceVolumeCentroid(statue)[0],
    "dist_statue_ped": dist_statue_ped,
    "dist_side_ped": dist_side_ped,
    "marker_center": rs.SurfaceVolumeCentroid(marker)[0],
    "seg_end": rs.CurveEndPoint(seg),
    "seg_copy_end": rs.CurveEndPoint(seg_copy),
    "vc": vc,
    "vr_y": vr[1],
    "p_lerp": p_lerp,
    "s_curv_k1": abs(s_curv[2]),
    "bcp_pt": bcp[0],
}
"#,
        false,
    );
    assert!(res.ok, "fillet/transform/analysis failed: {:?}", res.error);
    let v = res.value.unwrap();
    assert!((v["fillet_r"].as_f64().unwrap() - 2.0).abs() < 1e-6);
    assert_eq!(v["f_center"], json!([2, 2, 0]));
    assert_eq!(v["dup_count"], json!(12));
    assert_eq!(v["b_pt_solid"], json!(true));
    assert_eq!(v["cyl_solid"], json!(true));
    assert!((v["statue_min_z"].as_f64().unwrap() - 5.0).abs() < 1e-4);
    assert!((v["statue_center_xy"][0].as_f64().unwrap() - 10.0).abs() < 1e-3);
    assert!((v["statue_center_xy"][1].as_f64().unwrap() - 10.0).abs() < 1e-3);
    assert!(v["dist_statue_ped"].as_f64().unwrap() < 1e-4);
    assert!((v["dist_side_ped"].as_f64().unwrap() - 2.0).abs() < 1e-3);
    assert!((v["marker_center"][0].as_f64().unwrap() - 10.0).abs() < 1e-3);
    assert!((v["marker_center"][1].as_f64().unwrap() - 10.0).abs() < 1e-3);
    let assert_pt_near = |actual: &serde_json::Value, expected: [f64; 3]| {
        let arr = actual.as_array().expect("expected 3D point array");
        for k in 0..3 {
            assert!(
                (arr[k].as_f64().unwrap() - expected[k]).abs() < 1e-9,
                "coord {k} mismatch: got {actual}, expected {expected:?}"
            );
        }
    };
    assert_pt_near(&v["seg_end"], [0.0, -4.0, 2.0]);
    assert_pt_near(&v["seg_copy_end"], [15.0, -4.0, 2.0]);
    assert_eq!(v["vc"], json!([3, 0, 0]));
    assert!((v["vr_y"].as_f64().unwrap() - 1.0).abs() < 1e-9);
    assert_eq!(v["p_lerp"], json!([2.5, 5, 7.5]));
    assert!((v["s_curv_k1"].as_f64().unwrap() - (1.0 / 1.5)).abs() < 1e-4);
    assert_eq!(v["bcp_pt"], json!([10, 10, 5]));
}

#[test]
fn test_session_transactions_auto_rollback_checkpoints_and_undo() {
    let mut s = Session::new();

    // Turn 1: create named line
    let r1 = s.run_script(
        r#"
const c = rs.addLine([0, 0, 0], [3, 0, 0]);
rs.objectName(c, "edge");
globalCount = 1;
return c;
"#,
        false,
    );
    assert!(r1.ok);
    assert!(!r1.rolled_back);
    assert_eq!(r1.created, vec!["obj-1"]);
    assert_eq!(r1.value, Some(json!("obj-1")));

    // Document queries by name
    let listed = s.doc.list_objects();
    assert_eq!(listed.len(), 1);
    assert_eq!(listed[0]["name"], json!("edge"));
    assert_eq!(listed[0]["length"], json!(3));

    let inspected = s.doc.inspect_object("edge").unwrap();
    assert_eq!(inspected["start"], json!([0, 0, 0]));
    assert_eq!(inspected["end"], json!([3, 0, 0]));
    assert!(s.doc.inspect_object("missing").is_err());

    // Save named checkpoint `"v1"`
    s.checkpoint("v1");
    assert_eq!(s.checkpoints(), vec!["v1".to_string()]);

    // Turn 2: failing turn that creates a new object AND mutates globals BEFORE throwing a NurbsError on line 4!
    let r_fail = s.run_script(
        "globalCount = 999;\nconst temp = rs.addCircle([0, 0, 0], 5);\n// invalid loft argument on line 4\nrs.addLoftSrf(\"nope\");\n",
        false,
    );
    assert!(!r_fail.ok);
    assert!(r_fail.rolled_back);
    let err = r_fail.error.expect("error info present");
    assert_eq!(err.code, "BAD_CURVES");
    assert_eq!(err.line, Some(4));

    // Verify automatic rollback restored BOTH `s.doc` (no `temp` circle!) and `s.env` (`globalCount == 1`)!
    assert_eq!(s.doc.all_objects().len(), 1);
    assert_eq!(s.env.get("globalCount").and_then(|v| v.as_f64()), Some(1.0));

    // Turn 3: valid turn adding a box and deleting `"edge"`
    let r3 = s.run_script(
        r#"
rs.deleteObject("edge");
const b = rs.addBox([0, 0, 0], 10, 10, 10);
globalCount = 2;
return b;
"#,
        false,
    );
    assert!(r3.ok);
    assert_eq!(r3.created, vec!["obj-2"]);
    assert_eq!(r3.deleted, vec!["obj-1"]);
    assert_eq!(s.doc.all_objects().len(), 1);

    // Undo Turn 3 -> restores `"edge"` and `globalCount == 1`!
    assert!(s.undo());
    assert_eq!(s.doc.all_objects().len(), 1);
    assert_eq!(s.doc.all_objects()[0].id(), "obj-1");
    assert_eq!(s.env.get("globalCount").and_then(|v| v.as_f64()), Some(1.0));

    // Add more turns, then rollback to named checkpoint `"v1"`
    assert!(s.run_script("rs.addSphere([0, 0, 0], 4)", false).ok);
    assert_eq!(s.doc.all_objects().len(), 2);
    s.rollback("v1").unwrap();
    assert_eq!(s.doc.all_objects().len(), 1);
    assert!(s.rollback("nonexistent_tag").is_err());

    // Test 32-step undo cap
    for i in 0..40 {
        let rr = s.run_script(&format!("step_var = {i}"), false);
        assert!(rr.ok);
    }
    assert_eq!(s.undo_depth(), 32);

    // `reset_first = true` clears previous objects before running
    let r_reset = s.run_script("return rs.allObjects().length;", true);
    assert!(r_reset.ok);
    assert_eq!(r_reset.value, Some(json!(0)));
}

#[test]
fn test_example_vase_py_end_to_end() {
    let code = include_str!("../../../examples/vase.py");
    let mut s = Session::new();
    let res = s.run_script(code, true);
    assert!(res.ok, "examples/vase.py failed: {:?}", res.error);
    assert_eq!(s.doc.all_objects().len(), 2);

    let lint = s.doc.lint();
    assert!(lint.ok, "vase.py lint failed: {lint:?}");
    assert_eq!(lint.error_count, 0);
    assert_eq!(lint.objects.len(), 2);
    assert!(lint.objects.iter().all(|o| o.status == "CLOSED_SOLID"));
    assert_eq!(lint.relations.len(), 1);
    assert!(
        matches!(
            lint.relations[0].relation,
            RelationKind::Contact | RelationKind::NearGap
        ),
        "unexpected vase relation: {:?}",
        lint.relations[0]
    );

    let vase_info = s.doc.inspect_object("vase_body").unwrap();
    assert_eq!(vase_info["measure"]["closed"], json!(true));
    assert!(vase_info["measure"]["volume"].as_f64().unwrap() > 1000.0);
}

#[test]
fn test_example_flange_js_end_to_end_with_step_png_and_svg() {
    let code = include_str!("../../../examples/flange.js");
    let mut s = Session::new();
    let res = s.run_script(code, true);
    assert!(res.ok, "examples/flange.js failed: {:?}", res.error);
    assert_eq!(s.doc.all_objects().len(), 1);

    let val = res.value.expect("flange.js returns { part, volume_mm3 }");
    let vol = val["volume_mm3"].as_f64().unwrap();
    assert!(vol > 40_000.0, "unexpected flange volume: {vol}");

    let lint = s.doc.lint();
    assert!(lint.ok, "flange.js lint failed: {lint:?}");
    assert_eq!(lint.objects[0].status, "CLOSED_SOLID");
    assert_eq!(lint.objects[0].name.as_deref(), Some("machined_flange"));

    // STEP AP214 export
    let (step_text, step_warnings) = s
        .doc
        .export_step(StepUnit::Mm, Some("machined_flange"), None)
        .unwrap();
    assert!(step_warnings.is_empty(), "STEP warnings: {step_warnings:?}");
    assert!(step_text.starts_with("ISO-10303-21;"));
    assert!(step_text.contains("MANIFOLD_SOLID_BREP('machined_flange'"));

    // Studio PNG render
    let png = s
        .doc
        .render_png(ViewKind::Perspective, 320, 240, None)
        .unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert!(png.len() > 1000);

    // 4-view Blueprint SVG
    let svg = s.doc.draw_svg(None, None).unwrap();
    assert!(svg.contains("<svg"));
    assert!(svg.contains("FRONT VIEW"));
}

#[test]
fn test_example_mug_assembly_py_end_to_end_with_contact_and_mesh_exports() {
    let code = include_str!("../../../examples/mug_assembly.py");
    let mut s = Session::new();
    let res = s.run_script(code, true);
    assert!(res.ok, "examples/mug_assembly.py failed: {:?}", res.error);
    assert_eq!(s.doc.all_objects().len(), 2);

    let lint = s.doc.lint();
    assert!(lint.ok, "mug_assembly.py lint failed: {lint:?}");
    assert_eq!(lint.error_count, 0);
    assert_eq!(lint.objects.len(), 2);
    assert!(lint.objects.iter().all(|o| o.status == "CLOSED_SOLID"));
    assert_eq!(lint.relations.len(), 1);
    assert!(
        matches!(
            lint.relations[0].relation,
            RelationKind::Contact | RelationKind::NearGap
        ),
        "unexpected vase relation: {:?}",
        lint.relations[0]
    );
    assert!(lint.relations[0].distance <= 0.01);

    let dist_info = s.doc.measure_distance("coaster", "ceramic_mug").unwrap();
    assert!(dist_info["distance"].as_f64().unwrap() <= 0.01);

    // Mesh & ON_Brep JSON exporters
    let glb = s.doc.export_glb(StepUnit::Mm, None).unwrap();
    assert_eq!(&glb[0..4], b"glTF");

    let stl = s.doc.export_stl(None).unwrap();
    assert!(stl.len() > 84);

    let obj = s.doc.export_obj(None).unwrap();
    assert!(obj.contains("\nv ") && obj.contains("\nf "));

    let brep_json = s.doc.export_on_brep_json(None).unwrap();
    assert_eq!(brep_json["objects"].as_array().unwrap().len(), 2);

    let doc_roundtrip: Document =
        serde_json::from_str(&serde_json::to_string(&s.doc).unwrap()).unwrap();
    assert_eq!(doc_roundtrip.all_objects().len(), 2);
}

#[test]
fn test_crease_splitting_extruded_polylines_with_vertical_and_concave_fillets() {
    let mut s = Session::new();

    // 1. Extruded AddRectangle splits into 4 planar walls -> CapPlanarHoles -> 12 edges -> FilletEdges("vertical")
    let res1 = s.run_script(
        r#"
import rhinoscriptsyntax as rs
rect = rs.AddRectangle([0, 0, 0], 30, 20)
box_srf = rs.ExtrudeCurveStraight(rect, [0, 0, 0], [0, 0, 15])
rs.DeleteObject(rect)
rs.CapPlanarHoles(box_srf)
rs.FilletEdges(box_srf, "vertical", 3.0)
return rs.SurfaceVolume(box_srf)[0]
"#,
        true,
    );
    assert!(res1.ok, "extruded rectangle fillet failed: {:?}", res1.error);
    let vol1 = res1.value.unwrap().as_f64().unwrap();
    let expected1 = 30.0 * 20.0 * 15.0 - 4.0 * (1.0 - std::f64::consts::PI / 4.0) * 9.0 * 15.0;
    assert!(
        (vol1 - expected1).abs() < 1.0,
        "expected {expected1}, got {vol1}"
    );

    // 2. Extruded L-bracket polyline -> CapPlanarHoles -> FilletEdges("concave", 4.0) -> BooleanDifference hole
    let res2 = s.run_script(
        r#"
import rhinoscriptsyntax as rs
pts = [[0,0,0], [45,0,0], [45,0,8], [8,0,8], [8,0,40], [0,0,40], [0,0,0]]
prof = rs.AddPolyline(pts)
body = rs.ExtrudeCurveStraight(prof, [0,0,0], [0,30,0])
rs.DeleteObject(prof)
rs.CapPlanarHoles(body)
rs.FilletEdges(body, "concave", 4.0)
h1 = rs.AddCylinder([30, 15, -2], 14, 4.5)
body = rs.BooleanDifference(body, h1)[0]
return {"closed": rs.IsPolysurfaceClosed(body), "vol": rs.SurfaceVolume(body)[0]}
"#,
        true,
    );
    assert!(res2.ok, "L-bracket concave fillet failed: {:?}", res2.error);
    let v2 = res2.value.unwrap();
    assert_eq!(v2["closed"], true);
    assert!(v2["vol"].as_f64().unwrap() > 17500.0);
}

#[test]
fn test_coplanar_cylinder_on_box_contact_lint_and_extended_rhino_helpers() {
    let mut s = Session::new();

    // 1. Exact analytical z = 10.0 flush cylinder-on-box contact must classify as Contact, NOT Intersecting
    let res_lint = s.run_script(
        r#"
import rhinoscriptsyntax as rs
base = rs.AddBox([0, 0, 0], 40, 40, 10)
pin = rs.AddCylinder([20, 20, 10], 25, 5)
clash = rs.AddBox([2, 2, 7], 8, 8, 12)
floating = rs.AddCylinder([32, 32, 10.4], 3, 4)
"#,
        true,
    );
    assert!(res_lint.ok);
    let lint = s.doc.lint();
    let rel = |a: &str, b: &str| {
        lint.relations
            .iter()
            .find(|r| r.a == a && r.b == b)
            .unwrap()
            .relation
    };
    assert_eq!(rel("obj-1", "obj-2"), RelationKind::Contact);
    assert_eq!(rel("obj-1", "obj-3"), RelationKind::Intersecting);
    assert_eq!(rel("obj-1", "obj-4"), RelationKind::NearGap);

    // 2. Zero-shot Rhino curve/point/plane helpers
    let res_helpers = s.run_script(
        r#"
import rhinoscriptsyntax as rs
p0 = rs.AddPoint(0, 0, 0)
p1 = rs.AddPoint([20, 0, 0])
p2 = rs.Coerce3dPoint([20, 15, 0])
p3 = [0, 15, 0]
l1 = rs.AddLine(p0, p1)
l2 = rs.AddLine(p1, p2)
l3 = rs.AddLine(p2, p3)
joined = rs.JoinCurves([l1, l2, l3], delete_input=True)[0]
closed = rs.CloseCurve(joined)
planar = rs.IsCurvePlanar(closed)
segs = rs.ExplodeCurves(closed, delete_input=False)
srf = rs.AddPlanarSrf(closed)[0]
borders = rs.DuplicateSurfaceBorder(srf)

pl = rs.RotatePlane(rs.WorldXYPlane(), 45, [1, 0, 0])
pl = rs.MovePlane(pl, [5, 10, 15])
tilted_circle = rs.AddCircle(pl, 8)
return {
    "planar": planar,
    "segs": len(segs),
    "borders": len(borders),
    "circle_len": rs.CurveLength(tilted_circle),
    "pt_coords": rs.PointCoordinates(p1),
}
"#,
        true,
    );
    assert!(
        res_helpers.ok,
        "extended Rhino helpers failed: {:?}",
        res_helpers.error
    );
    let val = res_helpers.value.unwrap();
    assert_eq!(val["planar"], true);
    assert_eq!(val["segs"], 4);
    assert_eq!(val["borders"], 1);
    assert!((val["circle_len"].as_f64().unwrap() - 16.0 * std::f64::consts::PI).abs() < 1e-3);
}
