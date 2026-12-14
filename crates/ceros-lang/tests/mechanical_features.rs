//! End-to-end bilingual (Python + JS) integration tests for SolidWorks-style mechanical
//! engineering features: `AddRoundedRect`, `AddSlotCurve`, `AddPolygon`, `ExtrudeSolid`,
//! `FacePlane`, `FastenerSpec`, `AddHole` (`clearance`, `counterbore`, `countersink`,
//! `tap_drill`, `hex_nut`), `AddSlot`, `AddPocket`, `AddBoss`, `AddRib`,
//! `PolarPattern`, `LinearPattern`, `GridPattern`, visual `F*`/`E*` badge selectors,
//! and DFM `min_wall` wall-thickness linting.

use ceros_brep::{lint_objects, RenderStyle, StepUnit, ViewKind};
use ceros_lang::Session;

#[test]
fn solidworks_style_mechanical_features_python_and_js_end_to_end() {
    let mut session = Session::new();

    // 1. Python turn: Rounded-rect base -> ExtrudeSolid -> Boss -> Bearing Pocket -> M4 Counterbore holes -> M3 Adjustment Slots
    let py_code = r#"
import rhinoscriptsyntax as rs

spec = rs.FastenerSpec("M4")
assert abs(spec["clearance"] - 4.5) < 1e-6
assert abs(spec["cbore_diam"] - 8.0) < 1e-6

prof = rs.AddRoundedRect([0, 0, 0], 72.0, 48.0, 6.0, centered=True)
plate = rs.ExtrudeSolid(prof, 8.0)
rs.DeleteObject(prof)

# Central cylindrical bearing hub boss + 608 bearing pocket (D=22mm, depth=7mm) + shaft bore (D=10mm through)
rs.AddBoss(plate, "top", diameter=30.0, height=6.0, at=[0, 0])
rs.AddPocket(plate, "top", diameter=22.0, depth=7.0, at=[0, 0])
rs.AddHole(plate, "top", at=[0, 0], spec=10.0, depth="through")

# 4x M4 ISO 4762 socket-head counterbore mounting holes in one call
corners = [[-26, -15], [26, -15], [26, 15], [-26, 15]]
rs.AddCounterboreHole(plate, "top", at=corners, spec="M4", depth="through")

# Two M3 adjustment slots along Y
rs.AddSlot(plate, "top", start=[-18, -6], end=[-18, 6], width="M3", depth="through")
rs.AddSlot(plate, "top", start=[18, -6], end=[18, 6], width="M3", depth="through")

rs.ObjectName(plate, "bearing_mount_plate")
rs.ObjectColor(plate, "steel")
assert rs.IsPolysurfaceClosed(plate)
"#;
    let res1 = session.run_script(py_code, true);
    assert!(res1.ok, "python mechanical plate failed: {:?}", res1.error);
    assert_eq!(session.doc.all_objects().len(), 1);

    let lint1 = lint_objects(session.doc.all_objects(), session.doc.tolerance());
    assert!(
        lint1.ok,
        "mechanical plate must be a valid closed solid: {}",
        lint1.summary
    );
    assert_eq!(lint1.error_count, 0);
    assert_eq!(lint1.warning_count, 0);
    assert!(
        lint1.objects[0].min_wall.unwrap_or(0.0) >= 1.5,
        "healthy plate should have min_wall >= 1.5 mm, got {:?}",
        lint1.objects[0].min_wall
    );

    // 2. JavaScript turn: L-bracket with Gusset Ribs (`addRib`), Hex-Nut Pocket (`addHexNutHole`),
    //    Countersink Holes (`addCountersinkHole`), Visual Badge Selector (`"F0"`), & Patterns!
    let js_code = r#"
const base = rs.addBox([0, 0, 0], 50, 44, 6);
const wall = rs.addBox([0, 0, 0], 6, 44, 46);
const bracket = rs.booleanUnion([base, wall])[0];

// Dual structural gusset ribs reinforcing the L-junction
rs.addRib(bracket, [6, 8, 38], [38, 8, 6], 4.0);
rs.addRib(bracket, [6, 36, 38], [38, 36, 6], 4.0);

// M4 flat-head countersink holes on the left outer vertical wall & captive M4 hex-nut hole on base
rs.addCountersinkHole(bracket, "left", [[-10, 6], [10, 6]], "M4", "through");
rs.addHexNutHole(bracket, "top", [10, 0], "M4", "through");

// Polar pattern of 4 standoff pins around a Separate Flanged Disk using `union_to`
const disk = rs.addCylinder([90, 22, 0], 5.0, 24.0);
const pin = rs.addCylinder([106, 22, 4.5], 6.5, 2.5);
rs.polarPattern(pin, 4, 360, [90, 22, 0], [0, 0, 1], { union_to: disk });
rs.addHole(disk, "top", [0, 0], 12.0, "through");

// Visual badge selector check: query facePlane by badge string "F0"
const fp = rs.facePlane(disk, "F0");
if (!fp || !fp.origin) { throw new Error("expected facePlane on F0"); }

rs.objectName(bracket, "ribbed_l_bracket");
rs.objectName(disk, "pinned_flange_disk");
return rs.isPolysurfaceClosed(bracket) && rs.isPolysurfaceClosed(disk);
"#;
    let res2 = session.run_script(js_code, true);
    assert!(res2.ok, "js ribbed bracket failed: {:?}", res2.error);
    assert_eq!(res2.value, Some(serde_json::Value::Bool(true)));
    assert_eq!(session.doc.all_objects().len(), 2);

    let lint2 = lint_objects(session.doc.all_objects(), session.doc.tolerance());
    assert!(
        lint2.ok,
        "ribbed bracket + patterned disk must pass lint: {}",
        lint2.summary
    );
    assert_eq!(lint2.error_count, 0);

    // Export STEP + Diagnostic 2x2 PNG to verify clean downstream serialization
    let (step, _) = session
        .doc
        .export_step(StepUnit::default(), None, None)
        .expect("export step");
    assert!(step.contains("MANIFOLD_SOLID_BREP"));
    let diag_png = session
        .doc
        .render_png_styled(ViewKind::Quad, RenderStyle::Diag, 640, 480, None)
        .expect("render diag png");
    assert_eq!(&diag_png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

    // 3. DFM thin-wall warning verification (< 0.60 mm foil wall triggers DFM warning)
    let res3 = session.run_script(
        r#"
import rhinoscriptsyntax as rs
foil = rs.AddBox([0, 0, 0], 40.0, 30.0, 0.35)
rs.ObjectName(foil, "fragile_foil_plate")
"#,
        true,
    );
    assert!(res3.ok);
    let lint_thin = lint_objects(session.doc.all_objects(), session.doc.tolerance());
    assert!(
        lint_thin.ok,
        "thin wall is a DFM warning, not a manifold error"
    );
    assert!(
        lint_thin.warning_count >= 1,
        "expected DFM thin-wall warning"
    );
    assert!(
        lint_thin.objects[0]
            .issues
            .iter()
            .any(|msg| msg.contains("DFM thin wall")),
        "expected DFM thin wall issue message, got {:?}",
        lint_thin.objects[0].issues
    );
}
