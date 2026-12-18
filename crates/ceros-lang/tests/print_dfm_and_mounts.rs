//! End-to-end integration tests for pure-Rust 3D-printing & manufacturing DFM features:
//! - `rs.PrintProfile` (`cnc`, `fdm`, `sla`) & `FitClass` (`exact`, `press`, `clearance`, `free`, `print_in_place`)
//! - `rs.AddHole` 3D-printing fasteners (`heat_set` M2..M8, `captive_nut` + `side_slot`/`slot_dir`, `teardrop`, `sacrificial_bridge`)
//! - `rs.AddSnapFit` (standalone & in-place union) and all 6 `rs.AddMount` kits (`gridfinity`, `skadis`, `gopro`, `vesa`, `extrusion2020`, `din35`)
//! - `rs.OrientForPrint` & `rs.CheckPrintability` FDM DFM linter
//! - Multi-object `.3mf` slicer metadata & `.glb` `explodeOffset` + `ownerObjectId` + `teardown` contract

use std::f64::consts::PI;

use ceros_brep::{lint_objects, point_in_solid, solid_mesh, StepUnit};
use ceros_lang::Session;
use miniz_oxide::inflate::decompress_to_vec;
use serde_json::Value;

fn parse_glb_json(glb: &[u8]) -> Value {
    assert!(glb.len() >= 20, "GLB buffer too short");
    assert_eq!(&glb[0..4], b"glTF");
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    assert_eq!(&glb[16..20], b"JSON");
    serde_json::from_slice(&glb[20..20 + json_len]).expect("valid glTF 2.0 JSON chunk")
}

fn extract_3mf_model_xml(zip_bytes: &[u8]) -> String {
    let eocd_pos = zip_bytes.len() - 22;
    assert_eq!(
        u32::from_le_bytes(zip_bytes[eocd_pos..eocd_pos + 4].try_into().unwrap()),
        0x0605_4B50
    );
    let count =
        u16::from_le_bytes(zip_bytes[eocd_pos + 8..eocd_pos + 10].try_into().unwrap()) as usize;
    let mut pos = 0usize;
    for _ in 0..count {
        let comp_size =
            u32::from_le_bytes(zip_bytes[pos + 18..pos + 22].try_into().unwrap()) as usize;
        let name_len =
            u16::from_le_bytes(zip_bytes[pos + 26..pos + 28].try_into().unwrap()) as usize;
        let extra_len =
            u16::from_le_bytes(zip_bytes[pos + 28..pos + 30].try_into().unwrap()) as usize;
        let name = std::str::from_utf8(&zip_bytes[pos + 30..pos + 30 + name_len]).unwrap();
        let data_start = pos + 30 + name_len + extra_len;
        if name == "3D/3dmodel.model" {
            let raw = decompress_to_vec(&zip_bytes[data_start..data_start + comp_size]).unwrap();
            return String::from_utf8(raw).unwrap();
        }
        pos = data_start + comp_size;
    }
    panic!("3D/3dmodel.model not found in .3mf archive");
}

#[test]
fn print_profile_and_fit_class_allowances_across_cnc_fdm_and_sla() {
    let mut session = Session::new();

    let code = r#"
import rhinoscriptsyntax as rs

# 1. Default profile is CNC (0.0 offset when fit is omitted)
p0 = rs.PrintProfile()
assert p0["process"] == "cnc"
assert abs(p0["nozzle"] - 0.4) < 1e-9
assert abs(p0["layer"] - 0.2) < 1e-9

b_cnc_exact = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddHole(b_cnc_exact, "top", at=[0, 0], spec=10.0, depth="through")
v_cnc_default = rs.SurfaceVolume(b_cnc_exact)[0]

b_cnc_clr = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddHole(b_cnc_clr, "top", at=[0, 0], spec=10.0, depth="through", fit="clearance")
v_cnc_clr = rs.SurfaceVolume(b_cnc_clr)[0]

b_cnc_boss = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddBoss(b_cnc_boss, "top", diameter=10.0, height=5.0, fit="press")
v_cnc_boss_press = rs.SurfaceVolume(b_cnc_boss)[0]

# 2. FDM profile (nozzle=0.4, layer=0.2)
p_fdm = rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)
assert p_fdm["process"] == "fdm"

vols = {}
for fc in ["exact", "press", "clearance", "free", "print_in_place"]:
    blk = rs.AddBox([-15, -15, 0], 30, 30, 10)
    rs.AddHole(blk, "top", at=[0, 0], spec=10.0, depth="through", fit=fc)
    vols[fc] = rs.SurfaceVolume(blk)[0]

# Pocket, Slot, and Boss fit compensation under FDM
pkt = rs.AddBox([-20, -20, 0], 40, 40, 10)
rs.AddPocket(pkt, "top", width=16.0, height=12.0, depth=5.0, fit="clearance")
v_pkt_fdm = rs.SurfaceVolume(pkt)[0]

slt = rs.AddBox([-20, -20, 0], 40, 40, 10)
rs.AddSlot(slt, "top", start=[-6, 0], end=[6, 0], width=6.0, depth=5.0, fit="free")
v_slt_fdm = rs.SurfaceVolume(slt)[0]

boss_nom = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddBoss(boss_nom, "top", diameter=10.0, height=8.0)
v_boss_nom = rs.SurfaceVolume(boss_nom)[0]

boss_clr = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddBoss(boss_clr, "top", diameter=10.0, height=8.0, fit="clearance")
v_boss_clr = rs.SurfaceVolume(boss_clr)[0]

# 3. SLA profile (half FDM allowances: clearance = +0.10mm)
rs.PrintProfile(process="sla")
b_sla = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddHole(b_sla, "top", at=[0, 0], spec=10.0, depth="through", fit="clearance")
v_sla_clr = rs.SurfaceVolume(b_sla)[0]

# 4. FDM 0.6mm nozzle gentle scaling (> 0.4mm nozzle clearance)
rs.PrintProfile(process="fdm", nozzle=0.6, layer=0.3)
b_06 = rs.AddBox([-15, -15, 0], 30, 30, 10)
rs.AddHole(b_06, "top", at=[0, 0], spec=10.0, depth="through", fit="clearance")
v_fdm_06 = rs.SurfaceVolume(b_06)[0]
"#;

    let res = session.run_script(code, true);
    assert!(res.ok, "PrintProfile & fit script failed: {:?}", res.error);

    let get_num = |s: &mut Session, expr: &str| -> f64 {
        let r = s.run_script(&format!("return {expr}"), false);
        assert!(r.ok, "eval {expr} failed: {:?}", r.error);
        r.value.unwrap().as_f64().unwrap()
    };

    let box_vol = 30.0 * 30.0 * 10.0;
    let cyl_vol = |d: f64, h: f64| PI * (0.5 * d).powi(2) * h;

    // CNC checks: exact 0.0, clearance +0.05mm, press boss +0.02mm
    assert!((get_num(&mut session, "v_cnc_default") - (box_vol - cyl_vol(10.0, 10.0))).abs() < 0.5);
    assert!((get_num(&mut session, "v_cnc_clr") - (box_vol - cyl_vol(10.05, 10.0))).abs() < 0.5);
    assert!(
        (get_num(&mut session, "v_cnc_boss_press") - (box_vol + cyl_vol(10.02, 5.0))).abs() < 0.5
    );

    // FDM 0.4mm checks: exact 0.0, press +0.10, clearance +0.20, free +0.30, print_in_place +0.35
    for (fc, delta) in [
        ("exact", 0.00),
        ("press", 0.10),
        ("clearance", 0.20),
        ("free", 0.30),
        ("print_in_place", 0.35),
    ] {
        let got = get_num(&mut session, &format!("vols['{fc}']"));
        let expected = box_vol - cyl_vol(10.0 + delta, 10.0);
        assert!(
            (got - expected).abs() < 0.6,
            "FDM fit={fc} volume mismatch: got {got}, expected {expected}"
        );
    }

    // Rectangular pocket with fit="clearance" expands 16x12 -> 16.2 x 12.2
    let expected_pkt = 40.0 * 40.0 * 10.0 - (16.2 * 12.2 * 5.0);
    assert!((get_num(&mut session, "v_pkt_fdm") - expected_pkt).abs() < 0.6);

    // Slot with fit="free" expands width 6.0 -> 6.3 across 12mm center-to-center span
    let expected_slt = 40.0 * 40.0 * 10.0 - (12.0 * 6.3 + PI * 3.15_f64.powi(2)) * 5.0;
    assert!((get_num(&mut session, "v_slt_fdm") - expected_slt).abs() < 0.8);

    // Boss without fit stays Ø10.0; boss with fit="clearance" shrinks to Ø9.8
    assert!((get_num(&mut session, "v_boss_nom") - (box_vol + cyl_vol(10.0, 8.0))).abs() < 0.6);
    assert!((get_num(&mut session, "v_boss_clr") - (box_vol + cyl_vol(9.8, 8.0))).abs() < 0.6);

    // SLA clearance is +0.10mm (half FDM)
    assert!((get_num(&mut session, "v_sla_clr") - (box_vol - cyl_vol(10.10, 10.0))).abs() < 0.6);

    // 0.6mm nozzle removes more bore material than 0.4mm nozzle
    assert!(get_num(&mut session, "v_fdm_06") < get_num(&mut session, "vols['clearance']") - 2.0);
}

#[test]
fn add_hole_3d_print_fasteners_heat_set_captive_nut_teardrop_and_sacrificial_bridge() {
    let mut session = Session::new();

    // 1. Heat-set inserts across full M2..M8 engineering table
    let hs_code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)

bar = rs.AddBox([0, -20, 0], 160, 40, 16)
specs = ["M2", "M2.5", "M3", "M4", "M5", "M6", "M8"]
for i, sp in enumerate(specs):
    x_local = -60.0 + i * 20.0
    rs.AddHole(bar, "top", at=[x_local, 0], spec=sp, kind="heat_set", depth="through")
rs.ObjectName(bar, "heat_set_test_bar")
assert rs.IsPolysurfaceClosed(bar)
"#;
    let r_hs = session.run_script(hs_code, true);
    assert!(r_hs.ok, "heat_set M2..M8 bar failed: {:?}", r_hs.error);
    let lint_hs = lint_objects(session.doc.all_objects(), session.doc.tolerance());
    assert!(lint_hs.ok && lint_hs.objects[0].closed, "{}", lint_hs.summary);

    // 2. Captive nut with lateral side insertion chute (`side_slot=True` and `slot_dir=[0, 1]`)
    let cn_code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)

b_plain = rs.AddBox([-20, -20, 0], 40, 40, 12)
rs.AddHole(b_plain, "top", at=[10, 0], spec="M4", kind="captive_nut", depth="through")

b_chute = rs.AddBox([-20, -20, 0], 40, 40, 12)
rs.AddHole(b_chute, "top", at=[10, 0], spec="M4", kind="captive_nut", depth="through", side_slot=True)
rs.AddHole(b_chute, "top", at=[-8, 10], spec="M3", kind="captive_nut", depth="through", slot_dir=[0, 1])

assert rs.IsPolysurfaceClosed(b_plain)
assert rs.IsPolysurfaceClosed(b_chute)
return [rs.SurfaceVolume(b_plain)[0], rs.SurfaceVolume(b_chute)[0]]
"#;
    let r_cn = session.run_script(cn_code, true);
    assert!(r_cn.ok, "captive_nut side_slot failed: {:?}", r_cn.error);
    let vols = r_cn.value.unwrap();
    let v_plain = vols[0].as_f64().unwrap();
    let v_chute = vols[1].as_f64().unwrap();
    assert!(
        v_chute < v_plain - 120.0,
        "side_slot captive_nut must cut lateral insertion chute out to part edge ({v_chute} vs {v_plain})"
    );

    // 3. Horizontal teardrop hole vs vertical fallback + support-free DFM check
    let td_code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="cnc")

blk_h = rs.AddBox([-15, -10, 0], 30, 20, 30)
rs.AddHole(blk_h, "front", at=[0, 0], spec=10.0, depth="through", teardrop=True)
v_horiz_td = rs.SurfaceVolume(blk_h)[0]
dfm_td = rs.CheckPrintability(45.0)

blk_v = rs.AddBox([-15, -15, 0], 30, 30, 20)
rs.AddHole(blk_v, "top", at=[0, 0], spec=10.0, depth="through", teardrop=True)
v_vert_td = rs.SurfaceVolume(blk_v)[0]
return [v_horiz_td, v_vert_td, dfm_td["total_overhang_ratio"], dfm_td["pass"]]
"#;
    let r_td = session.run_script(td_code, true);
    assert!(r_td.ok, "teardrop hole failed: {:?}", r_td.error);
    let td_vals = r_td.value.unwrap();
    let v_horiz_td = td_vals[0].as_f64().unwrap();
    let v_vert_td = td_vals[1].as_f64().unwrap();
    let td_ov_ratio = td_vals[2].as_f64().unwrap();
    let td_pass = td_vals[3].as_bool().unwrap();

    // Horizontal teardrop cross-section area = (0.75*pi + 1) * r^2 (r = 5, length = 20)
    let expected_horiz_vol = 30.0 * 20.0 * 30.0 - ((0.75 * PI + 1.0) * 25.0 * 20.0);
    assert!(
        (v_horiz_td - expected_horiz_vol).abs() < 1.5,
        "horizontal teardrop volume mismatch: got {v_horiz_td}, expected {expected_horiz_vol}"
    );
    assert_eq!(td_ov_ratio, 0.0, "45° teardrop roof must produce 0.0 unsupported overhang");
    assert!(td_pass);

    // Vertical hole with teardrop=True falls back cleanly to exact circular bore (pi * r^2 * 20)
    let expected_vert_vol = 30.0 * 30.0 * 20.0 - (PI * 25.0 * 20.0);
    assert!(
        (v_vert_td - expected_vert_vol).abs() < 1.0,
        "vertical teardrop fallback mismatch: got {v_vert_td}, expected {expected_vert_vol}"
    );

    // 4. Sacrificial single-layer bridge on upside-down counterbore & captive_nut
    let sb_code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="cnc", nozzle=0.4, layer=0.2)

b_open = rs.AddBox([-15, -15, 0], 30, 30, 14)
rs.AddHole(b_open, "bottom", at=[0, 0], spec="M4", kind="counterbore", depth="through", sacrificial_bridge=False)

b_bridged = rs.AddBox([-15, -15, 0], 30, 30, 14)
rs.AddHole(b_bridged, "bottom", at=[0, 0], spec="M4", kind="counterbore", depth="through", sacrificial_bridge=True)
rs.ObjectName(b_bridged, "bridged_cbore")

b_nut_bridged = rs.AddBox([25, -15, 0], 30, 30, 14)
rs.AddHole(b_nut_bridged, "bottom", at=[0, 0], spec="M4", kind="captive_nut", depth="through", sacrificial_bridge=0.25)

assert rs.IsPolysurfaceClosed(b_bridged)
assert rs.IsPolysurfaceClosed(b_nut_bridged)
return [rs.SurfaceVolume(b_open)[0], rs.SurfaceVolume(b_bridged)[0]]
"#;
    let r_sb = session.run_script(sb_code, true);
    assert!(r_sb.ok, "sacrificial_bridge failed: {:?}", r_sb.error);
    let sb_vals = r_sb.value.unwrap();
    let v_open = sb_vals[0].as_f64().unwrap();
    let v_bridged = sb_vals[1].as_f64().unwrap();
    // M4 clearance shaft = Ø4.5mm, cbore_depth = 4.4mm, layer = 0.2mm -> diaphragm vol = pi * 2.25^2 * 0.2 = 3.1809 mm³
    let expected_diaphragm_vol = PI * 2.25_f64.powi(2) * 0.2;
    assert!(
        ((v_bridged - v_open) - expected_diaphragm_vol).abs() < 0.25,
        "sacrificial bridge volume delta mismatch: got {}, expected {expected_diaphragm_vol}",
        v_bridged - v_open
    );

    // Point at center of sacrificial membrane (z = 4.4 + 0.1 = 4.5mm) must be solid material!
    let bridged_obj = session.doc.lookup("bridged_cbore").unwrap();
    let sm = solid_mesh(&bridged_obj.faces().unwrap(), Some(session.doc.tolerance()));
    assert!(
        point_in_solid([0.0, 0.0, 4.5], &sm),
        "expected solid sacrificial bridge diaphragm at z = 4.5 mm"
    );
    assert!(
        !point_in_solid([0.0, 0.0, 2.0], &sm),
        "expected hollow counterbore socket at z = 2.0 mm"
    );
    assert!(
        !point_in_solid([0.0, 0.0, 9.0], &sm),
        "expected hollow bolt shaft bore above bridge at z = 9.0 mm"
    );
}

#[test]
fn snap_fit_and_all_six_maker_mounts_are_watertight_closed_solids() {
    let mut session = Session::new();

    let code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)

# Standalone snap-fit + snap-fit boolean-unioned onto a housing wall
sf_free = rs.AddSnapFit(None, at=[-80, 0], width=8.0, height=12.0, thickness=1.8, overhang=1.2, dir=[1, 0])

tray = rs.AddBox([-140, -15, 0], 30, 30, 8)
rs.AddSnapFit(tray, "top", at=[12, 0], width=8.0, height=11.0, thickness=1.8, overhang=1.2, dir=[1, 0])
rs.ObjectName(tray, "tray_with_snap")

# All 6 unified maker mounts (spaced cleanly apart so pairwise contact lint has 0 collisions)
gf = rs.AddMount("gridfinity", ux=2, uy=1, magnet_holes=True, screw_holes=True)
rs.MoveObject(gf, [0, 0, 0])

sk = rs.AddMount("skadis", hooks=2, spacing=40.0, backplate=True)
rs.MoveObject(sk, [0, 90, 0])

gp = rs.AddMount("gopro", prongs=3, height=16.0)
rs.MoveObject(gp, [100, 0, 0])

vs = rs.AddMount("vesa", size=75, thickness=4.0, countersunk=True)
rs.MoveObject(vs, [200, 0, 0])

ex = rs.AddMount("extrusion2020", length=24.0)
rs.MoveObject(ex, [100, 90, 0])

dn = rs.AddMount("din35", width=16.0)
rs.MoveObject(dn, [200, 110, 0])

# Verify Gridfinity 2x1 exact 42mm-pitch outer envelope (2*42 - 0.5 = 83.5mm x 41.5mm x 7.0mm)
bb = rs.BoundingBox(gf)
dx = bb[6][0] - bb[0][0]
dy = bb[6][1] - bb[0][1]
dz = bb[6][2] - bb[0][2]
assert abs(dx - 83.5) < 0.05
assert abs(dy - 41.5) < 0.05
assert abs(dz - 7.0) < 0.05
assert rs.ObjectLayer(gf) == "mounts"
"#;

    let res = session.run_script(code, true);
    assert!(res.ok, "mounts & snap-fit script failed: {:?}", res.error);
    assert_eq!(session.doc.all_objects().len(), 8);

    let lint = session.doc.lint();
    assert!(lint.ok, "all mounts & snap-fits must be manifold closed solids: {}", lint.summary);
    assert_eq!(lint.error_count, 0);
    for obj in &lint.objects {
        assert!(obj.closed, "object {} ({:?}) is not closed", obj.id, obj.name);
        assert_eq!(obj.naked_edges, 0);
    }
    // Every AddMount auto-registered a mount_datum anchor owned by its solid
    assert!(
        session.doc.anchors().len() >= 6,
        "expected >= 6 auto-generated mount datum anchors, got {}",
        session.doc.anchors().len()
    );
}

#[test]
fn orient_for_print_and_check_printability_dfm() {
    let mut session = Session::new();

    // Build an upside-down T-table floating at z=5 (tiny 8x8 stem at bottom, wide 44x44x6 overhang roof at top)
    let code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)

stem = rs.AddBox([-4, -4, 5], 8, 8, 16)
roof = rs.AddBox([-22, -22, 20], 44, 44, 6)
t_part = rs.BooleanUnion([stem, roof])[0]
rs.ObjectName(t_part, "inverted_t_bracket")

before = rs.CheckPrintability(45.0)
oriented = rs.OrientForPrint(t_part, overhang_deg=45.0)
after = rs.CheckPrintability(45.0)
bb = rs.BoundingBox(t_part)

return {
    "before_pass": before["pass"],
    "before_ov": before["total_overhang_ratio"],
    "before_bed": before["total_bed_contact_mm2"],
    "rot_deg": oriented["rotation_deg"],
    "after_pass": after["pass"],
    "after_ov": after["total_overhang_ratio"],
    "after_bed": after["total_bed_contact_mm2"],
    "min_z": bb[0][2],
}
"#;
    let res = session.run_script(code, true);
    assert!(res.ok, "OrientForPrint script failed: {:?}", res.error);
    let out = res.value.unwrap();

    assert_eq!(out["before_pass"], false);
    assert!(out["before_ov"].as_f64().unwrap() > 0.20);
    assert!((out["before_bed"].as_f64().unwrap() - 64.0).abs() < 2.0);

    assert!((out["rot_deg"].as_f64().unwrap() - 180.0).abs() < 0.1);
    assert_eq!(out["after_pass"], true);
    assert_eq!(out["after_ov"].as_f64().unwrap(), 0.0);
    assert!((out["after_bed"].as_f64().unwrap() - 1936.0).abs() < 5.0);
    assert!(out["min_z"].as_f64().unwrap().abs() < 1e-4);

    // Verify thin-wall (< 2 * nozzle_mm = 0.8mm) DFM failure detection
    let thin_res = session.run_script(
        r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)
thin = rs.AddBox([0, 0, 0], 30, 20, 0.55)
return rs.CheckPrintability(45.0)
"#,
        true,
    );
    assert!(thin_res.ok);
    let thin_dfm = thin_res.value.unwrap();
    assert_eq!(thin_dfm["pass"], false);
    assert!(thin_dfm["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .any(|w| w.as_str().unwrap_or("").contains("2×nozzle")));
}

#[test]
fn multi_object_3mf_and_glb_explode_vectors_anchor_owners_and_teardown_contract() {
    let mut session = Session::new();

    // Build a 4-part coaxial pump assembly: housing (base) + impeller (inside) + top_cover + m4_bolt + custom anchors
    let code = r#"
import rhinoscriptsyntax as rs
rs.PrintProfile(process="fdm", nozzle=0.4, layer=0.2)

outer = rs.AddCylinder([0, 0, 0], 24.0, 30.0)
cavity = rs.AddCylinder([0, 0, 5.0], 22.0, 23.0)
housing = rs.BooleanDifference(outer, cavity)[0]
rs.AddHole(housing, "top", at=[26.5, 0], spec="M4", depth=12.0)
rs.ObjectName(housing, "pump_housing")
rs.ObjectLayer(housing, "chassis")
rs.ObjectColor(housing, "slate")

impeller = rs.AddCylinder([0, 0, 6.0], 12.0, 18.0)
rs.AddHole(impeller, "top", at=[0, 0], spec=6.0, depth="through")
rs.ObjectName(impeller, "pump_impeller")
rs.ObjectLayer(impeller, "rotor")
rs.ObjectColor(impeller, "orange")

cover = rs.AddCylinder([0, 0, 0], 4.0, 30.0)
rs.PlaceOn(cover, housing, "top")
rs.AddHole(cover, "top", at=[26.5, 0], spec="M4", depth="through")
rs.ObjectName(cover, "top_cover")
rs.ObjectLayer(cover, "enclosure")
rs.ObjectColor(cover, "steel")

bolt = rs.AddCylinder([26.5, 0, 28.05], 5.0, 3.8)
rs.ObjectName(bolt, "m4_cap_bolt")
rs.ObjectLayer(bolt, "fasteners")
rs.ObjectColor(bolt, "brass")

rs.AddAnchor("impeller_vane_tip", [17.5, 0.0, 12.0], "Impeller Tip")
rs.AddAnchor("cover_inspection_port", [0.0, 15.0, 28.0], "Top Cover Datum")
"#;

    let res = session.run_script(code, true);
    assert!(res.ok, "4-part assembly script failed: {:?}", res.error);
    assert_eq!(session.doc.all_objects().len(), 4);

    // 1. Multi-object .3mf verification
    let tmf = session.doc.export_3mf(StepUnit::Mm, None).unwrap();
    let xml = extract_3mf_model_xml(&tmf);
    for expected_name in ["pump_housing", "pump_impeller", "top_cover", "m4_cap_bolt"] {
        assert!(
            xml.contains(&format!(r#"<metadata name="name">{expected_name}</metadata>"#)),
            "missing 3MF metadata name for {expected_name}"
        );
    }
    assert_eq!(xml.matches("<object ").count(), 4);
    assert_eq!(xml.matches("<item objectid=").count(), 4);

    // 2. Shared GLB explodeOffset + ownerObjectId + teardown contract verification
    let glb = session.doc.export_glb(StepUnit::Mm, None).unwrap();
    let gltf = parse_glb_json(&glb);

    let meshes = gltf["meshes"].as_array().expect("glTF meshes array");
    assert_eq!(meshes.len(), 4);

    let find_mesh = |name: &str| -> &Value {
        meshes
            .iter()
            .find(|m| m["name"].as_str() == Some(name))
            .unwrap_or_else(|| panic!("mesh {name} not found"))
    };

    let m_housing = &find_mesh("pump_housing")["extras"]["ceros"];
    let m_impeller = &find_mesh("pump_impeller")["extras"]["ceros"];
    let m_cover = &find_mesh("top_cover")["extras"]["ceros"];
    let m_bolt = &find_mesh("m4_cap_bolt")["extras"]["ceros"];

    // Roles & unique orders 0..3
    assert_eq!(m_housing["partRole"], "housing");
    assert_eq!(m_impeller["partRole"], "impeller");
    assert_eq!(m_cover["partRole"], "cover");
    assert_eq!(m_bolt["partRole"], "fastener");

    assert_eq!(m_housing["explodeOrder"], 0);
    assert_eq!(m_housing["explodeOffset"], serde_json::json!([0.0, 0.0, 0.0]));

    let ord_imp = m_impeller["explodeOrder"].as_u64().unwrap();
    let ord_cov = m_cover["explodeOrder"].as_u64().unwrap();
    let ord_blt = m_bolt["explodeOrder"].as_u64().unwrap();
    assert!(
        ord_imp == 1 && ord_cov == 2 && ord_blt == 3,
        "expected stepped explodeOrder 1 < 2 < 3, got ({ord_imp}, {ord_cov}, {ord_blt})"
    );

    // CAD +Z maps to glTF Y-up meters (+Y = index 1), stepped monotonically in meters!
    let y_imp = m_impeller["explodeOffset"][1].as_f64().unwrap();
    let y_cov = m_cover["explodeOffset"][1].as_f64().unwrap();
    let y_blt = m_bolt["explodeOffset"][1].as_f64().unwrap();
    assert!(
        y_imp > 0.01 && y_cov > y_imp + 0.01 && y_blt > y_cov + 0.01,
        "expected strictly increasing glTF Y-up meter explode offsets: ({y_imp}, {y_cov}, {y_blt})"
    );

    // Per-mesh DFM object present
    assert!(m_housing["dfm"]["bedContactAreaMm2"].as_f64().unwrap() > 1000.0);
    assert!(m_housing["dfm"]["overhangRatio"].is_number());
    assert!(m_housing["dfm"]["maxOverhangDeg"].is_number());

    // Anchor ownerObjectId & ownerName matching (even for nested impeller inside housing AABB!)
    let anchors = gltf["extras"]["ceros"]["anchors"].as_array().unwrap();
    let anc_imp = anchors
        .iter()
        .find(|a| a["name"] == "impeller_vane_tip")
        .expect("impeller_vane_tip anchor");
    assert_eq!(anc_imp["ownerName"], "pump_impeller");
    assert_eq!(anc_imp["ownerObjectId"], m_impeller["id"]);

    let anc_cov = anchors
        .iter()
        .find(|a| a["name"] == "cover_inspection_port")
        .expect("cover_inspection_port anchor");
    assert_eq!(anc_cov["ownerName"], "top_cover");
    assert_eq!(anc_cov["ownerObjectId"], m_cover["id"]);

    // Root teardown contract matches Document::teardown()
    let glb_teardown = &gltf["extras"]["ceros"]["teardown"];
    let doc_teardown_raw = session.doc.teardown(StepUnit::Mm).unwrap();
    let doc_teardown: Value =
        serde_json::from_slice(&serde_json::to_vec(&doc_teardown_raw).unwrap()).unwrap();
    assert_eq!(glb_teardown, &doc_teardown);
    assert_eq!(glb_teardown["parts"].as_array().unwrap().len(), 4);
    assert!(glb_teardown["dfmSummary"]["totalBedContactMm2"].as_f64().unwrap() > 1000.0);
}
