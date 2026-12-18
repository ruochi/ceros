//! Trimmed B-Rep solids, booleans, semantic edge fillets, CAD exporters, and zero-GPU preview renderer.

pub use ceros_core;

pub mod brep;
pub mod closest;
pub mod diag_render;
pub mod export_3mf;
pub mod export_mesh;
pub mod fillet_edge;
pub mod import_cad;
pub mod lint;
pub mod mech;
pub mod objects;
pub mod offset_solid;
pub mod print_kits;
pub mod render;
pub mod shell;
pub mod step;
pub mod svg;
pub mod threedm;
pub mod topo;

pub use brep::{
    boolean_faces, boolean_solids, cap_planar_holes_faces, clip_branch,
    connected_component_indices, connected_components, face_boundary_3d, face_intersections,
    face_region, face_sample, face_samples, fit_plane, group_shells, is_closed_solid,
    join_polylines, naked_edges, orient_outward, outward_signs, planar_faces, point_in_solid,
    project_curve_to_faces, require_closed, section_faces_with_plane, solid_mesh,
    split_brep_faces, split_face, trim_brep_faces, trim_brep_with_plane, BooleanOp, Cut,
    FaceIntersections, Piece, SolidMesh,
};
pub use closest::{
    brep_closest_point, curve_probe, faces_probe, minimum_distance, object_distance, object_probe,
    CurveProbe, FacesProbe, Hit, ObjectProbe,
};
pub use export_3mf::export_3mf;
pub use export_mesh::{
    build_teardown_json, export_glb, export_glb_rich, export_glb_rich_with_nozzle, export_obj,
    export_stl,
};
pub use fillet_edge::{
    brep_edges, chamfer_edge, chamfer_solid_edges, chamfer_surface_from_spine,
    duplicate_edge_curves, edge_dihedral_convex, fillet_edge, fillet_solid_edges, pick_brep_edges,
    BrepEdge, EdgeKind, EdgeSelector,
};
pub use import_cad::{import_obj, import_step, import_stl, ImportReport};
pub use lint::{
    check_printability_fdm, check_printability_fdm_with_lint, lint_objects,
    orient_object_for_print, DfmReport, LintReport, ObjectLint, OrientPrintResult, PairRelation,
    PartDfmReport, RelationKind,
};
pub use mech::{
    add_boss, add_boss_with_fit, add_rib, bore_cutter_solid, cut_holes, cut_holes_with_options,
    cut_pocket, cut_pocket_with_fit, cut_slot, cut_slot_with_fit, extrude_closed_curve_solid,
    face_workplane, heat_set_spec, iso_fastener_spec, regular_polygon_curve, rounded_rect_curve,
    slot_curve_2d, slot_curve_3d, teardrop_curve, CutDepth, FaceCoord, FaceWorkplane, FitClass,
    HeatSetSpec, HoleDiameterSpec, HoleKind, HoleOptions, IsoFastenerSpec, PrintProfile,
    ProcessKind, ProfileSpec,
};
pub use objects::{
    copy_region, curve_through, parse_color_str, ModelObject, NurbsCurve, NurbsSurface,
    ObjectAttributes, PolySurface,
};
pub use offset_solid::{offset_face, offset_surface_solid, offset_walls};
pub use print_kits::{
    add_snap_fit_to_solid, build_mount, build_snap_fit_solid, MountResult, MountSpec,
    SnapFitParams,
};
pub use render::{
    encode_png_rgb, encode_png_rgba, render_png, render_scene_png, render_scene_png_with_lint,
    render_styled_png, Centerline3D, EdgeRole, FaceLabel3D, RenderItem, RenderOptions,
    RenderStyle, SceneAnchor3D, TypedEdgePolyline, ViewKind, STUDIO_BG_SRGB,
};
pub use shell::{pick_brep_faces, shell_solid, FaceSelector};
pub use step::{export_step, ExportStepOptions, StepUnit};
pub use svg::{draw_blueprint_svg, draw_blueprint_svg_with_options, BlueprintOptions};
pub use threedm::{export_3dm, import_3dm};
pub use topo::{
    brep_topology, crc32, encode_on_brep, Iso, LoopType, OnBrep, OnCurve, OnEdge, OnFace, OnLoop,
    OnSurface, OnTrim, OnVertex, TopologyOptions, TrimType,
};
