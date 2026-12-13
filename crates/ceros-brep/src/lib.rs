//! Trimmed B-Rep solids, booleans, semantic edge fillets, CAD exporters, and zero-GPU preview renderer.

pub use ceros_core;

pub mod brep;
pub mod closest;
pub mod export_mesh;
pub mod fillet_edge;
pub mod lint;
pub mod objects;
pub mod offset_solid;
pub mod render;
pub mod step;
pub mod svg;
pub mod topo;

pub use brep::{
    boolean_faces, boolean_solids, cap_planar_holes_faces, clip_branch,
    connected_component_indices, connected_components, face_boundary_3d, face_intersections,
    face_region, face_sample, face_samples, fit_plane, group_shells, is_closed_solid,
    join_polylines, naked_edges, orient_outward, outward_signs, planar_faces, point_in_solid,
    require_closed, solid_mesh, split_brep_faces, split_face, trim_brep_faces,
    trim_brep_with_plane, BooleanOp, Cut, FaceIntersections, Piece, SolidMesh,
};
pub use closest::{
    brep_closest_point, curve_probe, faces_probe, minimum_distance, object_distance, object_probe,
    CurveProbe, FacesProbe, Hit, ObjectProbe,
};
pub use export_mesh::{export_glb, export_obj, export_stl};
pub use fillet_edge::{
    brep_edges, duplicate_edge_curves, edge_dihedral_convex, fillet_edge, fillet_solid_edges,
    pick_brep_edges, BrepEdge, EdgeKind, EdgeSelector,
};
pub use lint::{lint_objects, LintReport, ObjectLint, PairRelation, RelationKind};
pub use objects::{
    copy_region, curve_through, parse_color_str, ModelObject, NurbsCurve, NurbsSurface,
    ObjectAttributes, PolySurface,
};
pub use offset_solid::{offset_face, offset_surface_solid, offset_walls};
pub use render::{
    encode_png_rgb, encode_png_rgba, render_png, render_scene_png, RenderItem, RenderOptions,
    ViewKind, STUDIO_BG_SRGB,
};
pub use step::{export_step, ExportStepOptions, StepUnit};
pub use svg::{draw_blueprint_svg, draw_blueprint_svg_with_options, BlueprintOptions};
pub use topo::{
    brep_topology, crc32, encode_on_brep, Iso, LoopType, OnBrep, OnCurve, OnEdge, OnFace, OnLoop,
    OnSurface, OnTrim, OnVertex, TopologyOptions, TrimType,
};
