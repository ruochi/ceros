//! Zero-dependency double-precision NURBS & computational geometry kernel.

pub mod arc;
pub mod arrange;
pub mod basis;
pub mod bvh;
pub mod construct;
pub mod curve;
pub mod errors;
pub mod fillet;
pub mod geom2d;
pub mod interp;
pub mod intersect;
pub mod knot_ops;
pub mod knots;
pub mod massprops;
pub mod measure;
pub mod mesh_types;
pub mod offset;
pub mod surface;
pub mod tessellate;
pub mod triangulate;
pub mod vec;
pub mod xform;

pub const DEFAULT_TOLERANCE: f64 = 1e-3;

// Existing core re-exports (kept 100% intact)
pub use curve::{curve_derivs, curve_domain, curve_point, CurveData};
pub use errors::{fail, fail_hint, NurbsError, NurbsResult};
pub use geom2d::Region;
pub use mesh_types::{MeshData, PolylineData, TessellateOptions};
pub use surface::{
    surface_derivs, surface_domain_u, surface_domain_v, surface_normal_raw, surface_point,
    SurfaceData,
};
pub use vec::{Vec2, Vec3, Vec4};
pub use xform::Xform;

// New module highlights re-exported at crate root for convenience
pub use arc::{arc_3pt, circle_3pt, circumcircle, make_arc, make_circle, make_circular_arc, make_ellipse};
pub use arrange::{arrange_regions, classify_nested_loops, split_region, split_region_default};
pub use bvh::{point_triangle_dist_sq, BvhNode, TriBvh};
pub use construct::{
    bilinear_surface, box_from_bounds, box_surfaces, cone_surfaces, cone_surfaces_between_points,
    control_point_curve, cylinder_surfaces, extrude_along, extrude_straight, extrude_to_point,
    helix_curve, line_curve, loft, nurbs_curve_from_points, nurbs_surface_from_points, pipe,
    pipe_data, plane_surface, polyline_curve, rail_frames, rectangle_curve, revolve, ruled_surface,
    sphere_surface, srf_4pt, sweep1, sweep2, thread_surfaces, torus_surface, Frame, LoftOptions,
    LoftStyle, PipeOutput, Plane,
};
pub use fillet::{
    common_plane, curve_fillet_points, fillet_curves, fillet_surface_from_spine, fillet_surfaces,
    rolling_ball_spines, CurveFillet, CurveFilletInfo, FilletFrame, FilletSpine,
};
pub use interp::{
    averaged_knots, fit_polyline_cubic, interp_curve, interp_curve_styled, interpolate,
    interpolate_points, section_params, solve_linear_system, ParamStyle,
};
pub use intersect::{
    curve_curve_intersection, curve_plane_intersection, curve_surface_intersection,
    intersect_curve_surface, intersect_curves, intersect_param_surfaces, intersect_surfaces,
    nurbs_param, CurveCurveHit, CurvePlaneHit, CurveSurfaceHit, ParamSurface, SsiBranch,
};
pub use knot_ops::{
    clamp_curve, clamp_surface, elevate_curve_degree, elevate_surface_degree_u,
    elevate_surface_degree_v, flip_region_v, flip_surface, insert_curve_knot,
    insert_surface_knot_u, insert_surface_knot_v, make_curves_compatible, refine_curve_knots,
    refine_surface_knots_u, refine_surface_knots_v, reverse_curve, split_curve,
    split_curve_at_creases, split_curve_many, split_surface_at_creases, sub_curve, sub_surface,
    surface_op_u, surface_op_v, transform_curve, transform_surface, trim_curve,
};
pub use massprops::{
    centroid_ratio, closed_volume, closed_volume_outward, default_surface_region, face_integrals,
    param_triangles, planar_curve_area, planar_curve_area_in_plane, sum_integrals, surface_area,
    surface_volume_contribution, surfaces_area, FaceIntegrals, MassProps,
};
pub use measure::{
    curve_closest_param, curve_curvature, curve_curvature_raw, curve_length, curve_length_sub,
    divide_by_count, divide_by_length, is_curve_closed, param_at_length, surface_closest_param,
    surface_curvature, surface_curvature_with_normal, CurveCurvature, SurfaceCurvature,
};
pub use offset::{
    join_curves, offset_curve, offset_planar_curve, offset_surface, offset_surface_walls,
    CornerStyle,
};
pub use tessellate::{
    curve_params, default_tolerance, face_normal, iso_curve_u, iso_curve_v, safe_normal,
    surface_grid_params, tessellate_curve, tessellate_surface, tessellate_trimmed,
};
pub use triangulate::{earcut, triangulate_loops, triangulate_region, Triangulation};
