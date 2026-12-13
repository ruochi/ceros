//! Compact (~520-token) LLM-optimized `rhinoscriptsyntax` (`rs.*`) specification for `ceros spec`.

pub const CEROS_SPEC: &str = r##"# CEROS — Zero-GPU NURBS & Trimmed B-Rep CAD Spec (`rhinoscriptsyntax`)
Coords: Right-handed Z-up `[x, y, z]` (`+X` right, `+Y` back, `+Z` up). Angles: degrees. Default tol: `0.001`.
Syntax: Rhino Python (`import rhinoscriptsyntax as rs`, `rs.AddLoftSrf`, kwargs) OR JS (`const s = rs.addLoftSrf(...)`).
Case: `rs.AddLoftSrf` == `rs.addLoftSrf` == `rs.add_loft_srf`. Single-item return lists auto-unwrap as object args.

## Curves & Surface Projections
- `rs.AddLine(a, b)` | `rs.AddPolyline(pts)` | `rs.AddCurve(pts, deg=3)` | `rs.AddInterpCurve(pts, deg=3, knot_style=0)`
- `rs.AddCircle(plane_or_pt, r)` | `rs.AddCircle3Pt(a, b, c)` | `rs.AddArc(plane, r, deg)` | `rs.AddArc3Pt(start, end, mid)`
- `rs.AddEllipse(plane, rx, ry)` | `rs.AddRectangle(plane, w, h)` | `rs.AddNurbsCurve(pts, knots, deg, weights?)`
- `rs.AddHelix(start, axis_dir, height, turns, r0, r1=r0)` | `rs.AddSpiral(start, axis_dir, height, turns, r0, r1)`
- `rs.ProjectCurveToSurface(crvs, srfs, dir)` | `rs.SectionBrep(brep, plane)` | `rs.DuplicateSurfaceBorder(srf)`
- `rs.TrimCurve(crv, [t0, t1], delete_input=True)` | `rs.ReverseCurve(crv)` | `rs.OffsetCurve(crv, dir_pt, dist, normal?, style=1)`
- `rs.JoinCurves(crvs, delete_input=False)` | `rs.ExplodeCurves(crvs)` | `rs.CloseCurve(crv)` | `rs.IsCurvePlanar(crv)`
- `rs.AddFilletCurve(c0, c1, r, base0?, base1?)` | `rs.DivideCurve(crv, n)` | `rs.CurveLength(crv)` | `rs.CurveArea(crv)`

## Freeform Surfaces, Sweeps & Solid Primitives
- `rs.AddLoftSrf(crvs, start?, end?, loft_type=0, simplify=0, val=0, closed=False)` (`0`:normal `1`:loose `2`:straight `3`:tight `5`:uniform)
- `rs.AddRevSrf(crv, [axis0, axis1], start_deg=0, end_deg=360)` | `rs.AddSweep1(rail, shapes)` | `rs.AddSweep2([rail1, rail2], shapes, closed=False)`
- `rs.ExtrudeCurveStraight(crv, p0, p1)` | `rs.ExtrudeCurvePoint(crv, apex)` | `rs.ExtrudeCurve(crv, path)`
- `rs.AddPipe(rail, params, radii, blend=0, cap=1)` (`cap=1`: closed solid flat caps)
- `rs.AddPlanarSrf(closed_crvs)` | `rs.AddSrfPt([p0,p1,p2,p3?])` | `rs.AddPlaneSurface(plane, u, v)`
- `rs.AddSphere(pt, r)` | `rs.AddCylinder(base, h_or_top, r, cap=True)` | `rs.AddCone(base, h_or_apex, r, cap=True)`
- `rs.AddTorus(base, major_r, minor_r)` | `rs.AddBox(corners8)` or `rs.AddBox(origin, dx, dy, dz)`
- `rs.AddThread(origin_or_plane, major_r, pitch, height, internal=False)` — watertight ISO-metric 60° helical thread solid

## Trimmed B-Rep Booleans, Fillets, Chamfers & Shelling
- `rs.CapPlanarHoles(srf)` -> closes planar openings in-place; check `rs.IsPolysurfaceClosed(obj)`
- `rs.BooleanUnion([a, b, ...], delete_input=True)` | `rs.BooleanDifference(a, b)` | `rs.BooleanIntersection(a, b)`
- `rs.SplitBrep(brep, cutter, delete_input=False)` | `rs.TrimBrep(obj, cutter_or_plane)` | `rs.JoinSurfaces(objs, delete_input=True)`
- `rs.FilletEdges(solid, edges, r)` & `rs.ChamferEdges(solid, edges, dist)` — `edges`: semantic `"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`, `None` (all), index `0`, or `[[x,y,z]]`
- `rs.Shell(solid, open_faces, thickness)` — hollows solid opening `"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`, index, `[[x,y,z]]`, or `None` (void)
- `rs.OffsetSurface(srf, dist, create_solid=True, both_sides=False)` — thickens freeform surface into closed solid

## Transforms, Placement, Measure & Styling
- `rs.MoveObject(o, [dx,dy,dz])` | `rs.CopyObject(o, [dx,dy,dz])` | `rs.RotateObject(o, center, deg, axis=[0,0,1], copy=False)`
- `rs.ScaleObject(o, origin, [sx,sy,sz])` | `rs.MirrorObject(o, p0, p1, copy=False)` | `rs.PlaceOn(moving, target, "top", offset=0)`
- `rs.SurfaceArea(o)` | `rs.SurfaceVolume(o)` | `rs.SurfaceVolumeCentroid(o)` | `rs.ObjectDistance(a, b)` | `rs.BoundingBox(o)`
- `rs.ObjectName(o, "part")` | `rs.ObjectColor(o, "steel" | "#4E7FA8" | [r,g,b])` | `rs.ObjectMaterial(o, metallic=0.8, roughness=0.25)`
- `rs.DeleteObject(o)` | `rs.AllObjects()` | `rs.WorldXYPlane()` / `WorldYZPlane()` / `WorldZXPlane()` / `PlaneFromNormal(o, n)`
"##;
