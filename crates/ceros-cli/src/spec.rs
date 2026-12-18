//! Compact (~520-token) LLM-optimized `rhinoscriptsyntax` (`rs.*`) specification for `ceros spec`.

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
