# Differences from Rhino `rhinoscriptsyntax` (`RHINO_DIFF.md`)

Ceros implements Rhino's `rhinoscriptsyntax` (`rs.*`) so AI agents and engineers can write familiar Rhino Python or JavaScript without learning a proprietary DSL. Unless noted below, function names, argument orders, degree/radian conventions, and geometric semantics follow Rhino.

---

## 1. General & Language Extensions

- **Bilingual Execution (Python + JavaScript/TypeScript)**:
  - Runs natively inside Ceros's zero-dependency interpreter (`ceros eval` / `ceros mcp` / `ceros-wasm`) without requiring Python, Node.js, or Rhino installed.
  - Supports `import rhinoscriptsyntax as rs`, `from rhinoscriptsyntax import *`, `import math`, Python `def`/comprehensions/kwargs/`f-strings`, AND JavaScript `const`/`let`/arrow functions/`Math.*`.
- **Case & Naming Insensitivity**:
  - `rs.AddLoftSrf` (`PascalCase`), `rs.addLoftSrf` (`camelCase`), and `rs.add_loft_srf` (`snake_case`) all resolve to the exact same function; keyword arguments also match across `create_solid=True` and `createSolid=true`.
- **Object IDs & Auto-Unwrapping**:
  - Functions return sequential string IDs (`"obj-1"`, `"obj-2"`, ...) or lists of IDs (for functions like `AddLoftSrf`, `AddSweep1`, `AddSweep2`, `AddPipe`, `BooleanUnion`, `ProjectCurveToSurface`, `SectionBrep`).
  - Any function expecting a single object accepts an ID, an assigned `ObjectName`, or a **1-element list** (auto-unwrapped so `rs.CapPlanarHoles(rs.AddSweep2([r1, r2], [s0]))` works directly without `[0]`).
- **In-Place Replacement & Transactional Rollback**:
  - `CapPlanarHoles`, `TrimBrep`, `CloseCurve`, `FilletEdges`, `ChamferEdges`, and `Shell` replace the target object in-place while preserving its ID and attributes.
  - Instead of returning `None` silently on invalid geometry like Rhino, Ceros raises a structured `NurbsError` (`code`, `message`, `hint`, `line`) and **atomically rolls back** `(Document, ScriptEnv)` to the pre-turn state in `Session::run_script`.
- **Automatic `CreaseSplitting` (Enabled by Default)**:
  - Just like Rhino's default `CreaseSplitting = Enabled`, extruding, revolving, lofting, or sweeping a `C0`-kinked curve (such as `AddRectangle` or an L-shaped `AddPolyline`) automatically splits genuine geometric creases (`> 1.8°` normal kink at `multiplicity >= degree`) into separate smooth faces of a `PolySurface`, while keeping smooth `G1` rational circles/cylinders as single surfaces.
- **Ceros-Specific AI Ergonomic Additions (Beyond Stock `rhinoscriptsyntax`)**:
  - `rs.FilletEdges(solid, edges, radius)` & `rs.ChamferEdges(solid, edges, distance)` — support semantic edge queries (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`), edge indices, 3D points `[[x,y,z]]`, or `None` (all sharp mated edges).
  - `rs.Shell(solid, open_faces, thickness)` (`rs.ShellPolysurface`) — hollows closed B-Rep solids opening semantic faces (`"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`), face indices, 3D points, or `None`/`[]` (internal void shell).
  - `rs.AddThread(origin_or_plane, major_radius, pitch, height, internal=False)` — watertight closed solid ISO-metric 60° helical V-thread (`internal=True` adds tap clearance for boolean nut subtraction).
  - `rs.AddHelix(start, axis_dir, height, turns, radius0, radius1=radius0)` (`rs.AddSpiral`) & `rs.SectionBrep(brep, plane)` (`rs.AddSrfSectionCrvs`).
  - `rs.PlaceOn(moving, target, side="top", offset=0.0, align=True)` & `rs.AlignObjects(moving, target, axes="xy")`.
  - `rs.ObjectDistance(a, b)` — exact minimum distance `[dist, point_on_a, point_on_b]`.
  - `rs.ObjectMaterial(obj, metallic=0.12, roughness=0.45)` & CSS/CAD named colors in `rs.ObjectColor(obj, "steel" | "#4E7FA8" | [r,g,b])`.
  - `rs.ClearDocument()` & `rs.SurfaceInteriorPoint(srf)`.

---

## 2. Curve & Projection Function Differences

| Function | Difference vs Stock Rhino |
| :--- | :--- |
| `AddInterpCurve` | `knot_style` supports `0` (uniform), `1` (chord), `2` (centripetal); periodic styles `3–5` and explicit start/end tangents are not supported yet. |
| `AddNurbsCurve` | Accepts **both** Rhino-style knot vectors (`count + degree - 1`) and full clamped knot vectors (`count + degree + 1`). |
| `AddCircle` / `AddArc` / `AddEllipse` | Represented as exact rational quadratic NURBS curves over `[0, sweep_radians]`. Curve parameter `t` matches angle exactly at 90° knots and midpoints. |
| `AddHelix` / `AddSpiral` | Ergonomic 5/6-arg signature `(axis_start, axis_dir, height, turns, radius0, radius1=radius0)` producing a cubic interpolated NURBS helix/spiral within `< 1e-4 * radius`. |
| `ProjectCurveToSurface` | Projects curves onto trimmed/untrimmed surfaces or polysurfaces along `±direction` via ruled-extrusion SSI and smoothly chains cross-face segments. |
| `SectionBrep` / `AddSrfSectionCrvs` | Intersects any surface or polysurface with an infinite `Plane` (or `[x,y,z]` XY-parallel origin) and chains cross-face loops into smooth NURBS curves. |
| `AddPoint` / `PointCoordinates` / `Coerce3dPoint` | Lightweight `[x, y, z]` value helpers (do not create standalone point objects in B-Rep/STEP exports). |
| `TrimCurve` | Keeps `[t0, t1]` (`t0 < t1`); wrapping across a closed curve's seam (`t0 > t1`) is not supported. |
| `OffsetCurve` | Offsets planar curves (or straight 3D lines) in their plane with corner styles `1` (sharp), `2` (round), `4` (chamfer) and automatic self-intersection loop pruning. |

---

## 3. Surface, Solid & Boolean Differences

| Function | Difference vs Stock Rhino |
| :--- | :--- |
| `AddBox` | Supports Rhino's 8-corner list `AddBox([p0..p7])`, 2-point bounds `AddBox(min_pt, max_pt)`, **and** 4-arg shorthand `AddBox(origin, dx, dy, dz)`. |
| `AddLoftSrf` | Supports `0` (`"normal"`), `1` (`"loose"`), `2` (`"straight"`), `3` (`"tight"`), `5` (`"uniform"`). `start`/`end` points and `4` (`"developable"`) are not supported yet. |
| `AddSweep1` / `AddSweep2` | `AddSweep1` sweeps along 1 rail via Rotation-Minimizing Frames; `AddSweep2` accepts either `([rail1, rail2], shapes, closed=False)` or `(rail1, rail2, shapes, closed=False)` with synchronized two-rail width scaling. |
| `AddPipe` | Exact mitered corners on polyline rails; `cap` supports `0` (open) and `1` (flat solid caps), not `2` (round hemisphere caps). |
| `BooleanUnion` / `BooleanDifference` / `BooleanIntersection` | **`delete_input` defaults to `True`** so intermediate tool solids do not clutter exports or trigger false `INTERSECTING` lints. Inputs must be closed solids (`CapPlanarHoles` first if open). `BooleanUnion` accepts either `([a, b, ...])` or `(a, b)`. |
| `TrimBrep` | Accepts a cutter surface/polysurface **or** a `Plane` / `[x, y, z]` origin; removes the side pointed to by the cutter normal and replaces the target object in-place with the primary kept piece. |
| `FilletEdges` / `ChamferEdges` | Constant-radius rolling-ball fillet or symmetric linear chamfer face surgery. Multi-edge corners mitre cleanly where 2–3 edges meet; concave edges must terminate on planar end faces. |
| `Shell` / `OffsetSurface` | `Shell(solid, open_faces, thickness)` hollows multi-face closed B-Rep solids in-place; `OffsetSurface(srf, dist, create_solid=True)` thickens a single open/trimmed surface into a closed solid. |
| `BoundingBox` | Computed from adaptive tessellation within modeling tolerance. |
