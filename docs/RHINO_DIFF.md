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
  - Functions return sequential string IDs (`"obj-1"`, `"obj-2"`, ...) or lists of IDs (for functions like `AddLoftSrf`, `AddSweep1`, `AddPipe`, `BooleanUnion`).
  - Any function expecting a single object accepts an ID, an assigned `ObjectName`, or a **1-element list** (auto-unwrapped so `rs.CapPlanarHoles(rs.AddLoftSrf([c1, c2]))` works directly without `[0]`).
- **In-Place Replacement & Transactional Rollback**:
  - `CapPlanarHoles`, `TrimBrep`, `CloseCurve`, and `FilletEdges` replace the target object in-place while preserving its ID and attributes.
  - Instead of returning `None` silently on invalid geometry like Rhino, Ceros raises a structured `NurbsError` (`code`, `message`, `hint`, `line`) and **atomically rolls back** `(Document, ScriptEnv)` to the pre-turn state in `Session::run_script`.
- **Automatic `CreaseSplitting` (Enabled by Default)**:
  - Just like Rhino's default `CreaseSplitting = Enabled`, extruding, revolving, lofting, or sweeping a `C0`-kinked curve (such as `AddRectangle` or an L-shaped `AddPolyline`) automatically splits genuine geometric creases (`> 1.8°` normal kink at `multiplicity >= degree`) into separate smooth faces of a `PolySurface`, while keeping smooth `G1` rational circles/cylinders as single surfaces.
- **Ceros-Specific AI Ergonomic Additions (Not in Stock `rhinoscriptsyntax`)**:
  - `rs.FilletEdges(solid, edges, radius)` — supports semantic edge queries (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`), edge indices, 3D points `[[x,y,z]]`, or `None` (all sharp mated edges).
  - `rs.PlaceOn(moving, target, side="top", offset=0.0, align=True)` & `rs.AlignObjects(moving, target, axes="xy")`.
  - `rs.ObjectDistance(a, b)` — exact minimum distance `[dist, point_on_a, point_on_b]`.
  - `rs.ObjectMaterial(obj, metallic=0.12, roughness=0.45)` & CSS/CAD named colors in `rs.ObjectColor(obj, "steel" | "#4E7FA8" | [r,g,b])`.
  - `rs.ClearDocument()` & `rs.SurfaceInteriorPoint(srf)`.

---

## 2. Curve Function Differences

| Function | Difference vs Stock Rhino |
| :--- | :--- |
| `AddInterpCurve` | `knot_style` supports `0` (uniform), `1` (chord), `2` (centripetal); periodic styles `3–5` and explicit start/end tangents are not supported yet. |
| `AddNurbsCurve` | Accepts **both** Rhino-style knot vectors (`count + degree - 1`) and full clamped knot vectors (`count + degree + 1`). |
| `AddCircle` / `AddArc` / `AddEllipse` | Represented as exact rational quadratic NURBS curves over `[0, sweep_radians]`. Curve parameter `t` matches angle exactly at 90° knots and midpoints (up to ~0.92° rational parameterization difference elsewhere). |
| `AddPoint` / `PointCoordinates` / `Coerce3dPoint` | Lightweight `[x, y, z]` value helpers (do not create standalone point objects in B-Rep/STEP exports). |
| `TrimCurve` | Keeps `[t0, t1]` (`t0 < t1`); wrapping across a closed curve's seam (`t0 > t1`) is not supported. |
| `OffsetCurve` | Offsets planar curves (or straight 3D lines) in their plane with corner styles `1` (sharp), `2` (round), `4` (chamfer) and automatic self-intersection loop pruning. Raises `OFFSET_FAILED` when completely collapsed. |

---

## 3. Surface, Solid & Boolean Differences

| Function | Difference vs Stock Rhino |
| :--- | :--- |
| `AddBox` | Supports Rhino's 8-corner list `AddBox([p0..p7])`, 2-point bounds `AddBox(min_pt, max_pt)`, **and** 4-arg shorthand `AddBox(origin, dx, dy, dz)`. |
| `AddLoftSrf` | Supports `0` (`"normal"`), `1` (`"loose"`), `2` (`"straight"`), `3` (`"tight"`), `5` (`"uniform"`). `start`/`end` points and `4` (`"developable"`) are not supported yet. |
| `AddSweep1` | Approximates via Rotation-Minimizing Frames (RMF) and lofting; `closed=True` rails are not supported yet. |
| `AddPipe` | Exact mitered corners on polyline rails; `cap` supports `0` (open) and `1` (flat solid caps), not `2` (round hemisphere caps). |
| `BooleanUnion` / `BooleanDifference` / `BooleanIntersection` | **`delete_input` defaults to `True`** (Rhino defaults to `False` in some overloads) so intermediate tool solids do not clutter exports or trigger false `INTERSECTING` lints. Inputs must be closed solids (`CapPlanarHoles` first if open). `BooleanUnion` accepts either `([a, b, ...])` or `(a, b)`. |
| `TrimBrep` | Accepts a cutter surface/polysurface **or** a `Plane` / `[x, y, z]` origin; removes the side pointed to by the cutter normal and replaces the target object in-place with the primary kept piece. |
| `FilletEdges` | Constant-radius rolling-ball face surgery. Multi-edge corners mitre cleanly where 2–3 fillets meet; does not generate setback spherical corner patches. Concave edges must terminate on planar end faces. |
| `OffsetSurface` | Accepts a single surface (`create_solid=True` thickens into a closed solid; also supports 3-arg shorthand `OffsetSurface(srf, dist, True)`). Multi-face `PolySurface` shelling is not yet supported. |
| `BoundingBox` | Computed from adaptive tessellation within modeling tolerance. |
