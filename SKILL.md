---
name: ceros
description: Model, import, inspect, and export exact NURBS curves, freeform surfaces, and trimmed B-Rep CAD solids with Ceros (`ceros` CLI or `ceros mcp` server) using Rhino's `rhinoscriptsyntax` (`rs.*`) in Python or JavaScript. Use when generating or converting `.step`, `.3dm`, `.3mf`, `.glb`, `.stl`, `.obj`, dimensioned `.svg` engineering blueprints, or multi-view `.png` studio CAD renders.
---

# Ceros — NURBS & B-Rep CAD Skill for AI Agents

`ceros` is a zero-GPU, pure-Rust NURBS & Trimmed B-Rep CAD engine speaking Rhino's **`rhinoscriptsyntax` (`rs.*`)** natively in **both Python and JavaScript**.

Run `ceros spec` at any time for the compact ~520-token API reference.

## 1. Fast Workflow (MCP or CLI)

### Via MCP (`ceros mcp`)
Prefer the **fused 1-turn** `run_script` call to build, lint, render, and export in one round-trip:
```json
{
  "code": "box = rs.AddBox([0,0,0], 50, 36, 22)\nrs.ChamferEdges(box, 'vertical', 3.0)\nrs.Shell(box, 'top', 2.5)\nrs.ObjectColor(box, 'steel')",
  "reset": true,
  "lint": true,
  "views": ["quad"],
  "out": "enclosure.step"
}
```
- **Import existing CAD/mesh files**: Call `import_cad({ "path": "existing.step" })` (supports `.step`, `.stp`, `.3dm`, `.stl`, `.obj`) to inspect, modify with booleans/fillets, or export to `.3dm` / `.3mf` / `.glb` / `.svg` / `.png`.
- **Transactional safety**: If `run_script` hits a syntax, runtime, or B-Rep topology error, `(document, variables)` automatically roll back to the pre-call state. Use `tx` (`checkpoint`, `rollback`, `undo`, `reset`) for multi-step exploration.
- **Visual verification & AI diagnostic styles**:
  - Pass `"views": ["diag"]` (or `"style": "diag"`) to render the **1920×1440 2×2 AI Diagnostic Master Sheet**:
    - `[A] TOP(XY) + FRONT(XZ) mm` calibrated millimeter rulers, `Z=0` datum, and `[P1..Pn]` part badges
    - `[B] TOPO+UV+NORMALS` trimmed NURBS `(u,v)` isocurves, magenta naked edges (`#FF00AA`), blue $G^1/G^2$ fillet seams (`#2563EB`), dark $G^0$ sharp creases, and red hazard-striped flipped backfaces
    - `[C] NURBS ZEBRA CURVATURE` analytical `_Zebra` reflection stripes exposing $G^0/G^1/G^2$ surface continuity
    - `[D] XRAY+LINT` translucent Fresnel X-ray, `Y=mid` section contour, `COLLIDE`/`GAP`/`NAKED` callouts, and automatic `4×` zoom-in defect crops
  - Use single diagnostic styles whenever needed: `"zebra"`, `"topo"`, `"ruler"`, `"xray"`, `"section"` (45°/135° hatched planar cuts + red collision cross-hatch + 3D cutaway), `"selectors"` (`[F0..Fn]` & `[E0..En]` canonical indices matching `rs.FilletEdges` / `rs.ChamferEdges` / `rs.Shell`), or `"studio"` (`["quad", "diag", "selectors:iso"]`).

### Via CLI (`ceros` or `npx ceros`)
```bash
# Evaluate Python or JS script and emit STEP + 3DM + 3MF + GLB + Studio PNG + 2x2 AI Debug Sheet + Blueprint SVG + Lint
ceros eval part.py --step part.step --3dm part.3dm --3mf part.3mf --glb part.glb --render preview.png --debug debug_2x2.png --draw blueprint.svg --lint

# Generate 2x2 1920x1440 AI Diagnostic Master Sheet or single-channel diagnostic renders
ceros debug part.py --out debug_2x2.png
ceros render part.py --out zebra.png --view perspective --style zebra
ceros render part.py --out section.png --view quad --style section
ceros render part.py --out selectors.png --view iso --style selectors

# Inspect, render, draw, lint, or convert an existing .step / .3dm / .stl / .obj file directly
ceros inspect part.step
ceros render part.3dm --out preview.png --view quad
ceros draw part.step --out blueprint.svg
ceros eval part.step --3mf part.3mf --glb part.glb
```

## 2. Coordinate & API Conventions

- **Coordinates & Angles**: Right-handed **Z-up** (`[x, y, z]`); angles in **degrees** (`rs.AddArc`, `rs.AddRevSrf`, `rs.RotateObject`).
- **Case-insensitive `rs.*`**: `rs.AddLoftSrf` == `rs.addLoftSrf` == `rs.add_loft_srf`; single-element return lists auto-unwrap where one object is expected.
- **Booleans delete inputs by default**: `rs.BooleanUnion([a, b])`, `rs.BooleanDifference(a, b)`, and `rs.BooleanIntersection(a, b)` require closed solids (`rs.CapPlanarHoles` first if needed) and delete input tools unless `delete_input=False`.
- **Semantic Fillets, Chamfers, Shelling & Visual Badge Addressing**:
  - `rs.FilletEdges(solid, "top_rim", 2.0)` & `rs.ChamferEdges(solid, "vertical", 3.0)` — accept `"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`, visual selector badge tags `"E0".."En"` (`"P1E28"`), `None` (all), integer indices, or `[[x, y, z]]`.
  - `rs.Shell(solid, "top", 2.5)` — hollows multi-face solids opening `"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`, `"F0".."Fn"`, `[...]`, or `None` (closed void).
- **SolidWorks-Grade Mechanical Engineering Features**:
  - **2D Profiles & 1-Step Solids**: `rs.AddRoundedRect(plane, w, h, r, centered=True)`, `rs.AddSlotCurve(p0_or_plane, p1_or_len, width)`, `rs.AddPolygon(plane, size, sides=6, across_flats=False)`, `rs.ExtrudeSolid(closed_crv, height_or_vec)`.
  - **ISO Metric Hole Wizard (`M1.6..M20`) & 3D-Printing Fasteners**: `rs.AddHole(solid, face="top", at=[[u,v],...], spec="M4", depth="through", kind="clearance" | "counterbore" | "countersink" | "tap_drill" | "threaded" | "hex_nut" | "heat_set" | "captive_nut", fit="exact" | "press" | "clearance" | "free" | "print_in_place", teardrop=False, sacrificial_bridge=0.0)` (aliases: `rs.AddCounterboreHole`, `rs.AddCountersinkHole`, `rs.AddTappedHole`, `rs.AddHexNutHole`, `rs.AddHeatSetHole`, `rs.AddCaptiveNutHole`, `rs.FastenerSpec("M4")`, `rs.PrintProfile("fdm" | "sla" | "cnc")`).
  - **Slots, Pockets, Bosses, Ribs, Snap-Fits, Maker Mounts & Patterns**: `rs.AddSlot`, `rs.AddPocket`, `rs.AddBoss`, `rs.AddRib`, `rs.AddSnapFit`, `rs.AddMount("gridfinity" | "skadis" | "gopro" | "vesa" | "extrusion2020" | "din35")`, `rs.CheckPrintability`, `rs.OrientForPrint`, `rs.AddAnchor`, `rs.PolarPattern`, `rs.LinearPattern`, `rs.GridPattern`, `rs.FacePlane(solid, face)`.
- **Sweeps & Assembly Helpers**:
  - `rs.AddSweep2([rail1, rail2], shapes)`, `rs.AddHelix(start, dir, h, turns, r0, r1?)`, `rs.AddThread(origin, major_r, pitch, h, internal=False)`, `rs.ProjectCurveToSurface(crvs, srfs, dir)`, `rs.SectionBrep(brep, plane)`.
  - `rs.PlaceOn(moving, target, "top")`, `rs.ObjectMaterial(obj, metallic=0.8, roughness=0.25)`, `rs.ObjectColor(obj, "steel" | "#4E7FA8" | [r,g,b])`.
