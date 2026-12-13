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
- **Visual verification**: Always inspect `quad` (`Top | Perspective / Front | Right`) and check `lint` (`CLOSED_SOLID`, `CONTACT`, zero `INTERSECTING` / `NEAR_GAP` issues) before delivering CAD artifacts.

### Via CLI (`ceros` or `npx ceros`)
```bash
# Evaluate Python or JS script and emit STEP + 3DM + 3MF + GLB + Studio PNG + Blueprint SVG + Lint
ceros eval part.py --step part.step --3dm part.3dm --3mf part.3mf --glb part.glb --render preview.png --draw blueprint.svg --lint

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
- **Semantic Fillets, Chamfers & Shelling**:
  - `rs.FilletEdges(solid, "top_rim", 2.0)` & `rs.ChamferEdges(solid, "vertical", 3.0)` — accept `"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`, `None` (all), integer indices, or `[[x, y, z]]`.
  - `rs.Shell(solid, "top", 2.5)` — hollows multi-face solids opening `"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`, `[...]`, or `None` (closed void).
- **Mechanical, Sweep & Assembly Helpers**:
  - `rs.AddSweep2([rail1, rail2], shapes)`, `rs.AddHelix(start, dir, h, turns, r0, r1?)`, `rs.AddThread(origin, major_r, pitch, h, internal=False)`, `rs.ProjectCurveToSurface(crvs, srfs, dir)`, `rs.SectionBrep(brep, plane)`.
  - `rs.PlaceOn(moving, target, "top")`, `rs.ObjectMaterial(obj, metallic=0.8, roughness=0.25)`, `rs.ObjectColor(obj, "steel" | "#4E7FA8" | [r,g,b])`.
