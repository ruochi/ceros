---
name: ceros
description: Model exact NURBS curves, freeform surfaces, and trimmed B-Rep CAD solids with Ceros (`ceros` CLI or `ceros mcp` server) using Rhino's `rhinoscriptsyntax` (`rs.*`) in Python or JavaScript. Use when generating `.step`, `.glb`, `.stl`, `.obj`, dimensioned `.svg` engineering blueprints, or multi-view `.png` studio CAD renders.
---

# Ceros — NURBS & B-Rep CAD Skill for AI Agents

`ceros` is a zero-GPU, pure-Rust NURBS & Trimmed B-Rep CAD engine speaking Rhino's **`rhinoscriptsyntax` (`rs.*`)** natively in **both Python and JavaScript**.

Run `ceros spec` at any time for the compact ~450-token API reference.

## 1. Fast Workflow (MCP or CLI)

### Via MCP (`ceros mcp`)
Prefer the **fused 1-turn** `run_script` call to build, lint, render, and export in one round-trip:
```json
{
  "code": "b = rs.AddCylinder([0,0,0], 24, 15)\nh = rs.AddCylinder([0,0,-1], 26, 6)\npart = rs.BooleanDifference(b, h)[0]\nrs.FilletEdges(part, 'top', 1.5)\nrs.ObjectColor(part, 'steel')",
  "reset": true,
  "lint": true,
  "views": ["quad"],
  "out": "bushing.step"
}
```
- **Transactional safety**: If `run_script` hits a syntax, runtime, or B-Rep topology error, the document and script variables automatically roll back to the pre-call state. Use `tx` (`checkpoint`, `rollback`, `undo`, `reset`) for multi-step exploration.
- **Visual verification**: Always inspect `quad` (`Top | Perspective / Front | Right`) or `render_views` and check `lint` (`CLOSED_SOLID`, `CONTACT`, zero `INTERSECTING` / `NEAR_GAP` issues) before delivering `.step` / `.glb`.

### Via CLI (`ceros`)
```bash
# Evaluate Python or JS script and emit STEP + GLB + 4-view Studio PNG + 4-view Blueprint SVG + Lint JSON
ceros eval part.py --step part.step --glb part.glb --render preview.png --draw blueprint.svg --lint

# Standalone subcommands
ceros render part.py --out preview.png --view quad
ceros draw part.py --out blueprint.svg
ceros lint part.py --json
ceros inspect part.py
ceros spec
```

## 2. Coordinate & API Conventions

- **Coordinates**: Right-handed **Z-up** (`[x, y, z]`, `+X` right, `+Y` back, `+Z` up).
- **Angles**: Degrees in all `rs.*` functions (`rs.AddArc`, `rs.AddRevSrf`, `rs.RotateObject`).
- **Case-insensitive `rs.*`**: Both Rhino Python `PascalCase` (`rs.AddLoftSrf`) and JS `camelCase` (`rs.addLoftSrf`) work identically, along with Python keyword arguments (`cap=True`, `closed=False`, `create_solid=True`).
- **Object references**: Functions return object IDs (`"obj-1"`) or lists of IDs; single-element lists (`rs.AddLoftSrf(...)`) automatically unwrap where one object is expected.
- **Booleans delete inputs by default**: `rs.BooleanUnion([a, b])`, `rs.BooleanDifference(a, b)`, and `rs.BooleanIntersection(a, b)` require closed solids (`rs.CapPlanarHoles` first if needed) and remove input objects unless `delete_input=False` is passed.
- **Semantic Edge Fillets (`rs.FilletEdges`)**:
  - `rs.FilletEdges(solid, "top", 2.0)` — rounds top edges (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`, or `None` for all sharp mated edges).
  - Also accepts integer edge indices (matching `rs.DuplicateEdgeCurves(solid)`) or 3D proximity points `[[x, y, z], ...]`.
- **Relational Placement & Assembly Helpers**:
  - `rs.PlaceOn(moving, target, "top")` — places `moving` flush onto `target` along `"top"`, `"bottom"`, `"left"`, `"right"`, `"front"`, or `"back"` (`offset=0.0`).
  - `rs.ObjectMaterial(obj, metallic=0.8, roughness=0.25)` & `rs.ObjectColor(obj, "brass" | "#D4AF37" | [212, 175, 55])`.
