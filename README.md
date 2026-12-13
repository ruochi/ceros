# Ceros

**Zero-GPU pure-Rust NURBS & B-Rep CAD engine for AI agents — speaking Rhino's `rhinoscriptsyntax` natively.**

Ceros brings true rational **NURBS curves, freeform surfaces, trimmed B-Rep booleans, rolling-ball edge fillets, Gauss-integrated mass properties, and ISO 10303-21 `.step` / `.glb` / `.obj` / `.stl` / `.svg` / `.png` studio rendering** into a single compact pure-Rust binary (CLI, WASM, and stdio MCP server) with zero C/C++ dependencies and zero GPU required.

Unlike polyhedral mesh modelers that approximate curved industrial designs with faceted polygons, Ceros preserves **exact rational B-splines** (`G2` freeform lofts, revolves, sweeps, pipes, and trimmed B-Reps) while letting LLMs write the **`rhinoscriptsyntax` (`rs.*`)** scripts they already know from pretraining—in either **Python** or **JavaScript** syntax.

## Zero-GPU Studio Showcase

| Machined Steel Flange ([`examples/flange.js`](examples/flange.js)) | Ceramic Mug & Copper Coaster ([`examples/mug_assembly.py`](examples/mug_assembly.py)) | Thickened NURBS Vase ([`examples/vase.py`](examples/vase.py)) |
| :---: | :---: | :---: |
| ![Machined Flange](docs/assets/flange_quad.png) | ![Mug Assembly](docs/assets/mug_quad.png) | ![Ceramic Vase](docs/assets/vase_quad.png) |
| B-Rep booleans + semantic `rs.filletEdges(body, "top_rim", 1.8)` | Pipe handle union + `rs.PlaceOn` + `CONTACT` lint | Cubic NURBS revolve + `rs.OffsetSurface(..., create_solid=True)` |

---

## Highlights

- **Zero-Shot `rhinoscriptsyntax` (`rs.*`)**: Both Python (`rs.AddLoftSrf`, `for i in range(n):`, keyword args) and JavaScript (`const s = rs.addLoftSrf(...)`, `Math.PI`) idioms work out of the box—no bespoke DSL manual required.
- **True Rational NURBS & Trimmed B-Rep Kernel (`ceros-core` + `ceros-brep`)**:
  - Exact circles, arcs, spheres, cylinders, cones, tori, global curve interpolation, revolve, loft, extrude, RMF sweep1, mitered pipes, planar curves with nested holes.
  - Surface–surface intersection (SSI), trimmed B-Rep `booleanUnion` / `booleanDifference` / `booleanIntersection`, `splitBrep`, `trimBrep`, `capPlanarHoles`, `joinSurfaces`.
  - Rolling-ball solid edge fillets (`rs.filletEdges`) with **semantic edge selectors** (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"convex"`, `"concave"`, `"top_rim"`, `"bottom_rim"`) or 3D proximity points.
  - Planar curve offsets (with self-intersection pruning) and thickened solid surface offsets (`rs.offsetSurface`).
  - Gauss–Legendre area, volume, centroid, curvature, closest-point, and pairwise clearance (`rs.objectDistance`).
- **Transactional Agent Loop & Assembly Lint**:
  - Automatic rollback on script or topological error, copy-on-write `checkpoint` / `undo` / `reset`, and deterministic pairwise contact graph (`CONTACT`, `INTERSECTING`, `NEAR_GAP`, `DISJOINT`, `OPEN_SHELL`).
- **Zero-GPU Studio Preview & CAD Delivery**:
  - Multi-view (`quad`, `perspective`, `top`, `front`, `right`) supersampled studio PNG renderer with silhouette edges & SSAO.
  - Dimensioned vector `.svg` technical blueprints with visible + hidden dashed lines (`ceros draw`).
  - Pure-Rust **AP214 `.step`** (exact rational B-spline `MANIFOLD_SOLID_BREP` / `BREP_WITH_VOIDS`), binary PBR **`.glb`**, **`.stl`**, **`.obj`**, and openNURBS B-Rep JSON bridge for **`.3dm`**.

---

## Quickstart

```bash
cargo build --release
./target/release/ceros eval --step vase.step --glb vase.glb --render vase.png --draw vase.svg --lint <<'EOF'
import rhinoscriptsyntax as rs

profile = rs.AddInterpCurve([[16.0, 0, 0], [26.0, 0, 18.0], [15.0, 0, 46.0], [20.0, 0, 68.0]])
body = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]])
solid = rs.OffsetSurface(body, -2.2, create_solid=True)
rs.DeleteObject(profile)
rs.DeleteObject(body)
rs.ObjectColor(solid, "#4E7FA8")
EOF
```

### CLI Subcommands

```bash
ceros eval part.py --step part.step --glb part.glb --render preview.png --draw blueprint.svg --lint
ceros render examples/flange.js --out flange.png --view quad
ceros draw examples/flange.js --out flange.svg
ceros lint examples/mug_assembly.py --json
ceros inspect examples/flange.js
ceros spec   # Compact ~450-token API cheat sheet for LLM context injection
ceros mcp    # Start JSON-RPC 2.0 stdio MCP server
```

### MCP Server (`ceros mcp`)

```json
{
  "mcpServers": {
    "ceros": {
      "command": "ceros",
      "args": ["mcp"]
    }
  }
}
```

---

## Workspace Layout

- `crates/ceros-core` — Zero-dependency double-precision NURBS math, SSI intersection, fillets, offsets, Gauss quadrature, and adaptive tessellation.
- `crates/ceros-brep` — Trimmed B-Rep solids, booleans, semantic edge fillets, assembly contact lint, studio PNG / blueprint SVG renderer, and `.step` / `.glb` / `.stl` / `.obj` exporters.
- `crates/ceros-lang` — Transactional modeling document & bilingual Python/JS `rhinoscriptsyntax` (`rs.*`) interpreter.
- `crates/ceros-cli` — Unified `ceros` CLI (`eval`, `render`, `draw`, `inspect`, `lint`, `spec`, `mcp` stdio server).
- `crates/ceros-wasm` — WebAssembly bindings for browser & Node.js.

## License

[MIT](LICENSE)
