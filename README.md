# Ceros

**A ~2.0 MB native / ~1.8 MB WASM pure-Rust rational NURBS & Trimmed B-Rep CAD engine built for AI agents — CLI, WASM, and stdio MCP server.**

Ceros brings true double-precision **rational NURBS curves, `G2` freeform surfaces, trimmed B-Rep booleans, semantic rolling-ball edge fillets, Gauss-integrated mass properties, deterministic assembly contact linting, and zero-GPU Studio `.png` / 4-view blueprint `.svg` / ISO 10303-21 `.step` / `.glb` / `.stl` / `.obj` export** into a single self-contained pure-Rust binary—speaking Rhino's **`rhinoscriptsyntax` (`rs.*`)** natively in **both Python and JavaScript** with zero C/C++ dependencies and zero GPU required.

| Capability | Desktop Rhino / OpenCASCADE (`pythonocc`) | Polyhedral Mesh CSG (`bpy` / Mesh DSLs) | **Ceros** |
| :--- | :--- | :--- | :--- |
| **Geometry Kernel** | Exact rational NURBS & Trimmed B-Rep | Faceted polygon / triangle meshes | **Exact rational NURBS & Trimmed B-Rep (`f64`)** |
| **Freeform `.step` Export** | Exact `B_SPLINE_SURFACE_WITH_KNOTS` | Planar facets or analytic primitives only | **Exact rational `B_SPLINE_SURFACE_WITH_KNOTS` (AP214)** |
| **Agent Scripting Language** | `rhinoscriptsyntax` / verbose C++ wrappers | Verbose `bpy` or custom bespoke DSL | **Zero-shot `rhinoscriptsyntax` (`rs.*`) in Python & JS** |
| **Install / Binary Footprint** | ~180 MB (`OCCT`) – 4+ GB (`Rhino`) | ~1.8 MB (custom Rust) – 950 MB (`Blender`) | **~2.0 MB native binary · ~1.8 MB `.wasm`** |
| **Runtime & GPU Dependency** | Python / C++ / Desktop license | Headless CPU or OpenGL | **Zero runtime deps · Zero GPU (2× SSAA CPU Studio)** |
| **License** | Commercial / LGPL | GPL-3.0 | **MIT** |

## Zero-GPU Studio Showcase

| Machined Steel Flange ([`examples/flange.js`](examples/flange.js)) | Ceramic Mug & Copper Coaster ([`examples/mug_assembly.py`](examples/mug_assembly.py)) | Thickened NURBS Vase ([`examples/vase.py`](examples/vase.py)) |
| :---: | :---: | :---: |
| ![Machined Flange](docs/assets/flange_quad.png) | ![Mug Assembly](docs/assets/mug_quad.png) | ![Ceramic Vase](docs/assets/vase_quad.png) |
| B-Rep booleans + semantic `rs.filletEdges(body, "top_rim", 1.8)` | Pipe handle union + `rs.PlaceOn` + `CONTACT` lint | Cubic NURBS revolve + `rs.OffsetSurface(..., create_solid=True)` |

---

## Features

- **Zero-Shot Bilingual `rhinoscriptsyntax` (`rs.*`)**: LLMs already know `rhinoscriptsyntax` from pretraining. Both Rhino Python (`import rhinoscriptsyntax as rs`, `rs.AddLoftSrf`, `for i in range(n):`, keyword args) and JavaScript/TypeScript (`const s = rs.addLoftSrf(...)`, `Math.PI`) execute directly inside Ceros's zero-dependency interpreter (`~100` `rs.*` functions; `PascalCase`, `camelCase`, and `snake_case` all work).
- **True Rational NURBS & Trimmed B-Rep Kernel (`ceros-core` + `ceros-brep`)**:
  - Exact conics & quadrics (circles, arcs, ellipses, spheres, cylinders, cones, tori), global interpolation, `AddLoftSrf`, `AddRevSrf`, `AddSweep1` (RMF), mitered `AddPipe`, extrusions with automatic Rhino-style `CreaseSplitting`, and nested planar regions (`AddPlanarSrf`).
  - Marching surface–surface intersection (SSI), trimmed B-Rep `BooleanUnion` / `BooleanDifference` / `BooleanIntersection` (including coplanar faces and hollow internal voids), `SplitBrep`, `TrimBrep`, `CapPlanarHoles`, and `JoinSurfaces`.
  - Direct face-surgery rolling-ball solid edge fillets (`rs.FilletEdges`) supporting **semantic edge selectors** (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`), edge indices, or 3D proximity points—no fragile topology index guessing.
  - Planar curve offsets (with swallowtail self-intersection pruning) and thickened freeform solid offsets (`rs.OffsetSurface(..., create_solid=True)`).
  - Gauss–Legendre & Dunavant quadrature area, volume, centroids (with error bounds), principal curvatures, closest-point, and pairwise clearance (`rs.ObjectDistance`).
- **Transactional Safety & Deterministic Assembly Lint**:
  - Copy-on-write session snapshots (`checkpoint`, `rollback`, `undo`, `reset`) with **automatic atomic rollback** on script or B-Rep topology errors—failed turns never leave broken geometry in the scene.
  - Relational assembly placement (`rs.PlaceOn(part, base, "top")`, `rs.AlignObjects`) paired with `ceros lint`, auditing `CLOSED_SOLID` vs `OPEN_SHELL` / `DEGENERATE` and classifying pairwise multi-part relations into `CONTACT`, `INTERSECTING` (penetration error), `NEAR_GAP` (floating part warning), or `DISJOINT`.
- **Zero-GPU Studio Visuals, Engineering Blueprints & CAD Exports**:
  - Multi-view (`quad`, `perspective`, `top`, `front`, `right`, `iso`) 2×2 supersampled GGX + SSAO + soft-shadow Studio `.png` renderer with non-seam B-Rep feature edges.
  - 4-view (`TOP`, `ISO`, `FRONT`, `RIGHT`) hidden-line-removed vector `.svg` engineering blueprints (`ceros draw`) with solid visible outlines, dashed hidden structure, and automatic dimension callouts.

---

## Export & Visual Format Matrix

| Format | Flag / Extension | Geometry Representation | Units & Notes |
| :--- | :--- | :--- | :--- |
| **STEP (ISO 10303-21 AP214)** | `--step` / `.step`, `.stp` | Exact rational/non-rational `B_SPLINE_SURFACE_WITH_KNOTS`, `MANIFOLD_SOLID_BREP` / `BREP_WITH_VOIDS` / `SHELL_BASED_SURFACE_MODEL`, `PCURVE` trims | `mm` (default), `cm`, `m`, `inch` — opens directly in Rhino, SolidWorks, Fusion 360, FreeCAD, OCCT |
| **glTF 2.0 Binary** | `--glb` / `.glb` | Watertight adaptive triangle mesh, named part nodes, linear PBR `metallicRoughness`, Z-up → glTF Y-up | Scaled to metres per `--unit` |
| **Binary STL** | `--stl` / `.stl` | Binary facet normals + triangles | Model units (3D printing / CAM) |
| **Wavefront OBJ** | `--obj` / `.obj` | Named `o <part>` meshes (`v`/`vt`/`vn`/`f`) + 3D NURBS curve polylines (`l`) | Model units |
| **openNURBS B-Rep JSON** | `--onbrep` / `.brep.json` | Sewn topological `ON_Brep` tables (`surfaces`, `c3`, `c2`, `vertices`, `edges`, `trims`, `loops`, `faces`) | Model units (`.3dm` bridge) |
| **Studio Preview PNG** | `--render` / `.png` | 2× SSAA zero-GPU shaded viewport (`quad` 4-up default, or `perspective`/`top`/`front`/`right`/`iso`) | HUD dimension overlay |
| **Engineering Blueprint SVG** | `--draw` / `.svg` | 1200×900 4-view software Z-buffer HLR technical drawing (solid visible + dashed hidden + `dx/dy/dz` dimensions) | Vector CAD sheet |

*(Note: Ceros `v0.1.0` is currently export-only; see [`ROADMAP.md`](ROADMAP.md) for planned CAD/mesh importers and current limitations.)*

---

## Quickstart

```bash
git clone https://github.com/ruochi/ceros.git
cd ceros
cargo build --release

./target/release/ceros eval --step vase.step --glb vase.glb --render vase.png --draw vase.svg --lint <<'EOF'
import rhinoscriptsyntax as rs

profile = rs.AddInterpCurve([[16.0, 0, 0], [26.0, 0, 18.0], [15.0, 0, 46.0], [20.0, 0, 68.0]])
outer = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]])
vase = rs.OffsetSurface(outer, -2.2, create_solid=True)
foot = rs.AddCylinder([0, 0, 0], 3.5, 15.0)
rs.PlaceOn(vase, foot, "top")
rs.DeleteObjects([profile, outer])
rs.ObjectColor(vase, "#4E7FA8")
rs.ObjectColor(foot, "#2F3640")
EOF
```

### CLI Subcommands

```bash
ceros spec                                              # ~460-token rhinoscriptsyntax cheat sheet for LLMs
ceros eval examples/flange.js --step flange.step --lint # Transactional eval + CAD export + contact lint
ceros render examples/l_bracket.py --out bracket.png    # 4-view zero-GPU Studio PNG
ceros draw examples/flange.js --out flange.svg          # Dimensioned 4-view HLR engineering blueprint
ceros lint examples/mug_assembly.py --json              # Manifold & pairwise assembly contact graph
ceros inspect examples/twisted_bottle.py                # NURBS control points/knots + exact Gauss mass props
ceros mcp                                               # Start JSON-RPC 2.0 stdio MCP server
```

---

## For AI Agents

Ceros is built for drop-in use by coding and CAD agents via **MCP**, **CLI**, or **Agent Skills**:

- **One-line agent setup** — paste into Claude Code, Codex, Cursor, or Antigravity:
  ```text
  Run `curl -fsSL https://raw.githubusercontent.com/ruochi/ceros/main/docs/agent-setup.md`, read all of it, and set up Ceros for me.
  ```
- **Agent Setup Runbook**: [`docs/agent-setup.md`](docs/agent-setup.md)
- **Agent Skill**: [`SKILL.md`](SKILL.md) (teaches the fused 1-turn `run_script(code, lint: true, views: ["quad"], out: "part.step")` loop)
- **Machine-Readable Index**: [`llms.txt`](llms.txt)
- **Rhino Compatibility & Differences**: [`docs/RHINO_DIFF.md`](docs/RHINO_DIFF.md)
- **Roadmap & Current Limitations**: [`ROADMAP.md`](ROADMAP.md)
- **Architecture & Contributor Guide**: [`AGENTS.md`](AGENTS.md)

### MCP Server Configuration (`ceros mcp`)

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

- `crates/ceros-core` — Zero-dependency `f64` rational NURBS math, `CreaseSplitting`, SSI intersection, rolling-ball fillets, offsets, Gauss quadrature, and adaptive tessellation.
- `crates/ceros-brep` — Trimmed B-Rep booleans, semantic edge fillets, assembly contact-graph `lint`, zero-GPU Studio PNG & HLR SVG blueprint renderer, and `.step` / `.glb` / `.stl` / `.obj` / `ON_Brep` exporters.
- `crates/ceros-lang` — Copy-on-write transactional `Session` & zero-dependency bilingual Rhino Python + JavaScript/TypeScript `rhinoscriptsyntax` (`rs.*`) interpreter.
- `crates/ceros-cli` — Unified `ceros` CLI (`eval`, `render`, `draw`, `inspect`, `lint`, `spec`, and `mcp` stdio server).
- `crates/ceros-wasm` — `wasm-bindgen` bindings (`CerosSession`) compiling to a standalone `~1.8 MB` `.wasm` module.

## License

[MIT](LICENSE)
