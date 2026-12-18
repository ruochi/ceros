# Ceros

**A ~2.5 MB native / ~800 KB gzipped WASM pure-Rust parametric mechanical B-Rep & rational NURBS CAD engine built for AI agents — CLI, Universal WebAssembly, Browser CAD Studio, and stdio MCP server.**

[**Live WebAssembly CAD Playground →**](https://ruochi.github.io/ceros/) · [**Releases (macOS / Linux / Windows / WASM)**](https://github.com/ruochi/ceros/releases) · [**Agent Skill (`SKILL.md`)**](SKILL.md) · [**`rhinoscriptsyntax` Compatibility (`docs/RHINO_DIFF.md`)**](docs/RHINO_DIFF.md) · [**Roadmap (`ROADMAP.md`)**](ROADMAP.md)

Ceros combines **SolidWorks-grade mechanical engineering features** (`rs.AddHole` / `rs.AddCounterboreHole` / `rs.AddCountersinkHole` / `rs.AddHexNutHole` ISO `M1.6–M20` fastener wizard, `rs.AddSlot` adjustment slots, `rs.AddPocket` & `rs.AddBoss`, `rs.AddRib` structural gussets, `rs.PolarPattern` / `rs.GridPattern`, DFM `min_wall` thickness linting) with **true double-precision rational NURBS curves, `G2` freeform surfaces, trimmed B-Rep booleans, multi-face solid shelling (`rs.Shell`), semantic rolling-ball fillets & chamfers (`rs.FilletEdges`, `rs.ChamferEdges`), watertight helical threads (`rs.AddThread`), a Multi-Channel `2×2` AI Visual Diagnostic Renderer (`ceros debug`, `--style diag|zebra|topo|section|selectors|xray|ruler`), and bidirectional `.step` / `.3dm` / `.stl` / `.obj` + `.3mf` / `.glb` / 4-view `.svg` export** in a single self-contained pure-Rust binary—speaking **`rhinoscriptsyntax` (`rs.*`)** natively in **both Python and JavaScript** with zero C/C++ dependencies and zero GPU required.

| Capability | Desktop CAD / OpenCASCADE (`pythonocc` / `build123d`) | Polyhedral Mesh CSG (`bpy` / Mesh DSLs) | **Ceros (`v0.3.0`)** |
| :--- | :--- | :--- | :--- |
| **Geometry Kernel** | Exact rational NURBS & Trimmed B-Rep | Faceted polygon / triangle meshes | **Exact rational NURBS & Trimmed B-Rep (`f64` + `TriBvh`)** |
| **Mechanical & Surfacing Ops** | Parametric features + freeform surfacing | Mesh booleans & bevels only | **ISO `M1.6–M20` Hole Wizard, Slots, Pockets, Bosses, Gusset Ribs, Patterns + `G2` NURBS Loft/Sweep2/Fillet/Shell** |
| **AI Visual Self-Diagnosis** | Plain shaded screenshot (no topology cues) | Plain shaded mesh preview | **`2×2` AI Diagnostic Sheet (mm Rulers, Naked/Backface/UV Topo, `_Zebra`, Hatched Section Collisions, `4×` Defect Zoom, `F0..E0` Badges)** |
| **CAD Import & Export** | `.step`, `.3dm`, `.iges`, meshes | Mesh `.glb` / `.stl` / `.obj` (faceted `.step`) | **Bidirectional `.step` (AP214), `.3dm` (openNURBS), `.stl`, `.obj` + `.3mf`, `.glb`, `.svg`, `.png`** |
| **Agent Scripting Language** | `rhinoscriptsyntax` / verbose C++ or COM APIs | Verbose `bpy` or custom bespoke DSL | **Zero-shot `rhinoscriptsyntax` (`rs.*`) in Python & JS (~130 fns)** |
| **Install / Binary Footprint** | ~500 MB (`OCCT`) – 15+ GB (`SolidWorks`/`Rhino`) | ~1.8 MB (custom Rust) – 950 MB (`Blender`) | **~2.5 MB native binary · ~800 KB gzipped `.wasm` (`npx`)** |
| **Runtime & GPU Dependency** | Python / C++ / Windows COM / Desktop license | Headless CPU or OpenGL | **Zero runtime deps · Zero GPU (2× SSAA CPU Studio + Browser Studio)** |
| **License** | Commercial / LGPL | GPL-3.0 | **MIT** |

---

## Zero-GPU Studio Showcase

| Machined Steel Flange ([`examples/flange.js`](examples/flange.js)) | Ceramic Mug & Copper Coaster ([`examples/mug_assembly.py`](examples/mug_assembly.py)) | Thickened NURBS Vase ([`examples/vase.py`](examples/vase.py)) |
| :---: | :---: | :---: |
| ![Machined Flange](docs/assets/flange_quad.png) | ![Mug Assembly](docs/assets/mug_quad.png) | ![Ceramic Vase](docs/assets/vase_quad.png) |
| B-Rep booleans + semantic `rs.filletEdges(body, "top_rim", 1.8)` | Pipe handle union + `rs.PlaceOn` + `CONTACT` lint | Cubic NURBS revolve + `rs.OffsetSurface(..., create_solid=True)` |

| Shelled & Chamfered Enclosure ([`examples/enclosure_shell.py`](examples/enclosure_shell.py)) | ISO Metric M12 Threaded Stud ([`examples/threaded_stud.py`](examples/threaded_stud.py)) | NEMA-17 Motor Bracket & 608 Bearing Hub ([`examples/nema17_motor_bracket.py`](examples/nema17_motor_bracket.py)) |
| :---: | :---: | :---: |
| ![Shelled Enclosure](docs/assets/enclosure_quad.png) | ![ISO Metric Threaded Stud](docs/assets/threaded_stud_quad.png) | ![NEMA-17 Motor Bracket](docs/assets/nema17_quad.png) |
| `rs.ChamferEdges(box, "vertical", 3.5)` + `rs.Shell(box, "top", 2.5)` | Watertight `rs.AddThread([0, 0, 7], 6.0, 1.75, 16.0)` + `CONTACT` hex base | `AddRib` gussets + `M3` counterbore/countersink + `M4` `AddSlot` + `M3` `AddHexNutHole` + `608` `AddPocket` |

| `2×2` AI Visual Diagnostic Sheet (`ceros debug` / `--style diag`) | NURBS `_Zebra` Reflection Stripes (`--style zebra`) | Set-of-Mark `F0..Fn` / `E0..En` Map (`--style selectors`) |
| :---: | :---: | :---: |
| ![2x2 AI Diagnostic Master Sheet](docs/assets/nema17_diag_2x2.png) | ![NURBS Zebra Stripes](docs/assets/impeller_zebra.png) | ![B-Rep Face & Edge Selectors](docs/assets/flange_selectors.png) |
| Ortho mm rulers + trimmed UV/naked edges + `_Zebra` + X-Ray/Lint | Analytical NURBS $G^0/G^1/G^2$ curvature continuity on 10-part impeller | Direct visual index tags for `FilletEdges`, `Shell`, `AddHole`, `AddPocket` |

---

## What's New in `v0.3.x`

- **3D Printing Craftsmanship, DFM & Maker Ecosystem Kits (`ceros-brep::{mech, print_kits, lint}`)**:
  - **Process Profiles & Fit Allowances**: `rs.PrintProfile("fdm" | "sla" | "cnc", nozzle=0.4, layer_height=0.2, xy_comp=0.0)` and `fit="exact" | "press" | "clearance" | "free" | "print_in_place"` automatic radial/slot allowance compensation across holes, pockets, shafts, and slots.
  - **Support-Free 3D-Printed Fasteners & Snap-Fits**: `rs.AddHole(..., kind="heat_set" | "captive_nut", teardrop=True, sacrificial_bridge=0.2)` (stepped brass heat-set insert bores, side/top captive nut slots, `45°` horizontal overhang-free teardrop bores, and `0.2 mm` 1-layer sacrificial counterbore bridges), plus parametric cantilever `rs.AddSnapFit` hook/slot pairs.
  - **6 Standard Maker Mounts (`rs.AddMount`)**: One-call watertight `CLOSED_SOLID` bases/interfaces for `"gridfinity"` (42 mm magnetic grid), `"skadis"` (IKEA pegboard hooks), `"gopro"` (2-finger / 3-finger action cam tabs), `"vesa"` (`75×75` / `100×100`), `"extrusion2020"` (2020 V/T-slot), and `"din35"` (35 mm DIN rail clip).
  - **Overhang / Bed-Adhesion DFM & Multi-Part Teardown Metadata**: `rs.CheckPrintability` / `rs.OrientForPrint` (`ceros lint --dfm fdm`), multi-object named `<object>` `.3mf` export for Bambu Studio / OrcaSlicer / PrusaSlicer, `.glb` analytic curvature / B-Rep topology / `rs.AddAnchor` / collision-free 3D `explodeOffset` export, and interactive `# @param` sliders in the Browser CAD Studio.
- **SolidWorks-Grade Mechanical Engineering Feature Layer (`ceros-brep::mech` + Unified `rs.*` Superset)**:
  - **ISO Metric Fastener & Hole Wizard (`M1.6`–`M20`)**: `rs.AddHole`, `rs.AddCounterboreHole` (ISO 4762 socket-head), `rs.AddCountersinkHole` (ISO 10642 `90°` flat-head), `rs.AddTappedHole` (ISO 261 pilot drill or helical internal tap), `rs.AddHexNutHole` (ISO 4032 captive hex-nut trap), and `rs.FastenerSpec("M4")`, with automatic local surface touch-down on stepped parts and guaranteed `through_all` penetration.
  - **Slots, Pockets, Bosses, Gusset Ribs & Patterns**: `rs.AddSlot` (stadium belt/rail adjustment slots accepting `"M4"` clearance or mm), `rs.AddPocket` & `rs.AddBoss` (circular bearing seats, rounded-rect pads, or custom closed curves with thickness-safe root embedding), `rs.AddRib` (triangular structural gusset ribs welded cleanly into L-junctions), `rs.AddRoundedRect` / `rs.AddSlotCurve` / `rs.AddPolygon` / `rs.ExtrudeSolid`, and `rs.PolarPattern` / `rs.LinearPattern` / `rs.GridPattern` (with one-step `union_to` / `subtract_from` and JS trailing `{ key: value }` options objects).
  - **DFM Minimum Wall-Thickness Audit**: `ceros lint` raycasts inward opposing-wall thickness (`min_wall` in mm) across closed solids and warns on fragile `< 0.60 mm` walls risky for CNC or FDM 3D printing.
- **Multi-Channel AI Visual Diagnostic Renderer (`ceros debug`, `--style`, MCP `views: ["diag"]`)**:
  - **Default `1920×1440` `2×2` AI Diagnostic Master Sheet (`--style diag`)**: Combines `[A]` calibrated orthographic millimeter rulers, `Z=0` datum & `[P1..Pn]` part badges; `[B]` trimmed NURBS `(u, v)` isocurves, magenta naked-edge loops (`#FF00AA`), blue $G^1/G^2$ tangent fillet rails, and red hazard-striped flipped backfaces; `[C]` analytical Rhino `_Zebra` reflection stripes; and `[D]` Fresnel X-Ray, `Y=mid` section contour, `COLLIDE` / `GAP` / `NAKED` callouts, and automatic **`4×` zoomed-in defect inset crops**.
  - **Parameterized Single-Mode Channels**: `studio`, `diag`, `topo`, `zebra`, `ruler`, `xray`, `section` (4-way `45°/135°` mechanical cross-section tomography highlighting multi-part volumetric collisions in bright red cross-hatch), and `selectors` (depth-culled `[F0..Fn]` face & `[E0..En]` edge badges directly accepted as string selectors like `"F2"` or `"E28"` across `rs.*`).

## Previous Highlights (`v0.2.0`)

- **Multi-Face Solid Shelling, Edge Chamfers & Mechanical Primitives**:
  - `rs.Shell(solid, open_faces, thickness)` (`rs.ShellPolysurface`) hollows closed multi-face B-Rep solids (boxes, cylinders, cones, chamfered housings, non-convex L-brackets, and closed internal `BREP_WITH_VOIDS` cavities) using semantic face selectors (`"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`), indices, or 3D points.
  - `rs.ChamferEdges(solid, edges, distance)` performs symmetric B-Rep face-surgery chamfers with all semantic edge selectors (`"vertical"`, `"top_rim"`, `"convex"`, `"concave"`, `None`, etc.).
  - `rs.AddSweep2([rail1, rail2], shapes, closed=False)`, `rs.AddHelix` / `rs.AddSpiral`, watertight closed solid ISO-metric 60° V-threads `rs.AddThread(origin, major_r, pitch, height, internal=False)`, `rs.ProjectCurveToSurface`, and `rs.SectionBrep` (`rs.AddSrfSectionCrvs`).
- **Bidirectional Pure-Rust `.3dm`, `.step`, `.stl`, `.obj` + Multi-Color `.3mf`**:
  - Native openNURBS v60 **Rhino `.3dm`** binary writer & v60/v70/v80 reader (`ceros_brep::{export_3dm, import_3dm}`), verified bidirectionally against McNeel `rhino3dm` with zero C++.
  - Pure-Rust **STEP AP214 importer** (rational B-splines + analytic `PLANE` / `CYLINDRICAL_SURFACE` / `CONICAL_SURFACE` / `SPHERICAL_SURFACE` / `TOROIDAL_SURFACE` + `PCURVE` trims), **`.stl` importer** (auto binary/ASCII with coplanar planar B-Rep face merging), **`.obj` importer**, and **`.3mf` exporter** (PKZIP + Deflate + `#RRGGBBFF` multi-part slicer materials).
- **`TriBvh` Acceleration & ~15× Smaller Compact `.step` / `.svg`**:
  - Flat contiguous AABB `TriBvh` accelerates ray-parity inside/outside queries and volumetric clearance linting (`4×–6×` speedup).
  - Clamped cubic `B_SPLINE_CURVE_WITH_KNOTS` & collinear 2-point `EDGE_CURVE`/`PCURVE` fitting shrinks `.step` exports ~8×–15×; 16×16 Hi-Z tile pyramid + Ramer–Douglas–Peucker `<path>` chaining shrinks 4-view `.svg` blueprints ~12×–20×.
- **Universal Zero-Tool WASM, `npx ceros`, & Live Browser CAD Studio**:
  - Zero-`wasm-bindgen` C-ABI `ceros_wasm.wasm` (~750 KB gzipped), Node 18+ `npm/` CLI & MCP package, 4-OS GitHub Release workflow, and zero-backend Browser CAD Playground ([`docs/playground/`](docs/playground/)).

---

## Bidirectional CAD, Manufacturing & Visual Format Matrix

| Format | Direction | CLI Flag / Extension | Geometry Representation & Notes |
| :--- | :---: | :--- | :--- |
| **STEP (ISO 10303-21 AP214)** | **Import & Export** | `--step`, `--import` / `.step`, `.stp` | Exact rational `B_SPLINE_SURFACE_WITH_KNOTS`, clamped cubic spline edges, analytic surfaces on import, `MANIFOLD_SOLID_BREP` / `BREP_WITH_VOIDS`, `PCURVE` trims (`mm`, `cm`, `m`, `inch`) |
| **Rhino openNURBS (`.3dm`)** | **Import & Export** | `--3dm`, `--import` / `.3dm` | Pure-Rust openNURBS v60 binary archive (`ON_NurbsCurve`, `ON_NurbsSurface`, `ON_Brep` with 2D `c2` trim loops, part names & RGB colors); reads v60/v70/v80 |
| **3D Manufacturing (`.3mf`)** | **Export** | `--3mf` / `.3mf` | Pure-Rust 3MF Core Spec v1.2 OPC PKZIP + Deflate archive with welded manifold meshes, unit metadata, and per-part `#RRGGBBFF` sRGB materials |
| **glTF 2.0 Binary (`.glb`)** | **Export** | `--glb` / `.glb` | Watertight adaptive triangle mesh, named part nodes, linear PBR `metallicRoughness`, Z-up → glTF Y-up (scaled to metres) |
| **STL (`.stl`)** | **Import & Export** | `--stl`, `--import` / `.stl` | Binary STL export; auto-detected binary/ASCII STL import with coplanar connected-triangle merging into trimmed planar B-Rep faces |
| **Wavefront OBJ (`.obj`)** | **Import & Export** | `--obj`, `--import` / `.obj` | Named `o`/`g` meshes (`v`/`vn`/`f` tri/quad/n-gon) + 3D NURBS curve polylines (`l`) |
| **openNURBS B-Rep JSON** | **Export** | `--onbrep` / `.brep.json` | Sewn topological `ON_Brep` tables (`surfaces`, `c3`, `c2`, `vertices`, `edges`, `trims`, `loops`, `faces`) |
| **Studio Preview PNG** | **Export** | `--render` / `.png` | 2× SSAA zero-GPU GGX + SSAO + soft-shadow shaded viewport (`quad` 4-up default, or `perspective`/`top`/`front`/`right`/`iso`) |
| **Engineering Blueprint SVG** | **Export** | `--draw` / `.svg` | 1200×900 4-view Hi-Z HLR technical drawing (chained `<path>` visible outlines + dashed hidden lines + `dx/dy/dz` dimensions) |

---

## Reproducible 10-Task Industrial CAD Benchmark

Measured via [`python3 bench/run_bench.py`](bench/run_bench.py) (Apple Silicon single-thread native release binary; full raw data in [`bench/results.json`](bench/results.json)). Every task verifies watertight `CLOSED_SOLID` manifold topology, pairwise `ceros lint` contact accuracy, structural validity across `.step` (zero dangling `#id`s), `.3dm`, `.3mf` (ZIP CRC + XML), `.glb`, `.svg`, `.png`, and **bidirectional `.step` + `.3dm` re-import round-trip**:

| # | Task | Lang | Tokens | Eval + Lint | `.step` | `.3dm` | `.3mf` | `.svg` | Manifold & Round-Trip |
| :-: | :--- | :-: | --: | --: | --: | --: | --: | --: | :-: |
| 01 | 6-Hole PCD Flange + `"top_rim"` Fillet | JS | 290 | 11,360 ms | 353.9 KB | 909.8 KB | 1,491.3 KB | 198.8 KB | PASS (1 solid) |
| 02 | Extruded L-Bracket + `"concave"` R4 Fillet | Py | 210 | 448 ms | 42.5 KB | 89.7 KB | 189.2 KB | 21.5 KB | PASS (1 solid) |
| 03 | 2-Part Mug & Coaster (`AddPipe` + `PlaceOn`) | Py | 303 | 6,365 ms | 308.0 KB | 818.2 KB | 1,833.8 KB | 231.5 KB | PASS (2 solids, `CONTACT`) |
| 04 | 4-Section Twisted Cubic NURBS Loft Bottle | Py | 311 | 1,532 ms | 243.6 KB | 306.7 KB | 541.8 KB | 110.9 KB | PASS (1 solid) |
| 05 | Revolved Spline Vase + Solid `OffsetSurface` | Py | 232 | 7,894 ms | 1,622.6 KB | 1,002.1 KB | 1,205.3 KB | 96.5 KB | PASS (2 solids, `CONTACT`) |
| 06 | Multi-Face `Shell` Enclosure + `"vertical"` Chamfers | Py | 68 | 254 ms | 59.0 KB | 69.3 KB | 10.7 KB | 20.8 KB | PASS (1 solid) |
| 07 | Two-Rail `AddSweep2` Transition Duct | Py | 142 | 235 ms | 37.9 KB | 137.6 KB | 375.0 KB | 64.9 KB | PASS (1 solid) |
| 08 | Helical ISO Metric `AddThread` Stud + Hex Base | Py | 163 | 4,073 ms | 1,160.8 KB | 440.4 KB | 1,498.1 KB | 9,866.7 KB | PASS (2 solids, `CONTACT`) |
| 09 | `ProjectCurveToSurface` + `SectionBrep` Dome | Py | 136 | 89 ms | 7.4 KB | 2.8 KB | 127.5 KB | 30.0 KB | PASS (1 solid) |
| 10 | Shelled Cylindrical Cup (`rs.shell`) | JS | 55 | 788 ms | 23.8 KB | 299.9 KB | 155.1 KB | 129.9 KB | PASS (1 solid) |
| **Summary** | **10 / 10 Pass Rate (`100%`)** | **Py + JS** | **186 med** | **1,160 ms med** | **151.3 KB med** | **303.3 KB med** | **458.4 KB med** | **103.7 KB med** | **100% STEP & 3DM Round-Trip** |

---

## Quickstart

### 1. Instant Browser Studio (Zero Install)
Open [**`https://ruochi.github.io/ceros/`**](https://ruochi.github.io/ceros/) to write Rhino Python or JavaScript in the browser with live Three.js PBR 3D preview, 4-view Studio PNG, 4-view Blueprint SVG, and 1-click `.step` / `.3dm` / `.3mf` / `.glb` / `.stl` downloads.

### 2. Zero-Toolchain Node/WASM CLI (`npx`) or Prebuilt Binary
```bash
# Run directly via Node.js >= 18 (Universal WebAssembly, zero Rust/C++ compiler required)
npx --yes https://github.com/ruochi/ceros/releases/latest/download/ceros-npm-wasm.tgz spec

# Or build the ~2.2 MB native binary from source
git clone https://github.com/ruochi/ceros.git
cd ceros
cargo build --release -p ceros-cli
```

### 3. Model, Lint, Render & Export in One Command
```bash
./target/release/ceros eval --step enclosure.step --3dm enclosure.3dm --3mf enclosure.3mf \
  --glb enclosure.glb --render enclosure.png --draw enclosure.svg --lint <<'EOF'
import rhinoscriptsyntax as rs

box = rs.AddBox([0, 0, 0], 50, 36, 22)
rs.ChamferEdges(box, "vertical", 3.5)
rs.Shell(box, "top", 2.5)
rs.ObjectName(box, "instrument_enclosure")
rs.ObjectColor(box, "steel")
EOF
```

### 4. Inspect, Render, or Convert Existing `.step` / `.3dm` / `.stl` / `.obj` Files
```bash
ceros inspect enclosure.step                        # Parse STEP B-Rep & compute exact Gauss mass props
ceros render enclosure.3dm --out studio.png         # Render Rhino .3dm directly to 4-view Studio PNG
ceros draw enclosure.step --out blueprint.svg       # Generate 4-view HLR SVG blueprint from STEP file
ceros eval enclosure.step --3mf out.3mf --glb o.glb # Headless CAD format converter
ceros spec                                          # ~520-token rhinoscriptsyntax cheat sheet for LLMs
ceros mcp                                           # Start JSON-RPC 2.0 stdio MCP server
```

---

## For AI Agents

Ceros is built for drop-in use by coding and CAD agents via **MCP**, **CLI**, **WASM**, or **Agent Skills**:

- **One-line agent setup** — paste into Claude Code, Codex, Cursor, or Antigravity:
  ```text
  Run `curl -fsSL https://raw.githubusercontent.com/ruochi/ceros/main/docs/agent-setup.md`, read all of it, and set up Ceros for me.
  ```
- **Agent Setup Runbook**: [`docs/agent-setup.md`](docs/agent-setup.md)
- **Agent Skill**: [`SKILL.md`](SKILL.md) (teaches the fused 1-turn `run_script(code, lint: true, views: ["quad"], out: "part.step")` & `import_cad` loop)
- **Machine-Readable Index**: [`llms.txt`](llms.txt)
- **Rhino Compatibility & Differences**: [`docs/RHINO_DIFF.md`](docs/RHINO_DIFF.md)
- **Roadmap & Remaining Limitations**: [`ROADMAP.md`](ROADMAP.md)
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

- `crates/ceros-core` — Zero-dependency `f64` rational NURBS math, `TriBvh`, `CreaseSplitting`, SSI intersection, `sweep2`, `helix_curve`, `thread_surfaces`, rolling-ball fillets, offsets, Gauss quadrature, and adaptive tessellation.
- `crates/ceros-brep` — Trimmed B-Rep booleans, multi-face `shell_solid`, semantic `fillet_solid_edges` & `chamfer_solid_edges`, curve projection & plane sectioning, assembly `lint`, zero-GPU Studio PNG & Hi-Z HLR SVG renderer, and bidirectional `.step` / `.3dm` / `.stl` / `.obj` + `.3mf` / `.glb` / `ON_Brep` I/O.
- `crates/ceros-lang` — Copy-on-write transactional `Session` & zero-dependency bilingual Rhino Python + JavaScript/TypeScript `rhinoscriptsyntax` (`rs.*`) interpreter.
- `crates/ceros-cli` — Unified `ceros` CLI (`eval`, `render`, `draw`, `inspect`, `lint`, `spec`, and `mcp` stdio server).
- `crates/ceros-wasm` — Universal zero-dependency C-ABI WebAssembly module (`ceros_wasm.wasm`) powering `npm/` (`npx ceros`, `ceros-mcp`, `CerosSession` SDK) and `docs/playground/`.

## License

[MIT](LICENSE)
