# Ceros Roadmap & Current Limitations

A transparent overview of what works today in **Ceros `v0.3.0`**, what was delivered in `v0.3.0`, what remains **not yet implemented**, and what is planned next.

---

## Works Today (`v0.3.0`)

- **Pure-Rust Double-Precision Rational NURBS & Spatial BVH Kernel (`ceros-core`)**:
  - Zero C/C++ dependencies, zero GPU required (`~2.2 MB` native binary, `~750 KB` gzipped universal `.wasm` binary, MIT license).
  - Contiguous flat AABB Bounding Volume Hierarchy (`TriBvh`) accelerating ray-parity inside/outside queries (`point_in_solid`, `outward_signs`) and volumetric clearance / penetration checks.
  - Exact rational circles, arcs, ellipses, spheres, cylinders, cones, tori; Cox–de Boor evaluation & arbitrary-order derivatives; knot insertion, refinement, clamping, degree elevation, and automatic `C0` geometric `CreaseSplitting`.
  - Global curve interpolation (`uniform`, `chord`, `centripetal`), `AddHelix` / `AddSpiral`, `AddLoftSrf`, `AddRevSrf`, `AddSweep1` (RMF), two-rail `AddSweep2`, `AddPipe` (mitered corners + flat caps), watertight closed solid ISO-metric 60° helical threads (`AddThread`), `ExtrudeCurveStraight` / `ExtrudeCurvePoint` / `ExtrudeCurve`, and nested planar regions (`AddPlanarSrf`).
  - Gauss–Legendre & Dunavant quadrature mass properties (`SurfaceArea`, `SurfaceVolume`, centroids with error bounds), openNURBS principal curvatures, closest-point & pairwise `ObjectDistance`, marching surface–surface intersection (SSI), 2D/surface rolling-ball fillets, and planar curve / bicubic surface offsets.
- **Trimmed B-Rep Solids, Shelling, Semantic Fillets/Chamfers & Craftsmanship Lint (`ceros-brep`)**:
  - Watertight trimmed B-Rep booleans (`BooleanUnion`, `BooleanDifference`, `BooleanIntersection`, including coplanar faces and internal void shells `BREP_WITH_VOIDS`), `SplitBrep`, `TrimBrep`, `CapPlanarHoles`, `JoinSurfaces`, `ProjectCurveToSurface`, and `SectionBrep` (`AddSrfSectionCrvs`).
  - Multi-face solid shelling (`rs.Shell` / `rs.ShellPolysurface`) supporting semantic face queries (`"top"`, `"bottom"`, `"front"`, `"back"`, `"left"`, `"right"`), face indices, 3D points, non-convex prismatic solids (e.g. L-brackets), and closed internal voids (`None` / `[]`), alongside single-surface solid thickening (`OffsetSurface(..., create_solid=True)`).
  - Direct face-surgery rolling-ball solid edge fillets (`FilletEdges`) and symmetric edge chamfers (`ChamferEdges`) with index, 3D proximity point, `None`/all, and semantic selectors (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`).
  - Deterministic manifold, DFM wall-thickness (`min_wall`), & assembly contact-graph linter (`ceros lint`: `CLOSED_SOLID`, `OPEN_SHELL`, `DEGENERATE`, `< 0.60 mm` thin-wall warning, and pairwise `CONTACT`, `INTERSECTING`, `NEAR_GAP`, `DISJOINT`).
  - SolidWorks-grade mechanical engineering feature layer (`ceros-brep::mech`): ISO `M1.6–M20` Fastener & Hole Wizard (`AddHole`, `AddCounterboreHole`, `AddCountersinkHole`, `AddTappedHole`, `AddHexNutHole`, `FastenerSpec`), stadium adjustment slots (`AddSlot`), face-anchored pockets & bosses (`AddPocket`, `AddBoss`, `FacePlane`), structural gusset ribs (`AddRib`), 2D mechanical sketch curves (`AddRoundedRect`, `AddSlotCurve`, `AddPolygon`, `ExtrudeSolid`), and `PolarPattern` / `LinearPattern` / `GridPattern`.
  - Multi-channel zero-GPU AI Visual Diagnostic Renderer (`ceros debug`, `--style diag|topo|zebra|ruler|xray|section|selectors|studio`): `1920×1440` `2×2` master diagnostic sheet with millimeter rulers, trimmed NURBS `(u,v)` isocurves, semantic B-Rep edge colors, backface hazard stripes, `_Zebra` curvature continuity, 4-way hatched cross-section tomography with red collision cross-hatch, `4×` auto-zoom defect crops, and Set-of-Mark `[F0..Fn]` / `[E0..En]` visual badge addressing.
- **Bidirectional CAD/Mesh I/O, Compact STEP/SVG & Zero-GPU Studio (`ceros-brep`)**:
  - **Bidirectional Import & Export**:
    - **ISO 10303-21 STEP AP214 (`.step` / `.stp`)**: Export with clamped cubic `B_SPLINE_CURVE_WITH_KNOTS` & collinear 2-point edge compression (~15× smaller files) + pure-Rust STEP importer (rational B-splines + analytic `PLANE` / `CYLINDRICAL_SURFACE` / `CONICAL_SURFACE` / `SPHERICAL_SURFACE` / `TOROIDAL_SURFACE` + `PCURVE` trims).
    - **Pure-Rust Rhino `.3dm` (openNURBS v60)**: Native binary `.3dm` writer and `.3dm` v60/v70/v80 reader (`ON_NurbsCurve`, `ON_NurbsSurface`, `ON_Brep` with 2D trims), verified bidirectionally against official McNeel `rhino3dm` with zero C++.
    - **`.stl` & `.obj`**: Binary/ASCII `.stl` import (with coplanar planar B-Rep face recovery) & export; Wavefront `.obj` mesh + 3D curve import & export.
  - **Manufacturing, Web & Visual Exports**:
    - Pure-Rust **`.3mf`** (3MF Core Spec v1.2 PKZIP + Deflate + `#RRGGBBFF` multi-color base materials) for 3D printing slicers (Bambu Studio, PrusaSlicer, Cura).
    - Binary PBR **`.glb`** (glTF 2.0), openNURBS **`.brep.json`**, 2× SSAA zero-GPU 4-view Studio **`.png`**, and 16×16 Hi-Z tile-accelerated + Ramer–Douglas–Peucker `<path>`-chained 4-view HLR engineering blueprint **`.svg`** (~16× smaller vector sheets).
- **Zero-Install CLI, MCP Server, Universal WASM & Browser CAD Studio (`ceros-lang` + `ceros-cli` + `ceros-wasm` + `npm/`)**:
  - Built-in zero-dependency **Rhino Python + JavaScript/TypeScript** interpreter (~110 `rs.*` functions) with copy-on-write transactional `checkpoint` / `rollback` / `undo` and automatic atomic rollback on failure.
  - Universal zero-tool C-ABI `ceros_wasm.wasm`, Node.js `npx ceros` CLI + `ceros-mcp` stdio server (`npm/`), zero-backend Browser CAD Playground (`docs/playground/` deployed via GitHub Pages), 4-OS automated GitHub Release binaries, and reproducible 10-task CAD benchmark suite (`bench/run_bench.py`).

---

## Remaining Limitations & Not Yet Implemented

To help users and AI agents plan accurately, the following capabilities remain outside `v0.3.0`:

### 1. Complex Corner Fillets & Variable-Radius Blends
- **Setback spherical corner blends & variable-radius fillets**: `rs.FilletEdges` and `rs.ChamferEdges` perform constant-radius/distance face surgery with mitered 2- and 3-edge corners. Complex high-valence vertices where `> 3` filleted edges collide, asymmetric `(d1, d2)` chamfers, variable-radius edge fillets, and concave fillets terminating on non-planar curved end faces are not supported yet.
- **Extreme freeform multi-face `Shell` self-intersections**: `rs.Shell` handles multi-face planar/curved/chamfered solids, vessels, and concave L-brackets; when inward offset thickness exceeds a curved face's minimum radius of curvature or causes global topological self-swallowing across non-adjacent faces, `shell_solid` returns a clean `SHELL_FAILED` error (rolling back atomically).

### 2. Advanced Class-A Surfacing & Parametric Constraints
- **Class-A surfacing commands**: `AddNetworkSrf` (Coons/Gordon curve network), `BlendSrf` (`G1`/`G2` surface-to-surface blend), `MatchSrf`, `RebuildSurface`, `ExtendSurface`, `UnrollSrf`, round hemisphere pipe caps (`AddPipe(..., cap=2)`), and closed-rail `AddSweep1(..., closed=True)` are not implemented yet.
- **2D sketch constraint solver & 3D text**: Geometric 2D sketch constraints (coincident/tangent/parallel solver), TrueType/OpenType `AddText` 3D glyph extrusion, and STEP assembly instance trees (`NEXT_ASSEMBLY_USAGE_OCCURRENCE`) / `.glb` scene importer are planned for future milestones.

### 3. Multi-Core Rayon Parallelism & Multi-LLM Pass@k Leaderboard
- **Single-threaded deterministic execution**: `TriBvh` and 16×16 Hi-Z tiling make single-core evaluation and rendering fast (~10–250 ms for typical parts) and 100% portable to single-threaded `wasm32-unknown-unknown`, while optional multi-core `rayon` parallelization for 50+ boolean pattern arrays is planned next.

---

## Up Next (`v0.3+` Milestones)

| Milestone | Focus | Key Deliverables |
| :--- | :--- | :--- |
| **M1 — Class-A Surfacing & Setback Corners** | Advanced industrial design | `BlendSrf` (`G1`/`G2`), `AddNetworkSrf`, `RebuildSurface`, variable-radius `FilletEdges`, and setback spherical corner patches. |
| **M2 — 3D Typography & STEP Assembly Trees** | Markings & large assemblies | Pure-Rust outline font `rs.AddText3D`, STEP `NEXT_ASSEMBLY_USAGE_OCCURRENCE` sub-assembly hierarchy, and `.glb` mesh import. |
| **M3 — Multi-Model LLM CAD Benchmark** | Open Pass@1 / Pass@3 leaderboard | Automated multi-LLM evaluation comparing zero-shot `Ceros` (`rhinoscriptsyntax`) vs CadQuery / OpenSCAD / Blender `bpy` across token efficiency and STEP volumetric IoU. |

---

## Out of Core Scope

To keep `ceros` fast, deterministic, and ~2 MB with zero C/C++ or GPU bloat, the following stay outside the core binary:
- Heavyweight desktop GUI viewports, layer managers, interactive mouse picking, and 2D drafting annotation editors.
- GPU path-tracing, character rigging/animation, UV texture painting, and FEA/CFD simulation solvers.
