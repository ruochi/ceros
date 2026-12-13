# Ceros Roadmap & Current Limitations

A transparent overview of what works today in Ceros `v0.1.0`, what is **not yet implemented**, and what is planned next.

---

## Works Today (`v0.1.0`)

- **Pure-Rust Double-Precision Rational NURBS Kernel (`ceros-core`)**:
  - Zero C/C++ dependencies, zero GPU required (`~2.0 MB` native binary, `~1.8 MB` `.wasm` binary, MIT license).
  - Exact rational circles, arcs, ellipses, spheres, cylinders, cones, tori; Cox–de Boor evaluation & arbitrary-order derivatives; knot insertion, refinement, clamping, degree elevation, and automatic `C0` geometric `CreaseSplitting`.
  - Global curve interpolation (`uniform`, `chord`, `centripetal`), `AddLoftSrf`, `AddRevSrf`, `AddSweep1` (RMF), `AddPipe` (mitered corners + flat caps), `ExtrudeCurveStraight` / `ExtrudeCurvePoint` / `ExtrudeCurve`, and nested planar regions (`AddPlanarSrf`).
  - Gauss–Legendre & Dunavant quadrature mass properties (`SurfaceArea`, `SurfaceVolume`, centroids with error bounds), openNURBS principal curvatures, closest-point & pairwise `ObjectDistance`, marching surface–surface intersection (SSI), 2D/surface rolling-ball fillets, and planar curve / bicubic surface offsets.
- **Trimmed B-Rep Solids, Semantic Fillets & Craftsmanship Lint (`ceros-brep`)**:
  - Watertight trimmed B-Rep booleans (`BooleanUnion`, `BooleanDifference`, `BooleanIntersection`, including coplanar faces and internal void shells `BREP_WITH_VOIDS`), `SplitBrep`, `TrimBrep`, `CapPlanarHoles`, `JoinSurfaces`, and single-surface solid thickening (`OffsetSurface(..., create_solid=True)`).
  - Direct face-surgery rolling-ball solid edge fillets (`FilletEdges`) with index, 3D proximity point, `None`/all, and semantic selectors (`"top"`, `"bottom"`, `"vertical"`, `"horizontal"`, `"top_rim"`, `"bottom_rim"`, `"convex"`, `"concave"`, `"top+convex"`).
  - Deterministic manifold & assembly contact-graph linter (`ceros lint`: `CLOSED_SOLID`, `OPEN_SHELL`, `DEGENERATE`, and pairwise `CONTACT`, `INTERSECTING`, `NEAR_GAP`, `DISJOINT`).
- **Zero-Shot Bilingual `rhinoscriptsyntax` & Transactional MCP/CLI (`ceros-lang` + `ceros-cli` + `ceros-wasm`)**:
  - Built-in zero-dependency **Rhino Python + JavaScript/TypeScript** interpreter supporting ~100 `rs.*` functions (`PascalCase`, `camelCase`, `snake_case`), relational `PlaceOn` / `AlignObjects`, and copy-on-write atomic rollback on script or topology failure.
  - Built-in 2× SSAA zero-GPU 4-view Studio `.png` renderer, 4-view hidden-line dimensioned `.svg` engineering blueprint generator, AP214 `.step`, PBR `.glb`, `.stl`, `.obj`, openNURBS `ON_Brep` JSON, and `ceros mcp` JSON-RPC 2.0 `stdio` server (with fused 1-turn `run_script`).

---

## Not Yet Implemented / Current Limitations

To help users and AI agents plan accurately, the following capabilities are **not implemented yet** in `v0.1.0`:

### 1. File Import & Native `.3dm` Container
- **No CAD or Mesh Importers yet**: Ceros is currently **export-only** (`.step`, `.glb`, `.stl`, `.obj`, `.svg`, `.png`, `.brep.json`). Reading external `.step`, `.3dm`, `.glb`, `.stl`, or `.obj` files into a session for modification or inspection is not yet supported.
- **Standalone `.3dm` file container**: While Ceros implements the openNURBS v60 `ON_Brep` binary archive chunk encoder (`ceros_brep::encode_on_brep`) and `.brep.json` topology export, a pure-Rust outer `.3dm` file container writer/reader (replacing `rhino3dm.wasm` from `ts-nurbs`) is not yet finished.

### 2. Advanced B-Rep & Surface Modeling Operations
- **Multi-face solid shelling (`Shell`)**: `rs.OffsetSurface(..., create_solid=True)` thickens a **single** (trimmed or untrimmed) surface into a closed solid. Hollowing a multi-face closed `PolySurface` by removing faces and offsetting the remaining shell inward as one topological unit is not yet supported.
- **Setback spherical corner blends, variable-radius fillets & `ChamferEdges`**:
  - `rs.FilletEdges` performs constant-radius rolling-ball fillets with mitered 3-edge corners. Complex vertices where >3 edges or mixed convex/concave fillets collide, or concave fillets ending on non-planar faces, are not supported yet.
  - Solid edge chamfers (`rs.ChamferEdges`) and variable-radius edge fillets are not yet implemented.
- **Advanced Rhino surfacing commands**:
  - `AddSweep2` (two-rail sweep), `AddNetworkSrf`, `BlendSrf`, `RebuildSurface`, `ExtendSurface`, `ProjectCurveToSurface`, `PullCurve`, closed-rail `AddSweep1(..., closed=True)`, round pipe caps (`AddPipe(..., cap=2)`), developable loft (`loft_type=4`), and end-tangent constraints in `AddInterpCurve` are not yet implemented.
- **Mechanical standard-part generators & `.3mf`**:
  - Helical `Thread` primitives, `Text3D` glyph extrusion, 2D `Section` slicing queries, wall-thickness ray analysis, and multi-material `.3mf` export for 3D printing are not yet built in.

### 3. Performance & STEP Edge Representation
- **BVH spatial acceleration & parallelization**: Surface–surface marching, ray-parity inside/outside checks, and software Z-buffer SVG hidden-line removal currently run single-threaded with AABB pruning rather than a full BVH tree; complex multi-boolean + 4-view blueprint exports take ~2–12 seconds rather than milliseconds.
- **Dense polyline STEP trim edges**: In exported AP214 `.step` files, underlying `B_SPLINE_SURFACE_WITH_KNOTS` / `RATIONAL_B_SPLINE_SURFACE` geometry is **exact**, while 3D `EDGE_CURVE`s and 2D `PCURVE`s are currently written as degree-1 polylines refined within model tolerance (`0.001`) rather than fitted cubic B-splines or analytic `CIRCLE`/`LINE` curves (which makes `.step` files larger than necessary).

### 4. Zero-Install Package Distribution
- Prebuilt GitHub Release binaries (`macOS` / `Linux` / `Windows`), `crates.io` (`cargo install ceros-cli`), and an `npmjs.com` WebAssembly CLI/MCP wrapper (`npx ceros`) are not published yet—currently built from source via `cargo build --release`.

---

## Up Next (Planned Milestones)

| Milestone | Focus | Key Deliverables |
| :--- | :--- | :--- |
| **M1 — Speed & Compact STEP** | Kernel acceleration & compact CAD output | BVH triangle/face acceleration (`5×–15×` faster booleans, lint & SVG HLR); fit smooth cubic `B_SPLINE_CURVE` / analytic `LINE` & `CIRCLE` edges in `.step` (`10×–20×` smaller `.step` files). |
| **M2 — Zero-Install Distribution & Web Playground** | Instant adoption without Rust toolchain | Cross-platform GitHub Release binaries, `crates.io` publish, `npx -y ceros` WASM CLI/MCP package on npm, and a zero-backend browser Playground (`Rhino Python/JS -> live 3D + STEP download`). |
| **M3 — Native `.3dm` & CAD/Mesh Import** | Bidirectional CAD workflow | Pure-Rust Rhino `.3dm` archive writer/reader, plus `.stl` / `.obj` / `.glb` / `.step` inspection & reference import. |
| **M4 — Multi-Face Shell, Chamfer & Mechanical Primitives** | Industrial & 3D-printing ergonomics | Multi-face `Shell`, `ChamferEdges`, `AddSweep2`, `ProjectCurveToSurface`, 2D `Section` / wall-thickness queries, helical threads, and `.3mf` export. |
| **M5 — Multi-Model LLM CAD Benchmark** | Reproducible agent evaluation | Open benchmark comparing zero-shot `Ceros` (`rhinoscriptsyntax`) vs FreeCAD / CadQuery / OpenSCAD / Blender `bpy` across Pass@1, Pass@3, token cost, and exact STEP volumetric accuracy. |

---

## Out of Core Scope

To keep `ceros` fast, deterministic, and ~2 MB with zero C/C++ or GPU bloat, the following stay outside the core binary:
- Heavyweight desktop GUI viewports, layers, interactive mouse picking, and 2D drafting annotation editors.
- GPU path-tracing, character rigging/animation, UV texture painting, and FEA/CFD simulation solvers.
