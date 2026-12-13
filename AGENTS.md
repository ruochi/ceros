# AGENTS.md — Ceros Architecture & Development Guide

Ceros is a zero-GPU, pure-Rust NURBS & Trimmed B-Rep CAD engine (`MIT` license) with zero C/C++ dependencies.

## Crate Architecture

1. **`crates/ceros-core`** (zero external dependencies):
   - Double-precision (`f64`) rational NURBS curve & surface evaluation/derivatives, knot insertion/refinement/degree elevation, exact rational conics (`arc.rs`), global interpolation (`interp.rs`), loft/revolve/sweep1/pipe/primitives (`construct.rs`), 2D planar loop arrangement (`arrange.rs`), constrained Delaunay `(u, v)` trim triangulation (`triangulate.rs`), adaptive chordal tessellation (`tessellate.rs`), Gauss–Legendre & Dunavant quadrature mass properties (`measure.rs`, `massprops.rs`), marching surface–surface intersection (`intersect.rs`), rolling-ball fillets (`fillet.rs`), and planar curve / bicubic surface offsets (`offset.rs`).
2. **`crates/ceros-brep`**:
   - Trimmed B-Rep model objects (`NurbsCurve`, `NurbsSurface` with `trim: Option<Region>`, `PolySurface`), closest-point & pairwise `minimum_distance` probes (`closest.rs`), B-Rep booleans/splits/trims/planar caps (`brep.rs`), rolling-ball solid edge fillets with semantic selectors (`fillet_edge.rs`), solid surface thickening (`offset_solid.rs`), openNURBS `ON_Brep` topological sewing (`topo.rs`), ISO 10303-21 AP214 `.step` exporter (`step.rs`), `.glb`/`.stl`/`.obj` exporters (`export_mesh.rs`), deterministic assembly contact-graph linter (`lint.rs`), 2× SSAA zero-GPU studio `.png` renderer (`render.rs`), and 4-view vector HLR `.svg` blueprint generator (`svg.rs`).
3. **`crates/ceros-lang`**:
   - Zero-dependency bilingual **Rhino Python + JavaScript/TypeScript** lexer/parser/evaluator (`lexer.rs`, `parser.rs`, `eval.rs`, `value.rs`) plus copy-on-write transactional `Session` (`checkpoint`, `rollback`, `undo`, automatic rollback on failure) and ~90 `rhinoscriptsyntax` (`rs.*`) bindings.
4. **`crates/ceros-cli`**:
   - Single-binary `ceros` CLI (`eval`, `render`, `draw`, `inspect`, `lint`, `spec`, and `ceros mcp` JSON-RPC 2.0 `stdio` MCP server).
5. **`crates/ceros-wasm`**:
   - `wasm-bindgen` bindings exposing transactional `CerosSession` to browser & Node.js.

## Build & Test Commands

```bash
# Run all native unit & integration tests
cargo test

# Type-check WebAssembly crate
cargo check -p ceros-wasm

# Build release binary
cargo build --release
```
