# `ceros` — Zero-Install WebAssembly NURBS & B-Rep CAD CLI + MCP Server

Zero-dependency WebAssembly distribution of **Ceros**: a pure-Rust NURBS & Trimmed B-Rep CAD kernel, bilingual **Rhino Python + JavaScript** (`rhinoscriptsyntax` / `rs.*`) interpreter, zero-GPU 2x SSAA studio renderer, 4-view HLR SVG blueprint generator, STEP AP214 exporter, and Model Context Protocol (MCP) server.

## Quick Start (`npx`)

```bash
# Print the compact (~450-token) LLM rhinoscriptsyntax specification
npx ceros spec

# Evaluate inline Rhino Python or JavaScript and export AP214 STEP + Studio PNG + Blueprint SVG
npx ceros eval -c "c = rs.AddCylinder([0,0,0], 20, 12); rs.FilletEdges(c, 'top_rim', 1.5)" \
  --step pin.step --render pin.png --draw pin.svg --lint

# Launch the stdio JSON-RPC 2.0 MCP server for Claude Code, Cursor, Windsurf, or Codex
npx -y ceros mcp
```

## JavaScript / TypeScript SDK (Node.js 18+ & Browsers)

```js
import { CerosSession } from "ceros";

const session = await CerosSession.create();
const { run, lint } = session.runScript(
  `
  const body = rs.addCylinder([0, 0, 0], 16, 24);
  rs.filletEdges(body, "top_rim", 2.0);
  rs.objectColor(body, "steel");
  `,
  { reset: true, lint: true }
);

const stepBytes = session.exportBytes("step", { unit: "mm" });
const glbBytes = session.exportBytes("glb");
const pngBytes = session.renderPng("quad", 1024, 768);
const svgMarkup = session.drawSvg("machined_puck");
```
