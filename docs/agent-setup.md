# Ceros — Autonomous Agent Setup Runbook

Follow these steps to install, verify, and register **Ceros `v0.2.0`** (`ceros` CLI + `ceros mcp` server + Agent Skill) for local CAD modeling.

## 1. Install or Build `ceros`

### Option A — Zero-Toolchain via Node.js (`>= 18`, Universal WebAssembly)
Run directly from a GitHub Release tarball or local repo without needing Rust or C/C++ installed:
```bash
npx --yes https://github.com/ruochi/ceros/releases/latest/download/ceros-npm-wasm.tgz --version
```

### Option B — Prebuilt Native Binary (GitHub Releases, `~2.2 MB`)
Download the prebuilt archive for macOS (`aarch64` / `x86_64`), Linux (`x86_64`), or Windows (`x86_64`) from [`https://github.com/ruochi/ceros/releases/latest`](https://github.com/ruochi/ceros/releases/latest) and place `ceros` on `PATH` (e.g. `~/.local/bin/ceros`).

### Option C — Build from Source (`cargo`)
```bash
git clone https://github.com/ruochi/ceros.git
cd ceros
cargo build --release -p ceros-cli
mkdir -p ~/.local/bin && cp target/release/ceros ~/.local/bin/ceros
```

Verify the binary responds:
```bash
ceros --version
ceros spec
```

## 2. Register the `ceros mcp` Server

Add `ceros mcp` (`stdio` JSON-RPC 2.0, supporting both newline-delimited JSON and `Content-Length` framing) to your agent's MCP configuration (e.g., Claude Code `~/.claude.json`, Cursor `.cursor/mcp.json`, or Antigravity MCP settings):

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

*(If using the zero-install npm/WASM package without a native binary, use `"command": "npx"` and `"args": ["-y", "https://github.com/ruochi/ceros/releases/latest/download/ceros-npm-wasm.tgz", "mcp"]`.)*

## 3. Install the Agent Skill (Optional)

Copy [`SKILL.md`](../SKILL.md) into your coding agent's skills directory (for example `~/.agents/skills/ceros/SKILL.md` or `.claude/skills/ceros/SKILL.md`) so agents automatically know the fused 1-turn `run_script(code, lint: true, views: ["quad"], out: "part.step")` workflow, `import_cad`, and semantic `FilletEdges` / `ChamferEdges` / `Shell` selectors.

## 4. Smoke Test

Run a quick 1-command smoke test to confirm NURBS boolean, semantic edge fillet, Studio PNG render, `.step` / `.3dm` / `.3mf` export, and `.step` import round-trip all succeed:

```bash
ceros eval examples/flange.js --step /tmp/ceros_smoke.step --3dm /tmp/ceros_smoke.3dm --3mf /tmp/ceros_smoke.3mf --render /tmp/ceros_smoke.png --lint
ceros inspect /tmp/ceros_smoke.step > /dev/null
rm -f /tmp/ceros_smoke.step /tmp/ceros_smoke.3dm /tmp/ceros_smoke.3mf /tmp/ceros_smoke.png
```
