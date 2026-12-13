# Ceros — Autonomous Agent Setup Runbook

Follow these steps to build, verify, and register **Ceros** (`ceros` CLI + `ceros mcp` server + Agent Skill) for local CAD modeling.

## 1. Prerequisites & Build

Ensure Rust (`cargo`, stable toolchain) is installed. Clone and build the single `~2.0 MB` release binary:

```bash
git clone https://github.com/ruochi/ceros.git
cd ceros
cargo build --release -p ceros-cli
```

Optionally copy or symlink the binary onto `PATH`:

```bash
mkdir -p ~/.local/bin
cp target/release/ceros ~/.local/bin/ceros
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

*(If `ceros` is not on `PATH`, set `"command"` to the absolute path `/path/to/ceros/target/release/ceros`.)*

## 3. Install the Agent Skill (Optional)

Copy [`SKILL.md`](../SKILL.md) into your coding agent's skills directory (for example `~/.agents/skills/ceros/SKILL.md` or `.claude/skills/ceros/SKILL.md`) so agents automatically know the fused 1-turn `run_script(code, lint: true, views: ["quad"], out: "part.step")` workflow and semantic `FilletEdges` selectors.

## 4. Smoke Test

Run a quick 1-command smoke test to confirm NURBS boolean, semantic edge fillet, Studio PNG render, and STEP AP214 export all succeed:

```bash
ceros eval examples/flange.js --step /tmp/ceros_smoke.step --render /tmp/ceros_smoke.png --lint
rm -f /tmp/ceros_smoke.step /tmp/ceros_smoke.png
```
