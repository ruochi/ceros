#!/usr/bin/env node
/**
 * Automated Node 22 integration test suite for the `ceros` WebAssembly npm package:
 * 1. Builds `npm/wasm/ceros_wasm.wasm` if not yet staged.
 * 2. Verifies `CerosSession` SDK (Python + JS, booleans, semantic fillets, lint Contact, transactions, STEP/GLB/STL/OBJ/PNG/SVG).
 * 3. Verifies `bin/ceros.mjs` CLI subcommands (`spec`, `eval`, `render`, `draw`, `lint`, `inspect`).
 * 4. Verifies `bin/ceros-mcp.mjs` stdio JSON-RPC 2.0 MCP server (both line-delimited & Content-Length framing + file writes).
 */

import assert from "node:assert/strict";
import { execFileSync, spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { CerosError, CerosSession } from "./src/index.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(__dirname, "..");
const wasmPath = path.join(__dirname, "wasm", "ceros_wasm.wasm");
const cliBin = path.join(__dirname, "bin", "ceros.mjs");
const mcpBin = path.join(__dirname, "bin", "ceros-mcp.mjs");

if (!fs.existsSync(wasmPath)) {
  execFileSync(process.execPath, [path.join(__dirname, "scripts", "build.mjs")], {
    cwd: repoRoot,
    stdio: "inherit",
  });
}

console.log("1. Testing CerosSession universal JS/WASM SDK...");
{
  const session = await CerosSession.create();

  // Spec check
  const spec = session.spec();
  assert.ok(spec.includes("rs.FilletEdges"), "spec includes FilletEdges");
  assert.ok(spec.includes("rs.PlaceOn"), "spec includes PlaceOn");

  // Bilingual Python + JS persistent turns + transactions
  const r1 = session.runScript(
    `
import rhinoscriptsyntax as rs
coaster = rs.AddCylinder([0, 0, 0], 4.0, 32.0)
rs.FilletEdges(coaster, "top_rim", 1.0)
rs.ObjectName(coaster, "coaster")
rs.ObjectColor(coaster, "copper")
`,
    { reset: true }
  );
  assert.equal(r1.run.ok, true);
  assert.equal(r1.active_objects, 1);

  session.checkpoint("after_coaster");

  const r2 = session.runScript(
    `
const puck = rs.addCylinder([0, 0, 0], 18.0, 20.0);
rs.placeOn(puck, "coaster", "top");
rs.objectName(puck, "puck");
rs.objectColor(puck, "steel");
return rs.surfaceVolume(puck)[0];
`,
    { lint: true }
  );
  assert.equal(r2.run.ok, true);
  assert.equal(r2.active_objects, 2);
  assert.ok(Number(r2.run.value) > 20000);
  assert.equal(r2.lint.ok, true);
  assert.equal(r2.lint.relations[0].relation, "Contact");

  // Inspect & distance
  const objects = session.listObjects();
  assert.equal(objects.length, 2);
  const info = session.inspectObject("puck");
  assert.equal(info.measure.closed, true);
  const dist = session.measureDistance("coaster", "puck");
  assert.ok(dist.distance <= 0.01);

  // Automatic rollback on invalid script turn
  const bad = session.runScript(
    `
temp = rs.AddSphere([0, 0, 50], 10)
broken = rs.AddCircle([0, 0, 0], -5)
`
  );
  assert.equal(bad.run.ok, false);
  assert.equal(bad.run.rolled_back, true);
  assert.equal(session.listObjects().length, 2, "failed turn rolled back cleanly");

  // Binary & vector exports + multi-channel AI visual diagnostic render styles
  const png = session.renderPng("quad", 320, 240);
  assert.deepEqual(Array.from(png.subarray(0, 8)), [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
  for (const style of ["diag", "topo", "zebra", "ruler", "xray", "section", "selectors"]) {
    const diagPng = session.renderPng("iso", 360, 270, style);
    assert.deepEqual(Array.from(diagPng.subarray(0, 8)), [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
    assert.ok(diagPng.byteLength > 1500, `expected non-trivial PNG for style=${style}`);
  }

  const svg = session.drawSvg("coaster_puck_assembly");
  assert.ok(svg.includes("<svg"));
  assert.ok(svg.includes("FRONT VIEW"));

  const stepText = new TextDecoder().decode(session.exportBytes("step", { unit: "mm" }));
  assert.ok(stepText.startsWith("ISO-10303-21;"));
  assert.ok(stepText.includes("MANIFOLD_SOLID_BREP"));

  const glb = session.exportBytes("glb");
  assert.equal(new TextDecoder().decode(glb.subarray(0, 4)), "glTF");

  const stl = session.exportBytes("stl");
  assert.ok(stl.byteLength > 84);

  const obj = new TextDecoder().decode(session.exportBytes("obj"));
  assert.ok(obj.includes("\nv ") && obj.includes("\nf "));

  const tdm = session.exportBytes("3dm");
  assert.equal(new TextDecoder().decode(tdm.subarray(0, 23)), "3D Geometry File Format");

  const tmf = session.exportBytes("3mf");
  assert.deepEqual(Array.from(tmf.subarray(0, 2)), [0x50, 0x4b]);

  // Undo + checkpoint rollback + 3DM round-trip import
  assert.equal(session.undo(), true);
  assert.equal(session.listObjects().length, 1);
  session.clearDocument();
  assert.equal(session.listObjects().length, 0);
  const imp = session.importBytes(tdm, { format: "3dm" });
  assert.equal(imp.active_objects, 2, "3DM round-trip restored 2 objects");
  session.rollback("after_coaster");
  assert.equal(session.listObjects().length, 1);

  // Error class check
  assert.throws(
    () => session.inspectObject("nonexistent_part"),
    (err) => err instanceof CerosError && err.code === "NOT_FOUND"
  );

  session.dispose();
  console.log("   PASS: CerosSession SDK verified.");
}

const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), "ceros-npm-test-"));
try {
  console.log("2. Testing `ceros.mjs` CLI subcommands (spec, eval, render, draw, lint, inspect)...");
  {
    const specOut = execFileSync(process.execPath, [cliBin, "spec"], { encoding: "utf8" });
    assert.ok(specOut.includes("CEROS"));

    const stepOut = path.join(tmpDir, "bracket.step");
    const glbOut = path.join(tmpDir, "bracket.glb");
    const pngOut = path.join(tmpDir, "bracket.png");
    const svgOut = path.join(tmpDir, "bracket.svg");

    const evalJson = JSON.parse(
      execFileSync(
        process.execPath,
        [
          cliBin,
          "eval",
          path.join(repoRoot, "examples", "l_bracket.py"),
          "--step",
          stepOut,
          "--glb",
          glbOut,
          "--render",
          pngOut,
          "--draw",
          svgOut,
          "--width",
          "320",
          "--height",
          "240",
          "--lint",
          "--json",
        ],
        { encoding: "utf8" }
      )
    );
    assert.equal(evalJson.ok, true);
    assert.equal(evalJson.active_objects, 1);
    assert.equal(evalJson.lint.ok, true);
    assert.equal(evalJson.lint.objects[0].status, "CLOSED_SOLID");
    assert.ok(fs.statSync(stepOut).size > 500);
    assert.ok(fs.statSync(glbOut).size > 200);
    assert.ok(fs.statSync(pngOut).size > 500);
    assert.ok(fs.statSync(svgOut).size > 500);

    // Direct CAD file inspection (`ceros inspect bracket.step`)
    const stepInspect = JSON.parse(
      execFileSync(process.execPath, [cliBin, "inspect", stepOut], { encoding: "utf8" })
    );
    assert.equal(stepInspect.objects.length, 1, "STEP direct CLI inspect returned 1 solid");

    // render, draw, lint, inspect subcommands
    const renderPath = path.join(tmpDir, "quick.png");
    execFileSync(
      process.execPath,
      [cliBin, "render", "-c", "rs.AddSphere([0,0,0], 10)", "-o", renderPath, "--width", "200", "--height", "150"],
      { encoding: "utf8" }
    );
    assert.ok(fs.statSync(renderPath).size > 300);

    const drawPath = path.join(tmpDir, "quick.svg");
    execFileSync(
      process.execPath,
      [cliBin, "draw", "-c", "rs.AddBox([0,0,0], 10, 20, 30)", "-o", drawPath],
      { encoding: "utf8" }
    );
    assert.ok(fs.readFileSync(drawPath, "utf8").includes("<svg"));

    const lintOut = JSON.parse(
      execFileSync(
        process.execPath,
        [cliBin, "lint", "-c", "rs.AddMount('gridfinity', ux=1, uy=1)", "--dfm", "fdm", "--json"],
        { encoding: "utf8" }
      )
    );
    assert.equal(lintOut.ok, true);
    assert.equal(lintOut.dfm.process, "fdm");
    assert.ok(lintOut.dfm.total_bed_contact_mm2 > 200);

    const teardownOut = JSON.parse(
      execFileSync(
        process.execPath,
        [
          cliBin,
          "inspect",
          "-c",
          "a = rs.AddBox([0,0,0], 30, 30, 10); b = rs.AddBox([5,5,10], 20, 20, 6); rs.ObjectName(b, 'lid')",
          "--teardown",
        ],
        { encoding: "utf8" }
      )
    );
    assert.equal(teardownOut.teardown.parts.length, 2);
    assert.ok(
      teardownOut.teardown.parts.some(
        (p) => p.explodeOrder > 0 && Math.hypot(...p.explodeVecMm) > 1
      )
    );

    const inspectOut = JSON.parse(
      execFileSync(
        process.execPath,
        [cliBin, "inspect", "-c", "b = rs.AddBox([0,0,0], 10, 10, 10); rs.ObjectName(b, 'cube')", "--id", "cube"],
        { encoding: "utf8" }
      )
    );
    assert.equal(inspectOut.name, "cube");
    assert.ok(Math.abs(inspectOut.measure.volume - 1000) < 1e-2);
    console.log("   PASS: `ceros.mjs` CLI subcommands verified.");
  }

  console.log("3. Testing `ceros-mcp.mjs` stdio JSON-RPC 2.0 server (line + Content-Length framing)...");
  {
    const mcpStepOut = path.join(tmpDir, "mcp_pin.step");
    const child = spawn(process.execPath, [mcpBin], {
      stdio: ["pipe", "pipe", "inherit"],
    });

    /** @type {any[]} */
    const responses = [];
    let outBuf = Buffer.alloc(0);

    const collectResponses = new Promise((resolve, reject) => {
      child.stdout.on("data", (chunk) => {
        outBuf = Buffer.concat([outBuf, chunk]);
        while (outBuf.length > 0) {
          // Strip leading whitespace
          let idx = 0;
          while (
            idx < outBuf.length &&
            (outBuf[idx] === 0x20 || outBuf[idx] === 0x09 || outBuf[idx] === 0x0d || outBuf[idx] === 0x0a)
          ) {
            idx++;
          }
          if (idx > 0) outBuf = outBuf.subarray(idx);
          if (outBuf.length === 0) break;

          if (outBuf[0] === 0x7b) {
            const nl = outBuf.indexOf(0x0a);
            if (nl === -1) break;
            const line = outBuf.subarray(0, nl).toString("utf8").trim();
            outBuf = outBuf.subarray(nl + 1);
            responses.push(JSON.parse(line));
          } else {
            const hdrEnd = outBuf.indexOf("\r\n\r\n");
            if (hdrEnd === -1) break;
            const hdr = outBuf.subarray(0, hdrEnd).toString("utf8");
            const match = /content-length:\s*(\d+)/i.exec(hdr);
            const len = Number(match[1]);
            if (outBuf.length < hdrEnd + 4 + len) break;
            const body = outBuf.subarray(hdrEnd + 4, hdrEnd + 4 + len).toString("utf8");
            outBuf = outBuf.subarray(hdrEnd + 4 + len);
            responses.push(JSON.parse(body));
          }

          if (responses.length === 3) {
            resolve(responses);
          }
        }
      });
      child.on("error", reject);
    });

    // Message 1: line-delimited `initialize`
    child.stdin.write(
      JSON.stringify({
        jsonrpc: "2.0",
        id: 1,
        method: "initialize",
        params: { protocolVersion: "2024-11-05" },
      }) + "\n"
    );

    // Notification (no id -> expects no reply)
    child.stdin.write(
      JSON.stringify({
        jsonrpc: "2.0",
        method: "notifications/initialized",
      }) + "\n"
    );

    // Message 2: Content-Length framed `tools/list`
    const listPayload = Buffer.from(
      JSON.stringify({ jsonrpc: "2.0", id: 2, method: "tools/list" }),
      "utf8"
    );
    child.stdin.write(`Content-Length: ${listPayload.byteLength}\r\n\r\n`);
    child.stdin.write(listPayload);

    // Message 3: Fused 1-turn `run_script` with lint + quad PNG view + STEP export to disk
    child.stdin.write(
      JSON.stringify({
        jsonrpc: "2.0",
        id: 3,
        method: "tools/call",
        params: {
          name: "run_script",
          arguments: {
            code: "c = rs.AddCylinder([0,0,0], 18, 10)\nrs.FilletEdges(c, 'top_rim', 1.2)\nrs.ObjectName(c, 'pin')",
            lint: true,
            views: ["quad"],
            width: 240,
            height: 180,
            out: mcpStepOut,
          },
        },
      }) + "\n"
    );

    await collectResponses;
    child.stdin.end();

    assert.equal(responses[0].id, 1);
    assert.equal(responses[0].result.serverInfo.name, "ceros");
    assert.equal(responses[1].id, 2);
    assert.ok(responses[1].result.tools.some((t) => t.name === "run_script"));
    assert.equal(responses[2].id, 3);
    assert.equal(responses[2].result.isError, false);

    const toolContent = responses[2].result.content;
    const summary = JSON.parse(toolContent[0].text);
    assert.equal(summary.ok, true);
    assert.equal(summary.lint.ok, true);
    assert.equal(summary.exported.format, "step");

    const imageBlock = toolContent.find((b) => b.type === "image");
    assert.ok(imageBlock, "inline base64 PNG returned");
    const decodedPng = Buffer.from(imageBlock.data, "base64");
    assert.deepEqual(Array.from(decodedPng.subarray(0, 4)), [0x89, 0x50, 0x4e, 0x47]);
    assert.ok(fs.existsSync(mcpStepOut) && fs.statSync(mcpStepOut).size > 500, "MCP exported STEP to disk");
    console.log("   PASS: `ceros-mcp.mjs` stdio JSON-RPC 2.0 server verified.");
  }
} finally {
  fs.rmSync(tmpDir, { recursive: true, force: true });
}

console.log("\nALL CEROS NPM + WASM TESTS PASSED (100%)!");
