#!/usr/bin/env node
/**
 * Compiles `crates/ceros-wasm` for `wasm32-unknown-unknown --release` and copies
 * `ceros_wasm.wasm` into `npm/wasm/ceros_wasm.wasm` (and optionally `docs/playground/ceros_wasm.wasm`
 * when `--stage-playground` is passed).
 */

import { execFileSync } from "node:child_process";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const npmDir = path.resolve(__dirname, "..");
const repoRoot = path.resolve(npmDir, "..");
const targetDir = process.env.CARGO_TARGET_DIR
  ? path.resolve(process.env.CARGO_TARGET_DIR)
  : path.join(repoRoot, "target");

console.log("[ceros-build] Building crates/ceros-wasm (wasm32-unknown-unknown --release)...");
execFileSync(
  "cargo",
  ["build", "-p", "ceros-wasm", "--target", "wasm32-unknown-unknown", "--release"],
  {
    cwd: repoRoot,
    stdio: "inherit",
    env: { ...process.env, CARGO_TARGET_DIR: targetDir },
  }
);

const builtWasm = path.join(targetDir, "wasm32-unknown-unknown", "release", "ceros_wasm.wasm");
if (!fs.existsSync(builtWasm)) {
  throw new Error(`Expected compiled WebAssembly artifact at ${builtWasm}`);
}

const destDir = path.join(npmDir, "wasm");
fs.mkdirSync(destDir, { recursive: true });
const destWasm = path.join(destDir, "ceros_wasm.wasm");
fs.copyFileSync(builtWasm, destWasm);

const sizeKb = (fs.statSync(destWasm).size / 1024).toFixed(1);
console.log(`[ceros-build] Staged ${destWasm} (${sizeKb} KB)`);

if (process.argv.includes("--stage-playground")) {
  const playgroundDir = path.join(repoRoot, "docs", "playground");
  fs.mkdirSync(playgroundDir, { recursive: true });
  const playgroundWasm = path.join(playgroundDir, "ceros_wasm.wasm");
  fs.copyFileSync(builtWasm, playgroundWasm);
  console.log(`[ceros-build] Staged ${playgroundWasm} (${sizeKb} KB)`);
}
