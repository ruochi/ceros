#!/usr/bin/env node
/**
 * `ceros` — Zero-install WebAssembly NURBS & Trimmed B-Rep CAD CLI and stdio MCP server.
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { CerosSession } from "../src/index.mjs";
import { startMcpServer } from "./ceros-mcp.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const pkgJson = JSON.parse(
  fs.readFileSync(path.resolve(__dirname, "../package.json"), "utf8")
);

const VIEW_LABELS = {
  quad: "quad",
  "4view": "quad",
  all: "quad",
  perspective: "perspective",
  persp: "perspective",
  top: "top",
  plan: "top",
  xy: "top",
  front: "front",
  xz: "front",
  right: "right",
  side: "right",
  yz: "right",
  iso: "iso",
  isometric: "iso",
};

const STYLE_LABELS = {
  studio: "studio",
  shaded: "studio",
  pbr: "studio",
  diag: "diag",
  diagnostic: "diag",
  debug: "diag",
  "2x2": "diag",
  topo: "topo",
  topology: "topo",
  uv: "topo",
  wire: "topo",
  mesh: "topo",
  zebra: "zebra",
  stripes: "zebra",
  curvature: "zebra",
  ruler: "ruler",
  rulers: "ruler",
  ortho: "ruler",
  xray: "xray",
  "x-ray": "xray",
  lint: "xray",
  section: "section",
  cut: "section",
  hatch: "section",
  selectors: "selectors",
  selector: "selectors",
  ids: "selectors",
  faces: "selectors",
  som: "selectors",
};

const VALID_UNITS = new Set(["mm", "cm", "m", "inch"]);
const CAD_IMPORT_EXTS = new Set([".step", ".stp", ".3dm", ".stl", ".obj"]);

const HELP_TEXT = `\
Ceros — Zero-GPU WebAssembly NURBS & Trimmed B-Rep CAD Engine for AI Agents

USAGE:
  ceros <COMMAND> [OPTIONS]

COMMANDS:
  eval [script|cad|-] Execute a Rhino Python / JS script (or convert an imported CAD file)
  render <file|->     Render Studio or AI diagnostic PNG (--out preview.png --style studio|diag|zebra|...)
  debug <file|->      Render 2x2 AI Diagnostic Master Sheet PNG (1920x1440 default, --out debug.png)
  draw <file|->       Generate a 4-view HLR dimensioned vector SVG blueprint (--out part.svg)
  lint <file|->       Run manifold & multi-part assembly contact-graph lint
  inspect <file|->    Inspect scene objects, NURBS definitions, and exact Gauss mass properties
  spec                Print compact (~520-token) LLM \`rhinoscriptsyntax\` (\`rs.*\`) cheat sheet
  mcp                 Start JSON-RPC 2.0 stdio Model Context Protocol (MCP) server

EVAL / IMPORT / EXPORT OPTIONS:
  -c, --code <CODE>       Inline Python or JavaScript modeling code
      --import <PATH>     Import existing CAD/mesh file (.step, .stp, .3dm, .stl, .obj) before eval
  -o, --out <PATH>        Export by extension (.step, .3dm, .3mf, .glb, .stl, .obj, .svg, .png, .brep.json)
      --step <PATH>       Export ISO 10303-21 AP214 .step file
      --3dm <PATH>        Export Rhino openNURBS .3dm file
      --3mf <PATH>        Export 3D Manufacturing Format .3mf multi-color archive
      --glb <PATH>        Export binary PBR glTF 2.0 .glb file
      --stl <PATH>        Export binary .stl mesh file
      --obj <PATH>        Export Wavefront .obj mesh/curve file
      --onbrep <PATH>     Export openNURBS ON_Brep topological JSON
      --render <PATH>     Render Studio / styled .png preview
      --debug <PATH>      Render 2x2 AI Diagnostic Master Sheet .png (1920x1440)
      --draw <PATH>       Generate 4-view vector .svg engineering blueprint
      --view <VIEW>       Camera view: quad (default), perspective, top, front, right, iso
      --style <STYLE>     Render style: studio (default), diag (2x2), topo, zebra, ruler, xray, section, selectors
      --width <PX>        PNG width in pixels (default: 1920 for diag, 1024 otherwise)
      --height <PX>       PNG height in pixels (default: 1440 for diag, 768 otherwise)
      --unit <UNIT>       Length unit: mm (default), cm, m, inch
      --title <TITLE>     Product / blueprint title
      --id <ID_OR_NAME>   Target specific object ID or name (for inspect)
      --lint              Include craftsmanship & assembly contact-graph lint report
      --dfm <MODE>        Run 3D-printing DFM printability audit (e.g. --dfm fdm; implies --lint)
      --teardown          Include assembly explode-vector & DFM teardown contract (for inspect)
      --json              Emit machine-readable JSON output
  -h, --help              Print help
  -V, --version           Print version
`;

function resolveOutputPath(raw) {
  return path.isAbsolute(raw) ? raw : path.resolve(process.cwd(), raw);
}

function parseCliOpts(args) {
  const opts = {
    scriptPath: null,
    inlineCode: null,
    /** @type {string[]} */
    imports: [],
    /** @type {Array<{ path: string, format: string | null, style?: string }>} */
    outputs: [],
    view: "quad",
    style: "studio",
    styleExplicit: false,
    width: 1024,
    height: 768,
    sizeExplicit: false,
    unit: "mm",
    title: null,
    targetId: null,
    lint: false,
    dfm: null,
    teardown: false,
    json: false,
  };

  for (let i = 0; i < args.length; i++) {
    const a = args[i];
    const nextVal = (flag) => {
      i += 1;
      if (i >= args.length) {
        throw new Error(`Missing value after \`${flag}\`.`);
      }
      return args[i];
    };

    switch (a) {
      case "-h":
      case "--help":
        process.stdout.write(HELP_TEXT);
        process.exit(0);
        break;
      case "-c":
      case "--code":
        opts.inlineCode = nextVal(a);
        break;
      case "--import":
        opts.imports.push(nextVal(a));
        break;
      case "-o":
      case "--out":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: null });
        break;
      case "--step":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "step" });
        break;
      case "--3dm":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "3dm" });
        break;
      case "--3mf":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "3mf" });
        break;
      case "--glb":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "glb" });
        break;
      case "--stl":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "stl" });
        break;
      case "--obj":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "obj" });
        break;
      case "--onbrep":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "onbrep" });
        break;
      case "--render":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "png" });
        break;
      case "--debug":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "png", style: "diag" });
        break;
      case "--draw":
        opts.outputs.push({ path: resolveOutputPath(nextVal(a)), format: "svg" });
        break;
      case "--view": {
        const raw = nextVal(a).trim().toLowerCase();
        const canonical = VIEW_LABELS[raw];
        if (!canonical) {
          throw new Error(
            `Unknown view "${raw}". Expected quad, perspective, top, front, right, or iso.`
          );
        }
        opts.view = canonical;
        break;
      }
      case "--style": {
        const raw = nextVal(a).trim().toLowerCase();
        const canonical = STYLE_LABELS[raw];
        if (!canonical) {
          throw new Error(
            `Unknown style "${raw}". Expected studio, diag, topo, zebra, ruler, xray, section, or selectors.`
          );
        }
        opts.style = canonical;
        opts.styleExplicit = true;
        break;
      }
      case "--width": {
        const raw = nextVal(a);
        const n = Number.parseInt(raw, 10);
        if (!Number.isFinite(n) || n <= 0) {
          throw new Error(`Invalid --width "${raw}".`);
        }
        opts.width = Math.min(4096, Math.max(64, n));
        opts.sizeExplicit = true;
        break;
      }
      case "--height": {
        const raw = nextVal(a);
        const n = Number.parseInt(raw, 10);
        if (!Number.isFinite(n) || n <= 0) {
          throw new Error(`Invalid --height "${raw}".`);
        }
        opts.height = Math.min(4096, Math.max(64, n));
        opts.sizeExplicit = true;
        break;
      }
      case "--unit": {
        const u = nextVal(a).trim().toLowerCase();
        const norm = u === "in" || u === "inches" ? "inch" : u;
        if (!VALID_UNITS.has(norm)) {
          throw new Error(`Unknown unit "${u}". Expected mm, cm, m, or inch.`);
        }
        opts.unit = norm;
        break;
      }
      case "--title":
        opts.title = nextVal(a);
        break;
      case "--id":
        opts.targetId = nextVal(a);
        break;
      case "--lint":
        opts.lint = true;
        break;
      case "--dfm": {
        const mode = nextVal(a).trim().toLowerCase();
        if (mode !== "fdm") {
          throw new Error(`Unsupported --dfm mode "${mode}". Supported: fdm.`);
        }
        opts.dfm = mode;
        opts.lint = true;
        break;
      }
      case "--teardown":
        opts.teardown = true;
        break;
      case "--json":
        opts.json = true;
        break;
      case "-":
        opts.scriptPath = "-";
        break;
      default:
        if (a.startsWith("-")) {
          throw new Error(`Unknown option "${a}". Run \`ceros --help\` for usage.`);
        }
        if (opts.scriptPath === null) {
          opts.scriptPath = a;
        } else {
          throw new Error(`Unexpected positional argument "${a}".`);
        }
    }
  }

  return opts;
}

function loadSource(opts) {
  if (opts.inlineCode !== null) {
    return { source: opts.inlineCode, title: opts.title };
  }
  if (opts.scriptPath === null || opts.scriptPath === "-") {
    let stdinText = "";
    try {
      stdinText = fs.readFileSync(0, "utf8");
    } catch (err) {
      throw new Error(`Failed to read script from stdin: ${err.message}`);
    }
    if (!stdinText.trim()) {
      throw new Error(
        'No script provided (pass a script file, `--code "..."`, or pipe via stdin).'
      );
    }
    return { source: stdinText, title: opts.title };
  }

  let src;
  try {
    src = fs.readFileSync(opts.scriptPath, "utf8");
  } catch (err) {
    throw new Error(`Failed to read script "${opts.scriptPath}": ${err.message}`);
  }
  const stem = path.basename(opts.scriptPath, path.extname(opts.scriptPath));
  return { source: src, title: opts.title ?? (stem || null) };
}

async function evalIntoSession(opts) {
  const session = await CerosSession.create();
  const importedCreated = [];
  const importedLogs = [];

  for (const impPath of opts.imports) {
    const raw = fs.readFileSync(impPath);
    const res = session.importBytes(raw, { path: impPath });
    importedCreated.push(...res.imported);
    for (const w of res.warnings ?? []) {
      importedLogs.push(`import warning (${impPath}): ${w}`);
    }
  }

  if (opts.inlineCode === null) {
    if (opts.scriptPath && opts.scriptPath !== "-") {
      const ext = path.extname(opts.scriptPath).toLowerCase();
      if (CAD_IMPORT_EXTS.has(ext)) {
        const raw = fs.readFileSync(opts.scriptPath);
        const res = session.importBytes(raw, { path: opts.scriptPath });
        importedCreated.push(...res.imported);
        for (const w of res.warnings ?? []) {
          importedLogs.push(`import warning (${opts.scriptPath}): ${w}`);
        }
        const stem = path.basename(opts.scriptPath, path.extname(opts.scriptPath));
        return {
          session,
          run: {
            ok: true,
            created: importedCreated,
            deleted: [],
            logs: importedLogs,
            value: null,
          },
          activeObjects: res.active_objects,
          title: opts.title ?? (stem || null),
        };
      }
    } else if (!opts.scriptPath && opts.imports.length > 0) {
      const first = opts.imports[0];
      const stem = path.basename(first, path.extname(first));
      return {
        session,
        run: {
          ok: true,
          created: importedCreated,
          deleted: [],
          logs: importedLogs,
          value: null,
        },
        activeObjects: session.listObjects().length,
        title: opts.title ?? (stem || null),
      };
    }
  }

  const { source, title } = loadSource(opts);
  const { run, active_objects } = session.runScript(source, { reset: false, lint: false });

  if (!run.ok) {
    if (opts.json) {
      console.log(JSON.stringify(run, null, 2));
      session.dispose();
      throw new Error("");
    }
    const err = run.error;
    if (err) {
      const loc =
        err.line && err.line > 0
          ? err.col != null
            ? ` (line ${err.line}:${err.col})`
            : ` (line ${err.line})`
          : "";
      let msg = `error[${err.code}]${loc}: ${err.message}`;
      if (err.hint) {
        msg += `\n  hint: ${err.hint}`;
      }
      session.dispose();
      throw new Error(msg);
    }
    session.dispose();
    throw new Error("Script execution failed.");
  }

  return { session, run, activeObjects: active_objects, title };
}

function defaultDims(style, view) {
  if (style === "diag") return [1920, 1440];
  if (view === "quad") return [1280, 960];
  return [1024, 768];
}

function runExports(session, opts, title) {
  const summaries = [];
  for (const entry of opts.outputs) {
    const st = entry.style ?? opts.style;
    const [defW, defH] = defaultDims(st, opts.view);
    const effW = opts.sizeExplicit ? opts.width : defW;
    const effH = opts.sizeExplicit ? opts.height : defH;
    const derivedTitle =
      title ?? path.basename(entry.path, path.extname(entry.path)) ?? undefined;
    const meta = session.exportWithMeta(entry.format, {
      path: entry.path,
      unit: opts.unit,
      view: opts.view,
      style: st,
      width: effW,
      height: effH,
      title: derivedTitle,
    });
    fs.mkdirSync(path.dirname(entry.path), { recursive: true });
    fs.writeFileSync(entry.path, meta.bytes);
    summaries.push({
      path: entry.path,
      format: meta.format,
      bytes: meta.byteLength,
      ...(meta.warnings.length > 0 ? { warnings: meta.warnings } : {}),
    });
  }
  return summaries;
}

async function cmdEval(args) {
  const opts = parseCliOpts(args);
  const { session, run, activeObjects, title } = await evalIntoSession(opts);
  try {
    const exportsList = runExports(session, opts, title);
    const lintReport = opts.lint ? session.lint(opts.dfm ? { dfm: opts.dfm } : {}) : null;

    if (opts.json) {
      console.log(
        JSON.stringify(
          {
            ok: true,
            created: run.created,
            deleted: run.deleted,
            active_objects: activeObjects,
            logs: run.logs,
            value: run.value ?? null,
            exports: exportsList,
            lint: lintReport,
            ...(lintReport?.dfm ? { dfm: lintReport.dfm } : {}),
          },
          null,
          2
        )
      );
    } else {
      for (const line of run.logs) {
        console.log(line);
      }
      if (run.value !== undefined && run.value !== null) {
        console.log(`=> ${JSON.stringify(run.value)}`);
      }
      console.log(
        `ok: ${activeObjects} active object(s) (created ${run.created.length}, deleted ${run.deleted.length})`
      );
      for (const ex of exportsList) {
        console.log(`exported [${ex.format}]: ${ex.path} (${ex.bytes} bytes)`);
        if (ex.warnings) {
          for (const w of ex.warnings) {
            console.error(`  warning: ${w}`);
          }
        }
      }
      if (lintReport) {
        console.log(`lint: ${lintReport.summary}`);
      }
    }
  } finally {
    session.dispose();
  }
}

async function cmdRender(args) {
  const opts = parseCliOpts(args);
  if (opts.outputs.length === 0) {
    opts.outputs.push({ path: resolveOutputPath("preview.png"), format: "png" });
  } else {
    for (const entry of opts.outputs) {
      if (!entry.format) entry.format = "png";
    }
  }
  const { session, title } = await evalIntoSession(opts);
  try {
    const exportsList = runExports(session, opts, title);
    if (opts.json) {
      console.log(JSON.stringify(exportsList, null, 2));
    } else {
      const [defW, defH] = defaultDims(opts.style, opts.view);
      const effW = opts.sizeExplicit ? opts.width : defW;
      const effH = opts.sizeExplicit ? opts.height : defH;
      for (const ex of exportsList) {
        console.log(
          `rendered ${opts.view} [${opts.style}] (${effW}x${effH}, ${ex.format}): ${ex.path} (${ex.bytes} bytes)`
        );
      }
    }
  } finally {
    session.dispose();
  }
}

async function cmdDebug(args) {
  const opts = parseCliOpts(args);
  if (!opts.styleExplicit) {
    opts.style = "diag";
    opts.styleExplicit = true;
  }
  if (opts.outputs.length === 0) {
    opts.outputs.push({ path: resolveOutputPath("debug.png"), format: "png", style: opts.style });
  } else {
    for (const entry of opts.outputs) {
      if (!entry.format) entry.format = "png";
    }
  }
  const { session, title } = await evalIntoSession(opts);
  try {
    const exportsList = runExports(session, opts, title);
    if (opts.json) {
      console.log(JSON.stringify(exportsList, null, 2));
    } else {
      const [defW, defH] = defaultDims(opts.style, opts.view);
      const effW = opts.sizeExplicit ? opts.width : defW;
      const effH = opts.sizeExplicit ? opts.height : defH;
      for (const ex of exportsList) {
        console.log(
          `debug ${opts.view} [${opts.style}] (${effW}x${effH}, ${ex.format}): ${ex.path} (${ex.bytes} bytes)`
        );
      }
    }
  } finally {
    session.dispose();
  }
}

async function cmdDraw(args) {
  const opts = parseCliOpts(args);
  if (opts.outputs.length === 0) {
    opts.outputs.push({ path: resolveOutputPath("blueprint.svg"), format: "svg" });
  } else {
    for (const entry of opts.outputs) {
      if (!entry.format) entry.format = "svg";
    }
  }
  const { session, title } = await evalIntoSession(opts);
  try {
    const exportsList = runExports(session, opts, title);
    if (opts.json) {
      console.log(JSON.stringify(exportsList, null, 2));
    } else {
      for (const ex of exportsList) {
        console.log(`blueprint [svg]: ${ex.path} (${ex.bytes} bytes)`);
      }
    }
  } finally {
    session.dispose();
  }
}

async function cmdLint(args) {
  const opts = parseCliOpts(args);
  const { session } = await evalIntoSession(opts);
  try {
    const report = session.lint(opts.dfm ? { dfm: opts.dfm } : {});
    if (opts.json) {
      console.log(JSON.stringify(report, null, 2));
    } else {
      console.log(report.summary);
      for (const obj of report.objects) {
        const label = obj.name ?? obj.id;
        console.log(
          `  - ${obj.id} (${label}, ${obj.kind}): ${obj.status} [faces=${obj.faces}, naked_edges=${obj.naked_edges}, area=${obj.area}, volume=${obj.volume}]`
        );
        for (const issue of obj.issues ?? []) {
          console.log(`      issue: ${issue}`);
        }
      }
      for (const rel of report.relations) {
        console.log(
          `  * ${rel.a} <-> ${rel.b}: ${rel.relation} (min_dist = ${Number(rel.distance).toFixed(6)})`
        );
        if (rel.note) {
          console.log(`      note: ${rel.note}`);
        }
      }
      if (report.dfm) {
        console.log(
          `DFM [FDM]: ${report.dfm.pass ? "PASS" : "WARN"} (bed_contact=${Number(report.dfm.total_bed_contact_mm2).toFixed(2)} mm², overhang_ratio=${Number(report.dfm.total_overhang_ratio).toFixed(4)})`
        );
        for (const w of report.dfm.warnings ?? []) {
          console.log(`  ! dfm: ${w}`);
        }
      }
    }
    if (!report.ok) {
      throw new Error(`Lint failed with ${report.error_count} error(s).`);
    }
  } finally {
    session.dispose();
  }
}

async function cmdInspect(args) {
  const opts = parseCliOpts(args);
  const { session } = await evalIntoSession(opts);
  try {
    const data = opts.targetId
      ? session.inspectObject(opts.targetId)
      : session.inspectObject(undefined, { teardown: opts.teardown || opts.json });
    console.log(JSON.stringify(data, null, 2));
  } finally {
    session.dispose();
  }
}

async function cmdSpec() {
  const session = await CerosSession.create();
  try {
    process.stdout.write(session.spec());
  } finally {
    session.dispose();
  }
}

async function main() {
  const args = process.argv.slice(2);
  if (args.length === 0) {
    process.stdout.write(HELP_TEXT);
    return;
  }

  switch (args[0]) {
    case "-h":
    case "--help":
    case "help":
      process.stdout.write(HELP_TEXT);
      return;
    case "-V":
    case "--version":
    case "version":
      console.log(`ceros ${pkgJson.version}`);
      return;
    case "spec":
      await cmdSpec();
      return;
    case "mcp":
      await startMcpServer();
      return;
    case "eval":
      await cmdEval(args.slice(1));
      return;
    case "render":
      await cmdRender(args.slice(1));
      return;
    case "debug":
      await cmdDebug(args.slice(1));
      return;
    case "draw":
      await cmdDraw(args.slice(1));
      return;
    case "lint":
      await cmdLint(args.slice(1));
      return;
    case "inspect":
      await cmdInspect(args.slice(1));
      return;
    default:
      throw new Error(`Unknown subcommand "${args[0]}". Run \`ceros --help\` for usage.`);
  }
}

main().catch((err) => {
  const msg = err instanceof Error ? err.message : String(err);
  if (msg) {
    process.stderr.write(msg + "\n");
  }
  process.exit(1);
});
