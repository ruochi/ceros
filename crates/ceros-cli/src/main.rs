//! `ceros` — Headless zero-GPU NURBS & Trimmed B-Rep CAD CLI and stdio MCP server for AI agents.

mod export_io;
mod mcp;
mod spec;

use std::env;
use std::fs;
use std::io::{self, Read};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use ceros_brep::{RenderStyle, StepUnit, ViewKind};
use ceros_lang::{RunResult, Session};
use serde_json::json;

use crate::export_io::{
    detect_import_format, import_file, resolve_output_path, write_export, ExportRequest,
    ExportSummary,
};

const HELP_TEXT: &str = "\
Ceros — Zero-GPU Pure-Rust NURBS & Trimmed B-Rep CAD Engine for AI Agents

USAGE:
  ceros <COMMAND> [OPTIONS]

COMMANDS:
  eval [script|cad|-] Execute a Rhino Python / JS script (or convert an imported CAD file)
  render <file|->     Render Studio or AI diagnostic PNG (--out preview.png --style studio|diag|zebra|...)
  debug <file|->      Render 2x2 AI Diagnostic Master Sheet PNG (1920x1440 default, --out debug.png)
  draw <file|->       Generate a 4-view HLR dimensioned vector SVG blueprint (--out part.svg)
  lint <file|->       Run manifold & multi-part assembly contact-graph lint
  inspect <file|->    Inspect scene objects, NURBS definitions, and exact Gauss mass properties
  spec                Print compact (~520-token) LLM `rhinoscriptsyntax` (`rs.*`) cheat sheet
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
";

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match run_cli(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("{msg}");
            ExitCode::FAILURE
        }
    }
}

fn run_cli(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        print!("{HELP_TEXT}");
        return Ok(());
    }

    match args[0].as_str() {
        "-h" | "--help" | "help" => {
            print!("{HELP_TEXT}");
            Ok(())
        }
        "-V" | "--version" | "version" => {
            println!("ceros {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        "spec" => {
            print!("{}", spec::CEROS_SPEC);
            Ok(())
        }
        "mcp" => mcp::serve_stdio().map_err(|e| format!("MCP stdio error: {e}")),
        "eval" => cmd_eval(&args[1..]),
        "render" => cmd_render(&args[1..]),
        "debug" => cmd_debug(&args[1..]),
        "draw" => cmd_draw(&args[1..]),
        "lint" => cmd_lint(&args[1..]),
        "inspect" => cmd_inspect(&args[1..]),
        other => Err(format!(
            "Unknown subcommand \"{other}\". Run `ceros --help` for usage."
        )),
    }
}

#[derive(Default)]
struct CliOpts {
    script_path: Option<String>,
    inline_code: Option<String>,
    imports: Vec<PathBuf>,
    outputs: Vec<(PathBuf, Option<&'static str>)>,
    debug_outputs: Vec<PathBuf>,
    view: ViewKind,
    style: RenderStyle,
    style_explicit: bool,
    width: u32,
    height: u32,
    size_explicit: bool,
    unit: StepUnit,
    title: Option<String>,
    target_id: Option<String>,
    lint: bool,
    dfm: Option<String>,
    teardown: bool,
    json: bool,
}

impl CliOpts {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut opts = Self {
            view: ViewKind::Quad,
            style: RenderStyle::Studio,
            width: 1024,
            height: 768,
            unit: StepUnit::Mm,
            ..Self::default()
        };

        let mut i = 0;
        while i < args.len() {
            let a = args[i].as_str();
            let next_val = |idx: &mut usize, flag: &str| -> Result<String, String> {
                *idx += 1;
                args.get(*idx)
                    .cloned()
                    .ok_or_else(|| format!("Missing value after `{flag}`."))
            };

            match a {
                "-h" | "--help" => {
                    print!("{HELP_TEXT}");
                    std::process::exit(0);
                }
                "-c" | "--code" => opts.inline_code = Some(next_val(&mut i, a)?),
                "--import" => {
                    opts.imports.push(PathBuf::from(next_val(&mut i, a)?));
                }
                "-o" | "--out" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, None));
                }
                "--step" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("step")));
                }
                "--3dm" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("3dm")));
                }
                "--3mf" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("3mf")));
                }
                "--glb" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("glb")));
                }
                "--stl" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("stl")));
                }
                "--obj" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("obj")));
                }
                "--onbrep" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("onbrep")));
                }
                "--render" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("png")));
                }
                "--debug" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.debug_outputs.push(p);
                }
                "--draw" => {
                    let p = resolve_output_path(&next_val(&mut i, a)?);
                    opts.outputs.push((p, Some("svg")));
                }
                "--view" => {
                    let v = next_val(&mut i, a)?;
                    opts.view = ViewKind::parse(&v).ok_or_else(|| {
                        format!(
                            "Unknown view \"{v}\". Expected quad, perspective, top, front, right, or iso."
                        )
                    })?;
                }
                "--style" => {
                    let s = next_val(&mut i, a)?;
                    opts.style = RenderStyle::parse(&s).ok_or_else(|| {
                        format!(
                            "Unknown style \"{s}\". Expected studio, diag, topo, zebra, ruler, xray, section, or selectors."
                        )
                    })?;
                    opts.style_explicit = true;
                }
                "--width" => {
                    let w = next_val(&mut i, a)?;
                    opts.width = w
                        .parse::<u32>()
                        .map_err(|_| format!("Invalid --width \"{w}\"."))?
                        .clamp(64, 4096);
                    opts.size_explicit = true;
                }
                "--height" => {
                    let h = next_val(&mut i, a)?;
                    opts.height = h
                        .parse::<u32>()
                        .map_err(|_| format!("Invalid --height \"{h}\"."))?
                        .clamp(64, 4096);
                    opts.size_explicit = true;
                }
                "--unit" => {
                    let u = next_val(&mut i, a)?;
                    opts.unit = u.parse::<StepUnit>().map_err(|e| e.to_string())?;
                }
                "--title" => opts.title = Some(next_val(&mut i, a)?),
                "--id" => opts.target_id = Some(next_val(&mut i, a)?),
                "--lint" => opts.lint = true,
                "--dfm" => {
                    let mode = next_val(&mut i, a)?.trim().to_ascii_lowercase();
                    if mode != "fdm" {
                        return Err(format!("Unsupported --dfm mode \"{mode}\". Supported: fdm."));
                    }
                    opts.dfm = Some(mode);
                    opts.lint = true;
                }
                "--teardown" => opts.teardown = true,
                "--json" => opts.json = true,
                "-" => opts.script_path = Some("-".to_string()),
                flag if flag.starts_with('-') => {
                    return Err(format!(
                        "Unknown option \"{flag}\". Run `ceros --help` for usage."
                    ));
                }
                positional => {
                    if opts.script_path.is_none() {
                        opts.script_path = Some(positional.to_string());
                    } else {
                        return Err(format!("Unexpected positional argument \"{positional}\"."));
                    }
                }
            }
            i += 1;
        }
        Ok(opts)
    }

    fn load_source(&self) -> Result<(String, Option<String>), String> {
        if let Some(code) = &self.inline_code {
            return Ok((code.clone(), self.title.clone()));
        }
        match self.script_path.as_deref() {
            None | Some("-") => {
                let mut buf = String::new();
                io::stdin()
                    .read_to_string(&mut buf)
                    .map_err(|e| format!("Failed to read script from stdin: {e}"))?;
                if buf.trim().is_empty() {
                    return Err(
                        "No script provided (pass a script file, `--code \"...\"`, or pipe via stdin)."
                            .to_string(),
                    );
                }
                Ok((buf, self.title.clone()))
            }
            Some(path_str) => {
                let path = PathBuf::from(path_str);
                let src = fs::read_to_string(&path)
                    .map_err(|e| format!("Failed to read script \"{}\": {e}", path.display()))?;
                let derived_title = self.title.clone().or_else(|| {
                    path.file_stem()
                        .and_then(|s| s.to_str())
                        .map(ToString::to_string)
                });
                Ok((src, derived_title))
            }
        }
    }
}

fn eval_into_session(opts: &CliOpts) -> Result<(Session, RunResult, Option<String>), String> {
    let mut session = Session::new();
    let mut imported_created: Vec<String> = Vec::new();
    let mut imported_logs: Vec<String> = Vec::new();

    for imp_path in &opts.imports {
        let sum = import_file(&mut session.doc, imp_path, None).map_err(|e| e.to_string())?;
        imported_created.extend(sum.imported);
        for w in sum.warnings {
            imported_logs.push(format!("import warning ({}): {w}", sum.path));
        }
    }

    // If positional path is a `.step`/`.stp`/`.3dm`/`.stl`/`.obj` CAD/mesh file (and no `--code` is given),
    // import it directly into the session without needing a wrapper Python/JS script!
    if opts.inline_code.is_none() {
        if let Some(path_str) = opts.script_path.as_deref() {
            if path_str != "-" {
                let p = Path::new(path_str);
                if detect_import_format(p).is_some() {
                    let sum = import_file(&mut session.doc, p, None).map_err(|e| e.to_string())?;
                    imported_created.extend(sum.imported);
                    for w in sum.warnings {
                        imported_logs.push(format!("import warning ({}): {w}", sum.path));
                    }
                    let derived_title = opts.title.clone().or_else(|| {
                        p.file_stem()
                            .and_then(|s| s.to_str())
                            .map(ToString::to_string)
                    });
                    let synthetic = RunResult {
                        ok: true,
                        created: imported_created,
                        deleted: Vec::new(),
                        logs: imported_logs,
                        value: None,
                        rolled_back: false,
                        error: None,
                    };
                    return Ok((session, synthetic, derived_title));
                }
            }
        } else if !opts.imports.is_empty() {
            let derived_title = opts.title.clone().or_else(|| {
                opts.imports[0]
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .map(ToString::to_string)
            });
            let synthetic = RunResult {
                ok: true,
                created: imported_created,
                deleted: Vec::new(),
                logs: imported_logs,
                value: None,
                rolled_back: false,
                error: None,
            };
            return Ok((session, synthetic, derived_title));
        }
    }

    let (source, title) = opts.load_source()?;
    let mut res = session.run_script(&source, false);
    if !res.ok {
        if opts.json {
            println!(
                "{}",
                serde_json::to_string_pretty(&res).unwrap_or_else(|_| "{}".to_string())
            );
        } else if let Some(err) = &res.error {
            let loc = match (err.line, err.col) {
                (Some(l), Some(c)) if l > 0 => format!(" (line {l}:{c})"),
                (Some(l), None) if l > 0 => format!(" (line {l})"),
                _ => String::new(),
            };
            let mut msg = format!("error[{}]{}: {}", err.code, loc, err.message);
            if let Some(hint) = &err.hint {
                msg.push_str(&format!("\n  hint: {hint}"));
            }
            return Err(msg);
        }
        return Err("Script execution failed.".to_string());
    }
    if !imported_created.is_empty() {
        imported_created.extend(res.created);
        res.created = imported_created;
    }
    if !imported_logs.is_empty() {
        imported_logs.extend(res.logs);
        res.logs = imported_logs;
    }
    Ok((session, res, title))
}

fn run_exports(
    session: &Session,
    opts: &CliOpts,
    title: Option<&str>,
) -> Result<Vec<ExportSummary>, String> {
    let (def_w, def_h) = opts.style.default_dimensions(opts.view);
    let eff_w = if opts.size_explicit { opts.width } else { def_w };
    let eff_h = if opts.size_explicit { opts.height } else { def_h };

    let mut summaries = Vec::with_capacity(opts.outputs.len() + opts.debug_outputs.len());
    for (path, fmt) in &opts.outputs {
        let req = ExportRequest {
            path,
            format_override: *fmt,
            unit: opts.unit,
            view: opts.view,
            style: opts.style,
            width: eff_w,
            height: eff_h,
            title,
            ids: None,
        };
        let summary = write_export(&session.doc, &req).map_err(|e| e.to_string())?;
        summaries.push(summary);
    }
    for path in &opts.debug_outputs {
        let diag_style = if opts.style_explicit {
            opts.style
        } else {
            RenderStyle::Diag
        };
        let (dw, dh) = if opts.size_explicit {
            (opts.width, opts.height)
        } else {
            diag_style.default_dimensions(opts.view)
        };
        let req = ExportRequest {
            path,
            format_override: Some("png"),
            unit: opts.unit,
            view: opts.view,
            style: diag_style,
            width: dw,
            height: dh,
            title,
            ids: None,
        };
        let summary = write_export(&session.doc, &req).map_err(|e| e.to_string())?;
        summaries.push(summary);
    }
    Ok(summaries)
}

fn cmd_eval(args: &[String]) -> Result<(), String> {
    let opts = CliOpts::parse(args)?;
    let (session, run, title) = eval_into_session(&opts)?;
    let exports = run_exports(&session, &opts, title.as_deref())?;
    let lint_report = if opts.lint {
        Some(session.doc.lint())
    } else {
        None
    };
    let dfm_report = if opts.dfm.as_deref() == Some("fdm") {
        Some(session.doc.check_printability(45.0))
    } else {
        None
    };

    if opts.json {
        let mut out = json!({
            "ok": true,
            "created": run.created,
            "deleted": run.deleted,
            "active_objects": session.doc.all_objects().len(),
            "logs": run.logs,
            "value": run.value,
            "exports": exports,
            "lint": lint_report,
        });
        if let Some(dfm) = &dfm_report {
            out["dfm"] = json!(dfm);
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?
        );
    } else {
        for line in &run.logs {
            println!("{line}");
        }
        if let Some(val) = &run.value {
            println!("=> {val}");
        }
        println!(
            "ok: {} active object(s) (created {}, deleted {})",
            session.doc.all_objects().len(),
            run.created.len(),
            run.deleted.len()
        );
        for ex in &exports {
            println!("exported [{}]: {} ({} bytes)", ex.format, ex.path, ex.bytes);
            for w in &ex.warnings {
                eprintln!("  warning: {w}");
            }
        }
        if let Some(rep) = &lint_report {
            println!("lint: {}", rep.summary);
        }
        if let Some(dfm) = &dfm_report {
            println!(
                "dfm[fdm]: {} (bed_contact={:.1} mm², overhang_ratio={:.3}, warnings={})",
                if dfm.pass { "PASS" } else { "WARN" },
                dfm.total_bed_contact_mm2,
                dfm.total_overhang_ratio,
                dfm.warnings.len()
            );
        }
    }
    Ok(())
}

fn cmd_render(args: &[String]) -> Result<(), String> {
    let mut opts = CliOpts::parse(args)?;
    if opts.outputs.is_empty() {
        opts.outputs
            .push((resolve_output_path("preview.png"), Some("png")));
    } else {
        for entry in &mut opts.outputs {
            if entry.1.is_none() {
                entry.1 = Some("png");
            }
        }
    }
    let (def_w, def_h) = opts.style.default_dimensions(opts.view);
    let eff_w = if opts.size_explicit { opts.width } else { def_w };
    let eff_h = if opts.size_explicit { opts.height } else { def_h };
    let (session, _, title) = eval_into_session(&opts)?;
    let exports = run_exports(&session, &opts, title.as_deref())?;
    if opts.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&exports).map_err(|e| e.to_string())?
        );
    } else {
        for ex in &exports {
            println!(
                "rendered {} [{}] ({}x{}, {}): {} ({} bytes)",
                opts.view.label(),
                opts.style.label(),
                eff_w,
                eff_h,
                ex.format,
                ex.path,
                ex.bytes
            );
        }
    }
    Ok(())
}

fn cmd_debug(args: &[String]) -> Result<(), String> {
    let mut opts = CliOpts::parse(args)?;
    if !opts.style_explicit {
        opts.style = RenderStyle::Diag;
        opts.style_explicit = true;
    }
    if opts.outputs.is_empty() && opts.debug_outputs.is_empty() {
        opts.outputs
            .push((resolve_output_path("debug.png"), Some("png")));
    } else {
        for entry in &mut opts.outputs {
            if entry.1.is_none() {
                entry.1 = Some("png");
            }
        }
    }
    let (def_w, def_h) = opts.style.default_dimensions(opts.view);
    let eff_w = if opts.size_explicit { opts.width } else { def_w };
    let eff_h = if opts.size_explicit { opts.height } else { def_h };
    let (session, _, title) = eval_into_session(&opts)?;
    let exports = run_exports(&session, &opts, title.as_deref())?;
    if opts.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&exports).map_err(|e| e.to_string())?
        );
    } else {
        for ex in &exports {
            println!(
                "debug {} [{}] ({}x{}, {}): {} ({} bytes)",
                opts.view.label(),
                opts.style.label(),
                eff_w,
                eff_h,
                ex.format,
                ex.path,
                ex.bytes
            );
        }
    }
    Ok(())
}

fn cmd_draw(args: &[String]) -> Result<(), String> {
    let mut opts = CliOpts::parse(args)?;
    if opts.outputs.is_empty() {
        opts.outputs
            .push((resolve_output_path("blueprint.svg"), Some("svg")));
    } else {
        for entry in &mut opts.outputs {
            if entry.1.is_none() {
                entry.1 = Some("svg");
            }
        }
    }
    let (session, _, title) = eval_into_session(&opts)?;
    let exports = run_exports(&session, &opts, title.as_deref())?;
    if opts.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&exports).map_err(|e| e.to_string())?
        );
    } else {
        for ex in &exports {
            println!("blueprint [svg]: {} ({} bytes)", ex.path, ex.bytes);
        }
    }
    Ok(())
}

fn cmd_lint(args: &[String]) -> Result<(), String> {
    let opts = CliOpts::parse(args)?;
    let (session, _, _) = eval_into_session(&opts)?;
    let report = session.doc.lint();
    let dfm = if opts.dfm.as_deref() == Some("fdm") {
        Some(session.doc.check_printability(45.0))
    } else {
        None
    };
    if opts.json {
        let mut val = serde_json::to_value(&report).map_err(|e| e.to_string())?;
        if let (Some(map), Some(dfm_rep)) = (val.as_object_mut(), &dfm) {
            map.insert(
                "dfm".to_string(),
                serde_json::to_value(dfm_rep).map_err(|e| e.to_string())?,
            );
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?
        );
    } else {
        println!("{}", report.summary);
        for obj in &report.objects {
            let label = obj.name.as_deref().unwrap_or(&obj.id);
            println!(
                "  - {} ({}, {}): {} [faces={}, naked_edges={}, area={:?}, volume={:?}]",
                obj.id, label, obj.kind, obj.status, obj.faces, obj.naked_edges, obj.area, obj.volume
            );
            for issue in &obj.issues {
                println!("      issue: {issue}");
            }
        }
        for rel in &report.relations {
            println!(
                "  * {} <-> {}: {:?} (min_dist = {:.6})",
                rel.a, rel.b, rel.relation, rel.distance
            );
            if let Some(note) = &rel.note {
                println!("      note: {note}");
            }
        }
        if let Some(dfm_rep) = &dfm {
            println!(
                "DFM [FDM]: {} (bed_contact={:.2} mm², overhang_ratio={:.4}, max_overhang={:.1}°, com_stable={})",
                if dfm_rep.pass { "PASS" } else { "WARN" },
                dfm_rep.total_bed_contact_mm2,
                dfm_rep.total_overhang_ratio,
                dfm_rep.max_overhang_deg,
                dfm_rep.com_stable
            );
            for w in &dfm_rep.warnings {
                println!("  ! dfm: {w}");
            }
        }
    }
    if !report.ok {
        return Err(format!("Lint failed with {} error(s).", report.error_count));
    }
    Ok(())
}

fn cmd_inspect(args: &[String]) -> Result<(), String> {
    let opts = CliOpts::parse(args)?;
    let (session, _, _) = eval_into_session(&opts)?;
    let data = if let Some(id) = &opts.target_id {
        session
            .doc
            .inspect_object(id)
            .map_err(|e| e.to_string())?
    } else if opts.teardown || opts.json {
        let teardown = session.doc.teardown(opts.unit).map_err(|e| e.to_string())?;
        json!({
            "tolerance": session.doc.tolerance(),
            "objects": session.doc.list_objects(),
            "teardown": teardown,
        })
    } else {
        json!({
            "tolerance": session.doc.tolerance(),
            "objects": session.doc.list_objects(),
        })
    };
    println!(
        "{}",
        serde_json::to_string_pretty(&data).map_err(|e| e.to_string())?
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::McpServer;
    use base64::engine::general_purpose::STANDARD as BASE64_STD;
    use base64::Engine;

    #[test]
    fn mcp_initialize_list_and_fused_run_script_with_rollback() {
        let mut srv = McpServer::new();

        // 1. initialize
        let init = srv
            .handle_value(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": { "protocolVersion": "2024-11-05" }
            }))
            .expect("initialize response");
        assert_eq!(init["result"]["serverInfo"]["name"], "ceros");

        // 2. tools/list
        let list = srv
            .handle_value(&json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/list"
            }))
            .expect("tools/list response");
        let tools = list["result"]["tools"].as_array().unwrap();
        assert!(tools.iter().any(|t| t["name"] == "run_script"));
        assert!(tools.iter().any(|t| t["name"] == "lint_scene"));
        assert!(tools.iter().any(|t| t["name"] == "tx"));

        // 3. Fused 1-turn run_script (Python + semantic fillet + lint + quad PNG render)
        let call = srv
            .handle_value(&json!({
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "run_script",
                    "arguments": {
                        "code": "c = rs.AddCylinder([0,0,0], 20, 12)\nrs.FilletEdges(c, 'top_rim', 1.5)\nrs.ObjectName(c, 'pin')",
                        "lint": true,
                        "views": ["quad"],
                        "width": 320,
                        "height": 240
                    }
                }
            }))
            .expect("tools/call response");
        assert_eq!(call["result"]["isError"], false);
        let content = call["result"]["content"].as_array().unwrap();
        let summary_json: serde_json::Value =
            serde_json::from_str(content[0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(summary_json["ok"], true);
        assert_eq!(summary_json["active_objects"], 1);
        assert_eq!(summary_json["lint"]["ok"], true);
        // Has base64 PNG image block
        let img_block = content.iter().find(|b| b["type"] == "image").unwrap();
        assert_eq!(img_block["mimeType"], "image/png");
        let png_bytes = BASE64_STD
            .decode(img_block["data"].as_str().unwrap())
            .unwrap();
        assert_eq!(&png_bytes[0..8], b"\x89PNG\r\n\x1a\n");

        // 4. Failing turn rolls back automatically without polluting scene
        let bad = srv
            .handle_value(&json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "run_script",
                    "arguments": {
                        "code": "tmp = rs.AddSphere([50,0,0], 5)\nbad = rs.AddCircle([0,0,0], -10)"
                    }
                }
            }))
            .expect("bad call response");
        assert_eq!(bad["result"]["isError"], true);
        assert_eq!(srv.session.doc.all_objects().len(), 1);

        // 5. tx checkpoint + rollback
        srv.handle_value(&json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": { "name": "tx", "arguments": { "action": "checkpoint", "tag": "v1" } }
        }));
        srv.handle_value(&json!({
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": { "name": "clear_document", "arguments": {} }
        }));
        assert_eq!(srv.session.doc.all_objects().len(), 0);
        srv.handle_value(&json!({
            "jsonrpc": "2.0",
            "id": 7,
            "method": "tools/call",
            "params": { "name": "tx", "arguments": { "action": "rollback", "tag": "v1" } }
        }));
        assert_eq!(srv.session.doc.all_objects().len(), 1);
    }

    #[test]
    fn cli_spec_is_compact_and_complete() {
        assert!(spec::CEROS_SPEC.contains("rs.FilletEdges"));
        assert!(spec::CEROS_SPEC.contains("rs.ChamferEdges"));
        assert!(spec::CEROS_SPEC.contains("rs.Shell"));
        assert!(spec::CEROS_SPEC.contains("rs.AddSweep2"));
        assert!(spec::CEROS_SPEC.contains("rs.AddThread"));
        assert!(spec::CEROS_SPEC.contains("rs.AddHole"));
        assert!(spec::CEROS_SPEC.contains("rs.AddSlot"));
        assert!(spec::CEROS_SPEC.contains("rs.AddRib"));
        assert!(spec::CEROS_SPEC.contains("rs.PlaceOn"));
        assert!(spec::CEROS_SPEC.contains("zebra"));
        assert!(spec::CEROS_SPEC.contains("selectors"));
        assert!(spec::CEROS_SPEC.len() < 5800);
    }
}
