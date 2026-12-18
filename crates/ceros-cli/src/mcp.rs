//! JSON-RPC 2.0 `stdio` Model Context Protocol (MCP) server for `ceros mcp`.
//!
//! Supports both modern line-delimited JSON-RPC (`\n`) and LSP-framed `Content-Length` headers,
//! plus a fused 1-turn `run_script(code, reset?, lint?, views?, out?, unit?)` tool for AI agents.

use std::io::{self, BufRead, Write};

use base64::engine::general_purpose::STANDARD as BASE64_STD;
use base64::Engine;
use ceros_brep::{RenderStyle, StepUnit, ViewKind};
use ceros_lang::Session;
use serde_json::{json, Value};

use crate::export_io::{import_file, resolve_output_path, write_export, ExportRequest};

const DEFAULT_PROTOCOL_VERSION: &str = "2024-11-05";

const MCP_INSTRUCTIONS: &str = "\
NURBS & Trimmed B-Rep CAD modeling with Ceros. Speaks Rhino's rhinoscriptsyntax (`rs.*`) natively \
in BOTH Python (`rs.AddLoftSrf`, kwargs, `for i in range(n):`) and JavaScript (`rs.addLoftSrf`, `const`). \
Coordinates: right-handed Z-up `[x, y, z]`; angles are degrees; default tolerance is `0.001`.\n\
- Curves & Freeform Surfaces: `rs.AddInterpCurve`, `rs.AddCircle`, `rs.AddArc`, `rs.AddHelix`, `rs.AddLoftSrf`, \
`rs.AddRevSrf`, `rs.AddSweep1`, `rs.AddSweep2`, `rs.AddPipe(rail, params, radii, cap=1)`, `rs.ExtrudeCurveStraight`, \
`rs.AddPlanarSrf`, `rs.ProjectCurveToSurface`, `rs.SectionBrep`.\n\
- Solids & Booleans: `rs.AddCylinder`, `rs.AddBox`, `rs.AddSphere`, `rs.AddCone`, `rs.AddTorus`, `rs.AddThread`, \
`rs.CapPlanarHoles`, `rs.BooleanUnion`, `rs.BooleanDifference`, `rs.BooleanIntersection`, `rs.TrimBrep`, `rs.SplitBrep`.\n\
- Semantic Fillets, Chamfers & Shelling: `rs.FilletEdges` & `rs.ChamferEdges(solid, \"top\" | \"bottom\" | \"vertical\" | \
\"horizontal\" | \"top_rim\" | \"bottom_rim\" | \"convex\" | \"concave\" | None | index | [[x,y,z]], radius_or_dist)`, \
`rs.Shell(solid, \"top\" | [\"top\", \"front\"] | None, thickness)`, `rs.OffsetSurface(srf, dist, create_solid=True)`.\n\
- Import / Export & Assembly: `import_cad` reads `.step`/`.3dm`/`.stl`/`.obj`; `export_cad` writes `.step`/`.3dm`/`.3mf`/`.glb`/`.stl`/`.obj`/`.svg`/`.png`; \
`rs.PlaceOn(moving, target, \"top\")`, `rs.ObjectDistance(a, b)`, `rs.ObjectName`, `rs.ObjectColor`, `rs.ObjectMaterial`.\n\
- Fast 1-Turn Agent Loop: Pass `views: [\"quad\"]`, `lint: true`, and `out: \"part.step\"` directly to `run_script` \
to execute, audit manifold/contact status, visually inspect 4 studio views, and export CAD in a single turn. \
Failed scripts automatically roll back `(document, variables)` to the pre-turn state.";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Framing {
    Line,
    ContentLength,
}

/// Run the stdio MCP server loop until EOF.
pub fn serve_stdio() -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = stdin.lock();
    let mut writer = stdout.lock();
    let mut server = McpServer::new();

    while let Some((msg, framing)) = read_framed_message(&mut reader)? {
        if let Some(reply) = server.handle_value(&msg) {
            if let Err(e) = write_framed_message(&mut writer, &reply, framing) {
                if e.kind() == io::ErrorKind::BrokenPipe {
                    return Ok(());
                }
                return Err(e);
            }
        }
    }
    Ok(())
}

fn read_framed_message<R: BufRead>(reader: &mut R) -> io::Result<Option<(Value, Framing)>> {
    loop {
        let mut line = String::new();
        let n = reader.read_line(&mut line)?;
        if n == 0 {
            return Ok(None);
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.starts_with('{') || trimmed.starts_with('[') {
            let val: Value = serde_json::from_str(trimmed)
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
            return Ok(Some((val, Framing::Line)));
        }

        // Content-Length header framing
        let mut content_length: Option<usize> = parse_content_length(trimmed);
        loop {
            let mut hdr = String::new();
            let hn = reader.read_line(&mut hdr)?;
            if hn == 0 {
                return Ok(None);
            }
            let ht = hdr.trim();
            if ht.is_empty() {
                break;
            }
            if let Some(cl) = parse_content_length(ht) {
                content_length = Some(cl);
            }
        }

        let len = content_length.ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidData, "Missing Content-Length header")
        })?;
        let mut buf = vec![0u8; len];
        reader.read_exact(&mut buf)?;
        let val: Value = serde_json::from_slice(&buf)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        return Ok(Some((val, Framing::ContentLength)));
    }
}

fn parse_content_length(header_line: &str) -> Option<usize> {
    let (k, v) = header_line.split_once(':')?;
    if k.trim().eq_ignore_ascii_case("content-length") {
        v.trim().parse::<usize>().ok()
    } else {
        None
    }
}

fn write_framed_message<W: Write>(
    writer: &mut W,
    msg: &Value,
    framing: Framing,
) -> io::Result<()> {
    let payload = serde_json::to_string(msg)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    match framing {
        Framing::Line => {
            writer.write_all(payload.as_bytes())?;
            writer.write_all(b"\n")?;
        }
        Framing::ContentLength => {
            write!(writer, "Content-Length: {}\r\n\r\n", payload.len())?;
            writer.write_all(payload.as_bytes())?;
        }
    }
    writer.flush()
}

/// Stateful in-memory MCP server handler (also directly unit-testable without stdio).
pub struct McpServer {
    pub session: Session,
}

impl Default for McpServer {
    fn default() -> Self {
        Self::new()
    }
}

impl McpServer {
    pub fn new() -> Self {
        Self {
            session: Session::new(),
        }
    }

    pub fn handle_value(&mut self, msg: &Value) -> Option<Value> {
        if let Some(batch) = msg.as_array() {
            let replies: Vec<Value> = batch
                .iter()
                .filter_map(|item| self.handle_single(item))
                .collect();
            return if replies.is_empty() {
                None
            } else {
                Some(Value::Array(replies))
            };
        }
        self.handle_single(msg)
    }

    fn handle_single(&mut self, req: &Value) -> Option<Value> {
        let id = req.get("id").cloned();
        let method = req.get("method").and_then(Value::as_str).unwrap_or("");
        let params = req.get("params").cloned().unwrap_or_else(|| json!({}));

        // Notifications carry no `id` and expect no response.
        id.as_ref()?;
        let id = id.unwrap();

        match method {
            "initialize" => {
                let client_proto = params
                    .get("protocolVersion")
                    .and_then(Value::as_str)
                    .unwrap_or(DEFAULT_PROTOCOL_VERSION);
                Some(ok_rpc(
                    id,
                    json!({
                        "protocolVersion": client_proto,
                        "capabilities": {
                            "tools": { "listChanged": false }
                        },
                        "serverInfo": {
                            "name": "ceros",
                            "version": env!("CARGO_PKG_VERSION")
                        },
                        "instructions": MCP_INSTRUCTIONS
                    }),
                ))
            }
            "ping" => Some(ok_rpc(id, json!({}))),
            "tools/list" => Some(ok_rpc(id, json!({ "tools": tool_definitions() }))),
            "tools/call" => {
                let name = params.get("name").and_then(Value::as_str).unwrap_or("");
                let args = params
                    .get("arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                Some(ok_rpc(id, self.call_tool(name, &args)))
            }
            _ => Some(err_rpc(
                id,
                -32601,
                format!("Method not found: {method}"),
            )),
        }
    }

    fn call_tool(&mut self, name: &str, args: &Value) -> Value {
        match name {
            "run_script" => self.tool_run_script(args),
            "list_objects" => tool_json(&json!(self.session.doc.list_objects()), false),
            "inspect_object" => {
                let Some(obj_id) = args.get("id").and_then(Value::as_str) else {
                    return tool_error("Missing required string argument `id`.");
                };
                match self.session.doc.inspect_object(obj_id) {
                    Ok(info) => tool_json(&info, false),
                    Err(e) => tool_error(e.to_string()),
                }
            }
            "measure_distance" => {
                let (Some(a), Some(b)) = (
                    args.get("a").and_then(Value::as_str),
                    args.get("b").and_then(Value::as_str),
                ) else {
                    return tool_error("Missing required string arguments `a` and `b`.");
                };
                match self.session.doc.measure_distance(a, b) {
                    Ok(res) => tool_json(&res, false),
                    Err(e) => tool_error(e.to_string()),
                }
            }
            "lint_scene" | "ceros_lint" => {
                let mut payload = json!(self.session.doc.lint());
                if let Some(dfm_mode) = args.get("dfm").and_then(Value::as_str) {
                    if dfm_mode.trim().eq_ignore_ascii_case("fdm") {
                        let ov = args
                            .get("overhang_deg")
                            .and_then(Value::as_f64)
                            .unwrap_or(45.0);
                        payload["dfm"] = json!(self.session.doc.check_printability(ov));
                    } else {
                        return tool_error(format!(
                            "Unsupported dfm mode \"{dfm_mode}\". Expected \"fdm\"."
                        ));
                    }
                }
                tool_json(&payload, false)
            }
            "render_views" => self.tool_render_views(args),
            "draw_blueprint" => self.tool_draw_blueprint(args),
            "export_cad" => self.tool_export_cad(args),
            "import_cad" => self.tool_import_cad(args),
            "tx" => self.tool_tx(args),
            "delete_objects" => {
                let Some(ids) = parse_string_array(args.get("ids")) else {
                    return tool_error("Missing required string array `ids`.");
                };
                let mut deleted = 0usize;
                for id in &ids {
                    if self.session.doc.unregister(id) {
                        deleted += 1;
                    }
                }
                tool_json(&json!({ "deleted": deleted }), false)
            }
            "clear_document" => {
                self.session.doc.clear();
                tool_json(&json!({ "cleared": true }), false)
            }
            _ => tool_error(format!("Unknown tool: \"{name}\"")),
        }
    }

    fn tool_run_script(&mut self, args: &Value) -> Value {
        let Some(code) = args.get("code").and_then(Value::as_str) else {
            return tool_error("Missing required string argument `code`.");
        };
        let reset = args.get("reset").and_then(Value::as_bool).unwrap_or(false);
        let run_lint = args.get("lint").and_then(Value::as_bool).unwrap_or(false);
        let views = parse_string_array(args.get("views")).unwrap_or_default();
        let default_style = args
            .get("style")
            .and_then(Value::as_str)
            .and_then(RenderStyle::parse)
            .unwrap_or(RenderStyle::Studio);
        let size_explicit = args.get("width").is_some() || args.get("height").is_some();
        let width = clamp_dim(args.get("width"), 960, 64, 4096);
        let height = clamp_dim(args.get("height"), 720, 64, 4096);
        let unit = match parse_step_unit(args.get("unit")) {
            Ok(u) => u,
            Err(msg) => return tool_error(msg),
        };

        let run = self.session.run_script(code, reset);
        let mut payload = json!(run);

        if run.ok {
            if let Some(map) = payload.as_object_mut() {
                map.insert(
                    "active_objects".to_string(),
                    json!(self.session.doc.all_objects().len()),
                );
                let dfm_mode = args.get("dfm").and_then(Value::as_str);
                if run_lint || dfm_mode.is_some() {
                    map.insert("lint".to_string(), json!(self.session.doc.lint()));
                }
                if dfm_mode.is_some_and(|m| m.trim().eq_ignore_ascii_case("fdm")) {
                    map.insert(
                        "dfm".to_string(),
                        json!(self.session.doc.check_printability(45.0)),
                    );
                }
                if let Some(out_raw) = args.get("out").and_then(Value::as_str) {
                    let path = resolve_output_path(out_raw);
                    let (ew, eh) = if size_explicit {
                        (width, height)
                    } else {
                        default_style.default_dimensions(ViewKind::Quad)
                    };
                    let req = ExportRequest {
                        path: &path,
                        format_override: None,
                        unit,
                        view: ViewKind::Quad,
                        style: default_style,
                        width: ew,
                        height: eh,
                        title: None,
                        ids: None,
                    };
                    match write_export(&self.session.doc, &req) {
                        Ok(summary) => {
                            map.insert("exported".to_string(), json!(summary));
                        }
                        Err(e) => {
                            return tool_error(format!("Script succeeded, but export failed: {e}"));
                        }
                    }
                }
            }
        }

        let mut content = vec![json!({
            "type": "text",
            "text": serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string())
        })];

        if run.ok && !views.is_empty() {
            for v_name in &views {
                match parse_view_and_style(v_name, default_style) {
                    Some((vk, st)) => {
                        let (rw, rh) = if size_explicit {
                            (width, height)
                        } else if st == RenderStyle::Diag {
                            (1920, 1440)
                        } else {
                            (width, height)
                        };
                        match self.session.doc.render_png_styled(vk, st, rw, rh, None) {
                            Ok(png) => {
                                content.push(json!({
                                    "type": "text",
                                    "text": format!("view: {} [{}]", vk.label(), st.label())
                                }));
                                content.push(json!({
                                    "type": "image",
                                    "data": BASE64_STD.encode(&png),
                                    "mimeType": "image/png"
                                }));
                            }
                            Err(e) => content.push(json!({
                                "type": "text",
                                "text": format!("render error ({v_name}): {e}")
                            })),
                        }
                    }
                    None => content.push(json!({
                        "type": "text",
                        "text": format!("unknown view/style \"{v_name}\" (expected diag, quad, perspective, top, front, right, iso, zebra, topo, ruler, xray, section, selectors, or style:view)")
                    })),
                }
            }
        }

        json!({
            "content": content,
            "isError": !run.ok
        })
    }

    fn tool_render_views(&self, args: &Value) -> Value {
        let default_style = match args.get("style").and_then(Value::as_str) {
            Some(s) => match RenderStyle::parse(s) {
                Some(st) => st,
                None => {
                    return tool_error(format!(
                        "Unknown style \"{s}\". Supported styles: studio, diag, topo, zebra, ruler, xray, section, selectors."
                    ))
                }
            },
            None => RenderStyle::Studio,
        };
        let views = parse_string_array(args.get("views")).unwrap_or_else(|| {
            if default_style == RenderStyle::Diag {
                vec!["diag".to_string()]
            } else {
                vec!["quad".to_string()]
            }
        });
        let ids = parse_string_array(args.get("ids"));
        let size_explicit = args.get("width").is_some() || args.get("height").is_some();
        let width = clamp_dim(args.get("width"), 960, 64, 4096);
        let height = clamp_dim(args.get("height"), 720, 64, 4096);

        let mut content = Vec::new();
        for v_name in &views {
            let Some((vk, st)) = parse_view_and_style(v_name, default_style) else {
                return tool_error(format!(
                    "Unknown view/style \"{v_name}\". Supported: diag, quad, perspective, top, front, right, iso, zebra, topo, ruler, xray, section, selectors, or style:view."
                ));
            };
            let (rw, rh) = if size_explicit {
                (width, height)
            } else if st == RenderStyle::Diag {
                (1920, 1440)
            } else {
                (width, height)
            };
            match self
                .session
                .doc
                .render_png_styled(vk, st, rw, rh, ids.as_deref())
            {
                Ok(png) => {
                    content.push(json!({
                        "type": "text",
                        "text": format!("{} [{}]", vk.label(), st.label())
                    }));
                    content.push(json!({
                        "type": "image",
                        "data": BASE64_STD.encode(&png),
                        "mimeType": "image/png"
                    }));
                }
                Err(e) => return tool_error(e.to_string()),
            }
        }
        json!({ "content": content })
    }

    fn tool_draw_blueprint(&self, args: &Value) -> Value {
        let ids = parse_string_array(args.get("ids"));
        let title = args.get("title").and_then(Value::as_str);
        if let Some(raw_path) = args.get("path").and_then(Value::as_str) {
            let path = resolve_output_path(raw_path);
            let req = ExportRequest {
                path: &path,
                format_override: Some("svg"),
                unit: StepUnit::Mm,
                view: ViewKind::Quad,
                style: RenderStyle::Studio,
                width: 1200,
                height: 900,
                title,
                ids: ids.as_deref(),
            };
            match write_export(&self.session.doc, &req) {
                Ok(summary) => tool_json(&json!(summary), false),
                Err(e) => tool_error(e.to_string()),
            }
        } else {
            let mut opts = ceros_brep::BlueprintOptions::default();
            if let Some(t) = title {
                opts.title = t.to_string();
            }
            match self.session.doc.draw_svg(Some(&opts), ids.as_deref()) {
                Ok(svg) => json!({
                    "content": [{ "type": "text", "text": svg }]
                }),
                Err(e) => tool_error(e.to_string()),
            }
        }
    }

    fn tool_export_cad(&self, args: &Value) -> Value {
        let Some(raw_path) = args.get("path").and_then(Value::as_str) else {
            return tool_error("Missing required string argument `path`.");
        };
        let format_override = args.get("format").and_then(Value::as_str);
        let ids = parse_string_array(args.get("ids"));
        let unit = match parse_step_unit(args.get("unit")) {
            Ok(u) => u,
            Err(msg) => return tool_error(msg),
        };
        let path = resolve_output_path(raw_path);
        let export_style = args
            .get("style")
            .and_then(Value::as_str)
            .and_then(RenderStyle::parse)
            .unwrap_or(RenderStyle::Studio);
        let (ew, eh) = export_style.default_dimensions(ViewKind::Quad);
        let req = ExportRequest {
            path: &path,
            format_override,
            unit,
            view: ViewKind::Quad,
            style: export_style,
            width: ew,
            height: eh,
            title: args.get("title").and_then(Value::as_str),
            ids: ids.as_deref(),
        };
        match write_export(&self.session.doc, &req) {
            Ok(summary) => tool_json(&json!(summary), false),
            Err(e) => tool_error(e.to_string()),
        }
    }

    fn tool_import_cad(&mut self, args: &Value) -> Value {
        let Some(raw_path) = args.get("path").and_then(Value::as_str) else {
            return tool_error("Missing required string argument `path`.");
        };
        let format_override = args.get("format").and_then(Value::as_str);
        if args.get("reset").and_then(Value::as_bool).unwrap_or(false) {
            self.session.reset();
        }
        let path = resolve_output_path(raw_path);
        match import_file(&mut self.session.doc, &path, format_override) {
            Ok(summary) => tool_json(
                &json!({
                    "path": summary.path,
                    "format": summary.format,
                    "imported": summary.imported,
                    "active_objects": self.session.doc.all_objects().len(),
                    "warnings": summary.warnings,
                }),
                false,
            ),
            Err(e) => tool_error(e.to_string()),
        }
    }

    fn tool_tx(&mut self, args: &Value) -> Value {
        let Some(action) = args.get("action").and_then(Value::as_str) else {
            return tool_error(
                "Missing required string argument `action` (checkpoint, rollback, undo, reset, list).",
            );
        };
        match action {
            "checkpoint" => {
                let Some(tag) = args.get("tag").and_then(Value::as_str) else {
                    return tool_error("`checkpoint` requires string argument `tag`.");
                };
                self.session.checkpoint(tag);
                tool_json(
                    &json!({
                        "action": "checkpoint",
                        "tag": tag,
                        "checkpoints": self.session.checkpoints()
                    }),
                    false,
                )
            }
            "rollback" => {
                let Some(tag) = args.get("tag").and_then(Value::as_str) else {
                    return tool_error("`rollback` requires string argument `tag`.");
                };
                match self.session.rollback(tag) {
                    Ok(()) => tool_json(
                        &json!({
                            "action": "rollback",
                            "tag": tag,
                            "active_objects": self.session.doc.all_objects().len()
                        }),
                        false,
                    ),
                    Err(e) => tool_error(e.to_string()),
                }
            }
            "undo" => {
                let undone = self.session.undo();
                tool_json(
                    &json!({
                        "action": "undo",
                        "undone": undone,
                        "undo_depth": self.session.undo_depth(),
                        "active_objects": self.session.doc.all_objects().len()
                    }),
                    false,
                )
            }
            "reset" => {
                self.session.reset();
                tool_json(&json!({ "action": "reset", "cleared": true }), false)
            }
            "list" => tool_json(
                &json!({
                    "checkpoints": self.session.checkpoints(),
                    "undo_depth": self.session.undo_depth(),
                    "active_objects": self.session.doc.all_objects().len()
                }),
                false,
            ),
            other => tool_error(format!(
                "Unknown tx action \"{other}\". Expected checkpoint, rollback, undo, reset, or list."
            )),
        }
    }
}

fn ok_rpc(id: Value, result: Value) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result
    })
}

fn err_rpc(id: Value, code: i32, message: String) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message
        }
    })
}

fn tool_json(data: &Value, is_error: bool) -> Value {
    json!({
        "content": [{
            "type": "text",
            "text": serde_json::to_string_pretty(data).unwrap_or_else(|_| data.to_string())
        }],
        "isError": is_error
    })
}

fn tool_error(msg: impl Into<String>) -> Value {
    json!({
        "content": [{
            "type": "text",
            "text": msg.into()
        }],
        "isError": true
    })
}

fn parse_string_array(v: Option<&Value>) -> Option<Vec<String>> {
    let arr = v?.as_array()?;
    Some(
        arr.iter()
            .filter_map(|x| x.as_str().map(ToString::to_string))
            .collect(),
    )
}

fn clamp_dim(v: Option<&Value>, default: u32, min: u32, max: u32) -> u32 {
    v.and_then(Value::as_u64)
        .map(|n| (n as u32).clamp(min, max))
        .unwrap_or(default)
}

fn parse_view_and_style(token: &str, default_style: RenderStyle) -> Option<(ViewKind, RenderStyle)> {
    let trimmed = token.trim();
    if let Some((lhs, rhs)) = trimmed.split_once(':') {
        if let (Some(st), Some(vk)) = (RenderStyle::parse(lhs), ViewKind::parse(rhs)) {
            return Some((vk, st));
        }
        if let (Some(vk), Some(st)) = (ViewKind::parse(lhs), RenderStyle::parse(rhs)) {
            return Some((vk, st));
        }
        return None;
    }
    if let Some(vk) = ViewKind::parse(trimmed) {
        return Some((vk, default_style));
    }
    if let Some(st) = RenderStyle::parse(trimmed) {
        let vk = match st {
            RenderStyle::Ruler | RenderStyle::Section => ViewKind::Quad,
            _ => ViewKind::Perspective,
        };
        return Some((vk, st));
    }
    None
}

fn parse_step_unit(v: Option<&Value>) -> Result<StepUnit, String> {
    let Some(s) = v.and_then(Value::as_str) else {
        return Ok(StepUnit::Mm);
    };
    s.parse::<StepUnit>().map_err(|e| e.to_string())
}

fn tool_definitions() -> Value {
    json!([
        {
            "name": "run_script",
            "title": "Run Rhino Python / JS modeling script",
            "description": "Execute Rhino Python or JavaScript with `rs.*` (rhinoscriptsyntax) in a transactional persistent session. Failed scripts automatically roll back `(document, variables)`. Pass `views: [\"quad\"]`, `lint: true`, and `out: \"part.step\"` to build, lint, render, and export in one turn.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "code": { "type": "string", "description": "Python or JS script body using `rs.*`." },
                    "reset": { "type": "boolean", "description": "Clear document & script variables before running." },
                    "lint": { "type": "boolean", "description": "Include manifold & pairwise assembly contact-graph lint report." },
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\", also implies `lint: true`)." },
                    "views": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Views or AI diagnostic sheets to render inline: \"diag\" (1920x1440 2x2 4-in-1 AI diagnostic sheet), \"quad\", \"perspective\", \"top\", \"front\", \"right\", \"iso\", \"zebra\", \"topo\", \"ruler\", \"xray\", \"section\", \"selectors\", or \"style:view\" (e.g. \"zebra:iso\", \"selectors:perspective\")."
                    },
                    "style": {
                        "type": "string",
                        "enum": ["studio", "diag", "topo", "zebra", "ruler", "xray", "section", "selectors"],
                        "description": "Render style for views/PNG export (default \"studio\"; use \"diag\" for 2x2 AI diagnostic master sheet)."
                    },
                    "width": { "type": "integer", "minimum": 64, "maximum": 4096, "description": "Render width in px (default 1920 for diag, 960 otherwise)." },
                    "height": { "type": "integer", "minimum": 64, "maximum": 4096, "description": "Render height in px (default 1440 for diag, 720 otherwise)." },
                    "out": { "type": "string", "description": "Optional output file path (.step, .3dm, .3mf, .glb, .stl, .obj, .svg, .png, .brep.json)." },
                    "unit": { "type": "string", "enum": ["mm", "cm", "m", "inch"], "description": "Length unit for STEP/3DM/3MF/GLB export (default mm)." }
                },
                "required": ["code"]
            }
        },
        {
            "name": "list_objects",
            "title": "List CAD objects",
            "description": "Concise summary of every object in the document: id, type, name, color, material, bounding box, degree/face count, closed status.",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "inspect_object",
            "title": "Inspect NURBS / B-Rep object",
            "description": "Full NURBS definition (control points, weights, Rhino knots, domain, faces) plus exact Gauss-integrated area, volume, centroid, and closedness.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "id": { "type": "string", "description": "Object ID (e.g. \"obj-1\") or assigned object name." }
                },
                "required": ["id"]
            }
        },
        {
            "name": "measure_distance",
            "title": "Measure clearance / distance",
            "description": "Exact minimum distance and closest 3D points between two objects (`0` when touching or intersecting).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "a": { "type": "string", "description": "First object ID or name." },
                    "b": { "type": "string", "description": "Second object ID or name." }
                },
                "required": ["a", "b"]
            }
        },
        {
            "name": "lint_scene",
            "title": "Lint manifold, assembly contact graph & 3D-print DFM",
            "description": "Deterministic craftsmanship & printability audit: checks CLOSED_SOLID vs OPEN_SHELL / DEGENERATE per object, classifies pairwise assembly relations into CONTACT, INTERSECTING, NEAR_GAP, or DISJOINT, and optionally runs FDM 3D-print DFM (`dfm: \"fdm\"`).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\")." },
                    "overhang_deg": { "type": "number", "description": "Max self-supporting overhang angle in degrees (default 45)." }
                }
            }
        },
        {
            "name": "ceros_lint",
            "title": "Lint manifold, assembly contact graph & 3D-print DFM",
            "description": "Alias for `lint_scene` supporting optional `dfm: \"fdm\"` 3D-printability audit.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "dfm": { "type": "string", "enum": ["fdm"], "description": "Optional manufacturing DFM audit mode (\"fdm\")." },
                    "overhang_deg": { "type": "number", "description": "Max self-supporting overhang angle in degrees (default 45)." }
                }
            }
        },
        {
            "name": "render_views",
            "title": "Render zero-GPU Studio & AI Diagnostic PNG views",
            "description": "Render 2x supersampled PNG views in human `studio` mode or AI diagnostic modes: `diag` (1920x1440 2x2 4-in-1 sheet: Ortho Rulers + Topo/UV/Normals + NURBS Zebra + X-Ray Lint/Zoom), `zebra` (Rhino _Zebra curvature stripes), `topo` (UV mesh + naked/tangent/sharp edges + red backfaces), `ruler` (mm rulers + part IDs), `xray` (internal dashed edges + lint markers & 4x defect zoom), `section` (45°/135° cross-section hatching), or `selectors` ([F0..Fn] & [E0..En] B-Rep index tags).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "views": {
                        "type": "array",
                        "items": { "type": "string" },
                        "description": "Views or diagnostic modes (e.g. [\"diag\"], [\"quad\"], [\"zebra\"], [\"selectors:iso\"])."
                    },
                    "style": {
                        "type": "string",
                        "enum": ["studio", "diag", "topo", "zebra", "ruler", "xray", "section", "selectors"],
                        "description": "Default style applied to camera views (default \"studio\")."
                    },
                    "ids": { "type": "array", "items": { "type": "string" }, "description": "Optional subset of object IDs/names." },
                    "width": { "type": "integer", "minimum": 64, "maximum": 4096 },
                    "height": { "type": "integer", "minimum": 64, "maximum": 4096 }
                }
            }
        },
        {
            "name": "draw_blueprint",
            "title": "Generate 4-view SVG technical blueprint",
            "description": "Generate a dimensioned 4-view (`TOP`, `ISO`, `FRONT`, `RIGHT`) vector SVG engineering drawing with hidden-line removal (solid visible lines + dashed occluded lines).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Optional .svg file path to save on disk; omit to return SVG markup inline." },
                    "title": { "type": "string", "description": "Optional title block label." },
                    "ids": { "type": "array", "items": { "type": "string" } }
                }
            }
        },
        {
            "name": "export_cad",
            "title": "Export STEP / 3DM / 3MF / GLB / STL / OBJ / SVG / PNG",
            "description": "Export the current CAD document (or selected objects) to AP214 `.step`, Rhino `.3dm`, multi-color `.3mf`, PBR `.glb`, binary `.stl`, Wavefront `.obj`, blueprint `.svg`, Studio `.png`, or openNURBS `.brep.json`.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Output file path, e.g. \"part.step\", \"part.3dm\", \"part.3mf\", or \"part.glb\"." },
                    "format": { "type": "string", "enum": ["step", "3dm", "3mf", "glb", "stl", "obj", "svg", "png", "onbrep"] },
                    "unit": { "type": "string", "enum": ["mm", "cm", "m", "inch"], "description": "Default mm." },
                    "title": { "type": "string" },
                    "ids": { "type": "array", "items": { "type": "string" } }
                },
                "required": ["path"]
            }
        },
        {
            "name": "import_cad",
            "title": "Import STEP / 3DM / STL / OBJ into scene",
            "description": "Import an existing ISO 10303-21 `.step`/`.stp`, Rhino `.3dm`, `.stl`, or `.obj` file into the active CAD session so subsequent `run_script`, `inspect_object`, `lint_scene`, `render_views`, or `export_cad` calls can modify, inspect, or convert it.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Input file path (.step, .stp, .3dm, .stl, .obj)." },
                    "format": { "type": "string", "enum": ["step", "3dm", "stl", "obj"] },
                    "reset": { "type": "boolean", "description": "Clear document before importing (default false)." }
                },
                "required": ["path"]
            }
        },
        {
            "name": "tx",
            "title": "Manage modeling transactions",
            "description": "Save named `checkpoint`s, `rollback` to a checkpoint, `undo` the last turn, `reset` the session, or `list` checkpoints.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": { "type": "string", "enum": ["checkpoint", "rollback", "undo", "reset", "list"] },
                    "tag": { "type": "string", "description": "Checkpoint tag name (for `checkpoint` and `rollback`)." }
                },
                "required": ["action"]
            }
        },
        {
            "name": "delete_objects",
            "title": "Delete objects",
            "description": "Remove objects by ID or name.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "ids": { "type": "array", "items": { "type": "string" } }
                },
                "required": ["ids"]
            }
        },
        {
            "name": "clear_document",
            "title": "Clear document",
            "description": "Remove all objects from the CAD document.",
            "inputSchema": { "type": "object", "properties": {} }
        }
    ])
}
