use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::sync::Arc;

use ceros_core::{NurbsError, NurbsResult};
use serde::Serialize;

use crate::lexer::Span;
use crate::parser::{
    collect_global_decls, ArrayPatternElem, AssignTarget, AugOp, BinOp, BindPattern, CallArg,
    CmpOp, CompClause, Expr, ExprKind, FnParam, ImportStmt, ListElem, LogicalOp, MapEntry, MapKey,
    Parser, Stmt, StmtKind, TemplateNode, UnaryOp, UpdateOp,
};
use crate::value::{ClosureKind, ClosureStyle, ClosureVal, ScriptEnv, UserFn, Value};

const MAX_EVAL_STEPS: usize = 5_000_000;
const MAX_CALL_DEPTH: usize = 128;

/// Host interface through which the interpreter dispatches `rhinoscriptsyntax` (`rs.*`) calls.
pub trait RsHost {
    fn call(&mut self, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> NurbsResult<Value>;
}

/// Convenience no-op host for evaluating pure math/logic scripts without a CAD document.
#[derive(Debug, Clone, Copy, Default)]
pub struct NullHost;

impl RsHost for NullHost {
    fn call(&mut self, name: &str, _args: &[Value], _kwargs: &[(String, Value)]) -> NurbsResult<Value> {
        Err(NurbsError::with_hint(
            "NO_RS_HOST",
            format!("Cannot call `rs.{name}` without an active geometry host"),
            "Provide an `RsHost` session to execute geometry operations.",
        ))
    }
}

/// Output produced by [`eval_script`]: the final expression or top-level `return` value, plus captured logs.
#[derive(Debug, Clone, PartialEq)]
pub struct EvalOutcome {
    pub value: Value,
    pub logs: Vec<String>,
}

/// Structured script error carrying machine-readable `code`, explanation `message`,
/// optional recovery `hint`, and exact 1-based `line` and `col`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ScriptError {
    pub code: &'static str,
    pub message: String,
    pub hint: Option<String>,
    pub line: usize,
    pub col: usize,
}

impl ScriptError {
    pub fn new(code: &'static str, message: impl Into<String>, line: usize, col: usize) -> Self {
        Self {
            code,
            message: message.into(),
            hint: None,
            line,
            col,
        }
    }

    pub fn with_hint(
        code: &'static str,
        message: impl Into<String>,
        hint: impl Into<String>,
        line: usize,
        col: usize,
    ) -> Self {
        Self {
            code,
            message: message.into(),
            hint: Some(hint.into()),
            line,
            col,
        }
    }

    pub fn from_nurbs(err: NurbsError, line: usize, col: usize) -> Self {
        Self {
            code: err.code,
            message: err.message,
            hint: err.hint,
            line,
            col,
        }
    }

    pub fn to_nurbs_error(&self) -> NurbsError {
        let msg = format!("Line {}, Col {}: {}", self.line, self.col, self.message);
        match &self.hint {
            Some(h) => NurbsError::with_hint(self.code, msg, h.clone()),
            None => NurbsError::new(self.code, msg),
        }
    }
}

impl fmt::Display for ScriptError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(hint) = &self.hint {
            write!(
                f,
                "[{}] (line {}, col {}) {} Hint: {}",
                self.code, self.line, self.col, self.message, hint
            )
        } else {
            write!(
                f,
                "[{}] (line {}, col {}) {}",
                self.code, self.line, self.col, self.message
            )
        }
    }
}

impl std::error::Error for ScriptError {}

pub type ScriptResult<T> = Result<T, ScriptError>;

/// Parse and evaluate a bilingual Rhino Python or JavaScript/TypeScript script against `env` and `host`.
pub fn eval_script<H: RsHost + ?Sized>(
    source: &str,
    env: &mut ScriptEnv,
    host: &mut H,
) -> ScriptResult<EvalOutcome> {
    let stmts = Parser::parse_script(source)?;
    let mut evaluator = Evaluator {
        env,
        host,
        logs: Vec::new(),
        frames: Vec::new(),
        steps: 0,
    };
    let value = evaluator.eval_program(&stmts)?;
    Ok(EvalOutcome {
        value,
        logs: evaluator.logs,
    })
}

#[derive(Debug, Clone)]
enum Flow {
    None,
    Break(Span),
    Continue(Span),
    Return(Value),
}

#[derive(Debug, Clone)]
enum PathSeg {
    Index(i64, Span),
    Key(String),
}

#[derive(Debug, Clone)]
struct ResolvedPath {
    root: String,
    segs: Vec<PathSeg>,
}

#[derive(Debug, Clone)]
struct ScopeFrame {
    id: u64,
    vars: BTreeMap<String, Value>,
    style: ClosureStyle,
    globals_decl: BTreeSet<String>,
    parent_scopes: Vec<u64>,
    captured_fallback: BTreeMap<String, Value>,
    rebound_locals: BTreeSet<String>,
}

struct Evaluator<'a, H: RsHost + ?Sized> {
    env: &'a mut ScriptEnv,
    host: &'a mut H,
    logs: Vec<String>,
    frames: Vec<ScopeFrame>,
    steps: usize,
}

impl<'a, H: RsHost + ?Sized> Evaluator<'a, H> {
    #[inline]
    fn tick(&mut self, span: Span) -> ScriptResult<()> {
        self.steps += 1;
        if self.steps > MAX_EVAL_STEPS {
            return Err(ScriptError::with_hint(
                "STEP_LIMIT_EXCEEDED",
                "Script exceeded maximum execution step limit (possible infinite loop)",
                "Check `while` or `for` loop termination conditions.",
                span.line,
                span.col,
            ));
        }
        Ok(())
    }

    fn eval_program(&mut self, stmts: &[Stmt]) -> ScriptResult<Value> {
        let mut last_val = Value::Null;
        for stmt in stmts {
            self.tick(stmt.span)?;
            match &stmt.kind {
                StmtKind::Expr(expr) => {
                    last_val = self.eval_expr(expr)?;
                }
                _ => {
                    last_val = Value::Null;
                    match self.exec_stmt(stmt)? {
                        Flow::None => {}
                        Flow::Return(v) => return Ok(v),
                        Flow::Break(sp) => {
                            return Err(ScriptError::new(
                                "SYNTAX_ERROR",
                                "`break` outside of loop",
                                sp.line,
                                sp.col,
                            ));
                        }
                        Flow::Continue(sp) => {
                            return Err(ScriptError::new(
                                "SYNTAX_ERROR",
                                "`continue` outside of loop",
                                sp.line,
                                sp.col,
                            ));
                        }
                    }
                }
            }
        }
        Ok(last_val)
    }

    fn exec_block(&mut self, stmts: &[Stmt]) -> ScriptResult<Flow> {
        for stmt in stmts {
            let flow = self.exec_stmt(stmt)?;
            if !matches!(flow, Flow::None) {
                return Ok(flow);
            }
        }
        Ok(Flow::None)
    }

    fn exec_stmt(&mut self, stmt: &Stmt) -> ScriptResult<Flow> {
        self.tick(stmt.span)?;
        match &stmt.kind {
            StmtKind::Expr(expr) => {
                let _ = self.eval_expr(expr)?;
                Ok(Flow::None)
            }
            StmtKind::Pass | StmtKind::Global(_) => Ok(Flow::None),
            StmtKind::Break => Ok(Flow::Break(stmt.span)),
            StmtKind::Continue => Ok(Flow::Continue(stmt.span)),
            StmtKind::Return(opt_expr) => {
                let v = match opt_expr {
                    Some(e) => self.eval_expr(e)?,
                    None => Value::Null,
                };
                Ok(Flow::Return(v))
            }
            StmtKind::Block(stmts) => self.exec_block(stmts),
            StmtKind::Import(imp) => {
                self.exec_import(imp);
                Ok(Flow::None)
            }
            StmtKind::VarDecl { decls } => {
                for (pat, init) in decls {
                    let val = match init {
                        Some(e) => self.eval_expr(e)?,
                        None => Value::Null,
                    };
                    self.bind_pattern(pat, val, true, stmt.span)?;
                }
                Ok(Flow::None)
            }
            StmtKind::Assign { targets, value } => {
                let val = self.eval_expr(value)?;
                for target in targets.iter().rev() {
                    self.assign_target(target, val.clone(), stmt.span)?;
                }
                Ok(Flow::None)
            }
            StmtKind::AugAssign { target, op, value } => {
                let rhs = self.eval_expr(value)?;
                let cur = self.read_assign_target(target, stmt.span)?;
                let next = self.eval_aug_op(*op, cur, rhs, stmt.span)?;
                self.assign_target(target, next, stmt.span)?;
                Ok(Flow::None)
            }
            StmtKind::If {
                cond,
                then_body,
                else_body,
            } => {
                if self.eval_expr(cond)?.is_truthy() {
                    self.exec_block(then_body)
                } else {
                    self.exec_block(else_body)
                }
            }
            StmtKind::While { cond, body } => {
                while self.eval_expr(cond)?.is_truthy() {
                    self.tick(stmt.span)?;
                    match self.exec_block(body)? {
                        Flow::None | Flow::Continue(_) => {}
                        Flow::Break(_) => break,
                        Flow::Return(v) => return Ok(Flow::Return(v)),
                    }
                }
                Ok(Flow::None)
            }
            StmtKind::ForIn {
                pattern,
                iter,
                is_keys_only,
                body,
            } => {
                let iter_val = self.eval_expr(iter)?;
                let items = extract_iterable_items(&iter_val, *is_keys_only, iter.span)?;
                for item in items {
                    self.tick(stmt.span)?;
                    self.bind_pattern(pattern, item, false, stmt.span)?;
                    match self.exec_block(body)? {
                        Flow::None | Flow::Continue(_) => {}
                        Flow::Break(_) => break,
                        Flow::Return(v) => return Ok(Flow::Return(v)),
                    }
                }
                Ok(Flow::None)
            }
            StmtKind::ForC {
                init,
                cond,
                update,
                body,
            } => {
                if let Some(init_stmt) = init {
                    let _ = self.exec_stmt(init_stmt)?;
                }
                loop {
                    self.tick(stmt.span)?;
                    if let Some(c) = cond {
                        if !self.eval_expr(c)?.is_truthy() {
                            break;
                        }
                    }
                    let flow = self.exec_block(body)?;
                    match flow {
                        Flow::None | Flow::Continue(_) => {
                            for up in update {
                                let _ = self.exec_stmt(up)?;
                            }
                        }
                        Flow::Break(_) => break,
                        Flow::Return(v) => return Ok(Flow::Return(v)),
                    }
                }
                Ok(Flow::None)
            }
            StmtKind::FnDef {
                name,
                params,
                body,
                style,
            } => {
                let closure = self.make_user_closure(
                    Some(name.clone()),
                    params.clone(),
                    body.clone(),
                    *style,
                );
                self.define_var(name.clone(), Value::Closure(closure), true);
                Ok(Flow::None)
            }
            StmtKind::Try {
                try_body,
                err_var,
                catch_body,
                finally_body,
            } => {
                let main_res = match self.exec_block(try_body) {
                    Ok(flow) => Ok(flow),
                    Err(err) => {
                        if !catch_body.is_empty() || err_var.is_some() {
                            if let Some(var_name) = err_var {
                                self.define_var(
                                    var_name.clone(),
                                    Value::Str(err.message.clone()),
                                    false,
                                );
                            }
                            self.exec_block(catch_body)
                        } else {
                            Err(err)
                        }
                    }
                };
                if !finally_body.is_empty() {
                    let fin_flow = self.exec_block(finally_body)?;
                    if !matches!(fin_flow, Flow::None) {
                        return Ok(fin_flow);
                    }
                }
                main_res
            }
            StmtKind::Throw(expr) => {
                let v = self.eval_expr(expr)?;
                Err(ScriptError::new(
                    "RUNTIME_ERROR",
                    v.to_string(),
                    stmt.span.line,
                    stmt.span.col,
                ))
            }
        }
    }

    fn exec_import(&mut self, imp: &ImportStmt) {
        match imp {
            ImportStmt::ImportRs { alias } => {
                self.env.rs_aliases.insert(alias.clone());
            }
            ImportStmt::FromRsWildcard => {
                self.env.wildcard_rs = true;
            }
            ImportStmt::FromRsItems(items) => {
                for (orig, local) in items {
                    self.env.imported_rs_fns.insert(local.clone(), orig.clone());
                }
            }
            ImportStmt::ImportMath { alias } => {
                self.env.set(
                    alias.clone(),
                    Value::Closure(ClosureVal::builtin("__module__:math")),
                );
            }
            ImportStmt::FromMathWildcard => {
                for &(name, val) in MATH_CONSTANTS {
                    self.env.set(name, Value::Number(val));
                }
                for &fn_name in MATH_FUNCTIONS {
                    self.env.set(
                        fn_name,
                        Value::Closure(ClosureVal::builtin(format!("math.{fn_name}"))),
                    );
                }
            }
            ImportStmt::FromMathItems(items) => {
                for (orig, local) in items {
                    if let Some(v) = lookup_math_member(orig) {
                        self.env.set(local.clone(), v);
                    }
                }
            }
            ImportStmt::ImportJson { alias } => {
                self.env.set(
                    alias.clone(),
                    Value::Closure(ClosureVal::builtin("__module__:json")),
                );
            }
            ImportStmt::Noop => {}
        }
    }

    // ---- Variable & LValue Management ----

    fn make_user_closure(
        &self,
        name: Option<String>,
        params: Vec<FnParam>,
        body: Vec<Stmt>,
        style: ClosureStyle,
    ) -> ClosureVal {
        let globals_decl = if style == ClosureStyle::Python {
            collect_global_decls(&body)
        } else {
            BTreeSet::new()
        };
        let mut parent_scopes = Vec::new();
        let mut captured = BTreeMap::new();
        if let Some(top) = self.frames.last() {
            for (k, v) in &top.captured_fallback {
                captured.insert(k.clone(), v.clone());
            }
            parent_scopes.extend_from_slice(&top.parent_scopes);
            for frame in &self.frames {
                if top.parent_scopes.contains(&frame.id) {
                    for (k, v) in &frame.vars {
                        captured.insert(k.clone(), v.clone());
                    }
                }
            }
            parent_scopes.push(top.id);
            for (k, v) in &top.vars {
                captured.insert(k.clone(), v.clone());
            }
        }

        let user_fn = UserFn {
            name,
            params,
            body,
            style,
            globals_decl,
        };
        ClosureVal {
            kind: ClosureKind::User(Arc::new(user_fn)),
            parent_scopes,
            captured,
        }
    }

    /// Look up variable value from active lexical scopes -> closure captured fallback -> globals.
    fn lookup_var(&self, name: &str) -> Option<Value> {
        if let Some(top) = self.frames.last() {
            if !top.globals_decl.contains(name) {
                if let Some(v) = top.vars.get(name) {
                    return Some(v.clone());
                }
                for &pid in top.parent_scopes.iter().rev() {
                    if let Some(pframe) = self.frames.iter().rev().find(|f| f.id == pid) {
                        if let Some(v) = pframe.vars.get(name) {
                            return Some(v.clone());
                        }
                    }
                }
                if let Some(v) = top.captured_fallback.get(name) {
                    return Some(v.clone());
                }
            }
        }
        self.env.globals.get(name).cloned()
    }

    fn is_rs_namespace(&self, name: &str) -> bool {
        if self.lookup_var(name).is_some() {
            return false;
        }
        name == "rs" || self.env.rs_aliases.contains(name)
    }

    fn resolve_builtin_module<'b>(&self, name: &'b str) -> Option<&'b str> {
        if let Some(val) = self.lookup_var(name) {
            if let Value::Closure(c) = val {
                if let ClosureKind::Builtin(id) = c.kind {
                    return match id.as_str() {
                        "__module__:math" => Some("math"),
                        "__module__:json" => Some("json"),
                        _ => None,
                    };
                }
            }
            return None;
        }
        match name {
            "math" | "Math" => Some("math"),
            "JSON" | "json" => Some("json"),
            "console" => Some("console"),
            "Array" => Some("Array"),
            "Object" => Some("Object"),
            _ => None,
        }
    }

    /// Define or assign a variable according to `is_explicit_decl` (`const`/`let`/`var` or `def`/`function`)
    /// and the enclosing function's scoping style (Python local-by-default vs JS outer-lexical update).
    fn define_var(&mut self, name: String, val: Value, is_explicit_decl: bool) {
        if let Some(top_idx) = self.frames.len().checked_sub(1) {
            if self.frames[top_idx].globals_decl.contains(&name) {
                self.env.globals.insert(name, val);
                return;
            }
            if is_explicit_decl || self.frames[top_idx].style == ClosureStyle::Python {
                self.frames[top_idx].rebound_locals.insert(name.clone());
                self.frames[top_idx].vars.insert(name, val);
                return;
            }
            // JS bare assignment (`x = val` without `let`/`const`/`var`):
            // update existing binding in current frame, parent frames, captured map, or globals!
            if self.frames[top_idx].vars.contains_key(&name) {
                self.frames[top_idx].rebound_locals.insert(name.clone());
                self.frames[top_idx].vars.insert(name, val);
                return;
            }
            let parent_ids = self.frames[top_idx].parent_scopes.clone();
            for pid in parent_ids.into_iter().rev() {
                if let Some(pframe) = self.frames.iter_mut().rev().find(|f| f.id == pid) {
                    if pframe.vars.contains_key(&name) {
                        pframe.rebound_locals.insert(name.clone());
                        pframe.vars.insert(name, val);
                        return;
                    }
                }
            }
            if self.frames[top_idx].captured_fallback.contains_key(&name) {
                self.frames[top_idx].captured_fallback.insert(name, val);
                return;
            }
            if self.env.globals.contains_key(&name) {
                self.env.globals.insert(name, val);
                return;
            }
            self.frames[top_idx].vars.insert(name, val);
        } else {
            self.env.globals.insert(name, val);
        }
    }

    /// Locate mutable reference to an existing variable in live scopes or globals (for in-place `.push`/`.append`/indexed write).
    fn get_var_mut(&mut self, name: &str) -> Option<&mut Value> {
        if let Some(top_idx) = self.frames.len().checked_sub(1) {
            let is_global = self.frames[top_idx].globals_decl.contains(name);
            if !is_global {
                if self.frames[top_idx].vars.contains_key(name) {
                    return self.frames[top_idx].vars.get_mut(name);
                }
                let parent_ids = self.frames[top_idx].parent_scopes.clone();
                for pid in parent_ids.into_iter().rev() {
                    if let Some(pos) = self.frames.iter().rposition(|f| f.id == pid) {
                        if self.frames[pos].vars.contains_key(name) {
                            return self.frames[pos].vars.get_mut(name);
                        }
                    }
                }
                if self.frames[top_idx].captured_fallback.contains_key(name) {
                    return self.frames[top_idx].captured_fallback.get_mut(name);
                }
            }
        }
        self.env.globals.get_mut(name)
    }

    fn resolve_expr_path(&mut self, expr: &Expr) -> ScriptResult<Option<ResolvedPath>> {
        match &expr.kind {
            ExprKind::Ident(name) => Ok(Some(ResolvedPath {
                root: name.clone(),
                segs: Vec::new(),
            })),
            ExprKind::Member {
                object,
                prop,
                optional: false,
            } => {
                if let Some(mut base) = self.resolve_expr_path(object)? {
                    base.segs.push(PathSeg::Key(prop.clone()));
                    Ok(Some(base))
                } else {
                    Ok(None)
                }
            }
            ExprKind::Index {
                object,
                index,
                optional: false,
            } => {
                if let Some(mut base) = self.resolve_expr_path(object)? {
                    let idx_val = self.eval_expr(index)?;
                    let seg = match &idx_val {
                        Value::Number(_) => {
                            let i = idx_val.as_i64().ok_or_else(|| {
                                ScriptError::new(
                                    "TYPE_ERROR",
                                    format!("List index must be an integer, got {idx_val}"),
                                    index.span.line,
                                    index.span.col,
                                )
                            })?;
                            PathSeg::Index(i, index.span)
                        }
                        Value::Str(k) | Value::ObjectRef(k) => PathSeg::Key(k.clone()),
                        other => {
                            return Err(ScriptError::new(
                                "TYPE_ERROR",
                                format!("Invalid index key of type {}", other.type_name()),
                                index.span.line,
                                index.span.col,
                            ));
                        }
                    };
                    base.segs.push(seg);
                    Ok(Some(base))
                } else {
                    Ok(None)
                }
            }
            _ => Ok(None),
        }
    }

    fn with_mut_path<R, F>(
        &mut self,
        path: &ResolvedPath,
        create_final_key: bool,
        span: Span,
        f: F,
    ) -> ScriptResult<R>
    where
        F: FnOnce(&mut Value) -> ScriptResult<R>,
    {
        let root_ref = self.get_var_mut(&path.root).ok_or_else(|| {
            ScriptError::new(
                "UNDEFINED_VARIABLE",
                format!("Undefined variable `{}`", path.root),
                span.line,
                span.col,
            )
        })?;
        let target = descend_mut_value(root_ref, &path.segs, create_final_key, span)?;
        f(target)
    }

    fn bind_pattern(
        &mut self,
        pat: &BindPattern,
        val: Value,
        is_explicit_decl: bool,
        span: Span,
    ) -> ScriptResult<()> {
        match pat {
            BindPattern::Ident(name) => {
                self.define_var(name.clone(), val, is_explicit_decl);
                Ok(())
            }
            BindPattern::Array(elems) => {
                let items = match val {
                    Value::List(v) => v,
                    Value::Str(s) => s.chars().map(|c| Value::Str(c.to_string())).collect(),
                    other => {
                        return Err(ScriptError::new(
                            "UNPACK_ERROR",
                            format!("Cannot unpack non-iterable value of type {}", other.type_name()),
                            span.line,
                            span.col,
                        ));
                    }
                };

                let mut idx = 0usize;
                for elem in elems {
                    match elem {
                        ArrayPatternElem::Hole => {
                            idx += 1;
                        }
                        ArrayPatternElem::Rest(name) => {
                            let rest = if idx < items.len() {
                                items[idx..].to_vec()
                            } else {
                                Vec::new()
                            };
                            self.define_var(name.clone(), Value::List(rest), is_explicit_decl);
                            idx = items.len();
                        }
                        ArrayPatternElem::Elem { pattern, default } => {
                            let item_val = match items.get(idx) {
                                Some(v) if !v.is_null() || default.is_none() => v.clone(),
                                Some(_) => self.eval_expr(default.as_ref().unwrap())?,
                                None => match default {
                                    Some(def_expr) => self.eval_expr(def_expr)?,
                                    None => {
                                        return Err(ScriptError::new(
                                            "UNPACK_ERROR",
                                            format!(
                                                "Not enough values to unpack (got {}, needed at least {})",
                                                items.len(),
                                                idx + 1
                                            ),
                                            span.line,
                                            span.col,
                                        ));
                                    }
                                },
                            };
                            self.bind_pattern(pattern, item_val, is_explicit_decl, span)?;
                            idx += 1;
                        }
                    }
                }
                Ok(())
            }
            BindPattern::Object(fields) => {
                let entries = match &val {
                    Value::Map(m) => m,
                    other => {
                        return Err(ScriptError::new(
                            "UNPACK_ERROR",
                            format!(
                                "Cannot destructure properties from {}",
                                other.type_name()
                            ),
                            span.line,
                            span.col,
                        ));
                    }
                };
                for field in fields {
                    let found = entries
                        .iter()
                        .rev()
                        .find(|(k, _)| k == &field.key)
                        .map(|(_, v)| v.clone());
                    let field_val = match found {
                        Some(v) if !v.is_null() => v,
                        _ => match &field.default {
                            Some(def_expr) => self.eval_expr(def_expr)?,
                            None => found.unwrap_or(Value::Null),
                        },
                    };
                    self.bind_pattern(&field.target, field_val, is_explicit_decl, span)?;
                }
                Ok(())
            }
        }
    }

    fn assign_target(
        &mut self,
        target: &AssignTarget,
        val: Value,
        span: Span,
    ) -> ScriptResult<()> {
        match target {
            AssignTarget::Ident(name) => {
                self.define_var(name.clone(), val, false);
                Ok(())
            }
            AssignTarget::Destructure(pat) => self.bind_pattern(pat, val, false, span),
            AssignTarget::Member { object, prop } => {
                if let Some(mut path) = self.resolve_expr_path(object)? {
                    path.segs.push(PathSeg::Key(prop.clone()));
                    self.with_mut_path(&path, true, span, |slot| {
                        *slot = val;
                        Ok(())
                    })
                } else {
                    Err(ScriptError::new(
                        "INVALID_ASSIGNMENT_TARGET",
                        "Cannot assign property on temporary expression",
                        span.line,
                        span.col,
                    ))
                }
            }
            AssignTarget::Index { object, index } => {
                let idx_val = self.eval_expr(index)?;
                if let Some(mut path) = self.resolve_expr_path(object)? {
                    let seg = match &idx_val {
                        Value::Number(_) => {
                            let i = idx_val.as_i64().ok_or_else(|| {
                                ScriptError::new(
                                    "TYPE_ERROR",
                                    format!("List index must be an integer, got {idx_val}"),
                                    index.span.line,
                                    index.span.col,
                                )
                            })?;
                            PathSeg::Index(i, index.span)
                        }
                        Value::Str(k) | Value::ObjectRef(k) => PathSeg::Key(k.clone()),
                        other => {
                            return Err(ScriptError::new(
                                "TYPE_ERROR",
                                format!("Invalid index key of type {}", other.type_name()),
                                index.span.line,
                                index.span.col,
                            ));
                        }
                    };
                    path.segs.push(seg);
                    self.with_mut_path(&path, true, span, |slot| {
                        *slot = val;
                        Ok(())
                    })
                } else {
                    Err(ScriptError::new(
                        "INVALID_ASSIGNMENT_TARGET",
                        "Cannot assign index on temporary expression",
                        span.line,
                        span.col,
                    ))
                }
            }
        }
    }

    fn read_assign_target(&mut self, target: &AssignTarget, span: Span) -> ScriptResult<Value> {
        match target {
            AssignTarget::Ident(name) => self.lookup_var(name).ok_or_else(|| {
                ScriptError::new(
                    "UNDEFINED_VARIABLE",
                    format!("Undefined variable `{name}`"),
                    span.line,
                    span.col,
                )
            }),
            AssignTarget::Member { object, prop } => {
                let obj = self.eval_expr(object)?;
                self.eval_member_access(obj, prop, false, span)
            }
            AssignTarget::Index { object, index } => {
                let obj = self.eval_expr(object)?;
                let idx = self.eval_expr(index)?;
                self.eval_index_access(obj, idx, span)
            }
            AssignTarget::Destructure(_) => Err(ScriptError::new(
                "INVALID_ASSIGNMENT_TARGET",
                "Cannot use destructuring pattern with augmented assignment or `++`/`--`",
                span.line,
                span.col,
            )),
        }
    }

    // ---- Expression Evaluation ----

    fn eval_expr(&mut self, expr: &Expr) -> ScriptResult<Value> {
        self.tick(expr.span)?;
        match &expr.kind {
            ExprKind::Null => Ok(Value::Null),
            ExprKind::Bool(b) => Ok(Value::Bool(*b)),
            ExprKind::Number(n) => Ok(Value::Number(*n)),
            ExprKind::Str(s) => Ok(Value::Str(s.clone())),
            ExprKind::Await(inner) => self.eval_expr(inner),
            ExprKind::Template(nodes) => {
                let mut out = String::new();
                for node in nodes {
                    match node {
                        TemplateNode::Literal(s) => out.push_str(s),
                        TemplateNode::Formatted {
                            expr: sub,
                            format_spec,
                        } => {
                            let v = self.eval_expr(sub)?;
                            out.push_str(&format_interpolated_value(&v, format_spec.as_deref()));
                        }
                    }
                }
                Ok(Value::Str(out))
            }
            ExprKind::Ident(name) => self.eval_ident(name, expr.span),
            ExprKind::List(elems) => {
                let mut out = Vec::with_capacity(elems.len());
                for elem in elems {
                    match elem {
                        ListElem::Item(e) => out.push(self.eval_expr(e)?),
                        ListElem::Spread(e) => {
                            let v = self.eval_expr(e)?;
                            let spread = extract_iterable_items(&v, false, e.span)?;
                            out.extend(spread);
                        }
                    }
                }
                Ok(Value::List(out))
            }
            ExprKind::ListComp {
                expr: item_expr,
                clauses,
            } => {
                let mut out = Vec::new();
                // Push an isolated comprehension scope so loop variables don't leak into globals!
                let scope_id = self.env.alloc_scope_id();
                let parent_scopes = self.current_scope_chain();
                let captured_fallback = self
                    .frames
                    .last()
                    .map(|f| f.captured_fallback.clone())
                    .unwrap_or_default();
                self.frames.push(ScopeFrame {
                    id: scope_id,
                    vars: BTreeMap::new(),
                    style: ClosureStyle::Python,
                    globals_decl: BTreeSet::new(),
                    parent_scopes,
                    captured_fallback,
                    rebound_locals: BTreeSet::new(),
                });
                let res = self.eval_comp_clauses(item_expr, clauses, 0, &mut out);
                self.frames.pop();
                res?;
                Ok(Value::List(out))
            }
            ExprKind::DictComp {
                key,
                value,
                clauses,
            } => {
                let mut out: Vec<(String, Value)> = Vec::new();
                let scope_id = self.env.alloc_scope_id();
                let parent_scopes = self.current_scope_chain();
                let captured_fallback = self
                    .frames
                    .last()
                    .map(|f| f.captured_fallback.clone())
                    .unwrap_or_default();
                self.frames.push(ScopeFrame {
                    id: scope_id,
                    vars: BTreeMap::new(),
                    style: ClosureStyle::Python,
                    globals_decl: BTreeSet::new(),
                    parent_scopes,
                    captured_fallback,
                    rebound_locals: BTreeSet::new(),
                });
                let res = self.eval_dict_comp_clauses(key, value, clauses, 0, &mut out);
                self.frames.pop();
                res?;
                Ok(Value::Map(out))
            }
            ExprKind::Map(entries) => {
                let mut map: Vec<(String, Value)> = Vec::with_capacity(entries.len());
                for entry in entries {
                    match entry {
                        MapEntry::Pair(key, val_expr) => {
                            let k = match key {
                                MapKey::Static(s) => s.clone(),
                                MapKey::Computed(ke) => self.eval_expr(ke)?.to_string(),
                            };
                            let v = self.eval_expr(val_expr)?;
                            map_set(&mut map, k, v);
                        }
                        MapEntry::Spread(se) => {
                            let sv = self.eval_expr(se)?;
                            if let Value::Map(other) = sv {
                                for (k, v) in other {
                                    map_set(&mut map, k, v);
                                }
                            } else if !sv.is_null() {
                                return Err(ScriptError::new(
                                    "TYPE_ERROR",
                                    format!("Cannot spread {} into object/dict", sv.type_name()),
                                    se.span.line,
                                    se.span.col,
                                ));
                            }
                        }
                    }
                }
                Ok(Value::Map(map))
            }
            ExprKind::Unary { op, expr: inner } => {
                if matches!(op, UnaryOp::TypeOf) {
                    if let ExprKind::Ident(name) = &inner.kind {
                        if let Err(e) = self.eval_ident(name, inner.span) {
                            if e.code == "UNDEFINED_VARIABLE" {
                                return Ok(Value::Str("undefined".to_owned()));
                            }
                            return Err(e);
                        }
                    }
                    let v = self.eval_expr(inner)?;
                    let js_ty = match v {
                        Value::Null | Value::List(_) | Value::Map(_) => "object",
                        Value::Bool(_) => "boolean",
                        Value::Number(_) => "number",
                        Value::Str(_) | Value::ObjectRef(_) => "string",
                        Value::Closure(_) => "function",
                    };
                    return Ok(Value::Str(js_ty.to_owned()));
                }
                let v = self.eval_expr(inner)?;
                match op {
                    UnaryOp::TypeOf => unreachable!(),
                    UnaryOp::Neg => {
                        let n = v.as_f64().ok_or_else(|| {
                            ScriptError::new(
                                "TYPE_ERROR",
                                format!("Unary `-` expects a number, got {}", v.type_name()),
                                expr.span.line,
                                expr.span.col,
                            )
                        })?;
                        Ok(Value::Number(-n))
                    }
                    UnaryOp::Pos => {
                        let n = v.as_f64().ok_or_else(|| {
                            ScriptError::new(
                                "TYPE_ERROR",
                                format!("Unary `+` expects a number, got {}", v.type_name()),
                                expr.span.line,
                                expr.span.col,
                            )
                        })?;
                        Ok(Value::Number(n))
                    }
                    UnaryOp::Not => Ok(Value::Bool(!v.is_truthy())),
                    UnaryOp::BitNot => {
                        let i = v.as_i64().ok_or_else(|| {
                            ScriptError::new(
                                "TYPE_ERROR",
                                format!("Unary `~` expects an integer, got {}", v.type_name()),
                                expr.span.line,
                                expr.span.col,
                            )
                        })?;
                        Ok(Value::Number((!i) as f64))
                    }
                }
            }
            ExprKind::Update { op, prefix, target } => {
                let old_val = self.read_assign_target(target, expr.span)?;
                let old_num = old_val.as_f64().ok_or_else(|| {
                    ScriptError::new(
                        "TYPE_ERROR",
                        format!(
                            "`++`/`--` expects a numeric variable, got {}",
                            old_val.type_name()
                        ),
                        expr.span.line,
                        expr.span.col,
                    )
                })?;
                let new_num = match op {
                    UpdateOp::Inc => old_num + 1.0,
                    UpdateOp::Dec => old_num - 1.0,
                };
                self.assign_target(target, Value::Number(new_num), expr.span)?;
                Ok(Value::Number(if *prefix { new_num } else { old_num }))
            }
            ExprKind::Binary { op, left, right } => {
                let lv = self.eval_expr(left)?;
                let rv = self.eval_expr(right)?;
                self.eval_binary_op(*op, lv, rv, expr.span)
            }
            ExprKind::CompareChain { first, rest } => {
                let mut lhs = self.eval_expr(first)?;
                for (op, rhs_expr) in rest {
                    let rhs = self.eval_expr(rhs_expr)?;
                    if !eval_cmp_op(*op, &lhs, &rhs, expr.span)? {
                        return Ok(Value::Bool(false));
                    }
                    lhs = rhs;
                }
                Ok(Value::Bool(true))
            }
            ExprKind::Logical { op, left, right } => {
                let lv = self.eval_expr(left)?;
                match op {
                    LogicalOp::And => {
                        if !lv.is_truthy() {
                            Ok(lv)
                        } else {
                            self.eval_expr(right)
                        }
                    }
                    LogicalOp::Or => {
                        if lv.is_truthy() {
                            Ok(lv)
                        } else {
                            self.eval_expr(right)
                        }
                    }
                    LogicalOp::Nullish => {
                        if !lv.is_null() {
                            Ok(lv)
                        } else {
                            self.eval_expr(right)
                        }
                    }
                }
            }
            ExprKind::Ternary {
                cond,
                then_expr,
                else_expr,
            } => {
                if self.eval_expr(cond)?.is_truthy() {
                    self.eval_expr(then_expr)
                } else {
                    self.eval_expr(else_expr)
                }
            }
            ExprKind::AssignExpr { target, value } => {
                let val = self.eval_expr(value)?;
                self.assign_target(target, val.clone(), expr.span)?;
                Ok(val)
            }
            ExprKind::Member {
                object,
                prop,
                optional,
            } => {
                if let ExprKind::Ident(ns_name) = &object.kind {
                    if self.is_rs_namespace(ns_name) {
                        return Ok(Value::Closure(ClosureVal::rs_method(prop.clone())));
                    }
                    if let Some(module) = self.resolve_builtin_module(ns_name) {
                        return lookup_module_member(module, prop, expr.span);
                    }
                }
                let obj = self.eval_expr(object)?;
                self.eval_member_access(obj, prop, *optional, expr.span)
            }
            ExprKind::Index {
                object,
                index,
                optional,
            } => {
                let obj = self.eval_expr(object)?;
                if *optional && obj.is_null() {
                    return Ok(Value::Null);
                }
                let idx = self.eval_expr(index)?;
                self.eval_index_access(obj, idx, expr.span)
            }
            ExprKind::Slice {
                object,
                start,
                end,
                step,
            } => {
                let obj = self.eval_expr(object)?;
                let s = match start {
                    Some(e) => {
                        let v = self.eval_expr(e)?;
                        if v.is_null() {
                            None
                        } else {
                            Some(expect_int(&v, "slice start", e.span)?)
                        }
                    }
                    None => None,
                };
                let e = match end {
                    Some(ex) => {
                        let v = self.eval_expr(ex)?;
                        if v.is_null() {
                            None
                        } else {
                            Some(expect_int(&v, "slice end", ex.span)?)
                        }
                    }
                    None => None,
                };
                let st = match step {
                    Some(ex) => {
                        let v = self.eval_expr(ex)?;
                        if v.is_null() {
                            1
                        } else {
                            expect_int(&v, "slice step", ex.span)?
                        }
                    }
                    None => 1,
                };
                eval_slice(obj, s, e, st, expr.span)
            }
            ExprKind::Call {
                callee,
                args,
                optional,
            } => self.eval_call(callee, args, *optional, expr.span),
            ExprKind::Closure {
                name,
                params,
                body,
                style,
            } => Ok(Value::Closure(self.make_user_closure(
                name.clone(),
                params.clone(),
                body.clone(),
                *style,
            ))),
        }
    }

    fn current_scope_chain(&self) -> Vec<u64> {
        let mut out = Vec::new();
        if let Some(top) = self.frames.last() {
            out.extend_from_slice(&top.parent_scopes);
            out.push(top.id);
        }
        out
    }

    fn eval_comp_clauses(
        &mut self,
        item_expr: &Expr,
        clauses: &[CompClause],
        depth: usize,
        out: &mut Vec<Value>,
    ) -> ScriptResult<()> {
        if depth >= clauses.len() {
            out.push(self.eval_expr(item_expr)?);
            return Ok(());
        }
        let clause = &clauses[depth];
        let iter_val = self.eval_expr(&clause.iter)?;
        let items = extract_iterable_items(&iter_val, false, clause.iter.span)?;
        for item in items {
            self.tick(clause.iter.span)?;
            self.bind_pattern(&clause.pattern, item, true, clause.iter.span)?;
            let mut pass = true;
            for filter in &clause.filters {
                if !self.eval_expr(filter)?.is_truthy() {
                    pass = false;
                    break;
                }
            }
            if pass {
                self.eval_comp_clauses(item_expr, clauses, depth + 1, out)?;
            }
        }
        Ok(())
    }

    fn eval_dict_comp_clauses(
        &mut self,
        key_expr: &Expr,
        val_expr: &Expr,
        clauses: &[CompClause],
        depth: usize,
        out: &mut Vec<(String, Value)>,
    ) -> ScriptResult<()> {
        if depth >= clauses.len() {
            let k = self.eval_expr(key_expr)?.to_string();
            let v = self.eval_expr(val_expr)?;
            map_set(out, k, v);
            return Ok(());
        }
        let clause = &clauses[depth];
        let iter_val = self.eval_expr(&clause.iter)?;
        let items = extract_iterable_items(&iter_val, false, clause.iter.span)?;
        for item in items {
            self.tick(clause.iter.span)?;
            self.bind_pattern(&clause.pattern, item, true, clause.iter.span)?;
            let mut pass = true;
            for filter in &clause.filters {
                if !self.eval_expr(filter)?.is_truthy() {
                    pass = false;
                    break;
                }
            }
            if pass {
                self.eval_dict_comp_clauses(key_expr, val_expr, clauses, depth + 1, out)?;
            }
        }
        Ok(())
    }

    fn eval_ident(&self, name: &str, span: Span) -> ScriptResult<Value> {
        if let Some(v) = self.lookup_var(name) {
            return Ok(v);
        }
        if let Some(rs_fn) = self.env.imported_rs_fns.get(name) {
            return Ok(Value::Closure(ClosureVal::rs_method(rs_fn.clone())));
        }
        match name {
            "Infinity" => return Ok(Value::Number(f64::INFINITY)),
            "NaN" => return Ok(Value::Number(f64::NAN)),
            "math" | "Math" => {
                return Ok(Value::Closure(ClosureVal::builtin("__module__:math")));
            }
            "JSON" | "json" => {
                return Ok(Value::Closure(ClosureVal::builtin("__module__:json")));
            }
            _ => {}
        }
        if is_global_builtin_fn(name) {
            return Ok(Value::Closure(ClosureVal::builtin(name)));
        }
        if self.env.wildcard_rs {
            return Ok(Value::Closure(ClosureVal::rs_method(name)));
        }
        Err(ScriptError::with_hint(
            "UNDEFINED_VARIABLE",
            format!("Undefined variable `{name}`"),
            format!("Declare `{name}` before using it, or check for typos."),
            span.line,
            span.col,
        ))
    }

    fn eval_member_access(
        &self,
        obj: Value,
        prop: &str,
        optional: bool,
        span: Span,
    ) -> ScriptResult<Value> {
        if optional && obj.is_null() {
            return Ok(Value::Null);
        }
        match &obj {
            Value::Map(entries) => {
                if let Some((_, v)) = entries.iter().rev().find(|(k, _)| k == prop) {
                    Ok(v.clone())
                } else {
                    Ok(Value::Null)
                }
            }
            Value::List(items) => match prop {
                "length" => Ok(Value::Number(items.len() as f64)),
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("List has no property `{prop}`"),
                    span.line,
                    span.col,
                )),
            },
            Value::Str(s) | Value::ObjectRef(s) => match prop {
                "length" => Ok(Value::Number(s.chars().count() as f64)),
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("String has no property `{prop}`"),
                    span.line,
                    span.col,
                )),
            },
            Value::Closure(c) => {
                if let ClosureKind::Builtin(id) = &c.kind {
                    if let Some(mod_name) = id.strip_prefix("__module__:") {
                        return lookup_module_member(mod_name, prop, span);
                    }
                }
                Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("Function has no property `{prop}`"),
                    span.line,
                    span.col,
                ))
            }
            Value::Null => Err(ScriptError::with_hint(
                "NULL_ACCESS",
                format!("Cannot read property `{prop}` of null/None"),
                "Check that the previous operation returned a valid object before accessing properties.",
                span.line,
                span.col,
            )),
            other => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("Cannot read property `{prop}` on {}", other.type_name()),
                span.line,
                span.col,
            )),
        }
    }

    fn eval_index_access(&self, obj: Value, idx: Value, span: Span) -> ScriptResult<Value> {
        match obj {
            Value::List(items) => {
                let i = expect_int(&idx, "list index", span)?;
                let len = items.len() as i64;
                let actual = if i < 0 { len + i } else { i };
                if actual < 0 || actual >= len {
                    return Err(ScriptError::new(
                        "INDEX_OUT_OF_BOUNDS",
                        format!("List index {i} out of bounds for length {len}"),
                        span.line,
                        span.col,
                    ));
                }
                Ok(items[actual as usize].clone())
            }
            Value::Str(s) | Value::ObjectRef(s) => {
                let i = expect_int(&idx, "string index", span)?;
                let chars: Vec<char> = s.chars().collect();
                let len = chars.len() as i64;
                let actual = if i < 0 { len + i } else { i };
                if actual < 0 || actual >= len {
                    return Err(ScriptError::new(
                        "INDEX_OUT_OF_BOUNDS",
                        format!("String index {i} out of bounds for length {len}"),
                        span.line,
                        span.col,
                    ));
                }
                Ok(Value::Str(chars[actual as usize].to_string()))
            }
            Value::Map(entries) => {
                let key = match &idx {
                    Value::Str(s) | Value::ObjectRef(s) => s.clone(),
                    other => other.to_string(),
                };
                Ok(entries
                    .into_iter()
                    .rev()
                    .find(|(k, _)| k == &key)
                    .map(|(_, v)| v)
                    .unwrap_or(Value::Null))
            }
            Value::Null => Err(ScriptError::new(
                "NULL_ACCESS",
                "Cannot index into null/None",
                span.line,
                span.col,
            )),
            other => Err(ScriptError::new(
                "TYPE_ERROR",
                format!("Type {} is not subscriptable", other.type_name()),
                span.line,
                span.col,
            )),
        }
    }

    fn eval_aug_op(
        &self,
        op: AugOp,
        lhs: Value,
        rhs: Value,
        span: Span,
    ) -> ScriptResult<Value> {
        let bin = match op {
            AugOp::Add => BinOp::Add,
            AugOp::Sub => BinOp::Sub,
            AugOp::Mul => BinOp::Mul,
            AugOp::Div => BinOp::Div,
            AugOp::FloorDiv => BinOp::FloorDiv,
            AugOp::Rem => BinOp::Rem,
            AugOp::Pow => BinOp::Pow,
        };
        self.eval_binary_op(bin, lhs, rhs, span)
    }

    fn eval_binary_op(
        &self,
        op: BinOp,
        lhs: Value,
        rhs: Value,
        span: Span,
    ) -> ScriptResult<Value> {
        match op {
            BinOp::Add => match (lhs, rhs) {
                (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a + b)),
                (Value::List(mut a), Value::List(b)) => {
                    a.extend(b);
                    Ok(Value::List(a))
                }
                (Value::Str(a), b) | (Value::ObjectRef(a), b) => Ok(Value::Str(format!("{a}{b}"))),
                (a, Value::Str(b)) | (a, Value::ObjectRef(b)) => Ok(Value::Str(format!("{a}{b}"))),
                (a, b) => Err(ScriptError::new(
                    "TYPE_ERROR",
                    format!("Cannot apply `+` to {} and {}", a.type_name(), b.type_name()),
                    span.line,
                    span.col,
                )),
            },
            BinOp::Mul => match (lhs, rhs) {
                (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a * b)),
                (Value::List(items), Value::Number(n)) | (Value::Number(n), Value::List(items)) => {
                    let count = if n <= 0.0 { 0 } else { n as usize };
                    let mut out = Vec::with_capacity(items.len() * count);
                    for _ in 0..count {
                        out.extend(items.iter().cloned());
                    }
                    Ok(Value::List(out))
                }
                (Value::Str(s), Value::Number(n)) | (Value::Number(n), Value::Str(s)) => {
                    let count = if n <= 0.0 { 0 } else { n as usize };
                    Ok(Value::Str(s.repeat(count)))
                }
                (a, b) => Err(ScriptError::new(
                    "TYPE_ERROR",
                    format!("Cannot apply `*` to {} and {}", a.type_name(), b.type_name()),
                    span.line,
                    span.col,
                )),
            },
            BinOp::Sub => {
                let (a, b) = expect_number_pair(&lhs, &rhs, "-", span)?;
                Ok(Value::Number(a - b))
            }
            BinOp::Div => {
                let (a, b) = expect_number_pair(&lhs, &rhs, "/", span)?;
                if b == 0.0 {
                    return Err(ScriptError::new(
                        "ZERO_DIVISION",
                        "Division by zero",
                        span.line,
                        span.col,
                    ));
                }
                Ok(Value::Number(a / b))
            }
            BinOp::FloorDiv => {
                let (a, b) = expect_number_pair(&lhs, &rhs, "//", span)?;
                if b == 0.0 {
                    return Err(ScriptError::new(
                        "ZERO_DIVISION",
                        "Floor division by zero",
                        span.line,
                        span.col,
                    ));
                }
                Ok(Value::Number((a / b).floor()))
            }
            BinOp::Rem => {
                let (a, b) = expect_number_pair(&lhs, &rhs, "%", span)?;
                if b == 0.0 {
                    return Err(ScriptError::new(
                        "ZERO_DIVISION",
                        "Modulo by zero",
                        span.line,
                        span.col,
                    ));
                }
                let mut r = a % b;
                if r != 0.0 && ((r < 0.0) != (b < 0.0)) {
                    r += b;
                }
                Ok(Value::Number(r))
            }
            BinOp::Pow => {
                let (a, b) = expect_number_pair(&lhs, &rhs, "**", span)?;
                Ok(Value::Number(a.powf(b)))
            }
            BinOp::BitAnd => {
                let (a, b) = (expect_int(&lhs, "`&`", span)?, expect_int(&rhs, "`&`", span)?);
                Ok(Value::Number((a & b) as f64))
            }
            BinOp::BitOr => {
                let (a, b) = (expect_int(&lhs, "`|`", span)?, expect_int(&rhs, "`|`", span)?);
                Ok(Value::Number((a | b) as f64))
            }
            BinOp::BitXor => {
                let (a, b) = (expect_int(&lhs, "`^`", span)?, expect_int(&rhs, "`^`", span)?);
                Ok(Value::Number((a ^ b) as f64))
            }
            BinOp::Shl => {
                let (a, b) = (expect_int(&lhs, "`<<`", span)?, expect_int(&rhs, "`<<`", span)?);
                Ok(Value::Number((a.wrapping_shl(b as u32)) as f64))
            }
            BinOp::Shr => {
                let (a, b) = (expect_int(&lhs, "`>>`", span)?, expect_int(&rhs, "`>>`", span)?);
                Ok(Value::Number((a.wrapping_shr(b as u32)) as f64))
            }
        }
    }

    // ---- Function, Method, Builtin & RsHost Calls ----

    fn eval_call_arguments(
        &mut self,
        raw_args: &[CallArg],
    ) -> ScriptResult<(Vec<Value>, Vec<(String, Value)>)> {
        let mut pos = Vec::new();
        let mut kw = Vec::new();
        for arg in raw_args {
            match arg {
                CallArg::Positional(e) => pos.push(self.eval_expr(e)?),
                CallArg::Keyword { name, value } => {
                    kw.push((name.clone(), self.eval_expr(value)?));
                }
                CallArg::Spread(e) => {
                    let v = self.eval_expr(e)?;
                    pos.extend(extract_iterable_items(&v, false, e.span)?);
                }
                CallArg::KwSpread(e) => {
                    let v = self.eval_expr(e)?;
                    match v {
                        Value::Map(entries) => kw.extend(entries),
                        other => {
                            return Err(ScriptError::new(
                                "TYPE_ERROR",
                                format!("`**` argument must be a dict/object, got {}", other.type_name()),
                                e.span.line,
                                e.span.col,
                            ));
                        }
                    }
                }
            }
        }
        Ok((pos, kw))
    }

    fn call_host(
        &mut self,
        method: &str,
        pos: &[Value],
        kw: &[(String, Value)],
        span: Span,
    ) -> ScriptResult<Value> {
        self.host
            .call(method, pos, kw)
            .map_err(|err| ScriptError::from_nurbs(err, span.line, span.col))
    }

    fn eval_call(
        &mut self,
        callee: &Expr,
        raw_args: &[CallArg],
        optional: bool,
        span: Span,
    ) -> ScriptResult<Value> {
        if let ExprKind::Member {
            object,
            prop,
            optional: mem_opt,
        } = &callee.kind
        {
            if let ExprKind::Ident(ns_name) = &object.kind {
                if self.is_rs_namespace(ns_name) {
                    let (pos, kw) = self.eval_call_arguments(raw_args)?;
                    return self.call_host(prop, &pos, &kw, span);
                }
                if let Some(module) = self.resolve_builtin_module(ns_name) {
                    let (pos, kw) = self.eval_call_arguments(raw_args)?;
                    return self.eval_module_call(module, prop, &pos, &kw, span);
                }
            }

            // In-place mutating methods on List / Map lvalues (`pts.push(...)`, `pts.append(...)`, `d.update(...)`)
            if is_mutating_method_name(prop) {
                let (pos, kw) = self.eval_call_arguments(raw_args)?;
                if let Some(path) = self.resolve_expr_path(object)? {
                    if self.get_var_mut(&path.root).is_some() {
                        let maybe_handled =
                            self.with_mut_path(&path, false, span, |target| {
                                apply_mutating_method(target, prop, &pos, &kw, span)
                            })?;
                        if let Some(result) = maybe_handled {
                            return Ok(result);
                        }
                    }
                }
                // Fallback for rvalues like `[1, 2, 3].reverse()`
                let mut recv = self.eval_expr(object)?;
                if (*mem_opt || optional) && recv.is_null() {
                    return Ok(Value::Null);
                }
                if let Some(result) = apply_mutating_method(&mut recv, prop, &pos, &kw, span)? {
                    return Ok(result);
                }
                return self.eval_value_method(recv, prop, &pos, &kw, span);
            }

            let recv = self.eval_expr(object)?;
            if (*mem_opt || optional) && recv.is_null() {
                return Ok(Value::Null);
            }
            // Check if receiver is a module closure value (e.g. `import math as m; m.cos(0)`)
            if let Value::Closure(c) = &recv {
                if let ClosureKind::Builtin(id) = &c.kind {
                    if let Some(mod_name) = id.strip_prefix("__module__:") {
                        let mod_owned = mod_name.to_owned();
                        let (pos, kw) = self.eval_call_arguments(raw_args)?;
                        return self.eval_module_call(&mod_owned, prop, &pos, &kw, span);
                    }
                }
            }
            // Check if receiver is a Map holding a user/closure property (`obj.fn(...)`)
            if let Value::Map(entries) = &recv {
                if let Some((_, Value::Closure(closure))) =
                    entries.iter().rev().find(|(k, _)| k == prop)
                {
                    let c = closure.clone();
                    return self.invoke_closure_with_raw(&c, raw_args, span);
                }
            }

            let (pos, kw) = self.eval_call_arguments(raw_args)?;
            return self.eval_value_method(recv, prop, &pos, &kw, span);
        }

        if let ExprKind::Ident(name) = &callee.kind {
            if let Some(val) = self.lookup_var(name) {
                return match val {
                    Value::Closure(c) => self.invoke_closure_with_raw(&c, raw_args, span),
                    other => Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("`{name}` of type {} is not callable", other.type_name()),
                        span.line,
                        span.col,
                    )),
                };
            }
            if let Some(rs_method) = self.env.imported_rs_fns.get(name).cloned() {
                let (pos, kw) = self.eval_call_arguments(raw_args)?;
                return self.call_host(&rs_method, &pos, &kw, span);
            }
            if is_global_builtin_fn(name) {
                let (pos, kw) = self.eval_call_arguments(raw_args)?;
                return self.eval_global_builtin(name, &pos, &kw, span);
            }
            if self.env.wildcard_rs {
                let (pos, kw) = self.eval_call_arguments(raw_args)?;
                return self.call_host(name, &pos, &kw, span);
            }
            return Err(ScriptError::with_hint(
                "UNDEFINED_VARIABLE",
                format!("Undefined function `{name}`"),
                "Import `rhinoscriptsyntax as rs` and call `rs.<Method>(...)`, or define the function first.",
                span.line,
                span.col,
            ));
        }

        let callee_val = self.eval_expr(callee)?;
        if optional && callee_val.is_null() {
            return Ok(Value::Null);
        }
        match callee_val {
            Value::Closure(c) => self.invoke_closure_with_raw(&c, raw_args, span),
            other => Err(ScriptError::new(
                "TYPE_ERROR",
                format!("Value of type {} is not callable", other.type_name()),
                span.line,
                span.col,
            )),
        }
    }

    fn invoke_closure_with_raw(
        &mut self,
        closure: &ClosureVal,
        raw_args: &[CallArg],
        span: Span,
    ) -> ScriptResult<Value> {
        // Capture any caller lvalue paths for positional arguments so in-place list/dict
        // mutations on function parameters (`def add_pts(pts): pts.append(...)`) write back cleanly!
        let mut arg_paths: Vec<Option<ResolvedPath>> = Vec::new();
        for arg in raw_args {
            match arg {
                CallArg::Positional(e) => arg_paths.push(self.resolve_expr_path(e)?),
                _ => {}
            }
        }
        let (pos, kw) = self.eval_call_arguments(raw_args)?;
        self.invoke_closure(closure, &pos, &kw, &arg_paths, span)
    }

    fn invoke_closure(
        &mut self,
        closure: &ClosureVal,
        pos: &[Value],
        kw: &[(String, Value)],
        arg_paths: &[Option<ResolvedPath>],
        span: Span,
    ) -> ScriptResult<Value> {
        match &closure.kind {
            ClosureKind::RsMethod(method) => self.call_host(method, pos, kw, span),
            ClosureKind::Builtin(id) => {
                if let Some(math_fn) = id.strip_prefix("math.") {
                    self.eval_module_call("math", math_fn, pos, kw, span)
                } else if let Some(json_fn) = id.strip_prefix("json.") {
                    self.eval_module_call("json", json_fn, pos, kw, span)
                } else if let Some(arr_fn) = id.strip_prefix("Array.") {
                    self.eval_module_call("Array", arr_fn, pos, kw, span)
                } else if let Some(obj_fn) = id.strip_prefix("Object.") {
                    self.eval_module_call("Object", obj_fn, pos, kw, span)
                } else if let Some(con_fn) = id.strip_prefix("console.") {
                    self.eval_module_call("console", con_fn, pos, kw, span)
                } else {
                    self.eval_global_builtin(id, pos, kw, span)
                }
            }
            ClosureKind::User(user_fn) => {
                if self.frames.len() >= MAX_CALL_DEPTH {
                    return Err(ScriptError::new(
                        "RECURSION_LIMIT",
                        "Maximum function recursion depth exceeded",
                        span.line,
                        span.col,
                    ));
                }

                let scope_id = self.env.alloc_scope_id();
                self.frames.push(ScopeFrame {
                    id: scope_id,
                    vars: BTreeMap::new(),
                    style: user_fn.style,
                    globals_decl: user_fn.globals_decl.clone(),
                    parent_scopes: closure.parent_scopes.clone(),
                    captured_fallback: closure.captured.clone(),
                    rebound_locals: BTreeSet::new(),
                });

                let mut writebacks: Vec<(String, ResolvedPath)> = Vec::new();
                let bind_res = self.bind_function_params(
                    user_fn,
                    pos,
                    kw,
                    arg_paths,
                    &mut writebacks,
                    span,
                );
                if let Err(e) = bind_res {
                    self.frames.pop();
                    return Err(e);
                }

                // Clear `rebound_locals` populated during initial parameter binding so we only detect
                // reassignments `param = new_val` happening INSIDE the function body!
                if let Some(frame) = self.frames.last_mut() {
                    frame.rebound_locals.clear();
                }

                let body_res = self.exec_block(&user_fn.body);
                let popped = self.frames.pop().unwrap();

                let mut ret_val = match body_res {
                    Ok(Flow::Return(v)) => v,
                    Ok(Flow::None) => Value::Null,
                    Ok(Flow::Break(sp)) => {
                        return Err(ScriptError::new(
                            "SYNTAX_ERROR",
                            "`break` outside of loop",
                            sp.line,
                            sp.col,
                        ));
                    }
                    Ok(Flow::Continue(sp)) => {
                        return Err(ScriptError::new(
                            "SYNTAX_ERROR",
                            "`continue` outside of loop",
                            sp.line,
                            sp.col,
                        ));
                    }
                    Err(e) => return Err(e),
                };

                // Propagate in-place parameter mutations (`pts.append(...)`) back to caller lvalues!
                for (param_name, caller_path) in writebacks {
                    if !popped.rebound_locals.contains(&param_name) {
                        if let Some(final_val) = popped.vars.get(&param_name).cloned() {
                            if self.get_var_mut(&caller_path.root).is_some() {
                                let _ = self.with_mut_path(&caller_path, false, span, |slot| {
                                    *slot = final_val;
                                    Ok(())
                                });
                            }
                        }
                    }
                }

                // Refresh captured snapshot on returned closures that closed over this popped frame
                refresh_escaped_closure(&mut ret_val, popped.id, &popped.vars);

                Ok(ret_val)
            }
        }
    }

    fn bind_function_params(
        &mut self,
        user_fn: &UserFn,
        pos: &[Value],
        kw: &[(String, Value)],
        arg_paths: &[Option<ResolvedPath>],
        writebacks: &mut Vec<(String, ResolvedPath)>,
        span: Span,
    ) -> ScriptResult<()> {
        let mut pos_idx = 0usize;
        let mut used_kw: BTreeSet<&str> = BTreeSet::new();
        let mut kwargs_param_name: Option<String> = None;

        for param in &user_fn.params {
            if param.is_kwargs {
                if let BindPattern::Ident(name) = &param.pattern {
                    kwargs_param_name = Some(name.clone());
                }
                continue;
            }
            if param.is_rest {
                let rest = if pos_idx < pos.len() {
                    pos[pos_idx..].to_vec()
                } else {
                    Vec::new()
                };
                pos_idx = pos.len();
                self.bind_pattern(&param.pattern, Value::List(rest), true, span)?;
                continue;
            }

            let param_ident = match &param.pattern {
                BindPattern::Ident(name) => Some(name.as_str()),
                _ => None,
            };

            // Check keyword arguments first if matching by parameter name
            let kw_match = param_ident.and_then(|pname| {
                kw.iter()
                    .rev()
                    .find(|(k, _)| k == pname)
                    .map(|(k, v)| (k.as_str(), v.clone()))
            });

            let val = if let Some((k, v)) = kw_match {
                used_kw.insert(k);
                v
            } else if pos_idx < pos.len() {
                let v = pos[pos_idx].clone();
                if matches!(v, Value::List(_) | Value::Map(_)) {
                    if let (Some(pname), Some(Some(cpath))) = (param_ident, arg_paths.get(pos_idx)) {
                        writebacks.push((pname.to_owned(), cpath.clone()));
                    }
                }
                pos_idx += 1;
                if v.is_null() && user_fn.style == ClosureStyle::Js && param.default.is_some() {
                    self.eval_expr(param.default.as_ref().unwrap())?
                } else {
                    v
                }
            } else if let Some(def_expr) = &param.default {
                self.eval_expr(def_expr)?
            } else if user_fn.style == ClosureStyle::Js {
                Value::Null
            } else {
                let fn_label = user_fn.name.as_deref().unwrap_or("<lambda>");
                return Err(ScriptError::new(
                    "ARGUMENT_ERROR",
                    format!("Missing required argument in call to `{fn_label}`"),
                    span.line,
                    span.col,
                ));
            };

            self.bind_pattern(&param.pattern, val, true, span)?;
        }

        if let Some(kw_name) = kwargs_param_name {
            let mut rem = Vec::new();
            for (k, v) in kw {
                if !used_kw.contains(k.as_str()) {
                    map_set(&mut rem, k.clone(), v.clone());
                }
            }
            self.define_var(kw_name, Value::Map(rem), true);
        } else if kw.len() > used_kw.len() && user_fn.style == ClosureStyle::Python {
            for (k, _) in kw {
                if !used_kw.contains(k.as_str()) {
                    let fn_label = user_fn.name.as_deref().unwrap_or("<lambda>");
                    return Err(ScriptError::new(
                        "ARGUMENT_ERROR",
                        format!("Unexpected keyword argument `{k}` in call to `{fn_label}`"),
                        span.line,
                        span.col,
                    ));
                }
            }
        }

        Ok(())
    }

    // ---- Builtin Modules, Global Builtins, and Value Methods ----

    fn eval_module_call(
        &mut self,
        module: &str,
        method: &str,
        pos: &[Value],
        kw: &[(String, Value)],
        span: Span,
    ) -> ScriptResult<Value> {
        match module {
            "math" => eval_math_fn(method, pos, span),
            "console" => match method {
                "log" | "info" | "warn" | "error" | "debug" => {
                    self.emit_print(pos, kw);
                    Ok(Value::Null)
                }
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("`console.{method}` is not a function"),
                    span.line,
                    span.col,
                )),
            },
            "Array" => match method {
                "isArray" => Ok(Value::Bool(matches!(pos.first(), Some(Value::List(_))))),
                "from" => {
                    let src = pos.first().ok_or_else(|| {
                        ScriptError::new(
                            "ARGUMENT_ERROR",
                            "`Array.from` requires at least 1 argument",
                            span.line,
                            span.col,
                        )
                    })?;
                    let raw_items = match src {
                        Value::Map(_) => {
                            let n = src
                                .get("length")
                                .and_then(Value::as_f64)
                                .unwrap_or(0.0)
                                .max(0.0) as usize;
                            vec![Value::Null; n]
                        }
                        other => extract_iterable_items(other, false, span)?,
                    };
                    if let Some(map_fn) = pos.get(1) {
                        if !map_fn.is_null() {
                            let c = expect_closure(map_fn, "Array.from mapFn", span)?;
                            let mut mapped = Vec::with_capacity(raw_items.len());
                            for (i, item) in raw_items.into_iter().enumerate() {
                                let v = self.invoke_callback(&c, &[item, Value::Number(i as f64)], span)?;
                                mapped.push(v);
                            }
                            return Ok(Value::List(mapped));
                        }
                    }
                    Ok(Value::List(raw_items))
                }
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("`Array.{method}` is not supported"),
                    span.line,
                    span.col,
                )),
            },
            "Object" => match method {
                "keys" => {
                    let m = expect_map_arg(pos.first(), "Object.keys", span)?;
                    Ok(Value::List(
                        m.iter().map(|(k, _)| Value::Str(k.clone())).collect(),
                    ))
                }
                "values" => {
                    let m = expect_map_arg(pos.first(), "Object.values", span)?;
                    Ok(Value::List(m.iter().map(|(_, v)| v.clone()).collect()))
                }
                "entries" => {
                    let m = expect_map_arg(pos.first(), "Object.entries", span)?;
                    Ok(Value::List(
                        m.iter()
                            .map(|(k, v)| Value::List(vec![Value::Str(k.clone()), v.clone()]))
                            .collect(),
                    ))
                }
                "fromEntries" => {
                    let pairs = extract_iterable_items(
                        pos.first().unwrap_or(&Value::List(Vec::new())),
                        false,
                        span,
                    )?;
                    let mut out = Vec::with_capacity(pairs.len());
                    for p in pairs {
                        if let Value::List(kv) = p {
                            if kv.len() >= 2 {
                                map_set(&mut out, kv[0].to_string(), kv[1].clone());
                                continue;
                            }
                        }
                        return Err(ScriptError::new(
                            "TYPE_ERROR",
                            "`Object.fromEntries` expects `[key, value]` pairs",
                            span.line,
                            span.col,
                        ));
                    }
                    Ok(Value::Map(out))
                }
                "assign" => {
                    let mut out = Vec::new();
                    for src in pos {
                        if let Value::Map(entries) = src {
                            for (k, v) in entries {
                                map_set(&mut out, k.clone(), v.clone());
                            }
                        }
                    }
                    Ok(Value::Map(out))
                }
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("`Object.{method}` is not supported"),
                    span.line,
                    span.col,
                )),
            },
            "json" => match method {
                "stringify" | "dumps" => {
                    let target = pos.first().unwrap_or(&Value::Null);
                    let jv = target.to_json();
                    let indent = pos
                        .get(2)
                        .and_then(Value::as_usize)
                        .or_else(|| kw_lookup(kw, "indent").and_then(Value::as_usize));
                    let s = if let Some(spaces) = indent {
                        if spaces > 0 {
                            serde_json::to_string_pretty(&jv).unwrap_or_else(|_| "null".to_owned())
                        } else {
                            serde_json::to_string(&jv).unwrap_or_else(|_| "null".to_owned())
                        }
                    } else {
                        serde_json::to_string(&jv).unwrap_or_else(|_| "null".to_owned())
                    };
                    Ok(Value::Str(s))
                }
                "parse" | "loads" => {
                    let s = pos
                        .first()
                        .and_then(Value::as_str)
                        .ok_or_else(|| {
                            ScriptError::new(
                                "TYPE_ERROR",
                                "`JSON.parse` expects a JSON string",
                                span.line,
                                span.col,
                            )
                        })?;
                    let jv: serde_json::Value = serde_json::from_str(s).map_err(|e| {
                        ScriptError::new(
                            "JSON_PARSE_ERROR",
                            format!("Invalid JSON: {e}"),
                            span.line,
                            span.col,
                        )
                    })?;
                    Ok(Value::from_json(&jv))
                }
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("`JSON.{method}` is not supported"),
                    span.line,
                    span.col,
                )),
            },
            _ => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("Unknown module `{module}`"),
                span.line,
                span.col,
            )),
        }
    }

    fn emit_print(&mut self, pos: &[Value], kw: &[(String, Value)]) {
        let sep = kw_lookup(kw, "sep")
            .and_then(Value::as_str)
            .unwrap_or(" ");
        let line = pos
            .iter()
            .map(|v| v.to_string())
            .collect::<Vec<_>>()
            .join(sep);
        self.logs.push(line);
    }

    fn invoke_callback(
        &mut self,
        closure: &ClosureVal,
        full_args: &[Value],
        span: Span,
    ) -> ScriptResult<Value> {
        let slice = match &closure.kind {
            ClosureKind::User(u) if u.style == ClosureStyle::Python => {
                let has_rest = u.params.iter().any(|p| p.is_rest);
                if has_rest {
                    full_args
                } else {
                    let arity = u.params.iter().filter(|p| !p.is_kwargs).count();
                    &full_args[..arity.min(full_args.len())]
                }
            }
            ClosureKind::Builtin(_) => &full_args[..1.min(full_args.len())],
            _ => full_args,
        };
        self.invoke_closure(closure, slice, &[], &[], span)
    }

    fn eval_global_builtin(
        &mut self,
        name: &str,
        pos: &[Value],
        kw: &[(String, Value)],
        span: Span,
    ) -> ScriptResult<Value> {
        match name {
            "print" => {
                self.emit_print(pos, kw);
                Ok(Value::Null)
            }
            "range" => eval_range(pos, span),
            "len" => {
                let v = require_arg(pos, 0, "len", span)?;
                match v {
                    Value::List(l) => Ok(Value::Number(l.len() as f64)),
                    Value::Str(s) | Value::ObjectRef(s) => {
                        Ok(Value::Number(s.chars().count() as f64))
                    }
                    Value::Map(m) => Ok(Value::Number(m.len() as f64)),
                    other => Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("`len()` unsupported for {}", other.type_name()),
                        span.line,
                        span.col,
                    )),
                }
            }
            "sum" => {
                let iter_v = require_arg(pos, 0, "sum", span)?;
                let mut acc = pos.get(1).and_then(Value::as_f64).unwrap_or(0.0);
                for item in extract_iterable_items(iter_v, false, span)? {
                    let n = item.as_f64().ok_or_else(|| {
                        ScriptError::new(
                            "TYPE_ERROR",
                            format!("`sum()` expected numbers, got {}", item.type_name()),
                            span.line,
                            span.col,
                        )
                    })?;
                    acc += n;
                }
                Ok(Value::Number(acc))
            }
            "min" => eval_min_max(pos, false, span),
            "max" => eval_min_max(pos, true, span),
            "abs" => {
                let n = require_num_arg(pos, 0, "abs", span)?;
                Ok(Value::Number(n.abs()))
            }
            "round" => {
                let n = require_num_arg(pos, 0, "round", span)?;
                let ndigits = pos
                    .get(1)
                    .or_else(|| kw_lookup(kw, "ndigits"))
                    .and_then(Value::as_i64);
                match ndigits {
                    None | Some(0) => Ok(Value::Number(n.round())),
                    Some(d) => {
                        let factor = 10_f64.powi(d as i32);
                        Ok(Value::Number((n * factor).round() / factor))
                    }
                }
            }
            "int" | "parseInt" => {
                let v = require_arg(pos, 0, name, span)?;
                let radix = pos.get(1).and_then(Value::as_i64).unwrap_or(10) as u32;
                match v {
                    Value::Number(n) => Ok(Value::Number(n.trunc())),
                    Value::Bool(b) => Ok(Value::Number(if *b { 1.0 } else { 0.0 })),
                    Value::Str(s) | Value::ObjectRef(s) => {
                        let trimmed = s.trim();
                        let parsed: Option<f64> = if radix == 10 {
                            trimmed
                                .parse::<i64>()
                                .map(|i| i as f64)
                                .ok()
                                .or_else(|| trimmed.parse::<f64>().ok().map(|f| f.trunc()))
                        } else {
                            let clean = trimmed
                                .strip_prefix("0x")
                                .or_else(|| trimmed.strip_prefix("0X"))
                                .unwrap_or(trimmed);
                            i64::from_str_radix(clean, radix).ok().map(|i| i as f64)
                        };
                        parsed.map(Value::Number).ok_or_else(|| {
                            ScriptError::new(
                                "VALUE_ERROR",
                                format!("Cannot convert `{s}` to integer"),
                                span.line,
                                span.col,
                            )
                        })
                    }
                    other => Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("Cannot convert {} to integer", other.type_name()),
                        span.line,
                        span.col,
                    )),
                }
            }
            "float" | "parseFloat" | "Number" => {
                let v = match pos.first() {
                    Some(v) => v,
                    None => return Ok(Value::Number(0.0)),
                };
                match v {
                    Value::Number(n) => Ok(Value::Number(*n)),
                    Value::Bool(b) => Ok(Value::Number(if *b { 1.0 } else { 0.0 })),
                    Value::Null if name == "Number" => Ok(Value::Number(0.0)),
                    Value::Str(s) | Value::ObjectRef(s) => {
                        s.trim().parse::<f64>().map(Value::Number).map_err(|_| {
                            ScriptError::new(
                                "VALUE_ERROR",
                                format!("Cannot convert `{s}` to float"),
                                span.line,
                                span.col,
                            )
                        })
                    }
                    other => Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("Cannot convert {} to float", other.type_name()),
                        span.line,
                        span.col,
                    )),
                }
            }
            "str" | "String" => Ok(Value::Str(
                pos.first().map(|v| v.to_string()).unwrap_or_default(),
            )),
            "bool" | "Boolean" => Ok(Value::Bool(
                pos.first().map(Value::is_truthy).unwrap_or(false),
            )),
            "list" | "tuple" => match pos.first() {
                None => Ok(Value::List(Vec::new())),
                Some(v) => Ok(Value::List(extract_iterable_items(v, false, span)?)),
            },
            "dict" => {
                let mut out = Vec::new();
                if let Some(first) = pos.first() {
                    match first {
                        Value::Map(m) => out.extend(m.iter().cloned()),
                        other => {
                            for item in extract_iterable_items(other, false, span)? {
                                if let Value::List(pair) = item {
                                    if pair.len() == 2 {
                                        map_set(&mut out, pair[0].to_string(), pair[1].clone());
                                        continue;
                                    }
                                }
                                return Err(ScriptError::new(
                                    "VALUE_ERROR",
                                    "`dict()` iterable elements must be `[key, value]` pairs",
                                    span.line,
                                    span.col,
                                ));
                            }
                        }
                    }
                }
                for (k, v) in kw {
                    map_set(&mut out, k.clone(), v.clone());
                }
                Ok(Value::Map(out))
            }
            "enumerate" => {
                let iter_v = require_arg(pos, 0, "enumerate", span)?;
                let start = pos
                    .get(1)
                    .or_else(|| kw_lookup(kw, "start"))
                    .and_then(Value::as_i64)
                    .unwrap_or(0);
                let items = extract_iterable_items(iter_v, false, span)?;
                let out = items
                    .into_iter()
                    .enumerate()
                    .map(|(i, item)| {
                        Value::List(vec![Value::Number((start + i as i64) as f64), item])
                    })
                    .collect();
                Ok(Value::List(out))
            }
            "zip" => {
                if pos.is_empty() {
                    return Ok(Value::List(Vec::new()));
                }
                let mut cols = Vec::with_capacity(pos.len());
                let mut min_len = usize::MAX;
                for arg in pos {
                    let items = extract_iterable_items(arg, false, span)?;
                    min_len = min_len.min(items.len());
                    cols.push(items);
                }
                let mut out = Vec::with_capacity(min_len);
                for i in 0..min_len {
                    let row = cols.iter().map(|col| col[i].clone()).collect();
                    out.push(Value::List(row));
                }
                Ok(Value::List(out))
            }
            "reversed" => {
                let iter_v = require_arg(pos, 0, "reversed", span)?;
                let mut items = extract_iterable_items(iter_v, false, span)?;
                items.reverse();
                Ok(Value::List(items))
            }
            "sorted" => {
                let iter_v = require_arg(pos, 0, "sorted", span)?;
                let mut items = extract_iterable_items(iter_v, false, span)?;
                let rev = kw_lookup(kw, "reverse")
                    .map(Value::is_truthy)
                    .unwrap_or(false);
                items.sort_by(compare_values_for_sort);
                if rev {
                    items.reverse();
                }
                Ok(Value::List(items))
            }
            "any" => {
                let iter_v = require_arg(pos, 0, "any", span)?;
                let items = extract_iterable_items(iter_v, false, span)?;
                Ok(Value::Bool(items.iter().any(Value::is_truthy)))
            }
            "all" => {
                let iter_v = require_arg(pos, 0, "all", span)?;
                let items = extract_iterable_items(iter_v, false, span)?;
                Ok(Value::Bool(items.iter().all(Value::is_truthy)))
            }
            "type" => {
                let v = require_arg(pos, 0, "type", span)?;
                Ok(Value::Str(v.type_name().to_owned()))
            }
            "isinstance" => {
                let v = require_arg(pos, 0, "isinstance", span)?;
                let spec = require_arg(pos, 1, "isinstance", span)?;
                Ok(Value::Bool(matches_isinstance(v, spec)))
            }
            "Error" | "ValueError" | "TypeError" | "RuntimeError" | "Exception" => Ok(Value::Str(
                pos.first()
                    .map(ToString::to_string)
                    .unwrap_or_else(|| name.to_owned()),
            )),
            "isNaN" => {
                let b = pos
                    .first()
                    .and_then(Value::as_f64)
                    .map(|n| n.is_nan())
                    .unwrap_or(true);
                Ok(Value::Bool(b))
            }
            "isFinite" => {
                let b = pos
                    .first()
                    .and_then(Value::as_f64)
                    .map(|n| n.is_finite())
                    .unwrap_or(false);
                Ok(Value::Bool(b))
            }
            _ => Err(ScriptError::new(
                "UNDEFINED_VARIABLE",
                format!("Unknown builtin `{name}`"),
                span.line,
                span.col,
            )),
        }
    }

    fn eval_value_method(
        &mut self,
        recv: Value,
        method: &str,
        pos: &[Value],
        _kw: &[(String, Value)],
        span: Span,
    ) -> ScriptResult<Value> {
        match recv {
            Value::List(items) => match method {
                "map" => {
                    let cb = expect_closure(require_arg(pos, 0, "map", span)?, "map", span)?;
                    let list_snapshot = Value::List(items.clone());
                    let mut out = Vec::with_capacity(items.len());
                    for (i, item) in items.into_iter().enumerate() {
                        let v = self.invoke_callback(
                            &cb,
                            &[item, Value::Number(i as f64), list_snapshot.clone()],
                            span,
                        )?;
                        out.push(v);
                    }
                    Ok(Value::List(out))
                }
                "filter" => {
                    let cb = expect_closure(require_arg(pos, 0, "filter", span)?, "filter", span)?;
                    let list_snapshot = Value::List(items.clone());
                    let mut out = Vec::new();
                    for (i, item) in items.into_iter().enumerate() {
                        let keep = self.invoke_callback(
                            &cb,
                            &[item.clone(), Value::Number(i as f64), list_snapshot.clone()],
                            span,
                        )?;
                        if keep.is_truthy() {
                            out.push(item);
                        }
                    }
                    Ok(Value::List(out))
                }
                "reduce" => {
                    let cb = expect_closure(require_arg(pos, 0, "reduce", span)?, "reduce", span)?;
                    let list_snapshot = Value::List(items.clone());
                    let mut iter = items.into_iter().enumerate();
                    let mut acc = if let Some(init) = pos.get(1) {
                        init.clone()
                    } else {
                        iter.next()
                            .map(|(_, first)| first)
                            .ok_or_else(|| {
                                ScriptError::new(
                                    "TYPE_ERROR",
                                    "Reduce of empty list with no initial value",
                                    span.line,
                                    span.col,
                                )
                            })?
                    };
                    for (i, item) in iter {
                        acc = self.invoke_callback(
                            &cb,
                            &[acc, item, Value::Number(i as f64), list_snapshot.clone()],
                            span,
                        )?;
                    }
                    Ok(acc)
                }
                "forEach" => {
                    let cb =
                        expect_closure(require_arg(pos, 0, "forEach", span)?, "forEach", span)?;
                    let list_snapshot = Value::List(items.clone());
                    for (i, item) in items.into_iter().enumerate() {
                        let _ = self.invoke_callback(
                            &cb,
                            &[item, Value::Number(i as f64), list_snapshot.clone()],
                            span,
                        )?;
                    }
                    Ok(Value::Null)
                }
                "flatMap" => {
                    let cb =
                        expect_closure(require_arg(pos, 0, "flatMap", span)?, "flatMap", span)?;
                    let list_snapshot = Value::List(items.clone());
                    let mut out = Vec::new();
                    for (i, item) in items.into_iter().enumerate() {
                        let v = self.invoke_callback(
                            &cb,
                            &[item, Value::Number(i as f64), list_snapshot.clone()],
                            span,
                        )?;
                        match v {
                            Value::List(sub) => out.extend(sub),
                            other => out.push(other),
                        }
                    }
                    Ok(Value::List(out))
                }
                "flat" => {
                    let depth = pos.first().and_then(Value::as_usize).unwrap_or(1);
                    Ok(Value::List(flatten_list(&items, depth)))
                }
                "find" => {
                    let cb = expect_closure(require_arg(pos, 0, "find", span)?, "find", span)?;
                    let list_snapshot = Value::List(items.clone());
                    for (i, item) in items.into_iter().enumerate() {
                        if self
                            .invoke_callback(
                                &cb,
                                &[item.clone(), Value::Number(i as f64), list_snapshot.clone()],
                                span,
                            )?
                            .is_truthy()
                        {
                            return Ok(item);
                        }
                    }
                    Ok(Value::Null)
                }
                "findIndex" => {
                    let cb = expect_closure(
                        require_arg(pos, 0, "findIndex", span)?,
                        "findIndex",
                        span,
                    )?;
                    let list_snapshot = Value::List(items.clone());
                    for (i, item) in items.into_iter().enumerate() {
                        if self
                            .invoke_callback(
                                &cb,
                                &[item, Value::Number(i as f64), list_snapshot.clone()],
                                span,
                            )?
                            .is_truthy()
                        {
                            return Ok(Value::Number(i as f64));
                        }
                    }
                    Ok(Value::Number(-1.0))
                }
                "some" => {
                    let cb = expect_closure(require_arg(pos, 0, "some", span)?, "some", span)?;
                    let list_snapshot = Value::List(items.clone());
                    for (i, item) in items.into_iter().enumerate() {
                        if self
                            .invoke_callback(
                                &cb,
                                &[item, Value::Number(i as f64), list_snapshot.clone()],
                                span,
                            )?
                            .is_truthy()
                        {
                            return Ok(Value::Bool(true));
                        }
                    }
                    Ok(Value::Bool(false))
                }
                "every" => {
                    let cb = expect_closure(require_arg(pos, 0, "every", span)?, "every", span)?;
                    let list_snapshot = Value::List(items.clone());
                    for (i, item) in items.into_iter().enumerate() {
                        if !self
                            .invoke_callback(
                                &cb,
                                &[item, Value::Number(i as f64), list_snapshot.clone()],
                                span,
                            )?
                            .is_truthy()
                        {
                            return Ok(Value::Bool(false));
                        }
                    }
                    Ok(Value::Bool(true))
                }
                "slice" => {
                    let start = pos.first().and_then(Value::as_i64);
                    let end = pos.get(1).and_then(Value::as_i64);
                    eval_slice(Value::List(items), start, end, 1, span)
                }
                "concat" => {
                    let mut out = items;
                    for arg in pos {
                        match arg {
                            Value::List(more) => out.extend(more.iter().cloned()),
                            other => out.push(other.clone()),
                        }
                    }
                    Ok(Value::List(out))
                }
                "join" => {
                    let sep = pos.first().and_then(Value::as_str).unwrap_or(",");
                    let joined = items
                        .iter()
                        .map(|v| {
                            if v.is_null() {
                                String::new()
                            } else {
                                v.to_string()
                            }
                        })
                        .collect::<Vec<_>>()
                        .join(sep);
                    Ok(Value::Str(joined))
                }
                "includes" => {
                    let needle = pos.first().unwrap_or(&Value::Null);
                    Ok(Value::Bool(items.iter().any(|x| x == needle)))
                }
                "indexOf" | "index" => {
                    let needle = pos.first().unwrap_or(&Value::Null);
                    match items.iter().position(|x| x == needle) {
                        Some(idx) => Ok(Value::Number(idx as f64)),
                        None if method == "indexOf" => Ok(Value::Number(-1.0)),
                        None => Err(ScriptError::new(
                            "VALUE_ERROR",
                            format!("{needle} is not in list"),
                            span.line,
                            span.col,
                        )),
                    }
                }
                "copy" => Ok(Value::List(items)),
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("List has no method `{method}`"),
                    span.line,
                    span.col,
                )),
            },
            Value::Str(s) | Value::ObjectRef(s) => eval_string_method(&s, method, pos, span),
            Value::Map(entries) => match method {
                "keys" => Ok(Value::List(
                    entries.into_iter().map(|(k, _)| Value::Str(k)).collect(),
                )),
                "values" => Ok(Value::List(entries.into_iter().map(|(_, v)| v).collect())),
                "items" => Ok(Value::List(
                    entries
                        .into_iter()
                        .map(|(k, v)| Value::List(vec![Value::Str(k), v]))
                        .collect(),
                )),
                "get" => {
                    let key = require_arg(pos, 0, "dict.get", span)?.to_string();
                    let default = pos.get(1).cloned().unwrap_or(Value::Null);
                    Ok(entries
                        .into_iter()
                        .rev()
                        .find(|(k, _)| k == &key)
                        .map(|(_, v)| v)
                        .unwrap_or(default))
                }
                "copy" => Ok(Value::Map(entries)),
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("Dict/Object has no method `{method}`"),
                    span.line,
                    span.col,
                )),
            },
            Value::Number(n) => match method {
                "toFixed" => {
                    let digits = pos.first().and_then(Value::as_usize).unwrap_or(0).min(20);
                    Ok(Value::Str(format!("{:.prec$}", n, prec = digits)))
                }
                "toString" => Ok(Value::Str(Value::format_number(n))),
                _ => Err(ScriptError::new(
                    "ATTRIBUTE_ERROR",
                    format!("Number has no method `{method}`"),
                    span.line,
                    span.col,
                )),
            },
            other => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("Type {} has no method `{method}`", other.type_name()),
                span.line,
                span.col,
            )),
        }
    }
}

// ---- Standalone Helpers & Math Library ----

const MATH_CONSTANTS: &[(&str, f64)] = &[
    ("pi", std::f64::consts::PI),
    ("PI", std::f64::consts::PI),
    ("tau", std::f64::consts::TAU),
    ("TAU", std::f64::consts::TAU),
    ("e", std::f64::consts::E),
    ("E", std::f64::consts::E),
    ("inf", f64::INFINITY),
    ("SQRT2", std::f64::consts::SQRT_2),
    ("LN2", std::f64::consts::LN_2),
    ("LN10", std::f64::consts::LN_10),
];

const MATH_FUNCTIONS: &[&str] = &[
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "sqrt", "cbrt",
    "hypot", "abs", "fabs", "pow", "exp", "log", "log10", "log2", "floor", "ceil", "trunc",
    "round", "min", "max", "radians", "degrees", "sign", "copysign", "isfinite", "isnan",
    "isclose",
];

fn lookup_math_member(prop: &str) -> Option<Value> {
    for &(name, val) in MATH_CONSTANTS {
        if name == prop {
            return Some(Value::Number(val));
        }
    }
    if MATH_FUNCTIONS.contains(&prop) {
        return Some(Value::Closure(ClosureVal::builtin(format!("math.{prop}"))));
    }
    None
}

fn lookup_module_member(module: &str, prop: &str, span: Span) -> ScriptResult<Value> {
    match module {
        "math" => lookup_math_member(prop).ok_or_else(|| {
            ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("`math` has no member `{prop}`"),
                span.line,
                span.col,
            )
        }),
        "json" => match prop {
            "stringify" | "dumps" | "parse" | "loads" => Ok(Value::Closure(ClosureVal::builtin(
                format!("json.{prop}"),
            ))),
            _ => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("`JSON` has no member `{prop}`"),
                span.line,
                span.col,
            )),
        },
        "Array" => match prop {
            "isArray" | "from" => Ok(Value::Closure(ClosureVal::builtin(format!("Array.{prop}")))),
            _ => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("`Array` has no member `{prop}`"),
                span.line,
                span.col,
            )),
        },
        "Object" => match prop {
            "keys" | "values" | "entries" | "fromEntries" | "assign" => Ok(Value::Closure(
                ClosureVal::builtin(format!("Object.{prop}")),
            )),
            _ => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("`Object` has no member `{prop}`"),
                span.line,
                span.col,
            )),
        },
        "console" => match prop {
            "log" | "info" | "warn" | "error" | "debug" => Ok(Value::Closure(
                ClosureVal::builtin(format!("console.{prop}")),
            )),
            _ => Err(ScriptError::new(
                "ATTRIBUTE_ERROR",
                format!("`console` has no member `{prop}`"),
                span.line,
                span.col,
            )),
        },
        _ => Err(ScriptError::new(
            "ATTRIBUTE_ERROR",
            format!("Unknown module `{module}`"),
            span.line,
            span.col,
        )),
    }
}

fn eval_math_fn(name: &str, pos: &[Value], span: Span) -> ScriptResult<Value> {
    match name {
        "sin" => Ok(Value::Number(require_num_arg(pos, 0, "sin", span)?.sin())),
        "cos" => Ok(Value::Number(require_num_arg(pos, 0, "cos", span)?.cos())),
        "tan" => Ok(Value::Number(require_num_arg(pos, 0, "tan", span)?.tan())),
        "asin" => Ok(Value::Number(require_num_arg(pos, 0, "asin", span)?.asin())),
        "acos" => Ok(Value::Number(require_num_arg(pos, 0, "acos", span)?.acos())),
        "atan" => Ok(Value::Number(require_num_arg(pos, 0, "atan", span)?.atan())),
        "atan2" => {
            let y = require_num_arg(pos, 0, "atan2", span)?;
            let x = require_num_arg(pos, 1, "atan2", span)?;
            Ok(Value::Number(y.atan2(x)))
        }
        "sinh" => Ok(Value::Number(require_num_arg(pos, 0, "sinh", span)?.sinh())),
        "cosh" => Ok(Value::Number(require_num_arg(pos, 0, "cosh", span)?.cosh())),
        "tanh" => Ok(Value::Number(require_num_arg(pos, 0, "tanh", span)?.tanh())),
        "sqrt" => Ok(Value::Number(require_num_arg(pos, 0, "sqrt", span)?.sqrt())),
        "cbrt" => Ok(Value::Number(require_num_arg(pos, 0, "cbrt", span)?.cbrt())),
        "hypot" => {
            let mut sum_sq = 0.0;
            for (i, _) in pos.iter().enumerate() {
                let x = require_num_arg(pos, i, "hypot", span)?;
                sum_sq += x * x;
            }
            Ok(Value::Number(sum_sq.sqrt()))
        }
        "abs" | "fabs" => Ok(Value::Number(require_num_arg(pos, 0, name, span)?.abs())),
        "pow" => {
            let x = require_num_arg(pos, 0, "pow", span)?;
            let y = require_num_arg(pos, 1, "pow", span)?;
            Ok(Value::Number(x.powf(y)))
        }
        "exp" => Ok(Value::Number(require_num_arg(pos, 0, "exp", span)?.exp())),
        "log" => {
            let x = require_num_arg(pos, 0, "log", span)?;
            if let Some(base_v) = pos.get(1) {
                let base = base_v.as_f64().ok_or_else(|| {
                    ScriptError::new(
                        "TYPE_ERROR",
                        "`math.log` base must be a number",
                        span.line,
                        span.col,
                    )
                })?;
                Ok(Value::Number(x.log(base)))
            } else {
                Ok(Value::Number(x.ln()))
            }
        }
        "log10" => Ok(Value::Number(
            require_num_arg(pos, 0, "log10", span)?.log10(),
        )),
        "log2" => Ok(Value::Number(require_num_arg(pos, 0, "log2", span)?.log2())),
        "floor" => Ok(Value::Number(
            require_num_arg(pos, 0, "floor", span)?.floor(),
        )),
        "ceil" => Ok(Value::Number(require_num_arg(pos, 0, "ceil", span)?.ceil())),
        "trunc" => Ok(Value::Number(
            require_num_arg(pos, 0, "trunc", span)?.trunc(),
        )),
        "round" => {
            let x = require_num_arg(pos, 0, "round", span)?;
            Ok(Value::Number((x + 0.5).floor()))
        }
        "min" => eval_min_max(pos, false, span),
        "max" => eval_min_max(pos, true, span),
        "radians" => Ok(Value::Number(
            require_num_arg(pos, 0, "radians", span)?.to_radians(),
        )),
        "degrees" => Ok(Value::Number(
            require_num_arg(pos, 0, "degrees", span)?.to_degrees(),
        )),
        "sign" => {
            let x = require_num_arg(pos, 0, "sign", span)?;
            let s = if x.is_nan() {
                f64::NAN
            } else if x == 0.0 {
                0.0
            } else if x > 0.0 {
                1.0
            } else {
                -1.0
            };
            Ok(Value::Number(s))
        }
        "copysign" => {
            let x = require_num_arg(pos, 0, "copysign", span)?;
            let y = require_num_arg(pos, 1, "copysign", span)?;
            Ok(Value::Number(x.copysign(y)))
        }
        "isfinite" => Ok(Value::Bool(
            require_num_arg(pos, 0, "isfinite", span)?.is_finite(),
        )),
        "isnan" => Ok(Value::Bool(
            require_num_arg(pos, 0, "isnan", span)?.is_nan(),
        )),
        "isclose" => {
            let a = require_num_arg(pos, 0, "isclose", span)?;
            let b = require_num_arg(pos, 1, "isclose", span)?;
            let rel = pos.get(2).and_then(Value::as_f64).unwrap_or(1e-9);
            let abs_tol = pos.get(3).and_then(Value::as_f64).unwrap_or(0.0);
            Ok(Value::Bool(
                (a - b).abs() <= abs_tol.max(rel * a.abs().max(b.abs())),
            ))
        }
        _ => Err(ScriptError::new(
            "ATTRIBUTE_ERROR",
            format!("Unknown math function `{name}`"),
            span.line,
            span.col,
        )),
    }
}

fn is_global_builtin_fn(name: &str) -> bool {
    matches!(
        name,
        "range"
            | "len"
            | "sum"
            | "min"
            | "max"
            | "abs"
            | "round"
            | "int"
            | "float"
            | "str"
            | "bool"
            | "list"
            | "dict"
            | "tuple"
            | "enumerate"
            | "zip"
            | "reversed"
            | "sorted"
            | "any"
            | "all"
            | "type"
            | "isinstance"
            | "Error"
            | "ValueError"
            | "TypeError"
            | "RuntimeError"
            | "Exception"
            | "print"
            | "parseInt"
            | "parseFloat"
            | "Number"
            | "String"
            | "Boolean"
            | "isNaN"
            | "isFinite"
    )
}

fn is_mutating_method_name(prop: &str) -> bool {
    matches!(
        prop,
        "push"
            | "append"
            | "pop"
            | "extend"
            | "insert"
            | "reverse"
            | "clear"
            | "shift"
            | "unshift"
            | "splice"
            | "sort"
            | "update"
    )
}

fn apply_mutating_method(
    target: &mut Value,
    method: &str,
    pos: &[Value],
    kw: &[(String, Value)],
    span: Span,
) -> ScriptResult<Option<Value>> {
    match target {
        Value::List(items) => match method {
            "push" => {
                items.extend(pos.iter().cloned());
                Ok(Some(Value::Number(items.len() as f64)))
            }
            "append" => {
                let v = require_arg(pos, 0, "append", span)?;
                items.push(v.clone());
                Ok(Some(Value::Null))
            }
            "pop" => {
                if items.is_empty() {
                    return Err(ScriptError::new(
                        "INDEX_OUT_OF_BOUNDS",
                        "Cannot `pop` from empty list",
                        span.line,
                        span.col,
                    ));
                }
                if let Some(idx_v) = pos.first() {
                    let i = expect_int(idx_v, "pop index", span)?;
                    let len = items.len() as i64;
                    let actual = if i < 0 { len + i } else { i };
                    if actual < 0 || actual >= len {
                        return Err(ScriptError::new(
                            "INDEX_OUT_OF_BOUNDS",
                            format!("`pop` index {i} out of bounds for length {len}"),
                            span.line,
                            span.col,
                        ));
                    }
                    Ok(Some(items.remove(actual as usize)))
                } else {
                    Ok(Some(items.pop().unwrap()))
                }
            }
            "extend" => {
                let iter_v = require_arg(pos, 0, "extend", span)?;
                let more = extract_iterable_items(iter_v, false, span)?;
                items.extend(more);
                Ok(Some(Value::Null))
            }
            "insert" => {
                let idx = expect_int(require_arg(pos, 0, "insert", span)?, "insert index", span)?;
                let val = require_arg(pos, 1, "insert", span)?.clone();
                let len = items.len() as i64;
                let clamped = if idx < 0 {
                    (len + idx).max(0) as usize
                } else {
                    (idx as usize).min(items.len())
                };
                items.insert(clamped, val);
                Ok(Some(Value::Null))
            }
            "reverse" => {
                items.reverse();
                Ok(Some(Value::List(items.clone())))
            }
            "clear" => {
                items.clear();
                Ok(Some(Value::Null))
            }
            "shift" => {
                if items.is_empty() {
                    Ok(Some(Value::Null))
                } else {
                    Ok(Some(items.remove(0)))
                }
            }
            "unshift" => {
                for (i, v) in pos.iter().enumerate() {
                    items.insert(i, v.clone());
                }
                Ok(Some(Value::Number(items.len() as f64)))
            }
            "splice" => {
                let len = items.len() as i64;
                let raw_start = pos.first().and_then(Value::as_i64).unwrap_or(0);
                let start = if raw_start < 0 {
                    (len + raw_start).max(0) as usize
                } else {
                    (raw_start as usize).min(items.len())
                };
                let del_count = pos
                    .get(1)
                    .and_then(Value::as_i64)
                    .map(|c| c.max(0) as usize)
                    .unwrap_or(items.len() - start)
                    .min(items.len() - start);
                let replacement = if pos.len() > 2 { &pos[2..] } else { &[] };
                let removed: Vec<Value> =
                    items.splice(start..start + del_count, replacement.iter().cloned()).collect();
                Ok(Some(Value::List(removed)))
            }
            "sort" => {
                let rev = kw_lookup(kw, "reverse")
                    .map(Value::is_truthy)
                    .unwrap_or(false);
                items.sort_by(compare_values_for_sort);
                if rev {
                    items.reverse();
                }
                Ok(Some(Value::List(items.clone())))
            }
            _ => Ok(None),
        },
        Value::Map(entries) => match method {
            "pop" => {
                let key = require_arg(pos, 0, "dict.pop", span)?.to_string();
                if let Some(idx) = entries.iter().rposition(|(k, _)| k == &key) {
                    let (_, val) = entries.remove(idx);
                    Ok(Some(val))
                } else if let Some(def) = pos.get(1) {
                    Ok(Some(def.clone()))
                } else {
                    Err(ScriptError::new(
                        "KEY_ERROR",
                        format!("Key `{key}` not found in dict"),
                        span.line,
                        span.col,
                    ))
                }
            }
            "update" => {
                if let Some(Value::Map(other)) = pos.first() {
                    for (k, v) in other {
                        map_set(entries, k.clone(), v.clone());
                    }
                }
                for (k, v) in kw {
                    map_set(entries, k.clone(), v.clone());
                }
                Ok(Some(Value::Null))
            }
            "clear" => {
                entries.clear();
                Ok(Some(Value::Null))
            }
            _ => Ok(None),
        },
        _ => Ok(None),
    }
}

fn eval_string_method(
    s: &str,
    method: &str,
    pos: &[Value],
    span: Span,
) -> ScriptResult<Value> {
    match method {
        "join" => {
            let iter_v = require_arg(pos, 0, "str.join", span)?;
            let items = extract_iterable_items(iter_v, false, span)?;
            let joined = items
                .iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>()
                .join(s);
            Ok(Value::Str(joined))
        }
        "slice" | "substring" => {
            let start = pos.first().and_then(Value::as_i64);
            let end = pos.get(1).and_then(Value::as_i64);
            eval_slice(Value::Str(s.to_owned()), start, end, 1, span)
        }
        "split" => {
            let parts: Vec<Value> = match pos.first().and_then(Value::as_str) {
                None => s.split_whitespace().map(|p| Value::Str(p.to_owned())).collect(),
                Some("") => s.chars().map(|c| Value::Str(c.to_string())).collect(),
                Some(sep) => s.split(sep).map(|p| Value::Str(p.to_owned())).collect(),
            };
            Ok(Value::List(parts))
        }
        "trim" | "strip" => Ok(Value::Str(s.trim().to_owned())),
        "toLowerCase" | "lower" => Ok(Value::Str(s.to_lowercase())),
        "toUpperCase" | "upper" => Ok(Value::Str(s.to_uppercase())),
        "startsWith" | "startswith" => {
            let pfx = require_arg(pos, 0, method, span)?.as_str().unwrap_or("");
            Ok(Value::Bool(s.starts_with(pfx)))
        }
        "endsWith" | "endswith" => {
            let sfx = require_arg(pos, 0, method, span)?.as_str().unwrap_or("");
            Ok(Value::Bool(s.ends_with(sfx)))
        }
        "includes" => {
            let sub = require_arg(pos, 0, "includes", span)?.as_str().unwrap_or("");
            Ok(Value::Bool(s.contains(sub)))
        }
        "replace" => {
            let from = require_arg(pos, 0, "replace", span)?.to_string();
            let to = require_arg(pos, 1, "replace", span)?.to_string();
            Ok(Value::Str(s.replace(&from, &to)))
        }
        "concat" => {
            let mut out = s.to_owned();
            for arg in pos {
                out.push_str(&arg.to_string());
            }
            Ok(Value::Str(out))
        }
        "repeat" => {
            let n = pos.first().and_then(Value::as_usize).unwrap_or(0);
            Ok(Value::Str(s.repeat(n)))
        }
        _ => Err(ScriptError::new(
            "ATTRIBUTE_ERROR",
            format!("String has no method `{method}`"),
            span.line,
            span.col,
        )),
    }
}

fn eval_range(pos: &[Value], span: Span) -> ScriptResult<Value> {
    let (start, stop, step) = match pos.len() {
        1 => (0i64, expect_int(&pos[0], "range stop", span)?, 1i64),
        2 => (
            expect_int(&pos[0], "range start", span)?,
            expect_int(&pos[1], "range stop", span)?,
            1i64,
        ),
        3 => (
            expect_int(&pos[0], "range start", span)?,
            expect_int(&pos[1], "range stop", span)?,
            expect_int(&pos[2], "range step", span)?,
        ),
        _ => {
            return Err(ScriptError::new(
                "ARGUMENT_ERROR",
                "`range()` expects 1, 2, or 3 arguments",
                span.line,
                span.col,
            ));
        }
    };
    if step == 0 {
        return Err(ScriptError::new(
            "VALUE_ERROR",
            "`range()` step argument must not be zero",
            span.line,
            span.col,
        ));
    }
    let mut out = Vec::new();
    let mut cur = start;
    if step > 0 {
        while cur < stop {
            out.push(Value::Number(cur as f64));
            cur += step;
        }
    } else {
        while cur > stop {
            out.push(Value::Number(cur as f64));
            cur += step;
        }
    }
    Ok(Value::List(out))
}

fn eval_min_max(pos: &[Value], is_max: bool, span: Span) -> ScriptResult<Value> {
    let fn_name = if is_max { "max" } else { "min" };
    let candidates: Vec<Value> = if pos.len() == 1 && matches!(pos[0], Value::List(_)) {
        extract_iterable_items(&pos[0], false, span)?
    } else {
        pos.to_vec()
    };
    if candidates.is_empty() {
        return Err(ScriptError::new(
            "VALUE_ERROR",
            format!("`{fn_name}()` argument is an empty sequence"),
            span.line,
            span.col,
        ));
    }
    let mut best = require_num_val(&candidates[0], fn_name, span)?;
    for item in &candidates[1..] {
        let n = require_num_val(item, fn_name, span)?;
        if is_max {
            if n > best || best.is_nan() {
                best = n;
            }
        } else if n < best || best.is_nan() {
            best = n;
        }
    }
    Ok(Value::Number(best))
}

fn eval_slice(
    obj: Value,
    start: Option<i64>,
    end: Option<i64>,
    step: i64,
    span: Span,
) -> ScriptResult<Value> {
    if step == 0 {
        return Err(ScriptError::new(
            "VALUE_ERROR",
            "Slice step cannot be zero",
            span.line,
            span.col,
        ));
    }
    match obj {
        Value::List(items) => {
            let indices = compute_slice_indices(items.len() as i64, start, end, step);
            Ok(Value::List(
                indices.into_iter().map(|i| items[i].clone()).collect(),
            ))
        }
        Value::Str(s) | Value::ObjectRef(s) => {
            let chars: Vec<char> = s.chars().collect();
            let indices = compute_slice_indices(chars.len() as i64, start, end, step);
            Ok(Value::Str(indices.into_iter().map(|i| chars[i]).collect()))
        }
        other => Err(ScriptError::new(
            "TYPE_ERROR",
            format!("Cannot slice {}", other.type_name()),
            span.line,
            span.col,
        )),
    }
}

fn compute_slice_indices(len: i64, start: Option<i64>, end: Option<i64>, step: i64) -> Vec<usize> {
    let mut out = Vec::new();
    if step > 0 {
        let s = start
            .map(|v| if v < 0 { (len + v).max(0) } else { v.min(len) })
            .unwrap_or(0);
        let e = end
            .map(|v| if v < 0 { (len + v).max(0) } else { v.min(len) })
            .unwrap_or(len);
        let mut i = s;
        while i < e {
            out.push(i as usize);
            i += step;
        }
    } else {
        let s = start
            .map(|v| {
                if v < 0 {
                    (len + v).max(-1)
                } else {
                    v.min(len - 1)
                }
            })
            .unwrap_or(len - 1);
        let e = end
            .map(|v| {
                if v < 0 {
                    (len + v).max(-1)
                } else {
                    v.min(len - 1)
                }
            })
            .unwrap_or(-1);
        let mut i = s;
        while i > e {
            if i >= 0 && i < len {
                out.push(i as usize);
            }
            i += step;
        }
    }
    out
}

fn eval_cmp_op(op: CmpOp, lhs: &Value, rhs: &Value, span: Span) -> ScriptResult<bool> {
    match op {
        CmpOp::Eq | CmpOp::StrictEq => Ok(lhs == rhs),
        CmpOp::NotEq | CmpOp::StrictNotEq => Ok(lhs != rhs),
        CmpOp::Is => Ok(lhs == rhs),
        CmpOp::IsNot => Ok(lhs != rhs),
        CmpOp::In | CmpOp::NotIn => {
            let found = match rhs {
                Value::List(items) => items.iter().any(|x| x == lhs),
                Value::Map(entries) => {
                    let k = lhs.to_string();
                    entries.iter().any(|(ek, _)| ek == &k)
                }
                Value::Str(hay) | Value::ObjectRef(hay) => {
                    let needle = lhs.as_str().ok_or_else(|| {
                        ScriptError::new(
                            "TYPE_ERROR",
                            "`in <string>` requires string left operand",
                            span.line,
                            span.col,
                        )
                    })?;
                    hay.contains(needle)
                }
                other => {
                    return Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("Argument of type {} is not iterable for `in`", other.type_name()),
                        span.line,
                        span.col,
                    ));
                }
            };
            Ok(if matches!(op, CmpOp::In) {
                found
            } else {
                !found
            })
        }
        CmpOp::Lt | CmpOp::LtEq | CmpOp::Gt | CmpOp::GtEq => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(match op {
                CmpOp::Lt => a < b,
                CmpOp::LtEq => a <= b,
                CmpOp::Gt => a > b,
                CmpOp::GtEq => a >= b,
                _ => unreachable!(),
            }),
            (Value::Str(a) | Value::ObjectRef(a), Value::Str(b) | Value::ObjectRef(b)) => {
                Ok(match op {
                    CmpOp::Lt => a < b,
                    CmpOp::LtEq => a <= b,
                    CmpOp::Gt => a > b,
                    CmpOp::GtEq => a >= b,
                    _ => unreachable!(),
                })
            }
            _ => Err(ScriptError::new(
                "TYPE_ERROR",
                format!(
                    "Cannot order-compare {} and {}",
                    lhs.type_name(),
                    rhs.type_name()
                ),
                span.line,
                span.col,
            )),
        },
    }
}

fn descend_mut_value<'a>(
    mut cur: &'a mut Value,
    segs: &[PathSeg],
    create_final_key: bool,
    span: Span,
) -> ScriptResult<&'a mut Value> {
    for (idx, seg) in segs.iter().enumerate() {
        let is_last = idx + 1 == segs.len();
        match seg {
            PathSeg::Index(i, idx_span) => match cur {
                Value::List(items) => {
                    let len = items.len() as i64;
                    let actual = if *i < 0 { len + *i } else { *i };
                    if actual < 0 || actual >= len {
                        return Err(ScriptError::new(
                            "INDEX_OUT_OF_BOUNDS",
                            format!("List index {i} out of bounds for length {len}"),
                            idx_span.line,
                            idx_span.col,
                        ));
                    }
                    cur = &mut items[actual as usize];
                }
                Value::Map(entries) => {
                    let key = i.to_string();
                    cur = get_or_insert_map_mut(entries, key, is_last && create_final_key, *idx_span)?;
                }
                other => {
                    return Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("Cannot index into {}", other.type_name()),
                        span.line,
                        span.col,
                    ));
                }
            },
            PathSeg::Key(key) => match cur {
                Value::Map(entries) => {
                    cur = get_or_insert_map_mut(entries, key.clone(), is_last && create_final_key, span)?;
                }
                other => {
                    return Err(ScriptError::new(
                        "TYPE_ERROR",
                        format!("Cannot access property `{key}` on {}", other.type_name()),
                        span.line,
                        span.col,
                    ));
                }
            },
        }
    }
    Ok(cur)
}

fn get_or_insert_map_mut<'a>(
    entries: &'a mut Vec<(String, Value)>,
    key: String,
    allow_insert: bool,
    span: Span,
) -> ScriptResult<&'a mut Value> {
    if let Some(pos) = entries.iter().rposition(|(k, _)| k == &key) {
        return Ok(&mut entries[pos].1);
    }
    if allow_insert {
        entries.push((key, Value::Null));
        let last = entries.len() - 1;
        Ok(&mut entries[last].1)
    } else {
        Err(ScriptError::new(
            "KEY_ERROR",
            format!("Key `{key}` not found"),
            span.line,
            span.col,
        ))
    }
}

fn map_set(entries: &mut Vec<(String, Value)>, key: String, val: Value) {
    if let Some((_, slot)) = entries.iter_mut().find(|(k, _)| k == &key) {
        *slot = val;
    } else {
        entries.push((key, val));
    }
}

fn extract_iterable_items(val: &Value, keys_only: bool, span: Span) -> ScriptResult<Vec<Value>> {
    match val {
        Value::List(items) => {
            if keys_only {
                Ok((0..items.len())
                    .map(|i| Value::Str(i.to_string()))
                    .collect())
            } else {
                Ok(items.clone())
            }
        }
        Value::Str(s) => {
            if keys_only {
                Ok((0..s.chars().count())
                    .map(|i| Value::Str(i.to_string()))
                    .collect())
            } else {
                Ok(s.chars().map(|c| Value::Str(c.to_string())).collect())
            }
        }
        Value::Map(entries) => Ok(entries.iter().map(|(k, _)| Value::Str(k.clone())).collect()),
        other => Err(ScriptError::new(
            "TYPE_ERROR",
            format!("Value of type {} is not iterable", other.type_name()),
            span.line,
            span.col,
        )),
    }
}

fn format_interpolated_value(val: &Value, spec: Option<&str>) -> String {
    let Some(raw_spec) = spec else {
        return val.to_string();
    };
    let s = raw_spec.trim();
    if s.is_empty() {
        return val.to_string();
    }
    if s == "!r" {
        return match val {
            Value::Str(st) | Value::ObjectRef(st) => format!("\"{st}\""),
            other => other.to_string(),
        };
    }
    if let Some(num) = val.as_f64() {
        if let Some(before_f) = s.strip_suffix('f') {
            if let Some((_, prec_str)) = before_f.split_once('.') {
                if let Ok(prec) = prec_str.parse::<usize>() {
                    return format!("{:.prec$}", num, prec = prec);
                }
            }
        }
        if let Some(before_d) = s.strip_suffix('d') {
            let iv = num.trunc() as i64;
            if let Some(width_str) = before_d.strip_prefix('0') {
                if let Ok(width) = width_str.parse::<usize>() {
                    return format!("{:0width$}", iv, width = width);
                }
            } else if let Ok(width) = before_d.parse::<usize>() {
                return format!("{:width$}", iv, width = width);
            }
            return format!("{iv}");
        }
    }
    val.to_string()
}

fn refresh_escaped_closure(val: &mut Value, popped_id: u64, vars: &BTreeMap<String, Value>) {
    match val {
        Value::Closure(c) => {
            if c.parent_scopes.contains(&popped_id) {
                for (k, v) in vars {
                    c.captured.insert(k.clone(), v.clone());
                }
            }
        }
        Value::List(items) => {
            for item in items {
                refresh_escaped_closure(item, popped_id, vars);
            }
        }
        Value::Map(entries) => {
            for (_, v) in entries {
                refresh_escaped_closure(v, popped_id, vars);
            }
        }
        _ => {}
    }
}

fn flatten_list(items: &[Value], depth: usize) -> Vec<Value> {
    if depth == 0 {
        return items.to_vec();
    }
    let mut out = Vec::new();
    for item in items {
        match item {
            Value::List(sub) => out.extend(flatten_list(sub, depth - 1)),
            other => out.push(other.clone()),
        }
    }
    out
}

fn compare_values_for_sort(a: &Value, b: &Value) -> std::cmp::Ordering {
    match (a, b) {
        (Value::Number(na), Value::Number(nb)) => {
            na.partial_cmp(nb).unwrap_or(std::cmp::Ordering::Equal)
        }
        (Value::Str(sa) | Value::ObjectRef(sa), Value::Str(sb) | Value::ObjectRef(sb)) => {
            sa.cmp(sb)
        }
        _ => a.to_string().cmp(&b.to_string()),
    }
}

fn kw_lookup<'a>(kw: &'a [(String, Value)], key: &str) -> Option<&'a Value> {
    kw.iter().rev().find(|(k, _)| k == key).map(|(_, v)| v)
}

fn require_arg<'a>(
    pos: &'a [Value],
    idx: usize,
    fn_name: &str,
    span: Span,
) -> ScriptResult<&'a Value> {
    pos.get(idx).ok_or_else(|| {
        ScriptError::new(
            "ARGUMENT_ERROR",
            format!("`{fn_name}` missing required argument {}", idx + 1),
            span.line,
            span.col,
        )
    })
}

fn require_num_arg(pos: &[Value], idx: usize, fn_name: &str, span: Span) -> ScriptResult<f64> {
    let v = require_arg(pos, idx, fn_name, span)?;
    require_num_val(v, fn_name, span)
}

fn require_num_val(v: &Value, fn_name: &str, span: Span) -> ScriptResult<f64> {
    v.as_f64().ok_or_else(|| {
        ScriptError::new(
            "TYPE_ERROR",
            format!("`{fn_name}` expected a number, got {}", v.type_name()),
            span.line,
            span.col,
        )
    })
}

fn expect_number_pair(
    lhs: &Value,
    rhs: &Value,
    op_str: &str,
    span: Span,
) -> ScriptResult<(f64, f64)> {
    match (lhs.as_f64(), rhs.as_f64()) {
        (Some(a), Some(b)) => Ok((a, b)),
        _ => Err(ScriptError::new(
            "TYPE_ERROR",
            format!(
                "Operator `{op_str}` expects numbers, got {} and {}",
                lhs.type_name(),
                rhs.type_name()
            ),
            span.line,
            span.col,
        )),
    }
}

fn expect_int(v: &Value, context: &str, span: Span) -> ScriptResult<i64> {
    v.as_i64().ok_or_else(|| {
        ScriptError::new(
            "TYPE_ERROR",
            format!("Expected integer for {context}, got {v}"),
            span.line,
            span.col,
        )
    })
}

fn expect_closure(v: &Value, context: &str, span: Span) -> ScriptResult<ClosureVal> {
    match v {
        Value::Closure(c) => Ok(c.clone()),
        other => Err(ScriptError::new(
            "TYPE_ERROR",
            format!("`{context}` expected a function callback, got {}", other.type_name()),
            span.line,
            span.col,
        )),
    }
}

fn expect_map_arg<'a>(
    v: Option<&'a Value>,
    fn_name: &str,
    span: Span,
) -> ScriptResult<&'a [(String, Value)]> {
    match v {
        Some(Value::Map(m)) => Ok(m.as_slice()),
        Some(other) => Err(ScriptError::new(
            "TYPE_ERROR",
            format!("`{fn_name}` expected an object/dict, got {}", other.type_name()),
            span.line,
            span.col,
        )),
        None => Err(ScriptError::new(
            "ARGUMENT_ERROR",
            format!("`{fn_name}` requires 1 argument"),
            span.line,
            span.col,
        )),
    }
}

fn matches_isinstance(val: &Value, spec: &Value) -> bool {
    match spec {
        Value::List(types) => types.iter().any(|t| matches_isinstance(val, t)),
        Value::Closure(c) => match &c.kind {
            ClosureKind::Builtin(name) => match name.as_str() {
                "list" | "tuple" => matches!(val, Value::List(_)),
                "dict" => matches!(val, Value::Map(_)),
                "str" | "String" => matches!(val, Value::Str(_) | Value::ObjectRef(_)),
                "bool" | "Boolean" => matches!(val, Value::Bool(_)),
                "int" => val.as_i64().is_some(),
                "float" | "Number" => matches!(val, Value::Number(_)),
                _ => false,
            },
            _ => false,
        },
        Value::Str(type_name) => val.type_name() == type_name.as_str(),
        _ => false,
    }
}
