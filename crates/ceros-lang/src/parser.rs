use std::collections::BTreeSet;

use crate::eval::ScriptError;
use crate::lexer::{Lexer, Span, TemplatePart, Token, TokenKind};
use crate::value::ClosureStyle;

#[derive(Debug, Clone)]
pub enum BindPattern {
    Ident(String),
    Array(Vec<ArrayPatternElem>),
    Object(Vec<ObjectPatternField>),
}

#[derive(Debug, Clone)]
pub enum ArrayPatternElem {
    Elem {
        pattern: BindPattern,
        default: Option<Expr>,
    },
    Rest(String),
    Hole,
}

#[derive(Debug, Clone)]
pub struct ObjectPatternField {
    pub key: String,
    pub target: BindPattern,
    pub default: Option<Expr>,
}

#[derive(Debug, Clone)]
pub enum AssignTarget {
    Ident(String),
    Index { object: Box<Expr>, index: Box<Expr> },
    Member { object: Box<Expr>, prop: String },
    Destructure(BindPattern),
}

#[derive(Debug, Clone)]
pub struct FnParam {
    pub pattern: BindPattern,
    pub default: Option<Expr>,
    pub is_rest: bool,
    pub is_kwargs: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AugOp {
    Add,
    Sub,
    Mul,
    Div,
    FloorDiv,
    Rem,
    Pow,
}

#[derive(Debug, Clone)]
pub enum ImportStmt {
    ImportRs { alias: String },
    FromRsWildcard,
    FromRsItems(Vec<(String, String)>),
    ImportMath { alias: String },
    FromMathWildcard,
    FromMathItems(Vec<(String, String)>),
    ImportJson { alias: String },
    Noop,
}

#[derive(Debug, Clone)]
pub struct Stmt {
    pub kind: StmtKind,
    pub span: Span,
}

#[derive(Debug, Clone)]
pub enum StmtKind {
    Expr(Expr),
    VarDecl {
        decls: Vec<(BindPattern, Option<Expr>)>,
    },
    Assign {
        targets: Vec<AssignTarget>,
        value: Expr,
    },
    AugAssign {
        target: AssignTarget,
        op: AugOp,
        value: Expr,
    },
    If {
        cond: Expr,
        then_body: Vec<Stmt>,
        else_body: Vec<Stmt>,
    },
    ForIn {
        pattern: BindPattern,
        iter: Expr,
        is_keys_only: bool,
        body: Vec<Stmt>,
    },
    ForC {
        init: Option<Box<Stmt>>,
        cond: Option<Expr>,
        update: Vec<Stmt>,
        body: Vec<Stmt>,
    },
    While {
        cond: Expr,
        body: Vec<Stmt>,
    },
    FnDef {
        name: String,
        params: Vec<FnParam>,
        body: Vec<Stmt>,
        style: ClosureStyle,
    },
    Return(Option<Expr>),
    Break,
    Continue,
    Pass,
    Global(Vec<String>),
    Block(Vec<Stmt>),
    Import(ImportStmt),
    Try {
        try_body: Vec<Stmt>,
        err_var: Option<String>,
        catch_body: Vec<Stmt>,
        finally_body: Vec<Stmt>,
    },
    Throw(Expr),
}

#[derive(Debug, Clone)]
pub enum TemplateNode {
    Literal(String),
    Formatted {
        expr: Expr,
        format_spec: Option<String>,
    },
}

#[derive(Debug, Clone)]
pub enum ListElem {
    Item(Expr),
    Spread(Expr),
}

#[derive(Debug, Clone)]
pub struct CompClause {
    pub pattern: BindPattern,
    pub iter: Expr,
    pub filters: Vec<Expr>,
}

#[derive(Debug, Clone)]
pub enum MapKey {
    Static(String),
    Computed(Expr),
}

#[derive(Debug, Clone)]
pub enum MapEntry {
    Pair(MapKey, Expr),
    Spread(Expr),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnaryOp {
    Neg,
    Pos,
    Not,
    BitNot,
    TypeOf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UpdateOp {
    Inc,
    Dec,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    FloorDiv,
    Rem,
    Pow,
    BitAnd,
    BitOr,
    BitXor,
    Shl,
    Shr,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmpOp {
    Eq,
    NotEq,
    StrictEq,
    StrictNotEq,
    Lt,
    LtEq,
    Gt,
    GtEq,
    In,
    NotIn,
    Is,
    IsNot,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogicalOp {
    And,
    Or,
    Nullish,
}

#[derive(Debug, Clone)]
pub enum CallArg {
    Positional(Expr),
    Keyword { name: String, value: Expr },
    Spread(Expr),
    KwSpread(Expr),
}

#[derive(Debug, Clone)]
pub struct Expr {
    pub kind: ExprKind,
    pub span: Span,
}

#[derive(Debug, Clone)]
pub enum ExprKind {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    Template(Vec<TemplateNode>),
    Ident(String),
    List(Vec<ListElem>),
    ListComp {
        expr: Box<Expr>,
        clauses: Vec<CompClause>,
    },
    DictComp {
        key: Box<Expr>,
        value: Box<Expr>,
        clauses: Vec<CompClause>,
    },
    Map(Vec<MapEntry>),
    Unary {
        op: UnaryOp,
        expr: Box<Expr>,
    },
    Update {
        op: UpdateOp,
        prefix: bool,
        target: Box<AssignTarget>,
    },
    Binary {
        op: BinOp,
        left: Box<Expr>,
        right: Box<Expr>,
    },
    CompareChain {
        first: Box<Expr>,
        rest: Vec<(CmpOp, Expr)>,
    },
    Logical {
        op: LogicalOp,
        left: Box<Expr>,
        right: Box<Expr>,
    },
    Ternary {
        cond: Box<Expr>,
        then_expr: Box<Expr>,
        else_expr: Box<Expr>,
    },
    AssignExpr {
        target: Box<AssignTarget>,
        value: Box<Expr>,
    },
    Member {
        object: Box<Expr>,
        prop: String,
        optional: bool,
    },
    Index {
        object: Box<Expr>,
        index: Box<Expr>,
        optional: bool,
    },
    Slice {
        object: Box<Expr>,
        start: Option<Box<Expr>>,
        end: Option<Box<Expr>>,
        step: Option<Box<Expr>>,
    },
    Call {
        callee: Box<Expr>,
        args: Vec<CallArg>,
        optional: bool,
    },
    Closure {
        name: Option<String>,
        params: Vec<FnParam>,
        body: Vec<Stmt>,
        style: ClosureStyle,
    },
    Await(Box<Expr>),
}

/// Collect `global x, y` declarations directly inside a Python function body (not descending into nested defs).
pub fn collect_global_decls(stmts: &[Stmt]) -> BTreeSet<String> {
    let mut set = BTreeSet::new();
    fn visit(stmts: &[Stmt], out: &mut BTreeSet<String>) {
        for s in stmts {
            match &s.kind {
                StmtKind::Global(names) => {
                    for n in names {
                        out.insert(n.clone());
                    }
                }
                StmtKind::If {
                    then_body,
                    else_body,
                    ..
                } => {
                    visit(then_body, out);
                    visit(else_body, out);
                }
                StmtKind::ForIn { body, .. }
                | StmtKind::ForC { body, .. }
                | StmtKind::While { body, .. }
                | StmtKind::Block(body) => visit(body, out),
                StmtKind::Try {
                    try_body,
                    catch_body,
                    finally_body,
                    ..
                } => {
                    visit(try_body, out);
                    visit(catch_body, out);
                    visit(finally_body, out);
                }
                _ => {}
            }
        }
    }
    visit(stmts, &mut set);
    set
}

pub struct Parser {
    tokens: Vec<Token>,
    pos: usize,
}

impl Parser {
    pub fn new(tokens: Vec<Token>) -> Self {
        Self { tokens, pos: 0 }
    }

    pub fn parse_script(src: &str) -> Result<Vec<Stmt>, ScriptError> {
        let tokens = Lexer::tokenize(src)?;
        let mut parser = Self::new(tokens);
        parser.parse_program()
    }

    fn parse_inline_expr(src: &str, base_span: Span) -> Result<Expr, ScriptError> {
        let mut tokens = Lexer::tokenize(src).map_err(|mut e| {
            offset_error(&mut e, base_span);
            e
        })?;
        for tok in &mut tokens {
            offset_span(&mut tok.span, base_span);
        }
        // Strip outer Newline/Indent/Dedent tokens for inline template expressions
        tokens.retain(|t| {
            !matches!(
                t.kind,
                TokenKind::Newline | TokenKind::Indent | TokenKind::Dedent
            )
        });
        let mut parser = Self::new(tokens);
        let expr = parser.parse_expr()?;
        if !matches!(parser.peek_kind(), TokenKind::Eof) {
            let sp = parser.peek_span();
            return Err(ScriptError::new(
                "SYNTAX_ERROR",
                "Unexpected trailing tokens inside interpolated expression",
                sp.line,
                sp.col,
            ));
        }
        Ok(expr)
    }

    #[inline]
    fn peek(&self) -> &Token {
        self.tokens
            .get(self.pos)
            .unwrap_or_else(|| self.tokens.last().unwrap())
    }

    #[inline]
    fn peek_n(&self, offset: usize) -> &Token {
        self.tokens
            .get(self.pos + offset)
            .unwrap_or_else(|| self.tokens.last().unwrap())
    }

    #[inline]
    fn peek_kind(&self) -> &TokenKind {
        &self.peek().kind
    }

    #[inline]
    fn peek_span(&self) -> Span {
        self.peek().span
    }

    fn advance(&mut self) -> Token {
        let tok = self.peek().clone();
        if self.pos + 1 < self.tokens.len() {
            self.pos += 1;
        }
        tok
    }

    fn eat(&mut self, expected: &TokenKind) -> bool {
        if self.peek_kind() == expected {
            self.advance();
            true
        } else {
            false
        }
    }

    fn expect(&mut self, expected: &TokenKind, msg: &str) -> Result<Span, ScriptError> {
        if self.peek_kind() == expected {
            Ok(self.advance().span)
        } else {
            let sp = self.peek_span();
            Err(ScriptError::new(
                "SYNTAX_ERROR",
                format!("{msg}, got {:?}", self.peek_kind()),
                sp.line,
                sp.col,
            ))
        }
    }

    fn skip_newlines(&mut self) {
        while matches!(self.peek_kind(), TokenKind::Newline) {
            self.advance();
        }
    }

    fn skip_terminators(&mut self) {
        while matches!(self.peek_kind(), TokenKind::Newline | TokenKind::Semi) {
            self.advance();
        }
    }

    fn consume_stmt_end(&mut self) {
        while matches!(self.peek_kind(), TokenKind::Semi | TokenKind::Newline) {
            self.advance();
        }
    }

    fn parse_ident_name(&mut self, context: &str) -> Result<String, ScriptError> {
        let sp = self.peek_span();
        match self.peek_kind().clone() {
            TokenKind::Ident(s) => {
                self.advance();
                Ok(s)
            }
            TokenKind::From => {
                self.advance();
                Ok("from".to_owned())
            }
            _ => Err(ScriptError::new(
                "SYNTAX_ERROR",
                format!("Expected identifier for {context}"),
                sp.line,
                sp.col,
            )),
        }
    }

    pub fn parse_program(&mut self) -> Result<Vec<Stmt>, ScriptError> {
        let mut stmts = Vec::new();
        self.skip_terminators();
        while !matches!(self.peek_kind(), TokenKind::Eof) {
            if matches!(self.peek_kind(), TokenKind::Dedent) {
                self.advance();
                continue;
            }
            stmts.push(self.parse_stmt()?);
            self.skip_terminators();
        }
        Ok(stmts)
    }

    fn parse_stmt(&mut self) -> Result<Stmt, ScriptError> {
        self.skip_newlines();
        let span = self.peek_span();

        // Optional leading JS `export` modifier (`export const ...`, `export function ...`)
        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "export") {
            let next = &self.peek_n(1).kind;
            if matches!(
                next,
                TokenKind::Const | TokenKind::Let | TokenKind::Var | TokenKind::Function
            ) || matches!(next, TokenKind::Ident(s) if s == "default" || s == "async" || s == "type" || s == "interface")
            {
                self.advance();
                if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "default") {
                    self.advance();
                }
            }
        }

        // Optional TS `type Foo = ...` or `interface Foo { ... }` no-op declaration
        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "type")
            && matches!(self.peek_n(1).kind, TokenKind::Ident(_))
            && matches!(self.peek_n(2).kind, TokenKind::Eq | TokenKind::Lt)
        {
            self.skip_ts_type_alias()?;
            return Ok(Stmt {
                kind: StmtKind::Pass,
                span,
            });
        }
        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "interface")
            && matches!(self.peek_n(1).kind, TokenKind::Ident(_))
        {
            self.skip_ts_interface()?;
            return Ok(Stmt {
                kind: StmtKind::Pass,
                span,
            });
        }

        // Optional JS `async function ...`
        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "async")
            && matches!(self.peek_n(1).kind, TokenKind::Function | TokenKind::Def)
        {
            self.advance();
        }

        match self.peek_kind() {
            TokenKind::Import => self.parse_import_stmt(),
            TokenKind::From if matches!(self.peek_n(1).kind, TokenKind::Ident(_)) => {
                self.parse_from_import_stmt()
            }
            TokenKind::Const | TokenKind::Let | TokenKind::Var => self.parse_var_decl(),
            TokenKind::Def => self.parse_py_def(),
            TokenKind::Function => self.parse_js_function_stmt(),
            TokenKind::If => self.parse_if_stmt(),
            TokenKind::For => self.parse_for_stmt(),
            TokenKind::While => self.parse_while_stmt(),
            TokenKind::Return => self.parse_return_stmt(),
            TokenKind::Break => {
                self.advance();
                self.consume_stmt_end();
                Ok(Stmt {
                    kind: StmtKind::Break,
                    span,
                })
            }
            TokenKind::Continue => {
                self.advance();
                self.consume_stmt_end();
                Ok(Stmt {
                    kind: StmtKind::Continue,
                    span,
                })
            }
            TokenKind::Pass => {
                self.advance();
                self.consume_stmt_end();
                Ok(Stmt {
                    kind: StmtKind::Pass,
                    span,
                })
            }
            TokenKind::Global | TokenKind::Nonlocal => {
                let is_global = matches!(self.peek_kind(), TokenKind::Global);
                self.advance();
                let mut names = vec![self.parse_ident_name("global/nonlocal declaration")?];
                while self.eat(&TokenKind::Comma) {
                    names.push(self.parse_ident_name("global/nonlocal declaration")?);
                }
                self.consume_stmt_end();
                Ok(Stmt {
                    kind: if is_global {
                        StmtKind::Global(names)
                    } else {
                        StmtKind::Pass
                    },
                    span,
                })
            }
            TokenKind::Ident(s) if s == "try" => self.parse_try_stmt(),
            TokenKind::Ident(s) if s == "throw" || s == "raise" => self.parse_throw_stmt(),
            TokenKind::Ident(s) if s == "assert" => self.parse_assert_stmt(),
            TokenKind::LBrace => {
                if self.looks_like_map_literal_at_stmt_start() {
                    self.parse_expr_or_assign_stmt()
                } else {
                    let body = self.parse_brace_block()?;
                    Ok(Stmt {
                        kind: StmtKind::Block(body),
                        span,
                    })
                }
            }
            _ => self.parse_expr_or_assign_stmt(),
        }
    }

    fn looks_like_map_literal_at_stmt_start(&self) -> bool {
        let mut idx = self.pos + 1;
        while matches!(
            self.tokens.get(idx).map(|t| &t.kind),
            Some(TokenKind::Newline)
        ) {
            idx += 1;
        }
        let first = self.tokens.get(idx).map(|t| &t.kind);
        let mut idx2 = idx + 1;
        while matches!(
            self.tokens.get(idx2).map(|t| &t.kind),
            Some(TokenKind::Newline)
        ) {
            idx2 += 1;
        }
        let second = self.tokens.get(idx2).map(|t| &t.kind);

        match (first, second) {
            (Some(TokenKind::RBrace), _) => true,
            (Some(TokenKind::Str(_)), Some(TokenKind::Colon)) => true,
            (Some(TokenKind::Ellipsis), _) => true,
            (Some(k), Some(TokenKind::Colon | TokenKind::Comma | TokenKind::RBrace))
                if k.as_property_name().is_some() =>
            {
                true
            }
            _ => false,
        }
    }

    // ---- Imports ----

    fn parse_import_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // import

        // JS ES6 import forms:
        // 1) `import * as rs from "rhinoscriptsyntax"`
        if self.eat(&TokenKind::Star) {
            self.expect(&TokenKind::As, "Expected `as` after `import *`")?;
            let alias = self.parse_ident_name("import alias")?;
            if matches!(self.peek_kind(), TokenKind::From) {
                self.advance();
            }
            let module = self.parse_module_specifier()?;
            self.consume_stmt_end();
            return Ok(Stmt {
                kind: StmtKind::Import(classify_module_import(&module, Some(alias))),
                span,
            });
        }
        // 2) `import { AddCircle, AddLoftSrf as loft } from "rhinoscriptsyntax"`
        if self.eat(&TokenKind::LBrace) {
            let items = self.parse_import_items_until(&TokenKind::RBrace)?;
            self.expect(&TokenKind::RBrace, "Expected `}` in import")?;
            if matches!(self.peek_kind(), TokenKind::From) {
                self.advance();
            }
            let module = self.parse_module_specifier()?;
            self.consume_stmt_end();
            let imp = match module.as_str() {
                "rhinoscriptsyntax" | "rs" => ImportStmt::FromRsItems(items),
                "math" => ImportStmt::FromMathItems(items),
                _ => ImportStmt::Noop,
            };
            return Ok(Stmt {
                kind: StmtKind::Import(imp),
                span,
            });
        }

        // Python `import rhinoscriptsyntax as rs` or JS `import rs from "rhinoscriptsyntax"`
        let first_name = self.parse_dotted_module_name()?;
        if matches!(self.peek_kind(), TokenKind::From) {
            self.advance();
            let module = self.parse_module_specifier()?;
            self.consume_stmt_end();
            return Ok(Stmt {
                kind: StmtKind::Import(classify_module_import(&module, Some(first_name))),
                span,
            });
        }

        let alias = if self.eat(&TokenKind::As) {
            Some(self.parse_ident_name("import alias")?)
        } else {
            None
        };
        // Support comma-separated `import math, json`
        while self.eat(&TokenKind::Comma) {
            let _ = self.parse_dotted_module_name()?;
            if self.eat(&TokenKind::As) {
                let _ = self.parse_ident_name("import alias")?;
            }
        }
        self.consume_stmt_end();
        Ok(Stmt {
            kind: StmtKind::Import(classify_module_import(&first_name, alias)),
            span,
        })
    }

    fn parse_from_import_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // from
        let module = self.parse_dotted_module_name()?;
        self.expect(&TokenKind::Import, "Expected `import` in `from ... import ...`")?;

        if self.eat(&TokenKind::Star) {
            self.consume_stmt_end();
            let imp = match module.as_str() {
                "rhinoscriptsyntax" | "rs" => ImportStmt::FromRsWildcard,
                "math" => ImportStmt::FromMathWildcard,
                _ => ImportStmt::Noop,
            };
            return Ok(Stmt {
                kind: StmtKind::Import(imp),
                span,
            });
        }

        let has_paren = self.eat(&TokenKind::LParen);
        let mut items = Vec::new();
        loop {
            self.skip_newlines();
            if has_paren && matches!(self.peek_kind(), TokenKind::RParen) {
                break;
            }
            let orig = self.parse_ident_name("imported symbol")?;
            let local = if self.eat(&TokenKind::As) {
                self.parse_ident_name("import alias")?
            } else {
                orig.clone()
            };
            items.push((orig, local));
            if !self.eat(&TokenKind::Comma) {
                break;
            }
        }
        if has_paren {
            self.expect(&TokenKind::RParen, "Expected `)` closing import list")?;
        }
        self.consume_stmt_end();

        let imp = match module.as_str() {
            "rhinoscriptsyntax" | "rs" => ImportStmt::FromRsItems(items),
            "math" => ImportStmt::FromMathItems(items),
            _ => ImportStmt::Noop,
        };
        Ok(Stmt {
            kind: StmtKind::Import(imp),
            span,
        })
    }

    fn parse_import_items_until(&mut self, close: &TokenKind) -> Result<Vec<(String, String)>, ScriptError> {
        let mut items = Vec::new();
        while self.peek_kind() != close && !matches!(self.peek_kind(), TokenKind::Eof) {
            self.skip_newlines();
            if self.peek_kind() == close {
                break;
            }
            let orig = self.parse_ident_name("import specifier")?;
            let local = if self.eat(&TokenKind::As) {
                self.parse_ident_name("import alias")?
            } else {
                orig.clone()
            };
            items.push((orig, local));
            self.skip_newlines();
            if !self.eat(&TokenKind::Comma) {
                break;
            }
        }
        Ok(items)
    }

    fn parse_dotted_module_name(&mut self) -> Result<String, ScriptError> {
        let mut name = self.parse_ident_name("module name")?;
        while self.eat(&TokenKind::Dot) {
            let part = self.parse_ident_name("module path segment")?;
            name.push('.');
            name.push_str(&part);
        }
        Ok(name)
    }

    fn parse_module_specifier(&mut self) -> Result<String, ScriptError> {
        let sp = self.peek_span();
        match self.peek_kind().clone() {
            TokenKind::Str(s) => {
                self.advance();
                Ok(s)
            }
            _ => Err(ScriptError::new(
                "SYNTAX_ERROR",
                "Expected module path string after `from`",
                sp.line,
                sp.col,
            )),
        }
    }

    // ---- Declarations & Assignments ----

    fn parse_var_decl(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // const / let / var
        let decls = self.parse_var_declarator_list()?;
        self.consume_stmt_end();
        Ok(Stmt {
            kind: StmtKind::VarDecl { decls },
            span,
        })
    }

    fn parse_var_declarator_list(&mut self) -> Result<Vec<(BindPattern, Option<Expr>)>, ScriptError> {
        let mut decls = Vec::new();
        loop {
            let pat = self.parse_bind_pattern()?;
            // Optional TypeScript type annotation `: Type`
            if self.eat(&TokenKind::Colon) {
                self.skip_type_annotation(&[
                    TokenKind::Eq,
                    TokenKind::Comma,
                    TokenKind::Semi,
                    TokenKind::Newline,
                ])?;
            }
            let init = if self.eat(&TokenKind::Eq) {
                self.skip_newlines();
                Some(self.parse_expr()?)
            } else {
                None
            };
            decls.push((pat, init));
            if !self.eat(&TokenKind::Comma) {
                break;
            }
            self.skip_newlines();
        }
        Ok(decls)
    }

    fn parse_bind_pattern(&mut self) -> Result<BindPattern, ScriptError> {
        self.skip_newlines();
        match self.peek_kind() {
            TokenKind::LBracket | TokenKind::LParen => {
                let close = if self.eat(&TokenKind::LBracket) {
                    TokenKind::RBracket
                } else {
                    self.advance();
                    TokenKind::RParen
                };
                let mut elems = Vec::new();
                while self.peek_kind() != &close && !matches!(self.peek_kind(), TokenKind::Eof) {
                    self.skip_newlines();
                    if self.peek_kind() == &close {
                        break;
                    }
                    if self.eat(&TokenKind::Comma) {
                        elems.push(ArrayPatternElem::Hole);
                        continue;
                    }
                    if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
                        let name = self.parse_ident_name("rest pattern")?;
                        elems.push(ArrayPatternElem::Rest(name));
                    } else {
                        let pat = self.parse_bind_pattern()?;
                        let default = if self.eat(&TokenKind::Eq) {
                            Some(self.parse_expr()?)
                        } else {
                            None
                        };
                        elems.push(ArrayPatternElem::Elem {
                            pattern: pat,
                            default,
                        });
                    }
                    self.skip_newlines();
                    if !self.eat(&TokenKind::Comma) {
                        break;
                    }
                }
                self.expect(&close, "Expected closing delimiter in destructuring pattern")?;
                Ok(BindPattern::Array(elems))
            }
            TokenKind::LBrace => {
                self.advance();
                let mut fields = Vec::new();
                while !matches!(self.peek_kind(), TokenKind::RBrace | TokenKind::Eof) {
                    self.skip_newlines();
                    if matches!(self.peek_kind(), TokenKind::RBrace) {
                        break;
                    }
                    let sp = self.peek_span();
                    let key = match self.peek_kind().as_property_name() {
                        Some(name) => {
                            let n = name.to_owned();
                            self.advance();
                            n
                        }
                        None => {
                            return Err(ScriptError::new(
                                "SYNTAX_ERROR",
                                "Expected property name in object destructuring pattern",
                                sp.line,
                                sp.col,
                            ));
                        }
                    };
                    self.skip_newlines();
                    let target = if self.eat(&TokenKind::Colon) {
                        self.parse_bind_pattern()?
                    } else {
                        BindPattern::Ident(key.clone())
                    };
                    self.skip_newlines();
                    let default = if self.eat(&TokenKind::Eq) {
                        Some(self.parse_expr()?)
                    } else {
                        None
                    };
                    fields.push(ObjectPatternField {
                        key,
                        target,
                        default,
                    });
                    self.skip_newlines();
                    if !self.eat(&TokenKind::Comma) {
                        break;
                    }
                }
                self.expect(&TokenKind::RBrace, "Expected `}` closing object pattern")?;
                Ok(BindPattern::Object(fields))
            }
            _ => {
                let name = self.parse_ident_name("binding pattern")?;
                Ok(BindPattern::Ident(name))
            }
        }
    }

    fn parse_for_target_pattern(&mut self) -> Result<BindPattern, ScriptError> {
        let first = self.parse_bind_pattern()?;
        if matches!(self.peek_kind(), TokenKind::Comma) {
            let mut elems = vec![ArrayPatternElem::Elem {
                pattern: first,
                default: None,
            }];
            while self.eat(&TokenKind::Comma) {
                if matches!(self.peek_kind(), TokenKind::In)
                    || matches!(self.peek_kind(), TokenKind::Ident(s) if s == "of")
                {
                    break;
                }
                let p = self.parse_bind_pattern()?;
                elems.push(ArrayPatternElem::Elem {
                    pattern: p,
                    default: None,
                });
            }
            Ok(BindPattern::Array(elems))
        } else {
            Ok(first)
        }
    }

    fn parse_expr_or_assign_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.peek_span();

        // Python annotated assignment `x: float = 10.0`
        if matches!(self.peek_kind(), TokenKind::Ident(_) | TokenKind::From)
            && matches!(self.peek_n(1).kind, TokenKind::Colon)
        {
            let saved = self.pos;
            let name = self.parse_ident_name("variable")?;
            self.advance(); // :
            if self
                .skip_type_annotation(&[TokenKind::Eq, TokenKind::Newline, TokenKind::Semi])
                .is_ok()
            {
                if self.eat(&TokenKind::Eq) {
                    self.skip_newlines();
                    let value = self.parse_tuple_or_expr()?;
                    self.consume_stmt_end();
                    return Ok(Stmt {
                        kind: StmtKind::Assign {
                            targets: vec![AssignTarget::Ident(name)],
                            value,
                        },
                        span,
                    });
                } else if matches!(self.peek_kind(), TokenKind::Newline | TokenKind::Semi | TokenKind::Eof) {
                    self.consume_stmt_end();
                    return Ok(Stmt {
                        kind: StmtKind::Pass,
                        span,
                    });
                }
            }
            self.pos = saved;
        }

        let first = self.parse_expr()?;

        // Augmented assignment (`+=`, `-=`, `*=`, `/=`, `//=`, `%=`, `**=`)
        if let Some(op) = self.match_aug_op() {
            let target = expr_to_assign_target(first)?;
            self.skip_newlines();
            let value = self.parse_expr()?;
            self.consume_stmt_end();
            return Ok(Stmt {
                kind: StmtKind::AugAssign { target, op, value },
                span,
            });
        }

        // Comma-separated tuple LHS (`x, y, z = pt` or `a, b = 1, 2` or tuple expression `a, b`)
        if self.eat(&TokenKind::Comma) {
            let mut items = vec![first];
            while !matches!(
                self.peek_kind(),
                TokenKind::Eq | TokenKind::Newline | TokenKind::Semi | TokenKind::Eof
            ) {
                items.push(self.parse_expr()?);
                if !self.eat(&TokenKind::Comma) {
                    break;
                }
            }
            if self.eat(&TokenKind::Eq) {
                let mut pat_elems = Vec::with_capacity(items.len());
                for item in items {
                    pat_elems.push(expr_to_array_pattern_elem(item)?);
                }
                let target = AssignTarget::Destructure(BindPattern::Array(pat_elems));
                self.skip_newlines();
                let value = self.parse_tuple_or_expr()?;
                self.consume_stmt_end();
                return Ok(Stmt {
                    kind: StmtKind::Assign {
                        targets: vec![target],
                        value,
                    },
                    span,
                });
            } else {
                let list_items = items.into_iter().map(ListElem::Item).collect();
                self.consume_stmt_end();
                return Ok(Stmt {
                    kind: StmtKind::Expr(Expr {
                        kind: ExprKind::List(list_items),
                        span,
                    }),
                    span,
                });
            }
        }

        // Standard or chained assignment (`x = val`, `a = b = 0`, `[x, y] = pt`, `arr[i] = val`)
        if self.eat(&TokenKind::Eq) {
            let mut targets = vec![expr_to_assign_target(first)?];
            self.skip_newlines();
            let mut rhs = self.parse_tuple_or_expr()?;
            while self.eat(&TokenKind::Eq) {
                targets.push(expr_to_assign_target(rhs)?);
                self.skip_newlines();
                rhs = self.parse_tuple_or_expr()?;
            }
            self.consume_stmt_end();
            return Ok(Stmt {
                kind: StmtKind::Assign {
                    targets,
                    value: rhs,
                },
                span,
            });
        }

        self.consume_stmt_end();
        Ok(Stmt {
            kind: StmtKind::Expr(first),
            span,
        })
    }

    fn parse_tuple_or_expr(&mut self) -> Result<Expr, ScriptError> {
        let first = self.parse_expr()?;
        if matches!(self.peek_kind(), TokenKind::Comma)
            && !matches!(
                self.peek_n(1).kind,
                TokenKind::Eq | TokenKind::Newline | TokenKind::Semi | TokenKind::Eof
            )
        {
            let span = first.span;
            let mut elems = vec![ListElem::Item(first)];
            while self.eat(&TokenKind::Comma) {
                if matches!(
                    self.peek_kind(),
                    TokenKind::Newline | TokenKind::Semi | TokenKind::Eof
                ) {
                    break;
                }
                elems.push(ListElem::Item(self.parse_expr()?));
            }
            Ok(Expr {
                kind: ExprKind::List(elems),
                span,
            })
        } else {
            Ok(first)
        }
    }

    fn match_aug_op(&mut self) -> Option<AugOp> {
        let op = match self.peek_kind() {
            TokenKind::PlusEq => AugOp::Add,
            TokenKind::MinusEq => AugOp::Sub,
            TokenKind::StarEq => AugOp::Mul,
            TokenKind::SlashEq => AugOp::Div,
            TokenKind::SlashSlashEq => AugOp::FloorDiv,
            TokenKind::PercentEq => AugOp::Rem,
            TokenKind::StarStarEq => AugOp::Pow,
            _ => return None,
        };
        self.advance();
        Some(op)
    }

    // ---- Functions ----

    fn parse_py_def(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // def
        let name = self.parse_ident_name("function name")?;
        let params = self.parse_param_list()?;
        if self.eat(&TokenKind::ThinArrow) {
            self.skip_type_annotation(&[TokenKind::Colon])?;
        }
        let body = if matches!(self.peek_kind(), TokenKind::LBrace) {
            self.parse_brace_block()?
        } else {
            self.parse_colon_suite()?
        };
        Ok(Stmt {
            kind: StmtKind::FnDef {
                name,
                params,
                body,
                style: ClosureStyle::Python,
            },
            span,
        })
    }

    fn parse_js_function_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // function
        let name = self.parse_ident_name("function name")?;
        // Optional TS generic `<T>`
        if matches!(self.peek_kind(), TokenKind::Lt) {
            self.skip_angle_generics()?;
        }
        let params = self.parse_param_list()?;
        if self.eat(&TokenKind::Colon) {
            self.skip_type_annotation(&[TokenKind::LBrace])?;
        }
        let body = if matches!(self.peek_kind(), TokenKind::Colon) {
            self.parse_colon_suite()?
        } else {
            self.parse_brace_block()?
        };
        Ok(Stmt {
            kind: StmtKind::FnDef {
                name,
                params,
                body,
                style: ClosureStyle::Js,
            },
            span,
        })
    }

    fn parse_param_list(&mut self) -> Result<Vec<FnParam>, ScriptError> {
        self.expect(&TokenKind::LParen, "Expected `(` for parameter list")?;
        let mut params = Vec::new();
        while !matches!(self.peek_kind(), TokenKind::RParen | TokenKind::Eof) {
            self.skip_newlines();
            if matches!(self.peek_kind(), TokenKind::RParen) {
                break;
            }
            // Python `/` or `*` keyword-only separator markers
            if self.eat(&TokenKind::Slash) {
                let _ = self.eat(&TokenKind::Comma);
                continue;
            }
            if matches!(self.peek_kind(), TokenKind::Star)
                && matches!(self.peek_n(1).kind, TokenKind::Comma | TokenKind::RParen)
            {
                self.advance();
                let _ = self.eat(&TokenKind::Comma);
                continue;
            }

            let mut is_rest = false;
            let mut is_kwargs = false;
            if self.eat(&TokenKind::StarStar) {
                is_kwargs = true;
            } else if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
                is_rest = true;
            }

            let pattern = self.parse_bind_pattern()?;
            // Optional `: Type` or `?: Type`
            let _ = self.eat(&TokenKind::Question);
            if self.eat(&TokenKind::Colon) {
                self.skip_type_annotation(&[
                    TokenKind::Eq,
                    TokenKind::Comma,
                    TokenKind::RParen,
                ])?;
            }
            let default = if self.eat(&TokenKind::Eq) {
                Some(self.parse_expr()?)
            } else {
                None
            };
            params.push(FnParam {
                pattern,
                default,
                is_rest,
                is_kwargs,
            });
            self.skip_newlines();
            if !self.eat(&TokenKind::Comma) {
                break;
            }
        }
        self.expect(&TokenKind::RParen, "Expected `)` closing parameter list")?;
        Ok(params)
    }

    // ---- Control Flow & Suites ----

    fn parse_if_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // if / elif
        let (cond, then_body) = self.parse_cond_and_body()?;
        self.skip_newlines();

        let else_body = if matches!(self.peek_kind(), TokenKind::Elif) {
            vec![self.parse_if_stmt()?]
        } else if self.eat(&TokenKind::Else) {
            self.skip_newlines();
            if matches!(self.peek_kind(), TokenKind::If) {
                vec![self.parse_if_stmt()?]
            } else if matches!(self.peek_kind(), TokenKind::Colon) {
                self.parse_colon_suite()?
            } else if matches!(self.peek_kind(), TokenKind::LBrace) {
                self.parse_brace_block()?
            } else {
                vec![self.parse_stmt()?]
            }
        } else {
            Vec::new()
        };

        Ok(Stmt {
            kind: StmtKind::If {
                cond,
                then_body,
                else_body,
            },
            span,
        })
    }

    fn parse_while_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // while
        let (cond, body) = self.parse_cond_and_body()?;
        Ok(Stmt {
            kind: StmtKind::While { cond, body },
            span,
        })
    }

    /// Parses condition and body for both Python (`if cond: ...`) and JS (`if (cond) { ... }` / `if (cond) stmt;`),
    /// properly handling Python conditions beginning with parens like `if (a + b) > 0:`.
    fn parse_cond_and_body(&mut self) -> Result<(Expr, Vec<Stmt>), ScriptError> {
        if matches!(self.peek_kind(), TokenKind::LParen) {
            if let Some(close_idx) = self.find_matching_delim(self.pos, &TokenKind::LParen, &TokenKind::RParen) {
                let after = self.tokens.get(close_idx + 1).map(|t| &t.kind);
                let is_js_paren_cond = match after {
                    Some(TokenKind::LBrace) => true,
                    Some(TokenKind::Colon) => false,
                    Some(k) if is_expr_continuation_token(k) => false,
                    _ => true,
                };
                if is_js_paren_cond {
                    self.advance(); // (
                    let cond = self.parse_expr()?;
                    self.expect(&TokenKind::RParen, "Expected `)` after condition")?;
                    self.skip_newlines();
                    let body = if matches!(self.peek_kind(), TokenKind::LBrace) {
                        self.parse_brace_block()?
                    } else if matches!(self.peek_kind(), TokenKind::Colon) {
                        self.parse_colon_suite()?
                    } else {
                        vec![self.parse_stmt()?]
                    };
                    return Ok((cond, body));
                }
            }
        }

        let cond = self.parse_expr()?;
        self.skip_newlines();
        let body = if matches!(self.peek_kind(), TokenKind::Colon) {
            self.parse_colon_suite()?
        } else if matches!(self.peek_kind(), TokenKind::LBrace) {
            self.parse_brace_block()?
        } else {
            let sp = self.peek_span();
            return Err(ScriptError::with_hint(
                "SYNTAX_ERROR",
                "Expected `:` (Python) or `{` (JavaScript) after condition",
                "Add `:` for a Python indented suite or `{ ... }` for a JS block.",
                sp.line,
                sp.col,
            ));
        };
        Ok((cond, body))
    }

    fn parse_for_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // for

        // Distinguish JS `for (...)` from Python `for (i, x) in ...:`
        let is_js_for = if matches!(self.peek_kind(), TokenKind::LParen) {
            if let Some(close_idx) =
                self.find_matching_delim(self.pos, &TokenKind::LParen, &TokenKind::RParen)
            {
                !matches!(
                    self.tokens.get(close_idx + 1).map(|t| &t.kind),
                    Some(TokenKind::In)
                )
            } else {
                true
            }
        } else {
            false
        };

        if is_js_for {
            self.advance(); // (

            // Check `for (const/let/var pat of/in expr)` or `for (pat of/in expr)`
            let saved = self.pos;
            let _has_decl = matches!(
                self.peek_kind(),
                TokenKind::Const | TokenKind::Let | TokenKind::Var
            );
            if _has_decl {
                self.advance();
            }
            if let Ok(pat) = self.parse_bind_pattern() {
                let is_of = matches!(self.peek_kind(), TokenKind::Ident(s) if s == "of");
                let is_in = matches!(self.peek_kind(), TokenKind::In);
                if is_of || is_in {
                    self.advance();
                    let iter = self.parse_expr()?;
                    self.expect(&TokenKind::RParen, "Expected `)` closing `for` header")?;
                    self.skip_newlines();
                    let body = if matches!(self.peek_kind(), TokenKind::LBrace) {
                        self.parse_brace_block()?
                    } else if matches!(self.peek_kind(), TokenKind::Colon) {
                        self.parse_colon_suite()?
                    } else {
                        vec![self.parse_stmt()?]
                    };
                    return Ok(Stmt {
                        kind: StmtKind::ForIn {
                            pattern: pat,
                            iter,
                            is_keys_only: is_in,
                            body,
                        },
                        span,
                    });
                }
            }

            // Otherwise C-style `for (init; cond; update)`
            self.pos = saved;
            let init = if self.eat(&TokenKind::Semi) {
                None
            } else if matches!(
                self.peek_kind(),
                TokenKind::Const | TokenKind::Let | TokenKind::Var
            ) {
                let decl_span = self.advance().span;
                let decls = self.parse_var_declarator_list()?;
                self.expect(&TokenKind::Semi, "Expected `;` after `for` initializer")?;
                Some(Box::new(Stmt {
                    kind: StmtKind::VarDecl { decls },
                    span: decl_span,
                }))
            } else {
                let s = self.parse_for_clause_stmt()?;
                self.expect(&TokenKind::Semi, "Expected `;` after `for` initializer")?;
                Some(Box::new(s))
            };

            let cond = if self.eat(&TokenKind::Semi) {
                None
            } else {
                let c = self.parse_expr()?;
                self.expect(&TokenKind::Semi, "Expected `;` after `for` condition")?;
                Some(c)
            };

            let mut update = Vec::new();
            if !matches!(self.peek_kind(), TokenKind::RParen) {
                loop {
                    update.push(self.parse_for_clause_stmt()?);
                    if !self.eat(&TokenKind::Comma) {
                        break;
                    }
                }
            }
            self.expect(&TokenKind::RParen, "Expected `)` closing `for` header")?;
            self.skip_newlines();
            let body = if matches!(self.peek_kind(), TokenKind::LBrace) {
                self.parse_brace_block()?
            } else if matches!(self.peek_kind(), TokenKind::Colon) {
                self.parse_colon_suite()?
            } else {
                vec![self.parse_stmt()?]
            };

            return Ok(Stmt {
                kind: StmtKind::ForC {
                    init,
                    cond,
                    update,
                    body,
                },
                span,
            });
        }

        // Python `for target in iter:`
        let pattern = self.parse_for_target_pattern()?;
        if !self.eat(&TokenKind::In) {
            if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "of") {
                self.advance();
            } else {
                let sp = self.peek_span();
                return Err(ScriptError::new(
                    "SYNTAX_ERROR",
                    "Expected `in` in `for` loop",
                    sp.line,
                    sp.col,
                ));
            }
        }
        let iter = self.parse_expr()?;
        self.skip_newlines();
        let body = if matches!(self.peek_kind(), TokenKind::Colon) {
            self.parse_colon_suite()?
        } else if matches!(self.peek_kind(), TokenKind::LBrace) {
            self.parse_brace_block()?
        } else {
            let sp = self.peek_span();
            return Err(ScriptError::new(
                "SYNTAX_ERROR",
                "Expected `:` or `{` after `for ... in ...` header",
                sp.line,
                sp.col,
            ));
        };
        Ok(Stmt {
            kind: StmtKind::ForIn {
                pattern,
                iter,
                is_keys_only: false,
                body,
            },
            span,
        })
    }

    fn parse_for_clause_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.peek_span();
        let expr = self.parse_expr()?;
        if let Some(op) = self.match_aug_op() {
            let target = expr_to_assign_target(expr)?;
            let value = self.parse_expr()?;
            Ok(Stmt {
                kind: StmtKind::AugAssign { target, op, value },
                span,
            })
        } else if self.eat(&TokenKind::Eq) {
            let target = expr_to_assign_target(expr)?;
            let value = self.parse_expr()?;
            Ok(Stmt {
                kind: StmtKind::Assign {
                    targets: vec![target],
                    value,
                },
                span,
            })
        } else {
            Ok(Stmt {
                kind: StmtKind::Expr(expr),
                span,
            })
        }
    }

    fn parse_return_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // return
        if matches!(
            self.peek_kind(),
            TokenKind::Newline
                | TokenKind::Semi
                | TokenKind::RBrace
                | TokenKind::Dedent
                | TokenKind::Eof
        ) {
            self.consume_stmt_end();
            return Ok(Stmt {
                kind: StmtKind::Return(None),
                span,
            });
        }
        let val = self.parse_tuple_or_expr()?;
        self.consume_stmt_end();
        Ok(Stmt {
            kind: StmtKind::Return(Some(val)),
            span,
        })
    }

    fn parse_try_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // try
        self.skip_newlines();
        let is_py = matches!(self.peek_kind(), TokenKind::Colon);
        let try_body = if is_py {
            self.parse_colon_suite()?
        } else {
            self.parse_brace_block()?
        };
        self.skip_newlines();

        let mut err_var = None;
        let mut catch_body = Vec::new();
        let mut finally_body = Vec::new();

        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "catch") {
            self.advance();
            if self.eat(&TokenKind::LParen) {
                err_var = Some(self.parse_ident_name("catch parameter")?);
                if self.eat(&TokenKind::Colon) {
                    self.skip_type_annotation(&[TokenKind::RParen])?;
                }
                self.expect(&TokenKind::RParen, "Expected `)` after catch parameter")?;
            }
            self.skip_newlines();
            catch_body = self.parse_brace_block()?;
            self.skip_newlines();
        } else {
            while matches!(self.peek_kind(), TokenKind::Ident(s) if s == "except") {
                self.advance();
                if !matches!(self.peek_kind(), TokenKind::Colon) {
                    let _ = self.parse_expr()?;
                    if self.eat(&TokenKind::As) {
                        err_var = Some(self.parse_ident_name("except alias")?);
                    }
                }
                let body = self.parse_colon_suite()?;
                if catch_body.is_empty() {
                    catch_body = body;
                }
                self.skip_newlines();
            }
        }

        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "finally") {
            self.advance();
            self.skip_newlines();
            finally_body = if matches!(self.peek_kind(), TokenKind::Colon) {
                self.parse_colon_suite()?
            } else {
                self.parse_brace_block()?
            };
        }

        Ok(Stmt {
            kind: StmtKind::Try {
                try_body,
                err_var,
                catch_body,
                finally_body,
            },
            span,
        })
    }

    fn parse_throw_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // throw / raise
        let expr = self.parse_expr()?;
        self.consume_stmt_end();
        Ok(Stmt {
            kind: StmtKind::Throw(expr),
            span,
        })
    }

    fn parse_assert_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.advance().span; // assert
        let cond = self.parse_expr()?;
        let msg = if self.eat(&TokenKind::Comma) {
            self.parse_expr()?
        } else {
            Expr {
                kind: ExprKind::Str("AssertionError: assertion failed".to_string()),
                span,
            }
        };
        self.consume_stmt_end();
        let not_cond = Expr {
            kind: ExprKind::Unary {
                op: UnaryOp::Not,
                expr: Box::new(cond),
            },
            span,
        };
        Ok(Stmt {
            kind: StmtKind::If {
                cond: not_cond,
                then_body: vec![Stmt {
                    kind: StmtKind::Throw(msg),
                    span,
                }],
                else_body: Vec::new(),
            },
            span,
        })
    }

    fn parse_colon_suite(&mut self) -> Result<Vec<Stmt>, ScriptError> {
        self.expect(&TokenKind::Colon, "Expected `:` starting block")?;
        if self.eat(&TokenKind::Newline) {
            self.skip_newlines();
            self.expect(&TokenKind::Indent, "Expected indented block after `:`")?;
            let mut stmts = Vec::new();
            self.skip_terminators();
            while !matches!(self.peek_kind(), TokenKind::Dedent | TokenKind::Eof) {
                stmts.push(self.parse_stmt()?);
                self.skip_terminators();
            }
            let _ = self.eat(&TokenKind::Dedent);
            Ok(stmts)
        } else {
            // Single-line suite: `if cond: stmt1; stmt2`
            let mut stmts = Vec::new();
            while !matches!(
                self.peek_kind(),
                TokenKind::Newline | TokenKind::Eof | TokenKind::Dedent
            ) {
                stmts.push(self.parse_single_line_simple_stmt()?);
                if !self.eat(&TokenKind::Semi) {
                    break;
                }
            }
            let _ = self.eat(&TokenKind::Newline);
            Ok(stmts)
        }
    }

    fn parse_single_line_simple_stmt(&mut self) -> Result<Stmt, ScriptError> {
        let span = self.peek_span();
        match self.peek_kind() {
            TokenKind::Return => {
                self.advance();
                if matches!(
                    self.peek_kind(),
                    TokenKind::Newline | TokenKind::Semi | TokenKind::Eof
                ) {
                    Ok(Stmt {
                        kind: StmtKind::Return(None),
                        span,
                    })
                } else {
                    Ok(Stmt {
                        kind: StmtKind::Return(Some(self.parse_tuple_or_expr()?)),
                        span,
                    })
                }
            }
            TokenKind::Break => {
                self.advance();
                Ok(Stmt {
                    kind: StmtKind::Break,
                    span,
                })
            }
            TokenKind::Continue => {
                self.advance();
                Ok(Stmt {
                    kind: StmtKind::Continue,
                    span,
                })
            }
            TokenKind::Pass => {
                self.advance();
                Ok(Stmt {
                    kind: StmtKind::Pass,
                    span,
                })
            }
            _ => {
                let first = self.parse_expr()?;
                if let Some(op) = self.match_aug_op() {
                    let target = expr_to_assign_target(first)?;
                    let value = self.parse_expr()?;
                    Ok(Stmt {
                        kind: StmtKind::AugAssign { target, op, value },
                        span,
                    })
                } else if self.eat(&TokenKind::Eq) {
                    let target = expr_to_assign_target(first)?;
                    let value = self.parse_tuple_or_expr()?;
                    Ok(Stmt {
                        kind: StmtKind::Assign {
                            targets: vec![target],
                            value,
                        },
                        span,
                    })
                } else {
                    Ok(Stmt {
                        kind: StmtKind::Expr(first),
                        span,
                    })
                }
            }
        }
    }

    fn parse_brace_block(&mut self) -> Result<Vec<Stmt>, ScriptError> {
        self.expect(&TokenKind::LBrace, "Expected `{` starting block")?;
        let mut stmts = Vec::new();
        self.skip_terminators();
        while !matches!(self.peek_kind(), TokenKind::RBrace | TokenKind::Eof) {
            stmts.push(self.parse_stmt()?);
            self.skip_terminators();
        }
        self.expect(&TokenKind::RBrace, "Expected `}` closing block")?;
        Ok(stmts)
    }

    // ---- Expressions ----

    pub fn parse_expr(&mut self) -> Result<Expr, ScriptError> {
        // Optional `async` before arrow function
        if matches!(self.peek_kind(), TokenKind::Ident(s) if s == "async") {
            let next = &self.peek_n(1).kind;
            if matches!(next, TokenKind::LParen | TokenKind::Function)
                || (matches!(next, TokenKind::Ident(_))
                    && matches!(self.peek_n(2).kind, TokenKind::Arrow))
            {
                self.advance();
            }
        }

        // Python `lambda a, b=1: expr`
        if matches!(self.peek_kind(), TokenKind::Lambda) {
            return self.parse_py_lambda();
        }

        // Single-param JS arrow function `x => expr` or `x => { ... }`
        if matches!(self.peek_kind(), TokenKind::Ident(_) | TokenKind::From)
            && matches!(self.peek_n(1).kind, TokenKind::Arrow)
        {
            let span = self.peek_span();
            let name = self.parse_ident_name("arrow parameter")?;
            self.advance(); // =>
            self.skip_newlines();
            let body = self.parse_arrow_body()?;
            return Ok(Expr {
                kind: ExprKind::Closure {
                    name: None,
                    params: vec![FnParam {
                        pattern: BindPattern::Ident(name),
                        default: None,
                        is_rest: false,
                        is_kwargs: false,
                    }],
                    body,
                    style: ClosureStyle::Js,
                },
                span,
            });
        }

        // Parenthesized arrow function `(a, b = 1) => ...` or `() => ...` or `(x: number): number => ...`
        if matches!(self.peek_kind(), TokenKind::LParen) && self.looks_like_paren_arrow() {
            let span = self.peek_span();
            let params = self.parse_param_list()?;
            if self.eat(&TokenKind::Colon) {
                self.skip_type_annotation(&[TokenKind::Arrow])?;
            }
            self.expect(&TokenKind::Arrow, "Expected `=>` in arrow function")?;
            self.skip_newlines();
            let body = self.parse_arrow_body()?;
            return Ok(Expr {
                kind: ExprKind::Closure {
                    name: None,
                    params,
                    body,
                    style: ClosureStyle::Js,
                },
                span,
            });
        }

        self.parse_conditional_expr()
    }

    fn parse_py_lambda(&mut self) -> Result<Expr, ScriptError> {
        let span = self.advance().span; // lambda
        let mut params = Vec::new();
        if !matches!(self.peek_kind(), TokenKind::Colon) {
            loop {
                let mut is_rest = false;
                let mut is_kwargs = false;
                if self.eat(&TokenKind::StarStar) {
                    is_kwargs = true;
                } else if self.eat(&TokenKind::Star) {
                    is_rest = true;
                }
                let name = self.parse_ident_name("lambda parameter")?;
                let default = if self.eat(&TokenKind::Eq) {
                    Some(self.parse_expr()?)
                } else {
                    None
                };
                params.push(FnParam {
                    pattern: BindPattern::Ident(name),
                    default,
                    is_rest,
                    is_kwargs,
                });
                if !self.eat(&TokenKind::Comma) {
                    break;
                }
            }
        }
        self.expect(&TokenKind::Colon, "Expected `:` in `lambda`")?;
        let body_expr = self.parse_expr()?;
        let body_span = body_expr.span;
        Ok(Expr {
            kind: ExprKind::Closure {
                name: None,
                params,
                body: vec![Stmt {
                    kind: StmtKind::Return(Some(body_expr)),
                    span: body_span,
                }],
                style: ClosureStyle::Python,
            },
            span,
        })
    }

    fn parse_arrow_body(&mut self) -> Result<Vec<Stmt>, ScriptError> {
        if matches!(self.peek_kind(), TokenKind::LBrace) {
            self.parse_brace_block()
        } else {
            let expr = self.parse_expr()?;
            let span = expr.span;
            Ok(vec![Stmt {
                kind: StmtKind::Return(Some(expr)),
                span,
            }])
        }
    }

    fn looks_like_paren_arrow(&self) -> bool {
        let close_idx = match self.find_matching_delim(self.pos, &TokenKind::LParen, &TokenKind::RParen) {
            Some(i) => i,
            None => return false,
        };
        let next = self.tokens.get(close_idx + 1).map(|t| &t.kind);
        if matches!(next, Some(TokenKind::Arrow)) {
            return true;
        }
        if matches!(next, Some(TokenKind::Colon)) {
            // Scan across return type annotation up to `=>`
            let mut i = close_idx + 2;
            let mut depth = 0usize;
            while let Some(tok) = self.tokens.get(i) {
                match &tok.kind {
                    TokenKind::Arrow if depth == 0 => return true,
                    TokenKind::LParen | TokenKind::LBracket | TokenKind::LBrace | TokenKind::Lt => {
                        depth += 1;
                    }
                    TokenKind::RParen | TokenKind::RBracket | TokenKind::RBrace | TokenKind::Gt => {
                        if depth == 0 {
                            return false;
                        }
                        depth -= 1;
                    }
                    TokenKind::Newline | TokenKind::Semi | TokenKind::Eof if depth == 0 => {
                        return false;
                    }
                    _ => {}
                }
                i += 1;
            }
        }
        false
    }

    fn parse_conditional_expr(&mut self) -> Result<Expr, ScriptError> {
        let expr = self.parse_nullish_or_expr()?;

        // JS multiline `? then : else`
        if self.peek_across_newline_is(&TokenKind::Question) {
            self.skip_newlines();
        }
        if self.eat(&TokenKind::Question) {
            self.skip_newlines();
            let then_expr = self.parse_expr()?;
            self.skip_newlines();
            self.expect(&TokenKind::Colon, "Expected `:` in ternary `? ... : ...`")?;
            self.skip_newlines();
            let else_expr = self.parse_expr()?;
            let span = expr.span;
            return Ok(Expr {
                kind: ExprKind::Ternary {
                    cond: Box::new(expr),
                    then_expr: Box::new(then_expr),
                    else_expr: Box::new(else_expr),
                },
                span,
            });
        }

        // Python `then_expr if cond else else_expr`
        if self.eat(&TokenKind::If) {
            let cond = self.parse_nullish_or_expr()?;
            self.expect(
                &TokenKind::Else,
                "Expected `else` in Python conditional expression `a if cond else b`",
            )?;
            let else_expr = self.parse_expr()?;
            let span = expr.span;
            return Ok(Expr {
                kind: ExprKind::Ternary {
                    cond: Box::new(cond),
                    then_expr: Box::new(expr),
                    else_expr: Box::new(else_expr),
                },
                span,
            });
        }

        Ok(expr)
    }

    fn parse_nullish_or_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_and_expr()?;
        loop {
            if self.peek_across_newline_any(&[
                TokenKind::Or,
                TokenKind::PipePipe,
                TokenKind::QuestionQuestion,
            ]) {
                self.skip_newlines();
            }
            let op = match self.peek_kind() {
                TokenKind::Or | TokenKind::PipePipe => LogicalOp::Or,
                TokenKind::QuestionQuestion => LogicalOp::Nullish,
                _ => break,
            };
            self.advance();
            self.skip_newlines();
            let right = self.parse_and_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Logical {
                    op,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_and_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_py_not_expr()?;
        loop {
            if self.peek_across_newline_any(&[TokenKind::And, TokenKind::AmpAmp]) {
                self.skip_newlines();
            }
            if matches!(self.peek_kind(), TokenKind::And | TokenKind::AmpAmp) {
                self.advance();
                self.skip_newlines();
                let right = self.parse_py_not_expr()?;
                let span = left.span;
                left = Expr {
                    kind: ExprKind::Logical {
                        op: LogicalOp::And,
                        left: Box::new(left),
                        right: Box::new(right),
                    },
                    span,
                };
            } else {
                break;
            }
        }
        Ok(left)
    }

    fn parse_py_not_expr(&mut self) -> Result<Expr, ScriptError> {
        if matches!(self.peek_kind(), TokenKind::Not) {
            let span = self.advance().span;
            let inner = self.parse_py_not_expr()?;
            return Ok(Expr {
                kind: ExprKind::Unary {
                    op: UnaryOp::Not,
                    expr: Box::new(inner),
                },
                span,
            });
        }
        self.parse_comparison_expr()
    }

    fn parse_comparison_expr(&mut self) -> Result<Expr, ScriptError> {
        let first = self.parse_bit_or_expr()?;
        let mut rest = Vec::new();
        while let Some(op) = self.match_cmp_op() {
            self.skip_newlines();
            let rhs = self.parse_bit_or_expr()?;
            rest.push((op, rhs));
        }
        if rest.is_empty() {
            Ok(first)
        } else {
            let span = first.span;
            Ok(Expr {
                kind: ExprKind::CompareChain {
                    first: Box::new(first),
                    rest,
                },
                span,
            })
        }
    }

    fn match_cmp_op(&mut self) -> Option<CmpOp> {
        match self.peek_kind() {
            TokenKind::EqEq => {
                self.advance();
                Some(CmpOp::Eq)
            }
            TokenKind::BangEq => {
                self.advance();
                Some(CmpOp::NotEq)
            }
            TokenKind::EqEqEq => {
                self.advance();
                Some(CmpOp::StrictEq)
            }
            TokenKind::BangEqEq => {
                self.advance();
                Some(CmpOp::StrictNotEq)
            }
            TokenKind::Lt => {
                self.advance();
                Some(CmpOp::Lt)
            }
            TokenKind::LtEq => {
                self.advance();
                Some(CmpOp::LtEq)
            }
            TokenKind::Gt => {
                self.advance();
                Some(CmpOp::Gt)
            }
            TokenKind::GtEq => {
                self.advance();
                Some(CmpOp::GtEq)
            }
            TokenKind::In => {
                self.advance();
                Some(CmpOp::In)
            }
            TokenKind::Not if matches!(self.peek_n(1).kind, TokenKind::In) => {
                self.advance();
                self.advance();
                Some(CmpOp::NotIn)
            }
            TokenKind::Is => {
                self.advance();
                if self.eat(&TokenKind::Not) {
                    Some(CmpOp::IsNot)
                } else {
                    Some(CmpOp::Is)
                }
            }
            _ => None,
        }
    }

    fn parse_bit_or_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_bit_xor_expr()?;
        while self.eat(&TokenKind::Pipe) {
            self.skip_newlines();
            let right = self.parse_bit_xor_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op: BinOp::BitOr,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_bit_xor_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_bit_and_expr()?;
        while self.eat(&TokenKind::Caret) {
            self.skip_newlines();
            let right = self.parse_bit_and_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op: BinOp::BitXor,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_bit_and_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_shift_expr()?;
        while self.eat(&TokenKind::Amp) {
            self.skip_newlines();
            let right = self.parse_shift_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op: BinOp::BitAnd,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_shift_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_add_expr()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Shl => BinOp::Shl,
                TokenKind::Shr => BinOp::Shr,
                _ => break,
            };
            self.advance();
            self.skip_newlines();
            let right = self.parse_add_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_add_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_mul_expr()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Plus => BinOp::Add,
                TokenKind::Minus => BinOp::Sub,
                _ => break,
            };
            self.advance();
            self.skip_newlines();
            let right = self.parse_mul_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    fn parse_mul_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut left = self.parse_as_expr()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Star => BinOp::Mul,
                TokenKind::Slash => BinOp::Div,
                TokenKind::SlashSlash => BinOp::FloorDiv,
                TokenKind::Percent => BinOp::Rem,
                _ => break,
            };
            self.advance();
            self.skip_newlines();
            let right = self.parse_as_expr()?;
            let span = left.span;
            left = Expr {
                kind: ExprKind::Binary {
                    op,
                    left: Box::new(left),
                    right: Box::new(right),
                },
                span,
            };
        }
        Ok(left)
    }

    /// Support optional TypeScript `expr as Type` cast assertions transparently.
    fn parse_as_expr(&mut self) -> Result<Expr, ScriptError> {
        let expr = self.parse_unary_expr()?;
        while self.eat(&TokenKind::As) {
            self.skip_single_ts_type()?;
        }
        Ok(expr)
    }

    fn parse_unary_expr(&mut self) -> Result<Expr, ScriptError> {
        let span = self.peek_span();
        match self.peek_kind() {
            TokenKind::Ident(s) if s == "typeof" => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Unary {
                        op: UnaryOp::TypeOf,
                        expr: Box::new(inner),
                    },
                    span,
                })
            }
            TokenKind::Ident(s) if s == "new" => {
                self.advance();
                self.parse_postfix_expr()
            }
            TokenKind::Await => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Await(Box::new(inner)),
                    span,
                })
            }
            TokenKind::Minus => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Unary {
                        op: UnaryOp::Neg,
                        expr: Box::new(inner),
                    },
                    span,
                })
            }
            TokenKind::Plus => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Unary {
                        op: UnaryOp::Pos,
                        expr: Box::new(inner),
                    },
                    span,
                })
            }
            TokenKind::Bang => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Unary {
                        op: UnaryOp::Not,
                        expr: Box::new(inner),
                    },
                    span,
                })
            }
            TokenKind::Tilde => {
                self.advance();
                let inner = self.parse_unary_expr()?;
                Ok(Expr {
                    kind: ExprKind::Unary {
                        op: UnaryOp::BitNot,
                        expr: Box::new(inner),
                    },
                    span,
                })
            }
            TokenKind::PlusPlus | TokenKind::MinusMinus => {
                let op = if matches!(self.advance().kind, TokenKind::PlusPlus) {
                    UpdateOp::Inc
                } else {
                    UpdateOp::Dec
                };
                let operand = self.parse_postfix_expr()?;
                let target = expr_to_assign_target(operand)?;
                Ok(Expr {
                    kind: ExprKind::Update {
                        op,
                        prefix: true,
                        target: Box::new(target),
                    },
                    span,
                })
            }
            _ => self.parse_power_expr(),
        }
    }

    fn parse_power_expr(&mut self) -> Result<Expr, ScriptError> {
        let base = self.parse_postfix_expr()?;
        if self.eat(&TokenKind::StarStar) {
            self.skip_newlines();
            let exp = self.parse_unary_expr()?;
            let span = base.span;
            Ok(Expr {
                kind: ExprKind::Binary {
                    op: BinOp::Pow,
                    left: Box::new(base),
                    right: Box::new(exp),
                },
                span,
            })
        } else {
            Ok(base)
        }
    }

    fn parse_postfix_expr(&mut self) -> Result<Expr, ScriptError> {
        let mut expr = self.parse_primary_expr()?;

        loop {
            // Allow multiline `.method(...)` / `?.method(...)` chains
            if self.peek_across_newline_any(&[TokenKind::Dot, TokenKind::QuestionDot]) {
                self.skip_newlines();
            }

            let span = expr.span;
            if self.eat(&TokenKind::Dot) {
                self.skip_newlines();
                let prop = self.parse_property_name()?;
                expr = Expr {
                    kind: ExprKind::Member {
                        object: Box::new(expr),
                        prop,
                        optional: false,
                    },
                    span,
                };
            } else if self.eat(&TokenKind::QuestionDot) {
                self.skip_newlines();
                if self.eat(&TokenKind::LBracket) {
                    let idx = self.parse_expr()?;
                    self.expect(&TokenKind::RBracket, "Expected `]`")?;
                    expr = Expr {
                        kind: ExprKind::Index {
                            object: Box::new(expr),
                            index: Box::new(idx),
                            optional: true,
                        },
                        span,
                    };
                } else if matches!(self.peek_kind(), TokenKind::LParen) {
                    let args = self.parse_call_args()?;
                    expr = Expr {
                        kind: ExprKind::Call {
                            callee: Box::new(expr),
                            args,
                            optional: true,
                        },
                        span,
                    };
                } else {
                    let prop = self.parse_property_name()?;
                    expr = Expr {
                        kind: ExprKind::Member {
                            object: Box::new(expr),
                            prop,
                            optional: true,
                        },
                        span,
                    };
                }
            } else if self.eat(&TokenKind::LBracket) {
                expr = self.parse_index_or_slice(expr)?;
            } else if matches!(self.peek_kind(), TokenKind::LParen) {
                let args = self.parse_call_args()?;
                expr = Expr {
                    kind: ExprKind::Call {
                        callee: Box::new(expr),
                        args,
                        optional: false,
                    },
                    span,
                };
            } else if matches!(self.peek_kind(), TokenKind::PlusPlus | TokenKind::MinusMinus) {
                let op = if matches!(self.advance().kind, TokenKind::PlusPlus) {
                    UpdateOp::Inc
                } else {
                    UpdateOp::Dec
                };
                let target = expr_to_assign_target(expr)?;
                expr = Expr {
                    kind: ExprKind::Update {
                        op,
                        prefix: false,
                        target: Box::new(target),
                    },
                    span,
                };
            } else {
                break;
            }
        }

        Ok(expr)
    }

    fn parse_property_name(&mut self) -> Result<String, ScriptError> {
        let sp = self.peek_span();
        match self.peek_kind().as_property_name() {
            Some(name) => {
                let s = name.to_owned();
                self.advance();
                Ok(s)
            }
            None => Err(ScriptError::new(
                "SYNTAX_ERROR",
                "Expected property or method name after `.`",
                sp.line,
                sp.col,
            )),
        }
    }

    fn parse_index_or_slice(&mut self, object: Expr) -> Result<Expr, ScriptError> {
        let span = object.span;

        if self.eat(&TokenKind::Colon) {
            let end = if !matches!(self.peek_kind(), TokenKind::Colon | TokenKind::RBracket) {
                Some(Box::new(self.parse_expr()?))
            } else {
                None
            };
            let step = if self.eat(&TokenKind::Colon) {
                if !matches!(self.peek_kind(), TokenKind::RBracket) {
                    Some(Box::new(self.parse_expr()?))
                } else {
                    None
                }
            } else {
                None
            };
            self.expect(&TokenKind::RBracket, "Expected `]` closing slice")?;
            return Ok(Expr {
                kind: ExprKind::Slice {
                    object: Box::new(object),
                    start: None,
                    end,
                    step,
                },
                span,
            });
        }

        let first = self.parse_expr()?;
        if self.eat(&TokenKind::Colon) {
            let end = if !matches!(self.peek_kind(), TokenKind::Colon | TokenKind::RBracket) {
                Some(Box::new(self.parse_expr()?))
            } else {
                None
            };
            let step = if self.eat(&TokenKind::Colon) {
                if !matches!(self.peek_kind(), TokenKind::RBracket) {
                    Some(Box::new(self.parse_expr()?))
                } else {
                    None
                }
            } else {
                None
            };
            self.expect(&TokenKind::RBracket, "Expected `]` closing slice")?;
            Ok(Expr {
                kind: ExprKind::Slice {
                    object: Box::new(object),
                    start: Some(Box::new(first)),
                    end,
                    step,
                },
                span,
            })
        } else {
            self.expect(&TokenKind::RBracket, "Expected `]` closing index")?;
            Ok(Expr {
                kind: ExprKind::Index {
                    object: Box::new(object),
                    index: Box::new(first),
                    optional: false,
                },
                span,
            })
        }
    }

    fn parse_call_args(&mut self) -> Result<Vec<CallArg>, ScriptError> {
        self.expect(&TokenKind::LParen, "Expected `(`")?;
        let mut args = Vec::new();
        while !matches!(self.peek_kind(), TokenKind::RParen | TokenKind::Eof) {
            self.skip_newlines();
            if matches!(self.peek_kind(), TokenKind::RParen) {
                break;
            }
            if self.eat(&TokenKind::StarStar) {
                args.push(CallArg::KwSpread(self.parse_expr()?));
            } else if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
                args.push(CallArg::Spread(self.parse_expr()?));
            } else if self.peek_kind().as_property_name().is_some()
                && matches!(self.peek_n(1).kind, TokenKind::Eq)
            {
                let name = self.peek_kind().as_property_name().unwrap().to_owned();
                self.advance(); // key
                self.advance(); // =
                let value = self.parse_expr()?;
                args.push(CallArg::Keyword { name, value });
            } else {
                let expr = self.parse_expr()?;
                if matches!(self.peek_kind(), TokenKind::For) {
                    let span = expr.span;
                    let clauses = self.parse_comp_clauses()?;
                    args.push(CallArg::Positional(Expr {
                        kind: ExprKind::ListComp {
                            expr: Box::new(expr),
                            clauses,
                        },
                        span,
                    }));
                } else {
                    args.push(CallArg::Positional(expr));
                }
            }
            self.skip_newlines();
            if !self.eat(&TokenKind::Comma) {
                break;
            }
        }
        self.expect(&TokenKind::RParen, "Expected `)` closing argument list")?;
        Ok(args)
    }

    fn parse_primary_expr(&mut self) -> Result<Expr, ScriptError> {
        let tok = self.peek().clone();
        let span = tok.span;

        match tok.kind {
            TokenKind::Null => {
                self.advance();
                Ok(Expr {
                    kind: ExprKind::Null,
                    span,
                })
            }
            TokenKind::Bool(b) => {
                self.advance();
                Ok(Expr {
                    kind: ExprKind::Bool(b),
                    span,
                })
            }
            TokenKind::Number(n) => {
                self.advance();
                Ok(Expr {
                    kind: ExprKind::Number(n),
                    span,
                })
            }
            TokenKind::Str(s) => {
                self.advance();
                // Python adjacent string literal concatenation `"abc" "def"`
                let mut combined = s;
                while let TokenKind::Str(more) = self.peek_kind().clone() {
                    self.advance();
                    combined.push_str(&more);
                }
                Ok(Expr {
                    kind: ExprKind::Str(combined),
                    span,
                })
            }
            TokenKind::TemplateStr(parts) => {
                self.advance();
                let mut nodes = Vec::with_capacity(parts.len());
                for part in parts {
                    match part {
                        TemplatePart::Literal(s) => nodes.push(TemplateNode::Literal(s)),
                        TemplatePart::Expr {
                            src,
                            format_spec,
                            span: part_span,
                        } => {
                            let expr = Self::parse_inline_expr(&src, part_span)?;
                            nodes.push(TemplateNode::Formatted { expr, format_spec });
                        }
                    }
                }
                Ok(Expr {
                    kind: ExprKind::Template(nodes),
                    span,
                })
            }
            TokenKind::Ident(name) => {
                self.advance();
                Ok(Expr {
                    kind: ExprKind::Ident(name),
                    span,
                })
            }
            TokenKind::From => {
                self.advance();
                Ok(Expr {
                    kind: ExprKind::Ident("from".to_owned()),
                    span,
                })
            }
            TokenKind::Function => {
                self.advance();
                let name = if matches!(self.peek_kind(), TokenKind::Ident(_)) {
                    Some(self.parse_ident_name("function expression name")?)
                } else {
                    None
                };
                if matches!(self.peek_kind(), TokenKind::Lt) {
                    self.skip_angle_generics()?;
                }
                let params = self.parse_param_list()?;
                if self.eat(&TokenKind::Colon) {
                    self.skip_type_annotation(&[TokenKind::LBrace])?;
                }
                let body = self.parse_brace_block()?;
                Ok(Expr {
                    kind: ExprKind::Closure {
                        name,
                        params,
                        body,
                        style: ClosureStyle::Js,
                    },
                    span,
                })
            }
            TokenKind::LParen => {
                self.advance();
                if self.eat(&TokenKind::RParen) {
                    return Ok(Expr {
                        kind: ExprKind::List(Vec::new()),
                        span,
                    });
                }
                let first = self.parse_expr()?;
                // Python parenthesized generator expression `(expr for x in iter)`
                if matches!(self.peek_kind(), TokenKind::For) {
                    let clauses = self.parse_comp_clauses()?;
                    self.expect(&TokenKind::RParen, "Expected `)` closing generator expression")?;
                    return Ok(Expr {
                        kind: ExprKind::ListComp {
                            expr: Box::new(first),
                            clauses,
                        },
                        span,
                    });
                }
                // Inline parenthesized assignment `while ((x = arr.pop()))`
                if self.eat(&TokenKind::Eq) {
                    let target = expr_to_assign_target(first)?;
                    let val = self.parse_expr()?;
                    self.expect(&TokenKind::RParen, "Expected `)`")?;
                    return Ok(Expr {
                        kind: ExprKind::AssignExpr {
                            target: Box::new(target),
                            value: Box::new(val),
                        },
                        span,
                    });
                }
                if self.eat(&TokenKind::Comma) {
                    let mut elems = vec![ListElem::Item(first)];
                    while !matches!(self.peek_kind(), TokenKind::RParen | TokenKind::Eof) {
                        elems.push(ListElem::Item(self.parse_expr()?));
                        if !self.eat(&TokenKind::Comma) {
                            break;
                        }
                    }
                    self.expect(&TokenKind::RParen, "Expected `)` closing tuple")?;
                    Ok(Expr {
                        kind: ExprKind::List(elems),
                        span,
                    })
                } else {
                    self.expect(&TokenKind::RParen, "Expected `)`")?;
                    Ok(first)
                }
            }
            TokenKind::LBracket => self.parse_list_or_comprehension(),
            TokenKind::LBrace => self.parse_map_literal(),
            _ => Err(ScriptError::with_hint(
                "SYNTAX_ERROR",
                format!("Unexpected token `{:?}` in expression", tok.kind),
                "Check syntax for mismatched brackets, missing operands, or invalid keywords.",
                span.line,
                span.col,
            )),
        }
    }

    fn parse_list_or_comprehension(&mut self) -> Result<Expr, ScriptError> {
        let span = self.advance().span; // [
        if self.eat(&TokenKind::RBracket) {
            return Ok(Expr {
                kind: ExprKind::List(Vec::new()),
                span,
            });
        }

        if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
            let mut elems = vec![ListElem::Spread(self.parse_expr()?)];
            while self.eat(&TokenKind::Comma) {
                if matches!(self.peek_kind(), TokenKind::RBracket) {
                    break;
                }
                if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
                    elems.push(ListElem::Spread(self.parse_expr()?));
                } else {
                    elems.push(ListElem::Item(self.parse_expr()?));
                }
            }
            self.expect(&TokenKind::RBracket, "Expected `]`")?;
            return Ok(Expr {
                kind: ExprKind::List(elems),
                span,
            });
        }

        let first = self.parse_expr()?;

        // Python list comprehension `[expr for target in iter if cond ...]`
        if matches!(self.peek_kind(), TokenKind::For) {
            let clauses = self.parse_comp_clauses()?;
            self.expect(&TokenKind::RBracket, "Expected `]` closing list comprehension")?;
            return Ok(Expr {
                kind: ExprKind::ListComp {
                    expr: Box::new(first),
                    clauses,
                },
                span,
            });
        }

        let mut elems = vec![ListElem::Item(first)];
        while self.eat(&TokenKind::Comma) {
            if matches!(self.peek_kind(), TokenKind::RBracket) {
                break;
            }
            if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::Star) {
                elems.push(ListElem::Spread(self.parse_expr()?));
            } else {
                elems.push(ListElem::Item(self.parse_expr()?));
            }
        }
        self.expect(&TokenKind::RBracket, "Expected `]` closing list")?;
        Ok(Expr {
            kind: ExprKind::List(elems),
            span,
        })
    }

    fn parse_comp_clauses(&mut self) -> Result<Vec<CompClause>, ScriptError> {
        let mut clauses = Vec::new();
        while self.eat(&TokenKind::For) {
            let pattern = self.parse_for_target_pattern()?;
            self.expect(&TokenKind::In, "Expected `in` inside comprehension")?;
            let iter = self.parse_nullish_or_expr()?;
            let mut filters = Vec::new();
            while self.eat(&TokenKind::If) {
                filters.push(self.parse_nullish_or_expr()?);
            }
            clauses.push(CompClause {
                pattern,
                iter,
                filters,
            });
            self.skip_newlines();
        }
        Ok(clauses)
    }

    fn next_non_newline_kind(&self, start_offset: usize) -> &TokenKind {
        let mut idx = self.pos + start_offset;
        while matches!(
            self.tokens.get(idx).map(|t| &t.kind),
            Some(TokenKind::Newline)
        ) {
            idx += 1;
        }
        self.tokens
            .get(idx)
            .map(|t| &t.kind)
            .unwrap_or(&TokenKind::Eof)
    }

    fn parse_map_literal(&mut self) -> Result<Expr, ScriptError> {
        let span = self.advance().span; // {
        let mut entries = Vec::new();

        while !matches!(self.peek_kind(), TokenKind::RBrace | TokenKind::Eof) {
            self.skip_newlines();
            if matches!(self.peek_kind(), TokenKind::RBrace) {
                break;
            }

            let mut first_comp_kv: Option<(Expr, Expr)> = None;

            if self.eat(&TokenKind::Ellipsis) || self.eat(&TokenKind::StarStar) {
                entries.push(MapEntry::Spread(self.parse_expr()?));
            } else if self.eat(&TokenKind::LBracket) {
                let key_expr = self.parse_expr()?;
                self.expect(&TokenKind::RBracket, "Expected `]` closing computed property key")?;
                self.skip_newlines();
                self.expect(&TokenKind::Colon, "Expected `:` after computed property key")?;
                self.skip_newlines();
                let val = self.parse_expr()?;
                entries.push(MapEntry::Pair(MapKey::Computed(key_expr), val));
            } else if matches!(self.peek_kind(), TokenKind::Str(_))
                && matches!(self.next_non_newline_kind(1), TokenKind::Colon)
            {
                let key_span = self.peek_span();
                let TokenKind::Str(key) = self.advance().kind else {
                    unreachable!()
                };
                self.skip_newlines();
                self.expect(&TokenKind::Colon, "Expected `:` after dictionary string key")?;
                self.skip_newlines();
                let val = self.parse_expr()?;
                if entries.is_empty() {
                    first_comp_kv = Some((
                        Expr {
                            kind: ExprKind::Str(key.clone()),
                            span: key_span,
                        },
                        val.clone(),
                    ));
                }
                entries.push(MapEntry::Pair(MapKey::Static(key), val));
            } else if matches!(self.peek_kind(), TokenKind::Number(_))
                && matches!(self.next_non_newline_kind(1), TokenKind::Colon)
            {
                let key_span = self.peek_span();
                let TokenKind::Number(n) = self.advance().kind else {
                    unreachable!()
                };
                self.skip_newlines();
                self.expect(&TokenKind::Colon, "Expected `:` after numeric key")?;
                self.skip_newlines();
                let val = self.parse_expr()?;
                if entries.is_empty() {
                    first_comp_kv = Some((
                        Expr {
                            kind: ExprKind::Number(n),
                            span: key_span,
                        },
                        val.clone(),
                    ));
                }
                entries.push(MapEntry::Pair(
                    MapKey::Static(crate::value::Value::format_number(n)),
                    val,
                ));
            } else if self.peek_kind().as_property_name().is_some()
                && matches!(
                    self.next_non_newline_kind(1),
                    TokenKind::Colon | TokenKind::LParen | TokenKind::Comma | TokenKind::RBrace
                )
            {
                let key = self.peek_kind().as_property_name().unwrap().to_owned();
                let key_span = self.advance().span;
                self.skip_newlines();
                if self.eat(&TokenKind::Colon) {
                    self.skip_newlines();
                    let val = self.parse_expr()?;
                    if entries.is_empty() {
                        first_comp_kv = Some((
                            Expr {
                                kind: ExprKind::Ident(key.clone()),
                                span: key_span,
                            },
                            val.clone(),
                        ));
                    }
                    entries.push(MapEntry::Pair(MapKey::Static(key), val));
                } else if matches!(self.peek_kind(), TokenKind::LParen) {
                    // JS concise object method `{ foo(a, b) { ... } }`
                    let params = self.parse_param_list()?;
                    let body = self.parse_brace_block()?;
                    let fn_expr = Expr {
                        kind: ExprKind::Closure {
                            name: Some(key.clone()),
                            params,
                            body,
                            style: ClosureStyle::Js,
                        },
                        span: key_span,
                    };
                    entries.push(MapEntry::Pair(MapKey::Static(key), fn_expr));
                } else {
                    // JS shorthand `{ vase, height }`!
                    let val_expr = Expr {
                        kind: ExprKind::Ident(key.clone()),
                        span: key_span,
                    };
                    entries.push(MapEntry::Pair(MapKey::Static(key), val_expr));
                }
            } else {
                let key_expr = self.parse_expr()?;
                self.skip_newlines();
                self.expect(&TokenKind::Colon, "Expected `:` in dictionary literal")?;
                self.skip_newlines();
                let val = self.parse_expr()?;
                if entries.is_empty() {
                    first_comp_kv = Some((key_expr.clone(), val.clone()));
                }
                entries.push(MapEntry::Pair(MapKey::Computed(key_expr), val));
            }

            self.skip_newlines();
            // Python dict comprehension `{k: v for k, v in pairs if cond}`
            if entries.len() == 1 && matches!(self.peek_kind(), TokenKind::For) {
                if let Some((k_expr, v_expr)) = first_comp_kv {
                    let clauses = self.parse_comp_clauses()?;
                    self.skip_newlines();
                    self.expect(&TokenKind::RBrace, "Expected `}` closing dict comprehension")?;
                    return Ok(Expr {
                        kind: ExprKind::DictComp {
                            key: Box::new(k_expr),
                            value: Box::new(v_expr),
                            clauses,
                        },
                        span,
                    });
                }
            }

            if !self.eat(&TokenKind::Comma) {
                break;
            }
        }

        self.skip_newlines();
        self.expect(&TokenKind::RBrace, "Expected `}` closing dictionary/object literal")?;
        Ok(Expr {
            kind: ExprKind::Map(entries),
            span,
        })
    }

    // ---- Helpers & TypeScript Skips ----

    fn peek_across_newline_is(&self, target: &TokenKind) -> bool {
        if !matches!(self.peek_kind(), TokenKind::Newline) {
            return false;
        }
        let mut i = self.pos + 1;
        while matches!(
            self.tokens.get(i).map(|t| &t.kind),
            Some(TokenKind::Newline)
        ) {
            i += 1;
        }
        self.tokens.get(i).map(|t| &t.kind) == Some(target)
    }

    fn peek_across_newline_any(&self, targets: &[TokenKind]) -> bool {
        if !matches!(self.peek_kind(), TokenKind::Newline) {
            return false;
        }
        let mut i = self.pos + 1;
        while matches!(
            self.tokens.get(i).map(|t| &t.kind),
            Some(TokenKind::Newline)
        ) {
            i += 1;
        }
        match self.tokens.get(i).map(|t| &t.kind) {
            Some(k) => targets.contains(k),
            None => false,
        }
    }

    fn find_matching_delim(
        &self,
        open_pos: usize,
        open: &TokenKind,
        close: &TokenKind,
    ) -> Option<usize> {
        let mut depth = 0usize;
        for (i, tok) in self.tokens.iter().enumerate().skip(open_pos) {
            if &tok.kind == open {
                depth += 1;
            } else if &tok.kind == close {
                depth -= 1;
                if depth == 0 {
                    return Some(i);
                }
            }
        }
        None
    }

    fn skip_type_annotation(&mut self, terminators: &[TokenKind]) -> Result<(), ScriptError> {
        let mut depth = 0usize;
        let mut consumed = 0usize;
        while !matches!(self.peek_kind(), TokenKind::Eof) {
            let k = self.peek_kind();
            if depth == 0 && terminators.contains(k) {
                if consumed == 0 {
                    let sp = self.peek_span();
                    return Err(ScriptError::new(
                        "SYNTAX_ERROR",
                        "Expected type annotation after `:`",
                        sp.line,
                        sp.col,
                    ));
                }
                return Ok(());
            }
            match k {
                TokenKind::LParen | TokenKind::LBracket | TokenKind::Lt => depth += 1,
                TokenKind::LBrace => {
                    if depth == 0 && terminators.contains(&TokenKind::LBrace) {
                        return Ok(());
                    }
                    depth += 1;
                }
                TokenKind::RParen | TokenKind::RBracket | TokenKind::RBrace | TokenKind::Gt => {
                    if depth == 0 {
                        return Ok(());
                    }
                    depth -= 1;
                }
                TokenKind::Shr => {
                    // `>>` closing nested generics `Array<Array<number>>`
                    depth = depth.saturating_sub(2);
                }
                _ => {}
            }
            self.advance();
            consumed += 1;
        }
        Ok(())
    }

    fn skip_single_ts_type(&mut self) -> Result<(), ScriptError> {
        // Parse a concise TS type atom (+ `[]` suffixes and `| Atom` unions) for `expr as Type`
        loop {
            match self.peek_kind() {
                TokenKind::Ident(_) | TokenKind::Null | TokenKind::Bool(_) | TokenKind::Str(_) | TokenKind::Number(_) => {
                    self.advance();
                    while self.eat(&TokenKind::Dot) {
                        let _ = self.parse_property_name()?;
                    }
                    if matches!(self.peek_kind(), TokenKind::Lt) {
                        self.skip_angle_generics()?;
                    }
                }
                TokenKind::LBracket => {
                    self.skip_balanced(&TokenKind::LBracket, &TokenKind::RBracket)?;
                }
                TokenKind::LBrace => {
                    self.skip_balanced(&TokenKind::LBrace, &TokenKind::RBrace)?;
                }
                TokenKind::LParen => {
                    self.skip_balanced(&TokenKind::LParen, &TokenKind::RParen)?;
                    if self.eat(&TokenKind::Arrow) {
                        self.skip_single_ts_type()?;
                    }
                }
                _ => break,
            }
            while matches!(self.peek_kind(), TokenKind::LBracket)
                && matches!(self.peek_n(1).kind, TokenKind::RBracket)
            {
                self.advance();
                self.advance();
            }
            if !self.eat(&TokenKind::Pipe) {
                break;
            }
        }
        Ok(())
    }

    fn skip_angle_generics(&mut self) -> Result<(), ScriptError> {
        let mut depth = 0usize;
        while !matches!(self.peek_kind(), TokenKind::Eof) {
            match self.peek_kind() {
                TokenKind::Lt => depth += 1,
                TokenKind::Gt => {
                    depth -= 1;
                    if depth == 0 {
                        self.advance();
                        return Ok(());
                    }
                }
                TokenKind::Shr => {
                    if depth <= 2 {
                        self.advance();
                        return Ok(());
                    }
                    depth -= 2;
                }
                _ => {}
            }
            self.advance();
        }
        Ok(())
    }

    fn skip_balanced(&mut self, open: &TokenKind, close: &TokenKind) -> Result<(), ScriptError> {
        let mut depth = 0usize;
        while !matches!(self.peek_kind(), TokenKind::Eof) {
            if self.peek_kind() == open {
                depth += 1;
            } else if self.peek_kind() == close {
                depth -= 1;
                if depth == 0 {
                    self.advance();
                    return Ok(());
                }
            }
            self.advance();
        }
        Ok(())
    }

    fn skip_ts_type_alias(&mut self) -> Result<(), ScriptError> {
        self.advance(); // type
        let _ = self.parse_ident_name("type alias")?;
        if matches!(self.peek_kind(), TokenKind::Lt) {
            self.skip_angle_generics()?;
        }
        self.expect(&TokenKind::Eq, "Expected `=` in type alias")?;
        self.skip_type_annotation(&[TokenKind::Semi, TokenKind::Newline])?;
        self.consume_stmt_end();
        Ok(())
    }

    fn skip_ts_interface(&mut self) -> Result<(), ScriptError> {
        self.advance(); // interface
        let _ = self.parse_ident_name("interface name")?;
        if matches!(self.peek_kind(), TokenKind::Lt) {
            self.skip_angle_generics()?;
        }
        while !matches!(self.peek_kind(), TokenKind::LBrace | TokenKind::Eof) {
            self.advance();
        }
        if matches!(self.peek_kind(), TokenKind::LBrace) {
            self.skip_balanced(&TokenKind::LBrace, &TokenKind::RBrace)?;
        }
        self.consume_stmt_end();
        Ok(())
    }
}

fn classify_module_import(module: &str, alias: Option<String>) -> ImportStmt {
    match module {
        "rhinoscriptsyntax" | "rs" => ImportStmt::ImportRs {
            alias: alias.unwrap_or_else(|| module.to_owned()),
        },
        "math" => ImportStmt::ImportMath {
            alias: alias.unwrap_or_else(|| "math".to_owned()),
        },
        "json" => ImportStmt::ImportJson {
            alias: alias.unwrap_or_else(|| "json".to_owned()),
        },
        _ => ImportStmt::Noop,
    }
}

fn is_expr_continuation_token(k: &TokenKind) -> bool {
    matches!(
        k,
        TokenKind::Plus
            | TokenKind::Minus
            | TokenKind::Star
            | TokenKind::StarStar
            | TokenKind::Slash
            | TokenKind::SlashSlash
            | TokenKind::Percent
            | TokenKind::EqEq
            | TokenKind::BangEq
            | TokenKind::EqEqEq
            | TokenKind::BangEqEq
            | TokenKind::Lt
            | TokenKind::LtEq
            | TokenKind::Gt
            | TokenKind::GtEq
            | TokenKind::And
            | TokenKind::Or
            | TokenKind::AmpAmp
            | TokenKind::PipePipe
            | TokenKind::QuestionQuestion
            | TokenKind::In
            | TokenKind::Not
            | TokenKind::Is
            | TokenKind::Amp
            | TokenKind::Pipe
            | TokenKind::Caret
            | TokenKind::Shl
            | TokenKind::Shr
            | TokenKind::Dot
            | TokenKind::QuestionDot
            | TokenKind::LBracket
            | TokenKind::LParen
            | TokenKind::Question
            | TokenKind::As
    )
}

fn expr_to_assign_target(expr: Expr) -> Result<AssignTarget, ScriptError> {
    let span = expr.span;
    match expr.kind {
        ExprKind::Ident(name) => Ok(AssignTarget::Ident(name)),
        ExprKind::Index { object, index, .. } => Ok(AssignTarget::Index { object, index }),
        ExprKind::Member { object, prop, .. } => Ok(AssignTarget::Member { object, prop }),
        ExprKind::List(elems) => {
            let mut pat_elems = Vec::with_capacity(elems.len());
            for elem in elems {
                match elem {
                    ListElem::Item(e) => pat_elems.push(expr_to_array_pattern_elem(e)?),
                    ListElem::Spread(Expr {
                        kind: ExprKind::Ident(name),
                        ..
                    }) => pat_elems.push(ArrayPatternElem::Rest(name)),
                    ListElem::Spread(other) => {
                        return Err(ScriptError::new(
                            "SYNTAX_ERROR",
                            "Rest assignment target must be an identifier",
                            other.span.line,
                            other.span.col,
                        ));
                    }
                }
            }
            Ok(AssignTarget::Destructure(BindPattern::Array(pat_elems)))
        }
        _ => Err(ScriptError::new(
            "INVALID_ASSIGNMENT_TARGET",
            "Invalid left-hand side in assignment",
            span.line,
            span.col,
        )),
    }
}

fn expr_to_array_pattern_elem(expr: Expr) -> Result<ArrayPatternElem, ScriptError> {
    let pat = expr_to_bind_pattern(expr)?;
    Ok(ArrayPatternElem::Elem {
        pattern: pat,
        default: None,
    })
}

fn expr_to_bind_pattern(expr: Expr) -> Result<BindPattern, ScriptError> {
    let span = expr.span;
    match expr.kind {
        ExprKind::Ident(name) => Ok(BindPattern::Ident(name)),
        ExprKind::List(elems) => {
            let mut pat_elems = Vec::with_capacity(elems.len());
            for elem in elems {
                match elem {
                    ListElem::Item(e) => pat_elems.push(expr_to_array_pattern_elem(e)?),
                    ListElem::Spread(Expr {
                        kind: ExprKind::Ident(name),
                        ..
                    }) => pat_elems.push(ArrayPatternElem::Rest(name)),
                    ListElem::Spread(other) => {
                        return Err(ScriptError::new(
                            "SYNTAX_ERROR",
                            "Rest destructuring target must be an identifier",
                            other.span.line,
                            other.span.col,
                        ));
                    }
                }
            }
            Ok(BindPattern::Array(pat_elems))
        }
        _ => Err(ScriptError::new(
            "INVALID_ASSIGNMENT_TARGET",
            "Invalid destructuring assignment target",
            span.line,
            span.col,
        )),
    }
}

fn offset_span(span: &mut Span, base: Span) {
    if span.line == 1 {
        span.col = base.col + span.col - 1;
    }
    span.line = base.line + span.line - 1;
}

fn offset_error(err: &mut ScriptError, base: Span) {
    if err.line == 1 {
        err.col = base.col + err.col - 1;
    }
    err.line = base.line + err.line - 1;
}
