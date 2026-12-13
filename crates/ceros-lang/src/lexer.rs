use crate::eval::ScriptError;

/// 1-based source location (`line >= 1`, `col >= 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Span {
    pub line: usize,
    pub col: usize,
}

impl Span {
    #[inline]
    pub const fn new(line: usize, col: usize) -> Self {
        Self { line, col }
    }
}

/// Segment inside a Python `f"..."` string or JS `` `...` `` template literal.
#[derive(Debug, Clone, PartialEq)]
pub enum TemplatePart {
    Literal(String),
    Expr {
        src: String,
        format_spec: Option<String>,
        span: Span,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub enum TokenKind {
    // Literals
    Number(f64),
    Str(String),
    TemplateStr(Vec<TemplatePart>),
    Bool(bool),
    Null,
    Ident(String),

    // Layout
    Newline,
    Indent,
    Dedent,
    Eof,

    // Keywords
    If,
    Elif,
    Else,
    For,
    In,
    While,
    Break,
    Continue,
    Def,
    Function,
    Lambda,
    Return,
    Await,
    Pass,
    Global,
    Nonlocal,
    Import,
    From,
    As,
    Const,
    Let,
    Var,
    And,
    Or,
    Not,
    Is,

    // Operators
    Plus,         // +
    Minus,        // -
    Star,         // *
    StarStar,     // **
    Slash,        // /
    SlashSlash,   // //
    Percent,      // %
    PlusPlus,     // ++
    MinusMinus,   // --
    Eq,           // =
    PlusEq,       // +=
    MinusEq,      // -=
    StarEq,       // *=
    StarStarEq,   // **=
    SlashEq,      // /=
    SlashSlashEq, // //=
    PercentEq,    // %=
    EqEq,         // ==
    BangEq,       // !=
    EqEqEq,       // ===
    BangEqEq,     // !==
    Lt,           // <
    LtEq,         // <=
    Gt,           // >
    GtEq,         // >=
    AmpAmp,       // &&
    PipePipe,     // ||
    QuestionQuestion, // ??
    Bang,         // !
    Amp,          // &
    Pipe,         // |
    Caret,        // ^
    Tilde,        // ~
    Shl,          // <<
    Shr,          // >>
    Arrow,        // =>
    ThinArrow,    // ->
    Question,     // ?
    QuestionDot,  // ?.
    Ellipsis,     // ...

    // Delimiters & punctuation
    LParen,   // (
    RParen,   // )
    LBracket, // [
    RBracket, // ]
    LBrace,   // {
    RBrace,   // }
    Comma,    // ,
    Colon,    // :
    Semi,     // ;
    Dot,      // .
}

impl TokenKind {
    /// If this token is an identifier or keyword usable as a member/property name, return its string.
    pub fn as_property_name(&self) -> Option<&str> {
        match self {
            TokenKind::Ident(s) => Some(s.as_str()),
            TokenKind::If => Some("if"),
            TokenKind::Elif => Some("elif"),
            TokenKind::Else => Some("else"),
            TokenKind::For => Some("for"),
            TokenKind::In => Some("in"),
            TokenKind::While => Some("while"),
            TokenKind::Break => Some("break"),
            TokenKind::Continue => Some("continue"),
            TokenKind::Def => Some("def"),
            TokenKind::Function => Some("function"),
            TokenKind::Lambda => Some("lambda"),
            TokenKind::Return => Some("return"),
            TokenKind::Await => Some("await"),
            TokenKind::Pass => Some("pass"),
            TokenKind::Global => Some("global"),
            TokenKind::Nonlocal => Some("nonlocal"),
            TokenKind::Import => Some("import"),
            TokenKind::From => Some("from"),
            TokenKind::As => Some("as"),
            TokenKind::Const => Some("const"),
            TokenKind::Let => Some("let"),
            TokenKind::Var => Some("var"),
            TokenKind::And => Some("and"),
            TokenKind::Or => Some("or"),
            TokenKind::Not => Some("not"),
            TokenKind::Is => Some("is"),
            TokenKind::Bool(true) => Some("true"),
            TokenKind::Bool(false) => Some("false"),
            TokenKind::Null => Some("null"),
            _ => None,
        }
    }

    pub fn can_precede_binary_op(&self) -> bool {
        matches!(
            self,
            TokenKind::Number(_)
                | TokenKind::Str(_)
                | TokenKind::TemplateStr(_)
                | TokenKind::Bool(_)
                | TokenKind::Null
                | TokenKind::Ident(_)
                | TokenKind::From
                | TokenKind::RParen
                | TokenKind::RBracket
                | TokenKind::RBrace
                | TokenKind::PlusPlus
                | TokenKind::MinusMinus
        )
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Token {
    pub kind: TokenKind,
    pub span: Span,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Delim {
    Paren,
    Bracket,
    Brace,
}

pub struct Lexer<'a> {
    src: &'a str,
    chars: Vec<(usize, char)>,
    pos: usize,
    line: usize,
    col: usize,
}

impl<'a> Lexer<'a> {
    pub fn new(src: &'a str) -> Self {
        Self {
            src,
            chars: src.char_indices().collect(),
            pos: 0,
            line: 1,
            col: 1,
        }
    }

    pub fn tokenize(src: &'a str) -> Result<Vec<Token>, ScriptError> {
        Self::new(src).lex_all()
    }

    #[inline]
    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).map(|(_, c)| *c)
    }

    #[inline]
    fn peek_n(&self, offset: usize) -> Option<char> {
        self.chars.get(self.pos + offset).map(|(_, c)| *c)
    }

    #[inline]
    fn byte_offset(&self) -> usize {
        self.chars
            .get(self.pos)
            .map(|(idx, _)| *idx)
            .unwrap_or(self.src.len())
    }

    fn advance(&mut self) -> Option<char> {
        let (_, ch) = *self.chars.get(self.pos)?;
        self.pos += 1;
        if ch == '\n' {
            self.line += 1;
            self.col = 1;
        } else {
            self.col += 1;
        }
        Some(ch)
    }

    fn lex_all(mut self) -> Result<Vec<Token>, ScriptError> {
        let mut tokens: Vec<Token> = Vec::new();
        let mut delim_stack: Vec<Delim> = Vec::new();
        let mut indent_stack: Vec<usize> = vec![0];
        let mut pending_colon = false;
        let mut ternary_depth: usize = 0;
        let mut at_line_start = true;
        let mut stmt_is_js = false;
        let mut line_has_py_header = false;
        let mut last_on_line: Option<TokenKind> = None;

        while self.pos < self.chars.len() {
            // Handle leading indentation on physical line starts when not inside () / [] / {}
            if at_line_start {
                at_line_start = false;
                if delim_stack.is_empty() {
                    let line_num = self.line;
                    let mut indent = 0usize;
                    let saved_pos = self.pos;
                    let saved_col = self.col;
                    while let Some(c) = self.peek() {
                        if c == ' ' {
                            indent += 1;
                            self.advance();
                        } else if c == '\t' {
                            indent = (indent / 4 + 1) * 4;
                            self.advance();
                        } else if c == '\r' {
                            self.advance();
                        } else {
                            break;
                        }
                    }

                    // Blank line or comment-only line does not alter indentation!
                    match self.peek() {
                        None => break,
                        Some('\n') => {
                            self.advance();
                            at_line_start = true;
                            continue;
                        }
                        Some('#') => {
                            self.skip_to_eol();
                            continue;
                        }
                        Some('/') if self.peek_n(1) == Some('/') => {
                            self.skip_to_eol();
                            continue;
                        }
                        Some('/') if self.peek_n(1) == Some('*') => {
                            // Could be block comment spanning line or inline; restore if code follows on same line
                            if self.block_comment_covers_rest_of_line() {
                                self.skip_block_comment()?;
                                if self.peek() == Some('\r') {
                                    self.advance();
                                }
                                if self.peek() == Some('\n') {
                                    self.advance();
                                    at_line_start = true;
                                }
                                continue;
                            }
                            let _ = (saved_pos, saved_col);
                        }
                        _ => {}
                    }

                    let current_indent = *indent_stack.last().unwrap_or(&0);
                    if indent > current_indent {
                        if pending_colon {
                            indent_stack.push(indent);
                            tokens.push(Token {
                                kind: TokenKind::Indent,
                                span: Span::new(line_num, 1),
                            });
                        }
                    } else if indent < current_indent {
                        while let Some(&top) = indent_stack.last() {
                            if indent < top {
                                indent_stack.pop();
                                tokens.push(Token {
                                    kind: TokenKind::Dedent,
                                    span: Span::new(line_num, 1),
                                });
                            } else {
                                break;
                            }
                        }
                    }
                    pending_colon = false;
                }
            }

            let span = Span::new(self.line, self.col);
            let ch = match self.peek() {
                Some(c) => c,
                None => break,
            };

            // Horizontal whitespace & line continuations
            if ch == ' ' || ch == '\t' || ch == '\r' {
                self.advance();
                continue;
            }
            if ch == '\\' {
                if self.peek_n(1) == Some('\n') {
                    self.advance();
                    self.advance();
                    continue;
                }
                if self.peek_n(1) == Some('\r') && self.peek_n(2) == Some('\n') {
                    self.advance();
                    self.advance();
                    self.advance();
                    continue;
                }
            }

            // Newline
            if ch == '\n' {
                self.advance();
                at_line_start = true;
                stmt_is_js = false;
                line_has_py_header = false;
                ternary_depth = 0;
                last_on_line = None;

                let emit_nl = match delim_stack.last() {
                    None | Some(Delim::Brace) => true,
                    Some(Delim::Paren) | Some(Delim::Bracket) => false,
                };
                if emit_nl && !matches!(tokens.last().map(|t| &t.kind), Some(TokenKind::Newline) | None) {
                    tokens.push(Token {
                        kind: TokenKind::Newline,
                        span,
                    });
                }
                continue;
            }

            // Python `#` comment
            if ch == '#' {
                self.skip_to_eol();
                continue;
            }

            // JS `/* ... */` block comment
            if ch == '/' && self.peek_n(1) == Some('*') {
                self.skip_block_comment()?;
                continue;
            }

            // Disambiguate JS `//` comment vs Python `//` floor division (and `//=`)
            if ch == '/' && self.peek_n(1) == Some('/') {
                if self.peek_n(2) == Some('=') {
                    self.advance();
                    self.advance();
                    self.advance();
                    pending_colon = false;
                    let kind = TokenKind::SlashSlashEq;
                    last_on_line = Some(kind.clone());
                    tokens.push(Token { kind, span });
                    continue;
                }

                let prev_allows_binop = last_on_line
                    .as_ref()
                    .map(|k| k.can_precede_binary_op())
                    .unwrap_or(false);

                if !prev_allows_binop
                    || stmt_is_js
                    || self.looks_like_js_line_comment(line_has_py_header)
                {
                    self.skip_to_eol();
                    continue;
                } else {
                    self.advance();
                    self.advance();
                    pending_colon = false;
                    let kind = TokenKind::SlashSlash;
                    last_on_line = Some(kind.clone());
                    tokens.push(Token { kind, span });
                    continue;
                }
            }

            // Python prefixed strings: f"...", r"...", fr"...", rf"..."
            if (ch == 'f' || ch == 'F' || ch == 'r' || ch == 'R')
                && self.is_prefixed_string_start()
            {
                let mut is_f = false;
                let mut is_r = false;
                let p1 = self.advance().unwrap();
                if p1 == 'f' || p1 == 'F' {
                    is_f = true;
                } else {
                    is_r = true;
                }
                if let Some(p2) = self.peek() {
                    if p2 == 'f' || p2 == 'F' || p2 == 'r' || p2 == 'R' {
                        self.advance();
                        if p2 == 'f' || p2 == 'F' {
                            is_f = true;
                        } else {
                            is_r = true;
                        }
                    }
                }
                let kind = if is_f {
                    self.lex_fstring(is_r, span)?
                } else {
                    TokenKind::Str(self.lex_quoted_string(is_r, span)?)
                };
                pending_colon = false;
                last_on_line = Some(kind.clone());
                tokens.push(Token { kind, span });
                continue;
            }

            // Regular strings '...' / "..." / '''...''' / """..."""
            if ch == '"' || ch == '\'' {
                let s = self.lex_quoted_string(false, span)?;
                let kind = TokenKind::Str(s);
                pending_colon = false;
                last_on_line = Some(kind.clone());
                tokens.push(Token { kind, span });
                continue;
            }

            // JS template literal `...${expr}...`
            if ch == '`' {
                let kind = self.lex_backtick_template(span)?;
                pending_colon = false;
                last_on_line = Some(kind.clone());
                tokens.push(Token { kind, span });
                continue;
            }

            // Numbers (42, 3.14, .5, 0xff, 1e-5)
            if ch.is_ascii_digit()
                || (ch == '.' && self.peek_n(1).map(|c| c.is_ascii_digit()).unwrap_or(false))
            {
                let n = self.lex_number(span)?;
                let kind = TokenKind::Number(n);
                pending_colon = false;
                last_on_line = Some(kind.clone());
                tokens.push(Token { kind, span });
                continue;
            }

            // Identifiers & keywords
            if is_ident_start(ch) {
                let ident = self.lex_ident();
                let kind = match ident.as_str() {
                    "True" | "true" => TokenKind::Bool(true),
                    "False" | "false" => TokenKind::Bool(false),
                    "None" | "null" | "undefined" => TokenKind::Null,
                    "if" => TokenKind::If,
                    "elif" => TokenKind::Elif,
                    "else" => TokenKind::Else,
                    "for" => TokenKind::For,
                    "in" => TokenKind::In,
                    "while" => TokenKind::While,
                    "break" => TokenKind::Break,
                    "continue" => TokenKind::Continue,
                    "def" => TokenKind::Def,
                    "function" => TokenKind::Function,
                    "lambda" => TokenKind::Lambda,
                    "return" => TokenKind::Return,
                    "await" => TokenKind::Await,
                    "pass" => TokenKind::Pass,
                    "global" => TokenKind::Global,
                    "nonlocal" => TokenKind::Nonlocal,
                    "import" => TokenKind::Import,
                    "from" => TokenKind::From,
                    "as" => TokenKind::As,
                    "const" => TokenKind::Const,
                    "let" => TokenKind::Let,
                    "var" => TokenKind::Var,
                    "and" => TokenKind::And,
                    "or" => TokenKind::Or,
                    "not" => TokenKind::Not,
                    "is" => TokenKind::Is,
                    _ => TokenKind::Ident(ident),
                };

                if last_on_line.is_none() {
                    if matches!(
                        kind,
                        TokenKind::Const | TokenKind::Let | TokenKind::Var | TokenKind::Function
                    ) {
                        stmt_is_js = true;
                    }
                    if matches!(
                        kind,
                        TokenKind::If
                            | TokenKind::Elif
                            | TokenKind::Else
                            | TokenKind::For
                            | TokenKind::While
                            | TokenKind::Def
                    ) {
                        line_has_py_header = true;
                    }
                }

                pending_colon = false;
                last_on_line = Some(kind.clone());
                tokens.push(Token { kind, span });
                continue;
            }

            // Punctuation & operators
            self.advance();
            let kind = match ch {
                '(' => {
                    delim_stack.push(Delim::Paren);
                    TokenKind::LParen
                }
                ')' => {
                    if matches!(delim_stack.last(), Some(Delim::Paren)) {
                        delim_stack.pop();
                    }
                    TokenKind::RParen
                }
                '[' => {
                    delim_stack.push(Delim::Bracket);
                    TokenKind::LBracket
                }
                ']' => {
                    if matches!(delim_stack.last(), Some(Delim::Bracket)) {
                        delim_stack.pop();
                    }
                    TokenKind::RBracket
                }
                '{' => {
                    delim_stack.push(Delim::Brace);
                    stmt_is_js = false;
                    TokenKind::LBrace
                }
                '}' => {
                    if matches!(delim_stack.last(), Some(Delim::Brace)) {
                        delim_stack.pop();
                    }
                    stmt_is_js = false;
                    TokenKind::RBrace
                }
                ',' => TokenKind::Comma,
                ';' => {
                    stmt_is_js = false;
                    ternary_depth = 0;
                    TokenKind::Semi
                }
                ':' => {
                    if delim_stack.is_empty() {
                        if ternary_depth > 0 {
                            ternary_depth -= 1;
                            pending_colon = false;
                        } else {
                            pending_colon = true;
                        }
                    }
                    last_on_line = Some(TokenKind::Colon);
                    tokens.push(Token {
                        kind: TokenKind::Colon,
                        span,
                    });
                    continue;
                }
                '.' => {
                    if self.peek() == Some('.') && self.peek_n(1) == Some('.') {
                        self.advance();
                        self.advance();
                        TokenKind::Ellipsis
                    } else {
                        TokenKind::Dot
                    }
                }
                '?' => {
                    if self.peek() == Some('?') {
                        self.advance();
                        TokenKind::QuestionQuestion
                    } else if self.peek() == Some('.')
                        && !self
                            .peek_n(1)
                            .map(|c| c.is_ascii_digit())
                            .unwrap_or(false)
                    {
                        self.advance();
                        TokenKind::QuestionDot
                    } else {
                        if delim_stack.is_empty() {
                            ternary_depth += 1;
                        }
                        TokenKind::Question
                    }
                }
                '+' => {
                    if self.peek() == Some('+') {
                        self.advance();
                        TokenKind::PlusPlus
                    } else if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::PlusEq
                    } else {
                        TokenKind::Plus
                    }
                }
                '-' => {
                    if self.peek() == Some('-') {
                        self.advance();
                        TokenKind::MinusMinus
                    } else if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::MinusEq
                    } else if self.peek() == Some('>') {
                        self.advance();
                        TokenKind::ThinArrow
                    } else {
                        TokenKind::Minus
                    }
                }
                '*' => {
                    if self.peek() == Some('*') {
                        self.advance();
                        if self.peek() == Some('=') {
                            self.advance();
                            TokenKind::StarStarEq
                        } else {
                            TokenKind::StarStar
                        }
                    } else if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::StarEq
                    } else {
                        TokenKind::Star
                    }
                }
                '/' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::SlashEq
                    } else {
                        TokenKind::Slash
                    }
                }
                '%' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::PercentEq
                    } else {
                        TokenKind::Percent
                    }
                }
                '=' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        if self.peek() == Some('=') {
                            self.advance();
                            TokenKind::EqEqEq
                        } else {
                            TokenKind::EqEq
                        }
                    } else if self.peek() == Some('>') {
                        self.advance();
                        TokenKind::Arrow
                    } else {
                        TokenKind::Eq
                    }
                }
                '!' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        if self.peek() == Some('=') {
                            self.advance();
                            TokenKind::BangEqEq
                        } else {
                            TokenKind::BangEq
                        }
                    } else {
                        TokenKind::Bang
                    }
                }
                '<' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::LtEq
                    } else if self.peek() == Some('<') {
                        self.advance();
                        TokenKind::Shl
                    } else {
                        TokenKind::Lt
                    }
                }
                '>' => {
                    if self.peek() == Some('=') {
                        self.advance();
                        TokenKind::GtEq
                    } else if self.peek() == Some('>') {
                        self.advance();
                        TokenKind::Shr
                    } else {
                        TokenKind::Gt
                    }
                }
                '&' => {
                    if self.peek() == Some('&') {
                        self.advance();
                        TokenKind::AmpAmp
                    } else {
                        TokenKind::Amp
                    }
                }
                '|' => {
                    if self.peek() == Some('|') {
                        self.advance();
                        TokenKind::PipePipe
                    } else {
                        TokenKind::Pipe
                    }
                }
                '^' => TokenKind::Caret,
                '~' => TokenKind::Tilde,
                other => {
                    return Err(ScriptError::with_hint(
                        "SYNTAX_ERROR",
                        format!("Unexpected character `{other}`"),
                        "Remove or replace the invalid character.",
                        span.line,
                        span.col,
                    ));
                }
            };

            pending_colon = false;
            last_on_line = Some(kind.clone());
            tokens.push(Token { kind, span });
        }

        let eof_span = Span::new(self.line, self.col);
        if !matches!(tokens.last().map(|t| &t.kind), Some(TokenKind::Newline) | None) {
            tokens.push(Token {
                kind: TokenKind::Newline,
                span: eof_span,
            });
        }
        while indent_stack.len() > 1 {
            indent_stack.pop();
            tokens.push(Token {
                kind: TokenKind::Dedent,
                span: eof_span,
            });
        }
        tokens.push(Token {
            kind: TokenKind::Eof,
            span: eof_span,
        });

        Ok(tokens)
    }

    fn skip_to_eol(&mut self) {
        while let Some(c) = self.peek() {
            if c == '\n' {
                break;
            }
            self.advance();
        }
    }

    fn block_comment_covers_rest_of_line(&self) -> bool {
        let mut idx = self.pos + 2;
        while let Some(&(_, c)) = self.chars.get(idx) {
            if c == '\n' {
                return true;
            }
            if c == '*' && self.chars.get(idx + 1).map(|(_, n)| *n) == Some('/') {
                idx += 2;
                while let Some(&(_, after)) = self.chars.get(idx) {
                    if after == '\n' {
                        return true;
                    }
                    if after != ' ' && after != '\t' && after != '\r' {
                        return false;
                    }
                    idx += 1;
                }
                return true;
            }
            idx += 1;
        }
        true
    }

    fn skip_block_comment(&mut self) -> Result<(), ScriptError> {
        let start = Span::new(self.line, self.col);
        self.advance(); // /
        self.advance(); // *
        while let Some(c) = self.advance() {
            if c == '*' && self.peek() == Some('/') {
                self.advance();
                return Ok(());
            }
        }
        Err(ScriptError::with_hint(
            "UNTERMINATED_COMMENT",
            "Unterminated `/* ... */` block comment",
            "Close the block comment with `*/`.",
            start.line,
            start.col,
        ))
    }

    /// Heuristic lookahead from current `//` position to decide whether `//` is a
    /// JS trailing comment (`x = 10 // radius in mm`) or Python floor division (`x = n // 2`).
    fn looks_like_js_line_comment(&self, line_has_py_header: bool) -> bool {
        let start_byte = self.byte_offset();
        let after_slashes = match self.src.get(start_byte + 2..) {
            Some(s) => s,
            None => return true,
        };
        let line_rest = after_slashes.split('\n').next().unwrap_or("");
        // Strip any trailing Python `#` comment outside quotes
        let trimmed = line_rest.trim();
        if trimmed.is_empty() {
            return true;
        }

        let mut chars = trimmed.chars().peekable();
        let first = *chars.peek().unwrap();
        let valid_rhs_start = first.is_ascii_digit()
            || is_ident_start(first)
            || matches!(first, '(' | '+' | '-' | '~');
        if !valid_rhs_start {
            return true;
        }

        // Scan lightweight words/operators on `trimmed` to detect prose comments like
        // `// radius 10`, `// outer ring`, `// TODO: fix`, etc.
        let bytes = trimmed.as_bytes();
        let mut i = 0usize;
        let mut prev_was_value = false;
        while i < bytes.len() {
            let b = bytes[i];
            if b == b' ' || b == b'\t' || b == b'\r' {
                i += 1;
                continue;
            }
            if b == b'#' {
                break;
            }
            if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                // `n // 2 // 3` chained floor division vs `///`
                if i == 0 {
                    return true;
                }
                prev_was_value = false;
                i += 2;
                continue;
            }
            if b == b'"' || b == b'\'' {
                // Floor division never divides by a string literal; prose comments have apostrophes!
                return true;
            }
            if b.is_ascii_digit() {
                if prev_was_value {
                    return true;
                }
                while i < bytes.len()
                    && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'.' || bytes[i] == b'_')
                {
                    i += 1;
                }
                prev_was_value = true;
                continue;
            }
            if (b as char).is_ascii_alphabetic() || b == b'_' {
                let start = i;
                while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                    i += 1;
                }
                let word = &trimmed[start..i];
                let is_kw_op = matches!(
                    word,
                    "and" | "or" | "not" | "in" | "is" | "if" | "else" | "for"
                );
                if is_kw_op {
                    prev_was_value = false;
                } else {
                    if prev_was_value {
                        // Two consecutive identifiers/numbers without an operator = English comment!
                        return true;
                    }
                    prev_was_value = true;
                }
                continue;
            }
            if b == b':' {
                // Trailing `:` is valid at end of `if i // 2 == 0:` or slice, not `// TODO: fix`
                let after_colon = trimmed[i + 1..].trim();
                if !line_has_py_header && !after_colon.is_empty() && !after_colon.starts_with('#') {
                    return true;
                }
                prev_was_value = false;
                i += 1;
                continue;
            }
            if matches!(b, b')' | b']' | b'}') {
                i += 1;
                continue;
            }
            if matches!(
                b,
                b'+' | b'-'
                    | b'*'
                    | b'/'
                    | b'%'
                    | b'('
                    | b'['
                    | b','
                    | b';'
                    | b'<'
                    | b'>'
                    | b'='
                    | b'!'
                    | b'&'
                    | b'|'
                    | b'^'
                    | b'~'
                    | b'.'
                    | b'?'
            ) {
                if b == b'.' && i + 1 < bytes.len() && (bytes[i + 1] == b' ' || bytes[i + 1] == b'\t')
                {
                    // Sentence period followed by space (`// compute radius. then ...`)
                    return true;
                }
                if (b == b'?' || b == b'!') && i + 1 == bytes.len() {
                    return true;
                }
                prev_was_value = false;
                i += 1;
                continue;
            }
            // Any other punctuation (`@`, `$`, etc.) indicates prose comment
            return true;
        }

        false
    }

    fn is_prefixed_string_start(&self) -> bool {
        match self.peek_n(1) {
            Some('"' | '\'') => true,
            Some('f' | 'F' | 'r' | 'R') => {
                let c0 = self.peek().unwrap().to_ascii_lowercase();
                let c1 = self.peek_n(1).unwrap().to_ascii_lowercase();
                c0 != c1 && matches!(self.peek_n(2), Some('"' | '\''))
            }
            _ => false,
        }
    }

    fn lex_quoted_string(&mut self, raw: bool, start: Span) -> Result<String, ScriptError> {
        let quote = self.advance().unwrap();
        let triple = self.peek() == Some(quote) && self.peek_n(1) == Some(quote);
        if triple {
            self.advance();
            self.advance();
        }

        let mut out = String::new();
        while let Some(c) = self.advance() {
            if triple {
                if c == quote && self.peek() == Some(quote) && self.peek_n(1) == Some(quote) {
                    self.advance();
                    self.advance();
                    return Ok(out);
                }
            } else if c == quote {
                return Ok(out);
            } else if c == '\n' {
                return Err(ScriptError::with_hint(
                    "UNTERMINATED_STRING",
                    "Unterminated string literal",
                    format!("Close the string literal with `{quote}`."),
                    start.line,
                    start.col,
                ));
            }

            if c == '\\' && !raw {
                let esc = self.lex_escape(start)?;
                if let Some(ec) = esc {
                    out.push(ec);
                }
            } else {
                out.push(c);
            }
        }

        Err(ScriptError::with_hint(
            "UNTERMINATED_STRING",
            "Unterminated string literal",
            format!("Close the string literal with `{quote}`."),
            start.line,
            start.col,
        ))
    }

    fn lex_fstring(&mut self, raw: bool, start: Span) -> Result<TokenKind, ScriptError> {
        let quote = self.advance().unwrap();
        let triple = self.peek() == Some(quote) && self.peek_n(1) == Some(quote);
        if triple {
            self.advance();
            self.advance();
        }

        let mut parts: Vec<TemplatePart> = Vec::new();
        let mut lit = String::new();

        while let Some(c) = self.advance() {
            if triple {
                if c == quote && self.peek() == Some(quote) && self.peek_n(1) == Some(quote) {
                    self.advance();
                    self.advance();
                    if !lit.is_empty() || parts.is_empty() {
                        parts.push(TemplatePart::Literal(lit));
                    }
                    return Ok(TokenKind::TemplateStr(parts));
                }
            } else if c == quote {
                if !lit.is_empty() || parts.is_empty() {
                    parts.push(TemplatePart::Literal(lit));
                }
                return Ok(TokenKind::TemplateStr(parts));
            } else if c == '\n' {
                return Err(ScriptError::with_hint(
                    "UNTERMINATED_STRING",
                    "Unterminated f-string literal",
                    format!("Close the f-string with `{quote}`."),
                    start.line,
                    start.col,
                ));
            }

            if c == '{' {
                if self.peek() == Some('{') {
                    self.advance();
                    lit.push('{');
                    continue;
                }
                if !lit.is_empty() {
                    parts.push(TemplatePart::Literal(std::mem::take(&mut lit)));
                }
                let expr_span = Span::new(self.line, self.col);
                let (src, format_spec) = self.read_fstring_interpolation(expr_span)?;
                parts.push(TemplatePart::Expr {
                    src,
                    format_spec,
                    span: expr_span,
                });
                continue;
            }
            if c == '}' {
                if self.peek() == Some('}') {
                    self.advance();
                    lit.push('}');
                    continue;
                }
                return Err(ScriptError::with_hint(
                    "SYNTAX_ERROR",
                    "Single `}` is not allowed inside f-string literal",
                    "Use `}}` to include a literal brace.",
                    self.line,
                    self.col,
                ));
            }
            if c == '\\' && !raw {
                if let Some(ec) = self.lex_escape(start)? {
                    lit.push(ec);
                }
            } else {
                lit.push(c);
            }
        }

        Err(ScriptError::with_hint(
            "UNTERMINATED_STRING",
            "Unterminated f-string literal",
            format!("Close the f-string with `{quote}`."),
            start.line,
            start.col,
        ))
    }

    fn read_fstring_interpolation(
        &mut self,
        start: Span,
    ) -> Result<(String, Option<String>), ScriptError> {
        let mut expr_src = String::new();
        let mut fmt_spec: Option<String> = None;
        let mut depth = 0usize;
        let mut in_fmt = false;

        while let Some(c) = self.advance() {
            if c == '\'' || c == '"' {
                let target = if in_fmt {
                    fmt_spec.as_mut().unwrap()
                } else {
                    &mut expr_src
                };
                target.push(c);
                while let Some(sc) = self.advance() {
                    target.push(sc);
                    if sc == '\\' {
                        if let Some(nc) = self.advance() {
                            target.push(nc);
                        }
                    } else if sc == c {
                        break;
                    }
                }
                continue;
            }
            if matches!(c, '(' | '[' | '{') {
                depth += 1;
            } else if matches!(c, ')' | ']') {
                depth = depth.saturating_sub(1);
            } else if c == '}' {
                if depth == 0 {
                    let trimmed = expr_src.trim();
                    if trimmed.is_empty() {
                        return Err(ScriptError::with_hint(
                            "SYNTAX_ERROR",
                            "Empty `{}` expression inside f-string",
                            "Provide an expression inside `{expr}` or escape braces as `{{}}`.",
                            start.line,
                            start.col,
                        ));
                    }
                    return Ok((expr_src, fmt_spec));
                }
                depth -= 1;
            } else if !in_fmt && depth == 0 && c == ':' {
                in_fmt = true;
                fmt_spec = Some(String::new());
                continue;
            } else if !in_fmt
                && depth == 0
                && c == '!'
                && matches!(self.peek(), Some('r' | 's' | 'a'))
                && matches!(self.peek_n(1), Some(':' | '}'))
            {
                let conv = self.advance().unwrap();
                fmt_spec = Some(format!("!{conv}"));
                if self.peek() == Some(':') {
                    self.advance();
                }
                in_fmt = true;
                continue;
            }

            if in_fmt {
                fmt_spec.as_mut().unwrap().push(c);
            } else {
                expr_src.push(c);
            }
        }

        Err(ScriptError::with_hint(
            "SYNTAX_ERROR",
            "Unterminated `{...}` interpolation in f-string",
            "Add a matching `}` to close the f-string expression.",
            start.line,
            start.col,
        ))
    }

    fn lex_backtick_template(&mut self, start: Span) -> Result<TokenKind, ScriptError> {
        self.advance(); // opening `
        let mut parts: Vec<TemplatePart> = Vec::new();
        let mut lit = String::new();

        while let Some(c) = self.advance() {
            if c == '`' {
                if !lit.is_empty() || parts.is_empty() {
                    parts.push(TemplatePart::Literal(lit));
                }
                return Ok(TokenKind::TemplateStr(parts));
            }
            if c == '\\' {
                if let Some(ec) = self.lex_escape(start)? {
                    lit.push(ec);
                }
                continue;
            }
            if c == '$' && self.peek() == Some('{') {
                self.advance(); // {
                if !lit.is_empty() {
                    parts.push(TemplatePart::Literal(std::mem::take(&mut lit)));
                }
                let expr_span = Span::new(self.line, self.col);
                let src = self.read_balanced_braces(expr_span)?;
                parts.push(TemplatePart::Expr {
                    src,
                    format_spec: None,
                    span: expr_span,
                });
                continue;
            }
            lit.push(c);
        }

        Err(ScriptError::with_hint(
            "UNTERMINATED_STRING",
            "Unterminated template literal `` `...` ``",
            "Close the template literal with a backtick `` ` ``.",
            start.line,
            start.col,
        ))
    }

    fn read_balanced_braces(&mut self, start: Span) -> Result<String, ScriptError> {
        let mut src = String::new();
        let mut depth = 0usize;
        while let Some(c) = self.advance() {
            if c == '\'' || c == '"' || c == '`' {
                src.push(c);
                while let Some(sc) = self.advance() {
                    src.push(sc);
                    if sc == '\\' {
                        if let Some(nc) = self.advance() {
                            src.push(nc);
                        }
                    } else if sc == c {
                        break;
                    }
                }
                continue;
            }
            if c == '{' {
                depth += 1;
                src.push(c);
            } else if c == '}' {
                if depth == 0 {
                    if src.trim().is_empty() {
                        return Err(ScriptError::with_hint(
                            "SYNTAX_ERROR",
                            "Empty `${}` expression in template literal",
                            "Provide an expression inside `${expr}`.",
                            start.line,
                            start.col,
                        ));
                    }
                    return Ok(src);
                }
                depth -= 1;
                src.push(c);
            } else {
                src.push(c);
            }
        }
        Err(ScriptError::with_hint(
            "SYNTAX_ERROR",
            "Unterminated `${...}` in template literal",
            "Add a closing `}` for `${...}`.",
            start.line,
            start.col,
        ))
    }

    fn lex_escape(&mut self, start: Span) -> Result<Option<char>, ScriptError> {
        let esc = self.advance().ok_or_else(|| {
            ScriptError::new(
                "UNTERMINATED_STRING",
                "Unexpected end of file after `\\` in string literal",
                start.line,
                start.col,
            )
        })?;
        let ch = match esc {
            'n' => '\n',
            'r' => '\r',
            't' => '\t',
            '0' => '\0',
            '\\' => '\\',
            '\'' => '\'',
            '"' => '"',
            '`' => '`',
            '$' => '$',
            '\n' => return Ok(None),
            'x' => {
                let mut hex = String::with_capacity(2);
                for _ in 0..2 {
                    if let Some(hc) = self.advance() {
                        hex.push(hc);
                    }
                }
                let code = u8::from_str_radix(&hex, 16).map_err(|_| {
                    ScriptError::new(
                        "SYNTAX_ERROR",
                        format!("Invalid hex escape `\\x{hex}`"),
                        self.line,
                        self.col,
                    )
                })?;
                code as char
            }
            'u' => {
                let hex = if self.peek() == Some('{') {
                    self.advance();
                    let mut h = String::new();
                    while let Some(hc) = self.advance() {
                        if hc == '}' {
                            break;
                        }
                        h.push(hc);
                    }
                    h
                } else {
                    let mut h = String::with_capacity(4);
                    for _ in 0..4 {
                        if let Some(hc) = self.advance() {
                            h.push(hc);
                        }
                    }
                    h
                };
                let code = u32::from_str_radix(&hex, 16)
                    .ok()
                    .and_then(char::from_u32)
                    .ok_or_else(|| {
                        ScriptError::new(
                            "SYNTAX_ERROR",
                            format!("Invalid unicode escape `\\u{hex}`"),
                            self.line,
                            self.col,
                        )
                    })?;
                code
            }
            other => other,
        };
        Ok(Some(ch))
    }

    fn lex_number(&mut self, start: Span) -> Result<f64, ScriptError> {
        // Hex 0x... / Binary 0b... / Octal 0o...
        if self.peek() == Some('0') {
            if let Some(p) = self.peek_n(1) {
                let radix = match p {
                    'x' | 'X' => Some(16),
                    'b' | 'B' => Some(2),
                    'o' | 'O' => Some(8),
                    _ => None,
                };
                if let Some(r) = radix {
                    self.advance();
                    self.advance();
                    let mut digits = String::new();
                    while let Some(c) = self.peek() {
                        if c == '_' {
                            self.advance();
                        } else if c.is_digit(r) {
                            digits.push(c);
                            self.advance();
                        } else {
                            break;
                        }
                    }
                    let val = u64::from_str_radix(&digits, r).map_err(|_| {
                        ScriptError::new(
                            "SYNTAX_ERROR",
                            format!("Invalid base-{r} integer literal"),
                            start.line,
                            start.col,
                        )
                    })?;
                    return Ok(val as f64);
                }
            }
        }

        let mut buf = String::new();
        while let Some(c) = self.peek() {
            if c.is_ascii_digit() {
                buf.push(c);
                self.advance();
            } else if c == '_' {
                self.advance();
            } else {
                break;
            }
        }

        // Fractional part `.123` or `10.` (only if not followed by an identifier like `10.toFixed`)
        if self.peek() == Some('.') {
            let next = self.peek_n(1);
            let is_method_call = next.map(is_ident_start).unwrap_or(false) && next != Some('e') && next != Some('E');
            if !is_method_call && next != Some('.') {
                buf.push('.');
                self.advance();
                while let Some(c) = self.peek() {
                    if c.is_ascii_digit() {
                        buf.push(c);
                        self.advance();
                    } else if c == '_' {
                        self.advance();
                    } else {
                        break;
                    }
                }
            }
        }

        // Exponent `e` / `E`
        if matches!(self.peek(), Some('e' | 'E')) {
            let sign_or_digit = self.peek_n(1);
            let has_exp = match sign_or_digit {
                Some('+' | '-') => self.peek_n(2).map(|c| c.is_ascii_digit()).unwrap_or(false),
                Some(c) => c.is_ascii_digit(),
                None => false,
            };
            if has_exp {
                buf.push(self.advance().unwrap());
                if matches!(self.peek(), Some('+' | '-')) {
                    buf.push(self.advance().unwrap());
                }
                while let Some(c) = self.peek() {
                    if c.is_ascii_digit() {
                        buf.push(c);
                        self.advance();
                    } else if c == '_' {
                        self.advance();
                    } else {
                        break;
                    }
                }
            }
        }

        buf.parse::<f64>().map_err(|_| {
            ScriptError::new(
                "SYNTAX_ERROR",
                format!("Invalid numeric literal `{buf}`"),
                start.line,
                start.col,
            )
        })
    }

    fn lex_ident(&mut self) -> String {
        let mut s = String::new();
        while let Some(c) = self.peek() {
            if is_ident_continue(c) {
                s.push(c);
                self.advance();
            } else {
                break;
            }
        }
        s
    }
}

#[inline]
fn is_ident_start(c: char) -> bool {
    c.is_ascii_alphabetic() || c == '_' || c == '$' || (!c.is_ascii() && c.is_alphabetic())
}

#[inline]
fn is_ident_continue(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_' || c == '$' || (!c.is_ascii() && c.is_alphanumeric())
}
