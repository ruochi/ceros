use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::sync::Arc;

use ceros_core::{NurbsError, NurbsResult};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::parser::{FnParam, Stmt};

/// Origin language style of a user-defined function/closure, governing
/// bare variable assignment scoping (`def`/`lambda` local-by-default vs JS lexical update).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClosureStyle {
    Python,
    Js,
}

/// AST definition of a user-authored function or arrow/lambda closure.
#[derive(Debug, Clone)]
pub struct UserFn {
    pub name: Option<String>,
    pub params: Vec<FnParam>,
    pub body: Vec<Stmt>,
    pub style: ClosureStyle,
    pub globals_decl: BTreeSet<String>,
}

/// Callable implementation backing a [`ClosureVal`].
#[derive(Debug, Clone)]
pub enum ClosureKind {
    User(Arc<UserFn>),
    Builtin(String),
    RsMethod(String),
}

/// First-class callable value (user function, arrow/lambda, builtin, or bound `rs` function).
#[derive(Debug, Clone)]
pub struct ClosureVal {
    pub kind: ClosureKind,
    pub parent_scopes: Vec<u64>,
    pub captured: BTreeMap<String, Value>,
}

impl ClosureVal {
    pub fn builtin(id: impl Into<String>) -> Self {
        Self {
            kind: ClosureKind::Builtin(id.into()),
            parent_scopes: Vec::new(),
            captured: BTreeMap::new(),
        }
    }

    pub fn rs_method(method: impl Into<String>) -> Self {
        Self {
            kind: ClosureKind::RsMethod(method.into()),
            parent_scopes: Vec::new(),
            captured: BTreeMap::new(),
        }
    }

    pub fn name(&self) -> &str {
        match &self.kind {
            ClosureKind::User(u) => u.name.as_deref().unwrap_or("<anonymous>"),
            ClosureKind::Builtin(id) => id.as_str(),
            ClosureKind::RsMethod(m) => m.as_str(),
        }
    }
}

/// Runtime value in the bilingual Rhino Python + JavaScript interpreter.
#[derive(Debug, Clone)]
pub enum Value {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    List(Vec<Value>),
    Map(Vec<(String, Value)>),
    ObjectRef(String),
    Closure(ClosureVal),
}

impl Default for Value {
    fn default() -> Self {
        Self::Null
    }
}

impl PartialEq for Value {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Value::Null, Value::Null) => true,
            (Value::Bool(a), Value::Bool(b)) => a == b,
            (Value::Number(a), Value::Number(b)) => a == b,
            (Value::Str(a), Value::Str(b))
            | (Value::ObjectRef(a), Value::ObjectRef(b))
            | (Value::Str(a), Value::ObjectRef(b))
            | (Value::ObjectRef(a), Value::Str(b)) => a == b,
            (Value::List(a), Value::List(b)) => a == b,
            (Value::Map(a), Value::Map(b)) => {
                if a.len() != b.len() {
                    return false;
                }
                a.iter().all(|(k, v)| {
                    b.iter()
                        .rev()
                        .find(|(bk, _)| bk == k)
                        .map(|(_, bv)| v == bv)
                        .unwrap_or(false)
                })
            }
            (Value::Closure(a), Value::Closure(b)) => match (&a.kind, &b.kind) {
                (ClosureKind::User(ua), ClosureKind::User(ub)) => Arc::ptr_eq(ua, ub),
                (ClosureKind::Builtin(ba), ClosureKind::Builtin(bb)) => ba == bb,
                (ClosureKind::RsMethod(ma), ClosureKind::RsMethod(mb)) => ma == mb,
                _ => false,
            },
            _ => false,
        }
    }
}

impl Value {
    #[inline]
    pub fn is_null(&self) -> bool {
        matches!(self, Value::Null)
    }

    #[inline]
    pub fn type_name(&self) -> &'static str {
        match self {
            Value::Null => "null",
            Value::Bool(_) => "bool",
            Value::Number(_) => "number",
            Value::Str(_) => "string",
            Value::List(_) => "list",
            Value::Map(_) => "dict",
            Value::ObjectRef(_) => "object_ref",
            Value::Closure(_) => "function",
        }
    }

    /// Truthiness used by `if`, `while`, logical operators, and `bool(...)`.
    #[inline]
    pub fn is_truthy(&self) -> bool {
        match self {
            Value::Null => false,
            Value::Bool(b) => *b,
            Value::Number(n) => *n != 0.0 && !n.is_nan(),
            Value::Str(s) | Value::ObjectRef(s) => !s.is_empty(),
            Value::List(items) => !items.is_empty(),
            Value::Map(entries) => !entries.is_empty(),
            Value::Closure(_) => true,
        }
    }

    #[inline]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Number(n) => Some(*n),
            _ => None,
        }
    }

    #[inline]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Value::Number(n) if n.is_finite() && n.fract() == 0.0 => {
                if *n >= (i64::MIN as f64) && *n <= (i64::MAX as f64) {
                    Some(*n as i64)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    #[inline]
    pub fn as_usize(&self) -> Option<usize> {
        match self {
            Value::Number(n) if n.is_finite() && *n >= 0.0 && n.fract() == 0.0 => {
                if *n <= (usize::MAX as f64) {
                    Some(*n as usize)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    #[inline]
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }

    /// Coerce boolean or numeric `0` / `1` flag common in `rhinoscriptsyntax` (`cap=1`, `closed=True`).
    #[inline]
    pub fn coerce_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            Value::Number(n) if n.is_finite() => Some(*n != 0.0),
            _ => None,
        }
    }

    /// Extract string slice from either `Value::Str` or `Value::ObjectRef`.
    #[inline]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) | Value::ObjectRef(s) => Some(s.as_str()),
            _ => None,
        }
    }

    /// Alias for [`Value::as_str`] emphasizing geometry object ID extraction.
    #[inline]
    pub fn as_object_id(&self) -> Option<&str> {
        self.as_str()
    }

    #[inline]
    pub fn as_list(&self) -> Option<&[Value]> {
        match self {
            Value::List(items) => Some(items.as_slice()),
            _ => None,
        }
    }

    #[inline]
    pub fn as_map(&self) -> Option<&[(String, Value)]> {
        match self {
            Value::Map(entries) => Some(entries.as_slice()),
            _ => None,
        }
    }

    /// Look up a key in a `Value::Map`.
    pub fn get(&self, key: &str) -> Option<&Value> {
        match self {
            Value::Map(entries) => entries
                .iter()
                .rev()
                .find(|(k, _)| k == key)
                .map(|(_, v)| v),
            _ => None,
        }
    }

    /// Extract a 3D point/vector from `[x, y, z]`, `[x, y]` (`z = 0.0`),
    /// `{x, y, z}`, `{x, y}` (`z = 0.0`), or `{X, Y, Z}` / `{X, Y}`.
    pub fn as_vec3(&self) -> Option<[f64; 3]> {
        match self {
            Value::List(items) => match items.as_slice() {
                [x, y, z] => {
                    let (vx, vy, vz) = (x.as_f64()?, y.as_f64()?, z.as_f64()?);
                    if vx.is_finite() && vy.is_finite() && vz.is_finite() {
                        Some([vx, vy, vz])
                    } else {
                        None
                    }
                }
                [x, y] => {
                    let (vx, vy) = (x.as_f64()?, y.as_f64()?);
                    if vx.is_finite() && vy.is_finite() {
                        Some([vx, vy, 0.0])
                    } else {
                        None
                    }
                }
                _ => None,
            },
            Value::Map(_) => {
                let x_val = self.get("x").or_else(|| self.get("X"))?;
                let y_val = self.get("y").or_else(|| self.get("Y"))?;
                let vx = x_val.as_f64()?;
                let vy = y_val.as_f64()?;
                let vz = match self.get("z").or_else(|| self.get("Z")) {
                    Some(Value::Null) | None => 0.0,
                    Some(z_val) => z_val.as_f64()?,
                };
                if vx.is_finite() && vy.is_finite() && vz.is_finite() {
                    Some([vx, vy, vz])
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Extract a list of 3D points/vectors.
    pub fn as_vec3_list(&self) -> Option<Vec<[f64; 3]>> {
        let items = self.as_list()?;
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            out.push(item.as_vec3()?);
        }
        Some(out)
    }

    /// Extract a list of `f64` numbers.
    pub fn as_f64_list(&self) -> Option<Vec<f64>> {
        let items = self.as_list()?;
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            let n = item.as_f64()?;
            if !n.is_finite() {
                return None;
            }
            out.push(n);
        }
        Some(out)
    }

    /// Extract a list of strings or object IDs.
    pub fn as_string_list(&self) -> Option<Vec<String>> {
        let items = self.as_list()?;
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            out.push(item.as_str()?.to_owned());
        }
        Some(out)
    }

    pub fn try_f64(&self, arg_name: &str) -> NurbsResult<f64> {
        match self.as_f64() {
            Some(n) if n.is_finite() => Ok(n),
            Some(n) => Err(NurbsError::with_hint(
                "INVALID_NUMBER",
                format!("Argument `{arg_name}` must be a finite number, got {n}"),
                format!("Pass a finite numeric value for `{arg_name}`."),
            )),
            None => Err(NurbsError::with_hint(
                "TYPE_ERROR",
                format!(
                    "Argument `{arg_name}` expected a number, got {}",
                    self.type_name()
                ),
                format!("Pass a numeric value for `{arg_name}`."),
            )),
        }
    }

    pub fn try_usize(&self, arg_name: &str) -> NurbsResult<usize> {
        self.as_usize().ok_or_else(|| {
            NurbsError::with_hint(
                "TYPE_ERROR",
                format!(
                    "Argument `{arg_name}` expected a non-negative integer, got {}",
                    self
                ),
                format!("Pass a non-negative integer (0, 1, 2, ...) for `{arg_name}`."),
            )
        })
    }

    pub fn try_bool(&self, arg_name: &str) -> NurbsResult<bool> {
        self.coerce_bool().ok_or_else(|| {
            NurbsError::with_hint(
                "TYPE_ERROR",
                format!(
                    "Argument `{arg_name}` expected a boolean, got {}",
                    self.type_name()
                ),
                format!("Pass `True`/`False` (or `true`/`false`) for `{arg_name}`."),
            )
        })
    }

    pub fn try_str(&self, arg_name: &str) -> NurbsResult<&str> {
        self.as_str().ok_or_else(|| {
            NurbsError::with_hint(
                "TYPE_ERROR",
                format!(
                    "Argument `{arg_name}` expected a string or object ID, got {}",
                    self.type_name()
                ),
                format!("Pass a string or geometry object ID for `{arg_name}`."),
            )
        })
    }

    pub fn try_vec3(&self, arg_name: &str) -> NurbsResult<[f64; 3]> {
        self.as_vec3().ok_or_else(|| {
            NurbsError::with_hint(
                "INVALID_POINT",
                format!(
                    "Argument `{arg_name}` expected a 3D point `[x, y, z]`, got {}",
                    self
                ),
                format!("Pass `[x, y, z]`, `[x, y]`, or `{{x, y, z}}` for `{arg_name}`."),
            )
        })
    }

    pub fn try_vec3_list(&self, arg_name: &str) -> NurbsResult<Vec<[f64; 3]>> {
        self.as_vec3_list().ok_or_else(|| {
            NurbsError::with_hint(
                "INVALID_POINT_LIST",
                format!(
                    "Argument `{arg_name}` expected an array of `[x, y, z]` points, got {}",
                    self.type_name()
                ),
                format!("Pass a list of points like `[[0, 0, 0], [10, 0, 0]]` for `{arg_name}`."),
            )
        })
    }

    /// Convert [`Value`] into a [`serde_json::Value`].
    pub fn to_json(&self) -> serde_json::Value {
        match self {
            Value::Null => serde_json::Value::Null,
            Value::Bool(b) => serde_json::Value::Bool(*b),
            Value::Number(n) => {
                if n.is_finite()
                    && n.fract() == 0.0
                    && *n >= -9_007_199_254_740_991.0
                    && *n <= 9_007_199_254_740_991.0
                {
                    // Guard -0.0 -> 0
                    let i = *n as i64;
                    serde_json::Value::Number(i.into())
                } else {
                    serde_json::Number::from_f64(*n)
                        .map(serde_json::Value::Number)
                        .unwrap_or(serde_json::Value::Null)
                }
            }
            Value::Str(s) | Value::ObjectRef(s) => serde_json::Value::String(s.clone()),
            Value::List(items) => {
                serde_json::Value::Array(items.iter().map(Value::to_json).collect())
            }
            Value::Map(entries) => {
                let mut map = serde_json::Map::with_capacity(entries.len());
                for (k, v) in entries {
                    map.insert(k.clone(), v.to_json());
                }
                serde_json::Value::Object(map)
            }
            Value::Closure(_) => serde_json::Value::Null,
        }
    }

    /// Construct a [`Value`] from a [`serde_json::Value`].
    pub fn from_json(v: &serde_json::Value) -> Self {
        match v {
            serde_json::Value::Null => Value::Null,
            serde_json::Value::Bool(b) => Value::Bool(*b),
            serde_json::Value::Number(n) => Value::Number(n.as_f64().unwrap_or(0.0)),
            serde_json::Value::String(s) => Value::Str(s.clone()),
            serde_json::Value::Array(arr) => {
                Value::List(arr.iter().map(Value::from_json).collect())
            }
            serde_json::Value::Object(obj) => Value::Map(
                obj.iter()
                    .map(|(k, val)| (k.clone(), Value::from_json(val)))
                    .collect(),
            ),
        }
    }

    /// Format a number cleanly (exact safe integers without trailing `.0`).
    pub fn format_number(n: f64) -> String {
        if n.is_nan() {
            "NaN".to_owned()
        } else if n == f64::INFINITY {
            "Infinity".to_owned()
        } else if n == f64::NEG_INFINITY {
            "-Infinity".to_owned()
        } else if n.fract() == 0.0
            && n >= -9_007_199_254_740_991.0
            && n <= 9_007_199_254_740_991.0
        {
            format!("{}", n as i64)
        } else {
            format!("{}", n)
        }
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Value::Null => write!(f, "null"),
            Value::Bool(b) => write!(f, "{}", b),
            Value::Number(n) => write!(f, "{}", Self::format_number(*n)),
            Value::Str(s) | Value::ObjectRef(s) => write!(f, "{}", s),
            Value::List(items) => {
                write!(f, "[")?;
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    match item {
                        Value::Str(s) | Value::ObjectRef(s) => write!(f, "\"{}\"", s)?,
                        other => write!(f, "{}", other)?,
                    }
                }
                write!(f, "]")
            }
            Value::Map(entries) => {
                write!(f, "{{")?;
                for (i, (k, v)) in entries.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    match v {
                        Value::Str(s) | Value::ObjectRef(s) => write!(f, "\"{}\": \"{}\"", k, s)?,
                        other => write!(f, "\"{}\": {}", k, other)?,
                    }
                }
                write!(f, "}}")
            }
            Value::Closure(c) => write!(f, "<function {}>", c.name()),
        }
    }
}

impl Serialize for Value {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.to_json().serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Value {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let jv = serde_json::Value::deserialize(deserializer)?;
        Ok(Value::from_json(&jv))
    }
}

impl From<bool> for Value {
    fn from(b: bool) -> Self {
        Value::Bool(b)
    }
}

impl From<f64> for Value {
    fn from(n: f64) -> Self {
        Value::Number(n)
    }
}

impl From<i32> for Value {
    fn from(n: i32) -> Self {
        Value::Number(n as f64)
    }
}

impl From<i64> for Value {
    fn from(n: i64) -> Self {
        Value::Number(n as f64)
    }
}

impl From<usize> for Value {
    fn from(n: usize) -> Self {
        Value::Number(n as f64)
    }
}

impl From<String> for Value {
    fn from(s: String) -> Self {
        Value::Str(s)
    }
}

impl From<&str> for Value {
    fn from(s: &str) -> Self {
        Value::Str(s.to_owned())
    }
}

impl From<[f64; 3]> for Value {
    fn from(pt: [f64; 3]) -> Self {
        Value::List(vec![
            Value::Number(pt[0]),
            Value::Number(pt[1]),
            Value::Number(pt[2]),
        ])
    }
}

impl From<Vec<Value>> for Value {
    fn from(items: Vec<Value>) -> Self {
        Value::List(items)
    }
}

impl From<serde_json::Value> for Value {
    fn from(v: serde_json::Value) -> Self {
        Value::from_json(&v)
    }
}

impl From<&serde_json::Value> for Value {
    fn from(v: &serde_json::Value) -> Self {
        Value::from_json(v)
    }
}

impl From<Value> for serde_json::Value {
    fn from(v: Value) -> Self {
        v.to_json()
    }
}

impl From<&Value> for serde_json::Value {
    fn from(v: &Value) -> Self {
        v.to_json()
    }
}

/// Persistent script environment storing top-level globals and import bindings across turns.
///
/// Derives [`Clone`] so transactional `checkpoint` / `rollback` / `undo` is a simple `.clone()`.
#[derive(Debug, Clone, Default)]
pub struct ScriptEnv {
    pub globals: BTreeMap<String, Value>,
    pub wildcard_rs: bool,
    pub rs_aliases: BTreeSet<String>,
    pub imported_rs_fns: BTreeMap<String, String>,
    pub(crate) next_scope_id: u64,
}

impl ScriptEnv {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn get(&self, name: &str) -> Option<&Value> {
        self.globals.get(name)
    }

    pub fn set(&mut self, name: impl Into<String>, value: Value) {
        self.globals.insert(name.into(), value);
    }

    pub fn remove(&mut self, name: &str) -> Option<Value> {
        self.globals.remove(name)
    }

    pub fn clear(&mut self) {
        self.globals.clear();
        self.wildcard_rs = false;
        self.rs_aliases.clear();
        self.imported_rs_fns.clear();
    }

    pub fn globals(&self) -> &BTreeMap<String, Value> {
        &self.globals
    }

    pub fn globals_mut(&mut self) -> &mut BTreeMap<String, Value> {
        &mut self.globals
    }

    pub(crate) fn alloc_scope_id(&mut self) -> u64 {
        self.next_scope_id += 1;
        self.next_scope_id
    }
}
