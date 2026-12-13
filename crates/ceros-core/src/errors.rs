use std::fmt;

/// Structured error returned by every Ceros API.
/// `message` explains which argument failed and why; `hint` tells an AI agent or human how to fix it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NurbsError {
    pub code: &'static str,
    pub message: String,
    pub hint: Option<String>,
}

impl NurbsError {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            hint: None,
        }
    }

    pub fn with_hint(code: &'static str, message: impl Into<String>, hint: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            hint: Some(hint.into()),
        }
    }
}

impl fmt::Display for NurbsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(hint) = &self.hint {
            write!(f, "[{}] {} Hint: {}", self.code, self.message, hint)
        } else {
            write!(f, "[{}] {}", self.code, self.message)
        }
    }
}

impl std::error::Error for NurbsError {}

pub type NurbsResult<T> = Result<T, NurbsError>;

#[inline]
pub fn fail<T>(code: &'static str, message: impl Into<String>) -> NurbsResult<T> {
    Err(NurbsError::new(code, message))
}

#[inline]
pub fn fail_hint<T>(code: &'static str, message: impl Into<String>, hint: impl Into<String>) -> NurbsResult<T> {
    Err(NurbsError::with_hint(code, message, hint))
}
