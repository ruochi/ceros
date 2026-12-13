//! Copy-on-write transactional modeling [`Session`] combining [`Document`] and [`ScriptEnv`]
//! with automatic rollback on script/topology errors, bounded 32-step undo stack, and named checkpoints.

use std::collections::{BTreeMap, BTreeSet};

use ceros_core::errors::{fail_hint, NurbsResult};
use serde::{Deserialize, Serialize};

use crate::document::Document;
use crate::eval::eval_script;
use crate::value::ScriptEnv;

const MAX_UNDO_DEPTH: usize = 32;

/// Structured error diagnostics returned inside [`RunResult::error`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RunErrorInfo {
    pub code: String,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub col: Option<usize>,
}

/// Outcome of executing a script turn in [`Session::run_script`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunResult {
    pub ok: bool,
    /// Object IDs created during this turn, in creation order.
    pub created: Vec<String>,
    /// Object IDs deleted (or consumed by booleans/trims) during this turn.
    pub deleted: Vec<String>,
    /// Captured `print(...)` / `console.log(...)` messages.
    pub logs: Vec<String>,
    /// JSON-serialized script return/final value (`None` when `Value::Null`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub value: Option<serde_json::Value>,
    /// True when an error occurred and `(doc, env)` were automatically restored to the pre-turn state.
    pub rolled_back: bool,
    /// Structured error details when `ok == false`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<RunErrorInfo>,
}

/// Transactional modeling session pairing a persistent [`Document`] and [`ScriptEnv`].
#[derive(Debug, Clone, Default)]
pub struct Session {
    pub doc: Document,
    pub env: ScriptEnv,
    undo_stack: Vec<(Document, ScriptEnv)>,
    checkpoints: BTreeMap<String, (Document, ScriptEnv)>,
}

impl Session {
    pub fn new() -> Self {
        Self::default()
    }

    /// Execute a bilingual Rhino Python or JavaScript/TypeScript turn against `(self.doc, self.env)`.
    ///
    /// - Takes a copy-on-write snapshot of `(self.doc, self.env)` before execution.
    /// - If `reset_first` is `true`, clears `self.doc` and `self.env` prior to evaluating `code`.
    /// - On success: pushes the pre-run snapshot onto `undo_stack` (capped at 32) and computes `created`/`deleted` IDs.
    /// - On error: automatically restores `(self.doc, self.env)` from the pre-run snapshot (`rolled_back: true`).
    pub fn run_script(&mut self, code: &str, reset_first: bool) -> RunResult {
        let pre_run = (self.doc.clone(), self.env.clone());

        if reset_first {
            self.doc = Document::new();
            self.env = ScriptEnv::new();
        }

        let before_order: Vec<String> = self
            .doc
            .all_objects()
            .iter()
            .map(|o| o.id().to_string())
            .collect();
        let before_set: BTreeSet<&str> = before_order.iter().map(String::as_str).collect();

        match eval_script(code, &mut self.env, &mut self.doc) {
            Ok(outcome) => {
                if self.undo_stack.len() >= MAX_UNDO_DEPTH {
                    self.undo_stack.remove(0);
                }
                self.undo_stack.push(pre_run);

                let after_order: Vec<String> = self
                    .doc
                    .all_objects()
                    .iter()
                    .map(|o| o.id().to_string())
                    .collect();
                let after_set: BTreeSet<&str> = after_order.iter().map(String::as_str).collect();

                let created: Vec<String> = after_order
                    .iter()
                    .filter(|id| !before_set.contains(id.as_str()))
                    .cloned()
                    .collect();
                let deleted: Vec<String> = before_order
                    .iter()
                    .filter(|id| !after_set.contains(id.as_str()))
                    .cloned()
                    .collect();

                let value = if outcome.value.is_null() {
                    None
                } else {
                    Some(outcome.value.to_json())
                };

                RunResult {
                    ok: true,
                    created,
                    deleted,
                    logs: outcome.logs,
                    value,
                    rolled_back: false,
                    error: None,
                }
            }
            Err(err) => {
                let (restored_doc, restored_env) = pre_run;
                self.doc = restored_doc;
                self.env = restored_env;

                RunResult {
                    ok: false,
                    created: Vec::new(),
                    deleted: Vec::new(),
                    logs: Vec::new(),
                    value: None,
                    rolled_back: true,
                    error: Some(RunErrorInfo {
                        code: err.code.to_string(),
                        message: err.message,
                        hint: err.hint,
                        line: Some(err.line),
                        col: Some(err.col),
                    }),
                }
            }
        }
    }

    /// Save a named snapshot of `(self.doc, self.env)` under `tag`.
    pub fn checkpoint(&mut self, tag: &str) {
        self.checkpoints
            .insert(tag.to_string(), (self.doc.clone(), self.env.clone()));
    }

    /// Restore `(self.doc, self.env)` from a previously saved named checkpoint `tag`.
    pub fn rollback(&mut self, tag: &str) -> NurbsResult<()> {
        let Some((saved_doc, saved_env)) = self.checkpoints.get(tag).cloned() else {
            return fail_hint(
                "CHECKPOINT_NOT_FOUND",
                format!("No checkpoint named \"{tag}\"."),
                "Call checkpoints() to see available checkpoint tags.",
            );
        };
        self.doc = saved_doc;
        self.env = saved_env;
        Ok(())
    }

    /// Undo the most recent successful `run_script` turn. Returns `false` if the undo stack is empty.
    pub fn undo(&mut self) -> bool {
        if let Some((prev_doc, prev_env)) = self.undo_stack.pop() {
            self.doc = prev_doc;
            self.env = prev_env;
            true
        } else {
            false
        }
    }

    /// Clear `doc`, `env`, `undo_stack`, and `checkpoints`.
    pub fn reset(&mut self) {
        self.doc = Document::new();
        self.env = ScriptEnv::new();
        self.undo_stack.clear();
        self.checkpoints.clear();
    }

    /// Return all saved checkpoint names in sorted order.
    pub fn checkpoints(&self) -> Vec<String> {
        self.checkpoints.keys().cloned().collect()
    }

    /// Number of undo states currently buffered (`<= 32`).
    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }
}
