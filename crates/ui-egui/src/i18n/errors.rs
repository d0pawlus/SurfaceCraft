//! The failures of commands in the interface language.
//!
//! A failing command gives `{"kind", "message", "code", "args"}` (see `docs/error-codes.md`). In
//! Polish the failure is shown from the template its `code` has in `messages.pl.json`, with the
//! `args` in it; a failure with no template of its code (the engine's free text: an error of the
//! kernel, a message that has no code yet) is matched against the older English-text templates of
//! `errors.pl.json`, and what neither knows is shown as the engine wrote it. English is the
//! engine's own text.
use super::{Catalog, Lang, lang, message_templates_pl, parse, translate_message};
use serde_json::Value;
use std::collections::HashMap;
use std::sync::OnceLock;
use surfacecraft_engine::message::Coded;
use surfacecraft_engine::message::fill;
use surfacecraft_engine::messages::session as engine;
use surfacecraft_engine::{EngineError, Message};

/// Polish templates of the engine's messages, keyed by message code.
const MESSAGES_PL_JSON: &str = include_str!("../../assets/locales/messages.pl.json");
/// English templates of the engine's messages, keyed by message code (the engine's own texts).
const MESSAGES_EN_JSON: &str = include_str!("../../assets/locales/messages.en.json");

/// The codes whose values are messages of the engine (free text, or two messages in a row).
const MESSAGE_VALUES: [&str; 2] = ["kernel_error", "error_then_restore_failed"];

/// How a nested failure value (an argument that is itself an engine message) is translated, at most.
const MAX_ARG_DEPTH: u8 = 3;

/// The Polish templates of the engine's messages, by code.
#[must_use]
pub fn messages_pl() -> &'static HashMap<String, String> {
    static MESSAGES: OnceLock<Catalog> = OnceLock::new();
    MESSAGES.get_or_init(|| parse(MESSAGES_PL_JSON))
}

/// The English templates of the engine's messages, by code (for the tests: they are the engine's).
#[must_use]
pub fn messages_en() -> &'static HashMap<String, String> {
    static MESSAGES: OnceLock<Catalog> = OnceLock::new();
    MESSAGES.get_or_init(|| parse(MESSAGES_EN_JSON))
}

/// A failure of a command as the front ends receive it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Failure {
    /// `unknown_command`, `invalid_params`, `failed`, `unavailable` or `internal`.
    pub kind: String,
    /// The words without the wrapper of the kind.
    pub message: String,
    /// The stable code; absent in an entry written before codes existed.
    pub code: Option<String>,
    /// The values of the message.
    pub args: Vec<String>,
}

impl Failure {
    /// The failure of `error`.
    #[must_use]
    pub fn of(error: &EngineError) -> Self {
        Self {
            kind: error.kind().to_string(),
            message: error.message(),
            code: Some(error.code().to_string()),
            args: error.args(),
        }
    }

    /// The failure in a JSON outcome (`{"kind", "message", "code", "args"}`); `None` when the
    /// value is no such object. `kind`, `code` and `args` may be missing.
    #[must_use]
    pub fn from_json(outcome: &Value) -> Option<Self> {
        let message = outcome.get("message").and_then(Value::as_str)?.to_string();
        let kind = outcome.get("kind").and_then(Value::as_str).unwrap_or("failed").to_string();
        let code = outcome.get("code").and_then(Value::as_str).map(str::to_string);
        let args = outcome
            .get("args")
            .and_then(Value::as_array)
            .map(|a| a.iter().map(|v| v.as_str().map_or_else(|| v.to_string(), str::to_string)).collect())
            .unwrap_or_default();
        Some(Self { kind, message, code, args })
    }

    /// The code of the wrapper this kind puts around the message (`invalid parameters: …`).
    fn wrapper(&self) -> Option<Message> {
        match self.kind.as_str() {
            "invalid_params" => Some(engine::KIND_INVALID_PARAMS),
            "unavailable" => Some(engine::KIND_UNAVAILABLE),
            _ => None,
        }
    }

    /// The values of the message, the engine's own two kinds having the id as their one value.
    fn values(&self) -> Vec<String> {
        match self.kind.as_str() {
            "unknown_command" | "internal" => vec![self.message.clone()],
            _ => self.args.clone(),
        }
    }

    /// The code of the message proper, when it has one the catalogues can know.
    fn message_code(&self) -> Option<&str> {
        match self.kind.as_str() {
            "unknown_command" => Some(engine::UNKNOWN_COMMAND.code),
            "internal" => Some(engine::INTERNAL.code),
            _ => self.code.as_deref(),
        }
    }

    /// The text in `lang`.
    #[must_use]
    pub fn text(&self, lang: Lang) -> String {
        let inner = self.inner(lang);
        match self.wrapper() {
            Some(w) => wrap(w, lang, &inner),
            None => inner,
        }
    }

    fn inner(&self, lang: Lang) -> String {
        let english = || match self.kind.as_str() {
            "unknown_command" => engine::UNKNOWN_COMMAND.render(&self.values()),
            "internal" => engine::INTERNAL.render(&self.values()),
            _ => self.message.clone(),
        };
        if lang == Lang::En {
            return english();
        }
        let by_code = self.message_code().and_then(|c| messages_pl().get(c));
        match by_code {
            Some(template) => {
                // only the values that are themselves engine messages go through the English-text
                // templates; names, numbers and paths are data and stay as they are
                let carries_messages = MESSAGE_VALUES.contains(&self.message_code().unwrap_or_default());
                let args: Vec<String> =
                    self.values().iter().map(|a| if carries_messages { translate_arg(a) } else { a.clone() }).collect();
                fill(template, &args)
            }
            None => translate_message(message_templates_pl(), &self.message, 0).unwrap_or_else(english),
        }
    }
}

fn wrap(w: Message, lang: Lang, inner: &str) -> String {
    let template = match lang {
        Lang::Pl => messages_pl().get(w.code).map_or(w.template, String::as_str),
        Lang::En => w.template,
    };
    fill(template, &[inner.to_string()])
}

/// An argument of a message: a value, or itself a message of the engine (English text from a
/// nested error), which the older templates know.
fn translate_arg(arg: &str) -> String {
    translate_nested(arg, 1).unwrap_or_else(|| arg.to_string())
}

fn translate_nested(arg: &str, depth: u8) -> Option<String> {
    (depth <= MAX_ARG_DEPTH).then(|| translate_message(message_templates_pl(), arg, depth)).flatten()
}

/// The failure `error` in the interface language.
#[must_use]
pub fn error_text(error: &EngineError) -> String {
    Failure::of(error).text(lang())
}

/// The failure in a JSON outcome in the interface language; an outcome that is no failure object
/// (a bare string, as an older log kept it) goes through the older templates.
#[must_use]
pub fn failure_message(outcome: &Value) -> String {
    match Failure::from_json(outcome) {
        Some(f) => f.text(lang()),
        None => super::engine_message(&outcome.as_str().map_or_else(|| outcome.to_string(), str::to_string)),
    }
}

/// The `x_coded` list of a result field `x` (a note, the message of an issue): the codes and values
/// the engine gave next to its English text. A result written before these fields existed, or a
/// malformed entry, gives fewer entries or none, which is why [`coded_text`] keeps the English text.
#[must_use]
pub fn coded_list(value: &Value, field: &str) -> Vec<Coded> {
    let Some(list) = value.get(format!("{field}_coded")).and_then(Value::as_array) else { return Vec::new() };
    list.iter()
        .filter_map(|entry| {
            let code = entry.get("code").and_then(Value::as_str)?.to_string();
            let args = entry
                .get("args")
                .and_then(Value::as_array)
                .map(|a| a.iter().map(|v| v.as_str().map_or_else(|| v.to_string(), str::to_string)).collect())
                .unwrap_or_default();
            Some(Coded { code, args })
        })
        .collect()
}

/// A text of a result in the interface language. In Polish each part in `coded` is said from the
/// template of its code, the parts joined with `; ` as the engine joins them; a text with no code
/// (or a code this build does not know) is matched against the English-text templates, which is what
/// free text of the kernel needs, and otherwise shown as the engine wrote it.
#[must_use]
pub fn coded_text(text: &str, coded: &[Coded]) -> String {
    if lang() == Lang::En {
        return text.to_string();
    }
    let templates: Option<Vec<String>> =
        coded.iter().map(|c| messages_pl().get(&c.code).map(|t| fill(t, &c.args))).collect();
    match templates {
        Some(parts) if !parts.is_empty() => parts.join("; "),
        _ => super::engine_message(text),
    }
}
