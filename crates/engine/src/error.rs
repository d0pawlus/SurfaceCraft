//! [`EngineError`]: the failure of a command, as every front end receives it.
//!
//! The JSON a failing command gives (CLI `exec`, MCP, scripts, the command log, the app control
//! channel) is
//! `{"kind": …, "message": …, "code": …, "args": […]}`; see [`crate::messages`] for the codes.
use crate::message::{Detail, Message};
use crate::messages::session::KERNEL_ERROR as KERNEL_ERROR_MESSAGE;
use serde::ser::SerializeMap;

/// The code of a failure that has no code of its own (free text); its one value is the text.
const KERNEL_ERROR: &str = KERNEL_ERROR_MESSAGE.code;

/// An error from executing a command, as reported to every front end.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum EngineError {
    /// No command has this id.
    #[error("unknown command `{0}`")]
    UnknownCommand(String),
    /// The parameters do not match the command's input schema.
    #[error("invalid parameters: {0}")]
    InvalidParams(Detail),
    /// The command ran and failed; the document is unchanged.
    #[error("{0}")]
    Failed(Detail),
    /// The command is not available now (e.g. nothing to undo).
    #[error("not available: {0}")]
    Unavailable(Detail),
    /// A bug: the command panicked. The document was rolled back.
    #[error("internal error in `{0}` (rolled back)")]
    Internal(String),
    /// The command stopped because it was cancelled. Reported with kind `failed` (as it always
    /// was) and the code `cancelled`.
    #[error("cancelled")]
    Cancelled,
}

impl EngineError {
    /// An `invalid_params` failure made from `message` with `args`.
    #[must_use]
    pub fn invalid_params(message: &Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::InvalidParams(Detail::coded(message, args))
    }

    /// A `failed` failure made from `message` with `args`.
    #[must_use]
    pub fn failed(message: &Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::Failed(Detail::coded(message, args))
    }

    /// An `unavailable` failure made from `message` with `args`.
    #[must_use]
    pub fn unavailable(message: &Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::Unavailable(Detail::coded(message, args))
    }

    /// The kind as written in the JSON (`kind`): `unknown_command`, `invalid_params`, `failed`,
    /// `unavailable` or `internal`. Cancelled commands are `failed`.
    #[must_use]
    pub fn kind(&self) -> &'static str {
        match self {
            Self::UnknownCommand(_) => "unknown_command",
            Self::InvalidParams(_) => "invalid_params",
            Self::Failed(_) | Self::Cancelled => "failed",
            Self::Unavailable(_) => "unavailable",
            Self::Internal(_) => "internal",
        }
    }

    /// The stable code of this failure (`code`): the code of the message it was made from, or
    /// `kernel_error` for free text.
    #[must_use]
    pub fn code(&self) -> &str {
        match self {
            Self::UnknownCommand(_) => crate::messages::session::UNKNOWN_COMMAND.code,
            Self::InvalidParams(d) => d.code().unwrap_or(KERNEL_ERROR),
            Self::Failed(d) => d.code().unwrap_or(KERNEL_ERROR),
            Self::Unavailable(d) => d.code().unwrap_or(KERNEL_ERROR),
            Self::Internal(_) => crate::messages::session::INTERNAL.code,
            Self::Cancelled => crate::messages::session::CANCELLED.code,
        }
    }

    /// The values of the message (`args`); the text itself for free text (`kernel_error`).
    #[must_use]
    pub fn args(&self) -> Vec<String> {
        match self {
            Self::UnknownCommand(id) | Self::Internal(id) => vec![id.clone()],
            Self::InvalidParams(d) | Self::Failed(d) | Self::Unavailable(d) if d.code().is_none() => {
                vec![d.text().to_string()]
            }
            Self::InvalidParams(d) | Self::Failed(d) | Self::Unavailable(d) => d.args().to_vec(),
            Self::Cancelled => Vec::new(),
        }
    }

    /// The words of the failure without the wrapper of its kind (`message`).
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::UnknownCommand(m) | Self::Internal(m) => m.clone(),
            Self::InvalidParams(d) | Self::Failed(d) | Self::Unavailable(d) => d.text().to_string(),
            Self::Cancelled => crate::messages::session::CANCELLED.template.to_string(),
        }
    }
}

impl serde::Serialize for EngineError {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut map = serializer.serialize_map(Some(4))?;
        map.serialize_entry("kind", self.kind())?;
        map.serialize_entry("message", &self.message())?;
        map.serialize_entry("code", self.code())?;
        map.serialize_entry("args", &self.args())?;
        map.end()
    }
}
