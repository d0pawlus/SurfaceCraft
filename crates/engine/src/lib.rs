//! SurfaceCraft engine (layer L4): the [`Session`] and its command registry.
//!
//! Every user action is a command (`area.verb`) with a JSON input and output and a JSON Schema
//! for each (spike §3.5). The desktop toolbar and palette, the web build, `surfacecraft-cli run`
//! scripts and the MCP server all call [`Session::execute`]; programmatic calls never open
//! dialogs. Undoable commands snapshot the document first and roll back when they fail.
#![deny(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unimplemented,
    clippy::todo,
    clippy::unreachable
)]

pub mod cmd;
pub mod display;
pub mod error;
pub mod job;
pub mod json_lines;
pub mod message;
pub mod messages;
pub mod picked;
pub mod replay;
pub mod session;

pub use cmd::{CmdError, CommandSpec, registry};
pub use display::DisplayItem;
pub use error::EngineError;
pub use job::{Finished, Job, JobPoll};
pub use message::{Detail, Message};
pub use picked::PickedFiles;
pub use session::{LogEntry, ScriptReport, ScriptStep, Session};
