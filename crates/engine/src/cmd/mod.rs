//! The command registry.
//!
//! A command is a [`CommandSpec`]: a dotted id (`area.verb`), a label and toolbar group for
//! the UI, a one-line summary, input and output JSON Schemas, and a `run` function. Commands
//! are declared with [`command!`](crate::command) from a typed input and output, so the schema
//! and the parser can never disagree.
use crate::Session;
use crate::message::{Detail, Message};
use crate::messages as msg;
use schemars::JsonSchema;
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::sync::LazyLock;
use surfacecraft_doc::{ObjectId, ObjectKind};

pub mod align;
pub mod app;
pub mod body;
pub mod curves;
pub mod deviation;
pub mod doc;
pub mod exchange;
pub mod feature;
pub mod hybrid;
pub mod mesh;
pub mod mesh_edit;
pub mod mesh_folds;
pub mod mesh_handles;
pub mod mesh_merge;
mod mesh_merge_issues;
pub mod mesh_remesh;
pub mod param;
pub mod pipeline;
pub mod plan;
pub mod primitive;
pub mod qa;
pub mod quad;
pub mod refit;
pub mod region;
pub mod scan_split;
pub mod section;
pub mod sketch;
pub mod stream;
pub mod surface;
mod surface_check;
mod surface_fit;
mod surface_mask;
mod surface_patch;
mod surface_pieces;
mod surface_report;
mod surface_sew;
pub mod working;
pub mod wrap;
mod wrap_cap;
mod wrap_cluster;
mod wrap_rounds;

/// The class of a coded failure (the kinds a command can give; panics and unknown ids are the
/// engine's own).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// Bad parameters.
    Params,
    /// The operation failed.
    Failed,
    /// Not available in the current state.
    Unavailable,
}

/// An error from a command's `run`.
#[derive(Clone, Debug, PartialEq)]
pub enum CmdError {
    /// Bad parameters.
    Params(String),
    /// The operation failed.
    Failed(String),
    /// Not available in the current state.
    Unavailable(String),
    /// A failure made from a [`Message`], with its code and values.
    Coded(Class, Detail),
    /// The command stopped because the cancellation flag of its session was set.
    Cancelled,
}

impl CmdError {
    /// Bad parameters, as `message` says with `args` in it.
    #[must_use]
    pub fn params(message: Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::Coded(Class::Params, Detail::coded(&message, args))
    }

    /// The operation failed, as `message` says with `args` in it.
    #[must_use]
    pub fn failed(message: Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::Coded(Class::Failed, Detail::coded(&message, args))
    }

    /// Not available now, as `message` says with `args` in it.
    #[must_use]
    pub fn unavailable(message: Message, args: impl IntoIterator<Item = String>) -> Self {
        Self::Coded(Class::Unavailable, Detail::coded(&message, args))
    }

    /// The words of this error, whatever its kind.
    #[must_use]
    pub fn text(&self) -> String {
        match self {
            Self::Params(m) | Self::Failed(m) | Self::Unavailable(m) => m.clone(),
            Self::Coded(_, d) => d.text().to_string(),
            Self::Cancelled => msg::session::CANCELLED.template.to_string(),
        }
    }

    /// The class of this error; `None` for a cancelled command.
    #[must_use]
    pub fn class(&self) -> Option<Class> {
        match self {
            Self::Params(_) | Self::Coded(Class::Params, _) => Some(Class::Params),
            Self::Failed(_) | Self::Coded(Class::Failed, _) => Some(Class::Failed),
            Self::Unavailable(_) | Self::Coded(Class::Unavailable, _) => Some(Class::Unavailable),
            Self::Cancelled => None,
        }
    }
}

impl<E: std::fmt::Display> From<E> for CmdError {
    fn from(e: E) -> Self {
        CmdError::Failed(e.to_string())
    }
}

/// Shorthand.
pub type CmdResult<T> = Result<T, CmdError>;

/// A command.
#[derive(Clone, Copy)]
pub struct CommandSpec {
    /// `area.verb`.
    pub id: &'static str,
    /// Human label (toolbar, palette).
    pub label: &'static str,
    /// Toolbar group / menu.
    pub group: &'static str,
    /// One-line description of what it does and its parameters.
    pub summary: &'static str,
    /// Changes the document (snapshotted for undo, rolled back on failure).
    pub undoable: bool,
    /// JSON Schema (2020-12) of the parameters.
    pub input: fn() -> Value,
    /// JSON Schema of the result.
    pub output: fn() -> Value,
    /// Runs it.
    pub run: fn(&mut Session, Value) -> CmdResult<Value>,
    /// Runs it without `&mut`, for the front ends' read-only queries (see `Session::query`). Only
    /// read commands declared with [`read_command!`] have one.
    pub read: Option<fn(&Session, Value) -> CmdResult<Value>>,
}

impl std::fmt::Debug for CommandSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CommandSpec").field("id", &self.id).finish_non_exhaustive()
    }
}

/// Parses parameters; `null` stands for `{}`.
pub fn parse<T: DeserializeOwned>(v: Value) -> CmdResult<T> {
    let v = if v.is_null() { Value::Object(serde_json::Map::new()) } else { v };
    serde_json::from_value(v).map_err(|e| CmdError::Params(e.to_string()))
}

/// Serialises a result.
pub fn out<T: Serialize>(v: T) -> CmdResult<Value> {
    serde_json::to_value(v).map_err(|e| CmdError::Failed(e.to_string()))
}

/// The JSON Schema of `T`.
#[must_use]
pub fn schema<T: JsonSchema>() -> Value {
    serde_json::to_value(schemars::schema_for!(T)).unwrap_or(Value::Null)
}

/// Declares a [`CommandSpec`] from a typed handler `fn(&mut Session, In) -> CmdResult<Out>`.
#[macro_export]
macro_rules! command {
    ($id:literal, $label:literal, $group:literal, $undo:expr, $summary:literal, $in:ty, $out:ty, $f:path) => {
        $crate::cmd::CommandSpec {
            id: $id,
            label: $label,
            group: $group,
            summary: $summary,
            undoable: $undo,
            input: $crate::cmd::schema::<$in>,
            output: $crate::cmd::schema::<$out>,
            run: |s, v| {
                let input: $in = $crate::cmd::parse(v)?;
                let o: $out = $f(s, input)?;
                $crate::cmd::out(o)
            },
            read: None,
        }
    };
}

/// Declares a read-only [`CommandSpec`] from a handler `fn(&Session, In) -> CmdResult<Out>`: it
/// changes nothing, so it is never undoable, and it has the `read` form a query runs.
#[macro_export]
macro_rules! read_command {
    ($id:literal, $label:literal, $group:literal, $summary:literal, $in:ty, $out:ty, $f:path) => {
        $crate::cmd::CommandSpec {
            id: $id,
            label: $label,
            group: $group,
            summary: $summary,
            undoable: false,
            input: $crate::cmd::schema::<$in>,
            output: $crate::cmd::schema::<$out>,
            run: |s, v| {
                let input: $in = $crate::cmd::parse(v)?;
                let o: $out = $f(s, input)?;
                $crate::cmd::out(o)
            },
            read: Some(|s, v| {
                let input: $in = $crate::cmd::parse(v)?;
                let o: $out = $f(s, input)?;
                $crate::cmd::out(o)
            }),
        }
    };
}

static REGISTRY: LazyLock<Vec<CommandSpec>> = LazyLock::new(|| {
    let mut v: Vec<CommandSpec> = Vec::new();
    v.extend_from_slice(align::COMMANDS);
    v.extend_from_slice(app::COMMANDS);
    v.extend_from_slice(body::COMMANDS);
    v.extend_from_slice(doc::COMMANDS);
    v.extend_from_slice(exchange::COMMANDS);
    v.extend_from_slice(feature::COMMANDS);
    v.extend_from_slice(curves::COMMANDS);
    v.extend_from_slice(hybrid::COMMANDS);
    v.extend_from_slice(deviation::COMMANDS);
    v.extend_from_slice(mesh::COMMANDS);
    v.extend_from_slice(mesh_edit::COMMANDS);
    v.extend_from_slice(mesh_handles::COMMANDS);
    v.extend_from_slice(mesh_merge::COMMANDS);
    v.extend_from_slice(mesh_remesh::COMMANDS);
    v.extend_from_slice(param::COMMANDS);
    v.extend_from_slice(pipeline::COMMANDS);
    v.extend_from_slice(primitive::COMMANDS);
    v.extend_from_slice(qa::COMMANDS);
    v.extend_from_slice(scan_split::COMMANDS);
    v.extend_from_slice(quad::COMMANDS);
    v.extend_from_slice(wrap::COMMANDS);
    v.extend_from_slice(refit::COMMANDS);
    v.extend_from_slice(region::COMMANDS);
    v.extend_from_slice(section::COMMANDS);
    v.extend_from_slice(sketch::COMMANDS);
    v.extend_from_slice(stream::COMMANDS);
    v.extend_from_slice(surface::COMMANDS);
    v.extend_from_slice(surface_patch::COMMANDS);
    v.extend_from_slice(surface_sew::COMMANDS);
    v.extend_from_slice(working::COMMANDS);
    v.sort_by_key(|c| c.id);
    v
});

/// Every command, sorted by id.
#[must_use]
pub fn registry() -> &'static [CommandSpec] {
    &REGISTRY
}

/// The command with `id`.
#[must_use]
pub fn find(id: &str) -> Option<&'static CommandSpec> {
    registry().iter().find(|c| c.id == id)
}

/// Commands too slow to run on every parameter change (a front end skips their live preview).
const HEAVY: &[&str] = &[
    "align.auto",
    "align.global",
    "align.icp",
    "align.pair_coarse",
    "body.compare",
    "body.from_regions",
    "body.plan_regions",
    "body.refit_faces",
    "body.refit_features",
    "body.to_mesh",
    "deviation.compute",
    "deviation.hotspots",
    "deviation.noise",
    "deviation.stats",
    "deviation.to_primitive",
    "export.iges",
    "export.section_sheet",
    "export.step",
    "feature.replay",
    "import.step",
    "mesh.clean",
    "mesh.close_handles",
    "mesh.decimate",
    "mesh.export",
    "mesh.fill_holes",
    "mesh.import",
    "mesh.import_stream",
    "mesh.merge",
    "mesh.reconstruct",
    "mesh.remesh",
    "mesh.remove_outliers",
    "mesh.smooth",
    "mesh.store_info",
    "mesh.thicken",
    "primitive.auto_constrain",
    "primitive.fit",
    "primitive.symmetry",
    "scan.qa",
    "scan.split",
    "scan.to_solid",
    "quad.retopo",
    "region.auto_segment",
    "region.grow",
    "region.resegment",
    "section.stack",
    "sketch.fit_chains",
    "surface.auto",
    "surface.fit",
    "surface.patch",
    "surface.sew",
    "surface.thicken",
    "surface.trim_to_region",
    "surface.wrap",
];

/// Whether command `id` is too slow to preview live (see [`Session::preview`]).
#[must_use]
pub fn is_heavy(id: &str) -> bool {
    HEAVY.contains(&id)
}

/// The error of a command that was cancelled while it ran.
pub(crate) fn cancelled() -> CmdError {
    CmdError::Cancelled
}

/// Is `e` the error of a command that was cancelled?
pub(crate) fn is_cancelled(e: &CmdError) -> bool {
    matches!(e, CmdError::Cancelled)
}

/// No parameters.
#[derive(Clone, Debug, Default, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoParams {}

/// A reference to an object: its numeric id or its name.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(untagged)]
pub enum ObjRef {
    /// By id.
    Id(u64),
    /// By name.
    Name(String),
}

impl ObjRef {
    /// Resolves to an id of the expected kind.
    pub fn resolve(&self, s: &Session, kind: ObjectKind) -> CmdResult<ObjectId> {
        let found = match self {
            ObjRef::Id(i) => s.doc.kind_of(ObjectId(*i)).map(|k| (ObjectId(*i), k)),
            ObjRef::Name(n) => s.doc.find_by_name(n),
        };
        match found {
            Some((id, k)) if k == kind => Ok(id),
            Some((id, k)) => Err(CmdError::params(
                msg::common::OBJECT_KIND_MISMATCH,
                [id.to_string(), format!("{k:?}"), format!("{kind:?}")],
            )),
            None => Err(CmdError::params(msg::common::NO_OBJECT, [format!("{self:?}")])),
        }
    }

    /// Resolves to an id of any kind.
    pub fn resolve_any(&self, s: &Session) -> CmdResult<(ObjectId, ObjectKind)> {
        match self {
            ObjRef::Id(i) => s.doc.kind_of(ObjectId(*i)).map(|k| (ObjectId(*i), k)),
            ObjRef::Name(n) => s.doc.find_by_name(n),
        }
        .ok_or_else(|| CmdError::params(msg::common::NO_OBJECT, [format!("{self:?}")]))
    }
}

/// Refuses when the session has no file access (web, MCP sandbox): for commands that work on a
/// directory or stream a file and so cannot take their data inline.
pub fn require_files(s: &Session) -> CmdResult<()> {
    if s.allow_files { Ok(()) } else { Err(CmdError::unavailable(msg::common::FILES_UNAVAILABLE_WORKS_ON_DISK, [])) }
}

/// Reads a file, refusing when the session has no file access. A `picked:` path is a file the
/// user picked in the interface ([`crate::picked`]): it is taken out of the session's store, with
/// or without file access, and a second read of it fails.
pub fn read_file(s: &Session, path: &str) -> CmdResult<Vec<u8>> {
    if crate::PickedFiles::is_picked(path) {
        return s
            .picked
            .take(path)
            .ok_or_else(|| CmdError::failed(msg::common::PICKED_FILE_NOT_HELD, [path.to_string()]));
    }
    if !s.allow_files {
        return Err(CmdError::unavailable(msg::common::FILES_UNAVAILABLE_PASS_DATA_INLINE, []));
    }
    std::fs::read(path).map_err(|e| CmdError::failed(msg::common::CANNOT_READ_FILE, [path.to_string(), e.to_string()]))
}

/// Writes a file, refusing when the session has no file access. Nothing is written for a
/// command that was cancelled meanwhile, and the file appears whole or not at all: the data
/// goes to a temporary file beside it, which is renamed over `path` once written.
pub fn write_file(s: &Session, path: &str, data: &[u8]) -> CmdResult<()> {
    if !s.allow_files {
        return Err(CmdError::unavailable(msg::common::FILES_UNAVAILABLE_ASK_DATA_INLINE, []));
    }
    if s.cancel.is_cancelled() {
        return Err(cancelled());
    }
    let failed =
        |e: std::io::Error| CmdError::failed(msg::common::CANNOT_WRITE_FILE, [path.to_string(), e.to_string()]);
    let partial = format!("{path}{PARTIAL_SUFFIX}");
    std::fs::write(&partial, data).map_err(failed)?;
    if s.cancel.is_cancelled() {
        let _ = std::fs::remove_file(&partial);
        return Err(cancelled());
    }
    std::fs::rename(&partial, path).map_err(|e| {
        let _ = std::fs::remove_file(&partial);
        failed(e)
    })
}

/// What [`write_file`] appends to the name of the file it writes before renaming it into place.
const PARTIAL_SUFFIX: &str = ".part";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_are_dotted_unique_and_schemas_build() {
        let reg = registry();
        assert!(!reg.is_empty());
        for w in reg.windows(2) {
            assert!(w[0].id < w[1].id, "duplicate or unsorted id {}", w[1].id);
        }
        for c in reg {
            let parts: Vec<&str> = c.id.split('.').collect();
            assert_eq!(parts.len(), 2, "{} is not area.verb", c.id);
            assert!(c.id.chars().all(|ch| ch.is_ascii_lowercase() || ch == '.' || ch == '_'), "{}", c.id);
            assert!((c.input)().is_object(), "{} input schema", c.id);
            assert!((c.output)().is_object(), "{} output schema", c.id);
            assert!(!c.summary.is_empty() && !c.label.is_empty());
        }
        for h in HEAVY {
            assert!(find(h).is_some(), "heavy list names unknown command {h}");
        }
    }
}
