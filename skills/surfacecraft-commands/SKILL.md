---
name: surfacecraft-commands
description: Adding or changing a SurfaceCraft command, crate boundaries, the CLI and MCP.
---

# Commands

- A command lives in `crates/engine/src/cmd/<area>.rs` and is declared with `command!(id, label,
  group, undoable, summary, Input, Output, handler)`. `Input` derives `Deserialize + JsonSchema`
  with `#[serde(deny_unknown_fields)]`; `Output` derives `Serialize + JsonSchema`. The registry is
  sorted by id; ids are `area.verb` in lowercase.
- A handler never opens a dialog, never blocks on user input, and touches files only through
  `cmd::read_file` / `cmd::write_file` (refused when `Session::allow_files` is false, e.g. web, MCP
  sandbox). Anything that takes a path also accepts inline base64 data or returns it.
  A `picked:` path is a file the user picked in the interface, held by the session
  (`Session::picked`, `crates/engine/src/picked.rs`) until `read_file` takes it, also where
  `allow_files` is false: front ends without a file system pass picked files this way, never as
  base64 data (that held the file three to four times and kept a copy in the log).
- A failure is built from a declared message: `CmdError::params / failed / unavailable(msg::<area>::NAME, [values as
  strings])`, where `NAME` is a `Message::new("snake_case_code", "English template with {}")` in
  `crates/engine/src/messages/<area>.rs` (listed in that file's `ALL`). The JSON of a failure is
  `{kind, message, code, args}`; front ends match on `kind` and `code`, never on the words, and the
  Polish interface translates by code from `messages.pl.json`. A new message needs its Polish text in
  `messages.pl.json`, its English one in `messages.en.json` and a row in `docs/error-codes.md` (the test
  `crates/ui-egui/tests/error_codes.rs` and `crates/engine/tests/error_codes.rs` fail otherwise). Free
  text (`CmdError::Failed(String)`, `?` on a foreign error) still works and gets the code `kernel_error` (template `{}`, the text as its one value), keeping its kind; do not decide anything by `contains` or `starts_with` on a message: add a field or a code.
- Undoable commands are snapshotted by the engine and rolled back on error; do not snapshot yourself.
- Objects are referenced by `ObjRef` (numeric id or name).
- Front ends: the desktop/web UI calls `Session::execute` (toolbar, palette, menus); the CLI runs
  `{"commands": [...]}` scripts (`surfacecraft-cli run`) or single commands (`exec`); the MCP server
  (`surfacecraft-cli mcp`) exposes the same registry as tools. A new command needs no front-end code.
- Heavy commands (`cmd::is_heavy`) launched from a UI control run in the background: the UI calls
  `SurfaceCraftApp::launch` (`crates/ui-egui/src/jobs.rs`), which runs them on a fork of the session
  on another thread (`surfacecraft_engine::Job`) and takes the fork over when it is done, with the
  same log entry and undo step as `Session::execute`. The UI thread never waits (in the browser it
  must not). `Session::execute`, the CLI, MCP and scripts are unchanged; a headless
  `SurfaceCraftApp` (tests) runs everything in place. A long loop may look at `Session::cancel`
  and return `cmd::cancelled()` (today: `region.auto_segment`, `region.resegment`, `align.icp`,
  `align.pair_coarse`, `align.global`, `mesh.smooth`); `cmd::write_file` writes nothing for a cancelled command. A cancelled command
  that does not look at the flag runs to its end, and no other heavy command starts before that.
  UI code that changes the session takes it from `SurfaceCraftApp::idle_session`, which refuses
  while a command runs.
- Layers (checked by `cargo xtask layers`): L0 geom; L1 kernel, fit, align, sketch; L2 deviation,
  doc; L3 io; L4 engine; L5 ui-egui, mcp; apps. A crate depends only on lower layers (or earlier
  crates of its own layer, listed in `INTRA_LAYER_ORDER`). Only `kernel` uses solidcore.
- The one exception to "every command is logged" is `Session::query` (`crates/engine/src/session.rs`).
  It runs a read-only command on a shared `&Session` without a log entry or a history step, so that
  the desktop UI can poll a value on every frame (today only `deviation.at`, for the viewport
  readout). The ids it accepts are a private list in `session.rs`; a command joins it only if it is
  declared with `read_command!` (it has a `read` form), is not undoable and is not heavy. It is
  UI-only: the MCP server, the CLI and scripts reach commands through `execute`, which logs them,
  and replay of the log is unaffected because queries are never in it.
