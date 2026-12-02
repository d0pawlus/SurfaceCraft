//! Messages of the `exchange` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `{} is not a surface or body`
pub const IS_NOT_A_SURFACE_OR_BODY: Message = Message::new("is_not_a_surface_or_body", "{} is not a surface or body");
/// `no objects to export`
pub const NO_OBJECTS_TO_EXPORT: Message = Message::new("no_objects_to_export", "no objects to export");
/// `sheets and solids go to separate STEP files: export them in two calls`
pub const SHEETS_AND_SOLIDS_GO_TO_SEPARATE: Message = Message::new(
    "sheets_and_solids_go_to_separate",
    "sheets and solids go to separate STEP files: export them in two calls",
);
/// `the file has no bodies`
pub const THE_FILE_HAS_NO_BODIES: Message = Message::new("the_file_has_no_bodies", "the file has no bodies");

/// Every message of this area.
pub const ALL: &[Message] =
    &[IS_NOT_A_SURFACE_OR_BODY, NO_OBJECTS_TO_EXPORT, SHEETS_AND_SOLIDS_GO_TO_SEPARATE, THE_FILE_HAS_NO_BODIES];
