//! Messages of the `doc` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `nothing to redo`
pub const NOTHING_TO_REDO: Message = Message::new("nothing_to_redo", "nothing to redo");
/// `nothing to undo`
pub const NOTHING_TO_UNDO: Message = Message::new("nothing_to_undo", "nothing to undo");
/// `project file is not UTF-8`
pub const PROJECT_FILE_IS_NOT_UTF_8: Message = Message::new("project_file_is_not_utf_8", "project file is not UTF-8");

/// Every message of this area.
pub const ALL: &[Message] = &[NOTHING_TO_REDO, NOTHING_TO_UNDO, PROJECT_FILE_IS_NOT_UTF_8];
