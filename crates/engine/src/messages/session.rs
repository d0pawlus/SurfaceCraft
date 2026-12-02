//! Messages of the `session` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `cancelled`
pub const CANCELLED: Message = Message::new("cancelled", "cancelled");
/// `the cancelled command is still finishing`
pub const CANCELLED_COMMAND_STILL_FINISHING: Message =
    Message::new("cancelled_command_still_finishing", "the cancelled command is still finishing");
/// `{}`: free text (an error of the kernel or a library, a message that has no code of its own)
pub const KERNEL_ERROR: Message = Message::new("kernel_error", "{}");
/// `{} is running`
pub const COMMAND_IS_RUNNING: Message = Message::new("command_is_running", "{} is running");
/// `{} does not change the document`
pub const DOES_NOT_CHANGE_THE_DOCUMENT: Message =
    Message::new("does_not_change_the_document", "{} does not change the document");
/// `internal error in '{}' (rolled back)`
pub const INTERNAL: Message = Message::new("internal", "internal error in `{}` (rolled back)");
/// `invalid parameters: {}`
pub const KIND_INVALID_PARAMS: Message = Message::new("kind_invalid_params", "invalid parameters: {}");
/// `not available: {}`
pub const KIND_UNAVAILABLE: Message = Message::new("kind_unavailable", "not available: {}");
/// `{} has no read-only form`
pub const NO_READ_ONLY_FORM: Message = Message::new("no_read_only_form", "{} has no read-only form");
/// `{} is not a query`
pub const NOT_A_QUERY: Message = Message::new("not_a_query", "{} is not a query");
/// `a script is {"commands": [...]}`
pub const SCRIPT_SHAPE: Message = Message::new("script_shape", "a script is {\"commands\": [...]}");
/// `step {}: missing "command"`
pub const SCRIPT_STEP_WITHOUT_COMMAND: Message =
    Message::new("script_step_without_command", "step {}: missing \"command\"");
/// `{} is too heavy to preview`
pub const TOO_HEAVY_TO_PREVIEW: Message = Message::new("too_heavy_to_preview", "{} is too heavy to preview");
/// `unknown command '{}'`
pub const UNKNOWN_COMMAND: Message = Message::new("unknown_command", "unknown command `{}`");

/// Every message of this area.
pub const ALL: &[Message] = &[
    KERNEL_ERROR,
    CANCELLED,
    CANCELLED_COMMAND_STILL_FINISHING,
    COMMAND_IS_RUNNING,
    DOES_NOT_CHANGE_THE_DOCUMENT,
    INTERNAL,
    KIND_INVALID_PARAMS,
    KIND_UNAVAILABLE,
    NO_READ_ONLY_FORM,
    NOT_A_QUERY,
    SCRIPT_SHAPE,
    SCRIPT_STEP_WITHOUT_COMMAND,
    TOO_HEAVY_TO_PREVIEW,
    UNKNOWN_COMMAND,
];
