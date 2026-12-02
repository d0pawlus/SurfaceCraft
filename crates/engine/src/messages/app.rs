//! Messages of the `app` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a batch has at most {} steps`
pub const A_BATCH_HAS_AT_MOST_STEPS: Message =
    Message::new("a_batch_has_at_most_steps", "a batch has at most {} steps");
/// `no guide '{}'; guides: {}`
pub const NO_GUIDE_GUIDES: Message = Message::new("no_guide_guides", "no guide `{}`; guides: {}");
/// `no such command `{}``
pub const NO_SUCH_COMMAND: Message = Message::new("no_such_command", "no such command `{}`");
/// `step {}: app.batch cannot run inside app.batch`
pub const STEP_APP_BATCH_CANNOT_RUN_INSIDE: Message =
    Message::new("step_app_batch_cannot_run_inside", "step {}: app.batch cannot run inside app.batch");
/// `step {}: unknown command '{}'`
pub const STEP_UNKNOWN_COMMAND: Message = Message::new("step_unknown_command", "step {}: unknown command `{}`");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_BATCH_HAS_AT_MOST_STEPS,
    NO_GUIDE_GUIDES,
    NO_SUCH_COMMAND,
    STEP_APP_BATCH_CANNOT_RUN_INSIDE,
    STEP_UNKNOWN_COMMAND,
];
