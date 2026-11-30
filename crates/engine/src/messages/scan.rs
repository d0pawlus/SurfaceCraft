//! Messages of the `scan` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `min_share must be above 0 and at most 1`
pub const MIN_SHARE_MUST_BE_ABOVE_0: Message =
    Message::new("min_share_must_be_above_0", "min_share must be above 0 and at most 1");

/// Every message of this area.
pub const ALL: &[Message] = &[MIN_SHARE_MUST_BE_ABOVE_0];
