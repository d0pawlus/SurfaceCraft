//! Messages of the `body` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `chord must be positive`
pub const CHORD_MUST_BE_POSITIVE: Message = Message::new("chord_must_be_positive", "chord must be positive");

/// Every message of this area.
pub const ALL: &[Message] = &[CHORD_MUST_BE_POSITIVE];
