//! Messages of the `param` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `parameter '{}' is used by {}`
pub const PARAMETER_IN_USE: Message = Message::new("parameter_in_use", "parameter `{}` is used by {}");
/// `the document holds expressions that do not parse: {}`
pub const THE_DOCUMENT_HOLDS_EXPRESSIONS_THAT_DO: Message =
    Message::new("the_document_holds_expressions_that_do", "the document holds expressions that do not parse: {}");

/// `{} ('{}'): {}`
pub const EXPRESSION_FAILED: Message = Message::new("expression_failed", "{} (`{}`): {}");

/// Every message of this area.
pub const ALL: &[Message] = &[EXPRESSION_FAILED, PARAMETER_IN_USE, THE_DOCUMENT_HOLDS_EXPRESSIONS_THAT_DO];
