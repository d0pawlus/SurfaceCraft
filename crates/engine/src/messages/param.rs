//! Messages of the `param` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `parameter '{}' is used by {}`
pub const PARAMETER_IS_USED_BY: Message = Message::new("parameter_is_used_by", "parameter `{}` is used by {}");
/// `the document holds expressions that do not parse: {}`
pub const THE_DOCUMENT_HOLDS_EXPRESSIONS_THAT_DO: Message =
    Message::new("the_document_holds_expressions_that_do", "the document holds expressions that do not parse: {}");

/// Every message of this area.
pub const ALL: &[Message] = &[PARAMETER_IS_USED_BY, THE_DOCUMENT_HOLDS_EXPRESSIONS_THAT_DO];
