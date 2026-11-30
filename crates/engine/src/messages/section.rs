//! Messages of the `section` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a stack of more than one plane needs a non-zero step`
pub const A_STACK_OF_MORE_THAN_ONE: Message =
    Message::new("a_stack_of_more_than_one", "a stack of more than one plane needs a non-zero step");
/// `count must be between 1 and {}`
pub const COUNT_MUST_BE_BETWEEN_1_AND: Message =
    Message::new("count_must_be_between_1_and", "count must be between 1 and {}");
/// `start and step must be finite (mm)`
pub const START_AND_STEP_MUST_BE_FINITE: Message =
    Message::new("start_and_step_must_be_finite", "start and step must be finite (mm)");
/// `the planes need a finite origin and a non-zero, finite normal`
pub const THE_PLANES_NEED_A_FINITE_ORIGIN: Message =
    Message::new("the_planes_need_a_finite_origin", "the planes need a finite origin and a non-zero, finite normal");
/// `tolerance must be zero or positive (mm)`
pub const TOLERANCE_MUST_BE_ZERO_OR_POSITIVE: Message =
    Message::new("tolerance_must_be_zero_or_positive", "tolerance must be zero or positive (mm)");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_STACK_OF_MORE_THAN_ONE,
    COUNT_MUST_BE_BETWEEN_1_AND,
    START_AND_STEP_MUST_BE_FINITE,
    THE_PLANES_NEED_A_FINITE_ORIGIN,
    TOLERANCE_MUST_BE_ZERO_OR_POSITIVE,
];
