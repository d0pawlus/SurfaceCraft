//! Messages of the `deviation` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `compare against a primitive, mesh, body or surface`
pub const COMPARE_AGAINST_A_PRIMITIVE_MESH_BODY: Message =
    Message::new("compare_against_a_primitive_mesh_body", "compare against a primitive, mesh, body or surface");
/// `{} has no current deviation map: run deviation.compute with show`
pub const HAS_NO_CURRENT_DEVIATION_MAP_RUN: Message = Message::new(
    "has_no_current_deviation_map_run",
    "{} has no current deviation map: run deviation.compute with show",
);
/// `limit must be at most {}`
pub const LIMIT_MUST_BE_AT_MOST: Message = Message::new("limit_must_be_at_most", "limit must be at most {}");
/// `min_area must be zero or positive`
pub const MIN_AREA_MUST_BE_ZERO_OR: Message =
    Message::new("min_area_must_be_zero_or", "min_area must be zero or positive");
/// `{} must be positive`
pub const MUST_BE_POSITIVE: Message = Message::new("must_be_positive", "{} must be positive");
/// `the deviation map of {} does not fit its mesh`
pub const THE_DEVIATION_MAP_OF_DOES_NOT: Message =
    Message::new("the_deviation_map_of_does_not", "the deviation map of {} does not fit its mesh");
/// `the region belongs to another mesh`
pub const THE_REGION_BELONGS_TO_ANOTHER_MESH: Message =
    Message::new("the_region_belongs_to_another_mesh", "the region belongs to another mesh");
/// `triangle {} is not on {}`
pub const TRIANGLE_IS_NOT_ON: Message = Message::new("triangle_is_not_on", "triangle {} is not on {}");

/// Every message of this area.
pub const ALL: &[Message] = &[
    COMPARE_AGAINST_A_PRIMITIVE_MESH_BODY,
    HAS_NO_CURRENT_DEVIATION_MAP_RUN,
    LIMIT_MUST_BE_AT_MOST,
    MIN_AREA_MUST_BE_ZERO_OR,
    MUST_BE_POSITIVE,
    THE_DEVIATION_MAP_OF_DOES_NOT,
    THE_REGION_BELONGS_TO_ANOTHER_MESH,
    TRIANGLE_IS_NOT_ON,
];
