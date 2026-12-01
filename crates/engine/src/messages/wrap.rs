//! Messages of the `wrap` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `continuity must be "g1" or "g0", not "{}"`
pub const CONTINUITY_MUST_BE_G1_OR_G0: Message =
    Message::new("continuity_must_be_g1_or_g0", "continuity must be \"g1\" or \"g0\", not \"{}\"");
/// `crease_deg must be within 1..={}`
pub const CREASE_DEG_OUT_OF_RANGE: Message =
    Message::new("crease_deg_out_of_range", "crease_deg must be within 1..={}");
/// `max_patches must be 12..={}`
pub const MAX_PATCHES_OUT_OF_RANGE_12: Message =
    Message::new("max_patches_out_of_range_12", "max_patches must be 12..={}");
/// `refine must be "adaptive" or "uniform", not "{}"`
pub const REFINE_MUST_BE_ADAPTIVE_OR_UNIFORM: Message =
    Message::new("refine_must_be_adaptive_or_uniform", "refine must be \"adaptive\" or \"uniform\", not \"{}\"");
/// `the mesh is empty or invalid`
pub const THE_MESH_IS_EMPTY_OR_INVALID: Message =
    Message::new("the_mesh_is_empty_or_invalid", "the mesh is empty or invalid");
/// `the scan gave no patches`
pub const THE_SCAN_GAVE_NO_PATCHES: Message = Message::new("the_scan_gave_no_patches", "the scan gave no patches");

/// Every message of this area.
pub const ALL: &[Message] = &[
    CONTINUITY_MUST_BE_G1_OR_G0,
    CREASE_DEG_OUT_OF_RANGE,
    MAX_PATCHES_OUT_OF_RANGE_12,
    REFINE_MUST_BE_ADAPTIVE_OR_UNIFORM,
    THE_MESH_IS_EMPTY_OR_INVALID,
    THE_SCAN_GAVE_NO_PATCHES,
];
