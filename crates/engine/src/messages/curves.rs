//! Messages of the `curves` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `no region could be turned into a patch: {}`
pub const NO_REGION_COULD_BE_TURNED_INTO: Message =
    Message::new("no_region_could_be_turned_into", "no region could be turned into a patch: {}");
/// `no smooth region with at least three corners found ({} regions; {}): lower 'angle' or raise 'min_triangles'`
pub const NO_SMOOTH_REGION_WITH_AT_LEAST: Message = Message::new(
    "no_smooth_region_with_at_least",
    "no smooth region with at least three corners found ({} regions; {}): lower `angle` or raise `min_triangles`",
);
/// `too few triangles (need 20)`
pub const TOO_FEW_TRIANGLES_NEED_20: Message = Message::new("too_few_triangles_need_20", "too few triangles (need 20)");

/// Every message of this area.
pub const ALL: &[Message] =
    &[NO_REGION_COULD_BE_TURNED_INTO, NO_SMOOTH_REGION_WITH_AT_LEAST, TOO_FEW_TRIANGLES_NEED_20];
