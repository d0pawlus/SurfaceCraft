//! Messages of the `working` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `mesh {} has a working copy already; promote or discard it first`
pub const MESH_HAS_A_WORKING_COPY_ALREADY: Message =
    Message::new("mesh_has_a_working_copy_already", "mesh {} has a working copy already; promote or discard it first");
/// `mesh {} has no working copy; start one with mesh.working_begin`
pub const MESH_HAS_NO_WORKING_COPY_START: Message =
    Message::new("mesh_has_no_working_copy_start", "mesh {} has no working copy; start one with mesh.working_begin");
/// `mesh {}: the working copy and the original both need triangles to measure a distance`
pub const WORKING_COPY_DISTANCE_NEEDS_TRIANGLES: Message = Message::new(
    "working_copy_distance_needs_triangles",
    "mesh {}: the working copy and the original both need triangles to measure a distance",
);

/// Every message of this area.
pub const ALL: &[Message] =
    &[MESH_HAS_A_WORKING_COPY_ALREADY, MESH_HAS_NO_WORKING_COPY_START, WORKING_COPY_DISTANCE_NEEDS_TRIANGLES];
