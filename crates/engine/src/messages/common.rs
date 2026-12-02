//! Messages of the `common` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `cannot read {}: {}`
pub const CANNOT_READ_FILE: Message = Message::new("cannot_read_file", "cannot read {}: {}");
/// `cannot write {}: {}`
pub const CANNOT_WRITE_FILE: Message = Message::new("cannot_write_file", "cannot write {}: {}");
/// `file paths are not available here; ask for the data inline`
pub const FILES_UNAVAILABLE_ASK_DATA_INLINE: Message =
    Message::new("files_unavailable_ask_data_inline", "file paths are not available here; ask for the data inline");
/// `file paths are not available here; pass the data inline`
pub const FILES_UNAVAILABLE_PASS_DATA_INLINE: Message =
    Message::new("files_unavailable_pass_data_inline", "file paths are not available here; pass the data inline");
/// `file paths are not available here; this command works on files on disk`
pub const FILES_UNAVAILABLE_WORKS_ON_DISK: Message = Message::new(
    "files_unavailable_works_on_disk",
    "file paths are not available here; this command works on files on disk",
);
/// `give exactly one of 'path' or 'data'`
pub const GIVE_PATH_OR_DATA: Message = Message::new("give_path_or_data", "give exactly one of `path` or `data`");
/// `give 'region' or 'mesh'`
pub const GIVE_REGION_OR_MESH: Message = Message::new("give_region_or_mesh", "give `region` or `mesh`");
/// `give 'region', or 'mesh' and 'triangles'`
pub const GIVE_REGION_OR_MESH_AND_TRIANGLES: Message =
    Message::new("give_region_or_mesh_and_triangles", "give `region`, or `mesh` and `triangles`");
/// `{} is a {}, not a {}`
pub const OBJECT_KIND_MISMATCH: Message = Message::new("object_kind_mismatch", "{} is a {}, not a {}");
/// `min_within must be within 0..=1`
pub const MIN_WITHIN_OUT_OF_RANGE: Message = Message::new("min_within_out_of_range", "min_within must be within 0..=1");
/// `{} must be a positive number`
pub const MUST_BE_A_POSITIVE_NUMBER: Message =
    Message::new("must_be_a_positive_number", "{} must be a positive number");
/// `no body {}`
pub const NO_BODY: Message = Message::new("no_body", "no body {}");
/// `no mesh`
pub const NO_MESH_GIVEN: Message = Message::new("no_mesh_given", "no mesh");
/// `no mesh {}`
pub const NO_MESH_ID: Message = Message::new("no_mesh_id", "no mesh {}");
/// `no object {}`
pub const NO_OBJECT: Message = Message::new("no_object", "no object {}");
/// `no primitive {}`
pub const NO_PRIMITIVE: Message = Message::new("no_primitive", "no primitive {}");
/// `no region`
pub const NO_REGION_GIVEN: Message = Message::new("no_region_given", "no region");
/// `no region {}`
pub const NO_REGION_ID: Message = Message::new("no_region_id", "no region {}");
/// `no surface {}`
pub const NO_SURFACE: Message = Message::new("no_surface", "no surface {}");
/// `scale must be positive`
pub const SCALE_MUST_BE_POSITIVE: Message = Message::new("scale_must_be_positive", "scale must be positive");
/// `the surface has no face`
pub const THE_SURFACE_HAS_NO_FACE: Message = Message::new("the_surface_has_no_face", "the surface has no face");
/// `tolerance must be a positive number`
pub const TOLERANCE_MUST_BE_A_POSITIVE_NUMBER: Message =
    Message::new("tolerance_must_be_a_positive_number", "tolerance must be a positive number");
/// `tolerance must be positive`
pub const TOLERANCE_MUST_BE_POSITIVE: Message =
    Message::new("tolerance_must_be_positive", "tolerance must be positive");
/// `{} is not held (already read or never picked); pick the file again`
pub const PICKED_FILE_NOT_HELD: Message =
    Message::new("picked_file_not_held", "{} is not held (already read or never picked); pick the file again");
/// `triangle {} out of range`
pub const TRIANGLE_OUT_OF_RANGE: Message = Message::new("triangle_out_of_range", "triangle {} out of range");

/// Every message of this area.
pub const ALL: &[Message] = &[
    CANNOT_READ_FILE,
    CANNOT_WRITE_FILE,
    FILES_UNAVAILABLE_ASK_DATA_INLINE,
    FILES_UNAVAILABLE_PASS_DATA_INLINE,
    FILES_UNAVAILABLE_WORKS_ON_DISK,
    GIVE_PATH_OR_DATA,
    GIVE_REGION_OR_MESH,
    GIVE_REGION_OR_MESH_AND_TRIANGLES,
    OBJECT_KIND_MISMATCH,
    PICKED_FILE_NOT_HELD,
    MIN_WITHIN_OUT_OF_RANGE,
    MUST_BE_A_POSITIVE_NUMBER,
    NO_BODY,
    NO_MESH_GIVEN,
    NO_MESH_ID,
    NO_OBJECT,
    NO_PRIMITIVE,
    NO_REGION_GIVEN,
    NO_REGION_ID,
    NO_SURFACE,
    SCALE_MUST_BE_POSITIVE,
    THE_SURFACE_HAS_NO_FACE,
    TOLERANCE_MUST_BE_A_POSITIVE_NUMBER,
    TOLERANCE_MUST_BE_POSITIVE,
    TRIANGLE_OUT_OF_RANGE,
];
