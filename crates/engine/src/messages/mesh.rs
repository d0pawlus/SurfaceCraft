//! Messages of the `mesh` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a coordinate is not finite after scaling: the scale or the units are too large for these values`
pub const A_COORDINATE_IS_NOT_FINITE_AFTER: Message = Message::new(
    "a_coordinate_is_not_finite_after",
    "a coordinate is not finite after scaling: the scale or the units are too large for these values",
);
/// `cannot tell the mesh format; pass 'format'`
pub const CANNOT_TELL_THE_MESH_FORMAT_PASS: Message =
    Message::new("cannot_tell_the_mesh_format_pass", "cannot tell the mesh format; pass `format`");
/// `center must be finite`
pub const CENTER_MUST_BE_FINITE: Message = Message::new("center_must_be_finite", "center must be finite");
/// `{}; import it with 'reduce_to' (at most {}) to reduce it while it is read`
pub const IMPORT_TOO_LARGE_USE_REDUCE_TO: Message = Message::new(
    "import_too_large_use_reduce_to",
    "{}; import it with `reduce_to` (at most {}) to reduce it while it is read",
);
/// `length must be a positive number`
pub const LENGTH_MUST_BE_A_POSITIVE_NUMBER: Message =
    Message::new("length_must_be_a_positive_number", "length must be a positive number");
/// `matrix is not a finite rigid transform`
pub const MATRIX_IS_NOT_A_FINITE_RIGID: Message =
    Message::new("matrix_is_not_a_finite_rigid", "matrix is not a finite rigid transform");
/// `max_error must be positive`
pub const MAX_ERROR_MUST_BE_POSITIVE: Message =
    Message::new("max_error_must_be_positive", "max_error must be positive");
/// `max_size must be a positive number of mm, not {}`
pub const MAX_SIZE_MUST_BE_A_POSITIVE: Message =
    Message::new("max_size_must_be_a_positive", "max_size must be a positive number of mm, not {}");
/// `mesh {} has no working copy; export the original or start one with mesh.working_begin`
pub const MESH_HAS_NO_WORKING_COPY_EXPORT: Message = Message::new(
    "mesh_has_no_working_copy_export",
    "mesh {} has no working copy; export the original or start one with mesh.working_begin",
);
/// `mesh {} is listed twice: list each scan once`
pub const MESH_IS_LISTED_TWICE_LIST_EACH: Message =
    Message::new("mesh_is_listed_twice_list_each", "mesh {} is listed twice: list each scan once");
/// `mesh {} vanished on import`
pub const MESH_VANISHED_ON_IMPORT: Message = Message::new("mesh_vanished_on_import", "mesh {} vanished on import");
/// `{} must be in [0, 1]`
pub const VALUE_OUT_OF_RANGE_0_1: Message = Message::new("value_out_of_range_0_1", "{} must be in [0, 1]");
/// `no tolerance can be taken from the scans (no noise, no edges): give one`
pub const NO_TOLERANCE_FROM_SCANS: Message =
    Message::new("no_tolerance_from_scans", "no tolerance can be taken from the scans (no noise, no edges): give one");
/// `noise must be ≥ 0`
pub const NOISE_NEGATIVE: Message = Message::new("noise_negative", "noise must be ≥ 0");
/// `objects must list 2 to {} meshes, not {}`
pub const OBJECTS_MUST_LIST_2_TO_MESHES: Message =
    Message::new("objects_must_list_2_to_meshes", "objects must list 2 to {} meshes, not {}");
/// `outlier_ratio must be ≥ 0`
pub const OUTLIER_RATIO_NEGATIVE: Message = Message::new("outlier_ratio_negative", "outlier_ratio must be ≥ 0");
/// `point cloud: {}`
pub const POINT_CLOUD_FAILED: Message = Message::new("point_cloud_failed", "point cloud: {}");
/// `ratio must be in (0, 1]`
pub const RATIO_OUT_OF_RANGE: Message = Message::new("ratio_out_of_range", "ratio must be in (0, 1]");
/// `reduce_to must be between {} and {}`
pub const REDUCE_TO_OUT_OF_RANGE: Message =
    Message::new("reduce_to_out_of_range", "reduce_to must be between {} and {}");
/// `rotation centre must be finite`
pub const ROTATION_CENTRE_MUST_BE_FINITE: Message =
    Message::new("rotation_centre_must_be_finite", "rotation centre must be finite");
/// `rotation needs a finite non-zero axis and angle`
pub const ROTATION_NEEDS_A_FINITE_NON_ZERO: Message =
    Message::new("rotation_needs_a_finite_non_zero", "rotation needs a finite non-zero axis and angle");
/// `scan {} has no triangles`
pub const SCAN_HAS_NO_TRIANGLES: Message = Message::new("scan_has_no_triangles", "scan {} has no triangles");
/// `scan {} is invalid: {}`
pub const SCAN_IS_INVALID: Message = Message::new("scan_is_invalid", "scan {} is invalid: {}");
/// `share must be in (0, 1]`
pub const SHARE_OUT_OF_RANGE: Message = Message::new("share_out_of_range", "share must be in (0, 1]");
/// `share needs a tolerance`
pub const SHARE_NEEDS_A_TOLERANCE: Message = Message::new("share_needs_a_tolerance", "share needs a tolerance");
/// `sizes must be positive`
pub const SIZES_MUST_BE_POSITIVE: Message = Message::new("sizes_must_be_positive", "sizes must be positive");
/// `target must be at least one triangle`
pub const TARGET_MUST_BE_AT_LEAST_ONE: Message =
    Message::new("target_must_be_at_least_one", "target must be at least one triangle");
/// `the converted mesh would not be finite`
pub const CONVERTED_MESH_NOT_FINITE: Message =
    Message::new("converted_mesh_not_finite", "the converted mesh would not be finite");
/// `the mesh could not be reduced`
pub const THE_MESH_COULD_NOT_BE_REDUCED: Message =
    Message::new("the_mesh_could_not_be_reduced", "the mesh could not be reduced");
/// `the mesh has no edges to measure`
pub const MESH_WITHOUT_EDGES: Message = Message::new("mesh_without_edges", "the mesh has no edges to measure");
/// `the mesh is invalid: {}`
pub const THE_MESH_IS_INVALID: Message = Message::new("the_mesh_is_invalid", "the mesh is invalid: {}");
/// `the mesh is not valid (indices or coordinates)`
pub const THE_MESH_IS_NOT_VALID_INDICES: Message =
    Message::new("the_mesh_is_not_valid_indices", "the mesh is not valid (indices or coordinates)");
/// `the points and the origin must be finite`
pub const POINTS_AND_ORIGIN_NOT_FINITE: Message =
    Message::new("points_and_origin_not_finite", "the points and the origin must be finite");
/// `the scale factor {} is outside {}..{}: check the length and the points`
pub const THE_SCALE_FACTOR_IS_OUTSIDE_CHECK: Message = Message::new(
    "the_scale_factor_is_outside_check",
    "the scale factor {} is outside {}..{}: check the length and the points",
);
/// `the scaled mesh would not be finite`
pub const SCALED_MESH_NOT_FINITE: Message =
    Message::new("scaled_mesh_not_finite", "the scaled mesh would not be finite");
/// `the surfaces {} were fitted to this mesh and cannot be rescaled: delete them and fit again after scaling`
pub const SURFACES_BLOCK_RESCALE: Message = Message::new(
    "surfaces_block_rescale",
    "the surfaces {} were fitted to this mesh and cannot be rescaled: delete them and fit again after scaling",
);
/// `the two points coincide: they must define a length`
pub const POINTS_COINCIDE: Message =
    Message::new("points_coincide", "the two points coincide: they must define a length");
/// `this mesh was sized by mesh.scale_from_length: its unit cannot be set; undo that first`
pub const THIS_MESH_WAS_SIZED_BY_MESH: Message = Message::new(
    "this_mesh_was_sized_by_mesh",
    "this mesh was sized by mesh.scale_from_length: its unit cannot be set; undo that first",
);
/// `translation must be finite`
pub const TRANSLATION_MUST_BE_FINITE: Message =
    Message::new("translation_must_be_finite", "translation must be finite");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_COORDINATE_IS_NOT_FINITE_AFTER,
    CANNOT_TELL_THE_MESH_FORMAT_PASS,
    CENTER_MUST_BE_FINITE,
    IMPORT_TOO_LARGE_USE_REDUCE_TO,
    LENGTH_MUST_BE_A_POSITIVE_NUMBER,
    MATRIX_IS_NOT_A_FINITE_RIGID,
    MAX_ERROR_MUST_BE_POSITIVE,
    MAX_SIZE_MUST_BE_A_POSITIVE,
    MESH_HAS_NO_WORKING_COPY_EXPORT,
    MESH_IS_LISTED_TWICE_LIST_EACH,
    MESH_VANISHED_ON_IMPORT,
    VALUE_OUT_OF_RANGE_0_1,
    NO_TOLERANCE_FROM_SCANS,
    NOISE_NEGATIVE,
    OBJECTS_MUST_LIST_2_TO_MESHES,
    OUTLIER_RATIO_NEGATIVE,
    POINT_CLOUD_FAILED,
    RATIO_OUT_OF_RANGE,
    REDUCE_TO_OUT_OF_RANGE,
    ROTATION_CENTRE_MUST_BE_FINITE,
    ROTATION_NEEDS_A_FINITE_NON_ZERO,
    SCAN_HAS_NO_TRIANGLES,
    SCAN_IS_INVALID,
    SHARE_OUT_OF_RANGE,
    SHARE_NEEDS_A_TOLERANCE,
    SIZES_MUST_BE_POSITIVE,
    TARGET_MUST_BE_AT_LEAST_ONE,
    CONVERTED_MESH_NOT_FINITE,
    THE_MESH_COULD_NOT_BE_REDUCED,
    MESH_WITHOUT_EDGES,
    THE_MESH_IS_INVALID,
    THE_MESH_IS_NOT_VALID_INDICES,
    POINTS_AND_ORIGIN_NOT_FINITE,
    THE_SCALE_FACTOR_IS_OUTSIDE_CHECK,
    SCALED_MESH_NOT_FINITE,
    SURFACES_BLOCK_RESCALE,
    POINTS_COINCIDE,
    THIS_MESH_WAS_SIZED_BY_MESH,
    TRANSLATION_MUST_BE_FINITE,
];
