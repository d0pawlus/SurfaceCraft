//! Messages of the `surface` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `at most {} spheres and {} boxes`
pub const AT_MOST_SPHERES_AND_BOXES: Message =
    Message::new("at_most_spheres_and_boxes", "at most {} spheres and {} boxes");
/// `degree must be 1..=5`
pub const DEGREE_OUT_OF_RANGE: Message = Message::new("degree_out_of_range", "degree must be 1..=5");
/// `edge {} of {} could not be sampled`
pub const EDGE_OF_COULD_NOT_BE_SAMPLED: Message =
    Message::new("edge_of_could_not_be_sampled", "edge {} of {} could not be sampled");
/// `exclude_boxes: corners must be finite and 'min' not above 'max'`
pub const EXCLUDE_BOXES_CORNERS_MUST_BE_FINITE: Message = Message::new(
    "exclude_boxes_corners_must_be_finite",
    "exclude_boxes: corners must be finite and `min` not above `max`",
);
/// `exclude_spheres: centre must be finite and radius zero or more`
pub const EXCLUDE_SPHERES_CENTRE_MUST_BE_FINITE: Message = Message::new(
    "exclude_spheres_centre_must_be_finite",
    "exclude_spheres: centre must be finite and radius zero or more",
);
/// `exclude_triangles: at most {} indices`
pub const EXCLUDE_TRIANGLES_AT_MOST_INDICES: Message =
    Message::new("exclude_triangles_at_most_indices", "exclude_triangles: at most {} indices");
/// `exclude_triangles: triangle {} out of range`
pub const EXCLUDE_TRIANGLES_TRIANGLE_OUT_OF_RANGE: Message =
    Message::new("exclude_triangles_triangle_out_of_range", "exclude_triangles: triangle {} out of range");
/// `give 'region', or 'mesh' (and optionally 'triangles')`
pub const GIVE_REGION_OR_MESH_AND_OPTIONALLY: Message =
    Message::new("give_region_or_mesh_and_optionally", "give `region`, or `mesh` (and optionally `triangles`)");
/// `give 'region' or 'mesh', not both`
pub const GIVE_REGION_OR_MESH_NOT_BOTH: Message =
    Message::new("give_region_or_mesh_not_both", "give `region` or `mesh`, not both");
/// `{} is a solid; only sheets are sewn`
pub const SOLID_CANNOT_BE_SEWN: Message = Message::new("solid_cannot_be_sewn", "{} is a solid; only sheets are sewn");
/// `{} is not a surface or sheet body`
pub const IS_NOT_A_SURFACE_OR_SHEET: Message =
    Message::new("is_not_a_surface_or_sheet", "{} is not a surface or sheet body");
/// `max_piece_angle must be between 10 and 80 degrees`
pub const MAX_PIECE_ANGLE_OUT_OF_RANGE: Message =
    Message::new("max_piece_angle_out_of_range", "max_piece_angle must be between 10 and 80 degrees");
/// `max_pieces must be 1..={}`
pub const MAX_PIECES_OUT_OF_RANGE: Message = Message::new("max_pieces_out_of_range", "max_pieces must be 1..={}");
/// `no piece of the region could be fitted: {}`
pub const NO_PIECE_OF_THE_REGION_COULD: Message =
    Message::new("no_piece_of_the_region_could", "no piece of the region could be fitted: {}");
/// `no surface could be fitted`
pub const NO_SURFACE_COULD_BE_FITTED: Message =
    Message::new("no_surface_could_be_fitted", "no surface could be fitted");
/// `no surfaces to sew`
pub const NO_SURFACES_TO_SEW: Message = Message::new("no_surfaces_to_sew", "no surfaces to sew");
/// `{}; note: {}`
pub const FIT_FAILED_WITH_NOTE: Message = Message::new("fit_failed_with_note", "{}; note: {}");
/// `{} objects to sew; at most {}`
pub const OBJECTS_TO_SEW_AT_MOST: Message = Message::new("objects_to_sew_at_most", "{} objects to sew; at most {}");
/// `outline_tolerance must be between 0.001 and 10 mm`
pub const OUTLINE_TOLERANCE_OUT_OF_RANGE: Message =
    Message::new("outline_tolerance_out_of_range", "outline_tolerance must be between 0.001 and 10 mm");
/// `side {}: edge {} of {} could not be sampled`
pub const SIDE_EDGE_NOT_SAMPLED: Message =
    Message::new("side_edge_not_sampled", "side {}: edge {} of {} could not be sampled");
/// `the mesh has too many triangles`
pub const THE_MESH_HAS_TOO_MANY_TRIANGLES: Message =
    Message::new("the_mesh_has_too_many_triangles", "the mesh has too many triangles");
/// `the region is not a single patch over its plane (it folds or is degenerate); split it, or set 'split' to fit it as several height-field pieces`
pub const REGION_NOT_SINGLE_PATCH_OVER_PLANE: Message = Message::new(
    "region_not_single_patch_over_plane",
    "the region is not a single patch over its plane (it folds or is degenerate); split it, or set `split` to fit it as several height-field pieces",
);
/// `the sides do not close: side {} ends {} mm from the nearest end of side {}, at ({}, {}, {}); gaps up to gap_tolerance = {} mm are closed`
pub const THE_SIDES_DO_NOT_CLOSE_SIDE: Message = Message::new(
    "the_sides_do_not_close_side",
    "the sides do not close: side {} ends {} mm from the nearest end of side {}, at ({}, {}, {}); gaps up to gap_tolerance = {} mm are closed",
);
/// `tolerance must be above 0 and at most {} mm`
pub const TOLERANCE_OUT_OF_RANGE: Message =
    Message::new("tolerance_out_of_range", "tolerance must be above 0 and at most {} mm");
/// `too few points for a surface (need {}), after the exclusions`
pub const TOO_FEW_POINTS_FOR_A_SURFACE: Message =
    Message::new("too_few_points_for_a_surface", "too few points for a surface (need {}), after the exclusions");
/// `'triangles' goes with 'mesh', not with 'region'`
pub const TRIANGLES_WITH_REGION: Message =
    Message::new("triangles_with_region", "`triangles` goes with `mesh`, not with `region`");
/// `'triangles' needs 'mesh'`
pub const TRIANGLES_NEEDS_MESH: Message = Message::new("triangles_needs_mesh", "`triangles` needs `mesh`");

/// `gap_tolerance must be positive, at most 1000 mm`
pub const GAP_TOLERANCE_OUT_OF_RANGE: Message =
    Message::new("gap_tolerance_out_of_range", "gap_tolerance must be positive, at most 1000 mm");
/// `point {} is not finite`
pub const INTERIOR_POINT_NOT_FINITE: Message = Message::new("interior_point_not_finite", "point {} is not finite");
/// `point {}: weight must be positive, at most 1e6`
pub const INTERIOR_POINT_WEIGHT_INVALID: Message =
    Message::new("interior_point_weight_invalid", "point {}: weight must be positive, at most 1e6");
/// `max_control must be {} to {}`
pub const MAX_CONTROL_OUT_OF_RANGE: Message = Message::new("max_control_out_of_range", "max_control must be {} to {}");
/// `max_flatten_triangles must be at most {}`
pub const MAX_FLATTEN_TRIANGLES_TOO_LARGE: Message =
    Message::new("max_flatten_triangles_too_large", "max_flatten_triangles must be at most {}");
/// `{} is a {}, not a body or a surface`
pub const NOT_A_BODY_OR_SURFACE: Message = Message::new("not_a_body_or_surface", "{} is a {}, not a body or a surface");
/// `an outline has 1 to {} sides, not {}`
pub const OUTLINE_SIDE_COUNT_INVALID: Message =
    Message::new("outline_side_count_invalid", "an outline has 1 to {} sides, not {}");
/// `'sides' is empty`
pub const SIDES_EMPTY: Message = Message::new("sides_empty", "`sides` is empty");
/// `side {}: the edge names a face the body does not have`
pub const SIDE_EDGE_FACE_MISSING: Message =
    Message::new("side_edge_face_missing", "side {}: the edge names a face the body does not have");
/// `side {}: {} has {} edges, there is no edge {}`
pub const SIDE_EDGE_MISSING: Message =
    Message::new("side_edge_missing", "side {}: {} has {} edges, there is no edge {}");
/// `side {}: the body has {} faces, there is no face {}`
pub const SIDE_FACE_MISSING: Message =
    Message::new("side_face_missing", "side {}: the body has {} faces, there is no face {}");
/// `side {}: give 'face' (a polyline side has no face of its own)`
pub const SIDE_NEEDS_FACE_POLYLINE: Message =
    Message::new("side_needs_face_polyline", "side {}: give `face` (a polyline side has no face of its own)");
/// `side {}: give 'face' (the edge has {} faces)`
pub const SIDE_NEEDS_FACE_SHARED_EDGE: Message =
    Message::new("side_needs_face_shared_edge", "side {}: give `face` (the edge has {} faces)");
/// `side {} has {} points; 2 to {} are accepted`
pub const SIDE_POINT_COUNT_INVALID: Message =
    Message::new("side_point_count_invalid", "side {} has {} points; 2 to {} are accepted");
/// `side {} has a point that is not finite`
pub const SIDE_POINT_NOT_FINITE: Message =
    Message::new("side_point_not_finite", "side {} has a point that is not finite");
/// `side {}: give 'body' and 'edge', or 'points' (not both, and not neither)`
pub const SIDE_SOURCE_INVALID: Message =
    Message::new("side_source_invalid", "side {}: give `body` and `edge`, or `points` (not both, and not neither)");
/// `side {} has no length`
pub const SIDE_WITHOUT_LENGTH: Message = Message::new("side_without_length", "side {} has no length");
/// `at most {} interior points are accepted, not {}`
pub const TOO_MANY_INTERIOR_POINTS: Message =
    Message::new("too_many_interior_points", "at most {} interior points are accepted, not {}");

/// Every message of this area.
pub const ALL: &[Message] = &[
    GAP_TOLERANCE_OUT_OF_RANGE,
    INTERIOR_POINT_NOT_FINITE,
    INTERIOR_POINT_WEIGHT_INVALID,
    MAX_CONTROL_OUT_OF_RANGE,
    MAX_FLATTEN_TRIANGLES_TOO_LARGE,
    NOT_A_BODY_OR_SURFACE,
    OUTLINE_SIDE_COUNT_INVALID,
    SIDES_EMPTY,
    SIDE_EDGE_FACE_MISSING,
    SIDE_EDGE_MISSING,
    SIDE_FACE_MISSING,
    SIDE_NEEDS_FACE_POLYLINE,
    SIDE_NEEDS_FACE_SHARED_EDGE,
    SIDE_POINT_COUNT_INVALID,
    SIDE_POINT_NOT_FINITE,
    SIDE_SOURCE_INVALID,
    SIDE_WITHOUT_LENGTH,
    TOO_MANY_INTERIOR_POINTS,
    AT_MOST_SPHERES_AND_BOXES,
    DEGREE_OUT_OF_RANGE,
    EDGE_OF_COULD_NOT_BE_SAMPLED,
    EXCLUDE_BOXES_CORNERS_MUST_BE_FINITE,
    EXCLUDE_SPHERES_CENTRE_MUST_BE_FINITE,
    EXCLUDE_TRIANGLES_AT_MOST_INDICES,
    EXCLUDE_TRIANGLES_TRIANGLE_OUT_OF_RANGE,
    GIVE_REGION_OR_MESH_AND_OPTIONALLY,
    GIVE_REGION_OR_MESH_NOT_BOTH,
    SOLID_CANNOT_BE_SEWN,
    IS_NOT_A_SURFACE_OR_SHEET,
    MAX_PIECE_ANGLE_OUT_OF_RANGE,
    MAX_PIECES_OUT_OF_RANGE,
    NO_PIECE_OF_THE_REGION_COULD,
    NO_SURFACE_COULD_BE_FITTED,
    NO_SURFACES_TO_SEW,
    FIT_FAILED_WITH_NOTE,
    OBJECTS_TO_SEW_AT_MOST,
    OUTLINE_TOLERANCE_OUT_OF_RANGE,
    SIDE_EDGE_NOT_SAMPLED,
    THE_MESH_HAS_TOO_MANY_TRIANGLES,
    REGION_NOT_SINGLE_PATCH_OVER_PLANE,
    THE_SIDES_DO_NOT_CLOSE_SIDE,
    TOLERANCE_OUT_OF_RANGE,
    TOO_FEW_POINTS_FOR_A_SURFACE,
    TRIANGLES_WITH_REGION,
    TRIANGLES_NEEDS_MESH,
];
