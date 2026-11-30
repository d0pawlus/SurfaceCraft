//! Messages of the `surface` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `at most {} spheres and {} boxes`
pub const AT_MOST_SPHERES_AND_BOXES: Message =
    Message::new("at_most_spheres_and_boxes", "at most {} spheres and {} boxes");
/// `degree must be 1..=5`
pub const DEGREE_MUST_BE_1_5: Message = Message::new("degree_must_be_1_5", "degree must be 1..=5");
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
pub const IS_A_SOLID_ONLY_SHEETS_ARE: Message =
    Message::new("is_a_solid_only_sheets_are", "{} is a solid; only sheets are sewn");
/// `{} is not a surface or sheet body`
pub const IS_NOT_A_SURFACE_OR_SHEET: Message =
    Message::new("is_not_a_surface_or_sheet", "{} is not a surface or sheet body");
/// `max_piece_angle must be between 10 and 80 degrees`
pub const MAX_PIECE_ANGLE_MUST_BE_BETWEEN: Message =
    Message::new("max_piece_angle_must_be_between", "max_piece_angle must be between 10 and 80 degrees");
/// `max_pieces must be 1..={}`
pub const MAX_PIECES_MUST_BE_1: Message = Message::new("max_pieces_must_be_1", "max_pieces must be 1..={}");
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
pub const OUTLINE_TOLERANCE_MUST_BE_BETWEEN_0: Message =
    Message::new("outline_tolerance_must_be_between_0", "outline_tolerance must be between 0.001 and 10 mm");
/// `side {}: edge {} of {} could not be sampled`
pub const SIDE_EDGE_OF_COULD_NOT_BE: Message =
    Message::new("side_edge_of_could_not_be", "side {}: edge {} of {} could not be sampled");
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
pub const TOLERANCE_MUST_BE_ABOVE_0_AND: Message =
    Message::new("tolerance_must_be_above_0_and", "tolerance must be above 0 and at most {} mm");
/// `too few points for a surface (need {}), after the exclusions`
pub const TOO_FEW_POINTS_FOR_A_SURFACE: Message =
    Message::new("too_few_points_for_a_surface", "too few points for a surface (need {}), after the exclusions");
/// `'triangles' goes with 'mesh', not with 'region'`
pub const TRIANGLES_GOES_WITH_MESH_NOT_WITH: Message =
    Message::new("triangles_goes_with_mesh_not_with", "`triangles` goes with `mesh`, not with `region`");
/// `'triangles' needs 'mesh'`
pub const TRIANGLES_NEEDS_MESH: Message = Message::new("triangles_needs_mesh", "`triangles` needs `mesh`");

/// Every message of this area.
pub const ALL: &[Message] = &[
    AT_MOST_SPHERES_AND_BOXES,
    DEGREE_MUST_BE_1_5,
    EDGE_OF_COULD_NOT_BE_SAMPLED,
    EXCLUDE_BOXES_CORNERS_MUST_BE_FINITE,
    EXCLUDE_SPHERES_CENTRE_MUST_BE_FINITE,
    EXCLUDE_TRIANGLES_AT_MOST_INDICES,
    EXCLUDE_TRIANGLES_TRIANGLE_OUT_OF_RANGE,
    GIVE_REGION_OR_MESH_AND_OPTIONALLY,
    GIVE_REGION_OR_MESH_NOT_BOTH,
    IS_A_SOLID_ONLY_SHEETS_ARE,
    IS_NOT_A_SURFACE_OR_SHEET,
    MAX_PIECE_ANGLE_MUST_BE_BETWEEN,
    MAX_PIECES_MUST_BE_1,
    NO_PIECE_OF_THE_REGION_COULD,
    NO_SURFACE_COULD_BE_FITTED,
    NO_SURFACES_TO_SEW,
    FIT_FAILED_WITH_NOTE,
    OBJECTS_TO_SEW_AT_MOST,
    OUTLINE_TOLERANCE_MUST_BE_BETWEEN_0,
    SIDE_EDGE_OF_COULD_NOT_BE,
    THE_MESH_HAS_TOO_MANY_TRIANGLES,
    REGION_NOT_SINGLE_PATCH_OVER_PLANE,
    THE_SIDES_DO_NOT_CLOSE_SIDE,
    TOLERANCE_MUST_BE_ABOVE_0_AND,
    TOO_FEW_POINTS_FOR_A_SURFACE,
    TRIANGLES_GOES_WITH_MESH_NOT_WITH,
    TRIANGLES_NEEDS_MESH,
];
