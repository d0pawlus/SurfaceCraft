//! Messages of the `sketch` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a line needs two different points`
pub const A_LINE_NEEDS_TWO_DIFFERENT_POINTS: Message =
    Message::new("a_line_needs_two_different_points", "a line needs two different points");
/// `a polygon needs 3 points`
pub const A_POLYGON_NEEDS_3_POINTS: Message = Message::new("a_polygon_needs_3_points", "a polygon needs 3 points");
/// `angle_tolerance_degrees must be in (0, 20]`
pub const ANGLE_TOLERANCE_DEGREES_OUT_OF_RANGE: Message =
    Message::new("angle_tolerance_degrees_out_of_range", "angle_tolerance_degrees must be in (0, 20]");
/// `constraint {} does not exist`
pub const CONSTRAINT_DOES_NOT_EXIST: Message =
    Message::new("constraint_does_not_exist", "constraint {} does not exist");
/// `coordinates must be finite`
pub const COORDINATES_MUST_BE_FINITE: Message =
    Message::new("coordinates_must_be_finite", "coordinates must be finite");
/// `dimension ('{}'): {}`
pub const DIMENSION_EXPRESSION_FAILED: Message = Message::new("dimension_expression_failed", "dimension (`{}`): {}");
/// `no lines or arcs could be fitted to the section`
pub const NO_LINES_OR_ARCS_FITTED: Message =
    Message::new("no_lines_or_arcs_fitted", "no lines or arcs could be fitted to the section");
/// `no lines or arcs could be fitted to the section: {}`
pub const NO_LINES_OR_ARCS_FITTED_TO_SECTION: Message =
    Message::new("no_lines_or_arcs_fitted_to_section", "no lines or arcs could be fitted to the section: {}");
/// `no sketch {}`
pub const NO_SKETCH: Message = Message::new("no_sketch", "no sketch {}");
/// `noise_sigma must be finite and not negative`
pub const NOISE_SIGMA_INVALID: Message =
    Message::new("noise_sigma_invalid", "noise_sigma must be finite and not negative");
/// `only a length, distance, radius or angle takes an expression`
pub const EXPRESSION_NOT_ALLOWED_HERE: Message =
    Message::new("expression_not_allowed_here", "only a length, distance, radius or angle takes an expression");
/// `plane needs 'normal', or 'x' and 'y', finite and non-degenerate`
pub const PLANE_DEFINITION_INVALID: Message =
    Message::new("plane_definition_invalid", "plane needs `normal`, or `x` and `y`, finite and non-degenerate");
/// `point {} does not exist`
pub const POINT_DOES_NOT_EXIST: Message = Message::new("point_does_not_exist", "point {} does not exist");
/// `radius must be positive`
pub const RADIUS_MUST_BE_POSITIVE: Message = Message::new("radius_must_be_positive", "radius must be positive");
/// `section plane must be finite with a non-zero normal`
pub const SECTION_PLANE_INVALID: Message =
    Message::new("section_plane_invalid", "section plane must be finite with a non-zero normal");
/// `the plane does not cut the mesh`
pub const PLANE_MISSES_MESH: Message = Message::new("plane_misses_mesh", "the plane does not cut the mesh");
/// `the sketch would be too large`
pub const THE_SKETCH_WOULD_BE_TOO_LARGE: Message =
    Message::new("the_sketch_would_be_too_large", "the sketch would be too large");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_LINE_NEEDS_TWO_DIFFERENT_POINTS,
    A_POLYGON_NEEDS_3_POINTS,
    ANGLE_TOLERANCE_DEGREES_OUT_OF_RANGE,
    CONSTRAINT_DOES_NOT_EXIST,
    COORDINATES_MUST_BE_FINITE,
    DIMENSION_EXPRESSION_FAILED,
    NO_LINES_OR_ARCS_FITTED,
    NO_LINES_OR_ARCS_FITTED_TO_SECTION,
    NO_SKETCH,
    NOISE_SIGMA_INVALID,
    EXPRESSION_NOT_ALLOWED_HERE,
    PLANE_DEFINITION_INVALID,
    POINT_DOES_NOT_EXIST,
    RADIUS_MUST_BE_POSITIVE,
    SECTION_PLANE_INVALID,
    PLANE_MISSES_MESH,
    THE_SKETCH_WOULD_BE_TOO_LARGE,
];
