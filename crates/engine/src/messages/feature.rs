//! Messages of the `feature` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a base feature has no parameters`
pub const A_BASE_FEATURE_HAS_NO_PARAMETERS: Message =
    Message::new("a_base_feature_has_no_parameters", "a base feature has no parameters");
/// `a body cannot be combined with itself`
pub const A_BODY_CANNOT_BE_COMBINED_WITH: Message =
    Message::new("a_body_cannot_be_combined_with", "a body cannot be combined with itself");
/// `a loft needs at least two section sketches`
pub const A_LOFT_NEEDS_AT_LEAST_TWO: Message =
    Message::new("a_loft_needs_at_least_two", "a loft needs at least two section sketches");
/// `add/cut needs 'target'`
pub const ADD_CUT_NEEDS_TARGET: Message = Message::new("add_cut_needs_target", "add/cut needs `target`");
/// `edge {} does not exist`
pub const EDGE_DOES_NOT_EXIST: Message = Message::new("edge_does_not_exist", "edge {} does not exist");
/// `edge without vertices`
pub const EDGE_WITHOUT_VERTICES: Message = Message::new("edge_without_vertices", "edge without vertices");
/// `{} failed: {}`
pub const OPERATION_FAILED: Message = Message::new("operation_failed", "{} failed: {}");
/// `'{}' is not a parameter of this feature`
pub const IS_NOT_A_PARAMETER_OF_THIS: Message =
    Message::new("is_not_a_parameter_of_this", "`{}` is not a parameter of this feature");
/// `no cone`
pub const NO_CONE_GIVEN: Message = Message::new("no_cone_given", "no cone");
/// `no cylinder`
pub const NO_CYLINDER_GIVEN: Message = Message::new("no_cylinder_given", "no cylinder");
/// `no feature {}`
pub const NO_FEATURE: Message = Message::new("no_feature", "no feature {}");
/// `no plane`
pub const NO_PLANE_GIVEN: Message = Message::new("no_plane_given", "no plane");
/// `no plane or cone fits these scan points`
pub const NO_PLANE_OR_CONE_FITS_THESE: Message =
    Message::new("no_plane_or_cone_fits_these", "no plane or cone fits these scan points");
/// `no rounded scan near this edge`
pub const NO_ROUNDED_SCAN_NEAR_THIS_EDGE: Message =
    Message::new("no_rounded_scan_near_this_edge", "no rounded scan near this edge");
/// `no such feature in the history`
pub const NO_SUCH_FEATURE_IN_THE_HISTORY: Message =
    Message::new("no_such_feature_in_the_history", "no such feature in the history");
/// `no surface of revolution fits these scan points`
pub const NO_SURFACE_OF_REVOLUTION_FITS_THESE: Message =
    Message::new("no_surface_of_revolution_fits_these", "no surface of revolution fits these scan points");
/// `'pull' must be a finite non-zero direction`
pub const PULL_MUST_BE_A_FINITE_NON: Message =
    Message::new("pull_must_be_a_finite_non", "`pull` must be a finite non-zero direction");
/// `search must be positive`
pub const SEARCH_MUST_BE_POSITIVE: Message = Message::new("search_must_be_positive", "search must be positive");
/// `'set' is an object of fields`
pub const SET_IS_AN_OBJECT_OF_FIELDS: Message =
    Message::new("set_is_an_object_of_fields", "`set` is an object of fields");
/// `the conical face is not turned about the pull direction`
pub const THE_CONICAL_FACE_IS_NOT_TURNED: Message =
    Message::new("the_conical_face_is_not_turned", "the conical face is not turned about the pull direction");
/// `the edited feature fails: {}`
pub const THE_EDITED_FEATURE_FAILS: Message = Message::new("the_edited_feature_fails", "the edited feature fails: {}");
/// `the marker is past the end`
pub const THE_MARKER_IS_PAST_THE_END: Message =
    Message::new("the_marker_is_past_the_end", "the marker is past the end");
/// `the operation is not an object`
pub const THE_OPERATION_IS_NOT_AN_OBJECT: Message =
    Message::new("the_operation_is_not_an_object", "the operation is not an object");
/// `the scan is planar: it has no axis`
pub const THE_SCAN_IS_PLANAR_IT_HAS: Message =
    Message::new("the_scan_is_planar_it_has", "the scan is planar: it has no axis");
/// `there is no feature at position {}`
pub const THERE_IS_NO_FEATURE_AT_POSITION: Message =
    Message::new("there_is_no_feature_at_position", "there is no feature at position {}");
/// `too few scan points to measure`
pub const TOO_FEW_SCAN_POINTS_TO_MEASURE: Message =
    Message::new("too_few_scan_points_to_measure", "too few scan points to measure");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_BASE_FEATURE_HAS_NO_PARAMETERS,
    A_BODY_CANNOT_BE_COMBINED_WITH,
    A_LOFT_NEEDS_AT_LEAST_TWO,
    ADD_CUT_NEEDS_TARGET,
    EDGE_DOES_NOT_EXIST,
    EDGE_WITHOUT_VERTICES,
    OPERATION_FAILED,
    IS_NOT_A_PARAMETER_OF_THIS,
    NO_CONE_GIVEN,
    NO_CYLINDER_GIVEN,
    NO_FEATURE,
    NO_PLANE_GIVEN,
    NO_PLANE_OR_CONE_FITS_THESE,
    NO_ROUNDED_SCAN_NEAR_THIS_EDGE,
    NO_SUCH_FEATURE_IN_THE_HISTORY,
    NO_SURFACE_OF_REVOLUTION_FITS_THESE,
    PULL_MUST_BE_A_FINITE_NON,
    SEARCH_MUST_BE_POSITIVE,
    SET_IS_AN_OBJECT_OF_FIELDS,
    THE_CONICAL_FACE_IS_NOT_TURNED,
    THE_EDITED_FEATURE_FAILS,
    THE_MARKER_IS_PAST_THE_END,
    THE_OPERATION_IS_NOT_AN_OBJECT,
    THE_SCAN_IS_PLANAR_IT_HAS,
    THERE_IS_NO_FEATURE_AT_POSITION,
    TOO_FEW_SCAN_POINTS_TO_MEASURE,
];
