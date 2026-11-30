//! Messages of the `refit` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `face {} cannot be refitted: {}`
pub const FACE_CANNOT_BE_REFITTED: Message = Message::new("face_cannot_be_refitted", "face {} cannot be refitted: {}");
/// `face {} does not exist ({} faces)`
pub const FACE_DOES_NOT_EXIST_FACES: Message =
    Message::new("face_does_not_exist_faces", "face {} does not exist ({} faces)");
/// `face {} is listed twice`
pub const FACE_IS_LISTED_TWICE: Message = Message::new("face_is_listed_twice", "face {} is listed twice");
/// `max_angle must be below 180 degrees`
pub const MAX_ANGLE_MUST_BE_BELOW_180: Message =
    Message::new("max_angle_must_be_below_180", "max_angle must be below 180 degrees");
/// `no parameter '{}'; available: {}`
pub const NO_PARAMETER_AVAILABLE: Message = Message::new("no_parameter_available", "no parameter `{}`; available: {}");
/// `no scan point lies within 'max_distance' of the body: is the scan aligned to it?`
pub const NO_SCAN_POINT_LIES_WITHIN_MAX: Message = Message::new(
    "no_scan_point_lies_within_max",
    "no scan point lies within `max_distance` of the body: is the scan aligned to it?",
);
/// `only a body of one shell is refitted (not several solids or cavities)`
pub const ONLY_A_BODY_OF_ONE_SHELL: Message =
    Message::new("only_a_body_of_one_shell", "only a body of one shell is refitted (not several solids or cavities)");
/// `{} parameters: name at most 64 in 'params'`
pub const PARAMETERS_NAME_AT_MOST_64_IN: Message =
    Message::new("parameters_name_at_most_64_in", "{} parameters: name at most 64 in `params`");
/// `'params' is empty: leave it out to refit every dimension`
pub const PARAMS_IS_EMPTY_LEAVE_IT_OUT: Message =
    Message::new("params_is_empty_leave_it_out", "`params` is empty: leave it out to refit every dimension");
/// `the body could not be meshed to associate the scan to its faces`
pub const THE_BODY_COULD_NOT_BE_MESHED: Message =
    Message::new("the_body_could_not_be_meshed", "the body could not be meshed to associate the scan to its faces");
/// `the history does not replay into a body before the refit`
pub const THE_HISTORY_DOES_NOT_REPLAY_INTO: Message =
    Message::new("the_history_does_not_replay_into", "the history does not replay into a body before the refit");
/// `the history has no numeric parameters to refit`
pub const THE_HISTORY_HAS_NO_NUMERIC_PARAMETERS: Message =
    Message::new("the_history_has_no_numeric_parameters", "the history has no numeric parameters to refit");
/// `the kernel could not move any face: {}`
pub const THE_KERNEL_COULD_NOT_MOVE_ANY: Message =
    Message::new("the_kernel_could_not_move_any", "the kernel could not move any face: {}");
/// `the optimiser could not start`
pub const THE_OPTIMISER_COULD_NOT_START: Message =
    Message::new("the_optimiser_could_not_start", "the optimiser could not start");
/// `the rebuilt body has no volume`
pub const THE_REBUILT_BODY_HAS_NO_VOLUME: Message =
    Message::new("the_rebuilt_body_has_no_volume", "the rebuilt body has no volume");
/// `the refitted history does not replay`
pub const THE_REFITTED_HISTORY_DOES_NOT_REPLAY: Message =
    Message::new("the_refitted_history_does_not_replay", "the refitted history does not replay");
/// `the refitted history fails: {}`
pub const THE_REFITTED_HISTORY_FAILS: Message =
    Message::new("the_refitted_history_fails", "the refitted history fails: {}");
/// `the scan has no finite points`
pub const THE_SCAN_HAS_NO_FINITE_POINTS: Message =
    Message::new("the_scan_has_no_finite_points", "the scan has no finite points");
/// `the scan has no points`
pub const THE_SCAN_HAS_NO_POINTS: Message = Message::new("the_scan_has_no_points", "the scan has no points");
/// `this body has no feature history to refit; use body.refit_faces to move its faces`
pub const THIS_BODY_HAS_NO_FEATURE_HISTORY: Message = Message::new(
    "this_body_has_no_feature_history",
    "this body has no feature history to refit; use body.refit_faces to move its faces",
);
/// `this body is made by a feature history (a replay would undo the edit): use body.refit_features`
pub const THIS_BODY_IS_MADE_BY_A: Message = Message::new(
    "this_body_is_made_by_a",
    "this body is made by a feature history (a replay would undo the edit): use body.refit_features",
);

/// Every message of this area.
pub const ALL: &[Message] = &[
    FACE_CANNOT_BE_REFITTED,
    FACE_DOES_NOT_EXIST_FACES,
    FACE_IS_LISTED_TWICE,
    MAX_ANGLE_MUST_BE_BELOW_180,
    NO_PARAMETER_AVAILABLE,
    NO_SCAN_POINT_LIES_WITHIN_MAX,
    ONLY_A_BODY_OF_ONE_SHELL,
    PARAMETERS_NAME_AT_MOST_64_IN,
    PARAMS_IS_EMPTY_LEAVE_IT_OUT,
    THE_BODY_COULD_NOT_BE_MESHED,
    THE_HISTORY_DOES_NOT_REPLAY_INTO,
    THE_HISTORY_HAS_NO_NUMERIC_PARAMETERS,
    THE_KERNEL_COULD_NOT_MOVE_ANY,
    THE_OPTIMISER_COULD_NOT_START,
    THE_REBUILT_BODY_HAS_NO_VOLUME,
    THE_REFITTED_HISTORY_DOES_NOT_REPLAY,
    THE_REFITTED_HISTORY_FAILS,
    THE_SCAN_HAS_NO_FINITE_POINTS,
    THE_SCAN_HAS_NO_POINTS,
    THIS_BODY_HAS_NO_FEATURE_HISTORY,
    THIS_BODY_IS_MADE_BY_A,
];
