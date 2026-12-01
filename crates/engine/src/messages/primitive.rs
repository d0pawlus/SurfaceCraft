//! Messages of the `primitive` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `angle_tol_deg must be within 0..=20`
pub const ANGLE_TOL_DEG_OUT_OF_RANGE: Message =
    Message::new("angle_tol_deg_out_of_range", "angle_tol_deg must be within 0..=20");
/// `auto-constrain needs at least two primitives`
pub const AUTO_CONSTRAIN_NEEDS_AT_LEAST_TWO: Message =
    Message::new("auto_constrain_needs_at_least_two", "auto-constrain needs at least two primitives");
/// `failed to fit a {} to these points`
pub const PRIMITIVE_FIT_FAILED: Message = Message::new("primitive_fit_failed", "failed to fit a {} to these points");
/// `length_tol must be ≥ 0`
pub const LENGTH_TOL_NEGATIVE: Message = Message::new("length_tol_negative", "length_tol must be ≥ 0");
/// `no primitive could be fitted`
pub const NO_PRIMITIVE_COULD_BE_FITTED: Message =
    Message::new("no_primitive_could_be_fitted", "no primitive could be fitted");
/// `noise_sigma must be ≥ 0`
pub const NOISE_SIGMA_NEGATIVE: Message = Message::new("noise_sigma_negative", "noise_sigma must be ≥ 0");
/// `symmetry plane {} has no normal`
pub const SYMMETRY_PLANE_HAS_NO_NORMAL: Message =
    Message::new("symmetry_plane_has_no_normal", "symmetry plane {} has no normal");
/// `symmetry plane {} is not a plane`
pub const SYMMETRY_PLANE_IS_NOT_A_PLANE: Message =
    Message::new("symmetry_plane_is_not_a_plane", "symmetry plane {} is not a plane");
/// `too few points to fit`
pub const TOO_FEW_POINTS_TO_FIT: Message = Message::new("too_few_points_to_fit", "too few points to fit");

/// Every message of this area.
pub const ALL: &[Message] = &[
    ANGLE_TOL_DEG_OUT_OF_RANGE,
    AUTO_CONSTRAIN_NEEDS_AT_LEAST_TWO,
    PRIMITIVE_FIT_FAILED,
    LENGTH_TOL_NEGATIVE,
    NO_PRIMITIVE_COULD_BE_FITTED,
    NOISE_SIGMA_NEGATIVE,
    SYMMETRY_PLANE_HAS_NO_NORMAL,
    SYMMETRY_PLANE_IS_NOT_A_PLANE,
    TOO_FEW_POINTS_TO_FIT,
];
