//! Messages of the `align` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `'accept_weak' names mesh {}, the fixed scan, which never moves`
pub const ACCEPT_WEAK_NAMES_MESH_THE_FIXED: Message =
    Message::new("accept_weak_names_mesh_the_fixed", "`accept_weak` names mesh {}, the fixed scan, which never moves");
/// `'accept_weak' names mesh {} twice`
pub const ACCEPT_WEAK_NAMES_MESH_TWICE: Message =
    Message::new("accept_weak_names_mesh_twice", "`accept_weak` names mesh {} twice");
/// `'accept_weak' names mesh {}, which is not in 'objects'`
pub const ACCEPT_WEAK_NAMES_MESH_WHICH_IS: Message =
    Message::new("accept_weak_names_mesh_which_is", "`accept_weak` names mesh {}, which is not in `objects`");
/// `'choose' is {} but there are {} alternatives`
pub const CHOOSE_IS_BUT_THERE_ARE_ALTERNATIVES: Message =
    Message::new("choose_is_but_there_are_alternatives", "`choose` is {} but there are {} alternatives");
/// `'choose' names the pose to apply: give 'apply' too`
pub const CHOOSE_NAMES_THE_POSE_TO_APPLY: Message =
    Message::new("choose_names_the_pose_to_apply", "`choose` names the pose to apply: give `apply` too");
/// `'choose' picks among alternatives, and this verdict is unique (use 0)`
pub const CHOOSE_PICKS_AMONG_ALTERNATIVES_AND_THIS: Message = Message::new(
    "choose_picks_among_alternatives_and_this",
    "`choose` picks among alternatives, and this verdict is unique (use 0)",
);
/// `{} 'from' points but {} 'to' points`
pub const FROM_POINTS_BUT_TO_POINTS: Message =
    Message::new("from_points_but_to_points", "{} `from` points but {} `to` points");
/// `give either 'region' or 'triangles', not both`
pub const GIVE_EITHER_REGION_OR_TRIANGLES_NOT: Message =
    Message::new("give_either_region_or_triangles_not", "give either `region` or `triangles`, not both");
/// `{} is not geometry to align to; use a mesh, body or primitive`
pub const IS_NOT_GEOMETRY_TO_ALIGN_TO: Message =
    Message::new("is_not_geometry_to_align_to", "{} is not geometry to align to; use a mesh, body or primitive");
/// `max_iterations must be at most 10000`
pub const MAX_ITERATIONS_MUST_BE_AT_MOST: Message =
    Message::new("max_iterations_must_be_at_most", "max_iterations must be at most 10000");
/// `mesh {} is listed twice`
pub const MESH_IS_LISTED_TWICE: Message = Message::new("mesh_is_listed_twice", "mesh {} is listed twice");
/// `region {} is not a region of the object being moved`
pub const REGION_IS_NOT_A_REGION_OF: Message =
    Message::new("region_is_not_a_region_of", "region {} is not a region of the object being moved");
/// `{} scans given; at most {} are taken at once`
pub const SCANS_GIVEN_AT_MOST_ARE_TAKEN: Message =
    Message::new("scans_given_at_most_are_taken", "{} scans given; at most {} are taken at once");
/// `the fixed mesh {} is not in 'objects'`
pub const THE_FIXED_MESH_IS_NOT_IN: Message =
    Message::new("the_fixed_mesh_is_not_in", "the fixed mesh {} is not in `objects`");
/// `the local fit did not converge in {} iterations (last change {} mm); use align.n_point with point pairs instead`
pub const THE_LOCAL_FIT_DID_NOT_CONVERGE: Message = Message::new(
    "the_local_fit_did_not_converge",
    "the local fit did not converge in {} iterations (last change {} mm); use align.n_point with point pairs instead",
);
/// `the local fit failed ({}); use align.n_point with point pairs instead`
pub const THE_LOCAL_FIT_FAILED_USE_ALIGN: Message = Message::new(
    "the_local_fit_failed_use_align",
    "the local fit failed ({}); use align.n_point with point pairs instead",
);
/// `the marked part has no triangles; use align.n_point with point pairs instead`
pub const THE_MARKED_PART_HAS_NO_TRIANGLES: Message = Message::new(
    "the_marked_part_has_no_triangles",
    "the marked part has no triangles; use align.n_point with point pairs instead",
);
/// `the marked part has {} points, at least 6 are needed for a local fit; use align.n_point with point pairs instead`
pub const THE_MARKED_PART_HAS_POINTS_AT: Message = Message::new(
    "the_marked_part_has_points_at",
    "the marked part has {} points, at least 6 are needed for a local fit; use align.n_point with point pairs instead",
);
/// `the relaxation gave a pose that is not finite; nothing was moved`
pub const THE_RELAXATION_GAVE_A_POSE_THAT: Message =
    Message::new("the_relaxation_gave_a_pose_that", "the relaxation gave a pose that is not finite; nothing was moved");
/// `the triangles do not define a plane`
pub const THE_TRIANGLES_DO_NOT_DEFINE_A: Message =
    Message::new("the_triangles_do_not_define_a", "the triangles do not define a plane");
/// `there is nothing to measure the fit on`
pub const THERE_IS_NOTHING_TO_MEASURE_THE: Message =
    Message::new("there_is_nothing_to_measure_the", "there is nothing to measure the fit on");
/// `triangle {} is out of range (the object has {})`
pub const TRIANGLE_IS_OUT_OF_RANGE_THE: Message =
    Message::new("triangle_is_out_of_range_the", "triangle {} is out of range (the object has {})");

/// Every message of this area.
pub const ALL: &[Message] = &[
    ACCEPT_WEAK_NAMES_MESH_THE_FIXED,
    ACCEPT_WEAK_NAMES_MESH_TWICE,
    ACCEPT_WEAK_NAMES_MESH_WHICH_IS,
    CHOOSE_IS_BUT_THERE_ARE_ALTERNATIVES,
    CHOOSE_NAMES_THE_POSE_TO_APPLY,
    CHOOSE_PICKS_AMONG_ALTERNATIVES_AND_THIS,
    FROM_POINTS_BUT_TO_POINTS,
    GIVE_EITHER_REGION_OR_TRIANGLES_NOT,
    IS_NOT_GEOMETRY_TO_ALIGN_TO,
    MAX_ITERATIONS_MUST_BE_AT_MOST,
    MESH_IS_LISTED_TWICE,
    REGION_IS_NOT_A_REGION_OF,
    SCANS_GIVEN_AT_MOST_ARE_TAKEN,
    THE_FIXED_MESH_IS_NOT_IN,
    THE_LOCAL_FIT_DID_NOT_CONVERGE,
    THE_LOCAL_FIT_FAILED_USE_ALIGN,
    THE_MARKED_PART_HAS_NO_TRIANGLES,
    THE_MARKED_PART_HAS_POINTS_AT,
    THE_RELAXATION_GAVE_A_POSE_THAT,
    THE_TRIANGLES_DO_NOT_DEFINE_A,
    THERE_IS_NOTHING_TO_MEASURE_THE,
    TRIANGLE_IS_OUT_OF_RANGE_THE,
];
