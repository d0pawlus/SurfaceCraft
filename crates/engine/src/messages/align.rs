//! Messages of the `align` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `'accept_weak' names mesh {}, the fixed scan, which never moves`
pub const ACCEPT_WEAK_NAMES_MESH_THE_FIXED: Message =
    Message::new("accept_weak_names_mesh_the_fixed", "`accept_weak` names mesh {}, the fixed scan, which never moves");
/// `'accept_weak' names mesh {} twice`
pub const ACCEPT_WEAK_NAMES_MESH_TWICE: Message =
    Message::new("accept_weak_names_mesh_twice", "`accept_weak` names mesh {} twice");
/// `'accept_weak' names mesh {}, which is not in 'objects'`
pub const ACCEPT_WEAK_MESH_NOT_IN_OBJECTS: Message =
    Message::new("accept_weak_mesh_not_in_objects", "`accept_weak` names mesh {}, which is not in `objects`");
/// `'choose' is {} but there are {} alternatives`
pub const CHOOSE_IS_BUT_THERE_ARE_ALTERNATIVES: Message =
    Message::new("choose_is_but_there_are_alternatives", "`choose` is {} but there are {} alternatives");
/// `'choose' names the pose to apply: give 'apply' too`
pub const CHOOSE_NAMES_THE_POSE_TO_APPLY: Message =
    Message::new("choose_names_the_pose_to_apply", "`choose` names the pose to apply: give `apply` too");
/// `'choose' picks among alternatives, and this verdict is unique (use 0)`
pub const CHOOSE_ON_UNIQUE_VERDICT: Message =
    Message::new("choose_on_unique_verdict", "`choose` picks among alternatives, and this verdict is unique (use 0)");
/// `{} 'from' points but {} 'to' points`
pub const FROM_POINTS_BUT_TO_POINTS: Message =
    Message::new("from_points_but_to_points", "{} `from` points but {} `to` points");
/// `give either 'region' or 'triangles', not both`
pub const GIVE_REGION_OR_TRIANGLES: Message =
    Message::new("give_region_or_triangles", "give either `region` or `triangles`, not both");
/// `{} is not geometry to align to; use a mesh, body or primitive`
pub const NOT_ALIGNMENT_TARGET: Message =
    Message::new("not_alignment_target", "{} is not geometry to align to; use a mesh, body or primitive");
/// `max_iterations must be at most 10000`
pub const MAX_ITERATIONS_MUST_BE_AT_MOST: Message =
    Message::new("max_iterations_must_be_at_most", "max_iterations must be at most 10000");
/// `mesh {} is listed twice`
pub const MESH_IS_LISTED_TWICE: Message = Message::new("mesh_is_listed_twice", "mesh {} is listed twice");
/// `region {} is not a region of the object being moved`
pub const REGION_NOT_OF_MOVED_OBJECT: Message =
    Message::new("region_not_of_moved_object", "region {} is not a region of the object being moved");
/// `{} scans given; at most {} are taken at once`
pub const SCANS_GIVEN_AT_MOST_ARE_TAKEN: Message =
    Message::new("scans_given_at_most_are_taken", "{} scans given; at most {} are taken at once");
/// `the fixed mesh {} is not in 'objects'`
pub const FIXED_MESH_NOT_IN_OBJECTS: Message =
    Message::new("fixed_mesh_not_in_objects", "the fixed mesh {} is not in `objects`");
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
pub const MARKED_PART_TOO_FEW_POINTS: Message = Message::new(
    "marked_part_too_few_points",
    "the marked part has {} points, at least 6 are needed for a local fit; use align.n_point with point pairs instead",
);
/// `the relaxation gave a pose that is not finite; nothing was moved`
pub const RELAXATION_POSE_NOT_FINITE: Message =
    Message::new("relaxation_pose_not_finite", "the relaxation gave a pose that is not finite; nothing was moved");
/// `the triangles do not define a plane`
pub const TRIANGLES_NOT_A_PLANE: Message = Message::new("triangles_not_a_plane", "the triangles do not define a plane");
/// `there is nothing to measure the fit on`
pub const NOTHING_TO_MEASURE: Message = Message::new("nothing_to_measure", "there is nothing to measure the fit on");
/// `triangle {} is out of range (the object has {})`
pub const TRIANGLE_OUT_OF_RANGE_FOR_OBJECT: Message =
    Message::new("triangle_out_of_range_for_object", "triangle {} is out of range (the object has {})");

/// Every message of this area.
pub const ALL: &[Message] = &[
    ACCEPT_WEAK_NAMES_MESH_THE_FIXED,
    ACCEPT_WEAK_NAMES_MESH_TWICE,
    ACCEPT_WEAK_MESH_NOT_IN_OBJECTS,
    CHOOSE_IS_BUT_THERE_ARE_ALTERNATIVES,
    CHOOSE_NAMES_THE_POSE_TO_APPLY,
    CHOOSE_ON_UNIQUE_VERDICT,
    FROM_POINTS_BUT_TO_POINTS,
    GIVE_REGION_OR_TRIANGLES,
    NOT_ALIGNMENT_TARGET,
    MAX_ITERATIONS_MUST_BE_AT_MOST,
    MESH_IS_LISTED_TWICE,
    REGION_NOT_OF_MOVED_OBJECT,
    SCANS_GIVEN_AT_MOST_ARE_TAKEN,
    FIXED_MESH_NOT_IN_OBJECTS,
    THE_LOCAL_FIT_DID_NOT_CONVERGE,
    THE_LOCAL_FIT_FAILED_USE_ALIGN,
    THE_MARKED_PART_HAS_NO_TRIANGLES,
    MARKED_PART_TOO_FEW_POINTS,
    RELAXATION_POSE_NOT_FINITE,
    TRIANGLES_NOT_A_PLANE,
    NOTHING_TO_MEASURE,
    TRIANGLE_OUT_OF_RANGE_FOR_OBJECT,
];
