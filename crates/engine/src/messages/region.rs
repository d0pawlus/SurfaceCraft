//! Messages of the `region` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `a box needs finite corners, with min at most max on every axis`
pub const A_BOX_NEEDS_FINITE_CORNERS_WITH: Message =
    Message::new("a_box_needs_finite_corners_with", "a box needs finite corners, with min at most max on every axis");
/// `a sphere needs a finite centre and a positive radius`
pub const A_SPHERE_NEEDS_A_FINITE_CENTRE: Message =
    Message::new("a_sphere_needs_a_finite_centre", "a sphere needs a finite centre and a positive radius");
/// `give at least one region`
pub const GIVE_AT_LEAST_ONE_REGION: Message = Message::new("give_at_least_one_region", "give at least one region");
/// `give at least two regions`
pub const GIVE_AT_LEAST_TWO_REGIONS: Message = Message::new("give_at_least_two_regions", "give at least two regions");
/// `give exactly one of triangles, sphere or box`
pub const GIVE_EXACTLY_ONE_OF_TRIANGLES_SPHERE: Message =
    Message::new("give_exactly_one_of_triangles_sphere", "give exactly one of triangles, sphere or box");
/// `max_angle_deg must be in (0, 180)`
pub const MAX_ANGLE_DEG_MUST_BE_IN: Message =
    Message::new("max_angle_deg_must_be_in", "max_angle_deg must be in (0, 180)");
/// `no surface of at least {} triangles was found in the {} triangles of the regions; they are kept as they were`
pub const NO_SURFACE_OF_AT_LEAST_TRIANGLES: Message = Message::new(
    "no_surface_of_at_least_triangles",
    "no surface of at least {} triangles was found in the {} triangles of the regions; they are kept as they were",
);
/// `no triangles given`
pub const NO_TRIANGLES_GIVEN: Message = Message::new("no_triangles_given", "no triangles given");
/// `noise must be a positive number of millimetres`
pub const NOISE_MUST_BE_A_POSITIVE_NUMBER: Message =
    Message::new("noise_must_be_a_positive_number", "noise must be a positive number of millimetres");
/// `regions of different meshes cannot be merged`
pub const REGIONS_OF_DIFFERENT_MESHES_CANNOT_BE: Message =
    Message::new("regions_of_different_meshes_cannot_be", "regions of different meshes cannot be merged");
/// `regions of different meshes cannot be resegmented together`
pub const REGIONS_OF_DIFFERENT_MESHES_CANNOT_BE_RESEGMENTED: Message = Message::new(
    "regions_of_different_meshes_cannot_be_resegmented",
    "regions of different meshes cannot be resegmented together",
);
/// `rings must be at least 1`
pub const RINGS_MUST_BE_AT_LEAST_1: Message = Message::new("rings_must_be_at_least_1", "rings must be at least 1");
/// `the regions hold no triangles`
pub const THE_REGIONS_HOLD_NO_TRIANGLES: Message =
    Message::new("the_regions_hold_no_triangles", "the regions hold no triangles");
/// `the selection holds no triangles`
pub const THE_SELECTION_HOLDS_NO_TRIANGLES: Message =
    Message::new("the_selection_holds_no_triangles", "the selection holds no triangles");
/// `the triangles must be a non-empty, proper part of the region`
pub const THE_TRIANGLES_MUST_BE_A_NON: Message =
    Message::new("the_triangles_must_be_a_non", "the triangles must be a non-empty, proper part of the region");
/// `tolerance must be positive and the angle finite`
pub const TOLERANCE_MUST_BE_POSITIVE_AND_THE: Message =
    Message::new("tolerance_must_be_positive_and_the", "tolerance must be positive and the angle finite");
/// `triangle {} is out of range (mesh has {})`
pub const TRIANGLE_IS_OUT_OF_RANGE_MESH: Message =
    Message::new("triangle_is_out_of_range_mesh", "triangle {} is out of range (mesh has {})");

/// Every message of this area.
pub const ALL: &[Message] = &[
    A_BOX_NEEDS_FINITE_CORNERS_WITH,
    A_SPHERE_NEEDS_A_FINITE_CENTRE,
    GIVE_AT_LEAST_ONE_REGION,
    GIVE_AT_LEAST_TWO_REGIONS,
    GIVE_EXACTLY_ONE_OF_TRIANGLES_SPHERE,
    MAX_ANGLE_DEG_MUST_BE_IN,
    NO_SURFACE_OF_AT_LEAST_TRIANGLES,
    NO_TRIANGLES_GIVEN,
    NOISE_MUST_BE_A_POSITIVE_NUMBER,
    REGIONS_OF_DIFFERENT_MESHES_CANNOT_BE,
    REGIONS_OF_DIFFERENT_MESHES_CANNOT_BE_RESEGMENTED,
    RINGS_MUST_BE_AT_LEAST_1,
    THE_REGIONS_HOLD_NO_TRIANGLES,
    THE_SELECTION_HOLDS_NO_TRIANGLES,
    THE_TRIANGLES_MUST_BE_A_NON,
    TOLERANCE_MUST_BE_POSITIVE_AND_THE,
    TRIANGLE_IS_OUT_OF_RANGE_MESH,
];
