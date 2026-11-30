//! Messages of the `hybrid` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `all primitives must come from regions of one mesh`
pub const ALL_PRIMITIVES_MUST_COME_FROM_REGIONS: Message =
    Message::new("all_primitives_must_come_from_regions", "all primitives must come from regions of one mesh");
/// `at most 256 inputs`
pub const AT_MOST_256_INPUTS: Message = Message::new("at_most_256_inputs", "at most 256 inputs");
/// `expected exactly one face of the body on the object, found {}`
pub const EXPECTED_EXACTLY_ONE_FACE_OF_THE: Message =
    Message::new("expected_exactly_one_face_of_the", "expected exactly one face of the body on the object, found {}");
/// `give 'primitives'`
pub const GIVE_PRIMITIVES: Message = Message::new("give_primitives", "give `primitives`");
/// `give 'primitives' and/or 'surfaces'`
pub const GIVE_PRIMITIVES_AND_OR_SURFACES: Message =
    Message::new("give_primitives_and_or_surfaces", "give `primitives` and/or `surfaces`");
/// `margin must be finite and non-negative`
pub const MARGIN_MUST_BE_FINITE_AND_NON: Message =
    Message::new("margin_must_be_finite_and_non", "margin must be finite and non-negative");
/// `no extended surface could be fitted`
pub const NO_EXTENDED_SURFACE_COULD_BE_FITTED: Message =
    Message::new("no_extended_surface_could_be_fitted", "no extended surface could be fitted");
/// `no region is a global cut of the stock (see body.plan_regions for the role of each)`
pub const NO_REGION_IS_A_GLOBAL_CUT: Message = Message::new(
    "no_region_is_a_global_cut",
    "no region is a global cut of the stock (see body.plan_regions for the role of each)",
);
/// `primitive {} has no source region (its points give the material side)`
pub const PRIMITIVE_HAS_NO_SOURCE_REGION_ITS: Message = Message::new(
    "primitive_has_no_source_region_its",
    "primitive {} has no source region (its points give the material side)",
);
/// `square_planes_deg must be between 0 and 5`
pub const SQUARE_PLANES_DEG_MUST_BE_BETWEEN: Message =
    Message::new("square_planes_deg_must_be_between", "square_planes_deg must be between 0 and 5");
/// `surface {} has no source region`
pub const SURFACE_HAS_NO_SOURCE_REGION: Message =
    Message::new("surface_has_no_source_region", "surface {} has no source region");
/// `surface {} has no source region (only fitted regions can be extended)`
pub const SURFACE_HAS_NO_SOURCE_REGION_ONLY: Message = Message::new(
    "surface_has_no_source_region_only",
    "surface {} has no source region (only fitted regions can be extended)",
);
/// `the height field could not be extended over the margin`
pub const HEIGHT_FIELD_NOT_EXTENDED_OVER_MARGIN: Message =
    Message::new("height_field_not_extended_over_margin", "the height field could not be extended over the margin");
/// `the region is not a single patch over its plane`
pub const THE_REGION_IS_NOT_A_SINGLE: Message =
    Message::new("the_region_is_not_a_single", "the region is not a single patch over its plane");
/// `the regions have no points`
pub const THE_REGIONS_HAVE_NO_POINTS: Message =
    Message::new("the_regions_have_no_points", "the regions have no points");

/// Every message of this area.
pub const ALL: &[Message] = &[
    ALL_PRIMITIVES_MUST_COME_FROM_REGIONS,
    AT_MOST_256_INPUTS,
    EXPECTED_EXACTLY_ONE_FACE_OF_THE,
    GIVE_PRIMITIVES,
    GIVE_PRIMITIVES_AND_OR_SURFACES,
    MARGIN_MUST_BE_FINITE_AND_NON,
    NO_EXTENDED_SURFACE_COULD_BE_FITTED,
    NO_REGION_IS_A_GLOBAL_CUT,
    PRIMITIVE_HAS_NO_SOURCE_REGION_ITS,
    SQUARE_PLANES_DEG_MUST_BE_BETWEEN,
    SURFACE_HAS_NO_SOURCE_REGION,
    SURFACE_HAS_NO_SOURCE_REGION_ONLY,
    HEIGHT_FIELD_NOT_EXTENDED_OVER_MARGIN,
    THE_REGION_IS_NOT_A_SINGLE,
    THE_REGIONS_HAVE_NO_POINTS,
];
