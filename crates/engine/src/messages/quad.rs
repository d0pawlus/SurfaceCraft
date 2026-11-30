//! Messages of the `quad` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `an unstructured layout cannot be merged; run quad.retopo with fewer quads`
pub const AN_UNSTRUCTURED_LAYOUT_CANNOT_BE_MERGED: Message = Message::new(
    "an_unstructured_layout_cannot_be_merged",
    "an unstructured layout cannot be merged; run quad.retopo with fewer quads",
);
/// `crease lines must be interior: u in 1..{}, v in 1..{}`
pub const CREASE_LINES_MUST_BE_INTERIOR_U: Message =
    Message::new("crease_lines_must_be_interior_u", "crease lines must be interior: u in 1..{}, v in 1..{}");
/// `creases are lines of a structured layout; use surface.from_curves for sharp edges`
pub const CREASES_ARE_LINES_OF_A_STRUCTURED: Message = Message::new(
    "creases_are_lines_of_a_structured",
    "creases are lines of a structured layout; use surface.from_curves for sharp edges",
);
/// `merging 2 × 2 quads needs an even number of quads ≥ 2 each way`
pub const MERGING_2_2_QUADS_NEEDS_AN: Message =
    Message::new("merging_2_2_quads_needs_an", "merging 2 × 2 quads needs an even number of quads ≥ 2 each way");
/// `{} must be 1..=500`
pub const MUST_BE_1_500: Message = Message::new("must_be_1_500", "{} must be 1..=500");
/// `no quad layout {}`
pub const NO_QUAD_LAYOUT: Message = Message::new("no_quad_layout", "no quad layout {}");
/// `{} patches stay flipped against the scan after repair; retopologise again (fewer quads) or clean the region`
pub const PATCHES_STAY_FLIPPED_AGAINST_THE_SCAN: Message = Message::new(
    "patches_stay_flipped_against_the_scan",
    "{} patches stay flipped against the scan after repair; retopologise again (fewer quads) or clean the region",
);
/// `target_quads must be 1..={}`
pub const TARGET_QUADS_MUST_BE_1: Message = Message::new("target_quads_must_be_1", "target_quads must be 1..={}");
/// `target_quads must be 8..=20000`
pub const TARGET_QUADS_MUST_BE_8_20000: Message =
    Message::new("target_quads_must_be_8_20000", "target_quads must be 8..=20000");
/// `the height field could not be evaluated`
pub const THE_HEIGHT_FIELD_COULD_NOT_BE: Message =
    Message::new("the_height_field_could_not_be", "the height field could not be evaluated");
/// `the layout has more than max_patches = {} quads`
pub const THE_LAYOUT_HAS_MORE_THAN_MAX: Message =
    Message::new("the_layout_has_more_than_max", "the layout has more than max_patches = {} quads");
/// `the layout has non-finite coordinates`
pub const THE_LAYOUT_HAS_NON_FINITE_COORDINATES: Message =
    Message::new("the_layout_has_non_finite_coordinates", "the layout has non-finite coordinates");
/// `the layout has quads with missing edges`
pub const THE_LAYOUT_HAS_QUADS_WITH_MISSING: Message =
    Message::new("the_layout_has_quads_with_missing", "the layout has quads with missing edges");
/// `the layout is inconsistent (normals or face ids)`
pub const THE_LAYOUT_IS_INCONSISTENT_NORMALS_OR: Message =
    Message::new("the_layout_is_inconsistent_normals_or", "the layout is inconsistent (normals or face ids)");
/// `the layout would exceed {} quads`
pub const THE_LAYOUT_WOULD_EXCEED_QUADS: Message =
    Message::new("the_layout_would_exceed_quads", "the layout would exceed {} quads");
/// `the layout would exceed {} quads per direction`
pub const THE_LAYOUT_WOULD_EXCEED_QUADS_PER: Message =
    Message::new("the_layout_would_exceed_quads_per", "the layout would exceed {} quads per direction");
/// `the region has too few points`
pub const THE_REGION_HAS_TOO_FEW_POINTS: Message =
    Message::new("the_region_has_too_few_points", "the region has too few points");
/// `the region is not one patch over a plane (it folds or is degenerate); split it`
pub const THE_REGION_IS_NOT_ONE_PATCH: Message = Message::new(
    "the_region_is_not_one_patch",
    "the region is not one patch over a plane (it folds or is degenerate); split it",
);
/// `the region no longer covers the layout`
pub const THE_REGION_NO_LONGER_COVERS_THE: Message =
    Message::new("the_region_no_longer_covers_the", "the region no longer covers the layout");
/// `too few triangles to retopologise (need 20)`
pub const TOO_FEW_TRIANGLES_TO_RETOPOLOGISE_NEED: Message =
    Message::new("too_few_triangles_to_retopologise_need", "too few triangles to retopologise (need 20)");

/// Every message of this area.
pub const ALL: &[Message] = &[
    AN_UNSTRUCTURED_LAYOUT_CANNOT_BE_MERGED,
    CREASE_LINES_MUST_BE_INTERIOR_U,
    CREASES_ARE_LINES_OF_A_STRUCTURED,
    MERGING_2_2_QUADS_NEEDS_AN,
    MUST_BE_1_500,
    NO_QUAD_LAYOUT,
    PATCHES_STAY_FLIPPED_AGAINST_THE_SCAN,
    TARGET_QUADS_MUST_BE_1,
    TARGET_QUADS_MUST_BE_8_20000,
    THE_HEIGHT_FIELD_COULD_NOT_BE,
    THE_LAYOUT_HAS_MORE_THAN_MAX,
    THE_LAYOUT_HAS_NON_FINITE_COORDINATES,
    THE_LAYOUT_HAS_QUADS_WITH_MISSING,
    THE_LAYOUT_IS_INCONSISTENT_NORMALS_OR,
    THE_LAYOUT_WOULD_EXCEED_QUADS,
    THE_LAYOUT_WOULD_EXCEED_QUADS_PER,
    THE_REGION_HAS_TOO_FEW_POINTS,
    THE_REGION_IS_NOT_ONE_PATCH,
    THE_REGION_NO_LONGER_COVERS_THE,
    TOO_FEW_TRIANGLES_TO_RETOPOLOGISE_NEED,
];
