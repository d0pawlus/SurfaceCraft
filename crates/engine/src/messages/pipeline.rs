//! Messages of the `pipeline` commands (the engine's English texts, with their stable codes).
use crate::message::Message;

/// `'close_handles' is not combined with 'thickness': close the handles with 'mesh.close_handles' and thicken the new mesh`
pub const CLOSE_HANDLES_IS_NOT_COMBINED_WITH: Message = Message::new(
    "close_handles_is_not_combined_with",
    "`close_handles` is not combined with `thickness`: close the handles with `mesh.close_handles` and thicken the new mesh",
);
/// `'close_handles' prepares the scan for method 'freeform' (or 'auto'): it has no meaning with method 'primitives', 'hybrid' or 'reuse_regions'`
pub const CLOSE_HANDLES_PREPARES_THE_SCAN_FOR: Message = Message::new(
    "close_handles_prepares_the_scan_for",
    "`close_handles` prepares the scan for method `freeform` (or `auto`): it has no meaning with method `primitives`, `hybrid` or `reuse_regions`",
);
/// `components must be "largest", "all" or a number of parts (at least 1)`
pub const COMPONENTS_MUST_BE_LARGEST_ALL_OR: Message = Message::new(
    "components_must_be_largest_all_or",
    "components must be \"largest\", \"all\" or a number of parts (at least 1)",
);
/// `handle_size must be a positive number of mm, not {}`
pub const HANDLE_SIZE_MUST_BE_A_POSITIVE: Message =
    Message::new("handle_size_must_be_a_positive", "handle_size must be a positive number of mm, not {}");
/// `'handle_size' needs 'close_handles: true'`
pub const HANDLE_SIZE_NEEDS_CLOSE_HANDLES_TRUE: Message =
    Message::new("handle_size_needs_close_handles_true", "`handle_size` needs `close_handles: true`");
/// `max_patches must be {}..={}`
pub const MAX_PATCHES_MUST_BE: Message = Message::new("max_patches_must_be", "max_patches must be {}..={}");
/// `part_share must be within 0..=1`
pub const PART_SHARE_MUST_BE_WITHIN_0: Message =
    Message::new("part_share_must_be_within_0", "part_share must be within 0..=1");
/// `reuse_regions has no meaning with method 'freeform'`
pub const REUSE_REGIONS_HAS_NO_MEANING_WITH: Message =
    Message::new("reuse_regions_has_no_meaning_with", "reuse_regions has no meaning with method `freeform`");
/// `reuse_regions: the scan has no regions (run without it to segment)`
pub const REUSE_REGIONS_THE_SCAN_HAS_NO: Message =
    Message::new("reuse_regions_the_scan_has_no", "reuse_regions: the scan has no regions (run without it to segment)");
/// `'symmetric', 'keep_thickened' and 'remove_folds' need 'thickness'`
pub const SYMMETRIC_KEEP_THICKENED_AND_REMOVE_FOLDS: Message = Message::new(
    "symmetric_keep_thickened_and_remove_folds",
    "`symmetric`, `keep_thickened` and `remove_folds` need `thickness`",
);
/// `the scan cannot be modelled: {}`
pub const THE_SCAN_CANNOT_BE_MODELLED: Message =
    Message::new("the_scan_cannot_be_modelled", "the scan cannot be modelled: {}");
/// `the scan has {} co-equal parts and thickness models one open shell: run 'scan.split' first and thicken a part ('rebuild' does not apply to a thickened scan)`
pub const THE_SCAN_HAS_CO_EQUAL_PARTS: Message = Message::new(
    "the_scan_has_co_equal_parts",
    "the scan has {} co-equal parts and thickness models one open shell: run `scan.split` first and thicken a part (`rebuild` does not apply to a thickened scan)",
);
/// `the test made this part fail`
pub const THE_TEST_MADE_THIS_PART_FAIL: Message =
    Message::new("the_test_made_this_part_fail", "the test made this part fail");
/// `thickness has no meaning with 'reuse_regions' (the scan is not segmented)`
pub const THICKNESS_HAS_NO_MEANING_WITH_REUSE: Message = Message::new(
    "thickness_has_no_meaning_with_reuse",
    "thickness has no meaning with `reuse_regions` (the scan is not segmented)",
);
/// `thickness makes a shell from an open scan with method 'freeform' (or 'auto'): it has no meaning with method 'hybrid'`
pub const THICKNESS_MAKES_A_SHELL_FROM_AN: Message = Message::new(
    "thickness_makes_a_shell_from_an",
    "thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `hybrid`",
);
/// `thickness makes a shell from an open scan with method 'freeform' (or 'auto'): it has no meaning with method 'primitives'`
pub const THICKNESS_SHELL_MEANING_PRIMITIVES: Message = Message::new(
    "thickness_shell_meaning_primitives",
    "thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `primitives`",
);
/// `thickness models the scan as one open shell: 'components' and 'part_share' do not apply (run 'scan.split' first and thicken a part)`
pub const THICKNESS_MODELS_THE_SCAN_AS_ONE: Message = Message::new(
    "thickness_models_the_scan_as_one",
    "thickness models the scan as one open shell: `components` and `part_share` do not apply (run `scan.split` first and thicken a part)",
);
/// `thickness must be a finite number other than 0 (mm)`
pub const THICKNESS_MUST_BE_A_FINITE_NUMBER: Message =
    Message::new("thickness_must_be_a_finite_number", "thickness must be a finite number other than 0 (mm)");
/// `thickness was given, but the scan is closed (it has no open boundary after cleaning): there is nothing to thicken; leave 'thickness' out to model it as a solid`
pub const THICKNESS_WAS_GIVEN_BUT_THE_SCAN: Message = Message::new(
    "thickness_was_given_but_the_scan",
    "thickness was given, but the scan is closed (it has no open boundary after cleaning): there is nothing to thicken; leave `thickness` out to model it as a solid",
);

/// Every message of this area.
pub const ALL: &[Message] = &[
    CLOSE_HANDLES_IS_NOT_COMBINED_WITH,
    CLOSE_HANDLES_PREPARES_THE_SCAN_FOR,
    COMPONENTS_MUST_BE_LARGEST_ALL_OR,
    HANDLE_SIZE_MUST_BE_A_POSITIVE,
    HANDLE_SIZE_NEEDS_CLOSE_HANDLES_TRUE,
    MAX_PATCHES_MUST_BE,
    PART_SHARE_MUST_BE_WITHIN_0,
    REUSE_REGIONS_HAS_NO_MEANING_WITH,
    REUSE_REGIONS_THE_SCAN_HAS_NO,
    SYMMETRIC_KEEP_THICKENED_AND_REMOVE_FOLDS,
    THE_SCAN_CANNOT_BE_MODELLED,
    THE_SCAN_HAS_CO_EQUAL_PARTS,
    THE_TEST_MADE_THIS_PART_FAIL,
    THICKNESS_HAS_NO_MEANING_WITH_REUSE,
    THICKNESS_MAKES_A_SHELL_FROM_AN,
    THICKNESS_SHELL_MEANING_PRIMITIVES,
    THICKNESS_MODELS_THE_SCAN_AS_ONE,
    THICKNESS_MUST_BE_A_FINITE_NUMBER,
    THICKNESS_WAS_GIVEN_BUT_THE_SCAN,
];
