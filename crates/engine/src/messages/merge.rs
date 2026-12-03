//! Messages of the results of `mesh.merge` (its issues and its note): the English texts with their stable codes.
use crate::message::Message;

/// `scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; they are not stacked: align them better (align.icp, align.global), add a scan that sees both, or merge anyway with alignment "warn"`
pub const DISPLACED_REFUSED: Message = Message::new(
    "merge_displaced_refused",
    "scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; they are not stacked: align them better (align.icp, align.global), add a scan that sees both, or merge anyway with alignment \"warn\"",
);
/// `scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; merged anyway (alignment "warn"): check the result`
pub const DISPLACED_WARNED: Message = Message::new(
    "merge_displaced_warned",
    "scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; merged anyway (alignment \"warn\"): check the result",
);
/// `{} triangles of scan {} ({} % of its area) were wound against the rest of their piece and were left out (they count as removed in the checks)`
pub const FLIPPED_TRIANGLES_DROPPED: Message = Message::new(
    "merge_flipped_triangles_dropped",
    "{} triangles of scan {} ({} % of its area) were wound against the rest of their piece and were left out (they count as removed in the checks)",
);
/// `{} triangles of scan {} ({} % of its area) are wound against the rest of their piece: a patch is turned inside out; repair its orientation first`
pub const INCONSISTENT_WINDING: Message = Message::new(
    "merge_inconsistent_winding",
    "{} triangles of scan {} ({} % of its area) are wound against the rest of their piece: a patch is turned inside out; repair its orientation first",
);
/// `scan {} has {} closed inner skin(s) (inside another piece, facing inward as the inside of a hollow part does) and {} closed debris piece(s) below {} % of its area together with a negative volume; they are not taken as turned inside out`
pub const INNER_SKINS: Message = Message::new(
    "merge_inner_skins",
    "scan {} has {} closed inner skin(s) (inside another piece, facing inward as the inside of a hollow part does) and {} closed debris piece(s) below {} % of its area together with a negative volume; they are not taken as turned inside out",
);
/// `scan {} has {} closed inner skin(s) and {} closed debris piece(s) with a negative volume; for {} of the inner skins the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells): they are taken as inner skins, not as turned inside out`
pub const INNER_SKINS_UNJUDGED: Message = Message::new(
    "merge_inner_skins_unjudged",
    "scan {} has {} closed inner skin(s) and {} closed debris piece(s) with a negative volume; for {} of the inner skins the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells): they are taken as inner skins, not as turned inside out",
);
/// `{} closed piece(s) of scan {} have a negative volume: turned inside out; orient it outward and merge again`
pub const INVERTED_SCAN: Message = Message::new(
    "merge_inverted_scan",
    "{} closed piece(s) of scan {} have a negative volume: turned inside out; orient it outward and merge again",
);
/// `{} closed piece(s) of scan {} have a negative volume and the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells); together they are at least {} % of its area, so they may be turned inside out: repair the scan (mesh.clean) and merge again`
pub const INVERTED_SCAN_UNJUDGED: Message = Message::new(
    "merge_inverted_scan_unjudged",
    "{} closed piece(s) of scan {} have a negative volume and the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells); together they are at least {} % of its area, so they may be turned inside out: repair the scan (mesh.clean) and merge again",
);
/// `scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (one offset: a shift as a whole); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment`
pub const LAYERS_APART_SHIFT: Message = Message::new(
    "merge_layers_apart_shift",
    "scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (one offset: a shift as a whole); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment",
);
/// `scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (not one offset: a tilt or a curved surface); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment`
pub const LAYERS_APART_TILT: Message = Message::new(
    "merge_layers_apart_tilt",
    "scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (not one offset: a tilt or a curved surface); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment",
);
/// `{} triangles ({} % of the scans' area in the result) lie on another scan's surface: two layers were left there`
pub const LAYERS_STACKED: Message = Message::new(
    "merge_layers_stacked",
    "{} triangles ({} % of the scans' area in the result) lie on another scan's surface: two layers were left there",
);
/// `scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; they are not averaged or stacked: align them better (align.icp, align.global), give a larger tolerance, or merge anyway with alignment "warn"`
pub const MISALIGNED_REFUSED: Message = Message::new(
    "merge_misaligned_refused",
    "scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; they are not averaged or stacked: align them better (align.icp, align.global), give a larger tolerance, or merge anyway with alignment \"warn\"",
);
/// `scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; merged anyway (alignment "warn"): check the result`
pub const MISALIGNED_WARNED: Message = Message::new(
    "merge_misaligned_warned",
    "scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; merged anyway (alignment \"warn\"): check the result",
);
/// `{} triangles of scan {} are exact duplicates or lie on edges of three or more triangles and were left out (they count as removed in the checks)`
pub const NON_MANIFOLD_INPUT: Message = Message::new(
    "merge_non_manifold_input",
    "{} triangles of scan {} are exact duplicates or lie on edges of three or more triangles and were left out (they count as removed in the checks)",
);
/// `{} scans merged into {} triangles in {} piece(s) with {} boundary loop(s); {} % of the removed area lies within the tolerance of the result; the seam has {} open edge(s)`
pub const NOTE_MERGED: Message = Message::new(
    "merge_note_merged",
    "{} scans merged into {} triangles in {} piece(s) with {} boundary loop(s); {} % of the removed area lies within the tolerance of the result; the seam has {} open edge(s)",
);
/// `refused: see the issues of severity refusal; nothing was made`
pub const NOTE_REFUSED: Message =
    Message::new("merge_note_refused", "refused: see the issues of severity refusal; nothing was made");
/// `the normals of scans {} and {} oppose where they meet ({} points on opposed surface, {} on facing surface): one of them is turned inside out; orient it outward and merge again`
pub const OPPOSED_NORMALS: Message = Message::new(
    "merge_opposed_normals",
    "the normals of scans {} and {} oppose where they meet ({} points on opposed surface, {} on facing surface): one of them is turned inside out; orient it outward and merge again",
);
/// `scans {} and {} touch by too little to judge their alignment: {} and {} points on the other, {} and {} over it (fewer than {} each)`
pub const OVERLAP_TOO_SMALL: Message = Message::new(
    "merge_overlap_too_small",
    "scans {} and {} touch by too little to judge their alignment: {} and {} points on the other, {} and {} over it (fewer than {} each)",
);
/// `{} points of scan {} could not be judged against scan {}: the search along their normal ran out of its budget (a pile of triangles)`
pub const OVERLAP_UNJUDGED: Message = Message::new(
    "merge_overlap_unjudged",
    "{} points of scan {} could not be judged against scan {}: the search along their normal ran out of its budget (a pile of triangles)",
);
/// `the result has {} pinched vertices (the scans had {})`
pub const PINCHED_VERTICES: Message =
    Message::new("merge_pinched_vertices", "the result has {} pinched vertices (the scans had {})");
/// `only {} % of the removed area lies within the tolerance of the result (worst {} mm)`
pub const REMOVED_NOT_COVERED: Message = Message::new(
    "merge_removed_not_covered",
    "only {} % of the removed area lies within the tolerance of the result (worst {} mm)",
);
/// `the scans fall into {} groups that share no surface ({}): the result is a union of separate pieces`
pub const SCANS_DISJOINT: Message = Message::new(
    "merge_scans_disjoint",
    "the scans fall into {} groups that share no surface ({}): the result is a union of separate pieces",
);
/// `scan {} lies wholly on the others: nothing of it is in the result`
pub const SCAN_FULLY_COVERED: Message =
    Message::new("merge_scan_fully_covered", "scan {} lies wholly on the others: nothing of it is in the result");
/// `{} cut edges ({} mm) stayed open: no triangle there lay on scanned surface without crossing another`
pub const SEAM_OPEN: Message = Message::new(
    "merge_seam_open",
    "{} cut edges ({} mm) stayed open: no triangle there lay on scanned surface without crossing another",
);
/// `{} times a triangle of the seam or the restoration, or the fill of a hole, was left out because testing it for crossings would have compared too many triangles (a pile of triangles, or a very long one among many new ones)`
pub const SEAM_OVER_BUDGET: Message = Message::new(
    "merge_seam_over_budget",
    "{} times a triangle of the seam or the restoration, or the fill of a hole, was left out because testing it for crossings would have compared too many triangles (a pile of triangles, or a very long one among many new ones)",
);
/// `{} edges of the result have two triangles that run the same way`
pub const UNORIENTED_EDGES: Message =
    Message::new("merge_unoriented_edges", "{} edges of the result have two triangles that run the same way");
/// `{} vertices of the result lie at (nearly) the point of a vertex of another scan without an edge between them`
pub const UNWELDED_VERTICES: Message = Message::new(
    "merge_unwelded_vertices",
    "{} vertices of the result lie at (nearly) the point of a vertex of another scan without an edge between them",
);

/// Every message of this area, for the catalogue.
pub const ALL: &[Message] = &[
    DISPLACED_REFUSED,
    DISPLACED_WARNED,
    FLIPPED_TRIANGLES_DROPPED,
    INCONSISTENT_WINDING,
    INNER_SKINS,
    INNER_SKINS_UNJUDGED,
    INVERTED_SCAN,
    INVERTED_SCAN_UNJUDGED,
    LAYERS_APART_SHIFT,
    LAYERS_APART_TILT,
    LAYERS_STACKED,
    MISALIGNED_REFUSED,
    MISALIGNED_WARNED,
    NON_MANIFOLD_INPUT,
    NOTE_MERGED,
    NOTE_REFUSED,
    OPPOSED_NORMALS,
    OVERLAP_TOO_SMALL,
    OVERLAP_UNJUDGED,
    PINCHED_VERTICES,
    REMOVED_NOT_COVERED,
    SCANS_DISJOINT,
    SCAN_FULLY_COVERED,
    SEAM_OPEN,
    SEAM_OVER_BUDGET,
    UNORIENTED_EDGES,
    UNWELDED_VERTICES,
];
