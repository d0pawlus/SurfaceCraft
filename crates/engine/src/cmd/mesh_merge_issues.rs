//! The issues of `mesh.merge` in the form of the command: code, severity, scans and an English
//! message with the numbers, which also comes as `message_coded` (the code of the message and its
//! values; the Polish interface says it from `messages.pl.json`).
use super::mesh_merge::MergeIssueOut;
use crate::message::Said;
use crate::messages as msg;
use surfacecraft_geom::merge::{INVERTED_MIN_SHARE, Issue, MIN_SHARED_SAMPLES, REACH_TOLERANCES};

fn issue(code: &str, severity: &str, scans: Vec<usize>, said: Said) -> MergeIssueOut {
    MergeIssueOut {
        code: code.into(),
        severity: severity.into(),
        scans,
        message: said.text,
        message_coded: vec![said.coded],
    }
}

/// A share as a percentage with `digits` decimals, the way the messages write it.
fn percent(share: f64, digits: usize) -> String {
    format!("{:.digits$}", 100.0 * share)
}

fn n(x: usize) -> String {
    x.to_string()
}

/// The issue in the form of the command, under the alignment mode `warn` (false: refuse).
pub(super) fn issue_out(i: &Issue, warn: bool) -> MergeIssueOut {
    alignment_out(i, warn).or_else(|| refusal_out(i)).or_else(|| scan_notice(i)).unwrap_or_else(|| notice_out(i))
}

/// A finding about the alignment of a pair: a refusal by default, a warning with `alignment` "warn".
fn alignment_out(i: &Issue, warn: bool) -> Option<MergeIssueOut> {
    let severity = if warn { "warning" } else { "refusal" };
    let reach = REACH_TOLERANCES.to_string();
    Some(match i {
        Issue::Misaligned { a, b, near, over, beyond_share, rms, p95 } => {
            let said = if warn {
                Said::new(
                    msg::merge::MISALIGNED_WARNED,
                    [
                        n(*a),
                        n(*b),
                        percent(*beyond_share, 1),
                        n(*near),
                        format!("{rms:.4}"),
                        format!("{p95:.4}"),
                        n(*over),
                        reach,
                    ],
                )
            } else {
                Said::new(
                    msg::merge::MISALIGNED_REFUSED,
                    [
                        n(*a),
                        n(*b),
                        percent(*beyond_share, 1),
                        n(*near),
                        format!("{rms:.4}"),
                        format!("{p95:.4}"),
                        n(*over),
                        reach,
                    ],
                )
            };
            issue("scans_misaligned", severity, vec![*a, *b], said)
        }
        Issue::Displaced { a, b, samples, over, within, offset } => {
            let said = if warn {
                Said::new(
                    msg::merge::DISPLACED_WARNED,
                    [n(*a), n(*b), n(*over), n(*samples), n(*a), n(*b), reach, format!("{offset:.4}"), n(*within)],
                )
            } else {
                Said::new(
                    msg::merge::DISPLACED_REFUSED,
                    [n(*a), n(*b), n(*over), n(*samples), n(*a), n(*b), reach, format!("{offset:.4}"), n(*within)],
                )
            };
            issue("scans_misaligned", severity, vec![*a, *b], said)
        }
        _ => return None,
    })
}

/// An issue that refuses, in the form of the command.
fn refusal_out(i: &Issue) -> Option<MergeIssueOut> {
    Some(match i {
        Issue::Opposed { a, b, opposed, facing } => issue(
            "opposed_normals",
            "refusal",
            vec![*a, *b],
            Said::new(msg::merge::OPPOSED_NORMALS, [n(*a), n(*b), n(*opposed), n(*facing)]),
        ),
        Issue::Winding { scan, flipped, share } => issue(
            "inconsistent_winding",
            "refusal",
            vec![*scan],
            Said::new(msg::merge::INCONSISTENT_WINDING, [n(*flipped), n(*scan), percent(*share, 2)]),
        ),
        Issue::Inverted { scan, pieces } => {
            issue("inverted_scan", "refusal", vec![*scan], Said::new(msg::merge::INVERTED_SCAN, [n(*pieces), n(*scan)]))
        }
        Issue::InvertedUnjudged { scan, pieces } => issue(
            "inverted_scan",
            "refusal",
            vec![*scan],
            Said::new(msg::merge::INVERTED_SCAN_UNJUDGED, [n(*pieces), n(*scan), percent(INVERTED_MIN_SHARE, 0)]),
        ),
        _ => return None,
    })
}

/// An issue about the scans given that does not refuse, in the form of the command.
fn scan_notice(i: &Issue) -> Option<MergeIssueOut> {
    if let Some(out) = pair_notice(i) {
        return Some(out);
    }
    Some(match i {
        Issue::NonManifold { scan, dropped } => issue(
            "non_manifold_input",
            "warning",
            vec![*scan],
            Said::new(msg::merge::NON_MANIFOLD_INPUT, [n(*dropped), n(*scan)]),
        ),
        Issue::InnerSkins { scan, skins, debris, unjudged: 0 } => issue(
            "inner_skins",
            "info",
            vec![*scan],
            Said::new(msg::merge::INNER_SKINS, [n(*scan), n(*skins), n(*debris), percent(INVERTED_MIN_SHARE, 0)]),
        ),
        Issue::InnerSkins { scan, skins, debris, unjudged } => issue(
            "inner_skins",
            "warning",
            vec![*scan],
            Said::new(msg::merge::INNER_SKINS_UNJUDGED, [n(*scan), n(*skins), n(*debris), n(*unjudged)]),
        ),
        Issue::Disjoint { groups } => issue(
            "scans_disjoint",
            "info",
            groups.iter().flatten().copied().collect(),
            Said::new(msg::merge::SCANS_DISJOINT, [n(groups.len()), format!("{groups:?}")]),
        ),
        _ => return None,
    })
}

/// A notice about a pair of scans that does not refuse, in the form of the command.
fn pair_notice(i: &Issue) -> Option<MergeIssueOut> {
    Some(match i {
        Issue::LayersApart { a, b, over, related, offset, spread, one_offset } => {
            let said = if *one_offset {
                Said::new(
                    msg::merge::LAYERS_APART_SHIFT,
                    [
                        n(*a),
                        n(*b),
                        n(*over),
                        n(*related),
                        n(*a),
                        n(*b),
                        REACH_TOLERANCES.to_string(),
                        format!("{offset:.4}"),
                        format!("{spread:.4}"),
                    ],
                )
            } else {
                Said::new(
                    msg::merge::LAYERS_APART_TILT,
                    [
                        n(*a),
                        n(*b),
                        n(*over),
                        n(*related),
                        n(*a),
                        n(*b),
                        REACH_TOLERANCES.to_string(),
                        format!("{offset:.4}"),
                        format!("{spread:.4}"),
                    ],
                )
            };
            issue("layers_apart", "warning", vec![*a, *b], said)
        }
        Issue::SmallOverlap { a, b, near, over } => issue(
            "overlap_too_small",
            "info",
            vec![*a, *b],
            Said::new(
                msg::merge::OVERLAP_TOO_SMALL,
                [n(*a), n(*b), n(near[0]), n(near[1]), n(over[0]), n(over[1]), MIN_SHARED_SAMPLES.to_string()],
            ),
        ),
        Issue::Unjudged { a, b, samples } => issue(
            "overlap_unjudged",
            "warning",
            vec![*a, *b],
            Said::new(msg::merge::OVERLAP_UNJUDGED, [n(*samples), n(*a), n(*b)]),
        ),
        _ => return None,
    })
}

/// An issue about the result, in the form of the command.
fn notice_out(i: &Issue) -> MergeIssueOut {
    match i {
        Issue::FullyCovered { scan } => {
            issue("scan_fully_covered", "info", vec![*scan], Said::new(msg::merge::SCAN_FULLY_COVERED, [n(*scan)]))
        }
        Issue::OverBudget { refusals } => {
            issue("seam_over_budget", "warning", Vec::new(), Said::new(msg::merge::SEAM_OVER_BUDGET, [n(*refusals)]))
        }
        Issue::SeamOpen { edges, length } => issue(
            "seam_open",
            "warning",
            Vec::new(),
            Said::new(msg::merge::SEAM_OPEN, [n(*edges), format!("{length:.1}")]),
        ),
        Issue::RemovedUncovered { share, worst } => issue(
            "removed_not_covered",
            "warning",
            Vec::new(),
            Said::new(msg::merge::REMOVED_NOT_COVERED, [percent(*share, 2), format!("{worst:.3}")]),
        ),
        Issue::Pinched { before, after } => issue(
            "pinched_vertices",
            "warning",
            Vec::new(),
            Said::new(msg::merge::PINCHED_VERTICES, [n(*after), n(*before)]),
        ),
        other => check_notice(other),
    }
}

/// An issue of the result's own checks (and the scans' flipped triangles), in the form of the command.
fn check_notice(i: &Issue) -> MergeIssueOut {
    match i {
        Issue::FlippedDropped { scan, flipped, share } => issue(
            "flipped_triangles_dropped",
            "warning",
            vec![*scan],
            Said::new(msg::merge::FLIPPED_TRIANGLES_DROPPED, [n(*flipped), n(*scan), percent(*share, 3)]),
        ),
        Issue::Unoriented { edges } => {
            issue("unoriented_edges", "warning", Vec::new(), Said::new(msg::merge::UNORIENTED_EDGES, [n(*edges)]))
        }
        Issue::Unwelded { vertices } => {
            issue("unwelded_vertices", "warning", Vec::new(), Said::new(msg::merge::UNWELDED_VERTICES, [n(*vertices)]))
        }
        Issue::Stacked { share, triangles } => issue(
            "layers_stacked",
            "warning",
            Vec::new(),
            Said::new(msg::merge::LAYERS_STACKED, [n(*triangles), percent(*share, 2)]),
        ),
        // refusals, scan notices and notices are written by the functions above; what is left has
        // no wording of its own and is shown as its debug text
        other @ (Issue::Misaligned { .. }
        | Issue::Displaced { .. }
        | Issue::LayersApart { .. }
        | Issue::Unjudged { .. }
        | Issue::SmallOverlap { .. }
        | Issue::Opposed { .. }
        | Issue::Winding { .. }
        | Issue::Inverted { .. }
        | Issue::InvertedUnjudged { .. }
        | Issue::InnerSkins { .. }
        | Issue::NonManifold { .. }
        | Issue::Disjoint { .. }
        | Issue::FullyCovered { .. }
        | Issue::SeamOpen { .. }
        | Issue::OverBudget { .. }
        | Issue::RemovedUncovered { .. }
        | Issue::Pinched { .. }) => MergeIssueOut {
            code: "other".into(),
            severity: "warning".into(),
            scans: Vec::new(),
            message: format!("{other:?}"),
            message_coded: Vec::new(),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unjudged_inner_skins_are_a_warning_that_names_them() {
        let o = issue_out(&Issue::InnerSkins { scan: 0, skins: 3, debris: 1, unjudged: 2 }, false);
        assert_eq!((o.code.as_str(), o.severity.as_str()), ("inner_skins", "warning"));
        assert!(o.message.contains("for 2 of the inner skins"), "{}", o.message);
        let plain = issue_out(&Issue::InnerSkins { scan: 0, skins: 3, debris: 1, unjudged: 0 }, false);
        assert_eq!(plain.severity, "info");
    }

    #[test]
    fn alignment_findings_are_refusals_by_default_and_warnings_under_warn() {
        let d = Issue::Displaced { a: 0, b: 1, samples: 100, over: 80, within: 0, offset: 2.0 };
        let refused = issue_out(&d, false);
        assert_eq!(refused.severity, "refusal");
        assert!(refused.message.contains("alignment \"warn\""), "{}", refused.message);
        let warned = issue_out(&d, true);
        assert_eq!(warned.severity, "warning");
        assert!(warned.message.contains("merged anyway"), "{}", warned.message);
    }
}
