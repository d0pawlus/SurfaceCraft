//! The glue's failure path, which needs the app's private entry points: an undo that fails
//! half-way through leaves the wizard where the document really is.
use super::*;
use crate::multiscan::{Obs, PairState};
use serde_json::json;

fn app_with_two_accepted_pairs() -> SurfaceCraftApp {
    let mut app = SurfaceCraftApp::headless();
    for (k, shift) in [0.0, 60.0, -60.0].into_iter().enumerate() {
        let name = format!("scan{k}");
        app.run_command("mesh.synth", json!({"shape": "bracket", "noise": 0.02, "seed": 7 + k, "name": name})).unwrap();
        let id = app.session.doc.meshes.last().map(|m| m.id).unwrap();
        app.run_command("mesh.transform", json!({"object": id.0, "translate": [shift, 0.0, 0.0]})).unwrap();
    }
    // the document's only undo steps are to be the wizard's own
    app.session.history.clear();
    app.open_multiscan();
    app.wizard_act(Action::Next);
    app.wizard_act(Action::AcceptPair);
    app.wizard_act(Action::AcceptPair);
    app
}

#[test]
fn an_undo_that_fails_half_way_keeps_the_wizard_consistent_and_the_error_on_screen() {
    let mut app = app_with_two_accepted_pairs();
    assert_eq!(app.wizard().unwrap().undo_steps(), 2, "{:?}", app.wizard().unwrap().problem());
    let before = app.wizard().unwrap().clone();
    // ask for one undo step more than the document has: the first two succeed, the third fails
    let effects = Effects { undo: 3, ..Effects::default() };

    app.wizard_carry_out(effects, Some(before));

    let wizard = app.wizard().unwrap();
    assert_eq!(wizard.undo_steps(), 0, "both steps were undone, the books follow");
    assert!(wizard.pairs().iter().all(|p| matches!(p.state, PairState::Pending)));
    assert!(matches!(wizard.problem(), Some(Problem::Engine(_))), "{:?}", wizard.problem());
    let obs: Obs = app.history_obs();
    app.wizard_housekeeping();
    let wizard = app.wizard().unwrap();
    assert!(!wizard.stale(), "the next frame does not call it stale ({obs:?})");
    assert!(matches!(wizard.problem(), Some(Problem::Engine(_))), "the error is still on screen");
}
