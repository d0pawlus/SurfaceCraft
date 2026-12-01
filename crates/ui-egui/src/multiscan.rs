//! The "Many scans" wizard: pick the scans of one part, align the pairs coarsely, align them all
//! globally, merge them into one mesh, with the proposal or the result of each step on screen
//! before the next one starts.
//!
//! This module is the state machine and nothing else. It never touches the session: an action
//! gives back [`Effects`] (the command to run, undo steps to take, whether to close), and the
//! outcome of a command is fed back through [`Wizard::on_result`], so the unit tests drive a whole
//! run with canned outcomes and no window. The panel that draws it and the glue that runs the
//! commands (in the background, as a script would call them) are in [`crate::multiscan_panel`];
//! the wizard adds no geometry of its own.
//!
//! Undo: the wizard records the undo steps its own commands made by watching the history's
//! counters ([`Obs`]: a count of all steps ever recorded, which also grows when the oldest step is
//! dropped at the depth limit, the length, and an epoch that changes with a new or opened
//! document). An applied alignment and a merge make one step, a proposal or a refusal none. While
//! the wizard has made no step its baseline follows the history, so what the user does in the
//! panels before the first alignment is not the wizard's business. Once it has made one, anything
//! else that changes the history (a command, an undo or redo outside the wizard) makes it stale:
//! it says so, refuses to go on, back or cancel (nothing is undone that is not its own) and offers
//! to close without undoing. Going back a step, and cancelling, undo exactly the steps recorded.
pub mod report;
#[cfg(test)]
mod tests;
mod types;

use report::{GlobalReport, Matrix};
use serde_json::{Value, json};
use std::collections::BTreeSet;
use surfacecraft_doc::ObjectId;
pub use types::{
    Action, Effects, GlobalState, MergeOptions, MergeState, Obs, Pair, PairState, Problem, Purpose, Request,
    StartChoice, Step,
};

/// The coarse alignment of two scans.
pub const PAIR_COMMAND: &str = "align.pair_coarse";
/// The alignment of all scans together.
pub const GLOBAL_COMMAND: &str = "align.global";
/// The merge into one mesh.
pub const MERGE_COMMAND: &str = "mesh.merge";

/// The wizard.
#[derive(Clone, Debug)]
pub struct Wizard {
    step: Step,
    scans: Vec<ObjectId>,
    pairs: Vec<Pair>,
    start: StartChoice,
    weak: BTreeSet<usize>,
    global: GlobalState,
    merge: MergeState,
    options: MergeOptions,
    problem: Option<Problem>,
    running: Option<Purpose>,
    /// The step each undo step the wizard made belongs to, oldest first.
    ledger: Vec<Step>,
    /// The history as the wizard left it: after its last step, or, while it has made none, as
    /// last seen.
    mark: Obs,
    /// Has something else changed the history since the wizard's last step?
    stale: bool,
    /// A command of the wizard made steps it cannot tell from others': nothing it did can be
    /// undone with confidence any more, until it is closed.
    lost: bool,
}

impl Wizard {
    /// A wizard at its first step, with `preselected` scans chosen; `history` is the document's
    /// undo history now.
    #[must_use]
    pub fn new(history: &Obs, preselected: Vec<ObjectId>) -> Self {
        Wizard {
            step: Step::Pick,
            scans: preselected,
            pairs: Vec::new(),
            start: StartChoice::Current,
            weak: BTreeSet::new(),
            global: GlobalState::Idle,
            merge: MergeState::Idle,
            options: MergeOptions::default(),
            problem: None,
            running: None,
            ledger: Vec::new(),
            mark: *history,
            stale: false,
            lost: false,
        }
    }

    /// The step shown.
    #[must_use]
    pub fn step(&self) -> Step {
        self.step
    }

    /// The scans chosen, in the order the pairs follow.
    #[must_use]
    pub fn scans(&self) -> &[ObjectId] {
        &self.scans
    }

    /// The pairs of the coarse step.
    #[must_use]
    pub fn pairs(&self) -> &[Pair] {
        &self.pairs
    }

    /// The pair waiting for a decision: the first not accepted or rejected.
    #[must_use]
    pub fn current_pair(&self) -> Option<(usize, &Pair)> {
        self.pairs.iter().enumerate().find(|(_, p)| !p.state.resolved())
    }

    /// Where the global alignment starts from.
    #[must_use]
    pub fn start(&self) -> StartChoice {
        self.start
    }

    /// The weakly held scans (positions) the user lets move.
    #[must_use]
    pub fn accepted_weak(&self) -> &BTreeSet<usize> {
        &self.weak
    }

    /// Where the global alignment stands.
    #[must_use]
    pub fn global(&self) -> &GlobalState {
        &self.global
    }

    /// Where the merge stands.
    #[must_use]
    pub fn merge(&self) -> &MergeState {
        &self.merge
    }

    /// The merge's settings.
    #[must_use]
    pub fn options(&self) -> &MergeOptions {
        &self.options
    }

    /// Why the last action did nothing, if it did not.
    #[must_use]
    pub fn problem(&self) -> Option<&Problem> {
        self.problem.as_ref()
    }

    /// The command running now, if one is: actions wait for it.
    #[must_use]
    pub fn running(&self) -> Option<Purpose> {
        self.running
    }

    /// Looks at the history: follows it while the wizard has made no step, and notices when
    /// something else changed it after one. False: it is another document.
    pub fn observe(&mut self, history: &Obs) -> bool {
        if history.epoch != self.mark.epoch {
            return false;
        }
        if self.lost {
            self.stale = true;
            self.problem = Some(Problem::Stale);
        } else if self.ledger.is_empty() {
            if *history != self.mark {
                self.drop_proposals();
            }
            self.mark = *history;
            self.stale = false;
        } else if *history == self.mark {
            if self.stale && self.problem == Some(Problem::Stale) {
                self.problem = None;
            }
            self.stale = false;
        } else {
            self.stale = true;
            self.problem = Some(Problem::Stale);
        }
        true
    }

    /// The document changed before the wizard's first step, so a proposal made for the old state
    /// no longer shows what applying would do: it is dropped and can be made again.
    fn drop_proposals(&mut self) {
        for pair in &mut self.pairs {
            if matches!(pair.state, PairState::Proposed(_)) {
                pair.state = PairState::Pending;
            }
        }
        if matches!(self.global, GlobalState::Proposed(_)) {
            self.global = GlobalState::Idle;
            self.weak.clear();
        }
    }

    /// Takes back the bookkeeping of the undo steps that did get undone (`done`, the newest ones)
    /// when a later one failed: the ledger, the history mark and the states those steps made.
    /// Call it on the state from before the action that asked for the undo.
    pub fn partial_undo(&mut self, done: usize) {
        for _ in 0..done {
            let Some(step) = self.ledger.pop() else { break };
            self.mark.len = self.mark.len.saturating_sub(1);
            match step {
                Step::Pairs => {
                    if let Some(pair) = self.pairs.iter_mut().rev().find(|p| matches!(p.state, PairState::Accepted(_)))
                    {
                        pair.state = PairState::Pending;
                    }
                }
                Step::Global => {
                    if let GlobalState::Applied(r) = &self.global {
                        self.global = GlobalState::Proposed(r.clone());
                    }
                }
                Step::Merge => self.merge = MergeState::Idle,
                Step::Pick => {}
            }
        }
    }

    /// Has something else changed the history since the wizard's last step?
    #[must_use]
    pub fn stale(&self) -> bool {
        self.stale
    }

    /// Records that something outside a command failed (an undo), for the panel to say.
    pub fn fail(&mut self, message: String) {
        self.problem = Some(Problem::Engine(message));
    }

    /// Undo steps the wizard has made in the document so far.
    #[must_use]
    pub fn undo_steps(&self) -> usize {
        self.ledger.len()
    }

    /// Do the scans chosen still exist? (`exists` asks the document.)
    #[must_use]
    pub fn refers_only_to(&self, exists: impl Fn(ObjectId) -> bool) -> bool {
        self.scans.iter().all(|id| exists(*id))
    }

    /// Is every pair accepted or rejected?
    #[must_use]
    pub fn pairs_resolved(&self) -> bool {
        !self.pairs.is_empty() && self.pairs.iter().all(|p| p.state.resolved())
    }

    /// May the wizard go on to the next step now?
    #[must_use]
    pub fn can_next(&self) -> bool {
        self.running.is_none()
            && !self.stale
            && match self.step {
                Step::Pick => self.scans.len() >= 2,
                Step::Pairs => self.pairs_resolved(),
                Step::Global => true,
                Step::Merge => false,
            }
    }

    /// The scans moved by the proposal on screen, with their motions: the pose of the pair
    /// waiting for a decision, or the poses of the scans the global alignment would move.
    #[must_use]
    pub fn preview(&self) -> Vec<(ObjectId, Matrix)> {
        if self.running.is_some() {
            return Vec::new();
        }
        match (self.step, &self.global) {
            (Step::Pairs, _) => match self.current_pair() {
                Some((_, Pair { object, state: PairState::Proposed(p), .. })) => {
                    p.chosen_pose().map(|pose| (*object, pose.matrix)).into_iter().collect()
                }
                _ => Vec::new(),
            },
            (Step::Global, GlobalState::Proposed(r)) => {
                let moving = self.moving_scans(r);
                r.scans
                    .iter()
                    .filter(|s| moving.contains(&s.index))
                    .filter_map(|s| self.scans.get(s.index).map(|id| (*id, s.matrix)))
                    .collect()
            }
            _ => Vec::new(),
        }
    }

    /// The scans an apply would move: those held by a loop, the weakly held ones the user
    /// accepted, and the weakly held ones between an accepted one and the fixed scan (they move
    /// with it, or its pose would not fit the others).
    fn moving_scans(&self, r: &GlobalReport) -> BTreeSet<usize> {
        let movable = |i: usize| r.scans.iter().find(|s| s.index == i).filter(|s| s.placed && !s.fixed);
        let mut moving: BTreeSet<usize> = r
            .scans
            .iter()
            .filter(|s| s.placed && !s.fixed && (s.held_by_loop || self.weak.contains(&s.index)))
            .map(|s| s.index)
            .collect();
        let mut frontier: Vec<usize> = moving.iter().copied().collect();
        while let Some(i) = frontier.pop() {
            let parent = movable(i).filter(|s| s.weakly_held()).and_then(|s| s.weak_parent);
            if let Some(p) = parent.filter(|p| movable(*p).is_some_and(|s| s.weakly_held()))
                && moving.insert(p)
            {
                frontier.push(p);
            }
        }
        moving
    }

    /// Does something the user did: the effects to carry out. Ignored while a command runs.
    pub fn act(&mut self, action: Action, history: &Obs) -> Effects {
        if self.running.is_some() {
            return Effects::default();
        }
        self.observe(history);
        if self.stale {
            // only leaving is safe: nothing the wizard did can be told from what was done since
            return if action == Action::Leave {
                Effects { close: true, ..Effects::default() }
            } else {
                Effects::default()
            };
        }
        self.problem = None;
        match action {
            Action::ToggleScan(id) => self.toggle_scan(id),
            Action::Next => self.next(),
            Action::Back => self.back(),
            Action::Cancel => self.cancel(),
            Action::Leave => Effects { close: true, ..Effects::default() },
            Action::AcceptPair => self.accept_pair(),
            Action::RejectPair => self.reject_pair(),
            Action::RetryPair => self.propose_next_pair(),
            Action::RetryGlobal if self.step == Step::Global => self.propose_global(),
            Action::RetryGlobal => Effects::default(),
            Action::ChoosePose(k) => self.choose_pose(k),
            Action::SetStart(c) => self.set_start(c),
            Action::ToggleWeak(i) => self.toggle_weak(i),
            Action::ApplyGlobal => self.apply_global(),
            Action::SetWarn(w) => self.edit_options(|o| o.warn = w),
            Action::SetTolerance(t) => self.edit_options(|o| o.tolerance = t),
            Action::SetName(n) => self.edit_options(|o| o.name = n),
            Action::Merge => self.run_merge(),
            Action::RetryMerge => self.retry_merge(),
            Action::Finish => self.finish(),
        }
    }

    /// Takes the outcome of the command that ran for `purpose`; `history` is the labels of the
    /// undo steps the document has now.
    pub fn on_result(&mut self, purpose: Purpose, result: Result<Value, String>, history: &Obs) -> Effects {
        if self.running != Some(purpose) {
            return Effects::default();
        }
        self.running = None;
        match (purpose, result) {
            (Purpose::ProposePair(i), result) => self.pair_proposed(i, result),
            (Purpose::AcceptPair(i), Ok(v)) => return self.pair_accepted(i, &v, history),
            (Purpose::ProposeGlobal, Ok(v)) => self.global_proposed(&v),
            (Purpose::ApplyGlobal, Ok(v)) => self.global_applied(&v, history),
            (Purpose::Merge, Ok(v)) => self.merged(&v, history),
            (_, Err(message)) => self.problem = Some(Problem::Engine(message)),
        }
        Effects::default()
    }

    fn run(&mut self, command: &'static str, params: Value, purpose: Purpose) -> Effects {
        self.running = Some(purpose);
        Effects { run: Some(Request { command, params, purpose }), ..Effects::default() }
    }

    fn ids(&self) -> Vec<u64> {
        self.scans.iter().map(|id| id.0).collect()
    }

    fn toggle_scan(&mut self, id: ObjectId) -> Effects {
        if self.step != Step::Pick {
            return Effects::default();
        }
        match self.scans.iter().position(|s| *s == id) {
            Some(at) => {
                self.scans.remove(at);
            }
            None => self.scans.push(id),
        }
        Effects::default()
    }

    fn next(&mut self) -> Effects {
        if !self.can_next() {
            return Effects::default();
        }
        match self.step {
            Step::Pick => {
                self.pairs = self
                    .scans
                    .windows(2)
                    .filter_map(|w| match w {
                        [target, object] => Some(Pair { object: *object, target: *target, state: PairState::Pending }),
                        _ => None,
                    })
                    .collect();
                self.step = Step::Pairs;
                self.propose_pair(0)
            }
            Step::Pairs => {
                // after accepted poses the scans are roughly in place; after a rejected one the
                // pairs have to be searched for again
                let all_accepted = self.pairs.iter().all(|p| matches!(p.state, PairState::Accepted(_)));
                self.start = if all_accepted { StartChoice::Current } else { StartChoice::Search };
                self.step = Step::Global;
                self.global = GlobalState::Idle;
                self.weak.clear();
                self.propose_global()
            }
            Step::Global => {
                self.step = Step::Merge;
                self.merge = MergeState::Idle;
                Effects::default()
            }
            Step::Merge => Effects::default(),
        }
    }

    /// Takes back the undo steps of `step`: how many. The history is as the wizard left it (the
    /// caller checked), so these are its own steps.
    fn unwind(&mut self, step: Step) -> usize {
        let n = self.ledger.iter().filter(|s| **s == step).count();
        self.ledger.retain(|s| *s != step);
        self.mark.len = self.mark.len.saturating_sub(n);
        n
    }

    fn back(&mut self) -> Effects {
        let undo = self.unwind(self.step);
        match self.step {
            Step::Pick => return Effects::default(),
            Step::Pairs => {
                self.pairs.clear();
                self.step = Step::Pick;
            }
            Step::Global => {
                self.global = GlobalState::Idle;
                self.weak.clear();
                self.step = Step::Pairs;
            }
            Step::Merge => {
                self.merge = MergeState::Idle;
                self.step = Step::Global;
            }
        }
        Effects { undo, ..Effects::default() }
    }

    fn cancel(&mut self) -> Effects {
        let n = self.ledger.len();
        self.ledger.clear();
        self.mark.len = self.mark.len.saturating_sub(n);
        Effects { undo: n, close: true, ..Effects::default() }
    }

    /// Notes the undo step a command made (or none): the history now is `history`.
    fn record(&mut self, step: Step, history: &Obs) {
        if history.epoch != self.mark.epoch {
            self.lost = true;
            self.stale = true;
            self.problem = Some(Problem::Stale);
            return;
        }
        if history == &self.mark {
            return;
        }
        // one step more; at the depth limit the oldest is dropped, so the length may stay
        let one_more = history.pushes == self.mark.pushes + 1
            && (history.len == self.mark.len + 1 || (history.len == self.mark.len && history.len >= history.limit));
        if one_more {
            self.ledger.push(step);
            self.mark = *history;
        } else {
            // something else changed the history too: what the wizard did cannot be told apart
            self.lost = true;
            self.stale = true;
            self.problem = Some(Problem::Stale);
        }
    }

    // ------------------------------------------------------------------ the pairs

    fn propose_pair(&mut self, i: usize) -> Effects {
        let Some(pair) = self.pairs.get(i) else { return Effects::default() };
        let params = json!({"object": pair.object.0, "target": pair.target.0, "apply": false});
        self.run(PAIR_COMMAND, params, Purpose::ProposePair(i))
    }

    fn pair_proposed(&mut self, i: usize, result: Result<Value, String>) {
        let state = match result {
            Ok(v) => report::pair_proposal(&v).map_or_else(|| PairState::Failed(String::new()), PairState::Proposed),
            Err(message) => PairState::Failed(message),
        };
        if let Some(pair) = self.pairs.get_mut(i) {
            pair.state = state;
        }
    }

    fn accept_pair(&mut self) -> Effects {
        let Some((i, pair)) = self.current_pair() else { return Effects::default() };
        let PairState::Proposed(p) = &pair.state else { return Effects::default() };
        if !p.acceptable() {
            return Effects::default();
        }
        let params = json!({"object": pair.object.0, "target": pair.target.0, "apply": true, "choose": p.chosen});
        self.run(PAIR_COMMAND, params, Purpose::AcceptPair(i))
    }

    fn pair_accepted(&mut self, i: usize, outcome: &Value, history: &Obs) -> Effects {
        if !report::applied(outcome) {
            self.problem = Some(Problem::NothingMoved);
            return Effects::default();
        }
        self.record(Step::Pairs, history);
        if let Some(pair) = self.pairs.get_mut(i)
            && let PairState::Proposed(p) = &pair.state
        {
            pair.state = PairState::Accepted(p.clone());
        }
        self.propose_next_pair()
    }

    fn propose_next_pair(&mut self) -> Effects {
        match self.current_pair() {
            Some((i, _)) => self.propose_pair(i),
            None => Effects::default(),
        }
    }

    fn reject_pair(&mut self) -> Effects {
        let Some((i, _)) = self.current_pair() else { return Effects::default() };
        if let Some(pair) = self.pairs.get_mut(i) {
            pair.state = PairState::Rejected;
        }
        self.propose_next_pair()
    }

    fn choose_pose(&mut self, k: usize) -> Effects {
        let Some((i, _)) = self.current_pair() else { return Effects::default() };
        if let Some(Pair { state: PairState::Proposed(p), .. }) = self.pairs.get_mut(i)
            && k < p.poses.len()
        {
            p.chosen = k;
        }
        Effects::default()
    }

    // ----------------------------------------------------------------- the global

    fn global_params(&self, apply: bool) -> Value {
        let mut params = json!({
            "objects": self.ids(),
            "fixed": self.scans.first().map(|id| id.0),
            "start": self.start.parameter(),
            "apply": apply,
        });
        if apply && let Some(map) = params.as_object_mut() {
            let weak: Vec<u64> = self.weak.iter().filter_map(|i| self.scans.get(*i)).map(|id| id.0).collect();
            map.insert("accept_weak".into(), json!(weak));
        }
        params
    }

    fn propose_global(&mut self) -> Effects {
        let params = self.global_params(false);
        self.run(GLOBAL_COMMAND, params, Purpose::ProposeGlobal)
    }

    fn global_proposed(&mut self, outcome: &Value) {
        match report::global_report(outcome) {
            Some(r) => {
                self.weak.retain(|i| r.scans.iter().any(|s| s.index == *i && s.weakly_held()));
                self.global = GlobalState::Proposed(r);
            }
            None => {
                self.global = GlobalState::Idle;
                self.problem = Some(Problem::Unreadable);
            }
        }
    }

    fn set_start(&mut self, choice: StartChoice) -> Effects {
        if self.step != Step::Global || matches!(self.global, GlobalState::Applied(_)) || choice == self.start {
            return Effects::default();
        }
        self.start = choice;
        self.weak.clear();
        self.propose_global()
    }

    fn toggle_weak(&mut self, i: usize) -> Effects {
        let weakly_held = match &self.global {
            GlobalState::Proposed(r) => r.scans.iter().any(|s| s.index == i && s.weakly_held()),
            _ => false,
        };
        if weakly_held && !self.weak.remove(&i) {
            self.weak.insert(i);
        }
        Effects::default()
    }

    fn apply_global(&mut self) -> Effects {
        match &self.global {
            GlobalState::Proposed(r) if !r.failed() => {
                let params = self.global_params(true);
                self.run(GLOBAL_COMMAND, params, Purpose::ApplyGlobal)
            }
            _ => Effects::default(),
        }
    }

    fn global_applied(&mut self, outcome: &Value, history: &Obs) {
        let Some(r) = report::global_report(outcome) else {
            self.problem = Some(Problem::Unreadable);
            return;
        };
        if report::applied(outcome) {
            self.record(Step::Global, history);
            self.global = GlobalState::Applied(r);
        } else {
            self.problem = Some(Problem::NothingMoved);
            self.global = GlobalState::Proposed(r);
        }
    }

    // ------------------------------------------------------------------ the merge

    fn edit_options(&mut self, edit: impl FnOnce(&mut MergeOptions)) -> Effects {
        if self.step == Step::Merge && !matches!(self.merge, MergeState::Done(_)) {
            edit(&mut self.options);
        }
        Effects::default()
    }

    fn run_merge(&mut self) -> Effects {
        if self.step != Step::Merge || matches!(self.merge, MergeState::Done(_)) {
            return Effects::default();
        }
        let mut params = json!({
            "objects": self.ids(),
            "alignment": if self.options.warn { "warn" } else { "refuse" },
        });
        let tolerance = self.options.tolerance.trim();
        let name = self.options.name.trim();
        if let Some(map) = params.as_object_mut() {
            if !tolerance.is_empty() {
                match tolerance.parse::<f64>() {
                    Ok(t) if t.is_finite() && t > 0.0 => {
                        map.insert("tolerance".into(), json!(t));
                    }
                    _ => {
                        self.problem = Some(Problem::BadTolerance);
                        return Effects::default();
                    }
                }
            }
            if !name.is_empty() {
                map.insert("name".into(), json!(name));
            }
        }
        self.run(MERGE_COMMAND, params, Purpose::Merge)
    }

    fn merged(&mut self, outcome: &Value, history: &Obs) {
        match report::merge_report(outcome) {
            Some(r) if !r.refused && r.id.is_some() => {
                self.record(Step::Merge, history);
                self.merge = MergeState::Done(r);
            }
            Some(r) => self.merge = MergeState::Refused(r),
            None => self.problem = Some(Problem::Unreadable),
        }
    }

    fn retry_merge(&mut self) -> Effects {
        if self.step != Step::Merge {
            return Effects::default();
        }
        let undo = self.unwind(Step::Merge);
        self.merge = MergeState::Idle;
        Effects { undo, ..Effects::default() }
    }

    fn finish(&mut self) -> Effects {
        match &self.merge {
            MergeState::Done(r) if self.step == Step::Merge => {
                Effects { close: true, select: r.id, ..Effects::default() }
            }
            _ => Effects::default(),
        }
    }
}
