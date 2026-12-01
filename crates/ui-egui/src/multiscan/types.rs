//! The plain types of the wizard: its steps, the actions of the user, what it asks the app to do
//! and the states of its parts. The state machine that uses them is in the parent module.
use super::report::{GlobalReport, MergeReport, PairProposal};
use serde_json::Value;
use surfacecraft_doc::ObjectId;

/// What the wizard reads of the document's undo history.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Obs {
    /// Changes with a new or opened document (the history was cleared).
    pub epoch: u64,
    /// Steps ever recorded.
    pub pushes: u64,
    /// Steps that can be undone now.
    pub len: usize,
    /// The most steps the history keeps: at that length a new step drops the oldest, so the
    /// length does not grow.
    pub limit: usize,
}

/// A step of the wizard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Choose the scans.
    Pick,
    /// Align the pairs coarsely, accepting or rejecting each pose.
    Pairs,
    /// Align all scans together and read the loop error.
    Global,
    /// Merge the scans into one mesh.
    Merge,
}

impl Step {
    /// Every step, in order.
    pub const ALL: [Step; 4] = [Step::Pick, Step::Pairs, Step::Global, Step::Merge];

    /// The catalogue key of the step's title.
    #[must_use]
    pub fn title_key(self) -> &'static str {
        match self {
            Step::Pick => "wizard.step.pick",
            Step::Pairs => "wizard.step.pairs",
            Step::Global => "wizard.step.global",
            Step::Merge => "wizard.step.merge",
        }
    }

    /// The catalogue key of the sentence that says what the step does.
    #[must_use]
    pub fn hint_key(self) -> &'static str {
        match self {
            Step::Pick => "wizard.step.pick.hint",
            Step::Pairs => "wizard.step.pairs.hint",
            Step::Global => "wizard.step.global.hint",
            Step::Merge => "wizard.step.merge.hint",
        }
    }
}

/// Where the global alignment starts from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StartChoice {
    /// The scans are roughly in place (the coarse step put them there): every pair starts from
    /// the current poses.
    Current,
    /// The full search for every pair, with no assumption about where the scans lie.
    Search,
}

impl StartChoice {
    pub(super) fn parameter(self) -> &'static str {
        match self {
            StartChoice::Current => "current",
            StartChoice::Search => "search",
        }
    }
}

/// What a command run is for: carried with the run and handed back with its outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// Propose the pose of pair `n`.
    ProposePair(usize),
    /// Apply the proposed pose of pair `n`.
    AcceptPair(usize),
    /// Propose the global poses.
    ProposeGlobal,
    /// Apply the global poses.
    ApplyGlobal,
    /// Merge the scans.
    Merge,
}

/// A command to run, as a script or MCP client would send it.
#[derive(Clone, Debug, PartialEq)]
pub struct Request {
    /// The command id.
    pub command: &'static str,
    /// Its parameters.
    pub params: Value,
    /// What the run is for.
    pub purpose: Purpose,
}

/// What the wizard asks the app to do after an action or an outcome.
#[derive(Debug, Default, PartialEq)]
pub struct Effects {
    /// A command to run; its outcome comes back through [`Wizard::on_result`].
    pub run: Option<Request>,
    /// Undo steps to take first.
    pub undo: usize,
    /// Close the wizard.
    pub close: bool,
    /// The object to select when it closes (the merged mesh).
    pub select: Option<u64>,
}

/// Why the last action did not do what was asked, for the panel to say.
#[derive(Clone, Debug, PartialEq)]
pub enum Problem {
    /// A command failed (or was cancelled): the engine's message.
    Engine(String),
    /// The history no longer ends with what the wizard did: nothing was undone.
    Stale,
    /// The tolerance typed is not a positive number.
    BadTolerance,
    /// The command ran but moved nothing.
    NothingMoved,
    /// The command answered with something the wizard cannot read.
    Unreadable,
}

/// A pair of scans of the coarse step: the second is brought onto the first.
#[derive(Clone, Debug, PartialEq)]
pub struct Pair {
    /// The scan that moves.
    pub object: ObjectId,
    /// The scan it is brought onto (the one before it in the list).
    pub target: ObjectId,
    /// Where the pair stands.
    pub state: PairState,
}

/// Where a pair stands.
#[derive(Clone, Debug, PartialEq)]
pub enum PairState {
    /// Not proposed yet.
    Pending,
    /// A pose is proposed and shown; the user has not decided.
    Proposed(PairProposal),
    /// The pose was applied.
    Accepted(PairProposal),
    /// The user left the scan where it is.
    Rejected,
    /// The proposal failed (the engine's message).
    Failed(String),
}

impl PairState {
    pub(super) fn resolved(&self) -> bool {
        matches!(self, PairState::Accepted(_) | PairState::Rejected)
    }
}

/// Where the global alignment stands.
#[derive(Clone, Debug, PartialEq)]
pub enum GlobalState {
    /// Not proposed (yet, or it failed).
    Idle,
    /// Proposed and shown.
    Proposed(GlobalReport),
    /// Applied.
    Applied(GlobalReport),
}

/// Where the merge stands.
#[derive(Clone, Debug, PartialEq)]
pub enum MergeState {
    /// Not run.
    Idle,
    /// Refused: nothing was made.
    Refused(MergeReport),
    /// Done: the new mesh is in the document.
    Done(MergeReport),
}

/// The merge's settings.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MergeOptions {
    /// The tolerance in mm as typed (empty: the command's default).
    pub tolerance: String,
    /// Merge anyway when the scans look misaligned (`alignment: "warn"`).
    pub warn: bool,
    /// The name of the new mesh (empty: the command's default).
    pub name: String,
}

/// Something the user did in the wizard.
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    /// Add the mesh to the scans, or take it off.
    ToggleScan(ObjectId),
    /// On to the next step.
    Next,
    /// Back to the step before: what this one did is undone.
    Back,
    /// Close the wizard: everything it did is undone.
    Cancel,
    /// Close the wizard without undoing (when the history was changed meanwhile).
    Leave,
    /// Apply the proposed pose of the current pair.
    AcceptPair,
    /// Leave the current pair's scan where it is.
    RejectPair,
    /// Propose the current pair again.
    RetryPair,
    /// Propose the global poses again (after the proposal was dropped).
    RetryGlobal,
    /// Show another pose of the current pair (0 is the best).
    ChoosePose(usize),
    /// Change where the global alignment starts from.
    SetStart(StartChoice),
    /// Let a weakly held scan move (or not).
    ToggleWeak(usize),
    /// Apply the global poses.
    ApplyGlobal,
    /// Merge anyway when the scans look misaligned.
    SetWarn(bool),
    /// The tolerance field.
    SetTolerance(String),
    /// The name field.
    SetName(String),
    /// Run the merge.
    Merge,
    /// Undo the merge (or drop its refusal) to change its settings.
    RetryMerge,
    /// Close the wizard, keeping the merged mesh.
    Finish,
}
