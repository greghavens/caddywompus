//! [`ConstraintSystem`]: the constraint system itself — body storage, constraint creation, and the
//! solve family (`solve`, `solve_body`, `quick_solve`, `solve_by_dependencies`,
//! `least_motion_solve`, drag variants, `explode`, `rigid_clusters`, freedom report).
//!
//! The numeric solver is a damped Gauss-Newton iteration. Each moving body contributes the
//! unknowns `p0, p1, tx, ty` (its rotation as `norm·(cos θ, −sin θ)` and its translation;
//! a rotation-locked body only the translation) and a normalisation row `|(p0, p1)| − 1`;
//! the variable radii the constraints read follow the bodies. The columns go body by body
//! in breadth-first order over the constraint graph, the Jacobian holds the exact
//! derivatives of the constraint equations, and each step is the minimum-norm solution of
//! the independent rows (dependent rows are dropped, see `linsolve`). The residual norm
//! sums one error per constraint (the length of its residual rows) and the normalisation
//! residuals. One solve makes up to two attempts of at most [`STEP_LIMIT`] steps each: the first
//! against the residual-norm threshold `1e-12` with step halving, the second against
//! `1e-9` with a parabolic line search. An attempt is accepted only when every constraint
//! passes the strict met test (`|residual| < tolerance`); otherwise every body goes back to
//! its pose from before the attempt, and a solve whose attempts all fail is inconsistent.

mod analysis;
mod body1;
pub mod body_kinds;
mod body_state;
pub mod body_tree;
mod compound;
mod dimensions;
mod do_solve;
pub mod edges;
mod groups;
mod least_motion;
pub(crate) mod linsolve;
mod plane_math;
mod quick_checks;
mod reduction;

use std::collections::HashMap;

use crate::constraints::{BodyPair, Constraint2D, Ctx, DimVar, DistanceMode, Local, Pose};
use crate::real::{Dual, Real};
use crate::rigid::{Axis, DofMode, RigidBody};
use crate::tol::Tolerances;

pub use analysis::{BodyStatus, FreedomReport};
pub use least_motion::{AssemblyState, LeastMotionOutcome};

/// Steps one solve attempt may take.
pub const STEP_LIMIT: usize = 101;

/// The residual-norm thresholds of the two solve attempts.
pub const ATTEMPT_THRESHOLDS: [f64; 2] = [1e-12, 1e-9];

/// From this step on an attempt stops when the residual norm falls by less than 1%.
const STAGNATION_FROM_STEP: usize = 21;

/// An attempt stops when the residual norm grows beyond this value.
const DIVERGENCE_NORM: f64 = 99_999_999.0;

/// The first attempt keeps its previous pose (and counts as converged) when a step makes
/// the residual norm grow from at most this value.
const SETTLED_NORM: f64 = 1e-9;

/// Step halvings the first attempt may make when a step multiplies the residual norm by
/// more than 100.
const MAX_HALVINGS: usize = 20;

/// Above this many unknowns the first attempt does not halve its steps.
const HALVING_UNKNOWN_LIMIT: usize = 500;

/// Solve mode bits ([`ConstraintSystem::set_solve_mode`]).
pub mod solve_mode {
    /// One attempt only, straight at the `1e-9` threshold (step halving still applies).
    pub const SINGLE_ATTEMPT: u32 = 1;
    /// Keep going past an inconsistent result: a one-body solve that ends inconsistent
    /// still counts its body as solved and reports
    /// [`SolverError::BodyNotPlaced`](super::SolverError::BodyNotPlaced).
    pub const CONTINUE_PAST_INCONSISTENT: u32 = 4;
    /// The compound constraints treat every variable radius as fixed when they choose
    /// their pieces.
    pub const RADII_AS_FIXED: u32 = 128;
    /// Several bodies are driven at once (stored and journaled; the solve stages this
    /// mode skips are not part of this solver).
    pub const MULTI_DRIVEN: u32 = 1024;
    /// The solve runs with its analysis: success reports [`ConstraintStatus::Solved`]
    /// instead of [`ConstraintStatus::SolvedWithoutAnalysis`].
    ///
    /// [`ConstraintStatus::Solved`]: super::ConstraintStatus::Solved
    /// [`ConstraintStatus::SolvedWithoutAnalysis`]: super::ConstraintStatus::SolvedWithoutAnalysis
    pub const WITH_ANALYSIS: u32 = 8192;
    /// The pre-solve check leaves an unmet constraint between two grounded bodies to the
    /// solve instead of failing at once.
    pub const SKIP_FIXED_CHECK: u32 = 0x40_0000;
}

/// Solver errors. `NullSystem` models the null-system result of the assembly-side
/// [`AssemblySolveBridge`](crate::bridge::AssemblySolveBridge) solve wrappers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SolverError {
    /// Every solve attempt ended with at least one constraint unmet; the bodies are back
    /// at their poses from before the solve. `iterations` counts the steps of all
    /// attempts.
    Inconsistent { iterations: usize },
    /// The system handle is null/destroyed.
    NullSystem,
    /// A constraint or body handle does not exist.
    InvalidHandle,
    /// A non-finite value (NaN/inf) reached the numerical core — an input, a residual,
    /// a matrix entry, a drag target or a candidate state. Distinct from a legitimate
    /// rank-deficient result: an all-zero matrix with rank 0 is a valid answer, a
    /// non-finite value is never one.
    Numerical,
    /// A body depends on a body that is not solved yet, so it cannot be solved alone.
    DependencyUnsolved,
    /// A one-body solve under [`solve_mode::CONTINUE_PAST_INCONSISTENT`] could not place
    /// its body; the body still counts as solved.
    BodyNotPlaced,
}

impl SolverError {
    /// The solver status this error reports: [`ConstraintStatus::Inconsistent`] for an
    /// inconsistent system, [`ConstraintStatus::Null`] for a null system,
    /// [`ConstraintStatus::Failed`] otherwise.
    #[must_use]
    pub fn status(&self) -> ConstraintStatus {
        match self {
            Self::Inconsistent { .. } => ConstraintStatus::Inconsistent,
            Self::NullSystem => ConstraintStatus::Null,
            Self::InvalidHandle
            | Self::Numerical
            | Self::DependencyUnsolved
            | Self::BodyNotPlaced => ConstraintStatus::Failed,
        }
    }
}

impl std::fmt::Display for SolverError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Inconsistent { iterations } => {
                write!(
                    f,
                    "the constraints cannot all be met (gave up after {iterations} steps)"
                )
            }
            Self::NullSystem => write!(f, "null constraint system"),
            Self::InvalidHandle => write!(f, "invalid constraint or body handle"),
            Self::Numerical => write!(f, "non-finite value in the solver"),
            Self::DependencyUnsolved => {
                write!(f, "the body depends on a body that is not solved yet")
            }
            Self::BodyNotPlaced => write!(f, "the body could not be placed"),
        }
    }
}

impl std::error::Error for SolverError {}

/// The constraint handle: status, change value/sense, active flag, bias pair and the
/// constraint's body pair. The handle id
/// indexes the constraint in the system.
#[derive(Clone, Debug)]
pub struct ConstraintHandle {
    pub id: usize,
    pub status: ConstraintStatus,
    pub value_changed: bool,
    pub sense: bool,
    pub active: bool,
    pub bias_a: f64,
    pub bias_b: f64,
    pub body_a: Option<usize>,
    pub body_b: Option<usize>,
    /// A constraint the system made itself (a freedom lock against a reference body).
    pub hidden: bool,
    /// A redundant constraint that is allowed to be: the redundancy check records it as
    /// [`ConstraintStatus::Solved`] instead of [`ConstraintStatus::Redundant`].
    pub allow_redundant: bool,
    /// Relaxation priority (0–8) the assembly solve uses to pick which failing
    /// constraint to give up first.
    pub priority: u8,
}

/// The solver status: one integer enumeration that serves as a solve result, an analysis
/// result, the met-check result and each constraint's stored status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum ConstraintStatus {
    /// No system or no object.
    Null = 0,
    /// An internal error.
    Error = 1,
    /// The operation failed.
    Failed = 2,
    /// The constraint matrix could not be factored.
    BadMatrix = 3,
    /// A creation succeeded.
    Ok = 4,
    /// Solved by a solver outside the numeric core (one-body placement).
    SolvedExternally = 5,
    /// Part of the problem was solved.
    PartiallySolved = 6,
    /// The constraints contradict each other beyond any relaxation.
    FatallyInconsistent = 7,
    /// The solve was interrupted.
    Interrupted = 8,
    /// Solved (or met).
    Solved = 9,
    /// Solved by making assumptions.
    SolvedWithAssumptions = 10,
    /// The constraints cannot all be met (or the constraint is not met).
    Inconsistent = 11,
    /// Solved without the freedom and redundancy analysis.
    SolvedWithoutAnalysis = 12,
    /// Solved, but the outside verification failed.
    SolvedVerificationFailed = 13,
    /// Implied by the other constraints.
    Redundant = 14,
    /// A limit is in conflict.
    LimitInConflict = 15,
    /// Not solved yet.
    NotSolved = 16,
    /// Only the rotation is solved.
    RotationSolvedOnly = 17,
    /// Only the translation is solved.
    TranslationSolvedOnly = 18,
    /// Only the rotation part is redundant.
    RotationRedundantOnly = 19,
    /// Only the translation part is redundant.
    TranslationRedundantOnly = 20,
    /// Solved, with the rotation part redundant.
    SolvedRotationRedundant = 21,
    /// Solved, with the translation part redundant.
    SolvedTranslationRedundant = 22,
}

impl ConstraintStatus {
    /// Every status, in numeric order.
    pub const ALL: [Self; 23] = [
        Self::Null,
        Self::Error,
        Self::Failed,
        Self::BadMatrix,
        Self::Ok,
        Self::SolvedExternally,
        Self::PartiallySolved,
        Self::FatallyInconsistent,
        Self::Interrupted,
        Self::Solved,
        Self::SolvedWithAssumptions,
        Self::Inconsistent,
        Self::SolvedWithoutAnalysis,
        Self::SolvedVerificationFailed,
        Self::Redundant,
        Self::LimitInConflict,
        Self::NotSolved,
        Self::RotationSolvedOnly,
        Self::TranslationSolvedOnly,
        Self::RotationRedundantOnly,
        Self::TranslationRedundantOnly,
        Self::SolvedRotationRedundant,
        Self::SolvedTranslationRedundant,
    ];

    /// The numeric status value.
    #[must_use]
    pub fn as_i32(self) -> i32 {
        self as i32
    }

    /// The status with numeric value `code`, if it is defined.
    #[must_use]
    pub fn from_i32(code: i32) -> Option<Self> {
        usize::try_from(code)
            .ok()
            .and_then(|i| Self::ALL.get(i).copied())
    }

    /// Whether the status reports a successful solve (`Solved` or
    /// `SolvedWithoutAnalysis`).
    #[must_use]
    pub fn is_success(self) -> bool {
        matches!(self, Self::Solved | Self::SolvedWithoutAnalysis)
    }

    /// A readable description of a numeric status. `Interrupted`, `LimitInConflict` and
    /// every undefined value read as an unknown status.
    #[must_use]
    pub fn describe(code: i32) -> &'static str {
        match Self::from_i32(code) {
            Some(Self::Null) => "no system",
            Some(Self::Error) => "internal error",
            Some(Self::Failed) => "the operation failed",
            Some(Self::BadMatrix) => "the constraint matrix could not be factored",
            Some(Self::Ok) => "created",
            Some(Self::SolvedExternally) => "placed without the numeric solver",
            Some(Self::PartiallySolved) => "partly solved",
            Some(Self::FatallyInconsistent) => "the constraints contradict each other",
            Some(Self::Solved) => "solved",
            Some(Self::SolvedWithAssumptions) => "solved by making assumptions",
            Some(Self::Inconsistent) => "the constraints cannot all be met",
            Some(Self::SolvedWithoutAnalysis) => "solved without the freedom analysis",
            Some(Self::SolvedVerificationFailed) => "solved, but the outside check failed",
            Some(Self::Redundant) => "implied by the other constraints",
            Some(Self::NotSolved) => "not solved yet",
            Some(Self::RotationSolvedOnly) => "only the rotation is solved",
            Some(Self::TranslationSolvedOnly) => "only the translation is solved",
            Some(Self::RotationRedundantOnly) => "only the rotation part is redundant",
            Some(Self::TranslationRedundantOnly) => "only the translation part is redundant",
            Some(Self::SolvedRotationRedundant) => "solved, the rotation part is redundant",
            Some(Self::SolvedTranslationRedundant) => "solved, the translation part is redundant",
            Some(Self::Interrupted | Self::LimitInConflict) | None => "unknown status",
        }
    }
}

/// What a journal record marks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecordKind {
    /// One complete call: its arguments and the objects it affected.
    Call,
    /// The start of a long operation (solve, drag, analysis, least-motion solve, quick-solve
    /// arming); [`JournalRecord::snapshot`] holds every body pose before it ran.
    Begin,
    /// The end of a long operation; [`JournalRecord::status`] holds its result and
    /// [`JournalRecord::snapshot`] every body pose after it ran.
    End,
}

/// One journal record: the call key, the record kind, the COMPLETE argument list, the
/// objects the call affected and, for long operations, the body poses and the result.
#[derive(Clone, Debug, PartialEq)]
pub struct JournalRecord {
    /// The call key: the name of the public method that was journaled (for example
    /// `remove_body` or `solve_body`; the `_with` least-motion entries record under
    /// their base name).
    pub call: &'static str,
    /// Whether this is a whole call or the begin or end of a long operation.
    pub kind: RecordKind,
    /// The complete call arguments, in declaration order (begin and call records; an end
    /// record carries none).
    pub args: Vec<JournalArg>,
    /// The bodies the call affected (moved, deleted or changed), in body order.
    pub affected: Vec<usize>,
    /// Begin records: every body pose before the operation; end records: after it.
    pub snapshot: Vec<(f64, f64, f64)>,
    /// End records: the numeric status the operation returned.
    pub status: Option<i32>,
    /// The readable one-line form of the record.
    rendered: String,
}

impl JournalRecord {
    /// The readable one-line form of the record.
    #[must_use]
    pub fn line(&self) -> &str {
        &self.rendered
    }
}

impl std::fmt::Display for JournalRecord {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.rendered)
    }
}

/// The readable line, so string consumers (`.starts_with`, `.contains`) work against
/// typed records.
impl std::ops::Deref for JournalRecord {
    type Target = str;
    fn deref(&self) -> &str {
        &self.rendered
    }
}

/// One argument of a journaled call.
#[derive(Clone, Debug, PartialEq)]
pub enum JournalArg {
    /// A constraint handle id.
    Handle(usize),
    /// A body index.
    Body(usize),
    /// A numeric argument (target value, explode factor, disturbance tolerance).
    Number(f64),
    /// An integer argument (mode words, preferences, statuses).
    Integer(i64),
    /// A flag argument (signed, restore, activation).
    Flag(bool),
    /// A text argument (the constraint variant name).
    Text(&'static str),
    /// An absent optional object (an output slot the caller does not want, no reference
    /// body).
    Null,
    /// An output slot the caller wants filled.
    Output,
}

/// Result of one solve pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolveReport {
    /// Steps taken, over every attempt.
    pub iterations: usize,
    pub converged: bool,
    /// Euclidean norm of the constraint equations at the returned pose.
    pub final_residual: f64,
    /// Solve attempts made (0 for an empty problem).
    pub attempts: usize,
    /// The success status: [`ConstraintStatus::Solved`] when the solve mode carries
    /// [`solve_mode::WITH_ANALYSIS`], [`ConstraintStatus::SolvedWithoutAnalysis`]
    /// otherwise.
    pub status: ConstraintStatus,
}

/// A body group (a rigid set): its member bodies, its child groups, its parent, its frame
/// (the pose of the group in its parent's frame, or in the global frame for a top-level
/// group), whether it is grounded and whether flattening may dissolve it.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    pub bodies: Vec<usize>,
    /// Child group ids.
    pub children: Vec<usize>,
    /// The parent group id (`None` for a top-level group).
    pub parent: Option<usize>,
    /// `(x, y, angle)` of the group frame; only groups with a frame are walked by
    /// [`ConstraintSystem::to_global_frames`] and [`ConstraintSystem::to_local_frames`].
    pub frame: Option<(f64, f64, f64)>,
    pub grounded: bool,
    /// [`ConstraintSystem::flatten`] keeps a group that is not flattenable.
    pub flattenable: bool,
}

/// The constraint system: bodies, constraints, tolerances, journaling and solve counters.
#[derive(Clone, Debug)]
pub struct ConstraintSystem {
    bodies: Vec<RigidBody>,
    radii: Vec<f64>,
    /// Whether each body's radius is a solve variable (circles made variable by
    /// [`Self::set_radius_variable`]).
    radius_variable: Vec<bool>,
    /// A radius merged into another body's: the two share one value.
    radius_link: Vec<Option<usize>>,
    /// The auxiliary solve variables (the circles' square-root variables of the signed
    /// circle distances), by id.
    aux: Vec<f64>,
    /// A least-motion solve is running (see [`Ctx::least_motion`]).
    least_motion_active: bool,
    constraints: Vec<(ConstraintHandle, Constraint2D)>,
    tol: Tolerances,
    next_handle: usize,
    next_body: usize,
    /// Groups live in stable slots — `groups[id]` is `None` once deleted, and a
    /// slot is never reused or shifted, so a surviving group keeps its id for life.
    groups: Vec<Option<Group>>,
    next_group: usize,
    /// Whether the group members currently hold global poses ([`Self::to_global_frames`]).
    globalized: bool,
    solve_count: u64,
    solve_mode: u32,
    /// A least-motion solve is running whose new constraint asks for the descent
    /// ([`least_motion_descent`]) before every numeric solve.
    descent: bool,
    /// Bodies placed by the current solve (cleared when a full solve starts).
    positioned: Vec<bool>,
    /// Bodies placed by a one-body solve (stays set).
    solved_externally: Vec<bool>,
    quick_solve_armed: bool,
    /// Each body's placement state for the closed-form solvers (see `body_state`), by
    /// global index; grown on demand.
    body_states: Vec<body_state::BodyState>,
    changed_since_init: Vec<usize>,
    last_moved_bodies: Vec<usize>,
    /// The constraints that were unmet when the last solve failed.
    failed: Vec<usize>,
    host_id: u32,
    first_dimension_support: bool,
    collision_detection: bool,
    external_profile_rigid: bool,
    journaling: bool,
    journal_sink: Option<String>,
    /// Typed records with complete call arguments and object identities.
    transcript: Vec<JournalRecord>,
    version: String,
    infers_constraints: bool,
    interruptible: bool,
    overconstraint_check: bool,
    created_at: Option<std::time::SystemTime>,
    solve_order: Vec<usize>,
    /// Internal helper bodies of compound constraints, after the user bodies in the solve.
    helpers: Vec<compound::Helper>,
    /// The group constraints (circular point patterns), by group id.
    patterns: Vec<groups::CircularPattern>,
    /// The rectangular point patterns, by group id.
    rect_patterns: Vec<groups::RectPattern>,
    /// Every group in creation order (the order they are built in).
    group_order: Vec<groups::GroupRef>,
    /// What the preparation pass built for each constraint, by handle id.
    prepared: HashMap<usize, compound::Prepared>,
    /// The attach order of each user constraint, by handle id.
    seqs: HashMap<usize, u64>,
    next_seq: u64,
    /// The key the next helper body gets (keys are never reused).
    next_helper_key: usize,
    /// The creation order of each user body (shared with the helpers' `born`).
    body_births: Vec<u64>,
    /// The creation stamp the next user or helper body gets.
    next_birth: u64,
    /// The id the next nested compound gets (above every handle id).
    next_sub_id: usize,
    /// The line-line distances created with a value below the linear tolerance.
    zero_lines: std::collections::HashSet<usize>,
    /// The at-most and at-least distances: their mode and the value they bound, taken
    /// when the mode was set.
    modes: HashMap<usize, (DistanceMode, f64)>,
    /// The host's equation system of the dimension variables.
    equations: crate::equations::EquationSystem,
    /// The system's own equation system: the variables it creates for offsets.
    own_equations: crate::equations::EquationSystem,
    /// The dimension variable driving each distance, by handle id.
    dim_vars: std::collections::BTreeMap<usize, crate::constraints::DimVar>,
    /// The current solve carries the free variables (and the equations) of the host's
    /// equation system, and of the system's own.
    dims_in_solve: dimensions::PerSystem<bool>,
    /// The variables' values and constant flags from before the current solve.
    dims_saved: Option<dimensions::PerSystem<dimensions::Saved>>,
    /// The variable bounds of the current solve.
    dim_limits: Vec<dimensions::Limit>,
    /// The dimension variables in the order they first drove a constraint.
    dim_order: Vec<DimVar>,
    /// The reference distances of the current solve (see [`dimensions`]), by handle id.
    dim_reference: std::collections::BTreeSet<usize>,
    /// The geometry kind each body was given by [`Self::initialize`], by body index.
    body_kinds: HashMap<usize, body_kinds::BodyKind>,
    /// The precedence of each system constraint (and of each nested compound) as last
    /// set, by handle id (nested id).
    precedences: HashMap<usize, u8>,
    /// The precedence of each piece as last set, by its attach order.
    piece_precs: HashMap<u64, u8>,
    /// Kinds were given to the bodies (by [`Self::initialize`] or lazily); a later lazy
    /// pass does nothing.
    kinds_given: bool,
    /// The points on a line the build in progress marks (by attach order); the
    /// preparation pass moves them to the build's record.
    building_flagged: Vec<u64>,
    /// The symmetries of two points last built *held apart* (see the compound build).
    held_apart: std::collections::HashSet<usize>,
}

impl Default for ConstraintSystem {
    fn default() -> Self {
        Self::new()
    }
}

impl ConstraintSystem {
    /// An empty 2D system.
    #[must_use]
    pub fn new() -> Self {
        Self {
            bodies: Vec::new(),
            radii: Vec::new(),
            radius_variable: Vec::new(),
            radius_link: Vec::new(),
            aux: Vec::new(),
            least_motion_active: false,
            constraints: Vec::new(),
            tol: Tolerances::default(),
            next_handle: 0,
            next_body: 0,
            groups: Vec::new(),
            next_group: 0,
            globalized: false,
            solve_count: 0,
            solve_mode: 0,
            descent: false,
            positioned: Vec::new(),
            solved_externally: Vec::new(),
            quick_solve_armed: false,
            body_states: Vec::new(),
            changed_since_init: Vec::new(),
            last_moved_bodies: Vec::new(),
            failed: Vec::new(),
            host_id: 0,
            first_dimension_support: false,
            collision_detection: false,
            external_profile_rigid: false,
            journaling: false,
            journal_sink: None,
            transcript: Vec::new(),
            // The crate reports its own package version as the solver version.
            version: env!("CARGO_PKG_VERSION").to_string(),
            infers_constraints: false,
            interruptible: false,
            overconstraint_check: false,
            created_at: None,
            solve_order: Vec::new(),
            helpers: Vec::new(),
            patterns: Vec::new(),
            rect_patterns: Vec::new(),
            group_order: Vec::new(),
            prepared: HashMap::new(),
            seqs: HashMap::new(),
            next_seq: 0,
            next_helper_key: 0,
            body_births: Vec::new(),
            next_birth: 0,
            next_sub_id: compound::SUB_BASE,
            zero_lines: std::collections::HashSet::new(),
            modes: HashMap::new(),
            equations: crate::equations::EquationSystem::new(
                Tolerances::default().linear_tolerance(),
            ),
            own_equations: crate::equations::EquationSystem::new(
                Tolerances::default().linear_tolerance(),
            ),
            dim_vars: std::collections::BTreeMap::new(),
            dims_in_solve: dimensions::PerSystem::default(),
            dim_limits: Vec::new(),
            dim_order: Vec::new(),
            dims_saved: None,
            dim_reference: std::collections::BTreeSet::new(),
            body_kinds: HashMap::new(),
            precedences: HashMap::new(),
            piece_precs: HashMap::new(),
            kinds_given: false,
            building_flagged: Vec::new(),
            held_apart: std::collections::HashSet::new(),
        }
    }

    // ------------------------------------------------------------------ bodies

    /// Adds a body; returns its index. Its radius starts at 0 and fixed.
    pub fn add_body(&mut self, body: RigidBody) -> usize {
        let idx = self.bodies.len();
        self.bodies.push(body);
        self.radii.push(0.0);
        self.radius_variable.push(false);
        self.radius_link.push(None);
        self.positioned.push(false);
        self.solved_externally.push(false);
        self.body_births.push(self.next_birth);
        self.next_birth += 1;
        self.next_body += 1;
        idx
    }

    /// Sets a body's radius (for circle-bearing bodies, `EqualRadii` and tangency). A
    /// radius merged with others by an `EqualRadii` rewiring sets the shared value.
    pub fn set_radius(&mut self, body: usize, radius: f64) -> Result<(), SolverError> {
        if body >= self.radii.len() {
            return Err(SolverError::InvalidHandle);
        }
        let root = self.radius_root(body);
        self.radii[root] = radius;
        self.sync_linked_radii();
        Ok(())
    }

    /// A body's radius.
    #[must_use]
    pub fn radius(&self, body: usize) -> Option<f64> {
        self.radii.get(body).copied()
    }

    /// Makes a body's radius a variable (a variable-radius circle) or fixes it. A new
    /// variable starts at the current radius.
    pub fn set_radius_variable(&mut self, body: usize, variable: bool) -> Result<(), SolverError> {
        let slot = self
            .radius_variable
            .get_mut(body)
            .ok_or(SolverError::InvalidHandle)?;
        *slot = variable;
        Ok(())
    }

    /// Whether a body's radius is a variable.
    #[must_use]
    pub fn is_radius_variable(&self, body: usize) -> bool {
        self.radius_variable.get(body).copied().unwrap_or(false)
    }

    /// The body whose radius value `body` shares (itself when not merged).
    fn radius_root(&self, mut body: usize) -> usize {
        let mut guard = 0;
        while let Some(next) = self.radius_link[body] {
            body = next;
            guard += 1;
            if guard > self.radius_link.len() {
                break;
            }
        }
        body
    }

    /// Copies every shared radius value from its root.
    fn sync_linked_radii(&mut self) {
        for i in 0..self.radii.len() {
            let root = self.radius_root(i);
            self.radii[i] = self.radii[root];
        }
    }

    /// Rewires the radii for the `EqualRadii` constraints among `cons`, in order, before a
    /// solve: two variable radii merge (the first takes the second's value and the two
    /// share one value from then on); one variable radius takes the fixed one's value and
    /// becomes fixed; two fixed radii are left alone (the constraint is a pure check).
    fn rewire_equal_radii(&mut self, cons: &[Constraint2D]) {
        for c in cons {
            let Constraint2D::EqualRadii { geom } = c else {
                continue;
            };
            let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                continue;
            };
            if a >= self.radii.len() || b >= self.radii.len() {
                continue;
            }
            let (ra, rb) = (self.radius_root(a), self.radius_root(b));
            match (self.radius_variable[a], self.radius_variable[b]) {
                (true, true) => {
                    if ra != rb {
                        self.radius_link[ra] = Some(rb);
                    }
                    self.sync_linked_radii();
                }
                (true, false) => {
                    self.radii[ra] = self.radii[b];
                    self.sync_linked_radii();
                    self.radius_variable[a] = false;
                }
                (false, true) => {
                    self.radii[rb] = self.radii[a];
                    self.sync_linked_radii();
                    self.radius_variable[b] = false;
                }
                (false, false) => {}
            }
        }
    }

    /// Body access.
    #[must_use]
    pub fn body(&self, idx: usize) -> Option<&RigidBody> {
        self.bodies.get(idx)
    }

    /// Mutable body access (pose mutation outside the solver; not journaled).
    pub fn body_mut(&mut self, idx: usize) -> Option<&mut RigidBody> {
        self.bodies.get_mut(idx)
    }

    /// Number of bodies.
    #[must_use]
    pub fn body_count(&self) -> usize {
        self.bodies.len()
    }

    /// Grounds or frees a body (journaled).
    pub fn set_grounded(&mut self, body: usize, grounded: bool) -> Result<(), SolverError> {
        self.bodies
            .get_mut(body)
            .ok_or(SolverError::InvalidHandle)?
            .set_grounded(grounded);
        self.journal_call(
            "set_grounded",
            vec![JournalArg::Body(body), JournalArg::Flag(grounded)],
            vec![body],
            format!("set_grounded(body={body}, grounded={grounded})"),
        );
        Ok(())
    }

    /// Sets a body's DOF mode, replacing the previous value (journaled).
    pub fn set_dof_mode(&mut self, body: usize, mode: DofMode) -> Result<(), SolverError> {
        self.bodies
            .get_mut(body)
            .ok_or(SolverError::InvalidHandle)?
            .set_dof_mode(mode);
        self.journal_call(
            "set_dof_mode",
            vec![
                JournalArg::Body(body),
                JournalArg::Integer(i64::from(mode.0)),
            ],
            vec![body],
            format!("set_dof_mode(body={body}, mode={})", mode.0),
        );
        Ok(())
    }

    /// Sets a body's move preference (journaled); see
    /// [`KEEP_STILL`](crate::rigid::KEEP_STILL).
    pub fn set_move_preference(&mut self, body: usize, preference: i32) -> Result<(), SolverError> {
        self.bodies
            .get_mut(body)
            .ok_or(SolverError::InvalidHandle)?
            .move_preference = preference;
        self.journal_call(
            "set_move_preference",
            vec![
                JournalArg::Body(body),
                JournalArg::Integer(i64::from(preference)),
            ],
            vec![body],
            format!("set_move_preference(body={body}, preference={preference})"),
        );
        Ok(())
    }

    /// Removes a body's rotation freedom (journaled). Without a reference body the body's
    /// absolute rotation lock is set. With a reference body of this system a hidden
    /// angle-zero constraint ties the body's orientation to the reference's (skipped
    /// when that lock already exists). A reference that is not a body of this system
    /// does nothing.
    pub fn lock_rotation(
        &mut self,
        body: usize,
        reference: Option<usize>,
    ) -> Result<(), SolverError> {
        if body >= self.bodies.len() {
            return Err(SolverError::InvalidHandle);
        }
        self.journal_call(
            "lock_rotation",
            vec![
                JournalArg::Body(body),
                reference.map_or(JournalArg::Null, JournalArg::Body),
            ],
            vec![body],
            format!("lock_rotation(body={body}, reference={reference:?})"),
        );
        match reference {
            None => self.bodies[body].lock_rotation(),
            Some(r) if r < self.bodies.len() && r != body => {
                let lock = Constraint2D::angle(
                    BodyPair {
                        body_a: Some(r),
                        body_b: Some(body),
                    },
                    Local::dir(1.0, 0.0),
                    Local::dir(1.0, 0.0),
                    0,
                    0.0,
                    0,
                );
                self.add_hidden_lock(lock);
            }
            Some(_) => {}
        }
        Ok(())
    }

    /// Removes a body's translation freedom relative to a reference body (journaled): a
    /// hidden coincidence of the two body origins, so the next solve snaps the body's
    /// origin onto the reference's (skipped when that lock already exists). Without a
    /// reference, or with a reference that is not a body of this system, nothing changes.
    pub fn lock_translation(
        &mut self,
        body: usize,
        reference: Option<usize>,
    ) -> Result<(), SolverError> {
        if body >= self.bodies.len() {
            return Err(SolverError::InvalidHandle);
        }
        self.journal_call(
            "lock_translation",
            vec![
                JournalArg::Body(body),
                reference.map_or(JournalArg::Null, JournalArg::Body),
            ],
            vec![body],
            format!("lock_translation(body={body}, reference={reference:?})"),
        );
        if let Some(r) = reference
            && r < self.bodies.len()
            && r != body
        {
            let lock = Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(r),
                    body_b: Some(body),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            };
            self.add_hidden_lock(lock);
        }
        Ok(())
    }

    /// Adds a hidden lock constraint unless an equal hidden lock already exists.
    fn add_hidden_lock(&mut self, lock: Constraint2D) {
        let same_kind_and_pair =
            |c: &Constraint2D| c.kind_name() == lock.kind_name() && c.geom() == lock.geom();
        if self
            .constraints
            .iter()
            .any(|(h, c)| h.hidden && same_kind_and_pair(c))
        {
            return;
        }
        let id = self.next_handle;
        self.next_handle += 1;
        let mut h = Self::new_handle(id, &lock);
        h.hidden = true;
        self.constraints.push((h, lock));
    }

    /// Puts back a body's DOF mode saved by [`RigidBody::save_pose`] (journaled). False
    /// when nothing was saved. Lock constraints and the rotation lock flag stay.
    pub fn restore_saved_dof(&mut self, body: usize) -> Result<bool, SolverError> {
        let restored = self
            .bodies
            .get_mut(body)
            .ok_or(SolverError::InvalidHandle)?
            .restore_saved_dof();
        self.journal_call(
            "restore_saved_dof",
            vec![JournalArg::Body(body)],
            vec![body],
            format!("restore_saved_dof(body={body})"),
        );
        Ok(restored)
    }

    /// Removes a body and every constraint that touches it, then renumbers
    /// the body indices of the surviving constraints so they still address the right bodies.
    ///
    /// Handle geometry metadata is rebuilt from the remapped constraint (never left
    /// pointing at the deleted body), and the cached body-index collections (`groups`) are
    /// remapped in the same operation.
    ///
    /// Every other body-indexed collection follows the renumbering in the same
    /// operation — the armed quick-solve change set, the reported changed geometries, the
    /// prioritized-drag solve order and the radius links drop the deleted body and shift
    /// the survivors, so a pending quick solve or change report cannot address the wrong
    /// body; a stored parametric dependency pointing at the deleted body is invalidated (a
    /// dependency on a body that no longer exists cannot be remapped to anything).
    pub fn remove_body(&mut self, body: usize) -> Result<(), SolverError> {
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        let removed_handles: Vec<usize> = self
            .constraints
            .iter()
            .filter(|(_, c)| c.bodies().contains(&body))
            .map(|(h, _)| h.id)
            .collect();
        self.constraints
            .retain(|(_, c)| !c.bodies().contains(&body));
        self.failed.retain(|id| !removed_handles.contains(id));
        for &id in &removed_handles {
            self.drop_compound(id);
            self.seqs.remove(&id);
        }
        // The pieces of the surviving compounds name user bodies by index too.
        for prep in self.prepared.values_mut() {
            for (_, piece) in &mut prep.pieces {
                piece.map_bodies(|i| {
                    if i > body && i < compound::HELPER_BASE {
                        i - 1
                    } else {
                        i
                    }
                });
            }
        }
        // A radius merged into the removed body's keeps the shared value as its own.
        let root = self.radius_root(body);
        for i in 0..self.radius_link.len() {
            if self.radius_link[i] == Some(body) {
                self.radius_link[i] = None;
                if root != body {
                    self.radius_link[i] = Some(root);
                }
            }
        }
        self.bodies.remove(body);
        self.radii.remove(body);
        self.radius_variable.remove(body);
        self.radius_link.remove(body);
        self.positioned.remove(body);
        self.solved_externally.remove(body);
        self.body_births.remove(body);
        for link in self.radius_link.iter_mut() {
            match *link {
                Some(l) if l == body => *link = None,
                Some(l) if l > body => *link = Some(l - 1),
                _ => {}
            }
        }
        // Constraint geom indices refer to bodies by index, so removing one shifts every
        // index above it down by one — remap the surviving constraints, then rebuild the
        // handle metadata from the remapped constraint so it can never reference the
        // deleted body.
        for (h, c) in &mut self.constraints {
            remap_body_indices(c, body, |i| if i > body { i - 1 } else { i });
            let g = c.geom();
            h.body_a = g.body_a;
            h.body_b = g.body_b;
        }
        // A group left empty by the deletion keeps its slot (empty membership is a
        // legal group state — `add_group(vec![])` makes one directly); dropping the
        // slot would shift every surviving group id.
        for group in self.groups.iter_mut().flatten() {
            shift_out(&mut group.bodies, body);
        }
        // The remaining body-indexed state shifts with the renumbering.
        shift_out(&mut self.changed_since_init, body);
        shift_out(&mut self.last_moved_bodies, body);
        shift_out(&mut self.solve_order, body);
        for b in &mut self.bodies {
            for dep in [&mut b.dependency_a, &mut b.dependency_b] {
                match *dep {
                    Some(d) if d == body => *dep = None,
                    Some(d) if d > body => *dep = Some(d - 1),
                    _ => {}
                }
            }
        }
        // Mutations are journaled — typed record with the object identity.
        self.journal_call(
            "remove_body",
            vec![JournalArg::Body(body)],
            vec![body],
            format!("remove_body(body={body})"),
        );
        Ok(())
    }

    /// Records that body `body` depends on body `on` (journaled): the dependency is
    /// stored on both bodies (the dependent names `on`, and `on` names the dependent in
    /// its second slot). A body naming itself is ignored.
    pub fn add_dependency(&mut self, body: usize, on: usize) -> Result<(), SolverError> {
        if body >= self.bodies.len() || on >= self.bodies.len() {
            return Err(SolverError::InvalidHandle);
        }
        self.journal_call(
            "add_dependency",
            vec![JournalArg::Body(body), JournalArg::Body(on)],
            vec![body, on],
            format!("add_dependency(body={body}, on={on})"),
        );
        if body == on {
            return Ok(());
        }
        self.bodies[body].dependency_a = Some(on);
        self.bodies[on].dependency_b = Some(body);
        Ok(())
    }

    /// Whether `body` depends on `on`, directly or through a chain of dependencies
    /// (cycle-safe).
    #[must_use]
    pub fn depends_on(&self, body: usize, on: usize) -> bool {
        let mut seen = vec![false; self.bodies.len()];
        let mut stack = vec![body];
        while let Some(b) = stack.pop() {
            if b >= self.bodies.len() || seen[b] {
                continue;
            }
            seen[b] = true;
            if let Some(d) = self.bodies[b].dependency_a {
                if d == on {
                    return true;
                }
                stack.push(d);
            }
        }
        false
    }

    // ------------------------------------------------------------- constraints

    fn new_handle(id: usize, c: &Constraint2D) -> ConstraintHandle {
        let g = c.geom();
        ConstraintHandle {
            id,
            status: ConstraintStatus::NotSolved,
            value_changed: false,
            sense: false,
            active: true,
            bias_a: 1.0,
            bias_b: 1.0,
            body_a: g.body_a,
            body_b: g.body_b,
            hidden: false,
            allow_redundant: false,
            priority: 0,
        }
    }

    /// Constraint creation: adds a constraint, returns its handle. A new handle starts
    /// [`ConstraintStatus::NotSolved`].
    ///
    /// Operands are validated at insertion — a missing geometry-pair operand or an
    /// out-of-range body index would otherwise panic residual evaluation later. The error
    /// variant is `InvalidHandle`.
    ///
    /// An offset of two circles gets a new variable of the system's own equation system
    /// holding its value (see [`Self::add_partnered_offset`] for one sharing a partner's).
    pub fn add_constraint(&mut self, c: Constraint2D) -> Result<ConstraintHandle, SolverError> {
        self.insert_constraint(c, None)
    }

    /// Adds offset `c` (an [`Constraint2D::OffsetCircles`]) sharing the dimension
    /// variable of constraint `partner`, so the offsets keep one distance.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for another constraint, invalid operands, or a
    /// partner no dimension variable drives.
    pub fn add_partnered_offset(
        &mut self,
        c: Constraint2D,
        partner: usize,
    ) -> Result<ConstraintHandle, SolverError> {
        if !matches!(c, Constraint2D::OffsetCircles { .. }) || !self.dim_vars.contains_key(&partner)
        {
            return Err(SolverError::InvalidHandle);
        }
        self.insert_constraint(c, Some(partner))
    }

    fn insert_constraint(
        &mut self,
        c: Constraint2D,
        partner: Option<usize>,
    ) -> Result<ConstraintHandle, SolverError> {
        let n = self.bodies.len();
        // Every body the constraint evaluates against must exist.
        if !c.bodies().iter().all(|&i| i < n) {
            return Err(SolverError::InvalidHandle);
        }
        // Every variant except PointLineDistance evaluates its geometry pair, so both entries must
        // be present (PointLineDistance evaluates its explicit body fields, which the range check
        // above covers; its stored pair is metadata).
        if !matches!(c, Constraint2D::PointLineDistance { .. }) && !c.pair_operands_present() {
            return Err(SolverError::InvalidHandle);
        }
        // The optional metadata indices are validated too. A PointLineDistance stores its
        // geom pair as metadata nothing evaluates, so it may legitimately carry `None` —
        // but a PRESENT index outside the body range is invalid state: it would flow into
        // the handle metadata and only fail much later (or silently, if a future path
        // starts consuming it). Fail closed at insertion like every other index.
        if let Constraint2D::PointLineDistance { geom, .. } = &c {
            let in_range = |i: Option<usize>| i.is_none_or(|i| i < n);
            if !in_range(geom.body_a) || !in_range(geom.body_b) {
                return Err(SolverError::InvalidHandle);
            }
        }
        let id = self.next_handle;
        self.next_handle += 1;
        let h = Self::new_handle(id, &c);
        let kind = c.kind_name();
        // The record carries the handle identity AND the complete construction
        // arguments (variant, every body operand, target value, signed flag), so two
        // different creations never produce identical records.
        let mut args = constraint_journal_args(&c);
        args.insert(0, JournalArg::Handle(id));
        let affected = sorted_unique(c.bodies());
        self.journal_call(
            "add_constraint",
            args,
            affected,
            format!("add_constraint(handle={id}): {kind}"),
        );
        self.next_seq += 1;
        self.seqs.insert(id, self.next_seq);
        let mut c = c;
        if let Constraint2D::SignedCircleDistance { geom, sqrt, .. } = &mut c {
            // Each circle's square-root variable starts at the root of its radius.
            for (slot, body) in sqrt.iter_mut().zip([geom.body_a, geom.body_b]) {
                *slot = self.aux.len();
                let r = body.map_or(0.0, |b| self.radii[b]);
                self.aux.push(r.abs().sqrt());
            }
        }
        if let Constraint2D::PointOnEllipse {
            geom,
            point,
            ellipse,
            param,
            ..
        } = &mut c
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
        {
            // The parameter starts at the point closest to the point, searching from zero.
            let st = self.state();
            let q = st.ctx().pose(a).point(*point);
            let local = st.ctx().pose(b).inverse_point(q);
            *param = self.aux.len();
            self.aux.push(ellipse.closest_param(local, 0.0));
        }
        if let Constraint2D::PointOnPolyline {
            polyline,
            param,
            bias,
            ..
        } = &mut c
        {
            // The parameter starts at the point closest to the bias point, or at zero.
            *param = self.aux.len();
            let t = bias.map_or(0.0, |b| {
                polyline.closest_param(crate::geom::V2::new(b.x, b.y))
            });
            self.aux.push(t);
        }
        if let Constraint2D::PointOnBSpline {
            curve,
            param,
            bias,
            fixed,
            ..
        } = &mut c
        {
            // A pinned parameter sits at its fraction of the range; a free one starts at
            // the curve point closest to the bias point.
            *param = self.aux.len();
            let (lo, hi) = curve.range();
            let t = match fixed {
                Some(f) => (1.0 - *f) * lo + hi * *f,
                None => curve.closest_param(
                    crate::geom::V2::new(bias.x, bias.y),
                    0.0,
                    self.tol.linear_tolerance(),
                ),
            };
            self.aux.push(t);
        }
        if let Constraint2D::PerpendicularLineBSpline {
            curve,
            param,
            bias,
            fixed,
            ..
        } = &mut c
        {
            // As for a point on a B-spline.
            *param = self.aux.len();
            let (lo, hi) = curve.range();
            let t = match fixed {
                Some(f) => (1.0 - *f) * lo + hi * *f,
                None => curve.closest_param(
                    crate::geom::V2::new(bias.x, bias.y),
                    0.0,
                    self.tol.linear_tolerance(),
                ),
            };
            self.aux.push(t);
        }
        if let Constraint2D::TangentLineBSpline {
            geom,
            line1,
            line2,
            curve,
            aux,
            bias,
            foot,
            end_bias,
        } = &mut c
            && let Some(lb) = geom.body_a
            && lb < self.bodies.len()
        {
            // The line's point is the foot of the bias point on the world line, kept on the
            // line's body; the parameter starts at the curve point closest to the bias point.
            let lin = self.tol.linear_tolerance();
            let a = self.world_point(lb, *line1);
            let b = self.world_point(lb, *line2);
            let d = b.minus(a);
            let len2 = d.dot(d);
            let q = crate::geom::V2::new(bias.x, bias.y);
            let f = if len2 > 0.0 {
                a.plus(d.scale(q.minus(a).dot(d) / len2))
            } else {
                a
            };
            *foot = compound::to_local(self.pose_of(lb), f);
            // At an end the parameter and the scale are never read.
            let t = if end_bias.is_some() {
                curve.range().0
            } else {
                curve.closest_param(q, 0.0, lin)
            };
            // The tangent scale: ±1/|C'| at the parameter, negative against the line.
            let mut scale = 1.0;
            if end_bias.is_none()
                && let Some(cb) = geom.body_b
                && cb < self.bodies.len()
            {
                let (lo, hi) = curve.range();
                let d1 = curve.eval(t.clamp(lo, hi), lin)[1];
                let o = self.world_point(cb, Local::pt(0.0, 0.0));
                let w = self.world_point(cb, Local::pt(d1.x, d1.y)).minus(o);
                let len = w.len();
                if len > 1e-9 {
                    scale = 1.0 / len;
                }
                if d.dot(w) < 0.0 {
                    scale = -scale;
                }
            }
            *aux = [self.aux.len(), self.aux.len() + 1, self.aux.len() + 2];
            self.aux.push(t);
            self.aux.push(scale);
            self.aux.push(0.0);
        }
        if let Constraint2D::PointOnCurve {
            curve,
            param,
            bias,
            fixed,
            ..
        }
        | Constraint2D::PerpendicularLineCurve {
            curve,
            param,
            bias,
            fixed,
            ..
        }
        | Constraint2D::TangentLineCurve {
            curve,
            param,
            bias,
            fixed,
            ..
        } = &mut c
        {
            // A pinned parameter takes its value; a free one starts at the curve's closest
            // point to the bias point.
            *param = self.aux.len();
            let t = fixed
                .unwrap_or_else(|| curve.closest_param(crate::geom::V2::new(bias.x, bias.y), 0.0));
            self.aux.push(t);
        }
        if let Constraint2D::PerpendicularLineEllipse { aux, .. }
        | Constraint2D::TangentLineEllipse { aux, .. } = &mut c
        {
            // The parameter and the normal's factor; the re-snap before each solve sets
            // both.
            for slot in aux.iter_mut() {
                *slot = self.aux.len();
                self.aux.push(0.0);
            }
        }
        if let Constraint2D::PerpendicularLineEllipse { aux, .. } = &c
            && let Some(t) = self.perpendicular_ellipse_param(&c)
        {
            // At creation only the parameter is placed.
            self.aux[aux[0]] = t;
        }
        if let Constraint2D::TangentLineEllipse { aux, .. } = &c
            && let Some(t) = self.tangent_ellipse_start(&c)
        {
            self.aux[aux[0]] = t;
        }
        if let Constraint2D::TangentCircleEllipse {
            ellipse,
            bias,
            anchor,
            aux,
            ..
        } = &mut c
        {
            // The parameter starts at the ellipse point closest to the bias point; the
            // tangent point's anchor is set at the first solve.
            *anchor = None;
            aux[0] = self.aux.len();
            self.aux
                .push(ellipse.closest_param(crate::geom::V2::new(bias.x, bias.y), 0.0));
        }
        if let Constraint2D::TangentEllipses {
            ellipse1,
            ellipse2,
            bias1,
            bias2,
            aux,
            ..
        } = &mut c
        {
            // Each parameter starts at its ellipse's point closest to its bias point,
            // then both go to the ellipses' nearest points; the factor starts at zero.
            let t1 = ellipse1.closest_param(crate::geom::V2::new(bias1.x, bias1.y), 0.0);
            let t2 = ellipse2.closest_param(crate::geom::V2::new(bias2.x, bias2.y), 0.0);
            for (slot, v) in aux.iter_mut().zip([t1, t2, 0.0]) {
                *slot = self.aux.len();
                self.aux.push(v);
            }
        }
        if let Constraint2D::TangentEllipses { .. } = &c {
            self.tangent_ellipses_start(&c);
        }
        // Host-curve tangencies: each parameter starts at its curve's point closest to its
        // bias point; a tangent factor starts at zero.
        let v2 = |l: &Local| crate::geom::V2::new(l.x, l.y);
        let starts: Option<Vec<f64>> = match &c {
            Constraint2D::TangentCurves {
                curve1,
                curve2,
                bias1,
                bias2,
                ..
            } => Some(vec![
                curve1.closest_param(v2(bias1), 0.0),
                curve2.closest_param(v2(bias2), 0.0),
                0.0,
            ]),
            Constraint2D::TangentCircleCurve { curve, bias, .. } => {
                Some(vec![curve.closest_param(v2(bias), 0.0)])
            }
            Constraint2D::TangentEllipseCurve {
                ellipse,
                curve,
                bias,
                ..
            } => Some(vec![
                ellipse.closest_param(v2(bias), 0.0),
                curve.closest_param(v2(bias), 0.0),
                0.0,
            ]),
            _ => None,
        };
        if let Some(starts) = starts {
            let ids: Vec<usize> = (0..starts.len()).map(|i| self.aux.len() + i).collect();
            self.aux.extend(starts);
            match &mut c {
                Constraint2D::TangentCurves { aux, .. }
                | Constraint2D::TangentEllipseCurve { aux, .. } => {
                    aux.copy_from_slice(&ids);
                }
                Constraint2D::TangentCircleCurve { aux, .. } => aux.copy_from_slice(&ids),
                _ => {}
            }
        }
        if let Constraint2D::LineLineDistance { value, .. } = &c
            && value.abs() < self.tol.linear_tolerance()
        {
            self.zero_lines.insert(id);
        }
        if let Constraint2D::OffsetCircles { value, .. } = &c {
            self.attach_offset_variable(id, *value, partner)?;
        }
        self.build_at_creation(id, &c);
        self.constraints.push((h.clone(), c.clone()));
        if let Some(r) = self.resolved(&c) {
            self.shared_point(edges::PrecKey::Id(id), &r);
        }
        Ok(h)
    }

    /// Deletes a constraint by handle id.
    pub fn remove_constraint(&mut self, handle: usize) -> Result<(), SolverError> {
        let affected = self
            .constraint(handle)
            .map(|c| sorted_unique(c.bodies()))
            .unwrap_or_default();
        let before = self.constraints.len();
        self.constraints.retain(|(h, _)| h.id != handle);
        if self.constraints.len() == before {
            return Err(SolverError::InvalidHandle);
        }
        self.failed.retain(|&id| id != handle);
        self.drop_compound(handle);
        self.seqs.remove(&handle);
        self.modes.remove(&handle);
        self.dim_vars.remove(&handle);
        self.journal_call(
            "remove_constraint",
            vec![JournalArg::Handle(handle)],
            affected,
            format!("remove_constraint(handle={handle})"),
        );
        Ok(())
    }

    /// Constraint handle by id.
    #[must_use]
    pub fn handle(&self, id: usize) -> Option<&ConstraintHandle> {
        self.constraints
            .iter()
            .find(|(h, _)| h.id == id)
            .map(|(h, _)| h)
    }

    /// The constraint behind a handle id.
    #[must_use]
    pub fn constraint(&self, id: usize) -> Option<&Constraint2D> {
        self.constraints
            .iter()
            .find(|(h, _)| h.id == id)
            .map(|(_, c)| c)
    }

    /// Every constraint handle, in creation order (hidden locks included).
    pub fn handles(&self) -> impl Iterator<Item = &ConstraintHandle> {
        self.constraints.iter().map(|(h, _)| h)
    }

    fn handle_mut(&mut self, id: usize) -> Result<&mut ConstraintHandle, SolverError> {
        self.constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .map(|(h, _)| h)
            .ok_or(SolverError::InvalidHandle)
    }

    /// Activates or deactivates a constraint; deactivating does not delete it and does
    /// not change its status.
    pub fn set_handle_active(&mut self, id: usize, active: bool) -> Result<(), SolverError> {
        self.handle_mut(id)?.active = active;
        self.journal_call(
            "set_handle_active",
            vec![JournalArg::Handle(id), JournalArg::Flag(active)],
            Vec::new(),
            format!("set_handle_active(handle={id}, active={active})"),
        );
        Ok(())
    }

    /// Sets a constraint's stored status (journaled).
    pub fn set_status(&mut self, id: usize, status: ConstraintStatus) -> Result<(), SolverError> {
        self.handle_mut(id)?.status = status;
        self.journal_call(
            "set_status",
            vec![
                JournalArg::Handle(id),
                JournalArg::Integer(i64::from(status.as_i32())),
            ],
            Vec::new(),
            format!("set_status(handle={id}, status={})", status.as_i32()),
        );
        Ok(())
    }

    /// Sets a constraint's relaxation priority, clamped to 0–8 (journaled).
    pub fn set_priority(&mut self, id: usize, priority: u8) -> Result<(), SolverError> {
        let priority = priority.min(8);
        self.handle_mut(id)?.priority = priority;
        self.journal_call(
            "set_priority",
            vec![
                JournalArg::Handle(id),
                JournalArg::Integer(i64::from(priority)),
            ],
            Vec::new(),
            format!("set_priority(handle={id}, priority={priority})"),
        );
        Ok(())
    }

    /// Marks a constraint as allowed to be redundant (journaled): the redundancy check
    /// then records it as solved instead of redundant.
    pub fn set_allow_redundant(&mut self, id: usize, allow: bool) -> Result<(), SolverError> {
        self.handle_mut(id)?.allow_redundant = allow;
        self.journal_call(
            "set_allow_redundant",
            vec![JournalArg::Handle(id), JournalArg::Flag(allow)],
            Vec::new(),
            format!("set_allow_redundant(handle={id}, allow={allow})"),
        );
        Ok(())
    }

    /// Sets a constraint's target value in place.
    pub fn set_value(&mut self, id: usize, value: f64) -> Result<(), SolverError> {
        let (h, c) = self
            .constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .ok_or(SolverError::InvalidHandle)?;
        if let Some(v) = c.value_mut() {
            *v = value;
        }
        h.value_changed = true;
        self.after_value_change(id);
        self.journal_call(
            "set_value",
            vec![JournalArg::Handle(id), JournalArg::Number(value)],
            Vec::new(),
            format!("set_value(handle={id}): value={value}"),
        );
        Ok(())
    }

    /// The target value of a value-carrying constraint (distance or angle): the value of
    /// its dimension variable when one drives it.
    #[must_use]
    pub fn value(&self, id: usize) -> Option<f64> {
        let stored = self.constraint(id)?.value();
        match self.dim_vars.get(&id) {
            Some(&v) => Some(self.dim_value(v)),
            None => stored,
        }
    }

    /// Flips the sign convention of a value constraint.
    pub fn set_sense(&mut self, id: usize, sense: bool) -> Result<(), SolverError> {
        let (h, c) = self
            .constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .ok_or(SolverError::InvalidHandle)?;
        if let Constraint2D::PointPointDistance { signed, .. } = c {
            *signed = sense;
        }
        h.sense = sense;
        self.journal_call(
            "set_sense",
            vec![JournalArg::Handle(id), JournalArg::Flag(sense)],
            Vec::new(),
            format!("set_sense(handle={id}, sense={sense})"),
        );
        Ok(())
    }

    /// Makes an unsigned point-point or point-line distance an at-most or at-least
    /// distance (or an equal one again). The bound is the constraint's value at this call:
    /// a later [`Self::set_value`] does not move it. While the mode is set the distance is
    /// solved through its one-sided row ([`Constraint2D::PointPointLimit`],
    /// [`Constraint2D::PointLineLimit`]) instead of its pieces, and it is met while the
    /// bound holds. An at-most distance whose value is zero is turned into an equal
    /// distance at the next solve. Any other constraint is an [`SolverError::InvalidHandle`].
    pub fn set_distance_mode(&mut self, id: usize, mode: DistanceMode) -> Result<(), SolverError> {
        let value = match self.constraint(id) {
            Some(Constraint2D::PointPointDistance {
                value,
                signed: false,
                ..
            })
            | Some(Constraint2D::PointLineDistance { value, .. }) => *value,
            _ => return Err(SolverError::InvalidHandle),
        };
        if mode == DistanceMode::Equal {
            self.modes.remove(&id);
        } else {
            self.modes.insert(id, (mode, value));
        }
        self.journal_call(
            "set_distance_mode",
            vec![
                JournalArg::Handle(id),
                JournalArg::Number(mode as u8 as f64),
            ],
            Vec::new(),
            format!("set_distance_mode(handle={id}): {mode:?}"),
        );
        Ok(())
    }

    /// The mode of a distance ([`Self::set_distance_mode`]); [`DistanceMode::Equal`] for
    /// every other constraint.
    #[must_use]
    pub fn distance_mode(&self, id: usize) -> DistanceMode {
        self.modes.get(&id).map_or(DistanceMode::Equal, |m| m.0)
    }

    /// Sets the bias pair (weighting of the two geometries in the residual).
    pub fn set_bias(&mut self, id: usize, bias_a: f64, bias_b: f64) -> Result<(), SolverError> {
        let h = self.handle_mut(id)?;
        h.bias_a = bias_a;
        h.bias_b = bias_b;
        self.journal_call(
            "set_bias",
            vec![
                JournalArg::Handle(id),
                JournalArg::Number(bias_a),
                JournalArg::Number(bias_b),
            ],
            Vec::new(),
            format!("set_bias(handle={id}, bias_a={bias_a}, bias_b={bias_b})"),
        );
        Ok(())
    }

    // ------------------------------------------------------------------- solve

    /// Sets the solve mode bits (see [`solve_mode`]); the least-motion solve replaces
    /// them for the duration of its call.
    pub fn set_solve_mode(&mut self, mode: u32) {
        self.solve_mode = mode;
    }

    /// The solve mode bits.
    #[must_use]
    pub fn solve_mode(&self) -> u32 {
        self.solve_mode
    }

    /// The success status the current solve mode reports.
    fn success_status(&self) -> ConstraintStatus {
        if self.solve_mode & solve_mode::WITH_ANALYSIS != 0 {
            ConstraintStatus::Solved
        } else {
            ConstraintStatus::SolvedWithoutAnalysis
        }
    }

    /// Full solve over every active constraint. A successful solve without
    /// analysis leaves active handles at [`ConstraintStatus::NotSolved`].
    /// With analysis, or on failure, active constraint handles
    /// carry the outcome: met constraints become [`ConstraintStatus::Solved`] (a
    /// redundant one stays [`ConstraintStatus::Redundant`]), unmet ones
    /// [`ConstraintStatus::Inconsistent`]. A failed solve leaves every body at its pose
    /// from before the solve and records the unmet constraints
    /// ([`Self::rejected_constraints`]). Group members held in global frames go back to
    /// their local frames at the end.
    pub fn solve(&mut self) -> Result<SolveReport, SolverError> {
        self.begin("solve", Vec::new(), "solve".to_string());
        self.solve_count += 1;
        self.prepare();
        let before = self.poses();
        let cons = self.active_solve_list();
        self.positioned.iter_mut().for_each(|p| *p = false);
        let result = self
            .pre_solve_check()
            .and_then(|()| self.do_solve(&cons, None, None));
        self.finish_dimensions(result.is_ok());
        if result.is_ok() {
            for i in 0..self.bodies.len() {
                self.positioned[i] = !self.bodies[i].grounded;
            }
        }
        if result
            .as_ref()
            .is_ok_and(|r| r.status == ConstraintStatus::SolvedWithoutAnalysis)
        {
            for (handle, _) in &mut self.constraints {
                if handle.active {
                    handle.status = ConstraintStatus::NotSolved;
                }
            }
        } else {
            self.update_handle_statuses();
        }
        self.record_failed(result.is_err());
        self.track_changes(&before);
        self.localize_after_solve();
        self.end("solve", status_of(&result));
        result
    }

    /// One-body solve: only `body` moves; every other body stays where it is.
    ///
    /// Fails with [`SolverError::DependencyUnsolved`] (nothing moves) when the body
    /// depends on a body that is not solved yet: one that is neither grounded, nor
    /// positioned by an earlier solve, nor solved by an earlier one-body solve. A body
    /// whose move preference is [`KEEP_STILL`](crate::rigid::KEEP_STILL) never counts as
    /// solved. The active constraints touching the body are applied in ascending order of
    /// their kind's placement priority ([`Constraint2D::placement_priority`]), ties in
    /// creation order, each step keeping the constraints already applied; constraints to
    /// bodies that depend on it never position it. Success reports
    /// [`ConstraintStatus::SolvedExternally`] and marks the body solved. A failure leaves
    /// the body where it was; with the [`solve_mode::CONTINUE_PAST_INCONSISTENT`] bit the
    /// body still counts as solved and the failure is [`SolverError::BodyNotPlaced`].
    pub fn solve_body(&mut self, body: usize) -> Result<SolveReport, SolverError> {
        self.begin(
            "solve_body",
            vec![JournalArg::Body(body)],
            format!("solve_body(body={body})"),
        );
        let result = self.solve_body_inner(body);
        self.finish_dimensions(result.is_ok());
        self.end("solve_body", status_of(&result));
        result
    }

    fn solve_body_inner(&mut self, body: usize) -> Result<SolveReport, SolverError> {
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        if let Some(dep) = self.bodies[body].dependency_a
            && dep < self.bodies.len()
            && !self.body_is_solved(dep)
        {
            return Err(SolverError::DependencyUnsolved);
        }
        self.solve_count += 1;
        self.prepare();
        let before = self.poses();
        let mut placing: Vec<(usize, Constraint2D)> = self
            .active_iter(&[])
            .filter(|(_, c)| c.bodies().contains(&body))
            .filter(|(_, c)| {
                !c.bodies()
                    .iter()
                    .any(|&other| other != body && self.depends_on(other, body))
            })
            .map(|(h, c)| (h.id, c.clone()))
            .collect();
        placing.sort_by_key(|(_, c)| c.placement_priority());
        let mut report = SolveReport {
            iterations: 0,
            converged: true,
            final_residual: 0.0,
            attempts: 0,
            status: ConstraintStatus::SolvedExternally,
        };
        for k in 1..=placing.len() {
            let list = self.expand(placing[..k].iter().map(|(id, c)| (*id, c)));
            match self.newton_solve_with(&list, Some(&[body]), None) {
                Ok(r) => {
                    report.iterations += r.iterations;
                    report.attempts += r.attempts;
                    report.final_residual = r.final_residual;
                }
                Err(e) => {
                    self.restore_poses(&before);
                    self.track_changes(&before);
                    if matches!(e, SolverError::Inconsistent { .. })
                        && self.solve_mode & solve_mode::CONTINUE_PAST_INCONSISTENT != 0
                    {
                        self.mark_solved(body);
                        return Err(SolverError::BodyNotPlaced);
                    }
                    return Err(e);
                }
            }
        }
        self.mark_solved(body);
        self.track_changes(&before);
        Ok(report)
    }

    fn mark_solved(&mut self, body: usize) {
        self.positioned[body] = true;
        self.solved_externally[body] = true;
    }

    /// Whether a body counts as solved for the one-body solve: grounded, solved by an
    /// earlier one-body solve, or positioned by the last solve — unless its move
    /// preference asks to keep it still.
    fn body_is_solved(&self, body: usize) -> bool {
        let b = &self.bodies[body];
        if b.keeps_still() {
            return false;
        }
        b.grounded || self.solved_externally[body] || self.positioned[body]
    }

    /// Arms the incremental solve and records the changed set. A body counts as changed
    /// when its current pose differs from the snapshot remembered by
    /// [`RigidBody::save_pose`]; bodies without a snapshot never count as changed.
    pub fn arm_quick_solve(&mut self) {
        self.begin("arm_quick_solve", Vec::new(), "arm_quick_solve".to_string());
        self.quick_solve_armed = true;
        self.changed_since_init.clear();
        for (i, b) in self.bodies.iter().enumerate() {
            if b.externally_driven || b.grounded {
                continue;
            }
            if let Some((x, y, a)) = b.saved_pose()
                && (b.x, b.y, b.angle) != (x, y, a)
            {
                self.changed_since_init.push(i);
            }
        }
        let status = self.success_status().as_i32();
        self.end("arm_quick_solve", status);
    }

    /// Incremental solve over the constraints touching the bodies changed since
    /// [`Self::arm_quick_solve`]. Fails with `NullSystem` when not armed.
    pub fn quick_solve(&mut self) -> Result<SolveReport, SolverError> {
        self.begin("quick_solve", Vec::new(), "quick_solve".to_string());
        let result = self.quick_solve_inner();
        self.finish_dimensions(result.is_ok());
        self.end("quick_solve", status_of(&result));
        result
    }

    fn quick_solve_inner(&mut self) -> Result<SolveReport, SolverError> {
        if !self.quick_solve_armed {
            return Err(SolverError::NullSystem);
        }
        self.solve_count += 1;
        let before = self.poses();
        let changed = self.changed_since_init.clone();
        self.prepare();
        let subset = self.expand(
            self.active_iter(&[])
                .filter(|(_, c)| c.bodies().iter().any(|g| changed.contains(g)))
                .map(|(h, c)| (h.id, c)),
        );
        let report = self.newton_solve_with(&subset, None, None)?;
        self.quick_solve_armed = false;
        self.changed_since_init.clear();
        self.track_changes(&before);
        Ok(report)
    }

    /// Dependency-ordered solve: the bodies are solved one at a time in body order. While
    /// a body is solved, every lower-numbered body that is not grounded is grounded for the
    /// moment, and constraints to higher-numbered bodies do not drive it, so an earlier
    /// body never moves for a later one. The temporary grounds are removed afterwards.
    /// Unmet constraints between a body and earlier bodies are marked
    /// [`ConstraintStatus::Inconsistent`], and the solve then reports
    /// [`SolverError::Inconsistent`] (the bodies keep the poses they reached).
    pub fn solve_by_dependencies(&mut self) -> Result<SolveReport, SolverError> {
        self.begin(
            "solve_by_dependencies",
            Vec::new(),
            "solve_by_dependencies".to_string(),
        );
        let result = self.solve_by_dependencies_inner();
        self.end("solve_by_dependencies", status_of(&result));
        result
    }

    fn solve_by_dependencies_inner(&mut self) -> Result<SolveReport, SolverError> {
        self.validate_poses(None)?;
        self.solve_count += 1;
        let before = self.poses();
        let order = self.dependency_order();
        let mut total = SolveReport {
            iterations: 0,
            converged: true,
            final_residual: 0.0,
            attempts: 0,
            status: self.success_status(),
        };
        let mut unmet: Vec<usize> = Vec::new();
        for (pos, &target) in order.iter().enumerate() {
            let b = &self.bodies[target];
            if b.grounded || b.externally_driven {
                continue;
            }
            let earlier: Vec<usize> = order[..pos].to_vec();
            let driving: Vec<(usize, Constraint2D)> = self
                .active_iter(&[])
                .filter(|(_, c)| {
                    let bs = c.bodies();
                    bs.contains(&target) && bs.iter().all(|i| *i == target || earlier.contains(i))
                })
                .map(|(h, c)| (h.id, c.clone()))
                .collect();
            let cons = self.expand(driving.iter().map(|(id, c)| (*id, c)));
            match self.newton_solve_with(&cons, Some(&[target]), None) {
                Ok(r) => {
                    total.iterations += r.iterations;
                    total.attempts += r.attempts;
                    total.final_residual = total.final_residual.max(r.final_residual);
                    self.positioned[target] = true;
                }
                Err(SolverError::Inconsistent { iterations }) => {
                    total.iterations += iterations;
                    for (id, c) in &driving {
                        if !self.handle_met(*id, c) {
                            unmet.push(*id);
                        }
                    }
                }
                Err(e) => return Err(e),
            }
        }
        for (h, _) in self.constraints.iter_mut() {
            if unmet.contains(&h.id) {
                h.status = ConstraintStatus::Inconsistent;
            }
        }
        self.track_changes(&before);
        if unmet.is_empty() {
            Ok(total)
        } else {
            Err(SolverError::Inconsistent {
                iterations: total.iterations,
            })
        }
    }

    /// The order [`Self::solve_by_dependencies`] solves the bodies in: body order, lowest
    /// number first.
    #[must_use]
    pub fn dependency_order(&self) -> Vec<usize> {
        (0..self.bodies.len()).collect()
    }

    /// Every body pose (with its rotation length) and every radius, in body order.
    fn poses(&self) -> Snapshot {
        Snapshot {
            poses: self
                .bodies
                .iter()
                .map(|b| (b.x, b.y, b.angle, b.norm))
                .collect(),
            radii: self.radii.clone(),
            helpers: self.helper_poses(),
            aux: self.aux.clone(),
        }
    }

    /// Puts every body pose and every radius back as `snap` holds them.
    fn restore_poses(&mut self, snap: &Snapshot) {
        for (b, &(x, y, a, n)) in self.bodies.iter_mut().zip(&snap.poses) {
            b.x = x;
            b.y = y;
            b.angle = a;
            b.norm = n;
        }
        for (r, &v) in self.radii.iter_mut().zip(&snap.radii) {
            *r = v;
        }
        for (a, &v) in self.aux.iter_mut().zip(&snap.aux) {
            *a = v;
        }
        self.restore_helper_poses(snap);
    }

    /// The journal form of the body poses: `(x, y, angle)` per body.
    fn pose_triples(&self) -> Vec<(f64, f64, f64)> {
        self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect()
    }

    /// The solve state of every body and radius.
    fn state(&self) -> State {
        let n = self.bodies.len() + self.helpers.len();
        State {
            poses: self
                .bodies
                .iter()
                .chain(self.helpers.iter().map(|h| &h.body))
                .map(|b| {
                    let (c, sn) = b.rotation_cos_sin();
                    [b.norm * c, -b.norm * sn, b.x, b.y]
                })
                .collect(),
            radii: (0..n)
                .map(|i| self.radii.get(i).copied().unwrap_or(0.0))
                .collect(),
            roots: (0..n)
                .map(|i| {
                    if i < self.radii.len() {
                        self.radius_root(i)
                    } else {
                        i
                    }
                })
                .collect(),
            variable: (0..n)
                .map(|i| self.radius_variable.get(i).copied().unwrap_or(false))
                .collect(),
            aux: self.aux.clone(),
            dims: dimensions::PerSystem {
                host: (0..self.equations.variable_count())
                    .map(|v| self.equations.value(v).unwrap_or(0.0))
                    .collect(),
                own: (0..self.own_equations.variable_count())
                    .map(|v| self.own_equations.value(v).unwrap_or(0.0))
                    .collect(),
            },
            least_motion: self.least_motion_active,
            lin: self.tol.linear_tolerance(),
            ang: self.tol.angular_tolerance(),
        }
    }

    /// A body or helper by global index (helpers follow the user bodies).
    fn any_body(&self, i: usize) -> &RigidBody {
        let n = self.bodies.len();
        if i < n {
            &self.bodies[i]
        } else {
            &self.helpers[i - n].body
        }
    }

    fn any_body_mut(&mut self, i: usize) -> &mut RigidBody {
        let n = self.bodies.len();
        if i < n {
            &mut self.bodies[i]
        } else {
            &mut self.helpers[i - n].body
        }
    }

    /// Writes the solved values of `unknowns` from `st` back into the bodies and radii.
    /// A body's angle moves by the turn its rotation unknowns describe, so the angle stays
    /// continuous across the solve; its rotation length is kept. A rotation whose two
    /// unknowns are both zero (a singular pose) is rejected and the body keeps its old
    /// rotation.
    fn write_back(&mut self, unknowns: &[Unknown], st: &State) {
        let pi = std::f64::consts::PI;
        for &u in unknowns {
            match u {
                Unknown::P0(b) => {
                    let [p0, p1, ..] = st.poses[b];
                    if p0 == 0.0 && p1 == 0.0 {
                        let body = self.any_body_mut(b);
                        if body.scalable {
                            body.norm = 0.;
                        }
                        continue;
                    }
                    let body = self.any_body_mut(b);
                    let turn = (-p1).atan2(p0) - body.angle;
                    let turn = (turn + pi).rem_euclid(2.0 * pi) - pi;
                    body.angle += turn;
                    // A scalable pattern stores its radial scale in the rotation pair.
                    body.norm = if body.scalable { p0.hypot(p1) } else { 1.0 };
                }
                Unknown::X(b) => self.any_body_mut(b).x = st.poses[b][2],
                Unknown::Y(b) => self.any_body_mut(b).y = st.poses[b][3],
                Unknown::Radius(root) => {
                    self.radii[root] = st.radii[root];
                    self.sync_linked_radii();
                }
                Unknown::Aux(id) => self.aux[id] = st.aux[id],
                Unknown::Dim(v) => self.set_dim_value(v, st.dims.read(v)),
                Unknown::P1(_) | Unknown::Angle(_) => {}
            }
        }
    }

    /// Every body pose is finite: a NaN/inf coordinate poisons every residual
    /// it touches, and a path that bypasses evaluation (an empty problem) would report
    /// success over a broken state. Checked before evaluation at each solve entry so
    /// invalid state is rejected before any write or iteration. `skip` excludes one
    /// body — the drag target is about to replace it, and the target itself is
    /// validated finite.
    fn validate_poses(&self, skip: Option<usize>) -> Result<(), SolverError> {
        for (i, b) in self.bodies.iter().enumerate() {
            if Some(i) == skip {
                continue;
            }
            if !b.x.is_finite() || !b.y.is_finite() || !b.angle.is_finite() {
                return Err(SolverError::Numerical);
            }
        }
        Ok(())
    }

    /// The solve variables: `(body, axis)` in body order for every body that may move —
    /// not grounded, not externally driven, inside `movable` when given and outside
    /// `held`.
    fn solve_vars(&self, movable: Option<&[usize]>, held: &[usize]) -> Vec<(usize, Axis)> {
        let mut vars: Vec<(usize, Axis)> = Vec::new();
        for (bi, b) in self.bodies.iter().enumerate() {
            if b.grounded || b.externally_driven || held.contains(&bi) {
                continue;
            }
            if let Some(m) = movable
                && !m.contains(&bi)
            {
                continue;
            }
            let s = b.state();
            if s.translation_dof > 0 {
                vars.push((bi, Axis::Tx));
            }
            if s.translation_dof > 1 {
                vars.push((bi, Axis::Ty));
            }
            if s.rotation_dof > 0 {
                vars.push((bi, Axis::Rot));
            }
        }
        vars
    }

    /// The numeric solve of `cons`. `movable` names the bodies the solver may move
    /// (`None` = every non-grounded, non-external body); `priority` optionally weights the
    /// step distribution by solve order (see [`ConstraintSystem::drag_with_priorities`]).
    ///
    /// Before solving, the `EqualRadii` constraints rewire the radii. Bodies whose move
    /// preference is [`KEEP_STILL`](crate::rigid::KEEP_STILL) are held first; only when
    /// that fails may they move too. An empty `cons` is an empty problem (converged at
    /// the current pose). On failure every body is back at its pose from before the call.
    fn newton_solve_with(
        &mut self,
        list: &[(u64, Constraint2D)],
        movable: Option<&[usize]>,
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        // Validate the poses BEFORE the empty-problem shortcut below — a solve
        // with nothing to satisfy must not report success over a poisoned state.
        self.validate_poses(None)?;
        let seqs: Vec<u64> = list.iter().map(|(s, _)| *s).collect();
        let plain: Vec<Constraint2D> = list.iter().map(|(_, c)| c.clone()).collect();
        let cons = &plain[..];
        self.rewire_equal_radii(cons);
        if cons.is_empty() {
            // The final check still reads every active constraint.
            if self.has_never_met() {
                return Err(SolverError::Inconsistent { iterations: 0 });
            }
            return Ok(SolveReport {
                iterations: 0,
                converged: true,
                final_residual: 0.0,
                attempts: 0,
                status: self.success_status(),
            });
        }
        let still: Vec<usize> = (0..self.bodies.len())
            .filter(|&i| self.bodies[i].keeps_still())
            .filter(|i| movable.is_none_or(|m| m.contains(i)))
            .collect();
        if !still.is_empty() {
            let layout = self.solve_layout(cons, &seqs, movable, &still);
            match self.solve_over(cons, &layout, priority) {
                Ok(report) => {
                    self.reset_square_roots(cons);
                    return Ok(report);
                }
                Err(SolverError::Inconsistent { .. }) => {}
                Err(e) => return Err(e),
            }
        }
        let layout = self.solve_layout(cons, &seqs, movable, &[]);
        let result = self.solve_over(cons, &layout, priority);
        if result.is_ok() {
            self.reset_square_roots(cons);
        }
        result
    }

    /// After a successful solve every square-root variable of the signed circle distances
    /// solved is set to the root of its circle's radius magnitude.
    fn reset_square_roots(&mut self, cons: &[Constraint2D]) {
        for c in cons {
            if let Constraint2D::SignedCircleDistance { geom, sqrt, .. } = c {
                for (&id, body) in sqrt.iter().zip([geom.body_a, geom.body_b]) {
                    if let Some(b) = body
                        && id < self.aux.len()
                    {
                        let r = self.radii.get(b).copied().unwrap_or(0.0);
                        self.aux[id] = r.abs().sqrt();
                    }
                }
            }
        }
    }

    /// Before each Newton step every variable-radius circle of a signed circle distance
    /// whose radius is above the linear tolerance has its square-root variable reset to
    /// the root of the radius (its row is empty then).
    fn refresh_square_roots(st: &mut State, cons: &[Constraint2D]) {
        for c in cons {
            if let Constraint2D::SignedCircleDistance { geom, sqrt, .. } = c {
                for (&id, body) in sqrt.iter().zip([geom.body_a, geom.body_b]) {
                    let Some(b) = body else { continue };
                    if st.variable.get(b).copied().unwrap_or(false) && st.radii[b] > st.lin {
                        st.aux[id] = st.radii[b].sqrt();
                    }
                }
            }
        }
    }

    /// The unknowns and the row order of one Newton solve of `cons`.
    ///
    /// The bodies that may move (not grounded, not externally driven, inside `movable` when
    /// given, outside `held`) and that a constraint of `cons` touches get one block of
    /// unknowns each, `p0, p1, tx, ty` (a rotation-locked body `tx, ty`; a body with one
    /// translation freedom `tx`), in breadth-first order: the first remaining body in body
    /// order opens a group, then every remaining body sharing a constraint with a body taken
    /// from the queue joins it, in body order. The variable radii the constraints reference
    /// follow, in the order the constraints first reference them. The rows follow the same
    /// visit: each body's normalisation row (bodies with rotation unknowns), then its
    /// constraints not emitted yet, in creation order; constraints touching no moving body
    /// come last.
    fn solve_layout(
        &self,
        cons: &[Constraint2D],
        seqs: &[u64],
        movable: Option<&[usize]>,
        held: &[usize],
    ) -> Layout {
        let n_user = self.bodies.len();
        let total = n_user + self.helpers.len();
        // Helper bodies always move (unless grounded): `movable` and `held` name user
        // bodies.
        let moves = |bi: usize| {
            let b = self.any_body(bi);
            if bi >= n_user {
                return !b.grounded;
            }
            !(b.grounded
                || b.externally_driven
                || held.contains(&bi)
                || movable.is_some_and(|m| !m.contains(&bi)))
        };
        // A body's constraint list runs in attach order.
        let mut by_seq: Vec<usize> = (0..cons.len()).collect();
        by_seq.sort_by_key(|&i| seqs.get(i).copied().unwrap_or(u64::MAX));
        let touching: Vec<Vec<usize>> = cons
            .iter()
            .map(|c| {
                let mut bs: Vec<usize> = c
                    .bodies()
                    .into_iter()
                    .filter(|&b| b < total && moves(b))
                    .collect();
                bs.sort_unstable();
                bs.dedup();
                bs
            })
            .collect();
        let active: Vec<usize> = (0..total)
            .filter(|b| touching.iter().any(|t| t.contains(b)))
            .collect();
        let mut order: Vec<usize> = Vec::new();
        let mut taken = vec![false; total];
        for &start in &active {
            if taken[start] {
                continue;
            }
            taken[start] = true;
            let mut queue = std::collections::VecDeque::from([start]);
            while let Some(b) = queue.pop_front() {
                order.push(b);
                for &o in &active {
                    if !taken[o] && touching.iter().any(|t| t.contains(&b) && t.contains(&o)) {
                        taken[o] = true;
                        queue.push_back(o);
                    }
                }
            }
        }
        let mut unknowns = Vec::new();
        let mut rows = Vec::new();
        let mut emitted = vec![false; cons.len()];
        for &b in &order {
            let st = self.any_body(b).state();
            let rotates = st.rotation_dof > 0;
            if rotates {
                unknowns.push(Unknown::P0(b));
                unknowns.push(Unknown::P1(b));
            }
            if st.translation_dof > 0 {
                unknowns.push(Unknown::X(b));
            }
            if st.translation_dof > 1 {
                unknowns.push(Unknown::Y(b));
            }
            if rotates && !self.any_body(b).scalable {
                rows.push(RowItem::Norm(b));
            }
            for &i in &by_seq {
                if !emitted[i] && touching[i].contains(&b) {
                    emitted[i] = true;
                    rows.push(RowItem::Con(i));
                }
            }
        }
        for &i in &by_seq {
            if !emitted[i] {
                rows.push(RowItem::Con(i));
            }
        }
        for item in &rows {
            let RowItem::Con(i) = *item else { continue };
            if let Constraint2D::PatternAxesSlot { vars, aux, .. } = &cons[i] {
                for (&id, var) in aux.iter().zip(vars) {
                    if var.is_none() && id < self.aux.len() && !unknowns.contains(&Unknown::Aux(id))
                    {
                        unknowns.push(Unknown::Aux(id));
                    }
                }
            }
            if !cons[i].uses_radius() {
                continue;
            }
            for b in cons[i].bodies() {
                if b < self.radii.len() && self.radius_variable[b] {
                    let u = Unknown::Radius(self.radius_root(b));
                    if !unknowns.contains(&u) {
                        unknowns.push(u);
                    }
                }
            }
            // A point on a polyline brings its parameter (its column stays zero).
            if let Constraint2D::PointOnPolyline { param, .. } = &cons[i]
                && *param < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(*param))
            {
                unknowns.push(Unknown::Aux(*param));
            }
            // A point on a B-spline brings its curve parameter unless it is pinned.
            if let Constraint2D::PointOnBSpline {
                param, fixed: None, ..
            }
            | Constraint2D::PointOnCurve {
                param, fixed: None, ..
            } = &cons[i]
                && *param < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(*param))
            {
                unknowns.push(Unknown::Aux(*param));
            }
            // A line tangent to a B-spline brings its curve parameter (the scale and the
            // grounded flag have no column).
            if let Constraint2D::TangentLineBSpline { aux, .. } = &cons[i]
                && aux[0] < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(aux[0]))
            {
                unknowns.push(Unknown::Aux(aux[0]));
            }
            // A line perpendicular to an ellipse brings the parameter and the normal's
            // factor.
            if let Constraint2D::PerpendicularLineEllipse { aux, .. }
            | Constraint2D::TangentLineEllipse { aux, .. } = &cons[i]
            {
                for &id in aux {
                    if id < self.aux.len() && !unknowns.contains(&Unknown::Aux(id)) {
                        unknowns.push(Unknown::Aux(id));
                    }
                }
            }
            // A circle tangent to an ellipse brings its parameter; two tangent ellipses
            // their parameters and the tangents' factor.
            if let Constraint2D::TangentCircleEllipse { aux: [id], .. }
            | Constraint2D::TangentEllipses {
                aux: [id, _, _], ..
            } = &cons[i]
                && *id < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(*id))
            {
                unknowns.push(Unknown::Aux(*id));
            }
            if let Constraint2D::TangentCurves { aux, .. }
            | Constraint2D::TangentEllipseCurve { aux, .. } = &cons[i]
            {
                for &id in aux {
                    if id < self.aux.len() && !unknowns.contains(&Unknown::Aux(id)) {
                        unknowns.push(Unknown::Aux(id));
                    }
                }
            }
            if let Constraint2D::TangentCircleCurve { aux: [id], .. } = &cons[i]
                && *id < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(*id))
            {
                unknowns.push(Unknown::Aux(*id));
            }
            if let Constraint2D::TangentEllipses { aux: [_, a, b], .. } = &cons[i] {
                for &id in [a, b] {
                    if id < self.aux.len() && !unknowns.contains(&Unknown::Aux(id)) {
                        unknowns.push(Unknown::Aux(id));
                    }
                }
            }
            // A point on an ellipse with a free parameter brings it.
            if let Constraint2D::PointOnEllipse {
                param,
                fixed: false,
                ..
            } = &cons[i]
                && *param < self.aux.len()
                && !unknowns.contains(&Unknown::Aux(*param))
            {
                unknowns.push(Unknown::Aux(*param));
            }
            // A variable-radius circle of a signed circle distance brings its square-root
            // variable.
            if let Constraint2D::SignedCircleDistance { geom, sqrt, .. } = &cons[i] {
                for (&id, body) in sqrt.iter().zip([geom.body_a, geom.body_b]) {
                    if body.is_some_and(|b| b < self.radii.len() && self.radius_variable[b])
                        && id < self.aux.len()
                    {
                        unknowns.push(Unknown::Aux(id));
                    }
                }
            }
        }
        if self.dims_in_solve.host {
            for v in self.equations.free_variables() {
                unknowns.push(Unknown::Dim(DimVar::Host(v)));
            }
            rows.push(RowItem::Equations);
        }
        // The system's own equation system names no variable in an equation: its free
        // variables join as unknowns only.
        if self.dims_in_solve.own {
            for v in self.own_equations.free_variables() {
                unknowns.push(Unknown::Dim(DimVar::Own(v)));
            }
        }
        // The bound of a free variable that is an unknown here is one row more.
        for (k, l) in self.dim_limits.iter().enumerate() {
            if !l.check_only && unknowns.contains(&Unknown::Dim(l.var)) {
                rows.push(RowItem::Limit(k));
            }
        }
        Layout { unknowns, rows }
    }

    /// The solve attempts over a fixed layout (see the module docs).
    fn solve_over(
        &mut self,
        cons: &[Constraint2D],
        layout: &Layout,
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        let start = self.poses();
        let weight: Vec<f64> = match priority {
            Some(order) => {
                // Bodies later in the solve order receive a smaller share of the step
                // (the ordering decides which bodies absorb the constraint error when the
                // system is over-constrained). The Jacobian columns are scaled, the step
                // is unscaled after the solve.
                let m = order.len().max(1);
                layout
                    .unknowns
                    .iter()
                    .map(|&u| {
                        let Some(bi) = u.body() else { return 1.0 };
                        let pos = order
                            .iter()
                            .position(|&o| o == bi)
                            .unwrap_or(m - 1)
                            .min(m - 1);
                        1.0 - 0.5 * (pos as f64 / (m - 1).max(1) as f64)
                    })
                    .collect()
            }
            None => vec![1.0; layout.unknowns.len()],
        };
        let single = self.solve_mode & solve_mode::SINGLE_ATTEMPT != 0;
        let linear_tol = self.tol.linear_tolerance();
        let base = self.state();
        let x0: Vec<f64> = layout.unknowns.iter().map(|&u| base.read(u)).collect();
        let eqs = self.equations.clone();
        let mut problem = SystemProblem {
            system: self,
            cons,
            layout,
            base,
            weight: &weight,
            column_pivoting: false,
            eqs: std::cell::RefCell::new(eqs),
        };
        // The probe on the starting Jacobian picks the linear-solve path for the whole call.
        if layout.unknowns.len() < HALVING_UNKNOWN_LIMIT {
            let st = problem.state_at(&x0);
            let (jac, rows) = problem.jacobian(&st);
            problem.column_pivoting =
                rows > 0 && linsolve::near_singular(&jac, rows, layout.unknowns.len());
        }
        let start_x = if problem.system.descent {
            least_motion_descent(&mut problem, &x0, single)?
        } else {
            x0
        };
        let outcome = solve_attempts(&mut problem, &start_x, single, linear_tol)?;
        match outcome {
            AttemptsOutcome::Accepted {
                x,
                steps,
                norm,
                attempts,
            } => {
                let st = problem.state_at(&x);
                self.write_back(&layout.unknowns, &st);
                Ok(SolveReport {
                    iterations: steps,
                    converged: true,
                    final_residual: norm,
                    attempts,
                    status: self.success_status(),
                })
            }
            AttemptsOutcome::Rejected { steps, .. } => {
                self.restore_poses(&start);
                Err(SolverError::Inconsistent { iterations: steps })
            }
        }
    }
    /// The active constraints, in system order — the single selection used by solving,
    /// Jacobian construction and diagnostics.
    fn active_iter(
        &self,
        excluded: &[usize],
    ) -> impl Iterator<Item = (&ConstraintHandle, &Constraint2D)> {
        self.constraints
            .iter()
            .filter(move |(h, _)| h.active && !excluded.contains(&h.id))
            .map(|(h, c)| (h, c))
    }

    fn active_constraints(&self) -> Vec<Constraint2D> {
        self.active_iter(&[]).map(|(_, c)| c.clone()).collect()
    }

    /// What a solve works on for the active constraints: each compound's pieces or the
    /// constraint itself, with its attach order, then the children of every group.
    fn active_solve_list(&self) -> Vec<(u64, Constraint2D)> {
        self.active_solve_list_without(&[])
    }

    /// The solve list of the constraints behind `ids` (unknown ids are skipped).
    fn solve_list_of(&self, ids: &[usize]) -> Vec<(u64, Constraint2D)> {
        self.expand(
            ids.iter()
                .filter_map(|&id| self.constraint(id).map(|c| (id, c))),
        )
    }

    fn track_changes(&mut self, before: &Snapshot) {
        self.last_moved_bodies.clear();
        for (i, b) in self.bodies.iter().enumerate() {
            let (x0, y0, a0, _) = before.poses[i];
            if (b.x, b.y, b.angle) != (x0, y0, a0) {
                self.last_moved_bodies.push(i);
            }
        }
    }

    // -------------------------------------------------------------------- drag

    /// Moves the dragged body toward `target` while the rest of the system follows.
    /// The dragged body is pinned (externally positioned) for the duration of the solve.
    pub fn drag(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Result<SolveReport, SolverError> {
        self.begin(
            "drag",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            format!(
                "drag(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        let result = self.drag_with_priority(body, target, None);
        self.end("drag", status_of(&result));
        result
    }

    /// The drag solve with an optional solve-order priority.
    fn drag_with_priority(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        // Validate the target before it is written: a non-finite target would pin the
        // body at NaN — and with no active rows the empty-problem path never evaluates
        // the pose.
        if !target.0.is_finite() || !target.1.is_finite() || !target.2.is_finite() {
            return Err(SolverError::Numerical);
        }
        // The rest of the system is validated before the target is written — the
        // dragged body's own pose is excluded because the target replaces it (and the
        // target is finite above).
        self.validate_poses(Some(body))?;
        self.solve_count += 1;
        // Snapshot BEFORE applying the target: the dragged body's own movement is part
        // of the change tracking.
        let before = self.poses();
        // Save the prior flag — the caller may have pinned the body before the drag, and
        // an unconditional clear on exit would make it movable.
        let prior = self.bodies[body].externally_driven;
        {
            let b = &mut self.bodies[body];
            b.externally_driven = true;
            b.x = target.0;
            b.y = target.1;
            b.angle = target.2;
        }
        // The dragged body is excluded from the variable set by its
        // `externally_driven` flag; the rest of the system follows.
        self.prepare();
        let cons = self.active_solve_list();
        let report = self.newton_solve_with(&cons, None, priority);
        self.finish_dimensions(report.is_ok());
        // The flag is restored to its PRIOR value on every return path.
        self.bodies[body].externally_driven = prior;
        self.track_changes(&before);
        report
    }

    /// Drag honouring the bodies' `solve_rank` — the computed
    /// order is fed to the drag solve as the step-distribution priority, weighting
    /// each body's share of the step within the shared solve; the bodies are not
    /// moved one after another. The ordering affects which bodies absorb the
    /// constraint error when the system is over-constrained during the drag.
    pub fn drag_with_priorities(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Result<SolveReport, SolverError> {
        self.begin(
            "drag_with_priorities",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            format!(
                "drag_with_priorities(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        let mut order: Vec<usize> = (0..self.bodies.len()).collect();
        order.sort_by_key(|&i| self.bodies[i].solve_rank);
        self.solve_order = order.clone();
        let result = self.drag_with_priority(body, target, Some(&order));
        self.end("drag_with_priorities", status_of(&result));
        result
    }

    /// Hybrid drag with pre- and post-drag hooks: the pre-hook runs, the drag solve runs,
    /// the post-hook runs. Hooks are closures supplied by the caller.
    pub fn drag_with_hooks(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
        pre: impl FnOnce(&mut Self),
        post: impl FnOnce(&mut Self),
    ) -> Result<SolveReport, SolverError> {
        self.journal_call(
            "drag_with_hooks",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            vec![body],
            format!(
                "drag_with_hooks(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        pre(self);
        let report = self.drag(body, target);
        post(self);
        report
    }

    /// Moves every free body radially away from the system centroid by
    /// `factor × (position − centroid)`. The record lists the moved bodies.
    pub fn explode(&mut self, factor: f64) {
        let mut moved: Vec<usize> = Vec::new();
        if !self.bodies.is_empty() {
            let n = self.bodies.len() as f64;
            let cx: f64 = self.bodies.iter().map(|b| b.x).sum::<f64>() / n;
            let cy: f64 = self.bodies.iter().map(|b| b.y).sum::<f64>() / n;
            for (i, b) in self.bodies.iter_mut().enumerate() {
                if b.grounded || b.externally_driven {
                    continue;
                }
                b.x += factor * (b.x - cx);
                b.y += factor * (b.y - cy);
                moved.push(i);
            }
        }
        let rendered = format!("explode({factor}): moved bodies {}", fmt_id_list(&moved));
        self.journal_call("explode", vec![JournalArg::Number(factor)], moved, rendered);
    }

    /// Records the explode factor in the journal.
    pub fn set_explosion_scale(&mut self, factor: f64) {
        self.journal_call(
            "set_explosion_scale",
            vec![JournalArg::Number(factor)],
            Vec::new(),
            format!("set_explosion_scale({factor})"),
        );
    }

    /// Groups bodies connected through constraints (union-find over the
    /// constraint geom pairs); grounded bodies anchor their group. Returns the groups.
    #[must_use]
    pub fn rigid_clusters(&self) -> Vec<Vec<usize>> {
        self.clusters_where(|_| true)
    }

    /// Connected components of the bodies over the constraints `keep` accepts.
    fn clusters_where(&self, keep: impl Fn(&ConstraintHandle) -> bool) -> Vec<Vec<usize>> {
        let mut parent: Vec<usize> = (0..self.bodies.len()).collect();
        /// Iterative walk to the root, then re-point every visited node: a chain of
        /// sequential two-body constraints builds a parent chain as deep as the chain
        /// itself, so a recursive walk could exhaust the stack.
        fn find(p: &mut [usize], i: usize) -> usize {
            let mut root = i;
            while p[root] != root {
                root = p[root];
            }
            let mut cur = i;
            while cur != root {
                let next = p[cur];
                p[cur] = root;
                cur = next;
            }
            root
        }
        for (h, c) in &self.constraints {
            if !keep(h) {
                continue;
            }
            let bs = c.bodies();
            for i in 0..bs.len() {
                for j in (i + 1)..bs.len() {
                    let ra = find(&mut parent, bs[i]);
                    let rb = find(&mut parent, bs[j]);
                    if ra != rb {
                        parent[ra] = rb;
                    }
                }
            }
        }
        let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
        for i in 0..self.bodies.len() {
            groups.entry(find(&mut parent, i)).or_default().push(i);
        }
        let mut out: Vec<Vec<usize>> = groups.into_values().collect();
        out.sort_by_key(|g| g[0]);
        out
    }

    // ------------------------------------------------------------------ groups

    /// Creates a top-level body group without a frame. The id is the stable slot index;
    /// it is never reused after a delete.
    pub fn add_group(&mut self, bodies: Vec<usize>) -> usize {
        self.push_group(Group {
            bodies,
            children: Vec::new(),
            parent: None,
            frame: None,
            grounded: false,
            flattenable: true,
        })
    }

    /// Creates a group with a frame. With a `parent` it is nested in that group (the frame
    /// is then relative to the parent's); without one it is a top-level group.
    pub fn add_framed_group(
        &mut self,
        bodies: Vec<usize>,
        frame: (f64, f64, f64),
        parent: Option<usize>,
    ) -> Result<usize, SolverError> {
        if let Some(p) = parent
            && self.group(p).is_none()
        {
            return Err(SolverError::InvalidHandle);
        }
        let id = self.push_group(Group {
            bodies,
            children: Vec::new(),
            parent,
            frame: Some(frame),
            grounded: false,
            flattenable: true,
        });
        if let Some(p) = parent
            && let Some(Some(g)) = self.groups.get_mut(p)
        {
            g.children.push(id);
        }
        Ok(id)
    }

    fn push_group(&mut self, group: Group) -> usize {
        let id = self.next_group;
        self.next_group += 1;
        self.groups.push(Some(group));
        id
    }

    /// A group by id; `None` for a deleted or nonexistent id.
    #[must_use]
    pub fn group(&self, id: usize) -> Option<&Group> {
        self.groups.get(id).and_then(Option::as_ref)
    }

    fn group_mut(&mut self, id: usize) -> Result<&mut Group, SolverError> {
        self.groups
            .get_mut(id)
            .and_then(Option::as_mut)
            .ok_or(SolverError::InvalidHandle)
    }

    /// Grounds or frees a group.
    pub fn set_group_grounded(&mut self, id: usize, grounded: bool) -> Result<(), SolverError> {
        self.group_mut(id)?.grounded = grounded;
        Ok(())
    }

    /// Marks whether [`Self::flatten`] may dissolve a group.
    pub fn set_group_flattenable(
        &mut self,
        id: usize,
        flattenable: bool,
    ) -> Result<(), SolverError> {
        self.group_mut(id)?.flattenable = flattenable;
        Ok(())
    }

    /// Deletes a body group. The slot is emptied but kept: surviving group ids do not shift.
    /// A second delete of the same id — or any id that never existed — is
    /// `InvalidHandle`.
    pub fn remove_group(&mut self, id: usize) -> Result<(), SolverError> {
        let group = match self.groups.get_mut(id) {
            Some(slot @ Some(_)) => slot.take(),
            _ => return Err(SolverError::InvalidHandle),
        };
        if let Some(g) = group {
            if let Some(p) = g.parent
                && let Some(Some(parent)) = self.groups.get_mut(p)
            {
                parent.children.retain(|&c| c != id);
            }
            for c in g.children {
                if let Some(Some(child)) = self.groups.get_mut(c) {
                    child.parent = None;
                }
            }
        }
        Ok(())
    }

    /// The body indices of a group; `None` for a deleted or nonexistent id.
    #[must_use]
    pub fn group_bodies(&self, id: usize) -> Option<&[usize]> {
        self.group(id).map(|g| g.bodies.as_slice())
    }

    /// The top-level groups that have a frame, in id order.
    fn framed_roots(&self) -> Vec<usize> {
        (0..self.groups.len())
            .filter(|&i| {
                self.group(i)
                    .is_some_and(|g| g.parent.is_none() && g.frame.is_some())
            })
            .collect()
    }

    /// Every `(body, combined frame, group grounded or an ancestor grounded)` of the framed
    /// groups, depth-first: a group's child groups first (with the frame composed with
    /// theirs), then its own bodies.
    fn framed_members(&self) -> Vec<(usize, (f64, f64, f64), bool)> {
        let mut out = Vec::new();
        let mut visiting = vec![false; self.groups.len()];
        for root in self.framed_roots() {
            self.walk_group(root, IDENTITY, false, &mut visiting, &mut out);
        }
        out
    }

    fn walk_group(
        &self,
        id: usize,
        outer: (f64, f64, f64),
        outer_grounded: bool,
        visiting: &mut [bool],
        out: &mut Vec<(usize, (f64, f64, f64), bool)>,
    ) {
        let Some(g) = self.group(id) else {
            return;
        };
        if visiting[id] {
            return;
        }
        visiting[id] = true;
        let frame = compose(outer, g.frame.unwrap_or(IDENTITY));
        let grounded = outer_grounded || g.grounded;
        for &c in &g.children {
            self.walk_group(c, frame, grounded, visiting, out);
        }
        for &b in &g.bodies {
            if b < self.bodies.len() {
                out.push((b, frame, grounded));
            }
        }
    }

    /// Converts the members of every framed group from their group frame to the global
    /// frame: each member pose `P` becomes `T × P` for the group's combined frame `T`
    /// (nested groups compose their frames), and the member's saved pose follows. With
    /// `unground`, members of a group that is not grounded (and has no grounded ancestor)
    /// are un-grounded. Bodies in no framed group are untouched; a second call before
    /// [`Self::to_local_frames`] changes nothing.
    pub fn to_global_frames(&mut self, unground: bool) {
        self.journal_call(
            "to_global_frames",
            vec![JournalArg::Flag(unground)],
            Vec::new(),
            "to_global_frames".to_string(),
        );
        if self.globalized {
            return;
        }
        for (b, frame, grounded) in self.framed_members() {
            let body = &mut self.bodies[b];
            let (x, y, a) = compose(frame, (body.x, body.y, body.angle));
            body.set_transform(x, y, a);
            body.map_saved_pose(|p| compose(frame, p));
            if unground && !grounded {
                body.set_grounded(false);
            }
        }
        self.globalized = true;
    }

    /// The inverse of [`Self::to_global_frames`]: each member pose `P` becomes `T⁻¹ × P`.
    /// Runs at the end of every full solve.
    pub fn to_local_frames(&mut self) {
        self.journal_call(
            "to_local_frames",
            Vec::new(),
            Vec::new(),
            "to_local_frames".to_string(),
        );
        self.localize();
    }

    fn localize(&mut self) {
        if !self.globalized {
            return;
        }
        for (b, frame, _) in self.framed_members() {
            let inv = invert(frame);
            let body = &mut self.bodies[b];
            let (x, y, a) = compose(inv, (body.x, body.y, body.angle));
            body.set_transform(x, y, a);
            body.map_saved_pose(|p| compose(inv, p));
        }
        self.globalized = false;
    }

    fn localize_after_solve(&mut self) {
        self.localize();
    }

    /// Dissolves every flattenable group: a group's frame is pushed into its members (a
    /// member pose becomes outer × inner × member pose, top-down through nested groups),
    /// its members move to the nearest kept ancestor, and the group is deleted. Groups
    /// that are not flattenable are kept with their members; their own frame stays.
    pub fn flatten(&mut self) {
        self.journal_call("flatten", Vec::new(), Vec::new(), "flatten".to_string());
        let roots: Vec<usize> = (0..self.groups.len())
            .filter(|&i| self.group(i).is_some_and(|g| g.parent.is_none()))
            .collect();
        for root in roots {
            self.flatten_group(root, IDENTITY, None);
        }
    }

    /// Flattens `id` with `outer` the frame accumulated from dissolved ancestors and
    /// `kept` the nearest kept ancestor.
    fn flatten_group(&mut self, id: usize, outer: (f64, f64, f64), kept: Option<usize>) {
        let Some(g) = self.group(id).cloned() else {
            return;
        };
        if !g.flattenable {
            // Kept: an accumulated frame from dissolved ancestors becomes part of its own.
            if outer != IDENTITY
                && let Ok(group) = self.group_mut(id)
            {
                group.frame = Some(compose(outer, group.frame.unwrap_or(IDENTITY)));
            }
            if let Ok(group) = self.group_mut(id) {
                group.parent = kept;
            }
            if let Some(k) = kept
                && let Ok(parent) = self.group_mut(k)
                && !parent.children.contains(&id)
            {
                parent.children.push(id);
            }
            for &c in g.children.iter().rev() {
                self.flatten_group(c, IDENTITY, Some(id));
            }
            return;
        }
        let frame = compose(outer, g.frame.unwrap_or(IDENTITY));
        if !self.globalized {
            for &b in &g.bodies {
                if let Some(body) = self.bodies.get_mut(b) {
                    let (x, y, a) = compose(frame, (body.x, body.y, body.angle));
                    body.set_transform(x, y, a);
                    body.map_saved_pose(|p| compose(frame, p));
                }
            }
        }
        if let Some(k) = kept
            && let Ok(parent) = self.group_mut(k)
        {
            parent.bodies.extend(g.bodies.iter().copied());
            parent.children.retain(|&c| c != id);
        }
        for &c in g.children.iter().rev() {
            self.flatten_group(c, frame, kept);
        }
        if let Some(slot) = self.groups.get_mut(id) {
            *slot = None;
        }
    }

    // ----------------------------------------------------------------- queries

    /// The strict met test: every residual row of `c` is finite and strictly below its
    /// tolerance (angular rows against `angular_tolerance`, the rest against
    /// `linear_tolerance`). A residual of exactly the tolerance is unmet.
    fn constraint_met(&self, c: &Constraint2D) -> bool {
        // An angle has its own met test; every other constraint reads its rows.
        if let Some(met) = c.angle_met(&self.state().ctx()) {
            return met;
        }
        let rows = self.residual_rows_at_pose(c);
        self.rows_satisfied(c, &rows)
    }

    fn rows_satisfied(&self, c: &Constraint2D, rows: &[f64]) -> bool {
        (0..c.rows()).all(|row| {
            let tol = if c.row_is_angular(row) {
                self.tol.angular_tolerance()
            } else {
                self.tol.linear_tolerance()
            };
            // A point on an ellipse is met at the tolerance itself.
            let inclusive = matches!(
                c,
                Constraint2D::PointOnEllipse { .. }
                    | Constraint2D::PointOnPolyline { .. }
                    | Constraint2D::PointOnBSpline { .. }
                    | Constraint2D::PatternSlot { .. }
                    | Constraint2D::PatternAxesSlot { .. }
                    | Constraint2D::PatternGridSlot { .. }
                    | Constraint2D::PointOnCurve { .. }
                    | Constraint2D::PerpendicularLineEllipse { .. }
                    | Constraint2D::TangentLineEllipse { .. }
                    | Constraint2D::TangentCircleEllipse { .. }
                    | Constraint2D::TangentEllipses { .. }
                    | Constraint2D::EqualEllipses { .. }
                    | Constraint2D::TangentCurves { .. }
                    | Constraint2D::TangentCircleCurve { .. }
                    | Constraint2D::TangentEllipseCurve { .. }
                    | Constraint2D::PerpendicularLineBSpline { .. }
                    | Constraint2D::TangentLineBSpline { .. }
            );
            rows[row].is_finite() && (rows[row].abs() < tol || inclusive && rows[row].abs() <= tol)
        })
    }

    /// Evaluate one constraint's residual rows at the current pose.
    fn residual_rows_at_pose(&self, c: &Constraint2D) -> Vec<f64> {
        let st = self.state();
        let mut rows = Vec::with_capacity(c.rows());
        c.residuals(0, st.ctx(), &mut rows);
        rows
    }

    /// Whether the constraint behind `id` is met at the current pose:
    /// [`ConstraintStatus::Solved`] when met, [`ConstraintStatus::Inconsistent`] when not,
    /// [`ConstraintStatus::Failed`] for an unknown handle.
    #[must_use]
    pub fn check_constraint(&self, id: usize) -> ConstraintStatus {
        match self.constraint(id) {
            Some(c) if self.handle_met(id, c) => ConstraintStatus::Solved,
            Some(_) => ConstraintStatus::Inconsistent,
            None => ConstraintStatus::Failed,
        }
    }

    /// The solve outcome recorded on the handles: every active constraint is evaluated
    /// at the current pose; a met one becomes `Solved` (a `Redundant` one stays
    /// redundant), an unmet one `Inconsistent`. Inactive handles keep their status.
    fn update_handle_statuses(&mut self) {
        let verdicts: Vec<(usize, bool)> = self
            .active_iter(&[])
            .map(|(h, c)| (h.id, self.handle_met(h.id, c)))
            .collect();
        for (id, met) in verdicts {
            if let Ok(h) = self.handle_mut(id) {
                h.status = match (met, h.status) {
                    (true, ConstraintStatus::Redundant) => ConstraintStatus::Redundant,
                    (true, _) => ConstraintStatus::Solved,
                    (false, _) => ConstraintStatus::Inconsistent,
                };
            }
        }
    }

    /// Sets the stored status of the constraints `ids` met at the current pose to
    /// `Solved` and of the unmet ones to `Inconsistent` (the constraints an inner solve
    /// processed).
    fn mark_processed(&mut self, ids: &[usize]) {
        let verdicts: Vec<(usize, bool)> = ids
            .iter()
            .filter_map(|&id| self.constraint(id).map(|c| (id, self.handle_met(id, c))))
            .collect();
        for (id, met) in verdicts {
            if let Ok(h) = self.handle_mut(id) {
                h.status = if met {
                    ConstraintStatus::Solved
                } else {
                    ConstraintStatus::Inconsistent
                };
            }
        }
    }

    /// Records the failed-constraint list after a solve: the unmet active constraints
    /// when the solve failed, empty otherwise.
    fn record_failed(&mut self, failed: bool) {
        self.failed = if failed {
            self.unmet_constraints().iter().map(|h| h.id).collect()
        } else {
            Vec::new()
        };
    }

    /// The constraints recorded as failed by the last failed solve (sorted, without
    /// duplicates; empty after a successful one).
    #[must_use]
    pub fn rejected_constraints(&self) -> &[usize] {
        &self.failed
    }

    fn set_failed(&mut self, mut ids: Vec<usize>) {
        ids.sort_unstable();
        ids.dedup();
        self.failed = ids;
    }

    /// Whether every active constraint is met (the strict met test).
    #[must_use]
    pub fn all_constraints_met(&self) -> bool {
        self.active_iter(&[]).all(|(h, c)| self.handle_met(h.id, c))
    }

    /// The active handles whose constraint is not met.
    #[must_use]
    pub fn unmet_constraints(&self) -> Vec<ConstraintHandle> {
        self.active_iter(&[])
            .filter(|(h, c)| !self.handle_met(h.id, c))
            .map(|(h, _)| h.clone())
            .collect()
    }

    /// Constraints that cannot be satisfied simultaneously — the active constraints that
    /// are unmet at the current pose (after a failed solve the poses are back where they
    /// were, so these are the constraints the solve could not meet).
    #[must_use]
    pub fn inconsistent_constraints(&self) -> Vec<ConstraintHandle> {
        self.unmet_constraints()
    }

    /// Conflicts for a single body — the active constraints touching it that are not met
    /// at the current pose.
    #[must_use]
    pub fn conflicts_for_body(&self, body: usize) -> Vec<ConstraintHandle> {
        self.active_iter(&[])
            .filter(|(_, c)| c.bodies().contains(&body))
            .filter(|(h, c)| !self.handle_met(h.id, c))
            .map(|(h, _)| h.clone())
            .collect()
    }

    /// Constraint-equation Jacobian (equation rows × vars) at the current pose, with
    /// exact derivatives by the body translation and angle.
    fn build_jacobian(&self, cons: &[Constraint2D], vars: &[(usize, Axis)]) -> Vec<f64> {
        let unknowns: Vec<Unknown> = vars.iter().map(|&v| Unknown::from_axis(v)).collect();
        equation_jacobian(cons, &self.state(), &unknowns)
    }

    /// DOF variables of every movable body, in body order — the variable layout the
    /// solves and the rank diagnostics share.
    fn free_body_vars(&self) -> Vec<(usize, Axis)> {
        self.solve_vars(None, &[])
    }

    /// Rank of the equation Jacobian of the solve list `list` at the current pose, over
    /// the unknowns a solve of it would have (every moving body, helpers included, by its
    /// translation and its angle; the variable radii and the auxiliary variables it
    /// brings). A non-finite Jacobian propagates as [`SolverError::Numerical`].
    fn rank_of(&self, list: &[(u64, Constraint2D)]) -> Result<usize, SolverError> {
        let cons: Vec<Constraint2D> = list.iter().map(|(_, c)| c.clone()).collect();
        let seqs: Vec<u64> = list.iter().map(|(s, _)| *s).collect();
        let rows: usize = cons.iter().map(Constraint2D::eq_rows).sum();
        let layout = self.solve_layout(&cons, &seqs, None, &[]);
        // The angle stands for the two rotation unknowns of a body.
        let unknowns: Vec<Unknown> = layout
            .unknowns
            .iter()
            .filter_map(|&u| match u {
                Unknown::P0(b) if !self.any_body(b).scalable => Some(Unknown::Angle(b)),
                Unknown::P1(b) if !self.any_body(b).scalable => None,
                other => Some(other),
            })
            .collect();
        if unknowns.is_empty() || rows == 0 {
            return Ok(0);
        }
        let jac = equation_jacobian(&cons, &self.state(), &unknowns);
        let (_, rank) = ls_solve(&jac, &vec![0.0; rows], rows, unknowns.len())?;
        Ok(rank)
    }

    /// The solve list of the active constraints other than `excluded` (see
    /// [`Self::active_solve_list`]).
    fn active_solve_list_without(&self, excluded: &[usize]) -> Vec<(u64, Constraint2D)> {
        let mut list = self.expand(self.active_iter(excluded).map(|(h, c)| (h.id, c)));
        list.extend(self.group_children());
        list
    }

    /// Dimension of the projection of the equation Jacobian's null space onto the
    /// variable columns `start..end`: how many independent directions the bodies in that
    /// span can still move to first order while every constraint stays satisfied (the
    /// other bodies are free to compensate).
    fn projected_motion(
        &self,
        cons: &[Constraint2D],
        vars: &[(usize, Axis)],
        start: usize,
        end: usize,
    ) -> Result<usize, SolverError> {
        if end <= start || vars.is_empty() {
            return Ok(0);
        }
        let rows: usize = cons.iter().map(Constraint2D::eq_rows).sum();
        let jac = self.build_jacobian(cons, vars);
        let basis = null_space(&jac, rows, vars.len())?;
        let k = basis[0].len();
        if k == 0 {
            return Ok(0);
        }
        let mut sub = vec![0.0f64; (end - start) * k];
        for r in start..end {
            for c in 0..k {
                sub[(r - start) * k + c] = basis[r][c];
            }
        }
        let (_, rank) = ls_solve(&sub, &vec![0.0; end - start], end - start, k)?;
        Ok(rank)
    }

    /// First-order retained motion of one body: the dimension of the projection of the
    /// active equation Jacobian's null space onto the body's own DOF columns — how many
    /// independent directions the body can still move to first order while every active
    /// constraint stays satisfied. `Ok(None)` for an unknown body; grounded and
    /// externally positioned bodies retain none. A non-finite Jacobian propagates as
    /// [`SolverError::Numerical`].
    pub fn retained_motion(&self, body: usize) -> Result<Option<usize>, SolverError> {
        let Some(b) = self.bodies.get(body) else {
            return Ok(None);
        };
        if b.grounded || b.externally_driven {
            return Ok(Some(0));
        }
        let vars = self.free_body_vars();
        let start = vars.iter().take_while(|&&(bi, _)| bi < body).count();
        let end = start
            + vars[start..]
                .iter()
                .take_while(|&&(bi, _)| bi == body)
                .count();
        if end <= start {
            return Ok(Some(0));
        }
        let cons = self.active_constraints();
        let motion = self.projected_motion(&cons, &vars, start, end)?;
        Ok(Some(motion))
    }

    /// Bodies whose pose changed in the last solve.
    #[must_use]
    pub fn moved_bodies(&self) -> &[usize] {
        &self.last_moved_bodies
    }

    /// True when the last solve moved at least one body.
    #[must_use]
    pub fn solve_moved_anything(&self) -> bool {
        !self.last_moved_bodies.is_empty()
    }

    /// Total solves since creation.
    #[must_use]
    pub fn solve_count(&self) -> u64 {
        self.solve_count
    }

    /// The body order recorded by [`Self::drag_with_priorities`] (empty until the first
    /// prioritized drag).
    #[must_use]
    pub fn solve_order(&self) -> &[usize] {
        &self.solve_order
    }

    // ----------------------------------------------------------- system flags

    /// Sets the auto-constraining flag.
    pub fn set_infer_constraints(&mut self, value: bool) {
        self.infers_constraints = value;
    }

    /// Getter.
    #[must_use]
    pub fn infers_constraints(&self) -> bool {
        self.infers_constraints
    }

    /// Constraint failure analysis — same observable as `unmet_constraints`.
    #[must_use]
    pub fn failure_report(&self) -> Vec<ConstraintHandle> {
        self.unmet_constraints()
    }

    /// Bodies no constraint touches.
    #[must_use]
    pub fn leaf_bodies(&self) -> Vec<usize> {
        (0..self.bodies.len())
            .filter(|&i| {
                !self
                    .constraints
                    .iter()
                    .any(|(_, c)| c.bodies().contains(&i))
            })
            .collect()
    }

    /// Sets whether an interrupt tester is present.
    pub fn set_interruptible(&mut self, value: bool) {
        self.interruptible = value;
    }

    /// Getter.
    #[must_use]
    pub fn is_interruptible(&self) -> bool {
        self.interruptible
    }

    /// Sets the over-constraint check flag.
    pub fn set_overconstraint_check(&mut self, value: bool) {
        self.overconstraint_check = value;
    }

    /// Getter.
    #[must_use]
    pub fn overconstraint_check(&self) -> bool {
        self.overconstraint_check
    }

    /// Sets the system's creation instant (crate-stored).
    pub fn set_created_at(&mut self, t: std::time::SystemTime) {
        self.created_at = Some(t);
    }

    /// Getter.
    #[must_use]
    pub fn created_at(&self) -> Option<std::time::SystemTime> {
        self.created_at
    }

    /// Renumbers every body's id to its index in the system.
    pub fn assign_body_ids(&mut self) {
        for (i, b) in self.bodies.iter_mut().enumerate() {
            b.id = i;
        }
    }

    /// Sets both tolerances.
    pub fn set_tolerances(&mut self, lin: f64, ang: f64) {
        self.tol.set_tolerances(lin, ang);
    }

    /// Getter.
    #[must_use]
    pub fn linear_tolerance(&self) -> f64 {
        self.tol.linear_tolerance()
    }

    /// Getter.
    #[must_use]
    pub fn angular_tolerance(&self) -> f64 {
        self.tol.angular_tolerance()
    }

    /// Tol access.
    #[must_use]
    pub fn tol(&self) -> &Tolerances {
        &self.tol
    }

    /// Sets the host application id.
    pub fn set_host_id(&mut self, id: u32) {
        self.host_id = id;
    }

    /// Getter.
    #[must_use]
    pub fn host_id(&self) -> u32 {
        self.host_id
    }

    /// Sets whether the first dimension is supported.
    pub fn set_first_dimension_support(&mut self, value: bool) {
        self.first_dimension_support = value;
    }

    /// Getter.
    #[must_use]
    pub fn first_dimension_support(&self) -> bool {
        self.first_dimension_support
    }

    /// Sets whether an external collision detector is present.
    pub fn set_collision_detection(&mut self, value: bool) {
        self.collision_detection = value;
    }

    /// Getter.
    #[must_use]
    pub fn collision_detection(&self) -> bool {
        self.collision_detection
    }

    /// Whether the external profile is rigid.
    #[must_use]
    pub fn is_external_profile_rigid(&self) -> bool {
        self.external_profile_rigid
    }

    /// Turns the journal on or off. While it is on, every mutation is journaled as one
    /// call record and every long operation (solves, drags, the freedom analysis, the
    /// least-motion solve, quick-solve arming) as a begin record and an end record.
    pub fn set_journaling(&mut self, value: bool) {
        self.journaling = value;
    }

    /// Sets the transcript manager name.
    pub fn set_journal_sink(&mut self, mgr: Option<String>) {
        self.journal_sink = mgr;
    }

    /// Getter for the transcript manager name.
    #[must_use]
    pub fn journal_sink(&self) -> Option<&str> {
        self.journal_sink.as_deref()
    }

    /// The journal collected so far (typed records — call name plus the complete
    /// arguments and object identities).
    #[must_use]
    pub fn transcript(&self) -> &[JournalRecord] {
        &self.transcript
    }

    /// The solver version string: the crate's own package version unless the host set
    /// one.
    #[must_use]
    pub fn solver_version(&self) -> &str {
        &self.version
    }

    /// Setter for the version string (test/host hook).
    pub fn set_solver_version(&mut self, v: impl Into<String>) {
        self.version = v.into();
    }

    /// Journals one complete call.
    fn journal_call(
        &mut self,
        call: &'static str,
        args: Vec<JournalArg>,
        affected: Vec<usize>,
        rendered: String,
    ) {
        if self.journaling {
            self.transcript.push(JournalRecord {
                call,
                kind: RecordKind::Call,
                args,
                affected,
                snapshot: Vec::new(),
                status: None,
                rendered,
            });
        }
    }

    /// Journals the begin record of a long operation, with every body pose before it.
    fn begin(&mut self, call: &'static str, args: Vec<JournalArg>, rendered: String) {
        if self.journaling {
            let snapshot = self.pose_triples();
            self.transcript.push(JournalRecord {
                call,
                kind: RecordKind::Begin,
                args,
                affected: Vec::new(),
                snapshot,
                status: None,
                rendered,
            });
        }
    }

    /// Journals the end record of a long operation: its status, the bodies it moved and
    /// every body pose after it.
    fn end(&mut self, call: &'static str, status: i32) {
        if self.journaling {
            let snapshot = self.pose_triples();
            self.transcript.push(JournalRecord {
                call,
                kind: RecordKind::End,
                args: Vec::new(),
                affected: self.last_moved_bodies.clone(),
                snapshot,
                status: Some(status),
                rendered: format!("{call}: status {status}"),
            });
        }
    }
}

fn set_geom(c: &mut Constraint2D, g: crate::constraints::BodyPair) {
    match c {
        Constraint2D::EqualPointLineDistances { geom, .. } => *geom = g,
        Constraint2D::PointPointDistance { geom, .. }
        | Constraint2D::PointLineDistance { geom, .. }
        | Constraint2D::LineLineDistance { geom, .. }
        | Constraint2D::SignedLineLineDistance { geom, .. }
        | Constraint2D::SignedPointLineDistance { geom, .. }
        | Constraint2D::Angle { geom, .. }
        | Constraint2D::EqualRadii { geom }
        | Constraint2D::CircleDistance { geom, .. }
        | Constraint2D::SignedCircleDistance { geom, .. }
        | Constraint2D::OffsetCircles { geom, .. }
        | Constraint2D::CoincidentPoints { geom, .. }
        | Constraint2D::TangentCircles { geom, .. }
        | Constraint2D::TangentLineCircle { geom, .. }
        | Constraint2D::PointOnCircle { geom, .. }
        | Constraint2D::RadiusDistance { geom, .. }
        | Constraint2D::SignedPointLineRadius { geom, .. }
        | Constraint2D::SignedPointLineLimit { geom, .. }
        | Constraint2D::PointPointLimit { geom, .. }
        | Constraint2D::PointLineLimit { geom, .. }
        | Constraint2D::PointOnLine { geom, .. }
        | Constraint2D::MirroredPoints { geom, .. }
        | Constraint2D::SymmetricCircles { geom, .. }
        | Constraint2D::SymmetricEllipses { geom, .. }
        | Constraint2D::SymmetricDirections { geom, .. }
        | Constraint2D::SymmetricLines { geom, .. }
        | Constraint2D::PointOnEllipse { geom, .. }
        | Constraint2D::PointOnPolyline { geom, .. }
        | Constraint2D::PointOnBSpline { geom, .. }
        | Constraint2D::PatternSlot { geom, .. }
        | Constraint2D::PatternAxesSlot { geom, .. }
        | Constraint2D::PatternGridSlot { geom, .. }
        | Constraint2D::PointOnCurve { geom, .. }
        | Constraint2D::PerpendicularLineEllipse { geom, .. }
        | Constraint2D::TangentLineEllipse { geom, .. }
        | Constraint2D::TangentCircleEllipse { geom, .. }
        | Constraint2D::TangentEllipses { geom, .. }
        | Constraint2D::EqualEllipses { geom, .. }
        | Constraint2D::TangentCurves { geom, .. }
        | Constraint2D::TangentCircleCurve { geom, .. }
        | Constraint2D::TangentEllipseCurve { geom, .. }
        | Constraint2D::PerpendicularLineBSpline { geom, .. }
        | Constraint2D::TangentLineBSpline { geom, .. }
        | Constraint2D::PerpendicularLineCurve { geom, .. }
        | Constraint2D::TangentLineCurve { geom, .. }
        | Constraint2D::PointPointVarDistance { geom, .. }
        | Constraint2D::PointLineVarDistance { geom, .. }
        | Constraint2D::SignedPointLineVarDistance { geom, .. }
        | Constraint2D::CircleVarDistance { geom, .. }
        | Constraint2D::OffsetCirclesVar { geom, .. } => *geom = g,
    }
}

fn remap_geom(g: &mut crate::constraints::BodyPair, removed: usize, f: impl Fn(usize) -> usize) {
    if let Some(a) = g.body_a {
        if a == removed {
            g.body_a = None;
        } else if a > removed {
            g.body_a = Some(f(a));
        }
    }
    if let Some(b) = g.body_b {
        if b == removed {
            g.body_b = None;
        } else if b > removed {
            g.body_b = Some(f(b));
        }
    }
}

/// Remap every body index a constraint carries: the `geom` pair plus the per-variant body
/// fields (`point_body`, `line1_body`, `line2_body`). Constraints whose indices were all
/// removed by a body deletion never reach this function.
fn remap_body_indices(c: &mut Constraint2D, removed: usize, f: impl Fn(usize) -> usize) {
    let mut g = c.geom();
    remap_geom(&mut g, removed, &f);
    set_geom(c, g);
    match c {
        Constraint2D::PointLineDistance {
            point_body,
            line1_body,
            line2_body,
            ..
        } => {
            *point_body = f(*point_body);
            *line1_body = f(*line1_body);
            *line2_body = f(*line2_body);
        }
        Constraint2D::MirroredPoints {
            line1_body,
            line2_body,
            ..
        } => {
            *line1_body = f(*line1_body);
            *line2_body = f(*line2_body);
        }
        Constraint2D::SymmetricCircles { line_body, .. }
        | Constraint2D::SymmetricEllipses { line_body, .. }
        | Constraint2D::SymmetricDirections { line_body, .. } => *line_body = f(*line_body),
        Constraint2D::SymmetricLines { axis_body, .. } => *axis_body = f(*axis_body),
        Constraint2D::TangentLineCircle {
            tangent_point: Some((b, _)),
            ..
        }
        | Constraint2D::PerpendicularLineEllipse {
            mate: Some((b, _)), ..
        } => *b = f(*b),
        _ => {}
    }
}

/// Journal-record rendering of an id list: `none` when empty, otherwise the comma-joined
/// ids (least-motion begin record).
fn fmt_id_list(ids: &[usize]) -> String {
    if ids.is_empty() {
        "none".to_string()
    } else {
        ids.iter()
            .map(usize::to_string)
            .collect::<Vec<_>>()
            .join(",")
    }
}

/// The typed construction arguments of a constraint — the variant name, the body
/// operands it evaluates against, and the variant's scalar arguments (target value,
/// signed/internal flag). Local points are geometry detail, not object identity; the
/// record keeps the operand bodies and the scalars that change the residual.
fn constraint_journal_args(c: &Constraint2D) -> Vec<JournalArg> {
    let mut args = vec![JournalArg::Text(c.kind_name())];
    let mut push_geom = |g: crate::constraints::BodyPair| {
        if let Some(i) = g.body_a {
            args.push(JournalArg::Body(i));
        }
        if let Some(i) = g.body_b {
            args.push(JournalArg::Body(i));
        }
    };
    match c {
        Constraint2D::EqualPointLineDistances {
            point1_body,
            line1_body,
            point2_body,
            line2_body,
            absolute,
            ..
        } => {
            for b in [point1_body, line1_body, point2_body, line2_body] {
                args.push(JournalArg::Body(*b));
            }
            args.push(JournalArg::Number(f64::from(u8::from(*absolute))));
        }
        Constraint2D::PointPointDistance {
            geom,
            value,
            signed,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Flag(*signed));
        }
        Constraint2D::PointLineDistance {
            geom,
            point_body,
            line1_body,
            line2_body,
            value,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*point_body));
            args.push(JournalArg::Body(*line1_body));
            args.push(JournalArg::Body(*line2_body));
            args.push(JournalArg::Number(*value));
        }
        Constraint2D::LineLineDistance { geom, value, .. }
        | Constraint2D::SignedLineLineDistance { geom, value, .. }
        | Constraint2D::SignedPointLineDistance { geom, value, .. } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
        }
        Constraint2D::Angle {
            geom,
            ty,
            value,
            mode,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(f64::from(ty.code())));
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Number(f64::from(mode.code())));
        }
        Constraint2D::EqualRadii { geom } => push_geom(*geom),
        Constraint2D::PointPointVarDistance { geom, var, .. }
        | Constraint2D::PointLineVarDistance { geom, var, .. }
        | Constraint2D::SignedPointLineVarDistance { geom, var, .. }
        | Constraint2D::CircleVarDistance { geom, var, .. }
        | Constraint2D::OffsetCirclesVar { geom, var, .. } => {
            push_geom(*geom);
            let (own, v) = match *var {
                DimVar::Host(v) => (0.0, v),
                DimVar::Own(v) => (1.0, v),
            };
            args.push(JournalArg::Number(own));
            args.push(JournalArg::Number(v as f64));
        }
        Constraint2D::CoincidentPoints { geom, .. } => push_geom(*geom),
        Constraint2D::TangentCircles {
            geom,
            internal,
            gap,
        } => {
            push_geom(*geom);
            args.push(JournalArg::Flag(*internal));
            args.push(JournalArg::Number(*gap));
        }
        Constraint2D::TangentLineCircle { geom, gap, .. } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*gap));
        }
        Constraint2D::PointOnLine { geom, .. }
        | Constraint2D::PointOnCircle { geom, .. }
        | Constraint2D::SignedPointLineRadius { geom, .. } => push_geom(*geom),
        Constraint2D::RadiusDistance {
            geom, radius_body, ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*radius_body));
        }
        Constraint2D::SignedPointLineLimit {
            geom,
            value,
            at_most,
            ..
        }
        | Constraint2D::PointPointLimit {
            geom,
            value,
            at_most,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Flag(*at_most));
        }
        Constraint2D::PointLineLimit {
            geom,
            point_body,
            line1_body,
            line2_body,
            value,
            at_most,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*point_body));
            args.push(JournalArg::Body(*line1_body));
            args.push(JournalArg::Body(*line2_body));
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Flag(*at_most));
        }
        Constraint2D::MirroredPoints {
            geom,
            line1_body,
            line2_body,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*line1_body));
            args.push(JournalArg::Body(*line2_body));
        }
        Constraint2D::SymmetricCircles {
            geom, line_body, ..
        }
        | Constraint2D::SymmetricEllipses {
            geom, line_body, ..
        }
        | Constraint2D::SymmetricDirections {
            geom, line_body, ..
        }
        | Constraint2D::SymmetricLines {
            geom,
            axis_body: line_body,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*line_body));
        }
        Constraint2D::PointOnPolyline { geom, polyline, .. } => {
            push_geom(*geom);
            for v in &polyline.vertices {
                args.push(JournalArg::Number(v.x));
                args.push(JournalArg::Number(v.y));
            }
            args.push(JournalArg::Flag(polyline.closed));
        }
        Constraint2D::PatternAxesSlot {
            geom,
            second,
            point,
            dirs,
            cell,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*second));
            for v in [
                point.x, point.y, dirs[0].x, dirs[0].y, dirs[1].x, dirs[1].y, cell[0], cell[1],
            ] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::PatternGridSlot {
            geom,
            point,
            origin,
            dir1,
            dir2,
            cell,
            spacing,
            ..
        } => {
            push_geom(*geom);
            for v in [
                point.x, point.y, origin.x, origin.y, dir1.x, dir1.y, dir2.x, dir2.y, cell[0],
                cell[1], spacing[0], spacing[1],
            ] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::PatternSlot {
            geom,
            point,
            centre,
            k,
            radius,
            ..
        } => {
            push_geom(*geom);
            for v in [point.x, point.y, centre.x, centre.y, *k, *radius] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::PointOnBSpline {
            geom,
            curve,
            bias,
            fixed,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(curve.degree as f64));
            for k in &curve.knots {
                args.push(JournalArg::Number(*k));
            }
            for v in &curve.points {
                args.push(JournalArg::Number(v.x));
                args.push(JournalArg::Number(v.y));
            }
            for w in &curve.weights {
                args.push(JournalArg::Number(*w));
            }
            args.push(JournalArg::Number(bias.x));
            args.push(JournalArg::Number(bias.y));
            args.push(JournalArg::Flag(fixed.is_some()));
            args.push(JournalArg::Number(fixed.unwrap_or(0.0)));
        }
        Constraint2D::TangentLineEllipse {
            geom,
            ellipse,
            use_bias,
            bias,
            angle,
            ..
        } => {
            push_geom(*geom);
            for v in [
                ellipse.center.x,
                ellipse.center.y,
                ellipse.major.x,
                ellipse.major.y,
                ellipse.a,
                ellipse.b,
                *angle,
                bias.x,
                bias.y,
            ] {
                args.push(JournalArg::Number(v));
            }
            args.push(JournalArg::Flag(*use_bias));
        }
        Constraint2D::TangentCurves {
            geom, bias1, bias2, ..
        } => {
            push_geom(*geom);
            for v in [bias1.x, bias1.y, bias2.x, bias2.y] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::TangentCircleCurve { geom, bias, .. } => {
            push_geom(*geom);
            args.push(JournalArg::Number(bias.x));
            args.push(JournalArg::Number(bias.y));
        }
        Constraint2D::TangentEllipseCurve {
            geom,
            ellipse,
            bias,
            ..
        } => {
            push_geom(*geom);
            for v in [
                ellipse.center.x,
                ellipse.center.y,
                ellipse.major.x,
                ellipse.major.y,
                ellipse.a,
                ellipse.b,
                bias.x,
                bias.y,
            ] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::EqualEllipses {
            geom,
            ellipse1,
            ellipse2,
        } => {
            push_geom(*geom);
            for e in [ellipse1, ellipse2] {
                for v in [e.center.x, e.center.y, e.major.x, e.major.y, e.a, e.b] {
                    args.push(JournalArg::Number(v));
                }
            }
        }
        Constraint2D::TangentEllipses {
            geom,
            ellipse1,
            ellipse2,
            bias1,
            bias2,
            angle,
            ..
        } => {
            push_geom(*geom);
            for e in [ellipse1, ellipse2] {
                for v in [e.center.x, e.center.y, e.major.x, e.major.y, e.a, e.b] {
                    args.push(JournalArg::Number(v));
                }
            }
            for v in [*angle, bias1.x, bias1.y, bias2.x, bias2.y] {
                args.push(JournalArg::Number(v));
            }
        }
        Constraint2D::TangentCircleEllipse {
            geom,
            ellipse,
            bias,
            angle,
            tangent_point,
            ..
        } => {
            push_geom(*geom);
            for v in [
                ellipse.center.x,
                ellipse.center.y,
                ellipse.major.x,
                ellipse.major.y,
                ellipse.a,
                ellipse.b,
                *angle,
                bias.x,
                bias.y,
            ] {
                args.push(JournalArg::Number(v));
            }
            if let Some((b, _)) = tangent_point {
                args.push(JournalArg::Body(*b));
            }
        }
        Constraint2D::PerpendicularLineEllipse {
            geom,
            ellipse,
            mate,
            angle,
            ..
        } => {
            push_geom(*geom);
            for v in [
                ellipse.center.x,
                ellipse.center.y,
                ellipse.major.x,
                ellipse.major.y,
                ellipse.a,
                ellipse.b,
                *angle,
            ] {
                args.push(JournalArg::Number(v));
            }
            if let Some((b, _)) = mate {
                args.push(JournalArg::Body(*b));
            }
        }
        Constraint2D::PerpendicularLineBSpline {
            geom,
            curve,
            bias,
            fixed,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(curve.degree as f64));
            for k in &curve.knots {
                args.push(JournalArg::Number(*k));
            }
            for v in &curve.points {
                args.push(JournalArg::Number(v.x));
                args.push(JournalArg::Number(v.y));
            }
            args.push(JournalArg::Number(bias.x));
            args.push(JournalArg::Number(bias.y));
            args.push(JournalArg::Flag(fixed.is_some()));
            args.push(JournalArg::Number(fixed.unwrap_or(0.0)));
        }
        Constraint2D::TangentLineBSpline {
            geom, curve, bias, ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(curve.degree as f64));
            for k in &curve.knots {
                args.push(JournalArg::Number(*k));
            }
            for v in &curve.points {
                args.push(JournalArg::Number(v.x));
                args.push(JournalArg::Number(v.y));
            }
            args.push(JournalArg::Number(bias.x));
            args.push(JournalArg::Number(bias.y));
        }
        Constraint2D::PointOnCurve {
            geom, bias, fixed, ..
        }
        | Constraint2D::PerpendicularLineCurve {
            geom, bias, fixed, ..
        }
        | Constraint2D::TangentLineCurve {
            geom, bias, fixed, ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(bias.x));
            args.push(JournalArg::Number(bias.y));
            args.push(JournalArg::Flag(fixed.is_some()));
            args.push(JournalArg::Number(fixed.unwrap_or(0.0)));
        }
        Constraint2D::PointOnEllipse {
            geom,
            ellipse,
            fixed,
            ..
        } => {
            push_geom(*geom);
            for v in [
                ellipse.center.x,
                ellipse.center.y,
                ellipse.major.x,
                ellipse.major.y,
                ellipse.a,
                ellipse.b,
            ] {
                args.push(JournalArg::Number(v));
            }
            args.push(JournalArg::Flag(*fixed));
        }
        Constraint2D::CircleDistance { geom, value, swap }
        | Constraint2D::OffsetCircles { geom, value, swap } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Flag(*swap));
        }
        Constraint2D::SignedCircleDistance { geom, value, .. } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
        }
    }
    args
}

/// Removes `body` from an index list and shifts the indices above it down by one.
fn shift_out(list: &mut Vec<usize>, body: usize) {
    list.retain(|&i| i != body);
    list.iter_mut().filter(|i| **i > body).for_each(|i| *i -= 1);
}

/// The ids sorted and without duplicates.
fn sorted_unique(mut ids: Vec<usize>) -> Vec<usize> {
    ids.sort_unstable();
    ids.dedup();
    ids
}

/// The numeric status a solve result reports.
fn status_of(result: &Result<SolveReport, SolverError>) -> i32 {
    match result {
        Ok(r) => r.status.as_i32(),
        Err(e) => e.status().as_i32(),
    }
}

/// The identity frame.
const IDENTITY: (f64, f64, f64) = (0.0, 0.0, 0.0);

/// `outer × inner`: the pose `inner`, given in the frame `outer`, in `outer`'s parent
/// frame.
fn compose(outer: (f64, f64, f64), inner: (f64, f64, f64)) -> (f64, f64, f64) {
    let (ox, oy, oa) = outer;
    let (ix, iy, ia) = inner;
    let (cos, sin) = (oa.cos(), oa.sin());
    (ox + cos * ix - sin * iy, oy + sin * ix + cos * iy, oa + ia)
}

/// The inverse frame: `compose(invert(t), compose(t, p)) == p`.
fn invert(t: (f64, f64, f64)) -> (f64, f64, f64) {
    let (x, y, a) = t;
    let (cos, sin) = (a.cos(), a.sin());
    (-(cos * x + sin * y), sin * x - cos * y, -a)
}

/// Euclidean norm, non-finite-propagating: a NaN row makes the norm NaN, an infinite one
/// infinite, so the convergence tests reject a poisoned pose.
fn l2_norm(v: &[f64]) -> f64 {
    let mut mx = 0.0f64;
    for r in v {
        if r.is_nan() {
            return f64::NAN;
        }
        mx = mx.max(r.abs());
    }
    if mx == 0.0 || !mx.is_finite() {
        return mx;
    }
    let mut s = 0.0f64;
    for r in v {
        let t = r / mx;
        s += t * t;
    }
    mx * s.sqrt()
}

/// One numeric problem the solve attempts work on: a residual norm and a correction step
/// at a point of the variable space.
trait AttemptProblem {
    /// Number of unknowns.
    fn unknowns(&self) -> usize;
    /// The equation norm at `x`.
    fn norm_at(&mut self, x: &[f64]) -> Result<f64, SolverError>;
    /// The correction step at `x` (the minimum-norm solution of the independent rows of
    /// `J dx = -r`); `None` when the linear solve fails, which ends the attempt.
    fn step_at(&mut self, x: &[f64]) -> Result<Option<Vec<f64>>, SolverError>;
    /// The steepest-descent direction of the squared equation norm at `x`, `−2 Jᵀ r`;
    /// `None` when the problem offers none (the least-motion descent is then skipped).
    fn descent_at(&mut self, _x: &[f64]) -> Option<Vec<f64>> {
        None
    }
    /// Rescales every body's rotation unknowns in `x` to unit length.
    fn normalize(&self, _x: &mut [f64]) {}
    /// Whether every constraint passes the strict met test at `x`.
    fn accepted_at(&mut self, x: &[f64]) -> bool;
    /// Resets the unknowns the row build overwrites before a step (the square-root
    /// variables of the signed circle distances).
    fn refresh(&mut self, _x: &mut [f64]) {}
}

/// One Newton unknown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unknown {
    /// The first rotation unknown of a body (`norm·cos θ`).
    P0(usize),
    /// The second rotation unknown of a body (`−norm·sin θ`).
    P1(usize),
    /// A body's translation.
    X(usize),
    Y(usize),
    /// A body's angle (the rank diagnostics differentiate by the angle).
    Angle(usize),
    /// A variable radius, by the body whose value it is (the root of a merged set).
    Radius(usize),
    /// An auxiliary variable, by id.
    Aux(usize),
    /// A free dimension variable.
    Dim(DimVar),
}

impl Unknown {
    /// The body the unknown belongs to (none for a radius or an auxiliary variable).
    fn body(self) -> Option<usize> {
        match self {
            Self::P0(b) | Self::P1(b) | Self::X(b) | Self::Y(b) | Self::Angle(b) => Some(b),
            Self::Radius(_) | Self::Aux(_) | Self::Dim(_) => None,
        }
    }

    /// The diagnostic unknown of a `(body, axis)` pair.
    fn from_axis((b, axis): (usize, Axis)) -> Self {
        match axis {
            Axis::Tx => Self::X(b),
            Axis::Ty => Self::Y(b),
            Axis::Rot => Self::Angle(b),
        }
    }
}

/// One row group of a Newton solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RowItem {
    /// A body's normalisation row `|(p0, p1)| − 1`.
    Norm(usize),
    /// The equation rows of the constraint at this index.
    Con(usize),
    /// One row per equation of the equation system.
    Equations,
    /// The row of the variable bound at this index: `x − bound` while broken, else zero.
    Limit(usize),
}

/// The unknowns and row order of one Newton solve.
#[derive(Clone, Debug, PartialEq)]
struct Layout {
    unknowns: Vec<Unknown>,
    rows: Vec<RowItem>,
}

/// Every body pose (with its rotation length) and radius, saved before a solve.
#[derive(Clone, Debug, PartialEq)]
struct Snapshot {
    poses: Vec<(f64, f64, f64, f64)>,
    radii: Vec<f64>,
    /// The helper bodies' poses.
    helpers: Vec<(f64, f64, f64, f64)>,
    /// The auxiliary variables.
    aux: Vec<f64>,
}

/// The values the equations are evaluated at: per body the unknowns `(p0, p1, tx, ty)`,
/// the radii, and the root of each radius.
#[derive(Clone, Debug, PartialEq)]
struct State {
    poses: Vec<[f64; 4]>,
    radii: Vec<f64>,
    roots: Vec<usize>,
    /// Whether each body's radius is a solve variable.
    variable: Vec<bool>,
    aux: Vec<f64>,
    /// The dimension variables' values.
    dims: dimensions::PerSystem<Vec<f64>>,
    least_motion: bool,
    lin: f64,
    ang: f64,
}

impl State {
    fn read(&self, u: Unknown) -> f64 {
        match u {
            Unknown::P0(b) => self.poses[b][0],
            Unknown::P1(b) => self.poses[b][1],
            Unknown::X(b) => self.poses[b][2],
            Unknown::Y(b) => self.poses[b][3],
            Unknown::Angle(b) => (-self.poses[b][1]).atan2(self.poses[b][0]),
            Unknown::Radius(r) => self.radii[r],
            Unknown::Aux(id) => self.aux[id],
            Unknown::Dim(v) => self.dims.read(v),
        }
    }

    fn write(&mut self, u: Unknown, v: f64) {
        match u {
            Unknown::P0(b) => self.poses[b][0] = v,
            Unknown::P1(b) => self.poses[b][1] = v,
            Unknown::X(b) => self.poses[b][2] = v,
            Unknown::Y(b) => self.poses[b][3] = v,
            Unknown::Angle(b) => {
                let n = self.poses[b][0].hypot(self.poses[b][1]);
                self.poses[b][0] = n * v.cos();
                self.poses[b][1] = -n * v.sin();
            }
            Unknown::Radius(r) => {
                for (i, root) in self.roots.iter().enumerate() {
                    if *root == r {
                        self.radii[i] = v;
                    }
                }
            }
            Unknown::Aux(id) => self.aux[id] = v,
            Unknown::Dim(id) => self.dims.write(id, v),
        }
    }

    /// The plain-value context.
    fn ctx(&self) -> EvalCtx<'_> {
        EvalCtx {
            st: self,
            seed: None,
        }
    }
}

/// A [`State`] as an evaluation context, optionally seeding one unknown's derivative.
#[derive(Clone, Copy, Debug)]
struct EvalCtx<'a> {
    st: &'a State,
    seed: Option<Unknown>,
}

impl<R: Real> Ctx<R> for EvalCtx<'_> {
    fn pose(&self, b: usize) -> Pose<R> {
        let [p0, p1, tx, ty] = self.st.poses[b];
        let d = |u: Unknown| if self.seed == Some(u) { 1.0 } else { 0.0 };
        let (dp0, dp1) = if self.seed == Some(Unknown::Angle(b)) {
            // d/dθ of norm·(cos θ, −sin θ).
            (p1, -p0)
        } else {
            (d(Unknown::P0(b)), d(Unknown::P1(b)))
        };
        Pose::from_unknowns(
            R::dual(p0, dp0),
            R::dual(p1, dp1),
            R::dual(tx, d(Unknown::X(b))),
            R::dual(ty, d(Unknown::Y(b))),
        )
    }

    fn radius(&self, b: usize) -> R {
        let seeded = self.seed == Some(Unknown::Radius(self.st.roots[b]));
        R::dual(self.st.radii[b], if seeded { 1.0 } else { 0.0 })
    }

    fn lin(&self) -> f64 {
        self.st.lin
    }

    fn ang(&self) -> f64 {
        self.st.ang
    }

    fn aux(&self, id: usize) -> R {
        let seeded = self.seed == Some(Unknown::Aux(id));
        R::dual(self.st.aux[id], if seeded { 1.0 } else { 0.0 })
    }

    fn dim(&self, id: DimVar, slope: f64) -> R {
        let seeded = self.seed == Some(Unknown::Dim(id));
        R::dual(self.st.dims.read(id), if seeded { slope } else { 0.0 })
    }

    fn radius_variable(&self, body: usize) -> bool {
        self.st.variable.get(body).copied().unwrap_or(false)
    }

    fn least_motion(&self) -> bool {
        self.st.least_motion
    }
}

/// Whether the equations of `c` depend on the unknown `u`.
fn depends_on(c: &Constraint2D, u: Unknown, st: &State) -> bool {
    match u {
        Unknown::Radius(r) => {
            c.uses_radius()
                && c.bodies()
                    .iter()
                    .any(|&b| st.roots.get(b).is_some_and(|&root| root == r))
        }
        Unknown::Aux(id) => c.aux_ids().contains(&id),
        Unknown::Dim(id) => c.reads_dim(id),
        other => other.body().is_some_and(|b| c.bodies().contains(&b)),
    }
}

/// The equation rows of `cons` at `st`, plus the Jacobian columns over `unknowns` (exact
/// derivatives, one dual-number pass per unknown), with no normalisation rows: the rank
/// diagnostics' matrix.
fn equation_jacobian(cons: &[Constraint2D], st: &State, unknowns: &[Unknown]) -> Vec<f64> {
    let rows: usize = cons.iter().map(Constraint2D::eq_rows).sum();
    let n = unknowns.len();
    let mut jac = vec![0.0; rows * n];
    let mut buf = Vec::new();
    for (j, &u) in unknowns.iter().enumerate() {
        let ctx = EvalCtx { st, seed: Some(u) };
        let mut off = 0;
        for c in cons {
            let k = c.eq_rows();
            if depends_on(c, u, st) {
                buf.clear();
                buf.resize(k, Dual::c(0.0));
                c.equations_in(&ctx, &mut buf);
                for (r, v) in buf.iter().enumerate() {
                    jac[(off + r) * n + j] = v.d;
                }
            }
            off += k;
        }
    }
    jac
}

/// The constraint system as an [`AttemptProblem`] over a [`Layout`].
struct SystemProblem<'a> {
    system: &'a mut ConstraintSystem,
    cons: &'a [Constraint2D],
    layout: &'a Layout,
    /// The state before the solve; the unknowns overwrite it.
    base: State,
    weight: &'a [f64],
    /// The linear solves use the column-pivoting path (chosen once per solve).
    column_pivoting: bool,
    /// The equation system, evaluated at the trial values of its free variables.
    eqs: std::cell::RefCell<crate::equations::EquationSystem>,
}

impl SystemProblem<'_> {
    /// The equations' sketch rows at the dimension-variable values of `st`.
    fn equation_rows(&self, st: &State) -> Vec<(f64, Vec<f64>)> {
        let mut e = self.eqs.borrow_mut();
        let x: Vec<f64> = e
            .free_variables()
            .iter()
            .map(|&v| st.dims.host[v])
            .collect();
        e.load_free(&x);
        e.sketch_rows()
    }

    /// The equations' residual sum at the dimension-variable values of `st`.
    fn equation_residual(&self, st: &State) -> f64 {
        let mut e = self.eqs.borrow_mut();
        let x: Vec<f64> = e
            .free_variables()
            .iter()
            .map(|&v| st.dims.host[v])
            .collect();
        e.load_free(&x);
        e.residual_sum()
    }

    fn state_at(&self, x: &[f64]) -> State {
        let mut st = self.base.clone();
        for (&u, &v) in self.layout.unknowns.iter().zip(x) {
            st.write(u, v);
        }
        // A free parameter on a closed host curve is wrapped into the range as it is
        // written to the curve.
        for c in self.cons {
            if let Constraint2D::PointOnCurve {
                curve,
                param,
                fixed: None,
                ..
            } = c
                && self.layout.unknowns.contains(&Unknown::Aux(*param))
            {
                let (lo, hi) = curve.range();
                st.aux[*param] =
                    crate::geom::wrap_host_param(st.aux[*param], lo, hi, curve.is_closed(), st.lin);
            }
            let hosts: Vec<(&dyn crate::geom::HostCurve, usize)> = match c {
                Constraint2D::TangentCurves {
                    curve1,
                    curve2,
                    aux,
                    ..
                } => vec![(curve1.as_ref(), aux[0]), (curve2.as_ref(), aux[1])],
                Constraint2D::TangentCircleCurve { curve, aux, .. } => {
                    vec![(curve.as_ref(), aux[0])]
                }
                Constraint2D::TangentEllipseCurve { curve, aux, .. } => {
                    vec![(curve.as_ref(), aux[1])]
                }
                _ => Vec::new(),
            };
            for (curve, k) in hosts {
                if self.layout.unknowns.contains(&Unknown::Aux(k)) {
                    let (lo, hi) = curve.range();
                    st.aux[k] =
                        crate::geom::wrap_host_param(st.aux[k], lo, hi, curve.is_closed(), st.lin);
                }
            }
        }
        st
    }

    /// The scalar error of each constraint (the length of its residual rows) and each
    /// normalisation residual, in row order.
    fn errors(&self, st: &State) -> Vec<f64> {
        let ctx = st.ctx();
        let mut out = Vec::with_capacity(self.layout.rows.len());
        let mut rows = Vec::new();
        for item in &self.layout.rows {
            match *item {
                RowItem::Norm(b) => {
                    let [p0, p1, ..] = st.poses[b];
                    out.push(p0.hypot(p1) - 1.0);
                }
                RowItem::Con(i) => {
                    let c = &self.cons[i];
                    c.residuals(0, ctx, &mut rows);
                    out.push(l2_norm(&rows[..c.rows()]));
                }
                RowItem::Equations => out.push(self.equation_residual(st)),
                RowItem::Limit(k) => out.push(self.limit_value(k, st).abs()),
            }
        }
        out
    }

    /// The Newton rows at `st` and their Jacobian over the layout's unknowns (row-major),
    /// with the row count.
    fn jacobian(&self, st: &State) -> (Vec<f64>, usize) {
        let rows: usize = self
            .layout
            .rows
            .iter()
            .map(|item| match *item {
                RowItem::Norm(_) => 1,
                RowItem::Con(i) => self.cons[i].eq_rows(),
                RowItem::Equations => self.eqs.borrow().equation_count(),
                RowItem::Limit(_) => 1,
            })
            .sum();
        let n = self.layout.unknowns.len();
        let lin = self.system.tol.linear_tolerance();
        let eq_rows = if self.layout.rows.contains(&RowItem::Equations) {
            self.equation_rows(st)
        } else {
            Vec::new()
        };
        let mut jac = vec![0.0; rows * n];
        let mut buf = Vec::new();
        for (j, &u) in self.layout.unknowns.iter().enumerate() {
            let ctx = EvalCtx { st, seed: Some(u) };
            let mut off = 0;
            for item in &self.layout.rows {
                match *item {
                    RowItem::Norm(b) => {
                        let [p0, p1, ..] = st.poses[b];
                        let mut len = p0.hypot(p1);
                        if len.abs() <= lin {
                            len = 1.0;
                        }
                        jac[off * n + j] = match u {
                            Unknown::P0(ub) if ub == b => p0 / len,
                            Unknown::P1(ub) if ub == b => p1 / len,
                            _ => 0.0,
                        };
                        off += 1;
                    }
                    RowItem::Con(i) => {
                        let c = &self.cons[i];
                        let k = c.eq_rows();
                        if depends_on(c, u, st) {
                            buf.clear();
                            buf.resize(k, Dual::c(0.0));
                            c.equations_in(&ctx, &mut buf);
                            for (r, v) in buf.iter().enumerate() {
                                jac[(off + r) * n + j] = v.d;
                            }
                        }
                        off += k;
                    }
                    RowItem::Equations => {
                        for (r, (_, g)) in eq_rows.iter().enumerate() {
                            if let Unknown::Dim(DimVar::Host(v)) = u {
                                jac[(off + r) * n + j] = g[v];
                            }
                        }
                        off += eq_rows.len();
                    }
                    RowItem::Limit(k) => {
                        let l = &self.system.dim_limits[k];
                        if u == Unknown::Dim(l.var) && self.limit_value(k, st) != 0.0 {
                            jac[off * n + j] = 1.0;
                        }
                        off += 1;
                    }
                }
            }
        }
        (jac, rows)
    }

    /// The Newton rows' values at `st`.
    fn equation_values(&self, st: &State) -> Vec<f64> {
        let ctx = st.ctx();
        let mut out = Vec::new();
        for item in &self.layout.rows {
            match *item {
                RowItem::Norm(b) => {
                    let [p0, p1, ..] = st.poses[b];
                    out.push(p0.hypot(p1) - 1.0);
                }
                RowItem::Con(i) => {
                    let off = out.len();
                    self.cons[i].equations(off, ctx, &mut out);
                }
                RowItem::Equations => {
                    out.extend(self.equation_rows(st).into_iter().map(|(v, _)| v));
                }
                RowItem::Limit(k) => out.push(self.limit_value(k, st)),
            }
        }
        out
    }

    /// The row of variable bound `k` at `st`.
    fn limit_value(&self, k: usize, st: &State) -> f64 {
        let l = &self.system.dim_limits[k];
        l.error(st.dims.read(l.var))
    }
}

impl AttemptProblem for SystemProblem<'_> {
    fn unknowns(&self) -> usize {
        self.layout.unknowns.len()
    }

    fn norm_at(&mut self, x: &[f64]) -> Result<f64, SolverError> {
        let st = self.state_at(x);
        Ok(l2_norm(&self.errors(&st)))
    }

    fn step_at(&mut self, x: &[f64]) -> Result<Option<Vec<f64>>, SolverError> {
        let st = self.state_at(x);
        let r = self.equation_values(&st);
        let (mut jac, rows) = self.jacobian(&st);
        let n = self.layout.unknowns.len();
        // The priority weights scale the columns before the solve; with `J W y = −r` the
        // step is `W y`, so a smaller weight takes a smaller share of the correction.
        for (vi, &w) in self.weight.iter().enumerate() {
            for row in 0..rows {
                jac[row * n + vi] *= w;
            }
        }
        let neg: Vec<f64> = r.iter().map(|v| -*v).collect();
        let solved = if self.column_pivoting {
            linsolve::solve_column_pivoting(&jac, &neg, rows, n)
        } else {
            linsolve::solve(&jac, &neg, rows, n)
        };
        match solved {
            Ok(dx) => Ok(Some(
                dx.iter().zip(self.weight).map(|(d, w)| d * w).collect(),
            )),
            Err(linsolve::LinearFailure::NonFinite) => Err(SolverError::Numerical),
            Err(linsolve::LinearFailure::DegenerateFiller) => Ok(None),
        }
    }

    fn descent_at(&mut self, x: &[f64]) -> Option<Vec<f64>> {
        let st = self.state_at(x);
        let r = self.equation_values(&st);
        let (jac, rows) = self.jacobian(&st);
        let n = self.layout.unknowns.len();
        let mut g = vec![0.0; n];
        for (row, &ri) in r.iter().enumerate().take(rows) {
            for (j, gj) in g.iter_mut().enumerate() {
                *gj -= 2.0 * jac[row * n + j] * ri;
            }
        }
        Some(g)
    }

    fn normalize(&self, x: &mut [f64]) {
        let unknowns = &self.layout.unknowns;
        for (i, &u) in unknowns.iter().enumerate() {
            let Unknown::P0(b) = u else { continue };
            if self.system.any_body(b).scalable {
                continue;
            }
            let Some(j) = unknowns.iter().position(|&v| v == Unknown::P1(b)) else {
                continue;
            };
            let len = x[i].hypot(x[j]);
            if len > 0.0 {
                x[i] /= len;
                x[j] /= len;
            }
        }
    }

    fn refresh(&mut self, x: &mut [f64]) {
        let mut st = self.state_at(x);
        ConstraintSystem::refresh_square_roots(&mut st, self.cons);
        for (&u, v) in self.layout.unknowns.iter().zip(x.iter_mut()) {
            if let Unknown::Aux(id) = u {
                *v = st.aux[id];
            }
        }
    }

    fn accepted_at(&mut self, x: &[f64]) -> bool {
        let mut st = self.state_at(x);
        // The met test runs after every solved body's rotation is re-orthogonalised to
        // unit length, so a length the normalisation row did not reach counts against the
        // constraints.
        for &u in &self.layout.unknowns {
            if let Unknown::P0(b) = u
                && !self.system.any_body(b).scalable
            {
                let [p0, p1, ..] = st.poses[b];
                let len = p0.hypot(p1);
                if len > 0.0 {
                    st.poses[b][0] = p0 / len;
                    st.poses[b][1] = p1 / len;
                }
            }
        }
        let ctx = st.ctx();
        let mut rows = Vec::new();
        let lin = self.system.tol.linear_tolerance();
        let equations_met = !self.layout.rows.contains(&RowItem::Equations) || {
            let r = self.equation_residual(&st);
            r < lin && -lin < r
        };
        // The final check reads every active constraint: one built as never met fails it.
        equations_met
            && !self.system.has_never_met()
            && self.system.own_rows_met(ctx)
            && self.system.limits_met(&st.dims)
            && self.cons.iter().all(|c| {
                if let Some(met) = c.angle_met(&ctx) {
                    return met;
                }
                c.residuals(0, ctx, &mut rows);
                self.system.rows_satisfied(c, &rows)
            })
    }
}

/// How one attempt ended.
#[derive(Clone, Debug, PartialEq)]
struct AttemptOutcome {
    /// Steps taken.
    steps: usize,
    /// Equation norm at the returned point.
    norm: f64,
    /// The attempt reached its threshold (step or residual norm), or settled at a
    /// residual of at most [`SETTLED_NORM`].
    converged: bool,
}

/// Steps the least-motion descent may take; the step after the last one is computed and
/// dropped.
const DESCENT_STEPS: usize = 20;

/// The weight of the pull back toward the starting point in the descent direction.
const DESCENT_ANCHOR: f64 = 0.01;

/// Step halvings per descent step.
const DESCENT_HALVINGS: usize = 10;

/// The least-motion descent that runs before the solve attempts when a least-motion solve
/// changes a distance (see [`ConstraintSystem::min_movement_solve`]). From `x0` it follows
/// `g + 0.01 (x − x0)`, `g = −2 Jᵀ r` the steepest descent of the squared equation rows, with
/// a step of `norm · min(1, 1/|g|)` (`1/|g|` only above `1e-9`) halved up to ten times until
/// the norm falls by `1e-9`. It stops when `|g|` or the norm reaches the threshold (`1e-12`,
/// `1e-9` with `single_attempt`), when no step lowers the norm, when the norm exceeds
/// [`DIVERGENCE_NORM`], or after [`DESCENT_STEPS`] steps, and returns the last point it
/// accepted with every body's rotation rescaled to unit length; the solve attempts start
/// there.
fn least_motion_descent<P: AttemptProblem>(
    p: &mut P,
    x0: &[f64],
    single_attempt: bool,
) -> Result<Vec<f64>, SolverError> {
    let threshold = if single_attempt {
        ATTEMPT_THRESHOLDS[1]
    } else {
        ATTEMPT_THRESHOLDS[0]
    };
    let mut x = x0.to_vec();
    let mut norm = p.norm_at(&x)?;
    if !norm.is_finite() || norm <= threshold {
        return Ok(x);
    }
    p.refresh(&mut x);
    let Some(mut g) = p.descent_at(&x) else {
        return Ok(x);
    };
    let mut steps = 0;
    loop {
        let dir: Vec<f64> = g
            .iter()
            .zip(x.iter().zip(x0))
            .map(|(gi, (xi, oi))| gi + DESCENT_ANCHOR * (xi - oi))
            .collect();
        let g_norm = l2_norm(&g);
        if g_norm <= threshold || norm <= threshold {
            break;
        }
        let scale = if g_norm > 1e-9 { 1.0 / g_norm } else { 1.0 };
        let mut t = if scale * norm <= norm {
            scale * norm
        } else {
            norm
        };
        let mut accepted = None;
        let mut last = norm;
        for _ in 0..DESCENT_HALVINGS {
            let trial: Vec<f64> = x.iter().zip(&dir).map(|(xi, di)| xi + t * di).collect();
            last = p.norm_at(&trial)?;
            if last <= norm - 1e-9 {
                accepted = Some(trial);
                break;
            }
            t *= 0.5;
        }
        if norm < last && norm <= SETTLED_NORM {
            break;
        }
        let Some(next) = accepted else { break };
        if last > DIVERGENCE_NORM || steps >= DESCENT_STEPS {
            break;
        }
        steps += 1;
        x = next;
        norm = last;
        p.refresh(&mut x);
        let Some(next_g) = p.descent_at(&x) else {
            break;
        };
        g = next_g;
    }
    p.normalize(&mut x);
    Ok(x)
}

/// One solve attempt from `x0` against `threshold`. The first attempt (`first`) halves
/// a step that multiplies the norm by more than 100 (up to [`MAX_HALVINGS`] times, below
/// [`HALVING_UNKNOWN_LIMIT`] unknowns) and keeps its previous point when a step makes a
/// settled norm grow; a later attempt runs a parabolic line search through the norms at
/// 0, ½ and 1 of the step. The attempt stops after [`STEP_LIMIT`] steps, when the norm
/// exceeds [`DIVERGENCE_NORM`], when the step or the norm falls to the threshold, or — from
/// step [`STAGNATION_FROM_STEP`] on — when a step lowers the norm by less than 1%.
fn run_attempt<P: AttemptProblem>(
    p: &mut P,
    x0: Vec<f64>,
    threshold: f64,
    first: bool,
    linear_tol: f64,
) -> Result<(Vec<f64>, AttemptOutcome), SolverError> {
    let mut x = x0;
    let mut norm = p.norm_at(&x)?;
    if !norm.is_finite() {
        return Err(SolverError::Numerical);
    }
    if norm <= threshold {
        return Ok((
            x,
            AttemptOutcome {
                steps: 0,
                norm,
                converged: true,
            },
        ));
    }
    let n = p.unknowns();
    let mut steps = 0;
    let mut converged = false;
    while steps < STEP_LIMIT {
        p.refresh(&mut x);
        let Some(mut dx) = p.step_at(&x)? else {
            break;
        };
        let trial = |dx: &[f64], f: f64| -> Vec<f64> {
            x.iter().zip(dx).map(|(xi, di)| xi + f * di).collect()
        };
        let mut x_new = trial(&dx, 1.0);
        let mut new_norm = p.norm_at(&x_new)?;
        if first {
            if new_norm > norm && norm <= SETTLED_NORM {
                // The previous point is as good as it gets: keep it.
                steps += 1;
                converged = true;
                break;
            }
            if new_norm > 100.0 * norm && n < HALVING_UNKNOWN_LIMIT {
                for _ in 0..MAX_HALVINGS {
                    dx.iter_mut().for_each(|d| *d *= 0.5);
                    x_new = trial(&dx, 1.0);
                    new_norm = p.norm_at(&x_new)?;
                    if new_norm <= 100.0 * norm {
                        break;
                    }
                }
            }
        } else {
            let half = p.norm_at(&trial(&dx, 0.5))?;
            let den = 4.0 * new_norm - 8.0 * half + 4.0 * norm;
            if den.abs() >= linear_tol {
                let mut alpha = (new_norm - 4.0 * half + 3.0 * norm) / den;
                if alpha < 0.01 {
                    alpha = 0.01;
                } else if alpha > 1.0 {
                    alpha = 0.5;
                }
                x_new = trial(&dx, alpha);
                new_norm = p.norm_at(&x_new)?;
                dx.iter_mut().for_each(|d| *d *= alpha);
            }
            if new_norm > norm {
                let Some(again) = p.step_at(&x)? else {
                    break;
                };
                dx = again;
                dx.iter_mut().for_each(|d| *d *= 0.01);
                x_new = trial(&dx, 1.0);
                new_norm = p.norm_at(&x_new)?;
            }
        }
        if !new_norm.is_finite() {
            return Err(SolverError::Numerical);
        }
        steps += 1;
        let step_norm = l2_norm(&dx);
        let decrease = (norm - new_norm) / norm;
        x = x_new;
        norm = new_norm;
        if norm > DIVERGENCE_NORM {
            break;
        }
        if step_norm <= threshold || norm <= threshold {
            converged = true;
            break;
        }
        if steps >= STAGNATION_FROM_STEP && decrease < 0.01 {
            break;
        }
    }
    Ok((
        x,
        AttemptOutcome {
            steps,
            norm,
            converged,
        },
    ))
}

/// How the solve attempts ended.
#[derive(Clone, Debug, PartialEq)]
enum AttemptsOutcome {
    /// Every constraint is met at `x`.
    Accepted {
        x: Vec<f64>,
        steps: usize,
        norm: f64,
        attempts: usize,
    },
    /// The attempts gave up with a constraint unmet.
    Rejected { steps: usize, attempts: usize },
}

/// The solve attempts from `x0`: the first against `1e-12` with step halving, the second
/// against `1e-9` with the line search; with `single_attempt` only one attempt, against
/// `1e-9` with step halving. Each attempt starts from `x0`. An attempt that converges is
/// accepted when every constraint is met and rejects the solve otherwise; an attempt that
/// gives up without converging hands over to the next attempt, and the last one is
/// accepted when every constraint is met.
fn solve_attempts<P: AttemptProblem>(
    p: &mut P,
    x0: &[f64],
    single_attempt: bool,
    linear_tol: f64,
) -> Result<AttemptsOutcome, SolverError> {
    let plan: &[(f64, bool)] = if single_attempt {
        &[(ATTEMPT_THRESHOLDS[1], true)]
    } else {
        &[
            (ATTEMPT_THRESHOLDS[0], true),
            (ATTEMPT_THRESHOLDS[1], false),
        ]
    };
    let mut steps = 0;
    for (i, &(threshold, first)) in plan.iter().enumerate() {
        let (x, outcome) = run_attempt(p, x0.to_vec(), threshold, first, linear_tol)?;
        steps += outcome.steps;
        let last = i + 1 == plan.len();
        if outcome.converged || last {
            if p.accepted_at(&x) {
                return Ok(AttemptsOutcome::Accepted {
                    x,
                    steps,
                    norm: outcome.norm,
                    attempts: i + 1,
                });
            }
            return Ok(AttemptsOutcome::Rejected {
                steps,
                attempts: i + 1,
            });
        }
    }
    Ok(AttemptsOutcome::Rejected {
        steps,
        attempts: plan.len(),
    })
}

/// 2-norm of column `col` of the row-major matrix `work` over rows `from..rows`,
/// computed with the max-entry factored out so the sum of squares cannot overflow.
/// Inputs are validated finite by the caller; the result is non-finite only for
/// entries near the double range, which the callers reject.
fn column_norm(work: &[f64], rows: usize, cols: usize, col: usize, from: usize) -> f64 {
    let mut mx = 0.0f64;
    for r in from..rows {
        mx = mx.max(work[r * cols + col].abs());
    }
    if mx == 0.0 {
        return 0.0;
    }
    let mut s = 0.0f64;
    for r in from..rows {
        let t = work[r * cols + col] / mx;
        s += t * t;
    }
    mx * s.sqrt()
}

/// Shared rank-revealing least-squares solver for `A x ≈ b`, via a column-pivoted
/// Householder QR (complete orthogonal decomposition) on `A` itself. The numerical
/// rank is the number of pivots whose column norm exceeds `1e-12 * max |A|` — the
/// policy is explicit and shared by solving and diagnostics. Eliminating on `A`
/// directly (not on the normal equations `AᵀA`) keeps the condition number
/// unsquared, so a direction weaker than the square root of the cutoff still
/// pivots (`A = diag(1, 1e-7)` has rank 2). Pivoting covers whole columns; the
/// retained pivots give the particular solution by back-substitution, and the free
/// columns are projected out to minimise `‖x‖` over the whole solution set, so
/// redundant or inconsistent rows spread the correction instead of discarding it.
/// Both the Newton step and the DOF rank come from this one routine, so pivoting
/// cannot corrupt one path and leave the other.
///
/// Non-finite inputs or a non-finite solution are [`SolverError::Numerical`]; a
/// legitimate rank-deficient result (including rank zero) is `Ok`.
fn ls_solve(
    a: &[f64],
    b: &[f64],
    rows: usize,
    cols: usize,
) -> Result<(Vec<f64>, usize), SolverError> {
    if rows == 0 || cols == 0 {
        return Ok((vec![0.0; cols], 0));
    }
    // Validate every input entry before any arithmetic: a NaN or infinity would
    // otherwise be erased or shuffled by the scan maxima below.
    for v in &a[..rows * cols] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    for v in &b[..rows] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    // The factored R (upper triangle), the reflector-transformed right-hand side
    // and the column permutation come from the shared COD factorization.
    let mut qb = b[..rows].to_vec();
    let cod = cod_factor(a, Some(&mut qb), rows, cols)?;
    let work = &cod.work;
    let perm = &cod.perm;
    let rank = cod.rank;
    // Particular solution: back-substitute the retained pivots (diagonal |R_ii| >
    // eps by the pivot check); free positions stay zero.
    let mut x = vec![0.0f64; cols];
    for i in (0..rank).rev() {
        let mut s = qb[i];
        for j in (i + 1)..rank {
            s -= work[i * cols + j] * x[j];
        }
        x[i] = s / work[i * cols + i];
    }
    if rank < cols {
        // Minimum-norm projection over the free positions: null-space bases n[f]
        // (one per free position f). Minimise ‖x_p + N y‖²: (NᵀN) y = -Nᵀ x_p
        // (NᵀN is non-singular: the bases carry an identity block at the free
        // positions).
        let k = cols - rank;
        let bases = cod_null_bases(&cod);
        let mut gf = vec![0.0f64; k * (k + 1)];
        for i in 0..k {
            for j in 0..k {
                let mut s = 0.0;
                for basis in bases.iter() {
                    s += basis[i] * basis[j];
                }
                gf[i * (k + 1) + j] = s;
            }
            let mut s = 0.0;
            for (basis, &xr) in bases.iter().zip(x.iter()) {
                s += basis[i] * xr;
            }
            gf[i * (k + 1) + k] = -s;
        }
        // Small dense solve with partial pivoting.
        for col in 0..k {
            let mut best = col;
            for r in (col + 1)..k {
                if gf[r * (k + 1) + col].abs() > gf[best * (k + 1) + col].abs() {
                    best = r;
                }
            }
            if best != col {
                for c in 0..(k + 1) {
                    gf.swap(col * (k + 1) + c, best * (k + 1) + c);
                }
            }
            let piv = gf[col * (k + 1) + col];
            if !piv.is_finite() || piv == 0.0 {
                return Err(SolverError::Numerical);
            }
            for r in (col + 1)..k {
                let f = gf[r * (k + 1) + col] / piv;
                if f != 0.0 {
                    for c in col..(k + 1) {
                        gf[r * (k + 1) + c] -= f * gf[col * (k + 1) + c];
                    }
                }
            }
        }
        let mut u = vec![0.0f64; k];
        for i in (0..k).rev() {
            let mut s = gf[i * (k + 1) + k];
            for j in (i + 1)..k {
                s -= gf[i * (k + 1) + j] * u[j];
            }
            u[i] = s / gf[i * (k + 1) + i];
        }
        for i in 0..k {
            for r in 0..cols {
                x[r] += bases[r][i] * u[i];
            }
        }
    }
    // Scatter through the column permutation and validate the solution: an
    // overflowed value is a numerical error, never a successful step.
    let mut out = vec![0.0f64; cols];
    for i in 0..cols {
        out[perm[i]] = x[i];
        if !out[perm[i]].is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    Ok((out, rank))
}

/// The result of a column-pivoted Householder COD factorization: the factored
/// upper triangle, the column permutation and the numerical rank.
struct Cod {
    /// Factored upper triangle (upper triangle of R), row-major with stride
    /// `cols`; rows at and below `rank` are numerically zero.
    work: Vec<f64>,
    /// Column permutation: permuted position `i` holds original column `perm[i]`.
    perm: Vec<usize>,
    /// Number of pivots retained (numerical rank).
    rank: usize,
    /// Column count the factorization was taken over.
    cols: usize,
}

/// Column-pivoted Householder COD factorization of `a` (row-major rows × cols).
/// The numerical rank is the number of pivots whose column norm exceeds
/// `1e-12 * max|a|` — the explicit policy shared by solving and diagnostics
/// ([`ls_solve`], [`null_space`]). `qb`, when given, is reflector-transformed
/// alongside so the caller can back-substitute the factored system. Inputs must
/// be finite — the pivot-scan maxima would otherwise erase or shuffle
/// non-finite entries; callers validate.
fn cod_factor(
    a: &[f64],
    mut qb: Option<&mut [f64]>,
    rows: usize,
    cols: usize,
) -> Result<Cod, SolverError> {
    let mut scale = 0.0f64;
    for v in &a[..rows * cols] {
        scale = scale.max(v.abs());
    }
    let eps = 1e-12 * scale;
    let mut work = a[..rows * cols].to_vec();
    let mut perm: Vec<usize> = (0..cols).collect();
    let mut rank = 0usize;
    for k in 0..rows.min(cols) {
        // Column pivot: the largest column norm among columns k..cols over the
        // remaining rows k..rows.
        let mut best = k;
        let mut best_norm = column_norm(&work, rows, cols, k, k);
        if !best_norm.is_finite() {
            return Err(SolverError::Numerical);
        }
        for j in (k + 1)..cols {
            let nrm = column_norm(&work, rows, cols, j, k);
            if !nrm.is_finite() {
                return Err(SolverError::Numerical);
            }
            if nrm > best_norm {
                best_norm = nrm;
                best = j;
            }
        }
        if best_norm <= eps {
            // Every remaining column is numerically zero over the remaining rows.
            break;
        }
        if best != k {
            // The whole column moves: the rows above `k` hold the already-factored
            // upper triangle of R, and those entries belong to the same original
            // columns — leaving them behind would splice two different columns
            // together and break the factorisation.
            for r in 0..rows {
                work.swap(r * cols + k, r * cols + best);
            }
            perm.swap(k, best);
        }
        // Householder reflection zeroing work[k+1..rows, k]: v = x - alpha·e1 with
        // alpha = -sign(x0)·‖x‖ (‖x‖ is `best_norm` after the swap). A zero v means
        // the column already lies on the axis; nothing to apply.
        let x0 = work[k * cols + k];
        let alpha = if x0 >= 0.0 { -best_norm } else { best_norm };
        let mut v = vec![0.0f64; rows - k];
        v[0] = x0 - alpha;
        for r in (k + 1)..rows {
            v[r - k] = work[r * cols + k];
        }
        let mut vv = 0.0f64;
        for &vi in &v {
            vv += vi * vi;
        }
        if !vv.is_finite() {
            return Err(SolverError::Numerical);
        }
        if vv > 0.0 {
            let beta = 2.0 / vv;
            // Apply the reflection to the remaining columns and the right-hand side.
            for j in k..cols {
                let mut dot = 0.0f64;
                for i in 0..(rows - k) {
                    dot += v[i] * work[(k + i) * cols + j];
                }
                let f = beta * dot;
                if f != 0.0 {
                    for i in 0..(rows - k) {
                        work[(k + i) * cols + j] -= f * v[i];
                    }
                }
            }
            if let Some(qb) = qb.as_deref_mut() {
                let mut dot = 0.0f64;
                for i in 0..(rows - k) {
                    dot += v[i] * qb[k + i];
                }
                let f = beta * dot;
                if f != 0.0 {
                    for i in 0..(rows - k) {
                        qb[k + i] -= f * v[i];
                    }
                }
            }
        }
        rank += 1;
    }
    Ok(Cod {
        work,
        perm,
        rank,
        cols,
    })
}

/// Null-space bases of a COD factorization, in PERMUTED column coordinates:
/// `bases[i][idx]`, one basis vector per free position `rank + idx`, with an
/// identity block at the free positions and top part `-R⁻¹·R[:, f]`. Rows at
/// and below `rank` are numerically zero for these columns — that is why the
/// pivot scan stopped — so the truncated bases are exact to the rank policy.
fn cod_null_bases(cod: &Cod) -> Vec<Vec<f64>> {
    let k = cod.cols.saturating_sub(cod.rank);
    let mut bases = vec![vec![0.0f64; k]; cod.cols];
    for (idx, f) in (cod.rank..cod.cols).enumerate() {
        bases[f][idx] = 1.0;
        for i in (0..cod.rank).rev() {
            let mut s = -cod.work[i * cod.cols + f];
            for j in (i + 1)..cod.rank {
                s -= cod.work[i * cod.cols + j] * bases[j][idx];
            }
            bases[i][idx] = s / cod.work[i * cod.cols + i];
        }
    }
    bases
}

/// Null-space basis of the COD factorization in ORIGINAL column coordinates:
/// `basis[col][idx]`, one vector per free column (nullity `cols - rank`).
/// Shares the numerical-rank policy of [`ls_solve`] (the same `1e-12 * max|a|`
/// pivot threshold); non-finite inputs are [`SolverError::Numerical`]. Used by the
/// per-body motion diagnostics: the dimension of the projection of these bases
/// onto a set of columns is how many independent directions that column set can
/// move while every row stays satisfied.
fn null_space(a: &[f64], rows: usize, cols: usize) -> Result<Vec<Vec<f64>>, SolverError> {
    for v in &a[..rows * cols] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    let cod = cod_factor(a, None, rows, cols)?;
    let bases = cod_null_bases(&cod);
    let k = cod.cols.saturating_sub(cod.rank);
    let mut out = vec![vec![0.0f64; k]; cols];
    for (i, &p) in cod.perm.iter().enumerate() {
        for idx in 0..k {
            out[p][idx] = bases[i][idx];
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::{BodyPair, Local};
    use crate::rigid::RigidBody;

    fn pp(a: usize, b: usize, value: f64) -> Constraint2D {
        Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(a),
                body_b: Some(b),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        }
    }

    #[test]
    fn layout_visits_bodies_breadth_first_over_the_constraint_graph() {
        // Body 0 grounded; constraints 1-3 then 3-2: body 1 opens the group, body 3 joins
        // through the first constraint, body 2 through the second.
        let mut s = ConstraintSystem::new();
        let mut g = RigidBody::new(0, 0.0, 0.0, 0.0);
        g.set_grounded(true);
        s.add_body(g);
        for i in 1..4 {
            s.add_body(RigidBody::new(i, i as f64, 0.0, 0.0));
        }
        s.bodies[2].lock_rotation();
        let cons = vec![pp(1, 3, 1.0), pp(3, 2, 1.0), pp(0, 0, 0.0)];
        let l = s.solve_layout(&cons, &[1, 2, 3], None, &[]);
        use Unknown::{P0, P1, X, Y};
        assert_eq!(
            l.unknowns,
            vec![
                P0(1),
                P1(1),
                X(1),
                Y(1),
                P0(3),
                P1(3),
                X(3),
                Y(3),
                X(2),
                Y(2)
            ]
        );
        // The rotation-locked body has no normalisation row; the constraint between
        // grounded geometry comes last.
        assert_eq!(
            l.rows,
            vec![
                RowItem::Norm(1),
                RowItem::Con(0),
                RowItem::Norm(3),
                RowItem::Con(1),
                RowItem::Con(2)
            ]
        );
    }

    #[test]
    fn a_variable_radius_is_solved_as_an_unknown() {
        // Two grounded circles 3 apart, radius 1 fixed and radius 1 variable: external
        // tangency moves only the variable radius, to 2.
        let mut s = ConstraintSystem::new();
        for (i, x) in [(0, 0.0), (1, 3.0)] {
            let mut b = RigidBody::new(i, x, 0.0, 0.0);
            b.set_grounded(true);
            s.add_body(b);
        }
        s.set_radius(0, 1.0).unwrap();
        s.set_radius(1, 1.0).unwrap();
        s.set_radius_variable(1, true).unwrap();
        s.add_constraint(Constraint2D::TangentCircles {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            internal: false,
            gap: 0.0,
        })
        .unwrap();
        s.solve().unwrap();
        assert!((s.radius(1).unwrap() - 2.0).abs() < 1e-9);
        assert_eq!(s.radius(0), Some(1.0));
    }

    #[test]
    fn a_failed_solve_rolls_the_variable_radius_back() {
        let mut s = ConstraintSystem::new();
        for (i, x) in [(0, 0.0), (1, 3.0), (2, 10.0)] {
            let mut b = RigidBody::new(i, x, 0.0, 0.0);
            b.set_grounded(true);
            s.add_body(b);
        }
        s.set_radius(0, 1.0).unwrap();
        s.set_radius(1, 1.0).unwrap();
        s.set_radius_variable(1, true).unwrap();
        s.add_constraint(Constraint2D::TangentCircles {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            internal: false,
            gap: 0.0,
        })
        .unwrap();
        // Two grounded points 10 apart can never be 1 apart: the solve fails.
        s.add_constraint(pp(0, 2, 1.0)).unwrap();
        assert!(matches!(s.solve(), Err(SolverError::Inconsistent { .. })));
        assert_eq!(s.radius(1), Some(1.0));
    }

    #[test]
    fn a_solved_rotation_keeps_a_unit_length() {
        // Turning body 1 a quarter turn about its origin against a grounded body.
        let mut s = ConstraintSystem::new();
        let mut g = RigidBody::new(0, 0.0, 0.0, 0.0);
        g.set_grounded(true);
        s.add_body(g);
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.add_constraint(Constraint2D::angle(
            BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            Local::dir(1.0, 0.0),
            Local::dir(1.0, 0.0),
            0,
            std::f64::consts::FRAC_PI_2,
            0,
        ))
        .unwrap();
        s.solve().unwrap();
        let b = s.body(1).unwrap();
        assert!((b.angle.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-4);
        assert!((b.norm - 1.0).abs() < 1e-9, "norm {}", b.norm);
    }

    #[test]
    fn the_jacobian_holds_exact_derivatives() {
        // Point-line distance and an angle on bodies turned and scaled off unit length:
        // the dual-number columns match central differences of the equation values.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.3, -0.2, 0.4));
        s.add_body(RigidBody::new(1, 2.0, 1.0, -0.7));
        s.bodies[1].norm = 1.2;
        let cons = vec![
            Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                point: Local::pt(0.5, 0.25),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 2.0),
                line2_body: 1,
                value: 0.5,
            },
            Constraint2D::angle(
                BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                Local::dir(1.0, 0.0),
                Local::dir(0.0, 1.0),
                0,
                1.0,
                0,
            ),
        ];
        let st = s.state();
        let us = [
            Unknown::P0(0),
            Unknown::P1(1),
            Unknown::X(1),
            Unknown::Y(0),
            Unknown::Angle(1),
        ];
        let jac = equation_jacobian(&cons, &st, &us);
        let values = |st: &State| {
            let mut out = Vec::new();
            for c in &cons {
                let off = out.len();
                c.equations(off, st.ctx(), &mut out);
            }
            out
        };
        let h = 1e-6;
        for (j, &u) in us.iter().enumerate() {
            let (mut plus, mut minus) = (st.clone(), st.clone());
            plus.write(u, st.read(u) + h);
            minus.write(u, st.read(u) - h);
            let (vp, vm) = (values(&plus), values(&minus));
            for r in 0..2 {
                let fd = (vp[r] - vm[r]) / (2.0 * h);
                assert!(
                    (jac[r * us.len() + j] - fd).abs() < 1e-7,
                    "row {r} unknown {u:?}: {} vs {fd}",
                    jac[r * us.len() + j]
                );
            }
        }
    }

    fn two_bodies() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        s
    }

    #[test]
    fn solve_pulls_bodies_to_the_target_distance() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        let report = s.solve().unwrap();
        assert!(report.converged);
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    #[test]
    fn coincident_points_meet() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        // The coincidence joins the two bodies; where they meet depends on the solver's
        // free-variable choice (the minimum-norm step splits the movement).
        assert!((b0.x - b1.x).abs() < 1e-6 && (b0.y - b1.y).abs() < 1e-6);
    }

    #[test]
    fn grounded_body_does_not_move() {
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 1.0, 1.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 5.0, 5.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 2.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        s.solve().unwrap();
        let b0 = s.body(0).unwrap();
        assert_eq!((b0.x, b0.y), (1.0, 1.0));
        let b1 = s.body(1).unwrap();
        // Distance from (1,1) to b1 is 2.
        let d = (b1.x - 1.0).hypot(b1.y - 1.0);
        assert!((d - 2.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn least_motion_solve_reports_its_status() {
        // A new distance between free bodies is moved in: Solved.
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        assert_eq!(
            s.least_motion_solve(Some(h.id), 0.0002, true),
            ConstraintStatus::Solved
        );
        assert!(s.all_constraints_met());
        // Between two grounded bodies the same constraint cannot be met: Inconsistent,
        // nothing moves.
        let mut g = two_bodies();
        g.set_grounded(0, true).unwrap();
        g.set_grounded(1, true).unwrap();
        let hg = g
            .add_constraint(s.constraint(h.id).unwrap().clone())
            .unwrap();
        assert_eq!(
            g.least_motion_solve(Some(hg.id), 0.0002, true),
            ConstraintStatus::Inconsistent
        );
        assert_eq!((g.body(1).unwrap().x, g.body(1).unwrap().y), (3.0, 4.0));
    }

    #[test]
    fn drag_pins_the_dragged_body() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.drag(1, (7.0, 7.0, 0.0)).unwrap();
        let b1 = s.body(1).unwrap();
        assert_eq!((b1.x, b1.y), (7.0, 7.0));
        // Body 0 followed the coincidence to the drag target.
        let b0 = s.body(0).unwrap();
        assert!((b0.x - 7.0).abs() < 1e-6 && (b0.y - 7.0).abs() < 1e-6);
    }

    #[test]
    fn solve_body_moves_the_requested_body() {
        // The requested body is the movable one. Ground body 0, put body 1 at
        // distance 5 from a target of 10, and solve body 1: it must move to the target
        // distance while body 0 stays put.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        let report = s.solve_body(1).unwrap();
        assert!(report.converged);
        let b1 = s.body(1).unwrap();
        let d = (b1.x - 0.0).hypot(b1.y - 0.0);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn empty_subsets_are_empty_problems() {
        // An empty subset is an empty problem, not a fall-back to the whole system.
        // Unsatisfiable constraints must NOT be pulled on by a one-body solve of a body
        // they do not touch, nor by a quick solve with no changed bodies.
        // solve_body of a body no constraint touches: empty subset, empty problem.
        let mut t = two_bodies();
        let report = t.solve_body(1).unwrap();
        assert!(report.converged);
        assert_eq!(t.body(1).unwrap().x, 3.0);
        assert_eq!(t.body(1).unwrap().y, 4.0);
        // Light solve with nothing changed: empty subset, nothing moves.
        t.arm_quick_solve();
        let report = t.quick_solve().unwrap();
        assert!(report.converged);
        assert_eq!(t.body(1).unwrap().x, 3.0);
        // An unsatisfiable distance on two GROUNDED bodies genuinely fails its own
        // solve — the empty-problem path above did not paper over a real violation.
        let mut u = two_bodies();
        u.body_mut(0).unwrap().set_grounded(true);
        u.body_mut(1).unwrap().set_grounded(true);
        u.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(u.solve().is_err());
    }

    #[test]
    fn failed_drag_clears_the_external_flag() {
        // A failed drag must not leave the temporary `externally_driven` flag
        // set. Two grounded bodies with an unsatisfiable distance: the drag pins body 1,
        // nothing movable remains, the residual check fails.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().set_grounded(true);
        s.body_mut(1).unwrap().set_grounded(true);
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(s.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(!s.body(1).unwrap().externally_driven);
    }

    #[test]
    fn drag_restores_a_preexisting_external_flag() {
        // The external-positioning flag belongs to the drag only for the
        // duration of the solve — a body the caller had already pinned must come back
        // pinned. Both starting values on both outcomes (the failed-drag test above
        // covers false+failure; the three remaining quadrants here).
        let unsatisfiable = |s: &mut ConstraintSystem| {
            s.body_mut(0).unwrap().set_grounded(true);
            s.body_mut(1).unwrap().set_grounded(true);
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        };
        // Pre-pinned + success: stays pinned.
        let mut s = two_bodies();
        s.body_mut(1).unwrap().externally_driven = true;
        assert!(s.drag(1, (7.0, 7.0, 0.0)).is_ok());
        assert!(s.body(1).unwrap().externally_driven);
        // Pre-pinned + failure: stays pinned.
        let mut f = two_bodies();
        unsatisfiable(&mut f);
        f.body_mut(1).unwrap().externally_driven = true;
        assert!(f.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(f.body(1).unwrap().externally_driven);
        // Free + success: cleared.
        let mut g = two_bodies();
        assert!(g.drag(1, (5.0, 5.0, 0.0)).is_ok());
        assert!(!g.body(1).unwrap().externally_driven);
        // Free + failure: cleared.
        let mut h = two_bodies();
        unsatisfiable(&mut h);
        assert!(h.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(!h.body(1).unwrap().externally_driven);
    }

    #[test]
    fn drag_reports_the_dragged_body_as_changed() {
        // The dragged body's own movement is part of change tracking — the snapshot
        // must be taken before the target is applied.
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.drag(1, (7.0, 7.0, 0.0)).unwrap();
        assert!(
            s.moved_bodies().contains(&1),
            "dragged body missing from change tracking: {:?}",
            s.moved_bodies()
        );
    }

    #[test]
    fn drag_with_priorities_changes_the_step_distribution() {
        // The solve order must actually feed the solve. Two over-constrained
        // distance rows with two movable bodies: the priority weights shift which body
        // absorbs the error, so the two orders must land on different poses.
        let drag_result = |order_ids: [i32; 3]| {
            let mut s = ConstraintSystem::new();
            for (i, pos) in [(0.0, 0.0), (1.0, 0.0), (10.0, 10.0)]
                .into_iter()
                .enumerate()
            {
                let mut b = RigidBody::new(i, pos.0, pos.1, 0.0);
                b.solve_rank = order_ids[i];
                s.add_body(b);
            }
            for (g1, g2, value) in [(0, 1, 3.0), (0, 2, 3.0)] {
                s.add_constraint(Constraint2D::PointPointDistance {
                    geom: BodyPair {
                        body_a: Some(g1),
                        body_b: Some(g2),
                    },
                    local1: Local::pt(0.0, 0.0),
                    local2: Local::pt(0.0, 0.0),
                    value,
                    signed: false,
                    dir: Local::pt(1.0, 0.0),
                })
                .unwrap();
            }
            // Pin body 2 in place; bodies 0 and 1 absorb the constraint error.
            s.drag_with_priorities(2, (10.0, 10.0, 0.0)).unwrap();
            let b0 = s.body(0).unwrap();
            let b1 = s.body(1).unwrap();
            (b0.x, b0.y, b1.x, b1.y)
        };
        let first = drag_result([0, 1, 2]);
        let second = drag_result([1, 0, 2]);
        assert_ne!(first, second, "solve order had no observable effect");
    }

    #[test]
    fn solve_by_dependencies_never_moves_an_earlier_body() {
        // Body order: body 0 is solved first (no constraint to an earlier body, so it
        // stays), then body 1 is placed against it.
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        s.solve_by_dependencies().unwrap();
        assert!(s.all_constraints_met());
        assert_eq!((s.body(0).unwrap().x, s.body(0).unwrap().y), (0.0, 0.0));
        let (x1, y1) = (s.body(1).unwrap().x, s.body(1).unwrap().y);
        assert!((x1.hypot(y1) - 10.0).abs() <= s.linear_tolerance());
        // No body is left grounded.
        assert!(!s.body(0).unwrap().grounded && !s.body(1).unwrap().grounded);
    }

    #[test]
    fn dependency_order_is_body_order_and_reports_unmet_earlier_constraints() {
        let dist = |a: usize, b: usize, value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(a),
                body_b: Some(b),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let mut s = ConstraintSystem::new();
        for (i, pos) in [(0.0, 0.0), (10.0, 0.0), (5.0, 5.0)]
            .into_iter()
            .enumerate()
        {
            let mut b = RigidBody::new(i, pos.0, pos.1, 0.0);
            b.dependency_a = if i == 0 { Some(2) } else { None };
            s.add_body(b);
        }
        assert_eq!(s.dependency_order(), vec![0, 1, 2]);
        // Body 2 cannot be 3 from both bodies 0 and 1 (they are 10 apart and stay put).
        let a = s.add_constraint(dist(0, 2, 3.0)).unwrap();
        let b = s.add_constraint(dist(1, 2, 3.0)).unwrap();
        assert!(matches!(
            s.solve_by_dependencies(),
            Err(SolverError::Inconsistent { .. })
        ));
        assert_eq!((s.body(0).unwrap().x, s.body(1).unwrap().x), (0.0, 10.0));
        let statuses = [
            s.handle(a.id).unwrap().status,
            s.handle(b.id).unwrap().status,
        ];
        assert!(
            statuses.contains(&ConstraintStatus::Inconsistent),
            "{statuses:?}"
        );
    }

    #[test]
    fn fully_constrained_detects_the_dof_balance() {
        let mut s = two_bodies();
        // One body free (3 DOF), one grounded: 3 DOF total. A coincidence (2 rows) + distance (1)
        // removes all 3.
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.bodies[0] = anchored;
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert!(!s.is_fully_constrained().unwrap());
        s.add_constraint(Constraint2D::angle(
            BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            Local::pt(1.0, 0.0),
            Local::pt(1.0, 0.0),
            0,
            0.0,
            0,
        ))
        .unwrap();
        assert!(s.is_fully_constrained().unwrap());
    }

    #[test]
    fn angle_congruent_mod_two_pi_is_satisfied() {
        // An orientation a full turn away from the target is the same angle —
        // the wrapped residual vanishes, the pose is already satisfied, and the
        // solve must not move the body.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        let value = std::f64::consts::PI - 0.3;
        let free = RigidBody::new(1, 1.0, 0.0, value - 2.0 * std::f64::consts::PI);
        s.add_body(free);
        s.add_constraint(Constraint2D::angle(
            BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            Local::pt(1.0, 0.0),
            Local::pt(1.0, 0.0),
            0,
            value,
            0,
        ))
        .unwrap();
        assert!(s.all_constraints_met());
        let before = s.body(1).unwrap().angle;
        s.solve().unwrap();
        let after = s.body(1).unwrap().angle;
        assert!(
            (after - before).abs() < 1e-9,
            "angle moved {before} -> {after}"
        );
        assert!(s.all_constraints_met());
    }

    #[test]
    fn rigid_clusters_group_connected_bodies() {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 5.0, 5.0, 0.0));
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        let groups = s.rigid_clusters();
        assert_eq!(groups.len(), 2);
        assert!(groups.iter().any(|g| g == &vec![0, 1]));
        assert!(groups.iter().any(|g| g == &vec![2]));
    }

    /// A long chain of sequential two-body constraints builds a parent chain
    /// as deep as the chain during the union loop (compression never runs there);
    /// the grouping pass then walks it. The iterative find keeps this off the
    /// stack — the recursive form exhausted it at this depth in debug builds.
    #[test]
    fn rigid_clusters_survive_a_long_chain() {
        const N: usize = 300_000;
        let mut s = ConstraintSystem::new();
        for i in 0..N {
            s.add_body(RigidBody::new(i, i as f64, 0.0, 0.0));
        }
        for i in 0..N - 1 {
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(i),
                    body_b: Some(i + 1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        }
        let groups = s.rigid_clusters();
        assert_eq!(groups.len(), 1, "the whole chain is one rigid set");
        assert_eq!(groups[0].len(), N);
    }

    #[test]
    fn remove_body_drops_its_constraints() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        s.remove_body(0).unwrap();
        assert!(s.handle(h.id).is_none());
        assert_eq!(s.bodies.len(), 1);
    }

    #[test]
    fn remove_body_renumbers_surviving_indices() {
        // Three bodies; the constraint touches bodies 1 and 2 only. Deleting body 0 must
        // shift the constraint's indices down to 0 and 1, and the residual must then be
        // evaluated against the surviving bodies.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 9.0, 9.0, 0.0)); // deleted; not referenced
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 4.0, 0.0, 0.0));
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(1),
                    body_b: Some(2),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.remove_body(0).unwrap();
        assert_eq!(s.bodies.len(), 2);
        let hc = s.handle(h.id).unwrap();
        assert_eq!(hc.body_a, Some(0));
        assert_eq!(hc.body_b, Some(1));
        // The constraint now enforces distance 1 between the surviving bodies (was 4).
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 1.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    #[test]
    fn remove_body_renumbers_extra_body_fields() {
        // A point-on-line constraint carries body indices outside the geom pair; the
        // renumber must cover them too. Point on body 2, line from bodies 1 and 2.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 7.0, 7.0, 0.0)); // deleted; not referenced
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0)); // line point 1
        s.add_body(RigidBody::new(2, 0.0, 0.0, 0.0)); // point body + line point 2
        let c = Constraint2D::PointOnLine {
            geom: BodyPair {
                body_a: Some(2),
                body_b: Some(1),
            },
            point: Local::pt(0.0, 1.0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
        };
        let h = s.add_constraint(c).unwrap();
        s.remove_body(0).unwrap();
        assert_eq!(s.constraints.len(), 1);
        // After the shift the point is on body 1 and the line spans bodies 0 and 1.
        let Constraint2D::PointOnLine { geom, .. } = &s.constraints[0].1 else {
            panic!("expected a point-on-line constraint")
        };
        assert_eq!(geom.body_a, Some(1));
        assert_eq!(geom.body_b, Some(0));
        assert_eq!(s.handle(h.id).unwrap().body_a, Some(1));
        assert_eq!(s.handle(h.id).unwrap().body_b, Some(0));
        assert!(s.constraints[0].1.bodies().contains(&0));
        assert!(s.constraints[0].1.bodies().contains(&1));
        assert!(!s.constraints[0].1.bodies().contains(&2));
    }

    #[test]
    fn add_constraint_rejects_missing_or_out_of_range_operands() {
        // Insertion validates operands — a missing geometry pair or an out-of-range
        // body index would panic residual evaluation later.
        let mut s = two_bodies();
        let out_of_range = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(7),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap_err();
        assert!(matches!(out_of_range, SolverError::InvalidHandle));
        let missing_pair = s
            .add_constraint(Constraint2D::angle(
                BodyPair {
                    body_a: None,
                    body_b: Some(1),
                },
                Local::pt(1.0, 0.0),
                Local::pt(1.0, 0.0),
                0,
                0.0,
                0,
            ))
            .unwrap_err();
        assert!(matches!(missing_pair, SolverError::InvalidHandle));
        let out_of_range_field = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 9,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap_err();
        assert!(matches!(out_of_range_field, SolverError::InvalidHandle));
        // A valid constraint is still accepted, and a PointLineDistance whose stored pair is
        // metadata (unused by evaluation) passes on its explicit fields alone.
        assert!(
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .is_ok()
        );
        assert!(
            s.add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: None,
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .is_ok()
        );
        // The OPTIONAL metadata indices are validated too — a PointLineDistance whose
        // stored (unevaluated) geom pair carries an out-of-range index is rejected,
        // while a present IN-RANGE metadata index is accepted.
        let out_of_range_metadata = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(7),
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap_err();
        assert!(matches!(out_of_range_metadata, SolverError::InvalidHandle));
        assert!(
            s.add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(1),
                    body_b: Some(0),
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .is_ok()
        );
        assert_eq!(s.constraints.len(), 3);
    }

    #[test]
    fn remove_body_rebuilds_handle_metadata_and_updates_groups() {
        // A PointLineDistance whose stored geometry pair references the deleted body while its
        // explicit operands survive must keep its constraint but never keep stale handle
        // metadata; the cached body-index collections are remapped in the same operation.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 2.0, 0.0, 0.0)); // deleted
        let h = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(2),
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap();
        let gid = s.add_group(vec![0, 1, 2]);
        let empty_gid = s.add_group(vec![2]);
        s.remove_body(2).unwrap();
        // The constraint survives (its evaluated bodies do not include the deletion)...
        assert_eq!(s.constraints.len(), 1);
        // ...and the handle metadata is rebuilt from the remapped constraint: the stored
        // pair entry that referenced the deleted body is gone, never stale.
        let hc = s.handle(h.id).unwrap();
        assert_eq!(hc.body_a, None);
        assert_eq!(hc.body_b, None);
        // The groups cache was updated in the same operation. The group emptied by the
        // deletion keeps its slot with an empty membership (slots are stable).
        assert_eq!(s.group_bodies(gid), Some([0, 1].as_slice()));
        assert_eq!(s.group_bodies(empty_gid), Some(<&[usize]>::default()));
        // The surviving constraint still evaluates without panicking.
        let mut rows = Vec::new();
        let c = &s.constraints[0].1;
        let pose = crate::constraints::pose_fn(&s.bodies, &s.radii);
        c.residuals(0, pose, &mut rows);
        assert!(rows.iter().all(|r| r.is_finite()));
    }

    #[test]
    fn group_ids_survive_deletions() {
        // The dispatch vector — groups 0=[0], 1=[1]; deleting body 0 used to drop
        // the (now empty) group 0 and shift group 1 into its slot, so group_bodies(1)
        // returned None even though group 1 still existed.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        let g0 = s.add_group(vec![0]);
        let g1 = s.add_group(vec![1]);
        assert_eq!(g0, 0);
        assert_eq!(g1, 1);
        s.remove_body(0).unwrap();
        // Group 1 kept its id and now addresses the renumbered body 0.
        assert_eq!(s.group_bodies(g1), Some([0].as_slice()));
        // The emptied group 0 keeps its slot with an empty membership.
        assert_eq!(s.group_bodies(g0), Some(<&[usize]>::default()));
        // Deleting group 0 empties its slot without moving group 1.
        s.remove_group(g0).unwrap();
        assert_eq!(s.group_bodies(g0), None);
        assert_eq!(s.group_bodies(g1), Some([0].as_slice()));
        // A second delete of the same id is InvalidHandle.
        assert_eq!(s.remove_group(g0), Err(SolverError::InvalidHandle));
        // A new group takes a fresh slot; deleted ids are never reused.
        let g2 = s.add_group(vec![0]);
        assert_eq!(g2, 2);
    }

    #[test]
    fn quick_solve_arms_against_the_saved_pose() {
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 2.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        // Snapshot body 1, then move it: it counts as changed.
        s.body_mut(1).unwrap().save_pose();
        s.body_mut(1).unwrap().set_transform(9.0, 0.0, 0.0);
        s.arm_quick_solve();
        // Not armed without the init call.
        let mut fresh = two_bodies();
        assert!(fresh.quick_solve().is_err());
        // The quick solve pulls the changed body back to the target distance.
        let report = s.quick_solve().unwrap();
        assert!(report.converged);
        let b1 = s.body(1).unwrap();
        let d = b1.x.abs();
        assert!((d - 2.0).abs() < 1e-6, "distance {d}");
        // A second quick solve without re-arming fails.
        assert!(s.quick_solve().is_err());
    }

    #[test]
    fn transcript_journals_when_activated() {
        let mut s = two_bodies();
        s.set_journaling(true);
        s.solve().unwrap();
        s.explode(0.5);
        // A solve is a long operation (begin and end records); explode is one call.
        let t = s.transcript();
        assert_eq!(t.len(), 3);
        assert_eq!((t[0].call, t[0].kind), ("solve", RecordKind::Begin));
        assert_eq!((t[1].call, t[1].kind), ("solve", RecordKind::End));
        assert_eq!((t[2].call, t[2].kind), ("explode", RecordKind::Call));
        assert!(t[2].starts_with("explode"), "{t:?}");
        s.set_journaling(false);
        s.solve().unwrap();
        assert_eq!(s.transcript().len(), 3);
    }

    /// Typed records carry the complete call arguments and object identities: two
    /// creations with different targets produce different records, and drag, one-body
    /// solve and activation are recorded with their arguments. Every record also has a
    /// readable line.
    #[test]
    fn journal_records_carry_complete_typed_arguments() {
        let mut s = two_bodies();
        s.set_journaling(true);
        let mk = |value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let h1 = s.add_constraint(mk(5.0)).unwrap();
        let h2 = s.add_constraint(mk(7.0)).unwrap();
        s.set_handle_active(h1.id, false).unwrap();
        // The solve outcomes are not the subject here — the records are journaled
        // before the solve runs, whatever its convergence.
        let _ = s.drag(1, (0.5, -1.5, 0.25));
        let _ = s.solve_body(0);
        s.set_value(h2.id, 9.0).unwrap();
        let t = s.transcript();
        let rec = |name: &str| {
            t.iter()
                .find(|r| r.call == name)
                .unwrap_or_else(|| panic!("no {name} record in {t:?}"))
        };
        // Creation records differ in their typed arguments, not just the handle id.
        let creations: Vec<&JournalRecord> =
            t.iter().filter(|r| r.call == "add_constraint").collect();
        assert_eq!(creations.len(), 2);
        assert_ne!(creations[0].args, creations[1].args);
        assert_eq!(creations[0].args[0], JournalArg::Handle(h1.id));
        assert_eq!(creations[0].args[1], JournalArg::Text("PointPointDistance"));
        assert!(creations[0].args.contains(&JournalArg::Body(0)));
        assert!(creations[0].args.contains(&JournalArg::Body(1)));
        assert!(creations[0].args.contains(&JournalArg::Number(5.0)));
        assert!(creations[1].args.contains(&JournalArg::Number(7.0)));
        // Activation.
        assert_eq!(
            rec("set_handle_active").args,
            vec![JournalArg::Handle(h1.id), JournalArg::Flag(false)]
        );
        // Drag — body plus the full target.
        assert_eq!(
            rec("drag").args,
            vec![
                JournalArg::Body(1),
                JournalArg::Number(0.5),
                JournalArg::Number(-1.5),
                JournalArg::Number(0.25),
            ]
        );
        // One-body solve — the body operand.
        assert_eq!(rec("solve_body").args, vec![JournalArg::Body(0)]);
        // Value change — handle plus the new target.
        assert_eq!(
            rec("set_value").args,
            vec![JournalArg::Handle(h2.id), JournalArg::Number(9.0)]
        );
        // The readable line names the call and its arguments.
        assert!(
            t.iter()
                .any(|r| r.call == "set_value" && r.to_string().starts_with("set_value(handle=")),
            "{t:?}"
        );
    }

    /// The begin record's typed arguments in order: the new constraint, the excluded
    /// bodies, the mode word, the redundancy-check flag, the disturbed-constraint output
    /// slot, the disturbance tolerance and the restore flag.
    #[test]
    fn least_motion_begin_record_arguments_follow_the_call_order() {
        let mut s = two_bodies();
        s.set_journaling(true);
        let _ = s.least_motion_solve_with(Some(0), &[1], 4, true, true, 0.0002, false);
        let t = s.transcript();
        let r = t
            .iter()
            .find(|r| r.call == "least_motion_solve" && r.kind == RecordKind::Begin)
            .expect("begin record");
        assert_eq!(
            r.args,
            vec![
                JournalArg::Handle(0),
                JournalArg::Body(1),
                JournalArg::Integer(4),
                JournalArg::Flag(true),
                JournalArg::Output,
                JournalArg::Number(0.0002),
                JournalArg::Flag(false),
            ]
        );
    }

    #[test]
    fn set_value_moves_the_target() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 5.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.set_value(h.id, 8.0).unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 8.0).abs() < 1e-6);
    }

    // ------------------------------------------------------- review fixes: group A

    #[test]
    fn inactive_constraints_do_not_drive_solves_or_rank() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.set_handle_active(h.id, false).unwrap();
        let before = (
            s.body(0).unwrap().x,
            s.body(0).unwrap().y,
            s.body(1).unwrap().x,
            s.body(1).unwrap().y,
        );
        // A disabled dimension must not move the geometry: the solve sees an empty
        // problem and leaves the pose untouched.
        let report = s.solve().unwrap();
        assert!(report.converged);
        let now = (
            s.body(0).unwrap().x,
            s.body(0).unwrap().y,
            s.body(1).unwrap().x,
            s.body(1).unwrap().y,
        );
        assert_eq!(now, before, "a disabled constraint moved the geometry");
        // Diagnostics ignore the inactive row, and the rank excludes it too: a disabled
        // row means rank 0, not rank 1.
        assert!(s.all_constraints_met());
        assert_eq!(
            s.rank_of(&s.active_solve_list()).unwrap(),
            0,
            "disabled row leaked into rank"
        );
        assert!(!s.is_fully_constrained().unwrap());
        // Re-enabling restores the solve and the rank: the distance's two coincidences
        // with its stick helper give four independent rows.
        s.set_handle_active(h.id, true).unwrap();
        s.solve().unwrap();
        assert_eq!(s.rank_of(&s.active_solve_list()).unwrap(), 4);
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn disabling_the_last_independent_row_unconstrains_the_fixture() {
        // The fully constrained fixture (grounded body + free body; the coincidence
        // removes the two translation DOF, the angle the last one). Disabling the
        // last independent row flips the check, and every step checks the rank as well.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        let h_coincident = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        let h_angle = s
            .add_constraint(Constraint2D::angle(
                BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                Local::pt(1.0, 0.0),
                Local::pt(1.0, 0.0),
                0,
                0.0,
                0,
            ))
            .unwrap();
        assert_eq!(s.rank_of(&s.active_solve_list()).unwrap(), 3);
        assert!(s.is_fully_constrained().unwrap());
        // Disable the last independent row: rank drops to 2, the check flips.
        s.set_handle_active(h_angle.id, false).unwrap();
        assert_eq!(s.rank_of(&s.active_solve_list()).unwrap(), 2);
        assert!(!s.is_fully_constrained().unwrap());
        // Disable the coincidence and re-enable the angle: the angle row alone has rank 1.
        s.set_handle_active(h_coincident.id, false).unwrap();
        s.set_handle_active(h_angle.id, true).unwrap();
        assert_eq!(s.rank_of(&s.active_solve_list()).unwrap(), 1);
        assert!(!s.is_fully_constrained().unwrap());
        // No active rows at all: rank 0.
        s.set_handle_active(h_angle.id, false).unwrap();
        assert_eq!(s.rank_of(&s.active_solve_list()).unwrap(), 0);
        assert!(!s.is_fully_constrained().unwrap());
    }

    #[test]
    fn zero_dof_solve_evaluates_its_residual() {
        let grounded = |id: usize, x: f64| {
            let mut b = RigidBody::new(id, x, 0.0, 0.0);
            b.set_grounded(true);
            b
        };
        let dist = |value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        // Two grounded bodies with an unsatisfied dimension: zero DOF cannot reduce the
        // residual, so the solve must fail rather than report success at residual 0.
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0));
        s.add_body(grounded(1, 3.0));
        s.add_constraint(dist(10.0)).unwrap();
        assert!(
            s.solve().is_err(),
            "unsatisfied zero-DOF system reported success"
        );
        // The satisfied variant converges at the current pose.
        let mut ok = ConstraintSystem::new();
        ok.add_body(grounded(0, 0.0));
        ok.add_body(grounded(1, 3.0));
        ok.add_constraint(dist(3.0)).unwrap();
        ok.solve().unwrap();
        assert!(ok.all_constraints_met());
    }

    #[test]
    fn nan_residual_is_not_swallowed() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(f64::NAN, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        // `f64::max` skips NaN, so a plain fold reported 0.0 and "converged"; the
        // NaN-propagating maximum must reject the invalid geometry.
        assert!(s.solve().is_err(), "NaN residual reported as convergence");
    }

    #[test]
    fn a_nan_row_is_not_erased_by_later_finite_rows() {
        // The multi-row fixture the one-row NaN test misses — the poisoned row
        // is followed by finite, satisfied rows, the exact order where a plain max
        // fold (NaN.max(finite) -> finite) reported a finite residual for a broken
        // system. The solve must reject, the diagnostics must not bless the pose.
        let mut s = two_bodies();
        let h_bad = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(f64::NAN, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        // Added after the poisoned row: finite and satisfied (the bodies are exactly
        // 5 apart), so the residual vector is [NaN, 0] — the erasure order.
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(s.solve().is_err(), "NaN + finite rows reported convergence");
        assert!(!s.all_constraints_met());
        assert!(s.unmet_constraints().iter().any(|h| h.id == h_bad.id));
    }

    #[test]
    fn a_poisoned_pose_is_rejected_before_evaluation() {
        // The evaluation-bypass paths. A solve with no active constraints used
        // to return success over a NaN pose without evaluating anything; pose
        // validation now rejects before evaluation at every solve entry.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.body_mut(0).unwrap().x = f64::NAN;
        assert_eq!(s.solve(), Err(SolverError::Numerical));
        // Drag over a poisoned NEIGHBOUR rejects too, before writing the target.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().x = f64::NAN;
        assert_eq!(s.drag(1, (1.0, 1.0, 0.0)), Err(SolverError::Numerical));
        assert_eq!((s.body(1).unwrap().x, s.body(1).unwrap().y), (3.0, 4.0));
        // The dragged body's own pose is excluded: the target replaces it, so a drag
        // onto a poisoned dragged body with a finite target repairs the state.
        let mut s = two_bodies();
        s.body_mut(1).unwrap().angle = f64::NAN;
        s.drag(1, (3.0, 4.0, 0.0)).unwrap();
        let b = s.body(1).unwrap();
        assert!((b.x - 3.0).abs() < 1e-12 && (b.y - 4.0).abs() < 1e-12 && b.angle == 0.0);
    }

    #[test]
    fn ls_solve_pivots_later_columns() {
        // Column 0's pivot lies in the second row: [[0, 5], [1, 2]] x = [1, 2]. The
        // old elimination swapped the wrong cells for columns after the first.
        let (x, rank) = ls_solve(&[0.0, 5.0, 1.0, 2.0], &[1.0, 2.0], 2, 2).unwrap();
        assert_eq!(rank, 2);
        assert!((x[0] - 1.6).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 0.2).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_splits_duplicate_rows() {
        // Duplicate rows: the minimum-norm solution splits the correction over both
        // variables instead of concentrating it on one pivot column.
        let (x, rank) = ls_solve(&[1.0, 1.0, 1.0, 1.0], &[2.0, 2.0], 2, 2).unwrap();
        assert_eq!(rank, 1);
        assert!((x[0] - 1.0).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.0).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_spreads_an_inconsistent_pair() {
        // Inconsistent duplicate rows: the least-squares solution splits the violation
        // evenly (0.5 per row) instead of discarding one row.
        let (x, rank) = ls_solve(&[1.0, 0.0, 1.0, 0.0], &[2.0, 3.0], 2, 2).unwrap();
        assert_eq!(rank, 1);
        assert!((x[0] - 2.5).abs() < 1e-12, "x0 {}", x[0]);
        assert!(x[1].abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_keeps_a_weak_but_independent_direction() {
        // A = diag(1, 1e-7), b = [0, 1e-7] — the second direction is ten million
        // times weaker than the first but perfectly independent. The normal-equations
        // path squared the condition number (G = diag(1, 1e-14)) and the 1e-12 cutoff
        // dropped it: rank 1, x = [0, 0] — a silent wrong answer. Eliminating on A
        // directly keeps the condition number unsquared: rank 2, x = [0, 1].
        let (x, rank) = ls_solve(&[1.0, 0.0, 0.0, 1e-7], &[0.0, 1e-7], 2, 2).unwrap();
        assert_eq!(rank, 2);
        assert!(x[0].abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.0).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_pivots_beyond_the_first_column() {
        // Forces the pivot to land beyond column 0 (the strongest column, 2, is
        // pivoted first).
        // A = [[1,0,0],[0,0,5],[0,1,2]], b = [1,1,2] → rank 3, exact x = [1, 1.6, 0.2].
        let (x, rank) = ls_solve(
            &[1.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 1.0, 2.0],
            &[1.0, 1.0, 2.0],
            3,
            3,
        )
        .unwrap();
        assert_eq!(rank, 3);
        assert!((x[0] - 1.0).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.6).abs() < 1e-12, "x1 {}", x[1]);
        assert!((x[2] - 0.2).abs() < 1e-12, "x2 {}", x[2]);
    }

    #[test]
    fn ls_solve_rejects_non_finite_inputs() {
        // A non-finite entry is a numerical error, never a result.
        assert_eq!(
            ls_solve(&[f64::NAN, 1.0], &[1.0], 1, 2),
            Err(SolverError::Numerical)
        );
        assert_eq!(
            ls_solve(&[f64::INFINITY, 1.0], &[1.0], 1, 2),
            Err(SolverError::Numerical)
        );
        assert_eq!(
            ls_solve(&[1.0, 1.0], &[f64::NAN], 1, 2),
            Err(SolverError::Numerical)
        );
        // A legitimate rank-deficient system is still Ok (rank 0, zero solution) —
        // numerically distinct from a non-finite input.
        let (x, rank) = ls_solve(&[0.0, 0.0], &[0.0], 1, 2).unwrap();
        assert_eq!(rank, 0);
        assert_eq!(x, vec![0.0, 0.0]);
    }

    /// A problem stuck at a residual norm of 5e-10 (between the two attempt thresholds)
    /// whose steps never shrink.
    struct Stalled;

    impl AttemptProblem for Stalled {
        fn unknowns(&self) -> usize {
            1
        }
        fn norm_at(&mut self, _: &[f64]) -> Result<f64, SolverError> {
            Ok(5e-10)
        }
        fn step_at(&mut self, _: &[f64]) -> Result<Option<Vec<f64>>, SolverError> {
            Ok(Some(vec![1e-6]))
        }
        fn accepted_at(&mut self, _: &[f64]) -> bool {
            true
        }
    }

    #[test]
    fn a_stalled_first_attempt_hands_over_to_the_second() {
        assert_eq!(STEP_LIMIT, 101);
        assert_eq!(ATTEMPT_THRESHOLDS, [1e-12, 1e-9]);
        // The 1e-12 attempt stagnates (no 1% decrease from step 21 on) without
        // converging; the 1e-9 attempt starts below its threshold and is accepted.
        match solve_attempts(&mut Stalled, &[0.0], false, 1e-5).unwrap() {
            AttemptsOutcome::Accepted {
                attempts, steps, ..
            } => {
                assert_eq!(attempts, 2);
                assert_eq!(steps, STAGNATION_FROM_STEP);
            }
            other => panic!("{other:?}"),
        }
        // The single-attempt mode goes straight to 1e-9: one attempt, no step.
        match solve_attempts(&mut Stalled, &[0.0], true, 1e-5).unwrap() {
            AttemptsOutcome::Accepted {
                attempts, steps, ..
            } => {
                assert_eq!((attempts, steps), (1, 0));
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn the_single_attempt_bit_reaches_the_solve_report() {
        let mut s = two_bodies();
        s.add_constraint(unit_dist(10.0)).unwrap();
        s.set_solve_mode(solve_mode::SINGLE_ATTEMPT);
        let report = s.solve().unwrap();
        assert_eq!(report.attempts, 1);
        assert!(report.iterations <= STEP_LIMIT);
        assert_eq!(report.status, ConstraintStatus::SolvedWithoutAnalysis);
        s.set_solve_mode(solve_mode::WITH_ANALYSIS);
        s.set_value(0, 12.0).unwrap();
        assert_eq!(s.solve().unwrap().status, ConstraintStatus::Solved);
    }

    #[test]
    fn residual_norm_is_nan_terminal() {
        // A NaN row makes the norm NaN wherever it sits; an infinity dominates.
        assert!(l2_norm(&[f64::NAN, 0.0]).is_nan());
        assert!(l2_norm(&[0.0, f64::NAN, 3.0]).is_nan());
        assert_eq!(l2_norm(&[3.0, 4.0]), 5.0);
        assert_eq!(l2_norm(&[f64::INFINITY, 1.0]), f64::INFINITY);
    }

    #[test]
    fn drag_rejects_a_non_finite_target() {
        // With no active rows the empty-problem path never evaluates the pose, so the
        // target is validated before it is written; the rejected drag leaves the pose
        // untouched.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        let b1 = s.body(1).unwrap();
        let before = (b1.x, b1.y, b1.angle);
        assert_eq!(s.drag(1, (f64::NAN, 0.0, 0.0)), Err(SolverError::Numerical));
        assert_eq!(
            s.drag(1, (1.0, f64::INFINITY, 0.0)),
            Err(SolverError::Numerical)
        );
        let b1 = s.body(1).unwrap();
        assert_eq!(
            (b1.x, b1.y, b1.angle),
            before,
            "a rejected drag moved the body"
        );
    }

    #[test]
    fn redundant_duplicate_constraints_still_solve() {
        let mut s = two_bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        s.add_constraint(c.clone()).unwrap();
        s.add_constraint(c).unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    fn unit_dist(value: f64) -> Constraint2D {
        Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        }
    }

    #[test]
    fn solve_flips_handle_statuses_from_the_outcome() {
        // The solve result and the analysis status are independent.
        let mut s = two_bodies();
        let h = s.add_constraint(unit_dist(10.0)).unwrap();
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::NotSolved);
        assert_eq!(
            s.solve().unwrap().status,
            ConstraintStatus::SolvedWithoutAnalysis
        );
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::NotSolved);
        s.set_solve_mode(solve_mode::WITH_ANALYSIS);
        s.solve().unwrap();
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Solved);

        s.set_solve_mode(solve_mode::SINGLE_ATTEMPT);
        s.solve().unwrap();
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::NotSolved);

        // A failed solve marks the unmet constraint Inconsistent; nothing resets it.
        let mut bad = two_bodies();
        bad.set_grounded(0, true).unwrap();
        bad.set_grounded(1, true).unwrap();
        let hb = bad.add_constraint(unit_dist(10.0)).unwrap();
        assert!(bad.solve().is_err());
        assert_eq!(
            bad.handle(hb.id).unwrap().status,
            ConstraintStatus::Inconsistent
        );
    }

    #[test]
    fn freedom_report_uses_active_constraints_and_exclusions() {
        // The analysis reads ACTIVE, non-excluded constraints. Body 0 is grounded; the
        // coincidence pins body 1 (translation 0, rotation left), the zero distance at the
        // same point pair repeats the pin and removes nothing more.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().set_grounded(true);
        let h_coincident = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        let h_dist = s.add_constraint(unit_dist(0.0)).unwrap();
        let full = s.body_freedom_report(false).unwrap();
        let dof = |r: &FreedomReport| (r.bodies[1].rotation_dof, r.bodies[1].translation_dof);
        assert_eq!(dof(&full), (1, 0));
        assert!(!full.bodies[1].constrained);
        // With both inactive nothing is removed.
        s.set_handle_active(h_coincident.id, false).unwrap();
        s.set_handle_active(h_dist.id, false).unwrap();
        let after = s.body_freedom_report(true).unwrap();
        assert_eq!(dof(&after), (1, 2));
        assert!(!after.bodies[1].constrained);
        // Exclusions drop the constraints for the analysis and activate them afterwards.
        s.set_handle_active(h_coincident.id, true).unwrap();
        let excluded = s
            .body_freedom_report_excluding(&[h_coincident.id, h_dist.id])
            .unwrap();
        assert_eq!(dof(&excluded), (1, 2));
        assert!(s.handle(h_dist.id).unwrap().active);
        let excluded_dist = s.body_freedom_report_excluding(&[h_dist.id]).unwrap();
        assert_eq!(dof(&excluded_dist), (1, 0));
    }

    #[test]
    fn one_body_conflict_query_returns_only_unsatisfied_touching_constraints() {
        // Satisfied (including redundant) touching constraints are not conflicts.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        s.add_constraint(unit_dist(5.0)).unwrap(); // satisfied: distance is 5
        let bad = s.add_constraint(unit_dist(7.0)).unwrap(); // unmet: distance is 5
        let conflicts = s.conflicts_for_body(1);
        assert_eq!(conflicts.len(), 1);
        assert_eq!(conflicts[0].id, bad.id);
        // Deactivating the conflict leaves none for the body.
        s.set_handle_active(bad.id, false).unwrap();
        assert!(s.conflicts_for_body(1).is_empty());
        // The satisfied constraint is not failed either.
        assert!(s.unmet_constraints().is_empty());
    }

    #[test]
    fn retained_motion_is_the_full_jacobian_null_space_projection() {
        // Retained motion = dimension of the projection of the FULL active
        // Jacobian's null space onto the body's own DOF columns — the other bodies
        // are free to compensate, so coupled motion counts.
        let mut s = two_bodies();
        assert_eq!(s.retained_motion(1).unwrap(), Some(3)); // no constraints
        assert_eq!(s.retained_motion(9).unwrap(), None); // unknown body
        // A distance between two free bodies removes no direction from either body:
        // the partner translates along, keeping the distance.
        s.add_constraint(unit_dist(10.0)).unwrap();
        assert_eq!(s.retained_motion(1).unwrap(), Some(3));
        assert_eq!(s.retained_motion(0).unwrap(), Some(3));
        // A coincidence between two free bodies: they translate together and each rotates
        // about its own origin — 3 directions retained, not just the partner's
        // frozen rotation (the dispatch vector).
        let mut m = ConstraintSystem::new();
        m.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        m.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        m.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert_eq!(m.retained_motion(1).unwrap(), Some(3));
        assert_eq!(m.retained_motion(0).unwrap(), Some(3));
        // With a GROUNDED partner there is nothing to compensate: the coincidence removes
        // both translations and only the body's own rotation is retained.
        let mut g = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        g.add_body(anchored);
        g.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        g.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert_eq!(g.retained_motion(1).unwrap(), Some(1));
        // A grounded body retains nothing.
        let mut h = ConstraintSystem::new();
        let mut anchored2 = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored2.set_grounded(true);
        h.add_body(anchored2);
        assert_eq!(h.retained_motion(0).unwrap(), Some(0));
    }

    #[test]
    fn repeated_distances_remove_one_freedom() {
        // Three copies of one satisfied distance: the first takes one translational
        // freedom, the repeats nothing more, so the body keeps two.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        for _ in 0..3 {
            s.add_constraint(unit_dist(5.0)).unwrap(); // satisfied: distance is 5
        }
        let full = s.body_freedom_report(false).unwrap();
        let quick = s.body_freedom_report(true).unwrap();
        assert_eq!(full.bodies, quick.bodies);
        assert_eq!(
            (full.bodies[1].rotation_dof, full.bodies[1].translation_dof),
            (1, 1)
        );
        assert!(!full.bodies[1].constrained);
        // The same system through retained_motion agrees: 2 DOF retained.
        assert_eq!(s.retained_motion(1).unwrap(), Some(2));
    }

    #[test]
    fn coupled_motion_keeps_both_bodies_of_a_free_pair_constrained_free() {
        // Two free bodies joined at their origins translate together; the
        // freedom report must not freeze the partner — neither body is
        // constrained, and each retains all 3 of its DOF.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        let statuses = s.body_freedom_report(false).unwrap();
        assert!(!statuses.bodies[0].constrained);
        assert!(!statuses.bodies[1].constrained);
        assert_eq!(
            (
                statuses.bodies[0].rotation_dof,
                statuses.bodies[0].translation_dof
            ),
            (1, 2)
        );
        assert_eq!(s.retained_motion(0).unwrap(), Some(3));
        assert_eq!(s.retained_motion(1).unwrap(), Some(3));
    }

    #[test]
    fn motion_queries_reject_a_non_finite_jacobian() {
        // A poisoned pose makes the Jacobian non-finite; the rank-wise
        // queries propagate the numerical error instead of answering silently.
        let mut s = two_bodies();
        s.add_constraint(unit_dist(10.0)).unwrap();
        s.body_mut(1).unwrap().x = f64::NAN;
        assert_eq!(s.retained_motion(1), Err(SolverError::Numerical));
        assert_eq!(s.body_freedom_report(false), Err(SolverError::Numerical));
        assert_eq!(
            s.body_freedom_report_excluding(&[]),
            Err(SolverError::Numerical)
        );
    }

    #[test]
    fn rows_satisfied_rejects_non_finite_rows() {
        // Poisoned (NaN) rows are unsatisfied, never silently met.
        let s = two_bodies();
        let c = unit_dist(10.0);
        assert!(s.rows_satisfied(&c, &[0.0]));
        assert!(!s.rows_satisfied(&c, &[f64::NAN]));
        assert!(!s.rows_satisfied(&c, &[11.0])); // beyond linear_tolerance
    }
}
