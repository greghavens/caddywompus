//! `cw-solver`: the variational constraint solver layer, modelled on the sketch and
//! assembly solve behaviour.
//!
//! The crate models the system, body, body-state, constraint-handle and math-tolerance
//! types, the 2D constraint creators and the bridge protocol (solve status triples, abort
//! behaviour, null-system guards) with a Newton-iteration solver over the sketch DOF
//! system. Solver details not yet confirmed (convergence details and status/preference
//! enums) are registered in `UNCERTAIN.md` with ignored pin tests.

pub mod bridge;
pub mod constraints;
pub mod rigid;
pub mod system;
pub mod tol;

pub use bridge::{AssemblySolveBridge, SketchSolveBridge, SolveErrorCode, SolvePhase};
pub use constraints::Constraint2D;
pub use rigid::{BodyDof, RigidBody};
pub use system::{
    ConstraintHandle, ConstraintStatus, ConstraintSystem, JournalArg, JournalRecord, SolveReport,
    SolverError,
};
pub use tol::Tolerances;
