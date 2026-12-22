//! `cw-solver`: the variational constraint solver layer, modelled on the sketch and
//! assembly solve behaviour.
//!
//! The crate models the system, body, body-state, constraint-handle and math-tolerance
//! types, the 2D constraint creators and the bridge protocol (solve status triples, abort
//! behaviour, null-system guards) with a Newton-iteration solver over the sketch DOF
//! system.

pub mod bridge;
pub mod constraints;
pub mod rigid;
pub mod system;
pub mod tol;

pub use bridge::{AssemblySolveBridge, FailureClass, SketchSolveBridge, SolvePhase};
pub use constraints::Constraint2D;
pub use rigid::{BodyDof, RigidBody};
pub use system::{
    AssemblyState, BodyStatus, ConstraintHandle, ConstraintStatus, ConstraintSystem,
    FreedomReport, JournalArg, JournalRecord, LeastMotionOutcome, RecordKind, SolveReport,
    SolverError,
};
pub use tol::Tolerances;
