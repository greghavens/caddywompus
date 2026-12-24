//! `cw-solver`: the variational constraint solver behind sketches and assemblies.
//!
//! The crate holds the system, body, body-state, constraint-handle and tolerance types,
//! the 2D constraints, the per-body freedom analysis, the least-motion and assembly
//! solves, and the sketch-side and assembly-side wrappers (solve status triples,
//! failure classes, null-system guards), over a Newton solver of the 2D body poses.

pub mod angle;
pub mod bridge;
pub mod constraints;
pub mod equations;
pub mod geom;
pub mod interface;
pub mod real;
pub mod rigid;
pub mod system;
pub mod tol;

pub use bridge::{AssemblySolveBridge, FailureClass, SketchSolveBridge, SolvePhase};
pub use constraints::Constraint2D;
pub use rigid::{BodyDof, RigidBody};
pub use system::{
    AssemblyState, BodyStatus, ConstraintHandle, ConstraintStatus, ConstraintSystem, FreedomReport,
    JournalArg, JournalRecord, LeastMotionOutcome, RecordKind, SolveReport, SolverError,
};
pub use tol::Tolerances;
