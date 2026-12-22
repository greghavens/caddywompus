//! `cw-solver`: the variational constraint solver layer (VCS) as reconstructed from the
//! solver library's verified export table and the sketch/assembly bridge call shapes.
//!
//! The crate models the documented API surface — the system, body, body-state,
//! constraint-handle and math-tolerance types (native type spellings: private registry
//! §11), the 2D constraint creators and the
//! bridge protocol (solve status triples, abort behaviour, null-system guards) — with a
//! Newton-iteration solver over the sketch DOF system. VCS internals (convergence details
//! and status/preference enums) are registered in `UNCERTAIN.md` with ignored pin tests.

pub mod bridge;
pub mod constraints;
pub mod rigid;
pub mod system;
pub mod tol;

pub use bridge::{SketchConstraintSolver, SolveErrorCode, SolvePhase, VCSInterface};
pub use constraints::Constraint2D;
pub use rigid::{RigidBody, RigidBodyState};
pub use system::{
    ConHandle, ConStatus, JournalArg, JournalRecord, SolveReport, VcssError, VcssSystem,
};
pub use tol::VcsMathTol;
