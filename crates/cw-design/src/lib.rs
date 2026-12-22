//! `cw-design`: the design foundation of caddywompus.
//!
//! The crate sits on top of the feature layer (`cw-features`) and models the structure of
//! a design: the `Design` product and its document, the parametric timeline with groups
//! and snapshots, the design parameter table (model and user parameters), the
//! dependency-ordered recompute engine with health states, a local event surface, and
//! persistence to the native `.c3d` container with `.f3d` export.
//!
//! Open questions are registered in `UNCERTAIN.md`, each with an ignored pin test
//! (`#[ignore = "needs differential confirmation"]`).

pub mod error;
pub mod health;
pub mod journal;
pub(crate) mod params;
pub mod preferences;
pub mod types;
pub mod units;
