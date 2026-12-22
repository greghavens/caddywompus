//! `cw-sheetmetal`: the sheet-metal feature layer of the caddywompus Fusion
//! reimplementation.
//!
//! The crate models the settled parts of the sheet-metal API surface (the sheet-metal
//! spec §§3–13 and 16, plus the tolerance window the sheet-metal geometry runs in):
//!
//! - [`enums`]: the §3 enum reference (API numeric values) and the persisted numbering
//!   where the two differ;
//! - [`rules`]: [`rules::SheetMetalRule`], the value objects ([`rules::SheetMetalRuleValue`]),
//!   the rule collections, the built-in library (ADSKRule1–6 with their fixed GUIDs), the
//!   fail-safe rule, the unfold-method record that stores the K factor, and the set-time
//!   value checks of §4.3;
//! - [`overrides`]: the §5 rule-override objects (bend radius, bend relief, two-bend and
//!   three-bend corner) and the owner support matrix;
//! - [`flanges`]: base, contour and edge flanges (§6), the edge-flange compute-time rule
//!   and override validation (§6.10) and the flange-angle test (§6.11);
//! - [`lofted`]: the lofted flange (§7);
//! - [`hem`]: the six hem types (§8) and the compute-time hem value tests (§8.5);
//! - [`rip`]: face, along-edge and between-points rips (§9);
//! - [`corner`]: corner closure (§10) with the collect-all validation of §10.4;
//! - [`join`]: join by bend (§11);
//! - [`fold`]: the fold feature (§12) with the compute-time input validation of §12.6;
//! - [`unfold`]: unfold and refold (§13);
//! - [`flatpattern`]: the flat-pattern unfold/fold geometry (§16): bend allowance
//!   `BA = θ(R + K·T)`, setback, deduction and the flat layout;
//! - [`timeline`]: the timeline the features sit in and the roll-back edit gate (§1.4);
//! - [`tolerance`]: the sheet-metal tolerance guard — the tolerance window (point and
//!   vector tolerance set to the kernel `resabs`, restored on exit);
//! - [`error`]: the compute failure identifiers (`SM_*`, `FOLD_*`, `CORNER_*`, …) and the
//!   mapping onto the feature-layer error model.
//!
//! Units: lengths in centimetres, angles in radians everywhere; counts, fractions (corner
//! `overlap`) and K factors are unitless (§1.5).
//!
//! Open questions are registered in `UNCERTAIN.md` with ignored pins
//! (`#[ignore = "needs differential confirmation"]`).

// Core entity types the sheet-metal API surface hands out and takes: the feature
// identity/class model from `cw-features` and the body type from `cw-brep`.
pub use cw_brep::BRepBody;
pub use cw_features::{FeatureClass, FeatureId, ValueInput};

pub mod body;
pub mod corner;
pub mod enums;
pub mod error;
pub mod flanges;
pub mod flatpattern;
pub mod fold;
mod geometry;
pub mod hem;
pub mod join;
pub mod lofted;
pub mod overrides;
pub mod rip;
pub mod rules;
#[cfg(test)]
mod testing;
pub mod timeline;
pub mod tolerance;
pub mod unfold;
mod value;
