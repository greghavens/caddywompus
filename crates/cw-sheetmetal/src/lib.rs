//! `cw-sheetmetal`: the sheet-metal feature layer of caddywompus.
//!
//! The crate covers the sheet-metal API surface (the sheet-metal spec §§3–13 and 16):
//!
//! - [`enums`]: the §3 enum reference (API numeric values) and the numbering a saved
//!   design uses where the two differ;
//! - [`rules`]: [`rules::SheetMetalRule`], the value objects ([`rules::SheetMetalRuleValue`]),
//!   the rule collections, the built-in library (six rules with fixed GUIDs) kept in a
//!   profile file, the fail-safe rule, the unfold method that stores the K factor, and the
//!   set-time value checks of §4.3;
//! - [`overrides`]: the §5 rule-override objects (bend radius, bend relief, two-bend and
//!   three-bend corner) and which features may carry each;
//! - [`flanges`]: base, contour and edge flanges (§6), the edge-flange rule and override
//!   checks (§6.10) and the flange-angle test (§6.11);
//! - [`lofted`]: the lofted flange (§7);
//! - [`hem`]: the six hem types (§8) and their value tests (§8.5);
//! - [`rip`]: face, along-edge and between-points rips (§9);
//! - [`corner`]: corner closure (§10) with the collect-all validation of §10.4;
//! - [`join`]: join by bend (§11);
//! - [`fold`]: the fold feature (§12) with the input validation of §12.6;
//! - [`unfold`]: unfold and refold (§13);
//! - [`fillet_chamfer`]: the sheet-metal fillet and chamfer of thickness edges (§15);
//! - [`plastic`]: plastic rules and their built-in library (§17);
//! - [`flatpattern`]: the flat pattern (§16): bend allowance `BA = θ(R + K·T)` and the
//!   flat layout of a sheet;
//! - [`body`]: the sheet bodies the features build, kept in unfolded form;
//! - [`timeline`]: the timeline the features sit in and the roll-back edit gate (§1.4);
//! - [`error`]: the compute failure identifiers (`fold_angle_out_of_range`, …) and the
//!   mapping onto the feature-layer error model.
//!
//! Units: lengths in centimetres, angles in radians everywhere; counts, fractions (corner
//! `overlap`) and K factors are unitless (§1.5).

// Core entity types the sheet-metal API surface hands out and takes: the feature
// identity/class model from `cw-features` and the body type from `cw-brep`.
pub use cw_brep::BRepBody;
pub use cw_features::{FeatureClass, FeatureId, ValueInput};

pub mod body;
pub mod corner;
pub mod cosmetic_bend;
pub mod enums;
pub mod error;
pub mod fillet_chamfer;
pub mod flanges;
pub mod flatpattern;
pub mod fold;
mod geometry;
pub mod hem;
pub mod join;
pub mod jog;
pub mod lofted;
pub mod overrides;
pub mod parameters;
pub mod plastic;
pub mod rip;
pub mod rules;
#[cfg(test)]
mod testing;
pub mod timeline;
pub mod unfold;
mod value;
