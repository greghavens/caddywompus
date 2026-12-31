//! `cw-design`: the design foundation of caddywompus.
//!
//! The crate sits on top of the feature layer (`cw-features`) and models the structure of
//! a design: the `Design` product and its document, the parametric timeline with groups
//! and snapshots, the design parameter table (model and user parameters), the
//! dependency-ordered recompute engine with health states, a local event surface, and
//! persistence to the native `.c3d` container with `.f3d` export.
//!
//! Behaviour the specification leaves open was settled against the reference application;
//! `tests/reference.rs` tests each settled rule.

pub mod analyses;
pub mod assemblies;
pub mod assembly;
pub mod assets;
pub mod attributes;
pub mod blends;
pub mod components;
pub mod configurations;
pub mod construction;
pub mod csv;
pub mod design;
mod design_geometry;
pub mod document;
pub mod error;
pub mod events;
pub mod export;
pub(crate) mod feature_bridge;
mod feature_edit;
mod forms;
pub mod geometry;
pub mod groups;
pub mod health;
pub mod imports;
pub mod journal;
pub mod matrix;
pub mod occurrences;
pub(crate) mod params;
pub mod plastic_rules;
pub mod plastics;
pub mod preferences;
mod profile_marks;
pub mod properties;
pub mod recipe;
pub mod recompute;
mod removal;
pub mod selection_sets;
pub mod sheet_metal;
pub mod sheet_rules;
pub mod sketch_edits;
pub mod sketch_geometry;
pub(crate) mod state;
pub mod sustainability;
pub(crate) mod timeline;
pub mod types;
pub mod units;
pub mod working_model;
pub use working_model::WorkingModel;

pub use assembly::InsertMode;
pub use components::NewComponentKind;
pub use csv::{ImportReport, RowStatus};
pub use design::{DEFAULT_NEW_DESIGN_INTENT, Design, EditedNode, NewDesignOptions, ROLL_LABEL};
pub use design_geometry::{EdgeGroup, HoleEntry, PatternInput, RevolveAxisInput, SketchDrill};
pub use document::{Document, Snapshot};
pub use error::{DesignError, DesignResult, ErrorCode, last_error};
pub use events::{DesignEvent, DocumentSaving, SubscriptionId};
pub use groups::GroupCollection;
pub use recompute::{BodyExtent, ComputeInput, ComputeOutput, DefaultComputer, FeatureComputer};
pub use types::{
    BodyKey, Color, ComponentFolder, ComponentKey, DesignIntent, DesignType, Entity, EntryKey,
    EntryKind, GroupFamily, GroupItem, GroupKey, HealthState, OccurrenceKey, OccurrencePath,
    ParamKey, ParameterValueType, SketchDimensionKind, Transform, ValueInput, VisibilityFlag,
};
