//! `sketch_driven.rs`: the shared state table of the sketch-driven families
//! (M-Z §9.1 Revolve, §9.2 Rib, §9.3 Scale, §9.4 Shell, §9.5 Ruled surface).
//!
//! The component keeps one per-feature table for the five families (the
//! §6.3 state pattern: parametric features only, cleared on delete); each
//! family module reads its own variant through typed accessors.

use crate::revolve::RevolveState;
use crate::rib::RibState;
use crate::ruled_surface::RuledSurfaceState;
use crate::scale::ScaleState;
use crate::shell::ShellState;

/// The stored state of one sketch-driven feature.
#[derive(Clone, Debug)]
pub enum SketchDrivenState {
    /// A ruled-surface feature (M-Z §9.5).
    RuledSurface(RuledSurfaceState),
    /// A scale feature (M-Z §9.3).
    Scale(ScaleState),
    /// A revolve feature (M-Z §9.1).
    Revolve(RevolveState),
    /// A rib feature (M-Z §9.2).
    Rib(RibState),
    /// A shell feature (M-Z §9.4).
    Shell(ShellState),
}
