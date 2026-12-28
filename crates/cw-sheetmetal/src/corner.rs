//! §10 Corner closure: the [`CornerClosureFeatures`] collection, the
//! [`CornerClosureFeatureInput`] the factory produces and the created
//! [`CornerClosureFeature`].
//!
//! A corner closure finishes two flanges that meet at a corner: it closes the corner
//! with either a symmetric gap or an overlap (§10.2), and leaves a relief of one of two
//! kinds (§10.3) — a two-bend closure, where the corner material becomes a relief
//! shape, or a three-bend closure, where it becomes an extra bend. The kind is worked
//! out from the geometry: the edge setters follow the faces from one edge to the other
//! and count the bends they pass through.
//!
//! Set-time checks (§10.1/§10.2), all code 3: the edge setters refuse a null edge (the
//! factory sets both edges through them), the gap setter refuses null, and the
//! overlap switcher refuses a null overlap. The input's alignment switchers store
//! whatever the current alignment is.
//!
//! `add` works out the values the closure is checked with from the input and the
//! collection's active rule (the fail-safe rule without one, §4.4): the overlap
//! fraction (Overlap alignment; evaluated unitless), the gap (the rule's gap when the
//! input gap is null), and the relief of the closure's kind — an active override's
//! shape, placement and size or radius, otherwise the rule's. An active Round or Square
//! two-bend override without a size, or RoundWithRadius three-bend override without a
//! radius, fails (code 3). A value that does not evaluate is NaN and fails its own
//! check. The checks of §10.4 then run in this order, and every failing one is
//! collected:
//! 1. an empty edge reference → CORNER_EDGE_MISSING;
//! 2. Overlap alignment with the overlap fraction outside [0, 1] →
//!    CORNER_OVERLAP_OUT_OF_RANGE;
//! 3. a gap below 1e-5 cm → CORNER_GAP_TOO_SMALL (both alignments);
//! 4. a kind other than TwoBend or ThreeBend → CORNER_KIND_UNRESOLVED;
//! 5. TwoBend: a Square relief at the Tangent placement →
//!    CORNER_SQUARE_RELIEF_TANGENT; a Round or Square relief smaller than 1e-5 cm →
//!    CORNER_TWO_BEND_RELIEF_TOO_SMALL;
//! 6. ThreeBend: a RoundWithRadius relief radius below 1e-5 cm →
//!    CORNER_THREE_BEND_RELIEF_TOO_SMALL.
//!
//! `add` and the feature edits raise the first failure (code 3) and change nothing. The
//! feature's compute in the timeline runs the same checks again, together with a fresh
//! look at the corner's kind, and reports every failure.
//!
//! The override getters are gated on the closure kind: the two-bend override exists
//! only on a two-bend closure and the three-bend override only on a three-bend one; any
//! other kind, Undefined included, fails with code 3. On a feature they also need a
//! design that keeps its history.
//!
//! Units: lengths (the gap, the relief sizes) in cm; the overlap fraction is
//! unitless (§1.5).

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::EdgeRef;
use cw_features::ValueInput;

use crate::enums::{
    BendTransitionTypes, CornerClosureAlignmentTypes, CornerClosureTypes, ThreeBendReliefShapes,
    TwoBendCornerOverridePlacements, TwoBendReliefPlacements, TwoBendReliefShapes,
};
use crate::error::{SheetMetalError, failure};
use crate::flanges::effective_rule;
use crate::geometry;
use crate::overrides::{OverrideHost, ThreeBendCornerOverride, TwoBendCornerOverride};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::{self, api};

/// §10.2: the null-edge message of the input dominant-edge setter.
const INVALID_DOMINANT_EDGE_ARG_MSG: &str = "a corner closure needs its dominant edge";
/// §10.1: the null-edge message of the input submissive-edge setter.
const INVALID_SUBMISSIVE_EDGE_ARG_MSG: &str = "a corner closure needs its submissive edge";
/// §10.2: the null-gap message of the input gap setter.
const INVALID_GAP_ARG_MSG: &str = "the corner gap needs a value";
/// §10.2: the null-overlap message of the alignment switchers (input and feature).
const INVALID_OVERLAP_ARG_MSG: &str = "an overlap closure needs the overlap";
/// §10.3: the history-based gate message of the feature override getters.
const HISTORY_BASED_MSG: &str = "this member needs a design that keeps its history";
/// §10.2/§10.3: the kind-gate messages of the override getters (input and feature).
const NOT_A_TWO_BEND_CLOSURE_MSG: &str = "only a two-bend corner closure has this member";
const NOT_A_THREE_BEND_CLOSURE_MSG: &str = "only a three-bend corner closure has this member";
/// An active two-bend override whose shape is Round or Square but whose size is
/// null fails with this message (code 3); `setOverride` on a size-less shape followed
/// by a change of shape to Round or Square reaches that state.
const TWO_BEND_SIZE_REQUIRED_MSG: &str = "a round or square two-bend corner relief needs its size";
/// The three-bend counterpart for RoundWithRadius without a radius (code 3).
const THREE_BEND_RADIUS_REQUIRED_MSG: &str =
    "a three-bend corner relief with a radius needs the radius";
/// §10.4 step 3: the gap floor (cm).
const MIN_GAP: f64 = 1e-5;
/// §10.4 step 5: the two-bend relief-size floor (cm).
const MIN_RELIEF_SIZE: f64 = 1e-5;
/// §10.4 step 6: the three-bend relief-radius floor (cm).
const MIN_RELIEF_RADIUS: f64 = 1e-5;

/// [`CornerClosureId`]: the feature identity of a created corner closure.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CornerClosureId(u32);

impl CornerClosureId {
    /// Wraps a raw collection index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// §10.4: the values a corner closure is checked and computed with, worked out from its
/// input and the active rule by `build_values`: every expression evaluated (NaN when it
/// does not evaluate, which fails its own check), the gap and the reliefs taken from the
/// rule where the input leaves them to it.
#[derive(Clone, Debug)]
pub(crate) struct CornerValues {
    pub(crate) dominant_edge: Option<EdgeRef>,
    pub(crate) submissive_edge: Option<EdgeRef>,
    pub(crate) alignment: CornerClosureAlignmentTypes,
    /// The overlap fraction; used with the Overlap alignment only.
    pub(crate) overlap: f64,
    /// The gap (cm).
    pub(crate) gap: f64,
    pub(crate) closure_type: CornerClosureTypes,
    pub(crate) two_bend_shape: TwoBendReliefShapes,
    /// The two-bend relief size (cm), for the Round and Square shapes.
    pub(crate) two_bend_size: f64,
    pub(crate) two_bend_placement: TwoBendCornerOverridePlacements,
    pub(crate) three_bend_shape: ThreeBendReliefShapes,
    /// The three-bend relief radius (cm), for the RoundWithRadius shape.
    pub(crate) three_bend_radius: f64,
}

impl CornerValues {
    /// §10.4: every failing check's identifier, in this order (the compute reports them
    /// all). A value that is not finite fails its own check.
    pub(crate) fn validate_all(&self) -> Vec<&'static str> {
        let mut failures = Vec::new();
        // Step 1: an empty edge reference.
        if self.dominant_edge.is_none() || self.submissive_edge.is_none() {
            failures.push(failure::CORNER_EDGE_MISSING);
        }
        // Step 2: the overlap fraction, checked only for Overlap alignment: outside
        // [0, 1] or not finite.
        if self.alignment == CornerClosureAlignmentTypes::Overlap
            && !(0.0..=1.0).contains(&self.overlap)
        {
            failures.push(failure::CORNER_OVERLAP_OUT_OF_RANGE);
        }
        // Step 3: the gap floor, for both alignments, on the gap in use (the rule's when
        // the input leaves it to the rule).
        if !(self.gap >= MIN_GAP && self.gap.is_finite()) {
            failures.push(failure::CORNER_GAP_TOO_SMALL);
        }
        // Steps 4–6: the closure kind and the per-kind relief checks.
        match self.closure_type {
            CornerClosureTypes::TwoBend => {
                // Step 5: a Square relief cannot sit at the Tangent placement.
                if self.two_bend_shape == TwoBendReliefShapes::Square
                    && self.two_bend_placement == TwoBendCornerOverridePlacements::Tangent
                {
                    failures.push(failure::CORNER_SQUARE_RELIEF_TANGENT);
                }
                // Step 5: Round or Square with the size below the floor or not finite.
                if matches!(
                    self.two_bend_shape,
                    TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
                ) && !(self.two_bend_size >= MIN_RELIEF_SIZE && self.two_bend_size.is_finite())
                {
                    failures.push(failure::CORNER_TWO_BEND_RELIEF_TOO_SMALL);
                }
            }
            CornerClosureTypes::ThreeBend => {
                // Step 6: RoundWithRadius with the radius below the floor or not finite.
                if self.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius
                    && !(self.three_bend_radius >= MIN_RELIEF_RADIUS
                        && self.three_bend_radius.is_finite())
                {
                    failures.push(failure::CORNER_THREE_BEND_RELIEF_TOO_SMALL);
                }
            }
            // Step 4: the edges form neither a two-bend nor a three-bend corner.
            CornerClosureTypes::Undefined => failures.push(failure::CORNER_KIND_UNRESOLVED),
        }
        failures
    }

    /// §10.4: the first failing check of [`Self::validate_all`], as `add` and the feature
    /// edits raise it.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check's identifier, code 3.
    pub(crate) fn validate(&self) -> Result<(), SheetMetalError> {
        match self.validate_all().first() {
            Some(failure) => Err(SheetMetalError::BadApi(failure)),
            None => Ok(()),
        }
    }
}

/// §10.2: the input the factory produces.
///
/// The defaults: both edges (the factory requires
/// them), `gap` and `overlap` null, alignment SymmetricGap, `isOverlapFlipped`
/// false, `isWidthExtentAligned` **true**, bend transition Smooth and closure
/// type Undefined. The closure kind is reworked from the edge geometry by the
/// edge setters (it stays Undefined for edges that form no corner).
#[derive(Clone, Debug)]
pub struct CornerClosureFeatureInput {
    dominant_edge: Option<EdgeRef>,
    submissive_edge: Option<EdgeRef>,
    closure_type: CornerClosureTypes,
    alignment: CornerClosureAlignmentTypes,
    overlap: Option<ValueInput>,
    is_overlap_flipped: bool,
    gap: Option<ValueInput>,
    is_width_extent_aligned: bool,
    bend_transition: BendTransitionTypes,
    two_bend_override: TwoBendCornerOverride,
    three_bend_override: ThreeBendCornerOverride,
    /// The design the edges are looked up in; the closure kind is worked out there.
    timeline: Option<Timeline>,
}

impl CornerClosureFeatureInput {
    /// An input with no edges yet; the factory sets both through the setters (§10.1).
    fn empty() -> Self {
        Self {
            timeline: None,
            dominant_edge: None,
            submissive_edge: None,
            closure_type: CornerClosureTypes::Undefined,
            alignment: CornerClosureAlignmentTypes::SymmetricGap,
            overlap: None,
            is_overlap_flipped: false,
            gap: None,
            is_width_extent_aligned: true,
            bend_transition: BendTransitionTypes::Smooth,
            two_bend_override: TwoBendCornerOverride::input(),
            three_bend_override: ThreeBendCornerOverride::input(),
        }
    }

    /// The dominant edge (§10.2).
    #[must_use]
    pub const fn dominant_edge(&self) -> Option<EdgeRef> {
        self.dominant_edge
    }

    /// `dominantEdge(value)` (§10.2): set — a null edge fails with code 3.
    /// Setting the edge works the closure kind out again from the geometry.
    pub fn set_dominant_edge(&mut self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_DOMINANT_EDGE_ARG_MSG))?;
            self.dominant_edge = Some(edge);
            self.reclassify();
            Ok(true)
        })
    }

    /// The submissive edge (§10.2).
    #[must_use]
    pub const fn submissive_edge(&self) -> Option<EdgeRef> {
        self.submissive_edge
    }

    /// `submissiveEdge(value)` (§10.2): set — a null edge fails with code 3.
    /// Setting the edge works the closure kind out again from the geometry.
    pub fn set_submissive_edge(&mut self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_SUBMISSIVE_EDGE_ARG_MSG))?;
            self.submissive_edge = Some(edge);
            self.reclassify();
            Ok(true)
        })
    }

    /// `closureType` (§10.2): get — Undefined when the edges do not form a
    /// corner.
    #[must_use]
    pub const fn closure_type(&self) -> CornerClosureTypes {
        self.closure_type
    }

    /// Works the closure kind out again from the edges (§10.2): with one edge missing it
    /// is Undefined; when an edge does not resolve in the design the kind is left as it
    /// was; when the corner cannot be analysed it is Undefined. A change of kind drops the
    /// override of the other kind (it starts again from the defaults); keeping the kind
    /// keeps its override.
    fn reclassify(&mut self) {
        let Some(timeline) = &self.timeline else {
            return;
        };
        let kind = match (self.dominant_edge, self.submissive_edge) {
            (Some(dominant), Some(submissive)) => {
                match timeline
                    .with_bodies(|bodies| geometry::classify_corner(bodies, dominant, submissive))
                {
                    Ok(kind) => kind,
                    Err(geometry::CornerClassifyError::Unresolved) => return,
                    Err(geometry::CornerClassifyError::NoFacePair) => CornerClosureTypes::Undefined,
                }
            }
            _ => CornerClosureTypes::Undefined,
        };
        if kind != self.closure_type {
            if kind != CornerClosureTypes::TwoBend {
                self.two_bend_override = TwoBendCornerOverride::input();
            }
            if kind != CornerClosureTypes::ThreeBend {
                self.three_bend_override = ThreeBendCornerOverride::input();
            }
            self.closure_type = kind;
        }
    }

    /// `alignmentType` (§10.2): get.
    #[must_use]
    pub const fn alignment_type(&self) -> CornerClosureAlignmentTypes {
        self.alignment
    }

    /// `setToSymmetricGapAlignmentType()` (§10.2): the setter writes the
    /// alignment whatever the current one is, and returns true.
    pub fn set_to_symmetric_gap_alignment_type(&mut self) -> bool {
        self.alignment = CornerClosureAlignmentTypes::SymmetricGap;
        true
    }

    /// `overlap` (§10.2): get.
    #[must_use]
    pub fn overlap(&self) -> Option<&ValueInput> {
        self.overlap.as_ref()
    }

    /// `overlap(value)` (§10.2): set — the setter stores the value
    /// unconditionally, **null included**.
    pub fn set_overlap(&mut self, overlap: Option<ValueInput>) -> bool {
        self.overlap = overlap;
        true
    }

    /// `isOverlapFlipped()` (§10.2): get.
    #[must_use]
    pub const fn is_overlap_flipped(&self) -> bool {
        self.is_overlap_flipped
    }

    /// `isOverlapFlipped(value)` (§10.2): set.
    pub const fn set_is_overlap_flipped(&mut self, flipped: bool) -> bool {
        self.is_overlap_flipped = flipped;
        true
    }

    /// `gap` (§10.2): get — null means the rule-default gap (§10.1).
    #[must_use]
    pub fn gap(&self) -> Option<&ValueInput> {
        self.gap.as_ref()
    }

    /// `gap(value)` (§10.2): set — a null gap fails with code 3.
    pub fn set_gap(&mut self, gap: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| {
            let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
            self.gap = Some(gap);
            Ok(true)
        })
    }

    /// `isWidthExtentAligned()` (§10.2): get (default true).
    #[must_use]
    pub const fn is_width_extent_aligned(&self) -> bool {
        self.is_width_extent_aligned
    }

    /// `isWidthExtentAligned(value)` (§10.2): set.
    pub const fn set_is_width_extent_aligned(&mut self, aligned: bool) -> bool {
        self.is_width_extent_aligned = aligned;
        true
    }

    /// `bendTransition` (§10.2): get (default Smooth).
    #[must_use]
    pub const fn bend_transition(&self) -> BendTransitionTypes {
        self.bend_transition
    }

    /// `setBendTransition(value)` (§10.2): set.
    pub const fn set_bend_transition(&mut self, transition: BendTransitionTypes) -> bool {
        self.bend_transition = transition;
        true
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.2): a null overlap
    /// fails with `INVALID_OVERLAP_ARG_MSG` (code 3); otherwise the
    /// alignment becomes Overlap and the value and flip are stored, whatever the
    /// current alignment is. The fraction is **not** range-checked here: out of range
    /// fails at compute (CORNER_OVERLAP_OUT_OF_RANGE, §10.4 step 2).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with `INVALID_OVERLAP_ARG_MSG` (code 3)
    /// when `overlap` is null.
    pub fn set_to_overlap_alignment_type(
        &mut self,
        overlap: Option<ValueInput>,
        is_flipped: bool,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let overlap = overlap.ok_or(SheetMetalError::BadApi(INVALID_OVERLAP_ARG_MSG))?;
            self.alignment = CornerClosureAlignmentTypes::Overlap;
            self.overlap = Some(overlap);
            self.is_overlap_flipped = is_flipped;
            Ok(true)
        })
    }

    /// `twoBendCornerOverride` (§10.2): get — non-null only when the closure
    /// kind is TwoBend.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with `NOT_A_TWO_BEND_CLOSURE_MSG` (code
    /// 3) when the kind is not TwoBend, Undefined included.
    /// code 2) is unrepresentable — the input always carries the override.
    pub fn two_bend_corner_override(&self) -> Result<&TwoBendCornerOverride, SheetMetalError> {
        api(|| {
            if self.closure_type != CornerClosureTypes::TwoBend {
                return Err(SheetMetalError::BadApi(NOT_A_TWO_BEND_CLOSURE_MSG));
            }
            Ok(&self.two_bend_override)
        })
    }

    /// The mutable two-bend override, for setting its values before `add` — the same
    /// kind gate as [`Self::two_bend_corner_override`].
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with `NOT_A_TWO_BEND_CLOSURE_MSG` (code 3).
    pub fn two_bend_corner_override_mut(
        &mut self,
    ) -> Result<&mut TwoBendCornerOverride, SheetMetalError> {
        api(|| {
            if self.closure_type != CornerClosureTypes::TwoBend {
                return Err(SheetMetalError::BadApi(NOT_A_TWO_BEND_CLOSURE_MSG));
            }
            Ok(())
        })?;
        Ok(&mut self.two_bend_override)
    }

    /// `threeBendCornerOverride` (§10.2): get — non-null only when the closure
    /// kind is ThreeBend.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with `NOT_A_THREE_BEND_CLOSURE_MSG` (code
    /// 3) when the kind is not ThreeBend, Undefined included.
    pub fn three_bend_corner_override(&self) -> Result<&ThreeBendCornerOverride, SheetMetalError> {
        api(|| {
            if self.closure_type != CornerClosureTypes::ThreeBend {
                return Err(SheetMetalError::BadApi(NOT_A_THREE_BEND_CLOSURE_MSG));
            }
            Ok(&self.three_bend_override)
        })
    }

    /// The mutable three-bend override, for setting its values before `add` — the same
    /// kind gate as [`Self::three_bend_corner_override`].
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with `NOT_A_THREE_BEND_CLOSURE_MSG` (code 3).
    pub fn three_bend_corner_override_mut(
        &mut self,
    ) -> Result<&mut ThreeBendCornerOverride, SheetMetalError> {
        api(|| {
            if self.closure_type != CornerClosureTypes::ThreeBend {
                return Err(SheetMetalError::BadApi(NOT_A_THREE_BEND_CLOSURE_MSG));
            }
            Ok(())
        })?;
        Ok(&mut self.three_bend_override)
    }
}

/// The two-bend placement a rule gives a corner relief. A rule reads `No` back for the
/// shapes that have no placement; those reliefs sit at the intersection.
const fn rule_placement(placement: TwoBendReliefPlacements) -> TwoBendCornerOverridePlacements {
    match placement {
        TwoBendReliefPlacements::No | TwoBendReliefPlacements::Intersection => {
            TwoBendCornerOverridePlacements::Intersection
        }
        TwoBendReliefPlacements::Tangent => TwoBendCornerOverridePlacements::Tangent,
        TwoBendReliefPlacements::Vertex => TwoBendCornerOverridePlacements::Vertex,
    }
}

/// A value in its unit context, NaN when it does not evaluate — the §10.4 checks then
/// report it with the value's own identifier (a non-finite value fails every floor and
/// range).
fn evaluated(scope: &Scope, value: &ValueInput, units: &str) -> f64 {
    scope.evaluate(value, units).unwrap_or(f64::NAN)
}

impl CornerClosureFeatureInput {
    /// The corner values parameters hold, in creation order: the overlap of a two-bend
    /// closure with Overlap alignment, then the size or radius of the active override of
    /// the closure's kind, then the gap when one was given (a null gap is the rule's and
    /// has no parameter).
    fn slots(&mut self) -> Vec<Slot<'_>> {
        let mut slots = Vec::new();
        let mut rank = 0;
        if self.closure_type == CornerClosureTypes::TwoBend
            && self.alignment == CornerClosureAlignmentTypes::Overlap
            && let Some(overlap) = self.overlap.as_mut()
        {
            slots.push(Slot {
                role: "Overlap",
                ordinal: 0,
                quantity: Quantity::Unitless,
                display: Display::Bare,
                rank: Some(rank),
                value: overlap,
            });
            rank += 1;
        }
        match self.closure_type {
            CornerClosureTypes::TwoBend => slots.extend(self.two_bend_override.slots(&mut rank)),
            CornerClosureTypes::ThreeBend => {
                slots.extend(self.three_bend_override.slots(&mut rank));
            }
            _ => {}
        }
        if let Some(gap) = self.gap.as_mut() {
            slots.push(Slot {
                role: "Gap",
                ordinal: 0,
                quantity: Quantity::Length,
                display: Display::Millimetres,
                rank: Some(rank),
                value: gap,
            });
        }
        slots
    }
}

/// Works out the [`CornerValues`] of an input against `rule` (§10.1, §10.4): the
/// alignment, the evaluated overlap (Overlap alignment; 1 otherwise), the gap (the rule's
/// when the input gap is null), the width-extent flag, the bend transition, the closure
/// kind, and the relief of that kind — an active override's shape, placement and
/// evaluated size or radius, otherwise the rule's.
///
/// # Errors
/// A rule value that does not evaluate; an active Round or Square two-bend override
/// without a size, or an active RoundWithRadius three-bend override without a radius
/// (code 3).
fn build_values(
    input: &CornerClosureFeatureInput,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<CornerValues, SheetMetalError> {
    let overlap = match (&input.alignment, &input.overlap) {
        (CornerClosureAlignmentTypes::Overlap, Some(overlap)) => {
            evaluated(scope, overlap, value::UNITLESS)
        }
        _ => 1.0,
    };
    let gap = match &input.gap {
        None => rule.gap().value()?,
        Some(gap) => evaluated(scope, gap, value::LENGTH),
    };
    // The two-bend relief: an active override gives its shape, placement and (Round and
    // Square) its size; otherwise the rule's values.
    let two_bend = &input.two_bend_override;
    let (two_bend_shape, two_bend_size, two_bend_placement) =
        if input.closure_type == CornerClosureTypes::TwoBend && two_bend.is_overridden() {
            let shape = two_bend.shape();
            let size = if matches!(
                shape,
                TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
            ) {
                let size = two_bend
                    .stored_size()
                    .ok_or(SheetMetalError::BadApi(TWO_BEND_SIZE_REQUIRED_MSG))?;
                evaluated(scope, &size, value::LENGTH)
            } else {
                rule.two_bend_relief_size().value()?
            };
            (shape, size, two_bend.placement())
        } else {
            (
                rule.two_bend_relief_shape(),
                rule.two_bend_relief_size().value()?,
                rule_placement(rule.two_bend_relief_placement()),
            )
        };
    // The three-bend relief: the same way (shape and radius; no placement).
    let three_bend = &input.three_bend_override;
    let (three_bend_shape, three_bend_radius) =
        if input.closure_type == CornerClosureTypes::ThreeBend && three_bend.is_overridden() {
            let shape = three_bend.shape();
            let radius = if shape == ThreeBendReliefShapes::RoundWithRadius {
                let radius = three_bend
                    .stored_radius()
                    .ok_or(SheetMetalError::BadApi(THREE_BEND_RADIUS_REQUIRED_MSG))?;
                evaluated(scope, &radius, value::LENGTH)
            } else {
                rule.three_bend_relief_radius().value()?
            };
            (shape, radius)
        } else {
            (
                rule.three_bend_relief_shape(),
                rule.three_bend_relief_radius().value()?,
            )
        };
    Ok(CornerValues {
        dominant_edge: input.dominant_edge,
        submissive_edge: input.submissive_edge,
        alignment: input.alignment,
        overlap,
        gap,
        closure_type: input.closure_type,
        two_bend_shape,
        two_bend_size,
        two_bend_placement,
        three_bend_shape,
        three_bend_radius,
    })
}

/// The one record every handle of a created corner closure shares.
#[derive(Debug)]
struct CornerRecord {
    id: CornerClosureId,
    name: String,
    timeline: TimelineObject,
    input: CornerClosureFeatureInput,
    data: CornerValues,
    history_based: bool,
    /// The parameters that hold the overlap, the gap and the override value.
    numbers: Numbers,
}

impl CornerRecord {
    /// Brings the closure's parameters in line with its input.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers.reconcile(&timeline, entry, self.input.slots());
    }
}

/// A corner closure's step in the timeline. Each compute rebuilds the feature's values
/// against the collection's active rule (so expressions and rule defaults are evaluated
/// again), runs every §10.4 check, and works the corner kind out again from the bodies
/// before the feature: a corner that cannot be analysed, or whose kind differs from the
/// kind the feature was made for, adds its failure in the kind check's place. One
/// failing check is reported as [`SheetMetalError::Compute`], several as
/// [`SheetMetalError::ComputeAll`] in check order; the feature keeps its kind.
struct CornerStep {
    record: OnceCell<Weak<RefCell<CornerRecord>>>,
    initial: CornerClosureFeatureInput,
    shared: Weak<RefCell<CornerShared>>,
}

/// The §10.4 failures that belong to the kind check or come after it; a classification
/// failure goes before the first of them.
const KIND_AND_RELIEF_FAILURES: [&str; 4] = [
    failure::CORNER_KIND_UNRESOLVED,
    failure::CORNER_SQUARE_RELIEF_TANGENT,
    failure::CORNER_TWO_BEND_RELIEF_TOO_SMALL,
    failure::CORNER_THREE_BEND_RELIEF_TOO_SMALL,
];

impl ComputeStep for CornerStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let input = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().input.clone(),
            None => self.initial.clone(),
        };
        let rule = self
            .shared
            .upgrade()
            .map_or_else(SheetMetalRule::fail_safe, |shared| {
                effective_rule(shared.borrow().active_rule.rule())
            });
        let scope = parameters.scope(Some(rule.thickness().value()?));
        let data = build_values(&input, &rule, &scope)?;
        let mut failures = data.validate_all();
        if let (Some(dominant), Some(submissive)) = (input.dominant_edge, input.submissive_edge) {
            let kind_failure = match geometry::classify_corner(bodies, dominant, submissive) {
                Err(_) => Some(failure::CORNER_NOT_ANALYSED),
                Ok(found) if found != input.closure_type => Some(failure::CORNER_KIND_CHANGED),
                Ok(_) => None,
            };
            if let Some(kind_failure) = kind_failure {
                let at = failures
                    .iter()
                    .position(|f| KIND_AND_RELIEF_FAILURES.contains(f))
                    .unwrap_or(failures.len());
                failures.insert(at, kind_failure);
            }
        }
        if failures.is_empty()
            && data.closure_type == CornerClosureTypes::TwoBend
            && ((data.two_bend_shape == TwoBendReliefShapes::Round
                && data.two_bend_placement == TwoBendCornerOverridePlacements::Intersection)
                || matches!(
                    data.two_bend_shape,
                    TwoBendReliefShapes::TrimToBend
                        | TwoBendReliefShapes::Square
                        | TwoBendReliefShapes::ArcWeld
                        | TwoBendReliefShapes::LaserWeld
                        | TwoBendReliefShapes::LinearWeld
                        | TwoBendReliefShapes::Tear
                ))
            && let (Some(a), Some(b)) = (data.dominant_edge, data.submissive_edge)
        {
            let overlap =
                (data.alignment == CornerClosureAlignmentTypes::Overlap).then_some(data.overlap);
            let (first, second) = if overlap.is_some() && input.is_overlap_flipped {
                (b, a)
            } else {
                (a, b)
            };
            return geometry::close_corner(
                bodies,
                first,
                second,
                data.gap,
                overlap,
                data.two_bend_size,
                data.two_bend_shape,
            );
        }
        match failures.as_slice() {
            [] => Ok(()),
            [only] => Err(SheetMetalError::Compute(only)),
            _ => Err(SheetMetalError::ComputeAll(failures)),
        }
    }
}

/// The collection state the feature handles see.
#[derive(Debug, Default)]
struct CornerShared {
    records: Vec<Rc<RefCell<CornerRecord>>>,
    active_rule: RuleBinding,
}

/// §10.1/§10.3: the created corner closure feature — a handle onto the one record the
/// collection keeps, so `add`, `item`, `itemByName` and every clone see the same state.
///
/// The members mirror the input's (§10.3), with these differences: `gap` and
/// `overlap` are parameter getters and `overlap` is null unless the alignment is
/// Overlap. A setter edits the feature: it needs the timeline marker immediately before
/// the feature ([`CornerClosureFeature::timeline_object`] → `roll_to(true)`, otherwise
/// code 3), applies the change to a copy of the feature's input, works its values out
/// again and runs the §10.4 checks; only a passing copy is written, so a failed edit
/// changes nothing. The edge setters work the closure kind out again the way the
/// input's do: an override of another kind is dropped, and edges that form no corner
/// leave the kind Undefined, which the checks refuse.
#[derive(Clone, Debug)]
pub struct CornerClosureFeature {
    record: Rc<RefCell<CornerRecord>>,
    shared: Rc<RefCell<CornerShared>>,
}

impl CornerClosureFeature {
    /// The edit pattern: the roll-back gate, `edit` on a candidate copy of the input,
    /// the record rebuild and the §10.4 validation, then the write.
    fn edit<R>(
        &self,
        edit: impl FnOnce(&mut CornerClosureFeatureInput) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        self.record
            .borrow()
            .timeline
            .edit_gate(CANNOT_BE_EDITED_MSG)?;
        let mut candidate = self.record.borrow().input.clone();
        let result = edit(&mut candidate)?;
        normalize(candidate.slots());
        let rule = effective_rule(self.shared.borrow().active_rule.rule());
        let timeline = self.record.borrow().timeline.timeline();
        let scope = timeline.scope(Some(rule.thickness().value()?));
        let data = build_values(&candidate, &rule, &scope)?;
        data.validate()?;
        let mut record = self.record.borrow_mut();
        record.input = candidate;
        record.data = data;
        record.reconcile();
        Ok(result)
    }

    fn input(&self) -> std::cell::Ref<'_, CornerClosureFeatureInput> {
        std::cell::Ref::map(self.record.borrow(), |record| &record.input)
    }

    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> CornerClosureId {
        self.record.borrow().id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// The values the feature was last checked with.
    #[cfg(test)]
    pub(crate) fn data(&self) -> CornerValues {
        self.record.borrow().data.clone()
    }

    /// Whether the feature's design keeps its history; the override getters need it
    /// (§10.3).
    #[must_use]
    pub fn is_history_based(&self) -> bool {
        self.record.borrow().history_based
    }

    /// Sets whether the feature's design keeps its history (the §10.3 override
    /// getters check it).
    pub fn set_history_based(&self, history_based: bool) {
        self.record.borrow_mut().history_based = history_based;
    }

    /// The dominant edge (§10.3).
    #[must_use]
    pub fn dominant_edge(&self) -> Option<EdgeRef> {
        self.input().dominant_edge()
    }

    /// `dominantEdge(value)` (§10.3): set — an edit with the input setter's checks.
    ///
    /// # Errors
    /// The roll-back gate, a null edge or a failing §10.4 check (code 3).
    pub fn set_dominant_edge(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| input.set_dominant_edge(edge)))
    }

    /// The submissive edge (§10.3).
    #[must_use]
    pub fn submissive_edge(&self) -> Option<EdgeRef> {
        self.input().submissive_edge()
    }

    /// `submissiveEdge(value)` (§10.3): set — as [`Self::set_dominant_edge`].
    ///
    /// # Errors
    /// As [`Self::set_dominant_edge`].
    pub fn set_submissive_edge(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| input.set_submissive_edge(edge)))
    }

    /// The closure kind (§10.3).
    #[must_use]
    pub fn closure_type(&self) -> CornerClosureTypes {
        self.input().closure_type()
    }

    /// The alignment kind (§10.3).
    #[must_use]
    pub fn alignment_type(&self) -> CornerClosureAlignmentTypes {
        self.input().alignment_type()
    }

    /// `setToSymmetricGapAlignmentType()` (§10.3): an edit that switches the closure to
    /// the symmetric gap, whatever its current alignment.
    ///
    /// # Errors
    /// The roll-back gate or a failing §10.4 check (code 3).
    pub fn set_to_symmetric_gap_alignment_type(&self) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| Ok(input.set_to_symmetric_gap_alignment_type())))
    }

    /// The parameter of `role`, when the closure holds one.
    fn parameter(&self, role: &'static str) -> Option<SheetMetalParameter> {
        let record = self.record.borrow();
        record
            .numbers
            .parameter(&record.timeline.timeline(), role, 0)
    }

    /// `overlap` (§10.3): the overlap parameter; **null unless the alignment is
    /// Overlap**.
    #[must_use]
    pub fn overlap(&self) -> Option<SheetMetalParameter> {
        self.parameter("Overlap")
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.3): an edit that switches the
    /// closure to an overlap, whatever its current alignment; a null overlap is refused
    /// first.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for the roll-back gate, a null `overlap` or a
    /// failing §10.4 check (code 3).
    pub fn set_to_overlap_alignment_type(
        &self,
        overlap: Option<ValueInput>,
        is_flipped: bool,
    ) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| input.set_to_overlap_alignment_type(overlap, is_flipped)))
    }

    /// `isOverlapFlipped()` (§10.3): get.
    #[must_use]
    pub fn is_overlap_flipped(&self) -> bool {
        self.input().is_overlap_flipped()
    }

    /// `isOverlapFlipped(value)` (§10.3): set — the edit pattern.
    ///
    /// # Errors
    /// The roll-back gate (code 3).
    pub fn set_is_overlap_flipped(&self, flipped: bool) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| Ok(input.set_is_overlap_flipped(flipped))))
    }

    /// `gap` (§10.3): the gap parameter; null while the closure uses the rule's gap.
    #[must_use]
    pub fn gap(&self) -> Option<SheetMetalParameter> {
        self.parameter("Gap")
    }

    /// `gap(value)` (§10.3): set — the edit pattern with the input setter's checks.
    ///
    /// # Errors
    /// The roll-back gate, a null gap or a failing §10.4 check (code 3).
    pub fn set_gap(&self, gap: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| input.set_gap(gap)))
    }

    /// `isWidthExtentAligned()` (§10.3): get.
    #[must_use]
    pub fn is_width_extent_aligned(&self) -> bool {
        self.input().is_width_extent_aligned()
    }

    /// `isWidthExtentAligned(value)` (§10.3): set — the edit pattern.
    ///
    /// # Errors
    /// The roll-back gate (code 3).
    pub fn set_is_width_extent_aligned(&self, aligned: bool) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| Ok(input.set_is_width_extent_aligned(aligned))))
    }

    /// The bend transition (§10.3).
    #[must_use]
    pub fn bend_transition(&self) -> BendTransitionTypes {
        self.input().bend_transition()
    }

    /// `setBendTransition(value)` (§10.3): set — the edit pattern.
    ///
    /// # Errors
    /// The roll-back gate (code 3).
    pub fn set_bend_transition(
        &self,
        transition: BendTransitionTypes,
    ) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| Ok(input.set_bend_transition(transition))))
    }

    /// The §10.3 gate order of the override getters: the history-based gate, then the
    /// kind gate.
    fn override_gate(
        &self,
        kind: CornerClosureTypes,
        message: &'static str,
    ) -> Result<(), SheetMetalError> {
        if !self.is_history_based() {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        if self.closure_type() != kind {
            return Err(SheetMetalError::BadApi(message));
        }
        Ok(())
    }

    /// `twoBendCornerOverride()` (§10.3): the feature's override, a live view whose
    /// changes edit the feature. A feature of a design without history fails with
    /// `HISTORY_BASED_MSG`, one whose kind is not two-bend with
    /// `NOT_A_TWO_BEND_CLOSURE_MSG` (both code 3).
    ///
    /// # Errors
    /// The two gates above (code 3).
    pub fn two_bend_corner_override(&self) -> Result<TwoBendCornerOverride, SheetMetalError> {
        api(|| {
            self.override_gate(CornerClosureTypes::TwoBend, NOT_A_TWO_BEND_CLOSURE_MSG)?;
            let (read, write) = (self.clone(), self.clone());
            Ok(TwoBendCornerOverride::hosted(OverrideHost::new(
                self.record.borrow().timeline.timeline(),
                move || read.input().two_bend_override.clone(),
                move |change| {
                    api(|| {
                        write.edit(|input| {
                            change(&mut input.two_bend_override);
                            Ok(())
                        })
                    })
                },
            )))
        })
    }

    /// `threeBendCornerOverride()` (§10.3): as the two-bend one, for three-bend closures
    /// (`NOT_A_THREE_BEND_CLOSURE_MSG`).
    ///
    /// # Errors
    /// The two gates (code 3).
    pub fn three_bend_corner_override(&self) -> Result<ThreeBendCornerOverride, SheetMetalError> {
        api(|| {
            self.override_gate(CornerClosureTypes::ThreeBend, NOT_A_THREE_BEND_CLOSURE_MSG)?;
            let (read, write) = (self.clone(), self.clone());
            Ok(ThreeBendCornerOverride::hosted(OverrideHost::new(
                self.record.borrow().timeline.timeline(),
                move || read.input().three_bend_override.clone(),
                move |change| {
                    api(|| {
                        write.edit(|input| {
                            change(&mut input.three_bend_override);
                            Ok(())
                        })
                    })
                },
            )))
        })
    }
}

/// §10.1: the corner closure collection of a component.
///
/// `add` and the feature edits build the record against the rule set with
/// [`CornerClosureFeatures::set_active_rule`], or the fail-safe rule when none is set
/// (§4.4).
#[derive(Debug, Default)]
pub struct CornerClosureFeatures {
    shared: Rc<RefCell<CornerShared>>,
    timeline: Timeline,
}

impl CornerClosureFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            shared: Rc::default(),
            timeline: timeline.clone(),
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// Sets the rule the closure values are worked out with (the component's active rule); `None`
    /// falls back to the fail-safe rule (§4.4).
    ///
    /// While set, the rule is used by the component: its `isUsed` reads true and its
    /// `deleteMe` is refused (§4.2).
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    /// `count` (§10.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    /// `item` (§10.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<CornerClosureFeature> {
        let record = Rc::clone(self.shared.borrow().records.get(index)?);
        Some(CornerClosureFeature {
            record,
            shared: Rc::clone(&self.shared),
        })
    }

    /// `itemByName` (§10.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CornerClosureFeature> {
        let index = self
            .shared
            .borrow()
            .records
            .iter()
            .position(|record| record.borrow().name == name)?;
        self.item(index)
    }

    /// `createCornerClosureFeatureInput(dominantEdge, submissiveEdge)`
    /// (§10.1): the factory rejects a null dominant or submissive edge (through
    /// the input setters' checks — `INVALID_DOMINANT_EDGE_ARG_MSG` first, then
    /// `INVALID_SUBMISSIVE_EDGE_ARG_MSG`, code 3) and a missing parent
    /// component (unrepresentable standalone), then sets both edges, which works the
    /// closure kind out from the bends between them.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the edge message (code 3) when
    /// an edge is null.
    pub fn create_corner_closure_feature_input(
        &self,
        dominant_edge: Option<EdgeRef>,
        submissive_edge: Option<EdgeRef>,
    ) -> Result<CornerClosureFeatureInput, SheetMetalError> {
        api(|| {
            let mut input = CornerClosureFeatureInput::empty();
            input.timeline = Some(self.timeline.clone());
            input.set_dominant_edge(dominant_edge)?;
            input.set_submissive_edge(submissive_edge)?;
            Ok(input)
        })
    }

    /// `add(input)` (§10.1): creates the corner closure feature.
    ///
    /// Works out the closure's values from the input against the active rule, runs the
    /// §10.4 checks and adds the feature's step to the timeline; the step works the
    /// corner kind out again, and a kind that differs from the input's, or edges that
    /// form no corner, fail the add. The created feature keeps feature-side overrides
    /// (`isTemporary` false, §1.6) and goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing §10.4 check's identifier, or
    /// with `TWO_BEND_SIZE_REQUIRED_MSG` / `THREE_BEND_RADIUS_REQUIRED_MSG` (code 3) for
    /// an active override whose shape needs a value the override does not carry.
    pub fn add(
        &mut self,
        input: CornerClosureFeatureInput,
    ) -> Result<CornerClosureFeature, SheetMetalError> {
        api(|| {
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            // The closure computes with the values its parameters will hold.
            let mut input = input;
            normalize(input.slots());
            let scope = self.timeline.scope(Some(rule.thickness().value()?));
            let data = build_values(&input, &rule, &scope)?;
            data.validate()?;
            input.two_bend_override = input.two_bend_override.materialized();
            input.three_bend_override = input.three_bend_override.materialized();
            let mut initial = input.clone();
            initial.timeline = None;
            let step = Rc::new(CornerStep {
                record: OnceCell::new(),
                initial,
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let name = format!(
                "Corner{}",
                self.timeline.take_name_number(NameClass::Corner)
            );
            let record = Rc::new(RefCell::new(CornerRecord {
                id: CornerClosureId::new(shared.records.len() as u32),
                name,
                timeline,
                input,
                data,
                history_based: true,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the closure's values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(CornerClosureFeature {
                record,
                shared: Rc::clone(&self.shared),
            })
        })
    }
}

// ---------------------------------------------------------------------------
// Tests: §10.1 factory refusals, §10.2 defaults and setters, §10.3 gate orders, §10.4
// validation order
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::held;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    /// A design with a two-bend and a three-bend corner: the plate's far flange (bent about
    /// x), a flange on the far flange's x = 10 side (bent about z, folding back along it)
    /// and a flange on the plate's x = 0 edge (bent about y).
    fn corner_design() -> Timeline {
        use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
        let timeline = crate::testing::plate();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let edges: [fn(&Timeline) -> EdgeRef; 3] = [
            crate::testing::far_bottom_edge,
            |t| crate::testing::edge(t, [10.0, 6.25, -0.25], [10.0, 6.25, -1.75]),
            |t| crate::testing::edge(t, [0.0, 6.0, 0.0], [0.0, 0.0, 0.0]),
        ];
        for edge in edges {
            let input = flanges.create_edge_flange_input(vec![edge(&timeline)], Some(real(2.0)));
            flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        }
        timeline
    }

    thread_local! {
        /// The corner design each test works on (one per test thread).
        static DESIGN: Timeline = corner_design();
    }

    /// A corner closure collection on the test's corner design.
    fn design_features() -> CornerClosureFeatures {
        DESIGN.with(CornerClosureFeatures::with_timeline)
    }

    /// The edge of the corner design joining `a` and `b`.
    fn design_edge(a: [f64; 3], b: [f64; 3]) -> EdgeRef {
        DESIGN.with(|timeline| crate::testing::edge(timeline, a, b))
    }

    // The side edges move after a previous closure on the same timeline.
    // Reacquire each straight edge on its original flange face.
    fn current_side(left: bool) -> EdgeRef {
        DESIGN.with(|timeline| {
            let body = crate::testing::body(timeline);
            let mut sides = body.edges().into_iter().filter(|&edge| {
                let Some((a, b)) = body.edge_ends(edge) else {
                    return false;
                };
                let on_side = |p: cw_math::Point3| {
                    if left {
                        (p.x + 0.25).abs() < 1e-8 && p.y > 5.
                    } else {
                        (p.y - 6.25).abs() < 1e-8 && p.x < 1.
                    }
                };
                on_side(a) && on_side(b) && ((a.z - b.z).abs() - 1.5).abs() < 1e-8
            });
            let edge = sides.next().expect("flange side");
            assert!(sides.next().is_none());
            edge
        })
    }

    fn left_flange_side() -> EdgeRef {
        current_side(true)
    }

    /// An input on the two-bend corner the far flange and the x = 0 flange make at (0, 6).
    fn two_bend_input() -> CornerClosureFeatureInput {
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(current_side(false)),
                Some(left_flange_side()),
            )
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
        input
    }

    /// An input on the three-bend corner from the far flange's side flange to the x = 0
    /// flange.
    fn three_bend_input() -> CornerClosureFeatureInput {
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(design_edge([10.25, 6.0, -0.25], [10.25, 4.5, -0.25])),
                Some(left_flange_side()),
            )
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::ThreeBend);
        input
    }

    #[test]
    fn factory_null_edges() {
        // §10.1 messages: dominant first, then submissive.
        let features = design_features();
        let err = features
            .create_corner_closure_feature_input(None, Some(crate::testing::loose_edge(2)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_DOMINANT_EDGE_ARG_MSG);
        let err = features
            .create_corner_closure_feature_input(Some(crate::testing::loose_edge(1)), None)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_SUBMISSIVE_EDGE_ARG_MSG);
        // Both null: the dominant edge is reported first.
        let err = features
            .create_corner_closure_feature_input(None, None)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_DOMINANT_EDGE_ARG_MSG);
    }

    #[test]
    fn defaults_match_the_spec() {
        // §10.1/§10.2 API input defaults.
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(crate::testing::loose_edge(1)),
                Some(crate::testing::loose_edge(2)),
            )
            .unwrap();
        assert_eq!(input.dominant_edge(), Some(crate::testing::loose_edge(1)));
        assert_eq!(input.submissive_edge(), Some(crate::testing::loose_edge(2)));
        assert_eq!(
            input.alignment_type(),
            CornerClosureAlignmentTypes::SymmetricGap
        );
        assert!(input.is_width_extent_aligned());
        assert_eq!(input.bend_transition(), BendTransitionTypes::Smooth);
        assert!(!input.is_overlap_flipped());
        assert_eq!(input.overlap(), None);
        assert_eq!(input.gap(), None);
        assert_eq!(input.closure_type(), CornerClosureTypes::Undefined);
    }

    #[test]
    fn input_setter_refusals() {
        // §10.2 messages.
        let mut input = two_bend_input();
        let err = input.set_dominant_edge(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_DOMINANT_EDGE_ARG_MSG);
        let err = input.set_submissive_edge(None).unwrap_err();
        assert_eq!(err.message(), INVALID_SUBMISSIVE_EDGE_ARG_MSG);
        let err = input.set_gap(None).unwrap_err();
        assert_eq!(err.message(), INVALID_GAP_ARG_MSG);
        let err = input
            .set_to_overlap_alignment_type(None, false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_OVERLAP_ARG_MSG);
        // The overlap setter stores null unconditionally.
        assert!(input.set_overlap(None));
        assert_eq!(input.overlap(), None);
    }

    #[test]
    fn alignment_switchers_store_unconditionally() {
        // §10.2: the input switchers write the alignment whatever it was and
        // return true.
        let mut input = two_bend_input();
        assert!(input.set_to_symmetric_gap_alignment_type());
        assert_eq!(
            input.alignment_type(),
            CornerClosureAlignmentTypes::SymmetricGap
        );
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(0.5)), true)
                .unwrap()
        );
        assert_eq!(input.alignment_type(), CornerClosureAlignmentTypes::Overlap);
        assert_eq!(input.overlap(), Some(&real(0.5)));
        assert!(input.is_overlap_flipped());
        // From Overlap: the overlap switcher still applies (re-stores).
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(0.25)), false)
                .unwrap()
        );
        assert_eq!(input.overlap(), Some(&real(0.25)));
        assert!(input.set_to_symmetric_gap_alignment_type());
        assert_eq!(
            input.alignment_type(),
            CornerClosureAlignmentTypes::SymmetricGap
        );
    }

    #[test]
    fn feature_alignment_gate_order() {
        // §10.3: the feature switchers refuse a null overlap,
        // the null-overlap check (overlap variant), then apply.
        let mut features = design_features();
        let feature = features.add(two_bend_input()).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        let err = feature
            .set_to_overlap_alignment_type(None, false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_OVERLAP_ARG_MSG);
        assert!(
            feature
                .set_to_overlap_alignment_type(Some(real(0.5)), false)
                .unwrap()
        );
        assert_eq!(
            feature.alignment_type(),
            CornerClosureAlignmentTypes::Overlap
        );
        // The feature's overlap getter is null unless the alignment is Overlap
        // (§10.3).
        assert_eq!(held(feature.overlap()), Some(real(0.5)));
        assert!(feature.set_to_symmetric_gap_alignment_type().unwrap());
        assert_eq!(feature.overlap(), None);
    }

    #[test]
    fn validation_order() {
        // §10.4 step 4: the Undefined kind fails with the bend-type code.
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(crate::testing::loose_edge(1)),
                Some(crate::testing::loose_edge(2)),
            )
            .unwrap();
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "corner_kind_unresolved");
        // Step 2: Overlap with an out-of-range fraction.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(1.5)), false)
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_overlap_out_of_range");
        // In range (both ends included): passes.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(1.0)), false)
                .unwrap()
        );
        let mut features = design_features();
        assert!(features.add(input).is_ok());
        // Step 3: gap < 1e-5 fails; the null gap passes (rule-default flag).
        let mut input = two_bend_input();
        assert!(input.set_gap(Some(real(1e-6))).unwrap());
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_gap_too_small");
        let input = two_bend_input();
        let mut features = design_features();
        assert!(features.add(input).is_ok());
        // Step 3 applies to both alignments: Overlap with a zero gap fails.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(0.5)), false)
                .unwrap()
        );
        assert!(input.set_gap(Some(real(0.0))).unwrap());
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_gap_too_small");
        // Step 5: TwoBend Square with Tangent placement.
        let mut input = two_bend_input();
        assert!(
            input
                .two_bend_override
                .set_override(
                    TwoBendReliefShapes::Square,
                    Some(real(1.0)),
                    TwoBendCornerOverridePlacements::Tangent
                )
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_square_relief_tangent");
        // Step 5: Round with the size below the floor.
        let mut input = two_bend_input();
        assert!(
            input
                .two_bend_override
                .set_override(
                    TwoBendReliefShapes::Round,
                    Some(real(1e-6)),
                    TwoBendCornerOverridePlacements::Intersection
                )
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_two_bend_relief_too_small");
        // Step 6: ThreeBend RoundWithRadius with the radius below the floor.
        let mut input = three_bend_input();
        assert!(
            input
                .three_bend_override
                .set_override(ThreeBendReliefShapes::RoundWithRadius, Some(real(1e-6)))
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "corner_three_bend_relief_too_small");
    }

    #[test]
    fn override_shape_needs_value_throws() {
        // The size-less state is reachable
        // through the modeled API — `set_override` on a size-less shape, then
        // `set_shape` to Round/Square (the input override is temporary, so the
        // setter has an effect).
        let mut input = two_bend_input();
        assert!(
            input
                .two_bend_override
                .set_override(
                    TwoBendReliefShapes::Tear,
                    None,
                    TwoBendCornerOverridePlacements::Intersection
                )
                .unwrap()
        );
        assert!(
            input
                .two_bend_override
                .set_shape(TwoBendReliefShapes::Square)
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), TWO_BEND_SIZE_REQUIRED_MSG);
        // The three-bend counterpart.
        let mut input = three_bend_input();
        assert!(
            input
                .three_bend_override
                .set_override(ThreeBendReliefShapes::NoReplacement, None)
                .unwrap()
        );
        assert!(
            input
                .three_bend_override
                .set_shape(ThreeBendReliefShapes::RoundWithRadius)
                .unwrap()
        );
        let mut features = design_features();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), THREE_BEND_RADIUS_REQUIRED_MSG);
    }

    #[test]
    fn override_getter_gates() {
        // §10.2/§10.3 messages: the kind gate (input and feature),
        // the history gate (feature only).
        let input = two_bend_input();
        assert!(input.two_bend_corner_override().is_ok());
        let err = input.three_bend_corner_override().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NOT_A_THREE_BEND_CLOSURE_MSG);
        // The Undefined kind fails the same way.
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(crate::testing::loose_edge(1)),
                Some(crate::testing::loose_edge(2)),
            )
            .unwrap();
        let err = input.two_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), NOT_A_TWO_BEND_CLOSURE_MSG);
        // The feature runs the history gate first.
        let mut features = design_features();
        let feature = features.add(two_bend_input()).unwrap();
        assert!(feature.two_bend_corner_override().is_ok());
        feature.set_history_based(false);
        let err = feature.two_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), HISTORY_BASED_MSG);
        let err = feature.three_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), HISTORY_BASED_MSG);
        feature.set_history_based(true);
        let err = feature.three_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), NOT_A_THREE_BEND_CLOSURE_MSG);
    }

    #[test]
    fn names_count_up_from_one() {
        // Corner closures are numbered on their own counter from 1.
        let mut features = design_features();
        let first = features.add(two_bend_input()).unwrap();
        assert_eq!(first.name(), "Corner1");
        let second = features.add(two_bend_input()).unwrap();
        assert_eq!(second.name(), "Corner2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Corner2").is_some());
    }

    #[test]
    fn an_active_override_gives_the_relief_values() {
        // An active two-bend override gives its shape, size and placement; the rule's
        // relief is used otherwise.
        let rule = SheetMetalRule::fail_safe();
        let mut input = two_bend_input();
        assert!(
            input
                .two_bend_override
                .set_override(
                    TwoBendReliefShapes::Round,
                    Some(real(0.5)),
                    TwoBendCornerOverridePlacements::Vertex
                )
                .unwrap()
        );
        let values = build_values(&input, &rule, &Scope::empty()).unwrap();
        assert_eq!(values.two_bend_shape, TwoBendReliefShapes::Round);
        assert_eq!(values.two_bend_size, 0.5);
        assert_eq!(
            values.two_bend_placement,
            TwoBendCornerOverridePlacements::Vertex
        );
        assert!(values.validate().is_ok());
        let mut features = design_features();
        let feature = features.add(input).unwrap();
        assert_eq!(feature.closure_type(), CornerClosureTypes::TwoBend);
        assert_eq!(feature.data().two_bend_size, 0.5);
    }

    /// Values of a two-bend corner that pass every check.
    fn passing_values() -> CornerValues {
        CornerValues {
            dominant_edge: Some(crate::testing::loose_edge(1)),
            submissive_edge: Some(crate::testing::loose_edge(2)),
            alignment: CornerClosureAlignmentTypes::SymmetricGap,
            overlap: 1.0,
            gap: 0.1,
            closure_type: CornerClosureTypes::TwoBend,
            two_bend_shape: TwoBendReliefShapes::Round,
            two_bend_size: 0.5,
            two_bend_placement: TwoBendCornerOverridePlacements::Intersection,
            three_bend_shape: ThreeBendReliefShapes::NoReplacement,
            three_bend_radius: 1.0,
        }
    }

    #[test]
    fn validation_collects_every_failure_in_order() {
        // §10.4: a bad gap and a bad relief placement both reach the status, in order;
        // the first is raised.
        let mut data = passing_values();
        assert!(data.validate_all().is_empty());
        data.gap = 0.0;
        data.two_bend_shape = TwoBendReliefShapes::Square;
        data.two_bend_size = 0.0;
        data.two_bend_placement = TwoBendCornerOverridePlacements::Tangent;
        assert_eq!(
            data.validate_all(),
            vec![
                failure::CORNER_GAP_TOO_SMALL,
                failure::CORNER_SQUARE_RELIEF_TANGENT,
                failure::CORNER_TWO_BEND_RELIEF_TOO_SMALL,
            ]
        );
        assert_eq!(
            data.validate().unwrap_err().message(),
            failure::CORNER_GAP_TOO_SMALL
        );
        // No edges, an Undefined kind and a bad overlap all at once.
        let data = CornerValues {
            dominant_edge: None,
            submissive_edge: None,
            alignment: CornerClosureAlignmentTypes::Overlap,
            overlap: 2.0,
            closure_type: CornerClosureTypes::Undefined,
            ..passing_values()
        };
        assert_eq!(
            data.validate_all(),
            vec![
                failure::CORNER_EDGE_MISSING,
                failure::CORNER_OVERLAP_OUT_OF_RANGE,
                failure::CORNER_KIND_UNRESOLVED,
            ]
        );
    }

    #[test]
    fn non_finite_and_expression_values_are_resolved() {
        // A NaN overlap fails the range check; an expression gap is evaluated as a
        // length ("0.5 mm" is 0.05 cm and passes, "1e-7 cm" fails) and one that does
        // not evaluate fails its own check.
        let mut features = design_features();
        let mut input = two_bend_input();
        input
            .set_to_overlap_alignment_type(Some(real(f64::NAN)), false)
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            failure::CORNER_OVERLAP_OUT_OF_RANGE
        );
        for (gap, ok) in [("0.5 mm", true), ("1e-7 cm", false), ("3 deg", false)] {
            let mut input = two_bend_input();
            input
                .set_gap(Some(ValueInput::Expression(gap.to_owned())))
                .unwrap();
            match features.add(input) {
                Ok(feature) => {
                    assert!(ok, "{gap}");
                    assert!((feature.data().gap - 0.05).abs() < 1e-12);
                }
                Err(err) => {
                    assert!(!ok, "{gap}");
                    assert_eq!(err.message(), failure::CORNER_GAP_TOO_SMALL);
                }
            }
        }
        // An overlap expression is evaluated unitless.
        let mut input = two_bend_input();
        input
            .set_to_overlap_alignment_type(Some(ValueInput::Expression("0.25".to_owned())), false)
            .unwrap();
        let feature = features.add(input).unwrap();
        assert_eq!(feature.data().overlap, 0.25);
    }

    #[test]
    fn rule_defaults_fill_the_record() {
        // A null gap carries the rule's gap; without an override the relief values are
        // the rule's.
        let rule = SheetMetalRule::fail_safe();
        let mut features = design_features();
        let feature = features.add(two_bend_input()).unwrap();
        let data = feature.data();
        assert_eq!(data.gap, rule.gap().value().unwrap());
        assert_eq!(data.two_bend_shape, rule.two_bend_relief_shape());
        assert_eq!(
            data.two_bend_size,
            rule.two_bend_relief_size().value().unwrap()
        );
        let feature = features.add(three_bend_input()).unwrap();
        assert_eq!(
            feature.data().three_bend_shape,
            rule.three_bend_relief_shape()
        );
    }

    #[test]
    fn feature_edits_need_the_roll_back_and_validate_first() {
        // §1.10: at the timeline end an edit fails with code 3; rolled back, an edit
        // whose record fails §10.4 is refused and the feature keeps its state.
        let mut features = design_features();
        let feature = features.add(two_bend_input()).unwrap();
        let err = feature.set_gap(Some(real(0.1))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert_eq!(feature.gap(), None);
        feature.timeline_object().roll_to(true);
        let err = feature.set_gap(Some(real(0.0))).unwrap_err();
        assert_eq!(err.message(), failure::CORNER_GAP_TOO_SMALL);
        assert_eq!(feature.gap(), None);
        assert!(feature.set_gap(Some(real(0.1))).unwrap());
        // The edit is seen through the collection's handle.
        assert_eq!(held(features.item(0).unwrap().gap()), Some(real(0.1)));
        // The override edit runs the same pattern.
        let err = feature
            .two_bend_corner_override()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::Square,
                Some(real(0.5)),
                TwoBendCornerOverridePlacements::Tangent,
            )
            .unwrap_err();
        assert_eq!(err.message(), failure::CORNER_SQUARE_RELIEF_TANGENT);
        assert!(!feature.two_bend_corner_override().unwrap().is_overridden());
    }

    #[test]
    fn created_feature_keeps_feature_side_overrides() {
        // §1.6: the created closure's overrides are not temporary.
        let mut input = two_bend_input();
        input
            .two_bend_corner_override_mut()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::Round,
                Some(real(0.5)),
                TwoBendCornerOverridePlacements::Vertex,
            )
            .unwrap();
        let mut features = design_features();
        let feature = features.add(input).unwrap();
        let override_ = feature.two_bend_corner_override().unwrap();
        assert!(!override_.is_temporary());
        assert!(override_.size_value().is_none());
        assert_eq!(held(override_.size()), Some(real(0.5)));
        // The input-side mutable accessor has the kind gate.
        let mut input = three_bend_input();
        assert!(input.two_bend_corner_override_mut().is_err());
        assert!(input.three_bend_corner_override_mut().is_ok());
    }

    /// The measured plate with a 2 cm flange on its far edge (y = 6) and one on its
    /// right edge (x = 10), so the two flanges meet at the corner (10, 6).
    fn flanged_corner() -> (Timeline, CornerClosureFeatures) {
        use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
        let timeline = crate::testing::plate();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let far = crate::testing::far_bottom_edge(&timeline);
        let right = crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 6.0, 0.0]);
        let input = flanges.create_edge_flange_input(vec![far, right], Some(real(2.0)));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let features = CornerClosureFeatures::with_timeline(&timeline);
        (timeline, features)
    }

    /// The side edges of the two flanges at the corner, far flange first.
    fn corner_edges(timeline: &Timeline) -> (EdgeRef, EdgeRef) {
        (
            crate::testing::edge(timeline, [10.0, 6.25, -0.25], [10.0, 6.25, -1.75]),
            crate::testing::edge(timeline, [10.25, 6.0, -1.75], [10.25, 6.0, -0.25]),
        )
    }

    #[test]
    fn two_flanges_off_one_face_make_a_two_bend_corner() {
        let (timeline, features) = flanged_corner();
        let (far, right) = corner_edges(&timeline);
        let input = features
            .create_corner_closure_feature_input(Some(far), Some(right))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
        // Either edge can lead.
        let input = features
            .create_corner_closure_feature_input(Some(right), Some(far))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
    }

    #[test]
    fn edges_that_form_no_corner_are_undefined() {
        // Two edges of the flat plate, and a flange edge with a plate edge.
        let timeline = crate::testing::plate();
        let features = CornerClosureFeatures::with_timeline(&timeline);
        let far = crate::testing::far_bottom_edge(&timeline);
        let right = crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 6.0, 0.0]);
        let input = features
            .create_corner_closure_feature_input(Some(far), Some(right))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::Undefined);
        let (timeline, features) = flanged_corner();
        let (far, _) = corner_edges(&timeline);
        let near = crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let input = features
            .create_corner_closure_feature_input(Some(far), Some(near))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::Undefined);
    }

    #[test]
    fn a_change_of_kind_drops_the_other_kinds_override() {
        let (timeline, features) = flanged_corner();
        let (far, right) = corner_edges(&timeline);
        let mut input = features
            .create_corner_closure_feature_input(Some(far), Some(right))
            .unwrap();
        input
            .two_bend_corner_override_mut()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::Round,
                Some(real(0.5)),
                TwoBendCornerOverridePlacements::Vertex,
            )
            .unwrap();
        // Setting the same edge again keeps the kind and its override.
        input.set_submissive_edge(Some(right)).unwrap();
        assert!(
            input
                .two_bend_corner_override_mut()
                .unwrap()
                .is_overridden()
        );
        // An edge that forms no corner makes the kind Undefined and drops the override.
        let near = crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        input.set_submissive_edge(Some(near)).unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::Undefined);
        input.set_submissive_edge(Some(right)).unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
        assert!(
            !input
                .two_bend_corner_override_mut()
                .unwrap()
                .is_overridden()
        );
        // An edge no body has leaves the kind as it was.
        input
            .set_submissive_edge(Some(crate::testing::loose_edge(9)))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
    }

    #[test]
    fn three_bends_about_three_axes_make_a_three_bend_corner() {
        // The far flange (bent about x), a flange on its x = 10 side (bent about z, it
        // folds back along the far flange) and a flange on the plate's x = 0 edge (bent
        // about y): from the side flange to the x = 0 flange the faces run through three
        // bends about three different axes.
        use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
        let timeline = crate::testing::plate();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let far = crate::testing::far_bottom_edge(&timeline);
        let input = flanges.create_edge_flange_input(vec![far], Some(real(2.0)));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let far_side = crate::testing::edge(&timeline, [10.0, 6.25, -0.25], [10.0, 6.25, -1.75]);
        let input = flanges.create_edge_flange_input(vec![far_side], Some(real(2.0)));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let left = crate::testing::edge(&timeline, [0.0, 6.0, 0.0], [0.0, 0.0, 0.0]);
        let input = flanges.create_edge_flange_input(vec![left], Some(real(2.0)));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let features = CornerClosureFeatures::with_timeline(&timeline);
        let side_flange_side =
            crate::testing::edge(&timeline, [10.25, 6.0, -0.25], [10.25, 4.5, -0.25]);
        let left_flange_side =
            crate::testing::edge(&timeline, [-0.25, 6.0, -0.25], [-0.25, 6.0, -1.75]);
        let input = features
            .create_corner_closure_feature_input(Some(side_flange_side), Some(left_flange_side))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::ThreeBend);
        // The side flange's free end runs along its own bend: no corner.
        let side_flange_end =
            crate::testing::edge(&timeline, [10.25, 4.5, -0.25], [10.25, 4.5, -1.75]);
        let input = features
            .create_corner_closure_feature_input(Some(side_flange_end), Some(left_flange_side))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::Undefined);
        // The far flange and the x = 0 flange meet at (0, 6): two bends.
        let far_flange_side =
            crate::testing::edge(&timeline, [0.0, 6.25, -1.75], [0.0, 6.25, -0.25]);
        let input = features
            .create_corner_closure_feature_input(Some(far_flange_side), Some(left_flange_side))
            .unwrap();
        assert_eq!(input.closure_type(), CornerClosureTypes::TwoBend);
    }

    #[test]
    fn a_corner_whose_flange_goes_away_upstream_fails_to_compute() {
        use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
        let timeline = crate::testing::plate();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let far = crate::testing::far_bottom_edge(&timeline);
        let input = flanges.create_edge_flange_input(vec![far], Some(real(2.0)));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let left = crate::testing::edge(&timeline, [0.0, 6.0, 0.0], [0.0, 0.0, 0.0]);
        let input = flanges.create_edge_flange_input(vec![left], Some(real(2.0)));
        let left_flange = flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        let mut corners = CornerClosureFeatures::with_timeline(&timeline);
        let input = corners
            .create_corner_closure_feature_input(
                Some(crate::testing::edge(
                    &timeline,
                    [0.0, 6.25, -1.75],
                    [0.0, 6.25, -0.25],
                )),
                Some(crate::testing::edge(
                    &timeline,
                    [-0.25, 6.0, -0.25],
                    [-0.25, 6.0, -1.75],
                )),
            )
            .unwrap();
        let corner = corners.add(input).unwrap();
        assert!(corner.timeline_object().compute_error().is_none());
        // Without the x = 0 flange the submissive edge's id names another edge of the plate,
        // which forms no corner: the kind has changed and the feature keeps its own.
        assert!(left_flange.timeline_object().set_suppressed(true));
        assert_eq!(
            corner.timeline_object().compute_error(),
            Some(SheetMetalError::Compute(failure::CORNER_KIND_CHANGED))
        );
        assert!(left_flange.timeline_object().set_suppressed(false));
        assert!(corner.timeline_object().compute_error().is_none());
        assert_eq!(corner.closure_type(), CornerClosureTypes::TwoBend);
    }

    #[test]
    fn the_compute_reports_every_failing_check_in_order() {
        // A record whose gap and relief both fail, computed where the corner cannot be
        // analysed: the gap failure, then the classification failure in the kind check's
        // place, then the relief failure.
        let mut input = two_bend_input();
        input.set_gap(Some(real(0.0))).unwrap();
        input
            .two_bend_corner_override_mut()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::Square,
                Some(real(0.5)),
                TwoBendCornerOverridePlacements::Tangent,
            )
            .unwrap();
        input.timeline = None;
        let step = CornerStep {
            record: OnceCell::new(),
            initial: input,
            shared: Weak::new(),
        };
        assert_eq!(
            step.compute(&mut BodySet::default(), &ParameterStore::default()),
            Err(SheetMetalError::ComputeAll(vec![
                failure::CORNER_GAP_TOO_SMALL,
                failure::CORNER_NOT_ANALYSED,
                failure::CORNER_SQUARE_RELIEF_TANGENT,
            ]))
        );
    }

    #[test]
    fn round_relief_cuts_both_bends_and_the_adjoining_panels() {
        for reverse in [false, true] {
            let (timeline, mut features) = flanged_corner();
            let (a, b) = corner_edges(&timeline);
            let (a, b) = if reverse { (b, a) } else { (a, b) };
            let mut input = features
                .create_corner_closure_feature_input(Some(a), Some(b))
                .unwrap();
            input
                .two_bend_corner_override_mut()
                .unwrap()
                .set_override(
                    TwoBendReliefShapes::Round,
                    Some(real(0.8)),
                    TwoBendCornerOverridePlacements::Intersection,
                )
                .unwrap();
            features.add(input).unwrap();
            let body = crate::testing::body(&timeline);

            // The reported spline lengths (0.471827 and 0.827461) fall short
            // of the mapped circle. Integrate its axial and circumferential
            // speeds independently of the fitted curve.
            let length = |rho: f64| {
                let neutral = 0.36;
                let radius = 0.4;
                let half = (std::f64::consts::FRAC_PI_4 * neutral / radius).asin();
                let h = half / 1024.;
                (0..1024)
                    .map(|i| {
                        let (s, c) = ((f64::from(i) + 0.5) * h).sin_cos();
                        radius * s.hypot(c * rho / neutral)
                    })
                    .sum::<f64>()
                    * 2.
                    * h
            };
            check_bend_trims(&body, 0.1627535946, [length(0.25), length(0.5)].repeat(2));
            let flat = geometry::flat_layout(&body, crate::testing::top_face(&timeline))
                .unwrap()
                .body;
            for (part, counts, volume) in [
                (&body, [25, 57, 34], 23.3861493569),
                (&flat, [9, 21, 14], 23.292854075),
            ] {
                assert_eq!(
                    [
                        part.faces().len(),
                        part.edges().len(),
                        part.vertices().len()
                    ],
                    counts
                );
                assert!((part.volume() - volume).abs() < 1e-8, "{}", part.volume());
            }
        }
    }

    #[test]
    fn square_relief_cuts_both_bends_and_the_adjoining_panels() {
        for reverse in [false, true] {
            let (timeline, mut features) = flanged_corner();
            let (a, b) = corner_edges(&timeline);
            let (a, b) = if reverse { (b, a) } else { (a, b) };
            let mut input = features
                .create_corner_closure_feature_input(Some(a), Some(b))
                .unwrap();
            input
                .two_bend_corner_override_mut()
                .unwrap()
                .set_override(
                    TwoBendReliefShapes::Square,
                    Some(real(0.8)),
                    TwoBendCornerOverridePlacements::Intersection,
                )
                .unwrap();
            features.add(input).unwrap();
            let body = crate::testing::body(&timeline);
            assert!(
                (body.volume() - 23.3619722278).abs() < 1e-8,
                "{}",
                body.volume()
            );
            assert!((body.flat_area() * body.thickness() - 23.2691058457).abs() < 1e-8);
            assert_eq!(body.vertices().len(), 36);
        }
    }

    fn check_bend_trims(body: &crate::body::SheetBody, area: f64, mut expected: Vec<f64>) {
        use cw_math::eval::CurveEvaluator;
        let mut lengths: Vec<_> = body
            .edges()
            .into_iter()
            .filter_map(|e| {
                let curve @ cw_geom::Curve3D::Nurbs(_) = body.edge_curve(e)? else {
                    return None;
                };
                let range = curve.parameter_range();
                Some(curve.length_between(range.start, range.end).unwrap())
            })
            .collect();
        lengths.sort_by(f64::total_cmp);
        expected.sort_by(f64::total_cmp);
        assert_eq!(lengths.len(), expected.len());
        for (actual, target) in lengths.into_iter().zip(expected) {
            assert!((actual - target).abs() < 2e-6, "{actual} vs {target}");
        }
        let sides: Vec<_> = body
            .faces()
            .into_iter()
            .filter(|&f| matches!(body.face_surface(f), Some(cw_geom::Surface::Nurbs(_))))
            .collect();
        assert_eq!(sides.len(), 2);
        for f in sides {
            assert!((body.face_area(f).unwrap() - area).abs() < 2e-7);
        }
    }

    #[test]
    fn curved_weld_ends() {
        for (shape, formed, developed) in [
            (TwoBendReliefShapes::ArcWeld, 23.4018721122, 23.3079415229),
            (TwoBendReliefShapes::LaserWeld, 23.395736189, 23.3018055998),
        ] {
            let (timeline, mut features) = flanged_corner();
            let (a, b) = corner_edges(&timeline);
            let mut input = features
                .create_corner_closure_feature_input(Some(a), Some(b))
                .unwrap();
            input
                .two_bend_corner_override_mut()
                .unwrap()
                .set_override(
                    shape,
                    Some(real(0.8)),
                    TwoBendCornerOverridePlacements::Intersection,
                )
                .unwrap();
            features.add(input).unwrap();
            let body = crate::testing::body(&timeline);
            check_bend_trims(
                &body,
                0.1628798328,
                [0.4309445639, 0.2645238752, 0.21300182, 0.4014513381].repeat(2),
            );
            assert_eq!(
                [
                    body.faces().len(),
                    body.edges().len(),
                    body.vertices().len()
                ],
                [23, 51, 30]
            );
            assert!(
                (body.volume() - formed).abs() < 0.00015,
                "{}",
                body.volume()
            );
            let flat = geometry::flat_layout(&body, crate::testing::top_face(&timeline))
                .unwrap()
                .body;
            check_bend_trims(&flat, 0.1571214524, [0.3337845485, 0.2947012036].repeat(4));
            assert_eq!(
                [
                    flat.faces().len(),
                    flat.edges().len(),
                    flat.vertices().len()
                ],
                [11, 31, 22]
            );
            assert!(
                (flat.volume() - developed).abs() < 0.00004,
                "{}",
                flat.volume()
            );
        }
    }

    #[test]
    fn tear_relief_meets_at_one_developed_corner() {
        let (timeline, mut features) = flanged_corner();
        let (a, b) = corner_edges(&timeline);
        let mut input = features
            .create_corner_closure_feature_input(Some(a), Some(b))
            .unwrap();
        input
            .two_bend_corner_override_mut()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::Tear,
                Some(real(0.8)),
                TwoBendCornerOverridePlacements::Intersection,
            )
            .unwrap();
        features.add(input).unwrap();
        let body = crate::testing::body(&timeline);
        assert_eq!(
            [
                body.faces().len(),
                body.edges().len(),
                body.vertices().len()
            ],
            [22, 44, 24]
        );
        assert!((body.volume() - 23.4219516812).abs() < 6e-5);
        let flat = geometry::flat_layout(&body, crate::testing::top_face(&timeline))
            .unwrap()
            .body;
        assert_eq!(
            [
                flat.faces().len(),
                flat.edges().len(),
                flat.vertices().len()
            ],
            [8, 18, 12]
        );
        assert!(
            (flat.volume() - 23.3362271777).abs() < 1e-8,
            "{}",
            flat.volume()
        );
        assert!((flat.volume() - body.flat_area() * body.thickness()).abs() < 1e-9);
    }

    #[test]
    fn linear_weld_extends_the_bend_to_the_flange_end() {
        let (timeline, mut features) = flanged_corner();
        let (a, b) = corner_edges(&timeline);
        let mut input = features
            .create_corner_closure_feature_input(Some(a), Some(b))
            .unwrap();
        input
            .two_bend_corner_override_mut()
            .unwrap()
            .set_override(
                TwoBendReliefShapes::LinearWeld,
                Some(real(0.8)),
                TwoBendCornerOverridePlacements::Intersection,
            )
            .unwrap();
        features.add(input).unwrap();
        let body = crate::testing::body(&timeline);
        assert_eq!(
            [
                body.faces().len(),
                body.edges().len(),
                body.vertices().len()
            ],
            [22, 44, 24]
        );
        let sides: Vec<_> = body
            .faces()
            .into_iter()
            .filter(|&f| matches!(body.face_surface(f), Some(cw_geom::Surface::Nurbs(_))))
            .collect();
        assert_eq!(sides.len(), 2);
        for side in sides {
            assert!((body.face_area(side).unwrap() - 0.1484396234).abs() < 1e-9);
        }
        // The developed cut is a straight diagonal. The recorded spline fit
        // differs slightly in the integrated volume of the two bend ends.
        assert!(
            (body.volume() - 23.4219516812).abs() < 6e-5,
            "{}",
            body.volume()
        );
        let flat = geometry::flat_layout(&body, crate::testing::top_face(&timeline))
            .unwrap()
            .body;
        assert_eq!(
            [
                flat.faces().len(),
                flat.edges().len(),
                flat.vertices().len()
            ],
            [10, 24, 16]
        );
        assert!(
            (flat.volume() - 23.3272203655).abs() < 5e-6,
            "{}",
            flat.volume()
        );
    }

    #[test]
    fn symmetric_gap_changes_the_solid_and_rolls_back() {
        let (timeline, mut features) = flanged_corner();
        let initial = crate::testing::body(&timeline).volume();
        let (a, b) = corner_edges(&timeline);
        let input = features
            .create_corner_closure_feature_input(Some(a), Some(b))
            .unwrap();
        let feature = features.add(input).unwrap();
        let body = crate::testing::body(&timeline);
        assert!(
            (body.volume() - 23.4111119687).abs() < 1e-8,
            "{}",
            body.volume()
        );
        assert_eq!(body.vertices().len(), 28);
        assert!(feature.timeline_object().roll_to(true));
        assert_eq!(crate::testing::body(&timeline).volume(), initial);
        feature.set_gap(Some(real(0.1))).unwrap();
        assert!(feature.timeline_object().roll_to(false));
        let body = crate::testing::body(&timeline);
        assert!(
            (body.volume() - 23.4906614816).abs() < 1e-8,
            "{}",
            body.volume()
        );
        crate::testing::edge(
            &timeline,
            [10.1792893219, 6.25, -1.75],
            [10.1792893219, 6.25, -0.25],
        );
    }
}
