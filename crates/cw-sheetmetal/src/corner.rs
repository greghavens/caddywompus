//! §10 Corner closure: the [`CornerClosureFeatures`] collection, the
//! [`CornerClosureFeatureInput`] the factory produces, the created
//! [`CornerClosureFeature`], the shared internal [`CornerData`] record and its
//! §10.4 validation.
//!
//! A corner closure terminates two flanges meeting at a corner: it replaces the
//! corner material with either a symmetric gap or an overlap (§10.2), and the
//! relief it leaves has two kinds (§10.3) — the two-bend closure (the corner
//! material becomes a relief shape) and the three-bend closure (the corner
//! material becomes an additional bend). The closure kind is worked out from
//! the edge geometry (§10.1/§10.3): the edge setters work it out again from the
//! bends the faces pass through between the two edges.
//!
//! Set-time checks (§10.1/§10.2):
//! the edge setters reject a null edge (`INVALID_DOMINANT_EDGE_ARG_MSG` /
//! `INVALID_SUBMISSIVE_EDGE_ARG_MSG`, code 3 — the factory sets both edges
//! through these setters), the gap setter rejects null (`INVALID_GAP_ARG_MSG`)
//! and the bend-transition setter rejects an out-of-range value ("Invalid
//! bendTransition argument", unrepresentable on the typed enum). The alignment
//! switchers store unconditionally at the input layer (they write the alignment
//! and return true without a state check); the §10.3 state-machine expectation
//! is a pin (UNCERTAIN SM-38).
//!
//! The feature-side switchers run this gate order: the support gate
//! (`FEATURE_NOT_SUPPORTED_MSG`, code 3 — an environment/entitlement check that
//! always passes here), the roll-back gate ("The feature cannot be edited", code 3 —
//! every feature setter needs the timeline marker immediately before the feature),
//! then for the overlap variant the null-overlap check
//! (`INVALID_OVERLAP_ARG_MSG`, code 3), then the input retrieval (whose
//! internal failure, code 2, is unrepresentable — the feature always carries
//! its own input), then the input setter call (whose internal failure on a
//! false return, code 2, is unreachable — the input setters always succeed).
//! The re-execution rebuilds the record and runs the §10.4 validation; a failing
//! candidate is refused (code 3) and the feature keeps its state.
//!
//! The `add` path builds the internal [`CornerData`] record from the input:
//! the alignment is copied; for Overlap
//! with a non-null overlap the overlap is evaluated and stored under the
//! parameter name "CornerClosureOverlap" (an expression is evaluated unitless); a
//! **null gap flags the record's miter gap as the rule default** (§10.1: the record
//! carries the rule's gap), otherwise the evaluated gap is stored under
//! "CornerClosureGap" and the flag cleared; a value that does not evaluate is stored as
//! NaN and fails its own §10.4 check; `isWidthExtentAligned`
//! copies to `isExtendAligned`; the bend transition copies; a two-bend corner
//! with an active override copies the relief shape, placement and (for Round
//! and Square) the size ("TwoBendReliefSize") and clears the shape-default
//! flag — a Round or Square override without a size fails the record build
//! (code 3, [`TWO_BEND_SIZE_REQUIRED_MSG`]); the state is reachable through the
//! modeled API (`setOverride` on a size-less shape followed by `set_shape`); a
//! three-bend corner copies the same way (shape and radius, "ThreeBendReliefRadius",
//! code 3 [`THREE_BEND_RADIUS_REQUIRED_MSG`] for RoundWithRadius without a radius);
//! without an active override the relief shape, size/radius and placement are the
//! rule's. The rule is the collection's active rule, or the fail-safe rule (§4.4).
//! The closure kind comes from the edges (see the edge setters); the record then runs
//! [`CornerData::validate`].
//!
//! [`CornerData::validate`] (§10.4) adds **every** failing
//! check's identifier to the compute status in this order
//! ([`CornerData::validate_all`] returns them all); `add` and the feature edits raise
//! the first. A value that is not finite fails its own check:
//! 1. an empty edge reference → CORNER_EDGE_MISSING;
//! 2. Overlap alignment with the overlap fraction `< 0.0 || > 1.0` →
//!    CORNER_OVERLAP_OUT_OF_RANGE;
//! 3. gap `< 1e-5` cm → CORNER_GAP_TOO_SMALL (both alignments; the
//!    check is unconditional on the resolved gap — the rule-default
//!    flag is consumed at resolve time, when the rule's gap is filled in, so a
//!    built record always carries a value);
//! 4. closure type not TwoBend/ThreeBend → CORNER_KIND_UNRESOLVED (steps
//!    4–6 run only once the compute context is set, which it always is when
//!    validation runs in the pipeline, so the model runs them unconditionally);
//! 5. TwoBend: Square shape with a placement that is neither Intersection nor
//!    Vertex (i.e. Tangent) → CORNER_SQUARE_RELIEF_TANGENT; Round
//!    or Square with size `< 1e-5` → CORNER_TWO_BEND_RELIEF_TOO_SMALL;
//! 6. ThreeBend: RoundWithRadius with radius `< 1e-5` →
//!    CORNER_THREE_BEND_RELIEF_TOO_SMALL.
//!
//! The identifiers are compute status IDs (reported the same way as the flange
//! compute failures), so they surface with code 3 — the pattern the §6.11
//! measurement established for `FLANGE_PROFILE_REJECTED` and the committed
//! flanges model uses (`SheetMetalError::BadApi(identifier)`).
//!
//! The override getters (§10.2/§10.3)
//! gate on the closure kind: the input's getters fail with "Not a two-bend corner
//! closure" / `NOT_A_THREE_BEND_CLOSURE_MSG` (code 3) when the kind is not
//! the matching one (the Undefined kind fails the same way — the check is
//! `kind != 1` / `kind != 2`); the feature's getters run the history-based gate
//! first (`HISTORY_BASED_MSG`, code 3),
//! then the kind gate, then the override retrieval (whose internal failure
//! "InternalValidationError : override", code 2, is unrepresentable).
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
/// §10.2: the out-of-range-transition message of the bend-transition setter; the
/// typed enum cannot hold an invalid value, so the failure path is unrepresentable
/// (the setter stores and returns true).
#[allow(dead_code)]
const INVALID_BEND_TRANSITION_ARG_MSG: &str = "unknown bend transition";
/// §10.2: the null-overlap message of the alignment switchers (input and feature).
const INVALID_OVERLAP_ARG_MSG: &str = "an overlap closure needs the overlap";
/// §10.2: the support-gate message of the switchers and the overlap accessors
/// (input and feature); an environment/entitlement check that always passes in
/// this standalone model.
#[allow(dead_code)]
const FEATURE_NOT_SUPPORTED_MSG: &str = "corner closures are not available";
/// §10.3: the history-based gate message of the feature override getters.
const HISTORY_BASED_MSG: &str = "this member needs a design that keeps its history";
/// §10.2/§10.3: the kind-gate messages of the override getters (input and
/// feature). The Undefined kind fails the same way — the check compares the kind
/// to 1 and 2.
const NOT_A_TWO_BEND_CLOSURE_MSG: &str = "only a two-bend corner closure has this member";
const NOT_A_THREE_BEND_CLOSURE_MSG: &str = "only a three-bend corner closure has this member";
/// An active two-bend override whose shape is Round or Square but whose size is
/// null fails the record build with this message (code 3). The state is reachable
/// through the modeled API (`setOverride` on a size-less shape, then `set_shape`
/// to Round/Square).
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

/// The internal (persisted) two-bend relief placement numbering (§3 notes: no
/// `No` value; Intersection=0, Tangent=1, Vertex=2). The override enum
/// ([`TwoBendCornerOverridePlacements`]) has a different order (Tangent=0).
const TWO_BEND_PLACEMENT_INTERSECTION: i32 = 0;
const TWO_BEND_PLACEMENT_TANGENT: i32 = 1;
const TWO_BEND_PLACEMENT_VERTEX: i32 = 2;

/// Maps the override placement enum onto the internal numbering (§3).
const fn placement_to_internal(placement: TwoBendCornerOverridePlacements) -> i32 {
    match placement {
        TwoBendCornerOverridePlacements::Tangent => TWO_BEND_PLACEMENT_TANGENT,
        TwoBendCornerOverridePlacements::Intersection => TWO_BEND_PLACEMENT_INTERSECTION,
        TwoBendCornerOverridePlacements::Vertex => TWO_BEND_PLACEMENT_VERTEX,
    }
}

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

/// §10.4: the internal corner-data record (the design-capture class holds one).
///
/// The defaults are **not** the API input defaults: both edge
/// references empty; alignment SymmetricGap; overlap fraction 1.0; overlap
/// flipped false; gap 0 (a placeholder — a real gap must be supplied before
/// compute unless the rule-default flag is set); bend transition Smooth;
/// `isExtendAligned` false; two-bend relief shape Round, size 1.0, placement
/// Intersection (internal numbering 0), with the shape-default flag initially
/// true; three-bend shape NoReplacement, radius 1.0, with its shape-default
/// flag initially true; corner type Undefined.
///
/// The gap flag: a null input gap sets the rule-default flag and the record carries
/// the rule's gap (§10.1); an expression overlap/gap/size/radius is evaluated when the
/// record is built (NaN when it does not evaluate). The record is built by
/// [`CornerClosureFeatures::add`] and the feature edits only; the
/// record's own setters belong to the design-capture path the standalone model
/// does not exercise.
#[derive(Clone, Debug)]
pub struct CornerData {
    dominant_edge: Option<EdgeRef>,
    submissive_edge: Option<EdgeRef>,
    alignment: CornerClosureAlignmentTypes,
    overlap: f64,
    is_overlap_flipped: bool,
    miter_gap: Option<f64>,
    miter_gap_default: bool,
    bend_transition: BendTransitionTypes,
    is_extend_aligned: bool,
    closure_type: CornerClosureTypes,
    two_bend_shape: TwoBendReliefShapes,
    two_bend_size: f64,
    two_bend_placement: i32,
    is_two_bend_shape_default: bool,
    three_bend_shape: ThreeBendReliefShapes,
    three_bend_radius: f64,
    is_three_bend_shape_default: bool,
}

impl Default for CornerData {
    fn default() -> Self {
        Self::new()
    }
}

impl CornerData {
    /// The record defaults (see the struct docs).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            dominant_edge: None,
            submissive_edge: None,
            alignment: CornerClosureAlignmentTypes::SymmetricGap,
            overlap: 1.0,
            is_overlap_flipped: false,
            miter_gap: None,
            miter_gap_default: false,
            bend_transition: BendTransitionTypes::Smooth,
            is_extend_aligned: false,
            closure_type: CornerClosureTypes::Undefined,
            two_bend_shape: TwoBendReliefShapes::Round,
            two_bend_size: 1.0,
            two_bend_placement: TWO_BEND_PLACEMENT_INTERSECTION,
            is_two_bend_shape_default: true,
            three_bend_shape: ThreeBendReliefShapes::NoReplacement,
            three_bend_radius: 1.0,
            is_three_bend_shape_default: true,
        }
    }

    /// The dominant edge reference (empty until the request copies it).
    #[must_use]
    pub const fn dominant_edge(&self) -> Option<EdgeRef> {
        self.dominant_edge
    }

    /// The submissive edge reference.
    #[must_use]
    pub const fn submissive_edge(&self) -> Option<EdgeRef> {
        self.submissive_edge
    }

    /// The alignment (§10.4 step 2).
    #[must_use]
    pub const fn alignment(&self) -> CornerClosureAlignmentTypes {
        self.alignment
    }

    /// The overlap fraction (§10.4 step 2); the default 1.0 stands for no value.
    #[must_use]
    pub const fn overlap(&self) -> f64 {
        self.overlap
    }

    /// The overlap flip.
    #[must_use]
    pub const fn is_overlap_flipped(&self) -> bool {
        self.is_overlap_flipped
    }

    /// The evaluated miter gap (the rule's gap when the rule-default flag is set); null
    /// only on a record that was never built.
    #[must_use]
    pub const fn miter_gap(&self) -> Option<f64> {
        self.miter_gap
    }

    /// The rule-default gap flag (§10.1: a null input gap sets it).
    #[must_use]
    pub const fn is_miter_gap_default(&self) -> bool {
        self.miter_gap_default
    }

    /// The bend transition.
    #[must_use]
    pub const fn bend_transition(&self) -> BendTransitionTypes {
        self.bend_transition
    }

    /// The `isExtendAligned` flag (copied from `isWidthExtentAligned`).
    #[must_use]
    pub const fn is_extend_aligned(&self) -> bool {
        self.is_extend_aligned
    }

    /// The closure kind.
    #[must_use]
    pub const fn closure_type(&self) -> CornerClosureTypes {
        self.closure_type
    }

    /// The two-bend relief shape.
    #[must_use]
    pub const fn two_bend_shape(&self) -> TwoBendReliefShapes {
        self.two_bend_shape
    }

    /// The two-bend relief size (cm).
    #[must_use]
    pub const fn two_bend_size(&self) -> f64 {
        self.two_bend_size
    }

    /// The two-bend relief placement in the internal numbering (§3).
    #[must_use]
    pub const fn two_bend_placement(&self) -> i32 {
        self.two_bend_placement
    }

    /// The two-bend shape-default flag (true while the rule default stands).
    #[must_use]
    pub const fn is_two_bend_shape_default(&self) -> bool {
        self.is_two_bend_shape_default
    }

    /// The three-bend relief shape.
    #[must_use]
    pub const fn three_bend_shape(&self) -> ThreeBendReliefShapes {
        self.three_bend_shape
    }

    /// The three-bend relief radius (cm).
    #[must_use]
    pub const fn three_bend_radius(&self) -> f64 {
        self.three_bend_radius
    }

    /// The three-bend shape-default flag (true while the rule default stands;
    /// cleared when an active three-bend override copies its shape). The
    /// initial value is by symmetry with the two-bend flag (whose true default
    /// is confirmed); its own initial value is not confirmed.
    #[must_use]
    pub const fn is_three_bend_shape_default(&self) -> bool {
        self.is_three_bend_shape_default
    }

    /// §10.4: every failing check's identifier, in this order (the compute adds each
    /// one to its status). A value that is not finite — an expression that did not
    /// evaluate, a NaN or an infinite real — fails its own check.
    #[must_use]
    pub fn validate_all(&self) -> Vec<&'static str> {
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
        // Step 3: the gap floor — both alignments, on the resolved gap (the rule's gap
        // when the rule-default flag is set).
        if let Some(gap) = self.miter_gap
            && !(gap >= MIN_GAP && gap.is_finite())
        {
            failures.push(failure::CORNER_GAP_TOO_SMALL);
        }
        // Steps 4–6: the closure kind and the per-kind relief checks.
        match self.closure_type {
            CornerClosureTypes::TwoBend => {
                // Step 5: Square with a placement that is neither Intersection
                // nor Vertex (i.e. Tangent fails).
                if self.two_bend_shape == TwoBendReliefShapes::Square
                    && self.two_bend_placement != TWO_BEND_PLACEMENT_INTERSECTION
                    && self.two_bend_placement != TWO_BEND_PLACEMENT_VERTEX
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
            // Step 4: the kind is not two-bend and not three-bend (§10.3: a
            // classification result of 0 writes Undefined and raises the
            // bend-type failure).
            CornerClosureTypes::Undefined => failures.push(failure::CORNER_KIND_UNRESOLVED),
        }
        failures
    }

    /// §10.4: the validation — [`Self::validate_all`] collects every failing check;
    /// the first one is raised.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check's identifier
    /// (§10.4 steps 1–6), code 3.
    pub fn validate(&self) -> Result<(), SheetMetalError> {
        match self.validate_all().first() {
            Some(failure) => Err(SheetMetalError::BadApi(failure)),
            None => Ok(()),
        }
    }
}

/// §10.2: the input the factory produces.
///
/// The defaults (U-39 resolved): both edges (the factory requires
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

    /// `dominantEdge(value)` (§10.2): set — a null edge throws "Invalid
    /// dominantEdge argument" (code 3). Setting the edge reworks the
    /// closure kind from the geometry.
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

    /// `submissiveEdge(value)` (§10.2): set — a null edge throws "Invalid
    /// submissiveEdge argument" (code 3).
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
    /// alignment unconditionally and returns true (no state
    /// check at this layer); the §10.3 state-machine
    /// expectation is a pin (UNCERTAIN SM-38).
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

    /// `gap(value)` (§10.2): set — a null argument throws "Invalid gap
    /// argument" (code 3).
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

    /// `setBendTransition(value)` (§10.2): set — the setter fails with "Invalid
    /// bendTransition argument" (code 3) for an out-of-range
    /// value; the typed enum cannot hold one, so the throw path is
    /// unrepresentable and the setter stores and returns true.
    pub const fn set_bend_transition(&mut self, transition: BendTransitionTypes) -> bool {
        self.bend_transition = transition;
        true
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.2): a null overlap
    /// fails with `INVALID_OVERLAP_ARG_MSG` (code 3); otherwise the
    /// alignment becomes Overlap and the value and flip are stored (the
    /// setter writes them unconditionally — no state check at this
    /// layer). The fraction is **not** range-checked here: out of range fails
    /// at compute (CORNER_OVERLAP_OUT_OF_RANGE, §10.4 step 2).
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
    /// 3) when the kind is not TwoBend (the Undefined kind fails the
    /// same way — the raw check is `kind != 1`). The override retrieval's
    /// internal failure ("InternalValidationError : twoBendCornerOverride_",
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
    /// 3) when the kind is not ThreeBend. The retrieval's internal
    /// failure ("InternalValidationError : threeBendCornerOverride_", code 2)
    /// is unrepresentable.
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

/// Maps the rule's placement enum onto the internal numbering (§3). `No` is read back
/// for the shapes that carry no placement; it maps to the record default
/// (Intersection), which only the Square shape reads.
const fn rule_placement_to_internal(placement: TwoBendReliefPlacements) -> i32 {
    match placement {
        TwoBendReliefPlacements::No | TwoBendReliefPlacements::Intersection => {
            TWO_BEND_PLACEMENT_INTERSECTION
        }
        TwoBendReliefPlacements::Tangent => TWO_BEND_PLACEMENT_TANGENT,
        TwoBendReliefPlacements::Vertex => TWO_BEND_PLACEMENT_VERTEX,
    }
}

/// A value in its unit context, NaN when it does not evaluate — the §10.4 checks then
/// report it with the value's own identifier (a non-finite value fails every floor and
/// range).
fn evaluated(value: &ValueInput, units: &str) -> f64 {
    value::evaluate(value, units).unwrap_or(f64::NAN)
}

/// Builds the [`CornerData`] record of an input against `rule` (§10.1, §10.4): the
/// alignment, the evaluated overlap (Overlap alignment), the gap (the rule's gap when
/// the input gap is null — the rule-default flag is set and the record carries the
/// resolved value), `isExtendAligned`, the bend transition, the closure kind, and the
/// relief values — an active override's shape, placement and evaluated size/radius,
/// otherwise the rule's (the shape-default flags stay set).
fn build_record(
    input: &CornerClosureFeatureInput,
    rule: &SheetMetalRule,
) -> Result<CornerData, SheetMetalError> {
    let mut data = CornerData::new();
    data.dominant_edge = input.dominant_edge;
    data.submissive_edge = input.submissive_edge;
    data.alignment = input.alignment;
    data.is_overlap_flipped = input.is_overlap_flipped;
    if input.alignment == CornerClosureAlignmentTypes::Overlap
        && let Some(overlap) = &input.overlap
    {
        data.overlap = evaluated(overlap, value::UNITLESS);
    }
    match &input.gap {
        None => {
            data.miter_gap_default = true;
            data.miter_gap = Some(rule.gap().value()?);
        }
        Some(gap) => {
            data.miter_gap_default = false;
            data.miter_gap = Some(evaluated(gap, value::LENGTH));
        }
    }
    data.is_extend_aligned = input.is_width_extent_aligned;
    data.bend_transition = input.bend_transition;
    data.closure_type = input.closure_type;
    // The two-bend relief: an active override copies its shape, placement and (Round
    // and Square) its size and clears the shape-default flag; a Round/Square override
    // without a size fails the record build (code 3). Otherwise the rule's values.
    if data.closure_type == CornerClosureTypes::TwoBend && input.two_bend_override.is_overridden() {
        data.two_bend_shape = input.two_bend_override.shape();
        data.two_bend_placement = placement_to_internal(input.two_bend_override.placement());
        let size = input
            .two_bend_override
            .size_value()
            .or_else(|| input.two_bend_override.size());
        if matches!(
            data.two_bend_shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        ) {
            let size = size.ok_or(SheetMetalError::BadApi(TWO_BEND_SIZE_REQUIRED_MSG))?;
            data.two_bend_size = evaluated(&size, value::LENGTH);
        }
        data.is_two_bend_shape_default = false;
    } else {
        data.two_bend_shape = rule.two_bend_relief_shape();
        data.two_bend_size = rule.two_bend_relief_size().value()?;
        data.two_bend_placement = rule_placement_to_internal(rule.two_bend_relief_placement());
    }
    // The three-bend relief: the same way (shape and radius; no placement), with the
    // RoundWithRadius-without-radius failure.
    if data.closure_type == CornerClosureTypes::ThreeBend
        && input.three_bend_override.is_overridden()
    {
        data.three_bend_shape = input.three_bend_override.shape();
        let radius = input
            .three_bend_override
            .radius_value()
            .or_else(|| input.three_bend_override.radius());
        if data.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius {
            let radius = radius.ok_or(SheetMetalError::BadApi(THREE_BEND_RADIUS_REQUIRED_MSG))?;
            data.three_bend_radius = evaluated(&radius, value::LENGTH);
        }
        data.is_three_bend_shape_default = false;
    } else {
        data.three_bend_shape = rule.three_bend_relief_shape();
        data.three_bend_radius = rule.three_bend_relief_radius().value()?;
    }
    Ok(data)
}

/// The one record every handle of a created corner closure shares.
#[derive(Debug)]
struct CornerRecord {
    id: CornerClosureId,
    name: String,
    timeline: TimelineObject,
    input: CornerClosureFeatureInput,
    data: CornerData,
    history_based: bool,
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
    fn compute(&self, bodies: &mut BodySet) -> Result<(), SheetMetalError> {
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
        let data = build_record(&input, &rule)?;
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
/// `overlap` are ModelParameter getters and `overlap` is null unless the
/// alignment is Overlap. The setters edit an existing feature: they need the timeline
/// marker immediately before the feature ([`CornerClosureFeature::timeline_object`] →
/// `roll_to(true)`, otherwise "The feature cannot be edited", code 3), then apply the
/// change to a candidate copy of the feature's input, rebuild the [`CornerData`] record
/// and run the §10.4 validation; only a passing candidate is written, so a failed edit
/// changes nothing. The feature carries its own input (the retrieval's internal
/// failure, "InternalValidationError : input", code 2, is unrepresentable here).
///
/// Changing an edge reworks the closure kind from the edge geometry (U-71,
/// the corner classification maps the two/three-bend results to
/// the kinds and 0 otherwise; a kind mismatch with the stored record raises
/// CORNER_KIND_CHANGED before the write, and a 0 result writes Undefined
/// and raises CORNER_KIND_UNRESOLVED). The edge setters rework the kind the same
/// way the input's setters do.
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
        let rule = effective_rule(self.shared.borrow().active_rule.rule());
        let data = build_record(&candidate, &rule)?;
        data.validate()?;
        let mut record = self.record.borrow_mut();
        record.input = candidate;
        record.data = data;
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

    /// The validated [`CornerData`] record the feature computes from.
    #[must_use]
    pub fn data(&self) -> CornerData {
        self.record.borrow().data.clone()
    }

    /// The history-based gate state (a modeling hook: it gates the override getters,
    /// §10.3).
    #[must_use]
    pub fn is_history_based(&self) -> bool {
        self.record.borrow().history_based
    }

    /// Sets the history-based gate state (modeling hook for the §10.3 gate
    /// order).
    pub fn set_history_based(&self, history_based: bool) {
        self.record.borrow_mut().history_based = history_based;
    }

    /// The dominant edge (§10.3).
    #[must_use]
    pub fn dominant_edge(&self) -> Option<EdgeRef> {
        self.input().dominant_edge()
    }

    /// `dominantEdge(value)` (§10.3): set — "Update Corner Closure dominant
    /// edge"; the edit pattern with the input setter's checks.
    ///
    /// # Errors
    /// The roll-back gate, the null-edge literal or a failing §10.4 check (code 3).
    pub fn set_dominant_edge(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| self.edit(|input| input.set_dominant_edge(edge)))
    }

    /// The submissive edge (§10.3).
    #[must_use]
    pub fn submissive_edge(&self) -> Option<EdgeRef> {
        self.input().submissive_edge()
    }

    /// `submissiveEdge(value)` (§10.3): set — "Update Corner Closure submissive
    /// edge".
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

    /// `setToSymmetricGapAlignmentType()` (§10.3): the gate order —
    /// the support gate (`FEATURE_NOT_SUPPORTED_MSG`, code 3, always passes here),
    /// the roll-back gate, the input retrieval (unrepresentable), the input setter call
    /// (whose false return (internal validation, code 2) is unreachable — the input
    /// setter always succeeds), then the re-execution (the §10.4 validation).
    ///
    /// # Errors
    /// The roll-back gate or a failing §10.4 check (code 3).
    pub fn set_to_symmetric_gap_alignment_type(&self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|input| {
                let applied = input.set_to_symmetric_gap_alignment_type();
                applied
                    .then_some(true)
                    .ok_or(SheetMetalError::InternalValidation(
                        "input->setToSymmetricGapAlignmentType_raw()",
                    ))
            })
        })
    }

    /// `overlap` (§10.3): get — a ModelParameter getter; **null unless the
    /// alignment is Overlap**.
    #[must_use]
    pub fn overlap(&self) -> Option<ValueInput> {
        let input = self.input();
        if input.alignment_type() != CornerClosureAlignmentTypes::Overlap {
            return None;
        }
        input.overlap().cloned()
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.3): the
    /// gate order — the support gate, the roll-back gate, then the null-overlap check
    /// (`INVALID_OVERLAP_ARG_MSG`, code 3), then the input retrieval
    /// (unrepresentable), the input setter call (whose false return
    /// (internal validation, code 2) is
    /// unreachable), then the re-execution (the §10.4 validation).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for the roll-back gate, a null `overlap` or a
    /// failing §10.4 check (code 3).
    pub fn set_to_overlap_alignment_type(
        &self,
        overlap: Option<ValueInput>,
        is_flipped: bool,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|input| {
                let applied = input.set_to_overlap_alignment_type(overlap, is_flipped)?;
                applied
                    .then_some(true)
                    .ok_or(SheetMetalError::InternalValidation(
                        "input->setToOverlapAlignmentType_raw(overlap, isFlipped)",
                    ))
            })
        })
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

    /// The gap (§10.3): a ModelParameter getter.
    #[must_use]
    pub fn gap(&self) -> Option<ValueInput> {
        self.input().gap().cloned()
    }

    /// `gap(value)` (§10.3): set — the edit pattern with the input setter's checks.
    ///
    /// # Errors
    /// The roll-back gate, the null-gap literal or a failing §10.4 check (code 3).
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

    /// Sets the rule the record build uses (the component's active rule); `None`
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
    /// The execute path runs first the refusals (null edges —
    /// unreachable here, the factory required them; the direct-modeling
    /// environment and the Overlap capability check — entitlement checks that
    /// are out of scope, this model always accepts Overlap), then builds the
    /// [`CornerData`] record from the input against the rule (the evaluated values and
    /// the rule defaults, see `build_record`), then [`CornerData::validate`] (§10.4)
    /// and the compute step, which works the corner kind out again and fails when it
    /// differs from the input's or forms no corner. The created feature keeps feature-side
    /// overrides (`isTemporary` false, §1.6) and goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing §10.4 check's
    /// identifier, or with "The two-bend corner override shape requires a size
    /// value" / `THREE_BEND_RADIUS_REQUIRED_MSG`
    /// (code 3) for an active override whose shape needs a value the override
    /// does not carry.
    pub fn add(
        &mut self,
        input: CornerClosureFeatureInput,
    ) -> Result<CornerClosureFeature, SheetMetalError> {
        api(|| {
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            let data = build_record(&input, &rule)?;
            data.validate()?;
            let mut input = input;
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
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            drop(shared);
            Ok(CornerClosureFeature {
                record,
                shared: Rc::clone(&self.shared),
            })
        })
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§10.1 factory literals, §10.2 defaults and
// setters, §10.3 gate orders, §10.4 validation order)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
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

    /// The side of the x = 0 flange at the far corner.
    fn left_flange_side() -> EdgeRef {
        design_edge([-0.25, 6.0, -0.25], [-0.25, 6.0, -1.75])
    }

    /// An input on the two-bend corner the far flange and the x = 0 flange make at (0, 6).
    fn two_bend_input() -> CornerClosureFeatureInput {
        let input = design_features()
            .create_corner_closure_feature_input(
                Some(design_edge([0.0, 6.25, -1.75], [0.0, 6.25, -0.25])),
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
    fn factory_null_literals() {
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
        // Both null: the dominant literal surfaces first.
        let err = features
            .create_corner_closure_feature_input(None, None)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_DOMINANT_EDGE_ARG_MSG);
    }

    #[test]
    fn defaults_match_the_spec() {
        // §10.1/§10.2 API input defaults (U-39 resolved).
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
    fn input_setter_literals() {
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
        // §10.2: the input-layer setters write the alignment slot and
        // return true without a state check (§10.3 expectation: UNCERTAIN
        // SM-38).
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
        // §10.3: the feature switchers run the support gate (always passes),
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
        assert_eq!(feature.overlap(), Some(real(0.5)));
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
        // The Undefined kind fails the same way (the raw check is kind != 1).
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
    fn data_defaults_and_record_copies() {
        // §10.4 record defaults (not the API input defaults).
        let data = CornerData::new();
        assert_eq!(data.alignment(), CornerClosureAlignmentTypes::SymmetricGap);
        assert_eq!(data.overlap(), 1.0);
        assert!(!data.is_overlap_flipped());
        assert_eq!(data.miter_gap(), None);
        assert!(!data.is_miter_gap_default());
        assert_eq!(data.bend_transition(), BendTransitionTypes::Smooth);
        assert!(!data.is_extend_aligned());
        assert_eq!(data.closure_type(), CornerClosureTypes::Undefined);
        assert_eq!(data.two_bend_shape(), TwoBendReliefShapes::Round);
        assert_eq!(data.two_bend_size(), 1.0);
        assert_eq!(data.two_bend_placement(), TWO_BEND_PLACEMENT_INTERSECTION);
        assert!(data.is_two_bend_shape_default());
        assert_eq!(
            data.three_bend_shape(),
            ThreeBendReliefShapes::NoReplacement
        );
        assert_eq!(data.three_bend_radius(), 1.0);
        // The add copies: the active two-bend override clears the shape-default
        // flag and stores the placement in the internal numbering.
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
        let mut features = design_features();
        let feature = features.add(input).unwrap();
        // The feature carries its input; the record state is observable through
        // a re-validation of the same state.
        let mut data = CornerData::new();
        data.dominant_edge = Some(crate::testing::loose_edge(1));
        data.submissive_edge = Some(crate::testing::loose_edge(2));
        data.closure_type = CornerClosureTypes::TwoBend;
        data.two_bend_shape = TwoBendReliefShapes::Round;
        data.two_bend_size = 0.5;
        data.two_bend_placement = TWO_BEND_PLACEMENT_VERTEX;
        data.is_two_bend_shape_default = false;
        assert!(data.validate().is_ok());
        assert_eq!(feature.closure_type(), CornerClosureTypes::TwoBend);
    }

    #[test]
    fn placement_mapping() {
        // §3: the override enum and the internal numbering differ.
        assert_eq!(
            placement_to_internal(TwoBendCornerOverridePlacements::Tangent),
            1
        );
        assert_eq!(
            placement_to_internal(TwoBendCornerOverridePlacements::Intersection),
            0
        );
        assert_eq!(
            placement_to_internal(TwoBendCornerOverridePlacements::Vertex),
            2
        );
    }
    #[test]
    fn validation_collects_every_failure_in_order() {
        // §10.4: a bad gap and a bad relief placement both reach the status, in order;
        // the first is raised.
        let mut data = CornerData::new();
        data.dominant_edge = Some(crate::testing::loose_edge(1));
        data.submissive_edge = Some(crate::testing::loose_edge(2));
        data.miter_gap = Some(0.0);
        data.closure_type = CornerClosureTypes::TwoBend;
        data.two_bend_shape = TwoBendReliefShapes::Square;
        data.two_bend_size = 0.0;
        data.two_bend_placement = TWO_BEND_PLACEMENT_TANGENT;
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
        // Every check at once on an empty record of Undefined kind with a bad overlap.
        let mut data = CornerData::new();
        data.alignment = CornerClosureAlignmentTypes::Overlap;
        data.overlap = 2.0;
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
                    assert!((feature.data().miter_gap().unwrap() - 0.05).abs() < 1e-12);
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
        assert_eq!(feature.data().overlap(), 0.25);
    }

    #[test]
    fn rule_defaults_fill_the_record() {
        // A null gap carries the rule's gap; without an override the relief values are
        // the rule's.
        let rule = SheetMetalRule::fail_safe();
        let mut features = design_features();
        let feature = features.add(two_bend_input()).unwrap();
        let data = feature.data();
        assert!(data.is_miter_gap_default());
        assert_eq!(data.miter_gap(), Some(rule.gap().value().unwrap()));
        assert_eq!(data.two_bend_shape(), rule.two_bend_relief_shape());
        assert_eq!(
            data.two_bend_size(),
            rule.two_bend_relief_size().value().unwrap()
        );
        assert!(data.is_two_bend_shape_default());
        let feature = features.add(three_bend_input()).unwrap();
        assert_eq!(
            feature.data().three_bend_shape(),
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
        assert_eq!(features.item(0).unwrap().gap(), Some(real(0.1)));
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
        assert_eq!(override_.size(), Some(real(0.5)));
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
            step.compute(&mut BodySet::default()),
            Err(SheetMetalError::ComputeAll(vec![
                failure::CORNER_GAP_TOO_SMALL,
                failure::CORNER_NOT_ANALYSED,
                failure::CORNER_SQUARE_RELIEF_TANGENT,
            ]))
        );
    }
}
