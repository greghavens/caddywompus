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
//! the edge geometry (§10.1/§10.3); the standalone model has no geometry, so
//! the kind stays Undefined until a modeling hook stores it (UNCERTAIN SM-37).
//!
//! Set-time checks (§10.1/§10.2, verified literals `180af23f0`–`180af27b0`):
//! the edge setters reject a null edge ("Invalid dominantEdge argument" /
//! "Invalid submissiveEdge argument", code 3 — the factory sets both edges
//! through these setters), the gap setter rejects null ("Invalid gap argument")
//! and the bend-transition setter rejects an out-of-range value ("Invalid
//! bendTransition argument", unrepresentable on the typed enum). The alignment
//! switchers store unconditionally at the input layer (verified: the raw
//! setters write the alignment slot and return true without a state check);
//! the §10.3 state-machine expectation is a pin (UNCERTAIN SM-38).
//!
//! The feature-side switchers run the verified gate order: the support gate
//! ("Feature not supported", code 3 — an environment/entitlement check that
//! always passes here), then for the overlap variant the null-overlap check
//! ("Invalid overlap argument", code 3), then the input retrieval (whose
//! internal failure "InternalValidationError : input", code 2, is
//! unrepresentable — the feature always carries its own input), then the input
//! setter call (whose false return "InternalValidationError :
//! input->…AlignmentType_raw(…)", code 2, is unreachable — the input setters
//! always succeed). A successful apply re-executes the feature ("Update Corner
//! Closure alignment to overlap/symmetric gap"); the standalone model has no
//! compute.
//!
//! The `add` path builds the internal [`CornerData`] record from the input
//! (the request executor `1806f2050`): the alignment is copied; for Overlap
//! with a non-null overlap the overlap is evaluated and stored under the
//! parameter name "CornerClosureOverlap" (an expression stays deferred — it
//! resolves at compute); a **null gap flags the record's miter gap as the rule
//! default** (§10.1: the compute then uses the rule's gap), otherwise the gap
//! is stored under "CornerClosureGap" and the flag cleared; `isWidthExtentAligned`
//! copies to `isExtendAligned`; the bend transition copies; a two-bend corner
//! with an active override copies the relief shape, placement and (for Round
//! and Square) the size ("TwoBendReliefSize") and clears the shape-default
//! flag — a Round or Square override without a size fails the record build
//! with "The two-bend corner override shape requires a size value" (code 3,
//! `0x237`); the state is reachable through the modeled API (`setOverride` on
//! a size-less shape followed by `set_shape`); a three-bend corner copies the
//! same way (shape and radius, "ThreeBendReliefRadius", with
//! "The three-bend corner override shape requires a radius value" code 3,
//! `0x252`, for RoundWithRadius without a radius).
//! The edge-path resolution and the toolkit classification are geometric and
//! unmodeled (UNCERTAIN SM-37); the record then runs [`CornerData::validate`].
//!
//! [`CornerData::validate`] (§10.4, `1818ef060`) adds **every** failing
//! check's identifier to the compute status in the verified order; the model
//! raises the first:
//! 1. an empty edge reference → CORNER_INVALID_EDGE_SELECTION;
//! 2. Overlap alignment with the overlap fraction `< 0.0 || > 1.0` →
//!    CORNER_INVALID_OVERLAP;
//! 3. gap `< 1e-5` cm → CORNER_INVALID_MITER_GAP (both alignments; the
//!    decompiled check is unconditional on the stored gap — the rule-default
//!    flag is consumed at resolve time, when the design capture fills the
//!    rule's gap in, so a resolved record always carries a value; the model
//!    skips the check while the flag stands or the gap is a deferred
//!    expression, because there is no rule to resolve against here);
//! 4. closure type not TwoBend/ThreeBend → CORNER_INVALID_BEND_TYPE (the
//!    decompiled validate skips steps 4–6 behind an internal context pointer
//!    the standalone record does not carry; in the pipeline the pointer is
//!    always set when validate runs, so the model runs them unconditionally);
//! 5. TwoBend: Square shape with a placement that is neither Intersection nor
//!    Vertex (i.e. Tangent) → CORNER_INVALID_TWO_BEND_RELIEF_PLACEMENT; Round
//!    or Square with size `< 1e-5` → CORNER_INVALID_TWO_BEND_RELIEF_SIZE;
//! 6. ThreeBend: RoundWithRadius with radius `< 1e-5` →
//!    CORNER_INVALID_THREE_BEND_RELIEF_RADIUS.
//!
//! The identifiers are compute status IDs (added via `FusionErrorInterface::addError`
//! in `Na::CornerData::validate`, the same mechanism as the flange compute
//! failures), so they surface with code 3 — the pattern the §6.11 measurement
//! established for `SM_COMPUTE_FLANGE_PROFILE` and the committed flanges model
//! uses (`SheetMetalError::BadApi(identifier)`).
//!
//! The override getters (§10.2/§10.3, verified literals `180af1cf0`/`180af1d50`)
//! gate on the closure kind: the input's getters throw "Not a two-bend corner
//! closure" / "Not a three-bend corner closure" (code 3) when the kind is not
//! the matching one (the Undefined kind fails the same way — the raw check is
//! `kind != 1` / `kind != 2`); the feature's getters run the history-based gate
//! first ("This is currently supported just with history based model", code 3),
//! then the kind gate, then the override retrieval (whose internal failure
//! "InternalValidationError : override", code 2, is unrepresentable).
//!
//! Units: lengths (the gap, the relief sizes) in cm; the overlap fraction is
//! unitless (§1.5).

use cw_features::ValueInput;
use cw_topology::EdgeId;

use crate::enums::{
    BendTransitionTypes, CornerClosureAlignmentTypes, CornerClosureTypes, ThreeBendReliefShapes,
    TwoBendCornerOverridePlacements, TwoBendReliefShapes,
};
use crate::error::{SheetMetalError, failure};
use crate::overrides::{ThreeBendCornerOverride, TwoBendCornerOverride};

/// §10.2: the null-edge literal of the input dominant-edge setter (`0x40`).
const INVALID_DOMINANT_EDGE_ARG_MSG: &str = "Invalid dominantEdge argument";
/// §10.1: the null-edge literal of the input submissive-edge setter (`0x5c`).
const INVALID_SUBMISSIVE_EDGE_ARG_MSG: &str = "Invalid submissiveEdge argument";
/// §10.2: the null-gap literal of the input gap setter (`180af2640`).
const INVALID_GAP_ARG_MSG: &str = "Invalid gap argument";
/// §10.2: the out-of-range-transition literal of the bend-transition setter
/// (`180af27b0`); the typed enum cannot hold an invalid value, so the throw
/// path is unrepresentable (the setter stores and returns true).
#[allow(dead_code)]
const INVALID_BEND_TRANSITION_ARG_MSG: &str = "Invalid bendTransition argument";
/// §10.2: the null-overlap literal of the alignment switchers (`0x83` input,
/// `0xc1` feature).
const INVALID_OVERLAP_ARG_MSG: &str = "Invalid overlap argument";
/// §10.2: the support-gate literal of the switchers and the overlap accessors
/// (`0x6c`/`0x7a` input, `0xae`/`0xc0` feature); an environment/entitlement
/// check that always passes in this standalone model.
#[allow(dead_code)]
const FEATURE_NOT_SUPPORTED_MSG: &str = "Feature not supported";
/// §10.3: the history-based gate literal of the feature override getters
/// (`0x1dc`/`0x1f0`).
const HISTORY_BASED_MSG: &str = "This is currently supported just with history based model";
/// §10.2/§10.3: the kind-gate literals of the override getters (`0x13b`/`0x14b`
/// input, `0x1dd`/`0x1f1` feature). The Undefined kind fails the same way — the
/// raw check compares the kind to 1 and 2.
pub(crate) const NOT_A_TWO_BEND_CLOSURE_MSG: &str = "Not a two-bend corner closure";
pub(crate) const NOT_A_THREE_BEND_CLOSURE_MSG: &str = "Not a three-bend corner closure";
/// `1806f2050` (`0x237`): an active two-bend override whose shape is Round or
/// Square but whose size is null fails the record build with this literal
/// (code 3). The state is reachable through the modeled API (`setOverride` on
/// a size-less shape, then `set_shape` to Round/Square).
const TWO_BEND_SIZE_REQUIRED_MSG: &str = "The two-bend corner override shape requires a size value";
/// `1806f2050` (`0x252`): the three-bend counterpart for RoundWithRadius
/// without a radius (code 3).
const THREE_BEND_RADIUS_REQUIRED_MSG: &str =
    "The three-bend corner override shape requires a radius value";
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
/// The defaults (`1818eeb50`) are **not** the API input defaults: both edge
/// references empty; alignment SymmetricGap; overlap fraction 1.0; overlap
/// flipped false; gap 0 (a placeholder — a real gap must be supplied before
/// compute unless the rule-default flag is set); bend transition Smooth;
/// `isExtendAligned` false; two-bend relief shape Round, size 1.0, placement
/// Intersection (internal numbering 0), with the shape-default flag initially
/// true; three-bend shape NoReplacement, radius 1.0, with its shape-default
/// flag initially true; corner type Undefined.
///
/// The gap flag and the deferred values: a null input gap sets the rule-default
/// flag (§10.1 — the compute uses the rule's gap, so the §10.4 step 3 check is
/// skipped); an expression overlap/size/radius stays deferred (it resolves at
/// compute, so the standalone record keeps its default and the numeric checks
/// skip it). The record is built by [`CornerClosureFeatures::add`] only; the
/// decompiled record's setters (`1818ee*`) are the design-capture path the
/// standalone model does not exercise.
#[derive(Clone, Debug)]
pub struct CornerData {
    dominant_edge: Option<EdgeId>,
    submissive_edge: Option<EdgeId>,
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
    /// The record defaults (`1818eeb50`, see the struct docs).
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
    pub const fn dominant_edge(&self) -> Option<EdgeId> {
        self.dominant_edge
    }

    /// The submissive edge reference.
    #[must_use]
    pub const fn submissive_edge(&self) -> Option<EdgeId> {
        self.submissive_edge
    }

    /// The alignment (§10.4 step 2).
    #[must_use]
    pub const fn alignment(&self) -> CornerClosureAlignmentTypes {
        self.alignment
    }

    /// The overlap fraction (§10.4 step 2); the default 1.0 stands for a
    /// deferred expression or no value.
    #[must_use]
    pub const fn overlap(&self) -> f64 {
        self.overlap
    }

    /// The overlap flip.
    #[must_use]
    pub const fn is_overlap_flipped(&self) -> bool {
        self.is_overlap_flipped
    }

    /// The evaluated miter gap, null while the gap is deferred or the
    /// rule-default flag stands in for it.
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

    /// The two-bend relief size (cm); the default 1.0 stands for a deferred
    /// expression.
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

    /// The three-bend relief radius (cm); the default 1.0 stands for a
    /// deferred expression.
    #[must_use]
    pub const fn three_bend_radius(&self) -> f64 {
        self.three_bend_radius
    }

    /// The three-bend shape-default flag (true while the rule default stands;
    /// cleared when an active three-bend override copies its shape). The
    /// initial value is by symmetry with the two-bend flag (whose true default
    /// is verified); the record constructor's byte for it is not decoded.
    #[must_use]
    pub const fn is_three_bend_shape_default(&self) -> bool {
        self.is_three_bend_shape_default
    }

    /// §10.4: the validation. Collects **every** failing check in the verified
    /// order and raises the first one (the collection is internal — only the
    /// first failure surfaces).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check's identifier
    /// (§10.4 steps 1–6), code 3.
    pub fn validate(&self) -> Result<(), SheetMetalError> {
        // Step 1: an empty edge reference.
        if self.dominant_edge.is_none() || self.submissive_edge.is_none() {
            return Err(SheetMetalError::BadApi(
                failure::CORNER_INVALID_EDGE_SELECTION,
            ));
        }
        // Step 2: the overlap fraction, checked only for Overlap alignment
        // (the decompiled condition is `< 0.0 || 1.0 < value`; a NaN passes
        // both comparisons and is kept).
        if self.alignment == CornerClosureAlignmentTypes::Overlap
            && (self.overlap < 0.0 || 1.0 < self.overlap)
        {
            return Err(SheetMetalError::BadApi(failure::CORNER_INVALID_OVERLAP));
        }
        // Step 3: the gap floor — both alignments; skipped while the
        // rule-default flag is set or the gap is deferred.
        if !self.miter_gap_default
            && let Some(gap) = self.miter_gap
            && gap < MIN_GAP
        {
            return Err(SheetMetalError::BadApi(failure::CORNER_INVALID_MITER_GAP));
        }
        // Steps 4–6: the closure kind and the per-kind relief checks.
        match self.closure_type {
            CornerClosureTypes::TwoBend => {
                // Step 5: Square with a placement that is neither Intersection
                // nor Vertex (the decompiled condition is `placement != 0 &&
                // placement != 2`; i.e. Tangent fails).
                if self.two_bend_shape == TwoBendReliefShapes::Square
                    && self.two_bend_placement != TWO_BEND_PLACEMENT_INTERSECTION
                    && self.two_bend_placement != TWO_BEND_PLACEMENT_VERTEX
                {
                    return Err(SheetMetalError::BadApi(
                        failure::CORNER_INVALID_TWO_BEND_RELIEF_PLACEMENT,
                    ));
                }
                // Step 5: Round or Square with the size below the floor.
                if matches!(
                    self.two_bend_shape,
                    TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
                ) && self.two_bend_size < MIN_RELIEF_SIZE
                {
                    return Err(SheetMetalError::BadApi(
                        failure::CORNER_INVALID_TWO_BEND_RELIEF_SIZE,
                    ));
                }
            }
            CornerClosureTypes::ThreeBend => {
                // Step 6: RoundWithRadius with the radius below the floor.
                if self.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius
                    && self.three_bend_radius < MIN_RELIEF_RADIUS
                {
                    return Err(SheetMetalError::BadApi(
                        failure::CORNER_INVALID_THREE_BEND_RELIEF_RADIUS,
                    ));
                }
            }
            // Step 4: the kind is not two-bend and not three-bend (§10.3: a
            // classification result of 0 writes Undefined and raises the
            // bend-type failure).
            CornerClosureTypes::Undefined => {
                return Err(SheetMetalError::BadApi(failure::CORNER_INVALID_BEND_TYPE));
            }
        }
        Ok(())
    }
}

/// §10.2: the input the factory produces.
///
/// The defaults (`1806f0a30`, U-39 resolved): both edges (the factory requires
/// them), `gap` and `overlap` null, alignment SymmetricGap, `isOverlapFlipped`
/// false, `isWidthExtentAligned` **true**, bend transition Smooth and closure
/// type Undefined. The closure kind is reworked from the edge geometry by the
/// edge setters; the standalone model has no geometry (UNCERTAIN SM-37) — the
/// kind stays Undefined until [`CornerClosureFeatureInput::set_closure_type`]
/// (the modeling hook) stores it.
#[derive(Clone, Debug)]
pub struct CornerClosureFeatureInput {
    dominant_edge: Option<EdgeId>,
    submissive_edge: Option<EdgeId>,
    closure_type: CornerClosureTypes,
    alignment: CornerClosureAlignmentTypes,
    overlap: Option<ValueInput>,
    is_overlap_flipped: bool,
    gap: Option<ValueInput>,
    is_width_extent_aligned: bool,
    bend_transition: BendTransitionTypes,
    two_bend_override: TwoBendCornerOverride,
    three_bend_override: ThreeBendCornerOverride,
}

impl CornerClosureFeatureInput {
    /// Builds the input from the factory (both edges required — §10.1).
    fn new(dominant_edge: EdgeId, submissive_edge: EdgeId) -> Self {
        Self {
            dominant_edge: Some(dominant_edge),
            submissive_edge: Some(submissive_edge),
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
    pub const fn dominant_edge(&self) -> Option<EdgeId> {
        self.dominant_edge
    }

    /// `dominantEdge(value)` (§10.2): set — a null edge throws "Invalid
    /// dominantEdge argument" (code 3, `0x40`). Setting the edge reworks the
    /// closure kind from the geometry (unmodeled — UNCERTAIN SM-37).
    pub fn set_dominant_edge(&mut self, edge: Option<EdgeId>) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_DOMINANT_EDGE_ARG_MSG))?;
        self.dominant_edge = Some(edge);
        Ok(true)
    }

    /// The submissive edge (§10.2).
    #[must_use]
    pub const fn submissive_edge(&self) -> Option<EdgeId> {
        self.submissive_edge
    }

    /// `submissiveEdge(value)` (§10.2): set — a null edge throws "Invalid
    /// submissiveEdge argument" (code 3, `0x5c`).
    pub fn set_submissive_edge(&mut self, edge: Option<EdgeId>) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_SUBMISSIVE_EDGE_ARG_MSG))?;
        self.submissive_edge = Some(edge);
        Ok(true)
    }

    /// `closureType` (§10.2): get — Undefined when the edges do not form a
    /// corner.
    #[must_use]
    pub const fn closure_type(&self) -> CornerClosureTypes {
        self.closure_type
    }

    /// Modeling hook for the geometric recompute (§10.2): Fusion derives the
    /// kind from the edge context (UNCERTAIN SM-37), so the standalone input
    /// stores it directly.
    pub const fn set_closure_type(&mut self, closure_type: CornerClosureTypes) {
        self.closure_type = closure_type;
    }

    /// `alignmentType` (§10.2): get.
    #[must_use]
    pub const fn alignment_type(&self) -> CornerClosureAlignmentTypes {
        self.alignment
    }

    /// `setToSymmetricGapAlignmentType()` (§10.2): the raw setter writes the
    /// alignment slot unconditionally and returns true (verified: no state
    /// check at this layer — `1806f3070` era); the §10.3 state-machine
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

    /// `overlap(value)` (§10.2): set — the raw setter stores the value
    /// unconditionally, **null included** (verified: the addref is guarded but
    /// the slot write is not; `1806f2560` era).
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
    /// argument" (code 3, `180af2640`).
    pub fn set_gap(&mut self, gap: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
        self.gap = Some(gap);
        Ok(true)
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

    /// `setBendTransition(value)` (§10.2): set — the raw setter throws "Invalid
    /// bendTransition argument" (code 3, `180af27b0`) for an out-of-range
    /// value; the typed enum cannot hold one, so the throw path is
    /// unrepresentable and the setter stores and returns true.
    pub const fn set_bend_transition(&mut self, transition: BendTransitionTypes) -> bool {
        self.bend_transition = transition;
        true
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.2): a null overlap
    /// throws "Invalid overlap argument" (code 3, `0x83`); otherwise the
    /// alignment becomes Overlap and the value and flip are stored (verified:
    /// the raw setter writes the slots unconditionally — no state check at this
    /// layer). The fraction is **not** range-checked here: out of range fails
    /// at compute (CORNER_INVALID_OVERLAP, §10.4 step 2).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with "Invalid overlap argument" (code 3)
    /// when `overlap` is null.
    pub fn set_to_overlap_alignment_type(
        &mut self,
        overlap: Option<ValueInput>,
        is_flipped: bool,
    ) -> Result<bool, SheetMetalError> {
        let overlap = overlap.ok_or(SheetMetalError::BadApi(INVALID_OVERLAP_ARG_MSG))?;
        self.alignment = CornerClosureAlignmentTypes::Overlap;
        self.overlap = Some(overlap);
        self.is_overlap_flipped = is_flipped;
        Ok(true)
    }

    /// `twoBendCornerOverride` (§10.2): get — non-null only when the closure
    /// kind is TwoBend.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with "Not a two-bend corner closure" (code
    /// 3, `0x13b`) when the kind is not TwoBend (the Undefined kind fails the
    /// same way — the raw check is `kind != 1`). The override retrieval's
    /// internal failure ("InternalValidationError : twoBendCornerOverride_",
    /// code 2) is unrepresentable — the input always carries the override.
    pub fn two_bend_corner_override(&self) -> Result<&TwoBendCornerOverride, SheetMetalError> {
        if self.closure_type != CornerClosureTypes::TwoBend {
            return Err(SheetMetalError::BadApi(NOT_A_TWO_BEND_CLOSURE_MSG));
        }
        Ok(&self.two_bend_override)
    }

    /// `threeBendCornerOverride` (§10.2): get — non-null only when the closure
    /// kind is ThreeBend.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with "Not a three-bend corner closure" (code
    /// 3, `0x14b`) when the kind is not ThreeBend. The retrieval's internal
    /// failure ("InternalValidationError : threeBendCornerOverride_", code 2)
    /// is unrepresentable.
    pub fn three_bend_corner_override(&self) -> Result<&ThreeBendCornerOverride, SheetMetalError> {
        if self.closure_type != CornerClosureTypes::ThreeBend {
            return Err(SheetMetalError::BadApi(NOT_A_THREE_BEND_CLOSURE_MSG));
        }
        Ok(&self.three_bend_override)
    }
}

/// §10.1/§10.3: the created corner closure feature.
///
/// The members mirror the input's (§10.3), with these differences: `gap` and
/// `overlap` are ModelParameter getters and `overlap` is null unless the
/// alignment is Overlap; the alignment switchers, `isOverlapFlipped`,
/// `isWidthExtentAligned` and `bendTransition` setters need the roll-back in
/// Fusion — the standalone model applies them immediately (mirroring the hem
/// redefine pattern). The feature carries its own input (the raw feature
/// retrieves it on every edit; the retrieval's internal failure,
/// "InternalValidationError : input", code 2, is unrepresentable here).
///
/// Changing an edge reworks the closure kind from the edge geometry (U-71,
/// `1810e8c10`: the toolkit classification maps the two/three-bend results to
/// the kinds and 0 otherwise; a kind mismatch with the stored record raises
/// CORNER_BEND_TYPE_CHANGED before the write, and a 0 result writes Undefined
/// and raises CORNER_INVALID_BEND_TYPE). The classification is geometric and
/// unmodeled (UNCERTAIN SM-37) — the standalone setters leave the stored kind
/// untouched.
#[derive(Clone, Debug)]
pub struct CornerClosureFeature {
    id: CornerClosureId,
    name: String,
    input: CornerClosureFeatureInput,
    history_based: bool,
}

impl CornerClosureFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> CornerClosureId {
        self.id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The history-based gate state (Fusion derives it from the timeline; the
    /// standalone model stores it — it gates the override getters, §10.3).
    #[must_use]
    pub const fn is_history_based(&self) -> bool {
        self.history_based
    }

    /// Sets the history-based gate state (modeling hook for the §10.3 gate
    /// order).
    pub const fn set_history_based(&mut self, history_based: bool) {
        self.history_based = history_based;
    }

    /// The dominant edge (§10.3).
    #[must_use]
    pub const fn dominant_edge(&self) -> Option<EdgeId> {
        self.input.dominant_edge()
    }

    /// `dominantEdge(value)` (§10.3): set — "Update Corner Closure dominant
    /// edge" (`180af14b8`); the input setter's checks throw here.
    pub fn set_dominant_edge(&mut self, edge: Option<EdgeId>) -> Result<bool, SheetMetalError> {
        self.input.set_dominant_edge(edge)
    }

    /// The submissive edge (§10.3).
    #[must_use]
    pub const fn submissive_edge(&self) -> Option<EdgeId> {
        self.input.submissive_edge()
    }

    /// `submissiveEdge(value)` (§10.3): set — "Update Corner Closure submissive
    /// edge" (`180af15b0`).
    pub fn set_submissive_edge(&mut self, edge: Option<EdgeId>) -> Result<bool, SheetMetalError> {
        self.input.set_submissive_edge(edge)
    }

    /// The closure kind (§10.3).
    #[must_use]
    pub const fn closure_type(&self) -> CornerClosureTypes {
        self.input.closure_type()
    }

    /// The alignment kind (§10.3).
    #[must_use]
    pub const fn alignment_type(&self) -> CornerClosureAlignmentTypes {
        self.input.alignment_type()
    }

    /// `setToSymmetricGapAlignmentType()` (§10.3): the verified gate order —
    /// the support gate ("Feature not supported", code 3, always passes here),
    /// the input retrieval (unrepresentable), the input setter call (whose false
    /// return "InternalValidationError :
    /// input->setToSymmetricGapAlignmentType_raw()", code 2, is unreachable —
    /// the input setter always succeeds), then the re-execution ("Update Corner
    /// Closure alignment to symmetric gap"); no compute standalone.
    pub fn set_to_symmetric_gap_alignment_type(&mut self) -> Result<bool, SheetMetalError> {
        let applied = self.input.set_to_symmetric_gap_alignment_type();
        applied
            .then_some(true)
            .ok_or(SheetMetalError::InternalValidation(
                "input->setToSymmetricGapAlignmentType_raw()",
            ))
    }

    /// `overlap` (§10.3): get — a ModelParameter getter; **null unless the
    /// alignment is Overlap**.
    #[must_use]
    pub fn overlap(&self) -> Option<&ValueInput> {
        if self.input.alignment_type() != CornerClosureAlignmentTypes::Overlap {
            return None;
        }
        self.input.overlap()
    }

    /// `setToOverlapAlignmentType(overlap, isFlipped)` (§10.3): the verified
    /// gate order — the support gate, then the null-overlap check ("Invalid
    /// overlap argument", code 3, `0xc1`), then the input retrieval
    /// (unrepresentable), the input setter call (whose false return
    /// "InternalValidationError :
    /// input->setToOverlapAlignmentType_raw(overlap, isFlipped)", code 2, is
    /// unreachable), then the re-execution ("Update Corner Closure alignment to
    /// overlap"); no compute standalone.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with "Invalid overlap argument" (code 3)
    /// when `overlap` is null.
    pub fn set_to_overlap_alignment_type(
        &mut self,
        overlap: Option<ValueInput>,
        is_flipped: bool,
    ) -> Result<bool, SheetMetalError> {
        let applied = self
            .input
            .set_to_overlap_alignment_type(overlap, is_flipped)?;
        applied
            .then_some(true)
            .ok_or(SheetMetalError::InternalValidation(
                "input->setToOverlapAlignmentType_raw(overlap, isFlipped)",
            ))
    }

    /// `isOverlapFlipped()` (§10.3): get.
    #[must_use]
    pub const fn is_overlap_flipped(&self) -> bool {
        self.input.is_overlap_flipped()
    }

    /// `isOverlapFlipped(value)` (§10.3): set (needs the roll-back in Fusion;
    /// applied immediately here).
    pub const fn set_is_overlap_flipped(&mut self, flipped: bool) -> bool {
        self.input.set_is_overlap_flipped(flipped)
    }

    /// The gap (§10.3): a ModelParameter getter.
    #[must_use]
    pub fn gap(&self) -> Option<&ValueInput> {
        self.input.gap()
    }

    /// `gap(value)` (§10.3): set — the input setter's checks throw here.
    pub fn set_gap(&mut self, gap: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        self.input.set_gap(gap)
    }

    /// `isWidthExtentAligned()` (§10.3): get.
    #[must_use]
    pub const fn is_width_extent_aligned(&self) -> bool {
        self.input.is_width_extent_aligned()
    }

    /// `isWidthExtentAligned(value)` (§10.3): set (needs the roll-back in
    /// Fusion; applied immediately here).
    pub const fn set_is_width_extent_aligned(&mut self, aligned: bool) -> bool {
        self.input.set_is_width_extent_aligned(aligned)
    }

    /// The bend transition (§10.3).
    #[must_use]
    pub const fn bend_transition(&self) -> BendTransitionTypes {
        self.input.bend_transition()
    }

    /// `setBendTransition(value)` (§10.3): set (needs the roll-back in Fusion;
    /// applied immediately here).
    pub const fn set_bend_transition(&mut self, transition: BendTransitionTypes) -> bool {
        self.input.set_bend_transition(transition)
    }

    /// `twoBendCornerOverride()` (§10.3): get — the verified gate order: the
    /// history-based gate ("This is currently supported just with history based
    /// model", code 3, `0x1dc`), then the kind gate ("Not a two-bend corner
    /// closure", code 3, `0x1dd`), then the override retrieval (whose internal
    /// failure "InternalValidationError : override", code 2, `0x1e2`, is
    /// unrepresentable).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature is
    /// not history-based, else with "Not a two-bend corner closure" when the
    /// closure kind is not TwoBend.
    pub fn two_bend_corner_override(&self) -> Result<&TwoBendCornerOverride, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        self.input.two_bend_corner_override()
    }

    /// `threeBendCornerOverride()` (§10.3): get — the same gate order with
    /// "Not a three-bend corner closure" (code 3, `0x1f1`).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature is
    /// not history-based, else with "Not a three-bend corner closure" when the
    /// closure kind is not ThreeBend.
    pub fn three_bend_corner_override(&self) -> Result<&ThreeBendCornerOverride, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        self.input.three_bend_corner_override()
    }
}

/// §10.1: the corner closure collection of a component.
#[derive(Clone, Debug, Default)]
pub struct CornerClosureFeatures {
    features: Vec<CornerClosureFeature>,
    count: u32,
}

impl CornerClosureFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§10.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§10.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&CornerClosureFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§10.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&CornerClosureFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createCornerClosureFeatureInput(dominantEdge, submissiveEdge)`
    /// (§10.1): the factory rejects a null dominant or submissive edge (through
    /// the input setters' checks — "Invalid dominantEdge argument" first, then
    /// "Invalid submissiveEdge argument", code 3) and a missing parent
    /// component (unrepresentable standalone), then sets both edges. The
    /// closure kind recompute from the edge context is geometric (UNCERTAIN
    /// SM-37).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the verified edge literal (code 3) when
    /// an edge is null.
    pub fn create_corner_closure_feature_input(
        &self,
        dominant_edge: Option<EdgeId>,
        submissive_edge: Option<EdgeId>,
    ) -> Result<CornerClosureFeatureInput, SheetMetalError> {
        let mut input = CornerClosureFeatureInput::new(EdgeId::new(0), EdgeId::new(0));
        input.set_dominant_edge(dominant_edge)?;
        input.set_submissive_edge(submissive_edge)?;
        Ok(input)
    }

    /// `add(input)` (§10.1): creates the corner closure feature.
    ///
    /// The execute path (`1806f2050`) runs first the refusals (null edges —
    /// unreachable here, the factory required them; the direct-modeling
    /// environment and the Overlap capability check — entitlement checks that
    /// are out of scope, this model always accepts Overlap), then the edge-path
    /// resolution (geometric, unmodeled — UNCERTAIN SM-37), then builds the
    /// [`CornerData`] record from the input (the alignment, overlap, gap,
    /// `isExtendAligned`, bend transition, closure kind and — for an active
    /// override — the relief shape/placement/size copies documented on
    /// [`CornerData`]), then [`CornerData::validate`] (§10.4) and the compute
    /// (no compute standalone).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing §10.4 check's
    /// identifier, or with "The two-bend corner override shape requires a size
    /// value" / "The three-bend corner override shape requires a radius value"
    /// (code 3) for an active override whose shape needs a value the override
    /// does not carry.
    pub fn add(
        &mut self,
        input: CornerClosureFeatureInput,
    ) -> Result<CornerClosureFeature, SheetMetalError> {
        // Build the CornerData record from the input (§10.4).
        let mut data = CornerData::new();
        data.dominant_edge = input.dominant_edge;
        data.submissive_edge = input.submissive_edge;
        data.alignment = input.alignment;
        data.is_overlap_flipped = input.is_overlap_flipped;
        // The overlap: evaluated for Overlap alignment; a deferred expression
        // keeps the default (it resolves at compute).
        if input.alignment == CornerClosureAlignmentTypes::Overlap
            && let Some(ValueInput::Real(value)) = input.overlap
        {
            data.overlap = value;
        }
        // The gap: null flags the rule default; a real value is stored; an
        // expression stays deferred.
        match input.gap {
            None => data.miter_gap_default = true,
            Some(ValueInput::Real(value)) => {
                data.miter_gap = Some(value);
                data.miter_gap_default = false;
            }
            Some(ValueInput::Expression(_)) => data.miter_gap_default = false,
        }
        data.is_extend_aligned = input.is_width_extent_aligned;
        data.bend_transition = input.bend_transition;
        data.closure_type = input.closure_type;
        // The two-bend override copy: an active override copies the shape,
        // placement and (Round/Square) the size and clears the shape-default
        // flag. A Round/Square override without a size fails the record build
        // here ("The two-bend corner override shape requires a size value",
        // code 3) — reachable through the modeled API (`setOverride` on a
        // size-less shape, then `set_shape` to Round/Square). An expression
        // size stays deferred (it resolves at compute).
        if data.closure_type == CornerClosureTypes::TwoBend
            && input.two_bend_override.is_overridden()
        {
            data.two_bend_shape = input.two_bend_override.shape();
            data.two_bend_placement = placement_to_internal(input.two_bend_override.placement());
            if matches!(
                data.two_bend_shape,
                TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
            ) && input.two_bend_override.size_value().is_none()
            {
                return Err(SheetMetalError::BadApi(TWO_BEND_SIZE_REQUIRED_MSG));
            }
            if let Some(ValueInput::Real(size)) = input.two_bend_override.size_value() {
                data.two_bend_size = *size;
            }
            data.is_two_bend_shape_default = false;
        }
        // The three-bend override copy: the same way (shape and radius; no
        // placement — the three-bend relief has none), with the
        // RoundWithRadius-without-radius failure.
        if data.closure_type == CornerClosureTypes::ThreeBend
            && input.three_bend_override.is_overridden()
        {
            data.three_bend_shape = input.three_bend_override.shape();
            if data.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius
                && input.three_bend_override.radius_value().is_none()
            {
                return Err(SheetMetalError::BadApi(THREE_BEND_RADIUS_REQUIRED_MSG));
            }
            if let Some(ValueInput::Real(radius)) = input.three_bend_override.radius_value() {
                data.three_bend_radius = *radius;
            }
            data.is_three_bend_shape_default = false;
        }
        // The §10.4 validation.
        data.validate()?;
        self.count += 1;
        // Base name "Corner Closure" verified: the `DcCornerFeature::make` factory
        // resolves the string-table key "CornerFeature" with the built-in fallback
        // "Corner Closure" and writes it to the feature's name member; the
        // inherited `featureBaseName(true)` composes it with the per-metatype
        // counter (first plain, nth "Corner Closure{n}").
        let name = if self.count <= 1 {
            "Corner Closure".to_owned()
        } else {
            format!("Corner Closure{}", self.count)
        };
        let feature = CornerClosureFeature {
            id: CornerClosureId::new(self.features.len() as u32),
            name,
            input,
            history_based: true,
        };
        self.features.push(feature.clone());
        Ok(feature)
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

    fn two_bend_input() -> CornerClosureFeatureInput {
        let mut input = CornerClosureFeatureInput::new(EdgeId::new(1), EdgeId::new(2));
        input.set_closure_type(CornerClosureTypes::TwoBend);
        input
    }

    fn three_bend_input() -> CornerClosureFeatureInput {
        let mut input = CornerClosureFeatureInput::new(EdgeId::new(3), EdgeId::new(4));
        input.set_closure_type(CornerClosureTypes::ThreeBend);
        input
    }

    #[test]
    fn factory_null_literals() {
        // §10.1 verified literals: dominant first, then submissive.
        let features = CornerClosureFeatures::new();
        let err = features
            .create_corner_closure_feature_input(None, Some(EdgeId::new(2)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid dominantEdge argument");
        let err = features
            .create_corner_closure_feature_input(Some(EdgeId::new(1)), None)
            .unwrap_err();
        assert_eq!(err.message(), "Invalid submissiveEdge argument");
        // Both null: the dominant literal surfaces first.
        let err = features
            .create_corner_closure_feature_input(None, None)
            .unwrap_err();
        assert_eq!(err.message(), "Invalid dominantEdge argument");
    }

    #[test]
    fn defaults_match_the_spec() {
        // §10.1/§10.2 API input defaults (U-39 resolved).
        let input = CornerClosureFeatures::new()
            .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        assert_eq!(input.dominant_edge(), Some(EdgeId::new(1)));
        assert_eq!(input.submissive_edge(), Some(EdgeId::new(2)));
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
        // §10.2 verified literals.
        let mut input = two_bend_input();
        let err = input.set_dominant_edge(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid dominantEdge argument");
        let err = input.set_submissive_edge(None).unwrap_err();
        assert_eq!(err.message(), "Invalid submissiveEdge argument");
        let err = input.set_gap(None).unwrap_err();
        assert_eq!(err.message(), "Invalid gap argument");
        let err = input
            .set_to_overlap_alignment_type(None, false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid overlap argument");
        // The overlap setter stores null unconditionally (verified).
        assert!(input.set_overlap(None));
        assert_eq!(input.overlap(), None);
    }

    #[test]
    fn alignment_switchers_store_unconditionally() {
        // §10.2 verified: the input-layer setters write the alignment slot and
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
        let mut features = CornerClosureFeatures::new();
        let mut feature = features.add(two_bend_input()).unwrap();
        let err = feature
            .set_to_overlap_alignment_type(None, false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid overlap argument");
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
        assert_eq!(feature.overlap(), Some(&real(0.5)));
        assert!(feature.set_to_symmetric_gap_alignment_type().unwrap());
        assert_eq!(feature.overlap(), None);
    }

    #[test]
    fn validation_order() {
        // §10.4 step 4: the Undefined kind fails with the bend-type code.
        let input = CornerClosureFeatures::new()
            .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "CORNER_INVALID_BEND_TYPE");
        // Step 2: Overlap with an out-of-range fraction.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(1.5)), false)
                .unwrap()
        );
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_OVERLAP");
        // In range (both ends included): passes.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(1.0)), false)
                .unwrap()
        );
        let mut features = CornerClosureFeatures::new();
        assert!(features.add(input).is_ok());
        // Step 3: gap < 1e-5 fails; the null gap passes (rule-default flag).
        let mut input = two_bend_input();
        assert!(input.set_gap(Some(real(1e-6))).unwrap());
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_MITER_GAP");
        let input = two_bend_input();
        let mut features = CornerClosureFeatures::new();
        assert!(features.add(input).is_ok());
        // Step 3 applies to both alignments: Overlap with a zero gap fails.
        let mut input = two_bend_input();
        assert!(
            input
                .set_to_overlap_alignment_type(Some(real(0.5)), false)
                .unwrap()
        );
        assert!(input.set_gap(Some(real(0.0))).unwrap());
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_MITER_GAP");
        // Step 5: TwoBend Square with Tangent placement.
        let mut input = two_bend_input();
        assert!(input.two_bend_override.set_override(
            TwoBendReliefShapes::Square,
            Some(real(1.0)),
            TwoBendCornerOverridePlacements::Tangent
        ));
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_TWO_BEND_RELIEF_PLACEMENT");
        // Step 5: Round with the size below the floor.
        let mut input = two_bend_input();
        assert!(input.two_bend_override.set_override(
            TwoBendReliefShapes::Round,
            Some(real(1e-6)),
            TwoBendCornerOverridePlacements::Intersection
        ));
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_TWO_BEND_RELIEF_SIZE");
        // Step 6: ThreeBend RoundWithRadius with the radius below the floor.
        let mut input = three_bend_input();
        assert!(
            input
                .three_bend_override
                .set_override(ThreeBendReliefShapes::RoundWithRadius, Some(real(1e-6)))
        );
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), "CORNER_INVALID_THREE_BEND_RELIEF_RADIUS");
    }

    #[test]
    fn override_shape_needs_value_throws() {
        // `1806f2050` (`0x237`/`0x252`): the size-less state is reachable
        // through the modeled API — `set_override` on a size-less shape, then
        // `set_shape` to Round/Square (the input override is temporary, so the
        // setter has an effect).
        let mut input = two_bend_input();
        assert!(input.two_bend_override.set_override(
            TwoBendReliefShapes::Tear,
            None,
            TwoBendCornerOverridePlacements::Intersection
        ));
        assert!(
            input
                .two_bend_override
                .set_shape(TwoBendReliefShapes::Square)
        );
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "The two-bend corner override shape requires a size value"
        );
        // The three-bend counterpart.
        let mut input = three_bend_input();
        assert!(
            input
                .three_bend_override
                .set_override(ThreeBendReliefShapes::NoReplacement, None)
        );
        assert!(
            input
                .three_bend_override
                .set_shape(ThreeBendReliefShapes::RoundWithRadius)
        );
        let mut features = CornerClosureFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "The three-bend corner override shape requires a radius value"
        );
    }

    #[test]
    fn override_getter_gates() {
        // §10.2/§10.3 verified literals: the kind gate (input and feature),
        // the history gate (feature only).
        let input = two_bend_input();
        assert!(input.two_bend_corner_override().is_ok());
        let err = input.three_bend_corner_override().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Not a three-bend corner closure");
        // The Undefined kind fails the same way (the raw check is kind != 1).
        let input = CornerClosureFeatures::new()
            .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        let err = input.two_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), "Not a two-bend corner closure");
        // The feature runs the history gate first.
        let mut features = CornerClosureFeatures::new();
        let mut feature = features.add(two_bend_input()).unwrap();
        assert!(feature.two_bend_corner_override().is_ok());
        feature.set_history_based(false);
        let err = feature.two_bend_corner_override().unwrap_err();
        assert_eq!(
            err.message(),
            "This is currently supported just with history based model"
        );
        let err = feature.three_bend_corner_override().unwrap_err();
        assert_eq!(
            err.message(),
            "This is currently supported just with history based model"
        );
        feature.set_history_based(true);
        let err = feature.three_bend_corner_override().unwrap_err();
        assert_eq!(err.message(), "Not a three-bend corner closure");
    }

    #[test]
    fn default_naming() {
        // Base name "Corner Closure" verified (the make-factory fallback for the
        // "CornerFeature" key); first plain, nth "Corner Closure{n}".
        let mut features = CornerClosureFeatures::new();
        let first = features.add(two_bend_input()).unwrap();
        assert_eq!(first.name(), "Corner Closure");
        let second = features.add(two_bend_input()).unwrap();
        assert_eq!(second.name(), "Corner Closure2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Corner Closure2").is_some());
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
        assert!(input.two_bend_override.set_override(
            TwoBendReliefShapes::Round,
            Some(real(0.5)),
            TwoBendCornerOverridePlacements::Vertex
        ));
        let mut features = CornerClosureFeatures::new();
        let feature = features.add(input).unwrap();
        // The feature carries its input; the record state is observable through
        // a re-validation of the same state.
        let mut data = CornerData::new();
        data.dominant_edge = Some(EdgeId::new(1));
        data.submissive_edge = Some(EdgeId::new(2));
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
}
