//! Hole signatures (`HoleSignature`): the ordered segments of one hole from top to bottom, its
//! hole type, and the editing rules that keep the flats between segments consistent.

use super::dimension::DimensionConstraint as Dc;
use super::segment::{HoleFaceType, RadialChange, TemplateError};
use super::segment_signature::{SegmentKind, SegmentSignature};

/// The template version this code writes (`HoleSignature::getTemplateVersion`).
pub const CURRENT_TEMPLATE_VERSION: i32 = 19;

const EPS: f64 = 1e-5;

/// The smallest step a segment's width may give a radius.
const MIN_WIDTH: f64 = 2e-5;

/// Whether a hole runs out of the part (`HoleSignature::HoleType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum HoleType {
    Blind = 0,
    Through = 1,
    #[default]
    Either = 2,
    /// Read from a template that predates hole types.
    Legacy = 3,
}

impl HoleType {
    /// `holeTypeToWString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Blind => "blind",
            Self::Through => "through",
            Self::Either => "either",
            Self::Legacy => "legacy",
        }
    }

    /// `wstringToHoleType`; any other text is refused.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        match s {
            "blind" => Ok(Self::Blind),
            "through" => Ok(Self::Through),
            "either" => Ok(Self::Either),
            "legacy" => Ok(Self::Legacy),
            _ => Err(TemplateError::UnrecognizedEnumValue { attribute: "holeType".into(), value: s.into() }),
        }
    }
}

/// What to do with the flat above (or below) a segment after an edit
/// (`HoleSignature::FlatAction`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FlatAction {
    None = 0,
    /// Add a flat that narrows the hole.
    AddContracting = 1,
    /// Add a flat that widens the hole.
    AddExpanding = 2,
    Remove = 3,
    /// Turn the flat round and refresh its radii.
    Reverse = 4,
    /// Refresh the flat's radii.
    Update = 5,
}

/// One hole as an ordered list of segments, top first.
#[derive(Debug, Clone, PartialEq)]
pub struct HoleSignature {
    pub segments: Vec<SegmentSignature>,
    /// The flag `setIsValid` sets; `isValid` also needs segments and no errors.
    pub valid_flag: bool,
    pub hole_type: HoleType,
    /// The matching tolerance a new signature starts with.
    pub tolerance: f64,
    /// The id the next new segment takes.
    pub next_segment_id: u64,
}

impl Default for HoleSignature {
    fn default() -> Self {
        Self {
            segments: Vec::new(),
            valid_flag: false,
            hole_type: HoleType::Either,
            tolerance: 0.005,
            next_segment_id: 0,
        }
    }
}

impl HoleSignature {
    /// A signature with no segments.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    fn len(&self) -> usize {
        self.segments.len()
    }

    fn face(&self, i: usize) -> HoleFaceType {
        self.segments[i].base.face_type
    }

    fn is_flat(&self, i: usize) -> bool {
        self.face(i) == HoleFaceType::Flat
    }

    /// `getNextAvailableSegmentId`: hands out the next id.
    pub fn next_available_segment_id(&mut self) -> u64 {
        let id = self.next_segment_id;
        self.next_segment_id += 1;
        id
    }

    /// `getHoleType`.
    #[must_use]
    pub fn hole_type(&self) -> HoleType {
        self.hole_type
    }

    /// `isThrough`: any type but blind.
    #[must_use]
    pub fn is_through(&self) -> bool {
        self.hole_type != HoleType::Blind
    }

    /// `setHoleType`: also repairs threads that run through.
    pub fn set_hole_type(&mut self, t: HoleType) {
        self.hole_type = t;
        self.repair_threaded_through();
    }

    /// `setIsValid`.
    pub fn set_is_valid(&mut self, v: bool) {
        self.valid_flag = v;
    }

    /// `isValid`: the flag is set, there are segments and no errors.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.valid_flag && !self.segments.is_empty() && !self.has_errors()
    }

    /// `getSegment`.
    #[must_use]
    pub fn segment(&self, i: usize) -> &SegmentSignature {
        &self.segments[i]
    }

    /// `getSegmentForEditing`.
    pub fn segment_for_editing(&mut self, i: usize) -> &mut SegmentSignature {
        &mut self.segments[i]
    }

    /// `getSegmentIndexById`.
    #[must_use]
    pub fn segment_index_by_id(&self, id: u64) -> Option<usize> {
        self.segments.iter().position(|s| s.base.segment_id == id)
    }

    /// `hasSegmentWithId`.
    #[must_use]
    pub fn has_segment_with_id(&self, id: u64) -> bool {
        self.segment_index_by_id(id).is_some()
    }

    /// `addSegment(unique_ptr)`: appends a segment.
    pub fn push_segment(&mut self, s: SegmentSignature) {
        self.segments.push(s);
    }

    /// `createDefaultSegment`: a new cylinder, cone or torus with the next id; other face
    /// types give none.
    pub fn create_default_segment(&mut self, face: HoleFaceType) -> Option<SegmentSignature> {
        match face {
            HoleFaceType::Cylinder => Some(SegmentSignature::cylinder(self.next_available_segment_id())),
            HoleFaceType::Cone => Some(SegmentSignature::cone(self.next_available_segment_id())),
            HoleFaceType::Torus => Some(SegmentSignature::torus(self.next_available_segment_id())),
            HoleFaceType::Unsupported | HoleFaceType::Flat => None,
        }
    }

    /// `addSegment(index, faceType)`: inserts a default segment of that type at `index` and
    /// repairs threads that run through. Returns the index, or `None` for a face type that
    /// has no default segment.
    pub fn add_segment(&mut self, index: usize, face: HoleFaceType) -> Option<usize> {
        let s = self.create_default_segment(face)?;
        self.segments.insert(index, s);
        self.repair_threaded_through();
        Some(index)
    }

    /// `getSegmentDisplayCount`: the segments shown to the user (all but flats).
    #[must_use]
    pub fn segment_display_count(&self) -> usize {
        self.segments.iter().filter(|s| s.is_display_segment()).count()
    }

    /// `getDisplaySegmentIndex`: how many display segments come before `i`.
    #[must_use]
    pub fn display_segment_index(&self, i: Option<usize>) -> Option<usize> {
        let i = i?;
        Some(self.segments[..i].iter().filter(|s| s.is_display_segment()).count())
    }

    /// `getSegmentIndexFromDisplaySegmentIndex`: the index of display segment `d`.
    #[must_use]
    pub fn segment_index_from_display_segment_index(&self, d: usize) -> Option<usize> {
        let mut count = 0;
        for (j, s) in self.segments.iter().enumerate() {
            let shown = s.is_display_segment();
            if count >= d && shown {
                return Some(j);
            }
            if shown {
                count += 1;
            }
        }
        None
    }

    /// `getPrimarySegmentCount`: segments that are neither fillets nor flats.
    #[must_use]
    pub fn primary_segment_count(&self) -> usize {
        self.segments.iter().filter(|s| s.is_primary_segment()).count()
    }

    /// `getPrimarySegmentIndex`: how many primary segments come before `i`.
    #[must_use]
    pub fn primary_segment_index(&self, i: Option<usize>) -> Option<usize> {
        let i = i?;
        Some(self.segments[..i].iter().filter(|s| s.is_primary_segment()).count())
    }

    /// `getSegmentIndexFromPrimarySegmentIndex`.
    #[must_use]
    pub fn segment_index_from_primary_segment_index(&self, p: Option<usize>) -> Option<usize> {
        let p = p?;
        if p >= self.primary_segment_count() {
            return None;
        }
        self.segments
            .iter()
            .enumerate()
            .filter(|(_, s)| s.is_primary_segment())
            .nth(p)
            .map(|(j, _)| j)
    }

    /// `getPrimarySegment`.
    #[must_use]
    pub fn primary_segment(&self, p: usize) -> Option<&SegmentSignature> {
        self.segment_index_from_primary_segment_index(Some(p)).map(|j| &self.segments[j])
    }

    /// `getAllSegmentIndicesFromPrimarySegmentIndex`: the primary segment with the fillets or
    /// chamfers on its edges.
    #[must_use]
    pub fn all_segment_indices_from_primary_segment_index(&self, p: usize) -> Vec<usize> {
        let mut out = Vec::new();
        let Some(j) = self.segment_index_from_primary_segment_index(Some(p)) else {
            return out;
        };
        if j > 0 && self.segments[j - 1].is_upper_fillet() {
            out.push(j - 1);
        }
        out.push(j);
        if j < self.len() - 1 && self.segments[j + 1].is_lower_fillet() {
            out.push(j + 1);
        }
        out
    }

    /// `getThreadedSegment`: the first threaded segment.
    #[must_use]
    pub fn threaded_segment(&self) -> Option<&SegmentSignature> {
        self.segments.iter().find(|s| s.is_threaded())
    }

    /// `getLikelyThreadedSegment`: the threaded segment, else the first cylinder, else the
    /// first segment.
    #[must_use]
    pub fn likely_threaded_segment(&self) -> Option<&SegmentSignature> {
        self.threaded_segment()
            .or_else(|| self.segments.iter().find(|s| s.base.face_type == HoleFaceType::Cylinder))
            .or_else(|| self.segments.first())
    }

    /// `isThreaded`.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        self.threaded_segment().is_some()
    }

    /// `getThreadSignature`: the threaded segment's thread, or an empty one.
    #[must_use]
    pub fn thread_signature(&self) -> super::thread::ThreadSignature {
        self.threaded_segment().map(SegmentSignature::thread_signature).unwrap_or_default()
    }

    /// `removeSourceGeometry`.
    pub fn remove_source_geometry(&mut self) {
        for s in &mut self.segments {
            s.clear_source_geometry();
        }
    }

    /// `reverseHole`: turns every segment round and reverses their order.
    pub fn reverse_hole(&mut self) {
        for s in &mut self.segments {
            s.reverse();
        }
        self.segments.reverse();
    }

    /// `repairThreadedThrough`: a cylinder whose PMI thread depth says "through" gets its own
    /// height as the depth, unless it is the last segment of a through hole.
    pub fn repair_threaded_through(&mut self) {
        let n = self.len();
        let through = self.hole_type == HoleType::Through;
        for (i, s) in self.segments.iter_mut().enumerate() {
            if s.base.face_type != HoleFaceType::Cylinder {
                continue;
            }
            let h = s.height();
            if let SegmentKind::Cylinder(c) = &mut s.kind {
                if c.pmi_thread_depth.dimension.is_custom() && (!through || i != n - 1) {
                    c.pmi_thread_depth.dimension = h;
                }
            }
        }
    }

    /// `updateCylinderFullHeights`: each cylinder's full height is its height plus those of
    /// the fillets or chamfers on its edges.
    pub fn update_cylinder_full_heights(&mut self) {
        let n = self.len();
        for i in 0..n {
            if self.face(i) != HoleFaceType::Cylinder {
                continue;
            }
            let h = self.segments[i].height();
            let mut above = Dc::exact(0.0);
            let mut below = Dc::exact(0.0);
            if i != 0 && self.segments[i - 1].is_upper_fillet() {
                above = self.segments[i - 1].height();
            }
            if i < n - 1 && self.segments[i + 1].is_lower_fillet() {
                below = self.segments[i + 1].height();
            }
            let full = h.add(&above).add(&below);
            if let Some(c) = self.segments[i].cylinder_data_mut() {
                c.full_height = full;
            }
        }
    }

    /// `getAverageHeight`: the running mean of the nominal heights of the display segments
    /// that are not fillets.
    #[must_use]
    pub fn average_height(&self) -> f64 {
        let mut mean = 0.0;
        let mut k = 0i32;
        for s in &self.segments {
            let h = s.height();
            if s.is_display_segment() && !s.is_fillet() && h.has_nominal_value() {
                let n = f64::from(k + 1);
                mean = mean * (f64::from(k) / n) + h.exact_or_nominal_value() / n;
                k += 1;
            }
        }
        mean
    }

    // ----- errors -----

    /// `hasContractsToZeroError`: a segment other than the last whose bottom radius is zero.
    #[must_use]
    pub fn has_contracts_to_zero_error(&self) -> bool {
        (0..self.len()).any(|i| self.segment_has_contracts_to_zero_error(i))
    }

    /// `segmentHasContractsToZeroError`.
    #[must_use]
    pub fn segment_has_contracts_to_zero_error(&self, i: usize) -> bool {
        if i == self.len() - 1 {
            return false;
        }
        let b = self.segments[i].bottom_radius();
        if !b.has_nominal_value() {
            return false;
        }
        let v = b.exact_or_nominal_value() - 0.0;
        -EPS < v && v < EPS
    }

    /// `hasInvalidSegment`: a bounded radius came out invalid.
    #[must_use]
    pub fn has_invalid_segment(&self) -> bool {
        self.bounded_radii_dimensions().iter().any(|d| !d.is_valid())
    }

    /// `isSegmentInvalid`: either bounded radius of segment `i` is invalid.
    #[must_use]
    pub fn is_segment_invalid(&self, i: usize) -> bool {
        let r = self.bounded_radii_dimensions();
        assert!(i + 1 < r.len(), "segment index out of range");
        !(r[i].is_valid() && r[i + 1].is_valid())
    }

    /// `hasErrors`.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.has_contracts_to_zero_error() || self.has_invalid_segment()
    }

    // ----- shape questions -----

    /// `hasOptionalBottom`: a cone or flat that does not widen, below a cylinder.
    #[must_use]
    pub fn has_optional_bottom(&self) -> bool {
        let n = self.len();
        if n < 2 {
            return false;
        }
        let last = &self.segments[n - 1];
        let shape = matches!(last.base.face_type, HoleFaceType::Cone | HoleFaceType::Flat);
        self.face(n - 2) == HoleFaceType::Cylinder && shape && !last.is_expanding()
    }

    /// `includeComponentIndexInGeometryIndices`: whether a geometry index of `kind` exists
    /// for component `i` (`len` stands for the bottom of the hole).
    #[must_use]
    pub fn include_component_index_in_geometry_indices(&self, kind: u32, i: usize) -> bool {
        let n = self.len();
        if i > n {
            return false;
        }
        if i == n {
            return kind == 2;
        }
        match self.face(i) {
            HoleFaceType::Flat => kind != 0,
            HoleFaceType::Cylinder => kind & !2 == 0,
            _ => kind != 1,
        }
    }

    /// `getNextComponentIndex`: the next segment below `i` that is not a lower fillet or a
    /// flat (skipping an upper fillet of `i`'s own).
    #[must_use]
    pub fn next_component_index(&self, i: usize) -> Option<usize> {
        let n = self.len();
        let mut j = i + 1 + usize::from(self.segments[i].is_upper_fillet());
        while j < n && (self.segments[j].is_lower_fillet() || self.is_flat(j)) {
            j += 1;
        }
        (j != n).then_some(j)
    }

    /// `getSegmentSizeRelativeToAbove`: how the hole changes into segment `i` from above, as
    /// the flat between them says (Constant when there is none).
    #[must_use]
    pub fn segment_size_relative_to_above(&self, i: usize) -> RadialChange {
        if i == 0 {
            return RadialChange::Undefined;
        }
        let mut i = i;
        if self.segments[i - 1].is_upper_fillet() {
            if i == 1 {
                return RadialChange::Undefined;
            }
            i -= 1;
        }
        let s = &self.segments[i - 1];
        if s.base.face_type != HoleFaceType::Flat {
            return RadialChange::Constant;
        }
        if s.is_expanding() {
            RadialChange::Increasing
        } else if s.is_contracting() {
            RadialChange::Decreasing
        } else {
            RadialChange::Undefined
        }
    }

    /// `getSegmentSizeRelativeToBelow`.
    #[must_use]
    pub fn segment_size_relative_to_below(&self, i: usize) -> RadialChange {
        match self.next_component_index(i) {
            None => RadialChange::Undefined,
            Some(j) => self.segment_size_relative_to_above(j),
        }
    }

    /// The radius a segment ends with, or starts with, for size comparisons: a PMI cylinder
    /// gives half its PMI diameter, a PMI cone gives nothing at its bottom and half its PMI
    /// top diameter at its top.
    fn comparison_radius(s: &SegmentSignature, bottom: bool) -> Dc {
        use super::segment::DimensionMatchingType::Pmi;
        let mut r = if bottom { s.bottom_radius() } else { s.top_radius() };
        match &s.kind {
            SegmentKind::Cylinder(c) if c.radius_matching == Pmi => {
                r = c.pmi_diameter.dimension.divide(2.0);
            }
            SegmentKind::Cone(c) if c.matching == Pmi => {
                r = if bottom { Dc::undefined() } else { c.pmi_top_diameter.dimension.divide(2.0) };
            }
            _ => {}
        }
        r
    }

    /// Whether a torus leaves its end radius unknown for size comparisons: an unknown minor
    /// or major radius, or an invalid end radius; when the end tangent is axial (cosine of
    /// the end angle near zero) only the major radius and the end radius count.
    fn torus_end_unknown(s: &SegmentSignature, bottom: bool) -> bool {
        let Some(t) = s.torus_data() else {
            return false;
        };
        let end = if bottom { s.bottom_radius() } else { s.top_radius() };
        let mut unknown = s.minor_radius().is_undefined() || t.major.is_undefined() || !end.is_valid();
        let angle = if bottom { t.bottom_angle() } else { t.top_angle };
        let axial = !t.major.is_undefined() && {
            let c = angle.exact_or_nominal_value().cos();
            -EPS < c && c < EPS
        };
        if axial {
            unknown = !t.major.is_valid() || !end.is_valid();
        }
        unknown
    }

    /// `inferRelativeSize`: whether the hole widens (Increasing), narrows (Decreasing) or
    /// keeps its size (Constant) from the bottom of `a` to the top of `b`; Undefined when
    /// either radius is unknown.
    #[must_use]
    pub fn infer_relative_size(a: &SegmentSignature, b: &SegmentSignature) -> RadialChange {
        let ra = Self::comparison_radius(a, true);
        let rb = Self::comparison_radius(b, false);
        let mut ua = ra.is_undefined();
        let mut ub = rb.is_undefined();
        if a.base.face_type == HoleFaceType::Torus {
            ua = Self::torus_end_unknown(a, true);
        }
        if b.base.face_type == HoleFaceType::Torus {
            ub = Self::torus_end_unknown(b, false);
        }
        if ua || ub {
            return RadialChange::Undefined;
        }
        let d = ra.exact_or_nominal_value() - rb.exact_or_nominal_value();
        if -EPS < d && d < EPS {
            RadialChange::Constant
        } else if d < -EPS {
            RadialChange::Increasing
        } else {
            RadialChange::Decreasing
        }
    }

    /// The relative size, or `rc` where it is unknown.
    fn size_or(a: &SegmentSignature, b: &SegmentSignature, rc: RadialChange) -> RadialChange {
        match Self::infer_relative_size(a, b) {
            RadialChange::Undefined => rc,
            r => r,
        }
    }

    /// `shouldAddContractingFlat`.
    #[must_use]
    pub fn should_add_contracting_flat(a: &SegmentSignature, b: &SegmentSignature, rc: RadialChange) -> bool {
        Self::size_or(a, b, rc) == RadialChange::Decreasing
    }

    /// `shouldAddExpandingFlat`.
    #[must_use]
    pub fn should_add_expanding_flat(a: &SegmentSignature, b: &SegmentSignature, rc: RadialChange) -> bool {
        Self::size_or(a, b, rc) == RadialChange::Increasing
    }

    /// `shouldAddFlat`: the hole narrows or widens between `a` and `b`.
    #[must_use]
    pub fn should_add_flat(a: &SegmentSignature, b: &SegmentSignature, rc: RadialChange) -> bool {
        Self::should_add_contracting_flat(a, b, rc) || Self::should_add_expanding_flat(a, b, rc)
    }

    /// `shouldRemoveFlat`: the hole keeps its size, or it is unknown and `rc` gives no
    /// direction.
    #[must_use]
    pub fn should_remove_flat(a: &SegmentSignature, b: &SegmentSignature, rc: RadialChange) -> bool {
        match Self::infer_relative_size(a, b) {
            RadialChange::Undefined => matches!(rc, RadialChange::Constant | RadialChange::Undefined),
            r => r == RadialChange::Constant,
        }
    }

    /// `shouldReverseFlat`: the flat between `a` and `b` points the wrong way.
    #[must_use]
    pub fn should_reverse_flat(
        a: &SegmentSignature,
        b: &SegmentSignature,
        flat: &SegmentSignature,
        rc: RadialChange,
    ) -> bool {
        let e = flat.is_expanding();
        let want = match Self::infer_relative_size(a, b) {
            RadialChange::Undefined => match rc {
                RadialChange::Increasing => true,
                RadialChange::Decreasing => false,
                _ => e,
            },
            RadialChange::Increasing => true,
            RadialChange::Decreasing => false,
            _ => e,
        };
        want != e
    }

    /// `belowFlatMustMatch`: the size change below segment `i` (past a flat) is unknown.
    #[must_use]
    pub fn below_flat_must_match(&self, i: usize) -> bool {
        let n = self.len();
        if i == n - 1 || (i == n - 2 && self.is_flat(i + 1)) {
            return false;
        }
        let j = i + 1 + usize::from(self.is_flat(i + 1));
        Self::infer_relative_size(&self.segments[i], &self.segments[j]) == RadialChange::Undefined
    }

    // ----- flats -----

    /// A flat between the segments at `above` and `below`, with the next id.
    fn new_flat(&mut self, above: usize, below: usize, rc: RadialChange) -> SegmentSignature {
        let id = self.next_available_segment_id();
        SegmentSignature::flat_between(id, &self.segments[above], &self.segments[below], rc)
    }

    /// Refreshes the flat at `f` from the bottom of `f - 1` and the top of `f + 1`.
    fn refresh_flat(&mut self, f: usize) {
        let t = self.segments[f - 1].bottom_radius();
        let b = self.segments[f + 1].top_radius();
        self.segments[f].set_top_radius(&t);
        self.segments[f].set_bottom_radius(&b);
    }

    /// Turns the flat at `f` round.
    fn toggle_flat(&mut self, f: usize) {
        let e = self.segments[f].is_expanding();
        self.segments[f].set_is_expanding(!e);
    }

    /// `getAboveFlatAction`: what the flat above segment `i` (past its upper fillets) needs.
    #[must_use]
    pub fn above_flat_action(&self, i: usize, rc: RadialChange) -> FlatAction {
        let mut i = i;
        while i > 0 && self.segments[i - 1].is_upper_fillet() {
            i -= 1;
        }
        if i == 0 {
            return FlatAction::None;
        }
        let (above, cur) = (&self.segments[i - 1], &self.segments[i]);
        if above.base.face_type == HoleFaceType::Flat {
            let up = &self.segments[i - 2];
            let r = Self::infer_relative_size(up, cur);
            let remove = match r {
                RadialChange::Undefined => matches!(rc, RadialChange::Constant | RadialChange::Undefined),
                r => r == RadialChange::Constant,
            };
            if remove {
                return FlatAction::Remove;
            }
            return if Self::should_reverse_flat(up, cur, above, rc) {
                FlatAction::Reverse
            } else {
                FlatAction::Update
            };
        }
        if Self::should_add_contracting_flat(above, cur, rc) {
            FlatAction::AddContracting
        } else if Self::should_add_expanding_flat(above, cur, rc) {
            FlatAction::AddExpanding
        } else {
            FlatAction::None
        }
    }

    /// `getBelowFlatAction`.
    #[must_use]
    pub fn below_flat_action(&self, i: usize, rc: RadialChange) -> FlatAction {
        match self.next_component_index(i) {
            Some(j) => self.above_flat_action(j, rc),
            None if self.is_flat(self.len() - 1) => FlatAction::Update,
            None => FlatAction::None,
        }
    }

    /// `modifyFlatAbove`.
    pub fn modify_flat_above(&mut self, i: usize, action: FlatAction) {
        let mut i = i;
        while i > 0 && self.segments[i - 1].is_upper_fillet() {
            i -= 1;
        }
        match action {
            FlatAction::AddContracting | FlatAction::AddExpanding => {
                let rc = if action == FlatAction::AddContracting {
                    RadialChange::Decreasing
                } else {
                    RadialChange::Increasing
                };
                let f = self.new_flat(i - 1, i, rc);
                self.segments.insert(i, f);
            }
            FlatAction::Remove => {
                self.segments.remove(i - 1);
            }
            FlatAction::Reverse | FlatAction::Update => {
                if action == FlatAction::Reverse {
                    let c = self.segments[i - 1].is_contracting();
                    self.segments[i - 1].set_is_expanding(c);
                }
                self.refresh_flat(i - 1);
            }
            FlatAction::None => {}
        }
    }

    /// `modifyFlatBelow`: through the next component's flat above, or the bottom flat.
    pub fn modify_flat_below(&mut self, i: usize, action: FlatAction) {
        if action == FlatAction::None {
            return;
        }
        match self.next_component_index(i) {
            None => {
                let n = self.len();
                let t = self.segments[n - 2].bottom_radius();
                self.segments[n - 1].set_top_radius(&t);
            }
            Some(j) => self.modify_flat_above(j, action),
        }
    }

    /// `recalculateFlatAbove`.
    pub fn recalculate_flat_above(&mut self, i: usize, rc: RadialChange) {
        let a = self.above_flat_action(i, rc);
        self.modify_flat_above(i, a);
    }

    /// `recalculateFlatBelow`.
    pub fn recalculate_flat_below(&mut self, i: usize, rc: RadialChange) {
        let a = self.below_flat_action(i, rc);
        self.modify_flat_below(i, a);
    }

    // ----- fillets and chamfers -----

    /// The flat next to a cylinder that a new fillet or chamfer may sit against: `Ok(None)`
    /// when there is no neighbour, `Err(())` when the neighbour is not a flat.
    fn neighbour_flat(&self, n: Option<usize>) -> Result<Option<usize>, ()> {
        match n {
            None => Ok(None),
            Some(j) if self.is_flat(j) => Ok(Some(j)),
            Some(_) => Err(()),
        }
    }

    /// Adds a fillet or chamfer on an edge of the cylinder at `i`.
    fn add_edge_round(&mut self, i: usize, upper: bool, fillet: bool) -> bool {
        if self.face(i) != HoleFaceType::Cylinder {
            return false;
        }
        let n = if upper {
            i.checked_sub(1)
        } else {
            (i < self.len() - 1).then_some(i + 1)
        };
        let Ok(flat) = self.neighbour_flat(n) else {
            return false;
        };
        let id = self.next_available_segment_id();
        let mut r = if fillet {
            SegmentSignature::fillet(id, upper)
        } else {
            SegmentSignature::chamfer(id, upper)
        };
        let expanding = flat.is_some_and(|f| !self.segments[f].is_contracting());
        r.set_is_expanding(expanding);
        if upper {
            r.set_bottom_radius(&self.segments[i].top_radius());
        } else {
            r.set_top_radius(&self.segments[i].bottom_radius());
        }
        if let Some(f) = flat {
            if upper {
                self.segments[f].set_bottom_radius(&Dc::undefined());
            } else {
                self.segments[f].set_top_radius(&Dc::undefined());
            }
        }
        self.segments.insert(if upper { i } else { i + 1 }, r);
        true
    }

    /// `addUpperChamfer`: a chamfer on the top edge of the cylinder at `i`.
    pub fn add_upper_chamfer(&mut self, i: usize) -> bool {
        self.add_edge_round(i, true, false)
    }

    /// `addLowerChamfer`: a chamfer on the bottom edge of the cylinder at `i`.
    pub fn add_lower_chamfer(&mut self, i: usize) -> bool {
        self.add_edge_round(i, false, false)
    }

    /// `addUpperFillet`: a fillet on the top edge of the cylinder at `i`.
    pub fn add_upper_fillet(&mut self, i: usize) -> bool {
        self.add_edge_round(i, true, true)
    }

    /// `removeUpperFilletOrChamfer`: removes the fillet or chamfer above `i`.
    pub fn remove_upper_fillet_or_chamfer(&mut self, i: usize) -> bool {
        if i > 0 && self.segments[i - 1].is_upper_fillet() {
            self.segments.remove(i - 1);
            return true;
        }
        false
    }

    /// `removeLowerFilletOrChamfer`: removes the fillet or chamfer below `i`.
    pub fn remove_lower_fillet_or_chamfer(&mut self, i: usize) -> bool {
        if i < self.len() - 1 && self.segments[i + 1].is_lower_fillet() {
            self.segments.remove(i + 1);
            return true;
        }
        false
    }

    // ----- removing and moving segments -----

    /// `getIndicesToRemove`: `start..end` with the flats on either side.
    #[must_use]
    pub fn indices_to_remove(&self, start: usize, end: usize) -> Vec<usize> {
        let mut out = Vec::new();
        if start != 0 && self.is_flat(start - 1) {
            out.push(start - 1);
        }
        out.extend(start..end);
        if end != self.len() && self.is_flat(end) {
            out.push(end);
        }
        out
    }

    /// `removeSegments`: removes `start..end` with their flats, then joins the neighbours
    /// with a flat where the hole changes size there.
    pub fn remove_segments(&mut self, start: usize, end: usize) {
        let idx = self.indices_to_remove(start, end);
        let rc = match self.next_component_index(end - 1) {
            None => RadialChange::Undefined,
            Some(j) => self.segment_size_relative_to_above(j),
        };
        let (first, last) = (idx[0], idx[idx.len() - 1]);
        self.segments.drain(first..=last);
        let n = self.len();
        if first > 0 && first <= n.wrapping_sub(1) {
            let (a, b) = (&self.segments[first - 1], &self.segments[first]);
            if Self::should_add_flat(a, b, rc) {
                let f = self.new_flat(first - 1, first, rc);
                self.segments.insert(first, f);
            }
        }
    }

    /// `removeSegment`.
    pub fn remove_segment(&mut self, i: usize) {
        self.remove_segments(i, i + 1);
    }

    /// `removeTopSegment`: drops a top flat, the top segment, and a flat under it.
    pub fn remove_top_segment(&mut self) {
        if !self.segments.is_empty() && self.is_flat(0) {
            self.segments.remove(0);
        }
        if !self.segments.is_empty() {
            self.segments.remove(0);
        }
        if !self.segments.is_empty() && self.is_flat(0) {
            self.segments.remove(0);
        }
    }

    /// `removeBottomSegment`: drops a bottom flat, the bottom segment and a widening flat
    /// above it; the hole becomes a through hole.
    pub fn remove_bottom_segment(&mut self) {
        if self.is_flat(self.len() - 1) {
            self.segments.pop();
        }
        self.segments.pop();
        let n = self.len();
        if n > 0 && self.is_flat(n - 1) && self.segments[n - 1].is_expanding() {
            self.segments.pop();
        }
        self.hole_type = HoleType::Through;
        self.repair_threaded_through();
    }

    /// `removeFlatOptionalBottom`: drops a narrowing bottom flat under a cylinder or cone.
    pub fn remove_flat_optional_bottom(&mut self) {
        let n = self.len();
        if n < 2 {
            return;
        }
        if matches!(self.face(n - 2), HoleFaceType::Cylinder | HoleFaceType::Cone)
            && self.is_flat(n - 1)
            && self.segments[n - 1].is_contracting()
        {
            self.segments.pop();
        }
    }

    /// `swapComponentGroups`: moves the segments `b..c` up in front of `a..b`, repairing the
    /// flats at the seam and at both ends. Returns the index of the first primary segment of
    /// the group that moved (`a..b` when `reverse`, else `b..c`), past a leading fillet or
    /// flat.
    pub fn swap_component_groups(&mut self, a: usize, b: usize, c: usize, reverse: bool) -> usize {
        let rc_a = self.segment_size_relative_to_above(a);
        let rc_b = match self.next_component_index(b - 1) {
            None => RadialChange::Undefined,
            Some(j) => self.segment_size_relative_to_above(j),
        };
        let rc_c = match self.next_component_index(c - 1) {
            None => RadialChange::Undefined,
            Some(j) => self.segment_size_relative_to_above(j),
        };
        let mut c = c;
        let mut flat_id = None;
        if self.is_flat(b) {
            flat_id = Some(self.segments[b].base.segment_id);
            self.segments.remove(b);
            c -= 1;
        }
        if a != b && b != c {
            self.segments[a..c].rotate_left(b - a);
        }
        let mut a = a;
        let mut mid = c + a - b;
        let mut last = c;
        // The seam between the two groups.
        let rc_seam = rc_b.reversed();
        if Self::should_add_flat(&self.segments[mid - 1], &self.segments[mid], rc_seam) {
            let id = flat_id.unwrap_or_else(|| self.next_available_segment_id());
            let f = SegmentSignature::flat_between(id, &self.segments[mid - 1], &self.segments[mid], rc_seam);
            self.segments.insert(mid, f);
        } else {
            last -= 1;
        }
        // The top end.
        if a > 0 {
            if self.is_flat(a - 1) {
                let r = Self::infer_relative_size(&self.segments[a - 2], &self.segments[a]);
                let remove = match r {
                    RadialChange::Undefined => matches!(rc_a, RadialChange::Constant | RadialChange::Undefined),
                    r => r == RadialChange::Constant,
                };
                if remove {
                    self.segments.remove(a - 1);
                    a -= 1;
                    mid -= 1;
                    last -= 1;
                } else {
                    self.refresh_flat(a - 1);
                    if Self::should_reverse_flat(&self.segments[a - 2], &self.segments[a], &self.segments[a - 1], rc_a) {
                        self.toggle_flat(a - 1);
                    }
                }
            } else if Self::should_add_flat(&self.segments[a - 1], &self.segments[a], rc_a) {
                let f = self.new_flat(a - 1, a, rc_a);
                self.segments.insert(a, f);
                a += 1;
                mid += 1;
                last += 1;
            }
        }
        // The bottom end.
        let n = self.len();
        if last < n - 1 {
            if self.is_flat(last + 1) {
                if last < n - 2 {
                    let r = Self::infer_relative_size(&self.segments[last], &self.segments[last + 2]);
                    let remove = match r {
                        RadialChange::Undefined => {
                            matches!(rc_c, RadialChange::Constant | RadialChange::Undefined)
                        }
                        r => r == RadialChange::Constant,
                    };
                    if remove {
                        self.segments.remove(last + 1);
                    } else {
                        self.refresh_flat(last + 1);
                        if Self::should_reverse_flat(
                            &self.segments[last],
                            &self.segments[last + 2],
                            &self.segments[last + 1],
                            rc_c,
                        ) {
                            self.toggle_flat(last + 1);
                        }
                    }
                }
            } else if Self::should_add_flat(&self.segments[last], &self.segments[last + 1], rc_c) {
                let f = self.new_flat(last, last + 1, rc_c);
                self.segments.insert(last + 1, f);
            }
        }
        let start = if reverse { a } else { mid };
        if self.segments[start].is_fillet() {
            return start + 1;
        }
        if !self.is_flat(start) {
            return start;
        }
        if self.segments[start + 1].is_fillet() {
            start + 2
        } else {
            start + 1
        }
    }

    /// `moveSegmentsUp`: moves `start..end` above the component above it. Returns where the
    /// moved group's first primary segment ends up.
    pub fn move_segments_up(&mut self, start: usize, end: usize) -> usize {
        let b = if self.is_flat(start - 1) { start - 1 } else { start };
        let top = b - usize::from(self.segments[b - 1].is_lower_fillet()) - 1;
        let a = if top > 0 && self.segments[top - 1].is_upper_fillet() { top - 1 } else { top };
        self.swap_component_groups(a, b, end, true)
    }

    /// `moveSegmentsDown`: moves `start..end` below the component under it.
    pub fn move_segments_down(&mut self, start: usize, end: usize) -> usize {
        let mut c = end + 1 + usize::from(self.is_flat(end));
        if self.segments[c - 1].is_upper_fillet() {
            c += 1;
        }
        if c < self.len() && self.segments[c].is_lower_fillet() {
            c += 1;
        }
        self.swap_component_groups(start, end, c, false)
    }

    /// `moveSegmentUp`.
    pub fn move_segment_up(&mut self, i: usize) -> usize {
        self.move_segments_up(i, i + 1)
    }

    /// `moveSegmentDown`.
    pub fn move_segment_down(&mut self, i: usize) -> usize {
        self.move_segments_down(i, i + 1)
    }

    /// `getBoundedRadiiDimensions`: the radii at each segment boundary, bounded by their
    /// neighbours (filled in by the bounds pass).
    #[must_use]
    pub fn bounded_radii_dimensions(&self) -> Vec<Dc> {
        self.calculate_bounded_radii_dimensions()
    }

    /// `boundBasedOnAbove`: the bounds the radius `above` and a segment of radial change `rc`
    /// and `width` put on the radius at the segment's other end. A narrowing segment ends at
    /// least its width (never under 2e-5) below the radius above, a widening one at least
    /// that much above it; an unknown change gives Invalid.
    #[must_use]
    pub fn bound_based_on_above(above: &Dc, rc: RadialChange, width: &Dc) -> Dc {
        let mut out = Dc::undefined();
        match rc {
            RadialChange::Constant => out = *above,
            RadialChange::Decreasing => {
                if above.has_maximum_value() {
                    let w = if width.has_minimum_value() { MIN_WIDTH.max(width.minimum) } else { MIN_WIDTH };
                    out = out.intersect(&Dc::maximum(above.maximum - w), EPS);
                }
                if above.has_minimum_value() && width.has_maximum_value() {
                    out = out.intersect(&Dc::minimum(above.minimum - width.maximum), EPS);
                }
            }
            RadialChange::Increasing => {
                if above.has_minimum_value() {
                    let w = if width.has_minimum_value() { MIN_WIDTH.max(width.minimum) } else { MIN_WIDTH };
                    out = out.intersect(&Dc::minimum(above.minimum + w), EPS);
                }
                if above.has_maximum_value() && width.has_maximum_value() {
                    out = out.intersect(&Dc::maximum(above.maximum + width.maximum), EPS);
                }
            }
            RadialChange::Undefined => out = Dc::invalid(),
        }
        out
    }

    /// `boundBasedOnBelow`: the bounds the segments from `start` down put on the radius at
    /// the top of `start`, walking down while the hole keeps one direction.
    #[must_use]
    pub fn bound_based_on_below(&self, start: usize) -> Dc {
        let n = self.len();
        let mut out = Dc::undefined();
        let mut dir = RadialChange::Constant;
        let mut widths = 0.0;
        let mut heights = 0.0;
        let mut has_max = true;
        let mut i = start;
        while i < n {
            let s = &self.segments[i];
            let mut b = s.fully_bounded_bottom_radius();
            if i < n - 1 {
                b = b.intersect(&self.segments[i + 1].fully_bounded_top_radius(), EPS);
            }
            let rc = s.radial_change();
            let w = s.width();
            let turns = (dir == RadialChange::Increasing && rc == RadialChange::Decreasing)
                || (dir == RadialChange::Decreasing && rc == RadialChange::Increasing)
                || rc == RadialChange::Undefined;
            if turns {
                if has_max {
                    let mut t = s.fully_bounded_top_radius();
                    if start > 0 {
                        t = t.intersect(&self.segments[i - 1].fully_bounded_bottom_radius(), EPS);
                    }
                    if dir == RadialChange::Increasing {
                        if t.has_minimum_value() {
                            out = out.intersect(&Dc::minimum(t.minimum - heights), EPS);
                        }
                    } else if dir == RadialChange::Decreasing && t.has_maximum_value() {
                        out = out.intersect(&Dc::maximum(t.maximum + heights), EPS);
                    }
                }
                break;
            }
            if w.has_maximum_value() {
                heights += w.maximum;
            } else {
                has_max = false;
            }
            if rc != RadialChange::Constant {
                dir = rc;
            }
            match dir {
                RadialChange::Constant => out = out.intersect(&b, EPS),
                RadialChange::Decreasing | RadialChange::Increasing => {
                    if rc != RadialChange::Constant {
                        widths += if w.has_minimum_value() { MIN_WIDTH.max(w.minimum) } else { MIN_WIDTH };
                    }
                    if dir == RadialChange::Decreasing {
                        if b.has_minimum_value() {
                            out = out.intersect(&Dc::minimum(b.minimum + widths), EPS);
                        }
                    } else if b.has_maximum_value() {
                        out = out.intersect(&Dc::maximum(b.maximum - widths), EPS);
                    }
                }
                RadialChange::Undefined => {}
            }
            i += 1;
        }
        out
    }

    /// `calculateBoundedRadiiDimensions`: the radius at the top of every segment and at the
    /// bottom of the last, each bounded by the neighbouring segments above and below.
    #[must_use]
    pub fn calculate_bounded_radii_dimensions(&self) -> Vec<Dc> {
        let n = self.len();
        let mut out: Vec<Dc> = Vec::with_capacity(n + 1);
        for i in 0..n {
            let s = &self.segments[i];
            let mut t = s.fully_bounded_top_radius();
            if i > 0 {
                t = t.intersect(&self.segments[i - 1].fully_bounded_bottom_radius(), EPS);
            }
            let nominal = s.top_radius_nominal();
            let mut bound_below = i == 0;
            if i > 0 {
                let prev = out[i - 1];
                let a = &self.segments[i - 1];
                let rc = a.radial_change();
                let w = a.width();
                if rc == RadialChange::Constant {
                    out.push(prev);
                } else {
                    let x = w.intersect(&Dc::minimum(MIN_WIDTH), EPS);
                    if !x.is_valid() || rc == RadialChange::Undefined {
                        t = Dc::invalid();
                        out.push(Dc::invalid());
                    } else {
                        t = t.intersect(&Self::bound_based_on_above(&prev, rc, &w), EPS);
                        bound_below = true;
                    }
                }
            }
            if bound_below {
                t = t.intersect(&self.bound_based_on_below(i), EPS);
                if let Some(v) = nominal {
                    t.set_closest_possible_nominal_value(v);
                }
                out.push(t);
            }
            if i == n - 1 {
                let rc = s.radial_change();
                let w = s.width();
                let mut b = s.fully_bounded_bottom_radius();
                b = b.intersect(&Self::bound_based_on_above(&t, rc, &w), EPS);
                if let Some(v) = s.bottom_radius_nominal() {
                    b.set_closest_possible_nominal_value(v);
                }
                out.push(b);
            }
        }
        out
    }
}
