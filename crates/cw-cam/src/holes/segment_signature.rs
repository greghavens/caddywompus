//! Segment signatures (`SegmentSignature` and its kinds): one face of a hole, as recognised
//! from a model or as written in a hole template, with the checks that compare two of them.
//!
//! A segment found on a model carries its [`SegmentGeometry`]; a template segment does not.
//! When exactly one of two compared segments has geometry, the other one is the template and
//! its PMI or range values are checked against the found one.

// The original's negated comparisons are kept as written so NaN handling matches it exactly.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use std::collections::BTreeSet;

use cw_math::Vector3;

use super::dimension::DimensionConstraint as Dc;
use super::fillet::FilletData;
use super::pmi::{BadOptionalAccess, PmiDimension, PmiTolerance};
use super::segment::{
    ConeData, ConeDefinitionType, DimensionMatchingType, EPS_MM, FilletType, HoleFaceType,
    RadialChange, SegmentError, TemplateError, TopBottom, passes_length_check, stoul,
};
use super::thread::ThreadSignature;
use super::thread_data::ThreadData;
use super::torus::TorusData;
use crate::xml::Element;

/// A warning or error found while recognising a segment's faces (`WarningOrErrorType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GeometryIssue {
    /// The face is larger than the segment it belongs to (a warning).
    LargeFace = 0,
    /// The segment is split over several faces (a warning).
    SplitFace = 1,
    /// An end of the segment has an unknown type (an error).
    UnknownEndType = 2,
    /// A torus face has no torus data (an error).
    TorusWithoutData = 3,
}

/// The model geometry a recognised segment came from (`SegmentSignatureGeometry`).
#[derive(Debug, Clone, PartialEq)]
pub struct SegmentGeometry {
    /// The faces of the segment, as model face handles.
    pub faces: Vec<u64>,
    /// The hole axis direction at the segment.
    pub normal: Vector3,
    /// The thread the faces are modelled with.
    pub thread_data: Option<ThreadData>,
    pub issues: Vec<GeometryIssue>,
}

impl SegmentGeometry {
    fn has(&self, i: GeometryIssue) -> bool {
        self.issues.contains(&i)
    }

    /// `hasErrors`: an unknown end type or a torus without data.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.has(GeometryIssue::UnknownEndType) || self.has(GeometryIssue::TorusWithoutData)
    }

    /// `hasWarnings`: a large or split face.
    #[must_use]
    pub fn has_warnings(&self) -> bool {
        self.has(GeometryIssue::LargeFace) || self.has(GeometryIssue::SplitFace)
    }

    /// `threadDataEqual`: both without thread data, or both with equal data.
    #[must_use]
    pub fn thread_data_equal(&self, other: &Self) -> bool {
        self.thread_data == other.thread_data
    }

    /// `warningStateMatches`: both have the large-face warning or neither has; with
    /// `check_split`, the same for the split-face warning.
    #[must_use]
    pub fn warning_state_matches(&self, other: &Self, check_split: bool) -> bool {
        let large = self.has(GeometryIssue::LargeFace) == other.has(GeometryIssue::LargeFace);
        if !check_split {
            return large;
        }
        self.has(GeometryIssue::SplitFace) == other.has(GeometryIssue::SplitFace) && large
    }

    /// `reverseNormal`.
    pub fn reverse_normal(&mut self) {
        self.normal = Vector3::new(-self.normal.x, -self.normal.y, -self.normal.z);
    }
}

/// The options of a segment comparison (`SegmentMatchingOptions`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentMatchingOptions {
    /// Compare the operations that machine the segments.
    pub operations: bool,
    /// Compare the colours.
    pub color: bool,
    /// Compare value against value, as when neither segment is a template.
    pub symmetric: bool,
    /// Compare geometric values only: PMI values and notes take no part.
    pub geometry_only: bool,
    /// Compare the split-face warnings as well as the large-face ones.
    pub check_split_face: bool,
    pub tolerance: f64,
}

/// The operations that machine a segment (`SegmentSignatureOperations`), as operation ids.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SegmentOperations {
    pub operations: BTreeSet<i32>,
    pub top_operations: BTreeSet<i32>,
    pub bottom_operations: BTreeSet<i32>,
}

/// What every segment kind holds (`SegmentSignature`).
#[derive(Debug, Clone, PartialEq)]
pub struct SegmentBase {
    pub segment_id: u64,
    pub ops: SegmentOperations,
    pub face_type: HoleFaceType,
    pub geometry: Option<SegmentGeometry>,
    pub has_color: bool,
    pub color: u32,
    pub has_pmi_notes: bool,
    pub pmi_notes: String,
}

impl SegmentBase {
    #[must_use]
    pub fn new(segment_id: u64, face_type: HoleFaceType) -> Self {
        Self {
            segment_id,
            ops: SegmentOperations::default(),
            face_type,
            geometry: None,
            has_color: false,
            color: 0,
            has_pmi_notes: false,
            pmi_notes: String::new(),
        }
    }

    /// Reads the attributes every segment element has: from version 11 the `color` (which
    /// may not be negative), from version 17 the `pmiNotes`.
    pub fn read_xml(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        if version > 10
            && let Some(c) = e.get("color")
        {
            if c.contains('-') {
                return Err(TemplateError::AttributeNegative("color".into()));
            }
            self.color = stoul(c)?;
            self.has_color = true;
        }
        if version > 16
            && let Some(n) = e.get("pmiNotes")
        {
            self.pmi_notes = n.to_string();
            self.has_pmi_notes = true;
        }
        Ok(())
    }

    /// `hasSourceGeometry`.
    #[must_use]
    pub fn has_source_geometry(&self) -> bool {
        self.geometry.is_some()
    }

    /// `hasErrors`: the geometry has errors.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.geometry
            .as_ref()
            .is_some_and(SegmentGeometry::has_errors)
    }

    /// `hasOperations`.
    #[must_use]
    pub fn has_operations(&self) -> bool {
        !(self.ops.operations.is_empty()
            && self.ops.top_operations.is_empty()
            && self.ops.bottom_operations.is_empty())
    }

    /// The base errors: EmptyPmiNotes when notes are flagged but empty.
    fn errors(&self, out: &mut Vec<SegmentError>) {
        if self.has_pmi_notes && self.pmi_notes.is_empty() {
            out.push(SegmentError::EmptyPmiNotes);
        }
    }

    /// `checkColorHelper`: with geometry on both sides or neither, both colour states must
    /// agree; otherwise a template colour must equal the found one.
    fn check_color(&self, other: &Self) -> bool {
        if self.has_source_geometry() == other.has_source_geometry() {
            return self.has_color == other.has_color && self.color == other.color;
        }
        let template = if self.has_source_geometry() {
            other
        } else {
            self
        };
        !template.has_color || self.color == other.color
    }

    /// `checkPMINotesHelper`: with geometry on both sides or neither, both notes must agree;
    /// otherwise the template notes must occur within the notes found on the model.
    fn check_pmi_notes(&self, other: &Self) -> bool {
        if self.has_source_geometry() == other.has_source_geometry() {
            if self.has_pmi_notes != other.has_pmi_notes {
                return false;
            }
            return !self.has_pmi_notes || self.pmi_notes == other.pmi_notes;
        }
        let (found, template) = if self.has_source_geometry() {
            (self, other)
        } else {
            (other, self)
        };
        if !template.has_pmi_notes {
            return true;
        }
        found.has_pmi_notes && found.pmi_notes.contains(template.pmi_notes.as_str())
    }

    /// `reverseSegment`: reverses the normal and swaps the top and bottom operations.
    fn reverse(&mut self) {
        if let Some(g) = self.geometry.as_mut() {
            g.reverse_normal();
        }
        std::mem::swap(
            &mut self.ops.top_operations,
            &mut self.ops.bottom_operations,
        );
    }
}

/// The cylinder values of a segment (`CylinderSegmentSignature`).
#[derive(Debug, Clone, PartialEq)]
pub struct CylinderData {
    pub radius_matching: DimensionMatchingType,
    pub height_matching: DimensionMatchingType,
    pub thread_matching: DimensionMatchingType,
    pub radius: Dc,
    pub height: Dc,
    pub full_height: Dc,
    /// The thread depth; Custom means the full depth.
    pub thread_depth: Dc,
    pub thread: ThreadSignature,
    pub pmi_thread: ThreadSignature,
    pub pmi_diameter: PmiDimension,
    pub pmi_depth: PmiDimension,
    /// The PMI thread depth; a Custom dimension means through.
    pub pmi_thread_depth: PmiDimension,
    pub pmi_counterbore_radius: PmiDimension,
    pub pmi_depth_through: bool,
    pub has_pmi_thread_depth: bool,
}

impl Default for CylinderData {
    fn default() -> Self {
        Self {
            radius_matching: DimensionMatchingType::Geometry,
            height_matching: DimensionMatchingType::Geometry,
            thread_matching: DimensionMatchingType::Geometry,
            radius: Dc::undefined(),
            height: Dc::undefined(),
            full_height: Dc::undefined(),
            thread_depth: Dc::custom(),
            thread: ThreadSignature::default(),
            pmi_thread: ThreadSignature::default(),
            pmi_diameter: PmiDimension::default(),
            pmi_depth: PmiDimension::default(),
            pmi_thread_depth: PmiDimension::default(),
            pmi_counterbore_radius: PmiDimension::new(Dc::invalid(), PmiTolerance::empty()),
            pmi_depth_through: false,
            has_pmi_thread_depth: false,
        }
    }
}

/// The custom name of a full-depth thread depth.
const FULL_DEPTH: &str = "fullDepth";
/// The custom name of a through PMI thread depth.
const THROUGH: &str = "through";

impl CylinderData {
    /// `isThreaded`: the geometric thread when threads match by geometry, else the PMI one.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        if self.thread_matching == DimensionMatchingType::Geometry {
            self.thread.is_threaded
        } else {
            self.pmi_thread.is_threaded
        }
    }

    /// `hasThreadDepth`: threaded and, for PMI threads, given a PMI thread depth.
    #[must_use]
    pub fn has_thread_depth(&self) -> bool {
        if self.thread_matching == DimensionMatchingType::Geometry {
            return self.is_threaded();
        }
        self.is_threaded() && self.has_pmi_thread_depth
    }

    /// `getPMIDepthIsThrough`.
    #[must_use]
    pub fn pmi_depth_is_through(&self) -> bool {
        self.height_matching == DimensionMatchingType::Pmi && self.pmi_depth_through
    }

    fn read_xml(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        if version > 10 {
            for c in &e.children {
                match c.name.as_str() {
                    "radius" => self.radius = Dc::from_xml(c, "")?,
                    "height" => self.height = Dc::from_xml(c, "")?,
                    "threadData" if version > 13 => self.thread = ThreadSignature::from_xml(c)?,
                    "fullHeight" if version > 15 => self.full_height = Dc::from_xml(c, "")?,
                    "pmiThreadData" if version > 17 => {
                        self.pmi_thread = ThreadSignature::from_xml(c)?;
                    }
                    "pmiDiameter" => {
                        self.pmi_diameter = PmiDimension::from_xml(c, version, "")?;
                        if version == 17 {
                            self.radius_matching = DimensionMatchingType::Pmi;
                        }
                    }
                    "pmiDepth" => self.pmi_depth = PmiDimension::from_xml(c, version, "")?,
                    "threadDepth" => self.thread_depth = Dc::from_xml(c, FULL_DEPTH)?,
                    "pmiThreadDepth" => {
                        self.pmi_thread_depth = PmiDimension::from_xml(c, version, THROUGH)?;
                        self.has_pmi_thread_depth = true;
                    }
                    _ => {}
                }
            }
        }
        if version > 17 {
            if let Some(v) = e.get("radiusMatchingType") {
                self.radius_matching = DimensionMatchingType::from_name(v, "radiusMatchingType")?;
            }
            if let Some(v) = e.get("heightMatchingType") {
                self.height_matching = DimensionMatchingType::from_name(v, "heightMatchingType")?;
            }
            if let Some(v) = e.get("pmiDepthThrough") {
                self.pmi_depth_through = v == "True";
            }
            if let Some(v) = e.get("threadMatchingType") {
                self.thread_matching = DimensionMatchingType::from_name(v, "threadMatchingType")?;
            }
        }
        Ok(())
    }

    fn write_xml(&self, mut e: Element, version: i32) -> Result<Element, BadOptionalAccess> {
        use DimensionMatchingType::{Geometry, Pmi};
        if version > 10 {
            e = e
                .child(self.radius.to_xml("radius", ""))
                .child(self.height.to_xml("height", ""));
        }
        if version > 13 && self.thread_matching == Geometry && self.thread.is_threaded {
            e = e.child(self.thread.to_xml("threadData", false));
        }
        if version > 15 {
            e = e.child(self.full_height.to_xml("fullHeight", ""));
        }
        if version > 17 {
            e.set_attr("radiusMatchingType", self.radius_matching.as_str());
            if self.radius_matching == Pmi {
                e = e.child(self.pmi_diameter.to_xml("pmiDiameter", "")?);
            }
            e.set_attr("heightMatchingType", self.height_matching.as_str());
            if self.height_matching == Pmi {
                e.set_attr(
                    "pmiDepthThrough",
                    if self.pmi_depth_through {
                        "True"
                    } else {
                        "False"
                    },
                );
                if !self.pmi_depth_through {
                    e = e.child(self.pmi_depth.to_xml("pmiDepth", "")?);
                }
            }
            e.set_attr("threadMatchingType", self.thread_matching.as_str());
            if self.thread_matching == Geometry && self.thread.is_threaded {
                e = e.child(self.thread_depth.to_xml("threadDepth", FULL_DEPTH));
            }
            if self.thread_matching == Pmi && self.pmi_thread.is_threaded {
                e = e.child(self.pmi_thread.to_xml("pmiThreadData", true));
                if self.has_thread_depth() {
                    e = e.child(self.pmi_thread_depth.to_xml("pmiThreadDepth", THROUGH)?);
                }
            }
        }
        Ok(e)
    }

    fn errors(&self, out: &mut Vec<SegmentError>) {
        use DimensionMatchingType::{Geometry, Pmi};
        let len_ok = |d: &Dc| d.is_valid() && passes_length_check(d);
        if self.radius_matching == Geometry && !len_ok(&self.radius) {
            out.push(SegmentError::CylinderRadius);
        }
        if self.height_matching == Geometry
            && !(self.height.is_valid()
                && len_ok(&self.full_height)
                && passes_length_check(&self.height))
        {
            out.push(SegmentError::Height);
        }
        if self.thread_matching == Geometry && !self.thread.is_valid() {
            out.push(SegmentError::Thread);
        }
        if self.thread_matching == Pmi && !self.pmi_thread.is_valid() {
            out.push(SegmentError::PmiThread);
        }
        if self.radius_matching == Pmi {
            if !len_ok(&self.pmi_diameter.dimension) {
                out.push(SegmentError::PmiDiameter);
            }
            if !self.pmi_diameter.is_tolerance_valid() {
                out.push(SegmentError::PmiDiameterTolerance);
            }
        }
        if self.height_matching == Pmi && !self.pmi_depth_through {
            if !len_ok(&self.pmi_depth.dimension) {
                out.push(SegmentError::PmiHeight);
            }
            if !self.pmi_depth.is_tolerance_valid() {
                out.push(SegmentError::PmiHeightTolerance);
            }
        }
        if self.thread_matching == Geometry && self.is_threaded() && !len_ok(&self.thread_depth) {
            out.push(SegmentError::ThreadDepth);
        }
        if self.thread_matching == Pmi && self.is_threaded() && self.has_thread_depth() {
            if !len_ok(&self.pmi_thread_depth.dimension) {
                out.push(SegmentError::PmiThreadDepth);
            }
            if !self.pmi_thread_depth.is_tolerance_valid() {
                out.push(SegmentError::PmiThreadDepthTolerance);
            }
        }
    }

    /// `propertiesUsingRanges`: how many of the radius, height and thread depth are ranges.
    fn properties_using_ranges(&self) -> u64 {
        use DimensionMatchingType::{Geometry, Pmi};
        let mut n = 0;
        let radius = match self.radius_matching {
            Geometry => self.radius.is_range_like(),
            Pmi => self.pmi_diameter.dimension.is_range_like(),
        };
        n += u64::from(radius);
        let height = match self.height_matching {
            Geometry => self.full_height.is_range_like(),
            Pmi => self.pmi_depth.dimension.is_range_like(),
        };
        n += u64::from(height);
        let depth = self.has_thread_depth()
            && match self.thread_matching {
                Geometry => self.thread_depth.is_range_like(),
                Pmi => self.pmi_thread_depth.dimension.is_range_like(),
            };
        n += u64::from(depth);
        n
    }

    fn is_equal(&self, o: &Self) -> Result<bool, BadOptionalAccess> {
        use DimensionMatchingType::Pmi;
        if self.radius_matching != o.radius_matching {
            return Ok(false);
        }
        if self.radius_matching == Pmi && !self.pmi_diameter.is_equal(&o.pmi_diameter, EPS_MM)? {
            return Ok(false);
        }
        if self.height_matching != o.height_matching {
            return Ok(false);
        }
        if self.height_matching == Pmi {
            let other_through = o.pmi_depth_is_through();
            if self.pmi_depth_through != other_through {
                return Ok(false);
            }
            if !self.pmi_depth_through && !self.pmi_depth.is_equal(&o.pmi_depth, EPS_MM)? {
                return Ok(false);
            }
        }
        if self.thread_matching != o.thread_matching {
            return Ok(false);
        }
        if self.thread_matching != Pmi {
            return Ok(true);
        }
        let ok = self.pmi_thread.is_equal(&o.pmi_thread, EPS_MM)
            && self.has_thread_depth() == o.has_thread_depth();
        if !self.has_thread_depth() {
            return Ok(ok);
        }
        Ok(ok
            && self
                .pmi_thread_depth
                .is_equal(&o.pmi_thread_depth, EPS_MM)?)
    }
}

/// The kind of a segment, with the values it adds to the base.
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum SegmentKind {
    Cylinder(CylinderData),
    /// A plane across the hole axis between two radii.
    Flat(TopBottom),
    Cone(ConeData),
    /// A cone that rounds off a neighbouring step; `upper` when it sits on the top edge.
    Chamfer {
        cone: ConeData,
        upper: bool,
    },
    /// A ring face around the axis.
    Torus(TorusData),
    /// A quarter-round torus that rounds off a neighbouring step.
    Fillet(FilletData),
}

/// One segment of a hole signature.
#[derive(Debug, Clone, PartialEq)]
pub struct SegmentSignature {
    pub base: SegmentBase,
    pub kind: SegmentKind,
}

impl SegmentSignature {
    /// A cylinder segment with default values.
    #[must_use]
    pub fn cylinder(segment_id: u64) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Cylinder),
            kind: SegmentKind::Cylinder(CylinderData::default()),
        }
    }

    /// A flat segment with Undefined radii.
    #[must_use]
    pub fn flat(segment_id: u64) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Flat),
            kind: SegmentKind::Flat(TopBottom::default()),
        }
    }

    /// A cone segment with default values.
    #[must_use]
    pub fn cone(segment_id: u64) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Cone),
            kind: SegmentKind::Cone(ConeData::default()),
        }
    }

    /// A chamfer segment with default values.
    #[must_use]
    pub fn chamfer(segment_id: u64, upper: bool) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Cone),
            kind: SegmentKind::Chamfer {
                cone: ConeData::default(),
                upper,
            },
        }
    }

    /// A torus segment with default values.
    #[must_use]
    pub fn torus(segment_id: u64) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Torus),
            kind: SegmentKind::Torus(TorusData::new()),
        }
    }

    /// A fillet segment with default values.
    #[must_use]
    pub fn fillet(segment_id: u64, upper: bool) -> Self {
        Self {
            base: SegmentBase::new(segment_id, HoleFaceType::Torus),
            kind: SegmentKind::Fillet(FilletData::new(upper)),
        }
    }

    /// Reads a torus segment element written by template `version`.
    pub fn torus_from_xml(
        segment_id: u64,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut base = SegmentBase::new(segment_id, HoleFaceType::Torus);
        base.read_xml(e, version)?;
        let mut t = TorusData::default();
        t.read_xml(e, version)?;
        Ok(Self {
            base,
            kind: SegmentKind::Torus(t),
        })
    }

    /// Reads a fillet segment element written by template `version`.
    pub fn fillet_from_xml(
        segment_id: u64,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut base = SegmentBase::new(segment_id, HoleFaceType::Torus);
        base.read_xml(e, version)?;
        Ok(Self {
            base,
            kind: SegmentKind::Fillet(FilletData::from_xml(e, version)?),
        })
    }

    /// The torus values of a torus or fillet.
    #[must_use]
    pub fn torus_data(&self) -> Option<&TorusData> {
        match &self.kind {
            SegmentKind::Torus(t) => Some(t),
            SegmentKind::Fillet(f) => Some(&f.torus),
            _ => None,
        }
    }

    /// The fillet values of a fillet.
    #[must_use]
    pub fn fillet_data(&self) -> Option<&FilletData> {
        match &self.kind {
            SegmentKind::Fillet(f) => Some(f),
            _ => None,
        }
    }

    /// `getMinorRadius` as the segment answers it: a fillet gives its fillet radius.
    #[must_use]
    pub fn minor_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Torus(t) => t.minor,
            SegmentKind::Fillet(f) => f.fillet_radius(),
            _ => Dc::undefined(),
        }
    }

    /// Reads a cylinder segment element written by template `version`.
    pub fn cylinder_from_xml(
        segment_id: u64,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut s = Self::cylinder(segment_id);
        s.base.read_xml(e, version)?;
        if let SegmentKind::Cylinder(c) = &mut s.kind {
            c.read_xml(e, version)?;
        }
        Ok(s)
    }

    /// Reads a flat segment element written by template `version`.
    pub fn flat_from_xml(
        segment_id: u64,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut s = Self::flat(segment_id);
        s.base.read_xml(e, version)?;
        if let SegmentKind::Flat(r) = &mut s.kind {
            r.read_xml(e, version)?;
        }
        Ok(s)
    }

    /// Reads a cone segment element written by template `version`.
    pub fn cone_from_xml(
        segment_id: u64,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut s = Self::cone(segment_id);
        s.read_cone_xml(e, version)?;
        Ok(s)
    }

    /// Reads a chamfer segment element written by template `version`.
    pub fn chamfer_from_xml(
        segment_id: u64,
        upper: bool,
        e: &Element,
        version: i32,
    ) -> Result<Self, TemplateError> {
        let mut s = Self::chamfer(segment_id, upper);
        s.read_cone_xml(e, version)?;
        Ok(s)
    }

    /// The cone constructor from XML: the radii, then from version 11 the height, half
    /// angle and definition (after which the derived value is worked out), then from
    /// version 19 the PMI values.
    fn read_cone_xml(&mut self, e: &Element, version: i32) -> Result<(), TemplateError> {
        self.base.read_xml(e, version)?;
        self.cone_data_mut().radii.read_xml(e, version)?;
        if version > 10 {
            let c = self.cone_data_mut();
            for ch in &e.children {
                match ch.name.as_str() {
                    "height" => c.height = Dc::from_xml(ch, "")?,
                    "halfAngle" => c.half_angle = Dc::from_xml(ch, "")?,
                    _ => {}
                }
            }
            if let Some(d) = e.get("definitionType") {
                c.definition = ConeDefinitionType::from_name(d)?;
            }
            let valid = self.is_valid();
            self.cone_data_mut().compute_dependent_value(valid);
        }
        if version > 18 {
            let c = self.cone_data_mut();
            for ch in &e.children {
                match ch.name.as_str() {
                    "pmiTopDiameter" => {
                        c.pmi_top_diameter = PmiDimension::from_xml(ch, version, "")?
                    }
                    "pmiConeAngle" => c.pmi_cone_angle = Dc::from_xml(ch, "")?,
                    _ => {}
                }
            }
            if let Some(m) = e.get("matchingType") {
                c.matching = DimensionMatchingType::from_name(m, "matchingType")?;
            }
            if let Some(a) = e.get("hasAngle") {
                c.has_angle = a == "True";
            }
        }
        Ok(())
    }

    fn cone_data_mut(&mut self) -> &mut ConeData {
        match &mut self.kind {
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => c,
            _ => unreachable!("cone_data_mut on a segment that is not a cone"),
        }
    }

    /// `FlatSegmentSignature(id, above, below, radialChange)`: a flat from the bottom radius
    /// of the segment above to the top radius of the one below. Its radial change follows
    /// the radii when both have nominals that differ, else it is `rc` (kept as inferred when
    /// `FlatSegmentSignature(id, above)`: a flat closing the hole under `above`, from its
    /// bottom radius in to 0, narrowing.
    #[must_use]
    pub fn flat_under(segment_id: u64, above: &Self) -> Self {
        let mut s = Self::flat(segment_id);
        s.set_top_radius(&above.bottom_radius());
        s.set_bottom_radius(&Dc::exact(0.0));
        if let SegmentKind::Flat(r) = &mut s.kind {
            r.radial_change = RadialChange::Decreasing;
        }
        s
    }

    /// the nominals are equal).
    #[must_use]
    pub fn flat_between(segment_id: u64, above: &Self, below: &Self, rc: RadialChange) -> Self {
        let mut s = Self::flat(segment_id);
        let (t, b) = (above.bottom_radius(), below.top_radius());
        s.set_top_radius(&t);
        s.set_bottom_radius(&b);
        let rc = if t.has_nominal_value() && b.has_nominal_value() {
            let (tv, bv) = (t.exact_or_nominal_value(), b.exact_or_nominal_value());
            if tv > bv {
                Some(RadialChange::Decreasing)
            } else if bv > tv {
                Some(RadialChange::Increasing)
            } else {
                None
            }
        } else {
            Some(rc)
        };
        if let (Some(rc), SegmentKind::Flat(r)) = (rc, &mut s.kind) {
            r.radial_change = rc;
        }
        s
    }

    /// `ConeSegmentSignature::inferRadialChange`: the base inference, keeping a known change
    /// when the radii come out equal.
    fn cone_infer_radial_change(c: &mut ConeData) {
        let old = c.radii.radial_change;
        c.radii.infer_radial_change();
        if c.radii.radial_change == RadialChange::Constant && old != RadialChange::Undefined {
            c.radii.radial_change = old;
        }
    }

    /// The plain cone `setTopRadius`/`setBottomRadius`: store, infer the change, then work out
    /// the derived value.
    fn cone_set_radius(&mut self, top: bool, p: &Dc) {
        {
            let c = self.cone_data_mut();
            if top {
                c.radii.top = *p;
            } else {
                c.radii.bottom = *p;
            }
            Self::cone_infer_radial_change(c);
        }
        let valid = self.is_valid();
        self.cone_data_mut().compute_dependent_value(valid);
    }

    /// `setTopRadius` (virtual): flats and cones store it and infer their change; a chamfer
    /// moves its bottom radius by its width; a fillet follows its own rule. Cylinders and
    /// tori have no such setter and are left alone.
    pub fn set_top_radius(&mut self, p: &Dc) {
        match &mut self.kind {
            SegmentKind::Flat(r) => {
                r.top = *p;
                r.infer_radial_change();
            }
            SegmentKind::Cone(_) => self.cone_set_radius(true, p),
            SegmentKind::Chamfer { .. } => {
                let expanding = self.is_expanding();
                self.cone_set_radius(true, p);
                let h = self.height();
                let b = if expanding { p.add(&h) } else { p.subtract(&h) };
                self.cone_set_radius(false, &b);
            }
            SegmentKind::Fillet(f) => f.set_top_radius(p),
            SegmentKind::Cylinder(_) | SegmentKind::Torus(_) => {}
        }
    }

    /// `setBottomRadius` (virtual), the mirror of [`Self::set_top_radius`].
    pub fn set_bottom_radius(&mut self, p: &Dc) {
        match &mut self.kind {
            SegmentKind::Flat(r) => {
                r.bottom = *p;
                r.infer_radial_change();
            }
            SegmentKind::Cone(_) => self.cone_set_radius(false, p),
            SegmentKind::Chamfer { .. } => {
                let contracting = self.is_contracting();
                self.cone_set_radius(false, p);
                let h = self.height();
                let t = if contracting {
                    p.add(&h)
                } else {
                    p.subtract(&h)
                };
                self.cone_set_radius(true, &t);
            }
            SegmentKind::Fillet(f) => f.set_bottom_radius(p),
            SegmentKind::Cylinder(_) | SegmentKind::Torus(_) => {}
        }
    }

    /// `setIsExpanding`: flats and cones take Increasing or Decreasing; a chamfer that
    /// changes direction moves its far radius by its width; a fillet follows its own rule.
    pub fn set_is_expanding(&mut self, expanding: bool) {
        let rc = if expanding {
            RadialChange::Increasing
        } else {
            RadialChange::Decreasing
        };
        match &mut self.kind {
            SegmentKind::Flat(r) => r.radial_change = rc,
            SegmentKind::Cone(c) => c.radii.radial_change = rc,
            SegmentKind::Chamfer { .. } => {
                let old = self.radial_change();
                let h = self.height();
                self.cone_data_mut().radii.radial_change = rc;
                if expanding == (old == RadialChange::Increasing) {
                    return;
                }
                match self.fillet_type() {
                    FilletType::Upper => {
                        let b = self.bottom_radius();
                        let t = if expanding { b.subtract(&h) } else { b.add(&h) };
                        self.cone_set_radius(true, &t);
                    }
                    FilletType::Lower => {
                        let t = self.top_radius();
                        let b = if expanding { t.add(&h) } else { t.subtract(&h) };
                        self.cone_set_radius(false, &b);
                    }
                    FilletType::None => {}
                }
            }
            SegmentKind::Fillet(f) => f.set_is_expanding(expanding),
            SegmentKind::Cylinder(_) | SegmentKind::Torus(_) => {}
        }
    }

    /// `isUpperFillet`: a fillet or chamfer on the top edge.
    #[must_use]
    pub fn is_upper_fillet(&self) -> bool {
        self.fillet_type() == FilletType::Upper
    }

    /// `isLowerFillet`: a fillet or chamfer on the bottom edge.
    #[must_use]
    pub fn is_lower_fillet(&self) -> bool {
        self.fillet_type() == FilletType::Lower
    }

    /// `clearSourceGeometry`.
    pub fn clear_source_geometry(&mut self) {
        self.base.geometry = None;
    }

    /// The cylinder values of a cylinder.
    #[must_use]
    pub fn cylinder_data(&self) -> Option<&CylinderData> {
        match &self.kind {
            SegmentKind::Cylinder(c) => Some(c),
            _ => None,
        }
    }

    /// The cylinder values of a cylinder, for editing.
    pub fn cylinder_data_mut(&mut self) -> Option<&mut CylinderData> {
        match &mut self.kind {
            SegmentKind::Cylinder(c) => Some(c),
            _ => None,
        }
    }

    /// The cone values of a cone or chamfer.
    #[must_use]
    pub fn cone_data(&self) -> Option<&ConeData> {
        match &self.kind {
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => Some(c),
            _ => None,
        }
    }

    /// The cone values of a cone or chamfer, for editing.
    pub fn cone_values_mut(&mut self) -> Option<&mut ConeData> {
        match &mut self.kind {
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => Some(c),
            _ => None,
        }
    }

    /// The top/bottom radii of a flat, cone or chamfer.
    #[must_use]
    pub fn top_bottom(&self) -> Option<&TopBottom> {
        match &self.kind {
            SegmentKind::Flat(r) => Some(r),
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => Some(&c.radii),
            SegmentKind::Cylinder(_) | SegmentKind::Torus(_) | SegmentKind::Fillet(_) => None,
        }
    }

    /// `getFilletType`.
    #[must_use]
    pub fn fillet_type(&self) -> FilletType {
        match &self.kind {
            SegmentKind::Chamfer { upper, .. } => {
                if *upper {
                    FilletType::Upper
                } else {
                    FilletType::Lower
                }
            }
            SegmentKind::Fillet(f) => f.fillet_type(),
            _ => FilletType::None,
        }
    }

    /// `getRadialChange`.
    #[must_use]
    pub fn radial_change(&self) -> RadialChange {
        if let Some(t) = self.torus_data() {
            return t.radial_change;
        }
        match self.top_bottom() {
            Some(r) => r.radial_change,
            None => RadialChange::Constant,
        }
    }

    /// Whether the radius may change along the segment (`ChangingRadiusSegmentSignature`).
    fn is_changing_radius(&self) -> bool {
        !matches!(self.kind, SegmentKind::Cylinder(_))
    }

    /// `isExpanding`.
    #[must_use]
    pub fn is_expanding(&self) -> bool {
        self.is_changing_radius() && self.radial_change() == RadialChange::Increasing
    }

    /// `isContracting`.
    #[must_use]
    pub fn is_contracting(&self) -> bool {
        self.is_changing_radius() && self.radial_change() == RadialChange::Decreasing
    }

    /// Whether the segment is shown as a step of the hole (a flat is not).
    #[must_use]
    pub fn is_display_segment(&self) -> bool {
        !matches!(self.kind, SegmentKind::Flat(_))
    }

    /// `canSimpleDrill`: a cylinder, or a radius step that does not widen downwards; never a
    /// torus or fillet.
    #[must_use]
    pub fn can_simple_drill(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(_) => true,
            SegmentKind::Torus(_) | SegmentKind::Fillet(_) => false,
            _ => !self.is_expanding(),
        }
    }

    /// `isThreaded`.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.is_threaded(),
            _ => false,
        }
    }

    /// `getThreadSignature`: the geometric thread of a cylinder, else an unthreaded one.
    #[must_use]
    pub fn thread_signature(&self) -> ThreadSignature {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.thread.clone(),
            _ => ThreadSignature::default(),
        }
    }

    /// `getTopRadius`.
    #[must_use]
    pub fn top_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(c) => {
                if c.radius_matching != DimensionMatchingType::Geometry
                    && !self.base.has_source_geometry()
                {
                    Dc::undefined()
                } else {
                    c.radius
                }
            }
            SegmentKind::Torus(t) => t.top_radius(&t.minor),
            SegmentKind::Fillet(f) => f.top,
            _ => self.top_bottom().map_or_else(Dc::undefined, |r| r.top),
        }
    }

    /// `getBottomRadius`.
    #[must_use]
    pub fn bottom_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius(),
            SegmentKind::Torus(t) => t.bottom_radius(&t.minor),
            SegmentKind::Fillet(f) => f.bottom,
            _ => self.top_bottom().map_or_else(Dc::undefined, |r| r.bottom),
        }
    }

    /// `getFullyBoundedTopRadius`. A chamfer also bounds it by the bottom radius and its
    /// width.
    #[must_use]
    pub fn fully_bounded_top_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius().intersect(&Dc::minimum(2e-5), EPS_MM),
            SegmentKind::Flat(r) | SegmentKind::Cone(ConeData { radii: r, .. }) => {
                r.fully_bounded_top()
            }
            SegmentKind::Chamfer { cone, .. } => {
                let (top, bottom) = (
                    cone.radii.fully_bounded_top(),
                    cone.radii.fully_bounded_bottom(),
                );
                let other = if self.is_expanding() {
                    bottom.subtract(&cone.height)
                } else {
                    bottom.add(&cone.height)
                };
                top.intersect(&other, EPS_MM)
            }
            SegmentKind::Torus(t) => t.fully_bounded_top_radius(),
            SegmentKind::Fillet(f) => f.fully_bounded_top_radius(),
        }
    }

    /// `getFullyBoundedBottomRadius`.
    #[must_use]
    pub fn fully_bounded_bottom_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.fully_bounded_top_radius(),
            SegmentKind::Flat(r) | SegmentKind::Cone(ConeData { radii: r, .. }) => {
                r.fully_bounded_bottom()
            }
            SegmentKind::Chamfer { cone, .. } => {
                let (top, bottom) = (
                    cone.radii.fully_bounded_top(),
                    cone.radii.fully_bounded_bottom(),
                );
                let other = if self.is_contracting() {
                    top.subtract(&cone.height)
                } else {
                    top.add(&cone.height)
                };
                bottom.intersect(&other, EPS_MM)
            }
            SegmentKind::Torus(t) => t.fully_bounded_bottom_radius(),
            SegmentKind::Fillet(f) => f.fully_bounded_bottom_radius(),
        }
    }

    /// `getTopRadiusNominal`: for a template that matches by PMI, half the PMI diameter.
    #[must_use]
    pub fn top_radius_nominal(&self) -> Option<f64> {
        if !self.base.has_source_geometry() {
            match &self.kind {
                SegmentKind::Cylinder(c) if c.radius_matching == DimensionMatchingType::Pmi => {
                    let d = &c.pmi_diameter.dimension;
                    return d
                        .has_nominal_value()
                        .then(|| d.exact_or_nominal_value() * 0.5);
                }
                SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. }
                    if c.matching == DimensionMatchingType::Pmi =>
                {
                    let d = &c.pmi_top_diameter.dimension;
                    return d.has_nominal_value().then_some(d.nominal * 0.5);
                }
                _ => {}
            }
        }
        let t = self.top_radius();
        t.has_nominal_value().then(|| t.exact_or_nominal_value())
    }

    /// `getBottomRadiusNominal`: none for a cone template that matches by PMI.
    #[must_use]
    pub fn bottom_radius_nominal(&self) -> Option<f64> {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius_nominal(),
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. }
                if c.matching == DimensionMatchingType::Pmi && !self.base.has_source_geometry() =>
            {
                None
            }
            _ => {
                let b = self.bottom_radius();
                b.has_nominal_value().then(|| b.exact_or_nominal_value())
            }
        }
    }

    /// `getMinRadius`.
    #[must_use]
    pub fn min_radius(&self) -> Dc {
        if let Some(t) = self.torus_data() {
            return t.min_radius(&self.minor_radius());
        }
        match self.top_bottom() {
            Some(r) => r.min_radius(),
            None => self.top_radius(),
        }
    }

    /// `getMaxRadius`.
    #[must_use]
    pub fn max_radius(&self) -> Dc {
        if let Some(t) = self.torus_data() {
            return t.max_radius(&self.minor_radius());
        }
        match self.top_bottom() {
            Some(r) => r.max_radius(),
            None => self.top_radius(),
        }
    }

    /// `getHeight`: a flat has none.
    #[must_use]
    pub fn height(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.height,
            SegmentKind::Flat(_) => Dc::exact(0.0),
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => c.height,
            SegmentKind::Torus(t) => t.height(&t.minor),
            SegmentKind::Fillet(f) => f.torus.height(&f.fillet_radius()),
        }
    }

    /// `getWidth`: the radius step over the segment, at least zero; zero when the radius is
    /// constant. A chamfer's width is its height; a torus works its width out.
    #[must_use]
    pub fn width(&self) -> Dc {
        if let SegmentKind::Chamfer { cone, .. } = &self.kind {
            return cone.height;
        }
        if let Some(t) = self.torus_data() {
            return t.width(&self.minor_radius());
        }
        if self.is_expanding() {
            return self
                .bottom_radius()
                .subtract(&self.top_radius())
                .intersect(&Dc::minimum(0.0), EPS_MM);
        }
        if self.is_contracting() {
            return self
                .top_radius()
                .subtract(&self.bottom_radius())
                .intersect(&Dc::minimum(0.0), EPS_MM);
        }
        Dc::exact(0.0)
    }

    /// `reverseSegment`.
    pub fn reverse(&mut self) {
        self.base.reverse();
        match &mut self.kind {
            SegmentKind::Cylinder(_) => {}
            SegmentKind::Flat(r) | SegmentKind::Cone(ConeData { radii: r, .. }) => r.reverse(),
            SegmentKind::Chamfer { cone, upper } => {
                cone.radii.reverse();
                *upper = !*upper;
            }
            SegmentKind::Torus(t) => t.reverse(),
            SegmentKind::Fillet(f) => f.reverse(),
        }
    }

    /// `isFullyDefined`.
    #[must_use]
    pub fn is_fully_defined(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(c) => !c.radius.is_undefined() && !c.height.is_undefined(),
            SegmentKind::Flat(r) => r.is_fully_defined(),
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => {
                c.radii.is_fully_defined() && !c.height.is_undefined()
            }
            SegmentKind::Torus(t) => t.is_fully_defined(&self.top_radius(), &self.bottom_radius()),
            SegmentKind::Fillet(f) => f
                .torus
                .is_fully_defined(&self.top_radius(), &self.bottom_radius()),
        }
    }

    /// `propertiesUsingRanges`.
    #[must_use]
    pub fn properties_using_ranges(&self) -> u64 {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.properties_using_ranges(),
            SegmentKind::Flat(_) => 0,
            SegmentKind::Cone(c) => cone_properties_using_ranges(c),
            SegmentKind::Chamfer { cone, .. } => u64::from(cone.height.is_range_like()),
            SegmentKind::Torus(t) => t.properties_using_ranges(),
            SegmentKind::Fillet(f) => f.properties_using_ranges(),
        }
    }

    /// `segmentErrors`.
    #[must_use]
    pub fn segment_errors(&self) -> Vec<SegmentError> {
        let mut out = Vec::new();
        self.base.errors(&mut out);
        match &self.kind {
            SegmentKind::Cylinder(c) => c.errors(&mut out),
            SegmentKind::Flat(r) => r.errors(&mut out),
            SegmentKind::Cone(c) => cone_errors(c, &mut out),
            SegmentKind::Chamfer { cone, .. } => {
                cone_errors(cone, &mut out);
                if !self.is_chamfer_construction_valid() {
                    out.push(SegmentError::ChamferConstruction);
                }
            }
            SegmentKind::Torus(t) => t.errors(&mut out),
            SegmentKind::Fillet(f) => {
                f.torus.errors(&mut out);
                if !f.is_construction_valid() {
                    out.push(SegmentError::FilletConstruction);
                }
            }
        }
        out
    }

    /// `isChamferConstructionValid`: the radii differ by the width, in the direction the
    /// chamfer changes, and the width is not zero.
    #[must_use]
    pub fn is_chamfer_construction_valid(&self) -> bool {
        let upper = self.fillet_type() == FilletType::Upper;
        let lower = self.fillet_type() == FilletType::Lower;
        if upper == lower {
            return false;
        }
        let h = self.height();
        if h.has_nominal_value() {
            let v = h.exact_or_nominal_value();
            if -EPS_MM < v && v < EPS_MM {
                return false;
            }
        }
        let (top, bottom) = (self.top_radius(), self.bottom_radius());
        if self.is_expanding() {
            if upper {
                top.is_equal(&bottom.subtract(&h), EPS_MM)
            } else {
                bottom.is_equal(&top.add(&h), EPS_MM)
            }
        } else if self.is_contracting() {
            if upper {
                top.is_equal(&bottom.add(&h), EPS_MM)
            } else {
                bottom.is_equal(&top.subtract(&h), EPS_MM)
            }
        } else {
            false
        }
    }

    /// `isValid`: no errors and a supported face type.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.segment_errors().is_empty() && self.base.face_type != HoleFaceType::Unsupported
    }

    /// `getTypeForDisplay`.
    #[must_use]
    pub fn type_for_display(&self) -> &'static str {
        match self.base.face_type {
            HoleFaceType::Unsupported => "Unknown",
            HoleFaceType::Cylinder => "Cylinder",
            HoleFaceType::Cone => {
                if self.is_expanding() {
                    "Reverse Cone"
                } else {
                    "Cone"
                }
            }
            HoleFaceType::Flat => {
                if self.is_expanding() {
                    "Reverse Flat"
                } else {
                    "Flat"
                }
            }
            HoleFaceType::Torus => "Torus",
        }
    }

    /// `isFillet`.
    #[must_use]
    pub fn is_fillet(&self) -> bool {
        matches!(self.fillet_type(), FilletType::Upper | FilletType::Lower)
    }

    /// `isPrimarySegment`: neither a fillet nor a flat.
    #[must_use]
    pub fn is_primary_segment(&self) -> bool {
        !self.is_fillet() && self.base.face_type != HoleFaceType::Flat
    }

    /// The base `isEqual`: face, fillet type, radial change, height, radii, colour, thread
    /// and notes flag.
    fn base_is_equal(&self, o: &Self) -> bool {
        self.base.face_type == o.base.face_type
            && self.fillet_type() == o.fillet_type()
            && self.radial_change() == o.radial_change()
            && self.height().is_equal(&o.height(), EPS_MM)
            && self.top_radius().is_equal(&o.top_radius(), EPS_MM)
            && self.bottom_radius().is_equal(&o.bottom_radius(), EPS_MM)
            && self.base.has_color == o.base.has_color
            && self.base.color == o.base.color
            && self.is_threaded() == o.is_threaded()
            && self
                .thread_signature()
                .is_equal(&o.thread_signature(), EPS_MM)
            && self.base.has_pmi_notes == o.base.has_pmi_notes
    }

    /// `isEqual`.
    pub fn is_equal(&self, o: &Self) -> Result<bool, BadOptionalAccess> {
        if !self.base_is_equal(o) {
            return Ok(false);
        }
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => a.is_equal(b),
            (SegmentKind::Torus(_) | SegmentKind::Fillet(_), _) => {
                let (Some(a), Some(b)) = (self.torus_data(), o.torus_data()) else {
                    return Ok(false);
                };
                if !a.is_equal(&self.minor_radius(), b) {
                    return Ok(false);
                }
                match (self.fillet_data(), o.fillet_data()) {
                    (Some(f), Some(g)) => f.is_equal(g),
                    (Some(_), None) => Ok(false),
                    _ => Ok(true),
                }
            }
            _ => Ok(true),
        }
    }

    /// `dimensionsMatch`.
    pub fn dimensions_match(
        &self,
        o: &Self,
        tol: f64,
        symmetric: bool,
        geometry_only: bool,
    ) -> Result<bool, BadOptionalAccess> {
        let (rc_a, rc_b) = (self.radial_change(), o.radial_change());
        let rc_ok =
            rc_a == RadialChange::Undefined || rc_b == RadialChange::Undefined || rc_a == rc_b;
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => {
                cylinder_dimensions_match(self, a, o, b, rc_ok, tol, symmetric, geometry_only)
            }
            (SegmentKind::Flat(_), _) => Ok(rc_a == rc_b),
            (SegmentKind::Torus(_), _) => Ok(self.torus_dimensions_match(o, tol)),
            (SegmentKind::Fillet(_), _) => {
                self.fillet_dimensions_match(o, tol, symmetric, geometry_only)
            }
            (SegmentKind::Cone(_) | SegmentKind::Chamfer { .. }, _) => {
                if self.base.face_type != o.base.face_type {
                    return Ok(false);
                }
                let (Some(a), Some(b)) = (self.cone_data(), o.cone_data()) else {
                    return Ok(false);
                };
                cone_dimensions_match(self, a, o, b, rc_ok, tol, symmetric, geometry_only)
            }
            _ => Ok(false),
        }
    }

    /// `TorusSegmentSignature::dimensionsMatch`: the same face type, then this segment's minor
    /// radius as it reports it against the other's stored one, the major radius within half
    /// the tolerance, and the top and sweep angles.
    fn torus_dimensions_match(&self, o: &Self, tol: f64) -> bool {
        if self.base.face_type != o.base.face_type {
            return false;
        }
        match (self.torus_data(), o.torus_data()) {
            (Some(a), Some(b)) => a.dimensions_match(&self.minor_radius(), b, tol),
            _ => false,
        }
    }

    /// `FilletSegmentSignature::dimensionsMatch`. Compared both ways (symmetric, or both
    /// segments found in a model): fillet radius matching type and PMI radius, side and
    /// direction, the torus values, then the top and bottom radii. Otherwise the template (the
    /// segment without source geometry) is held against the found one: the fillet radius (or
    /// PMI radius), a template fillet's radii and its direction, side and direction, then the
    /// major radius within half the tolerance and the top and sweep angles.
    fn fillet_dimensions_match(
        &self,
        o: &Self,
        tol: f64,
        symmetric: bool,
        geometry_only: bool,
    ) -> Result<bool, BadOptionalAccess> {
        if o.torus_data().is_none() {
            return Ok(false);
        }
        let Some(f) = self.fillet_data() else {
            return Ok(false);
        };
        if symmetric || (self.base.has_source_geometry() && o.base.has_source_geometry()) {
            let Some(g) = o.fillet_data() else {
                return Ok(self.torus_dimensions_match(o, tol));
            };
            if !geometry_only && f.matching == DimensionMatchingType::Pmi {
                if g.matching != f.matching || !f.pmi_radius.matches(&g.pmi_radius, tol, true)? {
                    return Ok(false);
                }
            } else if g.matching != f.matching {
                return Ok(false);
            }
            if self.fillet_type() != o.fillet_type() || self.is_expanding() != o.is_expanding() {
                return Ok(false);
            }
            return Ok(self.torus_dimensions_match(o, tol)
                && self.top_radius().matches(&o.top_radius(), tol)
                && self.bottom_radius().matches(&o.bottom_radius(), tol));
        }
        let (templ, found) = if o.base.has_source_geometry() {
            (self, o)
        } else {
            (o, self)
        };
        let (tf, ff) = (templ.fillet_data(), found.fillet_data());
        let mut ok = match (tf, ff) {
            (Some(a), Some(b))
                if !geometry_only
                    && a.matching == DimensionMatchingType::Pmi
                    && b.matching == DimensionMatchingType::Pmi =>
            {
                a.pmi_radius.matches(&b.pmi_radius, tol, true)?
            }
            _ => templ.minor_radius().matches(&found.minor_radius(), tol),
        };
        if tf.is_some() {
            let (a, b) = (templ.top_radius(), templ.bottom_radius());
            if a.is_valid() && b.is_valid() {
                let (c, d) = (found.top_radius(), found.bottom_radius());
                ok = ok && a.matches(&c, tol) && b.matches(&d, tol);
                if c.has_nominal_value() && d.has_nominal_value() {
                    let (c, d) = (c.exact_or_nominal_value(), d.exact_or_nominal_value());
                    let widening = if templ.is_expanding() {
                        d > c + tol
                    } else {
                        c > d + tol
                    };
                    if !widening {
                        return Ok(false);
                    }
                }
            }
            if ff.is_some()
                && ok
                && (templ.fillet_type() != found.fillet_type()
                    || templ.is_expanding() != found.is_expanding())
            {
                return Ok(false);
            }
        }
        if !ok {
            return Ok(false);
        }
        let (Some(a), Some(b)) = (templ.torus_data(), found.torus_data()) else {
            return Ok(false);
        };
        Ok(a.major.matches(&b.major, tol * 0.5)
            && a.top_angle.matches(&b.top_angle, tol)
            && a.sweep.matches(&b.sweep, tol))
    }

    /// The base `matches`.
    fn base_matches(
        &self,
        o: &Self,
        opts: &SegmentMatchingOptions,
    ) -> Result<bool, BadOptionalAccess> {
        let mut ok = self.base.face_type == o.base.face_type
            && self.dimensions_match(o, opts.tolerance, opts.symmetric, opts.geometry_only)?
            && !self.base.has_errors()
            && !o.base.has_errors();
        if let (Some(g), Some(h)) = (&self.base.geometry, &o.base.geometry) {
            ok = ok && g.warning_state_matches(h, opts.check_split_face);
        }
        if opts.operations {
            ok = ok
                && self.base.ops.operations == o.base.ops.operations
                && self.base.ops.top_operations == o.base.ops.top_operations
                && self.base.ops.bottom_operations == o.base.ops.bottom_operations;
        }
        if opts.color {
            ok = ok && self.base.check_color(&o.base);
        }
        if !opts.geometry_only {
            ok = ok && self.base.check_pmi_notes(&o.base);
        }
        Ok(ok)
    }

    /// `matches`.
    pub fn matches(
        &self,
        o: &Self,
        opts: &SegmentMatchingOptions,
    ) -> Result<bool, BadOptionalAccess> {
        if !self.base_matches(o, opts)? {
            return Ok(false);
        }
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => {
                cylinder_matches(self, a, o, b, opts)
            }
            _ => Ok(true),
        }
    }

    /// Writes the segment element for template `version`.
    pub fn to_xml(&self, version: i32) -> Result<Element, BadOptionalAccess> {
        let mut e = Element::new("segment").attr("type", self.base.face_type.as_str());
        if version > 10 && self.base.has_color {
            e.set_attr("color", self.base.color.to_string());
        }
        if version > 11 {
            e.set_attr("filletType", self.fillet_type().as_str());
        }
        if version > 14 {
            e.set_attr("segmentId", self.base.segment_id.to_string());
        }
        if version > 16 && self.base.has_pmi_notes {
            e.set_attr("pmiNotes", self.base.pmi_notes.as_str());
        }
        match &self.kind {
            SegmentKind::Cylinder(c) => c.write_xml(e, version),
            SegmentKind::Flat(r) => Ok(r.write_xml(e, version)),
            SegmentKind::Cone(c) | SegmentKind::Chamfer { cone: c, .. } => {
                cone_write_xml(c, e, version)
            }
            SegmentKind::Torus(t) => Ok(t.write_xml(e, version)),
            SegmentKind::Fillet(f) => f.write_xml(e, version),
        }
    }
}

/// `ConeSegmentSignature::hasAngle`: the PMI angle flag when matching by PMI, else whether
/// the definition uses an angle.
fn cone_has_angle(c: &ConeData) -> bool {
    if c.matching == DimensionMatchingType::Pmi {
        c.has_angle
    } else {
        c.definition.uses_angle()
    }
}

/// `isHalfAngleValid`: the half angle (half the PMI cone angle when matching by PMI) lies
/// strictly between 0 and a right angle, 1e-5 clear of both.
fn cone_is_half_angle_valid(c: &ConeData) -> bool {
    let a = if c.matching == DimensionMatchingType::Geometry {
        c.half_angle
    } else {
        c.pmi_cone_angle.divide(2.0)
    };
    let right = std::f64::consts::FRAC_PI_2;
    if !a.is_valid() {
        return false;
    }
    if a.has_nominal_value() {
        let n = a.nominal;
        if !(n - 0.0 > EPS_MM && -EPS_MM > n - right) {
            return false;
        }
    }
    if a.has_minimum_value() {
        let m = a.minimum;
        if -EPS_MM > m - 0.0 || !(-EPS_MM > m - right) {
            return false;
        }
    }
    if a.has_maximum_value() {
        let m = a.maximum;
        if !(m - 0.0 > EPS_MM) || m - right > EPS_MM {
            return false;
        }
    }
    true
}

/// `isRadialChangeValid`: the cone narrows or widens, as its radii say, and the radii
/// differ.
fn cone_is_radial_change_valid(c: &ConeData) -> bool {
    let r = &c.radii;
    match r.radial_change {
        RadialChange::Increasing => {
            if r.top.greater_than(&r.bottom) {
                return false;
            }
        }
        RadialChange::Decreasing => {
            if r.top.less_than(&r.bottom) {
                return false;
            }
        }
        _ => return false,
    }
    if r.top.has_nominal_value() && r.bottom.has_nominal_value() {
        let d = r.top.exact_or_nominal_value() - r.bottom.exact_or_nominal_value();
        if -EPS_MM < d && d < EPS_MM {
            return false;
        }
    }
    true
}

/// `ConeSegmentSignature::segmentErrors`, after the base errors.
fn cone_errors(c: &ConeData, out: &mut Vec<SegmentError>) {
    c.radii.errors(out);
    if !c.height.is_valid() || !passes_length_check(&c.height) {
        out.push(SegmentError::Height);
    }
    if c.definition.has_half_angle() {
        if !c.half_angle.is_valid() {
            out.push(SegmentError::HalfAngle);
        } else if !cone_is_half_angle_valid(c) {
            out.push(SegmentError::HalfAngleRange);
        }
    } else if c.definition.has_full_angle() {
        if !c.half_angle.is_valid() {
            out.push(SegmentError::FullAngle);
        } else if !cone_is_half_angle_valid(c) {
            out.push(SegmentError::FullAngleRange);
        }
    }
    if !cone_is_radial_change_valid(c) {
        out.push(SegmentError::RadialChange);
    }
    if c.matching == DimensionMatchingType::Pmi {
        let d = &c.pmi_top_diameter.dimension;
        if !d.is_valid() || !passes_length_check(d) {
            out.push(SegmentError::PmiTopDiameter);
        }
        if !c.pmi_top_diameter.is_tolerance_valid() {
            out.push(SegmentError::PmiTopDiameterTolerance);
        }
        if !c.pmi_cone_angle.is_valid() {
            out.push(SegmentError::FullAngle);
        } else if !cone_is_half_angle_valid(c) {
            out.push(SegmentError::FullAngleRange);
        }
    }
}

/// `ConeSegmentSignature::propertiesUsingRanges`.
fn cone_properties_using_ranges(c: &ConeData) -> u64 {
    if c.matching != DimensionMatchingType::Geometry {
        let mut n = u64::from(c.pmi_top_diameter.dimension.is_range_like());
        if cone_has_angle(c) && c.pmi_cone_angle.is_range_like() {
            n += 1;
        }
        return n;
    }
    let d = c.definition;
    let mut n = 0;
    n += u64::from(d.has_upper_radius() && c.radii.top.is_range_like());
    n += u64::from(d.has_bottom_radius() && c.radii.bottom.is_range_like());
    n += u64::from(d.has_height() && c.height.is_range_like());
    n += u64::from(cone_has_angle(c) && c.half_angle.is_range_like());
    n
}

/// `matchConeGeometry`: the three values the definition of `a` gives, radii at half the
/// tolerance.
fn match_cone_geometry(a: &ConeData, b: &ConeData, tol: f64) -> bool {
    use ConeDefinitionType as D;
    let top = || a.radii.top.matches(&b.radii.top, tol * 0.5);
    let bottom = || a.radii.bottom.matches(&b.radii.bottom, tol * 0.5);
    let angle = || a.half_angle.matches(&b.half_angle, tol);
    let height = || a.height.matches(&b.height, tol);
    match a.definition {
        D::TopRadiusBottomRadiusHeight => top() && bottom() && height(),
        D::TopRadiusHalfAngleHeight => top() && angle() && height(),
        D::BottomRadiusHalfAngleHeight | D::ZeroBottomRadiusFullAngleHeight => {
            bottom() && angle() && height()
        }
        D::TopRadiusBottomRadiusHalfAngle | D::TopRadiusZeroBottomRadiusFullAngle => {
            top() && bottom() && angle()
        }
    }
}

/// `ConeSegmentSignature::dimensionsMatch` (shared by chamfers).
#[allow(clippy::too_many_arguments)]
fn cone_dimensions_match(
    this: &SegmentSignature,
    a: &ConeData,
    other: &SegmentSignature,
    b: &ConeData,
    rc_ok: bool,
    tol: f64,
    symmetric: bool,
    geometry_only: bool,
) -> Result<bool, BadOptionalAccess> {
    use DimensionMatchingType::Pmi;
    let asymmetric =
        !symmetric && !(this.base.has_source_geometry() && other.base.has_source_geometry());
    let other_found = other.base.has_source_geometry();
    let (t, d) = if other_found { (a, b) } else { (b, a) };
    let (this_pmi, t_pmi, d_pmi) = if geometry_only {
        (false, false, false)
    } else {
        (a.matching == Pmi, t.matching == Pmi, d.matching == Pmi)
    };
    if !asymmetric {
        let ok = rc_ok && a.matching == b.matching && match_cone_geometry(a, b, tol);
        if !this_pmi {
            return Ok(ok);
        }
        let ok = ok
            && a.pmi_top_diameter
                .matches(&b.pmi_top_diameter, tol, false)?
            && cone_has_angle(a) == cone_has_angle(b);
        if !cone_has_angle(a) {
            return Ok(ok);
        }
        return Ok(ok && a.pmi_cone_angle.matches(&b.pmi_cone_angle, tol));
    }
    if !t_pmi {
        return Ok(rc_ok && match_cone_geometry(t, d, tol));
    }
    let ok = rc_ok && d_pmi && t.pmi_top_diameter.matches(&d.pmi_top_diameter, tol, true)?;
    if !cone_has_angle(t) {
        return Ok(ok);
    }
    Ok(ok && cone_has_angle(d) && t.pmi_cone_angle.matches(&d.pmi_cone_angle, tol))
}

/// `ConeSegmentSignature::getAsXmlFragment`, after the base attributes.
fn cone_write_xml(c: &ConeData, e: Element, version: i32) -> Result<Element, BadOptionalAccess> {
    let mut e = c.radii.write_xml(e, version);
    if version > 10 {
        e = e
            .child(c.height.to_xml("height", ""))
            .child(c.half_angle.to_xml("halfAngle", ""));
        e.set_attr("definitionType", c.definition.as_str());
    }
    if version > 18 {
        e.set_attr("matchingType", c.matching.as_str());
        if c.matching == DimensionMatchingType::Pmi {
            e = e.child(c.pmi_top_diameter.to_xml("pmiTopDiameter", "")?);
            e.set_attr("hasAngle", if c.has_angle { "True" } else { "False" });
            if c.has_angle {
                e = e.child(c.pmi_cone_angle.to_xml("pmiConeAngle", ""));
            }
        }
    }
    Ok(e)
}

/// `CylinderSegmentSignature::dimensionsMatch`.
#[allow(clippy::too_many_arguments)]
fn cylinder_dimensions_match(
    this: &SegmentSignature,
    a: &CylinderData,
    other: &SegmentSignature,
    b: &CylinderData,
    rc_ok: bool,
    tol: f64,
    symmetric: bool,
    geometry_only: bool,
) -> Result<bool, BadOptionalAccess> {
    use DimensionMatchingType::{Geometry, Pmi};
    let both_geometry = this.base.has_source_geometry() && other.base.has_source_geometry();
    if !symmetric && !both_geometry {
        let this_found = this.base.has_source_geometry();
        let (t, ts, d, ds) = if this_found {
            (b, other, a, this)
        } else {
            (a, this, b, other)
        };
        let radius = if !geometry_only && t.radius_matching != Geometry {
            d.radius_matching == Pmi && t.pmi_diameter.matches(&d.pmi_diameter, tol, true)?
        } else {
            t.radius.matches(&d.radius, tol * 0.5)
        };
        let height = if !geometry_only && t.height_matching != Geometry {
            d.height_matching == Pmi
                && t.pmi_depth_is_through() == d.pmi_depth_is_through()
                && (a.pmi_depth_is_through() || t.pmi_depth.matches(&d.pmi_depth, tol, true)?)
        } else {
            ts.height().matches(&ds.height(), tol)
        };
        return Ok(rc_ok && radius && height);
    }
    let mut ok =
        rc_ok && a.radius.matches(&b.radius, tol * 0.5) && a.radius_matching == b.radius_matching;
    if ok && !geometry_only && a.radius_matching == Pmi {
        ok = a.pmi_diameter.matches(&b.pmi_diameter, tol, false)?;
    }
    ok =
        ok && this.height().matches(&other.height(), tol) && a.height_matching == b.height_matching;
    if ok && !geometry_only && a.height_matching == Pmi {
        ok = a.pmi_depth_through == b.pmi_depth_is_through()
            && (a.pmi_depth_through || a.pmi_depth.matches(&b.pmi_depth, tol, false)?);
    }
    Ok(ok)
}

/// Whether `d` is Exact with its value strictly within `tol` of `h`.
fn exact_within(d: &Dc, h: f64, tol: f64) -> bool {
    if !d.is_exact() {
        return false;
    }
    let x = d.nominal - h;
    -tol < x && x < tol
}

/// `CylinderSegmentSignature::matches`, after the base checks: the threads, then the thread
/// depths compared against the height of the found segment.
fn cylinder_matches(
    this: &SegmentSignature,
    a: &CylinderData,
    other: &SegmentSignature,
    b: &CylinderData,
    opts: &SegmentMatchingOptions,
) -> Result<bool, BadOptionalAccess> {
    use DimensionMatchingType::{Geometry, Pmi};
    let this_found = this.base.has_source_geometry();
    let (t, d, ds) = if this_found {
        (b, a, this)
    } else {
        (a, b, other)
    };
    let both_geometry = this_found && other.base.has_source_geometry();
    let mut ok;
    if both_geometry {
        let (Some(g), Some(h)) = (&this.base.geometry, &other.base.geometry) else {
            unreachable!("both segments have geometry");
        };
        ok = a.thread_matching == b.thread_matching && g.thread_data_equal(h);
        if !opts.geometry_only && (a.thread_matching == Pmi || b.thread_matching == Pmi) {
            ok = ok
                && a.thread_matching == Pmi
                && b.thread_matching == Pmi
                && a.pmi_thread.matches(&b.pmi_thread, true);
        }
    } else if t.is_threaded() && d.is_threaded() {
        ok = if !opts.geometry_only && t.thread_matching != Geometry {
            d.thread_matching == Pmi && t.pmi_thread.matches(&d.pmi_thread, true)
        } else {
            t.thread.matches(&d.thread, false)
        };
    } else {
        ok = !t.is_threaded();
    }
    if !(a.is_threaded() && b.is_threaded()) {
        return Ok(ok);
    }
    let tol = opts.tolerance;
    let h = ds.height().nominal;
    if opts.symmetric || both_geometry {
        ok = ok && a.thread_depth.is_equal(&b.thread_depth, tol);
        if opts.geometry_only || a.thread_matching != Pmi {
            return Ok(ok);
        }
        let (s, o) = (&a.pmi_thread_depth.dimension, &b.pmi_thread_depth.dimension);
        if !s.is_custom() && !o.is_custom() {
            return Ok(ok
                && a.pmi_thread_depth
                    .matches(&b.pmi_thread_depth, tol, false)?);
        }
        let c = if s.is_custom() { o } else { s };
        return Ok(ok && (c.is_custom() || exact_within(c, h, tol)));
    }
    if !opts.geometry_only && t.thread_matching != Geometry {
        if !t.has_thread_depth() {
            return Ok(false);
        }
        let (s, o) = (&t.pmi_thread_depth.dimension, &d.pmi_thread_depth.dimension);
        if s.is_custom() {
            return Ok(ok && (o.is_custom() || exact_within(o, h, tol)));
        }
        if o.is_custom() {
            return Ok(ok && s.is_within_range(h, tol));
        }
        return Ok(ok && t.pmi_thread_depth.matches(&d.pmi_thread_depth, tol, true)?);
    }
    let (s, o) = (&t.thread_depth, &d.thread_depth);
    if s.is_custom() {
        return Ok((ok && o.is_custom()) || exact_within(o, h, tol));
    }
    if o.is_custom() {
        return Ok(ok && s.is_within_range(h, tol));
    }
    Ok(ok && s.matches(o, tol))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cyl_mut(s: &mut SegmentSignature) -> &mut CylinderData {
        match &mut s.kind {
            SegmentKind::Cylinder(c) => c,
            _ => panic!("not a cylinder"),
        }
    }

    fn found(radius: f64, height: f64) -> SegmentSignature {
        let mut s = SegmentSignature::cylinder(1);
        let c = cyl_mut(&mut s);
        c.radius = Dc::exact(radius);
        c.height = Dc::exact(height);
        c.full_height = Dc::exact(height);
        s.base.geometry = Some(SegmentGeometry {
            faces: vec![7],
            normal: Vector3::new(0.0, 0.0, 1.0),
            thread_data: None,
            issues: Vec::new(),
        });
        s
    }

    fn opts() -> SegmentMatchingOptions {
        SegmentMatchingOptions {
            operations: false,
            color: false,
            symmetric: false,
            geometry_only: false,
            check_split_face: false,
            tolerance: 1e-3,
        }
    }

    #[test]
    fn template_radius_range_matches_found_cylinder_at_half_tolerance() {
        let f = found(5.0, 10.0);
        let mut t = SegmentSignature::cylinder(2);
        let c = cyl_mut(&mut t);
        c.radius = Dc::range(4.0, 5.0004);
        c.height = Dc::exact(10.0);
        assert!(t.matches(&f, &opts()).unwrap());
        let c = cyl_mut(&mut t);
        c.radius = Dc::range(4.0, 4.9994);
        assert!(!t.matches(&f, &opts()).unwrap());
    }

    #[test]
    fn template_pmi_notes_must_occur_in_found_notes() {
        let mut f = found(5.0, 10.0);
        f.base.has_pmi_notes = true;
        f.base.pmi_notes = "drill and ream".into();
        let mut t = found(5.0, 10.0);
        t.base.geometry = None;
        t.base.has_pmi_notes = true;
        t.base.pmi_notes = "ream".into();
        assert!(t.matches(&f, &opts()).unwrap());
        t.base.pmi_notes = "tap".into();
        assert!(!t.matches(&f, &opts()).unwrap());
    }

    #[test]
    fn full_depth_template_thread_needs_a_found_thread_over_the_whole_height() {
        let mut f = found(5.0, 10.0);
        let mut t = found(5.0, 10.0);
        t.base.geometry = None;
        for s in [&mut f, &mut t] {
            let c = cyl_mut(s);
            c.thread.is_threaded = true;
        }
        let c = cyl_mut(&mut f);
        c.thread_depth = Dc::exact(10.0);
        assert!(t.matches(&f, &opts()).unwrap());
        let c = cyl_mut(&mut f);
        c.thread_depth = Dc::exact(4.0);
        assert!(!t.matches(&f, &opts()).unwrap());
    }

    #[test]
    fn xml_round_trip_keeps_pmi_values() {
        let mut s = SegmentSignature::cylinder(3);
        s.base.has_color = true;
        s.base.color = 0x00ff_00ff;
        let c = cyl_mut(&mut s);
        c.radius = Dc::exact(2.5);
        c.height = Dc::exact(8.0);
        c.full_height = Dc::exact(8.0);
        c.height_matching = DimensionMatchingType::Pmi;
        c.pmi_depth_through = true;
        let e = s.to_xml(19).unwrap();
        let r = SegmentSignature::cylinder_from_xml(3, &e, 19).unwrap();
        assert_eq!(r, s);
        assert_eq!(e.get("pmiDepthThrough"), Some("True"));
    }

    #[test]
    fn upper_chamfer_must_narrow_by_its_width() {
        let mut s = SegmentSignature::chamfer(4, true);
        let c = s.cone_data_mut();
        c.radii.radial_change = RadialChange::Decreasing;
        c.radii.top = Dc::exact(6.0);
        c.radii.bottom = Dc::exact(5.0);
        c.height = Dc::exact(1.0);
        assert!(s.is_chamfer_construction_valid());
        s.cone_data_mut().height = Dc::exact(0.5);
        assert!(!s.is_chamfer_construction_valid());
        assert!(
            s.segment_errors()
                .contains(&SegmentError::ChamferConstruction)
        );
        s.reverse();
        assert_eq!(s.fillet_type(), FilletType::Lower);
        assert_eq!(s.radial_change(), RadialChange::Increasing);
    }

    #[test]
    fn cone_read_from_xml_derives_the_half_angle() {
        let mut s = SegmentSignature::cone(5);
        let c = s.cone_data_mut();
        c.radii.radial_change = RadialChange::Decreasing;
        c.radii.top = Dc::exact(2.0);
        c.radii.bottom = Dc::exact(1.0);
        c.height = Dc::exact(1.0);
        let e = s.to_xml(19).unwrap();
        let r = SegmentSignature::cone_from_xml(5, &e, 19).unwrap();
        let a = r.cone_data().unwrap().half_angle;
        assert!(a.is_exact());
        assert!((a.nominal - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert_eq!(r.type_for_display(), "Cone");
        assert!(r.is_valid());
    }

    #[test]
    fn flat_matches_on_radial_change_only() {
        let mut a = SegmentSignature::flat(6);
        let mut b = SegmentSignature::flat(7);
        if let SegmentKind::Flat(r) = &mut a.kind {
            r.radial_change = RadialChange::Decreasing;
            r.top = Dc::exact(4.0);
        }
        if let SegmentKind::Flat(r) = &mut b.kind {
            r.radial_change = RadialChange::Decreasing;
            r.top = Dc::exact(9.0);
        }
        assert!(a.matches(&b, &opts()).unwrap());
        assert!(!a.is_display_segment());
        assert_eq!(a.height(), Dc::exact(0.0));
    }

    fn quarter_round(upper: bool, r: f64, bottom: f64) -> SegmentSignature {
        let mut s = SegmentSignature::fillet(3, upper);
        if let SegmentKind::Fillet(f) = &mut s.kind {
            f.set_fillet_radius(&Dc::exact(r));
            f.set_bottom_radius(&Dc::exact(bottom));
        }
        s
    }

    #[test]
    fn symmetric_fillet_match_needs_the_same_side_and_radii() {
        let a = quarter_round(true, 1.0, 5.0);
        assert!(a.segment_errors().is_empty());
        assert!(
            a.dimensions_match(&quarter_round(true, 1.0, 5.0), 1e-3, true, false)
                .unwrap()
        );
        assert!(
            !a.dimensions_match(&quarter_round(false, 1.0, 5.0), 1e-3, true, false)
                .unwrap()
        );
        assert!(
            !a.dimensions_match(&quarter_round(true, 1.0, 5.5), 1e-3, true, false)
                .unwrap()
        );
        assert!(a.is_equal(&quarter_round(true, 1.0, 5.0)).unwrap());
    }

    #[test]
    fn template_fillet_with_a_radius_range_matches_a_found_fillet() {
        let mut templ = quarter_round(true, 1.0, 5.0);
        if let SegmentKind::Fillet(f) = &mut templ.kind {
            f.torus.minor = Dc::range(0.8, 1.2);
        }
        let mut found = quarter_round(true, 1.0, 5.0);
        found.base.geometry = Some(SegmentGeometry {
            faces: vec![7],
            normal: Vector3::new(0.0, 0.0, 1.0),
            thread_data: None,
            issues: Vec::new(),
        });
        assert!(templ.dimensions_match(&found, 1e-3, false, false).unwrap());
        assert!(found.dimensions_match(&templ, 1e-3, false, false).unwrap());
        let mut wide = found.clone();
        if let SegmentKind::Fillet(f) = &mut wide.kind {
            f.torus.major = Dc::exact(6.01);
        }
        assert!(!templ.dimensions_match(&wide, 1e-3, false, false).unwrap());
    }
}
