//! Segment signatures (`SegmentSignature` and its kinds): one face of a hole, as recognised
//! from a model or as written in a hole template, with the checks that compare two of them.
//!
//! A segment found on a model carries its [`SegmentGeometry`]; a template segment does not.
//! When exactly one of two compared segments has geometry, the other one is the template and
//! its PMI or range values are checked against the found one.

use std::collections::BTreeSet;

use cw_math::Vector3;

use super::dimension::DimensionConstraint as Dc;
use super::pmi::{BadOptionalAccess, PmiDimension, PmiTolerance};
use super::segment::{
    passes_length_check, stoul, DimensionMatchingType, FilletType, HoleFaceType, RadialChange,
    SegmentError, TemplateError, EPS_MM,
};
use super::thread::ThreadSignature;
use super::thread_data::ThreadData;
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
        if version > 10 {
            if let Some(c) = e.get("color") {
                if c.contains('-') {
                    return Err(TemplateError::AttributeNegative("color".into()));
                }
                self.color = stoul(c)?;
                self.has_color = true;
            }
        }
        if version > 16 {
            if let Some(n) = e.get("pmiNotes") {
                self.pmi_notes = n.to_string();
                self.has_pmi_notes = true;
            }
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
        self.geometry.as_ref().is_some_and(SegmentGeometry::has_errors)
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
        let template = if self.has_source_geometry() { other } else { self };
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
        let (found, template) =
            if self.has_source_geometry() { (self, other) } else { (other, self) };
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
        std::mem::swap(&mut self.ops.top_operations, &mut self.ops.bottom_operations);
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
            e = e.child(self.radius.to_xml("radius", "")).child(self.height.to_xml("height", ""));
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
                e.set_attr("pmiDepthThrough", if self.pmi_depth_through { "True" } else { "False" });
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
            && !(self.height.is_valid() && len_ok(&self.full_height) && passes_length_check(&self.height))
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
        Ok(ok && self.pmi_thread_depth.is_equal(&o.pmi_thread_depth, EPS_MM)?)
    }
}

/// The kind of a segment, with the values it adds to the base.
#[derive(Debug, Clone, PartialEq)]
pub enum SegmentKind {
    Cylinder(CylinderData),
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

    /// Reads a cylinder segment element written by template `version`.
    pub fn cylinder_from_xml(segment_id: u64, e: &Element, version: i32) -> Result<Self, TemplateError> {
        let mut s = Self::cylinder(segment_id);
        s.base.read_xml(e, version)?;
        let SegmentKind::Cylinder(c) = &mut s.kind;
        c.read_xml(e, version)?;
        Ok(s)
    }


    /// `getFilletType`.
    #[must_use]
    pub fn fillet_type(&self) -> FilletType {
        match &self.kind {
            SegmentKind::Cylinder(_) => FilletType::None,
        }
    }

    /// `getRadialChange`.
    #[must_use]
    pub fn radial_change(&self) -> RadialChange {
        match &self.kind {
            SegmentKind::Cylinder(_) => RadialChange::Constant,
        }
    }

    /// `isExpanding`.
    #[must_use]
    pub fn is_expanding(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(_) => false,
        }
    }

    /// `isContracting`.
    #[must_use]
    pub fn is_contracting(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(_) => false,
        }
    }

    /// Whether the segment is shown as a step of the hole (a flat is not).
    #[must_use]
    pub fn is_display_segment(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(_) => true,
        }
    }

    /// `canSimpleDrill`.
    #[must_use]
    pub fn can_simple_drill(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(_) => true,
        }
    }

    /// `isThreaded`.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.is_threaded(),
        }
    }

    /// `getThreadSignature`: the geometric thread of a cylinder, else an unthreaded one.
    #[must_use]
    pub fn thread_signature(&self) -> ThreadSignature {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.thread.clone(),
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
        }
    }

    /// `getBottomRadius`.
    #[must_use]
    pub fn bottom_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius(),
        }
    }

    /// `getFullyBoundedTopRadius`.
    #[must_use]
    pub fn fully_bounded_top_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius().intersect(&Dc::minimum(2e-5), EPS_MM),
        }
    }

    /// `getFullyBoundedBottomRadius`.
    #[must_use]
    pub fn fully_bounded_bottom_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.fully_bounded_top_radius(),
        }
    }

    /// `getTopRadiusNominal`.
    #[must_use]
    pub fn top_radius_nominal(&self) -> Option<f64> {
        if let SegmentKind::Cylinder(c) = &self.kind {
            if c.radius_matching == DimensionMatchingType::Pmi && !self.base.has_source_geometry() {
                let d = &c.pmi_diameter.dimension;
                return d.has_nominal_value().then(|| d.exact_or_nominal_value() * 0.5);
            }
        }
        let t = self.top_radius();
        t.has_nominal_value().then(|| t.exact_or_nominal_value())
    }

    /// `getBottomRadiusNominal`.
    #[must_use]
    pub fn bottom_radius_nominal(&self) -> Option<f64> {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius_nominal(),
        }
    }

    /// `getMinRadius`.
    #[must_use]
    pub fn min_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius(),
        }
    }

    /// `getMaxRadius`.
    #[must_use]
    pub fn max_radius(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(_) => self.top_radius(),
        }
    }

    /// `getHeight`.
    #[must_use]
    pub fn height(&self) -> Dc {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.height,
        }
    }

    /// `getWidth`: the radius step over the segment, at least zero; zero when the radius is
    /// constant.
    #[must_use]
    pub fn width(&self) -> Dc {
        if self.is_expanding() {
            return self.bottom_radius().subtract(&self.top_radius()).intersect(&Dc::minimum(0.0), EPS_MM);
        }
        if self.is_contracting() {
            return self.top_radius().subtract(&self.bottom_radius()).intersect(&Dc::minimum(0.0), EPS_MM);
        }
        Dc::exact(0.0)
    }

    /// `reverseSegment`.
    pub fn reverse(&mut self) {
        match &mut self.kind {
            SegmentKind::Cylinder(_) => self.base.reverse(),
        }
    }

    /// `isFullyDefined`.
    #[must_use]
    pub fn is_fully_defined(&self) -> bool {
        match &self.kind {
            SegmentKind::Cylinder(c) => !c.radius.is_undefined() && !c.height.is_undefined(),
        }
    }

    /// `propertiesUsingRanges`.
    #[must_use]
    pub fn properties_using_ranges(&self) -> u64 {
        match &self.kind {
            SegmentKind::Cylinder(c) => c.properties_using_ranges(),
        }
    }

    /// `segmentErrors`.
    #[must_use]
    pub fn segment_errors(&self) -> Vec<SegmentError> {
        let mut out = Vec::new();
        self.base.errors(&mut out);
        match &self.kind {
            SegmentKind::Cylinder(c) => c.errors(&mut out),
        }
        out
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
            && self.thread_signature().is_equal(&o.thread_signature(), EPS_MM)
            && self.base.has_pmi_notes == o.base.has_pmi_notes
    }

    /// `isEqual`.
    pub fn is_equal(&self, o: &Self) -> Result<bool, BadOptionalAccess> {
        if !self.base_is_equal(o) {
            return Ok(false);
        }
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => a.is_equal(b),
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
        let rc_ok = rc_a == RadialChange::Undefined || rc_b == RadialChange::Undefined || rc_a == rc_b;
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => {
                cylinder_dimensions_match(self, a, o, b, rc_ok, tol, symmetric, geometry_only)
            }
        }
    }

    /// The base `matches`.
    fn base_matches(&self, o: &Self, opts: &SegmentMatchingOptions) -> Result<bool, BadOptionalAccess> {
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
    pub fn matches(&self, o: &Self, opts: &SegmentMatchingOptions) -> Result<bool, BadOptionalAccess> {
        if !self.base_matches(o, opts)? {
            return Ok(false);
        }
        match (&self.kind, &o.kind) {
            (SegmentKind::Cylinder(a), SegmentKind::Cylinder(b)) => cylinder_matches(self, a, o, b, opts),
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
        }
    }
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
        let (t, ts, d, ds) = if this_found { (b, other, a, this) } else { (a, this, b, other) };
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
    let mut ok = rc_ok
        && a.radius.matches(&b.radius, tol * 0.5)
        && a.radius_matching == b.radius_matching;
    if ok && !geometry_only && a.radius_matching == Pmi {
        ok = a.pmi_diameter.matches(&b.pmi_diameter, tol, false)?;
    }
    ok = ok && this.height().matches(&other.height(), tol) && a.height_matching == b.height_matching;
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
    let (t, d, ds) = if this_found { (b, a, this) } else { (a, b, other) };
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
            return Ok(ok && a.pmi_thread_depth.matches(&b.pmi_thread_depth, tol, false)?);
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

    fn found(radius: f64, height: f64) -> SegmentSignature {
        let mut s = SegmentSignature::cylinder(1);
        let SegmentKind::Cylinder(c) = &mut s.kind;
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
        let SegmentKind::Cylinder(c) = &mut t.kind;
        c.radius = Dc::range(4.0, 5.0004);
        c.height = Dc::exact(10.0);
        assert!(t.matches(&f, &opts()).unwrap());
        let SegmentKind::Cylinder(c) = &mut t.kind;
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
            let SegmentKind::Cylinder(c) = &mut s.kind;
            c.thread.is_threaded = true;
        }
        let SegmentKind::Cylinder(c) = &mut f.kind;
        c.thread_depth = Dc::exact(10.0);
        assert!(t.matches(&f, &opts()).unwrap());
        let SegmentKind::Cylinder(c) = &mut f.kind;
        c.thread_depth = Dc::exact(4.0);
        assert!(!t.matches(&f, &opts()).unwrap());
    }

    #[test]
    fn xml_round_trip_keeps_pmi_values() {
        let mut s = SegmentSignature::cylinder(3);
        s.base.has_color = true;
        s.base.color = 0x00ff_00ff;
        let SegmentKind::Cylinder(c) = &mut s.kind;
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
}
