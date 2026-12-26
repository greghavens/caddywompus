//! The signature of a recognised hole (`HoleGroupSignature`): a hole signature built from a
//! recognised hole's segments, with the hole's position, direction and codes.
//!
//! Lengths are in millimetres, as in [`super::recognition`].

use std::collections::BTreeSet;

use cw_math::Vector3;

use super::design::{self, SegmentPmi, SegmentRoles};
use super::dimension::DimensionConstraint as Dc;
use super::hole_signature::{
    HoleMatchingOptions, HoleSignature, HoleSignatureView, HoleSignatureViewMut, HoleType,
};
use super::operation::HoleGeometryIndex;
use super::pmi::BadOptionalAccess;
use super::recognition::{
    self, HoleCode, Segment as RecognisedSegment, SegmentKind as RecognisedKind,
};
use super::segment::{
    ConeData, ConeDefinitionType, DimensionMatchingType, HoleFaceType, RadialChange, TopBottom,
};
use super::segment_signature::{
    CylinderData, GeometryIssue, SegmentBase, SegmentGeometry, SegmentKind, SegmentOperations,
    SegmentSignature,
};
use super::thread::{ThreadDirection, ThreadSignature};
use super::thread_data::{ThreadData, ThreadDataLibrary};
use super::torus::TorusData;

/// Lengths closer than this are equal when segment roles are set (`updateSegmentRoles`).
const ROLE_EPS: f64 = 1e-7;
/// Radii closer than this are equal.
const EPS: f64 = 1e-5;
/// The matching tolerance of recognised holes.
const GROUP_TOLERANCE: f64 = 1e-5;
/// Normals closer than this are equal.
const NORMAL_EPS: f64 = 1e-9;

/// A thread modelled on a segment's faces (`CadUtil::getThreadData`).
#[derive(Debug, Clone, PartialEq)]
pub struct ModelledThread {
    pub data: ThreadData,
    pub right_handed: bool,
    /// The thread runs the full length of the faces.
    pub full_length: bool,
    /// The thread length when it does not.
    pub length: f64,
}

/// What the design tells about the faces of a recognised hole.
pub trait HoleDesign {
    /// The colour of a face and whether it is set on the face itself (`getFaceColor`).
    fn face_color(&self, _face: u64) -> Option<(u32, bool)> {
        None
    }
    /// The PMI attached to the faces of a segment (`getSegmentPMIData`).
    fn segment_pmi(&self, _faces: &[u64]) -> Option<SegmentPmi> {
        None
    }
    /// The PMI note text attached to the faces of a segment (`setNoteFromPMI`).
    fn segment_note(&self, _faces: &[u64]) -> Option<String> {
        None
    }
    /// The thread modelled on the faces of a segment.
    fn modelled_thread(&self, _faces: &[u64]) -> Option<ModelledThread> {
        None
    }
}

/// A design that says nothing beyond the geometry.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoDesign;

impl HoleDesign for NoDesign {}

/// The model geometry whose operations machine a segment (`HoleGeometryToOperationsMap`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OperationGeometry<'a> {
    /// The segment's faces.
    Faces(&'a [u64]),
    /// The contour edges at the segment's top (`top`) or bottom end.
    ContourEdges { faces: &'a [u64], top: bool },
}

/// The operations that machine model geometry.
pub trait HoleGeometryToOperations {
    /// `getOperationIds`.
    fn operation_ids(&self, geometry: OperationGeometry<'_>) -> BTreeSet<i32>;
}

/// A code of a recognised hole as a whole.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GroupHoleCode {
    /// The hole has no flat face where one belongs (an error).
    MissingFlatFace = 0,
    /// The bottom face is not perpendicular to the axis (a warning).
    BottomFaceNotPerpendicular = 1,
}

/// The signature of a recognised hole.
#[derive(Debug, Clone, PartialEq)]
pub struct HoleGroupSignature {
    pub signature: HoleSignature,
    /// The centre of the hole's top.
    pub top: Vector3,
    /// The unit axis from the bottom to the top.
    pub normal: Vector3,
    pub codes: Vec<GroupHoleCode>,
    /// Every segment is split over several faces.
    pub split: bool,
    /// The thread diameter set by hand (`setThreadDiameter`), used in place of the one
    /// measured from the hole.
    pub thread_diameter_override: Option<f64>,
}

fn v(p: [f64; 3]) -> Vector3 {
    Vector3::new(p[0], p[1], p[2])
}

fn faces_of(s: &RecognisedSegment) -> Vec<u64> {
    let set: BTreeSet<u64> = s.faces.iter().map(|&f| f as u64).collect();
    set.into_iter().collect()
}

/// `Hole::updateSegmentRoles` over the hole's non-flat segments: the top segment is a
/// counterbore when it is a cylinder that the first different segment below narrows from,
/// and a countersink when it is a cone that the next segment continues.
#[must_use]
pub fn segment_roles(segments: &[&RecognisedSegment]) -> Vec<SegmentRoles> {
    let mut roles = vec![SegmentRoles::default(); segments.len()];
    if segments.len() < 2 {
        return roles;
    }
    let first = segments[0];
    let top_d = |s: &RecognisedSegment| 2.0 * s.top_radius;
    let bottom_d = |s: &RecognisedSegment| 2.0 * s.bottom_radius;
    let Some(next) = segments[1..]
        .iter()
        .copied()
        .find(|s| s.kind != first.kind || (top_d(s) - bottom_d(first)).abs() >= ROLE_EPS)
    else {
        return roles;
    };
    if first.kind == RecognisedKind::Cylinder && next.kind != RecognisedKind::Cone {
        let step = if next.kind == RecognisedKind::Torus {
            let has_data = next.torus.is_some_and(|(minor, ..)| minor > ROLE_EPS);
            if top_d(next) - bottom_d(first) > ROLE_EPS || !has_data {
                None
            } else {
                Some(bottom_d(next) - top_d(next))
            }
        } else {
            Some(top_d(next) - bottom_d(first))
        };
        if step.is_some_and(|d| d < -ROLE_EPS) {
            roles[0].counterbore = true;
        }
    }
    if first.kind == RecognisedKind::Cone {
        let d = top_d(next) - bottom_d(first);
        if -ROLE_EPS < d && d < ROLE_EPS {
            roles[0].countersink = true;
        }
    }
    roles
}

fn issue_of(code: HoleCode) -> Option<GeometryIssue> {
    match code {
        HoleCode::WarningFaceTooLarge => Some(GeometryIssue::LargeFace),
        HoleCode::WarningSplitFace => Some(GeometryIssue::SplitFace),
        HoleCode::ErrorUnknownEndType => Some(GeometryIssue::UnknownEndType),
        HoleCode::ErrorTorusWithoutData => Some(GeometryIssue::TorusWithoutData),
        _ => None,
    }
}

/// `SegmentSignature(id, faceType, Segment, document)`: the source geometry (the faces, the
/// axis and the recognised issues), the colour the faces share and the PMI note.
fn base_from(
    id: u64,
    face: HoleFaceType,
    s: &RecognisedSegment,
    design: &dyn HoleDesign,
) -> SegmentBase {
    let faces = faces_of(s);
    let mut issues = Vec::new();
    let mut add = |i: GeometryIssue| {
        if !issues.contains(&i) {
            issues.push(i);
        }
    };
    for &c in &s.codes {
        if let Some(i) = issue_of(c) {
            add(i);
        }
    }
    if s.split {
        add(GeometryIssue::SplitFace);
    }
    let mut base = SegmentBase::new(id, face);
    // setColorFromSourceGeometry: one colour shared by every coloured face.
    let mut colors = BTreeSet::new();
    let mut explicit = false;
    for &f in &faces {
        if let Some((c, e)) = design.face_color(f) {
            colors.insert(c);
            explicit = e;
        }
    }
    if colors.len() == 1 {
        base.color = *colors.iter().next().expect("one colour");
        base.has_color = explicit;
    }
    if let Some(note) = design.segment_note(&faces) {
        base.has_pmi_notes = true;
        base.pmi_notes = note;
    }
    base.geometry = Some(SegmentGeometry {
        faces,
        normal: v(s.axis()),
        thread_data: None,
        issues,
    });
    base
}

/// `ChangingRadiusSegmentSignature(id, faceType, Segment, …)`: the radial change of the
/// segment's radii.
fn changing_radius(s: &RecognisedSegment) -> RadialChange {
    let d = s.top_radius - s.bottom_radius;
    if -EPS < d && d < EPS {
        RadialChange::Constant
    } else if d > EPS {
        RadialChange::Decreasing
    } else {
        RadialChange::Increasing
    }
}

fn cylinder_from(
    id: u64,
    s: &RecognisedSegment,
    design: &dyn HoleDesign,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> SegmentSignature {
    let mut base = base_from(id, HoleFaceType::Cylinder, s, design);
    let mut c = CylinderData {
        radius: Dc::exact(s.top_radius),
        height: Dc::exact(s.height()),
        ..CylinderData::default()
    };
    let faces = base
        .geometry
        .as_ref()
        .map(|g| g.faces.clone())
        .unwrap_or_default();
    if let Some(t) = design.modelled_thread(&faces) {
        if let Some(g) = base.geometry.as_mut() {
            g.thread_data = Some(t.data.clone());
        }
        let direction = if t.right_handed {
            ThreadDirection::Right
        } else {
            ThreadDirection::Left
        };
        c.thread = ThreadSignature::from_thread(Some(&t.data), direction);
        c.thread_depth = if t.full_length {
            Dc::custom()
        } else {
            Dc::exact(t.length)
        };
    }
    if !design::update_pmi_diameter(&mut c, pmi, roles) && c.radius.has_nominal_value() {
        c.pmi_diameter.dimension = Dc::exact(2.0 * c.radius.exact_or_nominal_value());
    }
    design::update_pmi_depth(&mut c, pmi, roles);
    design::update_pmi_thread(&mut c, pmi, roles);
    design::update_pmi_fillet_radius(&mut c, pmi, roles);
    SegmentSignature {
        base,
        kind: SegmentKind::Cylinder(c),
    }
}

fn cone_from(
    id: u64,
    s: &RecognisedSegment,
    design: &dyn HoleDesign,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> SegmentSignature {
    let base = base_from(id, HoleFaceType::Cone, s, design);
    let radial_change = if s.top_radius <= s.bottom_radius {
        RadialChange::Increasing
    } else {
        RadialChange::Decreasing
    };
    let mut cone = ConeData {
        radii: TopBottom {
            radial_change,
            top: Dc::exact(s.top_radius),
            bottom: Dc::exact(s.bottom_radius),
        },
        height: Dc::exact(s.height()),
        definition: ConeDefinitionType::TopRadiusBottomRadiusHeight,
        pmi_cone_angle: Dc::none(),
        ..ConeData::default()
    };
    cone.compute_dependent_value(true);
    let mut seg = SegmentSignature {
        base,
        kind: SegmentKind::Cone(cone),
    };
    if !design::update_cone_pmi(&mut seg, pmi, roles) {
        let top = seg.top_radius();
        if top.has_nominal_value() {
            let d = Dc::exact(2.0 * top.exact_or_nominal_value());
            if let Some(c) = seg.cone_values_mut() {
                c.pmi_top_diameter.dimension = d;
            }
        }
    }
    seg
}

fn torus_from(id: u64, s: &RecognisedSegment, design: &dyn HoleDesign) -> SegmentSignature {
    let mut base = base_from(id, HoleFaceType::Torus, s, design);
    let (minor, major, top, sweep) = s.torus.unwrap_or_default();
    let mut t = TorusData::new();
    t.radial_change = changing_radius(s);
    t.minor = Dc::exact(minor);
    t.major = Dc::exact(major);
    t.top_angle = Dc::exact(top);
    t.sweep = Dc::exact(sweep);
    t.invalidate_cache();
    let mut seg = SegmentSignature {
        base: base.clone(),
        kind: SegmentKind::Torus(t),
    };
    let missing = !seg.top_radius().is_valid() || !seg.bottom_radius().is_valid();
    let degenerate = s.top_radius.abs() < EPS / 2.0 && s.bottom_radius.abs() < EPS / 2.0;
    if missing || degenerate {
        if let Some(g) = base.geometry.as_mut()
            && !g.issues.contains(&GeometryIssue::TorusWithoutData)
        {
            g.issues.push(GeometryIssue::TorusWithoutData);
        }
        seg.base = base;
    }
    seg
}

/// `FlatSegmentSignature(id, face, normal, top, bottom)`.
fn flat_from(id: u64, s: &RecognisedSegment, design: &dyn HoleDesign) -> SegmentSignature {
    let base = base_from(id, HoleFaceType::Flat, s, design);
    let radial_change = if s.top_radius - s.bottom_radius > EPS {
        RadialChange::Decreasing
    } else {
        RadialChange::Increasing
    };
    let radii = TopBottom {
        radial_change,
        top: Dc::exact(s.top_radius),
        bottom: Dc::exact(s.bottom_radius),
    };
    SegmentSignature {
        base,
        kind: SegmentKind::Flat(radii),
    }
}

impl HoleGroupSignature {
    /// `HoleGroupSignature(Hole, document, …, operations)`: the signature of a recognised hole,
    /// with the design's colours, notes, threads and PMI, and the operations that machine
    /// each segment when `operations` is given.
    #[must_use]
    pub fn from_recognised(
        hole: &recognition::Hole,
        design: &dyn HoleDesign,
        operations: Option<&dyn HoleGeometryToOperations>,
    ) -> Self {
        let mut signature = HoleSignature::new();
        signature.tolerance = 0.005;
        let shaped: Vec<&RecognisedSegment> = hole
            .segments
            .iter()
            .filter(|s| s.kind != RecognisedKind::Flat)
            .collect();
        let roles = segment_roles(&shaped);
        let mut shaped_index = 0;
        for s in &hole.segments {
            let id = u64::from(s.id);
            let pmi = design.segment_pmi(&faces_of(s));
            let seg = match s.kind {
                RecognisedKind::Flat => flat_from(id, s, design),
                kind => {
                    let r = roles[shaped_index];
                    shaped_index += 1;
                    match kind {
                        RecognisedKind::Cylinder => cylinder_from(id, s, design, pmi.as_ref(), r),
                        RecognisedKind::Cone => cone_from(id, s, design, pmi.as_ref(), r),
                        _ => torus_from(id, s, design),
                    }
                }
            };
            signature.next_segment_id = signature.next_segment_id.max(id + 1);
            signature.push_segment(seg);
        }
        let codes = hole
            .codes
            .iter()
            .filter_map(|c| match c {
                HoleCode::ErrorMissingFlatFace => Some(GroupHoleCode::MissingFlatFace),
                HoleCode::WarningBottomFaceNotPerpendicular => {
                    Some(GroupHoleCode::BottomFaceNotPerpendicular)
                }
                _ => None,
            })
            .collect();
        let mut g = Self {
            signature,
            top: v(hole.top),
            normal: v(hole.normal),
            codes,
            split: hole.partial,
            thread_diameter_override: None,
        };
        g.check_and_add_fillet_for_counterbore_pmi();
        g.signature.set_hole_type(if hole.hole_type == 1 {
            HoleType::Through
        } else {
            HoleType::Blind
        });
        g.signature.repair_threaded_through();
        g.signature.update_cylinder_full_heights();
        if let Some(ops) = operations {
            g.add_hole_operations(ops);
        }
        g.signature.set_is_valid(true);
        g
    }

    fn face(&self, i: usize) -> HoleFaceType {
        self.signature.segments[i].base.face_type
    }

    /// `checkAndAddFilletForCounterborePMI`: from the bottom up, a cylinder with a PMI
    /// counterbore radius gets its lower fillet; a torus below it is replaced by that fillet,
    /// which takes over the torus faces, as the flat after it takes over the flat faces.
    fn check_and_add_fillet_for_counterbore_pmi(&mut self) {
        let sig = &mut self.signature;
        for i in (0..sig.segments.len()).rev() {
            let normal = match &sig.segments[i] {
                SegmentSignature {
                    kind: SegmentKind::Cylinder(c),
                    base,
                } if has_pmi_counterbore_radius(c) => base.geometry.as_ref().map(|g| g.normal),
                _ => continue,
            };
            let mut torus_faces = Vec::new();
            let mut flat_faces = Vec::new();
            let n = sig.segments.len();
            if i + 1 < n && sig.segments[i + 1].base.face_type == HoleFaceType::Torus {
                torus_faces = geometry_faces(&sig.segments[i + 1]);
                if i + 2 < n && sig.segments[i + 2].base.face_type == HoleFaceType::Flat {
                    flat_faces = geometry_faces(&sig.segments[i + 2]);
                }
                sig.remove_segment(i + 1);
            }
            sig.add_lower_fillet_for_counterbore_pmi(i);
            let normal = normal.unwrap_or(Vector3::new(0.0, 0.0, 1.0));
            for (offset, faces, face) in [
                (1, &torus_faces, HoleFaceType::Torus),
                (2, &flat_faces, HoleFaceType::Flat),
            ] {
                let n = sig.segments.len();
                if i + offset < n && !faces.is_empty() {
                    let s = &mut sig.segments[i + offset];
                    if s.base.face_type == face && !s.base.has_source_geometry() {
                        s.base.geometry = Some(SegmentGeometry {
                            faces: faces.clone(),
                            normal,
                            thread_data: None,
                            issues: Vec::new(),
                        });
                    }
                }
            }
        }
    }

    /// `addHoleOperations`: each segment adds the operations of its faces and of its top and
    /// `setThreadDiameter`.
    pub fn set_thread_diameter(&mut self, diameter: f64) {
        self.thread_diameter_override = Some(diameter);
    }

    /// `getThreadDiameterHelper`: of the cylinders among `indices` (the hole's bottom left
    /// out), the one with the smallest bottom radius, a radius counting as smaller only when
    /// it is more than 1e-5 below; its index (-1 when none) and diameter.
    #[must_use]
    pub fn thread_diameter_helper(&self, indices: &BTreeSet<HoleGeometryIndex>) -> (i32, f64) {
        let mut best = f64::MAX;
        let mut index = -1;
        let n = self.signature.segments.len();
        for g in indices {
            if usize::try_from(g.index).ok() == Some(n) {
                continue;
            }
            let Ok(i) = usize::try_from(g.index) else {
                continue;
            };
            let Some(seg) = self.signature.segments.get(i) else {
                continue;
            };
            if seg.base.face_type != HoleFaceType::Cylinder {
                continue;
            }
            let r = seg.bottom_radius().nominal;
            if r - best < -1e-5 {
                best = r;
                index = g.index;
            }
        }
        (index, best + best)
    }

    /// `getThreadDiameter`: the diameter set by hand, else that of the narrowest cylinder
    /// among `indices`, none when there is none.
    #[must_use]
    pub fn thread_diameter(&self, indices: &BTreeSet<HoleGeometryIndex>) -> Option<f64> {
        if let Some(d) = self.thread_diameter_override {
            return Some(d);
        }
        let (index, d) = self.thread_diameter_helper(indices);
        (index != -1).then_some(d)
    }

    /// `getPMIThreadData`: of the threaded cylinders whose thread comes from PMI and names a
    /// category and designation, the library thread with the smallest minor diameter (the
    /// first on equal ones).
    #[must_use]
    pub fn pmi_thread_data<'a>(&self, library: &'a ThreadDataLibrary) -> Option<&'a ThreadData> {
        let mut best: Option<&ThreadData> = None;
        for seg in &self.signature.segments {
            let Some(c) = seg.cylinder_data() else {
                continue;
            };
            if !c.is_threaded() || c.thread_matching != DimensionMatchingType::Pmi {
                continue;
            }
            let t = &c.pmi_thread;
            if t.category.is_empty() || t.designation.is_empty() {
                continue;
            }
            if let Some(td) = library.thread_data(&t.category, &t.designation, &t.thread_class)
                && best.is_none_or(|b| b.minor_diameter_low > td.minor_diameter_low)
            {
                best = Some(td);
            }
        }
        best
    }

    /// `getThreadData`: of the threads the hole's faces are modelled with, the one with the
    /// smallest minor diameter (the first on equal ones).
    #[must_use]
    pub fn thread_data(&self) -> Option<&ThreadData> {
        let mut best: Option<&ThreadData> = None;
        for seg in &self.signature.segments {
            if !seg.base.has_source_geometry() {
                continue;
            }
            let Some(td) = seg
                .base
                .geometry
                .as_ref()
                .and_then(|g| g.thread_data.as_ref())
            else {
                continue;
            };
            if best.is_none_or(|b| b.minor_diameter_low > td.minor_diameter_low) {
                best = Some(td);
            }
        }
        best
    }

    /// bottom contour edges to the ones it has.
    pub fn add_hole_operations(&mut self, map: &dyn HoleGeometryToOperations) {
        for s in &mut self.signature.segments {
            let faces = geometry_faces(s);
            let SegmentOperations {
                mut operations,
                mut top_operations,
                mut bottom_operations,
            } = s.base.ops.clone();
            operations.extend(map.operation_ids(OperationGeometry::Faces(&faces)));
            top_operations.extend(map.operation_ids(OperationGeometry::ContourEdges {
                faces: &faces,
                top: true,
            }));
            bottom_operations.extend(map.operation_ids(OperationGeometry::ContourEdges {
                faces: &faces,
                top: false,
            }));
            s.base.ops = SegmentOperations {
                operations,
                top_operations,
                bottom_operations,
            };
        }
    }

    fn any_geometry(&self, f: impl Fn(&SegmentGeometry) -> bool) -> bool {
        self.signature
            .segments
            .iter()
            .any(|s| s.base.geometry.as_ref().is_some_and(&f))
    }

    /// `hasLargeFaceWarning`.
    #[must_use]
    pub fn has_large_face_warning(&self) -> bool {
        self.any_geometry(|g| g.issues.contains(&GeometryIssue::LargeFace))
    }

    /// `hasSplitFaceWarning`.
    #[must_use]
    pub fn has_split_face_warning(&self) -> bool {
        self.any_geometry(|g| g.issues.contains(&GeometryIssue::SplitFace))
    }

    /// `hasUnknownEndTypeError`.
    #[must_use]
    pub fn has_unknown_end_type_error(&self) -> bool {
        self.any_geometry(|g| g.issues.contains(&GeometryIssue::UnknownEndType))
    }

    /// `hasTorusWithoutDataError`.
    #[must_use]
    pub fn has_torus_without_data_error(&self) -> bool {
        self.any_geometry(|g| g.issues.contains(&GeometryIssue::TorusWithoutData))
    }

    /// `hasMissingFlatFaceError`.
    #[must_use]
    pub fn has_missing_flat_face_error(&self) -> bool {
        self.codes.contains(&GroupHoleCode::MissingFlatFace)
    }

    /// `hasBottomFaceNotPerpendicularWarning`.
    #[must_use]
    pub fn has_bottom_face_not_perpendicular_warning(&self) -> bool {
        self.codes
            .contains(&GroupHoleCode::BottomFaceNotPerpendicular)
    }

    /// `hasSharedOperationsWarning`: never raised.
    #[must_use]
    pub fn has_shared_operations_warning(&self) -> bool {
        false
    }

    /// `hasOperations`: some segment is machined.
    #[must_use]
    pub fn has_operations(&self) -> bool {
        self.signature
            .segments
            .iter()
            .any(|s| s.base.has_operations())
    }

    /// `hasErrors`.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.has_unknown_end_type_error()
            || self.has_torus_without_data_error()
            || self.has_missing_flat_face_error()
    }

    /// `hasWarnings`.
    #[must_use]
    pub fn has_warnings(&self) -> bool {
        self.has_shared_operations_warning()
            || self.has_split_face_warning()
            || self.has_large_face_warning()
            || self.has_bottom_face_not_perpendicular_warning()
    }

    /// `validate`: a recognised hole is always valid.
    pub fn validate(&mut self) {
        self.signature.set_is_valid(true);
    }

    /// `getLengthToIndex`: the summed heights of the segments above `index` (an invalid height
    /// counts 0).
    #[must_use]
    pub fn length_to_index(&self, index: usize) -> f64 {
        self.signature.segments[..index.min(self.signature.segments.len())]
            .iter()
            .map(|s| {
                let h = s.height();
                if h.is_valid() { h.nominal } else { 0.0 }
            })
            .sum()
    }

    /// `getTotalLength`.
    #[must_use]
    pub fn total_length(&self) -> f64 {
        self.length_to_index(self.signature.segments.len())
    }

    /// `getBottom`: the centre of the hole's bottom.
    #[must_use]
    pub fn bottom(&self) -> Vector3 {
        let l = self.total_length();
        Vector3::new(
            self.top.x - self.normal.x * l,
            self.top.y - self.normal.y * l,
            self.top.z - self.normal.z * l,
        )
    }

    /// `reverseHole`: the top moves to the bottom, the normal turns round, and so do the
    /// segments.
    pub fn reverse_hole(&mut self) {
        self.top = self.bottom();
        self.normal = Vector3::new(-self.normal.x, -self.normal.y, -self.normal.z);
        self.signature.reverse_hole();
    }

    /// `holeTypeMatches`: the same number of segments, the same hole type and the same face
    /// type at the bottom.
    #[must_use]
    pub fn hole_type_matches_group(&self, o: &HoleSignature) -> bool {
        let (a, b) = (&self.signature, o);
        if a.segments.len() != b.segments.len()
            || a.hole_type != b.hole_type
            || a.segments.is_empty()
        {
            return false;
        }
        self.face(a.segments.len() - 1) == b.segments[b.segments.len() - 1].base.face_type
    }

    /// `matches`: with the recognised-hole tolerance when none is given, the hole signatures
    /// match; with `orientation`, so do the normals; the codes are the same, and the split
    /// states are too when split faces are compared.
    pub fn matches(
        &self,
        o: &HoleGroupSignature,
        opts: &HoleMatchingOptions,
    ) -> Result<bool, BadOptionalAccess> {
        let mut opts = *opts;
        if opts.tolerance.is_none() {
            opts.tolerance = Some(GROUP_TOLERANCE);
        }
        if !HoleSignature::matches_view(self, o, &opts)? {
            return Ok(false);
        }
        if opts.orientation && !approx_equal(self.normal, o.normal, NORMAL_EPS) {
            return Ok(false);
        }
        if self.codes != o.codes {
            return Ok(false);
        }
        Ok(self.split == o.split || !opts.check_split_face)
    }
}

fn approx_equal(a: Vector3, b: Vector3, tol: f64) -> bool {
    (a.x - b.x).abs() < tol && (a.y - b.y).abs() < tol && (a.z - b.z).abs() < tol
}

fn has_pmi_counterbore_radius(c: &CylinderData) -> bool {
    let d = &c.pmi_counterbore_radius.dimension;
    d.has_nominal_value() || d.is_undefined()
}

fn geometry_faces(s: &SegmentSignature) -> Vec<u64> {
    s.base
        .geometry
        .as_ref()
        .map(|g| g.faces.clone())
        .unwrap_or_default()
}

impl HoleSignatureView for HoleGroupSignature {
    fn signature(&self) -> &HoleSignature {
        &self.signature
    }

    fn has_errors(&self) -> bool {
        HoleGroupSignature::has_errors(self)
    }

    fn hole_type_matches(&self, o: &dyn HoleSignatureView) -> bool {
        self.hole_type_matches_group(o.signature())
    }
}

impl HoleSignatureViewMut for HoleGroupSignature {
    fn signature_mut(&mut self) -> &mut HoleSignature {
        &mut self.signature
    }

    fn reverse_hole(&mut self) {
        HoleGroupSignature::reverse_hole(self);
    }

    fn as_view(&self) -> &dyn HoleSignatureView {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use recognition::{Hole, RadialChange as Rc};

    fn seg(
        kind: RecognisedKind,
        id: u32,
        top: f64,
        bottom: f64,
        z0: f64,
        z1: f64,
        face: usize,
    ) -> RecognisedSegment {
        RecognisedSegment {
            kind,
            faces: vec![face],
            top_radius: top,
            bottom_radius: bottom,
            top_point: [0.0, 0.0, z0],
            bottom_point: [0.0, 0.0, z1],
            flat_normal: [0.0, 0.0, 1.0],
            torus: None,
            radial_change: Rc::Constant,
            id,
            codes: Vec::new(),
            split: false,
            boss: false,
            ends: (1, 1),
        }
    }

    /// A through hole: a 12 mm counterbore 5 deep, its flat, then a 6 mm bore 10 deep.
    fn counterbored() -> Hole {
        Hole {
            body: 0,
            segments: vec![
                seg(RecognisedKind::Cylinder, 0, 6.0, 6.0, 0.0, -5.0, 10),
                seg(RecognisedKind::Flat, 1, 6.0, 3.0, -5.0, -5.0, 11),
                seg(RecognisedKind::Cylinder, 2, 3.0, 3.0, -5.0, -15.0, 12),
            ],
            top: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            hole_type: 1,
            codes: Vec::new(),
            partial: false,
        }
    }

    #[test]
    fn a_wider_cylinder_over_a_narrower_one_is_a_counterbore() {
        let h = counterbored();
        let shaped: Vec<&RecognisedSegment> = h
            .segments
            .iter()
            .filter(|s| s.kind != RecognisedKind::Flat)
            .collect();
        let r = segment_roles(&shaped);
        assert!(r[0].counterbore && !r[0].countersink);
        assert!(!r[1].counterbore);
        let cone = seg(RecognisedKind::Cone, 0, 6.0, 3.0, 0.0, -3.0, 1);
        let bore = seg(RecognisedKind::Cylinder, 1, 3.0, 3.0, -3.0, -9.0, 2);
        assert!(segment_roles(&[&cone, &bore])[0].countersink);
    }

    #[test]
    fn a_recognised_hole_becomes_a_valid_through_signature() {
        let g = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, None);
        let faces: Vec<HoleFaceType> = g
            .signature
            .segments
            .iter()
            .map(|s| s.base.face_type)
            .collect();
        assert_eq!(
            faces,
            vec![
                HoleFaceType::Cylinder,
                HoleFaceType::Flat,
                HoleFaceType::Cylinder
            ]
        );
        assert_eq!(g.signature.hole_type, HoleType::Through);
        assert!(g.signature.valid_flag && !g.has_errors() && !g.has_warnings());
        assert!((g.total_length() - 15.0).abs() < 1e-12);
        let opts = HoleMatchingOptions::default();
        let other = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, None);
        assert!(g.matches(&other, &opts).unwrap());
    }

    #[test]
    fn codes_and_reversal_follow_the_hole() {
        let mut h = counterbored();
        h.codes.push(HoleCode::ErrorMissingFlatFace);
        let mut g = HoleGroupSignature::from_recognised(&h, &NoDesign, None);
        assert!(g.has_missing_flat_face_error() && g.has_errors());
        g.reverse_hole();
        assert_eq!((g.top.z, g.normal.z), (-15.0, -1.0));
        let plain = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, None);
        let mut flipped = plain.clone();
        flipped.normal = Vector3::new(0.0, 1.0, 0.0);
        let oriented = HoleMatchingOptions {
            orientation: true,
            ..HoleMatchingOptions::default()
        };
        assert!(
            plain
                .matches(&flipped, &HoleMatchingOptions::default())
                .unwrap()
        );
        assert!(!plain.matches(&flipped, &oriented).unwrap());
    }

    fn td(designation: &str, minor_low: f64) -> ThreadData {
        ThreadData {
            designation: designation.into(),
            thread_class: "6H".into(),
            minor_diameter_low: minor_low,
            minor_diameter_high: minor_low + 0.3,
            major_diameter: minor_low + 1.6,
            pitch: 1.0,
            extra: None,
        }
    }

    #[test]
    fn thread_diameter_is_the_narrowest_cylinder_unless_set() {
        use super::super::operation::GeometryType;
        let mut g = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, None);
        let idx = |i| HoleGeometryIndex::new(i, i, GeometryType::CircularFace);
        // Both cylinders, the flat and the hole's bottom (index 3): the 6 mm bore wins.
        let all = BTreeSet::from([idx(0), idx(1), idx(2), idx(3)]);
        assert_eq!(g.thread_diameter_helper(&all), (2, 6.0));
        assert_eq!(g.thread_diameter(&BTreeSet::from([idx(0)])), Some(12.0));
        assert_eq!(g.thread_diameter(&BTreeSet::from([idx(1), idx(3)])), None);
        g.set_thread_diameter(5.0);
        assert_eq!(g.thread_diameter(&BTreeSet::new()), Some(5.0));
    }

    #[test]
    fn modelled_thread_data_is_the_smallest_minor_diameter() {
        let mut g = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, None);
        assert!(g.thread_data().is_none());
        for (i, t) in [(0, td("M12", 10.1)), (2, td("M6", 4.9))] {
            g.signature.segments[i]
                .base
                .geometry
                .as_mut()
                .unwrap()
                .thread_data = Some(t);
        }
        assert_eq!(g.thread_data().map(|t| t.designation.as_str()), Some("M6"));
        assert!(g.pmi_thread_data(&ThreadDataLibrary::default()).is_none());
    }

    struct Ops;
    impl HoleGeometryToOperations for Ops {
        fn operation_ids(&self, g: OperationGeometry<'_>) -> BTreeSet<i32> {
            match g {
                OperationGeometry::Faces(f) if f == [12] => BTreeSet::from([7]),
                OperationGeometry::ContourEdges { top: true, .. } => BTreeSet::from([9]),
                _ => BTreeSet::new(),
            }
        }
    }

    #[test]
    fn operations_come_from_faces_and_contour_edges() {
        let g = HoleGroupSignature::from_recognised(&counterbored(), &NoDesign, Some(&Ops));
        let ops = &g.signature.segments[2].base.ops;
        assert_eq!(ops.operations, BTreeSet::from([7]));
        assert_eq!(ops.top_operations, BTreeSet::from([9]));
        assert!(g.has_operations());
    }
}
