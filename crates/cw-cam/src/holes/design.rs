//! What the design says about a recognised segment: the PMI attached to its faces, read into
//! the segment signature (`updatePMI…FromDesign`, `PMIToleranceSignature(PMITolerances, …)`).
//!
//! Every length here is in millimetres, the unit of hole signatures.

use super::dimension::{DimensionConstraint as Dc, DimensionType};
use super::pmi::{PmiTolerance, PmiToleranceType};
use super::segment::{DimensionMatchingType, format_get_double};
use super::segment_signature::{CylinderData, SegmentSignature};
use super::thread::ThreadDirection;
use super::thread_data::thread_data_library;

/// The thread category whose sizes are in millimetres.
const ISO_METRIC: &str = "ISO Metric profile";
/// The thread category whose sizes are in inches.
const ANSI_UNIFIED: &str = "ANSI Unified Screw Threads";

/// Millimetres per inch.
const MM_PER_INCH: f64 = 25.4;

/// The PMI hole type of a countersink note (`ePMIHoleType`).
pub const PMI_HOLE_TYPE_COUNTERSINK: i32 = 3;

/// The tolerances of a design dimension or note value (`PMITolerances`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DesignTolerances {
    /// The design tolerance type: 0 symmetric, 1 deviation, 2 and 3 limits, 4 maximum,
    /// 5 minimum, 6 to 9 limits and fits.
    pub tolerance_type: Option<u32>,
    pub upper: Option<f64>,
    pub lower: Option<f64>,
    /// The fit designation of a limits-and-fits tolerance.
    pub tolerance_class: String,
}

/// A design value with its optional tolerances.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DesignValue {
    pub value: f64,
    pub tolerances: Option<DesignTolerances>,
}

impl DesignValue {
    #[must_use]
    pub fn new(value: f64) -> Self {
        Self {
            value,
            tolerances: None,
        }
    }
}

/// A hole/thread note in the design (`PMIHoleThreadNoteData`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DesignHoleNote {
    /// The PMI hole type (`ePMIHoleType`); [`PMI_HOLE_TYPE_COUNTERSINK`] for a countersink.
    pub hole_type: i32,
    pub is_counterbore: bool,
    pub counterbore_diameter: Option<DesignValue>,
    pub counterbore_depth: Option<DesignValue>,
    pub counterbore_radius: Option<DesignValue>,
    pub countersink_diameter: Option<DesignValue>,
    /// The countersink angle, in radians.
    pub countersink_angle: Option<f64>,
    /// `hasThrough` and `isThrough`.
    pub through: Option<bool>,
    pub depth: Option<DesignValue>,
    pub is_threaded: bool,
    pub thread_designation: String,
    /// The thread size as text, read up to any opening parenthesis.
    pub thread_size: String,
    pub thread_class: String,
    pub left_handed_thread: bool,
    /// `hasThreadedThrough` and `isThreadedThrough`.
    pub threaded_through: Option<bool>,
    pub thread_depth: Option<DesignValue>,
}

/// The PMI attached to the faces of a segment (`getSegmentPMIData`).
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum SegmentPmi {
    /// A dimension (`PMIDimensionData`): its nominal distance and tolerances.
    Dimension {
        nominal_distance: Option<f64>,
        tolerances: Option<DesignTolerances>,
    },
    /// A hole/thread note.
    HoleNote(DesignHoleNote),
}

impl SegmentPmi {
    fn note(&self) -> Option<&DesignHoleNote> {
        match self {
            SegmentPmi::HoleNote(n) => Some(n),
            SegmentPmi::Dimension { .. } => None,
        }
    }
}

impl PmiTolerance {
    /// `PMIToleranceSignature(const PMITolerances&, optional<double> nominal)`.
    #[must_use]
    pub fn from_design(t: &DesignTolerances, nominal: Option<f64>) -> Self {
        let Some(design_type) = t.tolerance_type else {
            return Self::empty();
        };
        let kind = match design_type {
            0 => PmiToleranceType::Symmetric,
            1 => PmiToleranceType::Deviation,
            2 | 3 => PmiToleranceType::Limits,
            4 => PmiToleranceType::Max,
            5 => PmiToleranceType::Min,
            6..=9 => PmiToleranceType::LimitsFits,
            _ => PmiToleranceType::None,
        };
        if t.upper.is_none() && t.lower.is_none() {
            return match kind {
                PmiToleranceType::Max | PmiToleranceType::Min => Self {
                    kind,
                    ..Self::empty()
                },
                _ => Self::empty(),
            };
        }
        let upper = t.upper.unwrap_or(0.0);
        let lower = t.lower.unwrap_or(0.0);
        match kind {
            PmiToleranceType::Symmetric => Self::symmetric(upper.abs()),
            PmiToleranceType::Deviation => Self::deviation(upper, lower),
            PmiToleranceType::Limits => match nominal {
                Some(n) => Self::limits(n + lower, n + upper),
                None => Self::empty(),
            },
            PmiToleranceType::Max => Self::max(),
            PmiToleranceType::Min => Self::min(),
            PmiToleranceType::LimitsFits => Self::limits_fits(&t.tolerance_class),
            _ => Self::empty(),
        }
    }
}

/// Sets a PMI dimension to a design value: the exact value, a tolerance that takes part, and
/// the design tolerances (or an empty tolerance).
fn set_from_design(target: &mut super::pmi::PmiDimension, v: &DesignValue) {
    target.dimension = Dc::exact(v.value);
    target.has_tolerance_flag = true;
    target.tolerance = match &v.tolerances {
        Some(t) => PmiTolerance::from_design(t, Some(v.value)),
        None => PmiTolerance::empty(),
    };
}

/// The roles a recognised segment plays in its hole (`Segment::isCounterbore`,
/// `isCountersink`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SegmentRoles {
    pub counterbore: bool,
    pub countersink: bool,
}

/// `updatePMIDiameterFromDesign`: the PMI diameter of a cylinder, from a counterbore note on a
/// counterbore segment, or else from a dimension with a nominal distance.
pub fn update_pmi_diameter(
    c: &mut CylinderData,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> bool {
    let Some(pmi) = pmi else {
        c.radius_matching = DimensionMatchingType::Geometry;
        return false;
    };
    let value = match pmi.note() {
        Some(note) if roles.counterbore && note.is_counterbore => note.counterbore_diameter.clone(),
        _ => match pmi {
            SegmentPmi::Dimension {
                nominal_distance: Some(n),
                tolerances,
            } => Some(DesignValue {
                value: *n,
                tolerances: tolerances.clone(),
            }),
            _ => None,
        },
    };
    let Some(v) = value else {
        c.radius_matching = DimensionMatchingType::Geometry;
        return false;
    };
    c.radius_matching = DimensionMatchingType::Pmi;
    set_from_design(&mut c.pmi_diameter, &v);
    true
}

/// `updatePMIDepthFromDesign`: the PMI depth of a cylinder from a hole note: the counterbore
/// depth on a counterbore segment; otherwise a through note, or the depth.
pub fn update_pmi_depth(
    c: &mut CylinderData,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> bool {
    let Some(note) = pmi.and_then(SegmentPmi::note) else {
        c.height_matching = DimensionMatchingType::Geometry;
        return false;
    };
    let value = if roles.counterbore && note.counterbore_depth.is_some() {
        note.counterbore_depth.clone()
    } else {
        if note.through == Some(true) {
            c.height_matching = DimensionMatchingType::Pmi;
            c.pmi_depth_through = true;
            return true;
        }
        note.depth.clone()
    };
    let Some(v) = value else {
        c.height_matching = DimensionMatchingType::Geometry;
        return false;
    };
    c.height_matching = DimensionMatchingType::Pmi;
    set_from_design(&mut c.pmi_depth, &v);
    true
}

/// `updatePMIFilletRadiusFromDesign`: the counterbore fillet radius of a counterbore segment.
pub fn update_pmi_fillet_radius(
    c: &mut CylinderData,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> bool {
    let Some(note) = pmi.and_then(SegmentPmi::note) else {
        return false;
    };
    if !roles.counterbore {
        return false;
    }
    let Some(v) = &note.counterbore_radius else {
        return false;
    };
    set_from_design(&mut c.pmi_counterbore_radius, v);
    true
}

/// `updatePMIThreadFromDesign`: the PMI thread of a cylinder from a threaded hole note in an
/// ISO metric or ANSI unified category, and its PMI thread depth.
pub fn update_pmi_thread(
    c: &mut CylinderData,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> bool {
    let Some(note) = pmi.and_then(SegmentPmi::note) else {
        return false;
    };
    if !note.is_threaded || (roles.counterbore && note.is_counterbore) {
        return false;
    }
    if note.thread_designation.is_empty() {
        return false;
    }
    let library = thread_data_library();
    let category = library.category_of_designation(&note.thread_designation);
    let mm_per_unit = if category == ISO_METRIC {
        1.0
    } else if category == ANSI_UNIFIED {
        MM_PER_INCH
    } else {
        return false;
    };
    c.thread_matching = DimensionMatchingType::Pmi;
    let t = &mut c.pmi_thread;
    t.set_is_threaded(true);
    t.is_thread_defined = true;
    let size_text = note.thread_size.split('(').next().unwrap_or_default();
    t.set_size(format_get_double(size_text).unwrap_or(0.0) * mm_per_unit);
    t.direction = if note.left_handed_thread {
        ThreadDirection::Left
    } else {
        ThreadDirection::Right
    };
    t.set_category_name(&category);
    if let Some(i) = t
        .available_designations
        .iter()
        .position(|d| *d == note.thread_designation)
    {
        t.set_designation_index(i32::try_from(i).unwrap_or(-1));
    }
    t.set_class(&note.thread_class);
    c.has_pmi_thread_depth = true;
    if note.threaded_through == Some(true) {
        c.pmi_thread_depth.dimension = Dc::custom();
    } else if let Some(v) = &note.thread_depth {
        set_from_design(&mut c.pmi_thread_depth, v);
    } else {
        c.pmi_thread_depth.dimension = Dc::none();
    }
    true
}

/// `ConeSegmentSignature::updatePMIFromDesign`: the countersink diameter and angle of a cone,
/// from a countersink note on a countersink segment, or from any note with a countersink
/// diameter.
pub fn update_cone_pmi(
    s: &mut SegmentSignature,
    pmi: Option<&SegmentPmi>,
    roles: SegmentRoles,
) -> bool {
    let Some(cone) = s.cone_values_mut() else {
        return false;
    };
    let note = pmi.and_then(SegmentPmi::note);
    let has_diameter = note.is_some_and(|n| n.countersink_diameter.is_some());
    let take = match note {
        Some(n) if n.hole_type == PMI_HOLE_TYPE_COUNTERSINK => roles.countersink,
        _ => has_diameter,
    };
    let Some(note) = note.filter(|_| take) else {
        cone.matching = DimensionMatchingType::Geometry;
        return false;
    };
    let v = note.countersink_diameter.clone().unwrap_or_default();
    cone.has_angle = true;
    match note.countersink_angle {
        Some(a) => {
            cone.pmi_cone_angle.set_type(DimensionType::Exact);
            cone.pmi_cone_angle.set_exact_value(a);
        }
        None => cone.pmi_cone_angle.set_type(DimensionType::None),
    }
    cone.matching = DimensionMatchingType::Pmi;
    set_from_design(&mut cone.pmi_top_diameter, &v);
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tol(kind: u32, upper: Option<f64>, lower: Option<f64>) -> DesignTolerances {
        DesignTolerances {
            tolerance_type: Some(kind),
            upper,
            lower,
            tolerance_class: "H7".into(),
        }
    }

    #[test]
    fn design_tolerances_map_to_signature_kinds() {
        let s = PmiTolerance::from_design(&tol(0, Some(-0.1), Some(0.1)), None);
        assert_eq!((s.kind, s.upper), (PmiToleranceType::Symmetric, Some(0.1)));
        let d = PmiTolerance::from_design(&tol(1, Some(0.2), Some(-0.1)), None);
        assert_eq!((d.upper, d.lower), (Some(0.2), Some(-0.1)));
        let l = PmiTolerance::from_design(&tol(3, Some(0.2), Some(-0.1)), Some(10.0));
        assert_eq!(
            (l.kind, l.minimum, l.maximum),
            (PmiToleranceType::Limits, Some(9.9), Some(10.2))
        );
        // Limits need the nominal; without one the tolerance stays empty.
        assert_eq!(
            PmiTolerance::from_design(&tol(2, Some(0.2), None), None).kind,
            PmiToleranceType::None
        );
        assert_eq!(
            PmiTolerance::from_design(&tol(4, None, None), None).kind,
            PmiToleranceType::Max
        );
        assert_eq!(
            PmiTolerance::from_design(&tol(1, None, None), None).kind,
            PmiToleranceType::None
        );
        let f = PmiTolerance::from_design(&tol(8, Some(0.0), None), None);
        assert_eq!(f.designation.as_deref(), Some("H7"));
        assert_eq!(
            PmiTolerance::from_design(&tol(10, Some(1.0), None), None).kind,
            PmiToleranceType::None
        );
    }

    #[test]
    fn counterbore_note_feeds_the_diameter_only_on_a_counterbore() {
        let note = SegmentPmi::HoleNote(DesignHoleNote {
            is_counterbore: true,
            counterbore_diameter: Some(DesignValue::new(12.0)),
            ..DesignHoleNote::default()
        });
        let mut c = CylinderData::default();
        let cb = SegmentRoles {
            counterbore: true,
            countersink: false,
        };
        assert!(update_pmi_diameter(&mut c, Some(&note), cb));
        assert_eq!(c.radius_matching, DimensionMatchingType::Pmi);
        assert_eq!(c.pmi_diameter.dimension, Dc::exact(12.0));
        let mut plain = CylinderData::default();
        assert!(!update_pmi_diameter(
            &mut plain,
            Some(&note),
            SegmentRoles::default()
        ));
        assert_eq!(plain.radius_matching, DimensionMatchingType::Geometry);
    }

    #[test]
    fn a_through_note_sets_a_through_depth() {
        let note = SegmentPmi::HoleNote(DesignHoleNote {
            through: Some(true),
            ..DesignHoleNote::default()
        });
        let mut c = CylinderData::default();
        assert!(update_pmi_depth(
            &mut c,
            Some(&note),
            SegmentRoles::default()
        ));
        assert!(c.pmi_depth_is_through());
        let dim = SegmentPmi::Dimension {
            nominal_distance: Some(5.0),
            tolerances: None,
        };
        assert!(!update_pmi_depth(
            &mut CylinderData::default(),
            Some(&dim),
            SegmentRoles::default()
        ));
    }
}
