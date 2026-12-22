//! The settings of each analysis type and the rules their setters follow
//! (design-structure.md §15).
//!
//! No value is clamped into its range: a checked value outside it makes the setter fail
//! with code 3 and changes nothing. The same rules apply on an input and on an existing
//! analysis, with two differences on an existing analysis: a setter given the current value
//! succeeds without an edit, and a new maximum tool radius is narrowed to single precision
//! before it is compared with, and copied into, the minimum radius.

use serde::{Deserialize, Serialize};

use crate::error::{DesignError, DesignResult};
use crate::types::{Color, IDENTITY, Transform};

/// The analysis types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum AnalysisKind {
    /// `AccessibilityAnalysis`.
    Accessibility,
    /// `CurvatureCombAnalysis`.
    CurvatureComb,
    /// `CurvatureMapAnalysis`.
    CurvatureMap,
    /// `DraftAnalysis`.
    Draft,
    /// `IsoCurveAnalysis`.
    IsoCurve,
    /// `MinimumRadiusAnalysis`.
    MinimumRadius,
    /// `SectionAnalysis`.
    Section,
    /// `ZebraAnalysis`.
    Zebra,
    /// `EnvironmentMapAnalysis`.
    EnvironmentMap,
}

/// `AccessibilityDirectionModes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DirectionMode {
    /// Along the direction entity.
    One = 0,
    /// Against it.
    Flipped = 1,
    /// Both ways.
    Both = 2,
}

/// `CurvatureMapAnalysisTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CurvatureMapType {
    /// Gaussian curvature.
    Gaussian = 0,
    /// Principal minimum curvature.
    PrincipalMinimum = 1,
    /// Principal maximum curvature.
    PrincipalMaximum = 2,
}

/// `CurvatureMapDisplayTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CurvatureMapDisplay {
    /// A smooth colour ramp.
    Smooth = 0,
    /// Colour bands.
    Bands = 1,
}

/// `IsoCurveUVDirections`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum UvDirection {
    /// Both directions.
    Both = 0,
    /// U only.
    U = 1,
    /// V only.
    V = 2,
}

/// The settings of one analysis.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Settings {
    /// Accessibility.
    Accessibility {
        /// `directionMode`.
        direction_mode: DirectionMode,
        /// `opacity` (0–100).
        opacity: i32,
    },
    /// Curvature comb.
    CurvatureComb {
        /// `density` (2–100).
        density: i32,
        /// `scale` (≥ 0).
        scale: f64,
    },
    /// Curvature map.
    CurvatureMap {
        /// `mapType`.
        map_type: CurvatureMapType,
        /// `displayType`.
        display_type: CurvatureMapDisplay,
        /// `threshold`.
        threshold: f64,
        /// `isHighQuality`.
        high_quality: bool,
        /// `opacity`.
        opacity: i32,
    },
    /// Draft.
    Draft {
        /// `draftAnglePositive` (rad).
        positive: f64,
        /// `draftAngleNegative` (rad).
        negative: f64,
        /// `isToleranceShown`.
        tolerance_shown: bool,
        /// `toleranceAnglePositive` (rad).
        tolerance_positive: f64,
        /// `toleranceAngleNegative` (rad).
        tolerance_negative: f64,
        /// `isHighQuality`.
        high_quality: bool,
        /// `opacity`.
        opacity: i32,
    },
    /// Iso-curve.
    IsoCurve {
        /// `uvDirection`.
        uv_direction: UvDirection,
        /// `quantity` (1–20).
        quantity: i32,
        /// `isCurvatureCombsShown`.
        combs_shown: bool,
        /// `curvatureCombsDensity` (2–100).
        comb_density: i32,
        /// `curvatureCombsScale` (≥ 0).
        comb_scale: f64,
    },
    /// Minimum radius.
    MinimumRadius {
        /// `maximumToolRadius` (cm, > 0).
        maximum_tool_radius: f64,
        /// `minimumRadius` (cm, 0 to the maximum tool radius).
        minimum_radius: f64,
        /// `opacity`.
        opacity: i32,
        /// `isSharpEdgesShown`.
        sharp_edges_shown: bool,
    },
    /// Section.
    Section {
        /// `distance` (cm along the cut plane's normal).
        distance: f64,
        /// `transform`: the extra placement applied to the initial position (on an
        /// analysis: a translation by the distance along the initial position's Y unless
        /// set).
        transform: Transform,
        /// `initialPosition` of an analysis: the cut plane's frame when it was created
        /// (origin, X the plane's first in-plane axis, Y the normal, Z = X × Y).
        initial: Transform,
        /// Whether a transform or cut plane was set on the analysis since it was created.
        placed: bool,
        /// The flip state of an input (each flip toggles it).
        flipped: bool,
        /// `sectionColor` (`None` = the component colour).
        color: Option<Color>,
        /// `isHatchShown`.
        hatch_shown: bool,
    },
    /// Zebra.
    Zebra {
        /// `isVertical`.
        vertical: bool,
        /// `repeats` (1–100).
        repeats: i32,
        /// `isLocked`.
        locked: bool,
        /// `isHighQuality`.
        high_quality: bool,
        /// `opacity`.
        opacity: i32,
    },
    /// Environment map.
    EnvironmentMap {
        /// `environmentID`.
        environment_id: String,
        /// `rotation` (rad).
        rotation: f64,
        /// `isMirrorApplied`.
        mirror: bool,
    },
}

/// One setter call.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Edit {
    /// `opacity`.
    Opacity(i32),
    /// `directionMode` (API value).
    DirectionMode(i32),
    /// `density` of a comb analysis.
    Density(i32),
    /// `scale` of a comb analysis.
    Scale(f64),
    /// `mapType` (API value).
    MapType(i32),
    /// `displayType` (API value).
    DisplayType(i32),
    /// `threshold`.
    Threshold(f64),
    /// `isHighQuality`.
    HighQuality(bool),
    /// `draftAnglePositive`.
    DraftPositive(f64),
    /// `draftAngleNegative`.
    DraftNegative(f64),
    /// `isToleranceShown`.
    ToleranceShown(bool),
    /// `toleranceAnglePositive`.
    TolerancePositive(f64),
    /// `toleranceAngleNegative`.
    ToleranceNegative(f64),
    /// `uvDirection` (API value).
    UvDirection(i32),
    /// `quantity`.
    Quantity(i32),
    /// `isCurvatureCombsShown`.
    CombsShown(bool),
    /// `curvatureCombsDensity`.
    CombDensity(i32),
    /// `curvatureCombsScale`.
    CombScale(f64),
    /// `maximumToolRadius`.
    MaximumToolRadius(f64),
    /// `minimumRadius`.
    MinimumRadius(f64),
    /// `isSharpEdgesShown`.
    SharpEdgesShown(bool),
    /// `distance` of a section input.
    Distance(f64),
    /// `transform` of a section.
    Transform(Transform),
    /// `flip()` of a section.
    Flip,
    /// `sectionColor`.
    SectionColor(Option<Color>),
    /// `isHatchShown`.
    HatchShown(bool),
    /// `isVertical`.
    Vertical(bool),
    /// `repeats`.
    Repeats(i32),
    /// `isLocked`.
    Locked(bool),
    /// `environmentID`.
    EnvironmentId(String),
    /// `rotation`.
    Rotation(f64),
    /// `isMirrorApplied`.
    Mirror(bool),
}

fn invalid(name: &str) -> DesignError {
    DesignError::bad_call(format!("the value of {name} is out of range"))
}

fn not_member(name: &str) -> DesignError {
    DesignError::bad_call(format!("{name} is not a property of this analysis"))
}

/// An opacity check: the comparison is unsigned, so a negative value fails too.
fn check_opacity(v: i32) -> DesignResult<i32> {
    if v as u32 > 100 {
        return Err(invalid("opacity"));
    }
    Ok(v)
}

fn check_range_i(v: i32, lo: i32, hi: i32, name: &str) -> DesignResult<i32> {
    if v < lo || v > hi {
        return Err(invalid(name));
    }
    Ok(v)
}

fn check_scale(v: f64, name: &str) -> DesignResult<f64> {
    if v.is_nan() || v < 0.0 {
        return Err(invalid(name));
    }
    Ok(v)
}

/// An angle check in degrees, made in single precision: the radians times 180, divided
/// by π, narrowed to single precision and compared by magnitude with the inclusive
/// limit. An analysis keeps the single-precision degrees and reads them back as radians;
/// an input keeps the value as given.
fn check_degrees(v: f64, limit: f32, name: &str, existing: bool) -> DesignResult<f64> {
    let degrees = (v * 180.0 / std::f64::consts::PI) as f32;
    if degrees.is_nan() || degrees.abs() > limit {
        return Err(invalid(name));
    }
    Ok(if existing {
        f64::from(degrees) * std::f64::consts::PI / 180.0
    } else {
        v
    })
}

/// The half turn about the Z axis of a frame, through its origin, as a placement.
fn half_turn_about_z(frame: &Transform) -> Transform {
    let axis = [frame[2], frame[6], frame[10]];
    let origin = [frame[3], frame[7], frame[11]];
    crate::assemblies::motion::rotation_about(axis, origin, std::f64::consts::PI)
}

fn direction_mode(v: i32) -> DesignResult<DirectionMode> {
    Ok(match v {
        0 => DirectionMode::One,
        1 => DirectionMode::Flipped,
        2 => DirectionMode::Both,
        _ => return Err(invalid("directionMode")),
    })
}

fn map_type(v: i32) -> DesignResult<CurvatureMapType> {
    Ok(match v {
        0 => CurvatureMapType::Gaussian,
        1 => CurvatureMapType::PrincipalMinimum,
        2 => CurvatureMapType::PrincipalMaximum,
        _ => return Err(invalid("mapType")),
    })
}

fn display_type(v: i32) -> DesignResult<CurvatureMapDisplay> {
    Ok(match v {
        0 => CurvatureMapDisplay::Smooth,
        1 => CurvatureMapDisplay::Bands,
        _ => return Err(invalid("displayType")),
    })
}

fn uv_direction(v: i32) -> DesignResult<UvDirection> {
    Ok(match v {
        0 => UvDirection::Both,
        1 => UvDirection::U,
        2 => UvDirection::V,
        _ => return Err(invalid("uvDirection")),
    })
}

impl Settings {
    /// The defaults of a new input of a kind (the environment map takes its values from
    /// `add`).
    #[must_use]
    pub fn defaults(kind: AnalysisKind) -> Self {
        let deg = std::f64::consts::PI / 180.0;
        match kind {
            AnalysisKind::Accessibility => Self::Accessibility {
                direction_mode: DirectionMode::One,
                opacity: 100,
            },
            AnalysisKind::CurvatureComb => Self::CurvatureComb {
                density: 50,
                scale: 10.0,
            },
            AnalysisKind::CurvatureMap => Self::CurvatureMap {
                map_type: CurvatureMapType::Gaussian,
                display_type: CurvatureMapDisplay::Smooth,
                threshold: 1.0,
                high_quality: false,
                opacity: 100,
            },
            AnalysisKind::Draft => Self::Draft {
                positive: 2.0 * deg,
                negative: -2.0 * deg,
                tolerance_shown: true,
                tolerance_positive: 0.5 * deg,
                tolerance_negative: -0.5 * deg,
                high_quality: false,
                opacity: 100,
            },
            AnalysisKind::IsoCurve => Self::IsoCurve {
                uv_direction: UvDirection::Both,
                quantity: 5,
                combs_shown: false,
                comb_density: 50,
                comb_scale: 10.0,
            },
            AnalysisKind::MinimumRadius => Self::MinimumRadius {
                maximum_tool_radius: 2.5,
                minimum_radius: 0.0,
                opacity: 100,
                sharp_edges_shown: false,
            },
            AnalysisKind::Section => Self::Section {
                distance: 0.0,
                transform: IDENTITY,
                initial: IDENTITY,
                placed: false,
                flipped: false,
                color: None,
                hatch_shown: true,
            },
            AnalysisKind::Zebra => Self::Zebra {
                vertical: true,
                repeats: 20,
                locked: false,
                high_quality: false,
                opacity: 100,
            },
            AnalysisKind::EnvironmentMap => Self::EnvironmentMap {
                environment_id: String::new(),
                rotation: 0.0,
                mirror: false,
            },
        }
    }

    /// The kind the settings belong to.
    #[must_use]
    pub const fn kind(&self) -> AnalysisKind {
        match self {
            Self::Accessibility { .. } => AnalysisKind::Accessibility,
            Self::CurvatureComb { .. } => AnalysisKind::CurvatureComb,
            Self::CurvatureMap { .. } => AnalysisKind::CurvatureMap,
            Self::Draft { .. } => AnalysisKind::Draft,
            Self::IsoCurve { .. } => AnalysisKind::IsoCurve,
            Self::MinimumRadius { .. } => AnalysisKind::MinimumRadius,
            Self::Section { .. } => AnalysisKind::Section,
            Self::Zebra { .. } => AnalysisKind::Zebra,
            Self::EnvironmentMap { .. } => AnalysisKind::EnvironmentMap,
        }
    }

    /// The opacity, for the kinds that have one.
    #[must_use]
    pub const fn opacity(&self) -> Option<i32> {
        match self {
            Self::Accessibility { opacity, .. }
            | Self::CurvatureMap { opacity, .. }
            | Self::Draft { opacity, .. }
            | Self::MinimumRadius { opacity, .. }
            | Self::Zebra { opacity, .. } => Some(*opacity),
            _ => None,
        }
    }

    /// Applies one setter call. `existing` is true on an analysis (not an input).
    /// Returns whether anything changed.
    ///
    /// # Errors
    /// Code 3 when the value is out of range or the property does not belong to the kind;
    /// nothing changes then.
    #[allow(clippy::too_many_lines)]
    pub fn apply(&mut self, edit: &Edit, existing: bool) -> DesignResult<bool> {
        let mut next = self.clone();
        match (&mut next, edit) {
            (
                Self::Accessibility { opacity, .. }
                | Self::CurvatureMap { opacity, .. }
                | Self::Draft { opacity, .. }
                | Self::MinimumRadius { opacity, .. }
                | Self::Zebra { opacity, .. },
                Edit::Opacity(v),
            ) => *opacity = check_opacity(*v)?,
            (
                Self::Accessibility {
                    direction_mode: m, ..
                },
                Edit::DirectionMode(v),
            ) => {
                *m = direction_mode(*v)?;
            }
            (Self::CurvatureComb { density, .. }, Edit::Density(v)) => {
                *density = check_range_i(*v, 2, 100, "density")?;
            }
            (Self::CurvatureComb { scale, .. }, Edit::Scale(v)) => {
                *scale = check_scale(*v, "scale")?;
            }
            (Self::CurvatureMap { map_type: m, .. }, Edit::MapType(v)) => *m = map_type(*v)?,
            (
                Self::CurvatureMap {
                    display_type: d, ..
                },
                Edit::DisplayType(v),
            ) => {
                *d = display_type(*v)?;
            }
            (Self::CurvatureMap { threshold, .. }, Edit::Threshold(v)) => *threshold = *v,
            (
                Self::CurvatureMap { high_quality, .. }
                | Self::Draft { high_quality, .. }
                | Self::Zebra { high_quality, .. },
                Edit::HighQuality(v),
            ) => *high_quality = *v,
            (Self::Draft { positive, .. }, Edit::DraftPositive(v)) => {
                *positive = check_degrees(*v, 15.0, "draftAnglePositive", existing)?;
            }
            (Self::Draft { negative, .. }, Edit::DraftNegative(v)) => {
                *negative = check_degrees(*v, 15.0, "draftAngleNegative", existing)?;
            }
            (
                Self::Draft {
                    tolerance_shown,
                    tolerance_positive,
                    tolerance_negative,
                    ..
                },
                Edit::ToleranceShown(v),
            ) => {
                *tolerance_shown = *v;
                // Turning the tolerance zone off sets both tolerance angles to 0.
                if !*v {
                    *tolerance_positive = 0.0;
                    *tolerance_negative = 0.0;
                }
            }
            (
                Self::Draft {
                    tolerance_positive, ..
                },
                Edit::TolerancePositive(v),
            ) => {
                *tolerance_positive = check_degrees(*v, 5.0, "toleranceAnglePositive", existing)?;
            }
            (
                Self::Draft {
                    tolerance_negative, ..
                },
                Edit::ToleranceNegative(v),
            ) => {
                *tolerance_negative = check_degrees(*v, 5.0, "toleranceAngleNegative", existing)?;
            }
            (
                Self::IsoCurve {
                    uv_direction: d, ..
                },
                Edit::UvDirection(v),
            ) => {
                *d = uv_direction(*v)?;
            }
            (Self::IsoCurve { quantity, .. }, Edit::Quantity(v)) => {
                *quantity = check_range_i(*v, 1, 20, "quantity")?;
            }
            (Self::IsoCurve { combs_shown, .. }, Edit::CombsShown(v)) => *combs_shown = *v,
            (Self::IsoCurve { comb_density, .. }, Edit::CombDensity(v)) => {
                *comb_density = check_range_i(*v, 2, 100, "curvatureCombsDensity")?;
            }
            (Self::IsoCurve { comb_scale, .. }, Edit::CombScale(v)) => {
                *comb_scale = check_scale(*v, "curvatureCombsScale")?;
            }
            (
                Self::MinimumRadius {
                    maximum_tool_radius,
                    minimum_radius,
                    ..
                },
                Edit::MaximumToolRadius(v),
            ) => {
                if v.is_nan() || *v <= 0.0 {
                    return Err(invalid("maximumToolRadius"));
                }
                // On an analysis the new maximum is narrowed to single precision before
                // the comparison and the copy.
                let compared = if existing { f64::from(*v as f32) } else { *v };
                if compared < *minimum_radius {
                    *minimum_radius = compared;
                }
                *maximum_tool_radius = *v;
            }
            (
                Self::MinimumRadius {
                    maximum_tool_radius,
                    minimum_radius,
                    ..
                },
                Edit::MinimumRadius(v),
            ) => {
                if v.is_nan() || *v < 0.0 || *v > *maximum_tool_radius {
                    return Err(invalid("minimumRadius"));
                }
                *minimum_radius = *v;
            }
            (
                Self::MinimumRadius {
                    sharp_edges_shown, ..
                },
                Edit::SharpEdgesShown(v),
            ) => {
                *sharp_edges_shown = *v;
            }
            (Self::Section { distance, .. }, Edit::Distance(v)) if !existing => *distance = *v,
            (
                Self::Section {
                    transform, placed, ..
                },
                Edit::Transform(t),
            ) => {
                if existing {
                    // An analysis keeps the new value times the old transform.
                    *transform = crate::matrix::multiply(t, transform);
                    *placed = true;
                } else {
                    *transform = *t;
                }
            }
            (
                Self::Section {
                    transform,
                    initial,
                    placed,
                    flipped,
                    ..
                },
                Edit::Flip,
            ) => {
                if existing {
                    if !*placed {
                        *initial = IDENTITY;
                    }
                    // A half turn about Z of the current frame, in front of the transform.
                    let frame = crate::matrix::multiply(transform, initial);
                    *transform = crate::matrix::multiply(&half_turn_about_z(&frame), transform);
                } else {
                    *flipped = !*flipped;
                }
            }
            (
                Self::Section {
                    color,
                    initial,
                    placed,
                    ..
                },
                Edit::SectionColor(c),
            ) => {
                if existing && !*placed {
                    *initial = IDENTITY;
                }
                // The alpha of a section colour is ignored.
                *color = c.map(|c| Color { opacity: 255, ..c });
            }
            (
                Self::Section {
                    hatch_shown,
                    initial,
                    placed,
                    ..
                },
                Edit::HatchShown(v),
            ) => {
                if existing && !*placed {
                    *initial = IDENTITY;
                }
                *hatch_shown = *v;
            }
            (Self::Zebra { vertical, .. }, Edit::Vertical(v)) => *vertical = *v,
            (Self::Zebra { repeats, .. }, Edit::Repeats(v)) => {
                *repeats = check_range_i(*v, 1, 100, "repeats")?;
            }
            (Self::Zebra { locked, .. }, Edit::Locked(v)) => *locked = *v,
            (Self::EnvironmentMap { environment_id, .. }, Edit::EnvironmentId(v)) => {
                environment_id.clone_from(v);
            }
            (Self::EnvironmentMap { rotation, .. }, Edit::Rotation(v)) => *rotation = *v,
            (Self::EnvironmentMap { mirror, .. }, Edit::Mirror(v)) => *mirror = *v,
            (_, e) => return Err(not_member(&format!("{e:?}"))),
        }
        let changed = next != *self;
        *self = next;
        Ok(changed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deg(v: f64) -> f64 {
        v * std::f64::consts::PI / 180.0
    }

    #[test]
    fn defaults_follow_the_table() {
        let Settings::Draft {
            positive,
            negative,
            tolerance_shown,
            ..
        } = Settings::defaults(AnalysisKind::Draft)
        else {
            panic!("draft");
        };
        assert!((positive - deg(2.0)).abs() < 1e-15 && (negative + deg(2.0)).abs() < 1e-15);
        assert!(tolerance_shown);
        assert_eq!(Settings::defaults(AnalysisKind::Zebra).opacity(), Some(100));
        assert_eq!(
            Settings::defaults(AnalysisKind::CurvatureComb).opacity(),
            None
        );
    }

    #[test]
    fn out_of_range_values_fail_and_change_nothing() {
        let mut z = Settings::defaults(AnalysisKind::Zebra);
        let before = z.clone();
        for e in [
            Edit::Repeats(0),
            Edit::Repeats(101),
            Edit::Opacity(-1),
            Edit::Opacity(101),
        ] {
            assert!(z.apply(&e, false).is_err(), "{e:?}");
        }
        assert_eq!(z, before);
        assert!(z.apply(&Edit::Repeats(100), false).unwrap());
        assert!(z.apply(&Edit::Opacity(0), false).unwrap());
        let mut c = Settings::defaults(AnalysisKind::CurvatureComb);
        assert!(c.apply(&Edit::Density(1), false).is_err());
        assert!(c.apply(&Edit::Density(101), false).is_err());
        assert!(c.apply(&Edit::Scale(-0.1), false).is_err());
        // No upper limit on the scale, and zero is accepted.
        assert!(c.apply(&Edit::Scale(1e6), false).unwrap());
        assert!(c.apply(&Edit::Scale(0.0), false).unwrap());
        let mut i = Settings::defaults(AnalysisKind::IsoCurve);
        assert!(i.apply(&Edit::Quantity(0), false).is_err());
        assert!(i.apply(&Edit::Quantity(21), false).is_err());
        assert!(i.apply(&Edit::Quantity(20), false).unwrap());
    }

    #[test]
    fn draft_angles_are_checked_in_degrees() {
        let mut d = Settings::defaults(AnalysisKind::Draft);
        assert!(d.apply(&Edit::DraftPositive(deg(15.0)), false).unwrap());
        assert!(d.apply(&Edit::DraftNegative(deg(-15.0)), false).unwrap());
        assert!(d.apply(&Edit::DraftPositive(deg(15.01)), false).is_err());
        assert!(d.apply(&Edit::TolerancePositive(deg(5.0)), false).unwrap());
        assert!(d.apply(&Edit::ToleranceNegative(deg(-5.1)), false).is_err());
    }

    #[test]
    fn a_smaller_tool_radius_pulls_the_minimum_radius_down() {
        let mut m = Settings::defaults(AnalysisKind::MinimumRadius);
        assert!(m.apply(&Edit::MinimumRadius(2.0), false).unwrap());
        assert!(m.apply(&Edit::MinimumRadius(2.6), false).is_err());
        assert!(m.apply(&Edit::MaximumToolRadius(0.0), false).is_err());
        assert!(m.apply(&Edit::MaximumToolRadius(1.1), true).unwrap());
        let Settings::MinimumRadius {
            maximum_tool_radius,
            minimum_radius,
            ..
        } = m
        else {
            panic!("minimum radius");
        };
        assert_eq!(maximum_tool_radius, 1.1);
        // On an analysis the copy is the single-precision value.
        assert_eq!(minimum_radius, f64::from(1.1f32));
        assert_ne!(minimum_radius, 1.1);
    }

    #[test]
    fn the_same_value_succeeds_without_a_change() {
        let mut m = Settings::defaults(AnalysisKind::CurvatureMap);
        assert!(!m.apply(&Edit::Opacity(100), true).unwrap());
        assert!(m.apply(&Edit::MapType(3), true).is_err());
        assert!(m.apply(&Edit::Repeats(3), true).is_err());
    }

    #[test]
    fn flipping_a_section_input_toggles_and_flipping_an_analysis_turns_about_z() {
        let mut s = Settings::defaults(AnalysisKind::Section);
        assert!(s.apply(&Edit::Flip, false).unwrap());
        let Settings::Section {
            transform, flipped, ..
        } = &s
        else {
            panic!("section");
        };
        assert!(*flipped);
        assert_eq!(*transform, IDENTITY);
        assert!(s.apply(&Edit::Flip, false).unwrap());
        let Settings::Section { flipped, .. } = &s else {
            panic!("section");
        };
        assert!(!*flipped);
        // On an analysis the flip is a half turn about the current frame's Z.
        assert!(s.apply(&Edit::Flip, true).unwrap());
        let Settings::Section { transform, .. } = &s else {
            panic!("section");
        };
        assert!((transform[0] + 1.0).abs() < 1e-15);
        assert!((transform[5] + 1.0).abs() < 1e-15);
        assert!((transform[10] - 1.0).abs() < 1e-15);
        assert!((crate::matrix::determinant(transform) - 1.0).abs() < 1e-15);
        assert!(s.apply(&Edit::Distance(1.0), true).is_err());
    }
}
